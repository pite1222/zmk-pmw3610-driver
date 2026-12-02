/*
 * Copyright (c) 2022 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT pixart_pmw3610_alt

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/input/input.h>
#include <zephyr/pm/device.h>
#include <zmk/keymap.h>
#include <zmk/events/activity_state_changed.h>
#if IS_ENABLED(CONFIG_ZMK_USB)
#include <zmk/events/usb_conn_state_changed.h>
#endif
#include "pmw3610.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pmw3610, CONFIG_PMW3610_ALT_LOG_LEVEL);

/* Reset detection (CONFIG_PMW3610_ALT_RESET_RECOVERY) */
#define RESET_CHECK_MOTION_INTERVAL_MS 1000
#define RESET_CHECK_USB_DELAY_MS 300
#define RESET_CHECK_FOLLOWUP_MS 1500
#define RESET_CHECK_NOT_READY_RETRY_MS 500
#define RECOVERY_WINDOW_MS 60000
#define RECOVERY_INIT_ATTEMPTS 3
#define RECOVERY_INIT_RETRY_MS 500

/* Config registers that keep the written value until a sensor reset. */
static const uint8_t reset_check_regs[] = {
    PMW3610_REG_RUN_DOWNSHIFT,
    PMW3610_REG_REST1_DOWNSHIFT,
    PMW3610_REG_REST3_RATE,
};

__weak void pmw3610_alt_recovery_notify(int event, int trigger) {
    ARG_UNUSED(event);
    ARG_UNUSED(trigger);
}

//////// Sensor initialization steps definition //////////
// init is done in non-blocking manner (i.e., async), a //
// delayable work is defined for this purpose           //
enum pmw3610_init_step {
    ASYNC_INIT_STEP_POWER_UP,  // reset cs line and assert power-up reset
    ASYNC_INIT_STEP_CLEAR_OB1, // clear observation1 register for self-test check
    ASYNC_INIT_STEP_CHECK_OB1, // check the value of observation1 register after self-test check
    ASYNC_INIT_STEP_CONFIGURE, // set other registes like cpi and donwshift time (run, rest1, rest2)
                               // and clear motion registers

    ASYNC_INIT_STEP_COUNT // end flag
};

/* Timings (in ms) needed in between steps to allow each step finishes succussfully. */
// - Since MCU is not involved in the sensor init process, i is allowed to do other tasks.
//   Thus, k_sleep or delayed schedule can be used.
static const int32_t async_init_delay[ASYNC_INIT_STEP_COUNT] = {
    [ASYNC_INIT_STEP_POWER_UP] = 10 + CONFIG_PMW3610_ALT_INIT_POWER_UP_EXTRA_DELAY_MS, // >10ms needed
    [ASYNC_INIT_STEP_CLEAR_OB1] = 200, // 150 us required, test shows too short,
                                       // also power-up reset is added in this step, thus using 50 ms
    [ASYNC_INIT_STEP_CHECK_OB1] = 50,  // 10 ms required in spec,
                                       // test shows too short,
                                       // especially when integrated with display,
                                       // > 50ms is needed
    [ASYNC_INIT_STEP_CONFIGURE] = 0,
};

static int pmw3610_async_init_power_up(const struct device *dev);
static int pmw3610_async_init_clear_ob1(const struct device *dev);
static int pmw3610_async_init_check_ob1(const struct device *dev);
static int pmw3610_async_init_configure(const struct device *dev);

static int (*const async_init_fn[ASYNC_INIT_STEP_COUNT])(const struct device *dev) = {
    [ASYNC_INIT_STEP_POWER_UP] = pmw3610_async_init_power_up,
    [ASYNC_INIT_STEP_CLEAR_OB1] = pmw3610_async_init_clear_ob1,
    [ASYNC_INIT_STEP_CHECK_OB1] = pmw3610_async_init_check_ob1,
    [ASYNC_INIT_STEP_CONFIGURE] = pmw3610_async_init_configure,
};

//////// Function definitions //////////

static int pmw3610_read(const struct device *dev, uint8_t addr, uint8_t *value, uint8_t len) {
	const struct pixart_config *cfg = dev->config;
	const struct spi_buf tx_buf = { .buf = &addr, .len = sizeof(addr) };
	const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1 };
	struct spi_buf rx_buf[] = {
		{ .buf = NULL, .len = sizeof(addr), },
		{ .buf = value, .len = len, },
	};
	const struct spi_buf_set rx = { .buffers = rx_buf, .count = ARRAY_SIZE(rx_buf) };
	return spi_transceive_dt(&cfg->spi, &tx, &rx);
}

static int pmw3610_read_reg(const struct device *dev, uint8_t addr, uint8_t *value) {
	return pmw3610_read(dev, addr, value, 1);
}

static int pmw3610_write_reg(const struct device *dev, uint8_t addr, uint8_t value) {
	const struct pixart_config *cfg = dev->config;
	uint8_t write_buf[] = {addr | SPI_WRITE_BIT, value};
	const struct spi_buf tx_buf = { .buf = write_buf, .len = sizeof(write_buf), };
	const struct spi_buf_set tx = { .buffers = &tx_buf, .count = 1, };
	return spi_write_dt(&cfg->spi, &tx);
}

static int pmw3610_write(const struct device *dev, uint8_t reg, uint8_t val) {
    struct pixart_data *data = dev->data;

    k_mutex_lock(&data->lock, K_FOREVER);
	pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
	k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

    int err = pmw3610_write_reg(dev, reg, val);
    if (unlikely(err != 0)) {
        k_mutex_unlock(&data->lock);
        return err;
    }

    pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    k_mutex_unlock(&data->lock);
    return 0;
}

/* Select page 0 (SPI clock must be on). Retried: staying on page 1 would make
 * motion bursts and every later check read the wrong registers. */
static int pmw3610_select_page0(const struct device *dev) {
    struct pixart_data *data = dev->data;
    int err = 0;

    for (int i = 0; i < 3; i++) {
        err = pmw3610_write_reg(dev, PMW3610_REG_SPI_PAGE0, 0x00);
        if (!err) {
            break;
        }
    }
    data->page_unknown = err != 0;
    if (err) {
        LOG_ERR("Cannot return to register page 0 (%d)", err);
    }
    return err;
}

/* Called with data->lock held before page-0 accesses. */
static int pmw3610_ensure_page0(const struct device *dev) {
    struct pixart_data *data = dev->data;

    if (likely(!data->page_unknown)) {
        return 0;
    }
    pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));
    int err = pmw3610_select_page0(dev);
    pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    return err;
}

/* RES_STEP lives in page 1: select page 1, read, and always return to page 0. */
static int pmw3610_read_res_step(const struct device *dev, uint8_t *value) {
    struct pixart_data *data = dev->data;
    int err;

    k_mutex_lock(&data->lock, K_FOREVER);
    err = pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));
    if (!err) {
        err = pmw3610_write_reg(dev, PMW3610_REG_SPI_PAGE0, 0xFF);
    }
    if (!err) {
        err = pmw3610_read_reg(dev, PMW3610_REG_RES_STEP_PAGE1, value);
    }
    int err2 = pmw3610_select_page0(dev);
    pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    k_mutex_unlock(&data->lock);

    return err ? err : err2;
}

static int pmw3610_set_cpi(const struct device *dev, uint32_t cpi, 
                           bool swap_xy, bool inv_x, bool inv_y) {
    /* Set resolution with CPI step of 200 cpi
     * 0x1: 200 cpi (minimum cpi)
     * 0x2: 400 cpi
     * 0x3: 600 cpi
     * :
     */

    if ((cpi > PMW3610_MAX_CPI) || (cpi < PMW3610_MIN_CPI)) {
        LOG_ERR("CPI value %u out of range", cpi);
        return -EINVAL;
    }

    uint8_t value = 0x00;
    int err = 0;

    LOG_INF("Setting cpi: %d", cpi);
    // Convert CPI to register value
    // Set prefered RES_STEP
    //   BIT 4-0: CPI
    uint8_t cpi_val = cpi / 200;
    value = (value & 0xE0) | (cpi_val & 0x1F);

    // Convert axis to register value
    // Set prefered RES_STEP
    //   BIT 7: SWAP_XY
    //   BIT 6: INV_X
    //   BIT 5: INV_Y
    LOG_INF("Setting axis swap_xy: %s inv_x: %s inv_y: %s", 
            swap_xy ? "yes" : "no", inv_x ? "yes" : "no", inv_y ? "yes" : "no");

#if IS_ENABLED(CONFIG_PMW3610_ALT_SWAP_XY)
    value |= (1 << 7);
#else
    if (swap_xy) { value |= (1 << 7); } else { value &= ~(1 << 7); }
#endif
#if IS_ENABLED(CONFIG_PMW3610_ALT_INVERT_X)
    value |= (1 << 6);
#else
    if (inv_x) { value |= (1 << 6); } else { value &= ~(1 << 6); }
#endif
#if IS_ENABLED(CONFIG_PMW3610_ALT_INVERT_Y)
    value |= (1 << 5);
#else
    if (inv_y) { value |= (1 << 5); } else { value &= ~(1 << 5); }
#endif

    LOG_INF("Setting CPI to %u (reg value 0x%x)", cpi, value);

    /* set the cpi */
    uint8_t addr[] = {0x7F, PMW3610_REG_RES_STEP, 0x7F};
    uint8_t data[] = {0xFF, value,                0x00};
    struct pixart_data *dev_data = dev->data;

    k_mutex_lock(&dev_data->lock, K_FOREVER);
	pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
	k_sleep(K_USEC(T_CLOCK_ON_DELAY_US));

    /* Write data */
    for (size_t i = 0; i < sizeof(data); i++) {
        err = pmw3610_write_reg(dev, addr[i], data[i]);
        if (err) {
            LOG_ERR("Burst write failed on SPI write (data)");
            pmw3610_select_page0(dev);
            break;
        }
    }
    pmw3610_write_reg(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);

    if (err) {
        k_mutex_unlock(&dev_data->lock);
        LOG_ERR("Failed to set CPI");
        return err;
    }

    dev_data->res_step = value;
    k_mutex_unlock(&dev_data->lock);
    return 0;
}

static int pmw3610_apply_cpi(const struct device *dev, uint32_t cpi) {
    const struct pixart_config *config = dev->config;
    return pmw3610_set_cpi(dev, cpi, config->swap_xy, config->inv_x, config->inv_y);
}

static void pmw3610_note_written(const struct device *dev, uint8_t reg, uint8_t value);

/* Set sampling rate in each mode (in ms) */
static int pmw3610_set_sample_time(const struct device *dev, uint8_t reg_addr, uint32_t sample_time) {
    uint32_t maxtime = 2550;
    uint32_t mintime = 10;
    if ((sample_time > maxtime) || (sample_time < mintime)) {
        LOG_WRN("Sample time %u out of range [%u, %u]", sample_time, mintime, maxtime);
        return -EINVAL;
    }

    uint8_t value = sample_time / mintime;
    LOG_INF("Set sample time to %u ms (reg value: 0x%x)", sample_time, value);

    /* The sample time is (reg_value * mintime ) ms. 0x00 is rounded to 0x1 */
    int err = pmw3610_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change sample time");
    } else {
        pmw3610_note_written(dev, reg_addr, value);
    }

    return err;
}

/* Set downshift time in ms. */
// NOTE: The unit of run-mode downshift is related to pos mode rate, which is hard coded to be 4 ms
// The pos-mode rate is configured in pmw3610_async_init_configure
static int pmw3610_set_downshift_time(const struct device *dev, uint8_t reg_addr, uint32_t time) {
    uint32_t maxtime;
    uint32_t mintime;

    switch (reg_addr) {
    case PMW3610_REG_RUN_DOWNSHIFT:
        /*
         * Run downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                      * 8 * pos-rate (fixed to 4ms)
         */
        maxtime = 8160; // 32 * 255;
        mintime = 32; // hard-coded in pmw3610_async_init_configure
        break;

    case PMW3610_REG_REST1_DOWNSHIFT:
        /*
         * Rest1 downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                        * 16 * Rest1_sample_period (default 40 ms)
         */
        maxtime = 255 * 16 * CONFIG_PMW3610_ALT_REST1_SAMPLE_TIME_MS;
        mintime = 16 * CONFIG_PMW3610_ALT_REST1_SAMPLE_TIME_MS;
        break;

    case PMW3610_REG_REST2_DOWNSHIFT:
        /*
         * Rest2 downshift time = PMW3610_REG_REST2_DOWNSHIFT
         *                        * 128 * Rest2 rate (default 100 ms)
         */
        maxtime = 255 * 128 * CONFIG_PMW3610_ALT_REST2_SAMPLE_TIME_MS;
        mintime = 128 * CONFIG_PMW3610_ALT_REST2_SAMPLE_TIME_MS;
        break;

    default:
        LOG_ERR("Not supported");
        return -ENOTSUP;
    }

    if ((time > maxtime) || (time < mintime)) {
        LOG_WRN("Downshift time %u out of range (%u - %u)", time, mintime, maxtime);
        return -EINVAL;
    }

    __ASSERT_NO_MSG((mintime > 0) && (maxtime / mintime <= UINT8_MAX));

    /* Convert time to register value */
    uint8_t value = time / mintime;

    LOG_INF("Set downshift time to %u ms (reg value 0x%x)", time, value);

    int err = pmw3610_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change downshift time");
    } else {
        pmw3610_note_written(dev, reg_addr, value);
    }

    return err;
}

static int pmw3610_set_performance(const struct device *dev, bool enabled) {
    const struct pixart_config *config = dev->config;
    int err = 0;

    if (config->force_awake) {
        struct pixart_data *data = dev->data;
        uint8_t value;
        k_mutex_lock(&data->lock, K_FOREVER);
        err = pmw3610_ensure_page0(dev);
        if (!err) {
            err = pmw3610_read_reg(dev, PMW3610_REG_PERFORMANCE, &value);
        }
        if (err) {
            k_mutex_unlock(&data->lock);
            LOG_ERR("Can't read ref-performance %d", err);
            return err;
        }
        LOG_INF("Get performance register (reg value 0x%x)", value);

        // Set prefered RUN RATE        
        //   BIT 3:   VEL_RUNRATE    0x0: 8ms; 0x1 4ms;
        //   BIT 2:   POSHI_RUN_RATE 0x0: 8ms; 0x1 4ms;
        //   BIT 1-0: POSLO_RUN_RATE 0x0: 8ms; 0x1 4ms; 0x2 2ms; 0x4 Reserved
        uint8_t perf;
        if (config->force_awake_4ms_mode) {
            perf = 0x0d; // RUN RATE @ 4ms
        } else {
            // keep the run rates (bit[3..0]), reset bit[7..4] to 0x0 (normal operation)
            perf = value & 0x0F;
        }

        if (enabled) {
            perf |= 0xF0; // set bit[7..4] to 0xF (force awake)
        }
        if (perf != value) {
            err = pmw3610_write(dev, PMW3610_REG_PERFORMANCE, perf);
            if (err) {
                k_mutex_unlock(&data->lock);
                LOG_ERR("Can't write performance register %d", err);
                return err;
            }
            LOG_INF("Set performance register (reg value 0x%x)", perf);
        }
        k_mutex_unlock(&data->lock);
        LOG_INF("%s performance mode", enabled ? "enable" : "disable");
    }

    return err;
}

static int pmw3610_set_interrupt(const struct device *dev, const bool en) {
    const struct pixart_config *config = dev->config;
    int ret = gpio_pin_interrupt_configure_dt(&config->irq_gpio,
                                              en ? GPIO_INT_LEVEL_ACTIVE : GPIO_INT_DISABLE);
    if (ret < 0) {
        LOG_ERR("can't set interrupt");
    }
    return ret;
}

static int pmw3610_async_init_power_up(const struct device *dev) {
	int ret = pmw3610_write_reg(dev, PMW3610_REG_POWER_UP_RESET, PMW3610_POWERUP_CMD_RESET);
    if (ret < 0) {
        return ret;
    }
    return 0;
}

static int pmw3610_async_init_clear_ob1(const struct device *dev) {
    return pmw3610_write(dev, PMW3610_REG_OBSERVATION, 0x00);
}

static int pmw3610_async_init_check_ob1(const struct device *dev) {
    uint8_t value;
    int err = pmw3610_read_reg(dev, PMW3610_REG_OBSERVATION, &value);
    if (err) {
        LOG_ERR("Can't do self-test");
        return err;
    }

    if ((value & 0x0F) != 0x0F) {
        LOG_ERR("Failed self-test (0x%x)", value);
        return -EINVAL;
    }

    uint8_t product_id = 0x01;
    err = pmw3610_read_reg(dev, PMW3610_REG_PRODUCT_ID, &product_id);
    if (err) {
        LOG_ERR("Cannot obtain product id");
        return err;
    }

    if (product_id != PMW3610_PRODUCT_ID) {
        LOG_ERR("Incorrect product id 0x%x (expecting 0x%x)!", product_id, PMW3610_PRODUCT_ID);
        return -EIO;
    }

    return 0;
}

static int pmw3610_read_check_regs(const struct device *dev, uint8_t regs[]) {
    for (size_t i = 0; i < ARRAY_SIZE(reset_check_regs); i++) {
        int err = pmw3610_read_reg(dev, reset_check_regs[i], &regs[i]);
        if (err) {
            return err;
        }
    }
    return 0;
}

static void pmw3610_note_written(const struct device *dev, uint8_t reg, uint8_t value) {
    struct pixart_data *data = dev->data;

    for (size_t i = 0; i < ARRAY_SIZE(reset_check_regs); i++) {
        if (reset_check_regs[i] == reg) {
            data->baseline[i] = value;
            data->baseline_mask |= BIT(i);
        }
    }
}

/* After configuration: drop check registers that read back differently from
 * what was written (unexpected register semantics), and verify RES_STEP,
 * rewriting it once if the boot write was lost. A failed read keeps the
 * written value as the reference. */
static void pmw3610_capture_baseline(const struct device *dev) {
    struct pixart_data *data = dev->data;
    uint8_t value;

    for (size_t i = 0; i < ARRAY_SIZE(reset_check_regs); i++) {
        if ((data->baseline_mask & BIT(i)) &&
            pmw3610_read_reg(dev, reset_check_regs[i], &value) == 0 && value != data->baseline[i]) {
            LOG_WRN("Reg 0x%02x reads 0x%02x after writing 0x%02x; not used for reset check",
                    reset_check_regs[i], value, data->baseline[i]);
            data->baseline_mask &= ~BIT(i);
        }
    }

    data->res_step_verified = false;
    for (int i = 0; i < 2; i++) {
        if (pmw3610_read_res_step(dev, &value) != 0) {
            break;
        }
        if (value == data->res_step) {
            data->res_step_verified = true;
            if (i > 0) {
                pmw3610_alt_recovery_notify(PMW3610_ALT_RECOVERY_RES_STEP,
                                            PMW3610_ALT_TRIGGER_INIT);
            }
            break;
        }
        LOG_WRN("RES_STEP read back 0x%02x after init, wrote 0x%02x", value, data->res_step);
        if (i == 0 && pmw3610_apply_cpi(dev, data->cpi) != 0) {
            break;
        }
    }

    LOG_INF("Reset check reference %02x %02x %02x (mask 0x%x), RES_STEP 0x%02x %s",
            data->baseline[0], data->baseline[1], data->baseline[2], data->baseline_mask,
            data->res_step, data->res_step_verified ? "verified" : "unverified");

    if (!data->res_step_verified) {
        /* Later USB / wake checks still compare RES_STEP and re-init (bounded). */
        pmw3610_alt_recovery_notify(PMW3610_ALT_RECOVERY_FAILED, PMW3610_ALT_TRIGGER_INIT);
    }
}

static int pmw3610_async_init_configure(const struct device *dev) {
    int err = 0;
    struct pixart_data *data = dev->data;

    data->baseline_mask = 0;
    data->page_unknown = false; // power-up reset selected page 0

    // clear motion registers first (required in datasheet)
    for (uint8_t reg = 0x02; (reg <= 0x05) && !err; reg++) {
        uint8_t buf[1];
        err = pmw3610_read_reg(dev, reg, buf);
    }

    if (!err) {
        err = pmw3610_set_performance(dev, data->perf_enabled);
    }

    if (!err) {
        err = pmw3610_apply_cpi(dev, data->cpi);
    }

    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_RUN_DOWNSHIFT,
                                         CONFIG_PMW3610_ALT_RUN_DOWNSHIFT_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST1_DOWNSHIFT,
                                         CONFIG_PMW3610_ALT_REST1_DOWNSHIFT_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST2_DOWNSHIFT,
                                         CONFIG_PMW3610_ALT_REST2_DOWNSHIFT_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST1_RATE,
                                      CONFIG_PMW3610_ALT_REST1_SAMPLE_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST2_RATE,
                                      CONFIG_PMW3610_ALT_REST2_SAMPLE_TIME_MS);
    }

    if (!err) {
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST3_RATE,
                                      CONFIG_PMW3610_ALT_REST3_SAMPLE_TIME_MS);
    }

    if (err) {
        LOG_ERR("Config the sensor failed");
        return err;
    }

    if (IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)) {
        pmw3610_capture_baseline(dev);
    }

    return 0;
}

static void pmw3610_async_init(struct k_work *work) {
    struct k_work_delayable *work2 = (struct k_work_delayable *)work;
    struct pixart_data *data = CONTAINER_OF(work2, struct pixart_data, init_work);
    const struct device *dev = data->dev;

    /* If PM-suspended mid-init, stop issuing SPI steps. RESUME reschedules
     * this work when the device is brought back (ready is still false). */
    if (data->suspended) {
        return;
    }

    LOG_INF("PMW3610 async init step %d", data->async_init_step);

    k_mutex_lock(&data->lock, K_FOREVER);
    data->err = async_init_fn[data->async_init_step](dev);
    if (data->err) {
        LOG_ERR("PMW3610 initialization failed in step %d", data->async_init_step);
        if (data->recovering) {
            if (++data->recover_attempts < RECOVERY_INIT_ATTEMPTS) {
                data->async_init_step = ASYNC_INIT_STEP_POWER_UP;
                k_work_schedule(&data->init_work, K_MSEC(RECOVERY_INIT_RETRY_MS));
            } else {
                LOG_ERR("PMW3610 re-init gave up after %d attempts", data->recover_attempts);
                data->recovering = false;
                data->gave_up = true;
                pmw3610_alt_recovery_notify(PMW3610_ALT_RECOVERY_FAILED, data->recover_trigger);
            }
        }
    } else {
        data->async_init_step++;

        if (data->async_init_step == ASYNC_INIT_STEP_COUNT) {
            data->ready = true; // sensor is ready to work
            LOG_INF("PMW3610 initialized");
            /* Don't arm the motion IRQ if we were PM-suspended mid-init: its
             * level-active line is a System OFF wake source. Init still
             * completes (ready=true), so a later resume works normally. */
            if (!data->suspended) {
                pmw3610_set_interrupt(dev, true);
            }
            if (data->recovering) {
                data->recovering = false;
                LOG_WRN("PMW3610 re-initialized after %s (trigger %d), cpi %u",
                        data->recover_reason == PMW3610_ALT_RECOVERY_RESET ? "sensor reset"
                                                                           : "RES_STEP mismatch",
                        data->recover_trigger, data->cpi);
                pmw3610_alt_recovery_notify(data->recover_reason, data->recover_trigger);
            }
        } else {
            k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));
        }
    }
    k_mutex_unlock(&data->lock);
}

#if IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)
enum pmw3610_check_result {
    CHECK_OK,
    CHECK_COMM_ERR,
    CHECK_RESET,
    CHECK_RES_STEP,
};

static int pmw3610_count_changed(const struct device *dev, uint8_t regs[], int *changed) {
    struct pixart_data *data = dev->data;
    uint8_t product_id = 0;

    int err = pmw3610_read_reg(dev, PMW3610_REG_PRODUCT_ID, &product_id);
    if (!err && product_id != PMW3610_PRODUCT_ID) {
        err = -EIO;
    }
    if (!err) {
        err = pmw3610_read_check_regs(dev, regs);
    }
    if (err) {
        LOG_WRN("Reset check: read failed (%d, product id 0x%02x)", err, product_id);
        return err;
    }

    *changed = 0;
    for (size_t i = 0; i < ARRAY_SIZE(reset_check_regs); i++) {
        if ((data->baseline_mask & BIT(i)) && regs[i] != data->baseline[i]) {
            (*changed)++;
        }
    }
    return 0;
}

/* Caller holds data->lock and data->ready is true. A reset needs two of the
 * three page-0 registers changed, identically on two consecutive reads with a
 * valid product id in between; a read error or a disagreement is treated as a
 * communication problem and never triggers a re-init. */
static enum pmw3610_check_result pmw3610_check(const struct device *dev, bool with_res_step) {
    struct pixart_data *data = dev->data;
    uint8_t regs[ARRAY_SIZE(reset_check_regs)];
    uint8_t regs2[ARRAY_SIZE(reset_check_regs)];
    int changed, changed2;

    if (pmw3610_ensure_page0(dev)) {
        return CHECK_COMM_ERR;
    }

    if (pmw3610_count_changed(dev, regs, &changed)) {
        return CHECK_COMM_ERR;
    }

    if (changed >= 2) {
        if (pmw3610_count_changed(dev, regs2, &changed2)) {
            return CHECK_COMM_ERR;
        }
        if (changed2 >= 2 && memcmp(regs, regs2, sizeof(regs)) == 0) {
            LOG_WRN("Sensor reset detected: %02x %02x %02x, expected %02x %02x %02x", regs[0],
                    regs[1], regs[2], data->baseline[0], data->baseline[1], data->baseline[2]);
            return CHECK_RESET;
        }
        LOG_WRN("Reset check: inconsistent reads, ignored");
        return CHECK_COMM_ERR;
    }

    if (changed == 1) {
        LOG_WRN("Reset check: one register changed: %02x %02x %02x, expected %02x %02x %02x",
                regs[0], regs[1], regs[2], data->baseline[0], data->baseline[1],
                data->baseline[2]);
    }

    if (with_res_step || changed == 1) {
        uint8_t res_step, res_step2;
        if (pmw3610_read_res_step(dev, &res_step) || pmw3610_read_res_step(dev, &res_step2)) {
            return CHECK_COMM_ERR;
        }
        if (res_step != res_step2) {
            LOG_WRN("Reset check: inconsistent RES_STEP reads, ignored");
            return CHECK_COMM_ERR;
        }
        if (res_step != data->res_step) {
            LOG_WRN("RES_STEP is 0x%02x, expected 0x%02x", res_step, data->res_step);
            return CHECK_RES_STEP;
        }
    }

    return CHECK_OK;
}

/* Caller holds data->lock and runs on the system workqueue (same queue as
 * trigger_work and init_work, so neither can run concurrently). */
static bool pmw3610_start_recovery(const struct device *dev, int event, int trigger) {
    struct pixart_data *data = dev->data;
    int64_t now = k_uptime_get();
    int recent = 0;

    for (size_t i = 0; i < ARRAY_SIZE(data->recover_times); i++) {
        if (data->recover_times[i] != 0 && now - data->recover_times[i] < RECOVERY_WINDOW_MS) {
            recent++;
        }
    }
    if (recent >= ARRAY_SIZE(data->recover_times)) {
        LOG_ERR("Sensor recovery budget exhausted (%d in %d ms); checks paused", recent,
                RECOVERY_WINDOW_MS);
        data->gave_up = true;
        pmw3610_alt_recovery_notify(PMW3610_ALT_RECOVERY_FAILED, trigger);
        return false;
    }
    memmove(&data->recover_times[1], &data->recover_times[0],
            sizeof(data->recover_times) - sizeof(data->recover_times[0]));
    data->recover_times[0] = now;

    pmw3610_set_interrupt(dev, false);
    data->ready = false;
    data->recovering = true;
    data->recover_reason = event;
    data->recover_trigger = trigger;
    data->recover_attempts = 0;
    data->dx = 0;
    data->dy = 0;
    data->sw_smart_flag = false;
    data->async_init_step = ASYNC_INIT_STEP_POWER_UP;
    k_work_reschedule(&data->init_work, K_MSEC(async_init_delay[ASYNC_INIT_STEP_POWER_UP]));
    return true;
}

/* Returns true if a re-init was started (the caller must not touch the sensor). */
static bool pmw3610_check_and_recover(const struct device *dev, bool with_res_step,
                                      int trigger) {
    struct pixart_data *data = dev->data;

    if (data->gave_up) {
        return false;
    }

    switch (pmw3610_check(dev, with_res_step)) {
    case CHECK_RESET:
        return pmw3610_start_recovery(dev, PMW3610_ALT_RECOVERY_RESET, trigger);
    case CHECK_RES_STEP:
        return pmw3610_start_recovery(dev, PMW3610_ALT_RECOVERY_RES_STEP, trigger);
    default:
        return false;
    }
}

static void pmw3610_check_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct pixart_data *data = CONTAINER_OF(dwork, struct pixart_data, check_work);
    const struct device *dev = data->dev;

    if (data->suspended) {
        return;
    }

    k_mutex_lock(&data->lock, K_FOREVER);
    if (!data->ready) {
        if (data->err && !data->recovering) {
            /* Init failed for good earlier: USB / wake is a good moment to retry. */
            if (!data->gave_up) {
                pmw3610_start_recovery(dev, PMW3610_ALT_RECOVERY_RESET, data->check_trigger);
            }
        } else {
            /* Still in (re)init: check once it is done. */
            k_work_schedule(&data->check_work, K_MSEC(RESET_CHECK_NOT_READY_RETRY_MS));
        }
    } else {
        data->last_check = k_uptime_get();
        if (!pmw3610_check_and_recover(dev, true, data->check_trigger) &&
            data->followup_checks > 0) {
            data->followup_checks--;
            k_work_schedule(&data->check_work, K_MSEC(RESET_CHECK_FOLLOWUP_MS));
        }
    }
    k_mutex_unlock(&data->lock);
}

static void pmw3610_schedule_check(const struct device *dev, int trigger, int32_t delay_ms,
                                   uint8_t followups) {
    struct pixart_data *data = dev->data;

    if (data->suspended) {
        return;
    }
    k_mutex_lock(&data->lock, K_FOREVER);
    data->check_trigger = trigger;
    data->followup_checks = followups;
    data->gave_up = false;
    k_work_reschedule(&data->check_work, K_MSEC(delay_ms));
    k_mutex_unlock(&data->lock);
}
#endif // IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)

static int pmw3610_report_data(const struct device *dev) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    uint8_t buf[PMW3610_BURST_SIZE];

    if (unlikely(!data->ready)) {
        LOG_WRN("Device is not initialized yet");
        return -EBUSY;
    }

#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    int64_t now = k_uptime_get();
#endif

    int err = pmw3610_ensure_page0(dev);
    if (err) {
        return err;
    }
	err = pmw3610_read(dev, PMW3610_REG_MOTION_BURST, buf, PMW3610_BURST_SIZE);
    if (err) {
        return err;
    }
    // LOG_HEXDUMP_DBG(buf, PMW3610_BURST_SIZE, "buf");

// 12-bit two's complement value to int16_t
// adapted from https://stackoverflow.com/questions/70802306/convert-a-12-bit-signed-number-in-c
#define TOINT16(val, bits) (((struct { int16_t value : bits; }){val}).value)

    int16_t x = TOINT16((buf[PMW3610_X_L_POS] + ((buf[PMW3610_XY_H_POS] & 0xF0) << 4)), 12);
    int16_t y = TOINT16((buf[PMW3610_Y_L_POS] + ((buf[PMW3610_XY_H_POS] & 0x0F) << 8)), 12);
    LOG_DBG("x/y: %d/%d", x, y);

#ifdef CONFIG_PMW3610_ALT_SMART_ALGORITHM
    int16_t shutter = ((int16_t)(buf[PMW3610_SHUTTER_H_POS] & 0x01) << 8) 
                    + buf[PMW3610_SHUTTER_L_POS];
    if (data->sw_smart_flag && shutter < 45) {
        pmw3610_write(dev, 0x32, 0x00);
        data->sw_smart_flag = false;
    }
    if (!data->sw_smart_flag && shutter > 45) {
        pmw3610_write(dev, 0x32, 0x80);
        data->sw_smart_flag = true;
    }
#endif

#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    // purge accumulated delta, if last sampled had not been reported on last report tick
    if (now - data->last_smp_time >= CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN) {
        data->dx = 0;
        data->dy = 0;
    }
    data->last_smp_time = now;
#endif

    // accumulate delta until report in next iteration
    data->dx += x;
    data->dy += y;

#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    // strict to report inerval
    if (now - data->last_rpt_time < CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN) {
        return 0;
    }
#endif

    // fetch report value
    int16_t rx = (int16_t)CLAMP(data->dx, INT16_MIN, INT16_MAX);
    int16_t ry = (int16_t)CLAMP(data->dy, INT16_MIN, INT16_MAX);
    bool have_x = rx != 0;
    bool have_y = ry != 0;

    if (have_x || have_y) {
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
        data->last_rpt_time = now;
#endif
        data->dx = 0;
        data->dy = 0;
        if (have_x) {
            input_report(dev, config->evt_type, config->x_input_code, rx, !have_y, K_NO_WAIT);
        }
        if (have_y) {
            input_report(dev, config->evt_type, config->y_input_code, ry, true, K_NO_WAIT);
        }
    }

    return err;
}

static void pmw3610_gpio_callback(const struct device *gpiob, struct gpio_callback *cb,
                                  uint32_t pins) {
    struct pixart_data *data = CONTAINER_OF(cb, struct pixart_data, irq_gpio_cb);
    const struct device *dev = data->dev;
    pmw3610_set_interrupt(dev, false);
    k_work_submit(&data->trigger_work);
}

static void pmw3610_work_callback(struct k_work *work) {
    struct pixart_data *data = CONTAINER_OF(work, struct pixart_data, trigger_work);
    const struct device *dev = data->dev;
    /* If PM-suspended (entering soft-off), do no sensor SPI work and do not
     * re-arm the motion IRQ — its level-active line is a System OFF wake source
     * that would immediately wake the MCU back up. */
    if (data->suspended) {
        return;
    }

    k_mutex_lock(&data->lock, K_FOREVER);
    bool recovering = false;
#if IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)
    if (data->ready) {
        int64_t now = k_uptime_get();
        if (now - data->last_check >= RESET_CHECK_MOTION_INTERVAL_MS) {
            data->last_check = now;
            recovering = pmw3610_check_and_recover(dev, false, PMW3610_ALT_TRIGGER_MOTION);
        }
    }
#endif
    if (!recovering) {
        pmw3610_report_data(dev);
    }
    /* During a re-init the IRQ stays off; the init sequence re-arms it. */
    bool rearm = data->ready;
    k_mutex_unlock(&data->lock);

    if (rearm) {
        pmw3610_set_interrupt(dev, true);
    }
}

static int pmw3610_init_irq(const struct device *dev) {
    int err;
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;

    // check readiness of irq gpio pin
    if (!device_is_ready(config->irq_gpio.port)) {
        LOG_ERR("IRQ GPIO device not ready");
        return -ENODEV;
    }

    // init the irq pin
    err = gpio_pin_configure_dt(&config->irq_gpio, GPIO_INPUT);
    if (err) {
        LOG_ERR("Cannot configure IRQ GPIO");
        return err;
    }

    // setup and add the irq callback associated
    gpio_init_callback(&data->irq_gpio_cb, pmw3610_gpio_callback, BIT(config->irq_gpio.pin));

    err = gpio_add_callback(config->irq_gpio.port, &data->irq_gpio_cb);
    if (err) {
        LOG_ERR("Cannot add IRQ GPIO callback");
    }

    return err;
}

static int pmw3610_init(const struct device *dev) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    int err;

	if (!spi_is_ready_dt(&config->spi)) {
		LOG_ERR("%s is not ready", config->spi.bus->name);
		return -ENODEV;
	}

    // init device pointer
    data->dev = dev;
    data->dx = 0;
    data->dy = 0;
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    data->last_smp_time = 0;
    data->last_rpt_time = 0;
#endif

    // init smart algorithm flag;
    data->sw_smart_flag = false;

    data->cpi = config->cpi;
    data->perf_enabled = true;
    k_mutex_init(&data->lock);
#if IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)
    k_work_init_delayable(&data->check_work, pmw3610_check_work_cb);
#endif

    // init trigger handler work
    k_work_init(&data->trigger_work, pmw3610_work_callback);

    // init irq routine
    err = pmw3610_init_irq(dev);
    if (err) {
        return err;
    }

    // Setup delayable and non-blocking init jobs, including following steps:
    // 1. power reset
    // 2. upload initial settings
    // 3. other configs like cpi, downshift time, sample time etc.
    // The sensor is ready to work (i.e., data->ready=true after the above steps are finished)
    k_work_init_delayable(&data->init_work, pmw3610_async_init);

    k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));

    return err;
}

static int pmw3610_alt_attr_set(const struct device *dev, enum sensor_channel chan,
                            enum sensor_attribute attr, const struct sensor_value *val) {
    struct pixart_data *data = dev->data;
    int err;

    if (unlikely(chan != SENSOR_CHAN_ALL)) {
        return -ENOTSUP;
    }

    k_mutex_lock(&data->lock, K_FOREVER);

    if ((uint32_t)attr == PMW3610_ALT_ATTR_CPI) {
        uint32_t cpi = PMW3610_SVALUE_TO_CPI(*val);
        if ((cpi > PMW3610_MAX_CPI) || (cpi < PMW3610_MIN_CPI)) {
            LOG_ERR("CPI value %u out of range", cpi);
            err = -EINVAL;
        } else if (!data->ready && data->err && !data->recovering) {
            err = -EBUSY; // init failed and nothing is scheduled to apply it
        } else if (!data->ready) {
            /* (Re)init in progress: the configure step applies data->cpi. */
            LOG_INF("Sensor not ready; CPI %u will be applied at init", cpi);
            data->cpi = cpi;
            err = 0;
        } else {
            err = pmw3610_apply_cpi(dev, cpi);
            if (!err) {
                data->cpi = cpi;
            }
        }
        k_mutex_unlock(&data->lock);
        return err;
    }

    if (unlikely(!data->ready)) {
        k_mutex_unlock(&data->lock);
        LOG_DBG("Device is not initialized yet");
        return -EBUSY;
    }

    switch ((uint32_t)attr) {
    case PMW3610_ALT_ATTR_RUN_DOWNSHIFT_TIME:
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_RUN_DOWNSHIFT, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST1_DOWNSHIFT_TIME:
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST1_DOWNSHIFT, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST2_DOWNSHIFT_TIME:
        err = pmw3610_set_downshift_time(dev, PMW3610_REG_REST2_DOWNSHIFT, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST1_SAMPLE_TIME:
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST1_RATE, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST2_SAMPLE_TIME:
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST2_RATE, PMW3610_SVALUE_TO_TIME(*val));
        break;

    case PMW3610_ALT_ATTR_REST3_SAMPLE_TIME:
        err = pmw3610_set_sample_time(dev, PMW3610_REG_REST3_RATE, PMW3610_SVALUE_TO_TIME(*val));
        break;

    default:
        LOG_ERR("Unknown attribute");
        err = -ENOTSUP;
    }

    /* A re-init restores the Kconfig values of these, not the runtime ones. */
    k_mutex_unlock(&data->lock);
    return err;
}

static const struct sensor_driver_api pmw3610_driver_api = {
    .attr_set = pmw3610_alt_attr_set,
};

#if IS_ENABLED(CONFIG_PM_DEVICE)
static int pmw3610_pm_action(const struct device *dev, enum pm_device_action action) {
    struct pixart_data *data = dev->data;

    switch (action) {
    case PM_DEVICE_ACTION_SUSPEND: {
        /* The MOTION (irq-gpios) interrupt is level-active, i.e. a GPIO
         * SENSE/DETECT line on nRF, which is a System OFF wake source. ZMK
         * soft-off (sys_poweroff) on the central half would be woken again
         * immediately by the trackball, so the keyboard never sleeps. Disable
         * it, and make sure no in-flight/queued motion work re-arms it:
         *   1. set suspended so the motion work callback and the async-init
         *      completion both skip re-arming the IRQ,
         *   2. wait out any running trigger_work and init_work step,
         *   3. only then disable the IRQ, so it ends up disabled for good.
         * SPI is not touched here: ZMK suspends the SPI controller before this
         * device in its forward pass, so a register write (e.g. clearing
         * force-awake for extra power saving) would fail — deferred. */
        struct k_work_sync sync;
        data->suspended = true;
        /* Drain any queued/running trigger_work FIRST: a worker that passed the
         * suspended check before the flag was set could otherwise re-arm the IRQ
         * via its set_interrupt(true) after we disable it. With the flag now set,
         * such a worker won't re-arm on its next run, and we disable the IRQ LAST
         * so it is guaranteed off on return; any stray ISR-queued work is a no-op
         * thanks to the suspended guard. */
        k_work_cancel_sync(&data->trigger_work, &sync);
        /* Same for async init: the top-of-handler suspended guard stops the
         * step chain, and this waits out any step already running so it can't
         * re-arm the IRQ after we disable it below. */
        k_work_cancel_delayable_sync(&data->init_work, &sync);
#if IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)
        k_work_cancel_delayable_sync(&data->check_work, &sync);
#endif
        int err = pmw3610_set_interrupt(dev, false);
        if (err) {
            /* Suspend failed: ZMK won't mark us suspended nor call RESUME, so
             * roll the flag back or we'd ignore motion/init until reboot. */
            data->suspended = false;
        }
        return err;
    }
    case PM_DEVICE_ACTION_RESUME:
        data->suspended = false;
        if (!data->ready) {
            /* Suspended mid-init: resume the interrupted sequence, re-applying
             * the current step's required minimum delay (power-up/self-test
             * timings) rather than running it immediately. It arms the IRQ
             * itself on completion. */
            k_work_schedule(&data->init_work,
                            K_MSEC(async_init_delay[data->async_init_step]));
            return 0;
        }
        return pmw3610_set_interrupt(dev, true);
    default:
        return -ENOTSUP;
    }
}
#endif // IS_ENABLED(CONFIG_PM_DEVICE)

#define PMW3610_SPI_MODE (SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_MODE_CPOL | \
                        SPI_MODE_CPHA | SPI_TRANSFER_MSB)

#define PMW3610_DEFINE(n)                                                                          \
    static struct pixart_data data##n;                                                             \
    static const struct pixart_config config##n = {                                                \
		.spi = SPI_DT_SPEC_INST_GET(n, PMW3610_SPI_MODE, 0),		                               \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                                           \
        .cpi = DT_PROP(DT_DRV_INST(n), cpi),                                                       \
        .swap_xy = DT_PROP(DT_DRV_INST(n), swap_xy),                                               \
        .inv_x = DT_PROP(DT_DRV_INST(n), invert_x),                                                \
        .inv_y = DT_PROP(DT_DRV_INST(n), invert_y),                                                \
        .evt_type = DT_PROP(DT_DRV_INST(n), evt_type),                                             \
        .x_input_code = DT_PROP(DT_DRV_INST(n), x_input_code),                                     \
        .y_input_code = DT_PROP(DT_DRV_INST(n), y_input_code),                                     \
        .force_awake = DT_PROP(DT_DRV_INST(n), force_awake),                                       \
        .force_awake_4ms_mode = DT_PROP(DT_DRV_INST(n), force_awake_4ms_mode),                     \
    };                                                                                             \
    PM_DEVICE_DT_INST_DEFINE(n, pmw3610_pm_action);                                                \
    DEVICE_DT_INST_DEFINE(n, pmw3610_init, PM_DEVICE_DT_INST_GET(n), &data##n, &config##n,         \
                          POST_KERNEL, CONFIG_INPUT_PMW3610_INIT_PRIORITY, &pmw3610_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PMW3610_DEFINE)


#define GET_PMW3610_DEV(node_id) DEVICE_DT_GET(node_id),

static const struct device *pmw3610_devs[] = {
    DT_FOREACH_STATUS_OKAY(pixart_pmw3610_alt, GET_PMW3610_DEV)
};

static int on_activity_state(const zmk_event_t *eh) {
    struct zmk_activity_state_changed *state_ev = as_zmk_activity_state_changed(eh);

    if (!state_ev) {
        LOG_WRN("NO EVENT, leaving early");
        return 0;
    }

    bool enable = state_ev->state == ZMK_ACTIVITY_ACTIVE ? 1 : 0;
    for (size_t i = 0; i < ARRAY_SIZE(pmw3610_devs); i++) {
        const struct device *dev = pmw3610_devs[i];
        struct pixart_data *data = dev->data;

        k_mutex_lock(&data->lock, K_FOREVER);
        data->perf_enabled = enable;
        /* Also while (re)initializing: a failed re-init must not leave
         * force-awake on into soft-off. The configure step re-applies it. */
        pmw3610_set_performance(dev, enable);
        k_mutex_unlock(&data->lock);

#if IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY)
        if (enable) {
            pmw3610_schedule_check(dev, PMW3610_ALT_TRIGGER_WAKE, 0, 0);
        }
#endif
    }

    return 0;
}

ZMK_LISTENER(zmk_pmw3610_idle_sleeper, on_activity_state);
ZMK_SUBSCRIPTION(zmk_pmw3610_idle_sleeper, zmk_activity_state_changed);

#if IS_ENABLED(CONFIG_PMW3610_ALT_RESET_RECOVERY) && IS_ENABLED(CONFIG_ZMK_USB)
/* Plugging USB in can glitch the sensor supply hard enough to reset only the
 * sensor. Check shortly after every USB state change, and once more later in
 * case the supply settles slowly. */
static int on_usb_conn_state(const zmk_event_t *eh) {
    for (size_t i = 0; i < ARRAY_SIZE(pmw3610_devs); i++) {
        pmw3610_schedule_check(pmw3610_devs[i], PMW3610_ALT_TRIGGER_USB,
                               RESET_CHECK_USB_DELAY_MS, 1);
    }
    return 0;
}

ZMK_LISTENER(zmk_pmw3610_usb_checker, on_usb_conn_state);
ZMK_SUBSCRIPTION(zmk_pmw3610_usb_checker, zmk_usb_conn_state_changed);
#endif
