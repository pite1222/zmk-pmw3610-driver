#pragma once

/**
 * @file pixart.h
 *
 * @brief Common header file for all optical motion sensor by PIXART
 */

#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

#ifdef __cplusplus
extern "C" {
#endif

/* device data structure */
struct pixart_data {
    const struct device          *dev;
    int64_t                      dx;
    int64_t                      dy;
#if CONFIG_PMW3610_ALT_REPORT_INTERVAL_MIN > 0
    int64_t                      last_smp_time;
    int64_t                      last_rpt_time;
#endif
    bool                         sw_smart_flag; // for pmw3610 smart algorithm

    struct gpio_callback         irq_gpio_cb; // motion pin irq callback
    struct k_work                trigger_work; // realtrigger job

    struct k_work_delayable      init_work; // the work structure for delayable init steps
    int                          async_init_step;

    bool                         ready; // whether init is finished successfully
    int                          err; // error code during async init
    bool                         suspended; // PM suspended: don't re-arm the motion IRQ

    struct k_mutex               lock; // serializes multi-transfer SPI sequences
    struct k_work_delayable      check_work; // reset check after USB / wake events
    uint16_t                     cpi; // last requested CPI, re-applied on (re)init
    bool                         perf_enabled; // last requested force-awake state
    uint8_t                      res_step; // RES_STEP value last written
    bool                         res_step_verified; // RES_STEP read-back matched at init
    uint8_t                      baseline[3]; // values written to the reset-check registers
    uint8_t                      baseline_mask; // registers usable for the reset check
    bool                         page_unknown; // a "back to page 0" write failed
    int64_t                      last_check; // uptime of the last motion-path check
    uint8_t                      followup_checks; // extra delayed checks still pending
    uint8_t                      check_trigger; // trigger of the pending check_work
    bool                         gave_up; // recovery budget exhausted: checks paused
    bool                         recovering; // re-init after a detected sensor reset
    uint8_t                      recover_reason;
    uint8_t                      recover_trigger;
    uint8_t                      recover_attempts;
    int64_t                      recover_times[3]; // uptimes of the latest recoveries
};

// device config data structure
struct pixart_config {
	struct spi_dt_spec spi;
    struct gpio_dt_spec irq_gpio;
    uint16_t cpi;
    bool swap_xy;
    bool inv_x;
    bool inv_y;
    uint8_t evt_type;
    uint8_t x_input_code;
    uint8_t y_input_code;
    bool force_awake;
    bool force_awake_4ms_mode;
};

#ifdef __cplusplus
}
#endif

/**
 * @}
 */
