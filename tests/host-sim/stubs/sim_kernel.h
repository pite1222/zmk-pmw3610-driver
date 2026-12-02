/* Minimal host stand-ins for the Zephyr/ZMK APIs used by src/pmw3610.c. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>

#define _XXXX1 _YYYY,
#define IS_ENABLED(config_macro) Z_IS_ENABLED1(config_macro)
#define Z_IS_ENABLED1(config_macro) Z_IS_ENABLED2(_XXXX##config_macro)
#define Z_IS_ENABLED2(one_or_two_args) Z_IS_ENABLED3(one_or_two_args 1, 0)
#define Z_IS_ENABLED3(ignore_this, val, ...) val

#define unlikely(x) (x)
#define likely(x) (x)
#undef __weak
#define __weak __attribute__((weak))
#define ARG_UNUSED(x) (void)(x)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BIT(n) (1UL << (n))
#define CLAMP(v, l, h) ((v) < (l) ? (l) : ((v) > (h) ? (h) : (v)))
#define CONTAINER_OF(ptr, type, field) ((type *)(((char *)(ptr)) - offsetof(type, field)))
#define __ASSERT_NO_MSG(x)

typedef int64_t k_timeout_t;
#define K_MSEC(ms) ((int64_t)(ms))
#define K_USEC(us) ((int64_t)0)
#define K_SECONDS(s) ((int64_t)(s) * 1000)
#define K_NO_WAIT ((int64_t)0)
#define K_FOREVER ((int64_t)-1)

extern int64_t sim_now;
extern int sim_verbose;
static inline int64_t k_uptime_get(void) { return sim_now; }
static inline uint32_t k_uptime_get_32(void) { return (uint32_t)sim_now; }
static inline void k_sleep(k_timeout_t t) { (void)t; }

struct k_work;
typedef void (*k_work_handler_t)(struct k_work *);
struct k_work {
    k_work_handler_t handler;
    bool pending;
    int64_t due;
    bool registered;
};
struct k_work_delayable {
    struct k_work work;
};
struct k_work_sync {
    int unused;
};
void sim_register_work(struct k_work *w);
static inline void k_work_init(struct k_work *w, k_work_handler_t h) {
    w->handler = h;
    w->pending = false;
    sim_register_work(w);
}
static inline void k_work_init_delayable(struct k_work_delayable *d, k_work_handler_t h) {
    k_work_init(&d->work, h);
}
static inline struct k_work_delayable *k_work_delayable_from_work(struct k_work *w) {
    return CONTAINER_OF(w, struct k_work_delayable, work);
}
static inline int k_work_submit(struct k_work *w) {
    if (!w->pending) {
        w->pending = true;
        w->due = sim_now;
    }
    return 0;
}
static inline int k_work_schedule(struct k_work_delayable *d, k_timeout_t t) {
    if (!d->work.pending) {
        d->work.pending = true;
        d->work.due = sim_now + t;
    }
    return 0;
}
static inline int k_work_reschedule(struct k_work_delayable *d, k_timeout_t t) {
    d->work.pending = true;
    d->work.due = sim_now + t;
    return 0;
}
static inline bool k_work_cancel_sync(struct k_work *w, struct k_work_sync *s) {
    (void)s;
    w->pending = false;
    return false;
}
static inline bool k_work_cancel_delayable_sync(struct k_work_delayable *d, struct k_work_sync *s) {
    (void)s;
    d->work.pending = false;
    return false;
}

struct k_mutex {
    int count;
};
static inline int k_mutex_init(struct k_mutex *m) {
    m->count = 0;
    return 0;
}
static inline int k_mutex_lock(struct k_mutex *m, k_timeout_t t) {
    (void)t;
    m->count++;
    return 0;
}
static inline int k_mutex_unlock(struct k_mutex *m) {
    m->count--;
    return 0;
}

#define LOG_MODULE_REGISTER(...)
#define SIM_LOG(lvl, fmt, ...)                                                                     \
    do {                                                                                           \
        if (sim_verbose)                                                                           \
            printf("      [%6lld %s] " fmt "\n", (long long)sim_now, lvl, ##__VA_ARGS__);         \
    } while (0)
#define LOG_ERR(fmt, ...) SIM_LOG("ERR", fmt, ##__VA_ARGS__)
#define LOG_WRN(fmt, ...) SIM_LOG("WRN", fmt, ##__VA_ARGS__)
#define LOG_INF(fmt, ...) SIM_LOG("INF", fmt, ##__VA_ARGS__)
#define LOG_DBG(fmt, ...)

/* device / devicetree */
struct device {
    const char *name;
    const void *config;
    void *data;
};
static inline bool device_is_ready(const struct device *d) { return true; }
#define DT_DRV_INST(n) n
#define DT_PROP(node, prop) SIM_PROP_##prop
#define SIM_PROP_cpi 1600
#define SIM_PROP_swap_xy 0
#define SIM_PROP_invert_x 0
#define SIM_PROP_invert_y 0
#define SIM_PROP_evt_type 2
#define SIM_PROP_x_input_code 0
#define SIM_PROP_y_input_code 1
#define SIM_PROP_force_awake 1
#define SIM_PROP_force_awake_4ms_mode 0
#define DT_INST_FOREACH_STATUS_OKAY(fn) fn(0)
#define DT_FOREACH_STATUS_OKAY(compat, fn) fn(0)
#define DEVICE_DT_GET(n) &sim_dev##n
#define DEVICE_DT_INST_DEFINE(n, init, pm, data, cfg, level, prio, api)                            \
    struct device sim_dev##n = {"pmw3610", cfg, data};                                             \
    int (*const sim_init##n)(const struct device *) = init;                                        \
    const void *const sim_api##n = api;

/* pm */
enum pm_device_action { PM_DEVICE_ACTION_SUSPEND, PM_DEVICE_ACTION_RESUME };
#define PM_DEVICE_DT_INST_DEFINE(n, fn)                                                            \
    static int (*const sim_pm##n)(const struct device *, enum pm_device_action) = fn;
#define PM_DEVICE_DT_INST_GET(n) NULL

/* spi */
struct spi_dt_spec {
    const struct device *bus;
};
struct spi_buf {
    void *buf;
    size_t len;
};
struct spi_buf_set {
    const struct spi_buf *buffers;
    size_t count;
};
#define SPI_OP_MODE_MASTER 0
#define SPI_WORD_SET(x) 0
#define SPI_MODE_CPOL 0
#define SPI_MODE_CPHA 0
#define SPI_TRANSFER_MSB 0
#define SPI_DT_SPEC_INST_GET(n, mode, delay) {NULL}
static inline bool spi_is_ready_dt(const struct spi_dt_spec *s) { return true; }
int spi_transceive_dt(const struct spi_dt_spec *s, const struct spi_buf_set *tx,
                      const struct spi_buf_set *rx);
int spi_write_dt(const struct spi_dt_spec *s, const struct spi_buf_set *tx);

/* gpio */
struct gpio_callback;
typedef void (*gpio_callback_handler_t)(const struct device *, struct gpio_callback *, uint32_t);
struct gpio_callback {
    gpio_callback_handler_t handler;
    uint32_t pins;
};
struct gpio_dt_spec {
    const struct device *port;
    int pin;
};
#define GPIO_INPUT 0
#define GPIO_INT_LEVEL_ACTIVE 1
#define GPIO_INT_DISABLE 0
#define GPIO_DT_SPEC_INST_GET(n, prop) {NULL, 2}
static inline void gpio_init_callback(struct gpio_callback *cb, gpio_callback_handler_t h,
                                      uint32_t pins) {
    cb->handler = h;
    cb->pins = pins;
}
int gpio_add_callback(const struct device *port, struct gpio_callback *cb);
static inline int gpio_pin_configure_dt(const struct gpio_dt_spec *s, int f) { return 0; }
int gpio_pin_interrupt_configure_dt(const struct gpio_dt_spec *s, int f);

/* sensor */
struct sensor_value {
    int32_t val1;
    int32_t val2;
};
enum sensor_channel { SENSOR_CHAN_ALL = 0 };
enum sensor_attribute { SENSOR_ATTR_SIM = 0 };
struct sensor_driver_api {
    int (*attr_set)(const struct device *, enum sensor_channel, enum sensor_attribute,
                    const struct sensor_value *);
};

/* input */
void input_report(const struct device *d, uint8_t type, uint16_t code, int32_t value, bool sync,
                  k_timeout_t t);

/* zmk events */
typedef struct {
    int unused;
} zmk_event_t;
#define ZMK_LISTENER(name, cb) static int (*const sim_listener_##name)(const zmk_event_t *) = cb;
#define ZMK_SUBSCRIPTION(name, ev)
enum zmk_activity_state { ZMK_ACTIVITY_ACTIVE, ZMK_ACTIVITY_IDLE, ZMK_ACTIVITY_SLEEP };
struct zmk_activity_state_changed {
    enum zmk_activity_state state;
};
static inline struct zmk_activity_state_changed *as_zmk_activity_state_changed(const zmk_event_t *e) {
    return (struct zmk_activity_state_changed *)e;
}
