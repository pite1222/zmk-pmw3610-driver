/*
 * Host simulation of src/pmw3610.c against a modelled PMW3610.
 *
 * Builds the real driver source with stub headers (stubs/), runs its work
 * items on a simulated clock, and models the sensor's registers, a
 * sensor-only reset, SPI faults and motion. Checks cursor direction / CPI
 * after resets, false detections during normal use, the retry budget, and
 * that the driver's mutex is balanced and the IRQ is off during re-init.
 *
 * Model assumptions (not measured on hardware): register writes other than
 * SPI_CLK_ON_REQ and POWER_UP_RESET need the SPI clock on; power-on values of
 * the page-0 config registers are taken from the datasheet's defaults as far as
 * known (and varied in one scenario); RES_STEP resets to 0x86 or 0x06.
 *
 * Usage: make -C tests/host-sim   (prints a PASS/FAIL line per scenario)
 */

#include <stdlib.h>
#include "../../src/pmw3610.c"

int64_t sim_now;
int sim_verbose;

/* ---------- sensor model ---------- */
static struct {
    uint8_t page0[128], page1[128];
    int page;
    bool clk;
    int32_t raw_x, raw_y; /* pending motion, in 1600-CPI counts, sensor frame */
    uint8_t res_default;
    uint8_t def_run_ds, def_rest1_ds, def_rest3_rate;
    bool self_test_fail;
    int spi_fail;       /* next N transfers fail with -EIO */
    bool bus_float;     /* reads return 0xFF, writes lost */
    int drop_res_step;  /* drop the next N RES_STEP writes */
    int resets;         /* power-on resets seen (power-up command or injected) */
    int fail_page0_restore; /* fail the next N "page 1 -> page 0" writes */
    int fail_page1_select;  /* fail the next N "page 0 -> page 1" writes */
    int fail_read_reg;      /* register whose next single read fails (-1 = none) */
} S;

static void sensor_power_on(void) {
    memset(S.page0, 0, sizeof(S.page0));
    memset(S.page1, 0, sizeof(S.page1));
    S.page0[PMW3610_REG_PRODUCT_ID] = PMW3610_PRODUCT_ID;
    S.page0[PMW3610_REG_PERFORMANCE] = 0x00;
    S.page0[PMW3610_REG_RUN_DOWNSHIFT] = S.def_run_ds;
    S.page0[PMW3610_REG_REST1_RATE] = 0x04;
    S.page0[PMW3610_REG_REST1_DOWNSHIFT] = S.def_rest1_ds;
    S.page0[PMW3610_REG_REST2_RATE] = 0x0A;
    S.page0[PMW3610_REG_REST2_DOWNSHIFT] = 0x63;
    S.page0[PMW3610_REG_REST3_RATE] = S.def_rest3_rate;
    S.page1[PMW3610_REG_RES_STEP_PAGE1] = S.res_default;
    S.page = 0;
    S.clk = false;
    S.resets++;
}

static void sensor_write(uint8_t addr, uint8_t val) {
    addr &= 0x7F;
    if (S.bus_float) {
        return;
    }
    if (addr == PMW3610_REG_SPI_CLK_ON_REQ) {
        S.clk = (val == PMW3610_SPI_CLOCK_CMD_ENABLE);
        return;
    }
    if (addr == PMW3610_REG_POWER_UP_RESET && val == PMW3610_POWERUP_CMD_RESET) {
        sensor_power_on();
        return;
    }
    if (!S.clk) {
        return;
    }
    if (addr == 0x7F) {
        S.page = (val == 0xFF);
        return;
    }
    if (S.page == 1 && addr == PMW3610_REG_RES_STEP_PAGE1 && S.drop_res_step > 0) {
        S.drop_res_step--;
        return;
    }
    (S.page ? S.page1 : S.page0)[addr] = val;
}

static void sensor_burst(uint8_t *v, size_t len) {
    uint8_t r = S.page1[PMW3610_REG_RES_STEP_PAGE1];
    int32_t x = S.raw_x, y = S.raw_y;
    if (r & 0x80) {
        int32_t t = x;
        x = y;
        y = t;
    }
    if (r & 0x40) {
        x = -x;
    }
    if (r & 0x20) {
        y = -y;
    }
    int cpi = (r & 0x1F) * 200;
    x = x * cpi / 1600;
    y = y * cpi / 1600;
    memset(v, 0, len);
    v[0] = (S.raw_x || S.raw_y) ? 0x80 : 0;
    v[1] = x & 0xFF;
    v[2] = y & 0xFF;
    v[3] = (((x >> 8) & 0x0F) << 4) | ((y >> 8) & 0x0F);
    v[5] = 0;
    v[6] = 10;
    S.raw_x = S.raw_y = 0;
}

static void sensor_read(uint8_t addr, uint8_t *v, size_t len) {
    if (S.bus_float) {
        /* the sensor still sees the burst read (and clears motion); MISO is lost */
        if (S.page == 0 && addr == PMW3610_REG_MOTION_BURST) {
            S.raw_x = S.raw_y = 0;
        }
        memset(v, 0xFF, len);
        return;
    }
    if (S.page == 0 && addr == PMW3610_REG_MOTION_BURST) {
        sensor_burst(v, len);
        return;
    }
    for (size_t i = 0; i < len; i++) {
        uint8_t a = (addr + i) & 0x7F;
        uint8_t val = (S.page ? S.page1 : S.page0)[a];
        if (S.page == 0 && a == PMW3610_REG_OBSERVATION) {
            val |= S.self_test_fail ? 0x00 : 0x0F;
        }
        v[i] = val;
    }
}

int spi_transceive_dt(const struct spi_dt_spec *s, const struct spi_buf_set *tx,
                      const struct spi_buf_set *rx) {
    if (S.spi_fail > 0) {
        S.spi_fail--;
        return -EIO;
    }
    uint8_t addr = *(uint8_t *)tx->buffers[0].buf;
    if (S.fail_read_reg >= 0 && addr == S.fail_read_reg && S.page == 0) {
        S.fail_read_reg = -1;
        return -EIO;
    }
    sensor_read(addr, rx->buffers[1].buf, rx->buffers[1].len);
    return 0;
}

int spi_write_dt(const struct spi_dt_spec *s, const struct spi_buf_set *tx) {
    if (S.spi_fail > 0) {
        S.spi_fail--;
        return -EIO;
    }
    uint8_t *b = tx->buffers[0].buf;
    if ((b[0] & 0x7F) == 0x7F && b[1] == 0x00 && S.fail_page0_restore > 0) {
        S.fail_page0_restore--;
        return -EIO;
    }
    if ((b[0] & 0x7F) == 0x7F && b[1] == 0xFF && S.fail_page1_select > 0) {
        S.fail_page1_select--;
        return -EIO;
    }
    sensor_write(b[0], b[1]);
    return 0;
}

/* ---------- gpio / input / works ---------- */
static struct gpio_callback *irq_cb;
static bool irq_armed;
static int irq_armed_during_reinit;

int gpio_add_callback(const struct device *port, struct gpio_callback *cb) {
    irq_cb = cb;
    return 0;
}

int gpio_pin_interrupt_configure_dt(const struct gpio_dt_spec *s, int f) {
    irq_armed = (f == GPIO_INT_LEVEL_ACTIVE);
    if (irq_armed && !data0.ready) {
        irq_armed_during_reinit++;
    }
    return 0;
}

static int64_t out_x, out_y;
void input_report(const struct device *d, uint8_t type, uint16_t code, int32_t value, bool sync,
                  k_timeout_t t) {
    if (code == 0) {
        out_x += value;
    } else {
        out_y += value;
    }
}

static struct k_work *works[8];
static int nworks;
void sim_register_work(struct k_work *w) {
    if (!w->registered) {
        w->registered = true;
        works[nworks++] = w;
    }
}

static int lock_errors;
static void run_until(int64_t t) {
    for (int guard = 0;; guard++) {
        if (guard > 100000) {
            printf("  FAIL harness: livelock at t=%lld\n", (long long)sim_now);
            exit(2);
        }
        if (irq_armed && (S.raw_x || S.raw_y) && irq_cb) {
            irq_cb->handler(NULL, irq_cb, BIT(2));
        }
        struct k_work *next = NULL;
        for (int i = 0; i < nworks; i++) {
            if (works[i]->pending && works[i]->due <= t && (!next || works[i]->due < next->due)) {
                next = works[i];
            }
        }
        if (!next) {
            break;
        }
        if (next->due > sim_now) {
            sim_now = next->due;
        }
        next->pending = false;
        next->handler(next);
        if (data0.lock.count != 0) {
            lock_errors++;
            data0.lock.count = 0;
        }
    }
    if (t > sim_now) {
        sim_now = t;
    }
}

/* ---------- recovery hook (strong definition in hook.c) ---------- */
extern int ev_count[3];
extern int ev_last_trigger;

/* ---------- helpers ---------- */
static const zmk_event_t *as_event(void *p) { return (const zmk_event_t *)p; }

static void usb_event(void) { sim_listener_zmk_pmw3610_usb_checker(as_event(&(int){0})); }

static void activity(enum zmk_activity_state st) {
    struct zmk_activity_state_changed ev = {.state = st};
    sim_listener_zmk_pmw3610_idle_sleeper(as_event(&ev));
}

static int studio_cpi(uint32_t cpi) {
    struct sensor_value v = {.val1 = (int32_t)cpi};
    return pmw3610_alt_attr_set(&sim_dev0, SENSOR_CHAN_ALL, (enum sensor_attribute)PMW3610_ALT_ATTR_CPI, &v);
}

/* Physical ball motion -> sensor frame. The sensor sits so that the shipped
 * RES_STEP (INV_X via CONFIG_PMW3610_ALT_INVERT_X) gives right = +X, down = +Y. */
static void roll(int px, int py, int ms) {
    for (int i = 0; i < ms / 10; i++) {
        S.raw_x += -px;
        S.raw_y += py;
        run_until(sim_now + 10);
    }
}

/* Roll right for 200 ms and return the HID output (16 counts / 10 ms at 1600 CPI). */
static void probe(const char *dir, int64_t *x, int64_t *y) {
    int px = 0, py = 0;
    if (!strcmp(dir, "right")) px = 16;
    if (!strcmp(dir, "down")) py = 16;
    out_x = out_y = 0;
    roll(px, py, 200);
    run_until(sim_now + 20);
    *x = out_x;
    *y = out_y;
}

static int failures;
static void expect(bool ok, const char *scenario, const char *what) {
    printf("  %s %s: %s\n", ok ? "PASS" : "FAIL", scenario, what);
    if (!ok) {
        failures++;
    }
}

/* right -> +X only, down -> +Y only, with magnitude for `cpi` (320 counts at 1600). */
static bool direction_ok(int cpi) {
    int64_t x, y, x2, y2;
    probe("right", &x, &y);
    probe("down", &x2, &y2);
    int64_t want = 320LL * cpi / 1600;
    bool ok = x == want && y == 0 && x2 == 0 && y2 == want;
    if (!ok || sim_verbose) {
        printf("      right->(%lld,%lld) down->(%lld,%lld) want %lld\n", (long long)x,
               (long long)y, (long long)x2, (long long)y2, (long long)want);
    }
    return ok;
}

static void boot(uint8_t res_default) {
    memset(&S, 0, sizeof(S));
    S.res_default = res_default;
    S.def_run_ds = 0x04;
    S.def_rest1_ds = 0x0F;
    S.def_rest3_rate = 0x32;
    S.fail_read_reg = -1;
    sensor_power_on();
    memset(&data0, 0, sizeof(data0));
    for (int i = 0; i < nworks; i++) {
        works[i]->registered = false;
    }
    nworks = 0;
    irq_armed = false;
    irq_armed_during_reinit = 0;
    lock_errors = 0;
    memset(ev_count, 0, sizeof(ev_count));
    ev_last_trigger = -1;
    sim_now = 1;
    sim_init0(&sim_dev0);
}

static int ev_total(void) { return ev_count[0] + ev_count[1] + ev_count[2]; }

/* ---------- scenarios ---------- */
static void sc_boot_and_studio_cpi_before_ready(void) {
    const char *n = "boot";
    boot(0x86);
    /* settings_load() runs before the ~260 ms async init finishes */
    run_until(50);
    expect(!data0.ready && studio_cpi(1200) == 0, n, "Studio CPI before ready is accepted");
    run_until(1000);
    expect(data0.ready && data0.baseline_mask == 0x7 && data0.res_step_verified, n,
           "init done, baseline captured, RES_STEP verified");
    expect(S.page1[PMW3610_REG_RES_STEP_PAGE1] == (0x40 | 6), n,
           "RES_STEP = INV_X | 1200 CPI (deferred Studio CPI applied)");
    expect(direction_ok(1200), n, "right->right, down->down at 1200 CPI");
    expect(ev_total() == 0 && lock_errors == 0, n, "no recovery events, mutex balanced");
}

static void sc_no_false_detection(void) {
    const char *n = "normal use";
    boot(0x86);
    run_until(1000);
    studio_cpi(2000);
    int resets = S.resets;
    for (int round = 0; round < 30; round++) {
        roll(5 + round, -3, 1500);
        activity(ZMK_ACTIVITY_IDLE);
        run_until(sim_now + 3000);
        activity(ZMK_ACTIVITY_ACTIVE);
        usb_event();
        run_until(sim_now + 2500);
        studio_cpi(round % 2 ? 1600 : 2400);
    }
    studio_cpi(2000);
    expect(S.resets == resets && ev_total() == 0, n,
           "30 rounds of motion / idle / wake / USB events / CPI changes: no re-init");
    expect(direction_ok(2000), n, "direction and CPI intact");
    expect(lock_errors == 0, n, "mutex balanced");
}

static void sc_reset_then_usb(uint8_t res_default) {
    char n[64];
    snprintf(n, sizeof(n), "reset 0x%02x + USB", res_default);
    boot(res_default);
    run_until(1000);
    studio_cpi(1200);
    expect(direction_ok(1200), n, "before reset: correct");
    activity(ZMK_ACTIVITY_IDLE);
    sensor_power_on(); /* supply glitch while the ball is still */
    usb_event();
    run_until(sim_now + 290);
    expect(data0.ready && ev_total() == 0, n, "nothing happens before the 300 ms delay");
    run_until(sim_now + 20);
    expect(!data0.ready && data0.recovering, n, "USB check found it and started re-init");
    run_until(sim_now + 1000);
    expect(ev_count[PMW3610_ALT_RECOVERY_RESET] == 1 &&
               ev_last_trigger == PMW3610_ALT_TRIGGER_USB,
           n, "one RESET event, trigger USB");
    expect(S.page0[PMW3610_REG_PERFORMANCE] == 0x00, n,
           "force-awake stays released while idle (perf state re-applied)");
    activity(ZMK_ACTIVITY_ACTIVE);
    run_until(sim_now + 50);
    expect(direction_ok(1200), n, "after re-init: direction and Studio CPI 1200 back");
    expect(irq_armed_during_reinit == 0 && lock_errors == 0, n,
           "IRQ never armed during re-init, mutex balanced");
    run_until(sim_now + 5000);
    expect(ev_total() == 1, n, "follow-up check does not fire again");
}

static void sc_reset_during_motion(void) {
    const char *n = "reset mid-motion";
    boot(0x86);
    run_until(1000);
    roll(10, 0, 1500);
    sensor_power_on();
    out_x = out_y = 0;
    roll(16, 0, 1200); /* keeps rolling right; no USB event */
    expect(ev_count[PMW3610_ALT_RECOVERY_RESET] == 1 &&
               ev_last_trigger == PMW3610_ALT_TRIGGER_MOTION,
           n, "detected by the motion-path check");
    /* Rotated output is bounded by the 1 s check interval. */
    printf("      output while rolling right: X=%lld Y=%lld (Y<0 is the rotated part)\n",
           (long long)out_x, (long long)out_y);
    expect(direction_ok(1600), n, "after re-init: correct at 1600 CPI");
}

static void sc_res_step_only(void) {
    const char *n = "RES_STEP only";
    boot(0x86);
    run_until(1000);
    /* page-0 config registers intact, RES_STEP alone back at 0x86 */
    S.clk = true;
    S.page = 1;
    sensor_write(PMW3610_REG_RES_STEP_PAGE1, 0x86);
    S.page = 0;
    S.clk = false;
    roll(10, 0, 3000);
    expect(ev_total() == 0, n, "motion-path check (page 0 only) does not see it");
    usb_event();
    run_until(sim_now + 400);
    run_until(sim_now + 1000);
    expect(ev_count[PMW3610_ALT_RECOVERY_RES_STEP] == 1, n, "USB check reads RES_STEP: event");
    expect(direction_ok(1600), n, "direction restored");
}

static void sc_defaults_match_one(void) {
    const char *n = "defaults overlap";
    boot(0x86);
    /* power-on values equal two of the three configured registers */
    S.def_run_ds = 0x66;
    S.def_rest1_ds = 0xBB;
    run_until(1000);
    roll(10, 0, 1500);
    sensor_power_on();
    roll(10, 0, 2500);
    expect(ev_count[PMW3610_ALT_RECOVERY_RES_STEP] == 1, n,
           "one changed register -> RES_STEP read -> re-init");
    expect(direction_ok(1600), n, "direction restored");
}

static void sc_bus_faults(void) {
    const char *n = "SPI faults";
    boot(0x86);
    run_until(1000);
    int resets = S.resets;
    S.bus_float = true; /* MISO floating high, writes lost */
    roll(10, 0, 3000);
    usb_event();
    run_until(sim_now + 3000);
    S.bus_float = false;
    expect(S.resets == resets && ev_total() == 0 && data0.ready, n,
           "floating bus (0xFF reads): treated as comm error, no re-init");
    for (int i = 0; i < 20; i++) {
        S.spi_fail = 1 + (i % 3);
        usb_event();
        run_until(sim_now + 2000);
    }
    expect(S.resets == resets && ev_total() == 0, n, "transient SPI errors: no re-init");
    expect(direction_ok(1600), n, "still correct afterwards");
}

static void sc_budget(void) {
    const char *n = "repeated resets";
    boot(0x86);
    run_until(1000);
    for (int i = 0; i < 6; i++) {
        sensor_power_on();
        roll(10, 0, 1500);
    }
    expect(ev_count[PMW3610_ALT_RECOVERY_RESET] == 3 && ev_count[PMW3610_ALT_RECOVERY_FAILED] == 1,
           n, "3 re-inits within a minute, then FAILED once and checks pause");
    int resets = S.resets;
    roll(10, 0, 5000);
    expect(S.resets == resets && ev_count[PMW3610_ALT_RECOVERY_FAILED] == 1, n,
           "paused: no more re-inits or blinks");
    sim_now += 61000;
    usb_event();
    run_until(sim_now + 2000);
    expect(ev_count[PMW3610_ALT_RECOVERY_RESET] == 4, n, "USB event after a minute re-enables");
    expect(direction_ok(1600), n, "direction restored");
}

static void sc_reinit_fails(void) {
    const char *n = "re-init fails";
    boot(0x86);
    run_until(1000);
    sensor_power_on();
    S.self_test_fail = true;
    usb_event();
    run_until(sim_now + 5000);
    expect(ev_count[PMW3610_ALT_RECOVERY_FAILED] == 1 && !data0.ready && !irq_armed, n,
           "3 attempts, FAILED, IRQ stays off");
    S.self_test_fail = false;
    usb_event();
    run_until(sim_now + 3000);
    expect(data0.ready && direction_ok(1600), n, "a USB event after the fault clears retries");
}

static void sc_init_write_lost(void) {
    const char *n = "boot write lost";
    boot(0x86);
    S.drop_res_step = 1; /* first RES_STEP write at boot is lost */
    run_until(1000);
    expect(ev_count[PMW3610_ALT_RECOVERY_RES_STEP] == 1 &&
               ev_last_trigger == PMW3610_ALT_TRIGGER_INIT && data0.res_step_verified,
           n, "read-back catches it, rewrites, RES_STEP event (trigger INIT)");
    expect(direction_ok(1600), n, "direction correct");
}

static void sc_suspend_during_reinit(void) {
    const char *n = "suspend mid re-init";
    boot(0x86);
    run_until(1000);
    sensor_power_on();
    usb_event();
    run_until(sim_now + 320);
    expect(data0.recovering, n, "re-init running");
    sim_pm0(&sim_dev0, PM_DEVICE_ACTION_SUSPEND);
    run_until(sim_now + 2000);
    expect(!irq_armed && !data0.ready, n, "suspended: IRQ off, init paused");
    sim_pm0(&sim_dev0, PM_DEVICE_ACTION_RESUME);
    run_until(sim_now + 1000);
    expect(data0.ready && irq_armed && ev_count[PMW3610_ALT_RECOVERY_RESET] == 1, n,
           "resume finishes the re-init");
    expect(direction_ok(1600), n, "direction restored");
}

static void sc_cpi_during_reinit(void) {
    const char *n = "CPI mid re-init";
    boot(0x86);
    run_until(1000);
    sensor_power_on();
    usb_event();
    run_until(sim_now + 320);
    expect(studio_cpi(800) == 0, n, "Studio CPI during re-init accepted");
    run_until(sim_now + 1000);
    expect(direction_ok(800), n, "applied when re-init finishes");
}


/* Codex review 2026-12-02, finding 1 */
static void sc_page_restore_fails(void) {
    const char *n = "page restore fails";
    boot(0x86);
    run_until(1000);
    S.fail_page0_restore = 1;
    usb_event();
    run_until(sim_now + 2000);
    expect(S.page == 0, n, "sensor left on page 0 after a failed restore write");
    expect(direction_ok(1600), n, "tracking keeps working");
    sensor_power_on();
    usb_event();
    run_until(sim_now + 2000);
    expect(ev_count[PMW3610_ALT_RECOVERY_RESET] == 1, n, "later resets still detected");
}

/* finding 2 */
static void sc_baseline_read_fails(void) {
    const char *n = "baseline read fails";
    boot(0x86);
    S.fail_read_reg = PMW3610_REG_RUN_DOWNSHIFT; /* first read of it = the baseline read */
    run_until(1000);
    sensor_power_on();
    usb_event();
    run_until(sim_now + 2000);
    expect(ev_count[PMW3610_ALT_RECOVERY_RESET] == 1, n, "reset still detected");
    expect(direction_ok(1600), n, "direction restored");
}

static void sc_res_step_unverified(void) {
    const char *n = "RES_STEP writes lost";
    boot(0x86);
    S.drop_res_step = 2; /* boot write and its rewrite both lost */
    run_until(1000);
    usb_event();
    run_until(sim_now + 2000);
    expect(direction_ok(1600), n, "USB check repairs the orientation");
}

/* finding 3 */
static void sc_sleep_after_failed_step(void) {
    const char *n = "soft-off mid re-init";
    boot(0x86);
    run_until(1000);
    sensor_power_on();
    usb_event();
    run_until(sim_now + 300 + 10 + 200 + 50 - 1); /* just before the configure step */
    S.fail_page1_select = 1;                      /* CPI write fails after PERFORMANCE */
    run_until(sim_now + 5);
    expect(!data0.ready && (S.page0[PMW3610_REG_PERFORMANCE] & 0xF0) == 0xF0, n,
           "configure failed after force-awake was set");
    activity(ZMK_ACTIVITY_SLEEP);
    sim_pm0(&sim_dev0, PM_DEVICE_ACTION_SUSPEND);
    expect((S.page0[PMW3610_REG_PERFORMANCE] & 0xF0) == 0, n,
           "force-awake released before soft-off");
}

/* finding 4 */
static void sc_cpi_after_terminal_failure(void) {
    const char *n = "CPI after failed init";
    boot(0x86);
    run_until(1000);
    sensor_power_on();
    S.self_test_fail = true;
    usb_event();
    run_until(sim_now + 5000);
    S.self_test_fail = false;
    expect(studio_cpi(800) != 0, n, "Studio CPI reports failure while init is dead");
    usb_event();
    run_until(sim_now + 3000);
    expect(data0.ready, n, "a USB event retries the init");
    expect(direction_ok(1600), n, "previous CPI kept");
}

/* Codex follow-up review, finding 1 */
static void sc_sleep_with_page_unknown(void) {
    const char *n = "soft-off, page stuck";
    boot(0x86);
    run_until(1000);
    S.fail_page0_restore = 3;
    usb_event();
    run_until(sim_now + 310);
    expect(data0.page_unknown, n, "all page-0 restore attempts failed");
    activity(ZMK_ACTIVITY_SLEEP);
    sim_pm0(&sim_dev0, PM_DEVICE_ACTION_SUSPEND);
    expect(S.page == 0 && (S.page0[PMW3610_REG_PERFORMANCE] & 0xF0) == 0, n,
           "force-awake released before soft-off");
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IONBF, 0);
    sim_verbose = argc > 1;
    sc_boot_and_studio_cpi_before_ready();
    sc_no_false_detection();
    sc_reset_then_usb(0x86);
    sc_reset_then_usb(0x06);
    sc_reset_during_motion();
    sc_res_step_only();
    sc_defaults_match_one();
    sc_bus_faults();
    sc_budget();
    sc_reinit_fails();
    sc_init_write_lost();
    sc_suspend_during_reinit();
    sc_cpi_during_reinit();
    sc_page_restore_fails();
    sc_baseline_read_fails();
    sc_res_step_unverified();
    sc_sleep_after_failed_step();
    sc_cpi_after_terminal_failure();
    sc_sleep_with_page_unknown();
    printf("%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures,
           failures == 1 ? "" : "s");
    return failures != 0;
}
