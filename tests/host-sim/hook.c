/* Strong override of the driver's weak pmw3610_alt_recovery_notify(). */
#include <stdint.h>
#include <stdio.h>

extern int64_t sim_now;
extern int sim_verbose;
int ev_count[3];
int ev_last_trigger = -1;

void pmw3610_alt_recovery_notify(int event, int trigger) {
    ev_count[event]++;
    ev_last_trigger = trigger;
    if (sim_verbose) {
        printf("      [%6lld EVT] event %d trigger %d\n", (long long)sim_now, event, trigger);
    }
}
