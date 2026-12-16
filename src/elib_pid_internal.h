/* elib_pid_internal.h - internal algorithm ops and tree helpers */
#ifndef ELIB_PID_INTERNAL_H
#define ELIB_PID_INTERNAL_H

#include "elib_pid.h"

#define ELIB_PID_MAGIC 0x50494434u /* "PID4" */

typedef struct elib_pid_ops {
    int (*validate)(const elib_pid_config_t *cfg);
    void (*reset)(elib_pid_t *pid);
    elib_pid_err_t (*step)(elib_pid_t *pid,
                           elib_pid_val_t setpoint,
                           elib_pid_val_t measurement,
                           elib_pid_val_t *output);
} elib_pid_ops_t;

extern const elib_pid_ops_t elib_pid_pos_ops;
extern const elib_pid_ops_t elib_pid_inc_ops;

static inline int elib_pid_config_common_valid(const elib_pid_config_t *cfg)
{
    if (cfg == NULL) {
        return 0;
    }
    if (cfg->dt <= (elib_pid_val_t)0) {
        return 0;
    }
    if (cfg->out_min >= cfg->out_max) {
        return 0;
    }
    if (cfg->dead_zone < (elib_pid_val_t)0) {
        return 0;
    }
    if ((uint8_t)(cfg->anti_windup & (uint8_t)~ELIB_PID_AW_MASK) != 0u) {
        return 0;
    }
    return 1;
}

static inline elib_pid_val_t elib_pid_clamp(elib_pid_val_t value,
                                            elib_pid_val_t min_value,
                                            elib_pid_val_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static inline elib_pid_val_t elib_pid_dead_zone(elib_pid_val_t error,
                                                elib_pid_val_t dead_zone)
{
    if (error > dead_zone || error < -dead_zone) {
        return error;
    }
    return (elib_pid_val_t)0;
}

/* Tree helpers operate on already-initialized objects. */
void elib_pid_tree_attach(elib_pid_t *parent, elib_pid_t *child);
void elib_pid_tree_detach(elib_pid_t *pid);
void elib_pid_tree_clear_children(elib_pid_t *pid);

#endif /* ELIB_PID_INTERNAL_H */
