/* elib_pid_inc.c - internal incremental-form PID ops */
#include "elib_pid_internal.h"

static int incremental_validate(const elib_pid_config_t *cfg)
{
    if (cfg == NULL || cfg->mode != ELIB_PID_MODE_INCREMENTAL) {
        return 0;
    }
    if (!elib_pid_config_common_valid(cfg)) {
        return 0;
    }
    if (cfg->delta_min > cfg->delta_max) {
        return 0;
    }
    if (cfg->delta_min == (elib_pid_val_t)0 &&
        cfg->delta_max == (elib_pid_val_t)0) {
        return 0;
    }
    return 1;
}

static void incremental_reset(elib_pid_t *pid)
{
    pid->integral = (elib_pid_val_t)0;
    pid->prev_error = (elib_pid_val_t)0;
    pid->prev2_error = (elib_pid_val_t)0;
    pid->prev_measurement = (elib_pid_val_t)0;
    pid->prev2_measurement = (elib_pid_val_t)0;
    pid->prev_output = (elib_pid_val_t)0;
    pid->first_step = 1u;
}

static elib_pid_err_t incremental_step(elib_pid_t *pid,
                                       elib_pid_val_t setpoint,
                                       elib_pid_val_t measurement,
                                       elib_pid_val_t *output)
{
    const elib_pid_config_t *p = &pid->cfg;
    elib_pid_val_t error = elib_pid_dead_zone(setpoint - measurement,
                                              p->dead_zone);
    elib_pid_val_t delta = (elib_pid_val_t)0;
    elib_pid_val_t result;

    if (p->kp != (elib_pid_val_t)0) {
        delta += p->kp * (error - pid->prev_error);
    }
    if (p->ki != (elib_pid_val_t)0) {
        delta += p->ki * error * p->dt;
    }
    if (p->kd != (elib_pid_val_t)0 && pid->first_step == 0u) {
        elib_pid_val_t raw_d;

        if (p->d_on_meas != 0u) {
            raw_d = ((elib_pid_val_t)2 * pid->prev_measurement
                     - measurement - pid->prev2_measurement) / p->dt;
        } else {
            raw_d = (error - (elib_pid_val_t)2 * pid->prev_error
                     + pid->prev2_error) / p->dt;
        }
        if (p->d_filter_fn != NULL) {
            raw_d = p->d_filter_fn(raw_d, p->dt, p->d_filter_ctx);
        }
        delta += p->kd * raw_d;
    }

    delta = elib_pid_clamp(delta, p->delta_min, p->delta_max);
    result = pid->prev_output + delta;
    result = elib_pid_clamp(result, p->out_min, p->out_max);

    pid->prev2_error = pid->prev_error;
    pid->prev_error = error;
    pid->prev_output = result;
    pid->prev2_measurement = pid->prev_measurement;
    pid->prev_measurement = measurement;
    pid->first_step = 0u;

    *output = result;
    return ELIB_PID_OK;
}

const elib_pid_ops_t elib_pid_inc_ops = {
    incremental_validate,
    incremental_reset,
    incremental_step
};
