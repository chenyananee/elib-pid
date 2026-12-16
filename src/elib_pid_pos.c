/* elib_pid_pos.c - internal position-form PID ops */
#include "elib_pid_internal.h"

static int position_validate(const elib_pid_config_t *cfg)
{
    if (cfg == NULL || cfg->mode != ELIB_PID_MODE_POSITION) {
        return 0;
    }
    if (!elib_pid_config_common_valid(cfg)) {
        return 0;
    }
    if (cfg->integral_min >= cfg->integral_max) {
        return 0;
    }
    if (cfg->integral_sep_threshold < (elib_pid_val_t)0) {
        return 0;
    }
    return 1;
}

static void position_reset(elib_pid_t *pid)
{
    pid->integral = (elib_pid_val_t)0;
    pid->prev_error = (elib_pid_val_t)0;
    pid->prev2_error = (elib_pid_val_t)0;
    pid->prev_measurement = (elib_pid_val_t)0;
    pid->prev2_measurement = (elib_pid_val_t)0;
    pid->prev_output = (elib_pid_val_t)0;
    pid->first_step = 1u;
}

static elib_pid_err_t position_step(elib_pid_t *pid,
                                    elib_pid_val_t setpoint,
                                    elib_pid_val_t measurement,
                                    elib_pid_val_t *output)
{
    const elib_pid_config_t *p = &pid->cfg;
    elib_pid_val_t error = elib_pid_dead_zone(setpoint - measurement,
                                              p->dead_zone);
    elib_pid_val_t integral_prev = pid->integral;
    elib_pid_val_t derivative = (elib_pid_val_t)0;
    elib_pid_val_t result = (elib_pid_val_t)0;

    if (p->ki != (elib_pid_val_t)0) {
        int integrate = 1;

        if (p->integral_sep_threshold > (elib_pid_val_t)0 &&
            (error > p->integral_sep_threshold ||
             error < -p->integral_sep_threshold)) {
            integrate = 0;
        }
        if (integrate) {
            pid->integral += error * p->dt;
        }
        if ((p->anti_windup & ELIB_PID_AW_CLAMP) != 0u) {
            pid->integral = elib_pid_clamp(pid->integral,
                                           p->integral_min,
                                           p->integral_max);
        }
    }

    if (p->kd != (elib_pid_val_t)0 && pid->first_step == 0u) {
        elib_pid_val_t raw_d;

        if (p->d_on_meas != 0u) {
            raw_d = (pid->prev_measurement - measurement) / p->dt;
        } else {
            raw_d = (error - pid->prev_error) / p->dt;
        }
        if (p->d_filter_fn != NULL) {
            raw_d = p->d_filter_fn(raw_d, p->dt, p->d_filter_ctx);
        }
        derivative = p->kd * raw_d;
    }

    if (p->kp != (elib_pid_val_t)0) {
        result += p->kp * error;
    }
    if (p->kd != (elib_pid_val_t)0) {
        result += derivative;
    }
    if (p->ki != (elib_pid_val_t)0) {
        result += p->ki * pid->integral;
        if ((p->anti_windup & ELIB_PID_AW_CONDITION) != 0u) {
            elib_pid_val_t clamped = elib_pid_clamp(result,
                                                    p->out_min,
                                                    p->out_max);

            if (result != clamped) {
                pid->integral = integral_prev;
                result = clamped;
            }
        }
    }

    result = elib_pid_clamp(result, p->out_min, p->out_max);

    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->first_step = 0u;
    *output = result;
    return ELIB_PID_OK;
}

const elib_pid_ops_t elib_pid_pos_ops = {
    position_validate,
    position_reset,
    position_step
};
