/* elib_pid.c - unified PID node: position/incremental math and output source */
#include "elib_pid.h"

#include <string.h>

static elib_pid_val_t clamp_value(elib_pid_val_t value,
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

static elib_pid_val_t dead_zone_value(elib_pid_val_t error,
                                      elib_pid_val_t dead_zone)
{
    if (error > dead_zone || error < -dead_zone) {
        return error;
    }
    return (elib_pid_val_t)0;
}

static int8_t saturation_sign(elib_pid_val_t value,
                              elib_pid_val_t min_value,
                              elib_pid_val_t max_value)
{
    if (value > max_value) {
        return (int8_t)1;
    }
    if (value < min_value) {
        return (int8_t)-1;
    }
    return (int8_t)0;
}

/* Common checks plus the mode-specific checks. Fields of the inactive mode
 * are ignored so a position config may leave delta_zeroed and vice versa. */
static int configuration_valid(const elib_pid_config_t *cfg)
{
    if (cfg == NULL) {
        return 0;
    }
    if (cfg->mode != ELIB_PID_MODE_POSITION &&
        cfg->mode != ELIB_PID_MODE_INCREMENTAL) {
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

    if (cfg->mode == ELIB_PID_MODE_POSITION) {
        if (cfg->integral_min >= cfg->integral_max) {
            return 0;
        }
        if (cfg->integral_sep_threshold < (elib_pid_val_t)0) {
            return 0;
        }
    } else {
        if (cfg->delta_min > cfg->delta_max) {
            return 0;
        }
        if (cfg->delta_min == (elib_pid_val_t)0 &&
            cfg->delta_max == (elib_pid_val_t)0) {
            return 0;
        }
    }

    return 1;
}

static void position_step(elib_pid_t *pid,
                          elib_pid_val_t setpoint,
                          elib_pid_val_t measurement,
                          elib_pid_val_t *output,
                          int8_t *saturated)
{
    const elib_pid_config_t *p = &pid->cfg;
    elib_pid_val_t error = dead_zone_value(setpoint - measurement,
                                           p->dead_zone);
    elib_pid_val_t integral_prev = pid->integral;
    elib_pid_val_t derivative = (elib_pid_val_t)0;
    elib_pid_val_t raw;
    elib_pid_val_t unclamped;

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
            pid->integral = clamp_value(pid->integral,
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

    raw = (elib_pid_val_t)0;
    if (p->kp != (elib_pid_val_t)0) {
        raw += p->kp * error;
    }
    if (p->kd != (elib_pid_val_t)0) {
        raw += derivative;
    }
    unclamped = raw;

    if (p->ki != (elib_pid_val_t)0) {
        elib_pid_val_t with_integral = raw + p->ki * pid->integral;

        unclamped = with_integral;
        if ((p->anti_windup & ELIB_PID_AW_CONDITION) != 0u) {
            elib_pid_val_t clamped = clamp_value(with_integral,
                                                 p->out_min,
                                                 p->out_max);

            if (with_integral != clamped) {
                pid->integral = integral_prev;
                with_integral = clamped;
            }
        }
        raw = with_integral;
    }

    *saturated = saturation_sign(unclamped, p->out_min, p->out_max);
    raw = clamp_value(raw, p->out_min, p->out_max);

    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->first_step = 0u;
    *output = raw;
}

static void incremental_step(elib_pid_t *pid,
                             elib_pid_val_t setpoint,
                             elib_pid_val_t measurement,
                             elib_pid_val_t *output,
                             int8_t *saturated)
{
    const elib_pid_config_t *p = &pid->cfg;
    elib_pid_val_t error = dead_zone_value(setpoint - measurement,
                                           p->dead_zone);
    elib_pid_val_t delta = (elib_pid_val_t)0;
    elib_pid_val_t unclamped;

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

    delta = clamp_value(delta, p->delta_min, p->delta_max);
    unclamped = pid->prev_output + delta;

    *saturated = saturation_sign(unclamped, p->out_min, p->out_max);
    unclamped = clamp_value(unclamped, p->out_min, p->out_max);

    pid->prev2_error = pid->prev_error;
    pid->prev_error = error;
    pid->prev_output = unclamped;
    pid->prev2_measurement = pid->prev_measurement;
    pid->prev_measurement = measurement;
    pid->first_step = 0u;
    *output = unclamped;
}

static elib_pid_err_t pid_node_compute(elib_ctrl_node_t *node,
                                       elib_pid_val_t setpoint,
                                       elib_pid_val_t measurement,
                                       elib_pid_val_t *output)
{
    elib_pid_t *pid = (elib_pid_t *)node->ctx;
    int8_t saturated = (int8_t)0;
    elib_pid_val_t value;

    if (pid == NULL || pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    if (pid->source == ELIB_PID_OUTPUT_FEEDFORWARD) {
        value = pid->feedforward;
        node->saturated = saturation_sign(value,
                                          pid->cfg.out_min,
                                          pid->cfg.out_max);
        *output = clamp_value(value, pid->cfg.out_min, pid->cfg.out_max);
        return ELIB_PID_OK;
    }

    if (pid->cfg.mode == ELIB_PID_MODE_POSITION) {
        position_step(pid, setpoint, measurement, &value, &saturated);
    } else if (pid->cfg.mode == ELIB_PID_MODE_INCREMENTAL) {
        incremental_step(pid, setpoint, measurement, &value, &saturated);
    } else {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    node->saturated = saturated;
    *output = value;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_init(elib_pid_t *pid, const elib_pid_config_t *cfg)
{
    elib_pid_err_t rc;

    if (pid == NULL || cfg == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!configuration_valid(cfg)) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    (void)memset(pid, 0, sizeof(*pid));
    rc = elib_ctrl_init(&pid->node, pid_node_compute, pid);
    if (rc != ELIB_PID_OK) {
        return rc;
    }

    pid->cfg = *cfg;
    pid->initialized = 1u;
    pid->first_step = 1u;
    pid->source = ELIB_PID_OUTPUT_PID;
    return ELIB_PID_OK;
}

void elib_pid_deinit(elib_pid_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->initialized = 0u;
    pid->node.has_output = 0u;
    pid->node.saturated = (int8_t)0;
}

elib_pid_err_t elib_pid_reset(elib_pid_t *pid)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->integral = (elib_pid_val_t)0;
    pid->prev_error = (elib_pid_val_t)0;
    pid->prev2_error = (elib_pid_val_t)0;
    pid->prev_measurement = (elib_pid_val_t)0;
    pid->prev2_measurement = (elib_pid_val_t)0;
    pid->prev_output = (elib_pid_val_t)0;
    pid->first_step = 1u;
    pid->node.has_output = 0u;
    pid->node.saturated = (int8_t)0;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_config(elib_pid_t *pid,
                                   const elib_pid_config_t *cfg)
{
    if (pid == NULL || cfg == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (!configuration_valid(cfg) || cfg->mode != pid->cfg.mode) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    pid->cfg = *cfg;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_gains(elib_pid_t *pid,
                                  elib_pid_val_t kp,
                                  elib_pid_val_t ki,
                                  elib_pid_val_t kd)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->cfg.kp = kp;
    pid->cfg.ki = ki;
    pid->cfg.kd = kd;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_feedforward(elib_pid_t *pid,
                                        elib_pid_val_t feedforward)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->feedforward = feedforward;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_output_source(elib_pid_t *pid,
                                          elib_pid_output_source_t source)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (source != ELIB_PID_OUTPUT_PID &&
        source != ELIB_PID_OUTPUT_FEEDFORWARD) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    if (source != pid->source) {
        pid->source = source;
        pid->node.requires_parent =
            (source == ELIB_PID_OUTPUT_FEEDFORWARD) ? 0u : 1u;
        pid->node.has_output = 0u;
        pid->node.saturated = (int8_t)0;
    }

    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_compute(elib_pid_t *pid,
                                elib_pid_val_t measurement,
                                elib_pid_val_t *output)
{
    if (pid == NULL || output == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (pid->initialized == 0u) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    return elib_ctrl_compute(&pid->node, measurement, output);
}

elib_pid_err_t elib_pid_set_setpoint(elib_pid_t *pid, elib_pid_val_t sp)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    return elib_ctrl_set_setpoint(&pid->node, sp);
}

elib_pid_err_t elib_pid_attach(elib_pid_t *parent, elib_pid_t *child)
{
    if (parent == NULL || child == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    return elib_ctrl_attach(&parent->node, &child->node);
}

elib_pid_err_t elib_pid_detach(elib_pid_t *pid)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    return elib_ctrl_detach(&pid->node);
}

elib_pid_err_t elib_pid_splice_out(elib_pid_t *pid)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    return elib_ctrl_splice_out(&pid->node);
}
