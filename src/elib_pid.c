/* elib_pid.c - object layer: lifecycle, hooks, tree relations, compute flow */
#include "elib_pid_internal.h"

#include <string.h>

static const elib_pid_ops_t *ops_for_mode(elib_pid_mode_t mode)
{
    if (mode == ELIB_PID_MODE_POSITION) {
        return &elib_pid_pos_ops;
    }
    if (mode == ELIB_PID_MODE_INCREMENTAL) {
        return &elib_pid_inc_ops;
    }
    return NULL;
}

static int pid_is_initialized(const elib_pid_t *pid)
{
    return pid != NULL && pid->magic == ELIB_PID_MAGIC &&
           pid->initialized != 0u;
}

static elib_pid_val_t effective_setpoint(const elib_pid_t *pid)
{
    if (pid->parent != NULL) {
        return pid->parent->last_output;
    }
    return pid->setpoint;
}

elib_pid_err_t elib_pid_init(elib_pid_t *pid,
                             const elib_pid_config_t *cfg,
                             elib_pid_t *parent)
{
    const elib_pid_ops_t *ops;
    elib_pid_config_t cfg_copy;

    if (pid == NULL || cfg == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    ops = ops_for_mode(cfg->mode);
    if (ops == NULL || !ops->validate(cfg)) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    if (parent != NULL) {
        if (parent == pid) {
            return ELIB_PID_ERR_INVALID_PARAM;
        }
        if (!pid_is_initialized(parent)) {
            return ELIB_PID_ERR_NOT_INITIALIZED;
        }
    }

    cfg_copy = *cfg;

    if (pid->magic == ELIB_PID_MAGIC) {
        elib_pid_tree_clear_children(pid);
        elib_pid_tree_detach(pid);
    }

    (void)memset(pid, 0, sizeof(*pid));
    pid->magic = ELIB_PID_MAGIC;
    pid->initialized = 1u;
    pid->cfg = cfg_copy;
    pid->ops = ops;
    pid->source = ELIB_PID_OUTPUT_PID;
    ops->reset(pid);

    if (parent != NULL) {
        elib_pid_tree_attach(parent, pid);
    }
    return ELIB_PID_OK;
}

void elib_pid_deinit(elib_pid_t *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->initialized = 0u;
    pid->has_output = 0u;
}

elib_pid_err_t elib_pid_reset(elib_pid_t *pid)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid) || pid->ops == NULL ||
        pid->ops->reset == NULL) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->ops->reset(pid);
    pid->setpoint = (elib_pid_val_t)0;
    pid->last_output = (elib_pid_val_t)0;
    pid->has_output = 0u;
    pid->source = ELIB_PID_OUTPUT_PID;
    pid->open_loop_value = (elib_pid_val_t)0;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_config(elib_pid_t *pid,
                                   const elib_pid_config_t *cfg)
{
    if (pid == NULL || cfg == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid) || pid->ops == NULL) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (cfg->mode != pid->cfg.mode || !pid->ops->validate(cfg)) {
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
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->cfg.kp = kp;
    pid->cfg.ki = ki;
    pid->cfg.kd = kd;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_clear_integral(elib_pid_t *pid)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->integral = (elib_pid_val_t)0;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_target(elib_pid_t *pid, elib_pid_val_t target)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (pid->parent != NULL) {
        return ELIB_PID_ERR_NOT_ROOT;
    }

    pid->setpoint = target;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_output_source(elib_pid_t *pid,
                                          elib_pid_output_source_t source)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (source != ELIB_PID_OUTPUT_PID &&
        source != ELIB_PID_OUTPUT_OPEN_LOOP) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    if (source != pid->source) {
        pid->source = source;
        pid->has_output = 0u;
    }
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_open_loop_value(elib_pid_t *pid,
                                            elib_pid_val_t value)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    pid->open_loop_value = value;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_parent(elib_pid_t *pid, elib_pid_t *parent)
{
    elib_pid_t *p;

    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (parent != NULL) {
        if (parent == pid || !pid_is_initialized(parent)) {
            return (parent == pid) ? ELIB_PID_ERR_INVALID_PARAM
                                   : ELIB_PID_ERR_NOT_INITIALIZED;
        }
        for (p = parent; p != NULL; p = p->parent) {
            if (p == pid) {
                return ELIB_PID_ERR_INVALID_PARAM;
            }
        }
    }

    if (pid->parent == parent) {
        return ELIB_PID_OK;
    }

    elib_pid_tree_detach(pid);
    if (parent != NULL) {
        elib_pid_tree_attach(parent, pid);
    }
    pid->has_output = 0u;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_detach(elib_pid_t *pid)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }
    if (pid->parent == NULL) {
        return ELIB_PID_OK;
    }

    elib_pid_tree_detach(pid);
    pid->has_output = 0u;
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_set_hooks(elib_pid_t *pid,
                                  const elib_pid_hooks_t *hooks)
{
    if (pid == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    if (hooks == NULL) {
        (void)memset(&pid->hooks, 0, sizeof(pid->hooks));
    } else {
        pid->hooks = *hooks;
    }
    return ELIB_PID_OK;
}

elib_pid_err_t elib_pid_compute(elib_pid_t *pid,
                                elib_pid_val_t measurement,
                                elib_pid_val_t *output)
{
    elib_pid_val_t setpoint;
    elib_pid_val_t result;
    elib_pid_err_t rc;

    if (pid == NULL || output == NULL) {
        return ELIB_PID_ERR_INVALID_PARAM;
    }
    if (!pid_is_initialized(pid)) {
        return ELIB_PID_ERR_NOT_INITIALIZED;
    }

    setpoint = effective_setpoint(pid);
    if (pid->hooks.pre != NULL) {
        rc = pid->hooks.pre(pid, setpoint, measurement);
        if (rc != ELIB_PID_OK) {
            pid->has_output = 0u;
            return rc;
        }
    }

    setpoint = effective_setpoint(pid);

    if (pid->source == ELIB_PID_OUTPUT_OPEN_LOOP) {
        result = pid->open_loop_value;
    } else if (pid->source == ELIB_PID_OUTPUT_PID) {
        const elib_pid_overwrite_hook_fn overwrite = pid->hooks.overwrite;

        if (overwrite != NULL) {
            result = (elib_pid_val_t)0;
            rc = overwrite(pid, setpoint, measurement, &result);
            if (rc != ELIB_PID_OK) {
                pid->has_output = 0u;
                return rc;
            }
        } else {
            if (pid->parent != NULL && pid->parent->has_output == 0u) {
                pid->has_output = 0u;
                return ELIB_PID_ERR_NOT_READY;
            }
            if (pid->ops == NULL || pid->ops->step == NULL) {
                pid->has_output = 0u;
                return ELIB_PID_ERR_NOT_INITIALIZED;
            }
            rc = pid->ops->step(pid, setpoint, measurement, &result);
            if (rc != ELIB_PID_OK) {
                pid->has_output = 0u;
                return rc;
            }
        }
    } else {
        pid->has_output = 0u;
        return ELIB_PID_ERR_INVALID_PARAM;
    }

    result = elib_pid_clamp(result, pid->cfg.out_min, pid->cfg.out_max);

    setpoint = effective_setpoint(pid);
    if (pid->hooks.output != NULL) {
        rc = pid->hooks.output(pid, setpoint, measurement, &result);
        if (rc != ELIB_PID_OK) {
            pid->has_output = 0u;
            return rc;
        }
    }

    pid->last_output = result;
    pid->has_output = 1u;
    *output = result;
    return ELIB_PID_OK;
}
