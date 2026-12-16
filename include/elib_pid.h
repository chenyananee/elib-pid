/* elib_pid.h - object-oriented PID controller with internal algorithm ops
 *
 * Design:
 *  - elib_pid_t is the only user handle. All public operations take the object;
 *    the internal tree links, algorithm ops and algorithm cache are fields of
 *    the object. Users/hooks may inspect and modify public fields.
 *  - Position and incremental forms are internal algorithm layers selected by
 *    cfg.mode at init. They are not exposed as separate APIs.
 *  - A single PID is a root object. init() may attach a parent; set_parent() and
 *    detach() change the tree later. A parent output becomes the child setpoint.
 *  - User logic is attached through three optional hooks:
 *      pre       - runs first, before algorithm selection/parent checks
 *      overwrite - replaces the built-in algorithm block
 *      output    - runs after the common output clamp, may modify the result
 *    Hooks receive the complete elib_pid_t handle. There is no userdata/ctx.
 *  - The library has no saturation tracking or propagation. Hooks can inspect
 *    output/config limits and decide what to do.
 *  - Zero dynamic memory and no global state; objects are caller supplied.
 *
 * The object must be zero-initialized (use ELIB_PID_INITIALIZER) before its
 * first init. A previously initialized object may be initialized again; this
 * lets init() release old tree links. init() failure never changes the old
 * object or tree.
 */
#ifndef ELIB_PID_H
#define ELIB_PID_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ELIB_PID_VERSION "5.0.0"
#define ELIB_PID_INITIALIZER {0}

#ifndef ELIB_PID_VAL_T
#define ELIB_PID_VAL_T float
#endif

typedef ELIB_PID_VAL_T elib_pid_val_t;

typedef enum {
    ELIB_PID_OK = 0,
    ELIB_PID_ERR_INVALID_PARAM,
    ELIB_PID_ERR_NOT_INITIALIZED,
    ELIB_PID_ERR_NOT_READY,
    ELIB_PID_ERR_NOT_ROOT
} elib_pid_err_t;

typedef elib_pid_val_t (*elib_pid_d_filter_fn)(elib_pid_val_t raw_d,
                                               elib_pid_val_t dt,
                                               void *user_ctx);

/* Position-mode anti-windup bits (combinable; unknown bits are rejected). */
typedef enum {
    ELIB_PID_AW_CLAMP     = (1 << 0),
    ELIB_PID_AW_CONDITION = (1 << 1)
} elib_pid_anti_windup_t;

#define ELIB_PID_AW_MASK \
    ((uint8_t)(ELIB_PID_AW_CLAMP | ELIB_PID_AW_CONDITION))

typedef enum {
    ELIB_PID_MODE_POSITION = 0,
    ELIB_PID_MODE_INCREMENTAL = 1
} elib_pid_mode_t;

/* Shared PID configuration. cfg.mode chooses the internal algorithm at init
 * and is fixed afterwards: set_config() refuses a mode change; change modes by
 * reinitializing the object.
 *
 * Common validation: mode valid, dt > 0, out_min < out_max, dead_zone >= 0,
 * anti_windup contains only defined bits.
 * Position also validates: integral_min < integral_max,
 * integral_sep_threshold >= 0. Incremental fields are ignored.
 * Incremental also validates: delta_min <= delta_max and not both zero.
 * Position fields are ignored. */
typedef struct {
    elib_pid_mode_t mode;

    elib_pid_val_t kp;
    elib_pid_val_t ki;
    elib_pid_val_t kd;
    elib_pid_val_t dt;

    elib_pid_val_t dead_zone;
    elib_pid_val_t out_min;
    elib_pid_val_t out_max;

    /* incremental mode */
    elib_pid_val_t delta_min;
    elib_pid_val_t delta_max;

    /* position mode */
    elib_pid_val_t integral_min;
    elib_pid_val_t integral_max;
    elib_pid_val_t integral_sep_threshold;
    uint8_t        anti_windup;

    uint8_t        d_on_meas;
    elib_pid_d_filter_fn d_filter_fn;
    void          *d_filter_ctx;
} elib_pid_config_t;

typedef enum {
    ELIB_PID_OUTPUT_PID = 0,       /* default: closed-loop algorithm */
    ELIB_PID_OUTPUT_OPEN_LOOP = 1  /* bypass algorithm block with a value */
} elib_pid_output_source_t;

/* Forward declarations for the self-referential object and its private ops. */
typedef struct elib_pid elib_pid_t;
struct elib_pid_ops;

/* Hook signatures. Every hook receives the complete PID handle and may read or
 * write its public fields. setpoint is the candidate effective setpoint at the
 * time the hook is called; it does not imply that the parent output is valid.
 * All hooks return ELIB_PID_OK or an error that aborts the current compute.
 * There is no hook context/userdata field. */
typedef elib_pid_err_t (*elib_pid_pre_hook_fn)(
    elib_pid_t *pid,
    elib_pid_val_t setpoint,
    elib_pid_val_t measurement);

typedef elib_pid_err_t (*elib_pid_overwrite_hook_fn)(
    elib_pid_t *pid,
    elib_pid_val_t setpoint,
    elib_pid_val_t measurement,
    elib_pid_val_t *output);

typedef elib_pid_err_t (*elib_pid_output_hook_fn)(
    elib_pid_t *pid,
    elib_pid_val_t setpoint,
    elib_pid_val_t measurement,
    elib_pid_val_t *output);

typedef struct {
    elib_pid_pre_hook_fn pre;
    elib_pid_overwrite_hook_fn overwrite;
    elib_pid_output_hook_fn output;
} elib_pid_hooks_t;

/* One PID object. Fields are public so hooks can inspect/modify them; the
 * library maintains the tree links, output validity, final output, source and
 * cache fields. magic/initialized are implementation guards. There is no
 * userdata field. */
struct elib_pid {
    uint32_t magic;             /* implementation guard */
    uint8_t  initialized;
    uint8_t  has_output;        /* set only after a successful compute */
    uint8_t  first_step;

    elib_pid_output_source_t source;
    elib_pid_val_t setpoint;    /* external target, used when root */
    elib_pid_val_t prev_output; /* last successful final output; incremental base */
    elib_pid_val_t open_loop_value;

    elib_pid_t *parent;
    elib_pid_t *first_child;
    elib_pid_t *next_sibling;

    const struct elib_pid_ops *ops;   /* internal algorithm table */
    elib_pid_config_t cfg;
    elib_pid_hooks_t hooks;

    /* algorithm cache; public to hooks/overwrite implementations */
    elib_pid_val_t integral;
    elib_pid_val_t prev_error;
    elib_pid_val_t prev2_error;
    elib_pid_val_t prev_measurement;
    elib_pid_val_t prev2_measurement;
};

/* Initialize an object. parent == NULL creates a root; otherwise the object is
 * attached as the last child of parent. Success clears all object content
 * (config, cache, target, output, source, open-loop value, hooks). Any old
 * children become roots and lose output validity; an old parent link is removed.
 * All validation happens before mutation: on error the old object/tree is
 * unchanged. init is not intended for runtime use; reset clears state without
 * changing configuration or topology. */
elib_pid_err_t elib_pid_init(elib_pid_t *pid,
                             const elib_pid_config_t *cfg,
                             elib_pid_t *parent);

/* Invalidate the object; tree links and hooks are left untouched. Reuse needs
 * init(). */
void elib_pid_deinit(elib_pid_t *pid);

/* Clear PID process data, target, prev_output, has_output, restore the PID
 * output source and zero the open-loop value. Configuration, mode, parent,
 * children and hooks are preserved. Algorithm cache fields are cleared. */
elib_pid_err_t elib_pid_reset(elib_pid_t *pid);

/* Replace the full configuration. Validates it and rejects a mode change.
 * Does not reset process data, hooks, target, source or open-loop value. */
elib_pid_err_t elib_pid_set_config(elib_pid_t *pid,
                                   const elib_pid_config_t *cfg);

/* Update kp/ki/kd only. */
elib_pid_err_t elib_pid_set_gains(elib_pid_t *pid,
                                  elib_pid_val_t kp,
                                  elib_pid_val_t ki,
                                  elib_pid_val_t kd);

/* Clear accumulated integral without resetting the object. Keeps target,
 * prev_output, has_output, config, tree links, hooks, source and open-loop
 * value untouched. Other history (derivative/incremental cache) is not
 * cleared; use reset() for a full process-state reset. Incremental mode has
 * no integral accumulator, so this is a no-op there. */
elib_pid_err_t elib_pid_clear_integral(elib_pid_t *pid);

/* Set the root target. A node with a parent returns NOT_ROOT. */
elib_pid_err_t elib_pid_set_target(elib_pid_t *pid, elib_pid_val_t target);

/* Select the output source. Changing the source clears has_output but keeps
 * prev_output; setting the source to the same value is a no-op. */
elib_pid_err_t elib_pid_set_output_source(elib_pid_t *pid,
                                          elib_pid_output_source_t source);

/* Store the persistent open-loop value. Does not change the output source. */
elib_pid_err_t elib_pid_set_open_loop_value(elib_pid_t *pid,
                                            elib_pid_val_t value);

/* Change the parent at runtime. parent == NULL makes the object a root.
 * Children move with the object. The object is moved from any old parent; the
 * actual parent change clears has_output. Rejects self/descendant parents.
 * Config, target, prev_output, algorithm cache and hooks are preserved. */
elib_pid_err_t elib_pid_set_parent(elib_pid_t *pid, elib_pid_t *parent);

/* Remove the object from its parent (make it a root). Children move with it.
 * Clears has_output when a parent link was actually removed. */
elib_pid_err_t elib_pid_detach(elib_pid_t *pid);

/* Install/clear hooks. NULL clears all three; a NULL member disables only that
 * hook. Hooks survive reset() but are cleared by init(). */
elib_pid_err_t elib_pid_set_hooks(elib_pid_t *pid,
                                  const elib_pid_hooks_t *hooks);

/* Run one step.
 *
 * Order:
 *   1. pre hook (if set), before parent validation/algorithm selection;
 *   2. open-loop source: skip the whole algorithm block and use the open-loop
 *      value; no parent check;
 *   3. otherwise, overwrite hook (if set) replaces the algorithm block, with no
 *      library parent check; otherwise the built-in algorithm checks parent
 *      output validity and fails with NOT_READY when invalid;
 *   4. clamp the successful result to cfg.out_min/out_max;
 *   5. output hook (if set) sees the clamped result and may modify it; no
 *      further clamping is done;
 *   6. store the final output in prev_output (the incremental base) and mark
 *      has_output. This applies equally to open-loop, overwrite and built-in
 *      results and to output-hook modifications.
 * Any non-OK hook/algorithm result clears has_output and stops subsequent steps.
 */
elib_pid_err_t elib_pid_compute(elib_pid_t *pid,
                                elib_pid_val_t measurement,
                                elib_pid_val_t *output);

#ifdef __cplusplus
}
#endif

#endif /* ELIB_PID_H */
