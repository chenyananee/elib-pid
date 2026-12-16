[简体中文](README.md) | **English**

# elib-pid

A tree-structured PID library for embedded control. Starting with v4, the **PID object** is the only user handle: position and incremental forms exist only as the internal algorithm layer selected by `cfg.mode`; user logic is attached through three hooks for preprocessing, algorithm replacement and output post-processing. C99, zero dynamic memory, no global state, configurable value type (`float` by default).

Current version: **5.0.0** (`ELIB_PID_VERSION`).

## Features

- **Object-first**: every public operation takes `elib_pid_t *`; tree links, the algorithm table and algorithm cache live inside the object, with no separate node type exposed to users
- **Two layers**: the object layer owns the tree, target, output validity, output source, common clamp and hooks; position/incremental are internal algorithm implementations behind one internal ops interface
- **Three hooks**:
  - `pre`: runs first, can read/write the complete PID object and decide behavior before the step
  - `overwrite`: fully replaces the algorithm block
  - `output`: runs last, can inspect and modify the clamped output
- **No userdata/ctx**: every hook receives the complete `elib_pid_t` and may read or modify cfg, cache, tree links and output state
- **Cascade**: `init` accepts a parent; `set_parent` / `detach` change the parent at runtime; children move with the node
- **Open-loop value**: after explicit source selection, a user value replaces the whole algorithm block; closed-loop remains the default
- **No output-saturation tracking**: the library neither records nor propagates output saturation; the `output` hook decides what to do (position-mode integral `anti_windup` configuration remains)
- **Simple lifecycle**: `init` rebuilds everything, `reset` clears only runtime state; changing modes requires `init`
- **Single final-output field**: `prev_output` is the object's final output and the incremental base; every successful compute (open-loop, overwrite, position, incremental, including `output`-hook modification) writes it, and source switches preserve it
- **Integral-only clear**: `elib_pid_clear_integral` clears the integral accumulator while keeping target, output, config, tree and hooks, for changing targets at the current speed without a full reset
- **Static allocation**: objects and user state are caller supplied; no malloc, no global variables

## Two Layers

### Object layer

`elib_pid_t` owns:

- parent/children links
- target, `prev_output` (final output and incremental base), `has_output`
- output source (PID/open-loop) and the open-loop value
- output validity handling on source changes and parent changes
- storage and invocation of the three hooks
- common output clamping after the algorithm block
- lifecycle operations: `init`, `reset`, `set_parent`, `detach`

### Algorithm layer

Position and incremental forms are internal implementations, each providing the same internal ops interface (configuration validation, state reset, one-step computation):

- `cfg.mode` selects the ops table at `init`;
- the ops types and tables are not exposed to users;
- algorithm cache fields live in `elib_pid_t`, available to hooks and `overwrite`;
- parent-output validity checking belongs to the built-in algorithm block;
- with `overwrite`, the built-in algorithm does not run; algorithm cache and configuration are handed to the user and no extra cache is required.

## Quick Start

### Single PID

```c
#include "elib_pid.h"

elib_pid_t speed = ELIB_PID_INITIALIZER;
elib_pid_config_t cfg = {
    .mode = ELIB_PID_MODE_POSITION,
    .kp = 1.0f, .ki = 0.1f, .kd = 0.0f,
    .dt = 0.001f,
    .out_min = -1000.0f, .out_max = 1000.0f,
    .integral_min = -500.0f, .integral_max = 500.0f,
};

elib_pid_init(&speed, &cfg, NULL);        /* root */
elib_pid_set_target(&speed, 1000.0f);     /* root only */

elib_pid_val_t pwm;
elib_pid_compute(&speed, speed_measurement(), &pwm);
```

The incremental form only selects `ELIB_PID_MODE_INCREMENTAL` in the configuration and sets `delta_min/delta_max`; the object API is identical:

```c
elib_pid_t speed = ELIB_PID_INITIALIZER;
elib_pid_config_t cfg = {
    .mode = ELIB_PID_MODE_INCREMENTAL,
    .kp = 1.0f, .ki = 1.0f, .kd = 0.1f,
    .dt = 0.1f,
    .out_min = 0.0f, .out_max = 4000.0f,
    .delta_min = -500.0f, .delta_max = 500.0f,
    .d_on_meas = 1,
};

elib_pid_init(&speed, &cfg, NULL);
elib_pid_set_target(&speed, 1000.0f);
elib_pid_val_t pwm;
elib_pid_compute(&speed, encoder_speed(), &pwm);
```

### Cascade

```c
elib_pid_t speed = ELIB_PID_INITIALIZER;
elib_pid_t current = ELIB_PID_INITIALIZER;

elib_pid_init(&speed, &speed_cfg, NULL);
elib_pid_init(&current, &current_cfg, &speed);  /* automatically attached */
elib_pid_set_target(&speed, 1000.0f);

elib_pid_val_t u_speed;
elib_pid_compute(&speed, encoder_speed(), &u_speed);   /* prime the outer loop */

elib_pid_val_t pwm;
elib_pid_compute(&current, phase_current(), &pwm);     /* parent output is setpoint */
```

> Zero-initialize the object with `ELIB_PID_INITIALIZER` before its first `init`; a previously initialized object can be initialized again. `init` reads old tree links before rebuilding, so the first use must be zero-initialized, not arbitrary uninitialized memory.

## Hook Mechanism

### Hook types and setup

```c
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

elib_pid_err_t elib_pid_set_hooks(elib_pid_t *pid,
                                  const elib_pid_hooks_t *hooks);
```

- `hooks == NULL` clears all three hooks; a NULL member disables only that hook;
- there is no userdata/ctx; every hook receives the complete `elib_pid_t`;
- `init` clears hooks; `reset` **does not**;
- hooks may modify object fields or call object APIs; the library does not validate those modifications;
- a non-OK return aborts the current `compute`, clears `has_output`, and skips subsequent steps;
- `setpoint` is the candidate effective setpoint when the hook is called: parent output if a parent exists, otherwise the object target. It does not imply that the parent output is valid;
- `pre` may change target, gains, source, hooks, parent, etc.; the current step uses the post-`pre` state;
- hooks must not recursively call `compute` on the same object; no thread-safety is provided.

### Hook examples

```c
static elib_pid_err_t outer_pre(elib_pid_t *pid,
                                elib_pid_val_t setpoint,
                                elib_pid_val_t measurement)
{
    elib_pid_t *inner = pid->first_child;

    (void)setpoint;
    (void)measurement;

    if (inner != NULL && inner->prev_output >= inner->cfg.out_max) {
        /* user-side logic, for example temporarily retune the outer loop */
        pid->cfg.kp = 0.5f;
    }
    return ELIB_PID_OK;
}

static elib_pid_err_t special_algorithm(elib_pid_t *pid,
                                        elib_pid_val_t setpoint,
                                        elib_pid_val_t measurement,
                                        elib_pid_val_t *output)
{
    /* replaces the algorithm block; may use pid->cfg / pid->integral etc. */
    *output = (setpoint - measurement) * pid->cfg.kp;
    return ELIB_PID_OK;
}

static elib_pid_err_t final_trim(elib_pid_t *pid,
                                 elib_pid_val_t setpoint,
                                 elib_pid_val_t measurement,
                                 elib_pid_val_t *output)
{
    (void)pid;
    (void)setpoint;
    (void)measurement;
    /* output is already clamped; modifications are final */
    return ELIB_PID_OK;
}

elib_pid_hooks_t hooks = {
    .pre = outer_pre,
    .overwrite = special_algorithm,
    .output = final_trim,
};
elib_pid_set_hooks(&speed, &hooks);
```

## Compute Flow

Every `elib_pid_compute` follows this order:

1. Validate arguments/initialization.
2. Call `pre` (if set) before any algorithm block or parent-output check.
3. Read current state and select the algorithm block:
   - **open-loop source**: skip the whole algorithm block (neither built-in nor overwrite runs); use the open-loop value; no parent check.
   - **PID source with overwrite**: call overwrite; the library does not check the parent; the user algorithm must check if needed.
   - **PID source without overwrite**: run the built-in position/incremental algorithm; the built-in algorithm checks parent-output validity and returns `ELIB_PID_ERR_NOT_READY` when invalid.
4. Clamp the successful candidate to the current `cfg.out_min/out_max`.
5. Call `output` (if set): it sees the clamped result and may modify it; a non-OK return aborts.
6. On success store final `prev_output` and set `has_output = 1`; on failure clear `has_output` and skip remaining steps.

Key points:

- overwrite results are still clamped; overwrite replaces the algorithm, it does not bypass the clamp;
- a modification made by `output` is final and is not clamped again;
- open-loop only suppresses the algorithm block; `pre` / `output` still run and the open-loop value is clamped;
- parent-output validity is checked only on the PID-source built-in path; overwrite belongs to the user, open-loop does not check;
- `pre` may switch the source, add/remove hooks, change the target/gains/parent; the current step uses that changed state;
- the library no longer records or propagates output-saturation state; position-mode integral anti-windup is still controlled by `anti_windup`; the user can compare output with `cfg.out_min/out_max` in an `output` hook.

## Tree and Lifecycle

### `init`

```c
elib_pid_err_t elib_pid_init(elib_pid_t *pid,
                             const elib_pid_config_t *cfg,
                             elib_pid_t *parent);
```

- `parent == NULL` creates a root; otherwise the initialized object is appended as the parent's last child;
- on success clears all object content: config, algorithm cache, target, `prev_output`, `has_output`, source, open-loop value and hooks;
- removes the old parent link; old children become independent roots and lose their `has_output`;
- any validation failure returns before mutation: old object, tree and hooks are unchanged;
- mode changes require reinitialization; runtime `init` is not recommended, use `reset` for state reset.

### `reset`

- clears PID process data (integral/history/first step), target, `prev_output`, `has_output`, restores the PID source and zeroes the open-loop value;
- preserves configuration/mode, parent/children and hooks;
- does not modify the tree and does not call hooks.

### Dynamic tree changes

- `elib_pid_set_parent(&pid, &parent)`: removes the object from its old parent and attaches under the new one; `parent == NULL` makes it a root; children move with the object; rejects self, cycles and uninitialized parents;
- `elib_pid_detach(&pid)`: removes the object from its parent, making it a root; children move with it;
- an actual parent change clears the object's `has_output`; PID state, configuration, target and hooks are preserved;
- `splice_out` is not provided; to remove a middle level, explicitly move its children with `set_parent` / `detach`;
- there is no public `attach`; use the parent argument of `init`, or `set_parent` at runtime;
- `elib_pid_deinit` is hard invalidation (marks uninitialized, clears output validity) and leaves tree links and hooks untouched; reuse requires `init`.

## Open-Loop Output

- sources: `ELIB_PID_OUTPUT_PID` (default) / `ELIB_PID_OUTPUT_OPEN_LOOP`;
- `elib_pid_set_open_loop_value` only stores the value; it does not switch the source;
- only after an explicit `elib_pid_set_output_source(pid, ELIB_PID_OUTPUT_OPEN_LOOP)` is the open-loop value used;
- in open-loop mode the algorithm block and parent check are skipped, but `pre`/`output` still run and the open-loop value is clamped;
- after a successful compute the open-loop final result (including clamping and `output`-hook modification) is written to `prev_output`; switching back to PID keeps it, and incremental mode uses it directly as its add base;
- `reset` restores the PID source and zeroes the open-loop value.

## Composite Example: Motor Speed/Current Cascade, Open-Loop Startup and Fuzzy Gain Scheduling

Scenario: a speed loop (position form, 1 kHz) drives a current loop (incremental form, 20 kHz), with a target speed of **1000 rpm**.

- First **1 s**: the speed loop is open-loop and emits a fixed 3 A current reference; the current inner loop remains closed-loop and tracks that reference, so the motor spins up without speed-loop intervention.
- After 1 s: switch the speed loop output source to PID. The speed loop's `pre` hook sets gains in three bands based on the absolute speed error; the current loop continues as the closed inner loop.
- If the current loop should also be open-loop during startup, switch `current_pid` to `ELIB_PID_OUTPUT_OPEN_LOOP` with a fixed value and switch both loops back to PID at 1 s.

Illustrative gains for `|e| = |1000 - measured rpm|`:

| Absolute speed error | kp | ki | kd |
|---|---|---|---|
| `>= 300 rpm` | 0.020 | 0.0010 | 0.0002 |
| `100 ~ 300 rpm` | 0.012 | 0.0008 | 0.0003 |
| `< 100 rpm` | 0.008 | 0.0006 | 0.0004 |

```c
#include "elib_pid.h"

#define STARTUP_SECONDS       1.0f
#define STARTUP_CURRENT       3.0f     /* speed-loop open-loop current reference */
#define TARGET_RPM            1000.0f
#define SPEED_ERROR_HIGH      300.0f
#define SPEED_ERROR_MID       100.0f
#define SPEED_LOOP_DECIMATION 20u      /* 20 kHz current / 1 kHz speed */

static elib_pid_t speed_pid = ELIB_PID_INITIALIZER;
static elib_pid_t current_pid = ELIB_PID_INITIALIZER;
static unsigned int s_speed_div;
static int s_speed_closed;

/* speed pre hook: three-band fuzzy gain scheduling before the speed PID */
static elib_pid_err_t fuzzy_speed_pre(elib_pid_t *pid,
                                      elib_pid_val_t setpoint,
                                      elib_pid_val_t measurement)
{
    elib_pid_val_t error = setpoint - measurement;
    elib_pid_val_t abs_error = (error < 0.0f) ? -error : error;

    if (abs_error >= SPEED_ERROR_HIGH) {
        return elib_pid_set_gains(pid, 0.020f, 0.0010f, 0.0002f);
    }
    if (abs_error >= SPEED_ERROR_MID) {
        return elib_pid_set_gains(pid, 0.012f, 0.0008f, 0.0003f);
    }
    return elib_pid_set_gains(pid, 0.008f, 0.0006f, 0.0004f);
}

extern elib_pid_val_t now_seconds(void);
extern elib_pid_val_t read_speed_rpm(void);
extern elib_pid_val_t read_phase_current(void);

void motor_init(void)
{
    elib_pid_config_t speed_cfg = {
        .mode = ELIB_PID_MODE_POSITION,
        .kp = 0.012f, .ki = 0.0008f, .kd = 0.0003f,
        .dt = 0.001f,                        /* 1 kHz speed loop */
        .dead_zone = 2.0f,
        .out_min = -20.0f, .out_max = 20.0f, /* current reference in A */
        .integral_min = -10000.0f, .integral_max = 10000.0f,
        .integral_sep_threshold = 300.0f,
    };
    elib_pid_config_t current_cfg = {
        .mode = ELIB_PID_MODE_INCREMENTAL,
        .kp = 2.0f, .ki = 200.0f, .kd = 0.0f,
        .dt = 0.00005f,                      /* 20 kHz current loop */
        .dead_zone = 0.02f,
        .out_min = -24.0f, .out_max = 24.0f, /* voltage/PWM command */
        .delta_min = -0.5f, .delta_max = 0.5f,
        .d_on_meas = 1,
    };
    elib_pid_hooks_t speed_hooks = {
        .pre = fuzzy_speed_pre,
    };

    elib_pid_init(&speed_pid, &speed_cfg, NULL);
    elib_pid_init(&current_pid, &current_cfg, &speed_pid);
    elib_pid_set_target(&speed_pid, TARGET_RPM);
    elib_pid_set_hooks(&speed_pid, &speed_hooks);   /* init cleared hooks */

    /* first 1 s: speed loop open-loop, current loop remains PID closed-loop */
    elib_pid_set_open_loop_value(&speed_pid, STARTUP_CURRENT);
    elib_pid_set_output_source(&speed_pid, ELIB_PID_OUTPUT_OPEN_LOOP);

    s_speed_div = 0u;
    s_speed_closed = 0;
}

/* call from the 20 kHz current-loop task/ISR; speed loop runs every 20 calls */
void motor_task(void)
{
    if ((s_speed_div % SPEED_LOOP_DECIMATION) == 0u) {
        if (!s_speed_closed && now_seconds() >= STARTUP_SECONDS) {
            /* close the speed loop; this task then computes speed, then current */
            (void)elib_pid_set_output_source(&speed_pid,
                                             ELIB_PID_OUTPUT_PID);
            s_speed_closed = 1;
        }

        elib_pid_val_t current_ref;
        (void)elib_pid_compute(&speed_pid, read_speed_rpm(),
                               &current_ref);
    }
    ++s_speed_div;

    elib_pid_val_t pwm;
    (void)elib_pid_compute(&current_pid, read_phase_current(), &pwm);
}
```

Notes:

- `motor_task` runs at 20 kHz; the speed loop runs every 20 calls (1 kHz), matching each node's `dt`;
- the 1 s transition is handled inside the same task: switch the speed source, compute the speed loop, then compute the current loop, so the inner loop never observes an unready parent;
- during startup the `pre` hook still runs and writes gains, but the speed algorithm block is masked by the open-loop source; gains take effect only after the switch to PID; fuzzy scheduling is shown on the speed loop and the same pre-hook pattern can be used on the current loop;
- the fuzzy gains are set with `elib_pid_set_gains` inside the speed `pre` hook before the speed algorithm; gains are not reset with the controller state;
- the example omits sampling, PWM output, fault protection and error handling; tune the gains, `dt`, limits and startup current for the actual motor.

## Configuration and Validation

```c
typedef struct {
    elib_pid_mode_t mode;

    elib_pid_val_t kp, ki, kd, dt;
    elib_pid_val_t dead_zone;
    elib_pid_val_t out_min, out_max;

    elib_pid_val_t delta_min, delta_max;       /* incremental */
    elib_pid_val_t integral_min, integral_max; /* position */
    elib_pid_val_t integral_sep_threshold;     /* position */
    uint8_t anti_windup;                       /* position */

    uint8_t d_on_meas;
    elib_pid_d_filter_fn d_filter_fn;
    void *d_filter_ctx;
} elib_pid_config_t;
```

- common validation: `dt > 0`, `out_min < out_max`, `dead_zone >= 0`, valid anti-windup bits;
- position: `integral_min < integral_max`, `integral_sep_threshold >= 0`; incremental fields ignored;
- incremental: `delta_min <= delta_max` and not both zero; position fields ignored;
- `set_config` validates the full configuration but rejects a `mode` change; it does not reset process data, hooks, target, source or open-loop value;
- `set_gains` updates only `kp/ki/kd`;
- `set_config` does not affect `has_output`.

## API

### Object and tree

| API | Description |
|-----|-------------|
| `elib_pid_init(pid, cfg, parent)` | Initialize/rebuild; optional parent; failure preserves old state |
| `elib_pid_deinit(pid)` | Hard invalidation; tree/hooks untouched |
| `elib_pid_reset(pid)` | Clear process data/target/output validity/source/open-loop value; keep config/tree/hooks |
| `elib_pid_set_config(pid, cfg)` | Full non-mode configuration update |
| `elib_pid_set_gains(pid, kp, ki, kd)` | Update gains only |
| `elib_pid_clear_integral(pid)` | Clear only the integral accumulator; target/output/config/tree/hooks untouched |
| `elib_pid_set_target(pid, target)` | Root only; a child returns `NOT_ROOT` |
| `elib_pid_set_output_source(pid, source)` | Select source; actual source change clears `has_output` |
| `elib_pid_set_open_loop_value(pid, value)` | Store open-loop value without switching source |
| `elib_pid_set_parent(pid, parent)` | Change parent at runtime; `NULL` makes a root; children move |
| `elib_pid_detach(pid)` | Remove parent link and become a root |
| `elib_pid_compute(pid, measurement, output)` | Run one complete pipeline |

### Hooks

| API | Description |
|-----|-------------|
| `elib_pid_set_hooks(pid, hooks)` | Store three function pointers; NULL clears all; NULL member disables that hook |
| `elib_pid_hooks_t` | `pre` / `overwrite` / `output` function pointers; no userdata |

Error codes: `ELIB_PID_OK`, `ELIB_PID_ERR_INVALID_PARAM`, `ELIB_PID_ERR_NOT_INITIALIZED`, `ELIB_PID_ERR_NOT_READY`, `ELIB_PID_ERR_NOT_ROOT`.

To change the target at the current speed without resetting the whole controller, clear only the accumulated integral:

```c
elib_pid_clear_integral(&speed_pid);
elib_pid_set_target(&speed_pid, new_rpm);
```

`set_target` itself does not clear the integral. `clear_integral` clears only `integral`; target, `prev_output`, `has_output`, configuration, tree links, hooks, source and open-loop value are untouched. Derivative history, `prev_error` / `prev_measurement` and other process caches are not cleared; use `reset` when a full process-state reset is required. Incremental mode has no integral accumulator, so this call is a no-op there.

## Behavior Rules

- an output-source change, an actual parent change, `init` and `reset` clear `has_output`; the first two keep `prev_output`, while `init`/`reset` zero it;
- every successful `compute` writes the final output (including `output`-hook modification) to `prev_output`; failure clears `has_output` but keeps the last successful `prev_output`;
- incremental mode uses `prev_output` as its previous-output base; it no longer stores a separate last-output cache;
- `prev_output` is a public field; a `pre` hook may rewrite it as this step's incremental base, and a successful compute overwrites it with the final output; to change the final value inside an `output` hook, change `*output`, not `prev_output`;
- setting target, open-loop value, gains, configuration or hooks does not change `has_output` or `prev_output`;
- `set_target` does not clear historical integral; use `clear_integral` when changing targets so old integral does not affect the new target;
- once argument/initialization checks pass, a failed `compute` (hook, algorithm or parent validity) clears `has_output`; a successful path sets `has_output = 1`; argument or uninitialized errors do not modify the object;
- parent-output validity is checked only on the built-in path; overwrite and open-loop are outside the library's common parent check;
- there is no tree-wide recursive `compute`; the application calls each node at its own period;
- hooks receive a mutable complete object; the library does not validate arbitrary field modifications, and the user is responsible;
- there is no custom-node API; fuzzy/feedforward logic is implemented with `set_gains`, the open-loop value or hooks;
- there is no saturation state or propagation, no `splice_out`, no `attach`, and no public node base;
- object fields are visible in the header and may be accessed directly, mainly for hooks and advanced use.

## Build and Test

```bash
# build the library (ARM)
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -Isrc -c \
    src/elib_pid.c src/elib_pid_tree.c src/elib_pid_pos.c src/elib_pid_inc.c

# compile tests (public header only)
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -c test/test_elib_pid.c

# host regression
gcc -std=c99 -Wall -Wextra -Werror -pedantic -Iinclude -Isrc \
    test/test_elib_pid.c src/elib_pid.c src/elib_pid_tree.c \
    src/elib_pid_pos.c src/elib_pid_inc.c -o t_pid
./t_pid
```

Expected output: `ALL PASSED (n checks)`.

Coverage: object initialization/reinitialization, failure atomicity, reset, dynamic parent changes, cycle rejection, open-loop source, position/incremental regressions, hook setup/clear, pre/overwrite/output order and errors, parent-validity differences, output clamp and no-reclamp, complete hook handles, unified `prev_output` final output, open-loop to incremental handover base and output-hook write-back.

## Migrating from Older Versions

v4/v5 breaking changes:

- v5 removes `last_output`; `prev_output` becomes the object's only final-output field, written after every successful compute (including open-loop, overwrite and `output`-hook modification) and used as the incremental base; open-loop to closed-loop handover no longer needs manual base synchronization;
- all public PID APIs take `elib_pid_t *`; the public generic node API `elib_ctrl_node_t` / `elib_ctrl_*` is removed;
- `elib_pid_init` gains a third `parent` argument;
- `elib_pid_set_setpoint` becomes `elib_pid_set_target`;
- `elib_pid_set_feedforward` / feedforward naming becomes `elib_pid_set_open_loop_value` / `ELIB_PID_OUTPUT_OPEN_LOOP`;
- `elib_pid_attach`, `elib_pid_splice_out` and the `saturated` field/propagation are removed;
- new `elib_pid_set_parent`, `elib_pid_detach`, `elib_pid_set_hooks` and hook types;
- `reset` now also clears target, `prev_output`, source and open-loop value while preserving config, tree and hooks;
- successful `init` clears all object content including hooks and makes old children roots; failure changes nothing;
- on first use zero-initialize the object with `ELIB_PID_INITIALIZER` or use an already initialized object.

## License

MIT License
