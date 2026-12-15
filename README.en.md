[简体中文](README.md) | **English**

# elib-pid

A tree-structured embedded PID control library: a single loop is a tree with one node, and a serial cascade or parallel inner loops form a forest through parent/child links. C99, zero dynamic memory, no global state, configurable value type (float by default).

Current version: **3.1.0** (`ELIB_PID_VERSION`).

## Features

- **Unified PID node**: position and incremental modes are selected by `mode` in the configuration; there are no longer two types and two API families
- **Tree topology**: each node has a parent link and a child list; single loops, serial cascades and one outer loop with several parallel inner loops all use the same structure
- **Per-node scheduling**: every node has its own `dt` and its own measurement; the application calls `compute` at each node's rate and the library owns no timer
- **Zero dynamic memory / no global state**: nodes, configurations and user state are statically allocated by the caller
- **Generic node interface**: any user algorithm joins the tree through one `compute` callback; the library implements only PID and contains no fuzzy/feedforward algorithms
- **Feedforward alternate output**: `set_feedforward` stores a user-computed value and `set_output_source` chooses between the PID result and that value; alternate mode freezes PID state and bypasses the parent-setpoint requirement
- **Lightweight tuning**: `set_gains` changes only `kp/ki/kd`, so fuzzy tuning does not need to hold a full configuration every cycle; `set_config` performs a full validated update
- **Configuration is validation**: every documented illegal parameter is rejected at init and at runtime update
- **Switchable derivative placement, seed step, incomplete differentiation**: both position and incremental algorithms are retained
- **Deadband / output clamp / delta clamp / anti-windup**: position mode supports `CLAMP` and `CONDITION` together

## Math

Error `e(k) = setpoint - measurement`, first passed through a gated deadband (`|e| <= dead_zone` records 0).

### Position form

```text
u(k) = kp*e + ki*sum(e)*dt + kd*D
D: error form   d_raw = (e(k) - e(k-1)) / dt
   measure form d_raw = (m(k-1) - m(k)) / dt
   first step   D = 0 (seed step)
Anti-windup:
   CLAMP:     clamp the integral to [integral_min, integral_max]
   CONDITION: roll back this integration when the unclamped output leaves [out_min, out_max]
output = clamp(u, out_min, out_max)
```

### Incremental form

```text
du = kp*(e(k) - e(k-1)) + ki*e(k)*dt + kd*D
D: error form   d_raw = (e(k) - 2e(k-1) + e(k-2)) / dt
   measure form d_raw = (2m(k-1) - m(k) - m(k-2)) / dt
   first step   D = 0
du clamped to [delta_min, delta_max]
output = clamp(u(k-1) + du, out_min, out_max)
```

Multiplying the I term by dt and dividing the D term by dt is intentional dimensional consistency; each node uses its own `dt`.

### Feedforward alternate output

```text
source == ELIB_PID_OUTPUT_FEEDFORWARD:
    output = clamp(feedforward, out_min, out_max)
    PID P/I/D, integral and history are all left untouched (frozen)
```

The alternate value is not an additive feedforward; it **replaces** the PID output.

## Quick Start

### Single position PID

```c
#include "elib_pid.h"

elib_pid_t pid;
elib_pid_config_t cfg = {
    .mode = ELIB_PID_MODE_POSITION,
    .kp = 1.0f, .ki = 0.1f, .kd = 0.0f,
    .dt = 0.001f,
    .out_min = -1000.0f, .out_max = 1000.0f,
    .integral_min = -500.0f, .integral_max = 500.0f,
};

elib_pid_init(&pid, &cfg);                        /* one-time configuration */
elib_pid_set_setpoint(&pid, 1000.0f);       /* root external setpoint */

elib_pid_val_t out;
elib_pid_compute(&pid, position_measurement(), &out);
```

### Single incremental PID (motor speed loop)

```c
elib_pid_t speed;
elib_pid_config_t cfg = {
    .mode = ELIB_PID_MODE_INCREMENTAL,
    .kp = 1.0f, .ki = 1.0f, .kd = 0.1f,
    .dt = 0.1f,
    .dead_zone = 10.0f,
    .out_min = 0.0f, .out_max = 4000.0f,
    .delta_min = -500.0f, .delta_max = 500.0f,
    .d_on_meas = 1,
};

elib_pid_init(&speed, &cfg);
elib_pid_set_setpoint(&speed, 1000.0f);
elib_pid_compute(&speed, encoder_speed(), &pwm);
```

## Tree and Cascade

### Two-stage cascade: speed outer, current inner

```c
elib_pid_t speed, current;
/* initialize both nodes, each with its own dt / limits / gains */

elib_pid_attach(&speed, &current);
elib_pid_set_setpoint(&speed, 1000.0f);

/* Let the outer loop compute once before startup so the chain has a valid output */
elib_pid_val_t u_speed;
elib_pid_compute(&speed, encoder_speed(), &u_speed);

/* The inner loop may now run at a higher rate; it reads speed.last_output as setpoint */
elib_pid_val_t pwm;
elib_pid_compute(&current, phase_current(), &pwm);
```

- Only a root needs an external setpoint; a child's effective setpoint is automatically `parent->last_output`;
- When the parent has no valid output (never computed or reset), the child returns `ELIB_PID_ERR_NOT_READY`; it never silently uses zero or an old value;
- An output of zero is a valid output once the parent has computed;
- Before the inner loop runs for the first time, the outer loop must be computed at least once, or use the feedforward alternate output below.

### One outer loop, several parallel inner loops

```c
elib_pid_attach(&speed, &current_a);
elib_pid_attach(&speed, &current_b);
```

The parent output is broadcast to all children; each child uses its own measurement and its own `dt`/rate. An inner loop that needs its own independent setpoint (for example the d-axis of FOC) is not attached; it remains a separate root and is set with `elib_pid_set_setpoint()`.

## Feedforward Alternate Output (open-loop startup/manual)

The user computes the alternate value, stores it and switches the output source:

```c
elib_pid_set_feedforward(&current, startup_current);   /* kept until changed */
elib_pid_set_output_source(&current, ELIB_PID_OUTPUT_FEEDFORWARD);

/* The speed outer loop is not required yet; the current node outputs startup_current */
elib_pid_val_t pwm;
elib_pid_compute(&current, phase_current(), &pwm);

/* Once the speed outer loop is ready */
elib_pid_set_setpoint(&speed, 1000.0f);
elib_pid_val_t u;
elib_pid_compute(&speed, encoder_speed(), &u);

elib_pid_set_output_source(&current, ELIB_PID_OUTPUT_PID);
elib_pid_compute(&current, phase_current(), &pwm);
```

Rules:

- `set_feedforward` only stores the value and never clears it; `set_output_source` only selects the source and never changes the value;
- In PID mode `feedforward` is not used; in FF mode the parent setpoint is ignored and PID state is not updated;
- Switching source clears the node's `has_output` until the next successful compute;
- Switching from FF back to PID requires the parent to already have a valid output, otherwise `NOT_READY` is returned;
- The alternate value is still clamped by `out_min/out_max` and reports `saturated` normally;
- No automatic bumpless transfer: reset or align the outer output before switching if needed.

## Fuzzy Tuning and Custom Algorithms

### Fuzzy-tuned PID (algorithm outside the library)

```c
/* User fuzzy rules run before the PID step */
fuzzy_update(error, delta_error, &kp, &ki, &kd);
elib_pid_set_gains(&pid, kp, ki, kd);
elib_pid_compute(&pid, measurement, &out);
```

The library only stores gains, validates configuration (`set_config`) and computes. There are no PID hooks and no fuzzy fields.

### Custom node (fuzzy controller/pre-feedforward stage, etc.)

A generic node enters the tree through one callback:

```c
typedef struct {
    elib_ctrl_node_t node;
    /* user state / extra inputs */
} my_node_t;

static elib_pid_err_t my_compute(elib_ctrl_node_t *node,
                                 elib_pid_val_t setpoint,
                                 elib_pid_val_t measurement,
                                 elib_pid_val_t *output)
{
    my_node_t *m = (my_node_t *)node->ctx;
    (void)setpoint; (void)measurement;
    *output = m->user_result;
    return ELIB_PID_OK;
}

my_node_t my;
elib_ctrl_init(&my.node, my_compute, &my);
/* set as root or attach below a parent */
```

- A custom node also has one scalar output; extra inputs/state live in its own `ctx`, and multiple outputs use user sideband data;
- `requires_parent` defaults to 1; a node that does not need the parent setpoint but must stay attached may clear it, otherwise make it a root;
- Custom node reset is user-managed; the library only provides compute and topology;
- A node has one parent; a multi-parent summing DAG is not supported. Combine several signals inside a user node.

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

Always validated: `mode`, `dt > 0`, `out_min < out_max`, `dead_zone >= 0`, anti-windup bits only contain defined bits.

Position additionally validates: `integral_min < integral_max`, `integral_sep_threshold >= 0`. Delta fields are ignored.

Incremental additionally validates: `delta_min <= delta_max` and they must not both be zero (otherwise the output is stuck forever); position fields are ignored.

- `set_config` validates and replaces the full configuration; a runtime mode change is refused; PID state, feedforward value and output source are not reset;
- `set_gains` changes only `kp/ki/kd`, performs no validation and does not reset state;
- `reset` clears PID state and output validity, but keeps configuration, feedforward value and output source;
- `init` resets all state and selects the PID output source by default.

## Core API

### Generic node/tree

| API | Description |
|-----|-------------|
| `elib_ctrl_init(node, compute, ctx)` | Initialize a generic node; `requires_parent` defaults to 1 |
| `elib_ctrl_attach(parent, child)` | Append child to the parent's child list; rejects self/cycles/already attached nodes |
| `elib_ctrl_detach(child)` | Remove child's parent link; child becomes a root |
| `elib_ctrl_splice_out(node)` | Remove this level: its children are re-parented to its parent (or become roots if it was a root) |
| `elib_ctrl_set_setpoint(node, sp)` | Root only; a child returns `NOT_ROOT` |
| `elib_ctrl_compute(node, measurement, output)` | Resolve setpoint, check parent output, call the `compute` callback, maintain `has_output` |

`elib_ctrl_node_t` exposes `setpoint`, `last_output`, `saturated`, `has_output` and `requires_parent`; `parent/first_child/next_sibling` form the tree; `compute`/`ctx` are the node implementation.

### PID

| API | Description |
|-----|-------------|
| `elib_pid_init(pid, cfg)` | Validate configuration, initialize node and PID state, default source PID |
| `elib_pid_deinit(pid)` | Mark uninitialized; tree links are unchanged |
| `elib_pid_reset(pid)` | Clear PID state and output validity; keep config/FF/source |
| `elib_pid_set_config(pid, cfg)` | Full configuration update; refuses a mode change |
| `elib_pid_set_gains(pid, kp, ki, kd)` | Update gains only |
| `elib_pid_set_feedforward(pid, ff)` | Store the persistent alternate output value |
| `elib_pid_set_output_source(pid, source)` | Switch between PID and FF alternate output |
| `elib_pid_compute(pid, measurement, output)` | Run one step; PID mode checks the parent, FF mode does not need it |
| `elib_pid_set_setpoint(pid, sp)` | PID root setpoint; passes `&pid->node` to the generic API internally |
| `elib_pid_attach(parent, child)` | PID-to-PID attach; mixed custom-node trees still use `elib_ctrl_attach` |
| `elib_pid_detach(pid)` | Detach a PID's parent link |
| `elib_pid_splice_out(pid)` | PID-handle form of `elib_ctrl_splice_out` |

PID-to-PID tree operations use these PID-handle wrappers, which internally take `&pid->node`. Custom nodes and mixed PID/custom topologies still use `elib_ctrl_*` with node pointers.

Error codes: `ELIB_PID_OK`, `ELIB_PID_ERR_INVALID_PARAM`, `ELIB_PID_ERR_NOT_INITIALIZED`, `ELIB_PID_ERR_NOT_READY`, `ELIB_PID_ERR_NOT_ROOT`.

## Behavior Rules

- **A single loop is a one-node tree**: the root has no parent; set its external setpoint with `elib_pid_set_setpoint(&pid, sp)`;
- **Child setpoint**: always `parent->last_output`; the child's own `setpoint` is unused and setting it returns `NOT_ROOT`;
- **Parent validity**: with `requires_parent == 1` and a parent without `has_output`, compute returns `NOT_READY`; any compute failure clears that node's `has_output`;
- **Saturation flag**: `saturated` is the clamping direction of the last output (-1 low limit, 0 not clamped, +1 high limit); the library does not automatically freeze the parent based on it; the application/custom node decides;
- **Multi-rate**: the library does not schedule; call the slow outer loop and fast inner loop separately. Before the inner loop starts, the outer loop must have computed once, or use FF alternate output;
- **Parallel inner loops**: the parent output is broadcast to every child; use independent roots (or a custom transform node) when they need different setpoints;
- **No tree-wide compute**: there is no recursive "compute the whole tree" call; the application calls each node at its own period;
- **FF state**: FF mode freezes PID state; switching back to PID is not automatically bumpless; reset or align the outer loop before switching if needed;
- **Static allocation**: all `elib_pid_t`, `elib_ctrl_node_t` and user nodes are caller-provided; the library never allocates or frees.

## Build and Test

No build system: add `include/` to the include path and add the two source files to the project.

```bash
# build the library (ARM)
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -c src/elib_pid.c src/elib_pid_tree.c

# compile tests (public header only)
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -c test/test_elib_pid.c

# host regression
gcc -std=c99 -Wall -Wextra -Werror -pedantic -Iinclude \
    test/test_elib_pid.c src/elib_pid.c src/elib_pid_tree.c -o t_pid
./t_pid
```

Expected output: `ALL PASSED (n checks)`.

Coverage: generic node/topology (attach, detach, splice, fan-out, parent validity and errors), configuration validation, position/incremental algorithm regressions, anti-windup/clamping/deadband/derivative placement/seed step/derivative filter, `set_gains`, FF alternate output and source switching, two/three-stage cascades, multi-rate, parallel inner loops, custom nodes, external fuzzy tuning.

## Migrating from v2

v3 is breaking:

- v2's `elib_pid_pos_*` / `elib_pid_inc_*` APIs and their separate `ctx` types are merged into `elib_pid_*` + `elib_pid_t`; the mode is `elib_pid_config_t.mode`;
- `compute` no longer takes a setpoint: a root uses `elib_pid_set_setpoint(&pid, sp)` and a child automatically uses the parent's output;
- v2's `elib_pid_pos_ctx_t` / `elib_pid_inc_ctx_t` and the old headers are removed;
- anti-windup flags are renamed to `ELIB_PID_AW_CLAMP` / `ELIB_PID_AW_CONDITION`;
- new tree base `elib_ctrl_node_t`, `elib_ctrl_*` APIs, `elib_pid_set_gains`, `elib_pid_set_feedforward` and `elib_pid_set_output_source`.

## License

MIT License
