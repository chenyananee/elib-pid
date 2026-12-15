/* elib_pid.h - tree-structured PID controller
 *
 * Design rules:
 *  - A PID controller is one node of a control forest. A single PID is just a
 *    root node with no parent/children. A serial cascade attaches a child to
 *    its upstream parent; the parent's last_output becomes the child's
 *    setpoint. A parent may have several children (parallel inner loops); its
 *    output is broadcast to all of them.
 *  - There is no tree-wide compute. The application calls compute on each node
 *    at its own rate and passes that node's own measurement. Every node keeps
 *    its own dt. The library has no timer and no scheduler.
 *  - Zero dynamic memory and no global state: nodes, configurations and user
 *    state are statically allocated by the caller.
 *  - The base node (elib_ctrl_node_t) is generic: arbitrary user algorithms can
 *    occupy tree positions through a compute callback. This library implements
 *    only PID (position and incremental); fuzzy/feedforward algorithms stay in
 *    user code.
 *  - A PID node outputs either its PID result or a persistent user supplied
 *    alternate value (feedforward/open-loop), selected at runtime.
 *  - A child that consumes the parent setpoint requires a valid parent output
 *    (parent->has_output). Clearing requires_parent opts out; PID feedforward
 *    mode clears it automatically.
 */
#ifndef ELIB_PID_H
#define ELIB_PID_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ELIB_PID_VERSION "3.1.0"

/* Auto-completes when undefined to float. Override with -D for another type
 * (fixed point, double, ...) supporting the four basic arithmetic operations
 * and comparisons. */
#ifndef ELIB_PID_VAL_T
#define ELIB_PID_VAL_T float
#endif

typedef ELIB_PID_VAL_T elib_pid_val_t;

typedef enum {
    ELIB_PID_OK = 0,
    ELIB_PID_ERR_INVALID_PARAM,   /* bad argument or rejected configuration */
    ELIB_PID_ERR_NOT_INITIALIZED, /* controller/node not initialized */
    ELIB_PID_ERR_NOT_READY,       /* parent has no valid output yet */
    ELIB_PID_ERR_NOT_ROOT         /* setpoint set on an attached node */
} elib_pid_err_t;

/* ---- derivative filter callback (incomplete differentiation) ----
 *
 * Receives the raw derivative (before kd multiplication), the control period
 * and the user context; returns the filtered value. Called once per step while
 * kd != 0 and history exists (never on the seeding step). NULL = no filter. */
typedef elib_pid_val_t (*elib_pid_d_filter_fn)(elib_pid_val_t raw_d,
                                               elib_pid_val_t dt,
                                               void *user_ctx);

/* Position-mode anti-windup bits (combinable; unknown bits are rejected). */
typedef enum {
    ELIB_PID_AW_CLAMP     = (1 << 0),  /* clamp the integral */
    ELIB_PID_AW_CONDITION = (1 << 1)   /* roll back integration when the
                                            unclamped output is out of range */
} elib_pid_anti_windup_t;

#define ELIB_PID_AW_MASK \
    ((uint8_t)(ELIB_PID_AW_CLAMP | ELIB_PID_AW_CONDITION))

typedef enum {
    ELIB_PID_MODE_POSITION = 0,
    ELIB_PID_MODE_INCREMENTAL = 1
} elib_pid_mode_t;

/* Shared PID configuration. It is copied into the controller at init and on
 * set_config; the mode is fixed after init and cannot be changed at runtime.
 *
 * Always validated:
 *  - mode is one of the two modes; dt > 0; out_min < out_max; dead_zone >= 0;
 *    anti_windup only contains defined bits.
 * Position mode also validates: integral_min < integral_max;
 * integral_sep_threshold >= 0. delta limits are ignored.
 * Incremental mode also validates: delta_min <= delta_max; delta_min and
 * delta_max must not both be zero. Integral fields are ignored.
 *
 * The delta fields reject the silent zero-output trap: clamp(delta,0,0) would
 * freeze the controller forever. To disable the rate limit use explicit large
 * values. */
typedef struct {
    elib_pid_mode_t mode;

    elib_pid_val_t kp;
    elib_pid_val_t ki;
    elib_pid_val_t kd;
    elib_pid_val_t dt;                  /* actual control period, > 0 */

    elib_pid_val_t dead_zone;           /* symmetric gate, >= 0; 0 disables */
    elib_pid_val_t out_min;
    elib_pid_val_t out_max;

    /* incremental mode */
    elib_pid_val_t delta_min;
    elib_pid_val_t delta_max;

    /* position mode */
    elib_pid_val_t integral_min;
    elib_pid_val_t integral_max;
    elib_pid_val_t integral_sep_threshold; /* 0 = no separation */
    uint8_t        anti_windup;

    uint8_t        d_on_meas;           /* nonzero: D on measurement */
    elib_pid_d_filter_fn d_filter_fn;   /* NULL = no filter */
    void          *d_filter_ctx;
} elib_pid_config_t;

/* ================================================================
 * Generic control node
 * ================================================================ */

typedef struct elib_ctrl_node elib_ctrl_node_t;

/* User/PID compute implementation. setpoint is the effective setpoint
 * (parent->last_output for a child, node->setpoint for a root). The callback
 * must write *output on success and may set node->saturated. */
typedef elib_pid_err_t (*elib_ctrl_compute_fn)(
    elib_ctrl_node_t *node,
    elib_pid_val_t setpoint,
    elib_pid_val_t measurement,
    elib_pid_val_t *output);

/* One node of the control forest. All storage is caller supplied.
 *
 * Fields maintained by the library: setpoint (via set_setpoint),
 * last_output, saturated, has_output, requires_parent (except that custom
 * nodes may clear it), parent/first_child/next_sibling.
 * ctx belongs to the implementation: a PID node points it at its elib_pid_t;
 * a user node can use it for its own state. */
struct elib_ctrl_node {
    elib_pid_val_t setpoint;       /* root only: external setpoint */
    elib_pid_val_t last_output;    /* last successful compute result */
    int8_t         saturated;      /* -1 low clamp, 0 none, +1 high clamp */
    uint8_t        has_output;     /* last compute succeeded */
    uint8_t        requires_parent;/* 1: parent must have valid output */
    elib_ctrl_node_t *parent;
    elib_ctrl_node_t *first_child;
    elib_ctrl_node_t *next_sibling;
    elib_ctrl_compute_fn compute;  /* NULL until initialized */
    void *ctx;
};

/* Initialize a generic node: clears all fields, sets compute/ctx and
 * requires_parent = 1. A node must be initialized before attach.
 * Returns INVALID_PARAM for NULL node/compute. */
elib_pid_err_t elib_ctrl_init(elib_ctrl_node_t *node,
                              elib_ctrl_compute_fn compute,
                              void *ctx);

/* Attach child below parent as the last child. Rejects NULL/self/already
 * attached/cycle and nodes without compute. Does not compute or reset states;
 * the new setpoint source takes effect on the next child compute. */
elib_pid_err_t elib_ctrl_attach(elib_ctrl_node_t *parent,
                                elib_ctrl_node_t *child);

/* Detach child from its parent; the child becomes a root. No-op for a root.
 * The child keeps its own children. */
elib_pid_err_t elib_ctrl_detach(elib_ctrl_node_t *child);

/* Remove node from the tree while keeping its children in place: the node's
 * children are re-parented to the node's parent (or become roots when the node
 * was a root), and the node becomes a leaf root. No state is reset. */
elib_pid_err_t elib_ctrl_splice_out(elib_ctrl_node_t *node);

/* Set the external setpoint of a root node. Returns NOT_ROOT when the node has
 * a parent; a root's setpoint may be 0. */
elib_pid_err_t elib_ctrl_set_setpoint(elib_ctrl_node_t *node,
                                      elib_pid_val_t sp);

/* Run one step of the node. Resolves setpoint (parent output or own), enforces
 * parent validity when requires_parent != 0, invokes node->compute, stores
 * last_output and sets/clears has_output. On any error has_output is cleared.
 * has_output is set only by a successful compute. */
elib_pid_err_t elib_ctrl_compute(elib_ctrl_node_t *node,
                                 elib_pid_val_t measurement,
                                 elib_pid_val_t *output);

/* ================================================================
 * PID node
 * ================================================================ */

typedef enum {
    ELIB_PID_OUTPUT_PID = 0,          /* default: PID result */
    ELIB_PID_OUTPUT_FEEDFORWARD = 1   /* alternate value, PID skipped */
} elib_pid_output_source_t;

/* A unified PID controller. The node member is the tree handle: use
 * &pid.node for elib_ctrl_* operations. kp/ki/kd are shared by both modes. */
typedef struct elib_pid {
    elib_ctrl_node_t node;

    elib_pid_config_t cfg;

    /* position state */
    elib_pid_val_t integral;

    /* shared/incremental history */
    elib_pid_val_t prev_error;
    elib_pid_val_t prev2_error;
    elib_pid_val_t prev_measurement;
    elib_pid_val_t prev2_measurement;
    elib_pid_val_t prev_output;

    /* feedforward/open-loop output */
    elib_pid_val_t feedforward;

    uint8_t initialized;
    uint8_t first_step;
    elib_pid_output_source_t source;
} elib_pid_t;

/* Initialize a PID node. Validates cfg completely; mode is fixed afterwards.
 * Clears all PID/feedforward state and selects the PID output source.
 * The node must not be linked yet. */
elib_pid_err_t elib_pid_init(elib_pid_t *pid, const elib_pid_config_t *cfg);

/* Mark the PID uninitialized; tree links are not changed. */
void elib_pid_deinit(elib_pid_t *pid);

/* Reset PID internal state (integral, derivative history, incremental output,
 * seeding step) and clear the node output validity. Keeps configuration,
 * feedforward value and output source. */
elib_pid_err_t elib_pid_reset(elib_pid_t *pid);

/* Replace the full configuration. Validates it; refuses a mode change.
 * Does not reset PID state, feedforward value or output source. */
elib_pid_err_t elib_pid_set_config(elib_pid_t *pid,
                                   const elib_pid_config_t *cfg);

/* Update only kp/ki/kd (no other field). Does not reset state. */
elib_pid_err_t elib_pid_set_gains(elib_pid_t *pid,
                                  elib_pid_val_t kp,
                                  elib_pid_val_t ki,
                                  elib_pid_val_t kd);

/* Store the persistent alternate output value. It is used only while the
 * output source is ELIB_PID_OUTPUT_FEEDFORWARD; setting it does not change the
 * source. The value is not cleared by compute/reset/config updates. */
elib_pid_err_t elib_pid_set_feedforward(elib_pid_t *pid,
                                        elib_pid_val_t feedforward);

/* Select PID or alternate output. In feedforward mode compute outputs
 * clamp(feedforward, out_min, out_max), skips P/I/D (PID state is frozen) and
 * ignores the parent setpoint requirement. Switching source clears the node's
 * has_output until the next successful compute. */
elib_pid_err_t elib_pid_set_output_source(elib_pid_t *pid,
                                          elib_pid_output_source_t source);

/* Run one PID step. In PID mode a child needs a parent with has_output;
 * returns NOT_READY otherwise (and clears has_output). In feedforward mode the
 * parent is not required and PID state is untouched. */
elib_pid_err_t elib_pid_compute(elib_pid_t *pid,
                                elib_pid_val_t measurement,
                                elib_pid_val_t *output);

/* PID-handle convenience wrappers for the generic node operations. They only
 * cover PID-to-PID tree operations and internally pass &pid->node to
 * elib_ctrl_*. Mixed PID/custom-node trees still use elib_ctrl_* directly. */
elib_pid_err_t elib_pid_set_setpoint(elib_pid_t *pid, elib_pid_val_t sp);
elib_pid_err_t elib_pid_attach(elib_pid_t *parent, elib_pid_t *child);
elib_pid_err_t elib_pid_detach(elib_pid_t *pid);
elib_pid_err_t elib_pid_splice_out(elib_pid_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* ELIB_PID_H */
