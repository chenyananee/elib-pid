/* test_elib_pid.c - v3 tree PID regression tests (public API only) */
#include "elib_pid.h"

#include <stdio.h>
#include <string.h>

static int g_checks;
static int g_failures;

#define CHECK(cond)                                                       \
    do {                                                                  \
        ++g_checks;                                                       \
        if (!(cond)) {                                                    \
            ++g_failures;                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                 \
    } while (0)

#define CHECK_EQ(actual, expected)                                        \
    do {                                                                  \
        int a_ = (int)(actual);                                           \
        int e_ = (int)(expected);                                         \
        ++g_checks;                                                       \
        if (a_ != e_) {                                                   \
            ++g_failures;                                                 \
            printf("FAIL %s:%d: %s == %d, expected %d\n",                 \
                   __FILE__, __LINE__, #actual, a_, e_);                  \
        }                                                                 \
    } while (0)

#define CHECK_NEAR(actual, expected)                                      \
    do {                                                                  \
        elib_pid_val_t a_ = (elib_pid_val_t)(actual);                     \
        elib_pid_val_t e_ = (elib_pid_val_t)(expected);                   \
        elib_pid_val_t d_ = a_ - e_;                                      \
        ++g_checks;                                                       \
        if (!(d_ < (elib_pid_val_t)0.0001 &&                              \
              d_ > (elib_pid_val_t)-0.0001)) {                            \
            ++g_failures;                                                 \
            printf("FAIL %s:%d: %s == %f, expected %f\n",                 \
                   __FILE__, __LINE__, #actual, (double)a_, (double)e_);  \
        }                                                                 \
    } while (0)

#define RUN_TEST(fn)                                                      \
    do {                                                                  \
        printf("-- %s\n", #fn);                                           \
        fn();                                                             \
    } while (0)

/* ---- generic test node ------------------------------------------------- */

typedef struct {
    elib_ctrl_node_t node;
    elib_pid_val_t last_setpoint;
    elib_pid_val_t output_bias;
    int calls;
    elib_pid_err_t rc;
} test_node_t;

static elib_pid_err_t test_node_compute(elib_ctrl_node_t *node,
                                        elib_pid_val_t setpoint,
                                        elib_pid_val_t measurement,
                                        elib_pid_val_t *output)
{
    test_node_t *t = (test_node_t *)node->ctx;

    (void)measurement;
    ++t->calls;
    t->last_setpoint = setpoint;
    if (t->rc != ELIB_PID_OK) {
        return t->rc;
    }
    *output = setpoint + t->output_bias;
    return ELIB_PID_OK;
}

static void test_node_init(test_node_t *t, elib_pid_val_t bias)
{
    (void)memset(t, 0, sizeof(*t));
    t->output_bias = bias;
    t->rc = ELIB_PID_OK;
    CHECK_EQ(elib_ctrl_init(&t->node, test_node_compute, t), ELIB_PID_OK);
}

/* ---- configuration helpers -------------------------------------------- */

static elib_pid_config_t position_config(void)
{
    elib_pid_config_t c;

    (void)memset(&c, 0, sizeof(c));
    c.mode = ELIB_PID_MODE_POSITION;
    c.kp = (elib_pid_val_t)1;
    c.dt = (elib_pid_val_t)1;
    c.out_min = (elib_pid_val_t)-100;
    c.out_max = (elib_pid_val_t)100;
    c.integral_min = (elib_pid_val_t)-100;
    c.integral_max = (elib_pid_val_t)100;
    return c;
}

static elib_pid_config_t incremental_config(void)
{
    elib_pid_config_t c;

    (void)memset(&c, 0, sizeof(c));
    c.mode = ELIB_PID_MODE_INCREMENTAL;
    c.kp = (elib_pid_val_t)1;
    c.dt = (elib_pid_val_t)1;
    c.out_min = (elib_pid_val_t)-100;
    c.out_max = (elib_pid_val_t)100;
    c.delta_min = (elib_pid_val_t)-100;
    c.delta_max = (elib_pid_val_t)100;
    return c;
}

/* ---- generic node ------------------------------------------------------ */

static void test_ctrl_init_errors(void)
{
    test_node_t t;
    elib_ctrl_node_t node;

    (void)memset(&t, 0, sizeof(t));
    CHECK_EQ(elib_ctrl_init(NULL, test_node_compute, &t),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_init(&node, NULL, &t),
             ELIB_PID_ERR_INVALID_PARAM);

    (void)memset(&node, 0, sizeof(node));
    CHECK_EQ(elib_ctrl_init(&node, test_node_compute, &t), ELIB_PID_OK);
    CHECK(node.compute == test_node_compute);
    CHECK(node.ctx == &t);
    CHECK(node.parent == NULL);
    CHECK(node.first_child == NULL);
    CHECK(node.next_sibling == NULL);
    CHECK_EQ(node.has_output, 0);
    CHECK_EQ(node.requires_parent, 1);
    CHECK_NEAR(node.setpoint, 0);
    CHECK_NEAR(node.last_output, 0);

    CHECK_EQ(elib_ctrl_compute(NULL, (elib_pid_val_t)0, &node.last_output),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_compute(&node, (elib_pid_val_t)0, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_ctrl_set_setpoint(void)
{
    test_node_t a;
    test_node_t b;
    elib_ctrl_node_t uninit;

    test_node_init(&a, (elib_pid_val_t)0);
    test_node_init(&b, (elib_pid_val_t)0);

    CHECK_EQ(elib_ctrl_set_setpoint(NULL, (elib_pid_val_t)1),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_set_setpoint(&a.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_NEAR(a.node.setpoint, 10);

    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&b.node, (elib_pid_val_t)10),
             ELIB_PID_ERR_NOT_ROOT);
    CHECK_EQ(elib_ctrl_set_setpoint(&a.node, (elib_pid_val_t)20),
             ELIB_PID_OK);

    (void)memset(&uninit, 0, sizeof(uninit));
    CHECK_EQ(elib_ctrl_set_setpoint(&uninit, (elib_pid_val_t)1),
             ELIB_PID_ERR_NOT_INITIALIZED);
}

static void test_ctrl_attach_errors(void)
{
    test_node_t a;
    test_node_t b;
    test_node_t c;
    elib_ctrl_node_t uninit;

    test_node_init(&a, (elib_pid_val_t)0);
    test_node_init(&b, (elib_pid_val_t)0);
    test_node_init(&c, (elib_pid_val_t)0);
    (void)memset(&uninit, 0, sizeof(uninit));

    CHECK_EQ(elib_ctrl_attach(NULL, &b.node),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_attach(&a.node, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_attach(&a.node, &a.node),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_attach(&uninit, &b.node),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK(b.node.parent == &a.node);
    CHECK(a.node.first_child == &b.node);
    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_attach(&b.node, &a.node),
             ELIB_PID_ERR_INVALID_PARAM);

    CHECK_EQ(elib_ctrl_attach(&a.node, &c.node), ELIB_PID_OK);
    CHECK(a.node.first_child == &b.node);
    CHECK(b.node.next_sibling == &c.node);
}

static void test_ctrl_compute_custom(void)
{
    test_node_t a;
    test_node_t b;
    elib_pid_val_t out;

    test_node_init(&a, (elib_pid_val_t)2);
    test_node_init(&b, (elib_pid_val_t)4);

    CHECK_EQ(elib_ctrl_set_setpoint(&a.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_compute(&a.node, (elib_pid_val_t)5, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 12);
    CHECK_NEAR(a.node.last_output, 12);
    CHECK_EQ(a.node.has_output, 1);
    CHECK_EQ(a.calls, 1);
    CHECK_NEAR(a.last_setpoint, 10);

    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_compute(&b.node, (elib_pid_val_t)1, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 16);
    CHECK_NEAR(b.last_setpoint, 12);
    CHECK_EQ(b.node.has_output, 1);
}

static void test_ctrl_parent_not_ready(void)
{
    test_node_t parent;
    test_node_t child;
    elib_pid_val_t out;

    test_node_init(&parent, (elib_pid_val_t)0);
    test_node_init(&child, (elib_pid_val_t)3);
    CHECK_EQ(elib_ctrl_attach(&parent.node, &child.node), ELIB_PID_OK);

    CHECK_EQ(elib_ctrl_compute(&child.node, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_READY);
    CHECK_EQ(child.node.has_output, 0);
    CHECK_EQ(child.calls, 0);

    CHECK_EQ(elib_ctrl_compute(&parent.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_EQ(parent.node.has_output, 1);
    CHECK_EQ(elib_ctrl_compute(&child.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_EQ(child.node.has_output, 1);

    /* A computed parent output of zero is valid. */
    CHECK_NEAR(parent.node.last_output, 0);
    CHECK_EQ(elib_ctrl_compute(&child.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);

    /* Explicit opt-out: no parent output needed. */
    parent.node.has_output = 0u;
    child.node.requires_parent = 0u;
    CHECK_EQ(elib_ctrl_compute(&child.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
}

static void test_ctrl_error_clears_output(void)
{
    test_node_t t;
    elib_pid_val_t out;

    test_node_init(&t, (elib_pid_val_t)1);
    CHECK_EQ(elib_ctrl_compute(&t.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_EQ(t.node.has_output, 1);

    t.rc = ELIB_PID_ERR_INVALID_PARAM;
    CHECK_EQ(elib_ctrl_compute(&t.node, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(t.node.has_output, 0);

    t.rc = ELIB_PID_OK;
    CHECK_EQ(elib_ctrl_compute(&t.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_EQ(t.node.has_output, 1);
}

static void test_ctrl_detach(void)
{
    test_node_t a;
    test_node_t b;
    test_node_t c;

    test_node_init(&a, (elib_pid_val_t)0);
    test_node_init(&b, (elib_pid_val_t)0);
    test_node_init(&c, (elib_pid_val_t)0);

    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&a.node, &c.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_detach(NULL), ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_ctrl_detach(&b.node), ELIB_PID_OK);
    CHECK(b.node.parent == NULL);
    CHECK(b.node.next_sibling == NULL);
    CHECK(a.node.first_child == &c.node);
    CHECK_EQ(elib_ctrl_detach(&a.node), ELIB_PID_OK);
}

static void test_ctrl_splice(void)
{
    test_node_t a;
    test_node_t b;
    test_node_t c;
    test_node_t d;

    test_node_init(&a, (elib_pid_val_t)0);
    test_node_init(&b, (elib_pid_val_t)0);
    test_node_init(&c, (elib_pid_val_t)0);
    test_node_init(&d, (elib_pid_val_t)0);

    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&a.node, &d.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&b.node, &c.node), ELIB_PID_OK);

    CHECK_EQ(elib_ctrl_splice_out(&b.node), ELIB_PID_OK);
    CHECK(b.node.parent == NULL);
    CHECK(b.node.first_child == NULL);
    CHECK(b.node.parent == NULL);
    CHECK(c.node.parent == &a.node);
    CHECK(a.node.first_child == &d.node);
    CHECK(d.node.next_sibling == &c.node);

    CHECK_EQ(elib_ctrl_splice_out(NULL), ELIB_PID_ERR_INVALID_PARAM);

    /* Splice a root: its children become roots. */
    test_node_init(&a, (elib_pid_val_t)0);
    test_node_init(&b, (elib_pid_val_t)0);
    test_node_init(&c, (elib_pid_val_t)0);
    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&a.node, &c.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_splice_out(&a.node), ELIB_PID_OK);
    CHECK(a.node.first_child == NULL);
    CHECK(b.node.parent == NULL);
    CHECK(c.node.parent == NULL);
}

static void test_ctrl_fanout(void)
{
    test_node_t a;
    test_node_t b;
    test_node_t c;
    elib_pid_val_t out;

    test_node_init(&a, (elib_pid_val_t)0);
    test_node_init(&b, (elib_pid_val_t)1);
    test_node_init(&c, (elib_pid_val_t)2);
    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&a.node, &c.node), ELIB_PID_OK);

    CHECK_EQ(elib_ctrl_set_setpoint(&a.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_compute(&a.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_compute(&b.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(b.last_setpoint, 10);
    CHECK_NEAR(out, 11);
    CHECK_EQ(elib_ctrl_compute(&c.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(c.last_setpoint, 10);
    CHECK_NEAR(out, 12);
}

/* ---- PID configuration ------------------------------------------------- */

static void test_pid_init_errors(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg;

    (void)memset(&pid, 0, sizeof(pid));
    cfg = position_config();

    CHECK_EQ(elib_pid_init(NULL, &cfg), ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_init(&pid, NULL), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.dt = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.out_min = cfg.out_max;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.out_min = (elib_pid_val_t)2;
    cfg.out_max = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.dead_zone = (elib_pid_val_t)-1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.mode = (elib_pid_mode_t)2;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.anti_windup = (uint8_t)0x80;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.integral_min = cfg.integral_max;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.integral_sep_threshold = (elib_pid_val_t)-1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = incremental_config();
    cfg.delta_min = cfg.delta_max = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    cfg = incremental_config();
    cfg.delta_min = (elib_pid_val_t)2;
    cfg.delta_max = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_ERR_INVALID_PARAM);

    /* Inactive-mode fields are ignored. */
    cfg = incremental_config();
    cfg.integral_min = cfg.integral_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    cfg = position_config();
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_pid_init_state(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    (void)memset(&pid, 0, sizeof(pid));
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(pid.initialized, 1);
    CHECK(pid.node.compute != NULL);
    CHECK(pid.node.ctx == &pid);
    CHECK_EQ(pid.node.has_output, 0);
    CHECK_EQ(pid.node.requires_parent, 1);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_PID);
    CHECK_NEAR(pid.feedforward, 0);
    CHECK_EQ(pid.first_step, 1);
    CHECK(pid.node.parent == NULL);

    elib_pid_deinit(&pid);
    CHECK_EQ(pid.initialized, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_reset(&pid), ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_set_gains(&pid, 1, 1, 1),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_set_feedforward(&pid, 1),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_FEEDFORWARD),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_set_config(&pid, &cfg),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_compute(NULL, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_reset(NULL), ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_output_source(NULL, ELIB_PID_OUTPUT_PID),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_pid_set_config(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_config_t bad;
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    cfg.kp = (elib_pid_val_t)2;
    CHECK_EQ(elib_pid_set_config(&pid, &cfg), ELIB_PID_OK);
    CHECK_NEAR(pid.cfg.kp, 2);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);

    bad = cfg;
    bad.dt = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_set_config(&pid, &bad),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_NEAR(pid.cfg.kp, 2);

    bad = incremental_config();
    CHECK_EQ(elib_pid_set_config(&pid, &bad),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_NEAR(pid.cfg.kp, 2);

    CHECK_EQ(elib_pid_set_config(NULL, &cfg),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_config(&pid, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_pid_set_gains(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    CHECK_EQ(elib_pid_set_gains(&pid, (elib_pid_val_t)2,
                                (elib_pid_val_t)0, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_NEAR(pid.cfg.kp, 2);
    CHECK_NEAR(pid.cfg.ki, 0);
    CHECK_NEAR(pid.cfg.kd, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);

    CHECK_EQ(elib_pid_set_gains(NULL, 1, 1, 1),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_gains(&pid, 1, 1, 1), ELIB_PID_OK);
}

/* ---- position PID ------------------------------------------------------ */

static void test_pos_p_only(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)2;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);
    CHECK_EQ(pid.node.saturated, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)2, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 16);
}

static void test_pos_integral(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    cfg.dt = (elib_pid_val_t)0.1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_NEAR(pid.integral, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 2);
    CHECK_NEAR(pid.integral, 2);
}

static void test_pos_separation(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    cfg.integral_sep_threshold = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_NEAR(pid.integral, 0);

    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)5),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_NEAR(pid.integral, 5);
}

static void test_pos_aw_clamp(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    cfg.integral_min = (elib_pid_val_t)-0.5;
    cfg.integral_max = (elib_pid_val_t)0.5;
    cfg.anti_windup = (uint8_t)ELIB_PID_AW_CLAMP;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0.5);
    CHECK_NEAR(pid.integral, 0.5);
}

static void test_pos_aw_condition(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    cfg.ki = (elib_pid_val_t)1;
    cfg.out_min = (elib_pid_val_t)-1;
    cfg.out_max = (elib_pid_val_t)1;
    cfg.anti_windup = (uint8_t)ELIB_PID_AW_CONDITION;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_NEAR(pid.integral, 0);
    CHECK_EQ(pid.node.saturated, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_NEAR(pid.integral, 0);
}

static void test_pos_output_clamp(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    cfg.out_min = (elib_pid_val_t)-5;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(pid.node.saturated, 1);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)-10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, -5);
    CHECK_EQ(pid.node.saturated, -1);
}

static void test_pos_dead_zone(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    cfg.dead_zone = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)9.5, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)20),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)9.5, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 10.5);
}

static void test_pos_derivative_error(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)20),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_pos_derivative_measurement(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    cfg.d_on_meas = 1u;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);

    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)20),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)2, &out), ELIB_PID_OK);
    CHECK_NEAR(out, -2);
}

static int g_filter_calls;

static elib_pid_val_t test_filter(elib_pid_val_t raw_d,
                                  elib_pid_val_t dt,
                                  void *ctx)
{
    int *calls = (int *)ctx;

    (void)dt;
    ++(*calls);
    return raw_d * (elib_pid_val_t)2;
}

static void test_pos_derivative_filter(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    g_filter_calls = 0;
    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    cfg.d_on_meas = 1u;
    cfg.d_filter_fn = test_filter;
    cfg.d_filter_ctx = &g_filter_calls;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(g_filter_calls, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)2, &out), ELIB_PID_OK);
    CHECK_EQ(g_filter_calls, 1);
    CHECK_NEAR(out, -4);
}

static void test_pos_reset(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 10);
    CHECK_EQ(elib_pid_reset(&pid), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 0);
    CHECK_NEAR(pid.prev_error, 0);
    CHECK_NEAR(pid.prev_measurement, 0);
    CHECK_EQ(pid.first_step, 1);
    CHECK_EQ(pid.node.has_output, 0);
    CHECK_NEAR(pid.cfg.ki, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

/* ---- incremental PID --------------------------------------------------- */

static void test_inc_first_step(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_inc_delta_clamp(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    cfg.delta_min = (elib_pid_val_t)-1;
    cfg.delta_max = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_inc_output_clamp(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    cfg.out_min = (elib_pid_val_t)0;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(pid.node.saturated, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(pid.node.saturated, 0);
}

static void test_inc_derivative(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    cfg.d_on_meas = 1u;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)1, &out), ELIB_PID_OK);
    CHECK_NEAR(out, -1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)1, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_inc_reset(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(pid.prev_output, 10);
    CHECK_EQ(elib_pid_reset(&pid), ELIB_PID_OK);
    CHECK_NEAR(pid.prev_output, 0);
    CHECK_NEAR(pid.prev_error, 0);
    CHECK_NEAR(pid.prev2_error, 0);
    CHECK_NEAR(pid.prev_measurement, 0);
    CHECK_NEAR(pid.prev2_measurement, 0);
    CHECK_EQ(pid.first_step, 1);
    CHECK_EQ(pid.node.has_output, 0);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

/* ---- feedforward / alternate output ------------------------------------ */

static void test_ff_output_and_clamp(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.out_min = (elib_pid_val_t)-10;
    cfg.out_max = (elib_pid_val_t)10;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_feedforward(&pid, (elib_pid_val_t)3),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_FEEDFORWARD),
             ELIB_PID_OK);
    CHECK_EQ(pid.node.requires_parent, 0);
    CHECK_EQ(pid.node.has_output, 0);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)123, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 3);
    CHECK_EQ(pid.node.has_output, 1);
    CHECK_EQ(pid.node.saturated, 0);

    CHECK_EQ(elib_pid_set_feedforward(&pid, (elib_pid_val_t)20),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(pid.node.saturated, 1);

    CHECK_EQ(elib_pid_set_feedforward(&pid, (elib_pid_val_t)-20),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, -10);
    CHECK_EQ(pid.node.saturated, -1);

    CHECK_EQ(elib_pid_set_output_source(&pid, (elib_pid_output_source_t)5),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_feedforward(NULL, 1),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_output_source(NULL, ELIB_PID_OUTPUT_PID),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_ff_state_frozen(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 10);

    CHECK_EQ(elib_pid_set_feedforward(&pid, (elib_pid_val_t)2),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_FEEDFORWARD),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 2);
    CHECK_NEAR(pid.integral, 10);
    CHECK_NEAR(pid.prev_error, 10);
    CHECK_EQ(pid.first_step, 0);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)99, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 2);
    CHECK_NEAR(pid.integral, 10);
}

static void test_ff_preserved_by_config_and_reset(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_feedforward(&pid, (elib_pid_val_t)2),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_FEEDFORWARD),
             ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 2);

    cfg.kp = (elib_pid_val_t)7;
    CHECK_EQ(elib_pid_set_config(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_FEEDFORWARD);
    CHECK_NEAR(pid.feedforward, 2);
    CHECK_NEAR(pid.cfg.kp, 7);

    CHECK_EQ(elib_pid_set_gains(&pid, (elib_pid_val_t)3,
                                (elib_pid_val_t)0, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_FEEDFORWARD);
    CHECK_NEAR(pid.feedforward, 2);

    CHECK_EQ(elib_pid_reset(&pid), ELIB_PID_OK);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_FEEDFORWARD);
    CHECK_NEAR(pid.feedforward, 2);
    CHECK_EQ(pid.node.requires_parent, 0);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 2);
    CHECK_EQ(pid.node.has_output, 1);
}

static void test_ff_bypasses_parent(void)
{
    elib_pid_t outer;
    elib_pid_t inner;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&outer, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&outer.node, &inner.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&outer.node, (elib_pid_val_t)10),
             ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_feedforward(&inner, (elib_pid_val_t)5),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&inner,
                                        ELIB_PID_OUTPUT_FEEDFORWARD),
             ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_compute(&inner.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(outer.node.has_output, 0);
    CHECK_EQ(elib_ctrl_compute(&outer.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_output_source(&inner, ELIB_PID_OUTPUT_PID),
             ELIB_PID_OK);
    CHECK_EQ(inner.node.requires_parent, 1);
    CHECK_EQ(inner.node.has_output, 0);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_parent_ready_rules(void)
{
    elib_pid_t outer;
    elib_pid_t inner;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&outer, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&outer.node, &inner.node), ELIB_PID_OK);

    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_READY);
    CHECK_EQ(inner.node.has_output, 0);

    CHECK_EQ(elib_ctrl_set_setpoint(&outer.node, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

/* ---- cascade / custom nodes -------------------------------------------- */

static void test_pid_wrappers(void)
{
    elib_pid_t outer;
    elib_pid_t mid;
    elib_pid_t inner;
    elib_pid_config_t cfg = position_config();

    CHECK_EQ(elib_pid_init(&outer, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&mid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg), ELIB_PID_OK);

    CHECK_EQ(elib_pid_attach(&outer, &mid), ELIB_PID_OK);
    CHECK_EQ(elib_pid_attach(&mid, &inner), ELIB_PID_OK);
    CHECK(mid.node.parent == &outer.node);
    CHECK(inner.node.parent == &mid.node);

    CHECK_EQ(elib_pid_set_setpoint(&outer, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_setpoint(&mid, (elib_pid_val_t)10),
             ELIB_PID_ERR_NOT_ROOT);
    CHECK_EQ(elib_pid_attach(&outer, &mid),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_attach(&mid, &mid),
             ELIB_PID_ERR_INVALID_PARAM);

    CHECK_EQ(elib_pid_splice_out(&mid), ELIB_PID_OK);
    CHECK(mid.node.parent == NULL);
    CHECK(mid.node.first_child == NULL);
    CHECK(inner.node.parent == &outer.node);

    CHECK_EQ(elib_pid_detach(&inner), ELIB_PID_OK);
    CHECK(inner.node.parent == NULL);
    CHECK(outer.node.first_child == NULL);

    CHECK_EQ(elib_pid_set_setpoint(NULL, (elib_pid_val_t)1),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_attach(NULL, &mid),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_attach(&outer, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_detach(NULL), ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_splice_out(NULL), ELIB_PID_ERR_INVALID_PARAM);
}

static void test_cascade_serial(void)
{
    elib_pid_t outer;
    elib_pid_t inner;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&outer, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&outer.node, &inner.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&outer.node, (elib_pid_val_t)10),
             ELIB_PID_OK);

    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    /* Inner runs more often than outer with the same parent output. */
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)10, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_cascade_three_level(void)
{
    elib_pid_t a;
    elib_pid_t b;
    elib_pid_t c;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&a, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&a.node, &b.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&b.node, &c.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&a.node, (elib_pid_val_t)10),
             ELIB_PID_OK);

    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&c, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_cascade_fanout(void)
{
    elib_pid_t outer;
    elib_pid_t c1;
    elib_pid_t c2;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&outer, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c1, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c2, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&outer.node, &c1.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&outer.node, &c2.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&outer.node, (elib_pid_val_t)10),
             ELIB_PID_OK);

    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&c1, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&c2, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_cascade_custom_node(void)
{
    test_node_t shaper;
    elib_pid_t inner;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    test_node_init(&shaper, (elib_pid_val_t)5);
    CHECK_EQ(elib_pid_init(&inner, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_attach(&shaper.node, &inner.node), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&shaper.node, (elib_pid_val_t)10),
             ELIB_PID_OK);

    CHECK_EQ(elib_ctrl_compute(&shaper.node, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 15);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 15);
}

static void test_fuzzy_tuning_external(void)
{
    elib_pid_t pid;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;
    elib_pid_val_t kp;
    elib_pid_val_t ki;
    elib_pid_val_t kd;

    cfg.kp = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg), ELIB_PID_OK);
    CHECK_EQ(elib_ctrl_set_setpoint(&pid.node, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    /* user fuzzy logic runs outside and updates gains before compute */
    kp = (elib_pid_val_t)2;
    ki = (elib_pid_val_t)0;
    kd = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_set_gains(&pid, kp, ki, kd), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);
}

int main(void)
{
    (void)setvbuf(stdout, NULL, _IONBF, 0);

    RUN_TEST(test_ctrl_init_errors);
    RUN_TEST(test_ctrl_set_setpoint);
    RUN_TEST(test_ctrl_attach_errors);
    RUN_TEST(test_ctrl_compute_custom);
    RUN_TEST(test_ctrl_parent_not_ready);
    RUN_TEST(test_ctrl_error_clears_output);
    RUN_TEST(test_ctrl_detach);
    RUN_TEST(test_ctrl_splice);
    RUN_TEST(test_ctrl_fanout);

    RUN_TEST(test_pid_init_errors);
    RUN_TEST(test_pid_init_state);
    RUN_TEST(test_pid_set_config);
    RUN_TEST(test_pid_set_gains);

    RUN_TEST(test_pos_p_only);
    RUN_TEST(test_pos_integral);
    RUN_TEST(test_pos_separation);
    RUN_TEST(test_pos_aw_clamp);
    RUN_TEST(test_pos_aw_condition);
    RUN_TEST(test_pos_output_clamp);
    RUN_TEST(test_pos_dead_zone);
    RUN_TEST(test_pos_derivative_error);
    RUN_TEST(test_pos_derivative_measurement);
    RUN_TEST(test_pos_derivative_filter);
    RUN_TEST(test_pos_reset);

    RUN_TEST(test_inc_first_step);
    RUN_TEST(test_inc_delta_clamp);
    RUN_TEST(test_inc_output_clamp);
    RUN_TEST(test_inc_derivative);
    RUN_TEST(test_inc_reset);

    RUN_TEST(test_ff_output_and_clamp);
    RUN_TEST(test_ff_state_frozen);
    RUN_TEST(test_ff_preserved_by_config_and_reset);
    RUN_TEST(test_ff_bypasses_parent);
    RUN_TEST(test_parent_ready_rules);

    RUN_TEST(test_pid_wrappers);
    RUN_TEST(test_cascade_serial);
    RUN_TEST(test_cascade_three_level);
    RUN_TEST(test_cascade_fanout);
    RUN_TEST(test_cascade_custom_node);
    RUN_TEST(test_fuzzy_tuning_external);

    if (g_failures == 0) {
        printf("ALL PASSED (%d checks)\n", g_checks);
        return 0;
    }
    printf("FAILED: %d failure(s) out of %d checks\n", g_failures, g_checks);
    return 1;
}
