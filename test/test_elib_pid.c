/* test_elib_pid.c - v4 object/hooks regression tests (public API only) */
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

/* ---- hook helpers ------------------------------------------------------ */

static int g_pre_calls;
static int g_over_calls;
static int g_out_calls;

static elib_pid_t *g_pre_pid;
static elib_pid_t *g_over_pid;
static elib_pid_t *g_out_pid;

static elib_pid_val_t g_pre_sp;
static elib_pid_val_t g_pre_m;
static elib_pid_val_t g_over_sp;
static elib_pid_val_t g_over_m;
static elib_pid_val_t g_out_sp;
static elib_pid_val_t g_out_m;
static elib_pid_val_t g_out_seen;

static elib_pid_err_t g_pre_rc;
static elib_pid_err_t g_over_rc;
static elib_pid_err_t g_out_rc;

static int g_pre_set_gain;
static elib_pid_val_t g_pre_gain;
static int g_pre_set_target;
static elib_pid_val_t g_pre_target;
static int g_pre_set_source;
static elib_pid_output_source_t g_pre_source;
static int g_pre_set_overwrite;
static elib_pid_overwrite_hook_fn g_pre_overwrite;

static elib_pid_val_t g_over_value;
static int g_out_modify;
static elib_pid_val_t g_out_value;

static elib_pid_err_t hook_pre(elib_pid_t *pid,
                               elib_pid_val_t setpoint,
                               elib_pid_val_t measurement)
{
    ++g_pre_calls;
    g_pre_pid = pid;
    g_pre_sp = setpoint;
    g_pre_m = measurement;

    if (g_pre_rc != ELIB_PID_OK) {
        return g_pre_rc;
    }
    if (g_pre_set_gain) {
        pid->cfg.kp = g_pre_gain;
    }
    if (g_pre_set_target) {
        pid->setpoint = g_pre_target;
    }
    if (g_pre_set_source) {
        pid->source = g_pre_source;
    }
    if (g_pre_set_overwrite) {
        pid->hooks.overwrite = g_pre_overwrite;
    }
    return ELIB_PID_OK;
}

static elib_pid_err_t hook_overwrite(elib_pid_t *pid,
                                     elib_pid_val_t setpoint,
                                     elib_pid_val_t measurement,
                                     elib_pid_val_t *output)
{
    ++g_over_calls;
    g_over_pid = pid;
    g_over_sp = setpoint;
    g_over_m = measurement;

    if (g_over_rc != ELIB_PID_OK) {
        return g_over_rc;
    }
    *output = g_over_value;
    return ELIB_PID_OK;
}

static elib_pid_err_t hook_output(elib_pid_t *pid,
                                  elib_pid_val_t setpoint,
                                  elib_pid_val_t measurement,
                                  elib_pid_val_t *output)
{
    ++g_out_calls;
    g_out_pid = pid;
    g_out_sp = setpoint;
    g_out_m = measurement;
    g_out_seen = *output;

    if (g_out_rc != ELIB_PID_OK) {
        return g_out_rc;
    }
    if (g_out_modify) {
        *output = g_out_value;
    }
    return ELIB_PID_OK;
}

static void hooks_reset(void)
{
    g_pre_calls = 0;
    g_over_calls = 0;
    g_out_calls = 0;
    g_pre_pid = NULL;
    g_over_pid = NULL;
    g_out_pid = NULL;
    g_pre_sp = (elib_pid_val_t)0;
    g_pre_m = (elib_pid_val_t)0;
    g_over_sp = (elib_pid_val_t)0;
    g_over_m = (elib_pid_val_t)0;
    g_out_sp = (elib_pid_val_t)0;
    g_out_m = (elib_pid_val_t)0;
    g_out_seen = (elib_pid_val_t)0;
    g_pre_rc = ELIB_PID_OK;
    g_over_rc = ELIB_PID_OK;
    g_out_rc = ELIB_PID_OK;
    g_pre_set_gain = 0;
    g_pre_gain = (elib_pid_val_t)0;
    g_pre_set_target = 0;
    g_pre_target = (elib_pid_val_t)0;
    g_pre_set_source = 0;
    g_pre_source = ELIB_PID_OUTPUT_PID;
    g_pre_set_overwrite = 0;
    g_pre_overwrite = NULL;
    g_over_value = (elib_pid_val_t)0;
    g_out_modify = 0;
    g_out_value = (elib_pid_val_t)0;
}

static void install_hooks(elib_pid_t *pid, int use_pre, int use_overwrite,
                          int use_output)
{
    elib_pid_hooks_t h;

    (void)memset(&h, 0, sizeof(h));
    if (use_pre) {
        h.pre = hook_pre;
    }
    if (use_overwrite) {
        h.overwrite = hook_overwrite;
    }
    if (use_output) {
        h.output = hook_output;
    }
    CHECK_EQ(elib_pid_set_hooks(pid, &h), ELIB_PID_OK);
}

static int pid_hooks_present(const elib_pid_t *pid)
{
    return pid->hooks.pre != NULL && pid->hooks.overwrite != NULL &&
           pid->hooks.output != NULL;
}

/* ---- lifecycle --------------------------------------------------------- */

static void test_init_state(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();

    cfg.kp = (elib_pid_val_t)3;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(pid.initialized, 1);
    CHECK(pid.ops != NULL);
    CHECK(pid.parent == NULL);
    CHECK(pid.first_child == NULL);
    CHECK(pid.next_sibling == NULL);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_PID);
    CHECK_NEAR(pid.setpoint, 0);
    CHECK_NEAR(pid.prev_output, 0);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.open_loop_value, 0);
    CHECK_EQ(pid.first_step, 1);
    CHECK_NEAR(pid.integral, 0);
    CHECK(pid.hooks.pre == NULL);
    CHECK(pid.hooks.overwrite == NULL);
    CHECK(pid.hooks.output == NULL);
    CHECK_NEAR(pid.cfg.kp, 3);
    CHECK_EQ(pid.cfg.mode, ELIB_PID_MODE_POSITION);
    CHECK_EQ(strcmp(ELIB_PID_VERSION, "5.0.0"), 0);

    CHECK_EQ(elib_pid_init(&pid, &pid.cfg, NULL), ELIB_PID_OK);
    CHECK_NEAR(pid.cfg.kp, 3);
    CHECK_EQ(pid.initialized, 1);
}

static void test_init_validation(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg;
    elib_pid_t parent = ELIB_PID_INITIALIZER;
    elib_pid_t child = ELIB_PID_INITIALIZER;
    elib_pid_t root = ELIB_PID_INITIALIZER;

    cfg = position_config();
    CHECK_EQ(elib_pid_init(NULL, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_init(&pid, NULL, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.dt = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.out_min = cfg.out_max;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.out_min = (elib_pid_val_t)2;
    cfg.out_max = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.dead_zone = (elib_pid_val_t)-1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.mode = (elib_pid_mode_t)2;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.anti_windup = (uint8_t)0x80;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.integral_min = cfg.integral_max;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = position_config();
    cfg.integral_sep_threshold = (elib_pid_val_t)-1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = incremental_config();
    cfg.delta_min = cfg.delta_max = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    cfg = incremental_config();
    cfg.delta_min = (elib_pid_val_t)2;
    cfg.delta_max = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL),
             ELIB_PID_ERR_INVALID_PARAM);

    CHECK_EQ(pid.initialized, 0);

    /* Inactive-mode fields are ignored. */
    cfg = incremental_config();
    cfg.integral_min = cfg.integral_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    cfg = position_config();
    CHECK_EQ(elib_pid_init(&child, &cfg, NULL), ELIB_PID_OK);

    cfg = position_config();
    CHECK_EQ(elib_pid_init(&root, &cfg, &parent),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(root.initialized, 0);

    cfg = position_config();
    CHECK_EQ(elib_pid_init(&root, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&child, &cfg, &root), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&root, &cfg, &root),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(root.initialized, 1);
}

static void test_init_parent_attach(void)
{
    elib_pid_t outer = ELIB_PID_INITIALIZER;
    elib_pid_t inner = ELIB_PID_INITIALIZER;
    elib_pid_t second = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&outer, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg, &outer), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&second, &cfg, &outer), ELIB_PID_OK);

    CHECK(inner.parent == &outer);
    CHECK(second.parent == &outer);
    CHECK(outer.first_child == &inner);
    CHECK(inner.next_sibling == &second);
    CHECK(second.next_sibling == NULL);

    CHECK_EQ(elib_pid_set_target(&outer, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&inner, (elib_pid_val_t)10),
             ELIB_PID_ERR_NOT_ROOT);

    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&second, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_init_reinit_tree_cleanup(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_t c = ELIB_PID_INITIALIZER;
    elib_pid_t d = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_config_t new_cfg = incremental_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg, &b), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&d, &cfg, &a), ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_target(&a, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&c, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(c.has_output, 1);

    install_hooks(&b, 1, 1, 1);
    b.setpoint = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_set_open_loop_value(&b, (elib_pid_val_t)7),
             ELIB_PID_OK);
    CHECK(pid_hooks_present(&b));

    CHECK_EQ(elib_pid_init(&b, &new_cfg, &d), ELIB_PID_OK);

    CHECK(c.parent == NULL);
    CHECK(c.next_sibling == NULL);
    CHECK_EQ(c.has_output, 0);
    CHECK_EQ(c.initialized, 1);
    CHECK(a.first_child == &d);
    CHECK(d.parent == &a);
    CHECK(d.first_child == &b);
    CHECK(b.parent == &d);
    CHECK(b.next_sibling == NULL);
    CHECK(b.first_child == NULL);
    CHECK_EQ(b.has_output, 0);
    CHECK_EQ(b.source, ELIB_PID_OUTPUT_PID);
    CHECK_NEAR(b.open_loop_value, 0);
    CHECK_EQ(b.cfg.mode, ELIB_PID_MODE_INCREMENTAL);
    CHECK_EQ(b.first_step, 1);
    CHECK_NEAR(b.setpoint, 0);
    CHECK_NEAR(b.prev_output, 0);
    CHECK(b.hooks.pre == NULL);
    CHECK(b.hooks.overwrite == NULL);
    CHECK(b.hooks.output == NULL);
}

static void test_init_failure_atomic(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_t c = ELIB_PID_INITIALIZER;
    elib_pid_t uninit = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_config_t bad;
    elib_pid_config_t good = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg, &b), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&a, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(b.has_output, 1);

    install_hooks(&b, 1, 1, 1);
    CHECK_EQ(elib_pid_set_open_loop_value(&b, (elib_pid_val_t)7),
             ELIB_PID_OK);

    bad = position_config();
    bad.dt = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_init(&b, &bad, NULL), ELIB_PID_ERR_INVALID_PARAM);
    CHECK(b.parent == &a);
    CHECK(b.first_child == &c);
    CHECK(c.parent == &b);
    CHECK(a.first_child == &b);
    CHECK_EQ(b.has_output, 1);
    CHECK_NEAR(b.prev_output, 10);
    CHECK_NEAR(b.open_loop_value, 7);
    CHECK_EQ(b.source, ELIB_PID_OUTPUT_PID);
    CHECK(pid_hooks_present(&b));
    CHECK_EQ(b.initialized, 1);

    CHECK_EQ(elib_pid_init(&b, &good, &uninit),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK(b.parent == &a);
    CHECK(b.first_child == &c);
    CHECK(c.parent == &b);
    CHECK_EQ(b.has_output, 1);
    CHECK_NEAR(b.prev_output, 10);
    CHECK_NEAR(b.open_loop_value, 7);
    CHECK(pid_hooks_present(&b));

    CHECK_EQ(elib_pid_init(&b, &good, &b),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK(b.parent == &a);
    CHECK_EQ(b.has_output, 1);
    CHECK(pid_hooks_present(&b));
}

static void test_target_root_only(void)
{
    elib_pid_t root = ELIB_PID_INITIALIZER;
    elib_pid_t child = ELIB_PID_INITIALIZER;
    elib_pid_t uninit = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();

    CHECK_EQ(elib_pid_init(&root, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&child, &cfg, &root), ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_target(NULL, (elib_pid_val_t)1),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_target(&uninit, (elib_pid_val_t)1),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_set_target(&root, (elib_pid_val_t)10),
             ELIB_PID_OK);
    CHECK_NEAR(root.setpoint, 10);
    CHECK_EQ(elib_pid_set_target(&child, (elib_pid_val_t)10),
             ELIB_PID_ERR_NOT_ROOT);
}

static void test_parent_runtime(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_t c = ELIB_PID_INITIALIZER;
    elib_pid_t d = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_config_t bcfg = position_config();
    elib_pid_val_t out;

    bcfg.kp = (elib_pid_val_t)0;
    bcfg.ki = (elib_pid_val_t)1;

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &bcfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg, &b), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&d, &cfg, NULL), ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_target(&a, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(b.integral, 10);
    CHECK_NEAR(b.prev_output, 10);
    CHECK_EQ(b.has_output, 1);
    CHECK_EQ(elib_pid_set_target(&d, (elib_pid_val_t)0), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&d, (elib_pid_val_t)0, &out), ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_parent(&b, &d), ELIB_PID_OK);
    CHECK(b.parent == &d);
    CHECK(d.first_child == &b);
    CHECK(a.first_child == NULL);
    CHECK(c.parent == &b);
    CHECK_EQ(b.has_output, 0);
    CHECK_NEAR(b.prev_output, 10);
    CHECK_NEAR(b.integral, 10);
    CHECK_NEAR(b.cfg.ki, 1);

    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(b.has_output, 1);

    CHECK_EQ(elib_pid_set_parent(&b, &d), ELIB_PID_OK);
    CHECK_EQ(b.has_output, 1);

    install_hooks(&b, 1, 1, 1);
    CHECK_EQ(elib_pid_set_parent(&b, NULL), ELIB_PID_OK);
    CHECK(b.parent == NULL);
    CHECK(d.first_child == NULL);
    CHECK(c.parent == &b);
    CHECK_EQ(b.has_output, 0);
    CHECK(pid_hooks_present(&b));
    CHECK_EQ(elib_pid_set_target(&b, (elib_pid_val_t)5), ELIB_PID_OK);
    CHECK_EQ(elib_pid_detach(&b), ELIB_PID_OK);
}

static void test_set_parent_validation(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_t c = ELIB_PID_INITIALIZER;
    elib_pid_t uninit = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg, &b), ELIB_PID_OK);

    CHECK_EQ(elib_pid_set_parent(NULL, &a),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_parent(&b, &b),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_parent(&a, &b),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_parent(&a, &c),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_parent(&b, &uninit),
             ELIB_PID_ERR_NOT_INITIALIZED);

    CHECK(b.parent == &a);
    CHECK(a.first_child == &b);
    CHECK(c.parent == &b);
    CHECK_EQ(b.parent != NULL, 1);
}

static void test_detach(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_t c = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg, &b), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&a, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(b.has_output, 1);

    CHECK_EQ(elib_pid_detach(NULL), ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_detach(&b), ELIB_PID_OK);
    CHECK(b.parent == NULL);
    CHECK_EQ(b.has_output, 0);
    CHECK(a.first_child == NULL);
    CHECK(b.first_child == &c);
    CHECK(c.parent == &b);
    CHECK_EQ(elib_pid_set_target(&b, (elib_pid_val_t)5), ELIB_PID_OK);

    CHECK_EQ(elib_pid_detach(&b), ELIB_PID_OK);
    CHECK_EQ(elib_pid_detach(&a), ELIB_PID_OK);
}

static void test_parent_validity_builtin(void)
{
    elib_pid_t outer = ELIB_PID_INITIALIZER;
    elib_pid_t inner = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&outer, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg, &outer), ELIB_PID_OK);

    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_READY);
    CHECK_EQ(inner.has_output, 0);

    CHECK_EQ(elib_pid_set_target(&outer, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(outer.has_output, 1);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(inner.has_output, 1);
}

static void test_reset_semantics(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_t c = ELIB_PID_INITIALIZER;
    elib_pid_config_t acfg = position_config();
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    acfg.kp = (elib_pid_val_t)0;
    acfg.ki = (elib_pid_val_t)1;

    CHECK_EQ(elib_pid_init(&a, &acfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&c, &cfg, &b), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&a, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&c, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(a.has_output, 1);
    CHECK_EQ(b.has_output, 1);

    install_hooks(&a, 1, 1, 1);
    install_hooks(&b, 1, 1, 1);
    b.setpoint = (elib_pid_val_t)7;

    CHECK_EQ(elib_pid_reset(&a), ELIB_PID_OK);
    CHECK_EQ(a.has_output, 0);
    CHECK_NEAR(a.prev_output, 0);
    CHECK_NEAR(a.setpoint, 0);
    CHECK_NEAR(a.integral, 0);
    CHECK_NEAR(a.prev_error, 0);
    CHECK_NEAR(a.prev_measurement, 0);
    CHECK_EQ(a.first_step, 1);
    CHECK_EQ(a.source, ELIB_PID_OUTPUT_PID);
    CHECK_NEAR(a.open_loop_value, 0);
    CHECK_NEAR(a.cfg.ki, 1);
    CHECK(pid_hooks_present(&a));
    CHECK(a.first_child == &b);
    CHECK(b.parent == &a);
    CHECK_EQ(a.initialized, 1);

    CHECK_EQ(b.has_output, 1);
    CHECK_NEAR(b.prev_output, 10);
    CHECK_EQ(elib_pid_reset(&b), ELIB_PID_OK);
    CHECK_EQ(b.has_output, 0);
    CHECK_NEAR(b.prev_output, 0);
    CHECK_NEAR(b.setpoint, 0);
    CHECK(b.parent == &a);
    CHECK(b.first_child == &c);
    CHECK(c.parent == &b);
    CHECK(pid_hooks_present(&b));

    CHECK_EQ(elib_pid_set_output_source(&a, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_open_loop_value(&a, (elib_pid_val_t)5),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_reset(&a), ELIB_PID_OK);
    CHECK_EQ(a.source, ELIB_PID_OUTPUT_PID);
    CHECK_NEAR(a.open_loop_value, 0);

    CHECK_EQ(elib_pid_reset(NULL), ELIB_PID_ERR_INVALID_PARAM);
}

static void test_deinit(void)
{
    elib_pid_t a = ELIB_PID_INITIALIZER;
    elib_pid_t b = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&b, &cfg, &a), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&a, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&b, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    install_hooks(&a, 1, 1, 1);
    CHECK_EQ(a.has_output, 1);

    elib_pid_deinit(&a);
    CHECK_EQ(a.initialized, 0);
    CHECK_EQ(a.has_output, 0);
    CHECK(a.first_child == &b);
    CHECK(b.parent == &a);
    CHECK(pid_hooks_present(&a));
    CHECK_EQ(elib_pid_compute(&a, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_reset(&a), ELIB_PID_ERR_NOT_INITIALIZED);

    CHECK_EQ(elib_pid_init(&a, &cfg, NULL), ELIB_PID_OK);
    CHECK(b.parent == NULL);
    CHECK_EQ(b.has_output, 0);
    CHECK_EQ(a.initialized, 1);
}

static void test_set_config(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_config_t next;
    elib_pid_config_t bad;
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    install_hooks(&pid, 1, 1, 1);
    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)5),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(pid.has_output, 1);

    next = position_config();
    next.kp = (elib_pid_val_t)2;
    CHECK_EQ(elib_pid_set_config(&pid, &next), ELIB_PID_OK);
    CHECK_NEAR(pid.cfg.kp, 2);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_OPEN_LOOP);
    CHECK_NEAR(pid.open_loop_value, 5);
    CHECK_NEAR(pid.prev_output, 5);
    CHECK_EQ(pid.has_output, 1);
    CHECK_NEAR(pid.setpoint, 10);
    CHECK(pid_hooks_present(&pid));

    bad = position_config();
    bad.dt = (elib_pid_val_t)0;
    CHECK_EQ(elib_pid_set_config(&pid, &bad),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_NEAR(pid.cfg.kp, 2);

    bad = incremental_config();
    CHECK_EQ(elib_pid_set_config(&pid, &bad),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_NEAR(pid.cfg.kp, 2);

    CHECK_EQ(elib_pid_set_config(NULL, &next),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_config(&pid, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_set_gains(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    CHECK_EQ(elib_pid_set_gains(&pid, (elib_pid_val_t)2,
                                (elib_pid_val_t)0, (elib_pid_val_t)0),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);
    CHECK_EQ(elib_pid_set_gains(NULL, 1, 1, 1),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_clear_integral(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_t child = ELIB_PID_INITIALIZER;
    elib_pid_t inc = ELIB_PID_INITIALIZER;
    elib_pid_t uninit = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_config_t icfg = incremental_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&child, &cfg, &pid), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 10);
    CHECK_NEAR(pid.prev_output, 10);
    CHECK_EQ(pid.has_output, 1);

    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)5),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)5), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 10);

    install_hooks(&pid, 1, 1, 1);
    CHECK_EQ(elib_pid_clear_integral(NULL), ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_clear_integral(&uninit),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_clear_integral(&pid), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 0);
    CHECK_NEAR(pid.setpoint, 5);
    CHECK_NEAR(pid.prev_output, 10);
    CHECK_EQ(pid.has_output, 1);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_PID);
    CHECK_NEAR(pid.open_loop_value, 5);
    CHECK_NEAR(pid.cfg.ki, 1);
    CHECK(pid_hooks_present(&pid));
    CHECK(pid.first_child == &child);
    CHECK(child.parent == &pid);
    CHECK_EQ(pid.initialized, 1);

    CHECK_EQ(elib_pid_init(&inc, &icfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&inc, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&inc, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(inc.prev_output, 10);
    CHECK_EQ(elib_pid_clear_integral(&inc), ELIB_PID_OK);
    CHECK_NEAR(inc.prev_output, 10);
    CHECK_NEAR(inc.integral, 0);
}

static void test_open_loop_api(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.out_min = (elib_pid_val_t)-50;
    cfg.out_max = (elib_pid_val_t)50;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(pid.has_output, 1);

    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)5),
             ELIB_PID_OK);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_PID);
    CHECK_EQ(pid.has_output, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);

    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(pid.has_output, 1);

    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)100),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 50);

    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_PID),
             ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_PID),
             ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 1);

    CHECK_EQ(elib_pid_set_output_source(&pid, (elib_pid_output_source_t)9),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_output_source(NULL, ELIB_PID_OUTPUT_PID),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_open_loop_value(NULL, 1),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
}

static void test_hooks_set_clear(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_t uninit = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_hooks_t h;

    CHECK_EQ(elib_pid_set_hooks(NULL, NULL),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(elib_pid_set_hooks(&uninit, NULL),
             ELIB_PID_ERR_NOT_INITIALIZED);
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);

    install_hooks(&pid, 1, 1, 1);
    CHECK(pid.hooks.pre == hook_pre);
    CHECK(pid.hooks.overwrite == hook_overwrite);
    CHECK(pid.hooks.output == hook_output);

    (void)memset(&h, 0, sizeof(h));
    h.output = hook_output;
    CHECK_EQ(elib_pid_set_hooks(&pid, &h), ELIB_PID_OK);
    CHECK(pid.hooks.pre == NULL);
    CHECK(pid.hooks.overwrite == NULL);
    CHECK(pid.hooks.output == hook_output);

    CHECK_EQ(elib_pid_set_hooks(&pid, NULL), ELIB_PID_OK);
    CHECK(pid.hooks.pre == NULL);
    CHECK(pid.hooks.overwrite == NULL);
    CHECK(pid.hooks.output == NULL);

    install_hooks(&pid, 1, 1, 1);
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK(pid.hooks.pre == NULL);
    CHECK(pid.hooks.overwrite == NULL);
    CHECK(pid.hooks.output == NULL);
}

/* ---- hook execution ---------------------------------------------------- */

static void test_pre_hook_modifies_current(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 1, 0, 0);
    g_pre_set_gain = 1;
    g_pre_gain = (elib_pid_val_t)2;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);
    CHECK_EQ(g_pre_calls, 1);
    CHECK(g_pre_pid == &pid);
    CHECK_NEAR(g_pre_sp, 10);
    CHECK_NEAR(g_pre_m, 0);
    CHECK_EQ(pid.has_output, 1);
}

static void test_pre_target_change_current(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 1, 0, 0);
    g_pre_set_target = 1;
    g_pre_target = (elib_pid_val_t)20;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);
    CHECK_NEAR(g_pre_sp, 10);
    CHECK_NEAR(pid.setpoint, 20);
}

static void test_pre_installs_overwrite(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 1, 0, 0);
    g_pre_set_overwrite = 1;
    g_pre_overwrite = hook_overwrite;
    g_over_value = (elib_pid_val_t)7;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 7);
    CHECK_EQ(g_pre_calls, 1);
    CHECK_EQ(g_over_calls, 1);
    CHECK_EQ(pid.first_step, 1);
}

static void test_pre_switches_open_loop(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)4),
             ELIB_PID_OK);
    install_hooks(&pid, 1, 1, 0);
    g_pre_set_source = 1;
    g_pre_source = ELIB_PID_OUTPUT_OPEN_LOOP;
    g_over_value = (elib_pid_val_t)7;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 4);
    CHECK_EQ(pid.source, ELIB_PID_OUTPUT_OPEN_LOOP);
    CHECK_NEAR(pid.prev_output, 4);
    CHECK_EQ(g_pre_calls, 1);
    CHECK_EQ(g_over_calls, 0);
    CHECK_EQ(pid.first_step, 1);
}

static void test_pre_error(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out = (elib_pid_val_t)0;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 1, 1, 1);
    g_pre_rc = ELIB_PID_ERR_INVALID_PARAM;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(g_pre_calls, 1);
    CHECK_EQ(g_over_calls, 0);
    CHECK_EQ(g_out_calls, 0);
    CHECK_EQ(pid.has_output, 0);
}

static void test_overwrite_replaces_algorithm(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 1, 1, 1);
    g_over_value = (elib_pid_val_t)7;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 7);
    CHECK_EQ(g_pre_calls, 1);
    CHECK_EQ(g_over_calls, 1);
    CHECK_EQ(g_out_calls, 1);
    CHECK(g_pre_pid == &pid);
    CHECK(g_over_pid == &pid);
    CHECK(g_out_pid == &pid);
    CHECK_NEAR(g_over_sp, 10);
    CHECK_NEAR(g_over_m, 0);
    CHECK_NEAR(g_out_seen, 7);
    CHECK_EQ(pid.first_step, 1);
    CHECK_EQ(pid.has_output, 1);
    CHECK_NEAR(pid.prev_output, 7);
}

static void test_overwrite_clamped(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    cfg.out_min = (elib_pid_val_t)-5;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 0, 1, 1);
    g_over_value = (elib_pid_val_t)10;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_NEAR(g_out_seen, 5);
    CHECK_EQ(pid.has_output, 1);
    CHECK_NEAR(pid.prev_output, 5);
}

static void test_overwrite_bypasses_parent_check(void)
{
    elib_pid_t outer = ELIB_PID_INITIALIZER;
    elib_pid_t inner = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&outer, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg, &outer), ELIB_PID_OK);
    install_hooks(&inner, 0, 1, 0);
    g_over_value = (elib_pid_val_t)3;

    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 3);
    CHECK_EQ(g_over_calls, 1);
    CHECK_EQ(outer.has_output, 0);
    CHECK_EQ(inner.has_output, 1);
    CHECK_NEAR(inner.prev_output, 3);
}

static void test_overwrite_error(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 0, 1, 1);
    g_over_rc = ELIB_PID_ERR_NOT_READY;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_READY);
    CHECK_EQ(g_over_calls, 1);
    CHECK_EQ(g_out_calls, 0);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.prev_output, 0);
}

static void test_builtin_parent_not_ready_pre(void)
{
    elib_pid_t outer = ELIB_PID_INITIALIZER;
    elib_pid_t inner = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&outer, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg, &outer), ELIB_PID_OK);
    install_hooks(&inner, 1, 0, 1);

    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_NOT_READY);
    CHECK_EQ(g_pre_calls, 1);
    CHECK_EQ(g_out_calls, 0);
    CHECK_EQ(inner.has_output, 0);

    CHECK_EQ(elib_pid_set_target(&outer, (elib_pid_val_t)0), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&outer, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(g_pre_calls, 2);
    CHECK_EQ(g_out_calls, 1);
    CHECK_EQ(inner.has_output, 1);
}

static void test_output_hook_no_reclamp(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    cfg.out_min = (elib_pid_val_t)-5;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 0, 0, 1);
    g_out_modify = 1;
    g_out_value = (elib_pid_val_t)9;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(g_out_seen, 5);
    CHECK_NEAR(out, 9);
    CHECK_NEAR(pid.prev_output, 9);
    CHECK_EQ(pid.has_output, 1);
}

static void test_output_hook_error(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    install_hooks(&pid, 0, 0, 1);

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 1);
    g_out_rc = ELIB_PID_ERR_INVALID_PARAM;
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_EQ(g_out_calls, 2);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.prev_output, 10);
}

static void test_open_loop_masks_algorithm(void)
{
    elib_pid_t outer = ELIB_PID_INITIALIZER;
    elib_pid_t inner = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&outer, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_init(&inner, &cfg, &outer), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_open_loop_value(&inner, (elib_pid_val_t)4),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&inner, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    install_hooks(&inner, 1, 1, 1);
    g_over_value = (elib_pid_val_t)7;

    CHECK_EQ(elib_pid_compute(&inner, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 4);
    CHECK_EQ(g_pre_calls, 1);
    CHECK_EQ(g_over_calls, 0);
    CHECK_EQ(g_out_calls, 1);
    CHECK_NEAR(g_out_seen, 4);
    CHECK_EQ(outer.has_output, 0);
    CHECK_EQ(inner.has_output, 1);
    CHECK_NEAR(inner.prev_output, 4);
    CHECK_EQ(inner.first_step, 1);
}

static void test_open_loop_clamp_output(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    hooks_reset();
    cfg.out_min = (elib_pid_val_t)-5;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)100),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    install_hooks(&pid, 0, 0, 1);
    g_out_modify = 1;
    g_out_value = (elib_pid_val_t)7;

    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(g_out_seen, 5);
    CHECK_NEAR(out, 7);
    CHECK_NEAR(pid.prev_output, 7);
    CHECK_EQ(pid.has_output, 1);
}

/* ---- position PID ------------------------------------------------------ */

static void test_pos_p_only(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)2;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 20);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)2, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 16);
    CHECK_NEAR(pid.prev_output, 16);
}

static void test_pos_integral(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    cfg.dt = (elib_pid_val_t)0.1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_NEAR(pid.integral, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 2);
    CHECK_NEAR(pid.integral, 2);
}

static void test_pos_separation(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    cfg.integral_sep_threshold = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_NEAR(pid.integral, 0);

    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)5), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_NEAR(pid.integral, 5);
}

static void test_pos_aw_clamp(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    cfg.integral_min = (elib_pid_val_t)-0.5;
    cfg.integral_max = (elib_pid_val_t)0.5;
    cfg.anti_windup = (uint8_t)ELIB_PID_AW_CLAMP;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0.5);
    CHECK_NEAR(pid.integral, 0.5);
}

static void test_pos_aw_condition(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    cfg.ki = (elib_pid_val_t)1;
    cfg.out_min = (elib_pid_val_t)-1;
    cfg.out_max = (elib_pid_val_t)1;
    cfg.anti_windup = (uint8_t)ELIB_PID_AW_CONDITION;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_NEAR(pid.integral, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_NEAR(pid.integral, 0);
}

static void test_pos_output_clamp(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    cfg.out_min = (elib_pid_val_t)-5;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)-10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, -5);
}

static void test_pos_dead_zone(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)1;
    cfg.dead_zone = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)9.5, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)20), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)9.5, &out),
             ELIB_PID_OK);
    CHECK_NEAR(out, 10.5);
}

static void test_pos_derivative_error(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)20), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_pos_derivative_measurement(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    cfg.d_on_meas = 1u;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);

    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)20), ELIB_PID_OK);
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
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    g_filter_calls = 0;
    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    cfg.d_on_meas = 1u;
    cfg.d_filter_fn = test_filter;
    cfg.d_filter_ctx = &g_filter_calls;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_EQ(g_filter_calls, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)2, &out), ELIB_PID_OK);
    CHECK_EQ(g_filter_calls, 1);
    CHECK_NEAR(out, -4);
}

static void test_pos_reset(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = position_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.ki = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 10);
    CHECK_EQ(elib_pid_reset(&pid), ELIB_PID_OK);
    CHECK_NEAR(pid.integral, 0);
    CHECK_NEAR(pid.prev_error, 0);
    CHECK_NEAR(pid.prev_measurement, 0);
    CHECK_EQ(pid.first_step, 1);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.cfg.ki, 1);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

/* ---- incremental PID --------------------------------------------------- */

static void test_inc_first_step(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)0), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_inc_delta_clamp(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    cfg.delta_min = (elib_pid_val_t)-1;
    cfg.delta_max = (elib_pid_val_t)1;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 1);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)0), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_inc_output_clamp(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    cfg.out_min = (elib_pid_val_t)0;
    cfg.out_max = (elib_pid_val_t)5;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 5);
}

static void test_inc_derivative(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    cfg.kp = (elib_pid_val_t)0;
    cfg.kd = (elib_pid_val_t)1;
    cfg.d_on_meas = 1u;
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)0), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)1, &out), ELIB_PID_OK);
    CHECK_NEAR(out, -1);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)1, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 0);
}

static void test_inc_reset(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(pid.prev_output, 10);
    CHECK_EQ(elib_pid_reset(&pid), ELIB_PID_OK);
    CHECK_NEAR(pid.prev_output, 0);
    CHECK_NEAR(pid.prev_error, 0);
    CHECK_NEAR(pid.prev2_error, 0);
    CHECK_NEAR(pid.prev_measurement, 0);
    CHECK_NEAR(pid.prev2_measurement, 0);
    CHECK_EQ(pid.first_step, 1);
    CHECK_EQ(pid.has_output, 0);
    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 10);
}

static void test_inc_open_loop_handover(void)
{
    elib_pid_t pid = ELIB_PID_INITIALIZER;
    elib_pid_config_t cfg = incremental_config();
    elib_pid_val_t out;

    hooks_reset();
    CHECK_EQ(elib_pid_init(&pid, &cfg, NULL), ELIB_PID_OK);
    CHECK_NEAR(pid.prev_output, 0);

    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)6),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 6);
    CHECK_NEAR(pid.prev_output, 6);
    CHECK_EQ(pid.has_output, 1);

    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_PID),
             ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.prev_output, 6);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 6);
    CHECK_NEAR(pid.prev_output, 6);
    CHECK_EQ(pid.has_output, 1);

    CHECK_EQ(elib_pid_set_target(&pid, (elib_pid_val_t)10), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 16);
    CHECK_NEAR(pid.prev_output, 16);

    install_hooks(&pid, 0, 0, 1);
    g_out_modify = 1;
    g_out_value = (elib_pid_val_t)9;
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(g_out_seen, 16);
    CHECK_NEAR(out, 9);
    CHECK_NEAR(pid.prev_output, 9);

    g_out_rc = ELIB_PID_ERR_INVALID_PARAM;
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out),
             ELIB_PID_ERR_INVALID_PARAM);
    CHECK_NEAR(pid.prev_output, 9);
    CHECK_EQ(pid.has_output, 0);
    g_out_rc = ELIB_PID_OK;

    CHECK_EQ(elib_pid_set_hooks(&pid, NULL), ELIB_PID_OK);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 9);
    CHECK_NEAR(pid.prev_output, 9);

    CHECK_EQ(elib_pid_set_open_loop_value(&pid, (elib_pid_val_t)4),
             ELIB_PID_OK);
    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_OPEN_LOOP),
             ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.prev_output, 9);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 4);
    CHECK_NEAR(pid.prev_output, 4);

    CHECK_EQ(elib_pid_set_output_source(&pid, ELIB_PID_OUTPUT_PID),
             ELIB_PID_OK);
    CHECK_EQ(pid.has_output, 0);
    CHECK_NEAR(pid.prev_output, 4);
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 4);
    CHECK_NEAR(pid.prev_output, 4);

    pid.prev_output = (elib_pid_val_t)8;
    CHECK_EQ(elib_pid_compute(&pid, (elib_pid_val_t)0, &out), ELIB_PID_OK);
    CHECK_NEAR(out, 8);
    CHECK_NEAR(pid.prev_output, 8);
}

int main(void)
{
    (void)setvbuf(stdout, NULL, _IONBF, 0);

    RUN_TEST(test_init_state);
    RUN_TEST(test_init_validation);
    RUN_TEST(test_init_parent_attach);
    RUN_TEST(test_init_reinit_tree_cleanup);
    RUN_TEST(test_init_failure_atomic);
    RUN_TEST(test_target_root_only);
    RUN_TEST(test_parent_runtime);
    RUN_TEST(test_set_parent_validation);
    RUN_TEST(test_detach);
    RUN_TEST(test_parent_validity_builtin);
    RUN_TEST(test_reset_semantics);
    RUN_TEST(test_deinit);
    RUN_TEST(test_set_config);
    RUN_TEST(test_set_gains);
    RUN_TEST(test_clear_integral);
    RUN_TEST(test_open_loop_api);
    RUN_TEST(test_hooks_set_clear);

    RUN_TEST(test_pre_hook_modifies_current);
    RUN_TEST(test_pre_target_change_current);
    RUN_TEST(test_pre_installs_overwrite);
    RUN_TEST(test_pre_switches_open_loop);
    RUN_TEST(test_pre_error);
    RUN_TEST(test_overwrite_replaces_algorithm);
    RUN_TEST(test_overwrite_clamped);
    RUN_TEST(test_overwrite_bypasses_parent_check);
    RUN_TEST(test_overwrite_error);
    RUN_TEST(test_builtin_parent_not_ready_pre);
    RUN_TEST(test_output_hook_no_reclamp);
    RUN_TEST(test_output_hook_error);
    RUN_TEST(test_open_loop_masks_algorithm);
    RUN_TEST(test_open_loop_clamp_output);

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
    RUN_TEST(test_inc_open_loop_handover);

    if (g_failures == 0) {
        printf("ALL PASSED (%d checks)\n", g_checks);
        return 0;
    }
    printf("FAILED: %d failure(s) out of %d checks\n", g_failures, g_checks);
    return 1;
}
