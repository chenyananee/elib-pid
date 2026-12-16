**简体中文** | [English](README.en.md)

# elib-pid

面向嵌入式控制的树状结构 PID 库。v4 起以 **PID 对象** 为唯一用户句柄：位置式/增量式只作为内部算法层，由 `cfg.mode` 选择；用户通过三个钩子接管预处理、算法替换和输出后处理。C99、零动态内存、无全局状态、值类型可配置（默认 `float`）。

当前版本：**5.0.0**（`ELIB_PID_VERSION`）。

## 特性

- **对象优先**：所有公开接口都接收 `elib_pid_t *`；树链接、算法表、算法缓存都放在对象内部，不对用户暴露额外的 node 类型
- **两层结构**：对象层统一管理树、目标、输出有效位、输出源、限幅和钩子；位置式/增量式是内部算法层，通过同一内部 ops 接口接入
- **三个钩子**：
  - `pre`：最先执行，可读写完整 PID 对象，决定本次计算前的行为
  - `overwrite`：完整替代算法块
  - `output`：最后执行，可检查并修改限幅后的输出
- **钩子没有 userdata/ctx**：每个钩子都直接拿到完整 `elib_pid_t`，可读取或修改对象的 cfg、缓存、树关系和输出状态
- **级联**：`init` 可带 parent；运行时用 `set_parent` / `detach` 改父节点；children 跟随移动
- **开环值**：显式选择输出源后，用用户设定的开环值替代整个算法块；默认仍为闭环
- **无输出饱和追踪**：库不记录、不传递输出饱和状态；输出限幅后由 `output` 钩子自行判断（位置式积分抗饱和 `anti_windup` 配置仍保留）
- **简单生命周期**：`init` 全量重建，`reset` 只清运行状态；改 mode 必须重新 `init`
- **统一最终输出字段**：`prev_output` 是对象最终输出，也是增量式的上一拍基准；每次成功计算（开环、overwrite、位置式、增量式，含 `output` 钩子修改）后写入，输出源切换时保留
- **单独清积分**：`elib_pid_clear_integral` 只清积分累加器，保留目标、输出、配置、树和钩子，适用于当前转速下切换目标而不做整机 reset
- **静态分配**：对象和用户状态都由调用者提供；无 malloc、无全局变量

## 两层结构

### 对象层

`elib_pid_t` 负责：

- 父子关系和 children 链表
- 目标、`prev_output`（最终输出，也是增量式上一次输出基准）、`has_output`
- 输出源（PID / 开环）和开环值
- 输出源切换、父关系变化时的输出有效性处理
- 三个用户钩子的保存与调用
- 算法块结果统一限幅
- `init`、`reset`、`set_parent`、`detach` 等生命周期操作

### 算法层

位置式和增量式是内部算法实现，各自提供同一套内部 ops 接口（配置校验、状态复位、单步计算）：

- `cfg.mode` 在 `init` 时选择 ops；
- ops 类型和表不向用户公开；
- 算法缓存字段放在 `elib_pid_t` 中，钩子和 `overwrite` 可以按需读写；
- 父输出有效性检查属于内置算法块的行为；
- 使用 `overwrite` 时，内置算法不运行，算法缓存和配置由用户自行使用/管理，不需要额外缓存。

## 快速开始

### 单 PID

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
elib_pid_set_target(&speed, 1000.0f);     /* 只有 root 可设目标 */

elib_pid_val_t pwm;
elib_pid_compute(&speed, speed_measurement(), &pwm);
```

增量式只需要在配置中选择 `ELIB_PID_MODE_INCREMENTAL` 并配置 `delta_min/delta_max`，对象接口完全相同：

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

### 串级

```c
elib_pid_t speed = ELIB_PID_INITIALIZER;
elib_pid_t current = ELIB_PID_INITIALIZER;

elib_pid_init(&speed, &speed_cfg, NULL);
elib_pid_init(&current, &current_cfg, &speed);  /* 自动挂到 speed 下 */
elib_pid_set_target(&speed, 1000.0f);

elib_pid_val_t u_speed;
elib_pid_compute(&speed, encoder_speed(), &u_speed);   /* 先让外环算一拍 */

elib_pid_val_t pwm;
elib_pid_compute(&current, phase_current(), &pwm);     /* 子节点自动用父输出 */
```

> 首次 `init` 前请用 `ELIB_PID_INITIALIZER` 将对象零初始化；已经初始化过的对象可以直接再次 `init`。`init` 会在重建前读取旧树链接，因此首次使用前必须先零初始化，不能对随机内存直接调用。

## 钩子机制

### 钩子类型与设置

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

- `hooks == NULL` 清空三个钩子；结构体中某个成员为 `NULL` 表示只禁用该钩子；
- 钩子没有 userdata/ctx，直接拿到完整 `elib_pid_t`；
- `init` 清空钩子；`reset` **不清**钩子；
- 钩子可以通过对象字段或对象接口修改状态；库不校验这些修改；
- 钩子返回非 `ELIB_PID_OK` 会中止当前 `compute`，清除 `has_output`，不执行后续步骤；
- `setpoint` 是调用时的候选有效设定值：有 parent 时取 `parent->prev_output`，否则取自身目标；它不代表父输出有效；
- `pre` 可以修改目标、增益、源、钩子、父关系等；本次计算按 `pre` 之后的状态执行；
- 钩子不能递归调用同一对象的 `compute`；库不提供线程安全保证。

### 钩子示例

```c
static elib_pid_err_t outer_pre(elib_pid_t *pid,
                                elib_pid_val_t setpoint,
                                elib_pid_val_t measurement)
{
    elib_pid_t *inner = pid->first_child;

    (void)setpoint;
    (void)measurement;

    if (inner != NULL && inner->prev_output >= inner->cfg.out_max) {
        /* 用户侧逻辑：例如暂时调整前级行为 */
        pid->cfg.kp = 0.5f;
    }
    return ELIB_PID_OK;
}

static elib_pid_err_t special_algorithm(elib_pid_t *pid,
                                        elib_pid_val_t setpoint,
                                        elib_pid_val_t measurement,
                                        elib_pid_val_t *output)
{
    /* 完整替代算法块；可使用 pid->cfg / pid->integral 等公开字段 */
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
    /* 输出已限幅；修改后不再二次限幅 */
    return ELIB_PID_OK;
}

elib_pid_hooks_t hooks = {
    .pre = outer_pre,
    .overwrite = special_algorithm,
    .output = final_trim,
};
elib_pid_set_hooks(&speed, &hooks);
```

## 计算流程

每次 `elib_pid_compute` 严格按以下顺序：

1. 参数/初始化检查。
2. 调用 `pre`（若设置）：在任何算法块/父输出检查之前成立。
3. 读取当前状态，选择算法块：
   - **开环源**：跳过整个算法块（内置算法和 overwrite 都不执行），候选值取开环值；不进行父输出检查。
   - **PID 源且设置了 overwrite**：调用 overwrite；库不检查父输出，用户算法自行检查父关系。
   - **PID 源且没有 overwrite**：调用内置位置式/增量式算法；内置算法会检查父输出是否有效，无效返回 `ELIB_PID_ERR_NOT_READY`。
4. 对所有成功分支的候选值统一按当前 `cfg.out_min/out_max` 限幅。
5. 调用 `output`（若设置）：它看到限幅后的值；可修改；返回错误则中止。
6. 成功时写入最终 `prev_output`、置 `has_output = 1`；失败时清除 `has_output`，不调用后续钩子。

要点：

- overwrite 的结果仍统一限幅；它不是绕过限幅，而是替代算法块；
- output 修改后的结果就是最终输出，不再二次限幅；
- open-loop 只屏蔽算法块，`pre` / `output` 钩子仍执行，开环值仍限幅；
- 父输出有效性只在“PID 源 + 内置算法”路径检查；overwrite 由用户负责，open-loop 不检查；
- `pre` 可以切换输出源、增删钩子、修改目标/增益/父关系，当前计算按修改后的状态分支；
- 库不再记录或传播输出饱和状态；位置式积分抗饱和仍由 `anti_windup` 控制；用户可在 `output` 钩子中比较输出与 `cfg.out_min/out_max` 自行判断。

## 树与生命周期

### `init`

```c
elib_pid_err_t elib_pid_init(elib_pid_t *pid,
                             const elib_pid_config_t *cfg,
                             elib_pid_t *parent);
```

- `parent == NULL` 创建 root；否则初始化后自动作为 parent 的最后一个 child；
- 成功时清除对象全部内容：配置、算法缓存、目标、`prev_output`、`has_output`、输出源、开环值、钩子；
- 旧 parent 链接移除；旧 children 变成独立 root，并清除它们的 `has_output`；
- 任何参数/配置/父对象校验失败都在修改前返回：旧对象、旧树、旧钩子完全不变；
- mode 切换只能通过重新 `init`；不推荐在运行时频繁调用 `init`，复位状态请使用 `reset`。

### `reset`

- 清除：PID 过程数据（积分、历史、首步等）、目标、`prev_output`、`has_output`、输出源恢复为 PID、开环值归零；
- 保留：配置/mode、父子关系、钩子；
- 不修改树关系，不调用钩子。

### 动态改树

- `elib_pid_set_parent(&pid, &parent)`：自动从旧父移除并挂到新父；`parent == NULL` 时变 root；children 跟随移动；拒绝自环、循环、未初始化父对象；
- `elib_pid_detach(&pid)`：从当前父移除为 root；children 跟随；
- 父关系实际变化时清除该对象的 `has_output`；PID 内部状态、配置、目标、钩子保留；
- 不提供 `splice_out`；需要删除中间级时，用 `set_parent` / `detach` 显式重挂 children。
- 不提供公开的 `attach`；初始化用 `init` 的 parent 参数，运行期用 `set_parent`。
- `elib_pid_deinit` 仅作强制失效（标记未初始化、清除输出有效位），不修改树关系和钩子；重新使用需要 `init`。

## 开环输出

- 输出源枚举：`ELIB_PID_OUTPUT_PID`（默认）/ `ELIB_PID_OUTPUT_OPEN_LOOP`；
- `elib_pid_set_open_loop_value` 只保存值，不切换源；
- 只有显式 `elib_pid_set_output_source(pid, ELIB_PID_OUTPUT_OPEN_LOOP)` 后才使用开环值；
- 开环模式下跳过算法块和父输出检查，但 `pre`/`output` 仍执行，开环值仍受限幅；
- 成功计算后，开环最终结果（含限幅和 `output` 钩子修改）写入 `prev_output`；切回 PID 时 `prev_output` 保留，增量式直接以它为叠加基准；
- `reset` 会把输出源恢复为 PID，并把开环值清零。

## 复合用例：电机双环、开环起转与模糊调参

场景：速度环（位置式，1 kHz）作为外环，电流环（增量式，20 kHz）作为内环，目标转速 **1000 rpm**。

- 前 **1 s**：速度环开环，固定输出 3 A 电流给定；电流内环保持闭环，把实际电流跟到该给定，电机在速度环不介入的情况下起转。
- 1 s 后：速度环输出源切到 PID；速度环的 `pre` 钩子按转速误差绝对值分 3 档设置增益，电流环继续作为内环闭环运行。
- 如果希望启动阶段连电流环也开环，把 `current_pid` 的输出源同样切到 `ELIB_PID_OUTPUT_OPEN_LOOP` 并设定固定值，1 s 后与速度环一起切回 PID 即可。

转速误差 `|e| = |1000 - 实际转速|` 的 3 档示意参数：

| 转速绝对误差 | kp | ki | kd |
|---|---|---|---|
| `>= 300 rpm` | 0.020 | 0.0010 | 0.0002 |
| `100 ~ 300 rpm` | 0.012 | 0.0008 | 0.0003 |
| `< 100 rpm` | 0.008 | 0.0006 | 0.0004 |

```c
#include "elib_pid.h"

#define STARTUP_SECONDS       1.0f
#define STARTUP_CURRENT       3.0f     /* 启动阶段速度环的开环电流给定 */
#define TARGET_RPM            1000.0f
#define SPEED_ERROR_HIGH      300.0f
#define SPEED_ERROR_MID       100.0f
#define SPEED_LOOP_DECIMATION 20u      /* 20 kHz 电流环 / 1 kHz 速度环 */

static elib_pid_t speed_pid = ELIB_PID_INITIALIZER;
static elib_pid_t current_pid = ELIB_PID_INITIALIZER;
static unsigned int s_speed_div;
static int s_speed_closed;

/* 速度环 pre 钩子：在速度 PID 运算前按绝对误差做三档模糊调参 */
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
        .dt = 0.001f,                       /* 1 kHz 速度环 */
        .dead_zone = 2.0f,
        .out_min = -20.0f, .out_max = 20.0f, /* 输出是电流给定 A */
        .integral_min = -10000.0f, .integral_max = 10000.0f,
        .integral_sep_threshold = 300.0f,
    };
    elib_pid_config_t current_cfg = {
        .mode = ELIB_PID_MODE_INCREMENTAL,
        .kp = 2.0f, .ki = 200.0f, .kd = 0.0f,
        .dt = 0.00005f,                    /* 20 kHz 电流环 */
        .dead_zone = 0.02f,
        .out_min = -24.0f, .out_max = 24.0f, /* 输出是电压/PWM 指令 */
        .delta_min = -0.5f, .delta_max = 0.5f,
        .d_on_meas = 1,
    };
    elib_pid_hooks_t speed_hooks = {
        .pre = fuzzy_speed_pre,
    };

    elib_pid_init(&speed_pid, &speed_cfg, NULL);
    elib_pid_init(&current_pid, &current_cfg, &speed_pid);
    elib_pid_set_target(&speed_pid, TARGET_RPM);
    elib_pid_set_hooks(&speed_pid, &speed_hooks);   /* init 会清钩子，必须之后设置 */

    /* 前 1 s 速度环开环：输出固定电流给定；电流内环仍为默认的 PID 闭环 */
    elib_pid_set_open_loop_value(&speed_pid, STARTUP_CURRENT);
    elib_pid_set_output_source(&speed_pid, ELIB_PID_OUTPUT_OPEN_LOOP);

    s_speed_div = 0u;
    s_speed_closed = 0;
}

/* 在 20 kHz 电流环任务/中断中调用；速度环每 20 次执行一次 */
void motor_task(void)
{
    if ((s_speed_div % SPEED_LOOP_DECIMATION) == 0u) {
        if (!s_speed_closed && now_seconds() >= STARTUP_SECONDS) {
            /* 速度环闭环；本任务随后先算速度环，再算电流环 */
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

说明：

- `motor_task` 以 20 kHz 执行，速度环每 20 次执行一次（1 kHz），符合两个节点各自的 `dt`；
- 1 s 切换在同一个任务内完成：先切速度环源并计算速度环，再计算电流环，电流内环不会看到未就绪的父输出；
- 启动阶段 `pre` 钩子仍会执行并写增益，但速度算法块被开环源屏蔽；1 s 切到 PID 后才实际参与运算；模糊调度放在速度环，也可用同样的 pre 钩子放到电流环；
- 模糊增益设置在速度环 `pre` 钩子中调用 `elib_pid_set_gains`，不重置 PID 状态，且发生在速度算法之前；
- 示例省略采样、PWM 输出、故障保护以及错误返回处理；增益、`dt`、限幅和启动电流都应按实际电机整定。

## 配置与校验

```c
typedef struct {
    elib_pid_mode_t mode;

    elib_pid_val_t kp, ki, kd, dt;
    elib_pid_val_t dead_zone;
    elib_pid_val_t out_min, out_max;

    elib_pid_val_t delta_min, delta_max;       /* 增量式 */
    elib_pid_val_t integral_min, integral_max; /* 位置式 */
    elib_pid_val_t integral_sep_threshold;     /* 位置式 */
    uint8_t anti_windup;                       /* 位置式 */

    uint8_t d_on_meas;
    elib_pid_d_filter_fn d_filter_fn;
    void *d_filter_ctx;
} elib_pid_config_t;
```

- 通用校验：`dt > 0`、`out_min < out_max`、`dead_zone >= 0`、抗饱和位合法；
- 位置式：`integral_min < integral_max`、`integral_sep_threshold >= 0`；增量字段忽略；
- 增量式：`delta_min <= delta_max` 且两者不能同时为 0；位置字段忽略；
- `set_config` 校验整份配置但拒绝修改 `mode`；不改过程数据、钩子、目标、输出源或开环值；
- `set_gains` 只更新 `kp/ki/kd`；
- `set_config` 不影响 `has_output`。

## API

### 对象与树

| API | 说明 |
|-----|------|
| `elib_pid_init(pid, cfg, parent)` | 初始化/重建；可带 parent；失败不改旧状态 |
| `elib_pid_deinit(pid)` | 强制失效；不改树、钩子 |
| `elib_pid_reset(pid)` | 清过程数据/目标/输出有效位/输出源/开环值；保留配置、树、钩子 |
| `elib_pid_set_config(pid, cfg)` | 全量更新非 mode 配置 |
| `elib_pid_set_gains(pid, kp, ki, kd)` | 只更新增益 |
| `elib_pid_clear_integral(pid)` | 只清积分累加器，不重置目标/输出/配置/树/钩子 |
| `elib_pid_set_target(pid, target)` | 仅 root 可设；子节点返回 `NOT_ROOT` |
| `elib_pid_set_output_source(pid, source)` | 切换输出源；源实际变化时清 `has_output` |
| `elib_pid_set_open_loop_value(pid, value)` | 保存开环值，不切换源 |
| `elib_pid_set_parent(pid, parent)` | 运行时改父；`NULL` 变 root；children 跟随 |
| `elib_pid_detach(pid)` | 摘除父关系为 root |
| `elib_pid_compute(pid, measurement, output)` | 执行一次完整流水线 |

### 钩子

| API | 说明 |
|-----|------|
| `elib_pid_set_hooks(pid, hooks)` | 保存三个函数指针；NULL 全清；单成员 NULL 禁用该钩子 |
| `elib_pid_hooks_t` | `pre` / `overwrite` / `output` 三个函数指针；无 userdata |

错误码：`ELIB_PID_OK`、`ELIB_PID_ERR_INVALID_PARAM`、`ELIB_PID_ERR_NOT_INITIALIZED`、`ELIB_PID_ERR_NOT_READY`、`ELIB_PID_ERR_NOT_ROOT`。

在当前转速下调整目标、又不想整机 `reset` 时，只需清除历史积分：

```c
elib_pid_clear_integral(&speed_pid);
elib_pid_set_target(&speed_pid, new_rpm);
```

`set_target` 本身不会清除积分。`clear_integral` 只清除 `integral`，保留目标、`prev_output`、`has_output`、配置、父子关系、钩子、输出源和开环值；导数历史、`prev_error` / `prev_measurement` 等过程缓存不会被清除，需要全部复位时仍使用 `reset`。增量式没有积分累加器，此调用为无操作。

## 行为约定

- 输出源变化、父关系实际变化、`init`、`reset` 会清除 `has_output`；前两者保留 `prev_output`，`init`/`reset` 会清零 `prev_output`；
- 每次成功 `compute` 都把最终输出（含 `output` 钩子修改）写入 `prev_output`；失败会清除 `has_output`，但保留上一次成功的 `prev_output`；
- 增量式以 `prev_output` 作为上一拍输出基准，不再另存一份“上次输出”缓存；
- `prev_output` 是公开字段；`pre` 中可直接改写它作为本次增量基准，成功计算后会被最终输出覆盖；`output` 钩子内要修改最终值应改 `*output`，不要改 `prev_output`；
- 设置目标、开环值、增益、配置、钩子不改变 `has_output` 和 `prev_output`；
- `set_target` 不清除历史积分；目标切换时使用 `clear_integral` 单独清除，避免旧积分影响新目标；
- 已通过初始化和参数检查的 `compute` 失败（钩子、算法、父有效性）会清除 `has_output`；成功路径设置 `has_output = 1`；参数错误或未初始化错误不修改对象状态；
- 父输出有效性只在内置算法路径判断；overwrite 和 open-loop 不受库的统一父检查；
- 没有树级递归 `compute`，应用需按各节点自己的周期调用；
- 钩子拿到的是可修改的完整对象；库不验证任意字段修改，用户对其负责；
- 没有自定义节点 API；模糊/前馈等用户逻辑通过 `set_gains`、开环值或钩子实现；
- 没有饱和状态、饱和传递、`splice_out`、`attach` 或公开节点基类；
- 对象字段在头文件中可见，可直接读写；这主要服务于钩子和高级用法。

## 构建与测试

```bash
# 编译库（ARM）
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -Isrc -c \
    src/elib_pid.c src/elib_pid_tree.c src/elib_pid_pos.c src/elib_pid_inc.c

# 编译测试（只用公共头）
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -c test/test_elib_pid.c

# 宿主运行回归
gcc -std=c99 -Wall -Wextra -Werror -pedantic -Iinclude -Isrc \
    test/test_elib_pid.c src/elib_pid.c src/elib_pid_tree.c \
    src/elib_pid_pos.c src/elib_pid_inc.c -o t_pid
./t_pid
```

期望输出：`ALL PASSED (n checks)`。

测试覆盖：对象初始化/重建、失败原子性、reset、动态父节点、循环拒绝、开环源、位置/增量算法回归、钩子设置与清除、pre/overwrite/output 顺序与错误、父有效性差异、输出限幅和 no-reclamp、钩子完整句柄、`prev_output` 统一最终输出、开环→增量闭环基准和输出钩子回写。

## 从旧版本迁移

v4/v5 的破坏性变化：

- v5 删除 `last_output`；`prev_output` 成为对象唯一最终输出字段，每次成功计算（包括开环、overwrite、`output` 钩子修改）后写入，并作为增量式上一拍基准；开环切闭环不再需要手动同步基准；
- 所有公开 PID 接口直接接收 `elib_pid_t *`；公开的通用节点 API `elib_ctrl_node_t` / `elib_ctrl_*` 已移除；
- `elib_pid_init` 增加第三个 `parent` 参数；
- `elib_pid_set_setpoint` 改为 `elib_pid_set_target`；
- `elib_pid_set_feedforward` / feedforward 命名改为 `elib_pid_set_open_loop_value` / `ELIB_PID_OUTPUT_OPEN_LOOP`；
- 删除 `elib_pid_attach`、`elib_pid_splice_out` 和 `saturated` 字段/饱和传播；
- 新增 `elib_pid_set_parent`、`elib_pid_detach`、`elib_pid_set_hooks` 及钩子类型；
- `reset` 现在也清除目标、`prev_output`、输出源和开环值，保留配置、树与钩子；
- `init` 成功会清空对象全部内容并清除钩子，旧 children 变 root；失败不改任何旧状态；
- 首次使用对象请用 `ELIB_PID_INITIALIZER` 零初始化，或使用已初始化对象。

## License

MIT License
