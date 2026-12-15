**简体中文** | [English](README.en.md)

# elib-pid

树状结构的嵌入式 PID 控制库：单环 PID 是一棵只有一个节点的树，多级串级/并列内环通过父子链接组成森林。C99、零动态内存、无全局状态、值类型可配置（默认 float）。

当前版本：**3.1.0**（`ELIB_PID_VERSION`）。

## 特性

- **统一 PID 节点**：位置式/增量式由配置里的 `mode` 选择，不再是两套类型和 API
- **树拓扑**：每个节点有父链接和子链表；单环、串联、一个外环带多个并列内环都用同一套结构
- **按节点调度**：每个节点自己的 `dt`、自己的测量值；应用按各自周期调用 `compute`，库不持有定时器
- **零动态内存 / 无全局状态**：节点、配置、用户状态全部由调用者静态分配
- **通用节点接口**：任意用户算法通过一个 `compute` 回调挂进树；库只实现 PID，不实现模糊/前馈算法
- **前馈替代输出**：`set_feedforward` 保存用户算好的替代值，`set_output_source` 选择输出 PID 还是该值；替代模式冻结 PID 状态并绕过父设定值要求
- **轻量调参**：`set_gains` 只改 `kp/ki/kd`，模糊整定不必每周期持有完整配置；`set_config` 做全量配置和校验
- **配置即校验**：文档化的非法参数在 init 与运行时更新都会被拒绝
- **微分先行可切换、种子步、不完全微分**：保留位置式/增量式两套算法
- **死区 / 输出限幅 / 增量限幅 / 抗饱和**：位置式支持 `CLAMP` 与 `CONDITION` 组合

## 数学模型

误差 `e(k) = setpoint − measurement`，先过门式死区（`|e| <= dead_zone` 时记为 0）。

### 位置式

```text
u(k) = kp*e + ki*Σe*dt + kd*D
D: error 形 d_raw = (e(k) − e(k−1))/dt
   measure 形 d_raw = (m(k−1) − m(k))/dt
   首步 D = 0（种子步）
抗饱和:
   CLAMP:     积分钳到 [integral_min, integral_max]
   CONDITION: 未钳输出越 [out_min, out_max] 时回滚本次积分
output = clamp(u, out_min, out_max)
```

### 增量式

```text
Δu = kp*(e(k) − e(k−1)) + ki*e(k)*dt + kd*D
D: error 形 d_raw = (e(k) − 2e(k−1) + e(k−2))/dt
   measure 形 d_raw = (2m(k−1) − m(k) − m(k−2))/dt
   首步 D = 0
Δu 钳至 [delta_min, delta_max]
输出 = clamp(u(k−1) + Δu, out_min, out_max)
```

I 项乘 dt、D 项除 dt 是刻意的量纲一致化；每个节点使用自己的 `dt`。

### 前馈替代输出

```text
source == ELIB_PID_OUTPUT_FEEDFORWARD:
    output = clamp(feedforward, out_min, out_max)
    PID 的 P/I/D、积分、历史状态全部不变（冻结）
```

替代值不是“加到 PID 上”的前馈，而是**替换** PID 输出。

## 快速上手

### 单个位置式 PID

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

elib_pid_init(&pid, &cfg);                        /* 一次性配置 */
elib_pid_set_setpoint(&pid, 1000.0f);       /* root 的外部设定值 */

elib_pid_val_t out;
elib_pid_compute(&pid, position_measurement(), &out);
```

### 单个增量式 PID（电机速度环）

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

## 树与串级

### 两级串级：外环速度，内环电流

```c
elib_pid_t speed, current;
/* 初始化两个节点，各自填写自己的 dt / 限幅 / 增益 */

elib_pid_attach(&speed, &current);
elib_pid_set_setpoint(&speed, 1000.0f);

/* 启动前让外环先算一拍，保证链路有有效输出 */
elib_pid_val_t u_speed;
elib_pid_compute(&speed, encoder_speed(), &u_speed);

/* 之后内环可以按更高频率运行，自动读 speed.last_output 作为设定值 */
elib_pid_val_t pwm;
elib_pid_compute(&current, phase_current(), &pwm);
```

- 只有 root 需要外部设定值；子节点的有效设定值自动取 `parent->last_output`；
- 父节点没有有效输出（还没算过或被 reset）时，子节点返回 `ELIB_PID_ERR_NOT_READY`，不会拿 0 或旧值静默继续；
- 输出的 0 是合法输出，只要父节点算过；
- 内环在启动时先运行之前，必须先让外环至少 `compute` 一次，或使用下面的前馈替代输出启动。

### 一个外环多个并列内环

```c
elib_pid_attach(&speed, &current_a);
elib_pid_attach(&speed, &current_b);
```

父节点的输出会广播给所有子节点；每个子节点用自己的测量值和自己的 `dt`/周期。某个内环若要有自己独立的设定值（例如 FOC 的 d 轴），就不要挂到外环下，把它作为独立 root 并用 `elib_pid_set_setpoint()` 设值。

## 前馈替代输出（开环启动/手动）

用户自己算好替代值，保存后切换输出源：

```c
elib_pid_set_feedforward(&current, startup_current);   /* 一直保持，直到再次修改 */
elib_pid_set_output_source(&current, ELIB_PID_OUTPUT_FEEDFORWARD);

/* 此时不要求速度外环先算过，电流节点直接输出 startup_current */
elib_pid_val_t pwm;
elib_pid_compute(&current, phase_current(), &pwm);

/* 速度外环就绪后 */
elib_pid_set_setpoint(&speed, 1000.0f);
elib_pid_val_t u;
elib_pid_compute(&speed, encoder_speed(), &u);

elib_pid_set_output_source(&current, ELIB_PID_OUTPUT_PID);
elib_pid_compute(&current, phase_current(), &pwm);
```

约定：

- `set_feedforward` 只保存值，不会清掉；`set_output_source` 只切换来源，不会改值；
- PID 模式下 `feedforward` 不参与计算；FF 模式下不使用父设定值、不更新 PID 状态；
- 切换来源会清掉节点的 `has_output`，直到下一次成功计算；
- FF 模式切回 PID 时，父节点必须已有有效输出，否则返回 `NOT_READY`；
- 替代值仍然受 `out_min/out_max` 限幅，`saturated` 正常上报；
- 不做自动无扰切换；需要时由用户 reset 或在外环输出已对齐后切换。

## 模糊整定与自定义算法

### 模糊整定 PID（库外算法）

```c
/* 用户自己的模糊规则，在 PID 计算前执行 */
fuzzy_update(error, delta_error, &kp, &ki, &kd);
elib_pid_set_gains(&pid, kp, ki, kd);
elib_pid_compute(&pid, measurement, &out);
```

库只做三件事：保存增益、做校验（`set_config`）、计算。没有 PID 钩子、没有模糊字段。

### 自定义节点（模糊控制器/前馈环节等）

通用节点通过一个回调进入树：

```c
typedef struct {
    elib_ctrl_node_t node;
    /* 用户状态/额外输入 */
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
/* 作为 root 设 setpoint，或 attach 到父节点下面 */
```

- 自定义节点同样只有一个标量输出，额外输入/状态放自己的 `ctx`，多输出走用户自己的 sideband；
- `requires_parent` 默认为 1；若该节点不依赖父设定值但又要留在树上，可显式清 0；否则直接做成 root；
- 自定义节点的 reset 由用户自己管理；库只提供计算/拓扑；
- 一个节点只有一个 parent，不支持多 parent 的求和 DAG；需要混合多个信号时在用户节点内部完成。

## 配置与校验

```c
typedef struct {
    elib_pid_mode_t mode;

    elib_pid_val_t kp, ki, kd, dt;
    elib_pid_val_t dead_zone;
    elib_pid_val_t out_min, out_max;

    elib_pid_val_t delta_min, delta_max;     /* 增量式 */
    elib_pid_val_t integral_min, integral_max; /* 位置式 */
    elib_pid_val_t integral_sep_threshold;   /* 位置式 */
    uint8_t anti_windup;                     /* 位置式 */

    uint8_t d_on_meas;
    elib_pid_d_filter_fn d_filter_fn;
    void *d_filter_ctx;
} elib_pid_config_t;
```

总是校验：`mode`、`dt > 0`、`out_min < out_max`、`dead_zone >= 0`、抗饱和位只含定义位。

位置式额外校验：`integral_min < integral_max`、`integral_sep_threshold >= 0`。增量字段忽略。

增量式额外校验：`delta_min <= delta_max`，且两值不能同时为 0（否则输出永久钉死）；位置字段忽略。

- `set_config` 全量校验并替换配置；不允许运行时改变 `mode`；不重置 PID 状态、前馈值和输出来源；
- `set_gains` 只改 `kp/ki/kd`，不校验、不重置状态；
- `reset` 清 PID 状态和输出有效性，但保留配置、前馈值、输出来源；
- `init` 重新设置全部状态并默认选择 PID 输出源。

## 核心 API

### 通用节点/树

| API | 说明 |
|-----|------|
| `elib_ctrl_init(node, compute, ctx)` | 初始化通用节点；`requires_parent` 默认 1 |
| `elib_ctrl_attach(parent, child)` | 把 child 挂到 parent 子链表末尾；拒绝自环、环和已挂节点 |
| `elib_ctrl_detach(child)` | 摘掉 child 的父链接，child 变成 root |
| `elib_ctrl_splice_out(node)` | 删除 node 这一级：它的孩子重挂到 node 的 parent（node 是 root 时孩子变成 root） |
| `elib_ctrl_set_setpoint(node, sp)` | 仅 root 可设；子节点返回 `NOT_ROOT` |
| `elib_ctrl_compute(node, measurement, output)` | 解析设定值、检查父输出、调用 `compute` 回调、维护 `has_output` |

`elib_ctrl_node_t` 里的 `setpoint`、`last_output`、`saturated`、`has_output`、`requires_parent` 是公共状态；`parent/first_child/next_sibling` 组成树；`compute`/`ctx` 是节点实现。

### PID

| API | 说明 |
|-----|------|
| `elib_pid_init(pid, cfg)` | 校验配置、初始化节点和 PID 状态，默认来源 PID |
| `elib_pid_deinit(pid)` | 标记未初始化；不改树链接 |
| `elib_pid_reset(pid)` | 清 PID 状态和输出有效性；保留配置/FF/来源 |
| `elib_pid_set_config(pid, cfg)` | 全量更新配置；拒绝 mode 改变 |
| `elib_pid_set_gains(pid, kp, ki, kd)` | 只更新增益 |
| `elib_pid_set_feedforward(pid, ff)` | 保存持久的替代输出值 |
| `elib_pid_set_output_source(pid, source)` | 在 PID 与 FF 替代输出间切换 |
| `elib_pid_compute(pid, measurement, output)` | 执行一步；PID 模式检查父输出，FF 模式不需要父输出 |
| `elib_pid_set_setpoint(pid, sp)` | PID root 设定值；内部传 `&pid->node` 给通用 API |
| `elib_pid_attach(parent, child)` | PID 之间的挂接；混合自定义节点时仍用 `elib_ctrl_attach` |
| `elib_pid_detach(pid)` | PID 摘除父链接 |
| `elib_pid_splice_out(pid)` | PID 版本的 `elib_ctrl_splice_out` |

PID 节点之间的树操作用这些 PID 句柄包装，函数内部直接取 `&pid->node`；自定义节点或 PID/自定义混合拓扑仍用 `elib_ctrl_*` 并传节点指针。

错误码：`ELIB_PID_OK`、`ELIB_PID_ERR_INVALID_PARAM`、`ELIB_PID_ERR_NOT_INITIALIZED`、`ELIB_PID_ERR_NOT_READY`、`ELIB_PID_ERR_NOT_ROOT`。

## 行为约定

- **单环就是单节点树**：根节点没有 parent；用 `elib_pid_set_setpoint(&pid, sp)` 设外部设定值；
- **子节点设定值**：始终来自 `parent->last_output`，子节点自己的 `setpoint` 不用，设了会返回 `NOT_ROOT`；
- **父子有效性**：`requires_parent == 1` 且 parent 无 `has_output` 时返回 `NOT_READY`，任何 compute 失败都会清掉该节点的 `has_output`；
- **饱和标记**：`saturated` 表示最近一次输出被限幅的方向（-1 低限、0 未限幅、+1 高限）；库不会根据它自动冻结父节点，是否使用由应用/自定义节点决定；
- **多速率**：库不调度；外环低频、内环高频分别调用即可。内环先启动前必须让外环算过一次，或使用 FF 替代输出；
- **并列内环**：父输出广播给全部孩子；要不同设定值就让对应节点独立成 root，或在用户节点里自行变换；
- **没有树级 compute**：不存在一次调用递归算完整棵树的接口；每个节点由应用按周期调用；
- **FF 状态**：FF 模式冻结 PID 状态；切回 PID 不自动无扰，必要时在切换前 reset/对齐外环；
- **静态分配**：所有 `elib_pid_t`、`elib_ctrl_node_t` 和用户节点都由调用者提供；库不分配、不释放内存。

## 构建与测试

无构建系统；把 `include/` 加入头文件路径，把两个源文件加入工程：

```bash
# 编译库（ARM）
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -c src/elib_pid.c src/elib_pid_tree.c

# 编译测试（只用公共头）
arm-none-eabi-gcc -std=c99 -Wall -Wextra -Werror -pedantic \
    -Iinclude -c test/test_elib_pid.c

# 宿主运行回归
gcc -std=c99 -Wall -Wextra -Werror -pedantic -Iinclude \
    test/test_elib_pid.c src/elib_pid.c src/elib_pid_tree.c -o t_pid
./t_pid
```

期望输出：`ALL PASSED (n checks)`。

测试覆盖：通用节点/拓扑（挂接、摘除、插入式删除、并列子节点、父输出有效性与错误）、配置校验、位置式/增量式算法回归、抗饱和/限幅/死区/微分先行/种子步/微分滤波、`set_gains`、FF 替代输出与来源切换、两级/三级串级、多速率、并列内环、自定义节点、外部模糊调参。

## 从 v2 迁移

v3 是破坏性版本：

- v2 的 `elib_pid_pos_*` / `elib_pid_inc_*` API 和各自的 `ctx` 类型已合并为 `elib_pid_*` + `elib_pid_t`；模式在 `elib_pid_config_t.mode` 中指定；
- `compute` 不再接收设定值参数：root 用 `elib_pid_set_setpoint(&pid, sp)`，子节点自动使用父节点输出；
- v2 的 `elib_pid_pos_ctx_t` / `elib_pid_inc_ctx_t` 与旧头文件已移除；
- 抗饱和位更名为 `ELIB_PID_AW_CLAMP` / `ELIB_PID_AW_CONDITION`；
- 新增树节点基类 `elib_ctrl_node_t`、`elib_ctrl_*` API、`elib_pid_set_gains`、`elib_pid_set_feedforward`、`elib_pid_set_output_source`。

## License

MIT License
