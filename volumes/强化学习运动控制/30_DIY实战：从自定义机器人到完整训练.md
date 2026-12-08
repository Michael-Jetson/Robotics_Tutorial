<a id="ch-rlmc-diy"></a>
# 第 30 章　DIY 实战：从自定义机器人到完整训练

> 所属卷：[《强化学习运动控制》](README.md) · 强化学习运动控制

前面整部把强化学习运控的*零件*逐一磨好、又在四足（[第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md)）、人形（[第 25 章](25_人形Locomotion：从四足到双足.md)）、操作（[第 27 章](27_机械臂与灵巧手操作.md)）等*内置任务*上组合演练过了。但这些实战有一个共同前提：**机器人模型与环境配置框架里已经有了**，你只需改参数。本章要跨过的，是从“用内置任务训练”到“为*自己*的机器人、*自己*的研究任务从零搭一个全新环境”的鸿沟——这是博士研究者迟早要独立完成的一步。

为什么单独给 DIY 一章？因为自定义环境的“难”有一个独特而隐蔽的特征：**绝大多数错误不报错，只表现为“策略训练不收敛”**。你以为是 reward 设计不好、是超参不对、是算法选错，折腾一整天，真正的病根却可能只是某个观测的坐标系（frame）转换搞反了，或一个传感器名拼错导致观测静默返回零。本章的核心不是教你“怎么写代码”（前面章节已反复示范），而是教你一套**系统化确保每一步都正确**的工程方法论，并把它落到三大框架的对比接线上。

本章仍遵循全书「概念领路、实践兑现」的次序。每一节先立**方法论/概念主线**（这个环节要确保哪些 MDP 组件正确、原理、反面教训），再在其下排布**三框架对比实战**：mjlab、Isaac Lab 与 UniLab 各给出可运行的工程接线。三者中 mjlab/Isaac Lab 同属 Manager-Based 的 GPU-sim 范式，UniLab 则是*异构 CPU-sim $+$ GPU-policy* 的非 Manager-Based 路径——把同一 MDP 落成「子类即环境」，正好让你看清「框架组织形态」与「MDP 语义」的分野。本质洞察先行：**自定义环境搭建的核心困难不在代码量——一个完整环境通常只有 300–500 行配置；困难在于每一行配置都与物理模型和任务语义紧耦合，任何一行错都会以“训练不收敛”而非“编译/运行报错”的形式表现出来。**

<a id="sec-rlmc-diy-setup"></a>
## 环境配置与版本兼容
**本节解决什么问题**：本章不重复 [第 12 章](12_第一个项目：从装通环境到自己写的任务.md) 的通用安装流程，只补充*做自定义环境时*额外要核对的版本点与工具链。做 DIY 比跑内置任务多依赖两类东西：**资产转换工具**（CAD$\to$URDF$\to$MJCF/USD）与**模型检视工具**（MuJoCo viewer / Isaac Sim viewer）。

| 要求项 | mjlab | Isaac Lab | UniLab |
|:---|:---|:---|:---|
| 自定义模型格式 | MJCF（`.xml`） | USD（`.usd`），亦支持运行时 URDF/MJCF | MJCF（mujoco 后端）或 Motrix XML（motrix 后端）；**不用** USD |
| 离线资产转换 | 无需（原生吃 MJCF） | `scripts/tools/convert_urdf.py` / `convert_mjcf.py` | 无 MJCF$\leftrightarrow$USD 互转；URDF 经 `unilab-import-robot` 导入，资产经 `unilab-pull-assets` 从 HF 拉 |
| 模型检视 | `mujoco` viewer / Viser | Isaac Sim Viewer | Viser（`--render-mode interactive`）；motrix 走原生 renderer |
| RL 后端 | RSL-RL | RSL-RL / RL-Games / SKRL | 自带 PPO/APPO/SAC/TD3/FlashSAC（PPO 复用 RSL-RL 的 `OnPolicyRunner`） |
| 任务注册 | `register_mjlab_task`（私有 `_REGISTRY`） | `gymnasium.register` | `@registry.envcfg` + `@registry.env`（双装饰器，按后端注册） |
| 训练 CLI | `uv run train <Task>` | `./isaaclab.sh -p scripts/.../train.py` | `uv run train --algo ppo --task <slug> --sim mujoco` |

> [!NOTE]
> **注：UniLab 是「异构 CPU 仿真 $+$ GPU 策略」的第三条路**
>
> mjlab 与 Isaac Lab 都把*物理与策略都钉在 GPU*（靠 CUDA-graph 消除 launch 开销）；UniLab（`github.com/unilabsim/UniLab`，arXiv:2605.30313  [Team, 2026]）把**物理留在 CPU**（MuJoCoUni / MotrixSim 多线程批量步进），**策略学习放 GPU**（CUDA/MPS/ROCm/XPU），二者经*共享内存 IPC* 解耦（collector 子进程产 transition、learner 父进程做更新、actor 权重经 `SharedWeightSync` 版本化回传）。对 DIY 的直接影响：（1）你的机器人模型写成 MJCF/Motrix XML 即可，无须像 Isaac Lab 那样转 USD；（2）不依赖 Isaac Sim / NVIDIA 驱动绑定，也不依赖 MuJoCo-Warp/GPU 仿真——**任何 CPU 核多的机器都能跑**；（3）多了一条共享内存预算约束（大 replay buffer 撑爆 `/dev/shm` 会直接 `MemoryError`），这是 GPU-sim 框架没有的新失败面。国内首跑要拉 HF 资产，须 `export HF_ENDPOINT=https://hf-mirror.com`。本章三框架对比里，UniLab 列均以实跑 `/root/gpufree-data/src/UniLab` 源码为据。

> [!NOTE]
> **注：离线转换不是必须，但强烈建议先做一次**
>
> Isaac Lab 既能在运行时通过 `UrdfFileCfg` / `MjcfFileCfg` 直接 spawn URDF/MJCF（无须先手动转 USD），也能用离线工具转成 USD 再复用。**为什么仍建议离线转一次**：转换是*有损*的（fixed joint 可能被合并、mesh 碰撞体可能被简化为凸包、默认惯量可能被填入），离线转一次能让你在 Isaac Sim viewer 里逐项检视转换结果，把“几何/惯量/关节数”这类 Phase A 错误在训练前堵住。离线命令用**位置参数** `<input> <output>`（不是 `--input_path/--output_path`），启动器是 `./isaaclab.sh -p`：
>
>
> **代码：Isaac Lab 离线资产转换（位置参数）**
>
> ```bash
> # URDF -> USD
> ./isaaclab.sh -p scripts/tools/convert_urdf.py  my_robot.urdf  my_robot.usd  --headless
> # MJCF -> USD（用 Isaac Lab / Isaac Sim 自带 MJCF importer，无须 MuJoCo 官方 exporter）
> ./isaaclab.sh -p scripts/tools/convert_mjcf.py  my_robot.xml   my_robot.usd  --headless
> ```
>

> [!NOTE]
> **注：mjlab core 与 unitree_rl_mjlab 的区分仍然适用**
>
> 与 [第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md) 一致：**mjlab core**（`github.com/mujocolab/mjlab`，arXiv:2601.22074  [contributors, 2026]）是 Isaac Lab 风格 API 的 MuJoCo-Warp 复刻，自带 Go1+G1+YAM，CLI 为 `uv run train/play`。本章 DIY 主线全部以 mjlab core 的 `EntityCfg`$\to$`register_mjlab_task` 体系为准（经 mjlab 1.4.0 `tasks/registry.py` 核实，私有 `_REGISTRY`、非 gym）；凡涉及 mjlab *确切*类名/字段名而官方 README 未逐字给出者，本章加 或 。

<a id="sec-rlmc-diy-quickstart"></a>
## Quick Start：五分钟把一个内置任务“改名重注册”
真正的 DIY 从零开始要几天（见 [第 30.13 节](#sec-rlmc-diy-timeline) 的时间线），不适合做 5 分钟 Quick Start。但有一个**最小可跑的 DIY 动作**能在 5 分钟内让你确认“我能注册自己的任务”：*把一个内置任务的配置类继承一份、改个名、重新注册、跑一次 zero agent*。这一步不碰模型、不碰 reward，只验证“注册—创建—reset”这条最外层链路通。

**代码：mjlab:继承内置 G1 velocity，改名重注册（最小 DIY）**

```python
# config/g1/__init__.py（落在 mjlab.tasks 下）—— 不改任何 MDP，只验证「我能注册自己的 task id」
from mjlab.tasks.registry import register_mjlab_task
# 复用 mjlab core 内置 G1 velocity 的 env cfg / rl cfg 工厂（确切工厂名以你装的版本为准）
from mjlab.tasks.velocity.config.g1.env_cfgs import unitree_g1_flat_env_cfg
from mjlab.tasks.velocity.config.g1.rl_cfg import unitree_g1_ppo_runner_cfg

register_mjlab_task(
    task_id="MyFirstDIY-Velocity-Flat-G1",
    env_cfg=unitree_g1_flat_env_cfg(),                  # 训练 env cfg（cfg 对象，不是 entry_point 字符串）
    play_env_cfg=unitree_g1_flat_env_cfg(play=True),    # play cfg（关 noise/push）
    rl_cfg=unitree_g1_ppo_runner_cfg(),                 # RSL-RL runner cfg
)   # runner_cls 可选，默认 MjlabOnPolicyRunner
```

**代码：mjlab:跑通自己注册的 task（zero agent）**

```bash
# 先列出当前版本所有 task id，确认 MyFirstDIY-... 出现在列表里
uv run list-envs
# zero agent 看默认姿态:策略恒输出 0，配置正确则机器人站住
uv run play MyFirstDIY-Velocity-Flat-G1 --agent zero --num-envs 4 --viewer viser
```

> [!CAUTION]
> **陷阱：mjlab `register_mjlab_task` 后 CLI 报 task not found**
>
> **错误描述**：注册脚本写好了，跑 `uv run play MyFirstDIY-...` 仍报找不到。**现象后果**：以为注册 API 用错，反复改签名。**根本原因**：注册代码所在模块*从未被 import*——mjlab 靠 `import_packages` 递归 import `mjlab.tasks` 下每个子包、把 `register_mjlab_task` 作为 import 副作用触发；你的模块若不落在 `mjlab.tasks` 包树下（或没成为可发现子包），就不会被执行。**正确做法**：把注册放进 `mjlab.tasks` 下某 `config/<robot>/__init__.py`；仓库外的独立 pip 包则在包元数据声明 `mjlab.tasks` entry point。再用 `uv run list-envs` 确认 task id 进了列表。

UniLab 的最小 DIY 动作略有不同：它*不用* `register_mjlab_task` 这类函数调用、也不用 `gym.register`，而是给配置类与环境类各打一个**装饰器**（`@registry.envcfg` / `@registry.env`），把模块加进所属包的发现列表（导入即注册，同 mjlab/Isaac Lab 的「import 触发」思想）。改名只需起新的 CamelCase 注册名并写一个最小 owner YAML：

**代码：UniLab:继承内置 Go2 joystick，改名重注册（最小 DIY）**

```python
# src/unilab/envs/locomotion/go2/my_first_diy.py —— 不改 MDP，只验证「我能注册自己的 task」
from dataclasses import dataclass
from unilab.base import registry
from unilab.envs.locomotion.go2.joystick import Go2JoystickCfg, Go2WalkTask

@registry.envcfg("MyFirstDIY")                       # 注册名 = CamelCase = training.task_name
@dataclass
class MyFirstDIYCfg(Go2JoystickCfg):                 # 直接继承内置 Go2 joystick cfg
    pass

@registry.env("MyFirstDIY", sim_backend="mujoco")    # 同名可对多后端各注册一次
@registry.env("MyFirstDIY", sim_backend="motrix")
class MyFirstDIYTask(Go2WalkTask):                    # 复用内置 env 类
    pass
# 别忘了把本模块加进 go2 包的 __unilab_registry_modules__，spawn 子进程才能发现它
```

**代码：UniLab:跑通自己注册的 task（极短训练当冒烟）**

```bash
# UniLab 无现成 zero agent 入口，最小验证用「极短训练」代替:env/迭代数走 Hydra 覆盖（不是 flag）
uv run train --algo ppo --task my_first_diy --sim mujoco \
    algo.num-envs=64 algo.max-iterations=3 training.no_play=true
# 注:--task 用小写 slug（my_first_diy），对应 conf/ppo/task/my_first_diy/mujoco.yaml;
#     注册名（CamelCase MyFirstDIY）经该 owner YAML 的 training.task_name 绑定
```

> [!CAUTION]
> **陷阱：UniLab 注册后 `make()`/CLI 报 task not found**
>
> **错误描述**：装饰器都打了，跑 `train --task my_first_diy` 仍报找不到。**现象后果**：以为装饰器用错，反复改签名。**根本原因**：UniLab 跨进程一律用 `spawn` context（干净解释器），子进程*不继承*父进程已 import 的模块——若新模块没进所属包的 `__unilab_registry_modules__`，`ensure_registries()` 在子进程里就发现不了它。**正确做法**：把模块名加进该包的 `__unilab_registry_modules__`；仓库外的包用环境变量 `UNILAB_EXTRA_REGISTRY_PACKAGES` 注入。对照 mjlab：mjlab 用 `register_mjlab_task` 写进私有 `_REGISTRY`（不是 `gym.register`），靠 `import_packages` 递归 import `mjlab.tasks` 子包触发；两框架都是「导入即注册」，但 UniLab 多一层 spawn 子进程的发现契约。

<a id="sec-rlmc-diy-pretest"></a>
## 前置自测
本章是整部的收口实战，依赖前面几乎所有实践章。下面五题覆盖最关键的前置概念，**答不出 $\ge 3$ 题，先回对应章节复习再继续**。

> [!WARNING]
> **练习：开课前自测**
>
> 1.  （Manager 时序）[第 12 章](12_第一个项目：从装通环境到自己写的任务.md)：Manager-Based 环境一个 `step` 内，`ActionManager`、`ObservationManager`、`RewardManager`、`TerminationManager` 的调用先后是什么？若漏配 `TerminationManager` 会怎样？（答错回看 [第 12.4.2 节](12_第一个项目：从装通环境到自己写的任务.md#sec-rlmc-setup-step)）
>
> 2.  （观测契约）[第 15 章](15_观测与动作空间设计：从MDP到ObservationManager.md)：actor 组与 critic 组的 `enable_corruption` 为何一般取不同值？critic 组放 privileged 观测时 `enable_corruption=False` 的含义？（答错回看 [第 15.4 节](15_观测与动作空间设计：从MDP到ObservationManager.md#sec-rlmc-asymmetric)）
>
> 3.  （资产建模）[第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md)：用 sw2urdf 导出的 URDF 中 `<inertial>` 的 mass/origin/inertia 各描述什么？inertia 张量非对角元全零意味着什么？（答错回看 [第 13.8 节](13_机器人资产全链路：URDF到MJCF与USD.md#sec-rlmc-assets-inertia)）
>
> 4.  （执行器）[第 14 章](14_Actuator建模与系统辨识.md)：`ImplicitActuatorCfg` 的 `stiffness`/`damping` 如何映射到 PD 控制？`stiffness=0` 时退化为什么控制？（答错回看 [第 14.4 节](14_Actuator建模与系统辨识.md#sec-rlmc-act-delta)）
>
> 5.  （奖励）[第 16 章](16_奖励、课程与终止设计.md)：reward 设计里“乘法门控”与“加法组合”各自优缺点？random agent 的 episode reward 符号由什么决定？（答错回看 [第 16.2.1 节](16_奖励、课程与终止设计.md#sec-rlmc-rew-fourlayers)）

<a id="sec-rlmc-diy-goals"></a>
## 本章目标
学完本章，你应该**能够**（每条都可当场验收）：

1.  **在 mjlab 中从零注册一个全新任务**——按 EntityCfg $\to$ SceneCfg $\to$ 七大 Manager $\to$ `register_mjlab_task` 六步法配齐并跑通；

2.  **在 Isaac Lab 中创建一个独立 extension**——遵循 HOVER 仓库的目录范式，`pip install -e .` 后可注册可训练；

3.  **执行完整的验证三步走**——smoke test $\to$ zero agent $\to$ random agent，每步说得出明确的通过标准；

4.  **系统性地定位并修复**自定义环境最常见的十类 bug，并能从“症状”反推“根因”；

5.  **把任意 URDF/MJCF 机器人接入双框架**，跑通从模型导入到策略训练的端到端九步流水线；

6.  **根据任务特征选择 Manager-Based 还是 Direct workflow**，并说清选择理由。

**知识导航。**本章在全书中的位置如下。

![示意图](assets/21_prac_diy_forest_1.svg)

**前置桥接。**[第 12 章](12_第一个项目：从装通环境到自己写的任务.md) 立了 Manager-Based 架构与一个 step 的概念顺序，[第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md) 立了 CAD$\to$URDF$\to$MJCF/USD 的资产管线，[第 14 章](14_Actuator建模与系统辨识.md) 立了执行器建模，[第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md) 把这些零件组合到一个内置四足任务。本章把它们*合到一起*：你将为一个*框架里没有的*机器人，独立走完从模型到策略的全程。

**阅读时间。**精读（含动手在某框架走完六步法 + 验证三步走）约 6–8 小时；速读（只读各节概念主线 + 验证三步走 + 十大 bug 表 + 小结）约 75 分钟；查阅（按 [第 30.11 节](#sec-rlmc-diy-bugs) 十大 bug 表 + [第 30.17 节](#sec-rlmc-diy-trouble) 故障手册定位）按需。

<a id="sec-rlmc-diy-dvi"></a>
## 方法论：分治-验证-集成（DVI）
**本节解决什么问题**：在写任何配置之前，先确立一套*贯穿全章*的工程原则，把“训练不收敛”这种模糊症状变成可逐项排除的有限清单。

<a id="sec-rlmc-diy-dvi-motivation"></a>
### 动机：照搬内置任务为什么会出错
最自然的做法是复制一个相近的内置任务（如某个 `anymal_c_velocity`），把机器人模型换成自己的，其余尽量不动。这条捷径几乎一定会碰到三类问题，而且*都不报错*：

- **关节名不匹配**。内置任务的观测/动作配置通过关节名引用特定关节（如 `["FL_hip_joint", ...]`）。你的机器人关节名不同，配置*静默失败*——观测返回全零或维度错误，但程序照跑。

- **动力学特性不同**。内置任务的 action scale、reward 的 std、termination 阈值都是*针对那台机器人*调好的。你的机器人更重、更矮、力矩范围不同——直接套旧值，轻则训练慢，重则策略崩。

- **任务语义不同**。速度跟踪的 reward 是追踪指令速度；你的任务若是抓取、平衡或导航，reward 结构完全不同，照搬毫无意义。

<a id="ins-rlmc-diy-coupling"></a>

> [!TIP]
> **洞见 30.1：自定义环境的“难”是耦合，不是代码量**
>
> 一个完整环境通常只有 300–500 行配置，比内置任务多写的也就一两百行——*代码量从不是瓶颈*。真正的难点是：**每一行配置都与物理模型和任务语义紧耦合**。action 配置引用 robot entity 的关节名，观测配置引用 scene 中各 entity 的状态，reward 配置又引用观测算出的中间量。这条耦合链上任何一环错位，都不会触发编译/运行异常，而是*在数千 iteration 后*以“reward 曲线平坦”或“行为诡异”浮现。于是 debug 的搜索空间不是“代码哪一行写错”，而是“MDP 的哪个组件、哪个维度、哪个坐标系不对”——后者大得多。本章所有方法论，本质都是*把这条耦合链拆开、逐环单独验证*，把指数级搜索压成线性排查。

<a id="sec-rlmc-diy-dvi-three"></a>
### DVI 三原则
本章的核心方法论是**分治-验证-集成**（Divide-Verify-Integrate, DVI）：

1.  **分治**：把环境搭建拆成独立模块——模型验证、action 验证、obs 验证、reward 验证、termination 验证；

2.  **验证**：每个模块有*不需要训练策略*就能检查正确性的方法（这是关键——训练一次几小时，验证一个模块几秒）；

3.  **集成**：模块逐步组合，*每加一个就跑一次 smoke test*——若崩，错误一定在最后加的那个。

<a id="ins-rlmc-diy-pcb"></a>

> [!TIP]
> **洞见 30.2：DVI 与硬件“板级测试”的同构**
>
> DVI 就像电子工程的板级测试：你不会把所有芯片焊上 PCB 才通电，而是先测电源能否输出正确电压、再测时钟是否稳定，然后逐个焊、每焊一个重测——新芯片让系统挂了，故障一定在最后焊的那个。类比到 RL 环境：每加一个 Manager 配置就重跑一次 smoke test，环境崩了，错误一定在最后加的那个 Manager。这个类比的**边界**在于：PCB 测试有明确的数值判据（电压在阈值内），而 RL 环境的“正确性”有时需要更多领域判断（如“random agent 的 reward 方差应该多大才算合理”）——所以 DVI 的“验证”一步在 RL 里既有硬判据（无 NaN、维度对、有方差），也有软判据（行为在 viewer 里看着合理）。

> [!CAUTION]
> **陷阱：把“环境搭建”当成一次性工作**
>
> **错误描述**：花两天搭好环境，认定后面只剩调超参。**现象后果**：观测归一化错误、reward 量纲不对、DR 范围不合理这类问题，往往训练数千 iteration 后才暴露，届时你早已在“调超参”的错误方向上耗了几天。**根本原因**：环境正确性不是布尔量，而是要在不同 DR、不同 command、不同地形下*持续成立*的性质。**正确做法**：把环境验证脚本（smoke/zero/random 三步）做成 CI 的一部分，每次改环境自动跑一遍；并坚持“每次只改一项配置”，便于归因。

> [!WARNING]
> **练习：DVI 热身**
>
> 1.  **\[回顾\]** 列出 [第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md)、[第 25 章](25_人形Locomotion：从四足到双足.md)、[第 27 章](27_机械臂与灵巧手操作.md) 各自用的内置环境名，标注哪些是 mjlab 内置、哪些是 Isaac Lab 内置。*验收*：一张三行表。
>
> 2.  **\[设计\]** 你实验室有一台六自由度机械臂（关节名与 [第 27 章](27_机械臂与灵巧手操作.md) 的 YAM 完全不同）。若直接复制操作任务的 env cfg，列出 $\ge 5$ 个必须改的配置项及原因。*验收*：5 条“配置项 + 为什么”。
>
> 3.  **\[思考\]** 从 MDP 四元组 $(S,A,R,T)$ 出发，分析“训练不收敛”可能的错误来源各落在哪个组件，并各举一个*不报错*的失败例子。*验收*：四组“组件—静默失败例”。

<a id="sec-rlmc-diy-mjlab"></a>
## mjlab 自定义任务：六步法 + 验证三步走
**本节解决什么问题**：在 mjlab 中从零创建一个完整的自定义 RL 环境，掌握 EntityCfg $\to$ SceneCfg $\to$ 七大 Manager $\to$ `register_mjlab_task` 的全流程，并用验证三步走在训练前堵住绝大多数坑。

<a id="sec-rlmc-diy-mjlab-philosophy"></a>
### 概念主线：mjlab 的“配置即环境”哲学
mjlab 的环境设计哲学是**配置即环境**：你*不*继承任何环境基类、*不*重写 `step()`。整个环境由一串 dataclass 配置组成，框架据此自动编排物理仿真、观测计算、奖励计算、终止检查与 reset。mjlab 共有九大 Manager，自定义任务必配前七个（`ObservationManager`、`ActionManager`、`RewardManager`、`TerminationManager`、`EventManager`、`CommandManager`、`CurriculumManager`），后两个（Metrics/Recorder）有合理默认值。

<a id="ins-rlmc-diy-di"></a>

> [!TIP]
> **洞见 30.3：Manager-Based 的双重身份：依赖注入 $\equiv$ MDP 形式化**
>
> Manager-Based 架构可从两个看似无关的角度理解。**软件工程视角**：它是依赖注入（Dependency Injection）框架——每个 Manager 是可替换组件，框架（容器）负责按正确顺序调用它们，你只需提供正确配置，不必关心调度。**强化学习视角**：它是 MDP 形式化的直接映射——`ObservationManager` 算 $s_t$、`ActionManager` 施加 $a_t$、`RewardManager` 算 $r_t$、`TerminationManager` 判 $d_t$、`EventManager` 处理初始状态分布 $\rho_0$ 与环境参数随机化。两个视角的*交汇点*是：好的 MDP 设计恰好就是好的模块化设计——观测/奖励/动作的独立性，既是 MDP 的数学性质（reward 不该依赖 action 空间的具体实现），又是软件工程的低耦合高内聚。把握这个交汇点，面对复杂自定义环境时你才能做出正确的拆分决策。

**反事实推理：跳过某个 Manager 会怎样。**两个最易被忽视的 Manager：

- **不配 `TerminationManager`**：环境永不 reset，episode 长度趋于无穷。这不会让 PPO 的回报估计失控——RSL-RL 每轮只收 `num_steps_per_env` 步，在 rollout 末尾用价值自举截断（[第 17 章](17_训练管线与超参调优.md)），$\gamma<1$ 时回报有界；真正的问题是失败状态不被截断、初始状态得不到重采样，物理状态会逐渐漂到不合理区域（关节超限、穿模、NaN），最终仿真崩溃。

- **不配 `EventManager`（的 reset 随机化）**：每个 episode 初始状态完全相同，策略 overfit 到这一个初始状态——换个稍异的初始位姿就失效。固定基座操作里尤其严重：物体每次都在同一处，策略学到的是一条*固定抓取轨迹*而非泛化抓取能力。

<a id="sec-rlmc-diy-mjlab-sixstep"></a>
### 配置详解：六步法逐步实现
以一个“自定义四足速度跟踪”为贯穿案例（非 Go2/ANYmal 的非标四足，MJCF 已由 [第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md) 的 sw2urdf 流程备好）。

**Step 1：定义 Robot EntityCfg。**EntityCfg 告诉框架“机器人 MJCF 在哪、初始状态是什么、关节怎么分组驱动”：

**代码：Step 1 —— Robot Entity（`my_robot/robot_cfg.py`）**

```python
import mujoco
from mjlab.entity import EntityCfg, EntityArticulationInfoCfg
from mjlab.actuator import BuiltinPositionActuatorCfg

# mjlab 用 spec_fn（返回 MjSpec 的可调用对象）指向模型，框架 spec.compile() 出 MjModel;
# 执行器落在 articulation.actuators，用 target_names_expr 绑关节名（不是 Isaac 的 joint_names_expr）
MY_QUADRUPED_CFG = EntityCfg(
    spec_fn=lambda: mujoco.MjSpec.from_file("my_robot/xmls/my_quad.xml"),
    init_state=EntityCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.45),                 # 初始高度:必须 > 站立时脚到 base 的距离
        rot=(1.0, 0.0, 0.0, 0.0),             # wxyz 四元数（Hamilton 约定）
        joint_pos={
            ".*_hip_joint":   0.0,            # 正则匹配所有 hip 关节
            ".*_thigh_joint": 0.7,
            ".*_calf_joint":  -1.4,
        },
    ),
    articulation=EntityArticulationInfoCfg(
        actuators={
            "legs": BuiltinPositionActuatorCfg(
                target_names_expr=[".*"],     # 见 Step 3 陷阱:勿误含 freejoint
                stiffness=25.0,               # PD 刚度 (Nm/rad)
                damping=0.5,                  # PD 阻尼 (Nm*s/rad)
                effort_limit=33.5,
            ),
        },
    ),
)
```

两个**关键决策点**：（1）**初始高度** `pos[2]` 必须大于机器人站立时脚到 base 的距离——设太低，初始腿穿地，MuJoCo 接触求解器产生巨大弹出力把机器人弹飞；设太高，自由落体落地冲击可能触发 termination。正确做法是在 viewer 里手动 `mj_step` 几步看是否稳定站立。（2）**初始关节角**用 `".*_hip_joint": 0.0` 这类正则是 mjlab 标准模式，但若你的 MJCF 关节名不遵循 `prefix_type_joint` 惯例（如用了 `j1,j2,j3`），正则要相应改写。

**Step 2：定义 SceneCfg。**把机器人、地面（及可选地形）组合成场景：

**代码：Step 2 —— Scene（`my_robot/scene_cfg.py`）**

```python
from mjlab.scene import SceneCfg
# mjlab 的场景是 SceneCfg（不是 Isaac 的 InteractiveSceneCfg），机器人经 entities 字典进场，
# "robot" 这个 key 即各 MDP 项里 entity_name 引用的句柄;无 Isaac 的 prim_path/.replace 概念
scene_cfg = SceneCfg(
    num_envs=4096,
    env_spacing=3.0,                           # 多环境并行时相邻 env 间距
    entities={"robot": MY_QUADRUPED_CFG},      # 地面/地形走 terrain= 字段（平地可省）
)
```

`env_spacing` 太小则不同 env 的机器人可能互撞，太大则浪费显存；经验值为机器人最大尺寸的 3–5 倍。

**Step 3：定义 ActionsCfg。**

**代码：Step 3 —— Action（关节位置控制）**

```python
from mjlab.envs.mdp import JointPositionActionCfg

# mjlab:JointPositionActionCfg 用 entity_name + actuator_names（绑执行器名，内部
#   find_joints_by_actuator_names 解析）;Isaac Lab 才用 asset_name + joint_names
actions = {"joint_pos": JointPositionActionCfg(
    entity_name="robot",
    actuator_names=[".*"],       # 见下方陷阱（绑执行器，非直接绑关节）
    scale=0.25,                  # action in [-1,1] -> 增量 in [-0.25,0.25] rad
    use_default_offset=True,     # action=0 对应初始关节角（zero agent 站住的前提）
)}
```

**scale 的工程经验**（细节见 [第 15.5.3 节](15_观测与动作空间设计：从MDP到ObservationManager.md#sec-rlmc-action-scale)）：太大（如 1.0 rad）random agent 会剧烈乱动、立刻触发 termination；太小（如 0.01 rad）策略表达力受限。四足速度跟踪经验值 0.2–0.3 rad，人形 0.1–0.2 rad（关节范围更小），操作任务可到 0.5–1.0 rad（臂关节范围大）。

**Step 4：定义 ObservationsCfg（actor/critic 双组）。**延续 [第 19 章](19_特权学习与Teacher-Student蒸馏.md) 的非对称 actor-critic：actor 组只放部署时可得的本体感受，critic 组额外叠 privileged 观测。**此处有一个本部前几轮 introspect 实测纠正的关键事实**：mjlab 的 `cfg.observations` 是**一个 `dict[str, ObservationGroupCfg]`（键*就是*组名）**，内置 Go1/G1 velocity 用的两个组名是 `"actor"` 与 `"critic"`——**不是** `"policy"`/`"critic"`，也**不是**「`class ObservationsCfg` 内嵌 `class PolicyCfg`」那种 Isaac Lab 形态（Isaac Lab 才用类树 $+$ `policy` 组名）。这个差异不报错却致命：照 Isaac 形态写 `obs["policy"]`，在真 mjlab 上当场 `KeyError: 'policy'`（实跑跑 [第 30.6.3 节](#sec-rlmc-diy-threestep) 的 smoke_test 即复现）。下面给**mjlab 真实的 dict 形态**：

**代码：Step 4 —— Observation（mjlab 真实形态:dict 键即组名 actor/critic;真名 ObservationTermCfg，无 ObsTerm 别名）**

```python
from mjlab.managers import ObservationGroupCfg, ObservationTermCfg
from mjlab.envs.mdp import (base_lin_vel, base_ang_vel, projected_gravity,
                            generated_commands, joint_pos_rel, joint_vel_rel,
                            last_action, height_scan)

# mjlab:observations 是 dict[str, ObservationGroupCfg]，键即组名（实测内置 Go1/G1 用 "actor"/"critic"，非 "policy"）
observations = {
    "actor": ObservationGroupCfg(                # actor 组:部署时可得（注意键名是 "actor" 不是 "policy"）
        terms={                                  # mjlab:观测项放在 terms 字典里（不是关键字参数/类属性）
            "base_lin_vel":      ObservationTermCfg(func=base_lin_vel),       # 3
            "base_ang_vel":      ObservationTermCfg(func=base_ang_vel),       # 3
            "projected_gravity": ObservationTermCfg(func=projected_gravity),  # 3
            "velocity_commands": ObservationTermCfg(func=generated_commands,
                                     params={"command_name": "base_velocity"}),  # 3
            "joint_pos": ObservationTermCfg(func=joint_pos_rel),             # N_joints
            "joint_vel": ObservationTermCfg(func=joint_vel_rel),             # N_joints
            "actions":   ObservationTermCfg(func=last_action),               # N_joints
        },
    ),
    "critic": ObservationGroupCfg(               # critic 组:privileged
        enable_corruption=False,                 # critic 不加观测噪声（见 \cref{sec:rlmc-asymmetric}）
        terms={
            "base_lin_vel":      ObservationTermCfg(func=base_lin_vel),
            "base_ang_vel":      ObservationTermCfg(func=base_ang_vel),
            "projected_gravity": ObservationTermCfg(func=projected_gravity),
            "velocity_commands": ObservationTermCfg(func=generated_commands,
                                     params={"command_name": "base_velocity"}),
            "joint_pos": ObservationTermCfg(func=joint_pos_rel),
            "joint_vel": ObservationTermCfg(func=joint_vel_rel),
            "actions":   ObservationTermCfg(func=last_action),
            # privileged:仅 critic 可见的真实量（如高度扫描/地形、接触力等，部署时不可得）
            "height_scan": ObservationTermCfg(func=height_scan),
        },
    ),
}
```

**两组的项怎样写才稳**：观测拼接对顺序敏感（拼出来的向量第 $k$ 维必须稳定对应某个量）。上面把两组各列一遍，一眼能看清每组的组成；也可以像 mjlab 内置任务那样写 `critic_terms = {**actor_terms, ...}`——Python 字典保持插入顺序，展开后 actor 的项在前、特权项接在后面，顺序同样稳定。

> [!CAUTION]
> **陷阱：mjlab 观测组名是 `actor`/`critic`，照 Isaac 写 `obs["policy"]` 当场 KeyError**
>
> **错误描述**：从 Isaac Lab 迁来的代码用 `obs["policy"]` / `observation_space["policy"]` / `class PolicyCfg`。**现象后果**：在真 mjlab 上跑 smoke_test 立刻 `KeyError: 'policy'`（`observation_manager` 的组名 `dict_keys(['actor','critic'])`）。**根本原因**：mjlab 用 `dict[str,ObservationGroupCfg]`、内置任务把 actor 组命名为 `"actor"`；Isaac Lab 用类树且默认组名 `"policy"`——两框架*组名与组织形态都不同*。**正确做法**：写诊断脚本时**先 `print(list(obs.keys()))` 拿到真实组名再索引**，别硬编码 `"policy"`；要让脚本跨框架可移植，用 `next(iter(obs.keys()))` 取「第一个（actor）组」而非写死字符串。这正是本章反复强调的「命名静默失败」的一个实例，值得在动手前先记住。

**Step 5：定义 rewards 与 terminations。**奖励按 [第 16 章](16_奖励、课程与终止设计.md) 的四层框架（Tracking/Regularization/Contact/Style）组织：

**代码：Step 5 —— Reward / Termination（mjlab 真名 RewardTermCfg/TerminationTermCfg）**

```python
# mjlab velocity 真实函数名（非 Isaac 的 track_lin_vel_xy_exp 等）:tracking 用
#   track_linear_velocity / track_angular_velocity（精度参数叫 std），通用正则在 envs.mdp
rewards = {                                   # mjlab:rewards 是 dict[str, RewardTermCfg]
    # --- Tracking (正) ---
    "track_lin_vel": RewardTermCfg(func=track_linear_velocity, weight=1.5,
                         params={"command_name": "base_velocity", "std": math.sqrt(0.25)}),
    "track_ang_vel": RewardTermCfg(func=track_angular_velocity, weight=0.75,
                         params={"command_name": "base_velocity", "std": math.sqrt(0.5)}),
    # --- Regularization (负):mjlab 无 lin_vel_z_l2/ang_vel_xy_l2，用下面这些真名 ---
    "body_ang_vel":   RewardTermCfg(func=body_angular_velocity_penalty, weight=-0.05),
    "angular_mom":    RewardTermCfg(func=angular_momentum_penalty,      weight=-2.0e-3),
    "action_rate_l2": RewardTermCfg(func=action_rate_l2,   weight=-0.01),
    "dof_torques_l2": RewardTermCfg(func=joint_torques_l2, weight=-2.0e-4),
    "dof_acc_l2":     RewardTermCfg(func=joint_acc_l2,     weight=-2.5e-7),
    # --- Contact(sensor_name 填场景里 ContactSensor 的名字) ---
    "feet_air_time":  RewardTermCfg(func=feet_air_time, weight=0.125,
                          params={"sensor_name": "feet_ground_contact", "threshold_max": 0.5,
                                  "command_name": "base_velocity"}),
    "self_collision": RewardTermCfg(func=self_collision_cost, weight=-1.0,
                          params={"sensor_name": "self_collision"}),
}

terminations = {                              # mjlab:terminations 是 dict[str, TerminationTermCfg]
    "time_out":     TerminationTermCfg(func=time_out, time_out=True),
    "base_contact": TerminationTermCfg(func=illegal_contact,   # mjlab velocity.mdp 真实函数
                        params={"sensor_name": "nonfoot_ground_contact", "force_threshold": 1.0}),
}
```

**奖励权重的初始设定经验法则**（一张可照抄的起点表，细节见 [第 16.2.1 节](16_奖励、课程与终止设计.md#sec-rlmc-rew-fourlayers)）：

| 类别 | 典型权重范围 | 调节原则 |
|:---|:---|:---|
| Tracking（正） | $0.5 \sim 3.0$ | 占总正奖励的 $60\%\sim 80\%$ |
| Regularization（负） | $-0.1 \sim -0.001$ | 不应超过 tracking 奖励的 $20\%$ |
| Contact（正/负） | $0.05 \sim 1.0$ | 别让触地惩罚压过 tracking |
| Style（正） | $0.01 \sim 0.5$ | 最后添加，微调行为质量 |

一个实用技巧：先*只*开 tracking（其余 weight=0）确认能移动，再逐项打开 regularization、每次只加一项观察曲线与行为变化——这样能精确定位每个 reward 项对行为的影响。

**Step 6：组装 EnvCfg 并注册。**

**代码：Step 6 —— 组装与注册**

```python
from dataclasses import dataclass, field
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.tasks.registry import register_mjlab_task

# mjlab 用原生 @dataclass(kw_only);decimation 是 env cfg 顶层字段（不在 sim 里），
# 物理 dt 落在 sim.mujoco（无 Isaac 的 SimCfg(dt=,decimation=) 那种写法）
@dataclass(kw_only=True)
class MyQuadEnvCfg(ManagerBasedRlEnvCfg):
    scene:        SceneCfg          = field(default_factory=lambda: scene_cfg)
    observations: dict              = field(default_factory=lambda: observations)  # dict[str,ObservationGroupCfg]（键即组名 actor/critic）
    actions:      dict              = field(default_factory=lambda: actions)
    rewards:      dict              = field(default_factory=lambda: rewards)       # dict[str,RewardTermCfg]
    terminations: dict              = field(default_factory=lambda: terminations)  # dict[str,TerminationTermCfg]
    events:       dict              = field(default_factory=lambda: events)    # DR,dict[str,EventTermCfg]（见 \cref{sec:rlmc-diy-events}）
    commands:     dict              = field(default_factory=lambda: commands)  # 速度指令,dict[str,CommandTermCfg]
    decimation:        int   = 4           # 物理步 * 4 -> 50 Hz 策略（dt 在 sim.mujoco 配 0.005）
    episode_length_s:  float = 20.0

# mjlab 用私有 _REGISTRY，传 cfg 对象（不是 gym、也不是 entry_point 字符串）
register_mjlab_task(
    task_id="MyQuad-Velocity-Flat",
    env_cfg=MyQuadEnvCfg(),
    play_env_cfg=MyQuadEnvCfg(),       # play 变体通常关 noise/push（这里简化复用）
    rl_cfg=MyQuadPPOCfg(),
)   # runner_cls 可选，默认 MjlabOnPolicyRunner
```

注册后即可用标准命令启动训练与可视化：

**代码：mjlab:训练与可视化**

```bash
uv run train MyQuad-Velocity-Flat --env.scene.num-envs 4096 --headless
uv run play  MyQuad-Velocity-Flat --num-envs 1
```

> [!NOTE]
> **注：mjlab 注册用 `register_mjlab_task`，不是 gym**
>
> 经核 mjlab `tasks/registry.py`（mjlab 1.4.0）：内置任务一律用 `register_mjlab_task` 写进模块级私有 `_REGISTRY: dict[str, _TaskCfg]`（重复注册报错），**不用** `gym.register`；签名是 `register_mjlab_task(task_id, env_cfg, play_env_cfg, rl_cfg, runner_cls=...)`——`env_cfg`/`play_env_cfg`/`rl_cfg` 接*cfg 对象或工厂返回值*，不是 entry_point 字符串。`EntityCfg`/`ImplicitActuatorCfg`/`JointPositionActionCfg` 等类名以你所装 mjlab 版本源码为准（`JointPositionActionCfg` 在 mjlab 用 `entity_name`/`actuator_names` 字段，Isaac Lab 用 `asset_name`/`joint_names`）。

<a id="sec-rlmc-diy-threestep"></a>
### 运行验证：三步走（训练前必做）
环境注册后，**不要立即训练**。先跑三步验证，确保 MDP 每个组件正常——这是 DVI 方法论在 mjlab 侧的具体做法，三步合计两分钟，能省掉后面几天的弯路。

**第一步：Smoke Test（约 10 秒）——能否创建、reset、不报错。**

**代码：smoke_test.py**

```python
import torch
# mjlab 无 gym 式 make();从私有 _REGISTRY 取已注册 cfg，再实例化 ManagerBasedRlEnv
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

cfg = load_env_cfg("MyQuad-Velocity-Flat")        # 返回 deepcopy 的 env cfg
cfg.scene.num_envs = 4
env = ManagerBasedRlEnv(cfg, device="cuda")
obs, info = env.reset()
# 第一件事:打印真实组名，别假设叫 "policy"！mjlab 内置任务用 actor/critic，Isaac Lab 才用 policy
print("Obs groups:", list(obs.keys()))            # mjlab Go1/G1 实测 -> ['actor', 'critic']
ACTOR = next(iter(obs.keys()))                    # 取第一个（actor）组，跨框架可移植
print("Obs  shape:", obs[ACTOR].shape)
print("Action shape:", env.action_space.shape)
for _ in range(10):
    action = torch.zeros(4, env.action_space.shape[-1])
    obs, reward, terminated, truncated, info = env.step(action)
    assert not torch.isnan(obs[ACTOR]).any(), "NaN in obs!"
    assert not torch.isnan(reward).any(),     "NaN in reward!"
print("Smoke test passed.")
env.close()
```

**通过标准**：不报错，观测与奖励无 NaN。失败最常见的原因是 MJCF 编译错误或 joint name 不匹配。**第一行 `print(list(obs.keys()))` 不是可选的**——它一次性告诉你「这个框架/这个任务的观测组到底叫什么」，比翻文档快、比假设组名稳。养成「先 print 真实结构、再索引」的习惯，能躲掉本章一半的「命名静默失败」。

**第二步：Zero Agent（约 30 秒）——action=0 下物理是否合理。**因 `use_default_offset=True`，action=0 对应初始姿态，机器人应站住。

**代码：zero_agent_test.py**

```python
import numpy as np, torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

cfg = load_env_cfg("MyQuad-Velocity-Flat"); cfg.scene.num_envs = 16
env = ManagerBasedRlEnv(cfg, device="cuda")
obs, info = env.reset()
rewards_history = []
for step in range(200):                       # 约 4 秒（50 Hz 下 200 步）
    action = torch.zeros(16, env.action_space.shape[-1])
    obs, reward, terminated, truncated, info = env.step(action)
    rewards_history.append(reward.mean().item())
    if step == 0:
        # 直接读仿真状态里的 base 高度;勿用 projected_gravity 当高度代理（二者无关）
        h = env.unwrapped.scene["robot"].data.root_link_pos_w[:, 2].mean().item()
        print(f"Step 0 base height: {h:.3f}")
print(f"Mean reward: {np.mean(rewards_history):.4f}  std: {np.std(rewards_history):.4f}")
print(f"Any terminated: {terminated.any().item()}")
```

**通过标准**：机器人 200 步内*不倒*（terminated 全 False）——倒了说明初始关节角不在平衡点；base 高度*基本不变*（允许几毫米 几厘米下沉，阻尼会让关节略松；实测内置 Go1 zero agent 200 步 base 高度 $0.307\to 0.250$）；reward 是**一个绝对值不大的常数**——**符号取决于你配了哪些项**：纯正则惩罚（无 alive/upright）时为*小负值*（不移动则 tracking 近零、无动作则正则惩罚近零），但若配了 `alive`/`upright` 这类「站着就给正分」的项，则会是*小正值*（实测内置 Go1 含 alive/upright 时 reward $\approx +0.076$）。**所以别把「reward 必须为负」当硬判据**——zero agent 真正要看的是*不倒* $+$ *无 NaN* $+$ reward 是个稳定的小常数（不该是 $\pm 100$ 这种大值，那说明某项量纲错）。reward 的正负只是「你配了哪些项」的推论，不是环境对错的判据。

<a id="ins-rlmc-diy-zeroagent"></a>

> [!TIP]
> **洞见 30.4：zero agent 是自定义环境最有价值的诊断工具**
>
> 为什么 zero agent 比任何训练曲线都先值得看？因为 action=0 是策略*探索的起点*（`use_default_offset=True` 下它就是默认姿态）。如果起点都不稳定——机器人在零动作下都站不住——那么 PPO 的初始 rollout 全是“跌倒—reset”的灾难样本，advantage 估计里没有任何“做对了”的正信号可供策略爬升，再好的算法也学不出东西。换句话说，zero agent 检查的是*优化问题的可行性*，而非策略的优劣。这条洞察可推广：任何 RL 任务，先确认“什么都不做”的 baseline 行为是否合理，再谈学习。

**第三步：Random Agent（约 2 分钟）——奖励有方差、终止会触发、reset 正常。**

**代码：random_agent_test.py**

```python
import numpy as np, torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

cfg = load_env_cfg("MyQuad-Velocity-Flat"); cfg.scene.num_envs = 64
env = ManagerBasedRlEnv(cfg, device="cuda")
obs, info = env.reset()
ep_rewards, ep_lengths = [], []
cur_r = torch.zeros(64); cur_l = torch.zeros(64)
for step in range(2000):                       # 约 40 秒
    action = torch.randn(64, env.action_space.shape[-1])
    obs, reward, terminated, truncated, info = env.step(action)
    cur_r += reward; cur_l += 1
    done = terminated | truncated
    if done.any():
        ep_rewards.extend(cur_r[done].tolist()); ep_lengths.extend(cur_l[done].tolist())
        cur_r[done] = 0; cur_l[done] = 0
print(f"Completed episodes: {len(ep_rewards)}")
print(f"Ep reward: {np.mean(ep_rewards):.2f} +/- {np.std(ep_rewards):.2f}")
print(f"Ep length: {np.mean(ep_lengths):.1f} +/- {np.std(ep_lengths):.1f}")
```

**通过标准**：完成的 episode 数 $>0$（终止在工作）；episode 长度*有方差*（不同随机动作存活时间不同）；reward*有方差*（奖励对动作有区分度）；episode reward 为*负*（随机策略乱动必然摔，纯负则信号清晰；实测内置 Go1 random agent epReward $\approx -1.56$、epLen $91\pm 55$ 步——方差大正说明终止/奖励都在工作）。若 random agent 的 reward 恒为常数，说明 reward 没和动作关联——见 [第 30.11 节](#sec-rlmc-diy-bugs) Bug 4。

<a id="sec-rlmc-diy-explore"></a>
### 从零探路：照着一个真内置任务把结构「抄」对
上面三个脚本里反复出现一个动作：`print(list(obs.keys()))`、`load_env_cfg(...)` 再看里面有什么。这不是凑数——它是 DIY 最该先学会的一项**元技能**：**与其照书背 API，不如打开一个*已经能跑*的内置任务、把它的真实结构 print 出来，照着仿**。框架版本一变、字段名一改，背下来的写法就过期；但「列任务$\to$取一个$\to$打印它的真实结构」这套*查法*永不过期。本章 mjlab 侧观测组名是 `actor` 而非 `policy` 这件事，就是这么探明的——不是查文档，是 print 出来撞见的。

**一次完整的「打开真 env 逐项 introspect」session（可直接复制）。**下面这段在任何装了 mjlab 的机器上都能跑，它一次性回答「这个框架的观测组叫什么、每组多少维、动作多少维、reward 有哪些项、command 是什么」——这五个问题正好覆盖你 DIY 要保证正确的 MDP 五锚点：

**代码：introspect_builtin.py —— 把一个内置任务的真实结构全 print 出来**

```python
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

# 第 1 步:拿一个「已知能跑」的内置任务当模板（task id 从 `uv run list-envs` 抄）
cfg = load_env_cfg("Mjlab-Velocity-Flat-Unitree-Go1")
cfg.scene.num_envs = 2
env = ManagerBasedRlEnv(cfg, device="cuda")
obs, _ = env.reset()

# 第 2 步:观测——组名(S 锚点).别假设叫 "policy"！实测打印出 ['actor', 'critic']
print("obs groups :", list(obs.keys()))
for g, v in obs.items():
    print(f"  group {g!r:8} dim = {v.shape[-1]}")
# mjlab 官方 introspect 入口:逐组维度 + 每组的 active term 名
om = env.observation_manager
print("group dims :", om.group_obs_dim)          # {'actor': .., 'critic': ..}
print("actor terms:", om.active_terms["actor"])  # 逐项 term 名，核对顺序/拼写

# 第 3 步:动作(A 锚点)
print("action dim :", env.action_space.shape[-1])
# 第 4 步:reward(R 锚点)——有哪些项、权重多少
print("reward terms:", list(env.reward_manager.active_terms))
# 第 5 步:command(任务指令)——有哪些
print("commands   :", list(env.command_manager.active_terms))
env.close()
```

把这段对你*自己*的任务再跑一遍，逐行和「你以为配的」对照——**对不上的那一项，就是你下一个 bug**。这比训练几小时后看平坦曲线再回头猜，快几个数量级。

<a id="ins-rlmc-diy-introspect"></a>

> [!TIP]
> **洞见 30.5：查得到比背得住更可靠：把核实变成可复用技能**
>
> 本书给的所有配置代码块都是「某版本下的快照」，会随框架升级漂移（本部实跑就遇到过 mjlab 的观测组名、reward 函数真名、rsl-rl 的文件位置与早前版本不一致的情形）。所以真正要内化的不是*某个字段叫什么*，而是**「拿到一个陌生框架，怎么三五行 print 出它的真实结构」**：（1）`list-envs` 列出能跑的任务；（2）`load_env_cfg` 把一个 cfg 取出来 print；（3）建一个 2-env 的 `env`，对 `observation_manager`/`action_manager`/`reward_manager`/`command_manager` 逐个问 `active_terms`。UniLab 侧对应动作是 `registry.list_registered_envs()` $+$ 读 `obs_groups_spec`；Isaac Lab 侧是 `gym.registry` $+$ `env.observation_manager`。**框架会换，print 真实结构的习惯不会过期**——本章每一处「实测结果与文档不符」都是用这一步查出来的。

<a id="sec-rlmc-diy-customterm"></a>
### 代码走读：自定义 Reward/Obs Term
当内置 term 不够用时，自定义 term 的标准模式（与 [第 12.11 节](12_第一个项目：从装通环境到自己写的任务.md#sec-rlmc-fp-mjlab) 一致，这里给可直接套的骨架）：

**代码：自定义 reward term 及其注册**

```python
def my_custom_tracking_reward(env, asset_cfg, command_name: str,
                              std: float = 0.25) -> torch.Tensor:
    """自定义速度跟踪奖励，返回 [B] 一维 tensor."""
    actual_vel = env.scene["robot"].data.root_link_lin_vel_b[:, :2]  # base frame！
    cmd_vel    = env.command_manager.get_command(command_name)[:, :2]
    error      = torch.norm(actual_vel - cmd_vel, dim=-1)
    return torch.exp(-error**2 / std**2)                            # 高斯核

rewards = {                                # mjlab:dict[str, RewardTermCfg]（无 RewTerm 别名）
    "my_tracking": RewardTermCfg(func=my_custom_tracking_reward, weight=2.0,
        params={"asset_cfg": SceneEntityCfg("robot"),
                "command_name": "base_velocity", "std": 0.25}),
}
```

**命名约定**：函数名应描述“算什么”而非“在哪个任务用”。好名：`track_lin_vel_xy_exp`、`feet_air_time`、`base_height_penalty`；坏名：`my_reward`、`task1_bonus`、`reward_v2`——好名让 term 可跨任务复用。

<a id="sec-rlmc-diy-mjlab-pitfalls"></a>
### 常见陷阱

> [!CAUTION]
> **陷阱：`joint_names` 正则误含 freejoint**
>
> **错误描述**：用 `[".*"]` 匹配所有关节，但 MJCF 里还有 freejoint（6-DoF 浮基关节）。**现象后果**：action 维度多出 6 维，策略直接“控制底盘位姿”——训出的策略物理上无意义。**根本原因**：freejoint 也是“joint”，正则一锅端。**正确做法**：用精确正则 `["FL_.*","FR_.*","HL_.*","HR_.*"]`，或排除式 `["(?!root).*"]`；并打印 `env.action_manager.total_action_dim` 确认维度。

> [!CAUTION]
> **陷阱：`dt` 与 `decimation` 配出过高策略频率**
>
> **错误描述**：`dt=0.01, decimation=1` $\Rightarrow$ 策略 100 Hz。**现象后果**：每步状态变化极小、reward 信号极弱，PPO 难以学到有效更新。**根本原因**：策略频率太高，单步动作几乎不改变世界。**正确做法**：`dt=0.002~0.005, decimation=4~10` $\Rightarrow$ 20–50 Hz，且策略频率应与真机部署频率匹配。

> [!CAUTION]
> **陷阱：RewardTermCfg 的 func 返回了错误形状**
>
> **错误描述**：reward 函数返回 `[B,1]` 而非 `[B]`。**现象后果**：RewardManager 内部 squeeze 失败或广播出错。**根本原因**：约定被破坏。**正确做法**：所有 reward/termination term 的返回值必须是 `[B]` 一维 tensor（长度 = num_envs）。

> [!CAUTION]
> **陷阱：观测里的速度用了 world frame**
>
> **错误描述**：用 `root_link_lin_vel_w`（world frame）作观测。**现象后果**：底盘朝向一变，同样的前进速度在 world frame 里表示不同，观测变得不稳定，策略学不会。**根本原因**：观测应对“朝向”不变。**正确做法**：用 `root_link_lin_vel_b`（body frame）——前进方向恒为 x 轴，与朝向无关。这是“不报错却不收敛”的典型，也是 [第 30.11 节](#sec-rlmc-diy-bugs) 多条 bug 的共同根因。

> [!WARNING]
> **练习：mjlab 六步法**
>
> 1.  **\[实践\]** 按六步法，为一个倒立摆（action=cart 力，obs=pole 角与角速度，reward=保持直立时长）在 mjlab 中创建自定义环境，跑通 smoke + zero agent。*验收*：zero agent 下 pole 不*瞬间*倒、smoke 无 NaN。
>
> 2.  **\[调试\]** 你的四足 smoke test 通过，但 zero agent 第一步就“弹飞”（base height $>5$ m）。列出三个可能原因与排查步骤。*验收*：3 组“原因—排查”，至少含初始高度与初始穿模。
>
> 3.  **\[跨章综合\]** 结合 [第 18 章](18_域随机化.md)，为该四足加三项 DR（mass、friction、joint damping），设计一个验证实验：无 DR 训 baseline、加 DR 再训，用 sim2sim 对比两策略在不同物理参数下的鲁棒性。*验收*：实验设计 + 至少一个对比指标。

<a id="sec-rlmc-diy-mjlab-unilab"></a>
### 三框架同一概念：UniLab 的「子类即环境」从零路径
mjlab 的六步法本质是*填一串 dataclass 配置*，框架据此自动编排 step。UniLab 走的是**另一条路**：它*不是* Manager-Based——你**继承 `NpEnv`（或其 locomotion 子类）并重写 `update_state`**，在一个方法里一处算 obs/reward/terminated（替代 mjlab/Isaac Lab 的 Obs/Reward/Term 三个 Manager），reward 不写成 `RewTerm` 类树而是**标量字典 + 派发表**。这把「配置即环境」换成了「子类即环境」，但分层与注册的*心智模型*与 mjlab 一致（机器人无关 cfg $+$ 注入资产 $+$ 训练超参 $+$ 导入即注册）。下面把 mjlab 六步法逐步对照到 UniLab。

**Step 1–2（Entity $+$ Scene）$\to$ UniLab 的 SceneCfg。**UniLab 没有独立的 EntityCfg/执行器配类（mjlab 用 `EntityCfg` $+$ `BuiltinPositionActuatorCfg`）；**机器人模型、传感器、PD 增益分别落在 MJCF/Motrix XML、`SceneCfg` 与 `PdControlConfig`**。MJCF 的 keyframe `home` 提供 `default_angles`（动作残差基准）：

**代码：UniLab Step 1–2 —— SceneCfg $+$ PD 增益（对照 mjlab EntityCfg $+$ BuiltinPositionActuatorCfg）**

```python
from dataclasses import dataclass, field
from unilab.base.scene import SceneCfg
from unilab.envs.locomotion.common.base import LocomotionBaseCfg

@registry.envcfg("MyQuadJoystick")
@dataclass
class MyQuadJoystickCfg(LocomotionBaseCfg):
    scene: SceneCfg = field(default_factory=lambda: SceneCfg(
        model_file="src/unilab/assets/robots/my_quad/scene_flat.xml"))  # MJCF，含 keyframe home + 传感器
    max_episode_seconds: float = 20.0
    sim_dt: float = 0.005          # 物理步（validate() 强制 sim_dt <= ctrl_dt）
    ctrl_dt: float = 0.02          # 控制步 -> sim_substeps = ctrl_dt/sim_dt = 4
    reward_config: "RewardConfig | None" = None   # 必须经 Hydra 注入（见 Step 5）
    # PD 增益经 control_config（PdControlConfig: Kp 默认 35.0, Kd 默认 0.5, action_scale 0.25）
```

**Step 3–4（Action $+$ Observation）$\to$ UniLab `apply_action` $+$ `obs_groups_spec`。**动作*不配 JointPositionActionCfg 类*——基类 `apply_action` 已把动作当作关节位置目标残差：`ctrl = action * action_scale + default_angles`（与 mjlab `use_default_offset=True` 等价）。观测的 actor/critic 双组经 `obs_groups_spec` 声明维度，`_compute_obs` 里 actor 组只放真机可得量（可加噪声）、critic 组追加特权量（无噪声）——与 mjlab 的非对称 actor-critic 思想相同，只是 UniLab **env 侧固定用 `obs`/`critic` 两个组名**（mjlab 内置任务用 `actor`/`critic`，Isaac Lab 用 `policy`/`critic`——三框架的 actor 侧组名各不相同，这正是写跨框架脚本要先 `print(list(obs.keys()))` 的原因）：

**代码：UniLab Step 3–4 —— 动作（残差 PD）$+$ 观测双组**

```python
import numpy as np
from unilab.base.np_env import NpEnvState
from unilab.envs.locomotion.common.base import LocomotionBaseEnv

@registry.env("MyQuadJoystick", sim_backend="mujoco")
@registry.env("MyQuadJoystick", sim_backend="motrix")    # 同名可注册多后端
class MyQuadWalkTask(LocomotionBaseEnv):
    @property
    def obs_groups_spec(self) -> dict:                    # actor / critic 维度（critic 多特权量）
        return {"obs": 45, "critic": 48}                 # 3+3+12+12+12+3=45;critic 多 3 = 特权 base linvel

    def _compute_obs(self, info, linvel, gyro, gravity, dof_pos, dof_vel):
        diff = dof_pos - self.default_angles
        last = info.get("current_actions", np.zeros_like(diff))
        obs = np.concatenate([gyro, -gravity, diff, dof_vel, last,
                              info["commands"]], axis=1)              # actor:真机可得
        critic = np.concatenate([obs, linvel], axis=1)               # critic:+特权 base linvel
        return {"obs": obs, "critic": critic}
    # 动作无需配类:基类 apply_action 算 ctrl = act*action_scale(0.25) + default_angles
```

**Step 5（Reward $+$ Termination）$\to$ UniLab 标量字典派发表。**这是与 mjlab/Isaac Lab **差异最大**的一处：reward *不是* `RewTerm(func=..., weight=...)` 列表，而是 `scales` 标量字典（Hydra 注入）$+$ env 内 `_reward_fns` 派发表；终止也*不配 DoneTerm 类*，直接在 `update_state` 里算（如 `gravity[:,2] <= 0.5` 即摔倒），超时 `truncated` 由基类按 `max_episode_steps` 自动算：

**代码：UniLab Step 5 —— reward 派发表 $+$ 终止（对照 mjlab RewardTermCfg/TerminationTermCfg）**

```python
from unilab.envs.locomotion.common import rewards
from unilab.envs.locomotion.common.rewards import RewardContext

def _init_reward_functions(self):                # scale 名 -> 函数（共享函数在 common/rewards.py）
    self._reward_fns = {
        "tracking_lin_vel": rewards.tracking_lin_vel,   # exp(-||cmd_xy - v_xy||^2 / sigma^2)
        "tracking_ang_vel": rewards.tracking_ang_vel,
        "lin_vel_z":        rewards.lin_vel_z,
        "action_rate":      rewards.action_rate,
        "similar_to_default": rewards.similar_to_default,
        "alive":            rewards.alive,
    }

def update_state(self, state: NpEnvState) -> NpEnvState:
    linvel = self.get_local_linvel(); gyro = self.get_gyro()     # 机体系速度可直接得
    gravity = self._backend.get_sensor_data("upvector")
    dof_pos = self.get_dof_pos(); dof_vel = self.get_dof_vel()
    terminated = gravity[:, 2] <= 0.5                            # 摔倒终止（无 DoneTerm 类）
    ctx = RewardContext(info=state.info, linvel=linvel, gyro=gyro, dof_pos=dof_pos,
                        num_envs=self._num_envs, default_angles=self.default_angles,
                        tracking_sigma=self._reward_cfg.tracking_sigma)
    reward = rewards.run_reward_dispatch(scales=self._reward_cfg.scales,   # Σ scales[n]*fns[n](ctx)
                fns=self._reward_fns, ctx=ctx, info=state.info,
                enable_log=True, ctrl_dt=self._cfg.ctrl_dt)       # 返回 reward*ctrl_dt（按控制周期缩放）
    obs = self._compute_obs(state.info, linvel, gyro, gravity, dof_pos, dof_vel)
    return state.replace(obs=obs, reward=reward, terminated=terminated)
```

**Step 6（组装 $+$ 注册）$\to$ UniLab 双装饰器 $+$ owner YAML。**注册即上面两个 `@registry` 装饰器（cfg 与 env 各一，env 可多后端各标一次）；超参与 reward 权重写进 owner YAML（Hydra `# @package _global_`），训练命令的 `--task` 用*小写 slug*：

**代码：UniLab Step 6 —— owner YAML 关键段 $+$ 训练命令**

```bash
# conf/ppo/task/my_quad_joystick/mujoco.yaml （# @package _global_）
#   training: {task_name: MyQuadJoystick, sim_backend: mujoco}
#   algo: {num_envs: 4096, max_iterations: 300, obs_groups: {actor: [actor], critic: [critic]}}
#   reward:
#     scales: {tracking_lin_vel: 1.0, tracking_ang_vel: 0.2, lin_vel_z: -2.0,
#              action_rate: -0.01, similar_to_default: -0.1, alive: 0.5}
#     tracking_sigma: 0.25
#     base_height_target: 0.3
uv run train --algo ppo --task my_quad_joystick --sim mujoco \
    algo.num-envs=4096 algo.max-iterations=300         # env/迭代数走 Hydra 覆盖，不是 flag
```

<a id="ins-rlmc-diy-three-forms"></a>

> [!TIP]
> **洞见 30.6：同一 MDP 的三种「落盘形态」**
>
> 把速度跟踪这*一个* MDP 落到三框架，会得到三种结构迥异的代码，但它们编码的是同一组 $(S,A,R,T)$。**mjlab**：一串 dataclass 配置 $+$ 普通 dict `{name: TermCfg}` 的 Manager，框架编排 step（配置即环境）。**Isaac Lab**：嵌套 `@configclass` 的 Manager $+$ `gym.register`，风格更「声明式」（同为 Manager-Based）。**UniLab**：继承 `NpEnv` 重写 `update_state` 一处算 obs/reward/done $+$ reward 标量字典派发表 $+$ 双 `@registry` 装饰器（子类即环境，非 Manager-Based）。这给 DIY 一个普适判断：**当你看一个陌生框架时，先问「MDP 的五个组件各落在哪个文件、用什么形态表达」**——找到 $S$（观测组）、$A$（动作/控制映射）、$R$（reward 项/字典）、$T$（终止判据）、$\rho_0$（reset/DR）这五个锚点，任何框架的「从零搭」都会迅速变得可读。三框架的差异是*组织形态*，不是*MDP 语义*——后者是你真正要保证正确的东西。

> [!NOTE]
> **注：UniLab 无 zero agent 入口；冒烟用极短训练代替**
>
> mjlab/Isaac Lab 都有显式的 zero/random agent 脚本，UniLab **当前没有现成 zero agent 入口**。最小验证用「极短训练」代替（`algo.max-iterations=3 training.no_play=true`，见 [第 30.2 节](#sec-rlmc-diy-quickstart)）：跑满几个 iter、reward 各项有数值、无 NaN 即说明 obs/reward/step 链路通。[第 30.6.3 节](#sec-rlmc-diy-threestep) 的 zero agent 诊断洞察（[洞见 30.4](#ins-rlmc-diy-zeroagent)）在 UniLab 下要么手写一个恒输出 `default_angles` 的临时策略回放、要么靠 `NanGuard`（`utils/nan_guard.py`）$+$ `unilab-viz-nan` 离线复现来兜底。

<a id="sec-rlmc-diy-isaac"></a>
## Isaac Lab Extension 开发模式
**本节解决什么问题**：在 Isaac Lab 中创建独立 extension 项目，遵循 HOVER 仓库的目录范式，理解 Manager-Based 与 Direct workflow 的选择依据，并掌握与 mjlab 配置的逐项对应。

<a id="sec-rlmc-diy-isaac-why"></a>
### 概念主线：为什么用 extension 而非改主仓库
Isaac Lab 的环境开发有两种模式：**内部模式**（代码直接写进 `isaac-sim/IsaacLab` 主仓库）与 **Extension 模式**（创建独立 Python 包，作为外部扩展加载）。Extension 是*推荐的生产模式*，原因有三：**版本隔离**（你的代码不与主仓库耦合，升级 Isaac Lab 不必处理合并冲突）、**协作友好**（团队各自开发不同 extension，互不影响）、**可发布**（extension 能打包成 pip 包，HOVER 即如此）。HOVER（[第 30.10.1 节](#sec-rlmc-diy-hover)）是 Isaac Lab extension 的标杆范例，其仓库结构清晰展示了“如何为一个研究项目组织 Isaac Lab 代码”。

<a id="sec-rlmc-diy-isaac-hover-layout"></a>
### 配置详解：HOVER 仓库结构精读
`NVlabs/HOVER` 的顶层结构（按功能分层，是值得照抄的范式）：

**代码：HOVER 仓库目录范式**

```text
NVlabs/HOVER/
  neural_wbc/                 # 核心 Python 包
    core/                     # 环境 + Oracle 策略逻辑
      envs/   tasks/  oracles/
    isaac_lab_wrapper/        # Isaac Lab 特定 wrapper
    mujoco_wrapper/           # MuJoCo sim2sim wrapper
    hw_wrappers/              # 真机部署 wrapper
    inference_env/            # 推理环境（ONNX 加载）
    data/   motions/  policy/ # 动作片段 + 预训练 checkpoint
  scripts/rsl_rl/             # train_teacher / train_student / play / eval
  third_party/                # pin 住的子模块（含定制 rsl_rl）
  setup.py   pyproject.toml   # pip install -e .
```

**核心设计决策**（这张表本身就是一份 extension 设计 checklist）：

| 决策 | HOVER 的选择 | 理由 |
|:---|:---|:---|
| 代码组织 | 按功能分（core/wrapper/inference） | 同一 task 的训练/评估/部署代码分离 |
| 环境基类 | Manager-Based | 多观测组（oracle/student）、多 action term |
| RL 后端 | RSL-RL（定制 fork） | PPO 足够且与部署链兼容 |
| 配置方式 | Hydra 风格 YAML | 灵活覆盖超参而不改源码 |
| 部署 | ONNX + MuJoCo sim2sim + hw_wrapper | 完整三阶段部署链 |

<a id="sec-rlmc-diy-isaac-create"></a>
### 代码走读：从零创建 Isaac Lab Extension
Isaac Lab 自带 template generator 可生成 extension 骨架；为理解每个文件的作用，这里手动创建。

**Step 1：目录结构。**

**代码：创建 extension 包结构**

```bash
mkdir -p my_robot_lab/my_robot_lab/{envs,tasks/locomotion} my_robot_lab/scripts/rsl_rl
cd my_robot_lab
touch my_robot_lab/__init__.py my_robot_lab/envs/__init__.py \
      my_robot_lab/tasks/__init__.py my_robot_lab/tasks/locomotion/__init__.py
```

**Step 2：定义 Scene（USD 资产 + PhysX 属性）。**

**代码：`tasks/locomotion/scene_cfg.py`**

```python
import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.scene import InteractiveSceneCfg

MY_ROBOT_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path="my_robot_lab/assets/my_quad.usd",
        activate_contact_sensors=True,                # Isaac Lab 必须显式开
        rigid_props=sim_utils.RigidBodyPropertiesCfg(
            disable_gravity=False, retain_accelerations=False),
        articulation_props=sim_utils.ArticulationRootPropertiesCfg(
            enabled_self_collisions=False,
            solver_position_iteration_count=4,        # PhysX 求解器迭代
            solver_velocity_iteration_count=4),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.45),
        joint_pos={".*_hip_joint": 0.0, ".*_thigh_joint": 0.7, ".*_calf_joint": -1.4}),
    actuators={"legs": ImplicitActuatorCfg(
        joint_names_expr=[".*_hip_joint", ".*_thigh_joint", ".*_calf_joint"],
        stiffness=25.0, damping=0.5)},
)

class MyQuadSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
    robot  = MY_ROBOT_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")  # 注意占位符！
```

**Step 3：定义 MDP 组件。**Isaac Lab 与 mjlab 的 MDP 配置*高度对称*（共享 Observation/Reward/Termination term 概念），但有两处易踩的命名/形态差异：（1）Isaac Lab 习惯把 `ObservationTermCfg/RewardTermCfg/TerminationTermCfg` 重命名成短别名 `ObsTerm/RewTerm/DoneTerm`，mjlab **无这些短别名、只用全名**；（2）**观测的组织形态与组名不同**——Isaac Lab 用「`class ObservationsCfg` 内嵌 `class PolicyCfg(ObservationGroupCfg)`」的类树、actor 侧组名是 `"policy"`（下面这段就是 Isaac 真实写法）；而 mjlab 用 `dict[str,ObservationGroupCfg]`、内置任务的 actor 组名是 `"actor"`（见 [第 30.6.2 节](#sec-rlmc-diy-mjlab-sixstep) Step 4）。迁移时这第二点最坑：把 Isaac 的 `obs["policy"]` 照搬到 mjlab 会当场 `KeyError`。

**代码：`tasks/locomotion/env_cfg.py`（要点）**

```python
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import (ObservationGroupCfg, ObservationTermCfg,
                               RewardTermCfg, TerminationTermCfg)
import isaaclab.envs.mdp as mdp

class ObservationsCfg:
    class PolicyCfg(ObservationGroupCfg):
        base_lin_vel      = ObservationTermCfg(func=mdp.base_lin_vel)
        base_ang_vel      = ObservationTermCfg(func=mdp.base_ang_vel)
        projected_gravity = ObservationTermCfg(func=mdp.projected_gravity)
        velocity_commands = ObservationTermCfg(func=mdp.generated_commands,
                                params={"command_name": "base_velocity"})
        joint_pos = ObservationTermCfg(func=mdp.joint_pos_rel)
        joint_vel = ObservationTermCfg(func=mdp.joint_vel_rel)
        actions   = ObservationTermCfg(func=mdp.last_action)
    class CriticCfg(ObservationGroupCfg):
        enable_corruption = False
        # ... 同 Policy + privileged ...

class RewardsCfg:
    track_lin_vel_xy = RewardTermCfg(func=mdp.track_lin_vel_xy_exp, weight=1.5,
                        params={"command_name": "base_velocity", "std": math.sqrt(0.25)})
    track_ang_vel_z  = RewardTermCfg(func=mdp.track_ang_vel_z_exp, weight=0.75,
                        params={"command_name": "base_velocity", "std": math.sqrt(0.25)})
    lin_vel_z_l2     = RewardTermCfg(func=mdp.lin_vel_z_l2,   weight=-2.0)
    action_rate_l2   = RewardTermCfg(func=mdp.action_rate_l2, weight=-0.01)

class TerminationsCfg:
    time_out = TerminationTermCfg(func=mdp.time_out, time_out=True)

class MyQuadEnvCfg(ManagerBasedRLEnvCfg):
    scene = MyQuadSceneCfg(num_envs=4096, env_spacing=3.0)
    observations = ObservationsCfg(); actions = ActionsCfg()
    rewards = RewardsCfg(); terminations = TerminationsCfg()
```

**Step 4：注册（gymnasium 标准）。**

**代码：`tasks/locomotion/__init__.py`**

```python
import gymnasium as gym
gym.register(
    id="MyQuad-Velocity-Flat-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": "my_robot_lab.tasks.locomotion.env_cfg:MyQuadEnvCfg",
            "rsl_rl_cfg_entry_point": "my_robot_lab.tasks.locomotion.agents:rsl_rl_ppo_cfg"},
    disable_env_checker=True,
)
```

**Step 5：安装与训练。**官方 RL 入口是 `scripts/reinforcement_learning/<rl_lib>/train.py`（不是 `isaaclab.app`）：

**代码：Isaac Lab:安装与训练**

```bash
pip install -e .                              # 开发模式安装 extension
./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py \
    --task MyQuad-Velocity-Flat-v0 --headless --num_envs 4096
# extension 自带 wrapper 时，也可用项目自己的 scripts/rsl_rl/train.py
```

<a id="sec-rlmc-diy-isaac-compare"></a>
### 多视角对比：三框架的机器人配置
同一台机器人，三个框架的配置项一一对照（这张表是三框架迁移的核心速查）：

| 配置项 | mjlab `EntityCfg` | Isaac Lab `ArticulationCfg` | UniLab `SceneCfg` |
|:---|:---|:---|:---|
| 模型格式 | MJCF（XML） | USD（亦支持运行时 URDF/MJCF） | MJCF 或 Motrix XML（不用 USD） |
| 路径字段 | `spec_fn`（返回 `MjSpec` 的可调用对象） | `usd_path` | `model_file` |
| 碰撞传感器 | 自动（MuJoCo 原生） | 显式 `activate_contact_sensors=True` | MJCF 内 sensor（足端接触/位置 sensor） |
| 刚体属性 | MJCF 内定义 | `RigidBodyPropertiesCfg` | MJCF/Motrix XML 内定义 |
| 求解器参数 | MJCF 全局 | `ArticulationRootPropertiesCfg` 每 articulation 独立 | MJCF 全局；motrix 有 `motrix_max_iterations` |
| Actuator | `BuiltinPositionActuatorCfg` 等（`target_names_expr`） | `ImplicitActuatorCfg`（`joint_names_expr`） | 无类；后端位置执行器 $+$ `PdControlConfig`（kp/kd） |
| 场景路径 | 不用 prim 路径（`SceneCfg.entities` 字典 $+$ `entity_name`） | `{ENV_REGEX_NS}/...` | 不用 prim 路径（每 env 独立物理状态） |
| 默认姿态 | `init_state.joint_pos` | `init_state.joint_pos` | MJCF keyframe `home` 的 qpos 尾段 |
| 注册 | `register_mjlab_task` | `gymnasium.register` | `@registry.envcfg`+`@registry.env` |

UniLab 列的关键差异：它**不用 USD、不用 prim 路径**——每个并行 env 在 CPU 上各持一份独立物理状态（`NpEnv` 批量步进），所以没有 Isaac Lab 那种 `{ENV_REGEX_NS}` 占位符语义；执行器也*不在 Python 配类树*，而是把 `kp/kd` 经 `create_backend(..., position_actuator_gains={"kp":..,"kd":..})` 传给后端的位置执行器（Ideal PD 层级），力矩/速度饱和由 MJCF/Motrix 模型本身的 actuator 定义（`ctrlrange`/`forcerange`/`gear`）承担。

<a id="sec-rlmc-diy-isaac-workflow"></a>
### Manager-Based vs Direct Workflow 选择
Isaac Lab 提供两种开发 workflow，选择取决于任务特征：

| 维度 | Manager-Based | Direct |
|:---|:---|:---|
| 代码组织 | 分散在多个 Cfg dataclass | 集中在一个类 |
| 模块复用 | 高（term 跨任务共享） | 低（逻辑内嵌 env 类） |
| 灵活性 | 中（受 Manager API 约束） | 高（完全控制 step） |
| 学习成本 | 高（须懂九大 Manager） | 低（一个类搞定） |
| 协作 | 好（各自开发不同 term） | 差（改同一文件） |
| JIT 优化 | 受限（Manager 调度有 Python 开销） | 可对整 step JIT trace |
| 适用任务 | 标准 RL（locomotion/manipulation） | 复杂 step 逻辑（multi-agent/分层） |
| 代表项目 | HOVER、几乎所有内置任务 | Legged Lab（Direct for legged） |

<a id="ins-rlmc-diy-react"></a>

> [!TIP]
> **洞见 30.7：Manager-Based vs Direct $\equiv$ React 组件化 vs 原生 JS**
>
> 这对取舍同构于前端：React 的组件系统让代码更模块化、更易维护，但有运行时开销（virtual DOM diff）；原生 JavaScript 更灵活但维护成本高。多数 Web 应用选 React，只有极端性能需求才回退原生 JS。同理，多数 RL 任务选 Manager-Based，只有需要*极端 step 性能*或*非标 MDP 结构*（multi-agent 轮替、分层策略切换、自定义物理回调）时才用 Direct。**决策一句话**：先问“是否需要非标 step 逻辑”——是则 Direct；否则问“团队是否 $>2$ 人协作”——是则 Manager-Based（强烈推荐），否则仍推荐 Manager-Based（除非要 JIT 全图优化）。本书绝大多数任务（速度跟踪、操作、移动操作）都该选 Manager-Based。

<a id="sec-rlmc-diy-isaac-convert"></a>
### 配置详解：URDF/MJCF $\to$ USD 转换验证
[第 30.1 节](#sec-rlmc-diy-setup) 给了离线转换命令（位置参数 `<input> <output>`）。转换是*有损*的，转完必须逐项验证：

| 检查项 | 验证方法 | 常见问题 |
|:---|:---|:---|
| 关节数量 | 比较 MJCF 与 USD 的 joint count | URDF 的 fixed joint 可能被省略或保留 |
| 质量/惯量 | 比较 total mass | 转换工具可能填默认惯量 |
| 碰撞体 | 在 viewer 可视化碰撞体 | mesh 碰撞体可能被简化为凸包 |
| Actuator | 打印 actuator 列表 | MJCF 的 velocity actuator 需手动映射 |
| Frame 约定 | 比较初始 base 位姿 | MuJoCo/PhysX 均 z-up，但某些 URDF 是 y-up |

**反事实推理：跳过转换验证会怎样。**最隐蔽的一例是 mesh 碰撞体被简化为凸包——原本机器人底盘内部的*凹腔*变成凸面，导致本不该碰撞的 body 产生接触。训练中的表现是：某些关节角度被“看不见的墙”挡住（凸包碰撞），策略学到的运动范围比预期小。这类 bug 几乎*无法*从 reward 曲线发现——你只看到“步幅不够大”，真因却是碰撞体形状错了。所以 viewer 里开碰撞体可视化、与原模型逐一对照，是转换后不可省的一步。

<a id="sec-rlmc-diy-isaac-pitfalls"></a>
### 常见陷阱

> [!CAUTION]
> **陷阱：`\ENV_REGEX_NS\` 占位符遗漏**
>
> **错误描述**：SceneCfg 里 robot 的 `prim_path` 写成固定路径（如 `/World/Robot`）而非含 `{ENV_REGEX_NS}`。**现象后果**：所有 env 共享同一个机器人，物理彻底混乱。**根本原因**：`{ENV_REGEX_NS}` 在运行时被替换为每个 env 的唯一路径，漏了它就没有“每 env 一份”。**正确做法**：robot 的 `prim_path` 必须含 `{ENV_REGEX_NS}`；地面等共享资产才用固定路径。

> [!CAUTION]
> **陷阱：Isaac Lab 版本不兼容导致 rsl_rl 报错**
>
> **错误描述**：用比 extension 要求更新/更旧的 Isaac Lab 跑 HOVER 这类项目。**现象后果**：遇到 `rsl_rl` 与 `rsl_rl_lib` 的重命名问题、API 不兼容报错。**根本原因**：extension 锁定了特定 Isaac Lab / RSL-RL 版本。**正确做法**：按 extension README 锁版本，用 conda 环境隔离；HOVER 这类项目用其 `third_party/` 里 pin 的定制 rsl_rl，别用 `pip install rsl-rl` 的 upstream。

> [!CAUTION]
> **陷阱：以为 Manager-Based 与 Direct 可以混用**
>
> **错误描述**：想在 Manager-Based 环境里插一段 Direct 风格的自定义 step。**现象后果**：结构冲突、难以维护。**根本原因**：一个环境只能选一种 workflow。**正确做法**：若只需自定义 step 的一小部分，优先用自定义 Manager term（如自定义 reward/observation term）实现，而非切 workflow。

> [!WARNING]
> **练习：Isaac Lab extension**
>
> 1.  **\[实践\]** Fork `NVlabs/HOVER`，阅读 `neural_wbc/core/envs/` 下的环境定义，画出 Oracle teacher 与 Student 的观测维度差异表。*验收*：一张“维度来源—actor/critic”对照表。
>
> 2.  **\[对比\]** 分别用 Manager-Based 和 Direct 实现一个 CartPole 平衡任务，对比两者的代码行数、可读性与 steps/s。*验收*：三列对比数据。
>
> 3.  **\[设计\]** 你要实现“双机器人协作搬运”（两台四足各抬箱子一端）。该用 Manager-Based 还是 Direct？为什么？*验收*：结论 + 依 [洞见 30.7](#ins-rlmc-diy-react) 的两问回答。

<a id="sec-rlmc-diy-pipeline"></a>
## 端到端九步流水线：从 CAD 到策略
**本节解决什么问题**：把散落在 [第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md)（建模）、[第 14 章](14_Actuator建模与系统辨识.md)（执行器）、[第 30.6 节](#sec-rlmc-diy-mjlab)/[第 30.7 节](#sec-rlmc-diy-isaac)（环境创建）的步骤串成一条流水线，给出每步的输入/输出与验证标准。实际项目中这些步骤前一步的输出是后一步的输入，任何一步出错都会在下游放大。

**代码：九步流水线总览**

```text
1 选构型 -> 2 SolidWorks 建模 -> 3 sw2urdf 导出 -> 4 MJCF/USD 调优
        -> 5 双框架接入 -> 6 环境设计 -> 7 训练启动 -> 8 sim2sim 验证 -> 9 ONNX 导出
```

<a id="sec-rlmc-diy-pipe-morph"></a>
### Step 1：选构型
构型（morphology）决定后续全部复杂度。决策表（难度用文字描述，不入正文符号）：

| 构型        | DOF   | 接触模式     | 训练/建模难度 | 本书参考         |
|:------------|:------|:-------------|:--------------|:-----------------|
| 倒立摆      | 1–2   | 简单         | 低/低         | 入门练习         |
| 固定基座臂  | 6–7   | 中等         | 低/中         | [第 27 章](27_机械臂与灵巧手操作.md) |
| 四足        | 12    | 复杂（步态） | 中/中         | [第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md) |
| 轮式+臂     | 8–10  | 混合         | 中/较高       | [第 27 章](27_机械臂与灵巧手操作.md) |
| 人形        | 19–29 | 很复杂       | 高/较高       | [第 25 章](25_人形Locomotion：从四足到双足.md) |
| 人形+灵巧手 | 50+   | 极复杂       | 很高/高       | [第 27 章](27_机械臂与灵巧手操作.md) |

**经验法则**：第一个自定义环境应选 DOF $\le 12$ 的构型。DOF 越高，debug 搜索空间越大——12 DoF 四足已有 $2^{12}=4096$ 种“某关节配置错误”的组合。

<a id="sec-rlmc-diy-pipe-urdf"></a>
### Step 2–3：SolidWorks $\to$ sw2urdf $\to$ URDF
这两步在 [第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md) 已详讲，这里只给从建模到本章的*衔接 checklist*：

| 检查项 | 标准 | 来源 |
|:---|:---|:---|
| 所有 revolute joint 旋转轴方向正确 | 在 RViz 拖动 slider 看旋转方向 | [第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md) |
| 质量与惯量合理 | 总质量与真机称重误差 $<10\%$ | [第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md) |
| 碰撞体覆盖所有接触表面 | viewer 开碰撞体可视化 | [第 13 章](13_机器人资产全链路：URDF到MJCF与USD.md) |
| 初始姿态无自碰撞 | `mj_forward` 后 `ncon`=0（不含地面） | [第 14 章](14_Actuator建模与系统辨识.md) |
| Actuator 力矩/速度上限匹配 datasheet | 比 MJCF `ctrlrange` 与电机 spec | [第 14 章](14_Actuator建模与系统辨识.md) |

<a id="sec-rlmc-diy-pipe-tune"></a>
### Step 4：MJCF/USD 调优
从 URDF 转来的模型通常要手调三类参数。**（1）接触参数**（MuJoCo 软接触细节见 [第 11 章](11_仿真与物理引擎导论.md#ch-rlmc-physics)）：

**代码：MJCF 接触参数（default 块）**

```text
<default>
  <geom condim="4"
        friction="0.8 0.005 0.0001"
        solref="0.005 1.0"
        solimp="0.9 0.95 0.001"/>
</default>
```

| 参数 | 含义 | 调优方向 |
|:---|:---|:---|
| `condim` | 接触约束维度（1 法向 / 3 +2D 切向 / 4 +扭转） | 足式用 4（防旋转滑动） |
| `friction` | 切向、扭转、滚动摩擦 | 第一项 $0.5\sim 1.2$（室内地面） |
| `solref` | 正数格式为 (时间常数, 阻尼比)——第一项是*时间常数*非频率 | 时间常数 $\approx 2\,dt$，阻尼比 $\approx 1.0$ |
| `solimp` | 5 参阻抗函数，控约束力随 violation 的软硬 | $d_{\min}{=}0.9,d_{\max}{=}0.95$，宽 1 mm（偏硬） |

**（2）仿真步长**：让机器人从 0.5 m 自由落体，看落地弹跳次数与稳定时间——弹跳 $>3$ 次或不稳定 $>1$ 秒则减小 `dt`。经验起点 `dt=0.002`（500 Hz 物理）配 `decimation=10`（50 Hz 策略）。**（3）Actuator 模型选择**（详见 [第 14 章](14_Actuator建模与系统辨识.md)）：

| 类型 | 控制模式 | mjlab API | Isaac Lab API |
|:---|:---|:---|:---|
| Position PD | 位置目标 | `BuiltinPositionActuatorCfg` | `ImplicitActuatorCfg` |
| Ideal/DC PD | 力矩输出 | `IdealPdActuatorCfg` / `DcMotorActuatorCfg` | `IdealPDActuatorCfg`（`DCMotorCfg` 继承自它，多 `saturation_effort`） |
| Velocity | 速度目标 | `BuiltinVelocityActuatorCfg` | `ImplicitActuatorCfg(stiffness=0)` |
| Actuator Net | 学习模型 | `LearnedMlpActuatorCfg` | `ActuatorNetLSTMCfg` |

<a id="sec-rlmc-diy-pipe-dual"></a>
### Step 5：双框架接入与一致性验证
接入即 [第 30.6 节](#sec-rlmc-diy-mjlab)（mjlab）与 [第 30.7 节](#sec-rlmc-diy-isaac)（Isaac Lab）的流程，两框架可并行。关键是一段**一致性验证脚本**，确保两边配置等价：

**代码：双框架配置一致性验证**

```python
def verify_dual_framework(mjlab_env, isaaclab_env):
    assert mjlab_env.robot.data.joint_pos.shape[-1] == \
           isaaclab_env.robot.data.joint_pos.shape[-1], "joint count mismatch"
    assert mjlab_env.action_space.shape[-1] == \
           isaaclab_env.action_space.shape[-1], "action dim mismatch"
    # 注意两框架 actor 组名不同:mjlab 内置任务叫 "actor"，Isaac Lab 叫 "policy"
    assert mjlab_env.observation_space["actor"].shape[-1] == \
           isaaclab_env.observation_space["policy"].shape[-1], "obs dim mismatch"
    mjlab_env.reset(); isaaclab_env.reset()
    a = mjlab_env.action_space.shape[-1]
    for _ in range(100):
        mjlab_env.step(torch.zeros(1, a)); isaaclab_env.step(torch.zeros(1, a))
    h_mj = mjlab_env.robot.data.root_link_pos_w[0, 2].item()
    h_il = isaaclab_env.robot.data.root_link_pos_w[0, 2].item()
    print(f"base height after 100 zero-steps: mjlab={h_mj:.3f} IsaacLab={h_il:.3f}")
    assert abs(h_mj - h_il) < 0.05, "height mismatch > 5cm!"
```

若两框架 base height 差 $>5$ cm，最常见的原因是：接触摩擦参数不同（MuJoCo 与 PhysX 摩擦模型不完全等价）、初始关节角 offset 计算方式不同、求解器精度不同（MuJoCo 凸优化求解 vs PhysX TGS）。这正是 [第 11 章](11_仿真与物理引擎导论.md#ch-rlmc-physics) 反复强调的跨引擎差异在 DIY 中的体现。

<a id="sec-rlmc-diy-pipe-design"></a>
### Step 6：环境设计的两棵决策树
环境设计的核心是 MDP 四元组 $(S,A,R,T)$ 的工程化。代码模板已在 [第 30.6 节](#sec-rlmc-diy-mjlab) 给出，这里补两棵*设计决策树*（落到文字流程）：

**观测设计**：先问“这个信息真机可获取吗”——可获取则放 actor 组（mjlab 键名 `actor`、Isaac 类名 `PolicyCfg`），并按噪声水平决定是否滤波/走 teacher-student（低噪声如编码器/IMU 直接用，高噪声如视觉/触觉考虑滤波）；不可获取则只放 critic 组（privileged），如真实摩擦系数、真实物体质量、完美 base 速度。这与 [第 19 章](19_特权学习与Teacher-Student蒸馏.md) 的特权学习一脉相承。

**奖励设计**：先问“任务目标能否用距离度量”——能则用 $\exp(-d^2/\sigma^2)$ 形式，$\sigma$ 按目标距离量级取（精细操作 $<0.1$ m 取 $\sigma\approx 0.05\sim 0.1$；接近 $0.1\sim 1$ m 取 $\sigma\approx 0.1\sim 0.5$；导航 $>1$ m 取 $\sigma\approx 0.5\sim 2.0$）；不能则用 boolean/stage 奖励（抓取成功、站立、连续步数计数）。

<a id="sec-rlmc-diy-pipe-train"></a>
### Step 7–9：训练启动、sim2sim、ONNX 导出
**Step 7：训练启动后的前 5 分钟检查表**（PPO 配置与数据流见 [第 17 章](17_训练管线与超参调优.md)）。这张表是“训练刚起步就能发现方向性错误”的快速体检：

| 时间点 | 检查 | 正常 | 异常处理 |
|:---|:---|:---|:---|
| 第 1 iter | reward 数值 | 有限、非 NaN，量级与各项权重$\times dt$ 一致（通常接近 0，符号取决于配了哪些项） | NaN $\to$ 查 obs/reward 除零 |
| 前 10 iter | entropy | 约 $1.42\times$ 动作维数（std$=1$ 时；12 维约 17），随训练缓降 | 骤降到远低于此 $\to$ 查 init_noise_std / entropy_coef |
| 前 50 iter | reward 趋势 | 缓慢上升 | 完全平坦 $\to$ reward 没和动作关联 |
| 前 100 iter | episode length | 渐增 | 始终很短 $\to$ termination 太严 |
| 前 500 iter | KL 散度 | 在 target 附近 | 持续偏高 $\to$ LR 太大 |

**Step 8：Sim2Sim 交叉验证。**一框架训完，在另一框架加载策略评估——这是 sim2real 的前置。**成功标准**：两框架的 tracking error 差异 $<15\%$。差异更大则优先查接触摩擦与 actuator 参数的跨框架差异。

**代码：sim2sim 评估（要点）**

```python
def sim2sim_eval(policy_path, eval_env="MyQuad-Velocity-Flat", num_episodes=100):
    env = make(eval_env, num_envs=64)
    policy = torch.jit.load(policy_path)           # 跨框架加载 TorchScript 策略
    success = 0
    obs, _ = env.reset()
    ACTOR = next(iter(obs.keys()))                 # actor 组名:mjlab="actor"，Isaac="policy"，别写死
    for _ in range(num_episodes):
        obs, _ = env.reset(); ep_r = 0.0
        for _ in range(1000):
            obs, reward, done, trunc, info = env.step(policy(obs[ACTOR]))
            ep_r += reward.mean().item()
            if done.all(): break
        success += int(ep_r > THRESHOLD)
    print(f"sim2sim success rate: {success/num_episodes:.1
```

<a id="ins-rlmc-diy-sim2sim-contract"></a>

> [!TIP]
> **洞见 30.8：UniLab 把 sim2sim 从「事后人工对比」升级成「编译期契约关卡」**
>
> 上面的 mjlab/Isaac Lab sim2sim 是*事后*手写脚本对比两框架行为。UniLab 因为天生支持 **两个物理后端**（MuJoCoUni $\leftrightarrow$ MotrixSim），把跨后端一致性做成了**一等公民的契约关卡**（`training/sim2sim.py` 的 `resolve_sim2sim_config`）：一份后端训出的策略要拿到另一后端回放/评估前，框架先读源 run 的 `run_config.json` 里 `contract_snapshot`，与目标配置*逐字段比对*——落在 `DENYLIST`/`ENV_STRUCTURAL_DENYLIST` 里的字段不一致（或一侧有一侧无）就是「denial」，`training.sim2sim_strict=true`（默认）直接抛 `CrossBackendIncompatibleError`，把「DR 能力/接触模型不同导致策略漂移」**前置成编译期错误**而非训练几小时后才发现的行为退化。这对 DIY 的启示超出 UniLab 本身：**凡是「同一策略要在两个仿真器/仿真器与真机之间迁移」的场景，都值得把「决定策略行为的字段」显式快照下来、迁移前自动比对**——这正是 [第 30.8.4 节](#sec-rlmc-diy-pipe-dual) 那段一致性脚本的「制度化」版本。motrix 在 tracking 任务上也正是「仅用于 sim2sim 评估/回放」而注册。

**Step 9：ONNX 导出。**部署到真机的必要步骤（ONNX 边界细节见 [第 17.10 节](17_训练管线与超参调优.md#sec-rlmc-train-onnx)）。两条*致命*注意：

- **观测归一化必须 baked-in**：若训练用了 `EmpiricalNormalization`（running mean/std），导出时须把 mean/std 固化进 ONNX 图，否则部署时观测不归一化，策略行为完全错误——这是部署阶段最高发的“静默错误”。

- **RNN 隐状态**：若用 LSTM 策略，hidden state 的初始化与传递必须在 ONNX 图中显式处理。

**代码：ONNX 导出 + 数值核对**

```python
def export_onnx(policy, obs_dim, path="policy.onnx"):
    dummy = torch.randn(1, obs_dim)
    torch.onnx.export(policy.actor, dummy, path,
        input_names=["obs"], output_names=["action"], opset_version=11,
        dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}})
    import onnxruntime as ort, numpy as np
    out_onnx = ort.InferenceSession(path).run(None, {"obs": dummy.numpy()})[0]
    out_torch = policy.actor(dummy).detach().numpy()
    assert np.abs(out_onnx - out_torch).max() < 1e-5, "ONNX export mismatch!"
```

<a id="sec-rlmc-diy-pipe-pitfalls"></a>
### 常见陷阱

> [!CAUTION]
> **陷阱：跳过 Step 4 直接训练**
>
> **错误描述**：URDF 一转完就接入框架开训。**现象后果**：接触参数不对导致脚底打滑、actuator 力矩限制不对导致关节锁死，全表现为“训练不收敛”。**根本原因**：转换默认参数不适配你的机器人。**正确做法**：在 viewer 里花 30 分钟手动验证模型——拖关节、看碰撞、确认 actuator 范围——再接框架。

> [!CAUTION]
> **陷阱：Step 7 之前花大量时间纸上调 reward 权重**
>
> **错误描述**：先在纸上设计“完美”权重再开训。**现象后果**：权重假设基于对行为的*猜测*，真实行为常与猜测大相径庭，白调。**根本原因**：reward 与行为的关系高度非线性、依赖具体动力学。**正确做法**：用粗略权重先跑 500 iter 看行为再调——“先跑后调”远比“先想后跑”高效。

> [!CAUTION]
> **陷阱：ONNX 导出忘记 bake 观测归一化**
>
> **错误描述**：导出时只导 actor，未把 normalizer 固化进图。**现象后果**：部署时观测未归一化，策略输出近乎随机动作。**根本原因**：归一化在训练 wrapper 里，不在 actor 里。**正确做法**：导出时显式检查 `policy.normalizer` 是否进了 ONNX 图，并用上面的数值核对断言把关。

> [!WARNING]
> **练习：端到端流水线**
>
> 1.  **\[流程\]** 画出从 SolidWorks CAD 到真机部署的完整流水线图，标注每步输入/输出格式与所用工具。*验收*：含九步 + sim2real 的有向图。
>
> 2.  **\[验证\]** 设计一个“双框架一致性测试套件”，$\ge 5$ 个用例（zero action base height、random action reward 分布、episode length 分布等），写成 pytest。*验收*：5 个 test 函数骨架 + 各自断言。
>
> 3.  **\[跨章综合\]** 结合 [第 18 章](18_域随机化.md) 的 DR 与 [第 28 章](28_视觉感知运动控制.md) 的 sim2real 视角，为 Step 8 设计更严格的 sim2sim 协议：除 tracking error，还应检查哪些指标？*验收*：$\ge 3$ 个补充指标 + 为什么。

<a id="sec-rlmc-diy-events"></a>
## EventsCfg 与 CommandsCfg 设计
**本节解决什么问题**：补齐两个在 DIY 里最易被忽视、却对 sim2real 影响最大的 Manager——EventManager（DR）与 CommandManager（指令采样）的设计要点。基础在 [第 18 章](18_域随机化.md) 已讲，这里只给“自定义任务里怎么配”。

<a id="sec-rlmc-diy-events-mode"></a>
### 概念主线：EventManager 的触发模式
回顾 [第 18 章](18_域随机化.md)：EventManager 开箱即用的常见触发模式是 `startup`、`reset`、`interval`（源码里还有 `prestartup`）：

| 模式 | 触发时机 | 典型用途 | 性能影响 |
|:---|:---|:---|:---|
| `startup` | 环境创建时，只一次 | 物理参数随机化（质量/摩擦/惯量） | 无 |
| `reset` | 每次 episode reset | 初始状态随机化（位姿/关节角/速度） | 低 |
| `interval` | 每隔 N 步 | 外部扰动（push force/风力） | 中 |

> [!CAUTION]
> **陷阱：误以为有自动的 step 模式去做逐步扰动**
>
> **错误描述**：想配一个 `mode="step"` 的 event 让它“每个仿真步”自动做 action delay / 逐步 obs noise。**现象后果**：配了却不生效，或自造一个不存在的 API。**根本原因**：EventManager *不会*每步自动触发某 mode；自定义 mode 必须由环境显式调用 `event_manager.apply(mode=...)` 才执行，配 `mode="step"` 本身不会让它每步跑。**正确做法**：逐步扰动应放在 action/observation term、或 actuator 层延迟建模里——Isaac Lab 用 `DelayedPDActuatorCfg(min_delay=..., max_delay=...)`，**mjlab 则*原生*在执行器配类上支持 action delay**（实测 `BuiltinPositionActuatorCfg` 自带 `delay_min_lag`/`delay_max_lag`/`delay_hold_prob`/`delay_per_env_phase` 四个字段——每 env 独立采样滞后步数、按概率保持，比自写缓冲区更稳更省，详见 [第 14 章](14_Actuator建模与系统辨识.md)），或退而求其次在自定义 ActionTerm 内维护延迟缓冲区。（经核 Isaac Lab `event_manager.py`：`EventTermCfg.mode` 只接受 `startup`/`reset`/`interval`，并无 `step` 模式；`randomize_action_delay + mode="step"` 不是框架内置 API。）

<a id="sec-rlmc-diy-events-template"></a>
### 配置详解：DIY 任务的 EventsCfg 模板

**代码：DIY 标准 DR 配置（节选，Isaac Lab 函数名;mjlab 见下注）**

```python
# 下面 func= 用 Isaac Lab 的 DR 函数名;mjlab DR 在 mdp.dr 子包、名更短:
#   摩擦 mdp.dr.geom_friction、质量 mdp.dr.body_mass（参数用 operation in {abs,add,scale}+ranges），
#   reset_root_state_uniform/reset_joints_by_offset/push_by_setting_velocity 两框架同名
class EventsCfg:
    # --- startup:物理参数（episode 间不变） ---
    randomize_friction = EventTermCfg(func=mdp.randomize_rigid_body_material,
        mode="startup", params={"asset_cfg": SceneEntityCfg("robot", body_names=".*"),
        "static_friction_range": (0.7, 1.3), "dynamic_friction_range": (0.7, 1.3)})
    randomize_mass = EventTermCfg(func=mdp.randomize_rigid_body_mass,
        mode="startup", params={"asset_cfg": SceneEntityCfg("robot", body_names="base"),
        "mass_distribution_params": (-1.0, 3.0), "operation": "add"})  # 加 -1~3 kg 载荷
    # --- reset:初始状态（每 episode 不同） ---
    reset_base_pose = EventTermCfg(func=mdp.reset_root_state_uniform, mode="reset",
        params={"pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
                "velocity_range": {"x": (-0.5, 0.5), "y": (-0.25, 0.25), "z": (-0.3, 0.3),
                    "roll": (-0.25, 0.25), "pitch": (-0.25, 0.25), "yaw": (-0.25, 0.25)}})
    reset_joints = EventTermCfg(func=mdp.reset_joints_by_offset, mode="reset",
        params={"position_range": (-0.25, 0.25), "velocity_range": (-0.5, 0.5)})
    # --- interval:外部扰动 ---
    push_robot = EventTermCfg(func=mdp.push_by_setting_velocity, mode="interval",
        interval_range_s=(10.0, 15.0),
        params={"velocity_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5)}})
```

UniLab 把这同一组 DR 表达成**任务 `domain_rand` 的 Hydra 字典**（不是 `EventTermCfg` 类列表），由 `DomainRandomizationManager` 在 reset/interval 时分发给后端；触发模式对应 init（$\approx$startup）/reset/interval 三档，思想与 mjlab/Isaac Lab 的 `mode` 一致：

**代码：UniLab 等价 DR（owner YAML 的 domain_rand 字典）**

```python
# conf/ppo/task/my_quad_joystick/mujoco.yaml 片段
env:
  domain_rand:
    randomize_base_mass: true          # reset:基座质量 +U(added_mass_range)
    added_mass_range: [-1.0, 3.0]
    random_com: true                   # reset:质心 x 偏移
    randomize_kp: true                 # reset:PD kp 乘 U(kp_multiplier_range)（scale 模式保物理一致）
    kp_multiplier_range: [0.5, 2.0]
    randomize_kd: true
    kd_multiplier_range: [0.5, 2.0]
    push_robots: true                  # interval:每 push_interval 步施加速度扰动
    push_interval: 625
    max_force: [1.0, 1.0, 0.5]
# 机制:reset -> provider.build_reset_plan -> 后端 set_state(randomization=payload);
#       interval -> apply_interval_randomization_if_due(step) -> 后端 apply_interval_randomization.
# 后端能力门控:每后端 get_dr_capabilities() 声明支持项;不支持的 reset 项被 filter_reset_payload
#   自动跳过（打 warning，不报错）——这就是为什么 go2 flat 的 motrix.yaml 显式 randomize_kp/kd: false.
```

> [!CAUTION]
> **陷阱：把 UniLab DR 项配上后端不支持的字段，静默降级却以为生效**
>
> **错误描述**：在 motrix 后端开 `randomize_kp/kd` 或 `body_inertia` 类 DR，以为和 mujoco 后端一样生效。**现象后果**：sim2real 鲁棒性达不到预期，却查不出原因——*没有报错*。**根本原因**：两后端 DR 能力*不同*（MuJoCo 后端 11 项 reset 全集；Motrix 基线仅 4 项，按能力门控追加 kp/kd/friction/gravity，且**不支持** `body_iquat`/`body_inertia`/`dof_armature`），UniLab 的 `filter_reset_payload` 会把不支持项*打 warning 后跳过*，优雅降级但易被忽视。**正确做法**：跑训练时*看 warning 日志*确认哪些 DR 项真生效；或 reset 后读后端 per-world 字段（如 geom_friction）核对跨 env 是否真有方差（std$>$1e-6）。这是 UniLab「多后端」带来的、mjlab/Isaac Lab 单后端没有的新陷阱。

**分阶段引入策略**（别一上来全开 DR，与 [第 18 章](18_域随机化.md) 的分阶段一致）：

| 训练阶段 | 引入的 DR | 原因 |
|:---|:---|:---|
| $0\sim 2$k iter | 无 DR（仅 reset 随机化） | 让策略先学会基本行为 |
| $2$k$\sim 5$k iter | \+ friction + mass | 增鲁棒，不动基本行为 |
| $5$k$\sim 8$k iter | \+ push disturbance | 测抗扰 |
| $8$k+ iter | \+ action delay + obs noise | sim2real 准备 |

<a id="sec-rlmc-diy-events-cmd"></a>
### 配置详解：CommandsCfg 设计
CommandsCfg 定义策略要完成的“任务指令”：速度跟踪是目标速度，导航是目标位置，操作是目标物体位姿。

**代码：速度指令配置**

```python
class CommandsCfg:
    base_velocity = UniformVelocityCommandCfg(
        asset_name="robot",                   # mjlab 此字段名为 entity_name（Isaac 用 asset_name）
        resampling_time_range=(10.0, 10.0),   # 每 10 秒重采样
        heading_command=True, debug_vis=True,
        ranges=UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(-1.0, 1.0), lin_vel_y=(-0.5, 0.5),
            ang_vel_z=(-1.0, 1.0), heading=(-math.pi, math.pi)))
```

| 参数 | 含义 | 调优方向 |
|:---|:---|:---|
| `resampling_time_range` | 指令重采样间隔 | 太短（$<3$s）策略来不及执行；太长（$>30$s）训练效率低 |
| `heading_command` | 用 heading 还是 ang_vel_z | heading 适合导航，ang_vel_z 适合速度跟踪 |
| `lin_vel_x` 范围 | 前后速度采样范围 | 从小范围（$\pm 0.5$）起，curriculum 逐步扩 |
| `lin_vel_y` 范围 | 侧向速度范围 | 差速底盘设 0（不能横移），全向底盘可非零 |

<a id="ins-rlmc-diy-command"></a>

> [!TIP]
> **洞见 30.9：CommandTerm 也可以是“episode 级实验条件生成器”**
>
> 我们习惯把 command 理解成“给策略的目标指令”（要追踪的目标速度）。但 CommandTerm 还有一个常被忽视的身份：**episode 级实验条件生成器**。设想一个物理验证环境（如网球发射器），command 可以是“发球参数”——速度、仰角、落点范围——策略*并不追踪*这些参数，它们只是定义了每个 episode 的物理条件。把随机化条件封装成 CommandTerm 而非硬编码进 reset 函数，有两个工程红利：（1）采样范围可经 CLI 覆盖（如 `--env.commands.launch.speed-range "[20,45]"`）而不改代码；（2）每个 episode 的条件被显式记进 command buffer，*可复现、可分析*。这个视角扩展了 CommandManager 的用途边界——它不只是“任务”，也是“实验设计”的载体。

> [!CAUTION]
> **陷阱：resampling 太短导致指令抖动、策略学会“忽略指令”**
>
> **错误描述**：`resampling_time_range=(1.0, 1.0)`，策略每秒收新指令。**现象后果**：上一个还没执行完就被要求做新的，tracking error 在切换瞬间猛增——策略干脆学会“忽略指令”以躲避这种惩罚。**根本原因**：指令变化快于机器人物理响应。**正确做法**：resampling time $\ge$ 机器人到达目标速度所需时间的 2 倍。

> [!CAUTION]
> **陷阱：Command 返回 world frame 而非 base frame**
>
> **错误描述**：自定义 Command 的 `_compute_command()` 返回 world frame 值。**现象后果**：观测里的指令随底盘旋转而变，相同的“向前走”在不同朝向下有不同表示，策略学不会。**根本原因**：与 [第 30.6.6 节](#sec-rlmc-diy-mjlab-pitfalls) 的速度 frame 同一类错误。**正确做法**：`_compute_command()` 必须返回 base frame 值（用 `quat_rotate_inverse` 把 world 相对量转到 base）。

> [!WARNING]
> **练习：Events 与 Commands**
>
> 1.  **\[设计\]** 为“物体导航”任务（机器人走到物体旁）设计 CommandsCfg：指令含什么信息？重采样时机？*验收*：指令字段表 + 重采样策略。
>
> 2.  **\[实验\]** 速度跟踪任务里分别用 `(3.0,3.0)` 与 `(15.0,15.0)` 的 resampling 训练，对比 tracking reward 与行为平滑度。*验收*：两组曲线对比 + 一句结论。
>
> 3.  **\[跨章综合\]** 结合 [第 18 章](18_域随机化.md) 的分阶段 DR，写一个脚本：按当前 iter 自动决定激活哪些 EventTerm（提示：用 CurriculumManager 驱动）。*验收*：阶段$\to$EventTerm 的映射逻辑。

<a id="sec-rlmc-diy-cases"></a>
## 研究级案例精读：HOVER 与 HUSKY
**本节解决什么问题**：通过两个来自顶会的真实项目（HOVER 用 Isaac Lab，HUSKY 用 mjlab），展示 DIY 在研究级项目里的实际样貌——你将看到“真正的研究项目怎么做 DIY”。

<a id="sec-rlmc-diy-hover"></a>
### 案例一：HOVER —— Isaac Lab extension 范式

<a id="paper-rlmc-diy-hover"></a>

> [!WARNING]
> **论文精读 30.1：HOVER：mask-conditioned 多模态统一全身控制器**
>
> **问题**：人形全身控制要适配导航、loco-manipulation、桌面操作等*不同模式*的控制（导航靠 root velocity tracking、桌面操作靠上半身关节角 tracking），如何用*一个*策略统一？**核心思想**：以“全身运动学模仿”作为所有模式的共同抽象，先训一个看完整 SMPL 参考姿态 + 全 state（privileged）的 Oracle teacher，再通过 mask-conditioned 蒸馏把多模态整合进单一 student；mask 随机选择激活哪些控制子空间（mode mask）与屏蔽哪些命令维度（sparsity mask）。**关键结果**：单策略 $+$ $N$ 个 mask 即覆盖多模态、推理时切 mask 不重训，在多种真实控制模态上优于专用控制器。**与本书关系**：HOVER 是本章 Isaac Lab extension 模式的标杆，其 teacher-student（[第 19 章](19_特权学习与Teacher-Student蒸馏.md)）与目录范式（[第 30.7.2 节](#sec-rlmc-diy-isaac-hover-layout)）都直接可借。**局限**：依赖特定 Isaac Lab / 定制 rsl_rl 版本；mask 蒸馏对 teacher 质量敏感。He 等，**ICRA 2025**，arXiv:2410.21229，机器人 Unitree H1，仓库 `NVlabs/HOVER`  [He et al., 2025]。

HOVER 的训练 pipeline 是两阶段（与 [第 19 章](19_特权学习与Teacher-Student蒸馏.md) 的特权蒸馏同构，但叠了“命令 mask”）：

**代码：HOVER 两阶段（概念）**

```text
Stage 1  Oracle Teacher (PPO, RSL-RL)
  输入: 完整 SMPL 参考姿态 + 全 state(privileged)   输出: 全关节 action
  网络: MLP [512,256,128] ELU   环境: 4096   训练: 约 50k-80k iter(官方经验值)
        | 保存 Oracle checkpoint
Stage 2  Student Distillation (DAgger 式监督, 非策略梯度)
  输入: 多帧历史本体感受 + (M_mode * M_sparsity * command)   (* = 逐元素乘)
  标签: Oracle 的 action       损失: || a_oracle - a_student ||^2  (action MSE)
```

<a id="ins-rlmc-diy-hovermask"></a>

> [!TIP]
> **洞见 30.10：HOVER 的 mask 同构于 BERT 的 masked language modeling**
>
> HOVER 的双重 mask 为什么能让单策略覆盖多模态？类比 NLP：BERT 随机 mask 部分 token，逼网络学“即使部分上下文缺失也能理解整句”；HOVER 随机 mask 部分身体部位的跟踪目标，逼 student 学“即使部分命令缺失也能保持全身协调”。工程含义有二：（1）蒸馏完成后推理时*只需指定 mask*即可切换控制模态，不重训——per-task 要 $N$ 个策略，HOVER 只要 $1$ 个策略 $+$ $N$ 个 mask；（2）student 的训练信号不是 tracking reward，而是在 mask 后的命令下经 DAgger 回归 teacher 动作；teacher 看得到完整命令，被 mask 部位怎样协调，是 student 从 teacher 的示范中学会补全的。这解释了为什么“双重 mask + DAgger”这套看似复杂的机制，反而比“为每种模式各训一个策略”更省、更鲁棒。

> [!NOTE]
> **注：向 HOVER 学的是*架构模式*，不是直接复用代码**
>
> HOVER 代码针对 19-DOF Unitree H1（论文实机，质量约 51.5 kg）与特定任务优化，**不能直接搬到你的机器人**。该学的是：mask 观测组的组织、teacher$\to$student 的 DAgger 蒸馏（用 action MSE 而非分布匹配，更稳）、按功能分层的 extension 目录。其中 student 的本体感受输入按论文是把 $[q,\dot q,\boldsymbol\omega_{\text{base}},\mathbf{g}]$ 与历史 action *堆叠最近 25 步*（mode/sparsity 二值 mask 每位独立取自 $\mathcal{B}(0.5)$）。

<a id="sec-rlmc-diy-husky"></a>
### 案例二：HUSKY —— mjlab 研究项目范式

<a id="paper-rlmc-diy-husky"></a>

> [!WARNING]
> **论文精读 30.2：HUSKY：物理感知的人形滑板全身控制**
>
> **问题**：让人形机器人在*真实滑板*上推进与转向——一个同时涉及非完整约束、器具耦合与高动态动作的复合任务，如何建模与训练？**核心思想**：显式建模“人形—滑板”系统，把转向架（truck）的运动学耦合写进物理模型（板面倾斜诱导轮轴转向），再用*分阶段*学习——推进用 AMP（[第 20 章](20_模仿学习工程实践：从动作数据到对抗训练.md)）学人类推板风格、转向用物理引导的 lean-to-steer 参考、推进与转向间用轨迹规划（Bézier + slerp）平滑切换。**关键结果**：实现人形在真实滑板上的推进与转向闭环。**与本书关系**：HUSKY 是本章 mjlab 研究项目的标杆，展示了 DIY 建模的高级技巧（equality constraint 实现器具耦合）与“AMP 只用于人类做得好的子技能”的工程判断。**局限**：器具耦合的精确建模依赖近似，对接触/摩擦参数敏感。Han 等，**RSS 2026**，arXiv:2602.03205，机器人 Unitree G1（**23 可控 DoF**，排除每侧腕部 3 个 DoF），框架 mjlab（集成 MuJoCo 物理 $+$ Isaac Lab 风格 API，PPO 经 RSL-RL）$+$ AMP，4096 并行环境，仓库 `TeleHuman/humanoid_skateboarding`  [Han et al., 2026]。

**HUSKY 的建模核心：转向架运动学耦合。**真实滑板的转向架把板面倾斜角 $\gamma$（tilt）经主销（kingpin）的恒定 rake 角 $\lambda$ 映射为轮轴转向角 $\sigma$（steering）：

<a id="eq-rlmc-diy-kingpin"></a>

$$
\tan\sigma = \tan\lambda \cdot \sin\gamma. \tag{30.1}
$$

HUSKY 在 MuJoCo 中用 equality constraint 实现这一耦合——这是 DIY 建模的高级技巧：

**代码：HUSKY 滑板 MJCF + kingpin 耦合（简化）**

```text
<worldbody>
  <body name="board" pos="0 0 0.1">
    <joint name="board_yaw" type="hinge" axis="0 0 1"/>
    <geom type="box" size="0.4 0.1 0.01" mass="3.5"/>
    <body name="front_truck" pos="0.2 0 -0.03">
      <joint name="front_tilt"  type="hinge" axis="0 1 0"/>
      <joint name="front_steer" type="hinge" axis="0 0 1"/>
    </body>
  </body>
</worldbody>
<equality>
  <!-- MuJoCo equality/joint 的 polycoef 是 joint1 相对 joint2 的四次多项式; -->
  <!-- polycoef="0 0.45 0 0 0" 只实现线性项 steer ~ 0.45*tilt, 即式(eq:rlmc-diy-kingpin)小角度线性近似 -->
  <joint joint1="front_steer" joint2="front_tilt" polycoef="0 0.45 0 0 0"/>
</equality>
```

<a id="ins-rlmc-diy-husky-approx"></a>

> [!TIP]
> **洞见 30.11：式 式 [(30.1)](#eq-rlmc-diy-kingpin) 的非线性 vs MuJoCo 约束的线性近似**
>
> 式 式 [(30.1)](#eq-rlmc-diy-kingpin) 是*非线性*的（含 $\tan$ 与 $\sin$），而 MuJoCo `equality/joint` 的 `polycoef` 只能表达 joint1 相对 joint2 的*四次多项式*。`polycoef="0 0.45 0 0 0"` 实现的是线性项 $\sigma\approx 0.45\,\gamma$——恰是式 式 [(30.1)](#eq-rlmc-diy-kingpin) 在小角度下的线性化（小倾角时 $\sin\gamma\approx\gamma$，转向角也小、$\tan\sigma\approx\sigma$，故 $\sigma\approx(\tan\lambda)\,\gamma$，`polycoef` 的线性系数就是 $\tan\lambda$；rake 角 $\lambda$ 是常数，不需要也不能再做小角度近似，系数 0.45 对应 $\lambda\approx24.2^\circ$）。这给 DIY 建模一个普适教训：**物理关系常是非线性的，但仿真约束接口往往只给低阶多项式**——你要么接受小角度线性近似（多数运控够用），要么用更高阶 `polycoef` 拟合、或干脆把耦合写进自定义控制逻辑。选哪条取决于你的动作幅度是否进入非线性显著区。

HUSKY 的训练分三相：**推进**（AMP，参考人类推板 MoCap）、**转向**（物理引导 heading/lean-to-steer 参考，*不*用 AMP，因转向运动模式与人类不同）、**切换**（Bézier + slerp 轨迹规划）。

<a id="ins-rlmc-diy-amp-scope"></a>

> [!TIP]
> **洞见 30.12：AMP 只用在“人类做得好”的子技能上**
>
> 为什么 HUSKY 推进用 AMP、转向却不用？这是一条值得内化的工程判断：**对抗式模仿（AMP）的前提是“有一批人类做得好的参考动作”**。人类推滑板的 MoCap 充足且自然，AMP 能学到地道的推进风格；但人类“在滑板上转向”的动作既难采集、又与机器人的质量分布/驱动方式差异大，强行用 AMP 反而会把不合适的人类风格灌进策略。于是转向改用*物理引导*的参考（lean-to-steer），让奖励直接奖励正确的物理量（heading 对齐）而非“像人”。推广开来：**选模仿还是选 physics reward，取决于“高质量人类参考是否存在且与机器人匹配”**——这正是 [第 20 章](20_模仿学习工程实践：从动作数据到对抗训练.md) 技术线选择的现实落点。

<a id="sec-rlmc-diy-cases-compare"></a>
### 两案例对比与选择建议
| 维度 | HOVER（Isaac Lab） | HUSKY（mjlab） |
|:---|:---|:---|
| 框架 | Isaac Lab extension | mjlab 任务格式 |
| 训练方法 | Oracle PPO + DAgger 蒸馏 | PPO + AMP + 物理引导 + 分阶段 |
| 关键建模技巧 | mask 观测组 | equality constraint（器具耦合） |
| 部署平台 | Unitree H1 | Unitree G1（23 可控 DoF） |
| 何时参考 | 多模态控制 / 视觉输入 / USD 资产 | 复杂物理建模 / 自定义约束 / 轻量 codebase |

**选择建议**：任务需多模态控制、视觉输入或 USD 资产，参考 HOVER 的 Isaac Lab extension 模式；任务涉及复杂物理建模（自定义约束、器具耦合）或偏好轻量 codebase，参考 HUSKY 的 mjlab 模式。两者不互斥——可在 mjlab 快速原型验证，再用 Isaac Lab extension 做生产级训练。

> [!NOTE]
> **注：这两个研究模式在 UniLab 里有什么对应（如实核对）**
>
> 本节两案例都用 mjlab/Isaac Lab，那么**若用 UniLab 做同类研究**，哪些能直接借、哪些要自实现？按实跑源码核对：（1）**HOVER 的 teacher-student 蒸馏** —— UniLab *有原生蒸馏*，但形态不同：它的内置路径是 **HORA**（`scripts/train_hora_distill.py` $+$ `conf/hora_distill/`，算法在 `algos/torch/hora/distill.py`），属*RMA 式时序自适应蒸馏*——stage-1 用特权 `priv_info` 训 PPO teacher，stage-2 只训练名字含 `adapt_tconv` 的时序卷积适应编码器（teacher 主干 $+$ obs_normalizer 冻结），从本体感知历史学一个适应模块。这与 HOVER 的「mask-conditioned DAgger」*不是*一回事——**HOVER 那种通用 mask 蒸馏 / camera-conditioned student，UniLab 不内置，需自实现**。（2）**HUSKY 的 AMP 对抗模仿** —— UniLab 主线是*显式动作跟踪* $+$ RL（`G1MotionTracking` 等原生任务，跟踪 NPZ 参考运动，奖励直接奖励躯干/关节位姿对齐），**无内置 AMP/ASE 判别器一等公民**——HUSKY 的「推进用 AMP」那条线在 UniLab 里要自己接判别器。（3）**HUSKY 的 equality constraint 器具耦合** —— 这是 MJCF 层的建模技巧，UniLab 的 mujoco 后端吃同样的 MJCF，故 `<equality>` 耦合*可直接复用*。一句话：UniLab 适合「显式跟踪 $+$ 时序自适应蒸馏」的人形动作任务，对抗模仿与通用 mask 蒸馏需自行扩展。

> [!CAUTION]
> **陷阱：以为 HOVER/HUSKY 的代码可以直接用**
>
> **错误描述**：clone 下来改个模型路径就想跑自己的任务。**现象后果**：API/版本/机器人假设全不匹配，处处报错或行为崩。**根本原因**：研究代码针对特定机器人（H1/G1）与特定任务深度优化。**正确做法**：学其*架构模式*（mask 观测组、AMP 集成、equality constraint），在你的任务里重新实现；HUSKY/HOVER 的依赖都要用其仓库 pin 的版本。

> [!WARNING]
> **练习：案例精读**
>
> 1.  **\[代码阅读\]** 读 HOVER 的 `neural_wbc/core/oracles/`：Oracle teacher 的观测维度是多少？它与 student 的观测维度差异来自哪里？*验收*：两个维度数 + 差异来源说明。
>
> 2.  **\[设计\]** 用 HOVER 的 mask 机制实现“导航 + 抓取”双模态控制器：mask 怎么设计？哪些观测维度属导航、哪些属抓取？*验收*：mask 向量定义 + 维度归属表。
>
> 3.  **\[实践\]** clone HUSKY，在 viewer 加载滑板 MJCF，手动让人形站上滑板、倾斜板面，观察 equality constraint 是否生效（轮子是否随倾斜自动转向）。*验收*：一句“倾斜$\to$转向”是否成立的观察。

<a id="sec-rlmc-diy-bugs"></a>
## 自定义环境的十大常见 Bug 与排查
**本节解决什么问题**：把自定义环境中最高发的十类 bug 做成一本“字典”，每类按“症状$\to$根因$\to$排查$\to$修复”组织。它们覆盖了作者与社区经验里 $90\%$ 以上的自定义环境问题。

<a id="ins-rlmc-diy-silentbug"></a>

> [!TIP]
> **洞见 30.13：自定义环境的 bug 几乎都不报错**
>
> 本章反复出现一个母题，在这里收束成一条洞察：**自定义环境的 bug 绝大多数不触发运行时错误，而是表现为“策略训练不收敛”**。这意味着你可能训了一整天、看着平坦的 reward 曲线，开始怀疑 reward 设计、超参、算法——但真因或许只是观测里某一维的 frame 转换搞反了。正因如此，本节的十大 bug 才有价值：它把“训练不收敛”这个*单一模糊症状*，反解成十类*各有独立排查手段*的具体病因。掌握它，你 debug 时就不再盲猜，而是按字典逐条排除。

**Bug 1：初始化“弹飞”。**症状：reset 后第一步 base height 暴增到 5–50 m 后 terminated。根因：初始关节角致身体部件互相穿模或与地面穿模，接触求解器产生巨大排斥力。排查：`mujoco.mj_forward(model, data)` 只算运动学不推进物理，打印 `data.ncon` 与每对接触的 geom 名/距离。修复：调 `init_state.joint_pos` 使初始姿态无穿模（对应 [第 30.6 节](#sec-rlmc-diy-mjlab) 的初始高度决策）。

**Bug 2：Zero agent 缓慢倒塌。**症状：action=0 时机器人 100–200 步内渐倒。根因：PD stiffness 不足以支撑自重，或初始关节角不在平衡点。排查：在初始姿态下比较各关节的重力力矩（`data.qfrc_bias`，跳过 freejoint 的前 6 维）与 PD 可提供的最大力矩（`actuator_forcerange`），比值 $>0.8$ 的关节可能撑不住。修复：增大 stiffness（别过大以免高频振荡）或调初始关节角到更平衡的姿态。

**Bug 3：Obs 维度不匹配致崩溃。**症状：训练开始报 shape mismatch（或更隐蔽地报 `KeyError: 'policy'`——见下方排查第 0 步）。根因：观测各 term 维度之和 $\ne$ 网络输入维度，常见于改了观测却忘了更新 PPO 的 `num_observations`。排查：**第 0 步先 `print(list(obs.keys()))` 确认组名**（mjlab 内置任务是 `actor`/`critic`，Isaac Lab 是 `policy`——拿错组名会直接 `KeyError`）；再用真实组名打印 `obs[group].shape[-1]`；mjlab 还可 `env.observation_manager.compute()` 配合 `group_obs_dim` 逐组拿维度、用 `active_terms` 逐项核对每个 term 的 shape（这是 mjlab 暴露的官方 introspect 入口，比自己拼 print 准）。修复：让 PPO 配置*自动从环境推断*观测维度，而非手填。

**Bug 4：Reward 恒为常数。**症状：reward 曲线从第一步就是固定值，不随训练变。根因：reward 函数没和当前状态/动作关联，常见于引用了错变量（如 `env.robot` 写成 `env.arm` 返回默认零）。排查：在 random action 下逐项打印每个 reward term 的 `mean`/`std`——**mjlab 不用你自己写 print**：训练日志默认就分项输出每个 `Episode_Reward/<term>`（实跑 Go1 可见 `Episode_Reward/track_linear_velocity`、`.../action_rate_l2` 等逐项数值），直接看哪一项恒定/为零即可；UniLab 同理打 `reward/<name>` 分项。修复：找到 `std=0` 的 term，检查其函数实现与变量引用。

**Bug 5：学到“原地抖动”而非行走。**症状：reward 上升但 viewer 里机器人原地高频颤抖。根因：action rate penalty 太小或缺失、tracking reward 在零速度指令下就有正信号、或 feet_air_time 阈值不对。排查：viewer 观察 + 打印 velocity command 与 actual velocity 分布。修复：增大 `action_rate_l2` 权重、调 command 采样（降低零速度概率）、加 feet_air_time 鼓励迈步。

**Bug 6：训练中途突然 NaN。**症状：前 1000 iter 正常后 obs/reward 突现 NaN。根因：物理状态漂到极端区（关节超限、位置越界、速度过大致接触求解器发散）。排查：开 NaN guard；逐步检查时，用布尔掩码 `nan_mask = torch.isnan(obs).any(dim=-1)` 后 `nan_mask.nonzero().flatten()[0]` 取*第一个 NaN 环境 id*（注意 `nan_mask[0]` 只是“第 0 个 env 是否 NaN”的布尔值，不是环境 id），再打印该 env 的 qpos/qvel。修复：加更严格的 termination（关节超限、高度异常）、clip 观测、降学习率或 gradient clip。

**Bug 7：两框架训练结果差异巨大。**症状：同一任务 mjlab 正常上升、Isaac Lab 远低于预期（或反之）。根因：物理引擎差异（MuJoCo 凸优化软接触 vs PhysX TGS，摩擦/积分不同，见 [第 11 章](11_仿真与物理引擎导论.md#ch-rlmc-physics)）。排查：跑 [第 30.8.4 节](#sec-rlmc-diy-pipe-dual) 的一致性脚本，重点比 zero action 下 base height drift 与接触力。修复：调接触参数使两框架物理尽量接近（drop test / slide test 对齐）。

**Bug 8：Curriculum 不推进。**症状：Phase 0 训了数千 iter，success rate 不达标，永不进下一阶段。根因：Phase 0 难度本就太高，或 success 判据太严。排查：打印当前 phase、success rate、平均 episode length。修复：降低 Phase 0 的 success 阈值或缩小初始范围让任务更易。

**Bug 9：reset 后 obs 不变。**症状：连续 reset 返回的 obs 完全相同。根因：EventManager 没配 reset-mode 随机化，每次 reset 都回到同一初始状态。排查：检查 EventsCfg 里是否有 `mode="reset"` 的 term。修复：加 `reset_root_state_uniform` 与 `reset_joints_by_offset`（见 [第 30.9.2 节](#sec-rlmc-diy-events-template)）。

**Bug 10：训练极慢（$<100$ steps/s）。**症状：预期 4096 envs 下约数万 steps/s，实际只有几百。根因：num_envs 太小、obs/reward 里有 Python for 循环而非 batch 操作、CPU-GPU 搬运成瓶颈。排查：`torch.profiler` 定位瓶颈，`nvidia-smi -l 1` 看 GPU 利用率。修复：增大 num_envs 到 4096+、把 for 循环改 batch、消除观测函数里不必要的 `.cpu()`。**先确认你看的是不是「真慢」**：steps/s 与 num_envs 近似线性，**小并行下几百 steps/s 是正常的、不是 bug**——实测 RTX 4080 SUPER 上 mjlab Go1 用 `--env.scene.num-envs 64` 单 iter 约 1.45 s、UniLab go2 `num_envs=16` 约 398 steps/s（CPU 物理，且首个 iter 含 JIT 冷启更慢）。只有当你把 num_envs 拉到 4096+ 仍卡在几百 steps/s、且 GPU 利用率低时，才是上面那些根因。判据一句话：**steps/s** $\approx$ **num_envs** $\times$ **控制频率** $\times$ **单环境实时倍率**（仿真时间与墙钟时间之比，可大于也可小于 1，按同档机器稳态实测取值）——拿这个估算心算一遍，就知道自己该期望多少。

<a id="sec-rlmc-diy-bugs-table"></a>
### 排查总表与“不收敛”决策树
| Bug | 症状 | 排查工具 | 修复方向 | 参考 |
|:---|:---|:---|:---|:---|
| 1 弹飞 | base height $>5$m | `mj_forward`+ncon | 调 init_state | [第 30.6 节](#sec-rlmc-diy-mjlab) |
| 2 倒塌 | zero agent 倒 | qfrc_bias 分析 | 调 stiffness/init | [第 30.6 节](#sec-rlmc-diy-mjlab) |
| 3 obs 维度 | shape mismatch | 逐项打印 shape | 自动推断 num_obs | [第 30.6 节](#sec-rlmc-diy-mjlab) |
| 4 常数 reward | reward std=0 | 分项打印 | 查变量引用 | [第 30.6 节](#sec-rlmc-diy-mjlab) |
| 5 原地抖动 | 高频颤抖 | viewer+cmd 分布 | 加 action_rate | [第 16 章](16_奖励、课程与终止设计.md) |
| 6 NaN | 中途崩溃 | NaN guard+qpos | 加 termination/clip | [第 17 章](17_训练管线与超参调优.md) |
| 7 跨框架差异 | reward 差 $>30\%$ | 一致性脚本 | 调接触参数 | [第 11 章](11_仿真与物理引擎导论.md#ch-rlmc-physics) |
| 8 curriculum 卡 | 不推进 | success rate | 降阈值 | [第 16 章](16_奖励、课程与终止设计.md) |
| 9 reset 不变 | obs 恒定 | 查 EventsCfg | 加 reset event | [第 18 章](18_域随机化.md) |
| 10 训练慢 | $<100$ steps/s | torch.profiler | 增 env/去 for | [第 17 章](17_训练管线与超参调优.md) |

遇到“训练不收敛”这种模糊症状时，按决策树系统排查，避免盲猜：

**“训练不收敛”系统化决策树**\

![示意图](assets/21_prac_diy_forest_2.svg)

<a id="ins-rlmc-diy-debugprinciple"></a>

> [!TIP]
> **洞见 30.14：排查的两条第一原则**
>
> **第一原则：先排除环境 bug，再怀疑算法/超参。**在自定义环境里，$80\%$ 的“训练不收敛”来自环境配置错误而非 PPO 超参。如果你对环境配置没有 $100\%$ 的信心（[第 30.12.4 节](#sec-rlmc-diy-checklist) 的 Phase A+B checklist 没全过），就去调超参，那是在错误方向上努力。**第二原则：用 random agent 作 baseline。**若训了 1000 iter 的策略还*不如* random agent（episode reward 更低、存活更短），说明 PPO 更新方向*完全反了*——大概率是观测 frame 转反或 reward 符号写反。这个 5 分钟的 baseline 对比，能在你浪费几小时之前揪出方向性错误。两条原则合起来就是：*把信心建立在“可验证的环境正确性”上，而非“感觉超参不对”的直觉上。*

> [!WARNING]
> **练习：Bug 字典**
>
> 1.  **\[诊断\]** 四足走路任务 reward 在 2000 iter 后趋平、viewer 里能走但步幅很小。按优先级列出排查步骤及每步预期发现。*验收*：有序排查清单（至少含碰撞体凸包、feet_air_time、action scale）。
>
> 2.  **\[实践\]** 故意制造 Bug 4：把 tracking reward 的 `command_name` 改成不存在的名字，观察 reward 曲线与行为，确认你能从“症状”反推“根因”。*验收*：一句“症状$\to$根因”的复盘。
>
> 3.  **\[跨章综合\]** 结合 [第 17 章](17_训练管线与超参调优.md) 的训练诊断，设计一份“自定义环境健康检查报告模板”：$\ge 10$ 个自动检查项、各自通过标准与不通过时的建议动作。*验收*：10 行检查表。

<a id="sec-rlmc-diy-fullcode"></a>
## 综合实战：自定义四足速度跟踪完整代码与检查清单
**本节解决什么问题**：把前面的概念、片段、排查收束成一份*可直接复制修改*的完整参考——一个假想非标四足 MyQuad 的双框架完整配置，外加可打印的全流程检查清单。

<a id="sec-rlmc-diy-fullcode-mjlab"></a>
### mjlab 完整环境（四文件结构）
下面是一个完整 mjlab 自定义四足速度跟踪环境的全部配置。换成你自己的 MJCF、改 joint names 即可运行。**文件 1：机器人 Entity**（逐关节给初始角与刚度）：

**代码：文件 1/4 —— `my_quad_robot_cfg.py`**

```python
import mujoco
from mjlab.entity import EntityCfg, EntityArticulationInfoCfg
from mjlab.actuator import BuiltinPositionActuatorCfg

# mjlab:spec_fn 指向 MJCF（框架 compile）;执行器在 articulation.actuators，
# 绑关节用 target_names_expr（非 Isaac 的 joint_names_expr）;位置 PD 执行器无 velocity_limit 字段
MY_QUAD_CFG = EntityCfg(
    spec_fn=lambda: mujoco.MjSpec.from_file("my_quad/xmls/my_quad.xml"),
    init_state=EntityCfg.InitialStateCfg(
        pos=(0.0, 0.0, 0.42), rot=(1.0, 0.0, 0.0, 0.0),     # wxyz
        joint_pos={
            "FL_hip_joint": 0.0, "FL_thigh_joint": 0.8, "FL_calf_joint": -1.6,
            "FR_hip_joint": 0.0, "FR_thigh_joint": 0.8, "FR_calf_joint": -1.6,
            "HL_hip_joint": 0.0, "HL_thigh_joint": 1.0, "HL_calf_joint": -1.6,
            "HR_hip_joint": 0.0, "HR_thigh_joint": 1.0, "HR_calf_joint": -1.6},
        joint_vel={".*": 0.0}),
    articulation=EntityArticulationInfoCfg(actuators={
        "legs": BuiltinPositionActuatorCfg(
            target_names_expr=["FL_.*", "FR_.*", "HL_.*", "HR_.*"],
            stiffness={".*_hip_joint": 20.0, ".*_thigh_joint": 20.0, ".*_calf_joint": 25.0},
            damping={".*_hip_joint": 0.5, ".*_thigh_joint": 0.5, ".*_calf_joint": 0.5},
            effort_limit=33.5)}))
```

**文件 2：完整环境配置**（Scene/Actions/Obs/Commands/Rewards/Terminations/Events 一处汇总；观测维度逐项标注，便于核对总维度 48）：

**代码：文件 2/4 —— `my_quad_env_cfg.py`（节选关键段）**

```python
import math
from dataclasses import dataclass, field
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.managers import (ObservationGroupCfg, ObservationTermCfg, RewardTermCfg,
                            TerminationTermCfg, EventTermCfg)
from mjlab.scene import SceneCfg
import mjlab.envs.mdp as mdp                 # 通用项函数库（含 dr 子包）
from mjlab.tasks.velocity import mdp as vmdp # velocity 专用 reward/termination
from my_quad_robot_cfg import MY_QUAD_CFG

# mjlab 场景 = SceneCfg(entities={...});无 Isaac 的 InteractiveSceneCfg/prim_path/.replace
scene = SceneCfg(num_envs=4096, env_spacing=3.0, entities={"robot": MY_QUAD_CFG})

# 动作字典:JointPositionActionCfg 用 entity_name + actuator_names
actions = {"joint_pos": mdp.JointPositionActionCfg(entity_name="robot",
    actuator_names=["FL_.*", "FR_.*", "HL_.*", "HR_.*"],
    scale=0.25, use_default_offset=True)}

# mjlab:observations 是 dict[str,ObservationGroupCfg]，键即组名（actor/critic，非 Isaac 的 class+PolicyCfg/policy）
observations = {
    "actor": ObservationGroupCfg(terms={                                   # 键名 "actor"（不是 "policy"！）
        "base_lin_vel": ObservationTermCfg(func=mdp.base_lin_vel),          # 3
        "base_ang_vel": ObservationTermCfg(func=mdp.base_ang_vel),          # 3
        "projected_gravity": ObservationTermCfg(func=mdp.projected_gravity),# 3
        "velocity_commands": ObservationTermCfg(func=mdp.generated_commands,
            params={"command_name": "base_velocity"}),       # 3
        "joint_pos": ObservationTermCfg(func=mdp.joint_pos_rel),            # 12
        "joint_vel": ObservationTermCfg(func=mdp.joint_vel_rel),            # 12
        "actions":   ObservationTermCfg(func=mdp.last_action),              # 12  -> total 48
    }),
    "critic": ObservationGroupCfg(
        enable_corruption=False,
        terms={...},   # 同 actor 组 + privileged（height_scan 等部署不可得量）
    ),
}

# mjlab:commands/rewards/terminations/events 都是 dict[str, …TermCfg]
commands = {
    "base_velocity": vmdp.UniformVelocityCommandCfg(
        resampling_time_range=(10.0, 10.0), heading_command=True,
        ranges=vmdp.UniformVelocityCommandCfg.Ranges(
            lin_vel_x=(-1.0, 1.0), lin_vel_y=(-0.5, 0.5),
            ang_vel_z=(-1.0, 1.0), heading=(-math.pi, math.pi))),
}

rewards = {                                # mjlab velocity 真名（非 Isaac track_lin_vel_xy_exp 等）
    "track_lin_vel": RewardTermCfg(func=vmdp.track_linear_velocity, weight=1.5,
        params={"command_name": "base_velocity", "std": math.sqrt(0.25)}),
    "track_ang_vel": RewardTermCfg(func=vmdp.track_angular_velocity, weight=0.75,
        params={"command_name": "base_velocity", "std": math.sqrt(0.5)}),
    "body_ang_vel": RewardTermCfg(func=vmdp.body_angular_velocity_penalty, weight=-0.05),
    "flat_orientation_l2": RewardTermCfg(func=mdp.flat_orientation_l2, weight=-1.0),
    "dof_torques_l2": RewardTermCfg(func=mdp.joint_torques_l2, weight=-2e-4),
    "dof_acc_l2": RewardTermCfg(func=mdp.joint_acc_l2, weight=-2.5e-7),
    "action_rate_l2": RewardTermCfg(func=mdp.action_rate_l2, weight=-0.01),
    "feet_air_time": RewardTermCfg(func=vmdp.feet_air_time, weight=0.2,
        params={"sensor_name": "feet_ground_contact", "threshold_max": 0.5,
                "command_name": "base_velocity"}),       # sensor_name:场景里 ContactSensor 的名字
    "self_collision": RewardTermCfg(func=vmdp.self_collision_cost, weight=-1.0,
        params={"sensor_name": "self_collision"}),
}

terminations = {
    "time_out": TerminationTermCfg(func=mdp.time_out, time_out=True),
    "base_contact": TerminationTermCfg(func=vmdp.illegal_contact,
        params={"sensor_name": "nonfoot_ground_contact", "force_threshold": 1.0}),
}

events = {                                 # mjlab DR 在 mdp.dr 子包，用 operation in {abs,add,scale}+ranges
    "reset_base": EventTermCfg(func=mdp.reset_root_state_uniform, mode="reset",
        params={"pose_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5), "yaw": (-3.14, 3.14)},
                "velocity_range": {k: (-0.5, 0.5) for k in
                    ["x","y","z","roll","pitch","yaw"]}}),
    "reset_joints": EventTermCfg(func=mdp.reset_joints_by_offset, mode="reset",
        params={"position_range": (-0.25, 0.25), "velocity_range": (-0.5, 0.5)}),
    "friction": EventTermCfg(func=mdp.dr.geom_friction, mode="startup",
        params={"operation": "scale", "ranges": {...}}),        # 几何摩擦随机化
    "add_base_mass": EventTermCfg(func=mdp.dr.body_mass, mode="startup",
        params={"operation": "add", "ranges": {...}}),          # 基座质量随机化
}

@dataclass(kw_only=True)
class MyQuadVelocityFlatEnvCfg(ManagerBasedRlEnvCfg):
    scene: SceneCfg = field(default_factory=lambda: scene)
    observations: dict = field(default_factory=lambda: observations)  # dict[str,ObservationGroupCfg]（键 actor/critic）
    actions: dict = field(default_factory=lambda: actions)
    rewards: dict = field(default_factory=lambda: rewards)
    terminations: dict = field(default_factory=lambda: terminations)
    commands: dict = field(default_factory=lambda: commands)
    events: dict = field(default_factory=lambda: events)
    decimation: int = 4                    # dt 在 sim.mujoco 配（无 Isaac 的 SimCfg(dt=,decimation=)）
    episode_length_s: float = 20.0
```

**文件 3：PPO 训练配置**（与 [第 17 章](17_训练管线与超参调优.md) 一致的 RSL-RL 风格）：

**代码：文件 3/4 —— `my_quad_train_cfg.py`（节选）**

```python
class MyQuadPPOCfg:
    seed = 42; runner_type = "OnPolicyRunner"
    class policy:
        class_name = "ActorCritic"; init_noise_std = 1.0
        actor_hidden_dims = [256, 256, 128]; critic_hidden_dims = [256, 256, 128]
        activation = "elu"
    class algorithm:
        class_name = "PPO"; value_loss_coef = 1.0; use_clipped_value_loss = True
        clip_param = 0.2; entropy_coef = 0.01; num_learning_epochs = 5
        num_mini_batches = 4; learning_rate = 1e-3; schedule = "adaptive"
        desired_kl = 0.01; gamma = 0.99; lam = 0.95; max_grad_norm = 1.0
    class runner:
        num_steps_per_env = 24; max_iterations = 10000
        save_interval = 500; experiment_name = "my_quad_velocity"
```

**文件 4：注册**：

**代码：文件 4/4 —— `config/my_quad/__init__.py`（落在 mjlab.tasks 下）**

```python
from mjlab.tasks.registry import register_mjlab_task
from my_quad.my_quad_env_cfg import MyQuadVelocityFlatEnvCfg
from my_quad.my_quad_train_cfg import MyQuadPPOCfg
register_mjlab_task(task_id="MyQuad-Velocity-Flat",
    env_cfg=MyQuadVelocityFlatEnvCfg(),
    play_env_cfg=MyQuadVelocityFlatEnvCfg(),   # play 变体通常关 noise/push
    rl_cfg=MyQuadPPOCfg())                      # runner_cls 可选，默认 MjlabOnPolicyRunner
```

<a id="sec-rlmc-diy-fullcode-isaac"></a>
### Isaac Lab 等价代码的四处核心差异
把上面的 mjlab 代码迁到 Isaac Lab，差异集中在四处（其余 init_state/actuators/reward 几乎照搬）：

**代码：Isaac Lab 等价:仅差异部分**

```python
# 差异 1:USD 替代 MJCF（多 PhysX 特有属性）
MY_QUAD_IL_CFG = ArticulationCfg(spawn=sim_utils.UsdFileCfg(
    usd_path="my_quad_lab/assets/my_quad.usd", activate_contact_sensors=True,
    rigid_props=sim_utils.RigidBodyPropertiesCfg(
        disable_gravity=False, max_depenetration_velocity=10.0),     # PhysX 特有
    articulation_props=sim_utils.ArticulationRootPropertiesCfg(
        solver_position_iteration_count=4, solver_velocity_iteration_count=4)))
# 差异 2:prim_path 用 {ENV_REGEX_NS};contact sensor 须显式
class MyQuadILSceneCfg(InteractiveSceneCfg):
    ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
    robot  = MY_QUAD_IL_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")
    contact_forces = ContactSensorCfg(prim_path="{ENV_REGEX_NS}/Robot/.*",
        history_length=3, track_air_time=True)
# 差异 3:gymnasium.register（Isaac Lab 用 gym;mjlab 用 register_mjlab_task 写私有 _REGISTRY）
import gymnasium as gym
gym.register(id="MyQuad-Velocity-Flat-IL-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={"env_cfg_entry_point": f"{__name__}:MyQuadILEnvCfg",
            "rsl_rl_cfg_entry_point": f"{__name__}:MyQuadILPPOCfg"},
    disable_env_checker=True)
# 差异 4:训练命令
#   Isaac Lab: ./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py \
#              --task MyQuad-Velocity-Flat-IL-v0 --headless --num_envs 4096
#   mjlab:     uv run train MyQuad-Velocity-Flat --env.scene.num-envs 4096
```

<a id="sec-rlmc-diy-fullcode-unilab"></a>
### UniLab 等价代码的三处核心差异
把同一 MyQuad 迁到 UniLab，差异不在「改几个字段」而在「换一种环境形态」（非 Manager-Based），集中在三处（完整骨架见 [第 30.6.7 节](#sec-rlmc-diy-mjlab-unilab)）：

**代码：UniLab 等价:三处核心差异（对照 mjlab 文件 2/3/4）**

```python
# 差异 1:reward 不是 RewTerm 列表，而是 owner YAML 的 scales 标量字典 + env 内派发表
#   conf/ppo/task/my_quad_joystick/mujoco.yaml:
#     reward.scales: {tracking_lin_vel: 1.5, tracking_ang_vel: 0.75, lin_vel_z: -2.0,
#                     action_rate: -0.01, similar_to_default: -0.1, ...}
#     reward.tracking_sigma: 0.25
#   env 侧 _init_reward_functions 把 scale 名映射到 common/rewards.py 的函数（见上文 Step 5）
# 差异 2:obs/reward/done 在 update_state 一处算（无 ObservationsCfg/RewardsCfg/TerminationsCfg 三类）
#   terminated = gravity[:, 2] <= 0.5            # 直接算，无 DoneTerm;truncated 由基类按超时自动算
# 差异 3:注册 = 双装饰器（无 register_mjlab_task / gym.register）
#   @registry.envcfg("MyQuadJoystick") 标 cfg;@registry.env("MyQuadJoystick", sim_backend="mujoco") 标 env
#   训练:uv run train --algo ppo --task my_quad_joystick --sim mujoco \
#         algo.num-envs=4096 algo.max-iterations=10000     # env/迭代走 Hydra 覆盖
# 其余（init 姿态来自 MJCF keyframe home、动作=残差 PD、actor/critic 双组）与 mjlab 思想一致.
```

> [!NOTE]
> **注：UniLab 缺的两块 DIY 配件：DR 惯量正定 与 $\sigma$ 课程**
>
> 按实跑核对，UniLab 在两个 DIY 常用点上**确无对应**，迁移时需手动兜底：（1）**物理合法（正定）惯量随机化**——UniLab 的 reset DR 只到 `body_inertia`/`body_ipos`/`body_iquat` 级，**不保证扰动后惯量张量正定**；mjlab 独有的 `pseudo_inertia`（4$\times$4 伪惯量上扰动 $+$ Cholesky 重构）UniLab 无等价物，需自实现或改用「乘性质量 DR」近似。（2）**tracking_sigma 课程**——UniLab **无现成「按步收紧 reward std」** 的课程函数；它有 `PenaltyCurriculum`（按 episode 长度缩放*负权重* reward）与 `TerrainCurriculumCfg`（地形等级），但 $\sigma$ 收紧需在 owner YAML 分阶段手调 `reward.tracking_sigma` 或写自定义回调改 `cfg.reward_config.tracking_sigma`。此外 UniLab 用后端*内置位置 PD 执行器*，**无 learned-actuator 网络**（mjlab 有）——执行器失真靠 kp/kd 域随机化覆盖而非精确建模。

<a id="sec-rlmc-diy-checklist"></a>
### DIY 全流程检查清单（可打印）
这是收束全章的 checklist，分三阶段。**Phase A：模型验证（训练前必须 100% 通过）**：

| \# | 检查项 | 验证方法 | 通过标准 | 不通过 |
|:--:|:---|:---|:---|:---|
| A1 | MJCF/USD 编译无错 | `from_xml_path()` | 不报错 | 查 XML 语法 |
| A2 | joint 数量正确 | `model.njnt`/`nu` | 与设计一致 | 查转换 |
| A3 | 总质量合理 | `sum(body_mass)` | 与真机 $<10\%$ | 修 inertial |
| A4 | 初始姿态无穿模 | `mj_forward`+ncon | 自碰撞=0 | 调 init joint_pos |
| A5 | zero action 站稳 | 200 步后高度 | 下沉 $<3$cm | 增 stiffness |
| A6 | 关节名匹配 action | 打印 names vs regex | 全匹配 | 修正则 |
| A7 | actuator 力矩足够 | 重力矩/max PD $<0.8$ | 全关节过 | 增 effort_limit |

**Phase B：环境验证（训练前必须 100% 通过）**：

| \# | 检查项 | 验证方法 | 通过标准 | 不通过 |
|:--:|:---|:---|:---|:---|
| B1 | smoke test | 建+reset+10 步 | 无报错无 NaN | 查配置依赖 |
| B2 | obs 维度正确 | 打印 obs shape | 与设计一致 | 逐项查 term |
| B3 | action 维度正确 | 打印 action shape | =受控关节数 | 查 joint 正则 |
| B4 | random reward 有方差 | std$>0.01$ | 是 | Bug 4 |
| B5 | random 有 termination | 2000 步内 ep$>0$ | 是 | 查 Terminations |
| B6 | reset 后 obs 变 | 连续 reset diff$>0$ | 是 | Bug 9 |
| B7 | reward 可分项打印 | 每项独立 print | 全有数值 | 查 term 引用 |

**Phase C：训练早期验证（前 500 iter）**：reward 缓升（100 iter 内有上升趋势，否则查 reward shaping）；entropy 不陡降（$>50\%$ init，否则增 init_noise_std）；KL 在 $0.005\sim 0.02$（否则调 LR/clip）；episode length 渐增（否则查 termination 阈值）；viewer 里行为有移动倾向（否则全面 debug）。

<a id="sec-rlmc-diy-tuning"></a>
### 关键参数调优优先级
完整代码里有些参数须按你的机器人调，按优先级排序（P0 必须训练前用 zero agent 确认，P1 可在 500 iter 快速训练中迭代，P2–P3 在大规模训练中优化）：

| 优先级 | 参数 | 调优方法 | 错了会怎样 |
|:---|:---|:---|:---|
| P0 | 初始高度 `pos[2]` | viewer 手动测 | 弹飞/穿地 |
| P0 | 初始关节角 | zero agent 测 | 倒塌 |
| P1 | stiffness/damping | 重力矩分析 | 弱$\to$倒、强$\to$振荡 |
| P1 | action.scale | random agent 测 | 大$\to$冲击、小$\to$表达力不足 |
| P2 | reward.weight | 500 iter 快训 | 行为偏移 |
| P2 | dt/decimation | 自由落体测 | 物理不稳定 |
| P3 | DR ranges | sim2sim 验证 | 窄$\to$sim2real gap、宽$\to$不收敛 |
| P3 | learning_rate | KL 监控 | 大$\to$KL spike、小$\to$慢 |

<a id="ins-rlmc-diy-carfix"></a>

> [!TIP]
> **洞见 30.15：参数调优的优先级 $\equiv$ 修车的顺序**
>
> 参数调优有严格的优先级，违背它是 DIY 新手最常见的低效来源。类比修车：先确保轮子装对（P0：初始高度/关节角），再调悬挂与刹车（P1：PD 参数/action scale），然后优化发动机（P2：reward 权重/步长），最后做空气动力学微调（P3：DR/LR）。**你不会在轮子还没装好时就去风洞做空气动力学测试**——但很多人在环境搭建里做的正是这件事：初始化都不对（zero agent 都站不住）就开始调 reward 权重。这条洞察把抽象的“先验证后训练”落成一个*可执行的优先级*：任何时候卡住，先回到当前最低优先级里*尚未确认正确*的那一项，而不是去碰更高层的旋钮。

<a id="sec-rlmc-diy-fullcode-pitfalls"></a>
### 常见陷阱

> [!CAUTION]
> **陷阱：复制整段代码后忘记改 joint names**
>
> **错误描述**：照抄完整代码却没改正则里的关节名。**现象后果**：action 引用不存在的关节，action 维度变 0，策略没有动作输出。**根本原因**：正则与你的 MJCF 关节名不匹配。**正确做法**：复制后第一件事就是在你的 MJCF 里搜出所有 joint name，逐一更新代码中的正则；并打印 action 维度确认。

> [!CAUTION]
> **陷阱：ContactSensorCfg 的 body_names 与 MJCF 不匹配**
>
> **错误描述**：`ContactSensorCfg(body_names=".*_foot")` 但 MJCF 里脚 body 不叫这个名。**现象后果**：feet_air_time reward 恒返回零（检测不到脚接触），策略学不出步态。**根本原因**：传感器引用了不存在的 body。**正确做法**：打印 `model.geom_bodyid` 与 body names 映射，确认 ContactSensorCfg 引用的 body 确实存在。

> [!WARNING]
> **练习：完整代码综合**
>
> 1.  **\[实践\]** 用本节完整代码，把 robot MJCF 换成 MuJoCo Menagerie 的 Unitree Go2，更新 joint names 与 init_state，跑通训练并达到 $80\%$ 的速度跟踪成功率。*验收*：训练曲线 + play 视频。
>
> 2.  **\[扩展\]** 在完整代码上加 terrain curriculum（参考 [第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md)）：Phase 0 平地、Phase 1 随机台阶，实现 CurriculumCfg 并验证阶段推进。*验收*：阶段推进日志。
>
> 3.  **\[对比\]** 分别用 PPO 默认配置与一组更宽 critic（actor \[256,256,128\]、critic \[512,256,128\]、entropy 0.005）训 5000 iter，比 reward 曲线与最终行为，说清哪个更好、为什么。*验收*：两组曲线 + 归因。

<a id="sec-rlmc-diy-timeline"></a>
## 从零到第一次成功训练的典型时间线
下面是一位有 [第 23 章](23_四足Locomotion：速度跟踪与粗糙地形.md)–[第 22 章](22_多模态动作获取：文生动作与视频学习.md) 实战经验的读者，为一台*新*四足搭自定义环境的典型时间投入。若你明显慢于此，说明某步卡住了——回 [第 30.11 节](#sec-rlmc-diy-bugs) 的排查总表定位。

| 时间 | 任务 | 预期产出 | 常见卡点 |
|:---|:---|:---|:---|
| D1 上午 | MJCF 导入 + viewer 验证 | 能在 viewer 站立 | 初始高度/关节角 |
| D1 下午 | EntityCfg+SceneCfg+smoke | env 构造成功、obs 有值 | joint 正则不匹配 |
| D2 上午 | Actions+Obs+zero agent | zero 下不倒塌 | PD stiffness 不够 |
| D2 下午 | Rewards+Term+random agent | 有 termination、reward 有方差 | reward 常数化 |
| D3 上午 | Events+Commands+首训 500 iter | reward 有上升趋势 | command 范围太大 |
| D3 下午 | 观察 viewer+调权重+训 5k iter | 基本行走 | 原地抖动 |
| D4 | DR 引入 + 10k iter | 鲁棒速度跟踪 | DR 范围过宽 |
| D5 | sim2sim 验证 + ONNX 导出 | 双框架行为一致 | 跨框架接触差异 |

**若你是第一次做自定义环境**，实际时间可能是上表的 2–3 倍——这完全正常，多出的时间大多花在理解框架 API 与排 [第 30.11 节](#sec-rlmc-diy-bugs) 的 bug 上。第二次会快 3–5 倍，因为大部分 bug 你已见过一次。这和学开车一样：第一次要有意识地想每个操作（看后视镜、松离合、打方向），做过 3–5 次后大部分配置你能直接写对，只在关键参数（init_state、PD stiffness）上用 zero agent 验证。

<a id="sec-rlmc-diy-myths"></a>
## 常见误解汇总
| 误解 | 纠正 |
|:---|:---|
| “自定义环境难在代码量” | 难在*耦合*：300–500 行配置，但每行与物理/任务语义紧耦合，错了不报错只“不收敛”（[洞见 30.1](#ins-rlmc-diy-coupling)）。 |
| “MuJoCo 里能跑就够了，Isaac Lab 以后再说” | 双框架 API 差异（四元数顺序、frame 约定）会让同一“正确”配置行为不同；从一开始就维护双版本、用 sim2sim 交叉验证。 |
| “注册完就能训练” | 必须先跑验证三步走（smoke/zero/random）；zero agent 站不住时任何算法都学不出（[洞见 30.4](#ins-rlmc-diy-zeroagent)）。 |
| “reward 上升=行为正确” | 可能是 reward hacking 的捷径；每 500 iter 用 viewer 看一次行为。 |
| “EventManager 有自动 step 模式” | 没有；逐步扰动放 action/observation term 或 actuator 延迟，不能靠自动 step event（[第 30.9.1 节](#sec-rlmc-diy-events-mode)）。 |
| “HOVER/HUSKY 代码能直接用” | 它们针对特定机器人/任务优化；学架构模式、在你的任务里重写。 |
| “先排算法/超参” | $80\%$ 的不收敛是环境 bug；先过 Phase A+B checklist 再碰超参（[洞见 30.14](#ins-rlmc-diy-debugprinciple)）。 |

<a id="sec-rlmc-diy-summary"></a>
## 小结
本章把整部的零件收束成“从零搭一个全新环境”的方法论与端到端流程。一句话浓缩：**自定义环境搭建的核心困难不在写代码，而在确保每一行配置都与物理模型和任务语义正确对齐**；DVI（分治-验证-集成）是应对它的系统方法——先让每个组件独立正确，再组合成完整系统。

**术语速查。***DVI*：分治-验证-集成，逐模块独立验证再集成。*验证三步走*：smoke test（不报错无 NaN）$\to$ zero agent（默认姿态站稳）$\to$ random agent（奖励/存活有方差、有终止）。*配置即环境*：mjlab/Isaac Lab 不重写 step，环境由 dataclass 配置自动编排。*extension 模式*：Isaac Lab 推荐的独立包开发方式（版本隔离/协作/可发布）。*Manager-Based vs Direct*：模块化复用 vs 完全控制 step 的两种 workflow。*mask-conditioned distillation*：HOVER 用 mask 选跟踪部位、单策略覆盖多模态。*equality constraint*：MuJoCo 表达器具运动学耦合的约束（HUSKY 的 kingpin）。*baked-in normalization*：ONNX 导出时把观测 mean/std 固化进图。

| \# | 要点 | 对应节 | 难度 |
|:--:|:---|:---|:--:|
| 1 | DVI 方法论：分治-验证-集成 | [第 30.5 节](#sec-rlmc-diy-dvi) | 中 |
| 2 | mjlab 六步法：Entity$\to$Scene$\to$Manager$\to$register | [第 30.6 节](#sec-rlmc-diy-mjlab) | 中 |
| 3 | 验证三步走：smoke/zero/random | [第 30.6.3 节](#sec-rlmc-diy-threestep) | 中 |
| 4 | Isaac Lab extension + HOVER 目录范式 | [第 30.7 节](#sec-rlmc-diy-isaac) | 中 |
| 5 | Manager-Based vs Direct 选择 | [第 30.7.5 节](#sec-rlmc-diy-isaac-workflow) | 中 |
| 6 | 端到端九步流水线 + 双框架一致性 | [第 30.8 节](#sec-rlmc-diy-pipeline) | 较高 |
| 7 | EventsCfg/CommandsCfg 设计 | [第 30.9 节](#sec-rlmc-diy-events) | 中 |
| 8 | HOVER（mask 蒸馏）/ HUSKY（equality 耦合） | [第 30.10 节](#sec-rlmc-diy-cases) | 较高 |
| 9 | 十大 bug + 不收敛决策树 | [第 30.11 节](#sec-rlmc-diy-bugs) | 较高 |
| 10 | 完整代码 + 三阶段 checklist | [第 30.12 节](#sec-rlmc-diy-fullcode) | 中 |
| 11 | 参数调优优先级 P0$\to$P3 | [第 30.12.5 节](#sec-rlmc-diy-tuning) | 中 |

教学路径回顾：[第 30.5 节](#sec-rlmc-diy-dvi) 立方法论（DVI）$\to$ [第 30.6 节](#sec-rlmc-diy-mjlab)/[第 30.7 节](#sec-rlmc-diy-isaac) 在双框架实践 $\to$ [第 30.8 节](#sec-rlmc-diy-pipeline) 扩成端到端九步 $\to$ [第 30.9 节](#sec-rlmc-diy-events) 补两个易忽视的 Manager $\to$ [第 30.10 节](#sec-rlmc-diy-cases) 用 HOVER/HUSKY 两个顶会案例展示研究级实践 $\to$ [第 30.11 节](#sec-rlmc-diy-bugs) 系统化排错 $\to$ [第 30.12 节](#sec-rlmc-diy-fullcode) 给可复制的完整模板。不同水平的读者都能找到切入点。

<a id="sec-rlmc-diy-further"></a>
## 延伸阅读
| 资料（简称 + 出处） | 一句话教什么 |
|:---|:---|
| HOVER（He 等，ICRA 2025，arXiv:2410.21229）  [He et al., 2025] | mask-conditioned teacher$\to$student 蒸馏；Isaac Lab extension 标杆，本章范式来源。 |
| HUSKY（Han 等，RSS 2026，arXiv:2602.03205）  [Han et al., 2026] | mjlab + AMP + equality constraint；器具耦合建模与分阶段训练的研究范例。 |
| mjlab（Zakka 等，arXiv:2601.22074）  [contributors, 2026] | 把 Isaac Lab manager-based API 接到 MuJoCo-Warp 的轻量框架（本章 mjlab 侧底座）。 |
| Isaac Lab（Mittal 等）  [Mittal et al., 2025] | 多物理后端、Manager-Based 的机器人学习平台（本章 Isaac Lab 侧底座、转换工具出处）。 |
| PPO（Schulman 等，2017，arXiv:1707.06347）  [Schulman et al., 2017] | 本章所有训练配置背后的策略优化算法。 |
| Rudin 等（CoRL 2021，arXiv:2109.11978）  [Rudin et al., 2021] | legged_gym + 地形 curriculum；GPU 并行分钟级训练，本章 curriculum 思路来源。 |
| DAgger（Ross 等，AISTATS 2011）  [Ross, 2011] | 数据集聚合式模仿学习，HOVER student 蒸馏的理论基础。 |
| AMP（Peng 等，SIGGRAPH 2021，arXiv:2104.02180）  [Peng et al., 2021] | 判别器学动作分布而非逐帧对齐，HUSKY 推进技能的方法。 |
| MuJoCo（Todorov 等，IROS 2012）  [Todorov et al., 2012] | 凸优化软接触物理引擎，本章 MJCF 建模与 equality constraint 的底层。 |
| MuJoCo Menagerie（DeepMind）  [Zakka et al., 2022] | 高质量 MJCF 模型库（Go2/G1/ANYmal 等），练习用机器人来源。 |

**阅读建议。**只读一个外部参考的话，读 HOVER 仓库——目前 Isaac Lab extension 模式最佳工程范例；用 mjlab 则读 HUSKY 仓库——它示范了如何用 mjlab 做复杂器具建模与多阶段训练。两个仓库 README 都含安装/训练/评估的完整命令。

<a id="sec-rlmc-diy-trouble"></a>
## 故障排查手册
| 症状 | 可能原因 | 排查步骤 | 相关节 |
|:---|:---|:---|:---|
| `register_mjlab_task` 后报 KeyError | task_id 拼错或注册模块未 import | `list-envs` 看已注册列表；查 import 路径与 `__init__.py` | [第 30.6 节](#sec-rlmc-diy-mjlab) |
| MJCF 编译报 undefined joint | actuator 引用不存在的关节 | 打印 MJCF 全部 joint name 对照 actuator 正则 | [第 30.6 节](#sec-rlmc-diy-mjlab) |
| Isaac Lab 报 prim not found | `prim_path` 漏 `{ENV_REGEX_NS}` | GUI 看 USD prim 树对照 | [第 30.7 节](#sec-rlmc-diy-isaac) |
| smoke 过但 zero agent 倒 | PD stiffness 不足或 init 不平衡 | 比重力矩 vs max PD；调 stiffness/init | Bug 2 |
| random reward 全零 | reward 引用错变量或返回错维度 | 逐项打印 reward；查返回 `[B]` | Bug 4 |
| 训练第 1 步 NaN | obs 有除零 | 逐项打印 obs；加 `clamp(min=1e-8)` | Bug 6 |
| 双框架 reward 差 $>30\%$ | 引擎接触模型差异 | 跑一致性脚本对比 zero base height | [第 30.8.4 节](#sec-rlmc-diy-pipe-dual) |
| 5k iter 后 reward 平坦 | reward 没和动作关联或探索不足 | 分项 reward；查 entropy；增 init_noise_std | Bug 4,5 |
| ONNX 后行为随机 | 观测归一化未 baked-in | 比 PyTorch vs ONNX 输出；查 normalizer | [第 30.8.6 节](#sec-rlmc-diy-pipe-train) |
| extension 安装后 import 失败 | `setup.py` 没配好或 AppLauncher 未先初始化 | 确认 `pip install -e .`；import 在 AppLauncher 之后 | [第 30.7 节](#sec-rlmc-diy-isaac) |

<a id="sec-rlmc-diy-versions"></a>
## 版本信息速查
| 组件 | 本章基于 | 备注 |
|:---|:---|:---|
| mjlab | arXiv:2601.22074 对应版本 | `EntityCfg`$\to$`register_mjlab_task`（私有 `_REGISTRY`）；CLI `uv run train/play` |
| Isaac Lab | 2.x 主线 | extension 模式；转换工具用位置参数；RL 入口 `scripts/.../rsl_rl/train.py` |
| UniLab | `unilabsim/UniLab`（commit `99936e08`） | 异构 CPU-sim/GPU-policy；`@registry.envcfg/env` 注册；后端 `mujoco-uni` 3.8.0 / `motrixsim-core` 0.8.2；CLI `train --algo --task --sim` |
| RSL-RL | 与所装 Isaac Lab/mjlab 匹配 | 本章 PPO 后端；旧字段名可能弃用 |
| HOVER | `NVlabs/HOVER`（ICRA 2025） | 锁定其 README 指定的 Isaac Lab/定制 rsl_rl 版本 |
| HUSKY | `TeleHuman/humanoid_skateboarding`（RSS 2026） | mjlab + RSL-RL；G1 23 可控 DoF |

> [!NOTE]
> **补充说明**
>
> 本章的三框架对照有明确的核对基线：UniLab 侧以源码 `unilabsim/UniLab`（commit `99936e08`）为准，mjlab 侧的注册接口以 1.4.0 的 `tasks/registry.py` 为准——注册函数是 `register_mjlab_task`（写入私有 `_REGISTRY`，传 cfg 对象而非 entry_point 字符串），不是更常见的 `register_task`。API、版本、命令与论文归属另以下列出处核对：mjlab（arXiv:2601.22074）、Isaac Lab 官方资产转换工具文档、HOVER（arXiv:2410.21229）、HUSKY（arXiv:2602.03205）、UniLab（arXiv:2605.30313）。框架迭代较快，落地时请以你所装版本的 `--help`、官方文档与仓库 README 为最终依据。
