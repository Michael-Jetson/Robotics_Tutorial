# 机器人学笔记（Robotics Tutorial）

[![License: CC BY-NC 4.0](https://img.shields.io/badge/License-CC%20BY--NC%204.0-lightgrey.svg)](https://creativecommons.org/licenses/by-nc/4.0/)

面向机器人学与具身智能方向的系统化多卷本教程兼学习笔记。全书以刚体几何、李群与李代数、概率状态估计、SLAM 与多源感知、运动规划、控制理论、机器人运动学与动力学为数理模型基石，连贯延伸至强化学习理论与机器人强化学习运动控制，并正持续向生成模型、三维视觉、机器人操作学习、具身导航与智能体各卷扩展。

> **版本说明：** 本仓库已于 2026-12-08 升级为全新重构的多卷本《机器人学笔记》（现行 7 卷 30 部 189 章，合订本共 4,663 页），提供在线 Markdown 阅读版与高清排版 PDF 下载。早期第一版 Markdown 教程已归档至 [`v1-markdown` 分支](https://github.com/Michael-Jetson/Robotics_Tutorial/tree/v1-markdown) 供查阅。

> **声明：** 本书在作者的知识框架、亲笔笔记与记号体系下，结合经典教材、公开课程与前沿论文编写，过程中使用 AI 辅助整理并经过多轮独立推导核查与文献回源复核，但仍难免存在疏漏。如在阅读中发现公式、概念、引用或表述错误，欢迎通过 [Issue](https://github.com/Michael-Jetson/Robotics_Tutorial/issues) 反馈指正。

- **作者：** Pengfei Guo（达妙科技 / DAMIAO Technology）
- **许可协议：** [CC BY-NC 4.0](LICENSE)（非商业性学习与科研自由使用，须保留署名，不授权商业用途）

---

## 一、在线阅读与 PDF 下载总览

- **全书前言与全局记号：** [**进入《前言与记号约定》**](volumes/前言与记号约定/README.md)（含前言、主要符号与记号约定、术语对照表、矩阵求导附录）
- **全书合订本 PDF（7 卷完整版，30 部 189 章，4,663 页）：** [**下载 `book.pdf`**](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/book.pdf)（或前往 **[Releases](https://github.com/Michael-Jetson/Robotics_Tutorial/releases)** 页面查看）

各分卷在线 Markdown 目录与独立分册 PDF 下载如下：

| 卷号 | 在线阅读入口（Markdown） | 涵盖各部与主要内容 | 规模 | 分册 PDF 下载 |
|:---:|---|---|:---:|:---:|
| 卷一 | [**《数学基础》**](volumes/数学基础/README.md) | 绪论；线性代数与矩阵论、常微分方程、凸优化、概率与贝叶斯推断、三维空间刚体运动、李群与李代数 | 2 部 7 章 | [`vol_math.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_math.pdf) |
| 卷二 | [**《状态估计》**](volumes/状态估计/README.md) | 概率推断与因子图地基；线性高斯滤波与平滑；非线性/非高斯四条路线；流形滤波（ESKF 与不变滤波）；批量优化与变分；参数估计；连续时间估计；高维估计 | 8 部 22 章 | [`vol_state_estimation.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_state_estimation.pdf) |
| 卷三 | [**《SLAM 与感知》**](volumes/SLAM与感知/README.md) | 相机/IMU/激光/雷达/事件相机模型、视觉与激光里程计、回环检测、多源融合定位；学习时代的 SLAM、高斯泼溅 SLAM 与开放世界空间感知 | 2 部 25 章 | [`vol_slam.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_slam.pdf) |
| 卷四 | [**《移动规划与决策》**](volumes/移动规划与决策/README.md) | 时空轨迹规划（Frenet、时空走廊与优化）、采样控制（路径积分与 MPPI）、不确定性规划与 POMDP、微分博弈、多机器人分布式协同 | 1 部 17 章 | [`vol_planning.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_planning.pdf) |
| 卷五 | [**《控制理论》**](volumes/控制理论/README.md) | 单变量经典控制；多变量状态空间理论；最优控制（变分法、极小值原理、动态规划与 HJB、LQR/LQG）；非线性与安全控制（Lyapunov、反步法、控制屏障函数、欠驱动与非完整系统）；模型预测控制（MPC）；数值最优控制与可达性（DDP/iLQR、HJ 可达性） | 6 部 32 章 | [`vol_control.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_control.pdf) |
| 卷六 | [**《机器人学基础》**](volumes/机器人学基础/README.md) | 运动学（位形空间、DH 与指数积正运动学、微分运动学与雅可比、解析与数值逆运动学、奇异与冗余、并联闭链）；刚体与浮动基/接触动力学；关节与操作空间控制、阻抗与力控、视觉伺服；轨迹优化与机器人 MPC；全身控制（WBC/TSID）；机械臂、足式、移动复合机器人专题及系统集成 | 9 部 50 章 | [`vol_robotics_foundations.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_robotics_foundations.pdf) |
| 卷七 | [**《强化学习运动控制》**](volumes/强化学习运动控制/README.md) | 强化学习理论（贝尔曼方程、值迭代与策略迭代、蒙特卡罗、随机近似、时序差分、函数近似、策略梯度与 Actor-Critic）；机器人强化学习运控实战（并行仿真环境、奖励与课程、Sim2Real、特权学习、运动模仿、四足/轮足/人形全身控制、移动操作与高动态任务） | 2 部 36 章 | [`vol_rl_motion.pdf`](https://github.com/Michael-Jetson/Robotics_Tutorial/releases/latest/download/vol_rl_motion.pdf) |

---

## 二、目录结构

```text
.
├── README.md                          # 全书总导航与 PDF 下载入口
├── LICENSE                            # CC BY-NC 4.0 许可协议
└── volumes/                           # 各卷在线阅读版 Markdown 与矢量/位图插图
    ├── 前言与记号约定/
    ├── 数学基础/
    ├── 状态估计/
    ├── SLAM与感知/
    ├── 移动规划与决策/
    ├── 控制理论/
    ├── 机器人学基础/
    └── 强化学习运动控制/
```

---

## 三、编写原则与记号特色

1. **独立自足，推导不跳步：** 达到各章学习目标所需的定义、定理、推导步骤与成立条件均在书内完整写出，参考文献仅用于标注学术出处，不以“详见某文献”替代正文解释。
2. **多视角整合：** 同一核心对象（如三维姿态表示、几何雅可比、刚体动力学、卡尔曼滤波）汇集传统与现代不同体系的讲法，写明各自的物理或几何意义、换算关系与共同底层结构。
3. **全书统一记号：**
   - **上下标三槽位：** 左上角标参考坐标系，右下角标标识符或有序系对（如 $\mathbf{T}_{ab}$），右上角仅放纯代数运算（$\top$、$-1$、幂次等）；
   - **流形与四元数：** 李群流形求导与增量更新以右扰动为主线，单位四元数取 Hamilton 约定（实部在前）；
   - **六维旋量排序：** 全书六维运动旋量、力旋量及 $\mathfrak{se}(3)$ 坐标一律采用**转动分量在前、线运动分量在后**（完整规则见[《主要符号与记号约定》](volumes/前言与记号约定/02_主要符号与记号约定.md)）。
