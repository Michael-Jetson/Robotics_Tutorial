<a id="ch-isam2"></a>
# 第 14 章　增量平滑与 Bayes 树（iSAM/iSAM2）

> 所属卷：[《状态估计》](README.md) · 批量优化与变分

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。若已能流畅作答，可只速读本章表格与速查卡；若卡住，正是本章要为你解决的。
>
> 1.  **MAP $=$ 加权最小二乘**：写出 SLAM 的 MAP 估计等价的加权非线性最小二乘问题，残差 $\mathbf{r}_k(\mathbf{x})=\mathbf{h}_k(\mathbf{x})-\mathbf{z}_k$ 的权重矩阵是什么？（忘了回 [第 1 章](01_状态估计作为概率推断.md)。）
>
> 2.  **高斯牛顿正规方程**：写出 $\mathbf{H}\,\delta\mathbf{x}=-\mathbf{g}$，$\mathbf{H}=\mathbf{J}^\top\boldsymbol{\Omega}\mathbf{J}$，并解释为何 $\mathbf{H}$ 是*近似* Hessian、它比真 Hessian 忽略了什么。
>
> 3.  **Schur 补与边缘化**：对一个含路标的图，消去（边缘化）一个变量在信息矩阵上是什么运算？它会带来什么副作用（提示：稀疏性）？
>
> 4.  **稀疏 Cholesky 与排序**：什么是 fill-in？为什么消元顺序影响 fill-in 的多少？COLAMD 想解决什么问题？
>
> 5.  **因子图语义**：画一个 $3$ 位姿 $+\,2$ 路标的因子图，标出变量节点与因子节点。在图上“消元一个路标”是什么操作？（忘了回 [第 1 章](01_状态估计作为概率推断.md) 的因子图小节。）
>
> *答案线索*：(1) 见 [第 2 章](02_批量最小二乘、递归与因子图.md) 的 [定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map)，权重 $=$ 噪声协方差之逆 $\boldsymbol{\Omega}=\boldsymbol{\Sigma}^{-1}$；(2) GN 丢掉了残差二阶项 $\sum_k r_k\nabla^2 r_k$，仅在残差小或近线性时可忽略；(3) Schur 补，会产生 fill-in（被消变量的邻居两两连边）；(4)(5) 见 [第 2 章](02_批量最小二乘、递归与因子图.md) 的 [定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)。答错 $\ge 2$ 题，建议先回 [第 2 章](02_批量最小二乘、递归与因子图.md)。

## 本章目标

学完本章，你应当能够：

1.  **说清**为何批量平滑到一定规模就无法实时，以及增量平滑“只更新受影响子集”的核心观察；

2.  **独立执行**从因子图到 Bayes 网再到 Bayes 树的变量消元，理解每个团的 frontal / separator 划分及其概率含义 $P(F_k\mid S_k)$；

3.  **说清** Bayes 树的团 $=$ 稀疏 Cholesky 的超节点 $=$ 弦图最大团这一核心等价，并由此把“哪些团受影响”读成稀疏回代的依赖链；

4.  **解释** iSAM2 的三个关键机制——findAffectedTop（局部性）、Fluid Relinearization（选择性重线性化）、Wildfire 回代（部分状态更新）——的数学依据；

5.  **推导**团内条件密度 $P(F\mid S)$ 到局部回代 $\delta_F=R_{FF}^{-1}(d_F-R_{FS}\delta_S)$，并由误差放大界理解 wildfire 阈值；

6.  **分析** iSAM2 每步复杂度——2D 位姿图 $O(\sqrt N)$、3D BA $O(N^{2/3})$——的量级来源（Lipton–Rose–Tarjan 嵌套剖分），及其“不依赖回环数”的边界；

7.  **区分** iSAM2 与 iSAM1、EKF-SLAM、滑窗 BA、批量 LM 的适用场景，并配置 GTSAM `ISAM2` 的关键参数；

8.  **诊断** iSAM2 的典型故障（不收敛、非叶边缘化报错、SmartFactor 冲突等）并应用正确修复。

### 本章知识导航

本章主线：*把全图批量 MAP 改写成“沿一棵概率树自底向上局部编辑 + 沿根向下野火回代”的增量算法*。一句话概括：**Bayes 树 $=$ 弦化因子图的团树 $+$ 按消元顺序有根化 $+$ 每团存条件密度 $P(F_k\mid S_k)$**，它本质等价于稀疏 Cholesky 因子 $\mathbf{R}$ 的超节点结构 [Kaess et al., 2012; Liu, 1990]；三个核心机制把批量变增量。结构如下：

![示意图](assets/fig_isam2_tree_wildfire.svg)

**推荐路径**：[第 14.1 节](#sec-isam-why)、[第 14.2 节](#sec-isam-fg2tree) 是任何读者的主干（建立“增量动机—消元—Bayes 树”三角）；[第 14.3 节](#sec-isam-equiv) 的“Bayes 树 $=$ 超节点”是*全章最重要的数学桥梁*，把概率结构与稀疏线代连接起来；[第 14.5 节](#sec-isam-algorithm)、[第 14.6 节](#sec-isam-fluid)、[第 14.7 节](#sec-isam-wildfire) 是 iSAM2 算法的三个关键机制；[第 14.8 节](#sec-isam-clique-algebra) 给团内回代的线性代数细节（可在掌握主干后回看）；[第 14.9 节](#sec-isam-marg)、[第 14.10 节](#sec-isam-gn) 处理边缘化与“iSAM2 不是 LM”这两处工程要害；[第 14.11 节](#sec-isam-complexity) 给复杂度界；[第 14.13 节](#sec-isam-gtsam)、[第 14.14 节](#sec-isam-compare)、[第 14.15 节](#sec-isam-pitfalls) 是工程实践与选型。带（进阶）标记的并行/连续时间扩展为选读。

### 前置知识桥接

[第 2 章](02_批量最小二乘、递归与因子图.md) 已建立本章的主要前置：SLAM 的 MAP $=$ 加权非线性最小二乘（[定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map)）、因子图的定义（[定义 2.1](02_批量最小二乘、递归与因子图.md#def-factor-graph)）、以及最关键的——**变量消元 $=$ 稀疏矩阵分解**（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）。本章正是把*消元产物的结构*提炼成一个可*增量编辑*的数据结构（Bayes 树），并据此设计只更新受影响子集的算法。[第 3 章](03_卡尔曼滤波与RTS平滑.md) 的卡尔曼/RTS 滤波在本章会被识别为 Bayes 树退化成链的特例；[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的高斯牛顿/LM 是本章每个团内求解所用的迭代内核，其稀疏性一节的消元与 fill-in 讨论亦与本章 [第 14.2 节](#sec-isam-fg2tree) 同讲一套机制，可互参。残差含位姿 $\mathbf{T}\in\mathrm{SE}(3)$ 时，状态更新用*右扰动* $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol{\xi})$、即 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 retraction $\boxplus$（本章统一记作 $\oplus$）；切空间增量 $\delta$ 始终在欧氏空间里加减。

### 如果跳过本章会怎样

- 在 [《SLAM与感知》第 37 章](../SLAM与感知/08_激光SLAM.md)、[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md) 的后端里，你会看到 LIO-SAM、Kimera-VIO 反复调用 `ISAM2::update()`，却不懂它为何*每帧只付局部代价*、为何回环后要*连跑多次空 update*——只能照抄参数而不会调试；

- 你会把 `relinearizeThreshold`、`wildfireThreshold` 当成只能盲调的参数，而不知道前者控制*模型准确度*、后者控制*回代完整度*，二者朝相反方向权衡精度与速度；

- 遇到 `marginalizeLeaves` 报“not leaves”、SmartFactor 触发 `InconsistentEliminationRequested` 时无从下手——这些都是 Bayes 树结构假设被破坏的征兆。

*表：本章阅读方式建议*

| 阅读方式 | 时间 | 适合谁 |
|:---|:---|:---|
| 精读（含全部推导与练习） | 5–7 小时 | 首次系统学习、要做 SLAM 后端 |
| 速读（跳过 [第 14.8 节](#sec-isam-clique-algebra) 线代细节与进阶节） | 2 小时 | 已懂因子图、想掌握 iSAM2 机制与调参 |
| 速查（只看小结的符号表 + 速查表） | 15 分钟 | 写代码时回来查参数/公式 |

> [!NOTE]
> **注**
>
> **本章记号与约定.** 因子图记 $G=(\mathcal{F},\Theta,\mathcal{E})$：$\mathcal{F}$ 为因子集、$\Theta=\{\theta_1,\dots\}$ 为变量（状态）集、$\mathcal{E}$ 为边 [Kaess et al., 2012]。沿用 [第 1 章](01_状态估计作为概率推断.md)，单个因子的信息（权重）矩阵记 $\boldsymbol{\Omega}=\boldsymbol{\Sigma}^{-1}$，全图信息矩阵记 $\boldsymbol{\Lambda}=\mathbf{J}^\top\boldsymbol{\Omega}\mathbf{J}$，平方根（上三角）因子记 $\mathbf{R}$，使 $\boldsymbol{\Lambda}=\mathbf{R}^\top\mathbf{R}$（Handbook [carlone2026handbook, 2026] 同取上三角；下三角 Cholesky $\mathbf{L}=\mathbf{R}^\top$）。 Bayes 树的团记 $C_k=F_k:S_k$，$F_k$ 为 frontal（前沿）变量、$S_k$ 为 separator（分隔）变量。 增量（线性化点处的切空间步长）记 $\delta$；对含位姿的变量，状态更新 $\Theta_j\leftarrow\Theta_j\oplus\delta_j$ 用右扰动 retraction（$\oplus=\boxplus$，见 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）；$\mathfrak{se}(3)$ 坐标排序 $\boldsymbol{\xi}=[\boldsymbol{\phi};\boldsymbol{\rho}]$（转动在前，与 GTSAM `Pose3` 的切空间同序）。 $\mathrm{Exp}/\mathrm{Log}$、$\mathrm{Ad}$ 沿用 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md)。

<a id="sec-isam-why"></a>
## 为什么必须增量：批量平滑的计算瓶颈
**每帧重算整图，实时性迟早不保。** [第 1 章](01_状态估计作为概率推断.md) 把 SLAM 的 MAP 求解归结为一个因子图上的加权非线性最小二乘，标准解法是*批量*（batch）：每收到新一帧，把新因子追加进 $\mathcal{F}$，再对*整张图*重做一次高斯牛顿（GN）或列文伯格–马夸尔特（LM）。这条路线每步的代价取决于信息矩阵 $\boldsymbol{\Lambda}=\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}$ 的稀疏 Cholesky 分解 [Dellaert et al., 2006]：

- **稠密上界** $O(N^3)$，$N$ 为状态维度。对 KITTI 一段 $4500$ 帧的位姿图（$N\approx 2.7\times10^4$），单次稠密 Cholesky 在桌面 CPU 上已是秒级。

- **稀疏上界**：2D 位姿图 $O(N^{3/2})$，3D BA $O(N^2)$——来自嵌套剖分排序（[第 14.11 节](#sec-isam-complexity)）。

- **实时要求**：LiDAR SLAM 约 $10$ Hz、VIO 约 $30$–$100$ Hz，每帧预算 $10$–$100$ ms。纯批量到 $N\sim10^4$ 后就难以为继。

**不用增量，纯批量会怎样。** 考虑一个自动驾驶场景：$4500$ 帧序列、每帧一个 $6$-DoF 位姿，$N=2.7\times10^4$。在 COLAMD 排序下批量 Cholesky 约需 $O(N^{3/2})\approx 4.6\times10^6$ 次浮点运算，桌面 CPU（约 $10$ GFLOPS）约 $0.5$ ms/帧——看似可行。但一旦加入 $5000$ 个 $3$-DoF 路标，$N$ 跳到 $4.2\times10^4$，Hessian 从位姿图的带状结构变成 BA 的箭头（arrow-head）结构，即便先做 Schur 消元路标，仍需 $O(N_{\text{pose}}^2\,N_{\text{lm}})\approx 10^{11}$ 量级运算[^1]。此时若改用增量——每步只消元受影响的约 $50$ 个团——可省下 $3$–$4$ 个数量级。

**核心观察：变化是局部的。** 增量式平滑（incremental smoothing）的目标是：新来一批因子 $\mathcal{F}_{\text{new}}$ 时，*只更新受影响的变量子集*，而不是重算整图。关键观察是：在位姿图中，新的里程计因子 $f(\mathbf{x}_{k-1},\mathbf{x}_k)$ *局部地*耦合两个相邻变量；即便出现回环因子 $f(\mathbf{x}_k,\mathbf{x}_m)$（$m\ll k$），受影响的也只是“从 $\mathbf{x}_k$ 与 $\mathbf{x}_m$ 各自到它们最低公共祖先（LCA）的那条路径上的团”。如果数据结构能*天然编码*这种“变化局部性”，算法每帧就能做到期望 $O(\sqrt N)$。这正是 Bayes 树的设计目的。

> [!TIP]
> **洞见：增量平滑的本质**
>
> 增量平滑的核心不是“更快地做同一件事”，而是**利用概率图结构天然编码的条件独立性**。在 Bayes 树中，*给定 separator 变量的值，子树与图的其余部分条件独立*（[第 14.2 节](#sec-isam-fg2tree)）。新因子只打破*局部*的条件独立关系——这种“破坏的局部性”正是 $O(\sqrt N)$ 复杂度的来源。

**对比 EKF-SLAM。** EKF 把所有路标纳入一个*稠密*协方差 $\boldsymbol{\Sigma}\in\mathbb{R}^{N\times N}$，每步 $O(N^2)$；而且一次线性化*不可撤销*，长期漂移无解（这两条正是 [第 8.8 节](08_集合表示：EnKF族与四路线选型.md#sec-filter-vs-opt) 列出的“EKF-SLAM 四条局限”里的第二、三条）。iSAM2 则既保留全图（可再线性化、即“平滑”），又只付局部代价——两全其美。下表给出从 EKF 的“全耦合”到 iSAM2 的“局部编辑”这条对条件独立结构逐步开发的脉络 [Smith et al., 1990; Dellaert et al., 2006; Kaess et al., 2008; Kaess et al., 2010; Kaess et al., 2012]。

<a id="tab-isam-history"></a>

*表 14.2：从 EKF 到 iSAM2 的历史演进*

| 年份 | 工作 | 核心贡献 | 局限 |
|:--:|:---|:---|:---|
| 1986 | Smith–Self–Cheeseman [Smith et al., 1990] | EKF-SLAM：首次把 SLAM 形式化为状态估计 | $O(N^2)$ 稠密协方差 |
| 2004/06 | Dellaert(–Kaess) [Dellaert et al., 2006] | SqrtSAM：稀疏 $\mathbf{R}$ 因子直接解；$=$ 因子图上的变量消元 | 仍需批量，每帧 $O(N^{3/2})$ |
| 2008 | Kaess 等 [Kaess et al., 2008] | **iSAM1**：Givens 旋转增量更新 $\mathbf{R}$ | 周期性批量尖峰 |
| 2010 | Kaess 等 [Kaess et al., 2010] | **Bayes 树**：消元产物的概率数据结构 | 纯理论，尚未完整算法化 |
| 2012 | Kaess 等 [Kaess et al., 2012] | **iSAM2**：Bayes 树 $+$ fluid relin $+$ wildfire | 当前工业标准 |
| 2017 | Dellaert–Kaess [Dellaert et al., 2017] | 统一因子图范式综述 | 教材，非新算法 |

> [!WARNING]
> **练习**
>
> 1.  对一个 $N$ 维状态，写出稠密 Cholesky 与回代各自的浮点运算量级，解释为什么“批量每帧重算”随 $N$ 增长不可持续。
>
> 2.  直观论证：纯里程计（无回环）的位姿图，新因子 $f(\mathbf{x}_{k-1},\mathbf{x}_k)$ 只耦合相邻两帧。它在因子图上“波及”的范围有多大？
>
> 3.  EKF-SLAM 的协方差为何随时间变稠密？（提示：回环把远处变量也耦合起来。）这给“可撤销的再线性化”带来什么困难？

<a id="sec-isam-fg2tree"></a>
## 从因子图到 Bayes 网再到 Bayes 树
本节把 [第 2 章](02_批量最小二乘、递归与因子图.md) 的“变量消元 $=$ 稀疏分解”（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）推进一步：消元的*产物*是一个有向图（Bayes 网），它的弦性允许把变量打包成团，组织成一棵有根树——Bayes 树。

先回答一个自然的疑问：为什么要绕道图模型，而不像 iSAM1 那样直接在*矩阵*层面做增量？iSAM1 已证明矩阵层面可行——用 Givens 旋转直接增量更新 $\mathbf{R}$ 因子（[表 14.2](#tab-isam-history)）；但它卡在*非线性*上：矩阵分解作用的是线性系统，而在“增量更新矩阵因子”的框架里，很难不重分解整个矩阵就完成*增量重线性化* [Kaess et al., 2012]——这正是 iSAM1 需要周期性批量重算的原因。Bayes 树就是为越过这道坎而引入的图模型：它把消元产物按概率结构组织成树，使“哪些部分需要重线性化、哪些可以原样保留”变成树上可以局部回答的问题。

<a id="sec-isam-elimination"></a>
### 联合分布与变量消元
因子图 $G=(\mathcal{F},\Theta,\mathcal{E})$ 上的（未归一化）联合分布为 [Kaess et al., 2012]

<a id="eq-isam-joint"></a>

$$
f(\Theta)=\prod_i f_i(\Theta_i),\qquad \Theta^\ast=\arg\max_\Theta f(\Theta), \tag{14.1}
$$

其中 $\Theta_i\subseteq\Theta$ 是第 $i$ 个因子涉及的变量子集（与 [第 2 章](02_批量最小二乘、递归与因子图.md) 的 [式 (2.20)](02_批量最小二乘、递归与因子图.md#eq-fg-product) 一致）。高斯因子 $f_i(\Theta_i)\propto\exp\!\big(-\tfrac12\|\mathbf{h}_i(\Theta_i)-\mathbf{z}_i\|^2_{\boldsymbol{\Sigma}_i}\big)$，在当前线性化点处线性化后化为 $\arg\min_\delta\|\mathbf{A}\delta-\mathbf{b}\|^2$，其中白化因子 $\boldsymbol{\Sigma}_i^{-1/2}$ 已吸入 $\mathbf{A}$ 的行块。

*变量消元*按给定的消元顺序 $\pi$ 逐个消去变量 $\theta_j$，每消一个就向 Bayes 网追加一条条件密度，同时在图上留下一个新因子（其作用域是 $\theta_j$ 的邻居除去 $\theta_j$，即*分隔集* $S_j$）：

<a id="algo-eliminate"></a>

> [!NOTE]
> **算法 14.1：变量消元（符号版，Kaess 2012 Alg. 2 [Kaess et al., 2012]）**
>
> 1.  收集邻居因子 $\mathrm{adj}=\{f_i\in G:\theta_j\in\mathrm{scope}(f_i)\}$，并令分隔集 $S_j=\big(\bigcup_{f_i\in\mathrm{adj}}\mathrm{scope}(f_i)\big)\setminus\{\theta_j\}$；
>
> 2.  构造联合（未归一化）密度 $f_{\text{joint}}(\theta_j,S_j)=\prod_{f_i\in\mathrm{adj}}f_i$；
>
> 3.  链式分解 $f_{\text{joint}}=P(\theta_j\mid S_j)\,f_{\text{new}}(S_j)$；
>
> 4.  更新图 $G.\mathcal{F}\leftarrow(G.\mathcal{F}\setminus\mathrm{adj})\cup\{f_{\text{new}}\}$，并把 $P(\theta_j\mid S_j)$ 追加到 Bayes 网。

**高斯情形的一步消元（核心推导）。** 设 $\mathbf{A}_j=[\,\mathbf{a}\mid\mathbf{A}_S\,]$ 是所有含 $\delta_j$ 的因子 Jacobian 拼成的列块（$\mathbf{a}$ 对应被消变量 $\delta_j$，$\mathbf{A}_S$ 对应分隔变量 $\mathbf{s}_j$），则 [Kaess et al., 2012]

<a id="eq-isam-fjoint"></a>

$$
f_{\text{joint}}(\delta_j,\mathbf{s}_j)\propto\exp\!\Big(-\tfrac12\big\|\mathbf{a}\,\delta_j+\mathbf{A}_S\,\mathbf{s}_j-\mathbf{b}\big\|^2\Big). \tag{14.2}
$$

对 $\mathbf{a}$ 做一步 Gram–Schmidt（等价于对该列做 QR），可把 $\delta_j$ 从余项中“投影掉”。记伪逆 $\mathbf{a}^\dagger=(\mathbf{a}^\top\mathbf{a})^{-1}\mathbf{a}^\top$，并令

<a id="eq-isam-rd"></a>

$$
\mathbf{r}\triangleq\mathbf{a}^\dagger\mathbf{A}_S,\qquad d\triangleq\mathbf{a}^\dagger\mathbf{b},\qquad R_{jj}\triangleq\|\mathbf{a}\|, \tag{14.3}
$$

则联合密度精确分解为条件密度乘以余因子：

<a id="eq-isam-cond"></a>
<a id="eq-isam-fnew"></a>

$$
\begin{align*}
P(\delta_j\mid\mathbf{s}_j)&\propto\exp\!\Big(-\tfrac12\,\|\mathbf{a}\|^2\big(\delta_j+\mathbf{r}\,\mathbf{s}_j-d\big)^2\Big), \tag{14.4} \\
f_{\text{new}}(\mathbf{s}_j)&\propto\exp\!\Big(-\tfrac12\,\|\mathbf{A}'\mathbf{s}_j-\mathbf{b}'\|^2\Big),\quad
  \mathbf{A}'\triangleq\mathbf{A}_S-\mathbf{a}\,\mathbf{r},\;\; \mathbf{b}'\triangleq\mathbf{b}-\mathbf{a}\,d. \tag{14.5}
\end{align*}
$$

> [!NOTE]
> **推导：[式 (14.4)](#eq-isam-cond)、[式 (14.5)](#eq-isam-fnew) 的配方**
>
> 把 [式 (14.2)](#eq-isam-fjoint) 中的二次型按 $\delta_j$ 配方。记 $\mathbf{u}\triangleq\mathbf{A}_S\mathbf{s}_j-\mathbf{b}$，则被平方项是 $\mathbf{a}\,\delta_j+\mathbf{u}$。把 $\mathbf{u}$ 沿 $\mathbf{a}$ 方向与正交方向分解：$\mathbf{u}=\mathbf{u}_\parallel+\mathbf{u}_\perp$，其中 $\mathbf{u}_\parallel=\mathbf{a}\,(\mathbf{a}^\dagger\mathbf{u})$。由勾股关系（$\mathbf{a}\,\delta_j+\mathbf{u}_\parallel\perp\mathbf{u}_\perp$）：
>
>
> $$
> \|\mathbf{a}\,\delta_j+\mathbf{u}\|^2=\underbrace{\|\mathbf{a}\,\delta_j+\mathbf{u}_\parallel\|^2}_{\text{含 }\delta_j}+\underbrace{\|\mathbf{u}_\perp\|^2}_{\text{不含 }\delta_j}.
> $$
>
>
> 第一项 $=\|\mathbf{a}\|^2\big(\delta_j+\mathbf{a}^\dagger\mathbf{u}\big)^2=\|\mathbf{a}\|^2(\delta_j+\mathbf{r}\,\mathbf{s}_j-d)^2$（代入 $\mathbf{a}^\dagger\mathbf{u}=\mathbf{r}\,\mathbf{s}_j-d$），即 [式 (14.4)](#eq-isam-cond)。第二项 $\mathbf{u}_\perp=\mathbf{u}-\mathbf{a}\,\mathbf{a}^\dagger\mathbf{u}=(\mathbf{I}-\mathbf{a}\mathbf{a}^\dagger)(\mathbf{A}_S\mathbf{s}_j-\mathbf{b})$，化简即 $\mathbf{A}'\mathbf{s}_j-\mathbf{b}'$（其投影分量 $\mathbf{a}\mathbf{a}^\dagger\mathbf{A}_S=\mathbf{a}\,\mathbf{r}$、$\mathbf{a}\mathbf{a}^\dagger\mathbf{b}=\mathbf{a}\,d$），即 [式 (14.5)](#eq-isam-fnew)。$\square$

0040END 中的 $(\mathbf{r},d)$ 恰是稀疏 QR 把 $\mathbf{A}$ 化为上三角 $\mathbf{R}$ 时*新增的那一行*：$R_{jj}=\|\mathbf{a}\|$ 是对角元，$\mathbf{r}$ 是该行的非对角元，$d$ 是对应的右端项。这就是 [定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)（变量消元 $=$ 稀疏分解）在概率层面的现身——**消元一个变量 $=$ 给 $\mathbf{R}$ 添一行**。

> [!CAUTION]
> **陷阱：概念误区：只保留条件密度的“均值关系”，丢掉信息尺度**
>
> [式 (14.4)](#eq-isam-cond) 括号内的 $\delta_j+\mathbf{r}\,\mathbf{s}_j-d$ 只描述*均值*关系（条件期望 $\mathbb{E}[\delta_j\mid\mathbf{s}_j]=d-\mathbf{r}\,\mathbf{s}_j$），**它不能代表完整的条件密度**。前置因子 $R_{jj}=\|\mathbf{a}\|$ 决定了条件方差（$\mathrm{Var}=R_{jj}^{-2}$），是信息尺度，绝不能从公式里省掉。把 Bayes 网/Bayes 树的每条边只记成“均值关系”是常见错误——回代时数值会失尺度。

<a id="sec-isam-chordal"></a>
### 弦性、团分解与 Bayes 树的定义
消元的全部产物组成一个*有向无环图*（DAG）：每个节点 $\theta_j$ 存储 $P(\theta_j\mid S_j)$，边由 $\theta_j$ 指向其分隔变量。这个 DAG 是一个 *Bayes 网*。Kaess 等 [Kaess et al., 2012] 证明它对应的无向图是**弦图**（chordal graph，每个长度 $\ge 4$ 的环都有弦）——这是消元（完美消元序列）的必然结果。弦图的所有*最大团*可用最大基数搜索（MCS [Tarjan et al., 1984]）以*反消元顺序*发现，并组织成团树（clique tree）。把团树按消元顺序*有根化*，就得到 Bayes 树。

<a id="def-bayes-tree"></a>

> [!TIP]
> **定义 14.1：Bayes 树 [Kaess et al., 2010; Kaess et al., 2012]**
>
> Bayes 树是一棵**有向树**，其节点是底层弦图 Bayes 网的*团* $C_k$。每个团存储一个条件密度 $P(F_k\mid S_k)$，其中
>
> - **分隔变量** $S_k=C_k\cap\Pi_k$（$\Pi_k$ 为父团的变量集）；
>
> - **前沿变量** $F_k=C_k\setminus S_k$。
>
> 记作 $C_k=F_k:S_k$。根团 $C_r$ 的 $S_r=\varnothing$（无父团）。

由 [定义 14.1](#def-bayes-tree)，联合分布精确分解为各团条件密度之积 [Kaess et al., 2012]：

<a id="eq-bayes-tree-factor"></a>

$$
\boxed{\;P(\Theta)=\prod_k P(F_k\mid S_k)\;} \tag{14.6}
$$

<a id="algo-build-tree"></a>

> [!NOTE]
> **算法 14.2：Bayes 树构造（Kaess 2012 Alg. 3 [Kaess et al., 2012]）**
>
> 输入：因子图 $G$ 与消元顺序 $\pi$（由 COLAMD/METIS 给定，见 [第 14.11 节](#sec-isam-complexity)）。
>
> 1.  **符号消元**：按 $\pi$ 对 $G$ 执行 [算法 14.1](#algo-eliminate)，得到所有条件密度 $P(\theta_j\mid S_j)$；
>
> 2.  **反序扫描**（按消元顺序的逆序）逐个 $P(\theta_j\mid S_j)$：
>
>     - 若 $S_j=\varnothing$：新开一个根团 $F_r\ni\theta_j$；
>
>     - 否则：找父团 $C_p$（其前沿含 $S_j$ 中*最先被消去*的变量）；若 $F_p\cup S_p=S_j$ 则把 $\theta_j$ 并入 $C_p$，否则新建子团 $C'=(\theta_j:S_j)$ 挂在 $C_p$ 下；
>
> 3.  **输出**：一棵有根有向树，每团存 $[F_k,\,S_k,\,P(F_k\mid S_k)\text{（}\mathbf{R}\text{ 块）}]$ 与子节点指针。

> [!TIP]
> **洞见：Bayes 树构造 $=$ 超节点检测**
>
> [算法 14.2](#algo-build-tree) 第 2 步的“并入还是新建”本质上是**超节点（supernode）检测**：把*连续消元且共享同一分隔集*的变量打包成一个稠密块。这不只是概率图技巧——它正是 CHOLMOD、PaStiX、MUMPS 等稀疏矩阵库为利用 Level-3 BLAS 而做的标准加速（[第 14.3 节](#sec-isam-equiv) 完整展开这条等价）。

<a id="sec-isam-example5"></a>
### 一个完整的小例子：5 变量位姿图
下图是一个 $3$ 位姿 $+\,2$ 路标 $+\,1$ 先验的因子图（实心为变量、空心方块为因子）：

![示意图](assets/fig_pose_graph_example.svg)

共 $6$ 个因子：$f(x_1)$、$f(x_1,x_2)$、$f(x_2,x_3)$、$f(l_1,x_1)$、$f(l_1,x_2)$、$f(l_2,x_3)$。取消元顺序 $l_1,l_2,x_1,x_2,x_3$（先消路标再消位姿，典型 BA 顺序），逐步执行 [算法 14.1](#algo-eliminate)：

1.  消 $l_1$：吸收 $f(l_1,x_1),f(l_1,x_2)$，产出 $P(l_1\mid x_1,x_2)$ $+$ 新因子 $f'(x_1,x_2)$；

2.  消 $l_2$：产出 $P(l_2\mid x_3)$ $+$ $f'(x_3)$；

3.  消 $x_1$：吸收 $f(x_1),f(x_1,x_2),f'(x_1,x_2)$，产出 $P(x_1\mid x_2)$ $+$ $f''(x_2)$；

4.  消 $x_2$：产出 $P(x_2\mid x_3)$ $+$ $f''(x_3)$；

5.  消 $x_3$：产出 $P(x_3)$（根，无分隔）。

再按 [算法 14.2](#algo-build-tree) 的反序扫描（消元序的逆序 $x_3,x_2,x_1,l_2,l_1$）把这五个条件密度组织成团：$P(x_3)$ 分隔集为空，新开根团 $\{x_3\}$；$P(x_2\mid x_3)$ 的 $S=\{x_3\}$ 恰等于根团此刻的全部变量，故 $x_2$ *并入*根团得 $\{x_2,x_3\}$；$P(x_1\mid x_2)$ 的 $S=\{x_2\}$ 不等于根团全集，*新建*子团 $\{x_1:x_2\}$；$P(l_2\mid x_3)$ 同理新建 $\{l_2:x_3\}$；$P(l_1\mid x_1,x_2)$ 的 $S=\{x_1,x_2\}$ 恰等于子团 $\{x_1:x_2\}$ 的前沿并分隔集，故 $l_1$ *并入*该团得 $\{l_1,x_1:x_2\}$。有根化后即得 Bayes 树：

![示意图](assets/fig_bayes_tree_example.svg)

读法：$F:S$ 即“前沿 $:$ 分隔”。根团 $C_r=\{x_2,x_3\}$ 是*最后消去*的变量、携带全图回传的所有信息；叶团 $C_1,C_2$ 的前沿是*最先消去*的变量、只与局部邻居耦合。这就是“根最全局、叶最局部”的由来——也正是“回环会传到根（全局耦合）、里程计更新只到叶附近（局部耦合）”的结构根据。

**添加回环因子 $f(x_1,x_3)$。** $x_1$ 与 $x_3$ 各自到根的路径并集 $=$ 左团 $+$ 根（即整棵左支）。按 [第 14.5 节](#sec-isam-algorithm) 的流程：(i) 剥离左团与根，得到一个“top”子因子图，外加新回环因子；右团 $\{l_2\mid x_3\}$ 暂成 *orphan*（孤儿，携带缓存的边缘因子）；(ii) 对 top 重新消元（含重排序），形成新子树；(iii) 把 orphan 挂回。新根变为 $\{x_1,x_2,x_3\}$，左孩子 $\{l_1\mid x_1,x_2\}$，右孩子（orphan）$\{l_2\mid x_3\}$（参见 Kaess 2012 Fig. 6 [Kaess et al., 2012]）。

> [!WARNING]
> **练习**
>
> 1.  对上面的 $5$ 变量图，改用消元顺序 $x_3,x_2,x_1,l_2,l_1$ 重做一遍，画出新的 Bayes 树。根团变成什么？说明“消元顺序自由 $\Rightarrow$ 同一图可有多棵 Bayes 树”。
>
> 2.  验证 [式 (14.5)](#eq-isam-fnew) 的 $\mathbf{A}'=\mathbf{A}_S-\mathbf{a}\,\mathbf{r}$ 与 Schur 补 $\boldsymbol{\Lambda}_{SS}-\boldsymbol{\Lambda}_{Sj}\boldsymbol{\Lambda}_{jj}^{-1}\boldsymbol{\Lambda}_{jS}$ 在信息形式下一致（提示：$\boldsymbol{\Lambda}=\mathbf{A}^\top\mathbf{A}$）。
>
> 3.  在该图上消去 $l_1$ 后，$x_1$ 与 $x_2$ 之间会多出一条边吗？这条 fill-in 边的概率含义是什么？

<a id="sec-isam-equiv"></a>
## Bayes 树与稀疏 Cholesky 的等价
本节建立全章的数学桥梁。[第 1 章](01_状态估计作为概率推断.md) 已说明“消元 $=$ Schur 补 $=$ 稀疏分解”；本节把消元产物的*结构*与 Cholesky 因子 $\mathbf{R}$ 的*稀疏模式*逐一对应，从而把概率语言（团、分隔、条件独立）翻译成线代语言（超节点、依赖链、回代）。

<a id="sec-isam-etree"></a>
### 消元树与超节点

<a id="def-elim-tree"></a>

> [!TIP]
> **定义 14.2：消元树（elimination tree [Liu, 1990; Davis, 2006]）**
>
> 对 Cholesky 因子 $\mathbf{L}$（$\boldsymbol{\Lambda}=\mathbf{L}\mathbf{L}^\top$，等价上三角 $\mathbf{R}=\mathbf{L}^\top$），节点 $i$ 的父定义为第一个在 $i$ 列以下出现非零元的行：
>
>
> <a id="eq-elim-tree-parent"></a>
>
> $$
> \mathrm{parent}(i)=\min\{\,j>i:L_{ji}\neq 0\,\}. \tag{14.7}
> $$
>

<a id="thm-liu"></a>

> [!WARNING]
> **定理 14.1：消元树的祖先刻画（Liu 1990, Thm. 2.4 [Liu, 1990]）**
>
> 忽略数值偶然相消，$L_{ji}\neq 0$ 蕴含 $j$ 在 $i$ 于消元树 $\mathcal{T}(\boldsymbol{\Lambda})$ 中的祖先路径上。等价地，$\mathcal{T}(\boldsymbol{\Lambda})$ 是填充图 $G^+(\boldsymbol{\Lambda})$ 的生成树，亦即有向图 $G(\mathbf{L}^\top)$ 的*传递约简*（transitive reduction）。

> [!CAUTION]
> **陷阱：概念误区：把“祖先关系”等同于“每个 Cholesky 非零元”**
>
> [定理 14.1](#thm-liu) 是*单向*的：$L_{ji}\neq 0\Rightarrow j$ 是 $i$ 的祖先；**反过来不成立**——祖先关系描述的是*传递依赖/可达性*，并不要求每个祖先位置都出现一个直接非零元。换言之，非零元给出*直接依赖*，沿这些直接依赖向上求闭包才得到*祖先关系*。把二者混为一谈，会高估 $\mathbf{R}$ 的非零数（fill-in）。

<a id="def-supernode"></a>

> [!TIP]
> **定义 14.3：超节点 [Davis, 2006]**
>
> $\mathbf{L}$ 的超节点是一段连续的列 $\{i_s,\dots,i_{s+t-1}\}$，它们具有*相同*（在“higher adjacency”意义下）的非零结构，并在消元树中构成一条链。

<a id="thm-supernode-equiv"></a>

> [!WARNING]
> **定理 14.2：Bayes 树团 $=$ 超节点 $=$ 弦图最大团 [Pothen et al., 1990; Kaess et al., 2012]**
>
> 对同一消元顺序，三者一一对应：
>
>
> <a id="eq-supernode-equiv"></a>
>
> $$
> \text{$\mathbf{L}$ 的超节点}\;\Longleftrightarrow\;\text{$G^+(\boldsymbol{\Lambda})$ 的最大团}\;\Longleftrightarrow\;\text{Bayes 树团 }C_k. \tag{14.8}
> $$
>

<a id="sec-isam-three-equiv"></a>
### 三条教学用等价陈述
[定理 14.2](#thm-supernode-equiv) 落到 iSAM2 的三处使用上，可读成三句话：

1.  **结构等价**：Bayes 树的团 $=$ Cholesky 超节点（$=$ 弦图最大团）；

2.  **依赖等价**：Bayes 树的祖先关系 $=$ 稀疏回代的传递依赖——$R_{ij}\neq 0$ 给出*直接*依赖，沿其向上闭包得*祖先*依赖；

3.  **算法等价**：Bayes 树的野火（wildfire）回代路径 $=$ 稀疏回代 $\mathbf{R}\,\delta=\mathbf{d}$ 的依赖链。

**$\mathbf{R}$ 的行结构递推（即 $\mathbf{L}$ 的列结构；见 Gilbert 的综述 [Gilbert, 1994]，另见 Gilbert–Ng–Peyton 1994 的行/列计数算法）。** $\mathbf{R}$ 第 $i$ 行（也就是 $\mathbf{L}=\mathbf{R}^\top$ 的第 $i$ 列）的非零模式有两个来源：$\boldsymbol{\Lambda}$ 第 $i$ 行自身在对角线及其右侧的非零元，以及更早消元的行传过来的 fill-in。逐行递推：

<a id="eq-row-struct"></a>

$$
\mathrm{struct}(R_{i,:})=\Big(\mathrm{struct}(\boldsymbol{\Lambda}_{i,:})\cup\bigcup_{k:\,L_{ik}\neq 0,\,k<i}\mathrm{struct}(R_{k,:})\Big)\cap\{j:j\ge i\}. \tag{14.9}
$$

所得的非零列都落在消元树上 $i$ 的祖先之中（[定理 14.1](#thm-liu)）。若漏掉第一项、只从 $\{i\}$ 出发，没有更早贡献的行就只剩对角元，原矩阵里已有的耦合全会丢掉：三节点链的 $\boldsymbol{\Lambda}$ 三对角，$R_{01}\neq0$，但第 $0$ 行没有 $k<0$ 可并。 下标次序要留意：$\mathbf{L}=\mathbf{R}^\top$ 是*下*三角，非零元只出现在行指标不小于列指标的位置，所以“第 $i$ 行里列号 $k<i$ 的非零元”写作 $L_{ik}$。若写成 $L_{ki}$（第 $k$ 行第 $i$ 列）再要求 $k<i$，那是在下三角的零区上取条件，满足者一个也没有，并集恒空、递推退化成只剩 $\boldsymbol{\Lambda}$ 自身的非零模式，fill-in 的传播就整个消失了。

应用到 Bayes 树：$\mathbf{R}$ 中 $F_k$ 行块的非零列集合恰是本团的 $F_k\cup S_k$（团条件 $P(F_k\mid S_k)$ 只含这些变量），它是*从团 $C_k$ 到根的路径上的变量集合*的子集；沿 separator 一层层向上求闭包，才得到整条根路径，即祖先依赖（这与上面误区框说的“非零元给直接依赖、闭包给祖先关系”是同一件事）。这正是“受影响团 $=$ 根路径”这一局部性结论的线代来源。

> [!TIP]
> **洞见：等价性的三重解读**
>
> 理解“Bayes 树 $=$ 超节点 $=$ 弦图团”是掌握 iSAM2 的关键，可从三个方向看：
>
> - **概率角度**：每团存 $P(F_k\mid S_k)$，联合 $=$ 各团之积（[式 (14.6)](#eq-bayes-tree-factor)）。故*给定 separator $S_k$，前沿 $F_k$ 与树中非后代节点条件独立*——这是局部更新的概率根基。
>
> - **线性代数角度**：$\mathbf{R}$ 的每个超节点是一组共享非零行结构的列。回代 $\mathbf{R}\,\delta=\mathbf{d}$ 时，超节点*内部*用稠密 Level-3 BLAS（如 `dtrsv`/`dgemm`），超节点*之间*只传 separator 分量——这正是 wildfire 在矩阵层面的实现。
>
> - **图论角度**：弦图的完美消元序列保证不产生“意外”新边（fill-in 只落在已有边的传递闭包内）；MCS 在 $O(N+M)$ 内发现全部最大团并按反消元顺序组织成团树。Bayes 树就是这棵团树的有根版本。

> [!TIP]
> **洞见：跨领域类比：Bayes 树之于推断，如 B$+$ 树之于数据库（边界声明）**
>
> B$+$ 树把有序数据组织成“叶存数据、内部节点存索引”的结构，使插入/删除/查找都 $O(\log N)$。Bayes 树把联合分布组织成“叶存局部信息、根存全局耦合”的结构，使增量更新只需沿受影响路径操作。共同哲学是**把全局结构分层编码，使局部操作不必触碰全体**。*类比的边界*：B$+$ 树是平衡树，更新路径恒为 $O(\log N)$；Bayes 树的更新路径长度取决于*图的拓扑*——位姿图约 $O(\sqrt N)$（平面分隔符），BA 约 $O(N^{2/3})$，最坏（全连通回环）退化为整棵树。

> [!WARNING]
> **练习**
>
> 1.  对一条 $5$ 节点链 $x_0-x_1-x_2-x_3-x_4$（仅相邻里程计），写出消元树，验证它退化为一条链。
>
> 2.  在上链加一条回环 $f(x_0,x_4)$，重画消元树，用 [式 (14.9)](#eq-row-struct) 找出 $\mathbf{R}$ 各行非零模式，标出哪些是 fill-in。
>
> 3.  用 [定理 14.1](#thm-liu) 的“单向性”说明：为什么不能仅凭“$j$ 是 $i$ 的祖先”就断言 $L_{ji}\neq 0$。

<a id="sec-isam-properties"></a>
## Bayes 树的关键性质
[定义 14.1](#def-bayes-tree) 的结构带来五条性质，它们正是 iSAM2 三个关键机制的依据。

<a id="tab-bayes-tree-prop"></a>

*表 14.3：Bayes 树的关键性质*

| 性质 | 陈述 | 用途 |
|:---|:---|:---|
| **局部性** | 新因子 $f(\mathbf{x}_a,\mathbf{x}_b)$ 只影响从 $C(\mathbf{x}_a),C(\mathbf{x}_b)$ 到其*最低公共祖先*（LCA）路径上的所有团 | findAffectedTop 的根据（[第 14.5 节](#sec-isam-algorithm)） |
| **可分离性** | 任何子树在给定其 separator 后与树的其余部分条件独立 | 并行消元、分布式 SLAM（[第 14.16 节](#sec-isam-parallel)） |
| **增量可编辑** | 拆开受影响路径 $\to$ 产生 orphan 子树（带缓存边缘因子）$\to$ 重新消元 top $\to$ 挂回 orphan | removeTop $+$ graft 的依据 |
| **叶剪枝 $=$ 精确边缘化** | 叶团前沿的信息已*完全向上传递*给父团 separator，直接删叶 $=$ 零误差边缘化 | `marginalizeLeaves`、固定延迟平滑（[第 14.9 节](#sec-isam-marg)） |
| **消元顺序自由** | 同一 Bayes 树可对应多个 $\mathbf{R}$（子团排序可任意） | 解释 Bayes 树比 $\mathbf{R}$ 结构更稳 |

<a id="thm-leaf-marg"></a>

> [!WARNING]
> **定理 14.3：叶剪枝 $=$ 精确边缘化**
>
> 设 $F_k$ 恰是某*叶团*的全部前沿变量，则对该叶团积分（边缘化 $F_k$）等于直接删去该叶团：
>
>
> <a id="eq-leaf-marg"></a>
>
> $$
> \int P(\Theta)\,dF_k
>   =\underbrace{\Big(\int P(F_k\mid S_k)\,dF_k\Big)}_{=\,1}\cdot\prod_{j\neq k}P(F_j\mid S_j)
>   =\prod_{j\neq k}P(F_j\mid S_j). \tag{14.10}
> $$
>

> [!NOTE]
> **证明**
>
> 由 [式 (14.6)](#eq-bayes-tree-factor) 把 $P(\Theta)$ 写成各团之积。$F_k$ 是叶团前沿，故 $F_k$ 不出现在*任何其他*团的条件式中（叶团无子团，其前沿不作为别人的 separator）。于是积分号只作用在含 $F_k$ 的唯一因子 $P(F_k\mid S_k)$ 上；条件密度对其前沿积分恒为 $1$。$\square$

> [!TIP]
> **洞见：只向上流的信息：Bayes 树相对 junction tree 的优势**
>
> [定理 14.3](#thm-leaf-marg) 的“零计算边缘化”依赖一个事实：叶团前沿的信息*已经*通过消元被推到了父团的 $P(F_{\pi(k)}\mid S_{\pi(k)})$ 里（$S_k$ 就在父团出现）。这是 Bayes 树相较一般 junction tree 的突出优势——*信息只向上流*，所以删叶不需要任何回传计算。这也解释了为什么固定延迟平滑“掐掉最旧的叶”如此廉价。

> [!WARNING]
> **练习**
>
> 1.  用 [式 (14.6)](#eq-bayes-tree-factor) 证明 [定理 14.3](#thm-leaf-marg)：写清“为何 $\int P(F_k\mid S_k)\,dF_k=1$”用到的归一化性质。
>
> 2.  若要边缘化的变量*不是*叶团前沿，会怎样？（提示：它的信息散布在多个团，不能直接删——这正是 [第 14.9 节](#sec-isam-marg) 要先“旋转到叶”的原因。）
>
> 3.  用“可分离性”说明：为何兄弟子树可以并行回代而不必互相通信？

<a id="sec-isam-algorithm"></a>
## iSAM2 总体流程：三个关键机制
iSAM2 [Kaess et al., 2012] 把批量 GN 改写成对 Bayes 树的局部编辑。它维护一组状态：Bayes 树 $T$、非线性因子集 $\mathcal{F}$、线性化点 $\Theta$、当前增量 $\delta$。每步输入新因子 $\mathcal{F}_{\text{new}}$ 与新变量初值 $\Theta_{\text{new}}$。

<a id="algo-isam2-step"></a>

> [!NOTE]
> **算法 14.3：iSAM2 单步（Kaess 2012 Alg. 8 [Kaess et al., 2012]）**
>
> 1.  **addVariables / addFactors**：$\mathcal{F}\leftarrow\mathcal{F}\cup\mathcal{F}_{\text{new}}$，$\Theta\leftarrow\Theta\cup\Theta_{\text{new}}$（初始化新变量）；
>
> 2.  **Fluid Relinearization**（[第 14.6 节](#sec-isam-fluid)）：找需重线性化的变量集 $M=\{$含 $|\delta_j|\ge\beta$ 变量的团及其祖先$\}$，并把这些变量吸收进 $\Theta$；
>
> 3.  **findAffectedTop**：令受影响集 $J=M\cup\{$被 $\mathcal{F}_{\text{new}}$ 影响的变量$\}$，沿 Bayes 树*父指针*向根游走，路径上所有团进入“top”；
>
> 4.  **removeTop**：拆下 top 中的团；它们的孩子成为 orphan，保留*缓存边缘因子*（cached marginal factors，避免重消元整棵子树）；
>
> 5.  **relinearize**：在最新 $\Theta$ 处重算 top 涉及的非线性因子 Jacobian（*只对受影响子集*）；
>
> 6.  **reorder**（可选）：对 top 内变量做局部 (C)COLAMD 重排序，把*最近访问的变量约束到排序末尾*（推向根，使下次 top 更小）；
>
> 7.  **eliminate**：对 top 因子集 $+$ orphan 缓存边缘因子执行变量消元（[算法 14.1](#algo-eliminate)）$\to$ 新 Bayes 子树；
>
> 8.  **graft**：把 orphan 按其 separator 挂回新子树；
>
> 9.  **update $\delta$**：沿受影响团向下做 *wildfire 回代*（[第 14.7 节](#sec-isam-wildfire)），非路径团保持旧 $\delta$。

这九步对应三个关键机制：**(i) findAffectedTop $+$ removeTop**（第 3–4 步，只拆受影响路径上的团）、**(ii) Fluid Relinearization**（第 2、5 步，只对 $|\delta_j|>\beta$ 的变量重线性化）、**(iii) Wildfire 回代**（第 9 步，只沿变化显著的子树传播新 $\delta$）。下两节分别展开后两个机制；本节先给整体伪代码与一个完整走查。

**代码：iSAM2 单步骨架（对照 Alg. 8）**

```python
def isam2_step(T, F, Theta, delta, F_new, Theta_new, beta, alpha):
    F = F | F_new
    Theta = Theta | Theta_new                 # init new variables
    # (i) fluid relinearization: which variables to relinearize
    Theta, M = fluid_relinearize(Theta, delta, beta)
    # (ii) findAffectedTop: new factors + relin -> walk to root
    J = M | affected_by(F_new)
    T = update_top(T, F, J)                    # removeTop + relin + reorder
                                              #   + eliminate + graft
    # (iii) wildfire partial back-substitution
    delta = partial_solve(T, alpha)
    return T, Theta, delta
```

<a id="sec-isam-worked"></a>
### 一个完整的局部编辑走查
把 [算法 14.3](#algo-isam2-step) 在一个具体图上跑一遍。考虑 $6$ 个位姿的链 $x_1-x_2-x_3-x_4-x_5-x_6$，外加一个由 $x_6$ 观测的路标 $l_6$；设此前若干步更新与局部重排序后，当前 Bayes 树形状为（团的打包由历史消元顺序决定，不必是纯链）：

![示意图](assets/fig_bayes_tree_before_loop.svg)

现在加入回环因子 $f_{\text{loop}}(x_2,x_6)$。逐步执行：

1.  **定位涉及变量所在团**：$x_2\in\{x_1,x_2\mid x_3\}$，$x_6\in$ 根团 $\{x_5,x_6\}$。

2.  **findAffectedTop**：从这两个团各自向根走，取路径并集，得 top $=\{x_1,x_2\mid x_3\},\{x_3,x_4\mid x_5\},\{x_5,x_6\}$。右子树 $\{l_6\mid x_6\}$ 不在 top 内，但其父团被拆，故临时成 orphan。

3.  **removeTop**：把 top 中所有团拆成一个因子集合，含：top 内原条件密度转回的高斯因子、新回环因子、以及 orphan 的缓存边缘因子（保持 $\{l_6\mid x_6\}$ 与新父团的连接）。

4.  **relinearize**：在 top 相关变量的新线性化点处重算 Jacobian；*orphan 内部不重线性化*，它只通过缓存因子与 top 交互。

5.  **reorder**：对 top 内变量局部重排序，可能得到 $x_1,x_2,x_3,x_4,x_5,x_6$，也可能因回环强耦合把 $x_2,x_6$ 推向根（启发式尽量把最近受影响变量放到排序末端、靠近根，以减小未来 top）。

6.  **eliminate**：重消元 top 因子集，生成新 Bayes 子树，例如按 $x_1,x_3,x_4,x_5,x_2,x_6$ 消元，得根 $\{x_2,x_5,x_6\}$、左孩子 $\{x_1\mid x_2\}$、右孩子 $\{x_3,x_4\mid x_2,x_5\}$。右孩子的 separator 必须含 $x_2$：$x_3$ 与 $x_2$ 由里程计直接相连，而 $x_2$ 已进根团，否则因子 $f(x_2,x_3)$ 无团可容（不合并成超节点时，右支是一条链 $\{x_4\mid x_2,x_5\}\leftarrow\{x_3\mid x_2,x_4\}$）。

7.  **graft**：把 orphan 按 separator $\{x_6\}$ 挂到含 $x_6$ 的最近团下。

8.  **update $\delta$**：从新子树根开始 wildfire 回代；若 $\delta_{x_6}$ 变化大则 orphan 也被访问，否则保持旧解。

<a id="tab-worked-lessons"></a>

*表 14.4：走查给出的四点结论*

| 观察                       | 含义                                      |
|:---------------------------|:------------------------------------------|
| 新因子不一定只影响附近变量 | 回环可沿 Bayes 树路径影响到根             |
| orphan 不丢信息            | 通过缓存边缘因子保持与 top 的关系         |
| 局部重排序很关键           | 不重排会让未来 top 越来越大               |
| wildfire 只改数值不改结构  | 结构更新在 removeTop/eliminate/graft 完成 |

**与批量求解的差别。** 批量做法是“重线性化*所有*因子 $\to$ 全图重排序 $\to$ 重 Cholesky $\to$ 全量回代”；iSAM2 做法是“只线性化 top 涉及因子 $\to$ 只对 top 重排序 $\to$ 只重消元 top $\to$ 只沿变化传播回代”。当 top 远小于全树时收益巨大；当 top 接近全树时（大回环），iSAM2 退化为批量，并多出管理开销——这就是 *iSAM2 最坏情况 $=$ 批量* 的本质。

> [!WARNING]
> **练习**
>
> 1.  在上述 Bayes 树上改加 $f(x_1,x_6)$，重新画出 top 与 orphan。
>
> 2.  若某 orphan 的 separator 为 $\{x_4,x_6\}$，它应挂到哪个新团下？给出判据。
>
> 3.  写伪代码统计每次 update 的 “top 占全树比例”，并用它判断是否需要触发一次周期性批量 reorder。

<a id="sec-isam-fluid"></a>
## Fluid Relinearization：选择性重线性化
**大多数变量没必要重线性化。** 完整重线性化 $=$ 批量 GN，每步 $O(N^{3/2})$。但实测中 $80$–$90\%$ 的变量 $\|\delta_j\|$ 很小，旧 Jacobian 仍可信。Fluid Relinearization 只对越界变量刷新线性化点 [Kaess et al., 2012]：

<a id="eq-fluid-relin"></a>

$$
J=\{\,j:\|\delta_j\|\ge\beta\,\}\;\Rightarrow\;
  \Theta[J]\leftarrow\Theta[J]\oplus\delta[J],\quad
  M=\bigcup_{j\in J}\{\text{含 }j\text{ 的团及其全部祖先}\}. \tag{14.11}
$$

<a id="sec-isam-fluid-math"></a>
### 什么时候旧线性化点仍可信
设某非线性残差为 $\mathbf{r}_i(\Theta_i)$。在旧线性化点 $\bar\Theta$ 处的一阶展开为

<a id="eq-relin-taylor"></a>

$$
\mathbf{r}_i(\bar\Theta\oplus\delta)\approx\mathbf{r}_i(\bar\Theta)+\mathbf{J}_i(\bar\Theta)\,\delta, \tag{14.12}
$$

被忽略的余项是二阶小量 $\tfrac12\,\delta^\top\nabla^2\mathbf{r}_i(\bar\Theta)\,\delta=O(\|\delta\|^2)$。这就是阈值规则的数学依据：

<a id="eq-relin-threshold"></a>

$$
\|\delta_j\|<\beta_j\;\Longrightarrow\;\text{暂保留旧 Jacobian}. \tag{14.13}
$$

**为什么必须先把 $\delta$ 吸收进线性化点。** 若变量越界，iSAM2 做 $\Theta_j\leftarrow\Theta_j\oplus\delta_j,\ \delta_j\leftarrow 0$。这*不是*普通的状态更新，而是**重新定义局部坐标原点**：随后涉及该变量的因子在新 $\Theta_j$ 处重线性化。若不吸收 $\delta$ 而继续在远离当前估计的切空间里线性化，会出两个问题：(1) 李群 retraction 的局部坐标不再准确（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）；(2) Jacobian 描述的是旧切平面、不再刻画当前残差曲率。这与迭代 EKF（IEKF）的 iterated update 很像，区别在于 IEKF 对*当前时刻*反复重线性化，而 iSAM2 对整棵 Bayes 树中*越界的*变量做*局部*重线性化。

**阈值要分量设，不能只用一个标量。** $\mathrm{Pose3}$ 的切向量同时含旋转与平移 $\delta\boldsymbol{\xi}=[\boldsymbol{\phi}^\top,\boldsymbol{\rho}^\top]^\top$（本书 $\mathfrak{se}(3)$ 约定转动在前 $\boldsymbol{\xi}=[\boldsymbol{\phi};\boldsymbol{\rho}]$，与 GTSAM `Pose3` 切空间的 $[\boldsymbol{\omega};\mathbf{v}]$ 同序，前三维是旋转、后三维是平移），“旋转 $0.1$ rad”与“平移 $0.1$ m”物理意义不同。工程上更合理的是按变量类型设阈值：

<a id="tab-relin-threshold"></a>

*表 14.5：Fluid Relinearization 的分量阈值建议*

| 变量                   | 建议阈值含义                            |
|:-----------------------|:----------------------------------------|
| $\mathrm{Pose3}$ 旋转 | $0.01$–$0.1$ rad |
| $\mathrm{Pose3}$ 平移 | $0.01$–$0.1$ m   |
| IMU 陀螺偏置           | 按随机游走 $\sigma$            |
| IMU 加速度偏置         | 按随机游走 $\sigma$            |
| 路标逆深度             | 按深度不确定性                          |

GTSAM 默认 `relinearizeThreshold`$=0.1$（标量，大致是“旋转 $0.1$ rad 或平移 $0.1$ m”），也支持 `FastMap<char,Vector>` 对 `X`/`V`/`B` 等符号分别给阈值向量；另有 `relinearizeSkip`$=10$（每 $10$ 次 `update()` 才触发一次 relin 检查，实时系统常改为 $1$）。实测 $\beta=0.1$ 对 $\chi^2$ 几乎无影响，而受影响矩阵元数可降到批量的 $5$–$15\%$（Kaess 2012 Fig. 9 [Kaess et al., 2012]）。

> [!CAUTION]
> **陷阱：概念误区：把 Fluid Relinearization 当成 FEJ**
>
> Fluid Relinearization 和 FEJ（First-Estimate Jacobian，见 [第 10.6 节](10_不变卡尔曼滤波与流形滤波族.md#sec-consistency-inekf)）都涉及“线性化点”，但**目标完全不同**。Fluid Relinearization 是增量 GN 的*效率启发式*——变化大的变量刷新 Jacobian、变化小的沿用旧值，以减少受影响团。FEJ 的目标是*固定*特定 Jacobian 求值点，以维护滤波器在不可观子空间的*一致性*。iSAM2 的选择性重线性化*不等于* FEJ 的一致性保证——不能把前者直接理解为一致性修正。

> [!WARNING]
> **练习**
>
> 1.  对重投影残差写出 Taylor 余项的二阶量级，解释“远点”与“近点”哪个更怕沿用旧线性化点。
>
> 2.  取 $\beta\to 0$ 与 $\beta\to\infty$ 两个极端，分别说明 Fluid Relinearization 退化成什么（提示：前者$\to$批量 GN，后者$\to$从不重线性化）。
>
> 3.  在 GTSAM 中分别设 `relinearizeThreshold`$=0.001,0.1,1.0$，预测 `ISAM2Result.variablesRelinearized` 的相对大小。

<a id="sec-isam-wildfire"></a>
## Wildfire 回代：部分状态更新
**解完 $\mathbf{R}\,\delta=\mathbf{d}$ 不必更新所有变量。** 批量 GN 解完正规方程后一次性回代更新所有变量；iSAM2 只沿“受影响路径”向下传播。野火（wildfire，Kaess 等的原始命名；Dellaert 等综述只作功能描述、未用此词）从根开始，逐团做局部回代；若某团的前沿增量变化低于阈值 $\alpha$，则*不再向其子树蔓延*（野火熄灭）。

<a id="algo-wildfire"></a>

> [!NOTE]
> **算法 14.4：Wildfire 部分回代（Kaess 2012 Alg. 7 [Kaess et al., 2012]）**
>
>
> **代码：partial_solve:从根向下的野火回代**
>
> ```python
> def partial_solve(T, alpha):
>     def visit(C):                          # clique C = (F : S)
>         dF_new = solve_local(P_FgivenS[C], delta[S(C)])  # Eq. (clique-bs)
>         changed_F = {j in F(C):
>                      norm(dF_new[j] - delta[j]) > alpha}
>         delta[F(C)] = dF_new
>         for D in children(C):
>             if separator(D) & changed_F:   # spread only if S(D) changed
>                 visit(D)
>             # else: subtree keeps old delta (fire dies out)
>     visit(root(T))
> ```
>

**结构基础：running intersection property。** 野火策略的结构依据是团树的*运行交性质*（running intersection property）：若当前团的 separator 变量与条件密度都几乎没变，下游子树的增量通常也很小，可停止传播。**这是数值启发式而非严格等式**：阈值过大牺牲精度，过小则接近全量回代。其定量界见 [第 14.8 节](#sec-isam-clique-algebra) 的 [式 (14.17)](#eq-wildfire-bound)。

**GTSAM 参数与收敛性。** `ISAM2GaussNewtonParams::wildfireThreshold`$=0.001$（默认）；Dogleg 版默认 $10^{-5}$。单次 `update()` 内的 wildfire 并不等价于一步批量 GN；但 Kaess 2012 §4.3 [Kaess et al., 2012] 说明：在每次 update 内部*迭代* fluid relinearization 直到 $J=\varnothing$，等价于批量 GN 的若干步。**退化条件**：当新回环导致大范围变量变动（$\delta$ 遍及全树），野火就“烧到根再烧到每片叶”——等价于批量 GN。

> [!CAUTION]
> **陷阱：思维陷阱：把 wildfire 阈值当成严格数学剪枝**
>
> `wildfireThreshold` 控制的是*回代完整度*，不是一个无损的剪枝准则。它越大越快、但线性化误差越可能累积；越小越接近全量回代、越精确。它也*不等于* `relinearizeThreshold`——后者控制*模型准确度*（是否刷新 Jacobian），前者控制*解的传播范围*（是否更新 $\delta$）。二者朝相反方向权衡精度与速度，调参时务必分清。

> [!WARNING]
> **练习**
>
> 1.  给出一种回环拓扑，使得 wildfire 必须传播到全树（提示：回环连接 Bayes 树两个遥远子树，其 LCA $=$ 根）。
>
> 2.  解释为什么“野火在某子树熄灭”*不*意味着该子树的变量“不重要”，而只意味着本次其 separator 变化低于阈值。
>
> 3.  把 `wildfireThreshold` 设为 $0$，描述算法行为（提示：退化为全量回代，逐团但不剪枝）。

<a id="sec-isam-clique-algebra"></a>
## 团内条件密度的线性代数：从 $P(F\mid S)$ 到局部回代
本节把“团存什么、怎么回代”讲到线代底。每个 Bayes 树团存储一个高斯条件密度，写成（白化后）平方根信息形式：

<a id="eq-clique-cond"></a>

$$
P(\delta_F\mid\delta_S)\propto\exp\!\Big(-\tfrac12\big\|R_{FF}\,\delta_F+R_{FS}\,\delta_S-d_F\big\|^2\Big), \tag{14.14}
$$

其中 $R_{FF}$ 是（块）上三角矩阵。给定父团已算出的 $\delta_S$，该团的最优前沿增量由*三角回代*给出：

<a id="eq-clique-bs"></a>

$$
\boxed{\;\delta_F=R_{FF}^{-1}\big(d_F-R_{FS}\,\delta_S\big).\;} \tag{14.15}
$$

这就是 Bayes 树回代——与普通三角回代完全相同，只是*按团块*执行。

<a id="sec-isam-qr"></a>
### 从 QR 到条件密度
设某团装配后的局部线性系统为 $\mathbf{A}_F\,\delta_F+\mathbf{A}_S\,\delta_S\approx\mathbf{b}$。对 $\mathbf{A}_F$ 做 QR：$\mathbf{A}_F=\mathbf{Q}\big[\begin{smallmatrix}R_{FF}\\\mathbf{0}\end{smallmatrix}\big]$。左乘 $\mathbf{Q}^\top$：

<a id="eq-clique-qr"></a>

$$
\begin{bmatrix}R_{FF}\\\mathbf{0}\end{bmatrix}\delta_F
  +\begin{bmatrix}\bar{\mathbf{A}}_S\\\mathbf{A}'_S\end{bmatrix}\delta_S
  \approx\begin{bmatrix}\bar{\mathbf{b}}\\\mathbf{b}'\end{bmatrix}. \tag{14.16}
$$

*上半*部分给出条件密度 $R_{FF}\,\delta_F+\bar{\mathbf{A}}_S\,\delta_S-\bar{\mathbf{b}}$（存在当前团）；*下半*部分不再含 $\delta_F$，成为 separator 上的新因子 $\mathbf{A}'_S\,\delta_S-\mathbf{b}'$（传给父团）。这就是消元的代数全过程：Bayes 树把上半存在本团、把下半传给父团。

**与 Cholesky 视角的对偶。** 若从正规方程出发，局部 Hessian 写成 $\big[\begin{smallmatrix}\mathbf{H}_{FF}&\mathbf{H}_{FS}\\\mathbf{H}_{SF}&\mathbf{H}_{SS}\end{smallmatrix}\big]$，消去 $F$ 后父团收到的更新是 Schur 补 $\mathbf{H}'_{SS}=\mathbf{H}_{SS}-\mathbf{H}_{SF}\mathbf{H}_{FF}^{-1}\mathbf{H}_{FS}$（与 [第 1 章](01_状态估计作为概率推断.md) 的 [定理 1.1](01_状态估计作为概率推断.md#thm-schur-cond) 一致）。**QR 视角避免显式形成 $\mathbf{H}=\mathbf{A}^\top\mathbf{A}$，数值更稳（条件数不平方）；Cholesky 视角更易解释 fill-in。** 这就是 GTSAM 中 `factorization`$=$`QR`（稳但慢约 $3\times$）与 `CHOLESKY`（快但对病态更敏感）之分——不是理论偏好，而是数值条件的工程判断。

<a id="sec-isam-fs-split"></a>
### 为何分 frontal 与 separator；局部回代的误差传播
设团 $C_k=\{x_1,x_2,x_5,x_9\}$，若父团含 $\{x_5,x_9\}$，则 $F_k=\{x_1,x_2\}$、$S_k=\{x_5,x_9\}$，团内条件密度是 $P(x_1,x_2\mid x_5,x_9)$。这意味着：只要父团给出 $x_5,x_9$ 的增量，本团就能*独立*求 $x_1,x_2$；兄弟团之间不必通信（只共享父团 separator）——这正是 Bayes 树可并行的原因。

**Wildfire 阈值的定量来源。** 回代公式 [式 (14.15)](#eq-clique-bs) 中只有 $\delta_S$ 影响子团。若父团 separator 变化小，$\|\delta_S^{\text{new}}-\delta_S^{\text{old}}\|<\alpha$，则子团前沿变化受限于

<a id="eq-wildfire-bound"></a>

$$
\big\|\delta_F^{\text{new}}-\delta_F^{\text{old}}\big\|\le\big\|R_{FF}^{-1}R_{FS}\big\|\cdot\big\|\delta_S^{\text{new}}-\delta_S^{\text{old}}\big\|. \tag{14.17}
$$

这就是 [第 14.7 节](#sec-isam-wildfire) wildfire 阈值的直觉：separator 变化小 $\Rightarrow$ 整棵子树变化通常也小，可暂不更新。但放大因子 $\|R_{FF}^{-1}R_{FS}\|$ 出现在界里：**若局部系统病态，这个因子可能很大**，小的 separator 变化仍可造成大的 frontal 变化。故在高精度离线优化或病态几何场景，应把 wildfire 阈值设得更小、甚至设为 $0$ 做全量回代。

<a id="tab-clique-numerical"></a>

*表 14.6：团内回代的数值边界*

| 现象 | 可能原因 | 建议 |
|:---|:---|:---|
| `IndeterminantLinearSystemException` | $R_{FF}$ 奇异或近奇异 | 检查 gauge、先验、退化观测 |
| QR 能跑而 Cholesky 失败 | $\mathbf{J}^\top\mathbf{J}$ 病态放大条件数 | 切 QR 或增强白化尺度 |
| 回代后局部变量跳变 | separator 变化被 $\Vert R_{FF}^{-1}R_{FS}\Vert $ 放大 | 降低 `wildfireThreshold` |
| 团很大 | 排序不佳或大回环制造大 separator | 用 constrained COLAMD/METIS |

> [!WARNING]
> **练习**
>
> 1.  给定 $R_{FF}=\big[\begin{smallmatrix}2&1\\0&3\end{smallmatrix}\big]$、$R_{FS}=\big[\begin{smallmatrix}1\\2\end{smallmatrix}\big]$、$d_F=[1,0]^\top$，用 [式 (14.15)](#eq-clique-bs) 手算 $\delta_F$ 关于标量 $\delta_S$ 的表达式。
>
> 2.  对一个局部因子矩阵 $[\mathbf{A}_F\mid\mathbf{A}_S]$ 做 QR，标出哪部分是条件密度、哪部分是传给父团的因子。
>
> 3.  解释为什么 `factorization`$=$`QR` 在病态情况下更稳（提示：QR 不形成 $\mathbf{A}^\top\mathbf{A}$，条件数不被平方）。

<a id="sec-isam-marg"></a>
## 增量边缘化与固定延迟平滑
<a id="sec-isam-leaf-marg"></a>
### 叶团的零开销边缘化
由 [定理 14.3](#thm-leaf-marg)，若要边缘化的 key 集合 $K$ *恰是某叶团的全部前沿*，直接删除该叶即可——其 separator $S_k$ 的信息已完全位于父团 $P(F_{\pi(k)}\mid S_{\pi(k)})$ 中，无需任何重新计算（[式 (14.10)](#eq-leaf-marg)）。

<a id="sec-isam-rotate-to-leaf"></a>
### 非叶变量：必须先“旋转到叶”
若目标变量不是叶团前沿，需通过 `constrainedKeys` 的 Group 机制，强制把它们*最先消元*（落到叶端），再删除：

**代码：把待边缘化 key 推到叶端（仿 IncrementalFixedLagSmoother）**

```cpp
// GTSAM IncrementalFixedLagSmoother::createOrderingConstraints
FastMap<Key,int> constrained;
for (Key k : allKeys)            constrained[k] = 1;  // normal group
for (Key k : marginalizableKeys) constrained[k] = 0;  // eliminate first
isam.update(newFactors, newValues, FactorIndices(), constrained);
isam.marginalizeLeaves(marginalizableKeys);
```

COLAMD 会在 Group 0 内部做最小度排序，*但保证 Group 0 全部消元在 Group 1 之前*——即被边缘化的变量最早消元（落到叶端），然后真正删掉。

> [!CAUTION]
> **陷阱：编程陷阱：constrainedKeys 组号反了导致 fill-in 爆炸或边缘化失败**
>
> 若把*要边缘化*的 key 设为 Group 1（高优先级、最后消元）、现有 key 设 Group 0，则边缘化目标反而被*推向根*，形成巨大 separator——不仅无法删叶，还会让 Bayes 树退化。正确做法：**边缘化 key $=$ Group 0（最先消元、落到叶），其余 $=$ Group 1**。照搬 `IncrementalFixedLagSmoother::createOrderingConstraints` 的逻辑即可。

<a id="sec-isam-fixedlag"></a>
### IncrementalFixedLagSmoother = iSAM2 + 定期边缘化
文件 `gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.{h,cpp}`（4.3 后迁入主 gtsam）。工作流：

1.  维护 `KeyTimestampMap`：每次 `update` 写入新 key 的时间戳；

2.  找超时 key（`timestamp < now $-$ lag`）$\to$ `marginalizableKeys`；

3.  构造 `constrainedKeys`（Group 0 $=$ 超时 key，Group 1 $=$ 其余）；

4.  `isam_.update(factors, values, timestamps, constrainedKeys, ...)`；

5.  `isam_.marginalizeLeaves(marginalizableKeys)`；

6.  `eraseKeysBefore(timestamp)` 清理时间戳表。

<a id="ins-fixedlag-mhe"></a>

> [!TIP]
> **洞见 14.6：固定延迟平滑 $=$ MHE：删叶就是在维护到达代价**
>
> 控制文献把“固定窗口 $+$ 把窗口外历史压缩成先验”的估计器叫*滚动时域估计*（MHE），并给了“压缩无损”一个定理身份：窗口外全部数据对估计的影响，可以*无损*地收进窗口起点上的一个函数——*到达代价*（[定义 14.4](#def-arrival-cost)、[定理 14.5](#thm-arrival-cost-fie)）；线性高斯时它就是二次型，其中心与权恰按卡尔曼递推演化（[定理 14.6](#thm-mhe-kf)） [陈虹, 2013]。固定延迟平滑正是这套定理的 Bayes 树实现：被删旧叶的信息*已经*上传进父团 separator 的条件密度（[定理 14.3](#thm-leaf-marg)），separator 上这份高斯就是到达代价的因子图形态。于是分两种情形：*线性高斯*问题上，固定延迟平滑对保留变量给出与全批量**完全相同**的边缘后验——lag 不损失任何信息；*非线性*问题上，删叶把被删变量牵连的因子在删除时刻的线性化点上**冻结**成高斯先验，此后即便窗口内估计再变，这份先验也不再参与重线性化——这是“定期边缘化”相对不删叶的增量全平滑新增的*主要*近似来源（lag 越长、冻结得越晚、近似越轻）；若问题还带不等式约束，高斯先验也装不下约束信息，须按近似到达代价理解（[定理 14.6](#thm-mhe-kf) 后的讨论 [陈虹, 2013]）。[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的谱系 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 里“SWF/MHE”一格，在本章落成了可执行的 `IncrementalFixedLagSmoother`。更把谱系连成一线看：固定延迟 iSAM2 正是 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 所建 IEKS 谱系在“滑动窗口 $+$ 增量重线性化”极限下的工程实现——那一章把递归平滑与全轨迹批量 MAP 焊为一体，本章的删叶边缘化则把同一条谱系压到有限窗口、落成常数时间的在线估计器；其边缘化的矩阵实质（Schur 补递归把无穷历史压成窗左界上一个常量高斯先验）见本章末 [14.16](#der-nlopt-swf)。而当问题进一步带上不等式约束、到达代价失去二次型身份时，完整的约束 MHE 稳定性理论（i-IOSS 可检测性、约束状态估计）属控制卷，见 [《控制理论》第 100 章](../控制理论/29_移动时域估计与输出反馈预测控制.md)。

<a id="sec-isam-smartfactor"></a>
### SmartFactor 与边缘化的冲突
*SmartFactor*（如 `SmartProjectionPoseFactor`）把 3D 路标*按需* Schur 消去——因子只显式连接 pose key，内部维护动态观测列表。这与 `marginalizeLeaves` 的假设冲突（GTSAM Issues \#595/#1101/#1976）：

1.  `marginalizeLeaves` 假设受影响团的 key 顺序使“要边缘化的 key 都排在被保留 key 之前”。SmartFactor 每次 linearize 内部重排 key，该假设可能被破坏（Issue \#1101：拆团逻辑假设 key 有序，而这并不总成立）。

2.  SmartFactor 内部的 Schur 补让路标隐式依赖多个 pose，故该路标*不是叶*、也不在显式 key 列表中，但其信息散布各团，边缘化时重算冲突。

3.  `cacheLinearizedFactors`$=$`true` 让旧 Jacobian 被复用，但 SmartFactor 的 Jacobian 模式会随观测变化，缓存失效不易察觉。

**解决策略**：边缘化前把相关 SmartFactor 显式 linearize 为 `JacobianFactor`（“固化”、冻结 key 顺序）；或设 `cacheLinearizedFactors`$=$`false`；Kimera-VIO 采用前者（`deleteOldSmartFactors` 后再 `marginalize`）。

> [!WARNING]
> **练习**
>
> 1.  为何 `SmartProjectionPoseFactor` 会让 `marginalizeLeaves` 失败？写出两种绕过方案并讨论各自影响。
>
> 2.  给固定延迟平滑构造一个“非叶边缘化失败”的最小案例，再用 `constrainedKeys` 修复。
>
> 3.  解释 [式 (14.10)](#eq-leaf-marg) 与 `marginalizeLeaves` 的对应：删叶为何在概率上是*精确*边缘化而非近似。

<a id="sec-isam-gn"></a>
## 与批量 GN/LM 的关系：iSAM2 不是 LM

> [!CAUTION]
> **陷阱：思维陷阱：以为 iSAM2 内置了 LM 阻尼**
>
> 这是使用 GTSAM 最常见的误解之一。**iSAM2 默认是纯高斯牛顿，没有任何阻尼参数 $\lambda$**（`ISAM2GaussNewtonParams`）。这意味着在大回环或坏初值场景下，单次 `update()` 可能因 GN 步过大而跳出正确收敛域。若回环后发现轨迹“抖一下然后恢复/发散”，第一件事是检查是否需要多次空 `update()` 或切到 `ISAM2DoglegParams`。

iSAM2 没有 LM 的阻尼矩阵。那么非线性失败时怎么办？

<a id="tab-isam-failure"></a>

*表 14.7：iSAM2 的非线性失败应对*

| 失败模式 | iSAM2 应对 |
|:---|:---|
| 小扰动、好初值 | 正常收敛（局部线性收敛，残差小时接近二次） |
| 大回环后多变量偏离线性点 | 单次 `update()` 不够；连跑多次（LIO-SAM 回环后在常规 $2$ 次之外再补 $5$ 次空 `update`） |
| 严重非线性 / 坏初值 | 切 `ISAM2DoglegParams`：信赖域 Powell dogleg [Rosen et al., 2014]，在 Bayes 树上实现 |
| 病态 Hessian | `factorization`$=$`QR` 代替 `CHOLESKY`（慢约 $3\times$ 但稳健） |
| 外点型噪声 | 配 `noiseModel::Robust`(Cauchy/Huber/DCS) 或批量 `GncOptimizer` |

**为什么 SLAM 中通常收敛。** 里程计 / scan-matching / IMU 预积分提供*好的位姿初值*；路标由首次观测反投影得良好初值；回环前误差在局部近似范围内；Fluid Relinearization $+$ 多次 update 足以拉回最优。在良好线性化点附近（$\|\delta\|$ 小），记 $\delta^{(k)}$ 为第 $k$ 次迭代离最优解的误差，GN 的局部收敛满足 [Nocedal et al., 2006]

<a id="eq-gn-quadratic"></a>

$$
\|\delta^{(k+1)}\|\le \rho\,\|\delta^{(k)}\|+C\,\|\delta^{(k)}\|^2, \tag{14.18}
$$

常数 $C$ 取决于残差的曲率；线性项的系数 $\rho$ 来自 GN 丢掉的那一项海森，即“残差 $\times$ 残差的二阶导”（[第 12 章](12_批量非线性最小二乘与因子图优化.md) 里 GN 用 $\mathbf{J}^\top\mathbf{W}^{-1}\mathbf{J}$ 近似牛顿海森时略去的部分），在最优解处与残差的大小成正比。只有零残差（数据完全相容）时 $\rho=0$，GN 才是二次收敛；SLAM 的观测带噪，解处残差不为零，严格说是局部*线性*收敛。不过好的问题残差小、$\rho$ 很小，前几步由二次项主导，表现接近二次收敛。在 iSAM2 中，每次 `update()` 等价于一步 GN（或 Dogleg），故：

- **纯里程计区间**：$\|\delta\|$ 很小（初值来自预积分，误差约 $10^{-2}$ m/rad），一次 update 足够；

- **回环闭合后**：$\|\delta\|$ 可能很大（如米级闭合误差），需多次 update 才收敛；

- **多次空 update 的含义**：每次空 update 在当前 $\Theta$ 处重新线性化并求解，等价于 GN 的多次迭代。

LIO-SAM 回环后约 $6$ 次空 update（常规 $2$ 次里 $1$ 次空，加回环块的 $5$ 次）的经验来自：闭合误差通常 $<5$ m，按 [式 (14.18)](#eq-gn-quadratic)，残差小时前几步近乎二次、之后至少以因子 $\rho$ 线性收敛，几次迭代就能把误差降到远低于传感器精度（设 $C\approx 0.1$、$\rho\ll1$）[^2]。

**Dogleg 信赖域的数学形式。** 当 GN 步 $\delta_{\text{gn}}$ 超出信赖域半径 $\Delta$ 时，Powell Dogleg 取

<a id="eq-dogleg"></a>

$$
\delta_{\text{dl}}=
  \begin{cases}
    \delta_{\text{gn}}, & \|\delta_{\text{gn}}\|\le\Delta,\\[2pt]
    \dfrac{\Delta}{\|\delta_{\text{sd}}\|}\,\delta_{\text{sd}}, & \|\delta_{\text{sd}}\|\ge\Delta,\\[6pt]
    (1-\tau)\,\delta_{\text{sd}}+\tau\,\delta_{\text{gn}}, & \text{其余情形，沿 dogleg 路径插值，使 }\|\delta_{\text{dl}}\|=\Delta,
  \end{cases} \tag{14.19}
$$

其中 $\delta_{\text{sd}}=-\alpha_{\text{sd}}\,\mathbf{J}^\top\mathbf{r}$ 是梯度方向的 Cauchy 点（详见 [第 12 章](12_批量非线性最小二乘与因子图优化.md)）。中间那一支不能漏：只写"GN 步在域内就用它、否则插值"的两支版本，在 Cauchy 点*本身*已经跑到信赖域外时会失效——那时从 $\delta_{\text{sd}}$ 到 $\delta_{\text{gn}}$ 的整条折线段都在域外，插值参数 $\tau$ 无解。正确取法是沿最速下降方向截断到边界。三支的判定次序也就是上式的书写次序：先看 GN 步在不在域内，再看 Cauchy 点在不在域外，都不是才走插值。在 Bayes 树上实现 Dogleg 需额外存储 Newton 步与梯度投影（GTSAM 的 `deltaNewton_` 与 `RgProd_` 成员即此用途）。Rosen–Kaess–Leonard 的 RISE [Rosen et al., 2014] 在 iSAM2 之上加信赖域控制：若单步 update 使非线性误差增加，则缩小信赖域并重试——比切完整 Dogleg 更轻量，代价是偶尔触发 batch-like 行为。

> [!TIP]
> **洞见：算法–数据结构协同设计：为什么是 GN 而非 LM**
>
> 若 iSAM2 用 LM，每改一次阻尼 $\lambda$ 等于给所有因子加 $\lambda\mathbf{I}$ 的“虚拟先验”——这*改变了所有对角块*，破坏了 Bayes 树赖以增量的*局部性假设*，迫使每步重线性化全图。因此 iSAM2 选 GN（无 $\lambda$）作默认，需要鲁棒性时用*信赖域*（Dogleg/RISE，约束步长而非加阻尼矩阵）。这是“数据结构的局部性假设约束了可用优化策略”的典型例子。

**开发期监控线性化误差。** GTSAM 默认不算非线性误差（代价高）。开发阶段应设 `params.evaluateNonlinearError = true`，观察 $\Delta F=F_{\text{after}}-F_{\text{before}}$。若单次 update 后误差明显上升，常见原因与对策见下表。

<a id="tab-error-up"></a>

*表 14.8：单次 update 后误差上升的诊断*

| 可能原因             | 处理                         |
|:---------------------|:-----------------------------|
| GN 步过大            | 切 Dogleg 或多次 update      |
| 阈值太松             | 降低 `relinearizeThreshold`  |
| 外点回环             | 加 DCS/Huber 或先做 PCM      |
| 排序把关键变量推到根 | 检查 `constrainedKeys`       |
| 初值太差             | 用批量 LM/GNC/SE-Sync 初始化 |

> [!WARNING]
> **练习**
>
> 1.  用 [式 (14.18)](#eq-gn-quadratic) 估计：若初始闭合误差 $1$ m、$C\approx 0.1$，几次 update 能把误差压到 $10^{-3}$ m？先取 $\rho=0$（零残差、纯二次）粗估，再取 $\rho\approx0.05$ 重算，说明线性项从哪一步起开始主导。
>
> 2.  解释为什么 LM 的 $\lambda\mathbf{I}$ 会破坏 Bayes 树的局部性，而 Dogleg 的步长截断不会。
>
> 3.  设计一个最小实验：回环后分别跑 $1,3,6$ 次空 update，比较 ATE 与耗时，验证“多次 update $=$ 多步 GN”。

<a id="sec-isam-complexity"></a>
## 复杂度分析
<a id="sec-isam-bounds"></a>
### 理论界
- **完全批量 Cholesky**：2D 位姿图 $O(N^{3/2})$、3D BA $O(N^2)$——来自对平面图/网格图的嵌套剖分；2D 的 $O(N^{3/2})$ 界在 SLAM 语境下由 Krauthausen 等 [Krauthausen et al., 2006]（基于 Lipton–Rose–Tarjan 嵌套剖分 [Lipton et al., 1979]）给出，Kaess 2012 §4.3 [Kaess et al., 2012] 即引此结果。

- **iSAM2 每步**：纯探索（无回环、每步常数个新约束）时只有树顶常数个团需重消元，故每步 $O(1)$ [Kaess et al., 2012]；典型含回环的 SLAM 图受影响团数 $\approx$ 路径长度 $\approx$ separator 长度，按嵌套剖分约 $O(\sqrt N)$（2D）/ $O(N^{2/3})$（3D），最坏（大回环遍及全树）退化为批量 $O(N^{3/2})$。[^3]

- **关键结论**（Kaess 2012 §4.3 [Kaess et al., 2012]）：上述 $O(N^{3/2})$ 批量界*不依赖回环的数目*（“this bound does not depend on the number of loop closings”）；经验上由于回环多为局部，实际开销通常远低于该上界。

<a id="thm-planar-separator"></a>

> [!WARNING]
> **定理 14.4：平面分隔符定理（Lipton–Tarjan 1979 [Lipton et al., 1979]）**
>
> 任何 $N$ 节点平面图都存在一个大小 $O(\sqrt N)$ 的*分隔符集合* $S$，使删除 $S$ 后图裂为两个大小各 $\le\tfrac23 N$ 的子图。该定理被嵌套剖分（Lipton–Rose–Tarjan [Lipton et al., 1979]）用于推导平面图 Cholesky 的 $O(N\log N)$ fill 与 $O(N^{3/2})$ 运算量。

**对 SLAM 的意义。** 2D 位姿图本质上是平面图（少量回环跨越平面不影响渐近）。对信息矩阵做 Cholesky 时，消元变量 $\mathbf{x}_i$ 会在其所有邻居间引入 fill-in 边。嵌套剖分排序递归地找分隔符、先消两侧子图、最后消分隔符——这把 fill-in 控制在 $O(N\log N)$ 个非零元内，总 Cholesky 运算量 $O(N^{3/2})$。推广到 3D：3D 网格图的分隔符大小为 $O(N^{2/3})$（George 1973 [George, 1973]），对应 Cholesky $O(N^2)$。iSAM2 每步只消元受影响子集（路径长度 $\approx$ 分隔符大小），故每步 $O(\sqrt N)$（2D）/ $O(N^{2/3})$（3D）。

**为什么界“不取决于回环数”。** 回环 $f(\mathbf{x}_i,\mathbf{x}_j)$ 影响的 Bayes 树路径是 $\mathbf{x}_i,\mathbf{x}_j$ 到其 LCA。对*局部回环*（$\mathbf{x}_j$ 在 $\mathbf{x}_i$ 附近），LCA 很浅、路径很短；只有*全局回环*（如起点–终点闭合）才让路径延伸到根。多数实际 SLAM 的回环是局部的，故平均每步远低于最坏情况。Kaess 2012 在 Manhattan/M3500 数据集（$3500$ 位姿、$5598$ 条约束，Olson 等 2006）上以多个 2D 位姿图对比了批量与增量的每步耗时（Kaess 2012 Fig. 11、Fig. 14 [Kaess et al., 2012]），增量法的每步代价远低于批量重分解，与“受影响子集 $\ll$ 全图”的局部性一致。

<a id="sec-isam-complexity-table"></a>
### 对比表
<a id="tab-complexity"></a>

*表 14.9：增量/批量方法的复杂度对比（$N$ 状态数，$k$ 滑窗长）*

| 方法 | 每步复杂度 | 空间 |
|:---|:---|:---|
| EKF-SLAM | $O(N^2)$ | $O(N^2)$（稠密 $\boldsymbol{\Sigma}$） |
| iSAM1（Givens） | $O(\text{fill})$ $+$ 周期性批量尖峰 | $O(\mathrm{nnz}(\mathbf{R}))$ |
| iSAM2（2D 位姿图） | $\approx O(\sqrt N)$ | $O(\mathrm{nnz}(\mathbf{R}))$ |
| iSAM2（3D BA） | $\approx O(N^{2/3})$ | $O(\mathrm{nnz}(\mathbf{R}))$ |
| iSAM2（最坏，全图回环） | $O(N^{3/2})$ | 同上 |
| 滑窗 BA（VINS-Mono） | $O(k^3)$ | $O(k^2)$ |
| 批量 LM（g2o） | $O(N^{3/2})$/次 | 同上 |

> [!TIP]
> **洞见：跨领域类比：B 树索引更新（边界声明）**
>
> iSAM2 的复杂度结构类似数据库 B 树的索引更新：插入一条记录最坏需分裂 $O(\log N)$ 个节点，但平均只影响 $O(1)$ 个。同理，iSAM2 添加一个里程计因子平均只影响 $O(1)$ 个叶团；添加一个回环因子影响 $O(\sqrt N)$ 个团（到 LCA 的路径）。*边界*：B 树是平衡结构，路径恒 $O(\log N)$；Bayes 树的路径长度由图拓扑决定，最坏退化为整树。

> [!WARNING]
> **练习**
>
> 1.  用 [定理 14.4](#thm-planar-separator) 论证：2D 位姿图的批量 Cholesky 为 $O(N^{3/2})$（提示：嵌套剖分 $+$ 分隔符大小 $O(\sqrt N)$）。
>
> 2.  解释为什么 METIS 嵌套剖分在大图上常优于 COLAMD（提示：METIS 显式优化分隔符大小，产出更平衡、更矮的树）。
>
> 3.  给出一个回环拓扑使 iSAM2 退化为批量，并指出此时它相对纯批量的*额外*开销来自何处。

<a id="sec-isam-paradigm"></a>
## 从滤波链到 Bayes 树：增量平滑的范式切换
[第 1 章](01_状态估计作为概率推断.md) 已把滤波与平滑放在同一后验上比较。这里进一步说明：Bayes 树不是凭空出现的数据结构，而是*平滑后验在消元顺序下的概率骨架*。

**从链开始。** 最简单的链式系统 $x_0\to x_1\to\cdots\to x_T$。卡尔曼滤波只保留当前边缘，递推为

<a id="eq-kf-recursion"></a>

$$
p(x_k\mid z_{1:k})\propto p(z_k\mid x_k)\int p(x_k\mid x_{k-1})\,p(x_{k-1}\mid z_{1:k-1})\,dx_{k-1}, \tag{14.20}
$$

每次只向前传一条消息。若保留全轨迹并做 MAP，则

<a id="eq-chain-map"></a>

$$
\min_{x_{0:T}}\tfrac12\|x_0-\bar x_0\|^2_{P_0^{-1}}
  +\tfrac12\sum_{k=1}^{T}\|x_k-f(x_{k-1},u_{k-1})\|^2_{Q^{-1}}
  +\tfrac12\sum_{k=1}^{T}\|z_k-h(x_k)\|^2_{R^{-1}}, \tag{14.21}
$$

线性化后 Hessian 是*块三对角*（这正是 [第 2 章](02_批量最小二乘、递归与因子图.md) 的 [第 2.2 节](02_批量最小二乘、递归与因子图.md#sec-est-batch-recursive) 证明“批量 $=$ 前向递归”所用的稀疏结构）。对块三对角系统做 Cholesky，消元树是一条链，Bayes 树也退化为链：

<a id="tab-chain-views"></a>

*表 14.10：线性高斯链中的同一后验，五种表现*

| 结构           | 线性高斯链中的表现                      |
|:---------------|:----------------------------------------|
| 卡尔曼滤波     | 从左到右的前向消息                      |
| RTS 平滑       | 前向滤波 $+$ 从右到左回代 |
| 批量 Cholesky  | 分解块三对角信息矩阵                    |
| Bayes 树       | 一条由条件密度组成的链                  |
| iSAM2 wildfire | 链上只回代发生变化的一段                |

> [!TIP]
> **洞见：Bayes 树 $=$ RTS 平滑在一般稀疏图上的推广**
>
> 链式图的“前向滤波、后向平滑”只有一条路径；一般 SLAM 图有许多路径，Bayes 树把这些路径组织成可*局部更新*的条件独立子树。给定父团 separator 的值，子树与其余图条件独立——这正是增量更新能局部化的概率原因。

**回环如何破坏链式结构。** 在链上加回环 $f(x_0,x_3)$。消元 $x_0$ 时它同时连 $x_1$（里程计）与 $x_3$（回环），产出因子覆盖 $\{x_1,x_3\}$——这就是 fill-in。消元后 $x_3$ 穿透多层 separator：团仍串成一条链，但从 $x_0$ 到 $x_3$ 的每个团都多带一个 $x_3$，不再是“每团只依赖下一个邻居”的简单链。极端地，“全图回环”（连接首帧 $x_0$ 与末帧 $x_T$）迫使每个团的 separator 都含回环另一端的变量（按自然序消元时是末帧，逆序消元时是首帧）：树仍是一条深度约 $T$ 的链，但每团多一维 separator，回环处的更新要沿整条链一直传到根。

> [!TIP]
> **洞见：回环代价取决于“距离”而非“测量质量”**
>
> 回环在 Bayes 树上的代价**不取决于回环本身的测量精度**，而取决于*回环连接的两个变量在消元顺序中的距离*。相邻帧回环几乎免费（LCA 就是父团）；远帧回环代价正比于路径长度。这解释了为何 SLAM 对回环的处理策略差异巨大——频繁短距回环（走廊来回）廉价，长距闭合（绕一圈回起点）需特殊处理（多次 update、Dogleg、甚至批量精修）。

**为什么不维护协方差。** EKF 维护协方差 $\boldsymbol{\Sigma}$，回环会让交叉项把所有变量耦合。即便信息矩阵 $\boldsymbol{\Lambda}$ 稀疏，其逆 $\boldsymbol{\Sigma}=\boldsymbol{\Lambda}^{-1}$ 通常*稠密*。Bayes 树维护的是平方根信息（$\mathbf{R}$ 的结构），保稀疏。这就是增量平滑选择维护 $\boldsymbol{\Lambda}$ 的平方根而非 $\boldsymbol{\Sigma}$ 的原因。[表 14.11](#tab-dual-form) 把两种表示的操作代价对照清楚。

<a id="tab-dual-form"></a>

*表 14.11：信息形式与协方差形式的操作效率对偶*

| 操作 | 信息形式（$\boldsymbol{\Lambda}$） | 协方差形式（$\boldsymbol{\Sigma}$） |
|:---|:---|:---|
| 添加新因子 | $\boldsymbol{\Lambda}\mathrel{+}=\mathbf{J}_i^\top\boldsymbol{\Omega}_i\mathbf{J}_i$，局部加法 $O(1)$ | 需重算整个 $\boldsymbol{\Sigma}$，$O(N^2)$ |
| 边缘化变量 $x_j$ | Schur 补，产生 fill-in | 直接删行/列 $O(1)$ |
| 条件化（给定 $x_j$） | 直接删行/列 $O(1)$ | Schur 补 $O(N^2)$（只更新均值时 $O(N)$） |
| 查询单变量边缘协方差 | 沿路径回代 $O(\text{path}^2)$ | 直接读 $\boldsymbol{\Sigma}_{jj}$ $O(1)$ |

> [!TIP]
> **洞见：跨领域类比：信息/协方差对偶 $\approx$ 频域/时域对偶（边界声明）**
>
> 时域里卷积难、点乘易；频域里点乘易、卷积需逆变换。同理，信息形式里“添加约束（乘法）”易、“查询边缘（积分）”难；协方差形式反之。Bayes 树用*树结构*把两种操作的代价都压到中间地带——约 $O(\sqrt N)$。*边界*：该类比仅在“一种操作易/另一种难”的对偶层面成立，不涉及具体变换的线性性等性质。

<a id="tab-paradigm"></a>

*表 14.12：从滤波到 Bayes 树的工程范式切换*

| 问题         | 滤波思路               | Bayes 树思路               |
|:-------------|:-----------------------|:---------------------------|
| 新里程计     | 更新当前边缘           | 添加局部因子，更新叶附近团 |
| 大回环       | 改当前状态并传播协方差 | 拆受影响 top，重消元并回代 |
| 旧状态需修正 | 不自然（除非存历史）   | 原生支持                   |
| 协方差查询   | 当前易、历史难         | 需局部 marginal covariance |
| 实时性       | 每步固定               | 平均局部，最坏批量         |

这解释了 LIO-SAM 一类系统的设计：IMU 前端用 ESKF（[第 9 章](09_误差状态卡尔曼滤波.md)）传播高频状态，关键帧后端用 iSAM2 保留全局轨迹——前者解决高频预测，后者解决全局一致性。

> [!WARNING]
> **练习**
>
> 1.  对 $x_0-x_1-x_2-x_3$ 链写出 Bayes 网分解并画 Bayes 树；在链尾加 $x_4$，说明受影响团有哪些。
>
> 2.  加回环 $f(x_0,x_4)$，说明为何 LCA 变成根、更新范围扩到全树（这正是“增量退化为批量”的最小例子）。
>
> 3.  用 [表 14.11](#tab-dual-form) 解释 EKF 与 iSAM2 在“添加观测”与“查询任意变量协方差”上的代价为何恰好相反。

<a id="sec-isam-gtsam"></a>
## GTSAM 工程实践：API、参数与内部结构
本节的 GTSAM 用法以 Dellaert 的官方上手教程 [Dellaert, 2012]与库源码为准；该教程也是因子图建模（先验/里程计/路标/投影因子的搭建）的权威实操参考。

**API 与关键参数。** 头文件 `gtsam/nonlinear/ISAM2.h`、`ISAM2Params.h`、`ISAM2Result.h`、`ISAM2-impl.h`。`ISAM2Params` 关键字段见下表。

<a id="tab-isam2params"></a>

*表 14.13：ISAM2Params 关键字段*

| 字段 | 默认 | 含义 |
|:---|:---|:---|
| `optimizationParams` | GaussNewton | `variant<GaussNewton, Dogleg>Params` |
| `relinearizeThreshold` | `0.1` | double 或 `FastMap<char,Vector>`（分符号设） |
| `relinearizeSkip` | `10` | 每多少次 `update()` 检查一次 relin |
| `enableRelinearization` | `true` | 全局开关 |
| `evaluateNonlinearError` | `false` | 为 true 则 `errorBefore/After` 有值 |
| `factorization` | `CHOLESKY` | {`CHOLESKY`, `QR`} |
| `cacheLinearizedFactors` | `true` | 缓存 Jacobian；SmartFactor 场景建议 false |
| `findUnusedFactorSlots` | `false` | 删因子后复用 slot |

`update()` 完整签名（按位：新因子、新初值、待删因子下标、约束 key、不重线性化 key、额外重消元 key、强制重线性化）。返回 `ISAM2Result`，含 `variablesRelinearized`、`variablesReeliminated`、`factorsRecalculated`、`cliques`、`newFactorsIndices`（删因子时必需）、以及（开启时）`errorBefore/After`。

**代码：ISAM2 最小示例**

```cpp
#include <gtsam/nonlinear/ISAM2.h>
using namespace gtsam;

ISAM2Params p;
p.relinearizeThreshold   = 0.1;
p.relinearizeSkip        = 1;
p.factorization          = ISAM2Params::CHOLESKY;
p.cacheLinearizedFactors = true;
p.findUnusedFactorSlots  = true;
p.evaluateNonlinearError = true;
// Dogleg is more robust on bad initial guesses:
ISAM2DoglegParams dl; p.setOptimizationParams(dl);

ISAM2 isam(p);
NonlinearFactorGraph g; Values v0;
// ... add factors and initial values ...
ISAM2Result res = isam.update(g, v0);
Values est = isam.calculateEstimate();
Matrix C   = isam.marginalCovariance(X(k));   // per-variable cov
```

**代码：Python 绑定（gtsam $\ge$ 4.2）**

```python
import gtsam
from gtsam.symbol_shorthand import X

params = gtsam.ISAM2Params()
params.setRelinearizeThreshold(0.1)
params.setRelinearizeSkip(1)
isam = gtsam.ISAM2(params)

graph  = gtsam.NonlinearFactorGraph()
values = gtsam.Values()
# ... build factors and initial values ...
result   = isam.update(graph, values)
estimate = isam.calculateEstimate()
cov      = isam.marginalCovariance(X(0))
```

**内部数据结构。** `ISAM2` 主体是一棵 `BayesTree<GaussianBayesTreeClique>`，每个团（`GaussianBayesTreeClique`）含：一个 `GaussianConditional`（条件密度 $P(F_k\mid S_k)$，即 $\mathbf{R}$ 的行块 $[R_{FF}\,R_{FS}]$ 加 RHS $d_F$）、子团指针、以及 `cachedFactor`/`cachedSeparatorMarginal`（缓存边缘因子，用于 orphan 挂回）。其余成员：`theta_`（当前线性化点 $\Theta$）、`delta_`（当前增量 $\delta$）、`deltaNewton_`/`RgProd_`（Dogleg 专用）、`variableIndex_`（因子$\to$变量反向索引）、`nonlinearFactors_`（原始因子存档，供重线性化）、`linearFactors_`（缓存线性因子）、`fixedVariables_`（已 marginalize、不许 relin 的变量）。

**案例：LIO-SAM 的每帧流程。** `LIO-SAM/src/mapOptmization.cpp` 配置 `relinearizeThreshold`$=0.1$、`relinearizeSkip`$=1$（比默认激进 $10\times$），不设 `factorization`/Dogleg（即默认 GN）。每帧 `saveKeyFramesAndFactor()`：

**代码：LIO-SAM 每帧 update（saveKeyFramesAndFactor 摘要）**

```cpp
addOdomFactor();        // PriorFactor on X(0) + BetweenFactor<Pose3>
addGPSFactor();         // GPSFactor / translation-only PriorFactor<Pose3>
// addLoopFactor() lives in the correctPoses() path
isam->update(gtSAMgraph, initialEstimate);
isam->update();         // 2nd call: no new factors, one more sweep

if (aLoopIsClosed) {    // after a loop closure: 5 extra empty updates
    isam->update(); isam->update(); isam->update();
    isam->update(); isam->update();   // -> 7 update() calls total (6 of them empty)
}
gtSAMgraph.resize(0);
initialEstimate.clear();
isamCurrentEstimate = isam->calculateEstimate();
```

LIO-SAM *从不*调用 `marginalizeLeaves`——它持全轨迹在 iSAM2，随地图增大 `calculateEstimate()` 线性增长（这就是其 README 建议降速回放的根因）。

> [!WARNING]
> **练习**
>
> 1.  解释 LIO-SAM 为何在普通帧也调用两次 `update()`：第二次（无新因子）做了什么？
>
> 2.  `findUnusedFactorSlots`$=$`false` 且频繁删因子会怎样？为什么长期运行的系统应设 true？
>
> 3.  用 `ISAM2Result` 的哪几个字段可在线判断“本次 update 的更新范围”？各自的异常信号是什么？

<a id="sec-isam-compare"></a>
## 与其他方法的对比与工程选型
<a id="sec-isam-orbslam"></a>
### 为什么 ORB-SLAM3 不用 iSAM2
iSAM2 强在*全轨迹一致增量平滑*（LIO-SAM、Kimera-VIO），不强在*超大规模视觉 BA*（ORB-SLAM3 路线）。后者改用 g2o 局部 BA $+$ Schur 补，原因有五：

1.  **拓扑剧烈变动**：相机–路标可见性随 tracking 随机变化，iSAM2 的 `cacheLinearizedFactors` 假设因子稳定；频繁 remove$+$reinsert 代价高。

2.  **问题规模**：ORB-SLAM3 可持万级 MapPoint $+$ 千级关键帧，相机–点结构用 Schur 补比一般消元快得多。

3.  **回环策略不同**：ORB-SLAM3 用 Essential Graph（稀疏子图）$+$ Sim(3) PGO $+$ Full BA 三段式，把重投影 BA 与位姿图解耦；iSAM2 在同一张图里处理大回环反而易触发数值病态。

4.  **边缘化语义**：滑窗 VIO 想保留旧信息作先验；ORB-SLAM3 的取舍是宁可丢弃旧信息、也不保留可能已错的信息，iSAM2 的“全图保留”优势在它的设计里不必要。

5.  **历史与工程原因**：ORB-SLAM 自 2014 年起基于 g2o 并自定义边类型；换用 iSAM2 需要大量重写，收益并不明确。

<a id="sec-isam-horizontal"></a>
### 增量方法横向对比
<a id="tab-methods-compare"></a>

*表 14.14：Bayes 树与其他增量/批量方法对比（$L\approx O(\sqrt N)$ 2D / $O(N^{2/3})$ 3D）*

| 方法 | 每步时间 | 保留全图 / 回环 | 典型应用 |
|:---|:---|:---|:---|
| iSAM2（Bayes 树） [Kaess et al., 2012] | $O(L)$ | 是 / 原生 | GTSAM, LIO-SAM, Kimera-VIO |
| iSAM1（Givens QR） [Kaess et al., 2008] | $O(\text{fill})$ $+$ 批量尖峰 | 是 / 是 | 早期 SAM |
| EKF-SLAM [Smith et al., 1990] | $O(N^2)$ | 当前态 / 一致性差 | 历史 |
| 滑窗 BA（VINS-Mono） [Qin et al., 2018] | $O(k^3)$ | 否 / 外挂 4-DoF PGO | AR/VR, 无人机 |
| 批量 LM（SqrtSAM） [Dellaert et al., 2006] | $O(N^{3/2})$ | 是 / 是 | 离线 BA |
| SE-Sync [Rosen et al., 2019] | 低秩 SDP | 是（批量）/ 是 | 离线 PGO，全局$+$证书 |

**说明**：iSAM2 的 $O(\sqrt N)$ 特指稀疏 2D 位姿图*平均*情况；最坏（密集回环）退化为 $O(N^{3/2})$。

<a id="sec-isam-decision"></a>
### 工程选型决策
**用 iSAM2 的典型场景**：LiDAR SLAM 后端（关键帧 $2$–$10$ Hz、结构稀疏、偶尔回环）；固定延迟 VIO（滑窗$+$边缘化、每帧少量因子）；多传感器融合（IMU$+$GPS$+$LiDAR 异步因子、需全轨迹一致）；在线语义建图（需随时查询历史 pose 边缘协方差）。

**不适合 iSAM2 的场景**：纯视觉 BA（大量路标频繁出入，优先 Schur 补$+$局部 BA）；需全局最优保证（优先 SE-Sync$+$批量 LM）；高外点率需 GNC（优先批量 LM$+$`GncOptimizer`）；仅需当前帧位姿（优先 MSCKF 或 motion-only BA）；超大规模离线建图（优先分层$+$子图分割）。

<a id="tab-selection"></a>

*表 14.15：工程选型速查*

| 应用场景 | 推荐后端 | 原因 |
|:---|:---|:---|
| 自动驾驶 LiDAR SLAM | iSAM2（LIO-SAM 模式） | 关键帧稀疏、增量自然、需全轨迹 |
| AR/VR VIO | iSAM2 固定延迟（Kimera 模式） | 低延迟、滑窗边缘化控内存 |
| 无人机视觉 SLAM | 滑窗 BA（VINS-Mono 模式） | 特征频繁进出、不需全轨迹 |
| 手持三维重建 | ORB-SLAM3 $+$ 批量 BA | 需精确地图点、Schur 补高效 |
| 多机器人协作 | 本地 iSAM2 $+$ 全局分布式 PGO | 兼顾实时与全局一致 |
| 后处理精修（真值生成） | SE-Sync $+$ 批量 LM | 需证书保证全局最优 |

> [!TIP]
> **洞见：反事实：若所有 SLAM 都用 iSAM2 会怎样**
>
> ORB-SLAM3 的视觉 BA 每帧涉及约 $200$ 个 map point 的可见性变化——每帧大量 remove$+$reinsert 因子，iSAM2 的 `cacheLinearizedFactors` 反复失效，性能可能反而*差于*直接批量 Schur 补。这正是 ORB-SLAM3 选 g2o 而非 iSAM2 的原因。正确的工程直觉是：**因子图拓扑稳定时 iSAM2 的增量缓存优势最大；拓扑频繁变动时，批量方法的简单性反而更高效。**

<a id="sec-isam-pitfalls"></a>
## 常见陷阱与工程边界
下表汇总 iSAM2 工程中最常踩的坑（汇总自本章各处陷阱）。

<a id="tab-isam-pitfalls"></a>

*表 14.16：iSAM2 常见陷阱与对策*

| 陷阱 | 对策 |
|:---|:---|
| `relinearizeThreshold` 过松（0.1）：慢动作下 $\delta$ 几乎不越阈，线性化点长期得不到刷新 | LiDAR/视觉设 $0.01$–$0.1$；分符号设阈值向量 |
| `relinearizeSkip` 过大（默认 10）：即使越阈也要等 10 次 update 才刷新 | 实时系统设 $1$（LIO-SAM/Kimera/Visual-ISAM2 均如此） |
| `marginalizeLeaves` 报“not leaves”：消元顺序错致目标 key 还挂子树 | 用 `constrainedKeys` Group 0 推到叶；bug 复现时绕开批量边缘化（Issue \#1101） |
| SmartFactor 与边缘化冲突（#595/#1101/#1976） | `cacheLinearizedFactors`$=$false；或边缘化前固化为 JacobianFactor（Kimera 做法） |
| `update(g,v)` 缺初值 $\to$ `ValuesKeyDoesNotExist` | 新因子引用的每个 key 要么已在 isam、要么须在 `newTheta`；先 insert 再加因子 |
| `constrainedKeys` 组号反 $\to$ fill-in 爆炸 | 边缘化 key $=$ Group 0、其余 $=$ Group 1 |
| 非 LM、大回环 GN 一步过头 $\to$ 下次 update 发散 | 多次 `update()`；切 Dogleg；`force_relinearize`；回环因子包 Robust(Cauchy/DCS) |
| 初值差 $+$ wildfire 阈值 $\to$ 估计冻结 | `wildfireThreshold`$\le 0$（全量回代）；或 `force_relinearize` |
| `cacheLinearizedFactors` 误用：Jacobian 结构动态变（SmartFactor/GNC 权重） | 此类因子关闭缓存；或每次 update 删旧 slot 插新 |
| iSAM2 非线程安全：`calculateEstimate()` 与 `update()` 并行 | mutex 互斥（LIO-SAM 用 `std::mutex`） |
| `PriorFactor` 太松 $\to$ `IndeterminantLinearSystemException` | 首帧 $\sigma$ 给小量；IMU gravity 约束 roll/pitch；缺 yaw 用磁/GPS 航向 |
| `findUnusedFactorSlots`$=$false $+$ 频繁 remove $\to$ slot 单调增长 | 长期运行的系统一律设 true |

**工程边界小结（何时 iSAM2 不是最优）。** (1) 目标函数频繁*全局*变化（GNC、可学习鲁棒权重、全局退火）——破坏局部性，应转批量 LM/GN 外层（典型管线：在线 iSAM2$+$Huber/DCS，回环后导出 pose graph，离线 PCM$\to$GNC-TLS$\to$LM，再注入重置 iSAM2）。(2) 视觉 BA 路标拓扑高速变化——优先 g2o 局部 BA$+$Schur。(3) 强非线性$+$坏初值——多次 update$+$`force_relinearize`、或 Dogleg、或先 SE-Sync/GNC 初始化。(4) 边缘化变量非叶——用 `constrainedKeys` 推到前端；SmartFactor 破坏 key 顺序时固化或关缓存。(5) 协方差查询非免费——`marginalCovariance` 需沿路径回代，在线系统应只查关键变量。

<a id="sec-isam-parallel"></a>
## 进阶：并行推断与连续时间扩展
**Bayes 树上的并行推断。** 由可分离性（[表 14.3](#tab-bayes-tree-prop)）：给定 separator $S_k$，前沿 $F_k$ 与非后代 separator 变量条件独立，故*兄弟子树可并行消元/并行回代*。多机器人去中心化平滑由此展开：DDF-SAM [Cunningham et al., 2010]（每机器人维护局部 SAM，用约束因子图经 Schur 边缘化生成“凝聚”邻域因子并交换）；DDF-SAM 2.0 [Cunningham et al., 2013]（引入 anti-factor，即信息减法/降权，避免重复计数）。Certifiable 分布式 PGO（DC²-PGO [Tian et al., 2021]）用稀疏 SDP 松弛$+$黎曼块坐标下降$+$分布式对偶证书，证明与 SE-Sync 同样的精确性保证；Kimera-Multi [Tian et al., 2022] 在 $8$ 机器人、$8$ km 实时户外验证了局部 VIO$+$分布式 PGO$+$分布式 GNC 的完整栈。

**连续时间 SLAM 与 GP 先验。** 把轨迹视作高斯过程 $x(t)$、先验由线性时变 SDE 生成 [Barfoot et al., 2014]：若先验由 $\dot x(t)=\mathbf{A}(t)x(t)+\mathbf{v}(t)+\mathbf{L}(t)\mathbf{w}(t)$（$\mathbf{w}\sim\mathcal{GP}(0,\mathbf{Q}_c\delta(t-t'))$）生成，则在测量时刻 $\{t_k\}$ 上先验精度矩阵 $\mathbf{K}^{-1}$ 为*块三对角*（马尔可夫），MAP 信息矩阵仍“带状$+$测量稀疏”，标准 Cholesky $O(N)$ 完成（这与 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 的 [第 21.5 节](21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam) 同源）。白噪声加速度（WNOA）模型给出常速度 GP 因子；Mukadam 等给出增量版本，比未加此扩展的 iSAM2 快约 $3\times$。[第 21.5 节](21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam) 已完整推导离散转移矩阵 $\boldsymbol{\Phi}$ 与过程噪声 $\mathbf{Q}_k$，此处不赘。

## 本章常见误解汇总

| **常见误解** | **正确理解** |
|:---|:---|
| Bayes 树是另一种滤波器 | 它是全局平滑后验的条件分解 $\prod_k P(F_k\mid S_k)$（[式 (14.6)](#eq-bayes-tree-factor)） |
| iSAM2 每次只优化新变量 | 它重消元受影响团，必要时改旧变量（[第 14.5.1 节](#sec-isam-worked)） |
| 野火不更新就意味着变量不重要 | 只意味着本次 separator 变化低于阈值（[式 (14.17)](#eq-wildfire-bound)） |
| 增量一定比批量快 | 大回环/差初值/全图重线性化时接近批量（[第 14.11 节](#sec-isam-complexity)） |
| iSAM2 内置 LM 阻尼 | 默认纯 GN，无 $\lambda$；鲁棒性用 Dogleg/RISE（[第 14.10 节](#sec-isam-gn)） |
| Fluid Relinearization $=$ FEJ | 前者是效率启发式，后者是一致性保证，目标不同（[第 14.6 节](#sec-isam-fluid)） |
| wildfire 阈值是严格剪枝 | 数值启发式，与 relin 阈值朝相反方向权衡（[第 14.7 节](#sec-isam-wildfire)） |
| 消元树祖先 $=$ 每个 Cholesky 非零元 | 非零元给*直接*依赖，祖先是其*传递闭包*（[定理 14.1](#thm-liu)） |
| 条件密度只需均值关系 | $R_{jj}$（信息尺度）不可省，否则回代失尺度（[式 (14.4)](#eq-isam-cond)） |
| 非叶变量可直接 `marginalizeLeaves` | 须先用 `constrainedKeys` 旋转到叶（[第 14.9 节](#sec-isam-marg)） |
| GNC 可直接嵌进 iSAM2 | GNC 全局退火破坏局部性，应作批量后端（[第 14.15 节](#sec-isam-pitfalls)） |

## 本章小结

*表：符号表*

| 符号 | 含义 | 首次出现 |
|:---|:---|:---|
| $G=(\mathcal{F},\Theta,\mathcal{E})$ | 因子图（因子/变量/边） | [式 (14.1)](#eq-isam-joint) |
| $C_k=F_k:S_k$ | Bayes 树团（前沿 $:$ 分隔） | [定义 14.1](#def-bayes-tree) |
| $P(F_k\mid S_k)$ | 团条件密度；联合 $=\prod_k$ 之积 | [式 (14.6)](#eq-bayes-tree-factor) |
| $\mathbf{R},\boldsymbol{\Lambda}$ | 平方根信息因子 / 信息矩阵（$\boldsymbol{\Lambda}=\mathbf{R}^\top\mathbf{R}$） | [第 14.2.1 节](#sec-isam-elimination) |
| $R_{FF},R_{FS},d_F$ | 团内 $\mathbf{R}$ 行块与 RHS | [式 (14.14)](#eq-clique-cond) |
| $\delta,\ \delta_F,\delta_S$ | 增量（前沿/分隔分量） | [式 (14.15)](#eq-clique-bs) |
| $\Theta_j\oplus\delta_j$ | 右扰动 retraction（$=\boxplus$，[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)） | [式 (14.11)](#eq-fluid-relin) |
| $\beta$（`relinThreshold`） | Fluid Relinearization 阈值 | [式 (14.11)](#eq-fluid-relin) |
| $\alpha$（`wildfireThreshold`） | 野火回代阈值 | [算法 14.4](#algo-wildfire) |
| $L$ | 受影响子树大小 $\approx O(\sqrt N)/O(N^{2/3})$ | [表 14.9](#tab-complexity) |
| LCA | 最低公共祖先（决定回环影响范围） | [表 14.3](#tab-bayes-tree-prop) |

*表：定理/公式速查表*

| 定理 / 公式 | 一句话说明 | 对应 |
|:---|:---|:---|
| 一步消元 [式 (14.4)](#eq-isam-cond)、[式 (14.5)](#eq-isam-fnew) | 配方 $=$ 给 $\mathbf{R}$ 添一行 $+$ Schur 余因子 | [第 14.2.1 节](#sec-isam-elimination) |
| Bayes 树分解 [式 (14.6)](#eq-bayes-tree-factor) | $P(\Theta)=\prod_k P(F_k\mid S_k)$ | [定义 14.1](#def-bayes-tree) |
| 超节点等价 [式 (14.8)](#eq-supernode-equiv) | Bayes 团 $=$ Cholesky 超节点 $=$ 弦图最大团 | [定理 14.2](#thm-supernode-equiv) |
| 消元树祖先 [式 (14.7)](#eq-elim-tree-parent) | 非零$\Rightarrow$祖先（单向，传递闭包） | [定理 14.1](#thm-liu) |
| 行结构 [式 (14.9)](#eq-row-struct) | 受影响团 $=$ 到根的路径 | [第 14.3.2 节](#sec-isam-three-equiv) |
| 叶剪枝 [式 (14.10)](#eq-leaf-marg) | 删叶 $=$ 精确边缘化（$\int P(F\mid S)=1$） | [定理 14.3](#thm-leaf-marg) |
| iSAM2 单步 [算法 14.3](#algo-isam2-step) | top$+$relin$+$reorder$+$elim$+$graft$+$wildfire | [第 14.5 节](#sec-isam-algorithm) |
| Fluid relin [式 (14.11)](#eq-fluid-relin) | 只对 $\Vert \delta_j\Vert \ge\beta$ 重线性化 | [第 14.6 节](#sec-isam-fluid) |
| 团内回代 [式 (14.15)](#eq-clique-bs) | $\delta_F=R_{FF}^{-1}(d_F-R_{FS}\delta_S)$ | [第 14.8 节](#sec-isam-clique-algebra) |
| 野火界 [式 (14.17)](#eq-wildfire-bound) | $\Vert \Delta\delta_F\Vert \le\Vert R_{FF}^{-1}R_{FS}\Vert \,\Vert \Delta\delta_S\Vert $ | [第 14.8.2 节](#sec-isam-fs-split) |
| 复杂度 [定理 14.4](#thm-planar-separator) | 嵌套剖分 $\Rightarrow O(\sqrt N)$/$O(N^{2/3})$ | [第 14.11 节](#sec-isam-complexity) |
| GN 局部收敛 [式 (14.18)](#eq-gn-quadratic) | 好初值下 $\Vert \delta^{(k+1)}\Vert \le\rho\Vert \delta^{(k)}\Vert +C\Vert \delta^{(k)}\Vert ^2$（零残差时 $\rho=0$ 才二次） | [第 14.10 节](#sec-isam-gn) |

*表：知识点总表*

| \# | 知识点 | 核心要点 | 难度 |
|:--:|:---|:---|:---|
| 1 | 增量动机 | 批量每帧重算不可持续；变化是局部的 | $\bigstar\bigstar$ |
| 2 | 变量消元 $\to$ Bayes 网 | 配方一步消元 $=$ 给 $\mathbf{R}$ 添一行 | $\bigstar\bigstar\bigstar$ |
| 3 | Bayes 树 | 团 $=F:S$；$\prod_k P(F_k\mid S_k)$ | $\bigstar\bigstar$ |
| 4 | 超节点等价 | Bayes 团 $=$ 超节点 $=$ 弦图最大团 | $\bigstar\bigstar\bigstar$ |
| 5 | 关键性质 | 局部性/可分离/增量编辑/叶剪枝 | $\bigstar\bigstar$ |
| 6 | iSAM2 三个关键机制 | findAffectedTop / fluid relin / wildfire | $\bigstar\bigstar\bigstar$ |
| 7 | Fluid Relinearization | $\Vert \delta_j\Vert \ge\beta$ 才刷新；非 FEJ | $\bigstar\bigstar\bigstar\bigstar$ |
| 8 | Wildfire 回代 | separator 变化小则子树熄火 | $\bigstar\bigstar\bigstar$ |
| 9 | 团内回代 | $\delta_F=R_{FF}^{-1}(d_F-R_{FS}\delta_S)$；QR vs Cholesky | $\bigstar\bigstar\bigstar\bigstar$ |
| 10 | 增量边缘化 | 删叶精确；非叶须旋转到叶 | $\bigstar\bigstar\bigstar$ |
| 11 | 非 LM | 默认 GN；大回环多次 update / Dogleg | $\bigstar\bigstar\bigstar$ |
| 12 | 复杂度 | 嵌套剖分 $O(\sqrt N)$/$O(N^{2/3})$；不依回环数 | $\bigstar\bigstar\bigstar\bigstar$ |
| 13 | 范式切换 | Bayes 树 $=$ RTS 在一般图上的推广 | $\bigstar\bigstar\bigstar$ |
| 14 | 工程选型 | 拓扑稳定用 iSAM2；频繁变动用批量 | $\bigstar\bigstar$ |
| 15 | 并行/连续时间扩展 | 兄弟子树并行；GP 先验块三对角 | $\bigstar\bigstar\bigstar\bigstar$ |

## 延伸阅读

- **iSAM2 权威原文**：Kaess 等《iSAM2: Incremental Smoothing and Mapping Using the Bayes Tree》 [Kaess et al., 2012]——§III–IV 与 Alg. 2–8 是本章算法主线的完整出处（精读）。

- **Bayes 树首次提出**：Kaess 等 WAFR 2010 [Kaess et al., 2010]；**iSAM1**：Kaess 等 TRO 2008 [Kaess et al., 2008]（Givens 增量 QR 的最细节版）。

- **统一教材**：Dellaert–Kaess《Factor Graphs for Robot Perception》 [Dellaert et al., 2017] §5——把因子图/Bayes 树作为机器人感知的“一等语言”。

- **稀疏线代地基**：Davis《Direct Methods for Sparse Linear Systems》 [Davis, 2006] Ch.3–4（消元树、超节点、COLAMD）；Liu《The Role of Elimination Trees》 [Liu, 1990] Thm. 2.4。

- **复杂度数学源头**：Lipton–Rose–Tarjan《Generalized Nested Dissection》 [Lipton et al., 1979]（2D $O(N^{3/2})$ 界）。

- **批量与 GP-SLAM**：Barfoot《State Estimation for Robotics》 [Barfoot, 2024] Ch.9；连续时间 GP 先验 Barfoot–Tong–Särkkä [Barfoot et al., 2014]。

- **全局最优与分布式**：SE-Sync [Rosen et al., 2019]（PGO 证书）；DC²-PGO [Tian et al., 2021]、Kimera-Multi [Tian et al., 2022]（分布式）；信赖域增强 RISE [Rosen et al., 2014]。

## 本章与后续章节的关系

| 章节 | 关系 | 衔接点 |
|:---|:---|:---|
| [第 2 章](02_批量最小二乘、递归与因子图.md) 批量与因子图 | 本章是其“消元 $=$ 稀疏分解”（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）的增量化 | 因子图、变量消元、Schur 补 |
| [第 3 章](03_卡尔曼滤波与RTS平滑.md) 卡尔曼滤波与 RTS | 滤波 $=$ Bayes 树退化为链；RTS $=$ 链上双向回代 | [式 (14.20)](#eq-kf-recursion)、[式 (14.21)](#eq-chain-map) |
| [第 12 章](12_批量非线性最小二乘与因子图优化.md) 非线性优化 | 每个团内求解所用 GN/LM/Dogleg 内核 | [式 (14.18)](#eq-gn-quadratic)、[式 (14.19)](#eq-dogleg) |
| [《SLAM与感知》第 37 章](../SLAM与感知/08_激光SLAM.md) 激光 SLAM | LIO-SAM 后端纯用 iSAM2，回环后多次 update | [第 14.13 节](#sec-isam-gtsam) |
| [《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md) VIO | Kimera 用 IncrementalFixedLagSmoother$+$SmartFactor | [第 14.9 节](#sec-isam-marg) |

## 故障排查手册

1.  **症状**：回环后轨迹*仅局部变形*、远处不动。**原因**：wildfire 阈值过大或 update 次数不足（[第 14.7 节](#sec-isam-wildfire)）。**对策**：多跑 $3$–$6$ 次空 `update()`；降低 `wildfireThreshold`；开 `force_relinearize`。

2.  **症状**：每帧耗时*单调递增*。**原因**：Bayes 树根团膨胀 / factor slot 不复用（[第 14.11 节](#sec-isam-complexity)）。**对策**：打印 `ISAM2Result.cliques`；开 `findUnusedFactorSlots`；检查是否需 constrained ordering。

3.  **症状**：`marginalizeLeaves` 报“not leaves”。**原因**：constrained ordering 未把目标 key 推到叶（[第 14.9 节](#sec-isam-marg)）。**对策**：检查 Group 0/1；确认目标 key 无子树；照搬 `IncrementalFixedLagSmoother` 实现。

4.  **症状**：SmartFactor 相关崩溃（`InconsistentEliminationRequested`）。**原因**：缓存线性因子与 key 生命周期/顺序冲突（[第 14.9.4 节](#sec-isam-smartfactor)）。**对策**：关 `cacheLinearizedFactors`；边缘化前固化为 JacobianFactor；删旧重建。

5.  **症状**：`IndeterminantLinearSystemException` 或 Cholesky 崩溃。**原因**：gauge 自由度 / 先验过松 / 退化观测 / 坏回环（[第 14.8 节](#sec-isam-clique-algebra)）。**对策**：首帧先验 $\sigma$ 给小量；切 `factorization`$=$`QR`；检查 robust 权重与退化几何。

6.  **症状**：加了鲁棒核但外点仍拉坏图。**原因**：阈值单位理解错（残差是否已白化）。**对策**：确认残差已白化；先用保守阈值再逐步收紧；高外点率改批量 GNC。

<a id="sec-isam-swf"></a>
## 附录：滑动窗口边缘化的代数——固定延迟平滑的 MHE 数学补充
[第 14.9.3 节](#sec-isam-fixedlag) 已从 Bayes 树的角度把固定延迟平滑讲清：超时旧叶一删，其信息*已经*上传进父团 separator 的条件密度（[定理 14.3](#thm-leaf-marg)），故删叶在概率上是精确边缘化，在 MHE 语言里就是把窗口外历史无损压成窗左界上的一份到达代价（[洞见 14.6](#ins-fixedlag-mhe)）。本附录把这句“删叶 $=$ 边缘化 $=$ 压成先验”落到矩阵层面：当轨迹是一条运动链（信息阵块三对角）时，边缘化最旧态在数值上究竟做了什么、为何它维持常数时间。这既是 `IncrementalFixedLagSmoother` 的算法内核，也是滑动窗口滤波（SWF）与 VIO 滑窗边缘化（[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md)）共用的代数机件。一句话结论：**边缘化最旧态 $=$ 对其唯一邻接块做一次 Schur 补**——把被删态的信息压进邻接态、化成一个此后对窗内变量保持*常量*的高斯先验，无穷长历史于是浓缩为窗左界上的*一个*等效先验因子，这正是“定窗却不丢历史信息”的数值来由。

<a id="der-nlopt-swf"></a>

> [!NOTE]
> **推导 14.16：（选读）滑动窗口滤波：边缘化 $=$ Schur 补**
>
> SWF（Sibley 2006 [Sibley et al., 2010]）在固定大小窗内迭代 GN 并滑动以求在线常数时间——介于离线批量与在线 EKF 之间。设窗内批量方程 $(\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{H})\delta\mathbf{x}^\star=\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{e}$ 为块三对角（运动链）。缩窗欲移除最旧态 $\mathbf{x}_0$：朴素删除会丢信息（初态知识不再参与）；正确做法是*边缘化*——把窗内联合高斯（信息形式：$\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{H}$ 是信息阵、$\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{e}$ 是信息向量）对 $\mathbf{x}_0$ 边缘化。结果是对 $\mathbf{x}_1$ 块做 Schur 补：
>
>
> $$
> \mathbf{A}_{11}\to\mathbf{A}_{11}-\mathbf{A}_{10}\mathbf{A}_{00}^{-1}\mathbf{A}_{10}^\top,\qquad
>   \mathbf{b}_1\to\mathbf{b}_1-\mathbf{A}_{10}\mathbf{A}_{00}^{-1}\mathbf{b}_0,
> $$
>
>
> 即把被移除态的信息*压*进其邻接态（保留信息、不丢精度），$\mathbf{x}_0$ 出窗后在该窗迭代中保持常量。这与 [式 (12.27)](12_批量非线性最小二乘与因子图优化.md#eq-schur) 的 BA Schur 补、与变量消元（[第 12.7 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse)）是同一矩阵操作的不同应用。VIO 的滑窗边缘化（[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md)）即此。一般扩缩窗时，边缘化产生的“先验”块 $\bar{\mathbf{A}}_{kk}=\check{\boldsymbol{\Sigma}}_k^{-1}+\mathbf{F}_k^\top\boldsymbol{\Sigma}_{w,k+1}^{-1}\mathbf{F}_k+\mathbf{G}_k^\top\boldsymbol{\Sigma}_{v,k}^{-1}\mathbf{G}_k$ 与信息向量 $\bar{\mathbf{b}}_k$ 递归更新，其中等效先验信息 $\check{\boldsymbol{\Sigma}}_k^{-1}=\boldsymbol{\Sigma}_{w,k}^{-1}-\boldsymbol{\Sigma}_{w,k}^{-1}\mathbf{F}_{k-1}\bar{\mathbf{A}}_{k-1,k-1}^{-1}\mathbf{F}_{k-1}^\top\boldsymbol{\Sigma}_{w,k}^{-1}$（即上一步 Schur 补的对角块），它在窗内迭代时保持常量、无需重算——这正是 SWF 在线常数时间的关键 [Barfoot, 2024]。0849END

<a id="der-nlopt-swf-recursion"></a>

> [!NOTE]
> **推导 14.16：（选读）SWF 窗扩/窗缩的逐式递归块更新**
>
> 上一推导给出了“边缘化 $=$ Schur 补”的原理与递归先验块 $\bar{\mathbf{A}}_{kk},\check{\boldsymbol{\Sigma}}_k^{-1}$ 的最终形；这里把*每一次滑动*拆成“*窗扩*（右端加入新时刻）$\to$*窗缩*（左端 Schur 边缘化最老态）”两步，并逐式写出三对角块的递归更新，使其可直接照搬成代码。沿用 [表 12.13](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-appendix) 离散批量记号（$\mathbf{F}_k,\mathbf{G}_k$ 为运动/观测雅可比、$\mathbf{Q}_k',\mathbf{R}_k'$ 为相应噪声协方差、$\mathbf{e}_{v,k},\mathbf{e}_{y,k}$ 为运动/观测误差），并以窗长 $4$ 为例。
>
> *Step 1（初始窗）*。在初始窗 $\{\mathbf{x}_0,\dots,\mathbf{x}_3\}$ 上照常立批量 GN 方程并迭代收敛。因运动链只耦合相邻时刻，信息阵 $\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{H}$ *块三对角*：
>
>
> <a id="eq-nlopt-swf-init"></a>
>
> $$
> \underbrace{\begin{bmatrix}
> \bar{\mathbf{A}}_{00} & \mathbf{A}_{10}^\top & & \\
> \mathbf{A}_{10} & \mathbf{A}_{11} & \mathbf{A}_{21}^\top & \\
>  & \mathbf{A}_{21} & \mathbf{A}_{22} & \mathbf{A}_{32}^\top \\
>  & & \mathbf{A}_{32} & \mathbf{A}_{33}
> \end{bmatrix}}_{\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{H}}
> \begin{bmatrix}\delta\mathbf{x}_0^\star\\ \delta\mathbf{x}_1^\star\\ \delta\mathbf{x}_2^\star\\ \delta\mathbf{x}_3^\star\end{bmatrix}
> =\begin{bmatrix}\bar{\mathbf{b}}_0\\ \mathbf{b}_1\\ \mathbf{b}_2\\ \mathbf{b}_3\end{bmatrix}, \tag{14.22}
> $$
>
>
> 其对角块 $\bar{\mathbf{A}}_{00}=\check{\boldsymbol{\Sigma}}_0^{-1}+\mathbf{F}_0^\top\mathbf{Q}_1^{\prime-1}\mathbf{F}_0+\mathbf{G}_0^\top\mathbf{R}_0^{\prime-1}\mathbf{G}_0$ 含*初始先验信息* $\check{\boldsymbol{\Sigma}}_0^{-1}$（给定）、$\mathbf{A}_{10}=-\mathbf{Q}_1^{\prime-1}\mathbf{F}_0$。
>
> *Step 2（窗扩：右端加入 $\mathbf{x}_4$）*。引入下一时刻 $\mathbf{x}_4$、并入最新输入与观测，只在右下角*追加一行一列*（新块 $\mathbf{A}_{44},\mathbf{A}_{43}$ 与 $\mathbf{b}_4$ 全新，$\mathbf{A}_{33},\mathbf{b}_3$ 因新增运动项需重算），三对角结构*不破*：
>
>
> <a id="eq-nlopt-swf-expand"></a>
>
> $$
> \begin{bmatrix}
> \bar{\mathbf{A}}_{00} & \mathbf{A}_{10}^\top & & & \\
> \mathbf{A}_{10} & \mathbf{A}_{11} & \mathbf{A}_{21}^\top & & \\
>  & \mathbf{A}_{21} & \mathbf{A}_{22} & \mathbf{A}_{32}^\top & \\
>  & & \mathbf{A}_{32} & \mathbf{A}_{33} & \mathbf{A}_{43}^\top \\
>  & & & \mathbf{A}_{43} & \mathbf{A}_{44}
> \end{bmatrix}
> \begin{bmatrix}\delta\mathbf{x}_0^\star\\ \delta\mathbf{x}_1^\star\\ \delta\mathbf{x}_2^\star\\ \delta\mathbf{x}_3^\star\\ \delta\mathbf{x}_4^\star\end{bmatrix}
> =\begin{bmatrix}\bar{\mathbf{b}}_0\\ \mathbf{b}_1\\ \mathbf{b}_2\\ \mathbf{b}_3\\ \mathbf{b}_4\end{bmatrix}. \tag{14.23}
> $$
>
>
> **这正是“新增帧平凡”的代数证据**（这句结论的工程侧讲解在 SLAM 卷 [《SLAM与感知》第 46.6.1 节](../SLAM与感知/17_设计一个视觉SLAM系统.md#sec-sys-slidewindow)）：加帧只是把块三对角阵向右下延拓一格，无 fill-in。此时窗长临时为 $5$。
>
> *Step 3（窗缩：左端边缘化 $\mathbf{x}_0$）*。为保持窗长，须移除最老态 $\mathbf{x}_0$。*朴素删除*（直接划掉 $\mathbf{x}_0$ 的行列）会丢初态信息；*正确做法*是把 [式 (14.23)](#eq-nlopt-swf-expand) 的信息形高斯对 $\mathbf{x}_0$ 边缘化，即对 $\mathbf{x}_1$ 块做 Schur 补（$\mathbf{x}_0$ 只与 $\mathbf{x}_1$ 相邻，故只污染 $(1,1)$ 块与 $\mathbf{b}_1$）：
>
>
> <a id="eq-nlopt-swf-contract"></a>
>
> $$
> \begin{bmatrix}
> \underbrace{\mathbf{A}_{11}-\mathbf{A}_{10}\bar{\mathbf{A}}_{00}^{-1}\mathbf{A}_{10}^\top}_{\textstyle\bar{\mathbf{A}}_{11}} & \mathbf{A}_{21}^\top & & \\
> \mathbf{A}_{21} & \mathbf{A}_{22} & \mathbf{A}_{32}^\top & \\
>  & \mathbf{A}_{32} & \mathbf{A}_{33} & \mathbf{A}_{43}^\top \\
>  & & \mathbf{A}_{43} & \mathbf{A}_{44}
> \end{bmatrix}
> \begin{bmatrix}\delta\mathbf{x}_1^\star\\ \delta\mathbf{x}_2^\star\\ \delta\mathbf{x}_3^\star\\ \delta\mathbf{x}_4^\star\end{bmatrix}
> =\begin{bmatrix}\underbrace{\mathbf{b}_1-\mathbf{A}_{10}\bar{\mathbf{A}}_{00}^{-1}\bar{\mathbf{b}}_0}_{\textstyle\bar{\mathbf{b}}_1}\\ \mathbf{b}_2\\ \mathbf{b}_3\\ \mathbf{b}_4\end{bmatrix}. \tag{14.24}
> $$
>
>
> 对比朴素删除版（缺 $-\mathbf{A}_{10}\bar{\mathbf{A}}_{00}^{-1}\mathbf{A}_{10}^\top$ 与 $-\mathbf{A}_{10}\bar{\mathbf{A}}_{00}^{-1}\bar{\mathbf{b}}_0$ 两项），[式 (14.24)](#eq-nlopt-swf-contract) 让 $\bar{\mathbf{A}}_{00},\mathbf{A}_{10},\bar{\mathbf{b}}_0$ *仍参与解*——信息没丢。关键：**边缘化只在被删态*唯一*的邻接块（这里 $(1,1)$）产生填充，三对角性保持**，故窗内仍可享稀疏求解（[第 12.6 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-solve)）。这与“删*关键帧*致路标块 fill-in（致命）”形成对照（箭头稀疏结构见 [第 12.8 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-ba)；为什么删关键帧比删路标麻烦、OKVIS 等系统怎么工程补救，见 SLAM 卷 [《SLAM与感知》第 46.6.1 节](../SLAM与感知/17_设计一个视觉SLAM系统.md#sec-sys-slidewindow)）：在*纯运动链*（无共享路标）里，被删态只接邻一个态，Schur 补不破三对角；BA 里被删关键帧接邻*多个共视路标*，才会在路标块间撒下 fill-in。
>
> *Step 4（一般递归式）*。窗反复滑动后，第 $k$ 个时刻成为窗的左边界，其对角块 $\bar{\mathbf{A}}_{kk}$ 与信息向量 $\bar{\mathbf{b}}_k$ 由上一次边缘化*递归*给出（把 [式 (14.24)](#eq-nlopt-swf-contract) 的 $0\to k{-}1$、$1\to k$ 一般化）：
>
>
> <a id="eq-nlopt-swf-rec"></a>
> <a id="eq-nlopt-swf-Akk"></a>
> <a id="eq-nlopt-swf-bk"></a>
> <a id="eq-nlopt-swf-Pk"></a>
> <a id="eq-nlopt-swf-ck"></a>
>
> $$
> \begin{align*}
> \bar{\mathbf{A}}_{kk} &= \check{\boldsymbol{\Sigma}}_k^{-1}+\mathbf{F}_k^\top\mathbf{Q}_{k+1}^{\prime-1}\mathbf{F}_k+\mathbf{G}_k^\top\mathbf{R}_k^{\prime-1}\mathbf{G}_k, \tag{14.25a} \\
> \bar{\mathbf{b}}_k &= \mathbf{c}_k+\check{\boldsymbol{\Sigma}}_k^{-1}\mathbf{e}_{v,k}-\mathbf{F}_k^\top\mathbf{Q}_{k+1}^{\prime-1}\mathbf{e}_{v,k+1}+\mathbf{G}_k^\top\mathbf{R}_k^{\prime-1}\mathbf{e}_{y,k}, \tag{14.25b} \\
> \check{\boldsymbol{\Sigma}}_k^{-1} &= \mathbf{Q}_k^{\prime-1}-\mathbf{Q}_k^{\prime-1}\mathbf{F}_{k-1}\,\bar{\mathbf{A}}_{k-1,k-1}^{-1}\,\mathbf{F}_{k-1}^\top\mathbf{Q}_k^{\prime-1}, \tag{14.25c} \\
> \mathbf{c}_k &= \mathbf{Q}_k^{\prime-1}\mathbf{F}_{k-1}\,\bar{\mathbf{A}}_{k-1,k-1}^{-1}\Big(\mathbf{c}_{k-1}+\check{\boldsymbol{\Sigma}}_{k-1}^{-1}\mathbf{e}_{v,k-1}+\mathbf{G}_{k-1}^\top\mathbf{R}_{k-1}^{\prime-1}\mathbf{e}_{y,k-1}\Big), \tag{14.25d}
> \end{align*}
> $$
>
>
> 以 $\mathbf{c}_0=\mathbf{0}$、$\check{\boldsymbol{\Sigma}}_0^{-1}=$ 给定初始信息阵起步。其中 [式 (14.25c)](#eq-nlopt-swf-Pk) 即上一步 Schur 补*对角块*（边缘化在 $(k,k)$ 块留下的等效*先验信息*），[式 (14.25d)](#eq-nlopt-swf-ck) 是其对应的*先验信息向量*修正——二者正是被边缘化的左侧历史*压缩成*的一个“等效先验因子”，把无穷长历史浓缩为窗左界上的*一个*高斯先验（与 EKF 把历史压进单一均值/协方差同构，但 SWF 仍*迭代*窗内多个时刻、只锁定*出窗*态的线性化点）。
>
> *Step 5（关键性质：常量先验）*。最要紧的一点：$\bar{\mathbf{A}}_{kk}$ 与 $\bar{\mathbf{b}}_k$ 中来自边缘化的 $\check{\boldsymbol{\Sigma}}_k^{-1}$ 与 $\mathbf{c}_k$ *只依赖已出窗、已被锁定线性化点的态*，故对当前窗内变量而言是*常量*：窗内 GN *迭代重线性化*时它们**无需重算**，每滑一步只新做一次 Schur 补。正是这一点把每步代价固定为*与轨迹长度无关的常数时间*，使 SWF 成为批量平滑（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map)）的在线、定窗工程化形态——介于离线全批量与单时刻 IEKF（$=$ 窗长 $1$、且只迭代校正步）之间，亦即 STEAM/固定滞后平滑（fixed-lag smoothing，[第 21.5 节](21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam)）的核心机理。0895END

<a id="alg-nlopt-swf"></a>

> [!NOTE]
> **算法 14.5：滑动窗滤波（SWF）：窗扩–窗缩滑动循环**
>
> 给窗长 $W$、初始先验 $\{\check{\mathbf{x}}_0,\check{\boldsymbol{\Sigma}}_0^{-1}\}$。 (1) **初始窗**：在 $\{\mathbf{x}_0,\dots,\mathbf{x}_{W-1}\}$ 上立块三对角批量 GN [式 (14.22)](#eq-nlopt-swf-init)，迭代收敛； (2) **窗扩**：纳入新时刻 $\mathbf{x}_{k+W}$，按 [式 (14.23)](#eq-nlopt-swf-expand) 在右下追加 $\mathbf{A}_{k+W,k+W},\mathbf{A}_{k+W,k+W-1},\mathbf{b}_{k+W}$（临时窗长 $W{+}1$）； (3) **窗缩**：对最老态 $\mathbf{x}_k$ 做 Schur 边缘化 [式 (14.24)](#eq-nlopt-swf-contract)，把 $\bar{\mathbf{A}}_{kk}^{-1}$ 压进邻接块、得新左界的常量先验 $\check{\boldsymbol{\Sigma}}_{k+1}^{-1},\mathbf{c}_{k+1}$（[式 (14.25c)](#eq-nlopt-swf-Pk)、[式 (14.25d)](#eq-nlopt-swf-ck)）；锁定出窗态 $\mathbf{x}_k$ 的线性化点并输出其估计； (4) **迭代新窗**：在 $\{\mathbf{x}_{k+1},\dots,\mathbf{x}_{k+W}\}$ 上迭代 GN 到收敛（先验块 [式 (14.25)](#eq-nlopt-swf-rec) 视为常量、不重算）； (5) $k\leftarrow k+1$，回到 (2)，直至数据耗尽。 **要点**：输出取窗*最左*（出窗）态可纳入未来信息但引入延迟；要低延迟可取窗内较新态。窗长 $1$ 且只迭代校正步即退化为 IEKF（[定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map)）。

### 到达代价：MHE 视角下“边缘化 $=$ 先验块”的问题级定理身份

以上把滑窗边缘化的*矩阵*机件讲清（边缘化最旧态 $=$ 对其唯一邻接块做一次 Schur 补，[14.16](#der-nlopt-swf)）——这是*线性代数级*的叙述。控制文献用*到达代价*（arrival cost）给同一件事一个*问题级*的定理身份：窗口外全部历史对估计的影响，可以被一个函数**无损**压缩，线性高斯时该函数就是二次型、其中心与权恰按卡尔曼递推演化 [陈虹, 2013; Rawlings et al., 2020]。这正是 [洞见 14.6](#ins-fixedlag-mhe) 所援引的*滚动时域估计*（Moving Horizon Estimation, MHE）三条结论的出处，本节沿陈虹 [陈虹, 2013]第 8 章把它们坐实。**记号映射（就地声明）**：该源的观测 $y$、协方差 $Q/R$、初始先验 $(\bar{x}_0,P_0)$ 对应本书 $\mathbf{z}$、$\boldsymbol{\Sigma}_{\mathbf{w}}/\boldsymbol{\Sigma}_{\mathbf{v}}$、$(\check{\mathbf{x}}_0,\check{\mathbf{P}}_0)$，其过程噪声经矩阵 $B$ 进入（$BQB^\top$ 对应本书 $\boldsymbol{\Sigma}_{\mathbf{w}}$，下取 $B=\mathbf{I}$ 即 [式 (3.5)](03_卡尔曼滤波与RTS平滑.md#eq-lg-model) 的加性形式）；该源在时刻 $k$ 用数据 $\mathbf{z}_{0:k-1}$ 估计 $\mathbf{x}_k$，是*一步预测子*（predictor）形式，故其“估计与协方差”对应本书的*先验* $\check{\mathbf{x}},\check{\mathbf{P}}$ 而非后验；本节沿源取时不变 $\mathbf{A},\mathbf{C}$ 与零输入（含 $\mathbf{u}_k$ 时均值式补一项 $+\mathbf{u}$、协方差式不变，对照 [式 (3.12)](03_卡尔曼滤波与RTS平滑.md#eq-kf-predict)），并设 $\check{\mathbf{P}}_0,\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}}$ 正定。

<a id="def-arrival-cost"></a>

> [!TIP]
> **定义 14.4：全信息估计与到达代价**
>
> 对线性高斯系统 [式 (3.5)](03_卡尔曼滤波与RTS平滑.md#eq-lg-model)，允许附加逐时刻的*凸约束* $\mathbf{x}_j\in\mathbb{X}$、$\mathbf{x}_{j+1}-\mathbf{A}\mathbf{x}_j\in\mathbb{W}$、$\mathbf{z}_j-\mathbf{C}\mathbf{x}_j\in\mathbb{V}$（$\mathbb{X},\mathbb{W},\mathbb{V}$ 为闭凸集；不设约束时取全空间）。*全信息估计*（full information estimation, FIE）指用**全部**历史数据求解
>
>
> <a id="eq-fie-cost"></a>
>
> $$
> \min_{\mathbf{x}_{0:k}}\ J_{0:k}(\mathbf{x}_{0:k})
>   =\|\mathbf{x}_0-\check{\mathbf{x}}_0\|_{\check{\mathbf{P}}_0^{-1}}^2
>   +\sum_{j=0}^{k-1}\Big(\|\mathbf{x}_{j+1}-\mathbf{A}\mathbf{x}_j\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2
>   +\|\mathbf{z}_j-\mathbf{C}\mathbf{x}_j\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2\Big) \tag{14.26}
> $$
>
>
> （过程项即 $\|\mathbf{w}_j\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2$ 的轨迹参数化写法）——不带约束时它正是 [第 1 章](01_状态估计作为概率推断.md) 的批量 MAP 目标（纯定位、无路标）。时刻 $j$ 的*到达代价*定义为“带终端约束的历史最小代价”：
>
>
> <a id="eq-arrival-cost"></a>
>
> $$
> \Theta_j(\mathbf{x})\;:=\;\min_{\substack{\mathbf{x}_{0:j}\ \text{满足上述约束}\\ \mathbf{x}_j=\mathbf{x}}}\ J_{0:j}(\mathbf{x}_{0:j}),
>   \qquad\text{（不可行时约定 }\Theta_j(\mathbf{x})=+\infty\text{）}, \tag{14.27}
> $$
>
>
> 即系统在满足全部约束的前提下，于时刻 $j$ *到达*状态 $\mathbf{x}$ 所需付出的最小历史代价 [陈虹, 2013]。

**记号提醒（就地声明）**：本章正文用 $\Theta$ 记因子图的变量集；此处 $\Theta_j(\cdot)$ 专指到达代价函数，勿混。

<a id="thm-arrival-cost-fie"></a>

> [!WARNING]
> **定理 14.5：到达代价把全信息估计无损压缩进固定窗口**
>
> 对任意窗口长 $1\le N\le k$，全信息问题 [式 (14.26)](#eq-fie-cost) 与固定窗口问题
>
>
> <a id="eq-mhe-cost"></a>
>
> $$
> \min_{\mathbf{x}_{k-N:k}}\ \Theta_{k-N}(\mathbf{x}_{k-N})
>   +\sum_{j=k-N}^{k-1}\Big(\|\mathbf{x}_{j+1}-\mathbf{A}\mathbf{x}_j\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2
>   +\|\mathbf{z}_j-\mathbf{C}\mathbf{x}_j\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2\Big)
>   \quad\text{s.t. 窗口内约束} \tag{14.28}
> $$
>
>
> **等价**：二者最优值相等；窗口问题的最优解拼上 $\Theta_{k-N}$ 在其起点处的达成历史，即为全信息问题的最优轨迹（特别地，两者给出同一 $\hat{\mathbf{x}}_k$）。换言之，窗口外全部数据对估计的影响被*无损*压缩在函数 $\Theta_{k-N}(\cdot)$ 里——*与是否有约束无关* [陈虹, 2013]。

> [!NOTE]
> **证明**
>
> 目标 [式 (14.26)](#eq-fie-cost) 与逐时刻约束都按时间可加/可分：$J_{0:k}=J_{0:k-N}+[\text{窗口段各项}]$，且窗口段只依赖 $\mathbf{x}_{k-N:k}$。于是对全变量的最小化可嵌套：先固定 $\mathbf{x}_{k-N}$ 对 $\mathbf{x}_{0:k-N-1}$ 最小化——按定义 [式 (14.27)](#eq-arrival-cost) 这一层的最小值就是 $\Theta_{k-N}(\mathbf{x}_{k-N})$——再对 $\mathbf{x}_{k-N:k}$ 最小化，即 [式 (14.28)](#eq-mhe-cost)（这是*前向*动态规划：把“历史”卷进值函数，与 [《控制理论》第 72 章](../控制理论/01_控制导论.md) 最优控制里把“未来”卷进值函数的*后向* DP 呈镜像）。内层最小值的达成由二次目标与闭凸约束保证。0949END

这给了“边缘化 $=$ 先验块”一个**问题级**（而非仅线性代数级）的根据：到达代价是历史数据的*充分摘要*。全部难点只剩一处——$\Theta_j$ 一般没有解析式。下面的定理说明：*线性高斯无约束*时它恰是二次型，而且就是 KF。

<a id="thm-mhe-kf"></a>

> [!WARNING]
> **定理 14.6：线性无约束：到达代价恰是 KF 先验；$N=1$ 的 MHE 就是 KF**
>
> 设系统线性高斯、无约束（$\mathbb{X},\mathbb{W},\mathbb{V}$ 取全空间）。则：
>
> 1.  每个到达代价都是**精确**二次型
>
>
> <a id="eq-arrival-quadratic"></a>
>
> $$
> \Theta_j(\mathbf{x})=\|\mathbf{x}-\check{\mathbf{x}}_j\|_{\check{\mathbf{P}}_j^{-1}}^2+c_j,
>     \qquad c_j\ \text{与}\ \mathbf{x}\ \text{无关；} \tag{14.29}
> $$
>
>
> 2.  其中心与权恰满足卡尔曼滤波的“校正 $+$ 预测”合成一步递推
>
>
> <a id="eq-arrival-mean"></a>
> <a id="eq-arrival-riccati"></a>
>
> $$
> \begin{align*}
> \check{\mathbf{x}}_{j+1}&=\mathbf{A}\check{\mathbf{x}}_j+\mathbf{A}\check{\mathbf{P}}_j\mathbf{C}^\top\big(\mathbf{C}\check{\mathbf{P}}_j\mathbf{C}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}\big)^{-1}\big(\mathbf{z}_j-\mathbf{C}\check{\mathbf{x}}_j\big), \tag{14.30} \\
> \check{\mathbf{P}}_{j+1}&=\boldsymbol{\Sigma}_{\mathbf{w}}+\mathbf{A}\Big(\check{\mathbf{P}}_j-\check{\mathbf{P}}_j\mathbf{C}^\top\big(\mathbf{C}\check{\mathbf{P}}_j\mathbf{C}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}\big)^{-1}\mathbf{C}\check{\mathbf{P}}_j\Big)\mathbf{A}^\top, \tag{14.31}
> \end{align*}
> $$
>
>
>     对照 [式 (3.12)](03_卡尔曼滤波与RTS平滑.md#eq-kf-predict)、[式 (3.13)](03_卡尔曼滤波与RTS平滑.md#eq-kf-gain)、[式 (3.14)](03_卡尔曼滤波与RTS平滑.md#eq-kf-correct)：[式 (14.30)](#eq-arrival-mean) 即 $\check{\mathbf{x}}_{j+1}=\mathbf{A}\hat{\mathbf{x}}_j$，[式 (14.31)](#eq-arrival-riccati) 即 $\check{\mathbf{P}}_{j+1}=\mathbf{A}\hat{\mathbf{P}}_j\mathbf{A}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$（括号内正是对称形式的后验 $\hat{\mathbf{P}}_j=\check{\mathbf{P}}_j-\mathbf{K}_j\mathbf{S}_j\mathbf{K}_j^\top$）；
>
> 3.  于是：用*精确*到达代价的 MHE 对任意 $N$ 都恒等于全信息估计（[定理 14.5](#thm-arrival-cost-fie)）；取 $N=1$、并以前一步估计为先验中心时，MHE 的逐步求解与卡尔曼滤波**逐式相同** [陈虹, 2013]。
>
> （源为时不变系统；时变时把 $\mathbf{A},\mathbf{C}$ 换成 $\mathbf{A}_j,\mathbf{C}_j$ 逐式同型，推导未用时不变性。）

<a id="der-mhe-arrival"></a>

> [!NOTE]
> **推导 14.16：到达代价二次型的逐步计算（陈虹 8.2.5 路线）**
>
> **第一步（起步：$k=1$ 的全信息解）.** 目标 $J_{0:1}=\|\mathbf{z}_0-\mathbf{C}\mathbf{x}_0\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2+\|\mathbf{w}_0\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2+\|\mathbf{x}_0-\check{\mathbf{x}}_0\|_{\check{\mathbf{P}}_0^{-1}}^2$（$\mathbf{w}_0=\mathbf{x}_1-\mathbf{A}\mathbf{x}_0$）。对 $(\mathbf{x}_0,\mathbf{w}_0)$ 求驻点：
>
>
> $$
> \big(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1}\big)\mathbf{x}_0^\ast
>   =\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{z}_0+\check{\mathbf{P}}_0^{-1}\check{\mathbf{x}}_0,
>   \qquad \mathbf{w}_0^\ast=\mathbf{0},
> $$
>
>
> 经矩阵求逆引理（SMW，同 [定理 3.2](03_卡尔曼滤波与RTS平滑.md#thm-kf) 后所注）化开，得 $\check{\mathbf{x}}_1:=\mathbf{A}\mathbf{x}_0^\ast=\mathbf{A}\check{\mathbf{x}}_0+\mathbf{A}\check{\mathbf{P}}_0\mathbf{C}^\top(\mathbf{C}\check{\mathbf{P}}_0\mathbf{C}^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}(\mathbf{z}_0-\mathbf{C}\check{\mathbf{x}}_0)$——正是 KF 的“校正 $+$ 预测”一步。 **第二步（$\Theta_1$ 的拉格朗日计算）.** 对 $\Theta_1(\mathbf{x})=\min\{J_{0:1}:\mathbf{x}_1=\mathbf{x}\}$ 引乘子 $\boldsymbol{\lambda}$，驻点条件为
>
>
> $$
> \boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\mathbf{w}_0+\boldsymbol{\lambda}=\mathbf{0},\qquad
>   \big(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1}\big)(\mathbf{x}_0-\mathbf{x}_0^\ast)+\mathbf{A}^\top\boldsymbol{\lambda}=\mathbf{0},\qquad
>   \mathbf{A}\mathbf{x}_0+\mathbf{w}_0=\mathbf{x}.
> $$
>
>
> 由前两条解出 $\mathbf{w}_0=-\boldsymbol{\Sigma}_{\mathbf{w}}\boldsymbol{\lambda}$、$\mathbf{x}_0-\mathbf{x}_0^\ast=-(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1})^{-1}\mathbf{A}^\top\boldsymbol{\lambda}$，代入第三条并用 $\check{\mathbf{x}}_1=\mathbf{A}\mathbf{x}_0^\ast$：
>
>
> $$
> \check{\mathbf{x}}_1-\mathbf{x}
>   =\underbrace{\Big[\boldsymbol{\Sigma}_{\mathbf{w}}+\mathbf{A}\big(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1}\big)^{-1}\mathbf{A}^\top\Big]}_{=:\ \check{\mathbf{P}}_1}\boldsymbol{\lambda},
> $$
>
>
> SMW 把中间的逆化为 $(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1})^{-1}=\check{\mathbf{P}}_0-\check{\mathbf{P}}_0\mathbf{C}^\top(\mathbf{C}\check{\mathbf{P}}_0\mathbf{C}^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}\mathbf{C}\check{\mathbf{P}}_0$，故 $\check{\mathbf{P}}_1$ 恰是 [式 (14.31)](#eq-arrival-riccati) 取 $j=0$。把 $\boldsymbol{\lambda}=\check{\mathbf{P}}_1^{-1}(\check{\mathbf{x}}_1-\mathbf{x})$ 代回“关于最优点配方后”的目标（$J_{0:1}=\|\mathbf{w}_0\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2+\boldsymbol{\Delta}^\top(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1})\boldsymbol{\Delta}+c_1$，$\boldsymbol{\Delta}:=\mathbf{x}_0-\mathbf{x}_0^\ast$，交叉项因 $\mathbf{x}_0^\ast$ 的驻点性消失），两个平方项合并组装出
>
>
> $$
> \Theta_1(\mathbf{x})
>   =(\mathbf{x}-\check{\mathbf{x}}_1)^\top\check{\mathbf{P}}_1^{-1}\big[\boldsymbol{\Sigma}_{\mathbf{w}}+\mathbf{A}\big(\mathbf{C}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{C}+\check{\mathbf{P}}_0^{-1}\big)^{-1}\mathbf{A}^\top\big]\check{\mathbf{P}}_1^{-1}(\mathbf{x}-\check{\mathbf{x}}_1)+c_1
>   =\|\mathbf{x}-\check{\mathbf{x}}_1\|_{\check{\mathbf{P}}_1^{-1}}^2+c_1.
> $$
>
>
> **第三步（归纳）.** 对 [式 (14.26)](#eq-fie-cost) 取 $k=j+1$ 施行 [定理 14.5](#thm-arrival-cost-fie) 的同一嵌套论证（$N=1$），得到达代价的*一步递推*：$\Theta_{j+1}(\mathbf{x})=\min_{\mathbf{x}_j}\{\|\mathbf{z}_j-\mathbf{C}\mathbf{x}_j\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2+\|\mathbf{x}-\mathbf{A}\mathbf{x}_j\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2+\Theta_j(\mathbf{x}_j)\}$。把 $\Theta_j$ 的二次型代入并丢掉常数 $c_j$，该问题与第一、二步*完全同形*——先验 $(\check{\mathbf{x}}_j,\check{\mathbf{P}}_j)$ 代替 $(\check{\mathbf{x}}_0,\check{\mathbf{P}}_0)$、数据 $\mathbf{z}_j$ 代替 $\mathbf{z}_0$——故 [式 (14.30)](#eq-arrival-mean)、[式 (14.31)](#eq-arrival-riccati) 对一切 $j$ 递推成立，且 $N=1$ 的 MHE 每步解出的估计正是 KF 的输出。

[^1]: 此 BA flops 仅为数量级直觉、非精确：未严格追踪系数与量纲，具体常数以实际稀疏结构与实现为准。

[^2]: 量级直觉、非精确：二次项主导的“迭代次数指数化”只在 $C\|\delta^{(0)}\|<1$ 且 $\rho$ 可以忽略时成立；误差降到 $\rho/C$ 量级以下后，收敛速率改由线性项 $\rho$ 决定。此处仅说明收敛很快，具体数值以实际残差曲率为准。

[^3]: 每步 $O(\sqrt N)$/$O(N^{2/3})$ 系由分隔符大小推导的工程估计（量级直觉，非精确闭式）：Kaess 2012 原文只给出纯探索 $O(1)$ 与一般批量 $O(N^{3/2})$（引 Krauthausen 2006），并未逐 2D/3D 给出每步 $\sqrt N$/$N^{2/3}$ 的闭式。
