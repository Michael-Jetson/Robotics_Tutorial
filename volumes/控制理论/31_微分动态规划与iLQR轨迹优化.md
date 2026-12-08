<a id="ch-ddp-ilqr"></a>
# 第 31 章　微分动态规划与 iLQR 轨迹优化

> 所属卷：[《控制理论》](README.md) · 数值最优控制与可达性

高维强非线性机器人系统——例如机械臂（$n=14$）、四足机器人（$n=24\sim 36$）与人形全身动力学（$n=60\sim 74$）——的轨迹生成与非线性模型预测控制（NMPC），都需要在几十毫秒乃至几毫秒的时间预算内求解有限时域最优控制问题。回顾本卷第三部建立的三套最优控制工具：庞特里亚金极小值原理（[第 14 章](14_变分法深化与庞特里亚金极大值原理.md)）给出两点边值必要条件，但打靶初值敏感且只产开环控制序列；动态规划与 Hamilton–Jacobi–Bellman（HJB）方程（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)）虽然在全状态空间给出全局最优闭环律，却在六维以上遭遇指数级维数灾难；线性二次调节器（LQR，[第 16 章](16_LQR、LQG与Riccati方程深度解析.md)）虽有线性于时域长度的黎卡提递推，但要求动力学线性、代价二次且不含不等式约束。第五部讨论了将非线性最优控制直接转录为大规模稀疏非线性规划（NLP）的通用路径（[第 30 章](30_数值最优控制、显式MPC与工程实现.md)），然而通用稀疏求解器不直接输出局部状态反馈增益，且冷启动开销较大。

**微分动态规划**（Differential Dynamic Programming, DDP）及其高斯–牛顿简化版**迭代线性二次调节器**（iterative LQR, iLQR）利用控制问题的时间马尔可夫结构给出了一条兼具高效率与闭环反馈结构的局部迭代路线：围绕当前标称轨迹，将每一步 Bellman 最优性极小化作二阶泰勒展开，化为一个局部时变 LQR 子问题；反向黎卡提扫描以 $O(N)$ 时间复杂度算出前馈修正步与局部状态反馈增益，随后通过真实非线性动力学的前向滚动与回溯线搜索生成更优的新标称轨迹。本章系统建立无约束与带约束 DDP/iLQR 家族的数学原理、收敛阶分析、信赖域正则化、多段射击缺陷闭合、李群流形推广及其与序列二次规划（SQP）的统一谱系。

> [!NOTE]
> **注：本章记号与符号约定**
>
> 状态记为 $\mathbf{x}_k\in\mathbb{R}^n$（流形情形 $\mathbf{x}_k\in\mathcal{M}$），控制输入记为 $\mathbf{u}_k\in\mathbb{R}^m$，离散时间动力学记为 $\mathbf{x}_{k+1}=\mathbf{f}(\mathbf{x}_k,\mathbf{u}_k)$（下标 $k\in\{0,\dots,N-1\}$ 专指离散时间步），阶段代价记为 $\ell(\mathbf{x}_k,\mathbf{u}_k)$，终端代价记为 $\ell_f(\mathbf{x}_N)$。标量值函数 $V_k(\mathbf{x})$ 的梯度列向量与 Hessian 矩阵分别记为 $\mathbf{V}_{x,k}\in\mathbb{R}^n$、$\mathbf{V}_{xx,k}\in\mathbb{R}^{n\times n}$，在不致混淆时以撇号简记下一时刻系数 $\mathbf{V}_x'\equiv\mathbf{V}_{x,k+1}$、$\mathbf{V}_{xx}'\equiv\mathbf{V}_{xx,k+1}$；局部动作值函数 $Q_k(\delta\mathbf{x},\delta\mathbf{u})$ 的一阶与二阶导数系数相应记为 $\mathbf{Q}_x\in\mathbb{R}^n$、$\mathbf{Q}_u\in\mathbb{R}^m$、$\mathbf{Q}_{xx}\in\mathbb{R}^{n\times n}$、$\mathbf{Q}_{ux}\in\mathbb{R}^{m\times n}$、$\mathbf{Q}_{uu}\in\mathbb{R}^{m\times m}$（对称块 $\mathbf{Q}_{xu}=\mathbf{Q}_{ux}^\top$）。
>
> 为避免符号冲突并衔接全书约定，特此明确四点：
>
> 1.  **前馈步与时间步消歧**：局部控制修正的前馈向量用粗体小写 $\mathbf{k}_k\in\mathbb{R}^m$，局部反馈增益矩阵用粗体大写 $\mathbf{K}_k\in\mathbb{R}^{m\times n}$，普通斜体下标 $k$ 仅表示离散时刻。
>
> 2.  **状态反馈正负号桥接**：本卷状态反馈默认采用负反馈约定 $\mathbf{u}=-\mathbf{K}_{\mathrm{LQR}}\mathbf{x}$（闭环矩阵 $\mathbf{A}_{\mathrm{cl}}=\mathbf{A}-\mathbf{B}\mathbf{K}_{\mathrm{LQR}}$）；DDP 文献通行将局部增量控制律写作 $\delta\mathbf{u}_k^\star=\mathbf{k}_k+\mathbf{K}_k\delta\mathbf{x}_k$，其中 $\mathbf{K}_k=-\mathbf{Q}_{uu,k}^{-1}\mathbf{Q}_{ux,k}$ 已将负号吸收进矩阵内部，故在线性二次特例下满足 $\mathbf{K}_k=-\mathbf{K}_{\mathrm{LQR}}$。
>
> 3.  **最优控制哈密顿量约定**：与第三部各章一致，本章采用极小化哈密顿量 $H_k(\mathbf{x}_k,\mathbf{u}_k,\boldsymbol{\lambda}_{k+1})=\ell(\mathbf{x}_k,\mathbf{u}_k)+\boldsymbol{\lambda}_{k+1}^\top\mathbf{f}(\mathbf{x}_k,\mathbf{u}_k)$，协态 $\boldsymbol{\lambda}_k=\mathbf{V}_{x,k}$；离散伴随递推即 [第 14 章](14_变分法深化与庞特里亚金极大值原理.md) 的 [式 (14.30)](14_变分法深化与庞特里亚金极大值原理.md#eq-pmp-discrete)。
>
> 4.  **正则化参数与李群右扰动**：信赖域阻尼与增广拉格朗日罚因子记为 $\mu\ge 0$，库仑摩擦系数单记为 $\mu_{\mathrm{fric}}$；李群流形状态遵循《数学基础》卷（[第 7 章](../数学基础/07_李群与李代数.md)）的右扰动与右差分约定 $\mathbf{x}=\bar{\mathbf{x}}\oplus\delta\boldsymbol{\xi}=\bar{\mathbf{x}}\,\mathrm{Exp}(\delta\boldsymbol{\xi})$、$\delta\boldsymbol{\xi}=\mathbf{x}\ominus\bar{\mathbf{x}}=\mathrm{Log}(\bar{\mathbf{x}}^{-1}\mathbf{x})$。

<a id="sec-ddp-thought"></a>
## 非线性轨迹优化与微分动态规划思想
<a id="sec-ddp-ocp"></a>
### 离散最优控制与单射击表述
给定初始状态 $\mathbf{x}_0\in\mathbb{R}^n$ 与预测时域步数 $N$，考虑离散时间有限时域最优控制问题（OCP）：

<a id="eq-ddp-ocp"></a>

$$
\min_{\mathbf{u}_{0:N-1}}\ J(\mathbf{u}_{0:N-1})=\sum_{k=0}^{N-1}\ell(\mathbf{x}_k,\mathbf{u}_k)+\ell_f(\mathbf{x}_N)
  \quad\text{s.t.}\quad \mathbf{x}_{k+1}=\mathbf{f}(\mathbf{x}_k,\mathbf{u}_k),\quad k=0,\dots,N-1, \tag{31.1}
$$

其中离散状态转移映射 $\mathbf{f}:\mathbb{R}^n\times\mathbb{R}^m\to\mathbb{R}^n$ 通常由连续时间状态方程经数值积分（如显式 Euler、半隐式辛积分或四阶 Runge–Kutta，见 [第 30.4.1 节](30_数值最优控制、显式MPC与工程实现.md#sec-mpcnum-integration)）得到；路径与输入不等式约束暂留至 [第 31.9 节](#sec-ddp-constr-proj) 引入。

经典 DDP 采用**单射击**（single-shooting）表述：将控制序列 $U=(\mathbf{u}_0,\dots,\mathbf{u}_{N-1})\in\mathbb{R}^{Nm}$ 视为唯一独立决策变量，状态序列 $\mathbf{x}_{1:N}$ 通过前向递推 $\mathbf{x}_{k+1}=\mathbf{f}(\mathbf{x}_k,\mathbf{u}_k)$ 逐拍消去，从而把 [式 (31.1)](#eq-ddp-ocp) 化为 $\mathbb{R}^{Nm}$ 上的无约束非线性优化问题。如果直接对总代价 $J(U)$ 组装稠密 $Nm\times Nm$ Hessian 矩阵再用稠密牛顿法求解，单次分解开销高达 $O(N^3 m^3)$。DDP 的核心洞察是：**借助 Bellman 最优性原理沿时间轴逐拍分解该 $Nm$ 维耦合问题，将其拆成 $N$ 个首尾相接的 $m$ 维局部二次规划**，从而把每次迭代的时间复杂度严格压至关于时域线性的 $O(N)$。

> [!CAUTION]
> **陷阱：决策变量更少并不意味着数值条件更好**
>
> 单射击表述只有 $Nm$ 个自由变量，表面上比同时保留状态与控制的直接多段射击（$N(n+m)$ 个变量）规模更小。但是在长时域且开环含不稳定模态（增长率 $\lambda>0$）的系统（例如人形机器人倒立平衡）中，单射击消去状态后约化 Hessian 的条件数会按 $\mathrm{e}^{2\lambda T}$ 随总时长 $T$ 指数膨胀，微小的早期输入扰动在末端引发剧烈非线性失真。将轨迹切分为多段并保留节点动力学缺陷的多段射击变体（如 FDDP，见 [第 31.10 节](#sec-ddp-fddp)）把指数增长摊薄到单步步长 $\mathrm{e}^{2\lambda T/N}$，显著扩大了收敛吸引盆。

<a id="sec-ddp-idea"></a>
### 沿标称轨迹的 Bellman 二阶展开
根据动态规划的 Bellman 最优性原理（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)），从第 $k$ 步起的最优剩余代价（值函数）满足精确后向递推关系：

$$
V_k(\mathbf{x})=\min_{\mathbf{u}}\Bigl\{\ell(\mathbf{x},\mathbf{u})+V_{k+1}\bigl(\mathbf{f}(\mathbf{x},\mathbf{u})\bigr)\Bigr\},\qquad V_N(\mathbf{x})=\ell_f(\mathbf{x}).
$$

对于一般非线性映射 $\mathbf{f}$ 与非二次代价 $\ell$，$V_k(\mathbf{x})$ 没有有限参数闭式表达式，在全空间打网格存储会立刻撞上 $O(M^n)$ 的维数灾难。

DDP 将上述全局函数递推改写为**围绕单条标称轨迹的局部二阶递推**（关于最小骨架的直观铺垫亦见 [第 1.4.7 节](01_控制导论.md#sec-ctrl-ilqr-ddp)）：给定当前标称控制序列 $\bar{\mathbf{u}}_{0:N-1}$ 及其前向滚动产生的标称状态轨迹 $\bar{\mathbf{x}}_{0:N}$（满足 $\bar{\mathbf{x}}_{k+1}=\mathbf{f}(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$），我们不再追问全空间各处的 $V_k(\mathbf{x})$，只追问在标称点 $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$ 的邻域 $(\bar{\mathbf{x}}_k+\delta\mathbf{x}_k,\bar{\mathbf{u}}_k+\delta\mathbf{u}_k)$ 内值函数如何变化。将 Bellman 右端对 $(\delta\mathbf{x}_k,\delta\mathbf{u}_k)$ 展开至二阶泰勒多项式后，每一步关于 $\delta\mathbf{u}_k$ 的极小化都退化为严格的二次型求驻点，解析给出仿射修正律 $\delta\mathbf{u}_k^\star=\mathbf{k}_k+\mathbf{K}_k\delta\mathbf{x}_k$，代回即可得到当前步值函数的局部梯度与 Hessian $(\mathbf{V}_{x,k},\mathbf{V}_{xx,k})$。存储需求由此从指数级 $O(M^n)$ 骤降至 $O(N n^2)$。

之所以选择二阶展开而非一阶或三阶，是由收敛速度、闭环结构与计算代价共同决定的：若只保留一阶展开，算法退化为沿伴随梯度的最速下降法 $\delta\mathbf{u}_k=-\alpha\mathbf{Q}_{u,k}$，不仅在病态曲率下收敛极慢，而且完全丢失状态反馈矩阵 $\mathbf{K}_k$；若保留至三阶展开，则需要计算四阶导数张量（$O(n^4)$ 规模）且每步子问题失去凸二次结构。二阶展开恰好在保持子问题闭式可解的同时提供局部二次（或超线性）收敛率与天然的时变线性反馈律。

> [!CAUTION]
> **陷阱：局部二阶近似不等于最终解只有二阶近似精度**
>
> 初学者常误以为“DDP 用二次函数近似值函数，因此求出的最优轨迹只是一个粗糙近似”。事实上，二次近似仅用于构造每次迭代的搜索步方向；随着标称轨迹不断更新并收敛到不动点 $\mathbf{k}_k=\mathbf{0}$，标称点处的一阶导数严格满足 $\mathbf{Q}_{u,k}=\mathbf{0}$，这与离散时间庞特里亚金极小值原理的一阶必要条件完全等价。因此，在光滑无约束问题上，DDP 收敛得到的轨迹是原非线性最优控制问题的精确局部极值解。

<a id="sec-ddp-history"></a>
### 发展脉络与代表性工作
微分动态规划由 Mayne 于 1966 年提出 [Mayne, 1966]，并在 Jacobson 与 Mayne 1970 年的专著中建立系统理论 [Jacobson et al., 1970]。Pantoja 于 1988 年证明离散时间 DDP 的反向传播精确等价于对整条轨迹最优性条件作逐阶段分块牛顿消元（stagewise Newton） [de O. Pantoja, 1988]；Liao 与 Shoemaker 于 1991 年给出严格的局部二次收敛证明 [Liao et al., 1991]。Li 与 Todorov 于 2004 年提出舍弃动力学二阶导数张量的 iLQR [Li et al., 2004]，大幅降低了高维机器人的单步求导成本。此后，Tassa、Erez 与 Todorov（2012）引入状态空间 Levenberg–Marquardt 正则化与修正线搜索 [Tassa et al., 2012]，并于 2014 年与 Mansard 合作提出处理输入箱约束的投影牛顿 Box-DDP [Tassa et al., 2014]，推动该算法成为复杂多刚体实时控制的主力求解器 [Neunert et al., 2018]。近年的核心进展集中在一般约束与可行性扩展：Howell 等（2019）提出结合增广拉格朗日与投影牛顿精炼的 ALTRO [Howell et al., 2019]；Mastalli 等（2020, 2022）提出支持不可行初值热启动的多段射击可行性驱动算法 FDDP 与 Box-FDDP（开源库 Crocoddyl） [Mastalli et al., 2020; Mastalli et al., 2022]；Jallet 等（2025）提出将原始–对偶内点/增广拉格朗日步直接嵌入单次黎卡提扫描的 ProxDDP [Jallet et al., 2025]。

<a id="sec-ddp-backward"></a>
## 后向传播与局部动作值函数展开
在单射击框架下，标称轨迹满足 $\bar{\mathbf{x}}_{k+1}=\mathbf{f}(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$。下面从终端 $k=N$ 向起点 $k=0$ 逐项推导局部动作值函数 $Q_k(\delta\mathbf{x},\delta\mathbf{u})$ 的二阶泰勒展开系数及其黎卡提递推公式。

<a id="sec-ddp-Q-deriv"></a>
### 局部动作值函数的二阶展开推导
在第 $k$ 拍标称点 $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$ 处引入状态偏差 $\delta\mathbf{x}=\mathbf{x}_k-\bar{\mathbf{x}}_k$ 与输入偏差 $\delta\mathbf{u}=\mathbf{u}_k-\bar{\mathbf{u}}_k$，定义减去零阶标称值之后的**局部动作值函数增量**（使 $Q_k(\mathbf{0},\mathbf{0})=0$）：

<a id="eq-ddp-Qdef"></a>

$$
Q_k(\delta\mathbf{x},\delta\mathbf{u})\triangleq
  \ell(\bar{\mathbf{x}}_k+\delta\mathbf{x},\bar{\mathbf{u}}_k+\delta\mathbf{u})
  +V_{k+1}\!\bigl(\mathbf{f}(\bar{\mathbf{x}}_k+\delta\mathbf{x},\bar{\mathbf{u}}_k+\delta\mathbf{u})\bigr)
  -\Bigl[\ell(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)+V_{k+1}(\bar{\mathbf{x}}_{k+1})\Bigr]. \tag{31.2}
$$

我们要将 $Q_k(\delta\mathbf{x},\delta\mathbf{u})$ 展开到关于 $(\delta\mathbf{x},\delta\mathbf{u})$ 的二阶项：

$$
Q_k(\delta\mathbf{x},\delta\mathbf{u})\approx
  \mathbf{Q}_x^\top\delta\mathbf{x}+\mathbf{Q}_u^\top\delta\mathbf{u}
  +\frac{1}{2}\begin{bmatrix}\delta\mathbf{x}\\\delta\mathbf{u}\end{bmatrix}^\top
  \begin{bmatrix}\mathbf{Q}_{xx}&\mathbf{Q}_{xu}\\\mathbf{Q}_{ux}&\mathbf{Q}_{uu}\end{bmatrix}
  \begin{bmatrix}\delta\mathbf{x}\\\delta\mathbf{u}\end{bmatrix},
$$

由于光滑二阶导数对称（$\mathbf{Q}_{xu}=\mathbf{Q}_{ux}^\top$），只需确定五组独立导数系数 $(\mathbf{Q}_x,\mathbf{Q}_u,\mathbf{Q}_{xx},\mathbf{Q}_{ux},\mathbf{Q}_{uu})$（文献中常连同 $\mathbf{Q}_{xu}$ 统称为分块系数）。推导按复合函数链式法则分四步完成：

**第一步：展开阶段代价 $\ell$。** 在 $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$ 处取二阶泰勒近似（下标表示在该标称点求值的偏导数）：

$$
\ell(\bar{\mathbf{x}}_k+\delta\mathbf{x},\bar{\mathbf{u}}_k+\delta\mathbf{u})-\ell(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)
  \approx \boldsymbol{\ell}_x^\top\delta\mathbf{x}+\boldsymbol{\ell}_u^\top\delta\mathbf{u}
  +\frac{1}{2}\delta\mathbf{x}^\top\boldsymbol{\ell}_{xx}\delta\mathbf{x}
  +\delta\mathbf{u}^\top\boldsymbol{\ell}_{ux}\delta\mathbf{x}
  +\frac{1}{2}\delta\mathbf{u}^\top\boldsymbol{\ell}_{uu}\delta\mathbf{u}.
$$

对常见的可分二次跟踪代价，交叉导数 $\boldsymbol{\ell}_{ux}=\mathbf{0}$，但在功率惩罚或接触力耦合代价中 $\boldsymbol{\ell}_{ux}\neq\mathbf{0}$，故保留一般形式。

**第二步：展开离散动力学 $\mathbf{f}$ 至二阶。** 记下一拍状态偏差 $\delta\mathbf{x}'\triangleq\mathbf{f}(\bar{\mathbf{x}}_k+\delta\mathbf{x},\bar{\mathbf{u}}_k+\delta\mathbf{u})-\bar{\mathbf{x}}_{k+1}\in\mathbb{R}^n$。对 $\mathbf{f}$ 的第 $i$ 个分量函数 $f^{(i)}:\mathbb{R}^n\times\mathbb{R}^m\to\mathbb{R}$（$i=1,\dots,n$）作二阶展开，其联合 Hessian 矩阵分块记为 $\nabla^2 f^{(i)}=\begin{psmallmatrix}\mathbf{f}_{xx}^{(i)}&(\mathbf{f}_{ux}^{(i)})^\top\\\mathbf{f}_{ux}^{(i)}&\mathbf{f}_{uu}^{(i)}\end{psmallmatrix}$，拼成三阶导数张量算子 $\mathcal{F}$ 后写作：

<a id="eq-ddp-fexp"></a>

$$
\delta\mathbf{x}' = \mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u}
  +\frac{1}{2}\begin{bmatrix}\delta\mathbf{x}\\\delta\mathbf{u}\end{bmatrix}^\top
  \mathcal{F}
  \begin{bmatrix}\delta\mathbf{x}\\\delta\mathbf{u}\end{bmatrix}
  +O\bigl(\|(\delta\mathbf{x},\delta\mathbf{u})\|^3\bigr), \tag{31.3}
$$

其中 $\mathbf{f}_x=\frac{\partial\mathbf{f}}{\partial\mathbf{x}}\in\mathbb{R}^{n\times n}$、$\mathbf{f}_u=\frac{\partial\mathbf{f}}{\partial\mathbf{u}}\in\mathbb{R}^{n\times m}$ 为一阶灵敏度雅可比，二次项的第 $i$ 个分量为 $\frac{1}{2}\delta\mathbf{x}^\top\mathbf{f}_{xx}^{(i)}\delta\mathbf{x}+\delta\mathbf{u}^\top\mathbf{f}_{ux}^{(i)}\delta\mathbf{x}+\frac{1}{2}\delta\mathbf{u}^\top\mathbf{f}_{uu}^{(i)}\delta\mathbf{u}$。

**第三步：代入下一时刻值函数二阶近似。** 由后向归纳假设，第 $k+1$ 步值函数围绕 $\bar{\mathbf{x}}_{k+1}$ 的一阶梯度 $\mathbf{V}_x'$ 与二阶 Hessian $\mathbf{V}_{xx}'$ 已知（终端初值为 $\mathbf{V}_{x,N}=\nabla\ell_f(\bar{\mathbf{x}}_N)$，$\mathbf{V}_{xx,N}=\nabla^2\ell_f(\bar{\mathbf{x}}_N)$）：

$$
V_{k+1}(\bar{\mathbf{x}}_{k+1}+\delta\mathbf{x}')-V_{k+1}(\bar{\mathbf{x}}_{k+1})
  \approx (\mathbf{V}_x')^\top\delta\mathbf{x}'+\frac{1}{2}(\delta\mathbf{x}')^\top\mathbf{V}_{xx}'\delta\mathbf{x}'.
$$

将 [式 (31.3)](#eq-ddp-fexp) 代入上式并截断至 $(\delta\mathbf{x},\delta\mathbf{u})$ 的二阶项：第一项 $(\mathbf{V}_x')^\top\delta\mathbf{x}'$ 既通过线性部分贡献 $(\mathbf{V}_x')^\top(\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u})$，又通过动力学二次项贡献张量缩并 $\frac{1}{2}\sum_{i=1}^n(\mathbf{V}_x')_i(\cdot)^\top\nabla^2 f^{(i)}(\cdot)$；第二项 $\frac{1}{2}(\delta\mathbf{x}')^\top\mathbf{V}_{xx}'\delta\mathbf{x}'$ 在截断到二阶时只需保留 $\delta\mathbf{x}'$ 的一阶线性项，给出合同变换 $\frac{1}{2}(\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u})^\top\mathbf{V}_{xx}'(\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u})$。

**第四步：按阶次合并同类项。** 将阶段代价展开与未来值函数展开逐项相加，即得完整 DDP 的局部动作值函数导数系数：

<a id="eq-ddp-Q6"></a>

$$
\boxed{\;
  \begin{aligned}
    \mathbf{Q}_x &= \boldsymbol{\ell}_x+\mathbf{f}_x^\top\mathbf{V}_x', &
    \mathbf{Q}_u &= \boldsymbol{\ell}_u+\mathbf{f}_u^\top\mathbf{V}_x', \\
    \mathbf{Q}_{xx} &= \boldsymbol{\ell}_{xx}+\mathbf{f}_x^\top\mathbf{V}_{xx}'\mathbf{f}_x+\sum_{i=1}^n(\mathbf{V}_x')_i\,\mathbf{f}_{xx}^{(i)}, &
    \mathbf{Q}_{ux} &= \boldsymbol{\ell}_{ux}+\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_x+\sum_{i=1}^n(\mathbf{V}_x')_i\,\mathbf{f}_{ux}^{(i)}, \\
    \mathbf{Q}_{uu} &= \boldsymbol{\ell}_{uu}+\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_u+\sum_{i=1}^n(\mathbf{V}_x')_i\,\mathbf{f}_{uu}^{(i)}. &&
  \end{aligned}\;} \tag{31.4}
$$

后三式末尾的求和项 $\sum_{i=1}^n(\mathbf{V}_x')_i\mathbf{f}_{\bullet\bullet}^{(i)}$ 是完整 DDP 独有的动力学二阶曲率项；省去这三项即得到 iLQR（[第 31.3 节](#sec-ddp-ilqr-gn)）。

<a id="sec-ddp-tensor"></a>
### 动力学三阶张量缩并的几何含义
理解张量缩并项 $\sum_{i=1}^n(\mathbf{V}_x')_i\mathbf{f}_{uu}^{(i)}$ 的物理机制，只需看其中两个因子的配对：$(\mathbf{V}_x')_i$ 是未来代价对第 $i$ 个状态分量的灵敏度（即协态分量），度量“该状态往正方向偏一点会让未来代价涨多少”；$\mathbf{f}_{uu}^{(i)}\in\mathbb{R}^{m\times m}$ 则是第 $i$ 个状态分量对控制输入的二阶曲率矩阵。如果未来代价对第 $i$ 维状态高度敏感（$|(\mathbf{V}_x')_i|$ 很大），同时控制对该状态具有显著的非线性弯曲效应（例如大倾角下重力矩或科氏力随姿态正余弦剧烈变化），那么二者相乘就会显著改变当前步的局部曲率矩阵 $\mathbf{Q}_{uu}$ 与 $\mathbf{Q}_{xx}$。反之，当采样步长 $\Delta t$ 很短使离散映射接近仿射，或者轨迹已逼近零残差目标点使 $\mathbf{V}_x'\to\mathbf{0}$ 时，张量缩并项自动趋于微小。

> [!TIP]
> **洞见：高维机器人中张量缩并的算力账本**
>
> 计算矩阵乘积 $\mathbf{f}_x^\top\mathbf{V}_{xx}'\mathbf{f}_x$ 的浮点开销为 $O(n^3)$，而构造并缩并三阶张量 $\sum_{i=1}^n(\mathbf{V}_x')_i\mathbf{f}_{xx}^{(i)}$ 不仅在缩并一步需要 $O(n^3)$，对多刚体动力学求取完整的二阶状态偏导张量本身还需要额外的一整套高阶递推（开销通常是一阶解析导数的数倍）。对于 7 自由度机械臂（$n=14,m=7$），完整 DDP 尚可实时运行；而对于 30 自由度以上的人形全身动力学（$n>60$），三阶张量的求值与存储开销陡增，并且非凸曲率项还可能引入负特征值破坏 $\mathbf{Q}_{uu}$ 的正定性，这正是机器人实时控制普遍优先选用 iLQR 的工程原因。

<a id="sec-ddp-riccati"></a>
### 局部控制律与非线性黎卡提递推
当二阶控制曲率矩阵正定（$\mathbf{Q}_{uu}\succ\mathbf{0}$）时，固定当前状态偏差 $\delta\mathbf{x}$，对二次模型 $Q_k(\delta\mathbf{x},\delta\mathbf{u})$ 关于 $\delta\mathbf{u}$ 求梯度并令为零：

$$
\nabla_{\delta\mathbf{u}}Q_k(\delta\mathbf{x},\delta\mathbf{u})
  = \mathbf{Q}_u + \mathbf{Q}_{ux}\delta\mathbf{x} + \mathbf{Q}_{uu}\delta\mathbf{u} = \mathbf{0},
$$

立得局部唯一极小点为仿射状态反馈修正律：

$$
\delta\mathbf{u}^\star(\delta\mathbf{x}) = \mathbf{k} + \mathbf{K}\,\delta\mathbf{x},\qquad
  \mathbf{k} = -\mathbf{Q}_{uu}^{-1}\mathbf{Q}_u,\quad
  \mathbf{K} = -\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}.
$$

将任意给定的仿射修正律 $\delta\mathbf{u}=\mathbf{k}+\mathbf{K}\delta\mathbf{x}$ 代回二次模型 $Q_k(\delta\mathbf{x},\delta\mathbf{u})$，按 $\delta\mathbf{x}$ 的零阶、一阶与二阶项整理，得到值函数局部展开系数的**完整对称后向递推通式**：

<a id="eq-ddp-Vrec"></a>

$$
\begin{aligned}
    \Delta V_k &= \mathbf{k}^\top\mathbf{Q}_u + \frac{1}{2}\mathbf{k}^\top\mathbf{Q}_{uu}\mathbf{k},\\
    \mathbf{V}_{x,k} &= \mathbf{Q}_x + \mathbf{K}^\top\mathbf{Q}_{uu}\mathbf{k} + \mathbf{K}^\top\mathbf{Q}_u + \mathbf{Q}_{ux}^\top\mathbf{k},\\
    \mathbf{V}_{xx,k} &= \mathbf{Q}_{xx} + \mathbf{K}^\top\mathbf{Q}_{uu}\mathbf{K} + \mathbf{K}^\top\mathbf{Q}_{ux} + \mathbf{Q}_{ux}^\top\mathbf{K}.
  \end{aligned} \tag{31.5}
$$

在**无约束且未加状态空间正则化**的标准情形下，由于 $\mathbf{Q}_{uu}\mathbf{k}=-\mathbf{Q}_u$ 且 $\mathbf{Q}_{uu}\mathbf{K}=-\mathbf{Q}_{ux}$，[式 (31.5)](#eq-ddp-Vrec) 中成对项抵消一半，化简为分块矩阵 $\begin{psmallmatrix}\mathbf{Q}_{xx}&\mathbf{Q}_{ux}^\top\\\mathbf{Q}_{ux}&\mathbf{Q}_{uu}\end{psmallmatrix}$ 关于右下块 $\mathbf{Q}_{uu}$ 的 **Schur 补**形式：

<a id="eq-ddp-schur"></a>

$$
\Delta V_k = -\frac{1}{2}\mathbf{k}^\top\mathbf{Q}_{uu}\mathbf{k},\qquad
  \mathbf{V}_{x,k} = \mathbf{Q}_x - \mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_u,\qquad
  \mathbf{V}_{xx,k} = \mathbf{Q}_{xx} - \mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}. \tag{31.6}
$$

对比 [第 16 章](16_LQR、LQG与Riccati方程深度解析.md) 的离散时变 LQR 差分黎卡提方程（其中 $\mathbf{Q}_{xx}=\mathbf{Q}+\mathbf{A}^\top\mathbf{P}'\mathbf{A}$、$\mathbf{Q}_{uu}=\mathbf{R}+\mathbf{B}^\top\mathbf{P}'\mathbf{B}$、$\mathbf{Q}_{ux}=\mathbf{B}^\top\mathbf{P}'\mathbf{A}$），[式 (31.6)](#eq-ddp-schur) 第三式正是非线性推广的离散黎卡提方程。

> [!CAUTION]
> **陷阱：状态正则化或边界夹紧时严禁误套 Schur 补简式**
>
> 化简式 [式 (31.6)](#eq-ddp-schur) 成立的充要前提是 $(\mathbf{k},\mathbf{K})$ 精确取无正则无约束极小值 $-\mathbf{Q}_{uu}^{-1}(\mathbf{Q}_u,\mathbf{Q}_{ux})$。一旦开启状态空间正则化（[第 31.6 节](#sec-ddp-reg)）使增益由修改后的 $\tilde{\mathbf{Q}}_{uu},\tilde{\mathbf{Q}}_{ux}$ 算出，或者在 Box-DDP（[第 31.9.2 节](#sec-ddp-box)）中部分控制分量被边界夹紧使 $\mathbf{Q}_{uu}\mathbf{k}\neq -\mathbf{Q}_u$，消去关系就不再成立；此时后向递推必须使用未化简的对称通式 [式 (31.5)](#eq-ddp-Vrec)（或在增广惩罚值函数下配对应的增广块），否则回传的 $\mathbf{V}_{x,k},\mathbf{V}_{xx,k}$ 会失去对称性并污染整条后向扫描链。此外，浮点累乘会引入 $10^{-15}$ 量级的非对称舍入误差，工程实现中每拍递推后应显式执行对称化 $\mathbf{V}_{xx,k}\leftarrow\frac{1}{2}(\mathbf{V}_{xx,k}+\mathbf{V}_{xx,k}^\top)$。

<a id="thm-ddp-vxx-psd"></a>

> [!WARNING]
> **定理 31.1：iLQR 下值函数 Hessian 的半正定保持**
>
> 在省去动力学二阶张量项的 iLQR 递推中，设终端代价满足 $\mathbf{V}_{xx,N}=\nabla^2\ell_f(\bar{\mathbf{x}}_N)\succeq\mathbf{0}$，且对每拍 $k=0,\dots,N-1$ 阶段代价二阶分块矩阵满足 $\begin{psmallmatrix}\boldsymbol{\ell}_{xx}&\boldsymbol{\ell}_{ux}^\top\\\boldsymbol{\ell}_{ux}&\boldsymbol{\ell}_{uu}\end{psmallmatrix}\succeq\mathbf{0}$ 且 $\boldsymbol{\ell}_{uu}\succ\mathbf{0}$，则对所有 $k=0,\dots,N$ 均有 $\mathbf{Q}_{uu,k}\succ\mathbf{0}$ 且 $\mathbf{V}_{xx,k}\succeq\mathbf{0}$。

> [!NOTE]
> **证明**
>
> 对时间步作后向数学归纳。终端 $k=N$ 时 $\mathbf{V}_{xx,N}\succeq\mathbf{0}$ 已由假设给出。设第 $k+1$ 拍满足 $\mathbf{V}_{xx}'\succeq\mathbf{0}$，则在 iLQR 下联合二阶矩阵可分解为两半正定矩阵之和：
>
>
> $$
> \begin{bmatrix}\mathbf{Q}_{xx}&\mathbf{Q}_{ux}^\top\\\mathbf{Q}_{ux}&\mathbf{Q}_{uu}\end{bmatrix}
>   = \begin{bmatrix}\boldsymbol{\ell}_{xx}&\boldsymbol{\ell}_{ux}^\top\\\boldsymbol{\ell}_{ux}&\boldsymbol{\ell}_{uu}\end{bmatrix}
>   + \begin{bmatrix}\mathbf{f}_x^\top\\\mathbf{f}_u^\top\end{bmatrix}\mathbf{V}_{xx}'\begin{bmatrix}\mathbf{f}_x&\mathbf{f}_u\end{bmatrix}\succeq\mathbf{0},
> $$
>
>
> 其中右下块 $\mathbf{Q}_{uu}=\boldsymbol{\ell}_{uu}+\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_u\succeq\boldsymbol{\ell}_{uu}\succ\mathbf{0}$ 严格正定。在无正则无约束情形下，$\mathbf{V}_{xx,k}$ 为上述半正定联合矩阵关于正定块 $\mathbf{Q}_{uu}$ 的 Schur 补，由 Schur 补半正定判据立得 $\mathbf{V}_{xx,k}\succeq\mathbf{0}$；即使采用任意反馈增益 $\mathbf{K}_k$ 按对称通式 [式 (31.5)](#eq-ddp-Vrec) 递推，也有 $\mathbf{V}_{xx,k}=\begin{bmatrix}\mathbf{I}_n&\mathbf{K}_k^\top\end{bmatrix}\begin{psmallmatrix}\mathbf{Q}_{xx}&\mathbf{Q}_{ux}^\top\\\mathbf{Q}_{ux}&\mathbf{Q}_{uu}\end{psmallmatrix}\begin{bmatrix}\mathbf{I}_n\\\mathbf{K}_k\end{bmatrix}\succeq\mathbf{0}$。归纳得证。

<a id="ex-ddp-pendulum-step"></a>

> [!TIP]
> **例 31.1：单摆一步后向传播：完整 DDP 与 iLQR 的张量差值**
>
> 考虑单步（$N=1$）受控单摆摆起问题：状态为 $\mathbf{x}=[\theta,\omega]^\top$（$\theta=0$ 为竖直下垂，$\theta=\pi$ 为倒立目标），取重力比 $g/l=10\,\mathrm{s}^{-2}$、采样步长 $\Delta t=0.1\,\mathrm{s}$，显式 Euler 离散动力学为
>
>
> $$
> \mathbf{x}_1=\mathbf{f}(\mathbf{x}_0,u_0)=
>   \begin{bmatrix}\theta_0+0.1\,\omega_0\\ \omega_0-\sin\theta_0+0.1\,u_0\end{bmatrix}.
> $$
>
>
> 设阶段控制代价为 $\ell(\mathbf{x}_0,u_0)=0.05\,u_0^2$（故 $\ell_{uu}=0.1$，其余偏导为零），终端代价为 $\ell_f(\mathbf{x}_1)=5(\theta_1-\pi)^2+0.5\,\omega_1^2$。取初始标称状态 $\bar{\mathbf{x}}_0=[\pi/3,\,0]^\top$ 与标称输入 $\bar{u}_0=0$，亲手对比完整 DDP 与 iLQR 的一步后向计算：
>
> 1.  **前向标称点与终端导数**：一步前向得 $\bar{\mathbf{x}}_1=[\pi/3,\,-\frac{\sqrt{3}}{2}]^\top$。终端梯度与 Hessian 为 $\mathbf{V}_{x,1}=[-\frac{20\pi}{3},\,-\frac{\sqrt{3}}{2}]^\top$，$\mathbf{V}_{xx,1}=\operatorname{diag}(10,\,1)$。
>
> 2.  **动力学一阶与二阶导数**：在 $\theta_0=\pi/3$（$\cos\theta_0=0.5,\ \sin\theta_0=\frac{\sqrt{3}}{2}$）处，一阶雅可比为 $\mathbf{f}_x=\begin{psmallmatrix}1&0.1\\-0.5&1\end{psmallmatrix}$、$\mathbf{f}_u=\begin{psmallmatrix}0\\0.1\end{psmallmatrix}$。动力学第一分量线性（$\mathbf{f}_{\bullet\bullet}^{(1)}=\mathbf{0}$），第二分量仅对 $\theta_0$ 有非零二阶导 $\frac{\partial^2 f^{(2)}}{\partial\theta_0^2}=+\sin\theta_0=\frac{\sqrt{3}}{2}$，故 $\mathbf{f}_{xx}^{(2)}=\begin{psmallmatrix}\sqrt{3}/2&0\\0&0\end{psmallmatrix}$，$\mathbf{f}_{ux}^{(2)}=\mathbf{0}$，$f_{uu}^{(2)}=0$。
>
> 3.  **对比 iLQR 与完整 DDP 的二阶系数**：由于控制线性进入状态方程（$\mathbf{f}_{ux}^{(i)}=\mathbf{0},\ \mathbf{f}_{uu}^{(i)}=\mathbf{0}$），两种方法在单步具有相同的控制块：$Q_u=\mathbf{f}_u^\top\mathbf{V}_{x,1}=-\frac{\sqrt{3}}{20}\approx -0.0866$，$Q_{uu}=0.1+0.01=0.11$，$\mathbf{Q}_{ux}=\mathbf{f}_u^\top\mathbf{V}_{xx,1}\mathbf{f}_x=[-0.05,\,0.10]$，给出前馈步 $k_0=-Q_u/Q_{uu}\approx +0.7873$、反馈增益 $\mathbf{K}_0=[0.4545,\,-0.9091]$。两者的差异体现在状态曲率矩阵 $\mathbf{Q}_{xx}$ 上：
>
>
> $$
> \mathbf{Q}_{xx}^{\mathrm{iLQR}}=\mathbf{f}_x^\top\mathbf{V}_{xx,1}\mathbf{f}_x=\begin{bmatrix}10.25&0.50\\0.50&1.10\end{bmatrix},\qquad
>     \mathbf{Q}_{xx}^{\mathrm{DDP}}=\mathbf{Q}_{xx}^{\mathrm{iLQR}}+(\mathbf{V}_{x,1})_2\,\mathbf{f}_{xx}^{(2)}=\begin{bmatrix}9.50&0.50\\0.50&1.10\end{bmatrix}.
> $$
>
>
>     张量缩并项 $(\mathbf{V}_{x,1})_2\sin\theta_0=(-\frac{\sqrt{3}}{2})(\frac{\sqrt{3}}{2})=-0.75$ 为负值，使 $\mathbf{Q}_{xx}^{\mathrm{DDP}}$ 的 $(1,1)$ 元素减小了 $0.75$；在多步视域（$N\ge 2$）下，这一曲率修正回传至 $\mathbf{V}_{xx,0}$ 后将进一步通过 $\mathbf{f}_{u,-1}^\top\mathbf{V}_{xx,0}\mathbf{f}_{u,-1}$ 改变前一拍的控制增益与搜索方向。

<a id="sec-ddp-ilqr-gn"></a>
## 迭代线性二次调节器与高斯—牛顿近似
<a id="sec-ddp-gn-dual"></a>
### 最小二乘最优控制对偶与自动正定性
如 [例 31.1](#ex-ddp-pendulum-step) 所示，完整 DDP 需要计算三阶张量并可能引入负曲率项。iLQR 舍弃 [式 (31.4)](#eq-ddp-Q6) 中全部三个张量缩并项，仅用动力学一阶雅可比构造二阶系数：

$$
\mathbf{Q}_{xx}^{\mathrm{iLQR}}=\boldsymbol{\ell}_{xx}+\mathbf{f}_x^\top\mathbf{V}_{xx}'\mathbf{f}_x,\qquad
  \mathbf{Q}_{ux}^{\mathrm{iLQR}}=\boldsymbol{\ell}_{ux}+\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_x,\qquad
  \mathbf{Q}_{uu}^{\mathrm{iLQR}}=\boldsymbol{\ell}_{uu}+\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_u.
$$

从无约束非线性优化（[第 13 章](13_最优控制导论：问题提法、变分法与正则方程.md)、[第 30 章](30_数值最优控制、显式MPC与工程实现.md)）的视角看，这一简化并非随意截断，而是精确对应非线性最小二乘中的**高斯–牛顿近似**。设总代价可写为非线性残差平方和 $J(U)=\frac{1}{2}\|\mathbf{r}(U)\|_2^2=\frac{1}{2}\sum_{k=0}^{N-1}\|\mathbf{r}_k(\mathbf{x}_k,\mathbf{u}_k)\|_2^2+\frac{1}{2}\|\mathbf{r}_N(\mathbf{x}_N)\|_2^2$（例如二次跟踪代价取 $\mathbf{r}_k=[\mathbf{Q}^{1/2}(\mathbf{x}_k-\mathbf{x}_{\mathrm{ref},k});\,\mathbf{R}^{1/2}\mathbf{u}_k]$），记堆叠残差对输入序列 $U$ 的全灵敏度雅可比为 $\mathbf{J}_r=\frac{\partial\mathbf{r}}{\partial U}$，则有以下精确对应定理：

<a id="thm-ddp-gn"></a>

> [!WARNING]
> **定理 31.2：DDP 与 iLQR 的牛顿—高斯牛顿对偶**
>
> 对最小二乘型离散最优控制问题 [式 (31.1)](#eq-ddp-ocp)，单射击总代价 $J(U)$ 的精确牛顿 Hessian 为 $\nabla^2 J(U)=\mathbf{J}_r^\top\mathbf{J}_r+\sum_j r_j(U)\nabla^2 r_j(U)$，其牛顿步 $\nabla^2 J(U)\,\delta U=-\nabla J(U)$ 经马尔可夫时间递归作黎卡提分块消元后，在第一步以及线性预测轨迹上与**完整 DDP** 后向传播给出的控制修正方向完全一致；若丢弃二阶残差曲率项 $\sum_j r_j\nabla^2 r_j$ 取高斯–牛顿近似矩阵 $\mathbf{H}_{\mathrm{GN}}=\mathbf{J}_r^\top\mathbf{J}_r$（且阶段残差对状态与输入本身仿射），则对应的黎卡提分块消元步与 **iLQR** 后向传播完全一致 [de O. Pantoja, 1988; Giftthaler et al., 2018]。

这一对偶关系将三条性质串联成整体：第一，完整 DDP 的张量缩并项 $\sum_i(\mathbf{V}_x')_i\mathbf{f}_{\bullet\bullet}^{(i)}$ 扮演的正是最小二乘牛顿法中“残差乘残差二阶导” $\sum_j r_j\nabla^2 r_j$ 的角色；第二，当目标状态精确可达（零残差问题，$r_j(U^\star)=0$）时，最优解处协态 $\mathbf{V}_x'\to\mathbf{0}$，被 iLQR 忽略的张量项在收敛点自然消失；第三，正如 $\mathbf{J}_r^\top\mathbf{J}_r\succeq\mathbf{0}$ 天然半正定，iLQR 也天然享受控制曲率矩阵的严格正定保持：

<a id="prop-ddp-quu-pd"></a>

> [!NOTE]
> **命题 31.1：iLQR 控制曲率矩阵的自动正定性**
>
> 若每拍阶段控制代价严格强凸（$\boldsymbol{\ell}_{uu}\succ\mathbf{0}$）且下一拍值函数曲率半正定（$\mathbf{V}_{xx}'\succeq\mathbf{0}$），则 $\mathbf{Q}_{uu}^{\mathrm{iLQR}}=\boldsymbol{\ell}_{uu}+\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_u\succ\mathbf{0}$ 恒严格正定。

> [!NOTE]
> **证明**
>
> 对任意非零向量 $\mathbf{v}\in\mathbb{R}^m$，由 $\mathbf{V}_{xx}'\succeq\mathbf{0}$ 知 $(\mathbf{f}_u\mathbf{v})^\top\mathbf{V}_{xx}'(\mathbf{f}_u\mathbf{v})\ge 0$，加上 $\mathbf{v}^\top\boldsymbol{\ell}_{uu}\mathbf{v}>0$ 立得 $\mathbf{v}^\top\mathbf{Q}_{uu}^{\mathrm{iLQR}}\mathbf{v}>0$。

[命题 31.1](#prop-ddp-quu-pd) 赋予 iLQR 极高的数值鲁棒性：只要阶段代价对控制输入严格正定（如 $\frac{1}{2}\mathbf{u}^\top\mathbf{R}\mathbf{u}$ 且 $\mathbf{R}\succ\mathbf{0}$），无论当前标称轨迹离最优解多远，后向扫描每一步的 Cholesky 分解都不会因非凸动力学曲率而崩溃。

<a id="sec-ddp-gn-rate"></a>
### 收敛阶与总墙钟耗时权衡
在光滑二阶充分条件下，完整 DDP 具有局部二次收敛率，而 iLQR 一般具有局部超线性（零残差情形）或局部线性收敛率（非零残差情形，定量因子见 [命题 31.2](#prop-ddp-ilqr-rho)）。但评估轨迹优化求解器优劣的实际标尺不是迭代轮数，而是**达到指定精度所需的总墙钟时间（wall-clock time）**：iLQR 每轮迭代省去了三阶张量求值与缩并，单轮耗时往往只有完整 DDP 的 $1/5\sim 1/3$；即便多花 $1.5$ 倍迭代轮数，总耗时通常仍更短。尤其在含刚体接触平滑近似的场景中，接触切换面附近动力学的二阶导数剧烈震荡，完整 DDP 容易因二阶噪声产生病态步长，iLQR 反而更稳健。只有在采样步长较大（如 $\Delta t>50\,\mathrm{ms}$）、强非线性且要求极高终端精度的光滑机动问题中，完整 DDP 的二次收敛优势才会明显胜出。

<a id="sec-ddp-unify"></a>
## 与极小值原理、动态规划及 LQR 的统一关系
DDP/iLQR 处在最优控制三条主干理论——庞特里亚金极小值原理（[第 14 章](14_变分法深化与庞特里亚金极大值原理.md)）、动态规划（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)）与线性二次调节器（[第 16 章](16_LQR、LQG与Riccati方程深度解析.md)）——的交汇点上：

- **退化至 LQR**：当动力学为线性映射 $\mathbf{f}(\mathbf{x},\mathbf{u})=\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}$、代价为正定二次型时，所有高阶张量恒为零，局部二阶展开在整个 $\mathbb{R}^n\times\mathbb{R}^m$ 上精确无误差；此时从任意标称输入出发，DDP 与 iLQR 完全重合，且只需**一次反向扫描加一次前向滚动即精确达到全局最优解** [Mayne, 1966]。

- **对接庞特里亚金极小值原理**：记协态 $\boldsymbol{\lambda}_k\triangleq\mathbf{V}_{x,k}$ 及离散极小化哈密顿量 $H_k(\mathbf{x}_k,\mathbf{u}_k,\boldsymbol{\lambda}_{k+1})=\ell(\mathbf{x}_k,\mathbf{u}_k)+\boldsymbol{\lambda}_{k+1}^\top\mathbf{f}(\mathbf{x}_k,\mathbf{u}_k)$，则 [式 (31.4)](#eq-ddp-Q6) 的一阶项恰为哈密顿量偏导 $\mathbf{Q}_{x,k}=\nabla_{\mathbf{x}}H_k$、$\mathbf{Q}_{u,k}=\nabla_{\mathbf{u}}H_k$。当迭代收敛至不动点（$\mathbf{k}_k=-\mathbf{Q}_{uu,k}^{-1}\mathbf{Q}_{u,k}=\mathbf{0}$）时，必有 $\mathbf{Q}_{u,k}=\nabla_{\mathbf{u}}H_k=\mathbf{0}$，同时 [式 (31.5)](#eq-ddp-Vrec) 的梯度递推退化为精确协态伴随方程 $\boldsymbol{\lambda}_k=\boldsymbol{\ell}_{x,k}+\mathbf{f}_{x,k}^\top\boldsymbol{\lambda}_{k+1}$。这表明 DDP 收敛轨迹严格满足离散庞特里亚金一阶最优性条件，而增益矩阵 $\mathbf{K}_k$ 则是协态灵敏度矩阵 $\mathbf{V}_{xx,k}=\frac{\partial\boldsymbol{\lambda}_k}{\partial\mathbf{x}_k}$ 诱导的邻域极值场反馈 [de O. Pantoja, 1988]。

- **局域化动态规划**：全局动态规划在全空间求解 HJB 方程的完整值函数曲面，而 DDP 只沿一条演化中的标称轨迹维护二阶泰勒射流 $(V_k,\mathbf{V}_{x,k},\mathbf{V}_{xx,k})$，用局部性换取了高维可计算性（对照见 [表 31.1](#tab-ddp-unify)）。

<a id="tab-ddp-unify"></a>

*表 31.1：微分动态规划与三条最优控制理论主线的对应关系*

| 算法对象 | 极小值原理视角（[第 14 章](14_变分法深化与庞特里亚金极大值原理.md)） | 动态规划视角（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)） | 线性二次视角（[第 16 章](16_LQR、LQG与Riccati方程深度解析.md)） |
|:---|:---|:---|:---|
| $\mathbf{V}_{x,k}$ | 离散协态向量 $\boldsymbol{\lambda}_k$ | 值函数空间梯度 $\nabla_{\mathbf{x}}V_k$ | 线性情形下的 $\mathbf{P}_k\mathbf{x}_k$ |
| $\mathbf{V}_{xx,k}$ | 协态对状态的灵敏度雅可比 | 值函数局部 Hessian $\nabla_{\mathbf{x}}^2 V_k$ | 黎卡提矩阵 $\mathbf{P}_k$ |
| $\mathbf{K}_k$ | 邻域极值轨线束反馈增益 | 值函数曲率诱导的局部策略斜率 | 负 LQR 增益 $-\mathbf{K}_{\mathrm{LQR},k}$ |
| $\mathbf{Q}_{u,k}=\mathbf{0}$ | 哈密顿量驻点条件 $\nabla_{\mathbf{u}}H_k=\mathbf{0}$ | Bellman 极小化一阶必要条件 | 无约束最优输入条件 |
| 反向扫描 | 反向积分协态与灵敏度方程 | 局部二阶值迭代递推 | 时变差分黎卡提反向递推 |
| 前向滚动 | 非线性闭环打靶仿真 | 贪心局部策略更新评估 | 闭环轨迹积分 |

<a id="sec-ddp-forward"></a>
## 前向非线性滚动与回溯线搜索
反向扫描给出的 $(\mathbf{k}_k,\mathbf{K}_k)$ 仅在标称轨迹附近的二阶泰勒邻域内准确。若在远离极值解时直接令全步长生效，高阶非线性偏离可能使真实轨迹代价不降反升甚至发散。因此，DDP 必须配合沿真实非线性动力学积分的**前向滚动**（forward rollout）与**回溯线搜索**（backtracking line search），整体双层计算流见 [图 31.1](#fig-ddp-bwd-fwd-loop)。

<a id="fig-ddp-bwd-fwd-loop"></a>

![图 31.1](assets/fig_ddp_bwd_fwd_loop.svg)

*图 31.1：DDP / iLQR 单次迭代的双层计算流图。下排从终端 $N$ 向起点 $0$ 执行 $O(N)$ 反向黎卡提扫描（带状态空间阻尼 $\mu\ge 0$），产出局部前馈修正 $\mathbf{k}_k$、反馈增益 $\mathbf{K}_k$ 及预测下降系数 $(\Delta_1,\Delta_2)$；上排从固定初态 $\mathbf{x}_0$ 出发，仅对前馈项乘试探步长 $\alpha\in(0,1]$、保持反馈增益 $\mathbf{K}_k$ 不缩放地执行真实非线性前向滚动，再经修正 Armijo 比率 $z$ 决定接受新轨迹或增大 $\mu$ 重扫。*

<a id="sec-ddp-forward-formula"></a>
### 闭环前向更新公式与反馈增益不缩放原理
给定试探步长参数 $\alpha\in(0,1]$，新试探轨迹 $(\hat{\mathbf{x}}_{0:N},\hat{\mathbf{u}}_{0:N-1})$ 从给定初态出发按真实非线性动力学递推生成：

<a id="eq-ddp-forward"></a>

$$
\hat{\mathbf{x}}_0=\mathbf{x}_0,\qquad
  \hat{\mathbf{u}}_k=\bar{\mathbf{u}}_k+\alpha\,\mathbf{k}_k+\mathbf{K}_k\bigl(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_k\bigr),\qquad
  \hat{\mathbf{x}}_{k+1}=\mathbf{f}(\hat{\mathbf{x}}_k,\hat{\mathbf{u}}_k). \tag{31.7}
$$

[式 (31.7)](#eq-ddp-forward) 最关键的结构设计在于：**步长因子 $\alpha$ 只乘在前馈项 $\mathbf{k}_k$ 上，反馈增益矩阵 $\mathbf{K}_k$ 绝不乘 $\alpha$**。其依据有三层：

1.  **量级自动匹配**：由于初值偏差 $\hat{\mathbf{x}}_0-\bar{\mathbf{x}}_0=\mathbf{0}$，首拍输入增量为 $\alpha\mathbf{k}_0=O(\alpha)$，经动力学传播后各拍状态偏差 $\delta\mathbf{x}_k(\alpha)\triangleq\hat{\mathbf{x}}_k(\alpha)-\bar{\mathbf{x}}_k$ 本身已经是 $O(\alpha)$ 量级，故反馈项 $\mathbf{K}_k\delta\mathbf{x}_k(\alpha)$ 无需外乘 $\alpha$ 就自然随 $\alpha\to 0$ 线性归零；

2.  **不稳定系统的闭环镇定保护**：若错误地写成 $\hat{\mathbf{u}}_k=\bar{\mathbf{u}}_k+\alpha(\mathbf{k}_k+\mathbf{K}_k\delta\mathbf{x}_k)$，当线搜索收缩到小步长 $\alpha\ll 1$ 时，闭环反馈增益被削弱为 $\alpha\mathbf{K}_k\approx\mathbf{0}$，前向滚动退化为开环积分，不稳定对象在浮点或高阶非线性偏差下会沿不稳定模态迅速飘离标称管道；

3.  **精确保持一阶下降方向**：如下文推导所示，保持 $\mathbf{K}_k$ 不缩放恰好使跨时间步的状态偏差耦合项在总代价一阶导数中精确相消。

<a id="sec-ddp-armijo"></a>
### Mayne 线搜索下降系数推导与修正 Armijo 准则
一个自然的问题是：在前向滚动 [式 (31.7)](#eq-ddp-forward) 中，早期时刻的前馈修正 $\alpha\mathbf{k}_j$ 会通过状态偏差 $\delta\mathbf{x}_k(\alpha)$ 与反馈律 $\mathbf{K}_k\delta\mathbf{x}_k(\alpha)$ 牵动后续所有时刻的控制输入，为什么二阶模型预测的总代价变化量 $\Delta J(\alpha)$ 最终只由纯前馈项 $\mathbf{k}_k$ 的局部和给出？下面给出严格的伴随消去推导。

> [!NOTE]
> **推导：Mayne 线搜索一阶与二阶下降系数的严格导出**
>
> 将 [式 (31.7)](#eq-ddp-forward) 生成的闭环轨迹记为步长 $\alpha\in[0,1]$ 的光滑函数 $(\hat{\mathbf{x}}_k(\alpha),\hat{\mathbf{u}}_k(\alpha))$，总代价记为 $\mathcal{J}(\alpha)\triangleq J(\hat{\mathbf{u}}_{0:N-1}(\alpha))$。当 $\alpha=0$ 时，因 $\hat{\mathbf{x}}_0(0)=\bar{\mathbf{x}}_0$，归纳即知对一切 $k$ 有 $\hat{\mathbf{x}}_k(0)=\bar{\mathbf{x}}_k$、$\hat{\mathbf{u}}_k(0)=\bar{\mathbf{u}}_k$，故 $\mathcal{J}(0)=J(\bar{\mathbf{u}}_{0:N-1})$。
>
> 首先求 $\mathcal{J}(\alpha)$ 在 $\alpha=0$ 处的精确一阶导数 $\mathcal{J}'(0)$。记一阶切向量 $\dot{\mathbf{x}}_k\triangleq\left.\frac{\mathrm{d}\hat{\mathbf{x}}_k}{\mathrm{d}\alpha}\right|_{\alpha=0}$、$\dot{\mathbf{u}}_k\triangleq\left.\frac{\mathrm{d}\hat{\mathbf{u}}_k}{\mathrm{d}\alpha}\right|_{\alpha=0}$，对 [式 (31.7)](#eq-ddp-forward) 在 $\alpha=0$ 求导得线性化变分系统：
>
>
> $$
> \dot{\mathbf{x}}_0=\mathbf{0},\qquad
>   \dot{\mathbf{u}}_k=\mathbf{k}_k+\mathbf{K}_k\dot{\mathbf{x}}_k,\qquad
>   \dot{\mathbf{x}}_{k+1}=\mathbf{f}_{x,k}\dot{\mathbf{x}}_k+\mathbf{f}_{u,k}\dot{\mathbf{u}}_k.
> $$
>
>
> 对总代价求导得 $\mathcal{J}'(0)=\sum_{k=0}^{N-1}(\boldsymbol{\ell}_{x,k}^\top\dot{\mathbf{x}}_k+\boldsymbol{\ell}_{u,k}^\top\dot{\mathbf{u}}_k)+\boldsymbol{\ell}_{f,x}^\top\dot{\mathbf{x}}_N$。引入辅助闭环伴随序列 $\{\mathbf{g}_k\}_{k=0}^N$，令终端 $\mathbf{g}_N=\boldsymbol{\ell}_{f,x}=\mathbf{V}_{x,N}$，并在每一步计算局部和：
>
>
> $$
> \boldsymbol{\ell}_{x,k}^\top\dot{\mathbf{x}}_k+\boldsymbol{\ell}_{u,k}^\top\dot{\mathbf{u}}_k+\mathbf{g}_{k+1}^\top\dot{\mathbf{x}}_{k+1}
>   = (\boldsymbol{\ell}_{x,k}+\mathbf{f}_{x,k}^\top\mathbf{g}_{k+1})^\top\dot{\mathbf{x}}_k
>   + (\boldsymbol{\ell}_{u,k}+\mathbf{f}_{u,k}^\top\mathbf{g}_{k+1})^\top(\mathbf{k}_k+\mathbf{K}_k\dot{\mathbf{x}}_k).
> $$
>
>
> 因此，只要令 $\mathbf{g}_k\triangleq\boldsymbol{\ell}_{x,k}+\mathbf{f}_{x,k}^\top\mathbf{g}_{k+1}+\mathbf{K}_k^\top(\boldsymbol{\ell}_{u,k}+\mathbf{f}_{u,k}^\top\mathbf{g}_{k+1})$，上式便化为望远镜差分 $\mathbf{g}_k^\top\dot{\mathbf{x}}_k+(\boldsymbol{\ell}_{u,k}+\mathbf{f}_{u,k}^\top\mathbf{g}_{k+1})^\top\mathbf{k}_k$。将其从 $k=0$ 累加至 $N-1$，所有中间步的 $\mathbf{g}_k^\top\dot{\mathbf{x}}_k$ 两两相消，再代入初值 $\dot{\mathbf{x}}_0=\mathbf{0}$，对**任意**增益序列 $(\mathbf{k}_k,\mathbf{K}_k)$ 恒有精确等式：
>
>
> $$
> \mathcal{J}'(0)=\sum_{k=0}^{N-1}\bigl(\boldsymbol{\ell}_{u,k}+\mathbf{f}_{u,k}^\top\mathbf{g}_{k+1}\bigr)^\top\mathbf{k}_k.
> $$
>
>
> 现在对照后向传播梯度递推式 [式 (31.5)](#eq-ddp-Vrec)：在无正则 DDP/iLQR 下（或按 [第 31.6 节](#sec-ddp-reg) 采用正则化增广矩阵 $\tilde{\mathbf{Q}}_{uu,k},\tilde{\mathbf{Q}}_{ux,k}$ 递推 $\mathbf{V}_{x,k}$ 时），由于 $\mathbf{K}_k^\top\tilde{\mathbf{Q}}_{uu,k}+\tilde{\mathbf{Q}}_{ux,k}^\top=\mathbf{0}$，后向递推式恰简化为 $\mathbf{V}_{x,k}=\mathbf{Q}_{x,k}+\mathbf{K}_k^\top\mathbf{Q}_{u,k}$，与 $\mathbf{g}_k$ 具有完全相同的初值与递推律！故 $\mathbf{g}_k\equiv\mathbf{V}_{x,k}$，$\boldsymbol{\ell}_{u,k}+\mathbf{f}_{u,k}^\top\mathbf{g}_{k+1}\equiv\mathbf{Q}_{u,k}$，从而严格得到一阶下降系数：
>
>
> $$
> \mathcal{J}'(0)=\Delta_1\triangleq\sum_{k=0}^{N-1}\mathbf{k}_k^\top\mathbf{Q}_{u,k}
>   =-\sum_{k=0}^{N-1}\mathbf{Q}_{u,k}^\top\tilde{\mathbf{Q}}_{uu,k}^{-1}\mathbf{Q}_{u,k}\le 0,
> $$
>
>
> 且当且仅当所有拍均已达到一阶驻点（$\mathbf{Q}_{u,k}=\mathbf{0}$）时取零。同理，在无正则完整 DDP 下将 $\delta\mathbf{u}_k=\alpha\mathbf{k}_k+\mathbf{K}_k\delta\mathbf{x}_k$（等价于令局部前馈向量取 $\tilde{\mathbf{k}}_k(\alpha)=\alpha\mathbf{k}_k$）代入每拍零阶值函数增量 [式 (31.5)](#eq-ddp-Vrec)，由 $\Delta V_k(\alpha)=\alpha\mathbf{k}_k^\top\mathbf{Q}_{u,k}+\frac{\alpha^2}{2}\mathbf{k}_k^\top\mathbf{Q}_{uu,k}\mathbf{k}_k$ 从终端累加至 $k=0$（并利用 $\delta\mathbf{x}_0=\mathbf{0}$），立得 $\mathcal{J}''(0)=\Delta_2\triangleq\sum_{k=0}^{N-1}\mathbf{k}_k^\top\mathbf{Q}_{uu,k}\mathbf{k}_k$。

综合一阶与二阶项，步长 $\alpha\in(0,1]$ 下的预测代价变化量为 [Mayne, 1966; Tassa et al., 2012]：

<a id="eq-ddp-deltaJ"></a>

$$
\Delta J(\alpha)\triangleq\alpha\,\underbrace{\sum_{k=0}^{N-1}\mathbf{k}_k^\top\mathbf{Q}_{u,k}}_{\Delta_1}
  +\frac{\alpha^2}{2}\,\underbrace{\sum_{k=0}^{N-1}\mathbf{k}_k^\top\mathbf{Q}_{uu,k}\mathbf{k}_k}_{\Delta_2}. \tag{31.8}
$$

当正定条件成立且未达驻点时，$\Delta_1<0$（一阶严格下降）、$\Delta_2>0$（二阶正曲率修正；无正则时 $\Delta_2=-\Delta_1$，故在全步长 $\alpha=1$ 处预测下降量为 $-\Delta J(1)=-\frac{1}{2}\Delta_1>0$）。定义实际下降量与预测下降量的比值

$$
z(\alpha)\triangleq\frac{J(\bar{\mathbf{u}}_{0:N-1})-J(\hat{\mathbf{u}}_{0:N-1}(\alpha))}{-\Delta J(\alpha)},
$$

Tassa 等提出的修正 Armijo 接受准则要求 $z(\alpha)$ 落在预设容许区间内 [Tassa et al., 2012]：

<a id="eq-ddp-armijo"></a>

$$
c_1 < z(\alpha) < c_2, \tag{31.9}
$$

其中经验阈值常取 $c_1=0.1$、$c_2=10$，回溯步长按几何序列 $\alpha\in\{1,\frac{1}{2},\frac{1}{4},\dots,2^{-10}\}$ 依次尝试：一旦某个 $\alpha$ 满足 [式 (31.9)](#eq-ddp-armijo) 即接受新轨迹；若整串步长全部失败，说明当前二次模型因曲率不定或非线性过强而失真，此时增大正则化参数 $\mu$ 缩小信赖域并重新执行反向扫描。注意分母 $-\Delta J(\alpha)$ 中必须包含二阶项 $\frac{\alpha^2}{2}\Delta_2$：若漏掉该项，在近收敛区 $\alpha=1$ 时预测下降量会被高估一倍，导致 $z(1)\approx 0.5$，当 $c_1>0.5$ 时会错误地拒绝本可实现二次收敛的全牛顿步。

<a id="sec-ddp-reg"></a>
## 正则化与 Levenberg–Marquardt 信赖域
当完整 DDP 的三阶张量项带有负特征值，或数值误差使 $\mathbf{Q}_{uu}$ 接近奇异时，直接求逆会导致搜索步暴涨甚至变成上升方向。正则化的目标是在保证有效控制曲率矩阵严格正定的同时，赋予阻尼参数 $\mu\ge 0$ 清晰的信赖域几何解释。

<a id="sec-ddp-reg-two"></a>
### 控制空间正则化与状态空间正则化
文献中有两类正则化构造：

- **控制空间正则化**（经典 Jacobson–Mayne 方案 [Jacobson et al., 1970]）：直接在 $\mathbf{Q}_{uu}$ 对角线上叠加阻尼，$\tilde{\mathbf{Q}}_{uu}=\mathbf{Q}_{uu}+\mu\mathbf{I}_m$，而保持 $\tilde{\mathbf{Q}}_{ux}=\mathbf{Q}_{ux}$ 不变。它等价于在每拍控制增量上施加二次罚 $\frac{\mu}{2}\|\delta\mathbf{u}\|_2^2$。其致命弱点在于：当阻尼增大（$\mu\to\infty$）时，反馈增益 $\tilde{\mathbf{K}}=-\tilde{\mathbf{Q}}_{uu}^{-1}\mathbf{Q}_{ux}\to\mathbf{0}$，前向滚动丧失闭环跟踪能力，对不稳定多刚体系统极易发散。

- **状态空间正则化**（Tassa 2012 方案 [Tassa et al., 2012]）：将阻尼施加在下一时刻的值函数曲率上，即把 $\mathbf{V}_{xx}'$ 替换为 $\mathbf{V}_{xx}'+\mu\mathbf{I}_n$，同时完整保留 [式 (31.4)](#eq-ddp-Q6) 中的阶段代价导数与（完整 DDP 下的）动力学张量缩并项：

<a id="eq-ddp-reg-state"></a>

$$
\tilde{\mathbf{Q}}_{uu}=\mathbf{Q}_{uu}+\mu\,\mathbf{f}_u^\top\mathbf{f}_u,\qquad
  \tilde{\mathbf{Q}}_{ux}=\mathbf{Q}_{ux}+\mu\,\mathbf{f}_u^\top\mathbf{f}_x, \tag{31.10}
$$

并据此计算修正步 $\tilde{\mathbf{k}}=-\tilde{\mathbf{Q}}_{uu}^{-1}\mathbf{Q}_u$ 与 $\tilde{\mathbf{K}}=-\tilde{\mathbf{Q}}_{uu}^{-1}\tilde{\mathbf{Q}}_{ux}$（在 iLQR 特例下，[式 (31.10)](#eq-ddp-reg-state) 中的 $\mathbf{Q}_{uu},\mathbf{Q}_{ux}$ 自然不含张量项）。当 $\mu\to\infty$ 且 $\mathbf{f}_u$ 列满秩时，反馈增益趋于动力学最小二乘伪逆 $\tilde{\mathbf{K}}\to -(\mathbf{f}_u^\top\mathbf{f}_u)^{-1}\mathbf{f}_u^\top\mathbf{f}_x$，其物理作用是竭力压小下一拍状态偏离 $\|\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u}\|_2$，把新轨迹紧紧锚定在原标称状态管道内。

<a id="thm-ddp-lm"></a>

> [!WARNING]
> **定理 31.3：状态空间正则化与 Levenberg–Marquardt 状态信赖域的等价性**
>
> 考虑第 $k$ 拍带下一步线性化状态信赖域约束的局部二次子问题：
>
>
> $$
> \min_{\delta\mathbf{u}}\ \frac{1}{2}\delta\mathbf{x}^\top\mathbf{Q}_{xx}\delta\mathbf{x}
>   +\delta\mathbf{u}^\top\mathbf{Q}_{ux}\delta\mathbf{x}
>   +\frac{1}{2}\delta\mathbf{u}^\top\mathbf{Q}_{uu}\delta\mathbf{u}
>   +\mathbf{Q}_x^\top\delta\mathbf{x}+\mathbf{Q}_u^\top\delta\mathbf{u}
>   \quad\text{s.t.}\quad \frac{1}{2}\Bigl(\|\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u}\|_2^2-\Delta^2\Bigr)\le 0.
> $$
>
>
> 设乘子 $\mu\ge 0$ 使修正式 [式 (31.10)](#eq-ddp-reg-state) 满足 $\tilde{\mathbf{Q}}_{uu}\succ\mathbf{0}$，则该信赖域子问题的最优解精确由状态空间正则化方程给出：$\tilde{\mathbf{Q}}_{uu}\delta\mathbf{u}^\star=-(\mathbf{Q}_u+\tilde{\mathbf{Q}}_{ux}\delta\mathbf{x})$。

> [!NOTE]
> **证明**
>
> 略去与优化变量 $\delta\mathbf{u}$ 无关的纯 $\delta\mathbf{x}$ 项，构造关于 $\delta\mathbf{u}$ 的拉格朗日函数（注意完整保留交叉项 $\delta\mathbf{u}^\top\mathbf{Q}_{ux}\delta\mathbf{x}$ 与二次约束的归一化因子 $\frac{1}{2}$）：
>
>
> $$
> \mathcal{L}(\delta\mathbf{u},\mu)
>   = \frac{1}{2}\delta\mathbf{u}^\top\mathbf{Q}_{uu}\delta\mathbf{u}
>   +\bigl(\mathbf{Q}_u+\mathbf{Q}_{ux}\delta\mathbf{x}\bigr)^\top\delta\mathbf{u}
>   +\frac{\mu}{2}\Bigl(\|\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u}\|_2^2-\Delta^2\Bigr).
> $$
>
>
> 对 $\delta\mathbf{u}$ 求梯度并令为零，由 $\nabla_{\delta\mathbf{u}}\|\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u}\|_2^2=2\mathbf{f}_u^\top(\mathbf{f}_x\delta\mathbf{x}+\mathbf{f}_u\delta\mathbf{u})$ 与因子 $\frac{\mu}{2}$ 相消得一阶驻点条件：
>
>
> $$
> \bigl(\mathbf{Q}_{uu}+\mu\,\mathbf{f}_u^\top\mathbf{f}_u\bigr)\delta\mathbf{u}
>   = -\Bigl(\mathbf{Q}_u+\bigl(\mathbf{Q}_{ux}+\mu\,\mathbf{f}_u^\top\mathbf{f}_x\bigr)\delta\mathbf{x}\Bigr).
> $$
>
>
> 对照 [式 (31.10)](#eq-ddp-reg-state)，左端系数矩阵即为 $\tilde{\mathbf{Q}}_{uu}\succ\mathbf{0}$，右端括号内即为 $\mathbf{Q}_u+\tilde{\mathbf{Q}}_{ux}\delta\mathbf{x}$，二阶充分条件由 $\tilde{\mathbf{Q}}_{uu}\succ\mathbf{0}$ 保证，证毕。

注意开启状态空间正则化（$\mu>0$）后，若评估原始未加罚目标函数的局部二次近似值函数，必须将 $(\tilde{\mathbf{k}},\tilde{\mathbf{K}})$ 代回原始 $(\mathbf{Q}_{xx},\mathbf{Q}_{ux},\mathbf{Q}_{uu})$ 的完整对称通式 [式 (31.5)](#eq-ddp-Vrec)；若采用 Tassa 的增广惩罚口径，则将 [式 (31.5)](#eq-ddp-Vrec) 中的 $(\mathbf{Q}_{ux},\mathbf{Q}_{uu})$ 同步替换为 $(\tilde{\mathbf{Q}}_{ux},\tilde{\mathbf{Q}}_{uu})$，此时 $\mathbf{V}_{x,k}=\mathbf{Q}_{x,k}+\tilde{\mathbf{K}}_k^\top\mathbf{Q}_{u,k}$ 严格保持 [第 31.5.2 节](#sec-ddp-armijo) 导出的一阶线搜索恒等式 $\mathcal{J}'(0)=\sum_k\mathbf{Q}_{u,k}^\top\tilde{\mathbf{k}}_k<0$。

<a id="sec-ddp-reg-schedule"></a>
### 自适应阻尼调度策略
由于 $\mathbf{Q}_{uu}$ 的特征值在不同姿态与接触相位间可能跨越数个数量级，阻尼参数 $\mu$ 若按固定步长加减则响应过慢。Tassa 等采用带加速倍率 $\Delta>0$（初值 $\Delta_0=2$，阈值 $\mu_{\min}=10^{-6}$）的二次几何调度 [Tassa et al., 2012]：

- **当某步 $\tilde{\mathbf{Q}}_{uu}$ 的 Cholesky 分解失败或前向线搜索全部拒绝时**：令 $\Delta\leftarrow\max(\Delta_0,\,\Delta\cdot\Delta_0)$，$\mu\leftarrow\max(\mu_{\min},\,\mu\cdot\Delta)$，成倍加速抬高阻尼以快速越过非正定区间；

- **当前向线搜索成功接受新轨迹时**：令 $\Delta\leftarrow\min(1/\Delta_0,\,\Delta/\Delta_0)$，$\mu\leftarrow\mu\cdot\Delta$（若低于 $\mu_{\min}$ 则直接置 $\mu=0$），使算法在进入吸引盆后迅速退回无阻尼的纯牛顿/高斯–牛顿模式，恢复高阶局部收敛率。

此外，若系统存在冗余输入通道使 $\mathbf{f}_u$ 本身列秩亏损（$\mathbf{f}_u^\top\mathbf{f}_u$ 含零特征值），纯状态空间正则化无法抬高 $\mathbf{f}_u$ 零空间方向上的特征值；工程实现中常叠加极小的控制底噪 $\tilde{\mathbf{Q}}_{uu}=\mathbf{Q}_{uu}+\mu\,\mathbf{f}_u^\top\mathbf{f}_u+\epsilon\mathbf{I}_m$（如 $\epsilon=10^{-8}$）予以兜底。

<a id="sec-ddp-cont-disc"></a>
## 连续—离散变换与采样步长选择
早期文献常以连续时间微分黎卡提方程表述 DDP [Jacobson et al., 1970]，但当代机器人轨迹优化几乎全部采用“先将连续系统离散化、再在离散时间图上精确求导”的离散时间表述，以避免连续协态积分与前向仿真积分器不匹配带来的梯度偏差。

设连续时间受控系统为 $\dot{\mathbf{x}}=\mathbf{f}_c(\mathbf{x},\mathbf{u})$，连续运行代价率为 $L_c(\mathbf{x},\mathbf{u})$，采样间隔为 $\Delta t>0$。做离散化时有两处与 $\Delta t$ 相关的尺度规律需要特别注意：

1.  **阶段代价必须乘采样步长 $\Delta t$，终端代价不乘**：连续积分 $\int_0^T L_c(\mathbf{x}(t),\mathbf{u}(t))\,\mathrm{d}t+\ell_f(\mathbf{x}(T))$ 离散化后，阶段代价为 $\ell(\mathbf{x}_k,\mathbf{u}_k)=L_c(\mathbf{x}_k,\mathbf{u}_k)\,\Delta t$，故 $\boldsymbol{\ell}_{uu}=\mathbf{R}_c\Delta t$；而终端代价 $\ell_f(\mathbf{x}_N)$ 评估的是单一终点时刻，不乘 $\Delta t$。若遗漏阶段代价中的 $\Delta t$ 因子，修改控制频率时阶段权重与终端权重的相对比例会发生漂移，导致所谓“最优轨迹随采样率改变”的实现错误。

2.  **连续极限下反馈增益的有限性**：以显式 Euler 离散 $\mathbf{x}_{k+1}=\mathbf{x}_k+\mathbf{f}_c(\mathbf{x}_k,\mathbf{u}_k)\Delta t$ 为例，$\mathbf{f}_x=\mathbf{I}_n+\mathbf{A}_c\Delta t$，$\mathbf{f}_u=\mathbf{B}_c\Delta t$。代入 iLQR 公式得

    $$
    \mathbf{Q}_{uu}=\mathbf{R}_c\Delta t+\mathbf{B}_c^\top\mathbf{V}_{xx}'\mathbf{B}_c\,\Delta t^2,\qquad
        \mathbf{Q}_{ux}=\mathbf{B}_c^\top\mathbf{V}_{xx}'(\mathbf{I}_n+\mathbf{A}_c\Delta t)\,\Delta t.
    $$

    当 $\Delta t\to 0^+$ 时，$\mathbf{Q}_{uu}$ 与 $\mathbf{Q}_{ux}$ 的主导项同为 $O(\Delta t)$，二者相除所得离散反馈增益 $\mathbf{K}_k=-\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}\to -\mathbf{R}_c^{-1}\mathbf{B}_c^\top\mathbf{V}_{xx}'$ 保持严格有限，精准收敛到连续时间最优反馈增益！（只有错误地漏写 $\boldsymbol{\ell}_{uu}$ 中的 $\Delta t$ 因子或把控制冲量当作输入时，才会出现增益随 $1/\Delta t$ 发散的假象。）

工程选型上，$\Delta t$ 过大（如刚体接触场景超过 $50\,\mathrm{ms}$）会导致积分截断误差恶化并漏检接触切换时刻；$\Delta t$ 过小则使总步数 $N=T/\Delta t$ 激增，增加反向扫描开销与串行延迟。操作臂轨迹规划典型取 $10\sim 25\,\mathrm{ms}$，足式全身 MPC 典型取 $5\sim 15\,\mathrm{ms}$。

<a id="sec-ddp-convergence"></a>
## 局部二次收敛与非零残差收敛率
本节给出无约束完整 DDP 与 iLQR 在局部极值邻域内的严格渐近收敛定理。

<a id="thm-ddp-quad-conv"></a>

> [!WARNING]
> **定理 31.4：完整 DDP 的局部二次收敛定理，Liao–Shoemaker 1991**
>
> 设离散最优控制问题 [式 (31.1)](#eq-ddp-ocp) 的局部极值控制序列 $U^\star=(\mathbf{u}_0^\star,\dots,\mathbf{u}_{N-1}^\star)$ 及其对应轨迹满足：(1) 动力学与代价光滑，$\mathbf{f},\ell,\ell_f\in C^3$；(2) 在 $U^\star$ 处每拍完整 DDP 的二阶控制曲率矩阵严格正定，$\mathbf{Q}_{uu,k}^\star\succ\mathbf{0}$（$k=0,\dots,N-1$）；(3) 局部极值邻域内无阻尼全步长 $\alpha=1$ 被线搜索准则接受。则存在邻域半径 $\delta>0$ 与常数 $C>0$，使得只要第 $j$ 轮控制序列满足 $\|U^{(j)}-U^\star\|<\delta$，下一轮迭代就满足 [Liao et al., 1991]：
>
>
> <a id="eq-ddp-quad"></a>
>
> $$
> \|U^{(j+1)}-U^\star\|\le C\,\|U^{(j)}-U^\star\|^2. \tag{31.11}
> $$
>

> [!NOTE]
> **证明：证明思路**
>
> 将无阻尼、$\alpha=1$ 下“一次反向扫描接一次非线性前向滚动”看作控制序列空间上的迭代映射 $U^{(j+1)}=\boldsymbol{\Phi}(U^{(j)})$。在极值解 $U^\star$ 处，由一阶最优性条件知每拍 $\mathbf{Q}_{u,k}^\star=\mathbf{0}$，从而前馈修正 $\mathbf{k}_k^\star=\mathbf{0}$，前向滚动保持原轨迹不变，即 $U^\star=\boldsymbol{\Phi}(U^\star)$ 为不动点。进一步由 [定理 31.2](#thm-ddp-gn)（Pantoja 逐阶段牛顿等价性），在不动点 $U^\star$ 处完整 DDP 给出的控制增量关于 $U-U^\star$ 的一阶线性部精确等于单射击总代价精确牛顿步 $-\bigl(\nabla^2 J(U^\star)\bigr)^{-1}\nabla J(U)$ 的一阶展开（非线性前向滚动与线性状态预测之间的偏差仅为 $O(\|U-U^\star\|^2)$）。正如标准牛顿映射在非退化极小点处的雅可比矩阵恒为零矩阵，此处亦有 $D\boldsymbol{\Phi}(U^\star)=\mathbf{0}$。由于 $\mathbf{f},\ell,\ell_f\in C^3$ 且 $\mathbf{Q}_{uu,k}^\star\succ\mathbf{0}$ 保证了 $\boldsymbol{\Phi}\in C^2$（二阶导数依赖于动力学的三阶导数），对 $\boldsymbol{\Phi}(U^{(j)})-\boldsymbol{\Phi}(U^\star)$ 应用二阶泰勒余项估计立得 [式 (31.11)](#eq-ddp-quad)。

对于丢弃了张量缩并项的 iLQR，不动点处的映射导数 $D\boldsymbol{\Phi}_{\mathrm{iLQR}}(U^\star)$ 一般不再为零矩阵，其谱范数正比于极值轨迹上的协态大小与动力学二阶曲率之积 [Giftthaler et al., 2018]：

<a id="prop-ddp-ilqr-rho"></a>

> [!NOTE]
> **命题 31.2：iLQR 在非零残差下的局部线性收敛因子**
>
> 在最小二乘最优控制问题中，若最优解 $U^\star$ 处目标残差非零（导致极值协态 $\mathbf{V}_{x,k}^\star\neq\mathbf{0}$），则 iLQR 在 $U^\star$ 邻域内退化为局部线性收敛，其渐近误差收缩率受控于无量纲比率：
>
>
> <a id="eq-ddp-rho"></a>
>
> $$
> \rho\propto\frac{\max_k\|\mathbf{V}_{x,k+1}^\star\|\cdot\max_k\|\nabla^2\mathbf{f}_k\|}{\min_k\lambda_{\min}(\mathbf{Q}_{uu,k}^{\mathrm{iLQR},\star})}. \tag{31.12}
> $$
>
>
> 当目标精确可达使 $\mathbf{V}_{x,k}^\star\to\mathbf{0}$ 时，$\rho\to 0$，iLQR 呈现超线性乃至近二次收敛；当不可达残差较大但 $\rho<1$ 时呈线性收敛；若强非线性大残差导致 $\rho\ge 1$，无阻尼全步长 iLQR 在极值点附近可能发生振荡，须借助信赖域阻尼或恢复完整 DDP 张量项。

在全局层面，无论是 DDP 还是 iLQR 都属于基于局部导数的下降法：配合状态正则化与 Armijo 线搜索虽能保证代价单调下降、聚点满足一阶驻点条件（对应无约束优化的 Zoutendijk 型全局收敛性质），但在多峰非凸问题（如绕越障碍物的左右拓扑同伦类选择）中收敛到哪一个局部极小值完全取决于初始猜测轨迹。

<a id="sec-ddp-constr-proj"></a>
## 投影牛顿与增广拉格朗日约束算法
真实机器人受限于电机峰值力矩、关节行程限位、防碰撞安全距离以及接触摩擦锥等硬约束。本节与下一节讨论如何在不破坏 $O(N)$ 黎卡提时间分解的前提下将各类约束纳入 DDP/iLQR。

<a id="sec-ddp-constr-class"></a>
### 阶段约束对闭式极小化的影响与 KKT 基座
在离散最优控制问题 [式 (31.1)](#eq-ddp-ocp) 中附加上阶段不等式约束 $\mathbf{g}_k(\mathbf{x}_k,\mathbf{u}_k)\le\mathbf{0}$、等式约束 $\mathbf{h}_k(\mathbf{x}_k,\mathbf{u}_k)=\mathbf{0}$ 及终端集约束 $\mathbf{x}_N\in\mathcal{X}_f$。一旦某拍输入约束处于激活状态，局部动作值函数 $Q_k(\delta\mathbf{x},\delta\mathbf{u})$ 关于 $\delta\mathbf{u}$ 的极小化就不再能由无约束求导 $\mathbf{Q}_{uu}\delta\mathbf{u}=-\mathbf{Q}_u-\mathbf{Q}_{ux}\delta\mathbf{x}$ 一步写出：

<a id="prop-ddp-kkt"></a>

> [!NOTE]
> **命题 31.3：有效集局部 KKT 子问题**
>
> 考虑仅依赖控制（或固定当前 $\delta\mathbf{x}=\mathbf{0}$）的第 $k$ 拍不等式约束子问题 $\min_{\delta\mathbf{u}}\{\frac{1}{2}\delta\mathbf{u}^\top\mathbf{Q}_{uu}\delta\mathbf{u}+\mathbf{Q}_u^\top\delta\mathbf{u}\mid \mathbf{g}_k(\bar{\mathbf{u}}_k+\delta\mathbf{u})\le\mathbf{0}\}$。设在局部极小点 $\delta\mathbf{u}^\star$ 处有效（激活）约束指标集为 $\mathcal{A}_k=\{i:g_k^{(i)}(\bar{\mathbf{u}}_k+\delta\mathbf{u}^\star)=0\}$，且有效约束雅可比 $\mathbf{G}_{\mathcal{A}}\triangleq\frac{\partial\mathbf{g}_{\mathcal{A}}}{\partial\mathbf{u}}(\bar{\mathbf{u}}_k)$ 行满秩，则一阶线性化步满足鞍点 KKT 方程组：
>
>
> <a id="eq-ddp-kkt-sub"></a>
>
> $$
> \begin{bmatrix}\mathbf{Q}_{uu}&\mathbf{G}_{\mathcal{A}}^\top\\\mathbf{G}_{\mathcal{A}}&\mathbf{0}\end{bmatrix}
>   \begin{bmatrix}\delta\mathbf{u}^\star\\\boldsymbol{\lambda}_{\mathcal{A}}^\star\end{bmatrix}
>   = -\begin{bmatrix}\mathbf{Q}_u\\\mathbf{g}_{\mathcal{A}}(\bar{\mathbf{u}}_k)\end{bmatrix},\qquad \boldsymbol{\lambda}_{\mathcal{A}}^\star\ge\mathbf{0}. \tag{31.13}
> $$
>

> [!NOTE]
> **证明**
>
> 写出有效集拉格朗日函数 $\mathcal{L}(\delta\mathbf{u},\boldsymbol{\lambda}_{\mathcal{A}})=\frac{1}{2}\delta\mathbf{u}^\top\mathbf{Q}_{uu}\delta\mathbf{u}+\mathbf{Q}_u^\top\delta\mathbf{u}+\boldsymbol{\lambda}_{\mathcal{A}}^\top\bigl(\mathbf{g}_{\mathcal{A}}(\bar{\mathbf{u}}_k)+\mathbf{G}_{\mathcal{A}}\delta\mathbf{u}\bigr)$，由对偶可行性 $\boldsymbol{\lambda}_{\mathcal{A}}^\star\ge\mathbf{0}$、对 $\delta\mathbf{u}$ 的驻点条件及有效约束线性化等式直接得到 [式 (31.13)](#eq-ddp-kkt-sub)。

当带入非零状态偏差 $\delta\mathbf{x}$ 时，若严格互补条件成立，在 $\delta\mathbf{x}=\mathbf{0}$ 邻域内有效集 $\mathcal{A}_k$ 保持不变，将右端 $\mathbf{Q}_u$ 替换为 $\mathbf{Q}_u+\mathbf{Q}_{ux}\delta\mathbf{x}$ 即可同时解出受有效约束钳制的局部反馈增益矩阵 $\mathbf{K}_k$。

<a id="sec-ddp-box"></a>
### Box-DDP：输入箱约束的投影牛顿活动集法
机器人最普遍的硬件约束是关节力矩或电机电流的上下界箱约束 $\underline{\mathbf{u}}\le\mathbf{u}_k\le\overline{\mathbf{u}}$。Tassa、Mansard 与 Todorov（2014）提出的 **Box-DDP** 将每拍反向扫描中的无约束求逆替换为求解 $m$ 维箱约束凸二次规划（Box-QP） [Tassa et al., 2014]：

$$
\min_{\delta\mathbf{u}}\ \frac{1}{2}\delta\mathbf{u}^\top\mathbf{Q}_{uu}\delta\mathbf{u}+\mathbf{Q}_u^\top\delta\mathbf{u}
  \quad\text{s.t.}\quad \underline{\mathbf{u}}-\bar{\mathbf{u}}_k\le\delta\mathbf{u}\le\overline{\mathbf{u}}-\bar{\mathbf{u}}_k.
$$

Box-DDP 采用 Bertsekas 的**投影牛顿法**（Projected Newton）求解该子问题 [Bertsekas, 1982]：在每次内部迭代点 $\delta\mathbf{u}$，先算局部梯度 $\mathbf{g}=\mathbf{Q}_{uu}\delta\mathbf{u}+\mathbf{Q}_u$，将控制通道划分为**夹紧集**（clamped set）$\mathcal{C}=\bigl\{i:(\delta u_i=\underline{u}_i-\bar{u}_{k,i}\text{ 且 }g_i>0)\text{ 或 }(\delta u_i=\overline{u}_i-\bar{u}_{k,i}\text{ 且 }g_i<0)\bigr\}$ 与互补的**自由集**（free set）$\mathcal{F}=\{1,\dots,m\}\setminus\mathcal{C}$。夹紧集分量锁死在对应边界 $\delta\mathbf{u}_{\mathcal{C}}^\star$ 上（负梯度指向箱外，推不动），自由集分量则利用子矩阵 $\mathbf{Q}_{\mathcal{FF}}$ 的 Cholesky 分解补偿交叉耦合项 $\mathbf{Q}_{\mathcal{FC}}\delta\mathbf{u}_{\mathcal{C}}^\star$ 后一步更新：

$$
\mathbf{Q}_{\mathcal{FF}}\,\delta\mathbf{u}_{\mathcal{F}}^\star
  = -\bigl(\mathbf{Q}_{u,\mathcal{F}}+\mathbf{Q}_{\mathcal{FC}}\,\delta\mathbf{u}_{\mathcal{C}}^\star\bigr),
$$

配盒投影线搜索迭代 $1\sim 3$ 步即可精确收敛到该拍 Box-QP 最优前馈步 $\mathbf{k}_k=\delta\mathbf{u}^\star$。相应地，已顶死在物理限幅上的夹紧通道无法再响应状态扰动，因此局部反馈增益按行分块置零：

<a id="eq-ddp-box-K"></a>

$$
\mathbf{K}_{k,\mathcal{C}}=\mathbf{0},\qquad
  \mathbf{K}_{k,\mathcal{F}}=-\mathbf{Q}_{\mathcal{FF}}^{-1}\mathbf{Q}_{ux,\mathcal{F}}, \tag{31.14}
$$

随后将 $(\mathbf{k}_k,\mathbf{K}_k)$ 代入完整对称通式 [式 (31.5)](#eq-ddp-Vrec) 回传 $(\mathbf{V}_{x,k},\mathbf{V}_{xx,k})$，并在前向滚动中对合成输入施加逐分量箱投影 $\hat{\mathbf{u}}_k=\Pi_{[\underline{\mathbf{u}},\overline{\mathbf{u}}]}\bigl(\bar{\mathbf{u}}_k+\alpha\mathbf{k}_k+\mathbf{K}_k(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_k)\bigr)$。

<a id="fig-ddp-box-clamping"></a>

![图 31.2](assets/fig_ddp_box_clamping.svg)

*图 31.2：二维耦合控制子问题（$\mathbf{Q}_{uu}=\begin{psmallmatrix}2.0&1.2\\1.2&1.0\end{psmallmatrix}$，$\mathbf{Q}_u=[-2.72,-1.52]^\top$，控制箱 $[-1,1]^2$）上投影牛顿步与朴素截断的几何对比。无约束极小点 $\delta\mathbf{u}_{\mathrm{uc}}=(1.60,-0.40)^\top$ 越出右边界 $\delta u_1=1$；朴素正交截断忽略非对角耦合 $Q_{21}=1.2$，落到 $\delta\mathbf{u}_{\mathrm{clip}}=(1.00,-0.40)^\top$（二次型值 $-1.512$），此处自由维仍留有显著向上的残余负梯度；Box-DDP 投影牛顿法锁住夹紧维 $\delta u_1^\star=1$ 并对自由维补偿耦合项解出 $\delta u_2^\star=+0.32$，精确抵达等值椭圆与边界相切的全局最优点 $\delta\mathbf{u}_{\mathrm{PN}}^\star=(1.00,+0.32)^\top$（二次型值 $-1.7712$，互补乘子 $\lambda_1^\star=0.336>0$）。*

[图 31.2](#fig-ddp-box-clamping) 用一组具体数值展示了为什么不能用“先算无约束步再逐分量硬截断（naive clipping）”替代投影牛顿法：当不同关节通道经下一拍惯性矩阵 $\mathbf{f}_u^\top\mathbf{V}_{xx}'\mathbf{f}_u$ 强耦合时，主轴倾斜的二次型等值椭圆使边界最优点在自由维上甚至与无约束步反向（图中 $\delta u_2$ 从 $-0.40$ 翻转为 $+0.32$）；朴素截断既偏离最优下降方向，又未把饱和行的反馈增益 $\mathbf{K}_{k,\mathcal{C}}$ 置零，极易在力矩饱和边界附近引发闭环高频抖振。

<a id="thm-ddp-box-conv"></a>

> [!WARNING]
> **定理 31.5：Box-DDP 子问题的活动集有限步辨识与局部二次收敛**
>
> 设 $\mathbf{Q}_{uu}\succ\mathbf{0}$，且箱约束二次规划的最优解 $\delta\mathbf{u}^\star$ 满足严格互补松弛条件（即所有落于边界的分量均满足 $|(\mathbf{Q}_{uu}\delta\mathbf{u}^\star+\mathbf{Q}_u)_i|>0$）。则投影牛顿法在进入 $\delta\mathbf{u}^\star$ 的充分小邻域后于有限步内精确锁定最优夹紧集 $\mathcal{C}^\star$，并一步化为自由子空间 $\mathcal{F}^\star$ 上的精确牛顿步；配合光滑动力学假设，Box-DDP 在严格互补极值轨迹邻域内保持局部二次收敛率 [Bertsekas, 1982; Tassa et al., 2014]。

<a id="sec-ddp-altro"></a>
### 增广拉格朗日 AL-iLQR 与三阶段 ALTRO
Box-DDP 只能处理纯控制上下界；对于关节位置/速度限位、避障有向距离或终端到达等含状态的一般路径约束 $\mathbf{c}_k(\mathbf{x}_k,\mathbf{u}_k)$（统一包含等式约束 $c_k^{(i)}=0$ 与不等式约束 $c_k^{(i)}\le 0$，以及终端约束 $\mathbf{c}_N(\mathbf{x}_N)$），经典且通用的 $O(N)$ 框架是**增广拉格朗日 iLQR**（AL-iLQR）及 Howell、Jackson 与 Manchester 提出的三阶段求解器 **ALTRO** [Howell et al., 2019]。

给定拉格朗日乘子估计序列 $\boldsymbol{\lambda}_{0:N}$ 与罚因子 $\mu>0$，构造整条轨迹的增广拉格朗日代价函数（注意二次罚项系数为 $\frac{1}{2}$ 而非 $\frac{\mu}{2}$，因为罚权 $\mu$ 已置于激活对角阵内部）：

<a id="eq-ddp-LA"></a>

$$
\mathcal{L}_A(\mathbf{u}_{0:N-1};\boldsymbol{\lambda},\mu)
  = \ell_f(\mathbf{x}_N)+\boldsymbol{\lambda}_N^\top\mathbf{c}_N+\frac{1}{2}\mathbf{c}_N^\top\mathbf{I}_{\mu,N}\mathbf{c}_N
  +\sum_{k=0}^{N-1}\left[\ell(\mathbf{x}_k,\mathbf{u}_k)+\boldsymbol{\lambda}_k^\top\mathbf{c}_k+\frac{1}{2}\mathbf{c}_k^\top\mathbf{I}_{\mu,k}\mathbf{c}_k\right], \tag{31.15}
$$

其中对角切换权重矩阵 $\mathbf{I}_{\mu,k}\in\mathbb{R}^{p_k\times p_k}$ 的第 $i$ 个对角元定义为：

$$
(\mathbf{I}_{\mu,k})_{ii}=
  \begin{cases}
    \mu, & \text{若第 }i\text{ 条为等式约束，或不等式约束满足 }c_k^{(i)}>0\text{ 或 }\lambda_k^{(i)}>0,\\
    0, & \text{若第 }i\text{ 条为严格满足且乘子为零的不活动不等式约束（}c_k^{(i)}\le 0\text{ 且 }\lambda_k^{(i)}=0\text{）}.
  \end{cases}
$$

AL-iLQR 采用双层循环：

1.  **内层循环**：固定 $(\boldsymbol{\lambda},\mu)$，把增广项并入阶段代价与终端代价运行标准无约束 iLQR。记约束对控制的雅可比为 $\nabla_{\mathbf{u}}\mathbf{c}_k=\frac{\partial\mathbf{c}_k}{\partial\mathbf{u}_k}$，采用高斯–牛顿近似忽略约束自身的二阶导数张量后，一阶控制梯度增加 $\nabla_{\mathbf{u}}\mathbf{c}_k^\top(\boldsymbol{\lambda}_k+\mathbf{I}_{\mu,k}\mathbf{c}_k)$，二阶控制曲率矩阵仅叠加一个半正定增项：

    <a id="eq-ddp-al-quu"></a>

    $$
    \mathbf{Q}_{uu,k}^{\mathrm{AL\text{-}GN}}
        = \mathbf{Q}_{uu,k} + \nabla_{\mathbf{u}}\mathbf{c}_k^\top\,\mathbf{I}_{\mu,k}\,\nabla_{\mathbf{u}}\mathbf{c}_k \tag{31.16}
    $$

    （状态块 $\mathbf{Q}_{xx,k}$ 与混合块 $\mathbf{Q}_{ux,k}$ 同理叠加 $\nabla_{\mathbf{x}}\mathbf{c}_k^\top\mathbf{I}_{\mu,k}\nabla_{\mathbf{x}}\mathbf{c}_k$ 与 $\nabla_{\mathbf{u}}\mathbf{c}_k^\top\mathbf{I}_{\mu,k}\nabla_{\mathbf{x}}\mathbf{c}_k$），保持每拍正定可逆；

2.  **外层循环**：内层收敛后按一阶对偶上升更新乘子——等式分量取 $\lambda_k^{(i),+}=\lambda_k^{(i)}+\mu\,c_k^{(i)}$，不等式分量取非负投影 $\lambda_k^{(i),+}=\max\bigl(0,\,\lambda_k^{(i)}+\mu\,c_k^{(i)}\bigr)$；若约束违反量下降不足，则按几何倍率放大罚因子 $\mu^+\leftarrow\phi\mu$（$\phi\in[2,10]$）。

<a id="thm-ddp-al-conv"></a>

> [!WARNING]
> **定理 31.6：增广拉格朗日外层乘子迭代的局部收敛率，Bertsekas 1982**
>
> 设原约束最优控制问题的极值点满足线性独立约束规范（LICQ）、严格互补与二阶充分条件。则存在有限阈值 $\bar{\mu}>0$，当罚因子 $\mu_j\ge\bar{\mu}$ 时，精确求解内层子问题诱导的外层乘子序列局部线性收敛：$\|\boldsymbol{\lambda}^{(j+1)}-\boldsymbol{\lambda}^\star\|\le\frac{M}{\mu_j}\|\boldsymbol{\lambda}^{(j)}-\boldsymbol{\lambda}^\star\|$；若令 $\mu_j\to\infty$，则渐近呈超线性收敛 [Bertsekas, 1982]。

纯增广拉格朗日法要达到 $10^{-8}$ 级高精度约束满足往往需要把 $\mu$ 推高至 $10^7$ 以上，导致 $\mathbf{Q}_{uu}^{\mathrm{AL\text{-}GN}}$ 条件数恶化、内层步长受阻。ALTRO 用“粗搜加精修”的三阶段流水线彻底避开了大罚因子病态尾巴 [Howell et al., 2019]：**第一阶段**在温和罚因子 $\mu$ 下用 AL-iLQR 快速推进到中等可行容差（如 $\|\mathbf{c}\|_\infty\le 10^{-3}$）并识别出稳定的有效约束集；**第二阶段**切换至整条轨迹联合空间上的活动集投影牛顿法，利用分块三对角黎卡提消元直接求解线性化有效约束 KKT 系统，无需继续放大 $\mu$ 即在 $3\sim 5$ 步内以二次收敛率将约束残差压至 $10^{-8}$ 以下；对于二阶锥摩擦约束（ALTRO-C [Jackson et al., 2021]），只需将外层非负标量投影替换为二阶锥对偶投影算子即可原生处理。

<a id="sec-ddp-fddp"></a>
## 多段射击可行性驱动 DDP 与近端原始—对偶 DDP
<a id="sec-ddp-fddp-core"></a>
### FDDP：含动力学缺陷的多段射击递推
单射击 DDP 要求初始标称轨迹必须由某组输入前向积分产生。在人形空翻或穿越狭窄走廊等复杂机动中，任何天真的初始输入序列都会在前几步摔倒发散，而运动捕捉关键帧或几何规划器给出的参考状态序列 $(\bar{\mathbf{x}}_{0:N},\bar{\mathbf{u}}_{0:N-1})$ 虽然姿态合理，却不满足动力学等式 $\bar{\mathbf{x}}_{k+1}=\mathbf{f}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$。

Mastalli 等提出的**可行性驱动微分动态规划**（Feasibility-Driven DDP, FDDP）将多段射击（multiple shooting）引入 DDP 框架，允许迭代过程中的标称轨迹存在非零**动力学缺陷**（defect / gap） [Mastalli et al., 2020]。设给定实测初始状态为 $\tilde{\mathbf{x}}_0$，当前标称状态—输入节点对为 $(\bar{\mathbf{x}}_{0:N},\bar{\mathbf{u}}_{0:N-1})$，按本书统一的李群右差分约定（欧氏空间即为标准向量减法），定义初始节点缺陷与各段动力学闭合缺陷为：

<a id="eq-ddp-defect"></a>

$$
\bar{\mathbf{f}}_0\triangleq \tilde{\mathbf{x}}_0\ominus\bar{\mathbf{x}}_0,\qquad
  \bar{\mathbf{f}}_{k+1}\triangleq \mathbf{f}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)\ominus\bar{\mathbf{x}}_{k+1}\in T_{\bar{\mathbf{x}}_{k+1}}\mathcal{X},\quad k=0,\dots,N-1. \tag{31.17}
$$

当且仅当所有 $\bar{\mathbf{f}}_k=\mathbf{0}$（$k=0,\dots,N$）时，整条轨迹精确闭合满足动力学。为在线搜索中同时兼顾降低目标代价与消除动力学缺陷，引入带罚权 $\nu>0$ 的 $\ell_1$ 精确罚价值函数（merit function）：

<a id="eq-ddp-merit"></a>

$$
\Phi(\bar{\mathbf{x}}_{0:N},\bar{\mathbf{u}}_{0:N-1};\nu)
  = J(\bar{\mathbf{x}}_{0:N},\bar{\mathbf{u}}_{0:N-1}) + \nu\sum_{k=0}^{N}\|\bar{\mathbf{f}}_k\|_1, \tag{31.18}
$$

当 $\nu>\max_k\|\boldsymbol{\lambda}_k^\star\|_\infty$ 时，$\Phi$ 的局部极小点与原多段射击约束问题一致 [Nocedal et al., 2006]。

FDDP 对反向扫描的唯一改动极为凝练：在第 $k$ 拍组装局部动作值函数导数 [式 (31.4)](#eq-ddp-Q6) 之前，由于下一节点真实展开点是 $\bar{\mathbf{x}}_{k+1}$ 而标称一步动力学落点偏在 $\mathbf{f}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)=\bar{\mathbf{x}}_{k+1}\oplus\bar{\mathbf{f}}_{k+1}$，二阶值函数近似在一步落点处的有效梯度需叠加一项**缺陷曲率修正**：

<a id="eq-ddp-defect-corr"></a>

$$
\boxed{\;\mathbf{V}_x^{+} \triangleq \mathbf{V}_x' + \mathbf{V}_{xx}'\,\bar{\mathbf{f}}_{k+1},\;} \tag{31.19}
$$

随后将 [式 (31.4)](#eq-ddp-Q6) 一阶项中的 $\mathbf{V}_x'$ 替换为 $\mathbf{V}_x^{+}$（即 $\mathbf{Q}_x=\boldsymbol{\ell}_x+\mathbf{f}_x^\top\mathbf{V}_x^{+}$，$\mathbf{Q}_u=\boldsymbol{\ell}_u+\mathbf{f}_u^\top\mathbf{V}_x^{+}$），其余增益计算与值函数回传公式完全不变！在前向试探步长 $\alpha\in(0,1]$ 时，各段节点按比例 $(1-\alpha)$ 线性收缩原有缺陷：

<a id="eq-ddp-fddp-forward"></a>

$$
\hat{\mathbf{x}}_0 = \tilde{\mathbf{x}}_0\oplus(\alpha-1)\bar{\mathbf{f}}_0,\qquad
  \hat{\mathbf{x}}_{k+1} = \mathbf{f}_k(\hat{\mathbf{x}}_k,\hat{\mathbf{u}}_k)\oplus(\alpha-1)\bar{\mathbf{f}}_{k+1},\quad k=0,\dots,N-1, \tag{31.20}
$$

其中 $\hat{\mathbf{u}}_k=\bar{\mathbf{u}}_k+\alpha\mathbf{k}_k+\mathbf{K}_k(\hat{\mathbf{x}}_k\ominus\bar{\mathbf{x}}_k)$。检验两端点：当 $\alpha=0$（且控制未动）时，$\mathbf{f}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)\oplus(-\bar{\mathbf{f}}_{k+1})=\bar{\mathbf{x}}_{k+1}\mathrm{Exp}(\bar{\mathbf{f}}_{k+1})\mathrm{Exp}(-\bar{\mathbf{f}}_{k+1})=\bar{\mathbf{x}}_{k+1}$，严格退回当前多段射击节点（即使在非交换李群 $\mathrm{SO}(3)$ 上也精确成立！）；当接受全步长 $\alpha=1$ 时，所有缺陷一步精确清零，轨迹闭合为标准单射击可行轨迹（单打靶发散与 FDDP 缺陷闭合过程的几何对照见 [图 31.3](#fig-ddp-single-vs-fddp)）。

<a id="fig-ddp-single-vs-fddp"></a>

![图 31.3](assets/fig_ddp_single_vs_fddp.svg)

*图 31.3：不稳定非线性系统上标准单打靶 DDP/iLQR 与可行性驱动多段打靶 FDDP 的几何与收敛机理对比（$\dot{x}=0.85x+0.08x^2+u$，$x_0=0.8$，$N=5$ 段、每段 $\Delta t=0.5$ s；运行代价 $\ell_k=\bigl[1.25(x_k-0.1)^2+0.2u_k^2\bigr]\Delta t$，终端代价 $12.5(x_N-0.1)^2$；Python 迭代验算，最优轨线 $x_k\approx0.80,0.29,0.15,0.11,0.10,0.10$）。（a）标准单打靶从不良初猜 $\bar{\mathbf{u}}_k\equiv\mathbf{0}$ 沿单条连续积分指数发散冲出可行走廊，导致末端状态与雅可比条件数爆炸；（b）FDDP 允许走廊内的初始参考节点 $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$ 保留分段打靶动力学缺陷 $\bar{\mathbf{f}}_{k+1}=\mathbf{f}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)\ominus\bar{\mathbf{x}}_{k+1}$（竖直红色箭头），经阻尼步（如 $\alpha=0.5$，蓝虚线缺口减半）与全步收缩后平滑闭合为严格可行的最优轨迹（绿实线，$\bar{\mathbf{f}}_k=\mathbf{0}$）。*

相应地，由于前向步同时收缩了非零动力学缺陷 $\bar{\mathbf{f}}_k$，线搜索接受准则中的二阶预测代价变化量 $\Delta J(\alpha)$ 不能直接沿用仅含前馈控制项的单射击公式 [式 (31.8)](#eq-ddp-deltaJ)，而必须补入缺陷闭合对一阶方向导数与二阶曲率的贡献。记全步长线性化切空间偏差序列为 $\delta\mathbf{x}_0=\bar{\mathbf{f}}_0$、$\delta\mathbf{x}_{k+1}=\mathbf{f}_{x,k}\delta\mathbf{x}_k+\mathbf{f}_{u,k}(\mathbf{k}_k+\mathbf{K}_k\delta\mathbf{x}_k)+\bar{\mathbf{f}}_{k+1}$（试探步长 $\alpha$ 下有 $\hat{\mathbf{x}}_k(\alpha)\ominus\bar{\mathbf{x}}_k=\alpha\delta\mathbf{x}_k+O(\alpha^2)$），在高斯–牛顿二阶模型下沿 [式 (31.20)](#eq-ddp-fddp-forward) 逐拍望远镜累加，得到含缺陷闭合项的期望代价变化模型 [Mastalli et al., 2020]：

<a id="eq-ddp-fddp-deltaJ"></a>

$$
\Delta J(\alpha)=\alpha\,\Delta_1+\frac{\alpha^2}{2}\,\Delta_2,\qquad
  \begin{aligned}
    \Delta_1 &= \sum_{k=0}^{N-1}\mathbf{k}_k^\top\mathbf{Q}_{u,k} + \sum_{k=0}^{N}\bar{\mathbf{f}}_k^\top\Bigl(\mathbf{V}_{x,k}-\mathbf{V}_{xx,k}\bigl(\delta\mathbf{x}_k-\bar{\mathbf{f}}_k\bigr)\Bigr),\\
    \Delta_2 &= \sum_{k=0}^{N-1}\mathbf{k}_k^\top\mathbf{Q}_{uu,k}\mathbf{k}_k + \sum_{k=0}^{N}\bar{\mathbf{f}}_k^\top\mathbf{V}_{xx,k}\bigl(2\delta\mathbf{x}_k-\bar{\mathbf{f}}_k\bigr).
  \end{aligned} \tag{31.21}
$$

当整条轨迹已闭合（$\bar{\mathbf{f}}_k=\mathbf{0}$）时，[式 (31.21)](#eq-ddp-fddp-deltaJ) 直接退化为单射击公式 [式 (31.8)](#eq-ddp-deltaJ)；而在一步消除全部缺陷的全步长 $\alpha=1$ 处，$\Delta_1+\frac{1}{2}\Delta_2$ 中的 $\delta\mathbf{x}_k$ 交叉项精确抵消，化简为 $\Delta J(1)=\sum_{k=0}^{N-1}(\mathbf{k}_k^\top\mathbf{Q}_{u,k}+\frac{1}{2}\mathbf{k}_k^\top\mathbf{Q}_{uu,k}\mathbf{k}_k)+\sum_{k=0}^{N}(\mathbf{V}_{x,k}^\top\bar{\mathbf{f}}_k+\frac{1}{2}\bar{\mathbf{f}}_k^\top\mathbf{V}_{xx,k}\bar{\mathbf{f}}_k)$。由于把违反动力学的参考序列拉回可行流形可能令纯目标代价 $J$ 本身升高（$\Delta J(\alpha)>0$），FDDP 线搜索或结合 $\ell_1$ 精确罚函数 [式 (31.18)](#eq-ddp-merit)（其预测变化量再叠加缺陷线性闭合下降项 $-\alpha\nu\sum_{k=0}^{N}\|\bar{\mathbf{f}}_k\|_1$），或对 $\Delta J(\alpha)\le 0$ 与 $\Delta J(\alpha)>0$ 分支施加广义 Goldstein 接受条件 [Mastalli et al., 2020]。

<a id="thm-ddp-fddp-sqp"></a>

> [!WARNING]
> **定理 31.7：FDDP 与多段射击序列二次规划的分块消元等价性，Mastalli 2020**
>
> 对多段射击非线性规划 $\min_{\mathbf{x}_{0:N},\mathbf{u}_{0:N-1}} J$ s.t. $\tilde{\mathbf{x}}_0\ominus\mathbf{x}_0=\mathbf{0}$、$\mathbf{f}_k(\mathbf{x}_k,\mathbf{u}_k)\ominus\mathbf{x}_{k+1}=\mathbf{0}$ 的一阶最优性 KKT 系统作一步牛顿（或高斯–牛顿）线性化，通过黎卡提递推消去中间状态增量与协态增量所得的搜索方向 $(\delta\mathbf{x}_{0:N},\delta\mathbf{u}_{0:N-1})$，与带缺陷修正 [式 (31.19)](#eq-ddp-defect-corr) 的 FDDP 反向扫描加线性化前向传播完全一致 [Mastalli et al., 2020]。

将 FDDP 的反向子问题替换为 [第 31.9.2 节](#sec-ddp-box) 的投影牛顿 Box-QP 即得到 **Box-FDDP** [Mastalli et al., 2022]，兼顾不可行参考轨迹热启动与电机硬力矩限幅。

<a id="sec-ddp-proxddp"></a>
### ProxDDP：嵌入单次黎卡提扫描的近端原始—对偶方法
ALTRO 需要跑“外层更新乘子 $\times$ 内层多次 iLQR”的双循环，在线硬实时控制希望像 SQP 一样在单层迭代中同步更新原始轨迹与约束对偶乘子。Jallet 等提出的 **ProxDDP**（开源库 Aligator）将近端增广拉格朗日步直接嵌入单次扩展黎卡提扫描 [Jallet et al., 2025]。

以阶段等式约束 $\mathbf{c}_k(\mathbf{x}_k,\mathbf{u}_k)=\mathbf{0}$（不等式经移位投影算子同构处理）为例，记当前对偶乘子估计为 $\bar{\boldsymbol{\lambda}}_k$、近端正则步长为 $\mu_{\mathrm{prox}}>0$（对应罚权重 $\mu=1/\mu_{\mathrm{prox}}$），第 $k$ 拍关于控制偏差 $\delta\mathbf{u}_k$ 与乘子增量 $\delta\boldsymbol{\lambda}_k=\boldsymbol{\lambda}_k-\bar{\boldsymbol{\lambda}}_k$ 的局部近端原始–对偶鞍点方程组为：

$$
\begin{bmatrix}
    \mathbf{Q}_{uu} & \mathbf{G}_u^\top \\
    \mathbf{G}_u & -\mu_{\mathrm{prox}}\mathbf{I}_p
  \end{bmatrix}
  \begin{bmatrix}\delta\mathbf{u}_k\\\delta\boldsymbol{\lambda}_k\end{bmatrix}
  = -\begin{bmatrix}
    \mathbf{Q}_u + \mathbf{G}_u^\top\bar{\boldsymbol{\lambda}}_k + \mathbf{Q}_{ux}\delta\mathbf{x}_k\\
    \mathbf{c}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k) + \mathbf{G}_x\delta\mathbf{x}_k
  \end{bmatrix},
$$

其中 $\mathbf{G}_x=\frac{\partial\mathbf{c}_k}{\partial\mathbf{x}_k}$、$\mathbf{G}_u=\frac{\partial\mathbf{c}_k}{\partial\mathbf{u}_k}$。注意右下块 $-\mu_{\mathrm{prox}}\mathbf{I}_p\prec\mathbf{0}$ 严格可逆（消除了标准 KKT 系统右下零块在约束冗余时的奇异性）！先用第二行显式消去 $\delta\boldsymbol{\lambda}_k=\mu\bigl(\mathbf{c}_k+\mathbf{G}_x\delta\mathbf{x}_k+\mathbf{G}_u\delta\mathbf{u}_k\bigr)$（其中 $\mu=1/\mu_{\mathrm{prox}}$），再附加极小原始近端阻尼 $\frac{1}{\rho}\mathbf{I}_m$，即化归为单次黎卡提可控形式：

<a id="eq-ddp-prox-Q"></a>

$$
\tilde{\mathbf{Q}}_{uu}=\mathbf{Q}_{uu}+\mu\,\mathbf{G}_u^\top\mathbf{G}_u+\frac{1}{\rho}\mathbf{I}_m,\quad
  \tilde{\mathbf{Q}}_{ux}=\mathbf{Q}_{ux}+\mu\,\mathbf{G}_u^\top\mathbf{G}_x,\quad
  \tilde{\mathbf{Q}}_u=\mathbf{Q}_u+\mathbf{G}_u^\top\bigl(\bar{\boldsymbol{\lambda}}_k+\mu\,\mathbf{c}_k\bigr). \tag{31.22}
$$

解出 $(\mathbf{k}_k,\mathbf{K}_k)=-\tilde{\mathbf{Q}}_{uu}^{-1}(\tilde{\mathbf{Q}}_u,\tilde{\mathbf{Q}}_{ux})$ 的同时立得对偶乘子的前馈—反馈仿射更新律 $\delta\boldsymbol{\lambda}_k=\mathbf{l}_k+\mathbf{L}_k\delta\mathbf{x}_k$，使一次反向加前向扫描同步推进原始状态、控制与全部对偶乘子 [Rockafellar, 1976; Jallet et al., 2025]。ALTRO 与 ProxDDP 的机制对照见 [表 31.2](#tab-ddp-altro-prox)。

<a id="tab-ddp-altro-prox"></a>

*表 31.2：两类通用约束 DDP 求解器（ALTRO 与 ProxDDP）机制对照*

| 比较维度 | ALTRO（增广拉格朗日 + 投影牛顿） | ProxDDP（近端原始—对偶内嵌） |
|:---|:---|:---|
| 循环层次 | 外层乘子更新嵌套内层 iLQR + 末端精炼 | 单层迭代，原始与对偶变量同轮黎卡提更新 |
| 单拍线性代数 | 标准 $\tilde{\mathbf{Q}}_{uu}$ Cholesky 分解 | 修正鞍点块或消元后 $\tilde{\mathbf{Q}}_{uu}$ 分解 |
| 秩亏约束鲁棒性 | 第二阶段有效集投影需约束线性独立 | 对偶近端项 $-\mu_{\mathrm{prox}}\mathbf{I}$ 天然正则化冗余约束 |
| 热启动便利度 | 移位状态、控制与外层乘子估计 | 原始—对偶轨迹同步移位，契合千赫兹实时迭代 |
| 支持约束类型 | 等式、不等式、二阶摩擦锥（ALTRO-C） | 等式、不等式、二阶锥等闭凸集投影 |

<a id="sec-ddp-contact"></a>
## 接触摩擦锥与非线性 MPC 终端配料
<a id="sec-ddp-friction"></a>
### 接触摩擦锥约束的嵌入方式
在含地面或环境接触的轨迹优化中，三维点接触反力 $\mathbf{f}_c=[f_x,f_y,f_n]^\top$ 须满足库仑二阶摩擦锥约束 $\sqrt{f_x^2+f_y^2}\le\mu_{\mathrm{fric}}f_n$（$f_n\ge 0$）。在约束 DDP 中有两条处理路径：其一是采用多面体内接线性化——例如四面内接金字塔 $|f_x|\le\frac{\mu_{\mathrm{fric}}}{\sqrt{2}}f_n$、$|f_y|\le\frac{\mu_{\mathrm{fric}}}{\sqrt{2}}f_n$（保守折减约 $29.3\%$）或八面内接棱锥（保守折减约 $7.6\%$），将其化为标准线性不等式 $\mathbf{W}\mathbf{f}_c\le\mathbf{0}$ 交由 AL-iLQR 或 ProxDDP 求解；其二是直接利用二阶锥的闭式投影算子（ALTRO-C 或锥近端 ProxDDP [Jackson et al., 2021; Jallet et al., 2025]）无损保持各向同性摩擦极限。关于面接触脚底压力中心（CoP）与六维接触力旋量锥（wrench cone [Caron, 2015]）以及多刚体逆动力学解析偏导的专门建模，将在《机器人学基础》卷相应章节详细展开；工程规划时通常还将名义摩擦系数乘 $0.6\sim 0.7$ 的安全裕度以抵御地面湿滑不确定性。

<a id="sec-ddp-terminal"></a>
### 非线性 MPC 终端配料与递归可行性落地
当约束 DDP/iLQR 作为滚动时域非线性 MPC 的在线内层求解器运行时，有限预测步数 $N$ 若缺乏恰当的终端代价与终端集约束，可能为了贪图眼前 $N$ 步的低代价而把系统推向第 $N$ 拍之后无法刹住的失稳状态。本卷第五部 [第 26 章](26_MPC稳定性：终端约束、终端代价与递归可行性.md)（[第 26.4.1 节](26_MPC稳定性：终端约束、终端代价与递归可行性.md#sec-mpc-adv-fourcond)、[定理 26.5](26_MPC稳定性：终端约束、终端代价与递归可行性.md#thm-mpc-adv-main)）与 [第 27 章](27_非线性模型预测控制.md)（[定理 27.4](27_非线性模型预测控制.md#thm-mpcnl-d-lyap)）已经完整建立了保证名义递归可行性与渐近稳定的 Mayne–Rawlings–Rao–Scokaert 四条件 [Mayne et al., 2000]，此处按全卷统一编号简要回顾其离散时间形式，并重点阐明非线性系统终端配料的裕量构造与约束 DDP 实现：

<a id="thm-ddp-mayne"></a>

> [!WARNING]
> **定理 31.8：离散非线性 MPC 终端稳定性四条件回顾，对齐 [定理 26.5](26_MPC稳定性：终端约束、终端代价与递归可行性.md#thm-mpc-adv-main)**
>
> 设平衡点满足 $\mathbf{f}(\mathbf{0},\mathbf{0})=\mathbf{0}$，阶段代价关于状态与输入连续正定，终端集 $\mathcal{X}_f$（闭且含原点邻域）、连续正定终端代价 $V_f(\mathbf{x})$（$V_f(\mathbf{0})=0$）与局部终端控制律 $\boldsymbol{\kappa}_f(\mathbf{x})$ 满足： **(A1) 状态容许** $\mathcal{X}_f\subseteq\mathcal{X}$； **(A2) 输入容许** 对一切 $\mathbf{x}\in\mathcal{X}_f$ 有 $\boldsymbol{\kappa}_f(\mathbf{x})\in\mathcal{U}$； **(A3) 正向不变** 对一切 $\mathbf{x}\in\mathcal{X}_f$ 有 $\mathbf{f}(\mathbf{x},\boldsymbol{\kappa}_f(\mathbf{x}))\in\mathcal{X}_f$； **(A4) 局部下降** 对一切 $\mathbf{x}\in\mathcal{X}_f$ 有 $V_f\bigl(\mathbf{f}(\mathbf{x},\boldsymbol{\kappa}_f(\mathbf{x}))\bigr)-V_f(\mathbf{x})\le -\ell\bigl(\mathbf{x},\boldsymbol{\kappa}_f(\mathbf{x})\bigr)$。 则配备终端约束 $\mathbf{x}_N\in\mathcal{X}_f$ 的滚动时域最优控制闭环在可行域内递归可行，且原点名义渐近稳定（完整证明见 [定理 26.5](26_MPC稳定性：终端约束、终端代价与递归可行性.md#thm-mpc-adv-main)）。

**为什么非线性系统不能直接照搬平衡点精确 DARE 解。** 在线性系统 $\mathbf{x}_{k+1}=\mathbf{A}\mathbf{x}_k+\mathbf{B}\mathbf{u}_k$、二次代价 $\ell(\mathbf{x},\mathbf{u})=\frac{1}{2}(\mathbf{x}^\top\mathbf{Q}\mathbf{x}+\mathbf{u}^\top\mathbf{R}\mathbf{u})$ 下，取无穷时域离散代数黎卡提方程（DARE）精确正定解 $\mathbf{P}_{\mathrm{DARE}}$ 与负反馈增益 $\boldsymbol{\kappa}_f(\mathbf{x})=-\mathbf{K}_{\mathrm{LQR}}\mathbf{x}$（闭环矩阵 $\mathbf{A}_{\mathrm{cl}}=\mathbf{A}-\mathbf{B}\mathbf{K}_{\mathrm{LQR}}$），李雅普诺夫恒等式 $\mathbf{A}_{\mathrm{cl}}^\top\mathbf{P}_{\mathrm{DARE}}\mathbf{A}_{\mathrm{cl}}-\mathbf{P}_{\mathrm{DARE}}=-(\mathbf{Q}+\mathbf{K}_{\mathrm{LQR}}^\top\mathbf{R}\mathbf{K}_{\mathrm{LQR}})$ 使局部下降条件 (A4) **恰好取等号**（见 [第 26.5.1 节](26_MPC稳定性：终端约束、终端代价与递归可行性.md#sec-mpc-adv-pipeline)）。

然而，对于真实非线性系统 $\mathbf{f}(\mathbf{x},-\mathbf{K}_{\mathrm{LQR}}\mathbf{x})=\mathbf{A}_{\mathrm{cl}}\mathbf{x}+\boldsymbol{\phi}(\mathbf{x})$（其中高阶非线性余项满足 $\|\boldsymbol{\phi}(\mathbf{x})\|=O(\|\mathbf{x}\|^2)$），若直接令 $V_f(\mathbf{x})=\frac{1}{2}\mathbf{x}^\top\mathbf{P}_{\mathrm{DARE}}\mathbf{x}$，代入计算得：

$$
V_f\bigl(\mathbf{f}(\mathbf{x},-\mathbf{K}_{\mathrm{LQR}}\mathbf{x})\bigr)-V_f(\mathbf{x})+\ell(\mathbf{x},-\mathbf{K}_{\mathrm{LQR}}\mathbf{x})
  = \mathbf{x}^\top\mathbf{A}_{\mathrm{cl}}^\top\mathbf{P}_{\mathrm{DARE}}\boldsymbol{\phi}(\mathbf{x})
  +\frac{1}{2}\boldsymbol{\phi}(\mathbf{x})^\top\mathbf{P}_{\mathrm{DARE}}\boldsymbol{\phi}(\mathbf{x}).
$$

由于二阶负定项已经被阶段代价分毫不剩地抵消，右端主导的三次项 $\mathbf{x}^\top\mathbf{A}_{\mathrm{cl}}^\top\mathbf{P}_{\mathrm{DARE}}\boldsymbol{\phi}(\mathbf{x})$ 在反转 $\mathbf{x}$ 正负号时必然有一侧严格大于零！例如标量非线性系统 $x_{k+1}=x_k+u_k+0.2x_k^2$（$Q=R=1$，精确 DARE 解 $P_{\mathrm{DARE}}=\frac{1+\sqrt{5}}{2}$，$K_{\mathrm{LQR}}=1/P_{\mathrm{DARE}}$），对**任意小**的正初值 $x>0$，三次余项恒为正，导致精确 DARE 解在原点的任何开邻域内都违反局部下降条件 (A4)！

正确的非线性终端配料构造（完整推导见 [第 26.5.2 节](26_MPC稳定性：终端约束、终端代价与递归可行性.md#sec-mpc-adv-qih)、[定理 27.4](27_非线性模型预测控制.md#thm-mpcnl-d-lyap)）必须**预留严格大于 $1$ 的裕量放大因子 $\kappa>1$**：先由平衡点线性化求出镇定增益 $\mathbf{K}_{\mathrm{LQR}}$（使 $\mathbf{A}_{\mathrm{cl}}$ Schur 稳定），再选 $\kappa>1$（如 $\kappa=1.2$）求解带裕量的离散李雅普诺夫方程

$$
\mathbf{A}_{\mathrm{cl}}^\top\mathbf{P}\mathbf{A}_{\mathrm{cl}}-\mathbf{P}
  = -\kappa\bigl(\mathbf{Q}+\mathbf{K}_{\mathrm{LQR}}^\top\mathbf{R}\mathbf{K}_{\mathrm{LQR}}\bigr),
$$

令 $V_f(\mathbf{x})=\frac{1}{2}\mathbf{x}^\top\mathbf{P}\mathbf{x}$。多出的二次负定裕量 $-(\kappa-1)\ell(\mathbf{x},-\mathbf{K}_{\mathrm{LQR}}\mathbf{x})$ 在充分小的终端椭球 $\mathcal{X}_f=\{\mathbf{x}:\frac{1}{2}\mathbf{x}^\top\mathbf{P}\mathbf{x}\le\alpha\}$ 内完全压制三次及以上余项，同时令 $\alpha>0$ 小于输入与状态线性化边界的相切半径（[式 (26.19)](26_MPC稳定性：终端约束、终端代价与递归可行性.md#eq-mpc-alpha-star)），即可严格满足 (A1)–(A4)。在约束 DDP 实现中，终端代价 $V_f(\mathbf{x}_N)$ 直接提供反向扫描初值 $\mathbf{V}_{x,N}=\mathbf{P}\bar{\mathbf{x}}_N$、$\mathbf{V}_{xx,N}=\mathbf{P}$，而标量二次终端不等式 $c_N(\mathbf{x}_N)=\frac{1}{2}\mathbf{x}_N^\top\mathbf{P}\mathbf{x}_N-\alpha\le 0$ 仅是终端节点上的一维凸约束，可由 AL-iLQR/ALTRO 或 ProxDDP 在 $k=N$ 处零额外阶次地处理。

<a id="sec-ddp-lie-sqp"></a>
## 李群流形 DDP 与序列二次规划统一谱系
<a id="sec-ddp-lie"></a>
### 李群流形上的右扰动 DDP
四旋翼无人机与浮动基足式/人形机器人的位形空间包含三维旋转群 $\mathrm{SO}(3)$ 或刚体位姿群 $\mathrm{SE}(3)$。若对旋转矩阵或单位四元数强行作欧氏空间加减法，不仅有限步更新会脱离流形破坏正交/单位模约束，四元数双重覆盖 $\pm\mathbf{q}_{R}$ 还会在跨半球处产生虚假大梯度。

遵循全书《数学基础》卷（[第 7 章](../数学基础/07_李群与李代数.md)）统一的**右扰动与右差分约定**，设状态流形 $\mathcal{M}$ 在点 $\bar{\mathbf{x}}\in\mathcal{M}$ 处的局部切空间同构于 $\mathbb{R}^{n_\xi}$（例如含单位四元数姿态的四旋翼状态坐标为 $13$ 维，但切空间维数 $n_\xi=12$）：

1.  **流形前向更新与状态右差分**：流形步进写作 $\mathbf{x}=\bar{\mathbf{x}}\oplus\delta\boldsymbol{\xi}\triangleq\bar{\mathbf{x}}\,\mathrm{Exp}(\delta\boldsymbol{\xi})$；给定真实或试探状态 $\mathbf{x}$ 相对于标称状态 $\bar{\mathbf{x}}$ 的局部切向量偏差，严格定义为**目标在前、基准在后**的右差分：

    $$
    \delta\boldsymbol{\xi}=\mathbf{x}\ominus\bar{\mathbf{x}}\triangleq\mathrm{Log}(\bar{\mathbf{x}}^{-1}\mathbf{x})\in\mathbb{R}^{n_\xi},
    $$

    使其在欧氏空间退化为 $\mathbf{x}-\bar{\mathbf{x}}$，且恒满足 $(\bar{\mathbf{x}}\oplus\delta\boldsymbol{\xi})\ominus\bar{\mathbf{x}}=\delta\boldsymbol{\xi}$（若颠倒 $\ominus$ 的左右操作数，切空间偏差与多段射击缺陷将整体反号！）。

2.  **位姿跟踪残差与切空间动力学雅可比**：以旋转跟踪代价 $\ell_{\mathrm{rot}}(\mathbf{R}_k)=\frac{1}{2}\|\mathbf{r}_k(\mathbf{R}_k)\|_{\mathbf{W}}^2$ 为例，右不变姿态残差定义为 $\mathbf{r}_k(\mathbf{R}_k)\triangleq\mathbf{R}_k\ominus\mathbf{R}_{\mathrm{ref},k}=\mathrm{Log}(\mathbf{R}_{\mathrm{ref},k}^\top\mathbf{R}_k)\in\mathbb{R}^3$。当状态作右扰动 $\mathbf{R}_k=\bar{\mathbf{R}}_k\,\mathrm{Exp}(\delta\boldsymbol{\xi}_k)$ 时，由指数映射的右雅可比逆展开公式（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）：

    $$
    \mathbf{r}_k\bigl(\bar{\mathbf{R}}_k\oplus\delta\boldsymbol{\xi}_k\bigr)
        = \mathrm{Log}\!\bigl(\mathrm{Exp}(\bar{\mathbf{r}}_k)\,\mathrm{Exp}(\delta\boldsymbol{\xi}_k)\bigr)
        = \bar{\mathbf{r}}_k + \mathbf{J}_r^{-1}(\bar{\mathbf{r}}_k)\,\delta\boldsymbol{\xi}_k + O(\|\delta\boldsymbol{\xi}_k\|^2),
    $$

    残差对切向量 $\delta\boldsymbol{\xi}_k$ 的精确解析雅可比为 $+\mathbf{J}_r^{-1}(\bar{\mathbf{r}}_k)$（其中 $\bar{\mathbf{r}}_k=\bar{\mathbf{R}}_k\ominus\mathbf{R}_{\mathrm{ref},k}$）。同理，流形离散动力学在标称点处的切空间雅可比 $(\mathbf{F}_{x,k},\mathbf{F}_{u,k})$ 由右差分一阶关系 $\mathbf{f}_k(\bar{\mathbf{x}}_k\oplus\delta\boldsymbol{\xi}_k,\bar{\mathbf{u}}_k+\delta\mathbf{u}_k)\ominus\mathbf{f}_k(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)=\mathbf{F}_{x,k}\delta\boldsymbol{\xi}_k+\mathbf{F}_{u,k}\delta\mathbf{u}_k+O(2)$ 定义。在全部局部导数投影到 $n_\xi$ 维切空间之后，[式 (31.4)](#eq-ddp-Q6)–[式 (31.6)](#eq-ddp-schur) 的黎卡提矩阵递推无需改动任何代数结构即可原样运行。

<a id="sec-ddp-sqp"></a>
### 序列二次规划（SQP）统一谱系与可微控制层
结合本卷第五部 [第 30.4.3 节](30_数值最优控制、显式MPC与工程实现.md#sec-mpcnum-sqp) 的直接转录视角，我们可以把 DDP 家族与当代主流数值最优控制求解器（如 acados、IPOPT）放在同一张序列二次规划（SQP）谱系图上审视（[表 31.3](#tab-ddp-sqp)）：无论是单射击还是多段射击，非线性最优控制每轮迭代的底层核心都是求解一个具有马尔可夫块三对角结构的线性化 KKT 系统。DDP/FDDP/ProxDDP 选择用动态规划与黎卡提递推在 $O(N)$ 时间内消元，天然产出局部闭环反馈增益 $\mathbf{K}_k$ 并避免依赖通用稀疏矩阵分解库；直接配点加通用内点法（如 IPOPT）则把所有状态、控制和复杂路径约束保留在一个大型稀疏矩阵中统一作稀疏 $\mathrm{LDL}^\top$ 分解，单步较慢但对复杂非结构化路径约束更为灵活。实时迭代（RTI [Diehl et al., 2005]，见 [第 30.5.3 节](30_数值最优控制、显式MPC与工程实现.md#sec-mpcnum-rti)）在这两套语言下同样相通：每个控制周期只执行一次反向黎卡提扫描与一步前向更新，依靠相邻时刻标称轨迹的热启动收缩保证闭环跟踪稳定。

<a id="tab-ddp-sqp"></a>

*表 31.3：DDP 家族与直接法非线性规划求解器的统一谱系对照*

| 求解方法 | 轨迹变量表述 | 二阶曲率近似 | 线性化 KKT 消元方式 | 局部渐近收敛率 |
|:---|:---|:---|:---|:---|
| 经典 DDP | 单射击（消状态） | 精确二阶（含动力学张量） | 反向黎卡提递推 | 二次收敛 |
| iLQR / Box-DDP | 单射击（消状态） | 高斯–牛顿（省张量） | 反向黎卡提 / 投影牛顿 | 超线性（零残差近二次） |
| FDDP / Box-FDDP | 多段射击（含缺陷） | 高斯–牛顿 + 缺陷修正 | 分块凝聚黎卡提递推 | 超线性 |
| ALTRO | 单/多段射击 | 高斯–牛顿 + AL 外层 | 黎卡提 + 轨迹投影牛顿 | 线性转末端二次 |
| ProxDDP | 多段射击 | 高斯–牛顿 + 近端鞍点 | 原始—对偶扩展黎卡提 | 线性至超线性 |
| acados（RTI-SQP） | 多段射击 | 显式高斯–牛顿 | HPIPM 分块黎卡提 QP | 超线性 |
| IPOPT（直接配点） | 全离散节点配点 | 精确拉格朗日 Hessian / L-BFGS | 通用稀疏对称不定 $\mathrm{LDL}^\top$ | 二次 / 超线性 |

此外，当把训练有素或在线收敛的 Box-iLQR/LQR 嵌入上层参数辨识或策略学习回路时（即可微模型预测控制，Amos 等 2018 [Amos et al., 2018]），切忌将几十轮前向—反向迭代在自动微分计算图中强行展开（unrolling），因为迭代展开既耗尽显存又易引发梯度消失或爆炸；正确做法是在收敛不动点 $(\mathbf{x}^\star,\mathbf{u}^\star)$ 处对有效集 KKT 条件做**隐函数微分**，反向敏感度方程本身恰好具有同一套时变 LQR 结构，仅需额外跑一次 $O(N n^3)$ 的反向黎卡提扫描即可精确算出最优控制对代价权重或动力学参数的梯度。至于无导数随机采样的模型预测路径积分控制（MPPI，源于 Kappen 路径积分线性化 HJB 理论 [Kappen, 2005]），它通过蒙特卡洛轨迹加权平均绕开局部梯度陷阱，工程上常作为 DDP/iLQR 的全局粗初值生成器协同工作。

<a id="sec-ddp-summary"></a>
## 本章小结
本章围绕“如何在保持 $O(N)$ 时间分解与局部闭环反馈的前提下求解高维非线性带约束轨迹优化”展开，构建了从无约束 DDP/iLQR 到现代约束李群求解器的完整链条（核心方法取舍速查见 [表 31.4](#tab-ddp-summary)）：

1.  **局部二阶展开与高斯–牛顿简化**：DDP 沿标称轨迹将 Bellman 极小化作二阶展开，用反向黎卡提递推产出前馈步 $\mathbf{k}_k$ 与反馈增益 $\mathbf{K}_k$；iLQR 省去动力学三阶张量缩并项，对应最小二乘高斯–牛顿近似，在 $\boldsymbol{\ell}_{uu}\succ\mathbf{0}$ 下自动保证 $\mathbf{Q}_{uu}\succ\mathbf{0}$。

2.  **闭环线搜索与状态空间信赖域**：前向非线性滚动只缩放前馈项 $\alpha\mathbf{k}_k$ 而不缩放反馈 $\mathbf{K}_k$，伴随望远镜消去保证一阶导数 $\mathcal{J}'(0)=\Delta_1<0$ 严格下降；将阻尼加在 $\mathbf{V}_{xx}'+\mu\mathbf{I}_n$ 等价于下一步状态空间的 Levenberg–Marquardt 信赖域，阻尼增大时仍保留闭环跟踪能力，但值函数回传须采用完整对称通式而非无约束 Schur 补简式。

3.  **约束与流形扩展**：输入箱约束由 Box-DDP 投影牛顿法在自由子空间精确补偿非对角耦合并锁死饱和行反馈；一般状态—输入约束由 AL-iLQR/ALTRO（罚项 $\frac{1}{2}\mathbf{c}_k^\top\mathbf{I}_{\mu,k}\mathbf{c}_k$ 加投影牛顿精炼）或内嵌单次黎卡提扫描的 ProxDDP 处理；坏初值热启动由保留动力学右差分缺陷的 FDDP 多段射击解决；浮动基姿态流形通过右扰动 $\oplus$、右差分 $\mathbf{x}\ominus\bar{\mathbf{x}}$ 与右雅可比逆 $\mathbf{J}_r^{-1}$ 无缝接入。

DDP 家族的所有保证都是**围绕单条轨迹的局部性质**：它能极快地给出一条高质量局部最优轨迹及邻域线性反馈，但回答不了“面对最坏扰动时整个状态空间中究竟哪些区域绝对安全、哪些区域必然撞毁”——这一全局集合级安全验证问题，将由下一章 Hamilton–Jacobi 可达性分析正面接棒。

<a id="tab-ddp-summary"></a>

*表 31.4：本章核心算法模块与工程选型对照表*

| 场景需求与痛点 | 对应机制或变体 | 关键公式与实现守则 |
|:---|:---|:---|
| 高维实时无约束轨迹优化 | iLQR（高斯–牛顿近似） | 省三阶张量，$\boldsymbol{\ell}_{uu}\succ\mathbf{0}\Rightarrow\mathbf{Q}_{uu}\succ\mathbf{0}$（[命题 31.1](#prop-ddp-quu-pd)） |
| 曲率不定或非线性跨步发散 | 状态空间 LM 正则 + 回溯线搜索 | $\tilde{\mathbf{Q}}_{uu}=\mathbf{Q}_{uu}+\mu\mathbf{f}_u^\top\mathbf{f}_u$（[式 (31.10)](#eq-ddp-reg-state)），$\mathbf{K}_k$ 不乘 $\alpha$ |
| 电机扭矩 / 输入上下界饱和 | Box-DDP 投影牛顿法 | 自由块补偿 $\mathbf{Q}_{\mathcal{FC}}\delta\mathbf{u}_{\mathcal{C}}^\star$，饱和行 $\mathbf{K}_{k,\mathcal{C}}=\mathbf{0}$（[式 (31.14)](#eq-ddp-box-K)） |
| 不可行关键帧 / 坏初值热启动 | FDDP 多段射击缺陷闭合 | 梯度加 $\mathbf{V}_{xx}'\bar{\mathbf{f}}_{k+1}$（[式 (31.19)](#eq-ddp-defect-corr)），前向按 $(\alpha-1)\bar{\mathbf{f}}$ 闭合 |
| 状态限位、避障与二阶摩擦锥 | ALTRO 或 ProxDDP | AL 二次罚系数 $\frac{1}{2}\mathbf{c}_k^\top\mathbf{I}_{\mu,k}\mathbf{c}_k$（[式 (31.15)](#eq-ddp-LA)），或近端鞍点消元 |
| 滚动时域 NMPC 闭环稳定托底 | 带裕量 $\kappa>1$ 的终端椭球配料 | 禁用无裕量精确 DARE，解裕量李雅普诺夫方程（[第 31.11.2 节](#sec-ddp-terminal)） |
| 浮动基刚体姿态 $\mathrm{SO}(3)/\mathrm{SE}(3)$ | 李群右扰动 DDP | $\delta\boldsymbol{\xi}=\mathbf{x}\ominus\bar{\mathbf{x}}=\mathrm{Log}(\bar{\mathbf{x}}^{-1}\mathbf{x})$，残差雅可比 $+\mathbf{J}_r^{-1}$ |

**延伸阅读。** 平易直观的轨迹优化导引可参阅 Tedrake《Underactuated Robotics》第 10 章 [Tedrake, 2023]；DDP 的奠基与收敛理论见 Mayne（1966） [Mayne, 1966]、Jacobson 与 Mayne（1970） [Jacobson et al., 1970]、Pantoja（1988） [de O. Pantoja, 1988] 及 Liao 与 Shoemaker（1991） [Liao et al., 1991]；现代机器人工程实现标准见 Tassa 等（IROS 2012, ICRA 2014） [Tassa et al., 2012; Tassa et al., 2014]；约束与多段射击扩展见 Howell 等（ALTRO, IROS 2019） [Howell et al., 2019]、Mastalli 等（FDDP / Box-FDDP, ICRA 2020 / Auton. Robots 2022） [Mastalli et al., 2020; Mastalli et al., 2022] 及 Jallet 等（ProxDDP, IEEE T-RO 2025） [Jallet et al., 2025]。将 DDP/iLQR 推广至多智能体非合作博弈（如 iLQGames）与随机采样规划，以及结合多刚体解析动力学偏导（Pinocchio [Carpentier et al., 2018]）的全身运动控制，将分别在《移动规划与决策》卷与《机器人学基础》卷展开。

> [!WARNING]
> **练习：本章练习**
>
> 1.  **线性二次问题的一步精确收敛证明。**设线性系统 $\mathbf{x}_{k+1}=\mathbf{A}\mathbf{x}_k+\mathbf{B}\mathbf{u}_k$（给定 $\mathbf{x}_0$），阶段代价 $\ell(\mathbf{x},\mathbf{u})=\frac{1}{2}\mathbf{x}^\top\mathbf{Q}\mathbf{x}+\frac{1}{2}\mathbf{u}^\top\mathbf{R}\mathbf{u}$（$\mathbf{Q}\succeq\mathbf{0},\mathbf{R}\succ\mathbf{0}$），终端代价 $\ell_f(\mathbf{x})=\frac{1}{2}\mathbf{x}^\top\mathbf{Q}_f\mathbf{x}$（$\mathbf{Q}_f\succeq\mathbf{0}$）。任取一组非零标称控制序列 $\bar{\mathbf{u}}_{0:N-1}$ 及其单射击标称状态轨迹 $\bar{\mathbf{x}}_{0:N}$，设同问题标准离散 LQR 的黎卡提矩阵序列为 $\mathbf{P}_{0:N}$、最优负反馈增益为 $\mathbf{K}_{\mathrm{LQR},k}$。用后向归纳法证明对每一拍都有 $\mathbf{V}_{xx,k}=\mathbf{P}_k$ 与 $\mathbf{V}_{x,k}=\mathbf{P}_k\bar{\mathbf{x}}_k$，并由此证明取全步长 $\alpha=1$ 做一次前向滚动后，所得 $\hat{\mathbf{u}}_k=\bar{\mathbf{u}}_k+\mathbf{k}_k+\mathbf{K}_k(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_k)$ 精确等于 $-\mathbf{K}_{\mathrm{LQR},k}\hat{\mathbf{x}}_k$（一步消去任意初始控制猜测 $\bar{\mathbf{u}}_{0:N-1}$ 的影响）。
>
>     *核对要点*：归纳验证 $\mathbf{V}_{xx,k}=\mathbf{P}_k$（标准 LQR 黎卡提矩阵）且 $\mathbf{V}_{x,k}=\mathbf{P}_k\bar{\mathbf{x}}_k$！原因在于虽然 $\bar{\mathbf{u}}_k$ 任意，但单射击标称轨迹满足 $\bar{\mathbf{x}}_{k+1}=\mathbf{A}\bar{\mathbf{x}}_k+\mathbf{B}\bar{\mathbf{u}}_k$，代入 $\mathbf{Q}_{u,k}=\mathbf{R}\bar{\mathbf{u}}_k+\mathbf{B}^\top\mathbf{P}_{k+1}(\mathbf{A}\bar{\mathbf{x}}_k+\mathbf{B}\bar{\mathbf{u}}_k)=(\mathbf{R}+\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{B})\bar{\mathbf{u}}_k+\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{A}\bar{\mathbf{x}}_k$，立刻解出 $\mathbf{k}_k=-\bar{\mathbf{u}}_k-\mathbf{K}_{\mathrm{LQR},k}\bar{\mathbf{x}}_k$、$\mathbf{K}_k=-\mathbf{K}_{\mathrm{LQR},k}$，代回 $\mathbf{V}_{x,k}=\mathbf{Q}_{x,k}+\mathbf{K}_k^\top\mathbf{Q}_{u,k}$ 恰好消掉所有 $\bar{\mathbf{u}}_k$ 得 $\mathbf{V}_{x,k}=\mathbf{P}_k\bar{\mathbf{x}}_k$，且 $\alpha=1$ 时 $\hat{\mathbf{u}}_k=\bar{\mathbf{u}}_k+(-\bar{\mathbf{u}}_k-\mathbf{K}_{\mathrm{LQR},k}\bar{\mathbf{x}}_k)-\mathbf{K}_{\mathrm{LQR},k}(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_k)=-\mathbf{K}_{\mathrm{LQR},k}\hat{\mathbf{x}}_k$。
>
> 2.  **状态正则化与控制正则化的闭环增益极限。**对标量不稳定系统 $x_{k+1}=2x_k+u_k$，设下一拍 $V_{xx}'=1$、本拍 $\ell_{uu}=1,\ell_{ux}=0$。分别写出控制空间正则化（$\tilde{Q}_{uu}=Q_{uu}+\mu,\ \tilde{Q}_{ux}=Q_{ux}$）与状态空间正则化（[式 (31.10)](#eq-ddp-reg-state)）下的反馈增益 $\tilde{K}(\mu)$ 及线性化闭环极点 $a_{\mathrm{cl}}(\mu)=2+\tilde{K}(\mu)$，求 $\mu\to+\infty$ 时两者的闭环极点极限并解释物理差异。
>
>     *核对要点*：$Q_{uu}=2,\ Q_{ux}=2$。控制正则下 $\tilde{K}(\mu)=-\frac{2}{2+\mu}\to 0$，$a_{\mathrm{cl}}(\mu)\to 2>1$（闭环退回开环发散）；状态正则下 $\tilde{K}(\mu)=-\frac{2+2\mu}{2+\mu}\to -2$，$a_{\mathrm{cl}}(\mu)=\frac{2}{2+\mu}\to 0$（闭环将状态偏差一步无差拍拉回标称轨迹）。
>
> 3.  **手算二维 Box-DDP 投影牛顿步。**在 [图 31.2](#fig-ddp-box-clamping) 的模型 $\mathbf{Q}_{uu}=\begin{psmallmatrix}2.0&1.2\\1.2&1.0\end{psmallmatrix}$、$\mathbf{Q}_u=[-2.72,-1.52]^\top$、$\delta\mathbf{u}\in[-1,1]^2$ 中，若状态偏差交叉矩阵为 $\mathbf{Q}_{ux}=\begin{psmallmatrix}0.8&-0.4\\0.5&0.6\end{psmallmatrix}$，从 $\delta\mathbf{u}^{(0)}=\mathbf{0}$ 出发执行一步无约束牛顿加箱截断得到 $\delta\mathbf{u}^{(1)}=(1.0,-0.4)^\top$ 后，计算该点处的梯度 $\mathbf{g}^{(1)}$，写出夹紧集 $\mathcal{C}$ 与自由集 $\mathcal{F}$，求出投影牛顿最优解 $\delta\mathbf{u}^\star$、反馈矩阵 $\mathbf{K}$ 以及代回对称通式 [式 (31.5)](#eq-ddp-Vrec) 所得的 $\Delta V$。
>
>     *核对要点*：$\mathbf{g}^{(1)}=[-1.20,-0.72]^\top$；因 $\delta u_1^{(1)}=1$ 且 $g_1^{(1)}<0$，故 $\mathcal{C}=\{1\},\mathcal{F}=\{2\}$；自由维解 $1.0\,\delta u_2^\star=-(-1.52+1.2\times 1)=0.32$，得 $\delta\mathbf{u}^\star=(1.0,0.32)^\top$（此时 $\mathbf{g}^\star=[-0.336,0]^\top$，收敛）；$\mathbf{K}=\begin{psmallmatrix}0&0\\-0.5&-0.6\end{psmallmatrix}$；$\Delta V=-1.7712$（注意不等于 $-\frac{1}{2}(\delta\mathbf{u}^\star)^\top\mathbf{Q}_{uu}\delta\mathbf{u}^\star=-1.4352$）。
>
> 4.  **$\mathrm{SO}(3)$ 上多段射击缺陷闭合验证。**设某拍动力学预测姿态为 $\mathbf{R}_{\mathrm{pred}}=\mathbf{R}_z(\pi/2)$，多段射击下一节点标称姿态为 $\bar{\mathbf{R}}_{k+1}=\mathbf{I}_3$。按 [式 (31.17)](#eq-ddp-defect) 计算缺陷向量 $\bar{\mathbf{f}}_{k+1}=\mathbf{R}_{\mathrm{pred}}\ominus\bar{\mathbf{R}}_{k+1}$，并验证在固定控制下前向更新式 [式 (31.20)](#eq-ddp-fddp-forward) 在 $\alpha=0, \frac{1}{3}, 1$ 三处给出的新姿态 $\hat{\mathbf{R}}_{k+1}(\alpha)$ 及其残余缺陷 $\mathbf{R}_{\mathrm{pred}}\ominus\hat{\mathbf{R}}_{k+1}(\alpha)$。若把 $\ominus$ 左右次序误写反，在 $\alpha=0$ 处会发生什么？
>
>     *核对要点*：$\bar{\mathbf{f}}_{k+1}=[0,0,\pi/2]^\top$；$\hat{\mathbf{R}}_{k+1}(\alpha)=\mathbf{R}_z(\pi/2)\mathbf{R}_z((\alpha-1)\pi/2)=\mathbf{R}_z(\alpha\pi/2)$，在 $\alpha=0,\frac{1}{3},1$ 处分别为 $\mathbf{I}_3,\mathbf{R}_z(\pi/6),\mathbf{R}_z(\pi/2)$，残余缺陷精确为 $(1-\alpha)\bar{\mathbf{f}}_{k+1}$。若次序写反使 $\bar{\mathbf{f}}$ 变号，$\alpha=0$ 时得到 $\mathbf{R}_z(\pi)\neq\mathbf{I}_3$，零步长即发生跳变错误。
>
> 5.  **非线性终端配料的裕量椭球半径计算。**对标量非线性系统 $x_{k+1}=x_k+u_k+0.2x_k^2$，输入约束 $|u|\le 1$，阶段代价 $\ell(x,u)=\frac{1}{2}(x^2+u^2)$。已知原点线性化 LQR 负反馈增益为 $K_{\mathrm{LQR}}=\frac{\sqrt{5}-1}{2}\approx 0.6180$（$A_{\mathrm{cl}}=1-K_{\mathrm{LQR}}\approx 0.3820$）。取裕量因子 $\kappa=1.2$ 求出满足 $A_{\mathrm{cl}}^2 P-P=-\kappa(1+K_{\mathrm{LQR}}^2)$ 的正数 $P$，并定出使区间 $[-r,r]$ 上同时满足输入约束 $|K_{\mathrm{LQR}}x|\le 1$ 与局部下降条件 $\frac{1}{2}P(f(x,-K_{\mathrm{LQR}}x)^2-x^2)+\frac{1}{2}(x^2+K_{\mathrm{LQR}}^2x^2)\le 0$ 的最大半径 $r>0$。
>
>     *核对要点*：由离散代数黎卡提恒等式知 $\frac{1+K_{\mathrm{LQR}}^2}{1-A_{\mathrm{cl}}^2}=P_{\mathrm{DARE}}=\frac{1+\sqrt{5}}{2}\approx 1.6180$，故 $P=\kappa P_{\mathrm{DARE}}\approx 1.9416$；展开局部下降不等式化为 $0.04P x^2 + 0.4 P A_{\mathrm{cl}} x - (\kappa-1)(1+K_{\mathrm{LQR}}^2)\le 0$，解正根得 $r_{\mathrm{nl}}\approx 0.722$（小于输入饱和界 $1/K_{\mathrm{LQR}}\approx 1.618$），故最大终端区间半径为 $r\approx 0.722$。
