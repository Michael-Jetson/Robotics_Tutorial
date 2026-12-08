<a id="ch-dp-hjb"></a>
# 第 15 章　动态规划、Bellman 方程、HJB 与黏性解

> 所属卷：[《控制理论》](README.md) · 最优控制

在 [第 13 章](13_最优控制导论：问题提法、变分法与正则方程.md)、[第 14 章](14_变分法深化与庞特里亚金极大值原理.md) 中，庞特里亚金原理沿着**单条**最优轨线建立了一阶必要条件。这条轨迹级路线在计算上十分轻巧（只需解 $2n$ 维常微分方程边值问题），却留下了两个结构性遗憾：第一，它只是局部必要条件，面对非凸性能指标或非线性动力学时无法排除鞍点与次优局部极值；第二，解出的控制函数只针对单个给定的初始状态 $\mathbf x_0$，一旦系统受扰偏离名义轨线或更换起点，两点边值问题就得推倒重算。

动态规划（Dynamic Programming, DP）走了另一条截然不同的场级路线：我们不再孤立地求解单条曲线，而是在**整个状态空间**上构造一个标量场——**最优值函数**（最小剩余代价，cost-to-go）$V(\mathbf x,t)$，直接标出从每一个可能状态出发到达终点的最小剩余开销。一旦握有这张全局“等高线地形图”，任意时刻、任意状态下的全局最优闭环控制便退化为一步即时查表求极小。沿着“把最优控制转化为值函数方程，再追问该方程何时有唯一解、怎样数值逼近”的主线，本章由两条相互映照的理论脊柱构成：前半章建立**离散时间动态规划的一般算子理论**（Bellman 最优性原理、$\gamma$-压缩不动点、值迭代与策略迭代收敛率、马尔可夫决策过程及维数灾难）；后半章经连续时间极限导出 **Hamilton–Jacobi–Bellman（HJB）偏微分方程**，并针对特征线相交导致值函数普遍不可微这一核心困难，完整建立 Crandall–Lions **黏性解**（viscosity solution）与单调数值格式收敛理论（全章脉络见下图）。

![示意图](assets/fig_dp_twin_spines.svg)

在已由 [第 1 章](01_控制导论.md)（[第 1.4 节](01_控制导论.md#sec-ctrl-lqr)、[第 1.5 节](01_控制导论.md#sec-ctrl-mpc)）与 [第 13 章](13_最优控制导论：问题提法、变分法与正则方程.md)（[定理 13.7](13_最优控制导论：问题提法、变分法与正则方程.md#thm-oc-hjb)、[式 (13.36)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-rde)、[定理 13.5](13_最优控制导论：问题提法、变分法与正则方程.md#thm-oc-pmp)）覆盖的线性二次型（LQR）光滑样板之上，本章不再重复推导 Riccati 微分方程，仅将其作为光滑 HJB 理论的可手算基准（[第 15.10 节](#sec-dp-hjb-derive)），把全部重心放在一般非线性、无限时域与非光滑值函数的严格理论地基上。

> [!NOTE]
> **注：本章记号与极小化哈密顿量约定**
>
> 本章统一以 $V$ 表示最优值函数（离散记 $V_k(\mathbf x)$，连续记 $V(\mathbf x,t)$），将 $J_\pi$ 保留给沿特定策略 $\pi$ 产生的代价泛函；在线性二次型特例中取带 $\tfrac12$ 系数的约定 $V(\mathbf x,t)=\tfrac12\mathbf x^\top\mathbf P(t)\mathbf x$（与 Bertsekas [Bertsekas, 2017] 及 [第 13 章](13_最优控制导论：问题提法、变分法与正则方程.md)、[第 16 章](16_LQR、LQG与Riccati方程深度解析.md) 一致，与导论 [第 1 章](01_控制导论.md) 省去 $\tfrac12$ 的记法仅差常数因子 $\tfrac12$）。
>
> 本章全程采用与动态规划自然匹配的**极小化哈密顿量约定**：记空间梯度列向量 $\mathbf p=\nabla_{\mathbf x}V\in\mathbb R^n$，定义极小化后的最优控制哈密顿函数为
>
>
> $$
> \mathcal H(\mathbf x,\mathbf p):=\min_{\mathbf u\in U}\Big\{L(\mathbf x,\mathbf u)+\mathbf p^\top\mathbf f(\mathbf x,\mathbf u)\Big\}.
> $$
>
>
> 它就是 [第 14 章](14_变分法深化与庞特里亚金极大值原理.md) 的极小化哈密顿量在 $\boldsymbol\lambda=\mathbf p$ 处对 $\mathbf u$ 取极小后的值（正规情形 $\lambda_0=1$），**协态等于值函数梯度 $\boldsymbol\lambda=\mathbf p=\nabla_{\mathbf x}V$**（[第 15.12 节](#sec-dp-hjb-pmp) 给出严格对偶证明）；若按 Pontryagin 原典的极大化写法 $H_{\mathrm P}=\boldsymbol\lambda_{\mathrm P}^\top\mathbf f-L$，则 $\mathcal H=-H_{\mathrm P}^\ast$、$\boldsymbol\lambda_{\mathrm P}=-\nabla_{\mathbf x}V$。离散折扣因子记为 $\gamma\in[0,1)$，连续折扣率记为 $\beta>0$，二者通过步长 $\Delta t$ 满足 $\gamma=\mathrm e^{-\beta\Delta t}\approx 1-\beta\Delta t$。本章在欧氏状态空间 $\mathbb R^n$ 上展开；李群流形上的局部切空间处理参见 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md)。

<a id="sec-dp-intro"></a>
## 轨迹级与场级：两种最优性视角的对偶全景
为什么同一道最优控制问题会生长出庞特里亚金原理（PMP）与动态规划（DP）两套形态迥异的理论？打一个直观的比方：PMP 好比“顺着山谷放下一颗探路石，利用沿途受力平衡微调出一条下山最快的单线路径”，协态 $\boldsymbol\lambda(t)$ 只需定义在这条一维曲线上；而动态规划好比“以山脚终点为基准，由近及远测绘出整座大山的剩余距离等高线场 $V(\mathbf x)$”，站在山坡任何位置只需顺着最陡下降方向迈步，就能自动走出全局最优轨迹 [Bertsekas, 2017]。两者的核心特征与工程取舍对照见 [表 15.1](#tab-dp-pmp-vs-dp)。

<a id="tab-dp-pmp-vs-dp"></a>

*表 15.1：轨迹级 PMP 与场级动态规划（DP / HJB）的对偶对照*

<table>
<thead>
<tr>
<th style="text-align: left;">比较维度</th>
<th style="text-align: left;">PMP（轨迹级视角）</th>
<th style="text-align: left;">动态规划 / HJB（场级视角）</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;">求解对象与定义域</td>
<td style="text-align: left;">单条轨迹 $(\mathbf x^\ast(t),\boldsymbol\lambda^\ast(t))$，一维时间区间</td>
<td style="text-align: left;">值函数场 $V(\mathbf x,t)$，整个状态空间 $\mathbb R^n$</td>
</tr>
<tr>
<td style="text-align: left;">最优性逻辑强度</td>
<td style="text-align: left;">一阶<strong>必要</strong>条件（极值轨线未必全局最优）</td>
<td style="text-align: left;">全局<strong>充要</strong>条件（验证定理与唯一黏性解）</td>
</tr>
<tr>
<td style="text-align: left;">两者几何桥梁</td>
<td colspan="2" style="text-align: left;">光滑处协态等于值函数梯度：$\boldsymbol\lambda_k^\ast=\nabla_{\mathbf x}V_k(\mathbf x_k^\ast)$（极小化约定，见 [第 15.4 节](#sec-dp-costate)、[第 15.12 节](#sec-dp-hjb-pmp)）</td>
</tr>
<tr>
<td style="text-align: left;">计算与存储复杂度</td>
<td style="text-align: left;">解 $2n$ 维边值 ODE，复杂度随维数多项式增长</td>
<td style="text-align: left;">网格存储与扫描 $\mathcal O(N^n)$，受制于<strong>维数灾难</strong></td>
</tr>
<tr>
<td style="text-align: left;">代表性算法家族</td>
<td style="text-align: left;">打靶法、直接配点法</td>
<td style="text-align: left;">值迭代、策略迭代、MPC、强化学习</td>
</tr>
<tr>
<td style="text-align: left;">典型适用场景</td>
<td style="text-align: left;">高维系统已知初态的离线/在线轨迹生成</td>
<td style="text-align: left;">低维精确全局综合、滚动反馈控制与策略学习</td>
</tr>
</tbody>
</table>

这套“轨迹—场”对偶贯穿了现代机器人决策、控制与学习的全部主流范式：模型预测控制（MPC，见 [第 1.5 节](01_控制导论.md#sec-ctrl-mpc) 及本卷第五部）是在当前状态处不断重解有限步开环问题以逼近闭环反馈；微分动态规划与 iLQR（[第 31 章](31_微分动态规划与iLQR轨迹优化.md)）是在单条名义轨迹邻域内做局部二阶泰勒展开的动态规划；《运动规划与决策》卷的图搜索算法（Dijkstra 与 A$^\ast$）正是有限图上确定性无折扣动态规划的正向有序求解器；而《强化学习》卷的全部价值函数类算法，则是在模型未知时用采样轨迹近似求解 Bellman 方程（[第 15.16 节](#sec-dp-rl-bridge)）。

从思想史来看，HJB 方程历经四代数学家跨越百余年的接力才得以完备：**Hamilton（1834）**与 **Jacobi（1837）**在几何光学波前与经典力学作用量研究中率先发现，粒子族的常微分方程运动轨迹可由作用量标量场 $S(\mathbf q,t)$ 的一阶偏微分方程等价刻画；**Bellman（1957）**在多阶段序贯决策中提出动态规划原理 [Bellman, 1957]，将控制变量 $\min_{\mathbf u}$ 引入偏微分方程导出 HJB 方程，但长期受困于经典可微解往往不存在的难题；直到 1980 年代初，在 Evans（1980）先驱思想的基础上，**Crandall 与 Lions（1983）** [Crandall et al., 1983]（及 Crandall–Evans–Lions 1984 [Evans et al., 1984]）创立了用光滑测试函数上下触碰替代逐点求导的**黏性解理论**，一举攻克了一阶完全非线性偏微分方程解的存在性、唯一性与数值收敛性（黏性解与 Boltzmann 方程等贡献也使 P.-L. Lions 荣获 1994 年菲尔兹奖）。

<a id="sec-dp-docp"></a>
## 离散时间最优控制的四类标准问题
动笔推导 Bellman 方程之前，必须先看清问题的时域跨度与随机性结构——不同的问题分类直接决定了值函数是否依赖时间下标 $k$，以及算子是否天然具备压缩性。

<a id="def-dp-docp"></a>

> [!TIP]
> **定义 15.1：离散时间最优控制的四类标准提法**
>
> 给定离散时间步 $k=0,1,\dots$，状态 $\mathbf x_k\in\mathcal X_k\subseteq\mathbb R^n$，控制动作 $\mathbf u_k\in\mathcal U_k(\mathbf x_k)\subseteq\mathbb R^m$，按时域有限性与噪声存在性分为四类：
>
> - **有限时域确定性问题（DOCP）**：状态转移为 $\mathbf x_{k+1}=\mathbf f_k(\mathbf x_k,\mathbf u_k)$（$k=0,\dots,N-1$），寻求闭环状态反馈策略序列 $\pi=\{\boldsymbol\mu_0,\dots,\boldsymbol\mu_{N-1}\}$（其中 $\mathbf u_k=\boldsymbol\mu_k(\mathbf x_k)\in\mathcal U_k(\mathbf x_k)$），最小化累积代价
>
>
> <a id="eq-dp-docp-cost"></a>
>
> $$
> J_\pi(\mathbf x_0)=\Phi(\mathbf x_N)+\sum_{k=0}^{N-1}L_k\big(\mathbf x_k,\boldsymbol\mu_k(\mathbf x_k)\big), \tag{15.1}
> $$
>
>
>   其中 $\Phi$ 为终端代价，$L_k$ 为第 $k$ 步阶段代价。
>
> - **有限时域随机问题（SOCP）**：转移受各拍相互独立的随机过程扰动 $\mathbf w_k$ 驱动，即 $\mathbf x_{k+1}=\mathbf f_k(\mathbf x_k,\mathbf u_k,\mathbf w_k)$，性能指标对随机扰动序列取数学期望：$J_\pi(\mathbf x_0)=\mathbb E_{\{\mathbf w_k\}}\!\big[\Phi(\mathbf x_N)+\sum_{k=0}^{N-1}L_k(\mathbf x_k,\boldsymbol\mu_k(\mathbf x_k),\mathbf w_k)\big]$。
>
> - **无限时域 $\gamma$-折扣问题**：系统定常且 $N\to\infty$，阶段代价有界，引入折扣因子 $\gamma\in[0,1)$ 最小化无穷级数期望 $\mathbb E\!\big[\sum_{k=0}^\infty\gamma^k L(\mathbf x_k,\boldsymbol\mu(\mathbf x_k),\mathbf w_k)\big]$。
>
> - **无限时域平均代价问题**：不作指数贴现，直接最小化长期渐近每拍平均损耗 $\limsup_{N\to\infty}\frac1N\mathbb E\!\big[\sum_{k=0}^{N-1}L(\mathbf x_k,\boldsymbol\mu(\mathbf x_k),\mathbf w_k)\big]$。

在机器人应用中，有限时间点到点抓取轨迹对应有限时域确定性问题；阵风干扰下的无人机航迹跟踪对应有限时域随机问题；双足或倒立摆持续平衡控制常建模为无限时域 $\gamma$-折扣问题（例如控制频率 $100\,\mathrm{Hz}$ 下取 $\gamma=0.99$，有效前瞻步数约为 $1/(1-\gamma)=100$ 步即 $1\,\mathrm s$）；而全天候连续运行的仓储物流调度则适合长期平均代价框架。

> [!CAUTION]
> **陷阱：形式化建模的三个常见误区**
>
> 1.  **混淆开环控制序列与闭环策略**：开环序列 $\{\mathbf u_0,\dots,\mathbf u_{N-1}\}$ 在初态给定后便固定死了数值；闭环策略 $\boldsymbol\mu_k:\mathcal X_k\to\mathcal U_k$ 则是从实时状态到动作的映射函数。在确定性问题中二者的最优代价值相等，但在随机扰动（SOCP）下，利用实时状态反馈的闭环策略严格优于任何开环序列！
>
> 2.  **无折扣（$\gamma=1$）无限时域盲目求和**：当 $\gamma=1$ 时无穷级数未必收敛，必须额外引入零代价吸收目标态（随机最短路径问题中的正当策略 proper policy 假设）或改用长期平均代价准则（见 [第 15.5 节](#sec-dp-contraction) 末）。
>
> 3.  **忽视状态相关的控制约束 $\mathbf u_k\in\mathcal U_k(\mathbf x_k)$**：一旦存在力矩饱和或避障耦合约束，单步极小化就从无约束求导变为受约束规划，无约束 LQR 闭式增益不再全局适用。

<a id="sec-dp-optprinciple"></a>
## Bellman 最优性原理：子策略拼接证明与适用边界
面对 $N$ 步序贯决策问题，策略空间是由 $N$ 个映射函数组成的笛卡尔积，直接在整个序列空间上做联合搜索是不可承受的。Bellman 最优性原理之所以能把 $N$ 步联合优化拆解为 $N$ 次单步倒推，靠的是问题内部严密的因果可分结构。

<a id="thm-dp-optimality"></a>

> [!WARNING]
> **定理 15.1：Bellman 最优性原理**
>
> 设 $\pi^\ast=\{\boldsymbol\mu_0^\ast,\dots,\boldsymbol\mu_{N-1}^\ast\}$ 是有限时域随机最优控制问题（SOCP）的全局最优策略。任取中间阶段 $i\in\{1,\dots,N-1\}$，考虑从阶段 $i$ 起步、以状态 $\mathbf x_i$ 为初态的尾部子问题（最小化 $J^{\mathrm{sub}}(\mathbf x_i)=\mathbb E[\Phi(\mathbf x_N)+\sum_{k=i}^{N-1}L_k\mid\mathbf x_i]$）。则在 $\pi^\ast$ 下以正概率（或确定性可达）到达的状态 $\mathbf x_i$ 处，截断尾部策略 $\pi_i^\ast=\{\boldsymbol\mu_i^\ast,\dots,\boldsymbol\mu_{N-1}^\ast\}$ 必定也是该尾部子问题的最优策略 [Bellman, 1957; Bertsekas, 2017]。

> [!NOTE]
> **证明**
>
> 采用反证法与子策略拼接（为书写清晰先在确定性可达或有限状态正概率情形下叙述）。假若存在某个在 $\pi^\ast$ 下以正概率 $P^{\pi^\ast}(\mathbf x_i=\bar{\mathbf x})>0$ 到达的状态 $\bar{\mathbf x}$，使得截断策略 $\pi_i^\ast$ 对从 $\bar{\mathbf x}$ 出发的尾部子问题并非最优，即存在另一尾部策略 $\tilde\pi_i=\{\tilde{\boldsymbol\mu}_i,\dots,\tilde{\boldsymbol\mu}_{N-1}\}$ 满足严格不等式 $J^{\mathrm{sub}}_{\tilde\pi_i}(\bar{\mathbf x})<J^{\mathrm{sub}}_{\pi_i^\ast}(\bar{\mathbf x})$。
>
> 我们构造一个新的全时域拼接策略 $\hat\pi$：在前 $i$ 步（$k=0,\dots,i-1$）完全照搬 $\pi^\ast$；到达阶段 $i$ 时，若观测到 $\mathbf x_i=\bar{\mathbf x}$ 则在后续阶段改用 $\tilde\pi_i$，若 $\mathbf x_i\ne\bar{\mathbf x}$ 则继续沿用 $\pi_i^\ast$。现在利用两条关键结构计算总期望代价：第一，由**阶段代价可加性**，总代价精确拆分为前缀和与后缀和；第二，由状态转移与独立噪声的**马尔可夫性**（给定 $\mathbf x_i$ 后，未来状态分布只依赖当前状态 $\mathbf x_i$ 与后续策略，与前 $i$ 步历史无关；同时前 $i$ 步代价与 $\mathbf x_i$ 的到达概率完全不受阶段 $i$ 之后的策略改动影响）。对阶段 $i$ 状态取全期望展开，立得
>
>
> $$
> J_{\hat\pi}(\mathbf x_0)-J_{\pi^\ast}(\mathbf x_0)=P^{\pi^\ast}(\mathbf x_i=\bar{\mathbf x})\Big[J^{\mathrm{sub}}_{\tilde\pi_i}(\bar{\mathbf x})-J^{\mathrm{sub}}_{\pi_i^\ast}(\bar{\mathbf x})\Big]<0,
> $$
>
>
> 这与 $\pi^\ast$ 是全时域最优策略矛盾！（注：当同一问题存在多条并列最优策略时，最优性原理表明全局最优值函数必可由逐段最优子策略拼出；对于某给定 $\pi^\ast$ 从未访问过的零概率状态，其子策略取值不影响 $J_{\pi^\ast}(\mathbf x_0)$。）

对照上述证明过程，最容易看清最优性原理赖以成立的三条假设及其失效时的修复方案（汇总见 [表 15.2](#tab-dp-op-assumptions)）：

1.  **乘积型目标泛函** $J=\prod_{k=0}^{N-1}L_k$（$L_k>0$）：若前缀乘积因子随历史变化（在随机情形下与后缀耦合），加法拆分失效；确定性正值情形下可通过严格单调的对数变换 $\ln J=\sum_{k=0}^{N-1}\ln L_k$ 重新化归可加代价。

2.  **部分可观非马尔可夫过程**：若控制器无法直接观测真实状态 $\mathbf x_k$、只能看到含噪输出 $\mathbf y_k=\mathbf h(\mathbf x_k)+\mathbf v_k$，仅靠当拍输出 $\mathbf y_k$ 不具备马尔可夫性；此时必须把基于全部历史观测的后验概率分布（信念状态 $b_k(\mathbf x)=p(\mathbf x_k\mid\mathbf y_{0:k},\mathbf u_{0:k-1})$）定义为新的增广状态，在无穷维信念空间上恢复马尔可夫性与动态规划（即部分可观马尔可夫决策过程 POMDP，在线性高斯特例下信念退化为均值与协方差，正是 [第 16 章](16_LQR、LQG与Riccati方程深度解析.md) 的 LQG！）。

3.  **指数效用风险敏感指标** $J=\frac1\theta\ln\mathbb E\big[\exp(\theta\sum_{k=0}^{N-1}L_k)\big]$（$\theta\ne 0$）：期望算子与指数函数的复合破坏了线性可加拆分，但是利用指数的乘法可分性 $\exp(\theta\sum_{k=0}^{N-1}L_k)=\prod_{k=0}^{N-1}\mathrm e^{\theta L_k}$，可以在乘法形式的值函数 $W_k(\mathbf x)=\min_{\mathbf u}\mathbb E[\mathrm e^{\theta L_k}W_{k+1}(\mathbf f_k)]$ 上重建对数—指数型 Bellman 递推！

<a id="tab-dp-op-assumptions"></a>

*表 15.2：Bellman 最优性原理的核心结构前提与违背时的转化途径*

| 结构前提 | 在拼接证明中的作用 | 前提违背时的后果与转化方法 |
|:---|:---|:---|
| 代价可加性（或单调半环结构） | 总代价拆分为前缀和 $+$ 后缀和 | 乘积或瓶颈指标 $\max_k L_k$ 须改在对数域或热带半环上递推 |
| 状态马尔可夫性（噪声逐拍独立） | 后缀条件期望只依赖当前状态 $\mathbf x_i$ | 有色噪声或部分可观须状态扩维或升维至信念空间（POMDP） |
| 中间状态可达性 | 保证严格改进能传导回初态总代价 | 零概率不可达子集通过要求全状态空间一致最优（子博弈完美）补齐 |

依据 [定理 15.1](#thm-dp-optimality)，定义第 $k$ 阶段全状态空间上的最优值函数 $V_k(\mathbf x):=\inf_{\{\boldsymbol\mu_k,\dots,\boldsymbol\mu_{N-1}\}}\mathbb E[\Phi(\mathbf x_N)+\sum_{j=k}^{N-1}L_j\mid\mathbf x_k=\mathbf x]$，立得从终端 $k=N$ 向起点 $k=0$ 逐拍逆推的 **Bellman 动态规划递推方程**：

<a id="eq-dp-backward"></a>

$$
V_N(\mathbf x)=\Phi(\mathbf x),\qquad
  V_k(\mathbf x)=\min_{\mathbf u\in\mathcal U_k(\mathbf x)}\mathbb E_{\mathbf w_k}\Big[L_k(\mathbf x,\mathbf u,\mathbf w_k)+V_{k+1}\big(\mathbf f_k(\mathbf x,\mathbf u,\mathbf w_k)\big)\Big], \tag{15.2}
$$

在每个状态 $\mathbf x$ 处使 [式 (15.2)](#eq-dp-backward) 右端取最小值的动作即构成全局最优闭环策略 $\boldsymbol\mu_k^\ast(\mathbf x)$。[式 (15.2)](#eq-dp-backward) 是本章后续一切离散算法与连续偏微分方程的共同母体。

<a id="sec-dp-costate"></a>
## 离散值函数梯度与伴随协态的对偶定理
在有限时域确定性问题（DOCP）中，[第 14 章](14_变分法深化与庞特里亚金极大值原理.md) 的离散 PMP（[式 (14.30)](14_变分法深化与庞特里亚金极大值原理.md#eq-pmp-discrete)）给出了一条逆向传播的协态序列，而上一节的 [式 (15.2)](#eq-dp-backward) 给出了一串逆向递推的值函数场 $V_k(\mathbf x)$。只要值函数在最优轨线处可微且最优控制位于约束集内部，这两件看似不同的对象通过微积分的包络定理直接画上等号。

<a id="thm-dp-costate"></a>

> [!WARNING]
> **定理 15.2：离散协态等于值函数梯度**
>
> 考虑确定性问题 $\mathbf x_{k+1}=\mathbf f_k(\mathbf x_k,\mathbf u_k)$，设 $(\mathbf x_0^\ast,\dots,\mathbf x_N^\ast)$ 与 $(\mathbf u_0^\ast,\dots,\mathbf u_{N-1}^\ast)$ 为最优状态—控制轨线。若在每一拍 $k$，$\mathbf f_k,L_k$ 连续可微、值函数 $V_k$ 与 $V_{k+1}$ 分别在 $\mathbf x_k^\ast$ 与 $\mathbf x_{k+1}^\ast$ 的邻域内连续可微，且 $\mathbf u_k^\ast\in\operatorname{int}\mathcal U_k$ 为内点，则定义极小化协态 $\boldsymbol\lambda_k^\ast:=\nabla_{\mathbf x}V_k(\mathbf x_k^\ast)$ 后，该序列精确满足离散伴随方程：
>
>
> <a id="eq-dp-adjoint"></a>
>
> $$
> \boldsymbol\lambda_k^\ast=\nabla_{\mathbf x}L_k(\mathbf x_k^\ast,\mathbf u_k^\ast)+\left(\frac{\partial\mathbf f_k}{\partial\mathbf x_k}(\mathbf x_k^\ast,\mathbf u_k^\ast)\right)^{\!\top}\boldsymbol\lambda_{k+1}^\ast,\qquad
>   \boldsymbol\lambda_N^\ast=\nabla\Phi(\mathbf x_N^\ast), \tag{15.3}
> $$
>
>
> 且无约束一阶平稳条件 $\nabla_{\mathbf u}H_k(\mathbf x_k^\ast,\mathbf u_k^\ast,\boldsymbol\lambda_{k+1}^\ast)=\mathbf 0$ 成立，其中极小化离散哈密顿函数为 $H_k(\mathbf x,\mathbf u,\boldsymbol\lambda):=L_k(\mathbf x,\mathbf u)+\boldsymbol\lambda^\top\mathbf f_k(\mathbf x,\mathbf u)$ [Bertsekas, 2017; Kirk, 2004]。

> [!NOTE]
> **证明**
>
> 终端时刻 $V_N(\mathbf x)=\Phi(\mathbf x)$ 求梯度即得 $\boldsymbol\lambda_N^\ast=\nabla\Phi(\mathbf x_N^\ast)$。在阶段 $k$，对于任意邻近状态 $\mathbf x$，根据 Bellman 方程 [式 (15.2)](#eq-dp-backward) 的极小性定义，用固定的控制值 $\mathbf u_k^\ast$ 代入右端必给出值函数的上界：
>
>
> $$
> g(\mathbf x):=L_k(\mathbf x,\mathbf u_k^\ast)+V_{k+1}\big(\mathbf f_k(\mathbf x,\mathbf u_k^\ast)\big)-V_k(\mathbf x)\ge 0,
> $$
>
>
> 而在 $\mathbf x=\mathbf x_k^\ast$ 处恰好取等号 $g(\mathbf x_k^\ast)=0$！因此可微函数 $g(\mathbf x)$ 在内点 $\mathbf x_k^\ast$ 处达到局部最小值 $0$，其梯度必为零向量（注意这一包络定理证法甚至无需假设最优策略映射 $\boldsymbol\mu_k^\ast(\mathbf x)$ 本身可微！）：
>
>
> $$
> \nabla_{\mathbf x}g(\mathbf x_k^\ast)=\nabla_{\mathbf x}L_k(\mathbf x_k^\ast,\mathbf u_k^\ast)+\left(\frac{\partial\mathbf f_k}{\partial\mathbf x_k}(\mathbf x_k^\ast,\mathbf u_k^\ast)\right)^{\!\top}\nabla_{\mathbf x}V_{k+1}(\mathbf x_{k+1}^\ast)-\nabla_{\mathbf x}V_k(\mathbf x_k^\ast)=\mathbf 0,
> $$
>
>
> 移项并代入定义 $\boldsymbol\lambda_k^\ast=\nabla_{\mathbf x}V_k(\mathbf x_k^\ast)$、$\boldsymbol\lambda_{k+1}^\ast=\nabla_{\mathbf x}V_{k+1}(\mathbf x_{k+1}^\ast)$ 即证 [式 (15.3)](#eq-dp-adjoint)；再对内点极小值 $\mathbf u_k^\ast\in\arg\min_{\mathbf u\in\mathcal U_k}\{L_k(\mathbf x_k^\ast,\mathbf u)+V_{k+1}(\mathbf f_k(\mathbf x_k^\ast,\mathbf u))\}$ 关于 $\mathbf u$ 求梯度令为零，即得 $\nabla_{\mathbf u}L_k+(\partial\mathbf f_k/\partial\mathbf u_k)^\top\boldsymbol\lambda_{k+1}^\ast=\mathbf 0$。

[定理 15.2](#thm-dp-costate) 点透了现代数值轨迹优化与自动微分的共同内核：深度学习反向传播（Backpropagation）与神经常微分方程伴随法计算的是固定参数下的损失梯度，而微分动态规划与 iLQR（[第 31 章](31_微分动态规划与iLQR轨迹优化.md)）在反向通道中同时递推值函数的一阶梯度 $\nabla_{\mathbf x}V_k$（即协态 $\boldsymbol\lambda_k^\ast$）与二阶海森矩阵 $\nabla_{\mathbf x}^2 V_k$（在线性二次型问题中 $V_k(\mathbf x)=\tfrac12\mathbf x^\top\mathbf P_k\mathbf x$，于是 $\boldsymbol\lambda_k^\ast=\mathbf P_k\mathbf x_k^\ast$，恰好还原 [第 13 章](13_最优控制导论：问题提法、变分法与正则方程.md) 的 [第 13.5.4 节](13_最优控制导论：问题提法、变分法与正则方程.md#sec-oc-lqr) 与 [式 (13.36)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-rde) 中的线性协态关系）。

<a id="sec-dp-contraction"></a>
## Bellman 算子与 $\gamma$-压缩不动点理论
在有限时域问题中，终点值函数 $V_N=\Phi$ 是已知的锚点，只需向后有限次赋值即可算完。一旦进入**无限时域**（$N\to\infty$），时间轴上不再有终点可供起步，Bellman 递推变成了值函数自指的不动点方程 $V=\mathcal T V$。此时必须正面回答三个基本分析问题：不动点是否存在？是否唯一？从任意猜测初值 $V_0$ 反复迭代能否收敛到它？

<a id="def-dp-operator"></a>

> [!TIP]
> **定义 15.2：Bellman 最优算子与策略评估算子**
>
> 设状态空间 $\mathcal X$ 非空，动作集 $\mathcal U(\mathbf x)$ 非空紧致，阶段代价一致有界 $\|L\|_\infty\le L_{\max}<\infty$，折扣因子满足 $\gamma\in[0,1)$。记 $\mathcal X$ 上全体有界实值函数组成的赋范空间为 $B(\mathcal X)=\{V:\mathcal X\to\mathbb R\mid\|V\|_\infty:=\sup_{\mathbf x\in\mathcal X}|V(\mathbf x)|<\infty\}$，它在一致上确界范数 $\|\cdot\|_\infty$ 下构成完备的 **Banach 空间**。在 $B(\mathcal X)$ 上定义非线性的 **Bellman 最优算子** $\mathcal T$ 与给定平稳策略 $\boldsymbol\mu$ 的线性（仿射）**策略评估算子** $\mathcal T^{\boldsymbol\mu}$（设下确界均可取到）：
>
>
> <a id="eq-dp-bellman-op"></a>
>
> $$
> (\mathcal TV)(\mathbf x):=\min_{\mathbf u\in\mathcal U(\mathbf x)}\Big\{L(\mathbf x,\mathbf u)+\gamma\,\mathbb E_{\mathbf w}\big[V\big(\mathbf f(\mathbf x,\mathbf u,\mathbf w)\big)\big]\Big\},\qquad
>   (\mathcal T^{\boldsymbol\mu} V)(\mathbf x):=L\big(\mathbf x,\boldsymbol\mu(\mathbf x)\big)+\gamma\,\mathbb E_{\mathbf w}\big[V\big(\mathbf f(\mathbf x,\boldsymbol\mu(\mathbf x),\mathbf w)\big)\big]. \tag{15.4}
> $$
>

<a id="thm-dp-contraction"></a>

> [!WARNING]
> **定理 15.3：Bellman 算子的 $\gamma$-压缩性**
>
> 对任意两个有界函数 $V_1,V_2\in B(\mathcal X)$，算子 $\mathcal T$ 与 $\mathcal T^{\boldsymbol\mu}$ 在 $\|\cdot\|_\infty$ 范数下均为压缩系数等于 $\gamma\in[0,1)$ 的压缩映射 [Blackwell, 1965]：
>
>
> <a id="eq-dp-contraction"></a>
>
> $$
> \|\mathcal TV_1-\mathcal TV_2\|_\infty\le\gamma\,\|V_1-V_2\|_\infty,\qquad
>   \|\mathcal T^{\boldsymbol\mu}V_1-\mathcal T^{\boldsymbol\mu}V_2\|_\infty\le\gamma\,\|V_1-V_2\|_\infty. \tag{15.5}
> $$
>

> [!NOTE]
> **证明**
>
> 先证一条基础不等式：**取下确界算子是 $1$-Lipschitz 非扩张的**，即对任意有界函数 $g_1,g_2:A\to\mathbb R$，恒有 $|\inf_{a\in A}g_1(a)-\inf_{a\in A}g_2(a)|\le\sup_{a\in A}|g_1(a)-g_2(a)|$。事实上，对任意 $a\in A$ 有 $\inf_{a'}g_1(a')\le g_1(a)\le g_2(a)+\sup_{a'}|g_1(a')-g_2(a')|$；两侧对 $a\in A$ 取下确界得 $\inf g_1-\inf g_2\le\sup|g_1-g_2|$，对调 $g_1,g_2$ 角色即得绝对值不等式。
>
> 现在固定任意状态 $\mathbf x\in\mathcal X$，记 $F_i(\mathbf u):=L(\mathbf x,\mathbf u)+\gamma\,\mathbb E_{\mathbf w}[V_i(\mathbf f(\mathbf x,\mathbf u,\mathbf w))]$（$i=1,2$）。应用上述引理，阶段代价 $L(\mathbf x,\mathbf u)$ 在相减时精确抵消：
>
>
> $$
> \big|(\mathcal TV_1)(\mathbf x)-(\mathcal TV_2)(\mathbf x)\big|
>   \le\sup_{\mathbf u\in\mathcal U(\mathbf x)}\big|F_1(\mathbf u)-F_2(\mathbf u)\big|
>   =\gamma\sup_{\mathbf u\in\mathcal U(\mathbf x)}\Big|\mathbb E_{\mathbf w}\big[V_1(\mathbf f)-V_2(\mathbf f)\big]\Big|
>   \le\gamma\,\|V_1-V_2\|_\infty.
> $$
>
>
> 对左端关于 $\mathbf x\in\mathcal X$ 取上确界即证 [式 (15.5)](#eq-dp-contraction) 第一式；将 $\mathcal U(\mathbf x)$ 缩为单点 $\{\boldsymbol\mu(\mathbf x)\}$ 同证第二式。

<a id="cor-dp-banach"></a>

> [!NOTE]
> **推论 15.1：不动点存在唯一性与值迭代几何收敛率**
>
> 在 [定义 15.2](#def-dp-operator) 的假设下，由完备度量空间上的 Banach 压缩映射不动点定理（见 [《数学基础》第 3 章](../数学基础/03_常微分方程与动力系统.md)）：
>
> 1.  Bellman 最优方程 $V=\mathcal TV$ 在 $B(\mathcal X)$ 中存在**唯一**解 $V^\ast$，且它恰等于无限时域最优值函数 $\inf_\pi J_\pi$；
>
> 2.  对任意初始猜测 $V_0\in B(\mathcal X)$，**值迭代**（Value Iteration, VI）序列 $V_{k+1}=\mathcal TV_k$ 按几何速率全局一致收敛于 $V^\ast$：
>
>
> <a id="eq-dp-vi-rate"></a>
>
> $$
> \|V_k-V^\ast\|_\infty\le\gamma^k\|V_0-V^\ast\|_\infty\le\frac{\gamma^k}{1-\gamma}\|V_1-V_0\|_\infty, \tag{15.6}
> $$
>
>
>     达到给定误差容限 $\|V_k-V^\ast\|_\infty\le\epsilon$ 所需的迭代步数为 $k\ge\dfrac{\ln(\|V_0-V^\ast\|_\infty/\epsilon)}{\ln(1/\gamma)}=\mathcal O\!\left(\dfrac{1}{1-\gamma}\ln\dfrac{1}{\epsilon}\right)$。

以 $\gamma=0.99$、$\|V_0-V^\ast\|_\infty=100$、$\epsilon=0.01$ 为例，上式给出 $k\ge\ln(10^4)/(-\ln 0.99)\approx 917$ 步——当折扣因子 $\gamma$ 逼近 $1$（有效前瞻视界 $1/(1-\gamma)$ 拉长）时，单靠值迭代传播远期奖励将变得十分缓慢。在实际编程中，我们并不知道真值 $V^\ast$，可利用相邻两步残差的后验停止准则（Puterman [Puterman, 1994] Thm. 6.3.1）：一旦残差满足 $\|V_{k+1}-V_k\|_\infty<\frac{(1-\gamma)\epsilon}{2\gamma}$，基于 $V_k$ 提取的一步贪心策略 $\boldsymbol\mu_k$ 其真实运行代价便严格满足次优上界 $\|V^{\boldsymbol\mu_k}-V^\ast\|_\infty<\epsilon$。至于无折扣极限 $\gamma=1$，此时 [式 (15.5)](#eq-dp-contraction) 退化为非扩张映射 $\|\mathcal TV_1-\mathcal TV_2\|_\infty\le\|V_1-V_2\|_\infty$（例如加任意常数 $V^\ast+c$ 仍是无终端锚点时的平凡伪解），必须引入必然在有限期望步内到达零代价吸收态的“正当策略”（proper policy）条件并在带权范数下恢复多步压缩性 [Bertsekas, 2017]。

<a id="sec-dp-pi"></a>
## 策略迭代、修正策略迭代与算子单调结构
值迭代每步计算轻巧，却只能按线性速率 $\gamma$ 缓慢逼近。为突破 $\gamma\to 1$ 时的收敛瓶颈，Howard（1960）提出了在“精确评估当前策略”与“贪心改进策略”之间交替跳跃的**策略迭代**（Policy Iteration, PI） [Howard, 1960]。

<a id="def-dp-pi"></a>

> [!TIP]
> **定义 15.3：Howard 策略迭代算法**
>
> 在有限状态—动作空间（$|\mathcal S|=n,\ \sum_{s\in\mathcal S}|\mathcal A_s|=m$）与折扣因子 $\gamma\in[0,1)$ 下，任取初始平稳确定性策略 $\boldsymbol\mu_0$，对 $k=0,1,\dots$ 交替执行以下两步直至 $\boldsymbol\mu_{k+1}=\boldsymbol\mu_k$（并列最小按固定字典序破平局）：
>
> 1.  **策略评估（Policy Evaluation）**：精确求解线性不动点方程 $V^{\boldsymbol\mu_k}=\mathcal T^{\boldsymbol\mu_k}V^{\boldsymbol\mu_k}$。记策略 $\boldsymbol\mu_k$ 诱导的 $n\times n$ 马尔可夫转移概率矩阵为 $\mathbf P^{\boldsymbol\mu_k}$（行和为 $1$）、阶段代价列向量为 $\mathbf l^{\boldsymbol\mu_k}$，$(\mathbf I-\gamma\mathbf P^{\boldsymbol\mu_k})V^{\boldsymbol\mu_k}=\mathbf l^{\boldsymbol\mu_k}$ 的系数矩阵因 $\gamma<1$ 严格对角占优（谱半径 $\rho(\gamma\mathbf P^{\boldsymbol\mu_k})=\gamma<1$）而恒可逆，唯一解为 $V^{\boldsymbol\mu_k}=(\mathbf I-\gamma\mathbf P^{\boldsymbol\mu_k})^{-1}\mathbf l^{\boldsymbol\mu_k}$。
>
> 2.  **策略改进（Policy Improvement）**：对每个状态 $\mathbf x\in\mathcal S$ 求解单步贪心极小化（连续凸约束情形参见 [《数学基础》第 5 章](../数学基础/05_凸分析与凸优化基础.md)）：
>
>
> $$
> \boldsymbol\mu_{k+1}(\mathbf x)\in\arg\min_{\mathbf u\in\mathcal A_{\mathbf x}}\left\{L(\mathbf x,\mathbf u)+\gamma\sum_{\mathbf x'\in\mathcal S}P(\mathbf x'\mid\mathbf x,\mathbf u)V^{\boldsymbol\mu_k}(\mathbf x')\right\}.
> $$
>

策略迭代之所以远快于值迭代，根植于 Bellman 算子除压缩性之外的另外两条代数性质（Blackwell 充分条件 [Blackwell, 1965]指出，任何满足以下两条性质的算子必为 $\gamma$-压缩）：

- **保序单调性**：若逐点满足 $V_1\le V_2$，则 $\mathcal TV_1\le\mathcal TV_2$ 且 $\mathcal T^{\boldsymbol\mu}V_1\le\mathcal T^{\boldsymbol\mu}V_2$；

- **常值折扣平移性**：对任意常数 $c\in\mathbb R$ 与全 $1$ 函数 $\mathbf 1$，恒有 $\mathcal T(V+c\mathbf 1)=\mathcal TV+\gamma c\mathbf 1$。

<a id="thm-dp-pi-finite"></a>

> [!WARNING]
> **定理 15.4：策略迭代的单调严格下降与有限步终止**
>
> 在有限状态与有限动作集、$\gamma\in[0,1)$ 下，策略迭代生成的策略序列满足逐点单调下降 $V^{\boldsymbol\mu_{k+1}}\le V^{\boldsymbol\mu_k}$（只要 $\mathcal T V^{\boldsymbol\mu_k}\ne V^{\boldsymbol\mu_k}$，则至少在一个状态处严格小于），因此算法至多经过 $\prod_{s\in\mathcal S}|\mathcal A_s|\le|\mathcal A|^{|\mathcal S|}$ 步必然精确终止于全局最优策略 $\boldsymbol\mu^\ast$ [Puterman, 1994]。

> [!NOTE]
> **证明**
>
> 由策略改进步的极小化定义，逐点有 $\mathcal T^{\boldsymbol\mu_{k+1}}V^{\boldsymbol\mu_k}=\mathcal T V^{\boldsymbol\mu_k}\le\mathcal T^{\boldsymbol\mu_k}V^{\boldsymbol\mu_k}=V^{\boldsymbol\mu_k}$。在不等式 $\mathcal T^{\boldsymbol\mu_{k+1}}V^{\boldsymbol\mu_k}\le V^{\boldsymbol\mu_k}$ 两侧反复左乘保序单调算子 $\mathcal T^{\boldsymbol\mu_{k+1}}$，归纳得单调不增函数列 $(\mathcal T^{\boldsymbol\mu_{k+1}})^j V^{\boldsymbol\mu_k}\le\dots\le\mathcal T^{\boldsymbol\mu_{k+1}}V^{\boldsymbol\mu_k}\le V^{\boldsymbol\mu_k}$。令 $j\to\infty$，由 [定理 15.3](#thm-dp-contraction) 左端收敛于唯一不动点 $V^{\boldsymbol\mu_{k+1}}$，故 $V^{\boldsymbol\mu_{k+1}}\le\mathcal T V^{\boldsymbol\mu_k}\le V^{\boldsymbol\mu_k}$！若 $\mathcal T V^{\boldsymbol\mu_k}\ne V^{\boldsymbol\mu_k}$，则在某状态处第二个不等号严格成立，故 $V^{\boldsymbol\mu_{k+1}}\ne V^{\boldsymbol\mu_k}$，任何已淘汰的次优策略绝不会再次出现。由于有限空间上确定性平稳策略总数有限，迭代必在有限步停止于满足 $\mathcal T V^{\boldsymbol\mu_k}=V^{\boldsymbol\mu_k}$ 的唯一不动点 $V^\ast$。

指数上界 $|\mathcal A|^{|\mathcal S|}$ 远未反映策略迭代的实际速度——工程实践中 PI 通常只需 $5\sim 20$ 步即告收敛！其深层数学原因由两条定理共同揭晓：

<a id="thm-dp-ye-newton"></a>

> [!WARNING]
> **定理 15.5：策略迭代的 Newton–Kantorovich 等价性与强多项式复杂度界**
>
> 1.  **半光滑 Newton 法解释**（Puterman & Brumelle 1979 [Puterman et al., 1979]）：将 Bellman 方程改写为非线性求根问题 $F(V):=V-\mathcal TV=\mathbf 0$（凹/凸分段仿射映射）。在当前点 $V_k=V^{\boldsymbol\mu_k}$ 处取右端活动分支支撑超平面雅可比矩阵 $\mathbf I-\gamma\mathbf P^{\boldsymbol\mu_{k+1}}$，一步精确 Newton 更新 $V_{k+1}=V_k-(\mathbf I-\gamma\mathbf P^{\boldsymbol\mu_{k+1}})^{-1}(V_k-\mathcal TV_k)=(\mathbf I-\gamma\mathbf P^{\boldsymbol\mu_{k+1}})^{-1}\mathbf l^{\boldsymbol\mu_{k+1}}=V^{\boldsymbol\mu_{k+1}}$ **逐位等价于策略迭代**！因此连续状态空间（如 LQR 中的 Newton–Kleinman 迭代，见 [第 16 章](16_LQR、LQG与Riccati方程深度解析.md)）上的策略迭代天然具备**局部二次收敛率**。
>
> 2.  **强多项式步数上界**（Ye 2011 [Ye, 2011]）：对于任意固定折扣因子 $\gamma\in(0,1)$，Howard 策略迭代（等价于带最陡边规则的线性规划单纯形法）精确终止所需的总迭代步数至多为
>
>
> $$
> \mathcal O\!\left(\frac{mn}{1-\gamma}\log\frac{n}{1-\gamma}\right),
> $$
>
>
>     其中 $n=|\mathcal S|$ 为状态数、$m=\sum_{s\in\mathcal S}|\mathcal A_s|$ 为总状态—动作对数；该上界与阶段代价数值的位宽完全无关（强多项式界）。

当状态数 $n$ 很大时，精确求解 $n\times n$ 线性方程组的 $\mathcal O(n^3)$ 开销过高；**修正策略迭代**（Modified Policy Iteration, MPI，Puterman–Shin 1978）在每次策略改进后只用 $\mathcal T^{\boldsymbol\mu_{k+1}}$ 做有限 $m_{\mathrm{eval}}$ 步迭代近似评估而不直接求逆：取 $m_{\mathrm{eval}}=1$ 退回值迭代，取 $m_{\mathrm{eval}}\to\infty$ 还原策略迭代，中间取值兼得两者之长（三类算法对照见 [表 15.3](#tab-dp-vi-pi-mpi)），并且直接构成了强化学习中 Actor–Critic 架构（Critic 做有限步策略评估、Actor 做一步策略改进）的算法原型。此外，由单调性与平移性还可推出近似值函数贪心策略的次优性能界（Bertsekas [Bertsekas, 2017]）：若策略 $\boldsymbol\mu$ 对近似值函数 $\tilde V$ 取一步贪心，则 $\|V^{\boldsymbol\mu}-V^\ast\|_\infty\le\frac{2\gamma}{1-\gamma}\|\tilde V-V^\ast\|_\infty$——当 $\gamma=0.99$ 时值函数误差上界可能被放大近 $200$ 倍，这解释了长视界控制与离线强化学习为何对价值估计偏差如此敏感。

<a id="tab-dp-vi-pi-mpi"></a>

*表 15.3：值迭代（VI）、策略迭代（PI）与修正策略迭代（MPI）的计算复杂度与收敛阶对照*

| 算法名称 | 单轮评估开销 | 单轮改进开销 | 渐近收敛阶 | 有限 MDP 是否有限步精确终止 |
|:---|:--:|:--:|:--:|:--:|
| 值迭代（VI） | 无独立评估步 | $\mathcal O(mn)$ | 一阶线性（因子 $\gamma$） | 否（渐近逼近） |
| 策略迭代（PI） | $\mathcal O(n^3)$（直接消元） | $\mathcal O(mn)$ | 局部**二阶**（等价 Newton 法） | **是**（强多项式上界） |
| 修正策略迭代（MPI，$m_{\mathrm{eval}}$ 步） | $\mathcal O(m_{\mathrm{eval}}\,n^2)$ | $\mathcal O(mn)$ | 一阶线性（因子 $\gamma^{m_{\mathrm{eval}}}$） | 否 |

<a id="sec-dp-mdp"></a>
## 马尔可夫决策过程（MDP）与风险敏感扩展
在人工智能与强化学习文献中，离散随机动态规划习惯以最大化累积奖励的**马尔可夫决策过程**（Markov Decision Process, MDP）五元组语言书写。将它与控制理论的极小化代价语言并排对齐，两套文献即可无障碍互译。

<a id="def-dp-mdp"></a>

> [!TIP]
> **定义 15.4：马尔可夫决策过程与状态/动作值函数**
>
> 标准折扣 MDP 由五元组 $\mathcal M=(\mathcal S,\mathcal A,P,R,\gamma)$ 定义：状态空间 $\mathcal S$、动作空间 $\mathcal A$、马尔可夫状态转移核 $P(s'\mid s,a)$、有界即时奖励函数 $R:\mathcal S\times\mathcal A\to\mathbb R$ 以及折扣因子 $\gamma\in[0,1)$。给定随机平稳策略 $\pi(a\mid s)\in\Delta(\mathcal A)$，定义**状态值函数** $V^\pi(s):=\mathbb E_\pi\!\big[\sum_{t=0}^\infty\gamma^t R(s_t,a_t)\mid s_0=s\big]$ 与**动作值函数（$Q$-函数）** $Q^\pi(s,a):=R(s,a)+\gamma\sum_{s'}P(s'\mid s,a)V^\pi(s')$。

令即时奖励取阶段代价的相反数 $R(s,a)=-L(s,a)$（确定性动力学 $s'=f(s,a)$ 对应退化的 Dirac 转移核 $P(s'\mid s,a)=\mathbb I\{s'=f(s,a)\}$），前两节的全部定理原封不动地映射为 **Bellman 期望方程**与 **Bellman 最优方程**：

<a id="eq-dp-bellman-exp"></a>
<a id="eq-dp-bellman-opt"></a>

$$
\begin{align*}
V^\pi(s)&=\sum_{a\in\mathcal A}\pi(a\mid s)\left[R(s,a)+\gamma\sum_{s'\in\mathcal S}P(s'\mid s,a)V^\pi(s')\right], \tag{15.7} \\
V^\ast(s)&=\max_{a\in\mathcal A}\left\{R(s,a)+\gamma\sum_{s'\in\mathcal S}P(s'\mid s,a)V^\ast(s')\right\},\qquad
  Q^\ast(s,a)=R(s,a)+\gamma\sum_{s'\in\mathcal S}P(s'\mid s,a)\max_{a'\in\mathcal A}Q^\ast(s',a'). \tag{15.8}
\end{align*}
$$

引入 $Q^\ast(s,a)$ 的工程妙处在于把转移期望 $\sum_{s'}P(s'\mid s,a)$ 搬到了 $\max_{a'}$ 算子的外面：在未知环境模型 $P$ 时，可以直接对单条采样转移 $(s,a,r,s')$ 做随机逼近而无需事先估计转移矩阵——这正是无模型强化学习 $Q$-learning 的诞生起点（[第 15.16 节](#sec-dp-rl-bridge)）。

标准 MDP 与 SOCP 优化的都是**风险中性**的数学期望。对于碰撞代价高昂的安全关键机器人系统，往往需要惩罚高方差尾部小概率灾难，从而衍生出一组从风险中性连续过渡到最坏对抗的优化准则（以极小化累积折扣代价 $Z:=\sum_{t=0}^\infty\gamma^t L_t$ 统一列于 [表 15.4](#tab-dp-risk)）。在线性动力学、高斯加性白噪声与二次型代价（LQG）这一特殊交集上，风险中性期望准则满足著名的**确定性等价与分离性质**（由 Joseph 与 Tou 于 1961 年指出、Wonham 于 1968 年给出严格证明 [Wonham, 1968]，完整自包含推导见 [第 16 章](16_LQR、LQG与Riccati方程深度解析.md) 的 [第 16.6 节](16_LQR、LQG与Riccati方程深度解析.md#sec-lqr-separation)）：加性高斯噪声不改变最优反馈增益矩阵 $\mathbf K^\star$；但只要换用表中的熵风险敏感准则（$\theta>0$）或最坏情况零和博弈准则，过程噪声协方差就会直接进入控制器的博弈型 Riccati 方程（[第 16.7 节](16_LQR、LQG与Riccati方程深度解析.md#sec-lqr-hinf)、[第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf)），迫使反馈增益变得更加保守。此外，当不愿人为拍脑袋选定 $\gamma$ 时，Blackwell（1962） [Blackwell, 1962] 证明在有限 MDP 中必存在一个平稳策略 $\pi^\ast$，对充分接近 $1$ 的一切折扣因子 $\gamma\in[\gamma_0,1)$ **同时达到最优**（称为 Blackwell 最优策略）。

<a id="tab-dp-risk"></a>

*表 15.4：随机最优控制的四类典型目标准则（记累积折扣代价随机变量 $Z=\sum_{t=0}^\infty\gamma^t L(\mathbf x_t,\mathbf u_t,\mathbf w_t)$）*

| 风险偏好类型 | 优化问题数学形式 | 物理机制与后续对应章节 |
|:---|:---|:---|
| 风险中性（期望准则） | $\min_\pi\,\mathbb E_\pi[Z]$ | 标准 MDP、LQG（满足确定性等价，[第 16.6 节](16_LQR、LQG与Riccati方程深度解析.md#sec-lqr-separation)） |
| 条件风险价值（尾部保守） | $\min_\pi\,\mathrm{CVaR}_\alpha[Z]$ | 重点压低最坏 $\alpha$ 分位尾部代价，用于安全运动规划 |
| 熵/指数效用（风险敏感） | $\min_\pi\,\dfrac1\theta\ln\mathbb E_\pi\big[\mathrm e^{\theta Z}\big]\ (\theta>0)$ | 一阶展开约等于 $\mathbb E[Z]+\tfrac\theta2\operatorname{Var}(Z)$，连接 LEQG 与 $H_\infty$ |
| 最坏对抗准则（鲁棒极小极大） | $\min_\pi\max_{\{\mathbf w_t\}}\sum_{t=0}^\infty\gamma^t L(\mathbf x_t,\mathbf u_t,\mathbf w_t)$ | 零和微分博弈、$H_\infty$ 控制（[第 16.7 节](16_LQR、LQG与Riccati方程深度解析.md#sec-lqr-hinf)、[第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf)、[第 32 章](32_Hamilton-Jacobi可达性分析与安全集计算.md)） |

<a id="sec-dp-curse"></a>
## 维数灾难与近似动态规划误差界
既然压缩映射理论保证了 Bellman 方程解唯一且策略迭代十几步就能收敛，为什么我们不直接把六轴机械臂或人形机器人的状态空间离散成表格，一次性解出全局最优反馈律？拦在理论与高维工程之间的这堵铁壁，就是 Bellman 本人在 1957 年命名的**维数灾难**（curse of dimensionality） [Bellman, 1957]。

<a id="prop-dp-curse"></a>

> [!NOTE]
> **命题 15.1：均匀笛卡尔网格动态规划的指数复杂度爆炸**
>
> 将 $d$ 维连续状态超立方体 $[0,1]^d$ 在每个坐标轴上均匀离散为 $N$ 个网格节点，则总离散状态数为 $|\mathcal S|=N^d$，存储单张值函数表需 $\mathcal O(N^d)$ 内存；在有限动作集 $|\mathcal A|$ 上做一轮完整值迭代扫描，对于一般稠密随机转移核需 $\mathcal O(N^{2d}|\mathcal A|)$ 次浮点运算，即便对确定性动力学采用局部多线性插值（每点访问 $2^d$ 个相邻格点）也需 $\mathcal O(2^d N^d|\mathcal A|)$ 次运算。

代入具体数字便知其严酷程度：每维仅取中等分辨率 $N=100$ 格，二维双积分器（$d=2$）只有 $10^4$ 个格点（双精度内存仅 $80\,\mathrm{KB}$，毫秒级求解）；三维 Dubins 车（$d=3$）升至 $10^6$ 点（$8\,\mathrm{MB}$）；一台六自由度工业机械臂的关节位置—速度状态空间维数为 $d=12$，格点数瞬间飙升至 $100^{12}=10^{24}$，穷尽全球存储介质也无法装下一张表！Powell [Powell, 2011] 进一步指出，高维随机机器人控制实际上同时面临**状态维数灾**（$d_x$ 大）、**动作维数灾**（人形机器人全身关节力矩 $d_u\approx 30$，无法网格枚举求 $\min_{\mathbf u}$）与**随机扰动积分维数灾**三重指数瓶颈。

现代机器人控制与学习的几乎所有核心算法，本质上都是为了从不同侧面绕开维数灾难而设计的（五大主流突围路线对照见 [表 15.5](#tab-dp-mitigation)）。

<a id="tab-dp-mitigation"></a>

*表 15.5：绕开动态规划维数灾难的五条主流工程与算法路线*

| 突围路线 | 核心降维思想 | 代表方法 | 本书对应位置 |
|:---|:---|:---|:---|
| 局部二阶展开 | 放弃全空间建表，仅在单条名义轨迹邻域内递推二次型值函数 | DDP、iLQR | [第 31 章](31_微分动态规划与iLQR轨迹优化.md) |
| 在线滚动有限视界 | 不求离线全局表，只在当前实测状态处实时求解短视界开环优化 | 模型预测控制（MPC） | [第 1.5 节](01_控制导论.md#sec-ctrl-mpc) 及本卷第五部 |
| 参数化函数近似 | 用线性基函数或深度神经网络 $V_{\boldsymbol\theta}(\mathbf x)$ 压缩替代网格表 | 拟合值迭代、深度强化学习 | [第 15.16 节](#sec-dp-rl-bridge) 及《强化学习》卷 |
| 前向树稀疏采样 | 从当前状态出发按乐观上界蒙特卡洛选择性展开可达子树 | MCTS |  [Sutton et al., 2018] |
| 随机控制对数线性化 | 在噪声与控制同通道成比例假设下用路径积分替代网格求解 PDE | 路径积分控制（MPPI） | [第 15.16.2 节](#sec-dp-frontier) 及《运动规划与决策》卷 |

一旦引入函数近似 $V_{k+1}\approx\mathcal TV_k$，单步拟合残差在多步自举（bootstrapping）迭代中会被折扣视界逐级放大，甚至引发发散：

<a id="thm-dp-adp-error"></a>

> [!WARNING]
> **定理 15.6：近似动态规划与拟合值迭代的误差放大界**
>
> 设近似值迭代序列满足每步一致残差上界 $\|V_{k+1}-\mathcal TV_k\|_\infty\le\delta$，则由三角不等式与 $\gamma$-压缩性立得渐近误差上界 $\limsup_{k\to\infty}\|V_k-V^\ast\|_\infty\le\frac{\delta}{1-\gamma}$；若进一步考虑基于有限样本回归投影的拟合值迭代（Fitted Value Iteration，记第 $k$ 步 $L^p$ 回归近似误差为 $\epsilon_k$），Munos 与 Szepesvári（2008） [Munos, 2008] 证明输出贪心策略 $\pi_K$ 在测试分布 $\rho$ 下的性能损失满足
>
>
> <a id="eq-dp-fvi-bound"></a>
>
> $$
> \|V^\ast-V^{\pi_K}\|_{p,\rho}\le\frac{2\gamma}{(1-\gamma)^2}\,C(\rho,\mu)^{1/p}\max_{0\le k<K}\epsilon_k+\mathcal O(\gamma^K), \tag{15.9}
> $$
>
>
> 其中分母 $(1-\gamma)^2$ 体现了“值函数误差累积 $\frac{1}{1-\gamma}$”与“贪心策略提取再放大 $\frac{1}{1-\gamma}$”的双重二次放大效应，$C(\rho,\mu)$ 为衡量目标策略访问分布偏离训练数据分布 $\mu$ 程度的分布集中度（concentrability）系数。

> [!CAUTION]
> **陷阱：深度神经网络并不自动消除维数灾难或保证自举收敛**
>
> 用神经网络参数化 $V_{\boldsymbol\theta}$ 只解决了存储维度问题，并未自动消除探索高维状态空间的样本复杂度与压缩映射破坏风险：一旦把参数化投影算子 $\Pi$ 与 Bellman 算子复合为 $\Pi\mathcal T$，它在 $\|\cdot\|_\infty$ 范数下一般**不再是压缩映射**！在经典反例中，Baird（1995，星形 MDP，见 Sutton & Barto [Sutton et al., 2018] §11.2）严格展示了线性函数近似下的离策略（off-policy）$Q$-learning 与值迭代权值可以向无穷大指数发散；而 Tsitsiklis 与 Van Roy（1997） [Tsitsiklis et al., 1997] 则证明了线性近似下同策略（on-policy）TD($\lambda$) 在平稳分布加权 $L^2$ 范数下保证收敛，同时构造了离策略 TD(0) 发散的反例。区分这两类发散机制，是理解现代深度强化学习为何必须引入目标网络延迟更新与悲观保守正则的理论关键。

<a id="sec-dp-limit"></a>
## 从离散 Bellman 递推到连续 HJB 方程的极限过渡
现在我们将离散时间步长缩向零（$\Delta t\to 0$），打通前半章的离散算子脊柱与后半章的连续偏微分方程脊柱。考虑自治连续系统 $\dot{\mathbf x}=\mathbf f(\mathbf x,\mathbf u)$ 在带连续折扣率 $\beta\ge 0$ 下的小步长欧拉离散近似：$\mathbf x(t+\Delta t)=\mathbf x(t)+\mathbf f(\mathbf x,\mathbf u)\Delta t+o(\Delta t)$，单拍阶段代价为 $L(\mathbf x,\mathbf u)\Delta t$，单拍折扣因子为 $\gamma=\mathrm e^{-\beta\Delta t}=1-\beta\Delta t+o(\Delta t)$。写出光滑值函数 $V(\mathbf x,t)$ 的一步 Bellman 方程：

$$
V(\mathbf x,t)=\min_{\mathbf u\in U}\Big\{L(\mathbf x,\mathbf u)\Delta t+\mathrm e^{-\beta\Delta t}\,V\big(\mathbf x+\mathbf f(\mathbf x,\mathbf u)\Delta t,\,t+\Delta t\big)\Big\}+o(\Delta t).
$$

假定 $V\in C^1$，对右端作一阶泰勒展开 $V(\mathbf x+\mathbf f\Delta t,t+\Delta t)=V(\mathbf x,t)+V_t(\mathbf x,t)\Delta t+\nabla_{\mathbf x}V(\mathbf x,t)^\top\mathbf f(\mathbf x,\mathbf u)\Delta t+o(\Delta t)$，代入上式后仅保留到 $\Delta t$ 的一阶项，消去两侧共同的 $V(\mathbf x,t)$、同除以 $\Delta t>0$ 并令 $\Delta t\downarrow 0$，即得带折扣的连续时间 HJB 方程：

<a id="eq-dp-discount-hjb"></a>

$$
\boxed{\;\beta V(\mathbf x,t)=V_t(\mathbf x,t)+\min_{\mathbf u\in U}\Big\{L(\mathbf x,\mathbf u)+\nabla_{\mathbf x}V(\mathbf x,t)^\top\mathbf f(\mathbf x,\mathbf u)\Big\}.\;} \tag{15.10}
$$

当取无折扣有限时域（$\beta=0$）时化为标准终值 HJB 方程 $V_t+\mathcal H(\mathbf x,\nabla_{\mathbf x}V)=0$；当取无限时域定常稳态（$V_t\equiv 0,\ \beta>0$）时化为平稳折扣 HJB 方程 $\beta V(\mathbf x)-\mathcal H(\mathbf x,\nabla V(\mathbf x))=0$。离散与连续两套对象及两类数值离散顺序的对应关系见 [表 15.6](#tab-dp-DtO-OtD)、[表 15.7](#tab-dp-bellman-hjb)。

<a id="tab-dp-DtO-OtD"></a>

*表 15.6：连续最优控制的两种数值离散范式对照*

| 离散化顺序 | 核心做法 | 典型代表 | 收敛理论依据 |
|:---|:---|:---|:---|
| 先离散后优化（Discretize-then-Optimize） | 先用 RK4/零阶保持离散动力学，再做离散 DP 或 NLP | 数字 MPC、iLQR/DDP | 一致离散化变分收敛理论 |
| 先优化后离散（Optimize-then-Discretize） | 先写出连续 HJB 偏微分方程，再用迎风/单调差分格式求解 | HJ 可达集计算 | Barles–Souganidis 定理（[定理 15.12](#thm-dp-barles)） |

<a id="tab-dp-bellman-hjb"></a>

*表 15.7：离散时间 Bellman 框架与连续时间 HJB 框架的逐项字典*

| 离散时间动态规划 | 连续时间 HJB 理论 | 物理与数学角色 |
|:---|:---|:---|
| 阶段值函数 $V_k(\mathbf x)$ | 时空值函数 $V(\mathbf x,t)$ | 最小剩余代价场（cost-to-go） |
| $L(\mathbf x,\mathbf u)+V_{k+1}(\mathbf f(\mathbf x,\mathbf u))$ | $L(\mathbf x,\mathbf u)+\nabla_{\mathbf x}V^\top\mathbf f(\mathbf x,\mathbf u)$ | 瞬时代价加未来值函数（变化率） |
| 一步折扣因子 $\gamma\in[0,1)$ | 指数贴现 $\mathrm e^{-\beta\Delta t}\approx 1-\beta\Delta t$ | 远期代价衰减权重 |
| 离散 Riccati 差分递推 | 连续 Riccati 微分方程 $-\dot{\mathbf P}=\mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q$ | LQR 二次型核矩阵演化 |
| $\boldsymbol\lambda_k^\ast=\nabla_{\mathbf x}V_k(\mathbf x_k^\ast)$ | $\boldsymbol\lambda_{\min}(t)=\nabla_{\mathbf x}V(\mathbf x^\ast(t),t)$ | 协态—值函数梯度对偶（[第 15.12 节](#sec-dp-hjb-pmp)） |

<a id="sec-dp-hjb-derive"></a>
## 连续时间动态规划原理（DPP）与 HJB 方程的严格推导
上一节用小步长欧拉离散给出了直觉过渡；要为后文的黏性解奠定严密地基，我们需要直接在连续时间轨线空间上陈述并证明**动态规划原理**（Dynamic Programming Principle, DPP）。

<a id="def-dp-bolza"></a>

> [!TIP]
> **定义 15.5：连续时间 Bolza 最优值函数**
>
> 设控制集 $U\subset\mathbb R^m$ 非空紧致，在区间 $[t,T]$ 上全体 Lebesgue 可测且取值于 $U$ 的容许控制函数记为 $\mathcal U_{t,T}=\{\mathbf u:[t,T]\to U\text{ 可测}\}$。设 $\mathbf f:\mathbb R^n\times U\to\mathbb R^n$ 连续且关于 $\mathbf x$ 一致 Lipschitz 连续（$\|\mathbf f(\mathbf x_1,\mathbf u)-\mathbf f(\mathbf x_2,\mathbf u)\|\le L_f\|\mathbf x_1-\mathbf x_2\|$），$L,\Phi$ 连续且有下界。对任意 $(t,\mathbf x)\in[0,T]\times\mathbb R^n$，由 Picard–Lindelöf 定理知状态初值问题 $\dot{\mathbf x}(s)=\mathbf f(\mathbf x(s),\mathbf u(s)),\ \mathbf x(t)=\mathbf x$ 有唯一轨迹解，据此定义**值函数**（注意此处容许下确界未被精确取到，故用 $\inf$）：
>
>
> <a id="eq-dp-bolza"></a>
>
> $$
> V(\mathbf x,t):=\inf_{\mathbf u(\cdot)\in\mathcal U_{t,T}}\left\{\int_t^T L\big(\mathbf x(s),\mathbf u(s)\big)\,\mathrm ds+\Phi\big(\mathbf x(T)\big)\right\},\qquad V(\mathbf x,T)=\Phi(\mathbf x). \tag{15.11}
> $$
>
>
> 由 Gronwall 连续依赖估计（[《数学基础》第 3 章](../数学基础/03_常微分方程与动力系统.md)）易证，$V(\mathbf x,t)$ 在任意紧子集上有限且一致连续（若 $L,\Phi$ 为 Lipschitz，则 $V$ 本身局部 Lipschitz 连续 [Bardi et al., 1997]）。

<a id="thm-dp-dpp"></a>

> [!WARNING]
> **定理 15.7：连续时间动态规划原理（DPP）**
>
> 在 [定义 15.5](#def-dp-bolza) 的假设下，对任意 $(\mathbf x,t)\in\mathbb R^n\times[0,T]$ 与任意前瞻步长 $h\in[0,T-t]$，恒有 [Bardi et al., 1997]
>
>
> <a id="eq-dp-dpp"></a>
>
> $$
> V(\mathbf x,t)=\inf_{\mathbf u(\cdot)\in\mathcal U_{t,t+h}}\left\{\int_t^{t+h}L\big(\mathbf x(s),\mathbf u(s)\big)\,\mathrm ds+V\big(\mathbf x(t+h),\,t+h\big)\right\}. \tag{15.12}
> $$
>

> [!NOTE]
> **证明**
>
> 记 [式 (15.12)](#eq-dp-dpp) 右端下确界为 $W(\mathbf x,t)$，分双向不等式夹逼证明 $V(\mathbf x,t)=W(\mathbf x,t)$：
>
> **第一步（证明 $V(\mathbf x,t)\ge W(\mathbf x,t)$）**：任取 $\varepsilon>0$，由 $V(\mathbf x,t)$ 的下确界定义，存在 $[t,T]$ 上的 $\varepsilon$-最优容许控制 $\mathbf u^\varepsilon\in\mathcal U_{t,T}$（对应轨线记为 $\mathbf x^\varepsilon$），使得
>
>
> $$
> V(\mathbf x,t)+\varepsilon\ge\int_t^{t+h}L(\mathbf x^\varepsilon,\mathbf u^\varepsilon)\,\mathrm ds+\underbrace{\int_{t+h}^T L(\mathbf x^\varepsilon,\mathbf u^\varepsilon)\,\mathrm ds+\Phi\big(\mathbf x^\varepsilon(T)\big)}_{\ge\,V(\mathbf x^\varepsilon(t+h),\,t+h)}.
> $$
>
>
> 由于 $\mathbf u^\varepsilon|_{[t+h,T]}\in\mathcal U_{t+h,T}$ 是从 $\mathbf x^\varepsilon(t+h)$ 起步的一条合法尾部控制，上式后两项之和必不小于 $V(\mathbf x^\varepsilon(t+h),t+h)$；而 $\mathbf u^\varepsilon|_{[t,t+h]}\in\mathcal U_{t,t+h}$，故右端又进一步大于等于下确界 $W(\mathbf x,t)$，即 $V(\mathbf x,t)+\varepsilon\ge W(\mathbf x,t)$。由 $\varepsilon>0$ 的任意性得 $V(\mathbf x,t)\ge W(\mathbf x,t)$。
>
> **第二步（证明 $V(\mathbf x,t)\le W(\mathbf x,t)$）**：任取前缀控制 $\mathbf u_1\in\mathcal U_{t,t+h}$（从 $\mathbf x$ 演化至中间状态 $\mathbf x_1=\mathbf x(t+h)$）及任意 $\varepsilon>0$。在中间点 $(\mathbf x_1,t+h)$ 处再取一条 $\varepsilon$-最优尾部控制 $\mathbf u_2^\varepsilon\in\mathcal U_{t+h,T}$，使其满足 $\int_{t+h}^T L\,\mathrm ds+\Phi(\mathbf x(T))\le V(\mathbf x_1,t+h)+\varepsilon$。将 $\mathbf u_1$ 与 $\mathbf u_2^\varepsilon$ 在时刻 $t+h$ 逐段拼接为 $\bar{\mathbf u}\in\mathcal U_{t,T}$，则由 $V(\mathbf x,t)$ 的极小性得
>
>
> $$
> V(\mathbf x,t)\le\int_t^T L(\bar{\mathbf x},\bar{\mathbf u})\,\mathrm ds+\Phi\big(\bar{\mathbf x}(T)\big)\le\int_t^{t+h}L(\mathbf x,\mathbf u_1)\,\mathrm ds+V\big(\mathbf x(t+h),t+h\big)+\varepsilon.
> $$
>
>
> 先对任意前缀 $\mathbf u_1\in\mathcal U_{t,t+h}$ 取下确界得 $V(\mathbf x,t)\le W(\mathbf x,t)+\varepsilon$，再令 $\varepsilon\downarrow 0$ 即得 $V(\mathbf x,t)\le W(\mathbf x,t)$。两步合并证毕。

若进一步假设 $V\in C^1\big((0,T)\times\mathbb R^n\big)$，在 [式 (15.12)](#eq-dp-dpp) 中一方面取常值控制 $\mathbf u(s)\equiv\mathbf u\in U$ 除以 $h\downarrow 0$ 得 $V_t+\mathcal H(\mathbf x,\nabla_{\mathbf x}V)\ge 0$，另一方面由 $\varepsilon$-最优轨线紧性除以 $h\downarrow 0$ 得反向不等式 $\le 0$（注意这与后文黏性解的上下解证明一脉相承！），两者合起来便严格推出连续时间 **HJB 方程**：

<a id="eq-dp-hjb"></a>

$$
\boxed{\;V_t(\mathbf x,t)+\min_{\mathbf u\in U}\Big\{L(\mathbf x,\mathbf u)+\nabla_{\mathbf x}V(\mathbf x,t)^\top\mathbf f(\mathbf x,\mathbf u)\Big\}=0,\qquad V(\mathbf x,T)=\Phi(\mathbf x).\;} \tag{15.13}
$$

引入极小化最优控制哈密顿函数 $\mathcal H(\mathbf x,\mathbf p):=\min_{\mathbf u\in U}\{L(\mathbf x,\mathbf u)+\mathbf p^\top\mathbf f(\mathbf x,\mathbf u)\}$，[式 (15.13)](#eq-dp-hjb) 简记为 $V_t+\mathcal H(\mathbf x,\nabla_{\mathbf x}V)=0$。务请牢记它的两个结构特征：第一，边界条件给定在**终端时刻 $t=T$**，信息沿着反向时间 $\tau=T-t$ 从未来向现在回传；第二，推导第五步把差分除 $h$ 化为偏导数 $\nabla_{\mathbf x}V$，严重依赖 $V\in C^1$ 光滑性假设！唯有在线性系统配二次型代价（LQR）这类光滑特例中，$V(\mathbf x,t)=\tfrac12\mathbf x^\top\mathbf P(t)\mathbf x$ 处处无穷阶可微，代入 [式 (15.13)](#eq-dp-hjb) 直接还原 Riccati 微分方程 [式 (13.36)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-rde) 与代数方程 [式 (13.37)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-care)（及导论 [式 (1.48)](01_控制导论.md#eq-ctrl-hjb)、[式 (1.51)](01_控制导论.md#eq-ctrl-care)）。

<a id="sec-dp-verification"></a>
## 验证定理：光滑 HJB 解为何是全局最优充分条件
一旦我们用解析猜测或数值方法找到了满足 HJB 方程的光滑函数 $W(\mathbf x,t)$，不需要任何二阶共轭点检验，就能直接断定它就是全局最优值函数，并且由它诱导的状态反馈律全局最优——这就是动态规划相对庞特里亚金原理最强大的逻辑优势。

<a id="thm-dp-verification"></a>

> [!WARNING]
> **定理 15.8：经典光滑验证定理**
>
> 设函数 $W\in C^1\big([0,T]\times\mathbb R^n\big)$ 满足终值问题：（1）在 $[0,T)\times\mathbb R^n$ 上逐点成立 $W_t(\mathbf x,t)+\min_{\mathbf u\in U}\{L(\mathbf x,\mathbf u)+\nabla_{\mathbf x}W(\mathbf x,t)^\top\mathbf f(\mathbf x,\mathbf u)\}=0$；（2）在终端时刻满足 $W(\mathbf x,T)=\Phi(\mathbf x)$。则对任意初态 $(\mathbf x,t)$ 与任意容许控制 $\mathbf u(\cdot)\in\mathcal U_{t,T}$，恒有下界不等式 $W(\mathbf x,t)\le J(\mathbf x,t;\mathbf u(\cdot))$。进一步，若存在反馈映射 $\mathbf u^\ast(\mathbf x,s)\in\arg\min_{\mathbf u\in U}\{L(\mathbf x,\mathbf u)+\nabla_{\mathbf x}W(\mathbf x,s)^\top\mathbf f(\mathbf x,\mathbf u)\}$ 使闭环微分方程 $\dot{\mathbf x}^\ast(s)=\mathbf f(\mathbf x^\ast(s),\mathbf u^\ast(\mathbf x^\ast(s),s))$（$\mathbf x^\ast(t)=\mathbf x$）在 $[t,T]$ 上有容许解，则 $\mathbf u^\ast$ **全局最优**，且 $W(\mathbf x,t)=V(\mathbf x,t)$ [Fleming et al., 2006]。

> [!NOTE]
> **证明**
>
> 任取容许控制 $\mathbf u(\cdot)\in\mathcal U_{t,T}$ 及其产生的状态轨迹 $\mathbf x(s)$（$s\in[t,T]$）。由微积分链式法则与条件（1）的极小不等式，对几乎处处 $s\in[t,T]$ 有
>
>
> $$
> \frac{\mathrm d}{\mathrm ds}W\big(\mathbf x(s),s\big)=W_t\big(\mathbf x(s),s\big)+\nabla_{\mathbf x}W\big(\mathbf x(s),s\big)^\top\mathbf f\big(\mathbf x(s),\mathbf u(s)\big)\ge -L\big(\mathbf x(s),\mathbf u(s)\big).
> $$
>
>
> 将该不等式从 $s=t$ 积分至 $s=T$，并代入终端条件 $W(\mathbf x(T),T)=\Phi(\mathbf x(T))$，移项即得对一切容许控制成立的下界：
>
>
> $$
> W(\mathbf x,t)\le\int_t^T L\big(\mathbf x(s),\mathbf u(s)\big)\,\mathrm ds+\Phi\big(\mathbf x(T)\big)\quad\Longrightarrow\quad W(\mathbf x,t)\le V(\mathbf x,t).
> $$
>
>
> 另一方面，当把闭环解 $(\mathbf x^\ast(s),\mathbf u^\ast(s))$ 代入上式第一行时，因 $\mathbf u^\ast(s)$ 逐时刻达到 $\min_{\mathbf u\in U}$，不等号处处取等号 $\frac{\mathrm d}{\mathrm ds}W(\mathbf x^\ast(s),s)=-L(\mathbf x^\ast(s),\mathbf u^\ast(s))$；再次从 $t$ 积分至 $T$ 得 $W(\mathbf x,t)=\int_t^T L(\mathbf x^\ast,\mathbf u^\ast)\,\mathrm ds+\Phi(\mathbf x^\ast(T))\ge V(\mathbf x,t)$。双向夹逼立得 $W(\mathbf x,t)=V(\mathbf x,t)$ 且 $\mathbf u^\ast$ 达到全局最小代价。

<a id="tab-dp-hjb-vs-pmp"></a>

*表 15.8：光滑验证定理（HJB）与庞特里亚金原理（PMP）的数学性质对照*

| 比较项目 | PMP（[第 14 章](14_变分法深化与庞特里亚金极大值原理.md)） | HJB 与验证定理（本章） |
|:---|:---|:---|
| 逻辑地位 | 局部极值的一阶**必要**条件 | 全局最优的**充分**条件（黏性解下为充要条件） |
| 微分方程类型 | $2n$ 维常微分方程两点边值问题 | $(n+1)$ 维时空一阶完全非线性偏微分方程 |
| 输出控制形态 | 针对固定 $\mathbf x_0$ 的开环时间函数 $\mathbf u^\ast(t)$ | 覆盖全空间的状态闭环反馈律 $\mathbf u^\ast(\mathbf x,t)$ |
| 正则性门槛 | 仅需 $\mathbf f,L$ 对 $\mathbf x$ 可微，不要求 $V$ 可微 | 经典版要求 $V\in C^1$；不可微处须升级为黏性解 |

审视 [定理 15.8](#thm-dp-verification) 的证明第一步还能得到一条贯通全卷的洞见：即便找不到精确解出 HJB 等式的 $W$，只要能构造一个满足**HJB 微分不等式** $W_t+\min_{\mathbf u}\{L+\nabla_{\mathbf x}W^\top\mathbf f\}\ge 0$（且 $W(\cdot,T)\le\Phi$）的光滑函数 $W$，积分步骤就依然成立，从而严格保证 $W(\mathbf x,t)$ 是真实最优值函数的**全局下界**（松弛次解）！控制李雅普诺夫函数（CLF，见 [第 1.1.6 节](01_控制导论.md#sec-ctrl-lyapunov)、[第 19 章](19_控制屏障函数与安全关键控制.md)）、控制屏障函数（CBF，[第 19 章](19_控制屏障函数与安全关键控制.md)）以及基于平方和多项式半定规划（SOS-SDP）的非线性综合，在代数本质上都是在寻找满足特定 HJB 微分不等式的可计算代理函数。

<a id="sec-dp-hjb-pmp"></a>
## HJB 特征线与 PMP 正则方程的精确对偶
在连续时间光滑区上，场级的 HJB 偏微分方程与轨迹级的 PMP 常微分方程之间存在着一条严密的几何纽带：**PMP 的状态—协态方程组，不多不少正是一阶偏微分方程 HJB 的特征线方程组（characteristic ODEs）**。

<a id="thm-dp-duality"></a>

> [!WARNING]
> **定理 15.9：连续时间 HJB 与 PMP 的对偶定理**
>
> 设值函数 $V\in C^2$，且 $(\mathbf x^\ast(t),\mathbf u^\ast(t))$ 是内点连续（或哈密顿函数关于 $\mathbf p$ 可微）的最优状态—控制轨线。沿最优轨线定义极小化协态轨迹 $\boldsymbol\lambda(t):=\nabla_{\mathbf x}V\big(\mathbf x^\ast(t),t\big)$，则 $\boldsymbol\lambda(t)$ 在 $[t_0,T]$ 上精确满足极小化 PMP 伴随微分方程与横截条件：
>
>
> $$
> \dot{\boldsymbol\lambda}(t)=-\nabla_{\mathbf x}L\big(\mathbf x^\ast(t),\mathbf u^\ast(t)\big)-\left(\frac{\partial\mathbf f}{\partial\mathbf x}\big(\mathbf x^\ast(t),\mathbf u^\ast(t)\big)\right)^{\!\top}\boldsymbol\lambda(t),\qquad \boldsymbol\lambda(T)=\nabla\Phi\big(\mathbf x^\ast(T)\big).
> $$
>
>
> （这正是 [定理 14.7](14_变分法深化与庞特里亚金极大值原理.md#thm-pmp-main) 的伴随方程与正梯度横截条件；换到 Pontryagin 原典的极大化约定则取 $\boldsymbol\lambda_{\mathrm P}(t)=-\boldsymbol\lambda(t)=-\nabla_{\mathbf x}V(\mathbf x^\ast(t),t)$。）

> [!NOTE]
> **证明**
>
> 对 $\boldsymbol\lambda(t)=\nabla_{\mathbf x}V(\mathbf x^\ast(t),t)$ 沿最优轨线 $\dot{\mathbf x}^\ast=\mathbf f(\mathbf x^\ast,\mathbf u^\ast)$ 求时间全导数，由二阶连续可微偏导交换次序（$\nabla_{\mathbf x}V_t=(\nabla_{\mathbf x}^2 V)_t$ 对称性）得
>
>
> $$
> \dot{\boldsymbol\lambda}(t)=\nabla_{\mathbf x}V_t\big(\mathbf x^\ast(t),t\big)+\nabla_{\mathbf x}^2 V\big(\mathbf x^\ast(t),t\big)\,\mathbf f\big(\mathbf x^\ast(t),\mathbf u^\ast(t)\big).
> $$
>
>
> 另一方面，对任意邻近空间点 $\mathbf x$，固定时刻 $t$ 与固定控制值 $\mathbf u^\ast(t)$，由 HJB 方程 [式 (15.13)](#eq-dp-hjb) 知函数 $\psi(\mathbf x):=V_t(\mathbf x,t)+L(\mathbf x,\mathbf u^\ast(t))+\nabla_{\mathbf x}V(\mathbf x,t)^\top\mathbf f(\mathbf x,\mathbf u^\ast(t))\ge 0$ 在全空间非负，且恰好在 $\mathbf x=\mathbf x^\ast(t)$ 处达到最小值 $0$！因此其空间梯度在 $\mathbf x^\ast(t)$ 处必为零向量：
>
>
> $$
> \nabla_{\mathbf x}\psi\big(\mathbf x^\ast(t)\big)=\nabla_{\mathbf x}V_t+\nabla_{\mathbf x}L+\left(\frac{\partial\mathbf f}{\partial\mathbf x}\right)^{\!\top}\nabla_{\mathbf x}V+\nabla_{\mathbf x}^2 V\,\mathbf f=\mathbf 0.
> $$
>
>
> 注意上式中含二阶海森矩阵的项 $\nabla_{\mathbf x}^2 V\,\mathbf f$ 与第一式中的对应项一正一负，移项代入后**二阶偏导项完美抵消**，当场得到 $\dot{\boldsymbol\lambda}=-\nabla_{\mathbf x}L-(\partial\mathbf f/\partial\mathbf x)^\top\boldsymbol\lambda$；终端 $t=T$ 处由 $V(\mathbf x,T)=\Phi(\mathbf x)$ 求梯度即得 $\boldsymbol\lambda(T)=\nabla\Phi(\mathbf x^\ast(T))$。

这条对偶不仅连接了两套方程，更直接揭示了为什么光滑解在非线性与受界控制中注定会崩溃：从终端（或目标流形）不同位置发出的特征线各自携带不同的协态动量 $\boldsymbol\lambda(t)$ 向状态空间内部传播；一旦两条携带不同梯度的最优特征线在空间某点 $(\bar{\mathbf x},\bar t)$ 相遇（即从 $(\bar{\mathbf x},\bar t)$ 出发存在两条对称并列的最优路径），值函数 $V$ 在该点两侧便具有不同的单侧极限斜率，形成类似几何光学**焦散面**（caustic）的连续折角——在折角处 $\nabla_{\mathbf x}V$ 多值跳变，经典偏微分失去定义！

<a id="sec-dp-noclassical"></a>
## 经典光滑解为何普遍不存在：四类典型不可微机制
对绝大多数非退化的实际控制问题，值函数 $V(\mathbf x,t)$ 仅具备局部 Lipschitz 连续性（由 Rademacher 定理几乎处处可微），而在关键切换流形或对称中轴上**不可微**（$V\notin C^1$）。更致命的是：**仅要求“在几乎处处可微点满足偏微分方程”会产生无穷多个伪解**！我们通过以下四类典型机制看清这一核心矛盾。

### 机制一：一维 Eikonal 程函方程与距离场中轴折角

考察一维有界开区间 $\Omega=(-1,1)$ 上以受限速度 $\dot x=u,\ |u|\le 1$ 到达边界 $\partial\Omega=\{-1,+1\}$ 的最短时间问题（$L\equiv 1,\ \Phi=0$）。物理上答案显而易见：从任意内点 $x\in(-1,1)$ 出发，离左端点 $-1$ 近就往左满速走（$u^\ast=-1$），离右端点 $+1$ 近就往右满速走（$u^\ast=+1$），因此真实最短时间值函数是到边界的欧氏距离**帐篷函数** $V(x)=1-|x|=\min(x+1,1-x)$。

按本章定义，该静态问题的极小化哈密顿量为 $\mathcal H(p)=\min_{|u|\le 1}\{1+pu\}=1-|p|$，静态 HJB 方程 $-\mathcal H(V'(x))=0$ 即为一维 **Eikonal 方程**：

$$
|V'(x)|-1=0,\quad x\in(-1,1),\qquad V(-1)=V(1)=0.
$$

由 Rolle 中值定理可知，任何在 $[-1,1]$ 上处处可微且满足 $V(-1)=V(1)=0$ 的函数必在内部某点满足 $V'(x_0)=0$，与 $|V'|=1$ 正面冲突——因此该边值问题**在 $C^1[-1,1]$ 中根本不存在经典解**！而一旦把条件放宽为“连续且几乎处处满足 $|V'(x)|=1$”，除了物理正确的凹帐篷函数 $V(x)=1-|x|$ 之外，取反号的**倒帐篷函数** $W(x)=|x|-1$（以及任意锯齿形折线）也都在除有限折点外的每一点满足 $|W'(x)|=1$ 且 $W(\pm 1)=0$（见 [图 15.1](#fig-dp-tent)）！如何用纯偏微分方程判据留住物理正确的帐篷 $V$、精准剔除伪解倒帐篷 $W$，正是下一节黏性解理论要回答的首要问题。在高维障碍物环境 $\Omega\subset\mathbb R^d$ 中，距离函数不可微点的轨迹构成到边界最近点不唯一的**中轴**（medial axis，即《运动规划与决策》卷 Voronoi 骨架图的连续原型）。

<a id="fig-dp-tent"></a>

![图 15.1](assets/fig_dp_tent.svg)

*图 15.1：一维 Eikonal 方程 $|V'|-1=0,\ V(\pm 1)=0$ 的两支几乎处处可微解：实线凹帐篷 $V(x)=1-|x|$ 是唯一的黏性解，其在顶点 $x=0$ 处的超微分斜率集 $D^+V(0)=[-1,1]$ 全部满足次解条件 $|p|-1\le 0$；虚线倒帐篷 $W(x)=|x|-1$ 在谷底处的次微分含水平斜率 $p=0\in D^-W(0)$，违背上解条件 $|p|-1\ge 0$ 而被唯一排除（对抗博弈版参见 [第 32 章](32_Hamilton-Jacobi可达性分析与安全集计算.md)）。*

### 机制二：双积分器 Bang–Bang 切换曲线上的法向导数跳变

在 [第 14 章](14_变分法深化与庞特里亚金极大值原理.md) 的双积分器最短时间归零问题（$\dot x_1=x_2,\ \dot x_2=u,\ |u|\le 1$）中，相平面被切换曲线

<a id="eq-dp-switch-curve"></a>

$$
\Sigma=\left\{(x_1,x_2)\in\mathbb R^2:x_1+\frac12 x_2|x_2|=0\right\} \tag{15.14}
$$

划分为 $u^\ast=-1$ 与 $u^\ast=+1$ 两个满幅控制区域。如 [图 15.2](#fig-dp-switch) 所示，来自 $\Sigma$ 右上方（$u=-1$）与左下方（$u=+1$）的两族抛物线最优轨线各自携带不同的协态斜率撞上切换曲线 $\Sigma$，随即拐向沿着 $\Sigma$ 滑入原点 $(0,0)$——闭式求出的最短时间值函数 $T^\ast(x_1,x_2)$ 在整张相平面上连续，但在整条切换曲线 $\Sigma$ 上法向偏导数发生不连续跳跃！

<a id="fig-dp-switch"></a>

![图 15.2](assets/fig_dp_switch.svg)

*图 15.2：双积分器最短时间问题的相平面特征线交汇几何：橙色曲线（实线与内段虚线）为切换曲线 $\Sigma$（[式 (15.14)](#eq-dp-switch-curve)）；两条绿色有向曲线分别展示从 $u=+1$ 区与 $u=-1$ 区出发的最优抛物线轨线，二者均精确延伸交汇至切换曲线 $\Sigma$ 上的切换点（圆点），随即反向切换控制并沿 $\Sigma$ 滑入原点。两侧特征线在 $\Sigma$ 处以不同角度汇合，导致最短时间值函数在 $\Sigma$ 上不可微（PMP 推导详见 [第 14.11 节](14_变分法深化与庞特里亚金极大值原理.md#sec-pmp-examples)）。*

### 机制三、四：状态边界截断、非光滑终端数据与消失粘性直觉

除上述两类内部特征线汇合外，当状态受硬围栏约束 $\mathbf x(t)\in\bar K$ 时，边界 $\partial K$ 上指向界外的速度方向被强行截掉，需要采用边界仅要求上解不等式的状态约束黏性解（Soner 1986 [Soner, 1986]）；而即便动力学无约束且光滑，只要终端代价本身带有折角（如 $\Phi(x)=|x|$），该不可微性也会顺着特征线向 $t<T$ 反向传播（四类不可微成因汇总见 [表 15.9](#tab-dp-pathology)）。

<a id="tab-dp-pathology"></a>

*表 15.9：HJB 方程经典 $C^1$ 解不存在的四类系统性成因*

| 成因类别 | 物理与几何机制 | 典型实例 | 值函数的正则性表现 |
|:---|:---|:---|:---|
| 对称特征线交汇 | 多条等长最优轨线同时连向同一状态 | Eikonal 距离场中轴 | 连续，在中轴超曲面上折角不可微 |
| 不连续开关控制 | 最优控制发生阶跃跳变（Bang–Bang） | 双积分器最短时间控制 | 连续，在切换流形 $\Sigma$ 上梯度跳跃 |
| 硬性状态边界约束 | 边界处可用控制集突变收缩 | 关节位置/速度硬限位 | 边界法向导数发散或单侧跳变 |
| 非光滑终端条件 | 终端指标函数 $\Phi(\mathbf x)$ 自身含折点 | $L_1$ 终端惩罚 $\Phi(\mathbf x)=\Vert \mathbf x\Vert _1$ | 初始折角沿反向特征线向内传播 |

在给出抽象测试函数定义之前，我们先从物理正则化看清**“黏性解”这一名称的来历与关键正负号**。对终值问题 $V_t+\mathcal H(\mathbf x,\nabla_{\mathbf x}V)=0,\ V(\mathbf x,T)=\Phi(\mathbf x)$，设想在系统动力学上叠加微弱的各向同性布朗白噪声 $\mathrm d\mathbf x_s=\mathbf f\,\mathrm ds+\sqrt{2\varepsilon}\,\mathrm d\mathbf W_s$（人工粘性系数 $\varepsilon>0$）。由 Itô 公式展开（或直接考察反向时间 $\tau:=T-t\ge 0$ 下的扩散方向），正则化值函数 $V^\varepsilon(\mathbf x,t)$ 满足的二阶抛物偏微分方程为：

<a id="eq-dp-vanishing"></a>

$$
V_t^\varepsilon(\mathbf x,t)+\mathcal H\big(\mathbf x,\nabla_{\mathbf x}V^\varepsilon(\mathbf x,t)\big)+\varepsilon\,\Delta V^\varepsilon(\mathbf x,t)=0,\qquad V^\varepsilon(\mathbf x,T)=\Phi(\mathbf x). \tag{15.15}
$$

**务必看清二阶拉普拉斯项 $+\varepsilon\,\Delta V^\varepsilon$ 的正号**！因为时间边界给定在**未来终点 $t=T$**，作时间反转 $\tau=T-t$ 后有 $\partial_t V^\varepsilon=-\partial_\tau V^\varepsilon$，[式 (15.15)](#eq-dp-vanishing) 在正向演化的剩余时间 $\tau\ge 0$ 下恰好化为标准**适定正向抛物方程** $\partial_\tau V^\varepsilon-\varepsilon\,\Delta V^\varepsilon=\mathcal H(\mathbf x,\nabla_{\mathbf x}V^\varepsilon)$（若误将 [式 (15.15)](#eq-dp-vanishing) 写成 $V_t^\varepsilon+\mathcal H=\varepsilon\,\Delta V^\varepsilon$，则在向 $t<T$ 倒推时就变成了瞬间高频爆炸的不适定反向热方程！）。对任意固定的 $\varepsilon>0$，椭圆扩散项抹平了一切折角使光滑古典解 $V^\varepsilon$ 唯一存在；再令人工粘性消失（$\varepsilon\downarrow 0$），一致收敛极限 $\lim_{\varepsilon\downarrow 0}V^\varepsilon=V$ 自动筛出那唯一物理正确的连续弱解——这就是**消失粘性法**（method of vanishing viscosity）。（注：对比流体力学守恒律 Burgers 方程 $u_\tau+u u_x=0$，由于一维 HJB 方程的值函数 $V$ 相当于守恒律速度 $u=V_x$ 的空间原函数，特征线相交在 Burgers 方程中形成不连续激波，而在连续控制 HJB 中积分成了连续但带折角的拐点。）

<a id="sec-dp-viscosity"></a>
## 黏性解核心理论：触碰定义、比较原理与唯一存在性
消失粘性法虽然直观，但每次证明性质都要先解二阶非线性抛物方程再取极限 $\varepsilon\downarrow 0$，技术上极为笨重。Crandall 与 Lions（1983）的决定性突破，是发现利用经典极值原理（光滑函数 $V^\varepsilon-\varphi$ 在局部极大点处必有 $\nabla V^\varepsilon=\nabla\varphi$ 且 $\Delta(V^\varepsilon-\varphi)\le 0$），可以在令 $\varepsilon\downarrow 0$ 后**彻底甩掉 $\varepsilon$ 与二阶导数**，只用光滑测试函数从上方与下方的局部触碰不等式给出纯粹内蕴的一阶定义！

<a id="def-dp-viscosity"></a>

> [!TIP]
> **定义 15.6：Crandall–Lions 黏性解定义与终值 HJB 适定算子方向**
>
> 设 $\mathcal O$ 为欧氏空间中的开区域，考虑写成**适定（proper）标准形式**的一阶非线性偏微分方程 $F\big(\mathbf z,u(\mathbf z),Du(\mathbf z)\big)=0$：
>
> - 对于**静态方程**（如最短时间 Eikonal 方程），取 $\mathbf z=\mathbf x\in\Omega$，适定算子定义为 $F(\mathbf x,r,\mathbf p):=-\mathcal H(\mathbf x,\mathbf p)=0$（对一维 Eikonal，$\mathcal H(p)=1-|p|$，故 $F(x,r,p)=|p|-1=0$）；
>
> - 对于给定终端值 $V(\mathbf x,T)=\Phi(\mathbf x)$、向 $t<T$ 倒向演化的**终值 HJB 方程** [式 (15.13)](#eq-dp-hjb)，取时空变量 $\mathbf z=(t,\mathbf x)\in(0,T)\times\mathbb R^n$ 与时空梯度 $D\varphi=(\varphi_t,\nabla_{\mathbf x}\varphi)=:(p_t,\mathbf p_x)$，**适定算子必须取负时间导数方向**：
>
>
> $$
> F(t,\mathbf x,r,p_t,\mathbf p_x):=-p_t-\mathcal H(\mathbf x,\mathbf p_x)=-p_t-\min_{\mathbf u\in U}\big\{L(\mathbf x,\mathbf u)+\mathbf p_x^\top\mathbf f(\mathbf x,\mathbf u)\big\}=0.
> $$
>
>
> 在此标准算子方向下，对连续函数 $V\in C(\mathcal O)$ [Crandall et al., 1983; Bardi et al., 1997]：
>
> 1.  称 $V$ 为 $F=0$ 的**黏性次解**（viscosity subsolution），若对任意光滑测试函数 $\varphi\in C^1(\mathcal O)$，只要差函数 $V-\varphi$ 在点 $\mathbf z_0\in\mathcal O$ 处取得局部**最大**值，就必有
>
>
> $$
> F\big(\mathbf z_0,V(\mathbf z_0),D\varphi(\mathbf z_0)\big)\le 0;
> $$
>
>
> 2.  称 $V$ 为 $F=0$ 的**黏性上解**（viscosity supersolution），若对任意光滑测试函数 $\varphi\in C^1(\mathcal O)$，只要差函数 $V-\varphi$ 在点 $\mathbf z_0\in\mathcal O$ 处取得局部**最小**值，就必有
>
>
> $$
> F\big(\mathbf z_0,V(\mathbf z_0),D\varphi(\mathbf z_0)\big)\ge 0;
> $$
>
>
> 3.  若 $V\in C(\mathcal O)$ 同时为黏性次解与黏性上解，则称 $V$ 为 $F=0$ 的**黏性解**。
>
> （注：在不改变测试函数不等号的前提下，平移 $\varphi$ 加减常数可无损假设在触碰点处恰好 $V(\mathbf z_0)=\varphi(\mathbf z_0)$——即次解用从**上方**局部罩住 $V$ 的光滑曲面测试，上解用从**下方**局部托住 $V$ 的光滑曲面测试。若有人直接对未翻转符号的原始式 $+V_t+\mathcal H=0$ 书写终值黏性解，则次解与上解的两个不等号方向必须同步对调！）

在 $V$ 本身可微的点 $\mathbf z_0$ 处，任何从上方或下方触碰 $V$ 的光滑函数 $\varphi$ 都只能取唯一切平面斜率 $D\varphi(\mathbf z_0)=DV(\mathbf z_0)$，于是 $F\le 0$ 与 $F\ge 0$ 夹逼还原经典等式 $F(\mathbf z_0,V(\mathbf z_0),DV(\mathbf z_0))=0$。而在折角不可微点处，“触碰测试”等价于考察单侧切超平面斜率集合：

<a id="def-dp-semijet"></a>

> [!TIP]
> **定义 15.7：超微分与次微分等价刻画**
>
> 连续函数 $V\in C(\mathcal O)$ 在点 $\mathbf z_0\in\mathcal O$ 处的**超微分**（superdifferential）$D^+V(\mathbf z_0)$ 与**次微分**（subdifferential）$D^-V(\mathbf z_0)$ 分别定义为：
>
>
> $$
> \begin{aligned}
> D^+V(\mathbf z_0)&:=\left\{\mathbf p:\limsup_{\mathbf z\to\mathbf z_0}\frac{V(\mathbf z)-V(\mathbf z_0)-\mathbf p^\top(\mathbf z-\mathbf z_0)}{\|\mathbf z-\mathbf z_0\|}\le 0\right\}, \\
> D^-V(\mathbf z_0)&:=\left\{\mathbf p:\liminf_{\mathbf z\to\mathbf z_0}\frac{V(\mathbf z)-V(\mathbf z_0)-\mathbf p^\top(\mathbf z-\mathbf z_0)}{\|\mathbf z-\mathbf z_0\|}\ge 0\right\}.
> \end{aligned}
> $$
>
>
> 经典的分析引理保证：$V$ 是 $F=0$ 的黏性次解，当且仅当对一切 $\mathbf z_0\in\mathcal O$ 与一切 $\mathbf p\in D^+V(\mathbf z_0)$ 均有 $F(\mathbf z_0,V(\mathbf z_0),\mathbf p)\le 0$；$V$ 是黏性上解，当且仅当对一切 $\mathbf z_0\in\mathcal O$ 与一切 $\mathbf p\in D^-V(\mathbf z_0)$ 均有 $F(\mathbf z_0,V(\mathbf z_0),\mathbf p)\ge 0$。

<a id="ex-dp-tent"></a>

> [!TIP]
> **例 15.1：亲手检验一维 Eikonal 方程：帐篷是黏性解，倒帐篷不是**
>
> 回到 [图 15.1](#fig-dp-tent) 所示的区间 $\Omega=(-1,1)$ 上的边值问题 $F(p):=|p|-1=0,\ V(\pm 1)=0$：
>
> 1.  **检验凹帐篷 $V(x)=1-|x|$**：在 $x\in(-1,0)\cup(0,1)$ 上 $V$ 光滑且 $|V'(x)|=1$，经典满足 $F=0$。在唯一折角顶点 $x_0=0$（$V(0)=1$）处，从上方触碰 $(0,1)$ 的直线斜率可取 $[-1,1]$ 之间的任意值，故超微分 $D^+V(0)=[-1,1]$，而下方尖角内无法塞入任何光滑托底曲线，故次微分 $D^-V(0)=\varnothing$！核对两条件：对任意 $p\in D^+V(0)=[-1,1]$ 均有 $|p|-1\le 0$（次解条件通过）；对空集 $D^-V(0)=\varnothing$ 上解条件**空真成立**（vacuously true）！因此 $V(x)=1-|x|$ 是黏性解。
>
> 2.  **检验倒帐篷 $W(x)=|x|-1$**：在唯一谷底折点 $x_0=0$（$W(0)=-1$）处，超微分与次微分的角色恰好倒转：$D^+W(0)=\varnothing$，而下方托底切线斜率集为 $D^-W(0)=[-1,1]$。取水平托底测试线斜率 $p=0\in D^-W(0)$（即 $\varphi(x)\equiv -1$，见 [图 15.1](#fig-dp-tent) 底部点线），算得 $F(0)=|0|-1=-1<0$，**正面违背上解条件 $F(p)\ge 0$**！因此伪解 $W$ 被当场淘汰。

[例 15.1](#ex-dp-tent) 揭示了黏性解不对称触碰条件的深刻几何机制：由于最优控制哈密顿量 $\mathcal H(\mathbf x,\mathbf p)=\min_{\mathbf u\in U}\{L+\mathbf p^\top\mathbf f\}$ 是关于 $\mathbf p$ 的一族仿射函数逐点取极小，**$\mathcal H(\mathbf x,\mathbf p)$ 关于动量 $\mathbf p$ 恒为凹函数**，从而适定算子 $F=-\mathcal H$ 关于 $\mathbf p$ **恒为凸函数**。凸算子配“上方触碰 $\le 0$、下方触碰 $\ge 0$”天然禁止向上突刺的局部谷底折角，只容许向下弯折的屋脊折角——这与极小化最优控制的值函数在温和假设下普遍具备**半凹性**（semiconcavity，即局部减去一个二次函数后为凹函数；注意不是普遍为凹函数——例如 LQR 的光滑值函数 $\tfrac12\mathbf x^\top\mathbf P\mathbf x$ 是严格凸函数，它在有界域上因二阶导有界而同样是半凹函数！）严丝合缝地吻合。

黏性解大厦的两块核心支柱是保证**唯一性**的比较原理与建立**值函数恒等于黏性解**的存在性定理：

<a id="thm-dp-comparison"></a>

> [!WARNING]
> **定理 15.10：黏性解比较原理与唯一性**
>
> 设适定算子 $F$ 满足单调退化椭圆结构与一致连续条件（例如有界域 Dirichlet 边值问题、平稳折扣 HJB $\beta V-\mathcal H(\mathbf x,\nabla V)=0$（$\beta>0$，对 $V$ 严格递增），或在 $[0,T]\times\mathbb R^n$ 上满足标准 Lipschitz 假设的终值 HJB $-V_t-\mathcal H(\mathbf x,\nabla_{\mathbf x}V)=0$）。若上半连续次解 $u\in\mathrm{USC}(\bar{\mathcal O})$ 与下半连续上解 $v\in\mathrm{LSC}(\bar{\mathcal O})$ 在抛物/空间边界上满足 $u\le v$，则在全区域 $\bar{\mathcal O}$ 上恒有 $u\le v$ [Crandall et al., 1992; Bardi et al., 1997]。作为直接推论，满足边界条件的连续黏性解若存在则**全局唯一**！

> [!NOTE]
> **证明：变量翻倍法（doubling of variables）证明思想**
>
> 比较原理的最大难点在于：若直接对 $u(\mathbf x)-v(\mathbf x)$ 取极大点 $\mathbf x_0$，由于 $u,v$ 均不可微，无法把二者拆开套用各自的测试函数定义。Crandall、Ishii 与 Lions [Crandall et al., 1992] 的经典妙招是将变量翻倍到乘积空间：反设 $\sup_{\bar{\mathcal O}}(u-v)=\delta>0$，对大惩罚参数 $\alpha>0$ 考察二元辅助函数
>
>
> $$
> \Phi_\alpha(\mathbf x,\mathbf y):=u(\mathbf x)-v(\mathbf y)-\frac\alpha2\|\mathbf x-\mathbf y\|^2,
> $$
>
>
> 设其在紧集内点 $(\bar{\mathbf x}_\alpha,\bar{\mathbf y}_\alpha)$ 处取最大值（当 $\alpha\to\infty$ 时二次惩罚迫使 $\alpha\|\bar{\mathbf x}_\alpha-\bar{\mathbf y}_\alpha\|^2\to 0$ 且 $u(\bar{\mathbf x}_\alpha)-v(\bar{\mathbf y}_\alpha)\to\delta>0$）。现在分别固定其中一个变量：
>
> 1.  固定 $\mathbf y=\bar{\mathbf y}_\alpha$，光滑函数 $\varphi_1(\mathbf x):=v(\bar{\mathbf y}_\alpha)+\tfrac\alpha2\|\mathbf x-\bar{\mathbf y}_\alpha\|^2$ 使 $u(\mathbf x)-\varphi_1(\mathbf x)$ 在 $\bar{\mathbf x}_\alpha$ 取极大，由 $u$ 的次解条件得 $F\big(\bar{\mathbf x}_\alpha,u(\bar{\mathbf x}_\alpha),\,\alpha(\bar{\mathbf x}_\alpha-\bar{\mathbf y}_\alpha)\big)\le 0$；
>
> 2.  固定 $\mathbf x=\bar{\mathbf x}_\alpha$，光滑函数 $\varphi_2(\mathbf y):=u(\bar{\mathbf x}_\alpha)-\tfrac\alpha2\|\bar{\mathbf x}_\alpha-\mathbf y\|^2$ 使 $v(\mathbf y)-\varphi_2(\mathbf y)$ 在 $\bar{\mathbf y}_\alpha$ 取极小，且其梯度 $\nabla_{\mathbf y}\varphi_2(\bar{\mathbf y}_\alpha)=+\alpha(\bar{\mathbf x}_\alpha-\bar{\mathbf y}_\alpha)$ 与上一步**完全相同**！由 $v$ 的上解条件得 $F\big(\bar{\mathbf y}_\alpha,v(\bar{\mathbf y}_\alpha),\,\alpha(\bar{\mathbf x}_\alpha-\bar{\mathbf y}_\alpha)\big)\ge 0$。
>
> 二次连接弹簧把 $u$ 的超梯度与 $v$ 的次梯度强行对齐到了同一个向量 $\mathbf p_\alpha=\alpha(\bar{\mathbf x}_\alpha-\bar{\mathbf y}_\alpha)$ 上！两式相减（以平稳折扣 $F(\mathbf x,r,\mathbf p)=\beta r-\mathcal H(\mathbf x,\mathbf p)$ 为例）得 $\beta[u(\bar{\mathbf x}_\alpha)-v(\bar{\mathbf y}_\alpha)]\le\mathcal H(\bar{\mathbf x}_\alpha,\mathbf p_\alpha)-\mathcal H(\bar{\mathbf y}_\alpha,\mathbf p_\alpha)$，利用结构连续性令 $\alpha\to\infty$ 即导出 $\beta\delta\le 0$，与 $\delta>0$ 矛盾！

<a id="thm-dp-perron"></a>

> [!WARNING]
> **定理 15.11：最优控制值函数恒等于终值 HJB 方程的唯一黏性解**
>
> 在 [定义 15.5](#def-dp-bolza) 的标准假设下，连续时间 Bolza 最优控制值函数 $V(\mathbf x,t)$ 是终值 HJB 方程 $-V_t(\mathbf x,t)-\mathcal H\big(\mathbf x,\nabla_{\mathbf x}V(\mathbf x,t)\big)=0$（满足 $V(\mathbf x,T)=\Phi(\mathbf x)$）在 $[0,T]\times\mathbb R^n$ 上有界一致连续类（或线性增长类）中的**唯一黏性解** [Bardi et al., 1997; Fleming et al., 2006]。（在更一般无显式控制表征的适定 PDE 中，存在性由 Perron 上确界包络构造给出。）

> [!NOTE]
> **证明**
>
> 唯一性已由 [定理 15.10](#thm-dp-comparison) 保证，只需由动态规划原理 [定理 15.7](#thm-dp-dpp) 直接验证值函数 $V$ 同时满足次解与上解不等式（注意两者的控制选取方向切不可颠倒！）：
>
> 1.  **验证黏性次解**：设 $\varphi\in C^1$ 使 $V-\varphi$ 在 $(t_0,\mathbf x_0)\in(0,T)\times\mathbb R^n$ 取得局部最大值，平移 $\varphi$ 使 $V(\mathbf x_0,t_0)=\varphi(\mathbf x_0,t_0)$，则在邻域内恒有 $V(\mathbf x,t)\le\varphi(\mathbf x,t)$。**任取一个固定的常值控制 $\mathbf u\in U$**，由 DPP 对任意控制均成立的上界不等式，对充分小的 $h>0$ 有
>
>
> $$
> \varphi(\mathbf x_0,t_0)=V(\mathbf x_0,t_0)\le\int_{t_0}^{t_0+h}L\big(\mathbf x(s),\mathbf u\big)\,\mathrm ds+V\big(\mathbf x(t_0+h),t_0+h\big)\le\int_{t_0}^{t_0+h}L\big(\mathbf x(s),\mathbf u\big)\,\mathrm ds+\varphi\big(\mathbf x(t_0+h),t_0+h\big).
> $$
>
>
>     将 $\varphi(\mathbf x_0,t_0)$ 移至右端、同除以 $h>0$ 并令 $h\downarrow 0$，得 $0\le L(\mathbf x_0,\mathbf u)+\varphi_t(\mathbf x_0,t_0)+\nabla_{\mathbf x}\varphi(\mathbf x_0,t_0)^\top\mathbf f(\mathbf x_0,\mathbf u)$。因该式对**一切** $\mathbf u\in U$ 成立，对 $\mathbf u\in U$ 取极小并移项即得 $-\varphi_t(\mathbf x_0,t_0)-\mathcal H(\mathbf x_0,\nabla_{\mathbf x}\varphi(\mathbf x_0,t_0))\le 0$，次解条件成立！
>
> 2.  **验证黏性上解**：设 $\varphi\in C^1$ 使 $V-\varphi$ 在 $(t_0,\mathbf x_0)$ 取得局部最小值且 $V(\mathbf x_0,t_0)=\varphi(\mathbf x_0,t_0)$，则邻域内恒有 $V(\mathbf x,t)\ge\varphi(\mathbf x,t)$。对小步长 $h>0$，在 DPP 中**选取 $\varepsilon=h^2$ 的近最优控制 $\mathbf u^h\in\mathcal U_{t_0,t_0+h}$**，使得
>
>
> $$
> \varphi(\mathbf x_0,t_0)+h^2=V(\mathbf x_0,t_0)+h^2\ge\int_{t_0}^{t_0+h}L\big(\mathbf x^h(s),\mathbf u^h(s)\big)\,\mathrm ds+\varphi\big(\mathbf x^h(t_0+h),t_0+h\big).
> $$
>
>
>     用微积分基本定理展开 $\varphi(\mathbf x^h(t_0+h),t_0+h)-\varphi(\mathbf x_0,t_0)$，发现在被积函数每时刻都大于等于 $\varphi_t+\mathcal H(\mathbf x^h,\nabla_{\mathbf x}\varphi)$；同除以 $h>0$ 并令 $h\downarrow 0$，立得 $\varphi_t(\mathbf x_0,t_0)+\mathcal H(\mathbf x_0,\nabla_{\mathbf x}\varphi(\mathbf x_0,t_0))\le 0$，即 $-\varphi_t-\mathcal H\ge 0$，上解条件成立！

[定理 15.11](#thm-dp-perron) 是最优控制理论与非线性偏微分方程理论的历史性会师：无论值函数多么频繁地出现折角，只要在黏性解意义下求解终值 HJB 方程，得到的解就百分之百是全局唯一的物理值函数！

<a id="sec-dp-numerics"></a>
## HJB 单调数值格式、Barles–Souganidis 收敛定理与快速算法
既然值函数含有不可微折角，在笛卡尔网格上数值求解 HJB 方程就不能盲目套用中心差分或标准有限元（Galerkin FEM）——中心差分缺乏耗散，在斜率跳变处会产生非物理高频振荡甚至收敛到倒帐篷那样的错误分支！

为保证网格解逼近真黏性解，我们先作时间反转 $\tau:=T-t\ge 0$，将终值 HJB 方程改写为沿剩余时域 $\tau$ 正向推进的初值问题：

$$
\partial_\tau V(\mathbf x,\tau)+H\big(\mathbf x,\nabla_{\mathbf x}V(\mathbf x,\tau)\big)=0,\qquad V(\mathbf x,0)=\Phi(\mathbf x),\qquad\text{其中 }H(\mathbf x,\mathbf p):=-\mathcal H(\mathbf x,\mathbf p).
$$

在空间步长 $\Delta x_i$ 的网格上，记第 $i$ 维向前差商为 $p_i^+=(V_{\mathbf j+\mathbf e_i}-V_{\mathbf j})/\Delta x_i$、向后差商为 $p_i^-=(V_{\mathbf j}-V_{\mathbf j-\mathbf e_i})/\Delta x_i$。最通用的保单调通量是 **Lax–Friedrichs（LF）数值哈密顿量**：

<a id="eq-dp-LF"></a>

$$
\hat H^{\mathrm{LF}}(\mathbf x,\mathbf p^+,\mathbf p^-):=H\!\left(\mathbf x,\frac{\mathbf p^++\mathbf p^-}2\right)-\frac12\sum_{i=1}^n\alpha_i\,(p_i^+-p_i^-), \tag{15.16}
$$

其中人工耗散系数取 $\alpha_i\ge\max_{\mathbf p}|\partial H/\partial p_i|$。注意符号自洽性：由于正向推进格式为 $V_{\mathbf j}^{n+1}=V_{\mathbf j}^n-\Delta\tau\,\hat H^{\mathrm{LF}}(\mathbf x_{\mathbf j},\mathbf p^+,\mathbf p^-)$（等价于 $\partial_\tau V=\mathcal H\big(\mathbf x,\frac{\mathbf p^++\mathbf p^-}{2}\big)+\frac12\sum_{i=1}^n\alpha_i(p_i^+-p_i^-)$），而 $\frac{p_i^+-p_i^-}{2}=\frac{\Delta x_i}{2}\frac{V_{\mathbf j+\mathbf e_i}-2V_{\mathbf j}+V_{\mathbf j-\mathbf e_i}}{\Delta x_i^2}$，[式 (15.16)](#eq-dp-LF) 中的减号在移到右端后恰好提供了**正的二阶数值粘性** $+\tfrac12\alpha_i\Delta x_i\partial_{x_i}^2 V$，正是离散层面的消失粘性法！（配合满足 CFL 稳定步长条件 $\Delta\tau\,\sum_{i=1}^n\frac{\alpha_i}{\Delta x_i}\le 1$，即可证更新算子关于各网格点值单调不减；高精度实现则将一阶差商升级为五阶加权本质无振荡重构 WENO5 与三阶 TVD Runge–Kutta 时间步进，详见本卷 [第 32 章](32_Hamilton-Jacobi可达性分析与安全集计算.md)。）

数值解收敛于真黏性解的公理化判据由 Barles 与 Souganidis 于 1991 年确立：

<a id="thm-dp-barles"></a>

> [!WARNING]
> **定理 15.12：Barles–Souganidis 单调格式收敛定理**
>
> 设网格参数为 $\rho=(\Delta\tau,\Delta x)\to 0$，数值格式 $S^\rho(\mathbf z,V^\rho(\mathbf z),[V^\rho]_{\mathbf z})=0$ 同时满足以下三条性质 [Barles et al., 1991]：
>
> 1.  **单调性（Monotonicity）**：当周围邻点上的函数值增大（$[U]_{\mathbf z}\ge[W]_{\mathbf z}$）而中心点值固定时，$S^\rho(\mathbf z,r,[U]_{\mathbf z})\le S^\rho(\mathbf z,r,[W]_{\mathbf z})$（对显式时间推进即新时刻网格值关于旧时刻全体网格值单调不减）；
>
> 2.  **$L^\infty$ 稳定性（Stability）**：对一切小网格参数 $\rho>0$，数值解存在且一致有界 $\|V^\rho\|_\infty\le C$；
>
> 3.  **相容一致性（Consistency）**：对任意光滑测试函数 $\varphi\in C^\infty$，当 $\rho\to 0,\ \mathbf z_\rho\to\mathbf z,\ \xi\to 0$ 时，$S^\rho(\mathbf z_\rho,\varphi(\mathbf z_\rho)+\xi,[\varphi+\xi]_{\mathbf z_\rho})\to F(\mathbf z,\varphi(\mathbf z),D\varphi(\mathbf z))$。
>
> 若极限方程 $F=0$ 满足强比较原理，则当 $\rho\to 0$ 时，数值解 $V^\rho$ 在紧集上**局部一致收敛于唯一的黏性解** $V$！

[定理 15.12](#thm-dp-barles) 也一针见血地解释了为什么直接把深度神经网络代入 PDE 残差平方训练（物理信息神经网络 PINN）缺乏严格理论收敛保证：多层感知机不具备网格单调性条件，若不显式加入人工粘性 $\varepsilon\Delta V_{\boldsymbol\theta}$，优化器完全可能在折角处收敛到非黏性伪解。相比之下，直接离散 DPP [式 (15.12)](#eq-dp-dpp) 的**半拉格朗日格式**（Semi-Lagrangian，$V^n(\mathbf x_{\mathbf j})=\min_{\mathbf u}\{\Delta\tau\,L+I_{\Delta x}[V^{n-1}](\mathbf x_{\mathbf j}+\Delta\tau\,\mathbf f)\}$，其中线性/多线性插值 $I_{\Delta x}$ 权重全部非负）则天然满足单调性且不受 CFL 时间步长限制。

对于静态各向同性 Eikonal 方程 $\|\nabla V(\mathbf x)\|=c(\mathbf x)>0$，利用特征线沿距离单调递增的因果序，Sethian（1996）的**快速行进法**（Fast Marching Method） [Sethian, 1996] 用最小堆按值函数从小到大单遍推进，复杂度仅 $\mathcal O(M\log M)$（$M=N^n$ 为总网格点数）；Zhao（2005）的**快速扫描法**（Fast Sweeping Method） [Zhao, 2005] 用 Gauss–Seidel 交替象限扫描进一步降至 $\mathcal O(M)$。然而如 [表 15.10](#tab-dp-num-curse) 所示，任何依赖全空间笛卡尔网格的方法在状态维数 $n\ge 6$ 时都会撞上内存天花板。针对无状态依赖（仅含动量 $\mathbf p$）的初值问题 $\partial_\tau W+H(\nabla W)=0,\ W(\mathbf x,0)=g(\mathbf x)$：当 $H(\mathbf p)$ 凸、初值 $g$ 任意时，黏性解由经典的 **Hopf–Lax 公式**（Hopf 1965；Lax）给出：$W(\mathbf x,\tau)=\inf_{\mathbf y}\{g(\mathbf y)+\tau H^\ast((\mathbf x-\mathbf y)/\tau)\}$；而当 $g$ 凸、$H(\mathbf p)$ 允许非凸（如含对抗博弈项）时，Darbon 与 Osher（2016） [Darbon et al., 2016] 利用对偶的 **Hopf 公式** $W(\mathbf x,\tau)=(g^\ast+\tau H)^\ast(\mathbf x)$ 将单点求值转化为 $n$ 维凸优化，从而在无需空间网格的前提下求解百维级特定结构 HJ 方程。

<a id="tab-dp-num-curse"></a>

*表 15.10：笛卡尔网格 HJB 求解器的内存规模随状态维数 $n$ 的指数增长（每维取 $N=100$ 格，双精度浮点）*

| 状态空间维数 $n$ | 总网格节点数 $100^n$ | 单帧值函数内存占用 | 经典网格法可行性 |
|:---|:--:|:--:|:--:|
| $2$（如双积分器、单摆） | $10^4$ | $80\,\mathrm{KB}$ | 毫秒级实时完成 |
| $3$（如平面 Dubins 小车） | $10^6$ | $8\,\mathrm{MB}$ | 秒级完成 |
| $4$（如球摆、四维相对运动） | $10^8$ | $800\,\mathrm{MB}$ | 分钟级（GPU 秒级） |
| $5$ | $10^{10}$ | $80\,\mathrm{GB}$ | 需多卡/分布式内存集群 |
| $6$（如双车平面追逃相对状态） | $10^{12}$ | $8\,\mathrm{TB}$ | 网格法物理极限 |
| $\ge 7$（如多关节臂与全身动力学） | $\ge 10^{14}$ | $\ge 800\,\mathrm{TB}$ | 稠密笛卡尔网格不可行 |

<a id="sec-dp-rl-bridge"></a>
## 通向强化学习、随机控制与博弈可达性的理论接口
在本章收尾之际，我们用最精炼的脉络标明本章建立的 Bellman 与 HJB 理论如何直接生长出后续学习控制与安全验证的三大分支。

### 强化学习：无模型与函数近似下的采样 Bellman 残差最小化

强化学习（Reinforcement Learning, RL）并非独立于最优控制之外的另一门玄学，它的精确数学定义就是**在未知转移核 $P$、采用参数化函数近似且仅有交互采样数据 $(s,a,r,s')$ 约束下的近似动态规划**（从精确 DP 到深度 RL 逐层放宽的假设见 [表 15.11](#tab-dp-rl-chain)）。例如时序差分更新 $V(s)\leftarrow V(s)+\alpha\,[r+\gamma V(s')-V(s)]$ 中括号内的 **TD 误差** $\delta_{\mathrm{TD}}=r+\gamma V(s')-V(s)$，对下一状态取条件期望后恰好等于单步 Bellman 残差 $(\mathcal T^\pi V)(s)-V(s)$！在连续时间确定性系统中同样如此：Doya（2000） [Doya, 2000] 建立的连续时间时序差分与 Actor–Critic 框架，直接将折扣 HJB 方程 [式 (15.10)](#eq-dp-discount-hjb) 的瞬时残差 $\delta(t)=r(t)-\beta V_{\boldsymbol\theta}(\mathbf x(t))+\dot V_{\boldsymbol\theta}(\mathbf x(t))$ 作为连续 TD 误差驱动价值网络与值梯度贪心策略学习。当“函数近似 $+$ 自举更新 $+$ 离策略采样”三要素同时出现（Sutton & Barto [Sutton et al., 2018] 所称“致命三角”）时，压缩映射保证丧失，如何设计稳定收敛的现代深度强化学习算法将在《强化学习》卷全面展开。

<a id="tab-dp-rl-chain"></a>

*表 15.11：从精确动态规划到深度强化学习的演进阶梯*

| 算法层级 | 代表方法 | 可获得的先验信息 | 核心 Bellman 更新算子 |
|:---|:---|:---|:---|
| 精确表格型 DP | 值迭代 / 策略迭代 | 已知精确转移核 $P$ 与奖励 $R$ | $V\leftarrow\mathcal TV$（全状态精确期望） |
| 基于模型的 RL | Dyna / 模型树搜索 | 从交互数据在线拟合 $\hat P,\hat R$ | 在学习模型 $\hat P$ 上执行规划更新 |
| 表格型时序差分 | TD(0) | 模型未知，仅观测同策略轨迹样本 | $V(s)\leftarrow V(s)+\alpha[r+\gamma V(s')-V(s)]$ |
| 表格型离策略控制 | $Q$-learning | 模型未知，任意探索策略收集转移 | $Q(s,a)\leftarrow Q(s,a)+\alpha[r+\gamma\max_{a'}Q(s',a')-Q(s,a)]$ |
| 深度价值学习 | DQN / SAC / TD3 | 高维连续空间，神经网络函数近似 | 冻结目标网络 $\boldsymbol\theta^-$ 最小化均方 Bellman 残差 |

<a id="sec-dp-frontier"></a>
### 随机扩散 HJB、路径积分线性化与微分博弈可达集
- **随机受控扩散与二阶黏性解**：当连续系统受布朗运动驱动、服从 Itô 随机微分方程 $\mathrm d\mathbf x_s=\mathbf f(\mathbf x_s,\mathbf u_s)\,\mathrm ds+\boldsymbol\sigma(\mathbf x_s,\mathbf u_s)\,\mathrm d\mathbf W_s$ 时，由 Itô 公式二阶修正项 $(\mathrm d\mathbf W_s)(\mathrm d\mathbf W_s)^\top=\mathbf I\,\mathrm ds$，连续 DPP 导出二阶退化椭圆抛物型 **随机 HJB 方程** [Fleming et al., 2006]：

  $$
  V_t+\min_{\mathbf u\in U}\left\{L(\mathbf x,\mathbf u)+\nabla_{\mathbf x}V^\top\mathbf f(\mathbf x,\mathbf u)+\frac12\operatorname{tr}\!\big(\boldsymbol\sigma\boldsymbol\sigma^\top\nabla_{\mathbf x}^2 V\big)\right\}=0,
  $$

  其非光滑弱解由 Crandall–Ishii–Lions 二阶半射流（semijets）黏性解理论唯一刻画（注：若物理系统原以 Stratonovich 随机积分建模，动态规划原理并未失效，只需先利用 Wong–Zakai 漂移修正项将其等价转换为标准 Itô 微分方程即可直接套用上式）。

- **Kappen 指数变换与路径积分控制**：在控制仿射随机系统中，若运行代价关于控制为二次型 $\tfrac12\mathbf u^\top\mathbf R\mathbf u$，且噪声扩散协方差与控制权重逆矩阵成正比（$\boldsymbol\sigma\boldsymbol\sigma^\top=\lambda\mathbf B\mathbf R^{-1}\mathbf B^\top$），Kappen（2005） [Kappen, 2005; Kappen, 2005] 发现对数—指数变换 $\Psi(\mathbf x,t)=\exp(-V(\mathbf x,t)/\lambda)$ 能使二次梯度项 $(\nabla V^\top\mathbf B)\mathbf R^{-1}(\mathbf B^\top\nabla V)$ 与二阶拉普拉斯项奇迹般地**精确对消**，把强非线性 HJB 方程转化为关于 $\Psi$ 的**线性**偏微分方程，进而由 Feynman–Kac 公式直接写成无控前向轨迹的蒙特卡洛路径积分期望——这一结果构成了《运动规划与决策》卷模型预测路径积分控制（MPPI）的数学基石。

- **零和微分博弈与 Hamilton–Jacobi 可达性**：当系统同时受控于控制输入 $\mathbf u\in U$ 与有界对抗扰动 $\mathbf d\in D$ 时，单智能体 $\min_{\mathbf u}$ 升级为极小极大鞍点算子，HJB 方程推广为 **Hamilton–Jacobi–Isaacs（HJI）方程**。以状态安全边界距离函数作为终端条件求解含时间截断的 HJI 变分不等式（Mitchell, Bayen & Tomlin 2005 [Mitchell et al., 2005]；高维神经逼近如 DeepReach [Bansal et al., 2021]），其值函数零子水平集即精确刻画出无论控制器怎样努力都难免撞障的**后向可达管道（BRT）**——这一安全验证核心工具将在本卷最后一章（[第 32 章](32_Hamilton-Jacobi可达性分析与安全集计算.md)）及《运动规划与决策》卷的微分博弈章完整展开。

## 本章总结与延伸阅读

本章沿着“场级全局闭环”主线完成了两座理论基石的搭建：在离散时间侧，以代价可加性与马尔可夫性推出 Bellman 最优性原理，借 $\min$ 算子的非扩张性建立 $\gamma$-压缩不动点，统一刻画了值迭代（一阶线性收敛）与策略迭代（等价于半光滑 Newton 法，局部二次收敛且具强多项式步数界）以及高维网格的维数灾难；在连续时间侧，通过连续动态规划原理导出终值 HJB 方程、光滑验证定理与“协态等于值函数梯度、PMP 即 HJB 特征线”的精确对偶，并针对特征线交汇造成的普遍不可微折角，建立了适定算子 $-V_t-\mathcal H(\mathbf x,\nabla_{\mathbf x}V)=0$ 下的 Crandall–Lions 黏性解、变量翻倍比较原理与 Barles–Souganidis 单调格式收敛保证。下一章（[第 16 章](16_LQR、LQG与Riccati方程深度解析.md)）将回到两条主线完全重合的线性二次高斯世界，把代数 Riccati 方程的存在唯一性、稳定裕度、Kalman 滤波与分离原理做深做透。

**精选延伸阅读。** 离散动态规划、MDP 与近似动态规划的标准参考书是 Bertsekas, *Dynamic Programming and Optimal Control* [Bertsekas, 2017] 与 Puterman, *Markov Decision Processes* [Puterman, 1994]；强化学习与函数近似视角见 Sutton & Barto [Sutton et al., 2018]、Powell [Powell, 2011] 与 Munos & Szepesvári [Munos, 2008]。连续时间 HJB 与黏性解的权威专著是 Bardi & Capuzzo-Dolcetta, *Optimal Control and Viscosity Solutions of Hamilton–Jacobi–Bellman Equations* [Bardi et al., 1997] 与 Fleming & Soner, *Controlled Markov Processes and Viscosity Solutions* [Fleming et al., 2006]；二阶比较原理综述见 Crandall, Ishii & Lions [Crandall et al., 1992]，数值格式收敛性见 Barles & Souganidis [Barles et al., 1991]，机器人欠驱动动态规划实例见 Tedrake, *Underactuated Robotics* [Tedrake, 2023]。
