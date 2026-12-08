<a id="ch-mpc-numerical"></a>
# 第 30 章　数值最优控制、显式 MPC 与工程实现

> 所属卷：[《控制理论》](README.md) · 模型预测控制

从[第 22 章](22_预测控制思想与滚动优化原理.md)起，第五部的每一章都隐含着同一个硬性工程前提：在每个采样时刻到达之后、下一个控制指令必须发出之前，有一台数值求解器能够把当拍的受约束最优化问题可靠地解出来。前面各章建立的约束满足、递归可行性与渐近稳定性定理，一旦遇到在线求解超时或迭代发散，便会当场失去支点。本章将这位幕后主角推到台前，系统回答预测控制落地的四个核心计算问题：同一个多步优化问题应当写成稠密形式还是稀疏形式、线性二次规划（QP）的三类快速求解器各自如何运作、连续时间非线性最优控制如何离散转录并在单拍内用实时迭代（RTI）高速跟踪求解，以及何时能够通过多参数规划把在线求解彻底转移到离线查表。

进入算法细节之前，先确立一条贯穿本章的**四层误差观** [Rawlings et al., 2020]：实际部署的预测控制始终叠加着机理建模误差、有限预测时域截断误差、连续动力学数值离散误差以及最优化迭代截断误差。既然前三重误差客观存在，强求第四层数值迭代在每一拍都收敛到双精度浮点极限既不现实也无必要——只要数值残差被压低到前三重误差量级以下，闭环控制品质便不再改善。因此，在线数值最优控制的真正准则是**在采样周期硬预算内换取够用且可靠的精度**。正是这一认识，让算子分裂法（ADMM）与每拍仅做一步线性化求解的实时迭代（RTI）成为现代高速机电与机器人预测控制的支柱：例如采样周期仅 $1\,\mathrm{ms}$、预测窗口 $20$ 拍的汽车电子节气门受约束 MPC，在嵌入式片上系统上单拍求解仅需约 $0.34\,\mathrm{ms}$ [陈虹, 2013]。

<a id="sec-mpcnum-budget"></a>
## 在线计算预算、四层误差与凸性分水岭
我们将[第 25 章](25_约束预测控制与在线二次规划.md)与[第 27 章](27_非线性模型预测控制.md)每拍在线求解的问题统一写成数值最优控制文献的标准形式：给定当前采样参数 $\mathbf{x}(k)\in\mathbb{R}^{n}$，求轨迹对 $\mathbf{X}=(\mathbf{x}_0,\dots,\mathbf{x}_N)$ 与 $\mathbf{U}=(\mathbf{u}_0,\dots,\mathbf{u}_{N-1})$：

<a id="eq-mpcnum-ocp"></a>

$$
\begin{aligned}
        \min_{\mathbf{X},\,\mathbf{U}}\quad
        & \sum_{i=0}^{N-1}\ell\bigl(\mathbf{x}_i,\mathbf{u}_i\bigr)+V_f(\mathbf{x}_N)\\
        \text{s.t.}\quad
        & \mathbf{x}_0=\mathbf{x}(k),\qquad
          \mathbf{x}_{i+1}=\mathbf{f}(\mathbf{x}_i,\mathbf{u}_i),\quad i=0,\dots,N-1,\\
        & (\mathbf{x}_i,\mathbf{u}_i)\in\mathcal{Z},\quad i=0,\dots,N-1,\qquad
          \mathbf{x}_N\in\mathcal{X}_f .
    \end{aligned} \tag{30.1}
$$

这里做两处记号对齐：第一，站在单拍求解器的视角，窗口内的阶段索引直接记为下标 $i=0,\dots,N$，而实测状态 $\mathbf{x}(k)$ 仅作为右端参数嵌入初值等式 $\mathbf{x}_0=\mathbf{x}(k)$——把 $\mathbf{x}(k)$ 视为连续滑动的参数，是后文灵敏度切向预测器、实时迭代与多参数显式规划的共同出发点；第二，本章默认控制时域等于预测时域（满自由度情形），并顺应数值优化文献将窗口步数记为 $N$（即前几章的 $P$；$M<P$ 的输入分块压缩在[第 30.5.1 节](#sec-mpcnum-warmstart)、[第 30.7.2 节](#sec-mpcnum-pipeline)讨论）。

决定问题[式 (30.1)](#eq-mpcnum-ocp)数值难度的第一道分水岭并非变量维数，而是 Rockafellar 指出的优化根本分界——**凸性与非凸性** [Rawlings et al., 2020]。在凸优化问题（可行集为凸集、目标函数为凸函数）中，任何局部极小点必然是全局极小点，一阶 KKT 条件既是必要条件也是充分条件，多项式时间算法能给出确定的收敛保障；而在非凸优化问题中，求解器一般只能收敛到初值吸引域内的某个局部驻点。落到式[式 (30.1)](#eq-mpcnum-ocp)上，阶段代价 $\ell$、终端惩罚 $V_f$ 与集合 $\mathcal{Z},\mathcal{X}_f$ 都由设计者主动选取为凸二次型与凸多面体，唯一无法任选的是动力学等式约束 $\mathbf{x}_{i+1}-\mathbf{f}(\mathbf{x}_i,\mathbf{u}_i)=\mathbf{0}$：当 $\mathbf{f}$ 为仿射映射时，等式约束定义仿射子空间（凸集），在线问题化为凸二次规划（QP）；一旦 $\mathbf{f}$ 非线性，等式解集弯曲成非凸流形，在线问题便落入非凸非线性规划（NLP）。

我们可以用一个单步标量例子直观看到弯曲动力学等式如何凭空造出多个局部谷底 [Rawlings et al., 2020]：取二次非线性映射 $f(x,u)=x+u-2u^{2}$、初值 $x_0=1$、时域 $N=1$、纯凸平方和代价 $x_0^{2}+u_0^{2}+10x_1^{2}$ 与输入限幅 $|u_0|\le 1$。将状态等式代入消元后，关于标量决策变量 $u=u_0$ 的约化目标函数是一个四次多项式：

$$
\psi(u)=1+u^{2}+10\bigl(1+u-2u^{2}\bigr)^{2}
    =11+20u-29u^{2}-40u^{3}+40u^{4},
$$

它在 $[-1,1]$ 内呈现出*两个严格分离的局部极小值*（分别位于 $u\approx -0.49$，$\psi\approx1.25$；与 $u\approx 0.99$，$\psi\approx1.99$；仅前者为全局极小）。代价中的每一项原本都是严格凸的平方项，仅仅因为代入了一条二次状态转移方程，目标地形就分裂出局部陷阱——这直接解释了为何在非线性 MPC 中热启动初值与轨迹跟踪如此关键。

<a id="sec-mpcnum-structure"></a>
## 二次规划的凝聚稠密形式与稀疏带状形式
我们先在凸二次规划一侧考察问题结构。即便对同一个线性时不变（或线性时变）MPC 问题，在送入求解器之前也有两种截然不同的代数建模方式，它们决定了线性代数内核复杂度对窗口长度 $N$ 是呈三次方增长还是呈线性增长。

<a id="sec-mpcnum-condensing"></a>
### 凝聚法：消去状态的稠密二次规划
第一种方式沿用[第 24 章](24_状态空间模型预测控制与无约束调节.md)、[第 25 章](25_约束预测控制与在线二次规划.md)的批量展开思路：利用状态转移递推将窗口内全部状态表示为初值 $\mathbf{x}(k)$ 与控制堆叠向量 $\mathbf{z}=\operatorname{col}(\mathbf{u}_0,\dots,\mathbf{u}_{N-1})\in\mathbb{R}^{Nm}$ 的显式仿射函数 $\mathbf{X}=\mathcal{A}\mathbf{x}(k)+\mathcal{B}\mathbf{z}$，代入目标与不等式约束彻底消去中间状态变量。这一消元过程在数值最优控制中称为**凝聚法**（condensing） [Rawlings et al., 2020]。

凝聚法的突出优势在于决策变量维数压缩至 $Nm$，与状态维数 $n$ 完全脱钩——当被控对象状态高达数十维而输入通道很少、预测窗口较短时，凝聚后的问题规模极小。其代价则是**稀疏性彻底丧失**：由于下三角分块预测矩阵 $\mathcal{B}$ 的第 $(i,j)$ 块为 $\mathbf{A}^{i-1-j}\mathbf{B}$，早期输入会影响后续每一拍状态，导致凝聚 Hessian 矩阵 $\mathbf{H}=\mathcal{B}^{\top}\mathcal{Q}\mathcal{B}+\mathcal{R}$ 成为完全填满的稠密对称正定矩阵。对其执行一次稠密 Cholesky 分解需要约 $\tfrac{1}{3}(Nm)^{3}$ 次浮点运算，组装 $\mathbf{H}$ 本身也需 $O(N^{2}nm^{2}+N^{3}nm^{2})$ 量级开销——一旦预测时域 $N$ 拉长，$O(N^{3})$ 的三次方增长墙便迅速显现。

<a id="sec-mpcnum-sparse"></a>
### 稀疏法：保留状态的块带状 KKT 与 Riccati 递推
第二种方式反其道而行之：**完全保留全部中间状态 $\mathbf{x}_0,\dots,\mathbf{x}_N$ 作为决策变量**，让分段状态转移方程原样留在等式约束中。考虑带交叉权重与仿射偏置的一般线性时变等式约束子问题（这同时也是[第 30.4.3 节](#sec-mpcnum-sqp)每次 SQP 迭代的核心子问题）：

$$
\begin{aligned}
    \min_{\mathbf{X},\,\mathbf{U}}\quad & \sum_{i=0}^{N-1}\left(\frac{1}{2}\begin{bmatrix}\mathbf{x}_i\\\mathbf{u}_i\end{bmatrix}^{\top}\begin{bmatrix}\mathbf{Q}_i & \mathbf{S}_i^{\top}\\\mathbf{S}_i & \mathbf{R}_i\end{bmatrix}\begin{bmatrix}\mathbf{x}_i\\\mathbf{u}_i\end{bmatrix}+\begin{bmatrix}\mathbf{q}_i\\\mathbf{r}_i\end{bmatrix}^{\top}\begin{bmatrix}\mathbf{x}_i\\\mathbf{u}_i\end{bmatrix}\right)+\frac{1}{2}\mathbf{x}_N^{\top}\mathbf{P}_f\mathbf{x}_N+\mathbf{q}_N^{\top}\mathbf{x}_N\\
    \text{s.t.}\quad & \mathbf{x}(k)-\mathbf{x}_0=\mathbf{0}\quad(\text{乘子 }\boldsymbol{\lambda}_0),\qquad
    \mathbf{A}_i\mathbf{x}_i+\mathbf{B}_i\mathbf{u}_i+\mathbf{c}_i-\mathbf{x}_{i+1}=\mathbf{0}\quad(\text{乘子 }\boldsymbol{\lambda}_{i+1},\ i=0,\dots,N-1).
\end{aligned}
$$

虽然原始与对偶总变量数增加到了 $(N+1)n+Nm+(N+1)n=N(2n+m)+2n$，但由于拉格朗日函数具有相邻阶段**部分可分性**（每条动力学等式仅耦合第 $i$ 拍与第 $i+1$ 拍），将变量按时间交错顺序 $(\boldsymbol{\lambda}_0,\mathbf{x}_0,\mathbf{u}_0,\boldsymbol{\lambda}_1,\dots,\boldsymbol{\lambda}_N,\mathbf{x}_N)$ 排列后，整个 KKT 系数矩阵呈现出规整的对称**分块带状稀疏结构**（见图 [图 30.1](#fig-mpcnum-sparsity) 右图），半带宽仅约为 $2n+m$，通用带状 $\mathrm{LDL}^{\top}$ 分解的计算复杂度立刻关于窗口长度降为线性的 $O\bigl(N(n+m)^{3}\bigr)$！

更进一步，利用最优控制特有的因果链结构，我们还可以用专门定制的**结构化 Riccati 矩阵—向量递推**精确消元该分块带状 KKT 系统，比通用带状分解再节省约三分之二的运算量 [Rawlings et al., 2020]：

1.  *后向矩阵与伴随向量递推*：置终端初值 $\boldsymbol{\Pi}_N=\mathbf{P}_f,\ \boldsymbol{\pi}_N=\mathbf{q}_N$，对 $i=N-1,\dots,0$ 令 $\mathbf{M}_i\coloneqq\mathbf{R}_i+\mathbf{B}_i^{\top}\boldsymbol{\Pi}_{i+1}\mathbf{B}_i\succ\mathbf{0}$，依次计算负反馈增益矩阵 $\mathbf{K}_i$、前馈偏移向量 $\mathbf{k}_i$ 及余代价二次/一次项 $(\boldsymbol{\Pi}_i,\boldsymbol{\pi}_i)$：

    <a id="eq-mpcnum-riccati"></a>

    $$
    \boldsymbol{\Pi}_i
            =\mathbf{Q}_i+\mathbf{A}_i^{\top}\boldsymbol{\Pi}_{i+1}\mathbf{A}_i
             -\bigl(\mathbf{S}_i^{\top}+\mathbf{A}_i^{\top}\boldsymbol{\Pi}_{i+1}\mathbf{B}_i\bigr)
              \mathbf{M}_i^{-1}
              \bigl(\mathbf{S}_i+\mathbf{B}_i^{\top}\boldsymbol{\Pi}_{i+1}\mathbf{A}_i\bigr), \tag{30.2}
    $$

    <a id="eq-mpcnum-riccati-gain"></a>

    $$
    \mathbf{u}_i=-\mathbf{K}_i \mathbf{x}_i-\mathbf{k}_i,\qquad
            \mathbf{K}_i=\mathbf{M}_i^{-1}\bigl(\mathbf{S}_i+\mathbf{B}_i^{\top}\boldsymbol{\Pi}_{i+1}\mathbf{A}_i\bigr),\quad
            \mathbf{k}_i=\mathbf{M}_i^{-1}\Bigl(\mathbf{r}_i+\mathbf{B}_i^{\top}\bigl(\boldsymbol{\Pi}_{i+1}\mathbf{c}_i+\boldsymbol{\pi}_{i+1}\bigr)\Bigr), \tag{30.3}
    $$

    $$
    \boldsymbol{\pi}_i=\mathbf{q}_i+\mathbf{A}_i^{\top}\bigl(\boldsymbol{\Pi}_{i+1}\mathbf{c}_i+\boldsymbol{\pi}_{i+1}\bigr)-\mathbf{K}_i^{\top}\mathbf{M}_i\mathbf{k}_i;
    $$

2.  *前向状态、控制与乘子恢复*：从 $\mathbf{x}_0=\mathbf{x}(k)$ 出发，对 $i=0,\dots,N-1$ 顺序计算 $\mathbf{u}_i=-\mathbf{K}_i\mathbf{x}_i-\mathbf{k}_i$ 与 $\mathbf{x}_{i+1}=\mathbf{A}_i\mathbf{x}_i+\mathbf{B}_i\mathbf{u}_i+\mathbf{c}_i$，同时对一切 $i=0,\dots,N$ 由 $\boldsymbol{\lambda}_i=\boldsymbol{\Pi}_i\mathbf{x}_i+\boldsymbol{\pi}_i$ 直接读出全部拉格朗日等式乘子。

整趟后向—前向扫掠仅需约 $N\bigl(\tfrac{7}{3}n^{3}+4n^{2}m+2nm^{2}+\tfrac{1}{3}m^{3}\bigr)$ 次浮点运算，严格正比于时域长度 $N$。

<a id="fig-mpcnum-sparsity"></a>

![图 30.1](assets/fig_mpcnum_sparsity.svg)

*图 30.1：同一个线性预测控制 QP 的两种矩阵形态（精确对应 $N=3,\ n=2,\ m=1$）。左图为消去中间状态后的凝聚稠密 Hessian（阶数 $Nm=3$，全部元素耦合非零）；右图为保留状态与协态乘子后的稀疏 KKT 矩阵（阶数 $N(2n+m)+2n=19$，呈现严整的分块带状非零分布与乘子零对角块），使分解复杂度从 $O(N^{3})$ 降至 $O(N)$。*

<a id="sec-mpcnum-tradeoff"></a>
### 计算复杂度对比与结构选型
将具体维数代入上述浮点运算公式即可看清凝聚与稀疏的选型交界点。以典型的十二维刚体机器人状态（$n=12,\ m=3$）为例：当预测窗口很短（$N=5$）时，凝聚法组装加稠密 Cholesky 分解仅需约 $6\times 10^{3}$ 次运算，而稀疏 Riccati 递推需约 $3\times 10^{4}$ 次运算，凝聚法快约 $5$ 倍；一旦预测窗口拉长到 $N=50$，凝聚法暴涨至约 $6\times 10^{6}$ 次运算，而稀疏 Riccati 仅线性增加到约 $3\times 10^{5}$ 次运算，稀疏法反超近 $20$ 倍！令两式相等，交叉分界点约在 $N\approx 11$（$n\gg m$ 时约为 $\sqrt{7}\,n/m$）。工程上还常采用折中的**部分凝聚**（partial condensing），即将长度为 $N$ 的窗口切分为若干中等长度子块，块内消去状态、块间保持带状稀疏以完美契合现代 CPU 缓存向量化指令 [Frison et al., 2020]。此外，当被控对象含有开环不稳定模态时，凝聚法还会令 Hessian 条件数随 $N$ 指数恶化，其机理将在[第 30.4.2 节](#sec-mpcnum-shooting)揭示。

<a id="sec-mpcnum-qpsolvers"></a>
## 在线二次规划求解算法
选定稠密或稀疏结构后，在线求解受不等式约束的凸二次规划 $\min_{\mathbf{z}}\ \tfrac{1}{2}\mathbf{z}^{\top}\mathbf{H}\mathbf{z}+\mathbf{q}^{\top}\mathbf{z}\ \text{s.t.}\ \mathbf{G}\mathbf{z}\le\mathbf{h}(k)$（$\mathbf{H}\succ\mathbf{0}$）主要依托三大算法流派。继[第 25 章](25_约束预测控制与在线二次规划.md)介绍原始有效集法之后，本节剖析在实时与嵌入式 MPC 中更具代表性的对偶有效集法、原始—对偶内点法以及交替方向乘子法（ADMM）。

<a id="sec-mpcnum-dualas"></a>
### 对偶有效集法
原始有效集法必须从一个满足全部不等式约束的初始可行点起步，而在受扰滚动运行中专门求解辅助线性规划寻找初始可行点，往往要耗费整次 QP 求解 $1/3\sim 1/2$ 的宝贵时间 [陈虹, 2013]。**对偶有效集法**（以 Goldfarb–Idnani 算法为代表）巧妙绕开了可行点搜索：它直接从*全局无约束极小点* $\mathbf{z}^{(0)}=-\mathbf{H}^{-1}\mathbf{q}$ 出发——若该点恰好满足 $\mathbf{G}\mathbf{z}^{(0)}\le\mathbf{h}(k)$，算法一步终止；否则此时所有不等式拉格朗日乘子均为零（天然满足对偶可行性 $\boldsymbol{\mu}\ge\mathbf{0}$），算法在每一轮挑出当前违约最严重的一条约束并入工作集，在保持乘子非负的前提下沿对偶上升方向将迭代点推向该约束超平面（途中若有旧约束乘子触零则将其剔除），直至全部原始不等式得到满足。由于在定常凝聚 MPC 中 $\mathbf{H}$ 的 Cholesky 分解可离线一次性备妥，在线仅做小规模 QR 增删更新，且正常调节工况下激活约束极少，对偶有效集法在中小规模问题上速度极快：在 $150\,\mathrm{MHz}$ 嵌入式处理器求解 $P=20,M=2$ 的节气门 QP 时，单拍耗时仅 $0.342\,\mathrm{ms}$，较同平台通用内点法快近 $6$ 倍 [陈虹, 2013]。

<a id="sec-mpcnum-ipm"></a>
### 原始—对偶内点法
有效集法在约束众多时面临工作集组合搜索步数难以预估的短板。**原始—对偶内点法**（Interior-Point Method, IPM）则从光滑化 KKT 互补松弛条件入手：引入松弛向量 $\mathbf{s}=\mathbf{h}(k)-\mathbf{G}\mathbf{z}>\mathbf{0}$ 与对数障碍罚项 $-\tau\sum_{i}\ln s_i\ (\tau>0)$，把原本位于非光滑坐标轴折线上的互补条件 $s_i\ge 0,\ \mu_i\ge 0,\ \mu_i s_i=0$ 磨圆为光滑双曲线方程：

<a id="eq-mpcnum-barrier-kkt"></a>

$$
\mu_i\,s_i=\tau,\qquad i=1,\dots,n_{\mathrm{ineq}}. \tag{30.4}
$$

随着障碍参数 $\tau\to 0^{+}$，光滑方程组的解描绘出穿过可行域严格内部的**中心路径**并收敛至真最优解。

<a id="ex-mpcnum-barrier"></a>

> [!TIP]
> **例 30.1：一维障碍中心路径的解析追踪**
>
> 考察极简约束问题 $\min_z\ \tfrac{1}{2}z^{2}\ \text{s.t.}\ z\ge 1$（最优解显然为 $z^{*}=1$，拉格朗日乘子 $\mu^{*}=1$）。对数障碍子问题为 $\min_{z>1}\ \tfrac{1}{2}z^{2}-\tau\ln(z-1)$，一阶驻点条件 $z-\frac{\tau}{z-1}=0$ 解得中心路径解析式与对应乘子估计：
>
>
> $$
> z(\tau)=\frac{1+\sqrt{1+4\tau}}{2},
>     \qquad
>     \mu(\tau)=\frac{\tau}{z(\tau)-1}.
> $$
>
>
> 依次取 $\tau=2\to 0.5\to 0.02$，路径点从腹地 $z=2$ 经 $1.366$ 平滑逼近边界 $1.0196$，乘子估计同步逼近 $\mu(0.02)\approx 1.0196\to 1$。

高维原始—对偶内点法在每次迭代中对线性化后的光滑 KKT 系统执行一步带步长截断的牛顿方向求解（如 Mehrotra 预测—校正步），并自适应缩减 $\tau$。其最大长处是**迭代步数几乎与问题维数无关**（无论十个变量还是上万个变量，通常 $10\sim 20$ 步即可收敛到高精度），且松弛对角正则项完全不破坏[第 30.2.2 节](#sec-mpcnum-sparse)的分块带状稀疏结构，因此每一内点步都可直接调用 $O(N)$ 结构化 Riccati 分解器（如开源求解器 HPIPM [Frison et al., 2020]）；其短板则是中心路径要求初值远离活跃边界，难以像有效集法那样直接利用上一拍边界解实现一两步热启动跳出。

<a id="sec-mpcnum-admm"></a>
### 交替方向乘子法（ADMM）与 OSQP
面对微控制器等算力与内存严苛受限的嵌入式平台，结合本章开篇“中等精度已足够支撑闭环控制”的四层误差观，近十年来以开源求解器 **OSQP** [Stellato et al., 2020] 为代表的**交替方向乘子法**（Alternating Direction Method of Multipliers, ADMM）异军突起。

对标准凸二次规划 $\min_{\mathbf{z}}\ \tfrac{1}{2}\mathbf{z}^{\top}\mathbf{H}\mathbf{z}+\mathbf{q}^{\top}\mathbf{z}\ \text{s.t.}\ \mathbf{G}\mathbf{z}\le\mathbf{h}(k)$，ADMM 引入辅助分裂变量 $\boldsymbol{\zeta}\in\mathbb{R}^{n_{\mathrm{ineq}}}$，将问题等价拆写为“光滑二次目标 $+$ 等式耦合 $\mathbf{G}\mathbf{z}=\boldsymbol{\zeta}$ $+$ 简单半空间指示约束 $\boldsymbol{\zeta}\in\mathcal{C}\coloneqq\{\boldsymbol{\zeta}:\boldsymbol{\zeta}\le\mathbf{h}(k)\}$（双边箱约束 $\mathbf{l}(k)\le\mathbf{G}\mathbf{z}\le\mathbf{u}(k)$ 同理）”。赋予分裂等式 $\mathbf{G}\mathbf{z}-\boldsymbol{\zeta}=\mathbf{0}$ 拉格朗日对偶乘子 $\mathbf{y}\in\mathbb{R}^{n_{\mathrm{ineq}}}$、二次增广罚参数 $\rho>0$ 以及原变量近端正则系数 $\sigma>0$（如 $\sigma=10^{-6}$），OSQP 的每一轮迭代 $j\to j+1$ 由以下完全显式的三个步骤组成 [Stellato et al., 2020]：

1.  **准定线性方程组代回步**：求解对称准定（quasi-definite，左上块正定、右下块负定故永不奇异）线性系统以更新原变量（不带超松弛 $\alpha=1$ 时直接取 $\mathbf{z}^{j+1}=\tilde{\mathbf{z}}^{j+1}$；一般可加超松弛 $\alpha\in(1,2)$）：

    <a id="eq-mpcnum-admm"></a>

    $$
    \underbrace{\begin{bmatrix} \mathbf{H}+\sigma \mathbf{I} & \mathbf{G}^{\top}\\ \mathbf{G} & -\rho^{-1}\mathbf{I} \end{bmatrix}}_{\mathcal{K}}
            \begin{bmatrix} \tilde{\mathbf{z}}^{j+1}\\ \boldsymbol{\nu}^{j+1} \end{bmatrix}
            =
            \begin{bmatrix} \sigma\mathbf{z}^{j}-\mathbf{q}\\ \boldsymbol{\zeta}^{j}-\rho^{-1}\mathbf{y}^{j} \end{bmatrix}; \tag{30.5}
    $$

2.  **辅助变量欧氏投影（逐分量裁剪）步**：将带对偶偏移的中间向量 $\mathbf{v}^{j+1}\coloneqq\mathbf{G}\mathbf{z}^{j+1}+\rho^{-1}\mathbf{y}^{j}$ 逐分量投影裁剪至可行半空间 $\mathcal{C}$：

    $$
    \boldsymbol{\zeta}^{j+1}=\Pi_{\mathcal{C}}\bigl(\mathbf{G}\mathbf{z}^{j+1}+\rho^{-1}\mathbf{y}^{j}\bigr)
            =\min\bigl(\mathbf{G}\mathbf{z}^{j+1}+\rho^{-1}\mathbf{y}^{j},\;\mathbf{h}(k)\bigr)
    $$

    （若为双边约束 $\mathbf{l}(k)\le\boldsymbol{\zeta}\le\mathbf{u}(k)$，则替换为逐分量夹紧 $\operatorname{clip}(\mathbf{v}^{j+1},\mathbf{l}(k),\mathbf{u}(k))$）；

3.  **拉格朗日对偶乘子更新步**：沿**原始分裂残差** $\mathbf{G}\mathbf{z}^{j+1}-\boldsymbol{\zeta}^{j+1}$ 做对偶梯度上升：

    $$
    \mathbf{y}^{j+1}=\mathbf{y}^{j}+\rho\bigl(\mathbf{G}\mathbf{z}^{j+1}-\boldsymbol{\zeta}^{j+1}\bigr).
    $$

实现上述第 2、3 步时务必核准正负号与项数：注意到 $\rho\bigl(\mathbf{v}^{j+1}-\boldsymbol{\zeta}^{j+1}\bigr)=\rho\bigl(\mathbf{G}\mathbf{z}^{j+1}+\rho^{-1}\mathbf{y}^{j}-\boldsymbol{\zeta}^{j+1}\bigr)=\mathbf{y}^{j}+\rho\bigl(\mathbf{G}\mathbf{z}^{j+1}-\boldsymbol{\zeta}^{j+1}\bigr)$ **本身就已经等于更新后的新乘子 $\mathbf{y}^{j+1}$**（当第 $i$ 条约束未激活时 $\zeta_i^{j+1}=v_i^{j+1}$，新乘子一步精确归零 $y_i^{j+1}=0$；当约束激活时 $v_i^{j+1}>h_i(k)=\zeta_i^{j+1}$，自动给出满足互补条件的正乘子 $y_i^{j+1}>0$），切不可误把裁剪前后之差 $\rho(\mathbf{v}^{j+1}-\boldsymbol{\zeta}^{j+1})$ 再作为增量叠加到旧乘子 $\mathbf{y}^{j}$ 上，否则每步多加一倍 $\mathbf{y}^{j}$ 会导致乘子按 $2^{j}$ 指数发散！

OSQP 最受嵌入式实时控制青睐的架构优势集中在系数矩阵 $\mathcal{K}$ 上：只要固定罚参数 $\rho$，准定矩阵 $\mathcal{K}$ 既不随迭代步 $j$ 改变，也不随采样时刻状态参数 $\mathbf{x}(k)$ 改变（定常 MPC 中 $\mathbf{H},\mathbf{G}$ 恒定）。因此**在固定 $\rho$ 模式下，只需离线或首拍做一次稀疏 $\mathrm{LDL}^{\top}$ 分解，在线每一轮迭代仅剩前代回代、逐分量取小与向量乘加——全程零矩阵重分解、零浮点除法、零复杂分支**，且上一拍的 $(\mathbf{z}^{*},\boldsymbol{\zeta}^{*},\mathbf{y}^{*})$ 可无缝热启动下一拍。在实际工业级实现中，为加速病态问题的一阶收敛，OSQP 还配有根据原始/对偶残差比值自适应缩放 $\rho$ 的机制：仅当两残差失衡超过较大阈值（如 $5$ 倍）时才触发一次 $\rho$ 更新并重做数值 $\mathrm{LDL}^{\top}$ 分解（稀疏消元树符号结构仍固定不变），在运行全程中极少触发 [Stellato et al., 2020]。

<a id="sec-mpcnum-solver-choice"></a>
### 三类二次规划求解器对比
表 [表 30.1](#tab-mpcnum-solvers) 汇总了三类 QP 求解器的数值特性与适用定位。无论选用哪一派算法，其底层最核心的耗时操作都是求解线性系统，因此**根据时域长短选定凝聚或稀疏表示先于求解器选型**。

<a id="tab-mpcnum-solvers"></a>

*表 30.1：三类在线二次规划求解器的核心特性与选型对照*

| **比较维度** | **有效集法（原始/对偶）** | **原始—对偶内点法** | **算子分裂法 ADMM（OSQP）** |
|:---|:--:|:--:|:--:|
| 单步核心开销 | 活动集小矩阵 QR 更新 | 全尺寸/带状 KKT 重分解 | 固定准定矩阵三角代回 $+$ 裁剪 |
| 典型迭代步数 | 随活动集跳变，少则数步 | 约 $10\sim 20$ 步（对规模不敏感） | 数十至上百步（中等精度） |
| 跨采样拍热启动 | 极佳（对偶版免可行初值） | 受限于中心路径内点要求 | 原生支持原—对偶热启动 |
| 收敛精度特性 | 有限步达机器精度 | 二次/超线性达高精度 | 一阶线性收敛，长于中等精度 |
| 优势应用场景 | 中小规模稠密问题、高速连拍 | 长时域多状态稀疏大规模问题 | 嵌入式定内存硬件、代码极简部署 |

<a id="sec-mpcnum-direct"></a>
## 非线性 MPC 的数值化：直接法与 SQP
跨越凸性分水岭进入连续时间非线性最优控制问题（动力学 $\dot{\mathbf{x}}=\mathbf{f}_{\mathrm{c}}(\mathbf{x},\mathbf{u})$），无穷维变分问题的数值求解共有三大途径 [Rawlings et al., 2020]：动态规划 HJB 偏微分方程网格求解受困于维数灾难（$n\ge 5$ 即难以承受）；基于极小值原理的间接法（“先求变分最优条件、再离散求解两点边值问题”，[第 14 章](14_变分法深化与庞特里亚金极大值原理.md)）对协态初值极度敏感且难以处理状态不等式路径约束；现代非线性 MPC 实践的主流则是**直接法**（“先将微分方程离散转录为有限维 NLP，再交由数值优化器求解”）。

<a id="sec-mpcnum-integration"></a>
### 显式与隐式数值积分及刚性稳定性
直接转录的底层构件是常微分方程数值积分器。在单步步长 $h$ 上，最简单的**显式 Euler 法** $\tilde{\mathbf{x}}(t+h)=\tilde{\mathbf{x}}(t)+h\mathbf{f}_{\mathrm{c}}(\tilde{\mathbf{x}}(t),\mathbf{u}(t))$ 仅具一阶全局精度 $O(h)$；工程上非刚性机电系统最常用的是经典的四级四阶 **Runge–Kutta 法（RK4）**，每步仅评估四次右端向量场即可获得 $O(h^{4})$ 的高精度。

当系统同时包含快慢悬殊的时间尺度（即雅可比矩阵含实部绝对值极大的负特征值 $\lambda\ll 0$，称为**刚性系统**，常见于含快速化学反应、电机电感或高刚度接触惩罚的模型）时，所有显式积分器都会遭遇步长稳定性瓶颈：以标量稳定方程 $\dot{x}=\lambda x\ (\lambda<0)$ 测试，显式 Euler 给出 $\tilde{x}_{k+1}=(1+h\lambda)\tilde{x}_k$，一旦步长 $h>2/|\lambda|$ 数值解便振荡发散。此时必须采用 A-稳定的**隐式积分器**（如隐式 Euler $\mathbf{x}_{k+1}=\mathbf{x}_k+h\mathbf{f}_{\mathrm{c}}(\mathbf{x}_{k+1},\mathbf{u}_k)$ 或 $s$ 级 $2s$ 阶 Gauss–Legendre 隐式龙格—库塔配点法），在任意步长下保持稳定衰减。

<a id="sec-mpcnum-shooting"></a>
### 直接单打靶、多重打靶与直接配点法
将控制输入在预测区间 $[0,T]$ 上划分为 $N$ 段（步长 $h=T/N$，如分段常值 $\mathbf{u}(t)\equiv\mathbf{u}_i$）后，根据是否将中间状态保留为优化决策变量，直接转录分化出三种经典格式 [Bock et al., 1984; Rawlings et al., 2020]：

**1. 直接单打靶（Single Shooting）**：将数值积分器视为从初值 $\mathbf{x}(k)$ 与控制序列 $(\mathbf{u}_0,\dots,\mathbf{u}_{N-1})$ 到整条状态轨迹的黑盒函数，彻底消去中间状态变量，仅对 $Nm$ 维控制向量求解 NLP——这正是凝聚法在非线性世界的对应物。然而，当被控对象含有开环不稳定模态（特征值实部 $\lambda>0$，如倒立摆、足式机器人与高机动飞行器）时，单打靶存在致命的**数值条件数爆炸**：早期控制微扰经时长 $T$ 前向积分后被放大 $\mathrm{e}^{\lambda T}$ 倍，约化 Hessian 的条件数随之按 $\mathrm{e}^{2\lambda T}$ 指数恶化（例如 $\lambda=3\,\mathrm{s}^{-1},\ T=2\,\mathrm{s}$ 时 $\mathrm{e}^{12}\approx 1.6\times 10^{5}$；$T=4\,\mathrm{s}$ 时即突破 $2.6\times 10^{10}$，令梯度与牛顿步彻底淹没在舍入噪声中）。

**2. 直接多重打靶（Multiple Shooting）**：Bock 与 Plitt（1984）提出将整个时域 $[0,T]$ 切分为 $N$ 个短区间 $[t_i,t_{i+1}]$，在每个网格节点引入独立的**节点状态决策变量** $\mathbf{s}_i\in\mathbb{R}^{n}$，每段仅从各自的 $\mathbf{s}_i$ 出发独立前向积分一小步 $\tilde{\mathbf{x}}_i(t_{i+1};\mathbf{s}_i,\mathbf{u}_i)$，再通过**连续性缝合等式约束**将段末状态与下一节点状态锁死 [Bock et al., 1984]：

<a id="eq-mpcnum-ms"></a>

$$
\begin{aligned}
        \min_{\mathbf{s},\,\mathbf{u}}\quad
        & \sum_{i=0}^{N-1}\ell_i(\mathbf{s}_i,\mathbf{u}_i)+V_f(\mathbf{s}_N)\\
        \text{s.t.}\quad
        & \mathbf{s}_0=\mathbf{x}(k),\qquad
          \mathbf{s}_{i+1}-\tilde{\mathbf{x}}_i(t_{i+1};\,\mathbf{s}_i,\mathbf{u}_i)=\mathbf{0},\quad i=0,\dots,N-1,\\
        & \mathbf{h}_i(\mathbf{s}_i,\mathbf{u}_i)\le \mathbf{0},\quad i=0,\dots,N-1,\qquad \mathbf{h}_f(\mathbf{s}_N)\le \mathbf{0}.
    \end{aligned} \tag{30.6}
$$

多重打靶把一个病态长时域初值问题拆解成了 $N$ 个良态短步初值问题：单段不稳定放大因子骤降至 $\mathrm{e}^{\lambda T/N}$（上例取 $N=20$ 时为 $\mathrm{e}^{0.3}\approx 1.35$；相应的条件数量级从 $\mathrm{e}^{12}\approx1.6\times 10^{5}$ 降至温和的 $\mathrm{e}^{2\lambda T/N}=\mathrm{e}^{0.6}\approx 1.82$），不仅支持 $N$ 段积分与雅可比计算在多核处理器上完全并行，还允许直接用先验状态猜测初始化 $\mathbf{s}_i$，同时其 KKT 矩阵严格保持[第 30.2.2 节](#sec-mpcnum-sparse)的分块带状稀疏性！

**3. 直接配点法（Direct Collocation）**：进一步把隐式积分器内部的中间配点状态也一并摊开为 NLP 的显式代数变量与等式约束，完全免去内嵌积分循环。以机器人轨迹优化中最常用的四阶精度**三次 Hermite–Simpson 直接配点法**为例：在每个子区间 $[t_i,t_{i+1}]$（步长 $h=t_{i+1}-t_i$）上，设端点状态为 $\mathbf{s}_i,\mathbf{s}_{i+1}$、端点与中点输入为 $\mathbf{u}_i,\mathbf{u}_{i+1/2},\mathbf{u}_{i+1}$，记 $\mathbf{f}_i\coloneqq\mathbf{f}_{\mathrm{c}}(\mathbf{s}_i,\mathbf{u}_i)$，先由三次 Hermite 插值多项式唯一确定区间中点状态，再强制中点导数满足 Simpson 求积缺陷等式：

$$
\mathbf{s}_{i+1/2}=\frac{1}{2}\bigl(\mathbf{s}_i+\mathbf{s}_{i+1}\bigr)+\frac{h}{8}\bigl(\mathbf{f}_i-\mathbf{f}_{i+1}\bigr),
    \qquad
    \mathbf{s}_{i+1}-\mathbf{s}_i-\frac{h}{6}\Bigl(\mathbf{f}_i+4\,\mathbf{f}_{\mathrm{c}}\bigl(\mathbf{s}_{i+1/2},\mathbf{u}_{i+1/2}\bigr)+\mathbf{f}_{i+1}\Bigr)=\mathbf{0}.
$$

直接配点生成的 NLP 变量维数最大但稀疏度极高、单次残差与雅可比求值极快，尤其适合处理刚性动力学或配合大规模稀疏非线性内点求解器（如 IPOPT）做离线/冷启动规划；而在拥有良好移位初值的在线快速 MPC 中，多重打靶配合 SQP 则是主流选择 [Rawlings et al., 2020]。

<a id="sec-mpcnum-sqp"></a>
### 序列二次规划与 Gauss–Newton Hessian 近似
将多重打靶或配点得到的有限维 NLP 记为统一标准形（合并全部阶段状态与控制为向量 $\mathbf{w}$）：

<a id="eq-mpcnum-nlp"></a>

$$
\min_{\mathbf{w}}\ \varphi(\mathbf{w})
    \qquad\text{s.t.}\qquad
    \mathbf{g}\bigl(\mathbf{w};\mathbf{x}(k)\bigr)=\mathbf{0},\qquad \mathbf{h}(\mathbf{w})\le \mathbf{0} \tag{30.7}
$$

（此处小写映射 $\mathbf{g},\mathbf{h}$ 分别汇总初值/缝合等式与路径不等式，注意同前节线性 QP 的常数矩阵 $\mathbf{G}$ 与右端向量 $\mathbf{h}(k)$ 区分）。定义拉格朗日函数 $\mathcal{L}(\mathbf{w},\boldsymbol{\lambda},\boldsymbol{\mu})=\varphi(\mathbf{w})+\boldsymbol{\lambda}^{\top}\mathbf{g}(\mathbf{w};\mathbf{x}(k))+\boldsymbol{\mu}^{\top}\mathbf{h}(\mathbf{w})$，在满足线性无关约束规范（LICQ）的局部最优解 $\mathbf{w}^{*}$ 处，存在对偶乘子 $(\boldsymbol{\lambda}^{*},\boldsymbol{\mu}^{*})$ 满足一阶 **KKT 最优性条件**：

<a id="eq-mpcnum-kkt"></a>

$$
\nabla_{\mathbf{w}}\mathcal{L}(\mathbf{w}^{*},\boldsymbol{\lambda}^{*},\boldsymbol{\mu}^{*})=\mathbf{0},\qquad
    \mathbf{g}\bigl(\mathbf{w}^{*};\mathbf{x}(k)\bigr)=\mathbf{0},\qquad
    \mathbf{0}\ge \mathbf{h}(\mathbf{w}^{*})\ \perp\ \boldsymbol{\mu}^{*}\ge \mathbf{0}. \tag{30.8}
$$

**序列二次规划（SQP）**在当前迭代点 $(\mathbf{w}_j,\boldsymbol{\lambda}_j,\boldsymbol{\mu}_j)$ 处求解如下线性化约束二次规划子问题以产生更新步 $\Delta\mathbf{w}=\mathbf{w}-\mathbf{w}_j$（及新乘子估计）：

<a id="eq-mpcnum-sqp-qp"></a>

$$
\min_{\mathbf{w}}\ \nabla\varphi(\mathbf{w}_j)^{\top}(\mathbf{w}-\mathbf{w}_j)+\tfrac{1}{2} (\mathbf{w}-\mathbf{w}_j)^{\top}\mathbf{B}_j\,(\mathbf{w}-\mathbf{w}_j)
    \quad\text{s.t.}\quad
    \begin{aligned}
        &\mathbf{g}\bigl(\mathbf{w}_j;\mathbf{x}(k)\bigr)+\nabla_{\mathbf{w}} \mathbf{g}(\mathbf{w}_j)^{\top}(\mathbf{w}-\mathbf{w}_j)=\mathbf{0},\\
        &\mathbf{h}(\mathbf{w}_j)+\nabla_{\mathbf{w}} \mathbf{h}(\mathbf{w}_j)^{\top}(\mathbf{w}-\mathbf{w}_j)\le \mathbf{0}.
    \end{aligned} \tag{30.9}
$$

在非线性跟踪型 MPC 中，目标函数绝大多数具有非线性最小二乘结构 $\varphi(\mathbf{w})=\tfrac{1}{2}\|\mathbf{M}(\mathbf{w})\|_2^{2}$。若计算精确拉格朗日 Hessian $\nabla_{\mathbf{w}}^{2}\mathcal{L}=\nabla\mathbf{M}(\mathbf{w})\nabla\mathbf{M}(\mathbf{w})^{\top}+\sum_l M_l(\mathbf{w})\nabla^{2}M_l(\mathbf{w})+\sum_l\lambda_l\nabla^{2}g_l+\sum_l\mu_l\nabla^{2}h_l$，不仅需要昂贵的动力学二阶偏导张量与乘子估计，还可能因非凸曲率导致 $\nabla_{\mathbf{w}}^{2}\mathcal{L}$ 不定而需额外正则化。因此，实时 NMPC 最常采用**Gauss–Newton（GN）Hessian 近似** [Rawlings et al., 2020; Gros, 2020]：直接略去所有含残差或乘子的二阶导数尾项，令

$$
\mathbf{B}_j^{\mathrm{GN}}\coloneqq \nabla\mathbf{M}(\mathbf{w}_j)\,\nabla\mathbf{M}(\mathbf{w}_j)^{\top}\succeq \mathbf{0}
$$

（控制子块正定时严格正定）。Gauss–Newton 近似一举带来三重红利：仅需一阶雅可比导数、完全不依赖拉格朗日乘子初值、且自动保证分块对角半正定从而使 QP 子问题[式 (30.9)](#eq-mpcnum-sqp-qp)恒为良态凸 QP！在跟踪残差 $\|\mathbf{M}(\mathbf{w}^{*})\|$ 较小的常态工况下，二阶尾项很小，GN-SQP 具备极快的局部线性收敛率。将多重打靶 NLP[式 (30.6)](#eq-mpcnum-ms)代入式[式 (30.9)](#eq-mpcnum-sqp-qp)后，每一个 SQP 子问题恰好就是一个分块带状的线性时变 LQ 约束问题，[第 30.2 节](#sec-mpcnum-structure)、[第 30.3 节](#sec-mpcnum-qpsolvers)的全部稀疏 Riccati 与快速 QP 求解器直接无缝接管（而[第 31 章](31_微分动态规划与iLQR轨迹优化.md)的 iLQR 本质上正是无不等式约束下“GN Hessian $+$ Riccati 后向递推 $+$ 非线性前向滚出”的自由打靶变体）。

<a id="sec-mpcnum-ad"></a>
### 灵敏度计算与反向模式算法微分
组装 SQP 子问题需要频繁计算分段积分映射与代价函数的梯度和雅可比矩阵。若使用粗放的有限差分 $\bigl(F(\mathbf{w}+t_*\mathbf{e}_l)-F(\mathbf{w})\bigr)/t_*$（最优微扰步长约为机器精度平方根 $t_*\approx\sqrt{\varepsilon_{\mathrm{mach}}}\approx 10^{-8}$），不仅有效数字损失一半，求取 $m$ 列雅可比还需重复运行 $m+1$ 次仿真积分。**算法微分**（Algorithmic Differentiation, AD，以开源符号—数值框架 CasADi 等为代表）将求值代码拆解为初等运算有向无环图，沿图精确施加链式法则以机器精度给出解析导数 [Rawlings et al., 2020]：其中*前向模式*算单方向导数耗时不超过原函数求值的 $2$ 倍；而*反向（伴随）模式*先做一次前向求值缓存中间节点，再逆向回传敏感度，**仅花不超过原函数求值约 $4$ 倍的固定开销即可一次性算出标量代价对全部 $Nm$ 维控制变量的完整梯度**（与输入维数无关，即著名的“廉价梯度原理”）！作用在多步最优控制问题上，反向模式 AD 自动生成的恰好就是协态伴随递推：

$$
\bar{\mathbf{x}}_N=\nabla V_f(\mathbf{x}_N),\qquad
    \bar{\mathbf{x}}_i=\nabla_{\mathbf{x}}\ell(\mathbf{x}_i,\mathbf{u}_i)+\Bigl(\frac{\partial\mathbf{f}}{\partial\mathbf{x}}(\mathbf{x}_i,\mathbf{u}_i)\Bigr)^{\top}\bar{\mathbf{x}}_{i+1},\quad
    \bar{\mathbf{u}}_i=\nabla_{\mathbf{u}}\ell(\mathbf{x}_i,\mathbf{u}_i)+\Bigl(\frac{\partial\mathbf{f}}{\partial\mathbf{u}}(\mathbf{x}_i,\mathbf{u}_i)\Bigr)^{\top}\bar{\mathbf{x}}_{i+1}.
$$

工程实施 AD 时需注意对固定步长积分器求导（冻结自适应步长的条件分支逻辑），以保持可微光滑性。

<a id="sec-mpcnum-online"></a>
## 在线热启动、相位拆分与实时迭代（RTI）
在线 MPC 并非孤立地解单个优化问题，而是沿着连续演化的物理状态轨迹求解一列紧密相邻的参数化问题 $\{\mathbb{P}(\mathbf{x}(k))\}_{k\ge 0}$。充分利用相邻两拍问题的连续相似性，是在微秒至毫秒级采样周期内准时交出控制量的核心秘诀 [Rawlings et al., 2020; Diehl et al., 2005]。

<a id="sec-mpcnum-warmstart"></a>
### 热启动、移位与延时补偿
在线实时化的三项基础构造层层递进：

第一是**移位热启动**（Shift Initialization）：将第 $k$ 拍解出的节点轨迹 $(\mathbf{s}_1^{*},\mathbf{u}_1^{*},\dots,\mathbf{s}_N^{*})$ 整体前移一拍充当第 $k+1$ 拍第 $0,\dots,N-1$ 段的猜测初值，末端补入一步局部控制律或末值保持——在跟踪时变参考轨迹或存在已知前馈扰动时，移位使猜测初值自动对齐新时间窗口。

第二是**计算延时超前补偿**：若完整求解耗时接近一个采样周期 $\Delta t$，在 $t_k$ 时刻启动求解、到 $t_{k+1}$ 时刻才算完的控制量实际作用于状态 $\mathbf{x}(k+1)$。此时既然区间 $[t_k,t_{k+1})$ 上施加的控制量 $\mathbf{u}(k)$ 已经确定，控制器可在 $t_k$ 时刻先用模型一步前推预测 $\hat{\mathbf{x}}(k+1)=\mathbf{f}\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr)$，提前求解面向下一拍的问题 $\mathbb{P}\bigl(\hat{\mathbf{x}}(k+1)\bigr)$，在 $t_{k+1}$ 时刻准时下发。

第三也是最精巧的一项设计，是将每个采样周期 $[t_k,\,t_{k+1}]$ 的计算严格按“是否依赖新传感器测量”拆分为**反馈阶段**（Feedback Phase）与**准备阶段**（Preparation Phase），其真实物理时钟因果序如图 [图 30.2](#fig-mpcnum-rti-timeline) 所示 [Diehl et al., 2005; Gros, 2020]：

- 当物理时钟到达采样时刻 $t_k$ 瞬间，传感器采得最新状态 $\mathbf{x}(k)$；控制器立即进入耗时极短的**反馈阶段** $[t_k,\,t_k+\Delta t_{\mathrm{fb}}]$（其中 $\Delta t_{\mathrm{fb}}\ll \Delta t=t_{k+1}-t_k$）：将实测值 $\mathbf{x}(k)$ 注入初值约束 $\mathbf{s}_0=\mathbf{x}(k)$，求解已在上一周期预分解/凝聚完毕的单个线性化 QP，在 $t_k+\Delta t_{\mathrm{fb}}$ 时刻将首拍控制 $\mathbf{u}(k)$ 施加于执行器，使从传感器采样到执行器响应的闭环反馈延迟被压缩至采样周期的百分之一量级；

- 紧接着在余下的宽裕空闲区间 $[t_k+\Delta t_{\mathrm{fb}},\,t_{k+1}]$ 内，控制器立即将刚算出的解移位生成面向下一采样时刻 $t_{k+1}$ 的猜测轨迹 $\mathbf{w}_{k+1}^{\mathrm{guess}}$，提前执行**准备阶段**——完成全部耗时的多段数值积分、灵敏度雅可比计算、Gauss–Newton Hessian 装配以及 QP/KKT 矩阵预分解（或凝聚消元），静待 $t_{k+1}$ 时刻新状态 $\mathbf{x}(k+1)$ 到来！

此外，工程上还常配合**输入分块**（move blocking，仅放开前 $M\ll N$ 拍输入独立变化、远端多拍捆绑常值）与**非均匀时间网格**（近端细步长保精度、远端粗步长控维数）进一步削减变量规模。

<a id="fig-mpcnum-rti-timeline"></a>

![图 30.2](assets/fig_mpcnum_rti_timeline.svg)

*图 30.2：实时迭代（RTI）在真实物理时钟下的两阶段因果时序。在采样时刻 $t_k$ 获取实测状态 $\mathbf{x}(k)$ 后，控制器在极短的反馈阶段 $\Delta t_{\mathrm{fb}}$ 内完成单步预分解 QP 求解并立即施加 $\mathbf{u}(k)$；随后在 $[t_k+\Delta t_{\mathrm{fb}},\,t_{k+1}]$ 整段空闲内提前为下一采样时刻 $t_{k+1}$ 完成移位积分、灵敏度传播、矩阵装配与预分解。*

<a id="sec-mpcnum-tangent"></a>
### 参数化灵敏度与切向预测器
为什么在旧参数解处仅装配一个线性化 QP 就能高质量逼近新参数的最优解？参数化非线性规划灵敏度理论给出了严格定量依据 [Rawlings et al., 2020]。记参数 $\mathbf{x}$ 对应的局部真最优解为 $\mathbf{w}^{*}(\mathbf{x})$。设在参考参数 $\bar{\mathbf{x}}$ 的真解 $(\bar{\mathbf{w}},\bar{\boldsymbol{\lambda}},\bar{\boldsymbol{\mu}})$ 处满足线性无关约束规范（LICQ）与二阶充分条件，若我们在该点采用**精确拉格朗日 Hessian** $\mathbf{B}=\nabla_{\mathbf{w}}^{2}\mathcal{L}(\bar{\mathbf{w}},\bar{\boldsymbol{\lambda}},\bar{\boldsymbol{\mu}})$ 装配线性化 QP 子问题[式 (30.9)](#eq-mpcnum-sqp-qp)，并将初值等式中的参数替换为邻近的新状态 $\mathbf{x}$，则该单个 QP 的解 $\mathbf{w}^{\mathrm{QP}}(\mathbf{x})$ 构成了新最优解 $\mathbf{w}^{*}(\mathbf{x})$ 的二阶精度逼近：

<a id="eq-mpcnum-tangent"></a>

$$
\bigl\|\mathbf{w}^{\mathrm{QP}}(\mathbf{x})-\mathbf{w}^{*}(\mathbf{x})\bigr\|=O\bigl(\|\mathbf{x}-\bar{\mathbf{x}}\|^{2}\bigr), \tag{30.10}
$$

文献称之为广义**切向预测器**（tangential predictor；注：若将精确 Hessian 替换为 Gauss–Newton 近似 $\mathbf{B}^{\mathrm{GN}}$，由于略去了残差乘二阶导数的尾项，逼近误差中会多出一项正比于残差大小与 $\|\mathbf{x}-\bar{\mathbf{x}}\|$ 乘积的小系数一阶项 [Rawlings et al., 2020]）。

切向预测器比普通光滑隐函数切线更高明的地方在于它**能够跨越不等式活动集切换的折角**。考察单变量饱和问题 $\min_u\ \tfrac{1}{2}(u-x)^{2}\ \text{s.t.}\ |u|\le 1$，其真最优解映射 $u^{*}(x)=\operatorname{sat}_1(x)$ 在 $x=1$ 处存在不可微折角。设上一拍参数为 $\bar{x}=0.9$（约束未激活，$\bar{u}=0.9$），当拍参数变为 $x=1.1$（约束激活）：若按普通无约束切线斜率 $1$ 做线性外推，会预测出越界的 $u=1.1$；而保留线性化不等式的切向预测器求解的是 $\min_u\ \tfrac{1}{2}(u-1.1)^{2}\ \text{s.t.}\ |u|\le 1$，一步直接给出精确真解 $u^{\mathrm{QP}}(1.1)=1$！

<a id="sec-mpcnum-rti"></a>
### 实时迭代（RTI）及其局部收缩性
将多重打靶、Gauss–Newton（或精确 Hessian）SQP、两阶段物理时序拆分与“每拍只解单个 QP 不等收敛”合为一体，便构成了 Diehl 等人系统建立的**实时迭代**（Real-Time Iteration, RTI）方案 [Diehl et al., 2005; Gros, 2020]：求解器的优化迭代步与控制系统的物理采样拍一对一锁相合流，边运行控制、边追踪随状态流动的时变最优解。其跟踪稳定性由如下局部收缩定理担保：

<a id="thm-mpcnum-rti-contraction"></a>

> [!WARNING]
> **定理 30.1：实时迭代（RTI）的局部跟踪收缩性 [Diehl et al., 2005; Rawlings et al., 2020]**
>
> 设参数化 NLP 族 $\{\mathbb{P}(\mathbf{x})\}$ 在最优解流形邻域内满足 LICQ、二阶充分条件、严格互补条件及二阶导数 Lipschitz 连续，记 $\mathbf{z}_k$ 为第 $k$ 拍的原始—对偶迭代变量 $(\mathbf{w}_k,\boldsymbol{\lambda}_k,\boldsymbol{\mu}_k)$（采用不依赖乘子的 Gauss–Newton Hessian 且二阶残差尾项充分小时，可直接取原变量 $\mathbf{z}_k=\mathbf{w}_k$），$\mathbf{z}^{*}(\mathbf{x})$ 为对应参数处的精确 KKT 解。则存在收缩因子 $\kappa\in[0,1)$、Lipschitz 增益 $\omega\ge 0$ 与邻域 $\mathcal{N}$，使得当迭代点位于 $\mathcal{N}$ 内且相邻状态步长充分小时，单步 RTI 迭代满足
>
>
> <a id="eq-mpcnum-rti-contraction"></a>
>
> $$
> \bigl\|\mathbf{z}_{k+1}-\mathbf{z}^{*}(\mathbf{x}_{k+1})\bigr\|
>     \;\le\;
>     \kappa\,\bigl\|\mathbf{z}_{k}-\mathbf{z}^{*}(\mathbf{x}_{k})\bigr\|
>     \;+\;\omega\,\bigl\|\mathbf{x}_{k+1}-\mathbf{x}_{k}\bigr\| . \tag{30.11}
> $$
>

> [!NOTE]
> **证明：证明要点**
>
> 应用三角不等式拆分为固定参数收缩与解流形漂移两项：参数正则性保证最优解映射 $\mathbf{z}^{*}(\cdot)$ 局部 Lipschitz 连续，贡献流形漂移项 $\|\mathbf{z}^{*}(\mathbf{x}_{k+1})-\mathbf{z}^{*}(\mathbf{x}_k)\|=O(\|\mathbf{x}_{k+1}-\mathbf{x}_k\|)$；而对新参数 $\mathbf{x}_{k+1}$ 执行一步 SQP 等同于对广义方程做一步牛顿/拟牛顿压缩映射，在邻域 $\mathcal{N}$ 内以因子 $\kappa<1$ 收缩（精确 Hessian 下 $\kappa$ 随误差趋零而呈二次收敛，Gauss–Newton 下 $\kappa<1$ 由小残差条件保证），合并两项即得式[式 (30.11)](#eq-mpcnum-rti-contraction)。

式[式 (30.11)](#eq-mpcnum-rti-contraction)揭示了 RTI 的双重工作模态：在快速机动阶段（$\|\mathbf{x}_{k+1}-\mathbf{x}_k\|$ 非零），数值跟踪误差始终有界于采样步长的 $\frac{\omega}{1-\kappa}$ 倍；一旦系统趋近目标平衡点（$\|\mathbf{x}_{k+1}-\mathbf{x}_k\|\to 0$），不等式自动退化为纯指数/二次收缩 $\mathbf{z}_{k}\to\mathbf{z}^{*}(\mathbf{x}_{\infty})$，无需做任何模式切换。同时也要清醒认识其局部性边界：在冷启动首拍或遭遇猛烈外部冲击（如足式机器人意外踏空）将状态踢出收缩邻域 $\mathcal{N}$ 时，单步线性化可能偏离较远，工程上通常在首拍及大扰动瞬间补充多步线搜索 SQP 或接入安全保护控制器。

<a id="sec-mpcnum-explicit"></a>
## 显式模型预测控制与多参数二次规划
<a id="sec-mpcnum-mpqp"></a>
### 多参数 QP 与分段仿射解
对于状态维数较低、采样频率极高或有严苛航空/车规代码可认证性要求的线性约束 MPC，还可以走向在线零迭代的另一极端——将全部优化计算离线穷尽 [Borrelli et al., 2017; Rawlings et al., 2020]。把凝聚后的线性约束 MPC 写成以当前状态 $\mathbf{x}\in\mathbb{R}^{n}$ 为参数的**多参数二次规划**（multiparametric QP, mpQP）：

<a id="eq-mpcnum-mpqp"></a>

$$
V^{*}(\mathbf{x})=\min_{\mathbf{z}}\ \tfrac{1}{2} \mathbf{z}^{\top}\mathbf{H}\mathbf{z}+\mathbf{q}(\mathbf{x})^{\top}\mathbf{z}
    \qquad\text{s.t.}\qquad
    \mathbf{G}\mathbf{z}\le \mathbf{h}(\mathbf{x}), \tag{30.12}
$$

其中 $\mathbf{H}\succ\mathbf{0}$ 与 $\mathbf{G}$ 为常矩阵，$\mathbf{q}(\mathbf{x})$ 与 $\mathbf{h}(\mathbf{x})$ 为关于参数 $\mathbf{x}$ 的仿射函数。

固定任一候选有效约束下标子集 $\mathcal{W}$（假设其行向量线性无关），将 $\mathcal{W}$ 中不等式取作等式并暂时忽略其余不等式，KKT 驻点与等式条件构成线性方程组：

<a id="eq-mpcnum-mpqp-kkt"></a>

$$
\begin{bmatrix} \mathbf{H} & \mathbf{G}_{\mathcal{W}}^{\top}\\ \mathbf{G}_{\mathcal{W}} & \mathbf{0} \end{bmatrix}
    \begin{bmatrix} \mathbf{z}\\ \boldsymbol{\lambda}_{\mathcal{W}} \end{bmatrix}
    =
    \begin{bmatrix} -\mathbf{q}(\mathbf{x})\\ \mathbf{h}_{\mathcal{W}}(\mathbf{x}) \end{bmatrix}. \tag{30.13}
$$

由于左端分块矩阵非奇异且与 $\mathbf{x}$ 无关、右端关于 $\mathbf{x}$ 仿射，解出的局部候选函数 $(\mathbf{z}_{\mathcal{W}}(\mathbf{x}),\,\boldsymbol{\lambda}_{\mathcal{W}}(\mathbf{x}))$ 必然是关于 $\mathbf{x}$ 的**显式仿射函数**！该局部公式成为原问题真最优解的充要条件，是它同时满足未激活约束的原始可行性与激活约束的对偶乘子非负性，这在参数空间中切割出一个闭凸多面体**临界区域**（critical region）：

<a id="eq-mpcnum-mpqp-region"></a>

$$
\mathcal{R}_{\mathcal{W}}
    =\Bigl\{\,\mathbf{x}\in\mathbb{R}^{n}\ \Big|\
        \underbrace{\mathbf{G}\,\mathbf{z}_{\mathcal{W}}(\mathbf{x})\le \mathbf{h}(\mathbf{x})}_{\text{原始可行性}}
        ,\quad
        \underbrace{\boldsymbol{\lambda}_{\mathcal{W}}(\mathbf{x})\ge \mathbf{0}}_{\text{对偶乘子非负性}}
    \,\Bigr\}. \tag{30.14}
$$

由于不等式总数有限，可能的有效子集 $\mathcal{W}$ 至多有限个，由此直接确立 Bemporad 等人（2002）奠定的显式 MPC 结构定理：

<a id="thm-mpcnum-pwa"></a>

> [!WARNING]
> **定理 30.2：多参数二次规划显式解的分段仿射结构 [Borrelli et al., 2017; Rawlings et al., 2020]**
>
> 设式[式 (30.12)](#eq-mpcnum-mpqp)中 $\mathbf{H}\succ\mathbf{0}$，则非空可行参数域可划分为有限多个内部互不相交的凸多面体区域 $\{\mathcal{R}_i\}$：原最优解映射 $\mathbf{z}^{*}(\mathbf{x})$ 在每个 $\mathcal{R}_i$ 上为仿射函数且在整个可行域上全局连续（即**连续分段仿射函数**，PWA）；最优值函数 $V^{*}(\mathbf{x})$ 在每个 $\mathcal{R}_i$ 上为二次函数且全局连续。若把目标中与 $\mathbf{z}$ 无关的二次项 $\tfrac12\mathbf{x}^{\top}\mathbf{Y}\mathbf{x}$ 一并计入、且整体代价关于 $(\mathbf{x},\mathbf{z})$ 联合凸（由 MPC 的二次代价凝聚而来时即如此），$V^{*}$ 还是凸函数；只保留含 $\mathbf{z}$ 的项时则未必（例如无约束时 $V^{*}=-\tfrac12\mathbf{q}(\mathbf{x})^{\top}\mathbf{H}^{-1}\mathbf{q}(\mathbf{x})$ 是凹的）。

提取首拍控制分量，线性约束 MPC 的隐式反馈律便现出真身——一张定义在多面体网格上的显式分段仿射查找表（注意此处 $\mathbf{K}_i$ 记第 $i$ 个多面体分区仿射律的斜率矩阵）：

<a id="eq-mpcnum-pwa-law"></a>

$$
\boldsymbol{\kappa}_P(\mathbf{x})=\mathbf{K}_i\,\mathbf{x}+\mathbf{k}_i,
    \qquad \mathbf{x}\in \mathcal{R}_i . \tag{30.15}
$$

<a id="ex-mpcnum-mpqp"></a>

> [!TIP]
> **例 30.2：单参数三约束 mpQP 的完整分区手算**
>
> 求解标量参数化问题 [Rawlings et al., 2020]：
>
>
> $$
> V^{*}(x)=\min_{u\in\mathbb{R}}\ \tfrac{1}{2} x^{2}-ux+u^{2}
>     \qquad\text{s.t.}\qquad
>     u\ge 1,\quad u\ge 2-\tfrac{x}{2},\quad u\ge 2-x .
> $$
>
>
> 无约束极小由 $-x+2u=0$ 得 $u_{\mathrm{uc}}(x)=\tfrac{x}{2}$。逐一检验有效集： （1）$\mathcal{W}=\varnothing$（无激活约束）：原始可行要求 $\tfrac{x}{2}\ge 1,\ \tfrac{x}{2}\ge 2-\tfrac{x}{2},\ \tfrac{x}{2}\ge 2-x$，交集给出区域 $\mathcal{R}_{\varnothing}=[2,\infty)$，其上 $u^{*}(x)=\tfrac{x}{2}$； （2）$\mathcal{W}=\{2\}$（第 2 条约束顶紧 $u=2-\tfrac{x}{2}$）：由拉格朗日函数 $\tfrac{1}{2}x^{2}-ux+u^{2}+\lambda(2-\tfrac{x}{2}-u)$ 对 $u$ 求导置零得 $\lambda(x)=2u(x)-x=4-2x$；未激活约束 $2-\tfrac{x}{2}\ge 1\Rightarrow x\le 2$、$2-\tfrac{x}{2}\ge 2-x\Rightarrow x\ge 0$，乘子非负 $\lambda=4-2x\ge 0\Rightarrow x\le 2$，交集给出 $\mathcal{R}_{\{2\}}=[0,2]$，其上 $u^{*}(x)=2-\tfrac{x}{2}$； （3）$\mathcal{W}=\{3\}$（第 3 条约束顶紧 $u=2-x$）：留作练习第 5 题，对应区域 $\mathcal{R}_{\{3\}}=(-\infty,0]$，其上 $u^{*}(x)=2-x$（第 1 条约束 $u=1$ 仅在单点 $x=2$ 处退化接触，不构成独立满维区域）。三段合并成图 [图 30.3](#fig-mpcnum-pwa) 所示的连续折线，折角 $x=0$ 与 $x=2$ 恰好对应活动集切换面。

<a id="fig-mpcnum-pwa"></a>

![图 30.3](assets/fig_mpcnum_pwa.svg)

*图 30.3：[例 30.2](#ex-mpcnum-mpqp)的多参数显式分段仿射解 $u^{*}(x)$。参数轴划分为三个多面体区间 $\mathcal{R}_{\{3\}},\mathcal{R}_{\{2\}},\mathcal{R}_{\varnothing}$，每区一条仿射直线并在切换折角 $x=0,2$ 处连续衔接。*

<a id="sec-mpcnum-partition"></a>
### 离线分区、在线查表，以及分区数如何随规模增长
显式 MPC 将在线计算彻底简化为“多面体点定位（二叉搜索树查询 $\mathbf{x}(k)\in\mathcal{R}_i$）$+$ 一次矩阵向量乘加 $\mathbf{K}_i\mathbf{x}(k)+\mathbf{k}_i$”，最坏执行时间可在纳秒至微秒级精确静态标定，极其适合过车规/航电形式化验证的低维子系统（如四维状态的汽车自适应巡航外环 ACC，离线分区约 $110\sim 121$ 个，直接刷入车载电控单元实车运行 [席裕庚, 2013]）。但必须正视其组合复杂度天花板：最坏情形下多面体分区总数随不等式约束条数呈**指数级爆炸**。经验上，显式 MPC 的舒适区仅限于状态维数 $n\le 4\sim 5$、控制时域较短的问题；状态超过五六维或模型参数在线时变时，基于代码生成的 OSQP、对偶有效集或结构化内点在线求解在内存占用与总耗时上全面胜出。

<a id="sec-mpcnum-engineering"></a>
## 工程实现：部署、流水线与整定
<a id="sec-mpcnum-embedded"></a>
### 代码生成与嵌入式硬件部署
由于在线 MPC 每一拍的矩阵维数与稀疏拓扑固定不变，现代工程部署普遍采用**专用代码生成**（Code Generation，如 acados、OSQP codegen 等）：离线固化问题维数与稀疏模板，自动生成无动态内存分配（零 `malloc`）、循环边界编译期常量化、无外部库依赖的精简 C 代码，连同算法微分生成的灵敏度函数直接交叉编译进微控制器（MCU）、数字信号处理器（DSP）或现场可编程门阵列（FPGA） [Rawlings et al., 2020; 陈虹, 2013]。在硬实时要求严苛的亚毫秒级机电控制中，FPGA 片上可编程系统（SoPC）通过为软核 CPU 定制硬件浮点乘加与平方根开方指令（直接加速 Cholesky 分解对角元开方），实测可将 QP 求解提速 $3\sim 4$ 倍；同一硬件实测同时印证了控制时域 $M$ 的算力杠杆效应：将 $M$ 从 $2$ 增至 $10$，单拍求解时间便从 $0.34\,\mathrm{ms}$ 跃升至 $3.09\,\mathrm{ms}$ [陈虹, 2013]。

<a id="sec-mpcnum-pipeline"></a>
### 工业分层控制架构与在线执行流水线
在大型流程工业与复杂机器人系统中，MPC 通常坐落在**多层递阶架构**的中间动态约束控制层：顶层做长周期全局规划或经济调度，中层稳态目标计算器确定最优可行工作点，MPC 层实时处理多变量耦合与动态边界，底层高频关节/回路伺服跟踪指令。MPC 在工业界的经济价值浓缩于**“卡边控制”经济学** [席裕庚, 2013]：最优效益点几乎总紧贴物理安全边界，动态控制层将输出波动方差压得越窄，平均稳态工作点就能向边界再推近一截，直接转化为产率提升与能耗下降。

围绕核心动态优化器，一套完整的工业级单拍执行流水线依次包含六道保护工序 [席裕庚, 2013]：（1）传感器量测有效性校验与执行器饱和单向锁死检测；（2）输出残差滤波与扰动估计更新；（3）在线控制子结构动态重构（将突发故障执行器临时降级为可测扰动）；（4）奇异值病态方向裁剪（当两个输出通道静态高度共线导致增益条件数飙升时，截除弱奇异值方向以防剧烈控制对冲）；（5）按优先级软化的局部稳态目标 LP/QP 重算；（6）执行动态优化并下发首拍指令（遇到仅有开/关离散档位的执行器时，还可结合连续松弛加积分误差最小化取整，即组合积分近似法 CIA 处理混合整数最优控制 [Rawlings et al., 2020]）。

<a id="sec-mpcnum-tuning"></a>
### 预测控制参数整定准则与定量稳定性边界
工程整定采样周期 $T$、预测时域 $P$、控制时域 $M$ 与权重矩阵 $(\mathbf{Q},\mathbf{R})$ 时，各参数具有清晰的物理分工与定量理论背书 [席裕庚, 2013]：

- **预测时域 $P$ 与误差权重 $\mathbf{Q}$**：$P$ 必须跨过对象的纯滞后与非最小相位反向响应段，覆盖阶跃响应的主导上升动态（振荡对象至少覆盖一个完整振荡周期）；在纯滞后与非最小相位反向响应所处的初始若干拍上应将对应误差权重 $q_i$ 置零，确保加权阶跃响应重心与稳态增益同号 $\bigl(\sum_i a_i q_i\bigr)a_\infty>0$——否则在带右半平面零点的对象上，任何控制权重 $R$ 都无法挽回反向惩罚诱发的闭环失稳；

- **控制时域 $M$**：$M$ 同时调节控制机动自由度与单拍计算耗时，单调阻尼对象常取 $M=1\sim 2$，含欠阻尼多模态耦合的对象常取 $M=4\sim 8$；

- **控制权重 $\mathbf{R}=r\mathbf{I}$**：主要用于平滑控制幅值剧烈跳变而非充当普适镇定旋钮（在二阶开环不稳定或特定振荡对象上，$r$ 取中等值时闭环极点轨迹并非单调趋稳），整定时通常从零或极小正值起步微调平滑；

- **定量整定定理与终端理论的汇合**：无约束单变量 GPC 通过等价映射至 Kleinman 有限时域 LQ 镇定器，可严格证明当起始/终止预测步满足 $N_1=M\ge n+1,\ P-N_1\ge n$（$n$ 为模型阶次）且控制权充分小时闭环必渐近稳定，并揭示预测控制只能配置闭环极点而无法移动对象固有零点 [席裕庚, 2013]；而在多变量受约束系统中，只要按[第 26 章](26_MPC稳定性：终端约束、终端代价与递归可行性.md)、[第 27 章](27_非线性模型预测控制.md)配妥终端代价与终端不变集，稳定性便由理论构造兜底，从而彻底解放 $(P,M,\mathbf{Q},\mathbf{R})$ 专司动态性能与实时算力的折中。

<a id="sec-mpcnum-summary"></a>
## 小结
本章从实时计算与工程部署维度完成了第五部模型预测控制体系的闭环：基于四层误差观与凸/非凸分界，线性 MPC 通过凝聚稠密表示（短时域 $O(N^{3})$）或稀疏带状 Riccati 分解（长时域 $O(N)$）衔接对偶有效集、内点法与一次分解全程复用的 ADMM/OSQP，低维高可靠场景则可借 mpQP 离线固化为连续分段仿射查表；非线性 MPC 通过多重打靶与 Hermite–Simpson 直接配点克服不稳定模态条件数爆炸，依托 Gauss–Newton SQP、反向模式算法微分以及严格物理时钟因果拆分的实时迭代（RTI），以每拍单个预分解 QP 紧追时变最优解流形。至此，从滚动优化基本思想（[第 22 章](22_预测控制思想与滚动优化原理.md)）、经典与状态空间建模（[第 23 章](23_预测控制的典型基础算法.md)、[第 24 章](24_状态空间模型预测控制与无约束调节.md)、[第 25 章](25_约束预测控制与在线二次规划.md)）、稳定性与非线性/鲁棒/随机理论（[第 26 章](26_MPC稳定性：终端约束、终端代价与递归可行性.md)、[第 27 章](27_非线性模型预测控制.md)、[第 28 章](28_鲁棒与随机模型预测控制.md)）、滚动时域估计（[第 29 章](29_移动时域估计与输出反馈预测控制.md)）直至实时数值求解（本章），预测控制的理论链与工程链已完整贯通。

> [!WARNING]
> **练习：本章练习**
>
> 1.  **凝聚稠密与稀疏 Riccati 算力临界点。**针对七自由度机械臂动力学 MPC（$n=14,\ m=7,\ N=40$）与小型化工单元（$n=6,\ m=2,\ N=8$），利用[第 30.2.2 节](#sec-mpcnum-sparse)、[第 30.2.3 节](#sec-mpcnum-tradeoff)的浮点运算主项公式（凝聚 $\approx\tfrac{1}{3}N^{3}nm^{2}+\tfrac{1}{3}(Nm)^{3}$，稀疏 Riccati $\approx N(\tfrac{7}{3}n^{3}+4n^{2}m+2nm^{2}+\tfrac{1}{3}m^{3})$）分别估算两条路线的单次求解浮点运算量，给出选型结论。
>
> 2.  **对偶有效集一步求解验证。**对[第 25 章](25_约束预测控制与在线二次规划.md)中的二维五边形约束 QP（目标 $z_1^{2}+z_2^{2}-2z_1-5z_2$，约束见[例 25.1](25_约束预测控制与在线二次规划.md#ex-mpc-con-activeset)），从无约束极小点出发执行对偶有效集法：找出违约量最大的单条不等式并入工作集，求解等式 KKT 系统[式 (25.17)](25_约束预测控制与在线二次规划.md#eq-mpc-con-kktsys)，验证所得解已满足全部原始约束且乘子严格为正。
>
> 3.  **内点障碍中心路径手算。**将[例 30.1](#ex-mpcnum-barrier)的不等式约束改为 $z\ge 2$，导出对数障碍子问题中心路径 $z(\tau)$ 与对偶乘子估计 $\mu(\tau)$ 的解析式，计算 $\tau\in\{2,\,0.2,\,0.02\}$ 三点处的数值并核验 $\tau\to 0^{+}$ 极限等于 $(z^{*},\mu^{*})=(2,2)$。
>
> 4.  **不稳定系统打靶分段数设计。**某四旋翼姿态角通道含开环不稳定极点 $\lambda\approx 2.5\,\mathrm{s}^{-1}$，预测时长 $T=2\,\mathrm{s}$。估算单打靶约化 Hessian 条件数放大因子 $\mathrm{e}^{2\lambda T}$；若要求多重打靶每个子区间上的平方灵敏度放大因子 $\mathrm{e}^{2\lambda T/N}\le 10$，至少应切分为多少段 $N$？
>
> 5.  **补全多参数 QP 第三个临界区域。**完成[例 30.2](#ex-mpcnum-mpqp)中有效集 $\mathcal{W}=\{3\}$（约束 $u\ge 2-x$ 激活）的推导：由拉格朗日驻点条件求出仿射解 $u(x)$ 与乘子 $\lambda(x)$，按式[式 (30.14)](#eq-mpcnum-mpqp-region)列出全部原始可行不等式与对偶非负不等式求出 $\mathcal{R}_{\{3\}}$，并指明右端点 $x=0$ 是由原始可行性还是乘子非负性决定的。
>
> 6.  **显式查表与在线求解的存储—算力对比。**某四维状态单输入主动悬架问题经离线 mpQP 求得 $650$ 个多面体分区，每区需存储 $(\mathbf{K}_i,k_i)$（$5$ 个单精度浮点数）及平均 $12$ 条半空间不等式（每条 $5$ 个单精度浮点数，$4\,\mathrm{B}/\text{数}$）。计算总闪存占用量；若顺序遍历半空间每条耗费 $4$ 次乘加，对比约需 $2\times 10^{4}$ 次乘加的在线快速 QP 求解，评估最坏查询开销及状态翻倍至 $8$ 维后的可行性演变。
>
> 7.  **非最小相位反向响应的权重整定。**设某系统单位阶跃响应前 $3$ 拍系数为负（$a_1,a_2,a_3<0$），第 $4$ 拍起转正并趋向稳态增益 $a_\infty>0$。取预测时域 $P=8$，写出单位权重 $q_i\equiv 1$ 违背重心同号必要条件 $\bigl(\sum_{i=1}^{8}a_i q_i\bigr)a_\infty>0$ 的代数不等式，给出将反向段权重置零的修正方案，并说明为何单纯增大控制权 $r$ 无法纠正增益反号。
>
> 8.  **反向模式算法微分与 RTI 准备阶段预算。**在一个 $N=60,\ m=4$ 的非线性多重打靶问题中，单趟前向数值积分耗时 $0.2\,\mathrm{ms}$。估算采用前向有限差分（$Nm+1$ 次积分）与反向模式算法微分（不超过 $5$ 倍单趟积分）计算完整代价梯度的耗时，判断二者能否装入采样周期 $10\,\mathrm{ms}$ 的 RTI 准备阶段时间预算。
