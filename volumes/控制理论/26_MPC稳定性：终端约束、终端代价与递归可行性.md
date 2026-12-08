<a id="ch-mpc-advanced"></a>
# 第 26 章　MPC 稳定性：终端约束、终端代价与递归可行性

> 所属卷：[《控制理论》](README.md) · 模型预测控制

经过前四章的铺垫，模型预测控制的建模与在线求解机器已经运转起来：动态模型推演未来，时域约束与二次性能指标转录为凸二次规划，数值求解器每拍算出首步指令。然而有三道悬而未决的根本问题，一路跟到了本章门口：

1.  [第 22 章](22_预测控制思想与滚动优化原理.md)的二阶非最小相位算例表明，*逐拍开环最优绝不等于闭环稳定*——即便附有终端权重 $\mathbf{P}_f=\mathbf{Q}$，预测时域取 $P=5$ 时仍会把一个开环渐近稳定的对象控成发散；

2.  [第 24 章](24_状态空间模型预测控制与无约束调节.md)发现无约束调节问题在取稳态 DARE 解 $\mathbf{P}_f=\boldsymbol{\Pi}^{\star}$ 时可消除窗口截断偏差，但在接入多面体硬约束后，闭环变为非线性分段仿射系统，特征值判据不再适用；

3.  [第 25 章](25_约束预测控制与在线二次规划.md)的双积分器面壁制动反例更暴露出紧迫的生存危机：*这一拍二次规划有解，凭什么保证下一拍仍然有解*？一旦失去递归可行性，控制器甚至等不到谈论稳定性的那一刻便已崩溃。

本章用一套严密而统一的构造正面回答这三个问题：在有限预测窗口的末端配齐**终端不变集 $\mathcal{X}_f$**、**终端代价函数 $F(\mathbf{x})$** 与**终端局部控制律 $\boldsymbol{\kappa}_f(\mathbf{x})$**，使得“这一拍可行蕴含下一拍可行”（递归可行性）与“最优值函数逐拍严格下降”（李雅普诺夫递减性）同时成为数学定理。我们将先剖析有限时域截断破坏贝尔曼闭合的病根，建立贯穿全章的核心证明工具——**移位—拼接（掐头续尾）候选序列法**（[第 26.1 节](#sec-mpc-adv-gap)）；接着从自带稳定的无穷时域理想极限出发，在线性受限系统上依次走通零输入自由滑行、终端等式归零与终端不变集双模接管三条演进路线，水到渠成地提炼出普适的 **Mayne 四条件公理 (A1)–(A4) 与 MPC 主稳定性定理**（[第 26.2 节](#sec-mpc-adv-infinite)、[第 26.3 节](#sec-mpc-adv-routes)、[第 26.4 节](#sec-mpc-adv-framework)）；随后给出线性系统基于 DARE 的终端构造流水线（深入对比椭球终端集 QCQP 与 Gilbert–Tan 多面体最大约束容许集 $\mathcal{O}_{\infty}$ 的 QP 结构差异）、非线性系统的 Chen–Allgöwer 准无限时域缩椭球法，以及不设终端约束时基于指数代价可控性的 **Grüne 次优性界与最小时域判据**（[第 26.5 节](#sec-mpc-terminal)、[第 26.6 节](#sec-mpc-noterminal)）；最后将理论延伸至非正定**经济型 MPC**（严格耗散性与旋转代价）与有界扰动下的输入—状态稳定（ISS）鲁棒分析，并为本部后四章立好理论接口（[第 26.7 节](#sec-mpc-economic)、[第 26.8 节](#sec-mpc-iss)、[第 26.9 节](#sec-mpc-adv-preview)）。

<a id="sec-mpc-adv-gap"></a>
## 逐拍最优为何不自动保证稳定：移位—拼接证明法
<a id="sec-mpc-adv-twoduties"></a>
### 递归可行性与值函数下降两项核心义务
考虑一般离散时间自治被控对象

<a id="eq-mpc-adv-sys"></a>

$$
\mathbf{x}(k+1)=\mathbf{f}\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr),\qquad \mathbf{f}(\mathbf{0},\mathbf{0})=\mathbf{0}, \tag{26.1}
$$

其中映射 $\mathbf{f}:\mathbb{R}^n\times\mathbb{R}^m\to\mathbb{R}^n$ 连续，状态与控制输入受限于包含原点的约束集 $\mathbf{x}(k)\in\mathcal{X}\subseteq\mathbb{R}^n$、$\mathbf{u}(k)\in\mathcal{U}\subseteq\mathbb{R}^m$（线性定常系统 $\mathbf{f}(\mathbf{x},\mathbf{u})=\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}$ 配凸多面体 $\mathcal{X},\mathcal{U}$ 即[第 25 章](25_约束预测控制与在线二次规划.md)的研究对象；本章凡对一般连续非线性系统成立的定理均按一般形式陈述，离线构造计算则聚焦线性与光滑非线性系统）。

设控制目标是将状态镇定至平衡原点。在每个采样时刻 $k$，预测时域与控制时域等长（取 $M=P$，唯[第 26.3.1 节](#sec-mpc-adv-tail)讨论 $M<P=\infty$ 特例）的滚动优化求解如下参数化开环最优控制问题：

<a id="eq-mpc-adv-ocp"></a>

$$
\mathbb{P}_P\bigl(\mathbf{x}(k)\bigr):\quad
    J_P^{\star}\bigl(\mathbf{x}(k)\bigr)=\min_{\mathbf{U}_k}\;
    \sum_{i=0}^{P-1}\ell\bigl(\mathbf{x}(k+i\mid k),\,\mathbf{u}(k+i\mid k)\bigr)
    \;+\;F\bigl(\mathbf{x}(k+P\mid k)\bigr), \tag{26.2}
$$

满足动态递推 $\mathbf{x}(k+i+1\mid k)=\mathbf{f}(\mathbf{x}(k+i\mid k),\mathbf{u}(k+i\mid k))$、初值 $\mathbf{x}(k\mid k)=\mathbf{x}(k)$、逐拍路径约束 $\mathbf{x}(k+i\mid k)\in\mathcal{X}$、$\mathbf{u}(k+i\mid k)\in\mathcal{U}$（$i=0,\dots,P-1$）以及终端集约束 $\mathbf{x}(k+P\mid k)\in\mathcal{X}_f\subseteq\mathcal{X}$。其中阶段代价取正定二次型 $\ell(\mathbf{x},\mathbf{u})=\|\mathbf{x}\|_{\mathbf{Q}}^2+\|\mathbf{u}\|_{\mathbf{R}}^2$（$\mathbf{Q}\succ\mathbf{0},\,\mathbf{R}\succ\mathbf{0}$），$F:\mathcal{X}_f\to\mathbb{R}_{\ge 0}$ 为待设计的非负**终端代价函数**。求得最优输入序列 $\mathbf{U}_k^{\star}=\{\mathbf{u}^{\star}(k\mid k),\dots,\mathbf{u}^{\star}(k+P-1\mid k)\}$ 后，仅执行首步得到隐式反馈律 $\mathbf{u}(k)=\boldsymbol{\kappa}_P(\mathbf{x}(k))\coloneqq\mathbf{u}^{\star}(k\mid k)$，标称闭环系统为：

<a id="eq-mpc-adv-cl"></a>

$$
\mathbf{x}(k+1)=\mathbf{f}\bigl(\mathbf{x}(k),\,\boldsymbol{\kappa}_P(\mathbf{x}(k))\bigr). \tag{26.3}
$$

由于不等式约束使 $\boldsymbol{\kappa}_P(\cdot)$ 非线性化，证明闭环系统式 [(26.3)](#eq-mpc-adv-cl)渐近稳定最自然的思路，就是效仿无穷时域最优控制，直接将最优值函数 $J_P^{\star}(\mathbf{x})$ 选作离散时间**李雅普诺夫函数**（[第 11 章](11_李雅普诺夫稳定性基础.md)）。然而要想让 $J_P^{\star}(\mathbf{x})$ 胜任李雅普诺夫函数，必须跨越两道天然鸿沟 [陈虹, 2013; 席裕庚, 2013; Rawlings et al., 2020]：

- **第一道鸿沟：递归可行性（Recursive Feasibility）**。$J_P^{\star}(\mathbf{x})$ 仅在 $P$ 步可行域 $\mathcal{X}_P=\{\mathbf{x}:\mathcal{U}_P(\mathbf{x})\ne\varnothing\}$ 上有有限定义。当前状态 $\mathbf{x}(k)\in\mathcal{X}_P$ 并不自动保证一步闭环演化后的 $\mathbf{x}(k+1)$ 仍落在 $\mathcal{X}_P$ 之内（回顾[例 25.3](25_约束预测控制与在线二次规划.md#ex-mpc-con-brake)双积分器从 $(0,2)\in\mathcal{X}_2$ 一步冲至 $(2,3)\notin\mathcal{X}_2$ 而无解）。必须严格保证：$\mathbf{x}(0)\in\mathcal{X}_P \implies \mathbf{x}(k)\in\mathcal{X}_P\ (\forall k\ge 1)$。

- **第二道鸿沟：值函数沿闭环严格递减**。时刻 $k$ 求解的 $\mathbb{P}_P(\mathbf{x}(k))$ 与时刻 $k+1$ 求解的 $\mathbb{P}_P(\mathbf{x}(k+1))$ 覆盖的是错开一拍的两个不同时间窗口。如果窗口末端新纳入的第 $k+P$ 拍爆出高昂代价，完全可能出现 $J_P^{\star}(\mathbf{x}(k+1)) > J_P^{\star}(\mathbf{x}(k))$，导致轨迹发散。

<a id="sec-mpc-adv-shift"></a>
### 核心证明工具：移位—拼接（掐头续尾）候选序列
如何沟通相邻两拍独立的优化问题 $\mathbb{P}_P(\mathbf{x}(k))$ 与 $\mathbb{P}_P(\mathbf{x}(k+1))$？全章所有稳定性定理共享同一把精巧的构造钥匙——**移位—拼接候选序列法**（俗称“掐头续尾法”，见[图 26.1](#fig-mpc-adv-shift)） [席裕庚, 2013; Mayne et al., 2000]。

站在下一拍时刻 $k+1$，在无扰动标称条件下，真实状态恰好抵达上一拍预测的首步落点 $\mathbf{x}(k+1)=\mathbf{x}^{\star}(k+1\mid k)$。我们不必试图直接猜出 $k+1$ 时刻的精确最优解，只需利用 $k$ 时刻已经算好的最优序列 $\mathbf{U}_k^{\star}$，去掉刚刚执行完的首步 $\mathbf{u}^{\star}(k\mid k)$，将其余 $P-1$ 步原封不动向前平移，并在窗口最末端第 $k+P$ 拍**拼接上一个精心挑选的候选控制量 $\tilde{\mathbf{u}}$**：

<a id="eq-mpc-adv-candidate"></a>

$$
\widetilde{\mathbf{U}}_{k+1}\;=\;\bigl\{\,
    \underbrace{\mathbf{u}^{\star}(k+1\mid k),\;\dots,\;\mathbf{u}^{\star}(k+P-1\mid k)}_{\text{移位沿用后 }P-1\text{ 步}},\;
    \underbrace{\tilde{\mathbf{u}}}_{\text{末端拼接一步}}\,\bigr\}. \tag{26.4}
$$

这一移位—拼接构造具有一石二鸟的妙用：

1.  **可行性检验浓缩到末端一步**：沿用段的前 $P-1$ 步输入与对应预测状态轨迹同 $k$ 时刻最优轨迹完全重合，早已通过了全部路径约束检验！因此，$\widetilde{\mathbf{U}}_{k+1}$ 在 $k+1$ 时刻是否可行，100% 取决于末端拼接的 $\tilde{\mathbf{u}}$ 是否属于 $\mathcal{U}$、以及它把旧终端状态 $\mathbf{x}_P^{\star}\coloneqq\mathbf{x}^{\star}(k+P\mid k)$ 推到的新终端状态 $\mathbf{f}(\mathbf{x}_P^{\star},\tilde{\mathbf{u}})$ 是否仍留在 $\mathcal{X}_f\subseteq\mathcal{X}$ 之内。

2.  **最优性给出值函数上界夹逼**：只要 $\widetilde{\mathbf{U}}_{k+1}$ 是 $\mathbb{P}_P(\mathbf{x}(k+1))$ 的一条合法可行序列，$k+1$ 时刻真正的全局最优值就绝不会高于这条候选序列的目标值 $\widetilde{J}_{k+1}$：

    <a id="eq-mpc-adv-suboptimality"></a>

    $$
    J_P^{\star}\bigl(\mathbf{x}(k+1)\bigr)\;\le\;\widetilde{J}_{k+1}. \tag{26.5}
    $$

    而将 $\widetilde{J}_{k+1}$ 与上一拍最优值 $J_P^{\star}(\mathbf{x}(k))$ 作差时，中间重叠的 $P-1$ 项阶段代价全部精确对消，只剩下“被掐掉的首步阶段代价 $-\ell(\mathbf{x}(k),\mathbf{u}(k))$”与“末端新增一步阶段代价加终端代价差”！

<a id="fig-mpc-adv-shift"></a>

![图 26.1](assets/fig_mpc_adv_shift.svg)

*图 26.1：移位—拼接（掐头续尾）候选序列构造：$k$ 时刻最优序列去掉已执行首步后向前平移沿用，仅在窗口最末端拼接一步局部控制 $\tilde{\mathbf{u}}$，从而将多步递归可行性与值函数递减性全部浓缩到窗口末端一格的相容条件上。*

<a id="sec-mpc-adv-infinite"></a>
## 理想参照基准：无穷时域预测控制的内在稳定性
在深入有限窗口之前，先看理想极限 $P=M=\infty$：若每拍直接极小化无穷级数性能指标 $J_{\infty}(\mathbf{x}(k),\mathbf{U}_k)=\sum_{i=0}^{\infty}\ell(\mathbf{x}(k+i\mid k),\mathbf{u}(k+i\mid k))$（可行序列需同时满足逐拍约束与无穷级数收敛），移位操作将变得毫不费力——无穷序列掐掉首项之后依然是一条完整的无穷序列，根本无需拼接任何尾巴 [陈虹, 2013]！

<a id="thm-mpc-adv-infhorizon"></a>

> [!WARNING]
> **定理 26.1：无穷时域约束最优控制的递归可行性与渐近稳定性**
>
> 设阶段代价满足 $\ell(\mathbf{x},\mathbf{u})=\|\mathbf{x}\|_{\mathbf{Q}}^2+\|\mathbf{u}\|_{\mathbf{R}}^2$（$\mathbf{Q}\succ\mathbf{0},\,\mathbf{R}\succ\mathbf{0}$），若在初始时刻 $k=0$ 无穷时域约束优化问题存在有限代价最优解，则对标称闭环系统：(i) 后续一切时刻 $k\ge 1$ 问题均保持可行；(ii) 平衡原点渐近稳定（当 $J_{\infty}^{\star}$ 在原点连续时） [陈虹, 2013; Rawlings et al., 2020]。

> [!NOTE]
> **证明**
>
> 设时刻 $k$ 的无穷最优序列为 $\mathbf{U}_k^{\star}=\{\mathbf{u}^{\star}(k\mid k),\mathbf{u}^{\star}(k+1\mid k),\dots\}$，标称一步转移到达 $\mathbf{x}(k+1)=\mathbf{x}^{\star}(k+1\mid k)$。直接取纯移位序列 $\widetilde{\mathbf{U}}_{k+1}=\{\mathbf{u}^{\star}(k+1\mid k),\mathbf{u}^{\star}(k+2\mid k),\dots\}$：其轨迹与 $k$ 时刻最优轨迹后半段逐拍重合，逐拍约束自然满足，且无穷级数代价精确少掉首项：
>
>
> $$
> \widetilde{J}_{k+1}=J_{\infty}^{\star}\bigl(\mathbf{x}(k)\bigr)-\ell\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr)<\infty.
> $$
>
>
> 故 $\widetilde{\mathbf{U}}_{k+1}$ 可行，归纳证得 (i)；再由最优不劣于候选式式 [(26.5)](#eq-mpc-adv-suboptimality)立得贝尔曼下降不等式：
>
>
> $$
> J_{\infty}^{\star}\bigl(\mathbf{x}(k+1)\bigr)\;\le\;J_{\infty}^{\star}\bigl(\mathbf{x}(k)\bigr)-\ell\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr)
>     \;\le\;J_{\infty}^{\star}\bigl(\mathbf{x}(k)\bigr)-\|\mathbf{x}(k)\|_{\mathbf{Q}}^2 .
> $$
>
>
> 因 $J_{\infty}^{\star}(\mathbf{0})=0$ 且对非零状态满足 $J_{\infty}^{\star}(\mathbf{x})\ge\|\mathbf{x}\|_{\mathbf{Q}}^2>0$，由离散李雅普诺夫稳定性定理即得渐近稳定。

无穷时域之所以天然稳定，是因为没有任何一拍未来可以逃出无穷级数的惩罚视野；然而无穷维约束规划在通用计算机上无法直接数值求解。工程实现一旦截断在有限步数 $P$，就把无穷级数硬生生劈成了两截 [席裕庚, 2013]：

<a id="eq-mpc-adv-tailsplit"></a>

$$
J_{\infty}(k)\;=\;\underbrace{\sum_{i=0}^{P-1}\ell\bigl(\mathbf{x}(k+i\mid k),\mathbf{u}(k+i\mid k)\bigr)}_{\text{有限窗口内：显式数值优化}}
    \;+\;\underbrace{\sum_{i=P}^{\infty}\ell\bigl(\mathbf{x}(k+i\mid k),\mathbf{u}(k+i\mid k)\bigr)}_{\eqqcolon\, J_{P,\infty}(k)\ \text{窗口外无穷余项}} . \tag{26.6}
$$

有限时域 MPC 的全部稳定性设计，本质上都是围绕**如何用窗口末端的有限维终端项 $(F,\mathcal{X}_f)$ 精确等效或从上方包络住无穷余项 $J_{P,\infty}(k)$** 展开的 [席裕庚, 2013; Mayne et al., 2000]。

<a id="sec-mpc-adv-routes"></a>
## 线性约束系统上的三条终端镇定演进路线
本节针对受多面体约束 $\mathbf{x}\in\mathcal{X}$、$\mathbf{u}\in\mathcal{U}$（均包含原点为内点）的线性定常系统 $\mathbf{x}(k+1)=\mathbf{A}\mathbf{x}(k)+\mathbf{B}\mathbf{u}(k)$，由浅入深走通三条经典终端设计路线，亲眼见证移位—拼接证明如何从“续零输入”演进到“续局部负反馈律”。

<a id="sec-mpc-adv-tail"></a>
### 路线一：开环渐近稳定对象的自由滑行李雅普诺夫终端代价
当开环矩阵 $\mathbf{A}$ 自身 Schur 稳定（$\rho(\mathbf{A})<1$）且仅含输入约束 $\mathbf{u}\in\mathcal{U}$（暂不设状态硬约束，即 $\mathcal{X}=\mathbb{R}^n$）时，可以在有限控制时域 $M$ 之后直接令未来输入恒为零：$\mathbf{u}(k+i\mid k)=\mathbf{0}$（$\forall i\ge M$） [陈虹, 2013; Rawlings et al., 2020]。从第 $M$ 拍末端状态 $\mathbf{x}_M\coloneqq\mathbf{x}(k+M\mid k)$ 起，系统沿 $\mathbf{x}(k+M+i\mid k)=\mathbf{A}^i\mathbf{x}_M$ 自由衰减至原点，无穷尾部代价可闭合求和为二次型：

$$
J_{M,\infty}
    =\sum_{i=0}^{\infty}\bigl\|\mathbf{A}^{i}\mathbf{x}_M\bigr\|_{\mathbf{Q}}^2
    =\mathbf{x}_M^{\top}\Bigl(\sum_{i=0}^{\infty}(\mathbf{A}^{\top})^{i}\mathbf{Q}\mathbf{A}^{i}\Bigr)\mathbf{x}_M
    \eqqcolon \mathbf{x}_M^{\top}\mathbf{P}_f\,\mathbf{x}_M ,
$$

其中对称正定矩阵 $\mathbf{P}_f\succ\mathbf{0}$ 唯一满足离散**李雅普诺夫方程**（[第 11 章](11_李雅普诺夫稳定性基础.md)）：

<a id="eq-mpc-adv-lyapeq"></a>

$$
\mathbf{P}_f \;=\; \mathbf{Q} + \mathbf{A}^{\top}\mathbf{P}_f \mathbf{A} . \tag{26.7}
$$

<a id="thm-mpc-adv-stabletail"></a>

> [!WARNING]
> **定理 26.2：开环稳定对象准无穷预测时域 MPC 的全局渐近稳定性**
>
> 设 $\rho(\mathbf{A})<1$，$\mathbf{P}_f\succ\mathbf{0}$ 为离散李雅普诺夫方程式 [(26.7)](#eq-mpc-adv-lyapeq)的唯一解。若优化问题采用有限控制时域 $M\ge 1$、终端代价 $F(\mathbf{x}_M)=\mathbf{x}_M^{\top}\mathbf{P}_f\mathbf{x}_M$ 且仅受紧凸输入约束 $\mathbf{u}\in\mathcal{U}$（$\mathbf{0}\in\mathcal{U}$），则对任意初态 $\mathbf{x}(0)\in\mathbb{R}^n$ 每一拍优化均可行，且标称闭环全局渐近稳定 [陈虹, 2013; Rawlings et al., 2020]。

> [!NOTE]
> **证明**
>
> 取移位续零候选序列 $\widetilde{\mathbf{U}}_{k+1}=\{\mathbf{u}^{\star}(k+1\mid k),\dots,\mathbf{u}^{\star}(k+M-1\mid k),\,\mathbf{0}\}$。因 $\mathbf{0}\in\mathcal{U}$ 且无状态硬约束，$\widetilde{\mathbf{U}}_{k+1}$ 天然可行。计算候选代价与 $J_M^{\star}(\mathbf{x}(k))$ 之差：中间 $M-1$ 步对消后，末端新增零输入阶段代价 $\|\mathbf{x}_M^{\star}\|_{\mathbf{Q}}^2$ 与终端代价变化 $\|\mathbf{A}\mathbf{x}_M^{\star}\|_{\mathbf{P}_f}^2-\|\mathbf{x}_M^{\star}\|_{\mathbf{P}_f}^2$ 之和恰为
>
>
> $$
> (\mathbf{x}_M^{\star})^{\top}\bigl(\mathbf{A}^{\top}\mathbf{P}_f\mathbf{A}+\mathbf{Q}-\mathbf{P}_f\bigr)\mathbf{x}_M^{\star}=0
> $$
>
>
> （由式式 [(26.7)](#eq-mpc-adv-lyapeq)恒为零！）。故 $J_M^{\star}(\mathbf{x}(k+1))\le\widetilde{J}_{k+1}=J_M^{\star}(\mathbf{x}(k))-\ell(\mathbf{x}(k),\mathbf{u}(k))\le J_M^{\star}(\mathbf{x}(k))-\|\mathbf{x}(k)\|_{\mathbf{Q}}^2$，全局渐近稳定证毕。

路线一的局限在于：一旦 $\mathbf{A}$ 含有单位圆上或圆外的不稳定特征值，零输入自由滑行发散，李雅普诺夫方程式 [(26.7)](#eq-mpc-adv-lyapeq)不再有正定解；若还存在状态硬约束 $\mathcal{X}$，也必须约束滑行轨迹不越界（即要求 $\mathbf{x}_M$ 进入输出容许集）。

<a id="sec-mpc-adv-eq"></a>
### 路线二：终端零状态等式约束
对开环不稳定对象，历史上最早提出的镇定手段（Kwon–Pearson 与 Keerthi–Gilbert [Rawlings et al., 2020]）是在窗口末端强加一条**终端零状态等式约束**：

<a id="eq-mpc-adv-zeroterm"></a>

$$
\mathbf{x}(k+P\mid k)=\mathbf{0}. \tag{26.8}
$$

既然第 $P$ 拍状态已被强制钉死在平衡原点，此后拼接零输入 $\tilde{\mathbf{u}}=\mathbf{0}$ 便使状态永远静止于原点（$\mathbf{f}(\mathbf{0},\mathbf{0})=\mathbf{0}$），窗口外的无穷余项 $J_{P,\infty}$ 精确等于零！

<a id="thm-mpc-adv-zeroterm"></a>

> [!WARNING]
> **定理 26.3：终端零等式约束 MPC 的递归可行性与渐近稳定性**
>
> 在优化问题式 [(26.2)](#eq-mpc-adv-ocp)中取终端代价 $F\equiv 0$、终端集 $\mathcal{X}_f=\{\mathbf{0}\}$（即附加等式约束式 [(26.8)](#eq-mpc-adv-zeroterm)）。若在 $k=0$ 时刻可行，则此后逐拍保持可行，且标称闭环在可行域 $\mathcal{X}_P$ 上渐近稳定 [陈虹, 2013; 席裕庚, 2013; Rawlings et al., 2020]。

> [!NOTE]
> **证明**
>
> 仍取移位续零候选序列 $\widetilde{\mathbf{U}}_{k+1}=\{\mathbf{u}^{\star}(k+1\mid k),\dots,\mathbf{u}^{\star}(k+P-1\mid k),\,\mathbf{0}\}$。因上一拍最优解已满足 $\mathbf{x}^{\star}(k+P\mid k)=\mathbf{0}$，拼接 $\tilde{\mathbf{u}}=\mathbf{0}\in\mathcal{U}$ 后新终端状态为 $\mathbf{f}(\mathbf{0},\mathbf{0})=\mathbf{0}$，继续满足终端等式约束与状态约束，递归可行性成立；同时末端新增阶段代价 $\ell(\mathbf{0},\mathbf{0})=0$，立得 $J_P^{\star}(\mathbf{x}(k+1))\le J_P^{\star}(\mathbf{x}(k))-\|\mathbf{x}(k)\|_{\mathbf{Q}}^2$，渐近稳定得证。

从逆向 Riccati 差分方程

<a id="eq-mpc-riccati-kkt"></a>

$$
\mathbf{P}(k+i-1)\;=\;\mathbf{Q}+\mathbf{A}^{\top}\mathbf{P}(k+i)\mathbf{A}
    -\mathbf{A}^{\top}\mathbf{P}(k+i)\mathbf{B}\bigl[\mathbf{B}^{\top}\mathbf{P}(k+i)\mathbf{B}+\mathbf{R}\bigr]^{-1}\mathbf{B}^{\top}\mathbf{P}(k+i)\mathbf{A} \tag{26.9}
$$

的极限视角看，终端零等式约束式 [(26.8)](#eq-mpc-adv-zeroterm)可视作将终端惩罚矩阵推向无穷大 $\mathbf{P}(k+P)\to\infty$（即信息矩阵 $\mathbf{P}(k+P)^{-1}=\mathbf{0}$）的极限情形 [陈虹, 2013]。（当系统仅有部分模态不稳定时，亦可作约旦/舒尔模态分解，仅对不稳定子空间施加终端零等式约束 $\widetilde{\mathbf{V}}_u\mathbf{x}(k+P\mid k)=\mathbf{0}$，而将稳定子空间的滑行代价按路线一计入终端二次型 [陈虹, 2013]。）

然而终端零等式约束式 [(26.8)](#eq-mpc-adv-zeroterm)付出了高昂的工程代价：第一，在受限输入下要求短短 $P$ 步内把状态分毫不差打回原点，将 $P$ 步可行域 $\mathcal{X}_P$ 切割得非常狭小（例如受限积分器 $|u|\le 1$ 在 $P=2$ 时仅剩 $|x|\le 2$）；第二，对一般非线性系统，点等式约束既破坏凸性又导致数值求解病态。自然的破局之道是将“单点原点 $\{\mathbf{0}\}$”松弛为一个具有正体积的“原点安全邻域 $\Omega$”。

<a id="sec-mpc-adv-ineq"></a>
### 路线三：终端不变椭球集与局部负反馈终端代价
借鉴双模预测控制（dual-mode MPC）的思想 [席裕庚, 2013; Mayne et al., 2000]：在线优化只需在 $P$ 步之内将状态赶进原点周围的一个安全邻域 $\mathbf{x}(k+P\mid k)\in\Omega$；一旦进入 $\Omega$，哪怕切换给一个离线设计好的线性负反馈律 $\mathbf{u}=-\mathbf{K}\mathbf{x}$ 接管，也能在不触碰任何输入与状态边界的前提下把状态平稳收敛回原点（注：按本部导言约定，此处统一采用负反馈记号 $\boldsymbol{\kappa}_f(\mathbf{x})=-\mathbf{K}\mathbf{x}$，对应闭环矩阵 $\mathbf{A}_K\coloneqq\mathbf{A}-\mathbf{B}\mathbf{K}$；若对照采用正号写法的文献如 Rawlings 等 [Rawlings et al., 2020]，仅差增益矩阵的整体符号翻转）。

<a id="lem-mpc-adv-ellipsoid"></a>

> [!NOTE]
> **引理 26.1：正不变且约束容许的终端椭球**
>
> 设 $(\mathbf{A},\mathbf{B})$ 可镇定，状态约束集 $\mathcal{X}$ 与输入约束集 $\mathcal{U}$ 均包含原点为其内部点。任取线性镇定负反馈增益 $\mathbf{K}$ 使闭环矩阵 $\mathbf{A}_K\coloneqq\mathbf{A}-\mathbf{B}\mathbf{K}$ Schur 稳定，并令对称正定矩阵 $\mathbf{P}_f\succ\mathbf{0}$ 为离散李雅普诺夫方程
>
>
> <a id="eq-mpc-adv-lyapK"></a>
>
> $$
> \mathbf{P}_f=\mathbf{A}_K^{\top}\mathbf{P}_f\mathbf{A}_K+\bigl(\mathbf{Q}+\mathbf{K}^{\top}\mathbf{R}\mathbf{K}\bigr) \tag{26.10}
> $$
>
>
> 的唯一解。则必存在水平集阈值 $\alpha>0$，使得椭球终端集 $\Omega(\alpha)\coloneqq\{\mathbf{x}\in\mathbb{R}^n:\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}\le\alpha\}$ 同时满足 [陈虹, 2013; Rawlings et al., 2020]： (i) $\Omega(\alpha)\subseteq\mathcal{X}$； (ii) 对一切 $\mathbf{x}\in\Omega(\alpha)$，局部负反馈输入容许 $-\mathbf{K}\mathbf{x}\in\mathcal{U}$； (iii) $\Omega(\alpha)$ 对闭环系统 $\mathbf{x}^+=\mathbf{A}_K\mathbf{x}$ 正不变（即 $\mathbf{x}\in\Omega(\alpha)\implies\mathbf{A}_K\mathbf{x}\in\Omega(\alpha)$）； (iv) 对一切 $\mathbf{x}\in\Omega(\alpha)$，终端二次型满足精确下降恒等式 $(\mathbf{A}_K\mathbf{x})^{\top}\mathbf{P}_f(\mathbf{A}_K\mathbf{x})-\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}=-\bigl(\|\mathbf{x}\|_{\mathbf{Q}}^2+\|-\mathbf{K}\mathbf{x}\|_{\mathbf{R}}^2\bigr)$。

> [!NOTE]
> **证明**
>
> 由式式 [(26.10)](#eq-mpc-adv-lyapK)对任意 $\mathbf{x}$ 取二次型立得 $(\mathbf{A}_K\mathbf{x})^{\top}\mathbf{P}_f(\mathbf{A}_K\mathbf{x})=\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}-\mathbf{x}^{\top}(\mathbf{Q}+\mathbf{K}^{\top}\mathbf{R}\mathbf{K})\mathbf{x}\le\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}$，故性质 (iv) 与任意 $\alpha>0$ 下的正不变性 (iii) 自动成立；又因 $\mathbf{0}\in\operatorname{int}(\mathcal{X})$ 且 $-\mathbf{K}\mathbf{0}=\mathbf{0}\in\operatorname{int}(\mathcal{U})$，由映射连续性及 $\mathbf{P}_f\succ\mathbf{0}$ 知当 $\alpha>0$ 充分小时椭球 $\Omega(\alpha)$ 必完整落入开邻域内部，从而满足 (i) 与 (ii)。

<a id="thm-mpc-adv-dualmode"></a>

> [!WARNING]
> **定理 26.4：带终端不变椭球与终端代价线性 MPC 的渐近稳定性**
>
> 在优化问题式 [(26.2)](#eq-mpc-adv-ocp)中配置终端代价 $F(\mathbf{x}_P)=\mathbf{x}_P^{\top}\mathbf{P}_f\mathbf{x}_P$ 与终端集约束 $\mathbf{x}(k+P\mid k)\in\Omega(\alpha)$，其中 $(\mathbf{K},\mathbf{P}_f,\alpha)$ 由[引理 26.1](#lem-mpc-adv-ellipsoid)确定。若初始时刻 $k=0$ 可行，则此后每一拍优化均保持可行，且标称闭环在可行域 $\mathcal{X}_P$ 上渐近稳定 [陈虹, 2013; Rawlings et al., 2020]。

> [!NOTE]
> **证明**
>
> 在时刻 $k+1$ 构造移位并拼接局部负反馈律的候选序列：
>
>
> $$
> \widetilde{\mathbf{U}}_{k+1}=\bigl\{\mathbf{u}^{\star}(k+1\mid k),\,\dots,\,\mathbf{u}^{\star}(k+P-1\mid k),\;-\mathbf{K}\,\mathbf{x}^{\star}(k+P\mid k)\bigr\}.
> $$
>
>
> 因上一拍终端状态满足 $\mathbf{x}_P^{\star}\coloneqq\mathbf{x}^{\star}(k+P\mid k)\in\Omega(\alpha)$，由[引理 26.1](#lem-mpc-adv-ellipsoid) (ii) 知拼接输入 $-\mathbf{K}\mathbf{x}_P^{\star}\in\mathcal{U}$，由 (iii) 与 (i) 知新终端状态 $\mathbf{A}_K\mathbf{x}_P^{\star}\in\Omega(\alpha)\subseteq\mathcal{X}$，故 $\widetilde{\mathbf{U}}_{k+1}$ 严格可行！比较代价差：重叠段对消后，末端新增阶段代价 $\|\mathbf{x}_P^{\star}\|_{\mathbf{Q}}^2+\|-\mathbf{K}\mathbf{x}_P^{\star}\|_{\mathbf{R}}^2$ 与终端代价增量 $\|\mathbf{A}_K\mathbf{x}_P^{\star}\|_{\mathbf{P}_f}^2-\|\mathbf{x}_P^{\star}\|_{\mathbf{P}_f}^2$ 之和由[引理 26.1](#lem-mpc-adv-ellipsoid) (iv) 精确抵消为零，故
>
>
> $$
> J_P^{\star}\bigl(\mathbf{x}(k+1)\bigr)\;\le\;\widetilde{J}_{k+1}\;=\;J_P^{\star}\bigl(\mathbf{x}(k)\bigr)-\ell\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr)\;\le\;J_P^{\star}\bigl(\mathbf{x}(k)\bigr)-\|\mathbf{x}(k)\|_{\mathbf{Q}}^2 ,
> $$
>
>
> 由李雅普诺夫定理即证闭环在 $\mathcal{X}_P$ 上渐近稳定（注意此处并不需要在进入 $\Omega(\alpha)$ 后人工切换控制器，MPC 在线优化器自己就会平滑收敛）。

<a id="sec-mpc-adv-framework"></a>
## 普适理论框架：Mayne 四条件公理与主稳定性定理
<a id="sec-mpc-adv-fourcond"></a>
### 终端三要素的四条相容公理 (A1)–(A4)
将上一节三条线性路线的证明抽象提炼，Mayne、Rawlings、Rao 与 Scokaert 于 2000 年总结出了适用于一般非线性受限系统的**终端三要素** $(\mathcal{X}_f,\,F,\,\boldsymbol{\kappa}_f)$ 四条相容公理，奠定了现代预测控制稳定性理论的公理化基石 [Mayne et al., 2000; 席裕庚, 2013]：

(A1) 终端集状态容许性  
$\mathcal{X}_f\subseteq\mathcal{X}$，$\mathcal{X}_f$ 为闭集且包含平衡原点 $\mathbf{0}\in\mathcal{X}_f$；

(A2) 局部控制律输入容许性  
对一切 $\mathbf{x}\in\mathcal{X}_f$，局部终端控制律满足 $\boldsymbol{\kappa}_f(\mathbf{x})\in\mathcal{U}$；

(A3) 终端集正不变性  
对一切 $\mathbf{x}\in\mathcal{X}_f$，受局部律驱动的一步后继状态留在终端集内：$\mathbf{f}\bigl(\mathbf{x},\boldsymbol{\kappa}_f(\mathbf{x})\bigr)\in\mathcal{X}_f$；

(A4) 终端局部控制李雅普诺夫下降性  
对一切 $\mathbf{x}\in\mathcal{X}_f$，终端代价沿局部闭环的一步减少量足以抵消该步阶段代价：

<a id="eq-mpc-adv-A4"></a>

$$
F\bigl(\mathbf{f}(\mathbf{x},\boldsymbol{\kappa}_f(\mathbf{x}))\bigr)-F(\mathbf{x})\;\le\;-\,\ell\bigl(\mathbf{x},\boldsymbol{\kappa}_f(\mathbf{x})\bigr). \tag{26.11}
$$

（注：部分教材如 Rawlings 等 [Rawlings et al., 2020]习惯将 (A1) 与 (A2) 合并写为第一条“$\mathcal{X}_f$ 上的状态与输入联合容许条件”，从而把正不变性与局部 CLF 下降依次编号为第二、三条；两套表述在数学上完全等价，本部各章统一采用职责更明晰的四条件编号 (A1)–(A4)。）

公理 (A4) 赋予了终端代价 $F(\mathbf{x})$ 明确的物理身份——它是局部律接管下无穷远余项代价的严格上界：

<a id="prop-mpc-a4"></a>

> [!NOTE]
> **命题 26.1：终端代价对无穷尾部代价的上界包络性质**
>
> 若终端三要素满足 (A2)、(A3)、(A4) 且 $F(\mathbf{x})\ge 0$，则对任意 $\mathbf{x}\in\mathcal{X}_f$，沿局部闭环 $\mathbf{x}_{i+1}=\mathbf{f}(\mathbf{x}_i,\boldsymbol{\kappa}_f(\mathbf{x}_i))$（$\mathbf{x}_0=\mathbf{x}$）恒有 [Mayne et al., 2000]：
>
>
> <a id="eq-mpc-a4"></a>
>
> $$
> F(\mathbf{x})\;\ge\;\sum_{i=0}^{\infty}\ell\bigl(\mathbf{x}_i,\boldsymbol{\kappa}_f(\mathbf{x}_i)\bigr). \tag{26.12}
> $$
>

> [!NOTE]
> **证明**
>
> 由 (A3) 知对一切 $i\ge 0$ 均有 $\mathbf{x}_i\in\mathcal{X}_f$。将式式 [(26.11)](#eq-mpc-adv-A4)从 $i=0$ 至 $T-1$ 望远镜累加得 $F(\mathbf{x}_T)-F(\mathbf{x}_0)\le-\sum_{i=0}^{T-1}\ell(\mathbf{x}_i,\boldsymbol{\kappa}_f(\mathbf{x}_i))$；利用 $F(\mathbf{x}_T)\ge 0$ 移项得 $\sum_{i=0}^{T-1}\ell(\mathbf{x}_i,\boldsymbol{\kappa}_f(\mathbf{x}_i))\le F(\mathbf{x}_0)$，令 $T\to\infty$ 即证式式 [(26.12)](#eq-mpc-a4)。

<a id="sec-mpc-adv-maintheorem"></a>
### MPC 主稳定性定理与次优热启动推论

<a id="thm-mpc-adv-main"></a>

> [!WARNING]
> **定理 26.5：带终端三要素 MPC 的递归可行性与渐近稳定性主定理**
>
> 设系统式 [(26.1)](#eq-mpc-adv-sys)与阶段代价连续，$\ell(\mathbf{x},\mathbf{u})\ge\alpha_1(\|\mathbf{x}\|)$（例如 $\ell(\mathbf{x},\mathbf{u})=\|\mathbf{x}\|_{\mathbf{Q}}^2+\|\mathbf{u}\|_{\mathbf{R}}^2$，$\mathbf{Q}\succ\mathbf{0},\,\mathbf{R}\succ\mathbf{0}$），终端三要素 $(\mathcal{X}_f,F,\boldsymbol{\kappa}_f)$ 满足公理 (A1)–(A4)，其中 $F$ 连续、$F(\mathbf{0})=0$ 且在 $\mathcal{X}_f$ 上满足 $0\le F(\mathbf{x})\le\alpha_2(\|\mathbf{x}\|)$（$\alpha_1,\alpha_2\in\mathcal{K}_{\infty}$，且 $\mathbf{0}\in\operatorname{int}(\mathcal{X}_f)$ 或最优值函数在原点连续），紧集假设保证极小值可达。若初始状态 $\mathbf{x}(0)\in\mathcal{X}_P$，则标称闭环系统式 [(26.3)](#eq-mpc-adv-cl)满足 [Mayne et al., 2000; Rawlings et al., 2020]：
>
> 1.  **递归可行性**：对一切 $k\ge 0$，优化问题 $\mathbb{P}_P(\mathbf{x}(k))$ 恒可行，即可行域 $\mathcal{X}_P$ 为闭环正不变集；
>
> 2.  **李雅普诺夫严格下降**：$J_P^{\star}\bigl(\mathbf{x}(k+1)\bigr)-J_P^{\star}\bigl(\mathbf{x}(k)\bigr)\le-\ell\bigl(\mathbf{x}(k),\boldsymbol{\kappa}_P(\mathbf{x}(k))\bigr)\le-\alpha_1(\|\mathbf{x}(k)\|)$；
>
> 3.  **大范围渐近稳定性**：平衡原点在 $\mathcal{X}_P$ 上渐近稳定，整个 $P$ 步可行域 $\mathcal{X}_P$ 均包含在吸引域之内。

> [!NOTE]
> **证明**
>
> 对任意 $\mathbf{x}(k)\in\mathcal{X}_P$，取移位拼接候选序列 $\widetilde{\mathbf{U}}_{k+1}=\{\mathbf{u}^{\star}(k+1\mid k),\dots,\mathbf{u}^{\star}(k+P-1\mid k),\,\boldsymbol{\kappa}_f(\mathbf{x}_P^{\star})\}$（其中 $\mathbf{x}_P^{\star}=\mathbf{x}^{\star}(k+P\mid k)\in\mathcal{X}_f$）。由 (A2)、(A3)、(A1) 依次确认拼接输入容许、新终端状态留驻 $\mathcal{X}_f$ 且满足状态约束，证得第 1 条；计算候选代价差：
>
>
> $$
> \widetilde{J}_{k+1}-J_P^{\star}\bigl(\mathbf{x}(k)\bigr)
>     =-\ell\bigl(\mathbf{x}(k),\boldsymbol{\kappa}_P(\mathbf{x}(k))\bigr)
>     +\underbrace{\ell\bigl(\mathbf{x}_P^{\star},\boldsymbol{\kappa}_f(\mathbf{x}_P^{\star})\bigr)
>     +F\bigl(\mathbf{f}(\mathbf{x}_P^{\star},\boldsymbol{\kappa}_f(\mathbf{x}_P^{\star}))\bigr)-F(\mathbf{x}_P^{\star})}_{\le\,0\ \text{（由公理 (A4)）}} ,
> $$
>
>
> 结合 $J_P^{\star}(\mathbf{x}(k+1))\le\widetilde{J}_{k+1}$ 证得第 2 条；在原点邻域 $\mathbf{x}\in\mathcal{X}_f$ 内，直接以局部律生成的 $P$ 步序列作为 $\mathbb{P}_P(\mathbf{x})$ 的可行候选，由望远镜求和知 $\alpha_1(\|\mathbf{x}\|)\le J_P^{\star}(\mathbf{x})\le F(\mathbf{x})\le\alpha_2(\|\mathbf{x}\|)$，夹逼出李雅普诺夫上下界，应用离散李雅普诺夫定理即证第 3 条。

（当阶段代价仅对受控输出正定、对全状态半正定时，只需补充零状态可检测性或输入/输出—状态稳定性 IOSS 假设，同样可由不变集或输入输出李雅普诺夫构造证得渐近稳定 [陈虹, 2013; Rawlings et al., 2020]。）

<a id="ex-mpc-adv-integrator"></a>

> [!TIP]
> **例 26.1：一维受限积分器上终端三要素与值函数下降的精确数值对账**
>
> 考察受限积分器 $x(k+1)=x(k)+u(k)$，$|u(k)|\le 1$，$Q=R=1$，$P=2$。按下一节 DARE 流水线配齐终端三要素：终端权重 $P_f=\Pi^{\star}=(1+\sqrt{5})/2\approx 1.618$，局部负反馈增益 $K=(\sqrt{5}-1)/2\approx 0.618$（即终端局部律为 $\kappa_f(x)=-Kx\approx -0.618x$），终端不变区间 $\mathcal{X}_f=\Omega=\{|x|\le 1.618\}$。
>
> 从初态 $x(k)=3\in\mathcal{X}_2=[-3.618,\,3.618]$ 起解：两步最优输入顶满负饱和 $u^{\star}(k\mid k)=-1$、$u^{\star}(k+1\mid k)=-1$，预测轨迹为 $3\to 2\to 1\in\Omega$，最优值函数为
>
>
> $$
> J_2^{\star}(3)=\underbrace{(3^2+1^2)}_{i=0}+\underbrace{(2^2+1^2)}_{i=1}+\underbrace{1.618\times 1^2}_{\text{终端项}}=10+5+1.618=16.618 .
> $$
>
>
> 执行首步到达 $x(k+1)=2$ 后重解：首步仍饱和在 $-1$，次步脱离饱和落回局部律 $-K\cdot 1=-0.618$，预测轨迹为 $2\to 1\to 0.382$，最优值函数降为
>
>
> $$
> J_2^{\star}(2)=(2^2+1^2)+(1^2+0.618^2)+1.618\times 0.382^2=5+1.382+0.236=6.618 .
> $$
>
>
> 核对下降量：$J_2^{\star}(2)-J_2^{\star}(3)=6.618-16.618=-10=-\ell(3,-1)$——此处移位拼接候选序列 $\{-1,\,-K\cdot 1\}$ 恰好就是 $k+1$ 拍的真实全局最优解，值函数一步精确跌落了首拍阶段代价 $10$！

<a id="rem-mpc-adv-suboptimal"></a>

> [!NOTE]
> **注记 26.4.2：次优 MPC 定理：实时求解器不必每拍算到精确最优**
>
> 复盘[定理 26.5](#thm-mpc-adv-main)的证明可以发现一个对嵌入式实时计算至关重要的推论：证明递归可行性与李雅普诺夫下降真正依赖的只是“所取解可行、且目标值不超过移位拼接候选值 $\widetilde{J}_{k+1}$”！因此，在线非线性规划或二次规划求解器即使受采样周期硬时限截断而未能收敛至精确极小点，只要以移位拼接序列 $\widetilde{\mathbf{U}}_{k+1}$ 作为热启动初值做哪怕一次可行下降迭代，闭环递归可行性与渐近稳定性依然严格成立 [Scokaert et al., 1999; Rawlings et al., 2020]。这正是[第 30 章](30_数值最优控制、显式MPC与工程实现.md)实时迭代（RTI）方法的稳定性根基。

<a id="sec-mpc-dp-recursion"></a>
### 动态规划后向递归、可行域单调嵌套与无穷性能界
固定满足 (A1)–(A4) 的终端三要素，令预测步数遍历 $j=0,1,\dots,P$，贝尔曼动态规划递归方程给出 [Rawlings et al., 2020; 席裕庚, 2013]：

<a id="eq-mpc-dp-recursion"></a>

$$
J_j^{\star}(\mathbf{x})\;=\;\min_{\mathbf{u}\in\mathcal{U}}\Bigl\{\ell(\mathbf{x},\mathbf{u})+J_{j-1}^{\star}\bigl(\mathbf{f}(\mathbf{x},\mathbf{u})\bigr)
    \;:\;\mathbf{f}(\mathbf{x},\mathbf{u})\in\mathcal{X}_{j-1}\Bigr\},
    \qquad J_0^{\star}=F ,\quad \mathcal{X}_0=\mathcal{X}_f . \tag{26.13}
$$

由于 $\mathcal{X}_f$ 满足控制不变性 (A2)–(A3)，必有 $\mathcal{X}_f\subseteq\mathcal{X}_1$，归纳立得**可行域单调嵌套链** [Rawlings et al., 2020]：

<a id="eq-mpc-feasible-nest"></a>

$$
\mathcal{X}_f\;\subseteq\;\mathcal{X}_1\;\subseteq\;\mathcal{X}_2\;\subseteq\;\cdots\;\subseteq\;\mathcal{X}_P\;\subseteq\;\cdots \tag{26.14}
$$

同时在任意固定状态 $\mathbf{x}\in\mathcal{X}_j$ 处，给 $j$ 步最优序列末端拼接一步 $\boldsymbol{\kappa}_f$ 即构成 $j+1$ 步可行序列，由 (A4) 立得**值函数关于时域的单调递减性** $J_{j+1}^{\star}(\mathbf{x})\le J_j^{\star}(\mathbf{x})$（$\forall\mathbf{x}\in\mathcal{X}_j$）。最后将主定理下降不等式从 $k=0$ 累加至 $k\to\infty$，便得到闭环实际付出的无穷累积代价的确定性上界 [席裕庚, 2013]：

<a id="eq-mpc-adv-subopt"></a>

$$
J_{\infty}^{\star}\bigl(\mathbf{x}(0)\bigr)\;\le\;J_{\infty}^{\mathrm{cl}}\bigl(\mathbf{x}(0)\bigr)\;\coloneqq\;\sum_{k=0}^{\infty}\ell\bigl(\mathbf{x}(k),\boldsymbol{\kappa}_P(\mathbf{x}(k))\bigr)
    \;\le\;J_P^{\star}\bigl(\mathbf{x}(0)\bigr). \tag{26.15}
$$

<a id="sec-mpc-terminal"></a>
## 终端三要素的系统化构造计算
<a id="sec-mpc-adv-pipeline"></a>
### 线性系统的五步 DARE 构造流水线与多面体最大容许集
对满足 $(\mathbf{A},\mathbf{B})$ 可镇定、$\mathbf{Q}\succ\mathbf{0}$、$\mathbf{R}\succ\mathbf{0}$ 的线性受限系统（多面体约束 $\mathcal{X},\mathcal{U}$ 均含原点为内点），终端三要素无需任何经验试凑，可按如下五步机械化算出 [Rawlings et al., 2020; 席裕庚, 2013]：

**第一步：求解离散代数 Riccati 方程（DARE）。**计算唯一对称正定镇定解 $\boldsymbol{\Pi}\succ\mathbf{0}$：

<a id="eq-mpc-dare"></a>

$$
\boldsymbol{\Pi} \;=\; \mathbf{A}^{\top}\boldsymbol{\Pi}\mathbf{A} - \mathbf{A}^{\top}\boldsymbol{\Pi}\mathbf{B}\bigl(\mathbf{R}+\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{B}\bigr)^{-1}\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{A} + \mathbf{Q} . \tag{26.16}
$$

**第二步：确定局部负反馈 LQR 增益。**取稳态负反馈增益矩阵

$$
\mathbf{K}\;=\;\bigl(\mathbf{R}+\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{B}\bigr)^{-1}\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{A},
$$

则局部闭环矩阵 $\mathbf{A}_K\coloneqq\mathbf{A}-\mathbf{B}\mathbf{K}$ 严格 Schur 稳定。

**第三步：设定终端代价与终端律，使 (A4) 精确取等号。**取 $F(\mathbf{x})=\mathbf{x}^{\top}\boldsymbol{\Pi}\mathbf{x}$（即 $\mathbf{P}_f=\boldsymbol{\Pi}$）及局部负反馈律 $\boldsymbol{\kappa}_f(\mathbf{x})=-\mathbf{K}\mathbf{x}$。将 $\mathbf{A}_K=\mathbf{A}-\mathbf{B}\mathbf{K}$ 展开并利用 $\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{A}=(\mathbf{R}+\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{B})\mathbf{K}$ 合并交叉项，DARE式 [(26.16)](#eq-mpc-dare)等价改写为闭环李雅普诺夫恒等式：

<a id="eq-mpc-dare-lyap"></a>

$$
\mathbf{A}_K^{\top}\boldsymbol{\Pi}\mathbf{A}_K-\boldsymbol{\Pi} \;=\; -\bigl(\mathbf{Q}+\mathbf{K}^{\top}\mathbf{R}\mathbf{K}\bigr), \tag{26.17}
$$

从而对一切 $\mathbf{x}\in\mathbb{R}^n$，公理 (A4) 严格取等号：

<a id="eq-mpc-a2-equality"></a>

$$
F\bigl(\mathbf{A}_K\mathbf{x}\bigr)-F(\mathbf{x})\;=\;\mathbf{x}^{\top}\bigl(\mathbf{A}_K^{\top}\boldsymbol{\Pi}\mathbf{A}_K-\boldsymbol{\Pi}\bigr)\mathbf{x}
    \;=\;-\,\ell\bigl(\mathbf{x},-\mathbf{K}\mathbf{x}\bigr). \tag{26.18}
$$

**第四步：利用水平集自动满足正不变性 (A3)。**对任意常数 $\alpha>0$，定义椭球水平集 $\Omega(\alpha)=\{\mathbf{x}:\mathbf{x}^{\top}\boldsymbol{\Pi}\mathbf{x}\le\alpha\}$；由式式 [(26.18)](#eq-mpc-a2-equality)知 $(\mathbf{A}_K\mathbf{x})^{\top}\boldsymbol{\Pi}(\mathbf{A}_K\mathbf{x})\le\mathbf{x}^{\top}\boldsymbol{\Pi}\mathbf{x}\le\alpha$，故正不变性 (A3) 对一切 $\alpha>0$ 无条件成立。

**第五步：解析求取内切最大椭球半径 $\alpha^{\star}$。**将状态约束 $\mathbf{x}\in\mathcal{X}$ 与局部负反馈输入约束 $-\mathbf{K}\mathbf{x}\in\mathcal{U}$ 合并写成 $L$ 条线性半空间不等式 $\mathbf{c}_j^{\top}\mathbf{x}\le b_j$（$b_j>0,\ j=1,\dots,L$）。由柯西—施瓦茨不等式，线性泛函在椭球 $\mathbf{x}^{\top}\boldsymbol{\Pi}\mathbf{x}\le\alpha$ 上的最大值为 $\max_{\mathbf{x}\in\Omega(\alpha)}\mathbf{c}_j^{\top}\mathbf{x}=\sqrt{\alpha\,\mathbf{c}_j^{\top}\boldsymbol{\Pi}^{-1}\mathbf{c}_j}$。令其对所有 $j=1,\dots,L$ 均不超过 $b_j$，立即得到解析的最大内切椭球阈值（几何相切见[图 26.2](#fig-mpc-terminal-ellipse)）：

<a id="eq-mpc-alpha-star"></a>

$$
\alpha^{\star}\;=\;\min_{j=1,\dots,L}\;\frac{b_j^{2}}{\mathbf{c}_j^{\top}\boldsymbol{\Pi}^{-1}\mathbf{c}_j}. \tag{26.19}
$$

<a id="fig-mpc-terminal-ellipse"></a>

![图 26.2](assets/fig_mpc_terminal_ellipse.svg)

*图 26.2：线性系统终端椭球的设计几何：DARE 镇定解 $\boldsymbol{\Pi}$ 决定椭球主轴方向与内部闭环 $\mathbf{A}_K=\mathbf{A}-\mathbf{B}\mathbf{K}$ 的单调收缩流，最大阈值 $\alpha^{\star}$ 由式式 [(26.19)](#eq-mpc-alpha-star)精确扩张至与联合约束多面体 $\mathcal{X}\cap\{\mathbf{x}:-\mathbf{K}\mathbf{x}\in\mathcal{U}\}$ 的最近超平面相切。*

以一维受限积分器 $A=B=1, Q=R=1, |u|\le 1$ 检验上述五步：标量 DARE $\Pi^2-\Pi-1=0$ 给出 $\Pi=(1+\sqrt{5})/2\approx 1.618$，稳态负反馈增益为 $K=\Pi/(1+\Pi)=(\sqrt{5}-1)/2\approx 0.618$（局部律 $\kappa_f(x)=-0.618x$）；输入约束 $|-Kx|\le 1$ 对应 $c_{1,2}=\pm K, b_{1,2}=1$，代入式式 [(26.19)](#eq-mpc-alpha-star)得 $\alpha^{\star}=1/(K^2/\Pi)=\Pi/K^2=2+\sqrt{5}\approx 4.236$，故终端集为 $\Omega(\alpha^{\star})=\{\Pi x^2\le 4.236\}=\{|x|\le 1.618\}$，与[例 26.1](#ex-mpc-adv-integrator)完全吻合。

<a id="rem-mpc-adv-terminalchoices"></a>

> [!NOTE]
> **注记 26.5.1：多面体最大约束容许不变集 $\mathcal{O}_{\infty}$ 与在线 QP / QCQP 求解器类型之辨**
>
> 在将上述终端构造部署到多维线性系统（$n\ge 2$）时，有一项直接决定在线求解器类型的结构差异必须高度重视 [Rawlings et al., 2020]：
>
> 1.  **多维椭球终端约束会把在线 QP 升级为 QCQP/SOCP**：一维积分器算例中二次不等式 $\Pi x^2\le\alpha^{\star}$ 碰巧开方退化为两条线性界 $|x|\le 1.618$，掩盖了约束的曲率；而在 $n\ge 2$ 的多维系统中，椭球终端约束 $\mathbf{x}(k+P\mid k)^{\top}\boldsymbol{\Pi}\mathbf{x}(k+P\mid k)\le\alpha^{\star}$ 是一条真正的**凸二次不等式约束**，它会使在线优化问题脱离[第 25 章](25_约束预测控制与在线二次规划.md)的标准线性不等式二次规划（QP），升级为二次约束二次规划（QCQP）或二阶锥规划（SOCP）！
>
> 2.  **Gilbert–Tan 多面体最大约束容许不变集 $\mathcal{O}_{\infty}$ 既更大又保持标准凸 QP**：对同一套 $(\mathbf{K},\boldsymbol{\Pi})$，我们完全可以改取局部闭环 $\mathbf{A}_K=\mathbf{A}-\mathbf{B}\mathbf{K}$ 的**最大约束容许正不变集**
>
>
> $$
> \mathcal{O}_{\infty}\;\coloneqq\;\bigl\{\mathbf{x}\in\mathbb{R}^n:\ \mathbf{A}_K^{i}\mathbf{x}\in\mathcal{X},\ -\mathbf{K}\mathbf{A}_K^{i}\mathbf{x}\in\mathcal{U},\ \forall i=0,1,2,\dots\bigr\}.
> $$
>
>
>     根据 Gilbert 与 Tan 的经典定理，当 $\mathbf{A}_K$ Schur 稳定、$\mathcal{X}$ 与 $\mathcal{U}$ 有界（或可观）且原点位于 $\mathcal{O}_0\coloneqq\{\mathbf{x}:\mathbf{c}_j^{\top}\mathbf{x}\le b_j,\ j=1,\dots,L\}$ 内部时，$\mathcal{O}_{\infty}$ 是**有限生成凸多面体**：离线从 $t=0$ 起逐拍通过 $L$ 个小线性规划检验第 $t+1$ 步约束 $\mathbf{c}_j^{\top}\mathbf{A}_K^{t+1}\mathbf{x}\le b_j$ 在当前交集 $\mathcal{O}_t$ 上是否全部冗余；一旦在某有限步 $t^{\star}$ 全部冗余即停机得 $\mathcal{O}_{\infty}=\mathcal{O}_{t^{\star}}=\{\mathbf{x}:\mathbf{F}_f\mathbf{x}\le\mathbf{g}_f\}$！选择 $\mathcal{X}_f=\mathcal{O}_{\infty}$ 兼得双重红利：一方面它包含了一切不变椭球（$\Omega(\alpha^{\star})\subseteq\mathcal{O}_{\infty}$，且在 $\mathcal{O}_{\infty}$ 内 MPC 控制律恒等于 $-\mathbf{K}\mathbf{x}$），另一方面终端约束保持纯线性不等式 $\mathbf{F}_f\mathbf{x}(k+P\mid k)\le\mathbf{g}_f$，使在线优化原封不动地留在高效凸 QP 框架之内 [Rawlings et al., 2020]。
>
> 3.  **切忌脱离公理 (A4) 随意手调终端权重 $\mathbf{P}_f$**：若不求解李雅普诺夫或 Riccati 方程而随意指定一个终端权重矩阵，(A4) 未必成立——正如[第 22 章](22_预测控制思想与滚动优化原理.md)那个二阶非最小相位反例所示，即便附上了正定终端权重 $\mathbf{P}_f=\mathbf{Q}$，因违反 (A4)，在 $P=5$ 时照样导致闭环发散！

<a id="sec-mpc-adv-qih"></a>
### 光滑非线性系统：Chen–Allgöwer 准无限时域缩椭球法
当对象为光滑非线性系统时，在平衡原点处做雅可比线性化可得 $(\mathbf{A},\mathbf{B})$ 与局部负反馈律 $\boldsymbol{\kappa}_f(\mathbf{x})=-\mathbf{K}\mathbf{x}$，但在终端邻域内实际运行的是带高阶非线性余项的闭环动力学（以下按陈虹与 Allgöwer 的原始连续时间表述 $\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},\mathbf{u})$ 说明，离散时间版本完全平行，完整展开见[第 27 章](27_非线性模型预测控制.md)） [Chen et al., 1998; 陈虹, 2013]：$\mathbf{f}(\mathbf{x},-\mathbf{K}\mathbf{x})=\mathbf{A}_K\mathbf{x}+\boldsymbol{\phi}(\mathbf{x})$，其中 $\mathbf{A}_K=\mathbf{A}-\mathbf{B}\mathbf{K}$ Hurwitz 稳定，高阶余项满足 $\|\boldsymbol{\phi}(\mathbf{x})\|/\|\mathbf{x}\|\to 0$（当 $\|\mathbf{x}\|\to 0$）。

为防止远离原点时高阶余项 $\boldsymbol{\phi}(\mathbf{x})$ 破坏李雅普诺夫下降性，选取正标量衰减余量参数 $\kappa\in(0,\,-\max_i\operatorname{Re}\lambda_i(\mathbf{A}_K))$（注意区分标量余量 $\kappa$ 与控制律映射 $\boldsymbol{\kappa}_f$），求解带稳定裕度的连续时间李雅普诺夫方程 [Chen et al., 1998; 陈虹, 2013]：

$$
\bigl(\mathbf{A}_K+\kappa\mathbf{I}_n\bigr)^{\top}\mathbf{P}_f+\mathbf{P}_f\bigl(\mathbf{A}_K+\kappa\mathbf{I}_n\bigr)\;=\;-\bigl(\mathbf{Q}+\mathbf{K}^{\top}\mathbf{R}\mathbf{K}\bigr).
$$

沿真实非线性局部闭环求 $F(\mathbf{x})=\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}$ 的时间导数，得 $\dot{F}(\mathbf{x})=-\mathbf{x}^{\top}(\mathbf{Q}+\mathbf{K}^{\top}\mathbf{R}\mathbf{K})\mathbf{x}-2\kappa\,\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}+2\mathbf{x}^{\top}\mathbf{P}_f\boldsymbol{\phi}(\mathbf{x})$。由于高阶余项是二次以上小量，必存在正阈值 $\alpha_{\mathrm{nl}}>0$，使得在椭球 $\Omega(\alpha_{\mathrm{nl}})$ 内恒有 $2\mathbf{x}^{\top}\mathbf{P}_f\boldsymbol{\phi}(\mathbf{x})\le 2\kappa\,\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x}$，从而预留的裕度项把非线性扰动彻底压制，恢复严格局部 CLF 不等式 $\dot{F}(\mathbf{x})\le-\ell(\mathbf{x},-\mathbf{K}\mathbf{x})$；最终取 $\alpha=\min(\alpha_{\mathrm{nl}},\,\alpha^{\star})$ 即同时满足 (A1)–(A4)！

<a id="thm-mpc-chen-allgower"></a>

> [!WARNING]
> **定理 26.6：Chen–Allg\"ower 准无限时域非线性 MPC 的标称稳定性**
>
> 设连续时间非线性系统 $\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},\mathbf{u})$ 二阶连续可微、$\mathbf{f}(\mathbf{0},\mathbf{0})=\mathbf{0}$，原点雅可比线性化可镇定，终端三要素 $(-\mathbf{K},\,\mathbf{x}^{\top}\mathbf{P}_f\mathbf{x},\,\Omega(\alpha))$ 按上述带余量李雅普诺夫缩椭球法构造。若初始时刻开环最优控制问题可行，则后续采样时刻递归可行，且标称非线性闭环渐近稳定 [Chen et al., 1998; 陈虹, 2013]。

<a id="sec-mpc-noterminal"></a>
## 无显式终端约束时的稳定性：最小时域与次优性界
显式终端约束虽能给出简洁的稳定性证明，但在高维非线性或快速嵌入式系统中可能压缩吸引域或增加约束处理开销。工业界大量运行的预测控制器既不设终端集约束，有时甚至不加终端代价，它们依靠“把预测时域 $P$ 选得足够长”实现稳定运行。本节用松弛动态规划理论严格界定“$P$ 究竟多长才够”。

<a id="sec-mpc-adv-costctrl"></a>
### 正不变子集上的指数代价可控性与 Grüne 次优指数
直觉上，当系统能够在容许输入下迅速压低阶段代价时，长窗口最优值函数 $J_P^{\star}$ 将紧密贴近无穷时域值函数 $J_{\infty}^{\star}$。在严格刻画这一性质时，必须特别注意**输入饱和约束对衰减速率的作用域限制**：在有界输入集 $\mathcal{U}$ 下，远离原点的大状态受饱和限制每拍至多按常数步幅线性回落，不可能在整个无界空间 $\mathbb{R}^n$ 上以同一个几何衰减率指数收敛！因此，指数代价可控性必须严格定义在给定的可行子集（特别是正不变水平集）之上 [Gr, 2009; Gr, 2017]。

<a id="def-mpc-cost-controllability"></a>

> [!TIP]
> **定义 26.1：子集上的指数代价可控性**
>
> 设 $S\subseteq\mathcal{X}$ 为包含原点的状态子集。称受约束系统在子集 $S$ 上**指数代价可控**，若存在常数 $C\ge 1$ 与衰减因子 $\sigma\in(0,1)$，使得从任意初态 $\mathbf{x}\in S$ 出发均存在一条全程满足状态与输入约束（$\mathbf{x}_i\in\mathcal{X},\,\mathbf{u}_i\in\mathcal{U}$）的无穷序列，其各拍阶段代价满足
>
>
> <a id="eq-mpc-cost-control"></a>
>
> $$
> \ell\bigl(\mathbf{x}_i,\mathbf{u}_i\bigr)\;\le\;C\,\sigma^{\,i}\,\ell^{\star}(\mathbf{x}),
>     \qquad i=0,1,2,\dots,\qquad \ell^{\star}(\mathbf{x})\coloneqq\min_{\mathbf{u}\in\mathcal{U}}\ell(\mathbf{x},\mathbf{u}). \tag{26.20}
> $$
>

对任意子时域长度 $j\ge 1$，将式式 [(26.20)](#eq-mpc-cost-control)前 $j$ 项求和，即得无终端代价（$F\equiv 0$）时有限时域最优值函数在 $S$ 上的线性增长上界：$\ell^{\star}(\mathbf{x})\le J_j^{\star}(\mathbf{x})\le\gamma_j\,\ell^{\star}(\mathbf{x})$，其中有界序列为 $\gamma_j\coloneqq C\dfrac{1-\sigma^{j}}{1-\sigma}$（$j\ge 1$）。借助这一上下界夹逼，Grüne 的松弛动态规划定理给出了完全不依赖终端三要素的闭式稳定性判据 [Gr, 2009; Gr, 2017]：

<a id="thm-mpc-gruene"></a>

> [!WARNING]
> **定理 26.7：无终端配料 MPC 的 Gr\"une 次优指数与稳定性定理**
>
> 设优化问题不设终端代价与终端约束（$F\equiv 0$、$\mathcal{X}_f=\mathcal{X}$），且在值函数子水平集 $S=\{\mathbf{x}\in\mathcal{X}_P:J_P^{\star}(\mathbf{x})\le\bar{V}\}$ 上系统满足参数为 $(C,\sigma)$ 的指数代价可控性（式式 [(26.20)](#eq-mpc-cost-control)）及一步后继状态可行性。记 $\gamma_i=C(1-\sigma^i)/(1-\sigma)$，定义**次优指数**（suboptimality index）：
>
>
> <a id="eq-mpc-alpha-N"></a>
>
> $$
> \alpha_P \;=\; 1-\frac{(\gamma_P-1)\displaystyle\prod_{i=2}^{P}(\gamma_i-1)}
>     {\displaystyle\prod_{i=2}^{P}\gamma_i-\prod_{i=2}^{P}(\gamma_i-1)}. \tag{26.21}
> $$
>
>
> 若预测时域 $P\ge 2$ 足够长使得 $\alpha_P\in(0,1]$，则子水平集 $S$ 对无终端配料 MPC 闭环正不变，值函数沿 $S$ 内的闭环轨迹满足松弛李雅普诺夫下降不等式
>
>
> $$
> J_P^{\star}\bigl(\mathbf{x}(k+1)\bigr)\;\le\;J_P^{\star}\bigl(\mathbf{x}(k)\bigr)-\alpha_P\,\ell\bigl(\mathbf{x}(k),\boldsymbol{\kappa}_P(\mathbf{x}(k))\bigr),
> $$
>
>
> 从而平衡原点在 $S$ 上渐近稳定，且对一切 $\mathbf{x}(0)\in S$ 具有无穷时域次优性能保证 [Gr, 2009; Gr, 2017]：
>
>
> <a id="eq-mpc-perf-bound"></a>
>
> $$
> J_{\infty}^{\mathrm{cl}}\bigl(\mathbf{x}(0)\bigr)\;\le\;\alpha_P^{-1}\,J_{\infty}^{\star}\bigl(\mathbf{x}(0)\bigr). \tag{26.22}
> $$
>

我们用受限一维积分器（$x^+=x+u,\,|u|\le 1,\,Q=R=1$）把局部未饱和域与大初值饱和域的定量差异算个明白：

- **局部未饱和不变域 $|x|\le 1.618$**：在此区间内，稳态局部负反馈律 $u=-Kx\approx -0.618x$ 全程满足 $|u|\le 1$ 而不饱和，闭环状态按 $A_K=1-K\approx 0.382$ 几何收缩，故式式 [(26.20)](#eq-mpc-cost-control)精确取局部参数 $C=1+K^2=(5-\sqrt{5})/2\approx 1.382$、$\sigma=A_K^2\approx 0.146$（因 $\ell^{\star}(x)=x^2$）。由此算得 $\gamma_2\approx 1.584$、$\gamma_3\approx 1.613$，代入式式 [(26.21)](#eq-mpc-alpha-N)立得 $\alpha_2\approx 0.659>0$、$\alpha_3\approx 0.900$！这意味着在未饱和吸引域内，哪怕不加任何终端代价与终端约束，仅取 $P=2$ 已严格保证渐近稳定，取 $P=3$ 时闭环累积性能亏损更不超过无穷时域全局最优的 $\alpha_3^{-1}-1\approx 11.1\%$。

- **大状态输入饱和区的尺度效应**：一旦初态远超饱和边界（$|x|\gg 1.618$），由于 $|u|\le 1$ 使状态每拍至多回落 $1$，不可能继续套用局部未饱和常数 $(1.382,0.146)$！实算 $P=2, F\equiv 0$ 时的真实一步相对下降比 $\bigl(J_2^{\star}(x)-J_2^{\star}(x^+)\bigr)/\ell(x,\kappa_2(x))$ 可见：在 $|x|\le 2$ 内该比值恒为 $0.900$，而在 $|x|=5$ 处因饱和拖累已跌至 $16/26\approx 0.615<\alpha_2$，到 $|x|=10$ 处更跌至 $36/101\approx 0.356$。这清晰印证了[定理 26.7](#thm-mpc-gruene)的区域性本质：在有界输入下若要把更大的有界水平集 $\{|x|\le R\}$ 纳入保证范围，必须匹配随半径 $R$ 增大的可控常数 $C(R)$，并相应拉长预测时域 $P$ 才能维持 $\alpha_P>0$（同时这也从反面呼应了[第 22 章](22_预测控制思想与滚动优化原理.md)那个二阶非最小相位失稳例：它在 $P=5$ 时既然实际发散，其对应次优指数必然满足 $\alpha_5\le 0$）。

<a id="sec-mpc-adv-implicit"></a>
### 隐式终端约束：通过放大终端代价权重免除显式终端集
Limón 等人提出了另一条无需显式施加终端集不等式的优雅路线 [Lim'o, 2006; Rawlings et al., 2020]：保留满足 (A1)–(A4) 的局部终端代价 $F(\mathbf{x})=\mathbf{x}^{\top}\boldsymbol{\Pi}\mathbf{x}$，将其乘以放大因子 $\beta\ge 1$ 变为 $\beta F(\mathbf{x})$，同时从在线 QP 中彻底删去显式终端约束 $\mathbf{x}(k+P\mid k)\in\Omega(\alpha)$！由于 $\beta\ge 1$ 只把终端代价的一步下降量放大 $\beta$ 倍，公理 (A4) 在 $\Omega(\alpha)$ 内依然充裕成立；至于没有显式约束如何保证最优预测末端自动落回 $\Omega(\alpha)$，机理在于“重罚之下必进安全区”：设在椭球 $\Omega(\alpha)$ 外部每拍阶段代价至少有正下界 $\ell^{\star}(\mathbf{x})>d>0$，若某条最优轨迹连末端都留在 $\Omega(\alpha)$ 之外，则其前 $P$ 拍必然全程滞留于椭球之外，总代价必超过 $Pd+\beta\alpha$。逆否命题立刻给出正不变吸引域

$$
\Gamma_P^{\beta}\;\coloneqq\;\bigl\{\mathbf{x}\in\mathcal{X}_P:\ J_P^{\star}(\mathbf{x})\le P\,d+\beta\,\alpha\bigr\},
$$

只要初态落在 $\Gamma_P^{\beta}$ 之内，在线无终端约束 QP 的最优末端必自动跳进 $\Omega(\alpha)$，主稳定性定理原封不动生效，且吸引域随权重倍数 $\beta$ 的增大而单调扩张 [Lim'o, 2006; Rawlings et al., 2020]！

<a id="sec-mpc-economic"></a>
## 经济型 MPC：非正定阶段代价、耗散性与旋转代价
<a id="sec-mpc-adv-econwhy"></a>
### 从稳态跟踪到直接经济指标优化
前文所有推导均假定阶段代价在期望平衡点处取零且严格正定（跟踪/调节型 MPC）。然而在化工反应产率最大化、建筑暖通分时电价节能或机器人巡航比能耗极小化问题中，真实的**经济阶段代价** $\ell_e(\mathbf{x},\mathbf{u})$ 直接度量物理能耗或负收益，在最优稳态工作点

<a id="eq-mpc-adv-econss"></a>

$$
(\mathbf{x}_s,\mathbf{u}_s)\;=\;\arg\min_{(\mathbf{x},\mathbf{u})}\bigl\{\ell_e(\mathbf{x},\mathbf{u})\;:\;\mathbf{x}=\mathbf{f}(\mathbf{x},\mathbf{u}),\ \mathbf{x}\in\mathcal{X},\ \mathbf{u}\in\mathcal{U}\bigr\} \tag{26.23}
$$

处既不为零，也绝非正定（在 $(\mathbf{x}_s,\mathbf{u}_s)$ 一侧甚至存在瞬时开销比稳态更低的区域） [Rawlings et al., 2020]。**经济型 MPC**（Economic MPC）不经由双层跟踪折算，而是直接将 $\ell_e(\mathbf{x},\mathbf{u})$ 作为滚动阶段代价在线极小化。

在最简明的终端稳态等式设置 $\mathbf{x}(k+P\mid k)=\mathbf{x}_s$ 下，移位拼接稳态输入 $\tilde{\mathbf{u}}=\mathbf{u}_s$ 依然保证递归可行，但移位代价差多出了非零稳态项 [Angeli et al., 2012; Rawlings et al., 2020]：

<a id="eq-mpc-adv-econdescent"></a>

$$
J_P^{\star}\bigl(\mathbf{x}(k+1)\bigr)\;\le\;J_P^{\star}\bigl(\mathbf{x}(k)\bigr)-\ell_e\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr)+\ell_e(\mathbf{x}_s,\mathbf{u}_s). \tag{26.24}
$$

由于暂态期间可能出现 $\ell_e(\mathbf{x}(k),\mathbf{u}(k))<\ell_e(\mathbf{x}_s,\mathbf{u}_s)$，原始经济值函数 $J_P^{\star}$ 可以沿闭环上升，不再是李雅普诺夫函数；但将式式 [(26.24)](#eq-mpc-adv-econdescent)沿时间轴望远镜取平均，立即导出渐近平均性能保底性质：

<a id="prop-mpc-adv-avgperf"></a>

> [!NOTE]
> **命题 26.2：经济型 MPC 的长期平均性能上界**
>
> 设经济代价 $\ell_e$ 在紧约束集上有下界，附加终端约束 $\mathbf{x}(k+P\mid k)=\mathbf{x}_s$ 且初始可行，则闭环轨迹的渐近时间平均经济开销不劣于最优稳态开销 [Angeli et al., 2012; Rawlings et al., 2020]：
>
>
> $$
> \limsup_{T\to\infty}\;\frac{1}{T}\sum_{k=0}^{T-1}\ell_e\bigl(\mathbf{x}(k),\mathbf{u}(k)\bigr)\;\le\;\ell_e(\mathbf{x}_s,\mathbf{u}_s).
> $$
>

<a id="sec-mpc-adv-dissip"></a>
### 严格耗散性与旋转代价李雅普诺夫归约
仅靠[命题 26.2](#prop-mpc-adv-avgperf)尚不足以排除闭环围绕 $\mathbf{x}_s$ 做周期性极限环振荡（事实上，若周期振荡的平均收益真高于定常稳态，经济 MPC 主动跑上极限环恰恰是合乎经济理性的！）。判定“稳态运行严格优于一切非平凡周期运行”的充要桥梁正是**严格耗散性** [Diehl et al., 2011; Angeli et al., 2012]：

<a id="def-mpc-dissipativity"></a>

> [!TIP]
> **定义 26.2：关于经济供给率的严格耗散性**
>
> 称系统 $\mathbf{x}^+=\mathbf{f}(\mathbf{x},\mathbf{u})$ 关于供给率 $s(\mathbf{x},\mathbf{u})\coloneqq\ell_e(\mathbf{x},\mathbf{u})-\ell_e(\mathbf{x}_s,\mathbf{u}_s)$ **严格耗散**，若存在有界存储函数 $\lambda:\mathcal{X}\to\mathbb{R}$（规范化为 $\lambda(\mathbf{x}_s)=0$）与 $\mathcal{K}_{\infty}$ 类函数 $\rho$，使得对一切容许对 $(\mathbf{x},\mathbf{u})\in\mathcal{X}\times\mathcal{U}$ 满足耗散不等式：
>
>
> <a id="eq-mpc-dissipativity"></a>
>
> $$
> \lambda\bigl(\mathbf{f}(\mathbf{x},\mathbf{u})\bigr)-\lambda(\mathbf{x})\;\le\;\ell_e(\mathbf{x},\mathbf{u})-\ell_e(\mathbf{x}_s,\mathbf{u}_s)\;-\;\rho\bigl(\|\mathbf{x}-\mathbf{x}_s\|\bigr). \tag{26.25}
> $$
>

一旦严格耗散性成立，引入叠加了存储势能差的**旋转阶段代价**（rotated stage cost） [Diehl et al., 2011]：

<a id="eq-mpc-rotated-cost"></a>

$$
\tilde{\ell}(\mathbf{x},\mathbf{u})\;\coloneqq\;\ell_e(\mathbf{x},\mathbf{u})-\ell_e(\mathbf{x}_s,\mathbf{u}_s)+\lambda(\mathbf{x})-\lambda\bigl(\mathbf{f}(\mathbf{x},\mathbf{u})\bigr), \tag{26.26}
$$

即可在不改动任何在线控制指令的前提下把经济型 MPC 精确还原为标准正定 MPC：

<a id="thm-mpc-rotated"></a>

> [!WARNING]
> **定理 26.8：旋转代价等价归约定理**
>
> 设系统严格耗散且附加终端等式约束 $\mathbf{x}(k+P\mid k)=\mathbf{x}_s$，则：(i) 旋转代价对稳态 $\mathbf{x}_s$ 严格正定，即 $\tilde{\ell}(\mathbf{x},\mathbf{u})\ge\rho(\|\mathbf{x}-\mathbf{x}_s\|)$ 且 $\tilde{\ell}(\mathbf{x}_s,\mathbf{u}_s)=0$；(ii) 在固定初态 $\mathbf{x}(k)$ 与终端 $\mathbf{x}_s$ 下，沿任意可行轨迹对式式 [(26.26)](#eq-mpc-rotated-cost)求和时中间存储项望远镜相消，旋转总目标与原经济总目标仅相差与决策变量无关的常数 $\lambda(\mathbf{x}(k))-P\ell_e(\mathbf{x}_s,\mathbf{u}_s)$，故两者拥有**完全相同的最优解集** [Diehl et al., 2011; Angeli et al., 2012]！

<a id="thm-mpc-angeli"></a>

> [!WARNING]
> **定理 26.9：经济型 MPC 的渐近稳定性定理**
>
> 在[定理 26.8](#thm-mpc-rotated)条件下，若存储函数与旋转最优值函数 $\widetilde{J}_P^{\star}$ 在 $\mathbf{x}_s$ 处连续，则最优稳态 $\mathbf{x}_s$ 对原经济型 MPC 闭环渐近稳定（以旋转值函数 $\widetilde{J}_P^{\star}(\mathbf{x})$ 充当真正的李雅普诺夫函数） [Angeli et al., 2012; Rawlings et al., 2020]。

<a id="ex-mpc-adv-rotation"></a>

> [!TIP]
> **例 26.2：利用稳态影子价格构造线性存储与旋转代价**
>
> 考虑标量线性系统 $x(k+1)=\tfrac{1}{2}x(k)+\tfrac{1}{2}u(k)$，受输入约束 $u\in[-1,1]$，经济代价为 $\ell_e(x,u)=(x-3)^2+(u-2)^2$ [Rawlings et al., 2020]。先求解静态稳态优化问题式 [(26.23)](#eq-mpc-adv-econss)：稳态流形 $x=\tfrac{1}{2}x+\tfrac{1}{2}u\iff x=u$ 与 $u\in[-1,1]$ 的交集在边界 $x_s=u_s=1$ 处取得最小稳态开销 $\ell_e(1,1)=4+1=5$。写出静态稳态问题 $\min(x-3)^2+(u-2)^2$ s.t. $x-\tfrac{1}{2}(x+u)=0,\,u\le 1$ 的 KKT 平稳性方程：对 $x$ 求导 $2(x_s-3)+\tfrac{1}{2}\lambda_s=0$ 直接给出稳态动力学等式约束的拉格朗日乘子（影子价格）为 $\lambda_s=8$！
>
> 以影子价格构造线性存储函数 $\lambda(x)=\lambda_s(x-x_s)=8(x-1)$，代入式式 [(26.26)](#eq-mpc-rotated-cost)展开配方：
>
>
> $$
> \tilde{\ell}(x,u)\;=\;(x-3)^2+(u-2)^2-5+8\Bigl(x-\frac{x+u}{2}\Bigr)
>     \;=\;(x-1)^2+(u-4)^2-9 .
> $$
>
>
> 由于在容许输入带 $u\in[-1,1]$ 上恒有 $(u-4)^2\ge(1-4)^2=9$，立得 $\tilde{\ell}(x,u)\ge(x-1)^2$！如[图 26.3](#fig-mpc-adv-rotation)所示，原超额代价 $\ell_e-5=0$ 的等值圆侵入了约束带内部（存在负超额代价诱惑），而线性存储项恰好将零等值圆绕稳态切点 $(1,1)$ 旋转平移至上侧相切位置，使整个容许带内旋转代价严格非负。

<a id="fig-mpc-adv-rotation"></a>

![图 26.3](assets/fig_mpc_adv_rotation.svg)

*图 26.3：旋转代价的几何直观（[例 26.2](#ex-mpc-adv-rotation)）：原始超额经济代价零等值圆（虚线）侵入容许输入带 $u\in[-1,1]$，而以稳态 KKT 乘子 $\lambda_s=8$ 构造的线性存储函数将零等值圆绕 $(x_s,u_s)=(1,1)$ 旋转至与约束上边界精确外切（实线圆），使容许带内旋转代价处处非负。*

<a id="sec-mpc-iss"></a>
## 外部扰动下的固有鲁棒性与 Min–Max 概览
<a id="sec-mpc-adv-inherent"></a>
### 标称 MPC 的输入—状态稳定（ISS）固有裕度
当真实闭环混入有界加性未知扰动 $\mathbf{x}(k+1)=\mathbf{f}(\mathbf{x}(k),\boldsymbol{\kappa}_P(\mathbf{x}(k)))+\mathbf{w}(k)$（$\|\mathbf{w}(k)\|\le\bar{w}$）时，实际状态偏离标称首步预测 $\mathbf{x}^{\star}(k+1\mid k)$ 一个扰动步 $\mathbf{w}(k)$。若 $\mathbf{f},\ell,F$ 在相关紧集上分别以常数 $L_f,L_{\ell},L_F$ 满足 Lipschitz 连续，则从偏离起点触发的开环候选轨迹偏差按 $\delta_i\le L_f^{i-1}\|\mathbf{w}(k)\|$ 逐拍传播，把主定理的严格下降松弛为输入—状态稳定（ISS，定义见[第 17 章](17_非线性李雅普诺夫稳定性、无源性与反步法.md)）差分不等式 [Lim'on et al., 2009]：

<a id="thm-mpc-iss"></a>

> [!WARNING]
> **定理 26.10：标称 MPC 在小扰动下的局部 ISS 固有鲁棒性**
>
> 设终端三要素满足 (A1)–(A4)，映射 $\mathbf{f},\ell,F$ 在相关紧可行域上 Lipschitz 连续，且终端集内点裕度与适度收紧的路径约束足以容纳充分小扰动界 $\bar{w}>0$ 下的移位误差，则值函数满足
>
>
> <a id="eq-mpc-iss"></a>
>
> $$
> J_P^{\star}\bigl(\mathbf{x}(k+1)\bigr)-J_P^{\star}\bigl(\mathbf{x}(k)\bigr)
>     \;\le\;-\,\|\mathbf{x}(k)\|_{\mathbf{Q}}^2
>     \;+\;\underbrace{\Bigl(L_{\ell}\sum_{i=1}^{P-1}L_f^{\,i-1}+L_F\,L_f^{\,P-1}\Bigr)}_{\eqqcolon\ \gamma_{\mathrm{ISS}}(P)}\,\|\mathbf{w}(k)\| , \tag{26.27}
> $$
>
>
> 即 $J_P^{\star}$ 为受扰闭环的 ISS-李雅普诺夫函数，闭环状态最终收敛至半径随 $\bar{w}$ 连续缩放的原点鲁棒不变邻域 [Lim'on et al., 2009; Rawlings et al., 2020]。

审视式式 [(26.27)](#eq-mpc-iss)中的扰动放大增益 $\gamma_{\mathrm{ISS}}(P)$ 可见一条重要的工程权衡：当对象开环不稳定（$L_f>1$，如倒立摆或双足站立质心模型）时，开环误差增益 $\gamma_{\mathrm{ISS}}(P)$ 随预测时域 $P$ 呈指数 $L_f^{P-1}$ 膨胀——在没有底层误差反馈管束的纯开环预测中，过长的预测窗口反而对预测模型误差更敏感！这也自然引出了将局部误差反馈显式嵌入预测管的鲁棒 Tube MPC。

### 最坏扰动博弈：反馈 Min–Max MPC

<a id="sec-mpc-minmax-mrpi"></a> <a id="sec-mpc-minmax"></a>

当扰动有界集 $\mathbf{w}(k)\in\mathcal{W}$ 已知且要求状态安全硬约束在最坏扰动序列下*百分之百零违背*时，概念上最直接的提法是对扰动取极大、对控制策略取极小的 **Min–Max MPC**。这里必须严格区分“开环序列极小极大”（用同一条死板的输入序列硬扛所有扰动分支，极度保守且易不可行）与优化闭环因果策略族的**反馈 Min–Max MPC**（允许未来拍输入利用届时已显露的状态反馈信息灵活应对） [Scokaert et al., 1998; Rawlings et al., 2020]：

<a id="thm-mpc-minmax"></a>

> [!WARNING]
> **定理 26.11：反馈 Min–Max MPC 的鲁棒稳定性**
>
> 对受约束线性系统与紧有界扰动集 $\mathcal{W}$，当配备鲁棒正不变终端集与最坏情形终端李雅普诺夫代价时，反馈 Min–Max MPC 递归保持鲁棒可行；其最坏情形最优值函数沿闭环满足带扰动折损的下降 $J_P^{*}(\mathbf{x}^{+})\le J_P^{*}(\mathbf{x})-\alpha_1(\|\mathbf{x}\|)+\delta$，状态收敛到原点的一个扰动不变邻域（输入—状态实用稳定，完整陈述见[定理 28.2](28_鲁棒与随机模型预测控制.md#thm-mpcrob-minmax)）；只有当阶段代价改为 $H_\infty$ 型的 $\ell(\mathbf{x},\mathbf{u})-\gamma^{2}\|\mathbf{w}\|^{2}$ 等形式时，才能得到严格的 ISS [Scokaert et al., 1998; Rawlings et al., 2020]。

<a id="sec-mpc-adv-preview"></a>
## 通往后续专章的三大前沿理论接口
为了与本部后续专章（[第 27 章](27_非线性模型预测控制.md)、[第 28 章](28_鲁棒与随机模型预测控制.md)、[第 29 章](29_移动时域估计与输出反馈预测控制.md)、[第 30 章](30_数值最优控制、显式MPC与工程实现.md)）及本卷安全控制章（[第 19 章](19_控制屏障函数与安全关键控制.md)）严密衔接，本节先行立定鲁棒管道、随机分布鲁棒以及实时数值求解的核心数学定义与接口定理。

### 鲁棒 Tube MPC：Pontryagin 差、最小鲁棒正不变集与刚性管道

<a id="sec-mpc-mrpi"></a> <a id="sec-mpc-tube"></a> <a id="sec-mpc-rigid-tube"></a> <a id="sec-mpc-tube-family"></a>

反馈 Min–Max 的策略树随预测时域指数爆炸，工程破局之道是将误差抑制固定交由线性负反馈律 $-\mathbf{K}(\mathbf{x}-\bar{\mathbf{x}})$，使在线优化仅需规划一条无扰标称轨迹 $\{\bar{\mathbf{x}}_i,\bar{\mathbf{u}}_i\}$——即**管道（Tube）MPC**（完整展开见[第 28 章](28_鲁棒与随机模型预测控制.md)）。其几何地基是集合的 Minkowski 和 $\mathcal{A}\oplus\mathcal{B}\coloneqq\{\mathbf{a}+\mathbf{b}:\mathbf{a}\in\mathcal{A},\,\mathbf{b}\in\mathcal{B}\}$ 与 **Pontryagin 差**：

<a id="def-mpc-pontryagin"></a>

> [!TIP]
> **定义 26.3：Pontryagin 集合差**
>
> 给定集合 $\mathcal{A},\mathcal{B}\subseteq\mathbb{R}^n$，定义 Pontryagin 差为 $\mathcal{A}\ominus\mathcal{B}\coloneqq\{\mathbf{x}\in\mathbb{R}^n:\ \mathbf{x}+\mathbf{b}\in\mathcal{A},\ \forall\mathbf{b}\in\mathcal{B}\}$。

当多面体写作 $\mathcal{A}=\{\mathbf{x}:\mathbf{F}\mathbf{x}\le\mathbf{g}\}$ 时，利用集合支持函数 $h_{\mathcal{B}}(\mathbf{c})\coloneqq\sup_{\mathbf{b}\in\mathcal{B}}\mathbf{c}^{\top}\mathbf{b}$ 可逐行算出收紧后的线性多面体：

<a id="eq-mpc-pontryagin-H"></a>

$$
\mathcal{A}\ominus\mathcal{B}=\bigl\{\mathbf{x}:\ \mathbf{F}_j\mathbf{x}\le g_j-h_{\mathcal{B}}(\mathbf{F}_j^{\top}),\ \forall j\bigr\}. \tag{26.28}
$$

在管跟踪控制律 $\mathbf{u}=\bar{\mathbf{u}}-\mathbf{K}(\mathbf{x}-\bar{\mathbf{x}})$ 作用下，真实状态与标称状态的偏差 $\mathbf{e}=\mathbf{x}-\bar{\mathbf{x}}$ 独立遵循受扰稳定演化 $\mathbf{e}(k+1)=\mathbf{A}_K\mathbf{e}(k)+\mathbf{w}(k)$（$\mathbf{A}_K=\mathbf{A}-\mathbf{B}\mathbf{K}$ Schur 稳定，$\mathbf{w}\in\mathcal{W}$），其无穷步可达极限即为**最小鲁棒正不变集**（minimal Robust Positively Invariant set, mRPI）：

<a id="eq-mpc-mrpi"></a>

$$
\mathcal{Z}_{\infty}=\bigoplus_{i=0}^{\infty}\mathbf{A}_K^{i}\,\mathcal{W}. \tag{26.29}
$$

<a id="thm-mpc-rakovic"></a>

> [!WARNING]
> **定理 26.12：Rakovi\'c 有限步鲁棒正不变外近似**
>
> 若存在正整数 $s$ 与标量 $\bar{\alpha}\in[0,1)$ 满足 $\mathbf{A}_K^{s}\mathcal{W}\subseteq\bar{\alpha}\,\mathcal{W}$（$\mathbf{0}\in\mathcal{W}$），则有限 Minkowski 和缩放集
>
>
> <a id="eq-mpc-rakovic"></a>
>
> $$
> \mathcal{Z}_{\infty}\;\subseteq\;\mathcal{Z}(s,\bar{\alpha})\coloneqq\frac{1}{1-\bar{\alpha}}\bigoplus_{i=0}^{s-1}\mathbf{A}_K^{i}\,\mathcal{W} \tag{26.30}
> $$
>
>
> 构成 $\mathcal{Z}_{\infty}$ 的有限可计算凸多面体鲁棒正不变外近似 [Rakovi'c, 2005]。

<a id="def-mpc-rigid-tube"></a>

> [!TIP]
> **定义 26.4：刚性管道（Rigid Tube）MPC**
>
> 以鲁棒正不变集 $\mathcal{Z}$ 为管道横截面，在每个采样时刻将标称初态 $\bar{\mathbf{x}}_0$ 与标称输入序列 $\bar{\mathbf{u}}_{0:P-1}$ 一并作为决策变量求解收紧凸 QP [Mayne et al., 2005]：
>
>
> <a id="eq-mpc-rigid-tube-ocp"></a>
>
> $$
> \begin{aligned}
>     \min_{\bar{\mathbf{x}}_0,\ \bar{\mathbf{u}}_{0:P-1}}\ &\sum_{i=0}^{P-1}\ell(\bar{\mathbf{x}}_i,\bar{\mathbf{u}}_i)+F(\bar{\mathbf{x}}_P)\\
>     \text{s.t.}\ \ &\bar{\mathbf{x}}_{i+1}=\mathbf{A}\bar{\mathbf{x}}_i+\mathbf{B}\bar{\mathbf{u}}_i,\quad
>     \bar{\mathbf{x}}_i\in\mathcal{X}\ominus\mathcal{Z},\quad \bar{\mathbf{u}}_i\in\mathcal{U}\ominus(-\mathbf{K}\mathcal{Z}),\\
>     &\bar{\mathbf{x}}_P\in\mathcal{X}_f\subseteq\mathcal{X}\ominus\mathcal{Z},\qquad
>     \mathbf{x}(k)\in\{\bar{\mathbf{x}}_0\}\oplus\mathcal{Z} ,
> \end{aligned} \tag{26.31}
> $$
>
>
> 并向真实对象施加复合负反馈控制律 $\mathbf{u}(k)=\bar{\mathbf{u}}_0^{\star}-\mathbf{K}\bigl(\mathbf{x}(k)-\bar{\mathbf{x}}_0^{\star}\bigr)$。

<a id="thm-mpc-rigid-tube"></a>

> [!WARNING]
> **定理 26.13：刚性管道 MPC 的鲁棒可行性与集合指数稳定性**
>
> 若终端三要素在收紧约束集 $(\mathcal{X}\ominus\mathcal{Z},\,\mathcal{U}\ominus(-\mathbf{K}\mathcal{Z}))$ 上满足公理 (A1)–(A4) 且初始可行，则对任意有界扰动序列 $\mathbf{w}(k)\in\mathcal{W}$，问题式 [(26.31)](#eq-mpc-rigid-tube-ocp)恒保持递归可行、真实状态与输入永不越过原始边界 $(\mathcal{X},\mathcal{U})$，且真实状态指数收敛至紧不变管截面 $\mathcal{Z}$（见[图 26.4](#fig-mpc-rigid-tube)；同伦缩放管与弹性管等进阶变体详见[第 28 章](28_鲁棒与随机模型预测控制.md)） [Mayne et al., 2005; Rakovi'c, 2012; Rakovi'c, 2016; Mayne et al., 2011; K, 2020]。

<a id="fig-mpc-rigid-tube"></a>

![图 26.4](assets/fig_mpc_rigid_tube.svg)

*图 26.4：刚性管道（Rigid Tube）MPC 几何原理：在线 QP 仅在收紧约束 $\mathcal{X}\ominus\mathcal{Z}$ 内规划标称中心轨迹 $\bar{\mathbf{x}}_k$，局部负反馈 $-\mathbf{K}(\mathbf{x}_k-\bar{\mathbf{x}}_k)$ 将受扰真实轨迹牢牢限制在不变截面 $\mathcal{Z}$ 围成的安全管道内部。*

### 随机机会约束、情景采样与分布鲁棒预测控制

<a id="sec-mpc-stochastic"></a> <a id="sec-mpc-chance"></a> <a id="sec-mpc-scenario"></a> <a id="sec-mpc-dro"></a> <a id="sec-mpc-learning"></a>

面对无界高斯噪声或经验数据驱动场景，确定性最坏边界被松弛为允许小概率 $\varepsilon\in(0,0.5)$ 越界的**机会约束** $\Pr[\mathbf{a}^{\top}\mathbf{x}+b\le 0]\ge 1-\varepsilon$（完整理论见[第 28 章](28_鲁棒与随机模型预测控制.md)）：

<a id="thm-mpc-chance-socp"></a>

> [!WARNING]
> **定理 26.14：高斯线性机会约束的精确二阶锥重构**
>
> 若随机状态服从高斯分布 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 且 $\varepsilon\in(0,0.5]$，则单条线性机会约束等价于确定性二阶锥（SOCP）不等式：
>
>
> <a id="eq-mpc-chance-socp"></a>
>
> $$
> \Pr\bigl[\mathbf{a}^{\top}\mathbf{x}+b\le 0\bigr]\ge 1-\varepsilon
>     \iff
>     \mathbf{a}^{\top}\boldsymbol{\mu}+b+\Phi^{-1}(1-\varepsilon)\,\bigl\|\boldsymbol{\Sigma}^{1/2}\mathbf{a}\bigr\|_2\le 0, \tag{26.32}
> $$
>
>
> 其中 $\Phi^{-1}$ 为标准正态累积分布逆函数，预测协方差矩阵在预置局部负反馈 $-\mathbf{K}(\mathbf{x}-\boldsymbol{\mu})$ 下按稳定李雅普诺夫递推有界传播：
>
>
> <a id="eq-mpc-var-prop"></a>
>
> $$
> \boldsymbol{\Sigma}_{k+1}=(\mathbf{A}-\mathbf{B}\mathbf{K})\,\boldsymbol{\Sigma}_k\,(\mathbf{A}-\mathbf{B}\mathbf{K})^{\top}+\boldsymbol{\Sigma}_w . \tag{26.33}
> $$
>

<a id="thm-mpc-scenario"></a>

> [!WARNING]
> **定理 26.15：凸情景法（Scenario Approach）样本复杂度界**
>
> 对决策维数为 $d$ 的凸优化问题，若独立同分布抽取至少
>
>
> <a id="eq-mpc-scenario-N"></a>
>
> $$
> N_s\;\ge\;\Bigl\lceil\frac{2}{\varepsilon}\Bigl(\ln\frac{1}{\beta}+d\Bigr)\Bigr\rceil \tag{26.34}
> $$
>
>
> 条扰动样本并全部作为硬约束求解，则所得可行解以至少 $1-\beta$ 的置信度满足违约概率不超过 $\varepsilon$ 的机会约束 [Calafiore et al., 2006; Campi et al., 2008]。

<a id="thm-mpc-dro"></a>

> [!WARNING]
> **定理 26.16：1-Wasserstein 分布鲁棒期望损失的正则化等价**
>
> 在以 $N_s$ 样本经验分布 $\hat{\mathbb{P}}_{N_s}$ 为球心、半径为 $\epsilon$ 的 1-Wasserstein 分布模糊球 $\mathbb{B}_{\epsilon}(\hat{\mathbb{P}}_{N_s})$ 上，Lipschitz 连续凸损失函数 $\ell$（不确定量的支撑集取全空间）的最坏期望满足精确对偶恒等式 [Mohajerin Esfahani et al., 2018]：
>
>
> <a id="eq-mpc-dro"></a>
>
> $$
> \sup_{\mathbb{Q}\in\mathbb{B}_{\epsilon}(\hat{\mathbb{P}}_{N_s})}\mathbb{E}_{\mathbb{Q}}[\ell(\boldsymbol{\xi})]
>     \;=\;\frac{1}{N_s}\sum_{i=1}^{N_s}\ell(\hat{\boldsymbol{\xi}}_i)\;+\;\epsilon\,\mathrm{Lip}(\ell). \tag{26.35}
> $$
>

<a id="thm-mpc-deepc-dro"></a>

> [!WARNING]
> **定理 26.17：数据驱动预测控制（DeePC）正则项的分布鲁棒诠释**
>
> 基于 Willems 基本引理直接由 Hankel 数据矩阵预测的 DeePC 算法中，对轨迹组合系数施加的范数正则化项等价于应对数据测量扰动 Wasserstein 模糊集的分布鲁棒优化 [Coulson et al., 2019; D, 2023]（结合高斯过程残差学习、预测安全滤波器与学习型 MPC 的安全架构详见[第 28 章](28_鲁棒与随机模型预测控制.md)） [Koller et al., 2018; Wabersich et al., 2021; Aswani et al., 2013; Hewing et al., 2020]。

### 数值转录条件数、凝缩/稀疏分界与实时迭代收缩性

<a id="sec-mpc-numerical"></a> <a id="sec-mpc-transcription"></a> <a id="sec-mpc-condensing"></a> <a id="sec-mpc-rti"></a>

在毫秒级嵌入式求解层（完整展开见[第 30 章](30_数值最优控制、显式MPC与工程实现.md)），连续/离散转录结构直接决定数值稳定与算力开销：

<a id="thm-mpc-shooting-cond"></a>

> [!WARNING]
> **定理 26.18：单射击法与多射击法的条件数对比**
>
> 对最大不稳定李雅普诺夫指数为 $\lambda>0$、预测总时长为 $T$ 的不稳定系统，消去全部中间状态的单射击法（single shooting）约化海塞矩阵条件数呈指数恶化：
>
>
> <a id="eq-mpc-ss-cond"></a>
>
> $$
> \mathrm{cond}\bigl(\tilde{\mathbf{H}}_{\mathrm{SS}}\bigr)\;\gtrsim\;\mathrm{e}^{2\lambda T}, \tag{26.36}
> $$
>
>
> 而将区间切分为 $N_{\mathrm{seg}}$ 段并保留节点状态的多射击法（multiple shooting）将指数增长抑制为 [Bock et al., 1984]：
>
>
> <a id="eq-mpc-ms-cond"></a>
>
> $$
> \mathrm{cond}\bigl(\mathbf{H}_{\mathrm{MS}}\bigr)\;\lesssim\;\mathrm{e}^{2\lambda T/N_{\mathrm{seg}}}. \tag{26.37}
> $$
>

线性二次子问题中，凝缩海塞矩阵为

<a id="eq-mpc-condensed-H"></a>

$$
\tilde{\mathbf{H}}=\mathcal{B}^{\top}\mathcal{Q}\,\mathcal{B}+\mathcal{R}, \tag{26.38}
$$

与保留稀疏块三对角 KKT 结构的 Riccati 分解复杂度形成明确分界：

<a id="thm-mpc-riccati"></a>

> [!WARNING]
> **定理 26.19：稀疏 Riccati 分解与稠密凝缩法的计算复杂度交叉点**
>
> 保留中间状态的块三对角 Riccati 因子分解约需 $P\bigl(\tfrac73n^{3}+4n^{2}m+2nm^{2}+\tfrac13m^{3}\bigr)$ 次浮点运算（关于预测步数 $P$ 严格线性），而稠密凝缩法的凝缩组装约 $\tfrac13P^{3}nm^{2}$、稠密 Cholesky 分解约 $\tfrac13P^{3}m^{3}$（关于 $P$ 三次） [Rawlings et al., 2020]。令两者相等得平衡时域，$n\gg m$ 时约为
>
>
> <a id="eq-mpc-breakeven"></a>
>
> $$
> P^{\star}\;\approx\;\sqrt{7}\,\frac{n}{m} \tag{26.39}
> $$
>
>
> （$n=12$、$m=3$ 时约 $11$，见[第 30.2.3 节](30_数值最优控制、显式MPC与工程实现.md#sec-mpcnum-tradeoff)）。短时域宜用稠密凝缩，长时域及开环不稳定对象宜保留多射击稀疏结构 [Rawlings et al., 2020]。

<a id="thm-mpc-rti-contractivity"></a>

> [!WARNING]
> **定理 26.20：实时迭代（RTI）单步 SQP 跟踪收缩性**
>
> 在满足线性独立约束规范（LICQ）、二阶充分条件与严格互补松弛的局部正则域内，每个采样周期仅执行一次高斯—牛顿/SQP 线性化求解的实时迭代序列 $\mathbf{z}^{(k)}$ 对随状态 $\hat{\mathbf{x}}_0^{(k)}$ 连续漂移的精确最优解 $\mathbf{z}^{\star}(\hat{\mathbf{x}}_0^{(k)})$ 满足线性收缩界（$\kappa_{\mathrm{RTI}}<1,\,\omega\ge 0$） [Diehl et al., 2005]：
>
>
> <a id="eq-mpc-rti-contractivity"></a>
>
> $$
> \bigl\|\mathbf{z}^{(k+1)}-\mathbf{z}^{\star}(\hat{\mathbf{x}}_0^{(k+1)})\bigr\|
>     \;\le\;\kappa_{\mathrm{RTI}}\,\bigl\|\mathbf{z}^{(k)}-\mathbf{z}^{\star}(\hat{\mathbf{x}}_0^{(k)})\bigr\|
>     +\omega\,\bigl\|\hat{\mathbf{x}}_0^{(k+1)}-\hat{\mathbf{x}}_0^{(k)}\bigr\|. \tag{26.40}
> $$
>

<a id="sec-mpc-clf-cbf"></a>
### 与控制李雅普诺夫 / 控制屏障函数（CLF/CBF）的汇合
本章建立的李雅普诺夫值函数理论与[第 19 章](19_控制屏障函数与安全关键控制.md)的安全控制框架在三个层面上紧密相通：第一，满足主稳定性定理的 MPC 最优值函数 $J_P^{\star}(\mathbf{x})$ 本身就是闭环系统的一个全局分段光滑控制李雅普诺夫函数（CLF）；第二，离散时间控制屏障函数（CBF）的逐拍安全衰减不等式可直接嵌入 MPC 形成兼顾多步前瞻与安全不变集保证的 MPC–CBF；第三，当预测时域压缩至 $P=1$ 时，MPC–CBF 直接退化为单步瞬时安全滤波器 CBF-QP（详见[第 19 章](19_控制屏障函数与安全关键控制.md)）。

<a id="sec-mpc-adv-summary"></a>
## 本章小结
本章以“移位—拼接（掐头续尾）候选序列”为统一轴线，系统解决了有限时域带约束模型预测控制的递归可行性与闭环稳定性核心理论问题，主要结论汇总于[表 26.1](#tab-mpc-summary)。

<a id="tab-mpc-summary"></a>

*表 26.1：MPC 递归可行性与稳定性核心理论脉络速查*

| 理论模块 | 核心机制与精确判据 | 关键定理/公式 |
|:---|:---|:---|
| 移位—拼接候选法 | 前 $P-1$ 步移位保可行，末端拼接一步定增减 | 式式 [(26.4)](#eq-mpc-adv-candidate), [图 26.1](#fig-mpc-adv-shift) |
| 无穷时域基准 | 纯移位无尾可续，初始可行即全局渐近稳定 | [定理 26.1](#thm-mpc-adv-infhorizon) |
| 终端零等式约束 | $\mathbf{x}(k+P\mid k)=\mathbf{0}$ 续零输入，可行域较窄 | [定理 26.3](#thm-mpc-adv-zeroterm), 式式 [(26.9)](#eq-mpc-riccati-kkt) |
| Mayne 四条件主定理 | 终端三要素 $(\mathcal{X}_f,F,\boldsymbol{\kappa}_f)$ 满足 (A1)–(A4) 保递归可行与渐近稳定 | 式式 [(26.11)](#eq-mpc-adv-A4), [定理 26.5](#thm-mpc-adv-main) |
| 值函数单调与性能界 | $J_{j+1}^{\star}\le J_j^{\star}$，闭环总代价 $J_{\infty}^{\mathrm{cl}}(\mathbf{x}(0))\le J_P^{\star}(\mathbf{x}(0))$ | 式式 [(26.13)](#eq-mpc-dp-recursion)–式 [(26.15)](#eq-mpc-adv-subopt) |
| 线性 DARE 终端构造 | $\boldsymbol{\kappa}_f(\mathbf{x})=-\mathbf{K}\mathbf{x}$ 使 (A4) 取等；多面体 $\mathcal{O}_{\infty}$ 保纯 QP 结构 | 式式 [(26.17)](#eq-mpc-dare-lyap)–式 [(26.19)](#eq-mpc-alpha-star), [图 26.5.1](#rem-mpc-adv-terminalchoices) |
| 非线性准无限时域 | 带余量 $\kappa$ 李雅普诺夫方程压制高阶余项缩椭球 | [定理 26.6](#thm-mpc-chen-allgower) |
| 无终端约束最小时域 | 正不变子集上指数代价可控且 $\alpha_P>0$ 保稳定与 $\alpha_P^{-1}$ 次优界 | [定义 26.1](#def-mpc-cost-controllability), [定理 26.7](#thm-mpc-gruene) |
| 经济型 MPC | 严格耗散性配稳态乘子旋转代价归约为正定李雅普诺夫框架 | [定理 26.8](#thm-mpc-rotated), [定理 26.9](#thm-mpc-angeli) |
| 扰动鲁棒与管道接口 | 小扰动局部 ISS 裕度；有界扰动由 $\mathcal{X}\ominus\mathcal{Z}$ 刚性管道保安全 | [定理 26.10](#thm-mpc-iss), [定理 26.13](#thm-mpc-rigid-tube) |

> [!WARNING]
> **练习：本章练习**
>
> 1.  **DARE 与闭环李雅普诺夫恒等式的矩阵推导。**设 $\boldsymbol{\Pi}\succ\mathbf{0}$ 满足离散代数 Riccati 方程式 [(26.16)](#eq-mpc-dare)，负反馈增益取 $\mathbf{K}=(\mathbf{R}+\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{B})^{-1}\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{A}$，闭环矩阵记为 $\mathbf{A}_K=\mathbf{A}-\mathbf{B}\mathbf{K}$。将 $\mathbf{A}_K^{\top}\boldsymbol{\Pi}\mathbf{A}_K=(\mathbf{A}-\mathbf{B}\mathbf{K})^{\top}\boldsymbol{\Pi}(\mathbf{A}-\mathbf{B}\mathbf{K})$ 完全展开，利用 $(\mathbf{R}+\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{B})\mathbf{K}=\mathbf{B}^{\top}\boldsymbol{\Pi}\mathbf{A}$ 合并交叉项，严格证出恒等式式 [(26.17)](#eq-mpc-dare-lyap)：$\mathbf{A}_K^{\top}\boldsymbol{\Pi}\mathbf{A}_K-\boldsymbol{\Pi}=-(\mathbf{Q}+\mathbf{K}^{\top}\mathbf{R}\mathbf{K})$。
>
> 2.  **五步 DARE 终端流水线手算。**对一阶系统 $x(k+1)=0.5x(k)+u(k)$，$Q=R=1$，输入约束 $|u(k)|\le 2$（无状态约束）：（a）求解标量二次 DARE 算出正根 $\Pi$ 与稳态负反馈增益 $K$；（b）利用相切公式式 [(26.19)](#eq-mpc-alpha-star)计算最大内切阈值 $\alpha^{\star}$ 与终端不变区间 $\Omega(\alpha^{\star})$，并验证对区间端点确有 $|1-K|x<|x|$。
>
> 3.  **终端零等式与终端区间可行域对比。**对受限积分器 $x(k+1)=x(k)+u(k)$、$|u(k)|\le 1$，证明：附加终端零等式 $x(k+P\mid k)=0$ 时的 $P$ 步可行域为 $[-P,\,P]$；改用终端不变区间 $\mathcal{X}_f=[-r,\,r]$（$r>0$）后，$P$ 步可行域扩大为 $[-(P+r),\,P+r]$，对照式式 [(26.14)](#eq-mpc-feasible-nest)解释可行域逐拍外扩的几何图像。
>
> 4.  **由值函数单调性直接导出闭环下降不等式。**固定满足 (A1)–(A4) 的终端三要素，先在相同时刻构造拼接局部律 $\boldsymbol{\kappa}_f$ 的可行序列证明对一切 $\mathbf{x}\in\mathcal{X}_j$ 有 $J_{j+1}^{\star}(\mathbf{x})\le J_j^{\star}(\mathbf{x})$；再结合一步贝尔曼方程 $J_P^{\star}(\mathbf{x}(k))=\ell(\mathbf{x}(k),\boldsymbol{\kappa}_P(\mathbf{x}(k)))+J_{P-1}^{\star}(\mathbf{x}(k+1))$，不显式重复移位相消而两行直接推出主定理的李雅普诺夫下降不等式。
>
> 5.  **再推一拍验证严格不等号。**在[例 26.1](#ex-mpc-adv-integrator)的受限积分器设置下，从 $x(k+1)=2$ 执行首步 $u=-1$ 走到 $x(k+2)=1\in\Omega$。计算 $J_2^{\star}(1)$ 的精确值，并检验一步下降量 $J_2^{\star}(1)-J_2^{\star}(2)$ 与 $-\ell(2,-1)=-5$ 之间是取等号还是严格小于号，解释其原因。
>
> 6.  **放大终端代价保持四条件公理。**设 $(\mathcal{X}_f,F,\boldsymbol{\kappa}_f)$ 满足公理 (A1)–(A4) 且阶段代价非负。证明对任意放大倍数 $\beta\ge 1$，三元组 $(\mathcal{X}_f,\,\beta F,\,\boldsymbol{\kappa}_f)$ 依然满足 (A1)–(A4)，从而奠定[第 26.6.2 节](#sec-mpc-adv-implicit)隐式终端约束方法的理论基础。
>
> 7.  **经济型 MPC 影子价格与旋转代价配方。**将[例 26.2](#ex-mpc-adv-rotation)的经济代价改为 $\ell_e(x,u)=(x-4)^2+(u-3)^2$（动力学 $x^+=\tfrac{1}{2}x+\tfrac{1}{2}u$ 与约束 $u\in[-1,1]$ 不变）：求解最优稳态 $(x_s,u_s)$ 及稳态等式约束 KKT 乘子 $\lambda_s$，构造线性存储函数 $\lambda(x)=\lambda_s(x-x_s)$ 并将旋转代价 $\tilde{\ell}(x,u)$ 配方，证明在 $u\in[-1,1]$ 上恒有 $\tilde{\ell}(x,u)\ge(x-x_s)^2$。
>
> 8.  **开环稳定与开环不稳定对象的 ISS 扰动敏感度对比。**对标量系统 $x(k+1)=ax(k)+u(k)$（Lipschitz 常数 $L_f=|a|$），分别代入 $a=1.5$（开环发散）与 $a=0.5$（开环收缩）写出式式 [(26.27)](#eq-mpc-iss)中 $\gamma_{\mathrm{ISS}}(P)$ 关于预测时域 $P$ 的显式函数，说明为何对开环不稳定机器人系统不宜在缺乏底层反馈管束时盲目拉大纯开环预测时域。
