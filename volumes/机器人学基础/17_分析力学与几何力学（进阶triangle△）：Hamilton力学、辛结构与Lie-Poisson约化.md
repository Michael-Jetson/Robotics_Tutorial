<a id="ch-found-geom"></a>
# 第 17 章　分析力学与几何力学（进阶$\triangle$）：Hamilton 力学、辛结构与 Lie–Poisson 约化

> 所属卷：[《机器人学基础》](README.md) · 动力学基础

> [!NOTE]
> **注**
>
> **阅读指引（本章标 $\triangle$ 为进阶选读）。** 本卷动力学部的主线至上一章（接触与碰撞动力学）已自成闭环：掌握标准拉格朗日方程 $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}}+\mathbf{g}(\mathbf{q})=\boldsymbol{\tau}$、线性复杂度递推算法以及浮基与接触互补模型，便足以支撑后续全部控制与规划章节。本章面向希望继续向下追问结构本源的三类读者：第一，想搞清“无外力机械系统为何沿测地线运动、自由刚体方程为何能彻底隐去姿态矩阵 $\mathbf{R}$、腾空相守恒量究竟由什么精确决定”的读者；第二，从事长时高保真动力学仿真、保结构几何积分与可微物理引擎研发的读者；第三，希望在余切丛辛流形的统一视角下打通最优控制（Pontryagin 协态流、DDP 的 Riccati 线性化）与流形采样的读者。本章所需的外微分与辛几何概念均就地给出自包含定义与几何直觉，无需先修高阶微分几何。

前几章以*列方程与算递推*的视角处理机器人动力学：写出二阶常微分方程组，组装质量矩阵或沿运动学树扫描求解加速度与力矩。然而，如果仅停留在切丛 $(\mathbf{q},\dot{\mathbf{q}})$ 的二阶坐标方程表面，许多深刻的物理与数值现象便显得零散而反直觉：为什么四阶 Runge–Kutta 积分保守轨道在百万步后发生系统性能量坍缩，而仅二阶精度的 Störmer–Verlet 积分器跑十亿步仍稳居能量面邻域？为什么第 11 章的自由刚体 Euler 方程 $\dot{\boldsymbol{\pi}}=\boldsymbol{\pi}\times\boldsymbol{\omega}$ 只在三维体动量空间内演化、全程无需知道刚体朝向？为什么同样受均匀重力作用，腾空机器人的竖直线动量持续变化，绕质心的三个角动量分量却分毫不差地守恒？

本章通过一次视角转换将这些现象收归同一套几何结构：用 Legendre 凸对偶把切丛速度相 $(\mathbf{q},\dot{\mathbf{q}})$ 翻转为余切丛动量相 $(\mathbf{q},\mathbf{p})\in T^*\mathcal{C}$，使二阶动力学化为由典则辛形式 $\omega=\sum_i\mathrm{d}q^i\wedge\mathrm{d}p_i$ 驱动的一阶“辛梯度流”（[第 17.1 节](#sec-geom-hamilton)、[第 17.2 节](#sec-geom-symplectic)）。在此基础上，务必在起点就把四条核心结论的*因果前提*划清，切勿笼统归结为“因为保辛”：机械能守恒与相体积不可压缩（Liouville 定理）确实由 Hamilton 流保辛直接推出（前者仅多要求 $H$ 不显含时间）；*动量守恒*则必须额外依赖哈密顿量在连续李群作用下的不变性（辛版 Noether 定理与动量映射，[第 17.3 节](#sec-geom-momentum)）；*姿态变量的对称商除*同样以群左不变性为前提（Lie–Poisson 约化，[第 17.4 节](#sec-geom-poincare)）；而辛积分器的*指数长时能量有界性*则需将保辛性与向后误差分析的修正哈密顿量结合方能证出（[第 17.5 节](#sec-geom-integrators)）。全章逻辑脉络如下：

![示意图](assets/fig_geom_equation_as_geometry.svg)

本章建立在两块本卷基石之上：其一是拉格朗日动力学（[第 13 章](13_拉格朗日动力学与运动方程.md)）给出的动能二次型 $T=\frac{1}{2}\dot{\mathbf{q}}^\top\mathbf{M}(\mathbf{q})\dot{\mathbf{q}}$（[式 (13.5)](13_拉格朗日动力学与运动方程.md#eq-lag-kinetic)）、质量矩阵处处对称正定 $\mathbf{M}(\mathbf{q})\succ 0$（[定理 13.3](13_拉格朗日动力学与运动方程.md#thm-lag-spd)）以及无源性恒等式 $\dot H=\dot{\mathbf{q}}^\top\boldsymbol{\tau}$（[定理 13.6](13_拉格朗日动力学与运动方程.md#thm-lag-passivity)）；其二是刚体空间向量动力学（[第 12 章](12_刚体动力学与空间惯量.md)）给出的空间 Newton–Euler 方程 $\mathcal{F}=\mathcal{I}\hat{\mathbf{a}}+\mathcal{V}\times^*(\mathcal{I}\mathcal{V})$（[式 (12.30)](12_刚体动力学与空间惯量.md#eq-rbd-NE)）、Euler 方程（[式 (12.6)](12_刚体动力学与空间惯量.md#eq-rbd-euler)）与李代数算子字典（[定理 12.2](12_刚体动力学与空间惯量.md#thm-rbd-lie)）。涉及李群与李代数基础映射之处可参看《数学基础》卷李群与李代数一章。

> [!NOTE]
> **注**
>
> **本章记号锁定与三类“J / M”字形消歧。**
>
> - **余切丛相空间坐标**：位形流形记 $\mathcal{C}$（局部坐标 $\mathbf{q}=(q^1,\dots,q^n)^\top$），余切丛 $T^*\mathcal{C}$ 上的点记 $x=(\mathbf{q},\mathbf{p})\in\mathbb{R}^{2n}$，其中*广义动量* $\mathbf{p}=(p_1,\dots,p_n)^\top\in T^*_{\mathbf{q}}\mathcal{C}$ 为协变余切向量（下标），与逆变切向量 $\dot{\mathbf{q}}\in T_{\mathbf{q}}\mathcal{C}$（上标）分属对偶空间，由黎曼度量 $\mathbf{M}(\mathbf{q})$ 搭桥互转。
>
> - **三种字形严格区分三个“J”与两个“M”**：*辛标准矩阵*记黑板粗体 $\mathbb{J}=\begin{psmallmatrix}\mathbf{0}&\mathbf{I}_n\\-\mathbf{I}_n&\mathbf{0}\end{psmallmatrix}\in\mathbb{R}^{2n\times 2n}$（满足 $\mathbb{J}^\top=-\mathbb{J}=\mathbb{J}^{-1}$）；*运动学/约束雅可比*记黑粗体 $\mathbf{J}$；*辛动量映射*记无衬线体 $\mathsf{J}:P\to\mathfrak{g}^*$。同理，辛映射的切映射雅可比记黑板粗体 $\mathbb{M}\in\mathrm{Sp}(2n,\mathbb{R})$，以别于质量矩阵 $\mathbf{M}(\mathbf{q})$。
>
> - **旋量排序与全书统一余伴随约定**：空间速度统一取角速度在前 $\mathcal{V}=[\boldsymbol{\omega};\,\mathbf{v}]\in\mathfrak{se}(3)$，对偶空间动量/力旋量取角量在前 $\boldsymbol{\mu}=[\boldsymbol{\pi};\,\mathbf{l}]\in\mathfrak{se}(3)^*$。全书严格统一数学余伴随定义 $\langle\operatorname{ad}^*_{\boldsymbol{\xi}}\boldsymbol{\mu},\boldsymbol{\eta}\rangle:=\langle\boldsymbol{\mu},[\boldsymbol{\xi},\boldsymbol{\eta}]\rangle$，在标准基下矩阵形式为 $\operatorname{ad}^*_{\mathcal{V}}=+\operatorname{ad}_{\mathcal{V}}^\top$；而第 11 章 Featherstone 空间力叉积算子定义为 $[\mathcal{V}]_{\times^*}:=-\operatorname{ad}_{\mathcal{V}}^\top=-\operatorname{ad}^*_{\mathcal{V}}$（[定理 12.2](12_刚体动力学与空间惯量.md#thm-rbd-lie)），两套算子恰好相差一个负号，分别置于等号左右两侧。

<a id="sec-geom-hamilton"></a>
## Legendre 变换、Hamilton 正则方程与位形测地线
拉格朗日运动方程是在切丛 $T\mathcal{C}$ 上关于 $(\mathbf{q},\dot{\mathbf{q}})$ 的 $n$ 个二阶常微分方程。虽然直接服务于正逆动力学计算，但二阶形式将三项关键几何信息隐藏在了质量矩阵的偏导数背后：（i）统一的一阶相流结构 $\dot x=X(x)$；（ii）支配相体积与能量演化规律的典则辛形式；（iii）广义动量作为余切线性泛函的内禀身份（它与最优控制中的协态变量完全同源）。Hamilton 力学通过一次**Legendre 变换**将切丛速度变量替换为余切丛动量变量，将这三层结构悉数推上台面。

**Legendre 变换：从切向量速度到余切向量动量。** 对自然机械系统，拉格朗日量为 $L(\mathbf{q},\dot{\mathbf{q}})=T(\mathbf{q},\dot{\mathbf{q}})-V(\mathbf{q})=\frac{1}{2}\dot{\mathbf{q}}^\top\mathbf{M}(\mathbf{q})\dot{\mathbf{q}}-V(\mathbf{q})$。定义**广义动量**为 $L$ 对广义速度的纤维偏导数：

<a id="eq-geom-legendre"></a>

$$
\mathbf{p}:=\frac{\partial L}{\partial\dot{\mathbf{q}}}=\frac{\partial T}{\partial\dot{\mathbf{q}}}=\mathbf{M}(\mathbf{q})\,\dot{\mathbf{q}}\ \in\ T^*_{\mathbf{q}}\mathcal{C}. \tag{17.1}
$$

该映射全局可逆的充要条件是 $L$ 关于 $\dot{\mathbf{q}}$ 严格强凸，即速度 Hessian 矩阵 $\partial^2 L/\partial\dot{\mathbf{q}}^2=\mathbf{M}(\mathbf{q})$ 正定——这恰是第 12 章已证的物理铁律 $\mathbf{M}(\mathbf{q})\succ 0$（[定理 13.3](13_拉格朗日动力学与运动方程.md#thm-lag-spd)）。因此，在一切位形下均可唯一反解出 $\dot{\mathbf{q}}=\mathbf{M}^{-1}(\mathbf{q})\,\mathbf{p}$。

系统**哈密顿量**（Hamiltonian）定义为 $L$ 关于速度变量的 Legendre 凸共轭函数：

<a id="eq-geom-hamiltonian"></a>

$$
H(\mathbf{q},\mathbf{p}):=\mathbf{p}^\top\dot{\mathbf{q}}-L(\mathbf{q},\dot{\mathbf{q}})\Big|_{\dot{\mathbf{q}}=\mathbf{M}^{-1}(\mathbf{q})\,\mathbf{p}}
  =\frac{1}{2}\,\mathbf{p}^\top\mathbf{M}^{-1}(\mathbf{q})\,\mathbf{p}+V(\mathbf{q}). \tag{17.2}
$$

> [!NOTE]
> **推导：自然机械系统的 Hamiltonian 恰等于总机械能 $T+V$**
>
> 将 $\dot{\mathbf{q}}=\mathbf{M}^{-1}\mathbf{p}$ 与 $\mathbf{M}^\top=\mathbf{M}$ 代入 [式 (17.2)](#eq-geom-hamiltonian)：
>
>
> $$
> H(\mathbf{q},\mathbf{p})
>   =\mathbf{p}^\top(\mathbf{M}^{-1}\mathbf{p})-\Bigl[\frac{1}{2}(\mathbf{M}^{-1}\mathbf{p})^\top\mathbf{M}(\mathbf{M}^{-1}\mathbf{p})-V(\mathbf{q})\Bigr]
>   =\frac{1}{2}\mathbf{p}^\top\mathbf{M}^{-1}(\mathbf{q})\,\mathbf{p}+V(\mathbf{q})=T+V .
> $$
>
>
> 可见，对于动能为广义速度纯二次型且约束定常的自然系统（scleronomic natural system），$H(\mathbf{q},\mathbf{p})$ 在数值上严格等于总机械能，与第 12 章无源性定理（[定理 13.6](13_拉格朗日动力学与运动方程.md#thm-lag-passivity)）构造的储能函数完全重合：在那里它充当能量 Lyapunov 函数，在这里它充当相空间向量场的生成函数。 $\square$

**Hamilton 正则方程与一行无源性证明。** 将 Euler–Lagrange 方程 $\frac{\mathrm{d}}{\mathrm{d}t}(\partial L/\partial\dot{\mathbf{q}})-\partial L/\partial\mathbf{q}=\boldsymbol{\tau}$（[式 (13.3)](13_拉格朗日动力学与运动方程.md#eq-lag-el)）改写到 $(\mathbf{q},\mathbf{p})$ 坐标下，$n$ 个二阶方程等价展开为 $2n$ 个对称的一阶**Hamilton 正则方程**：

<a id="eq-geom-canonical"></a>

$$
\boxed{\;\dot{q}^i=\frac{\partial H}{\partial p_i},\qquad \dot{p}_i=-\frac{\partial H}{\partial q^i}+\tau_i\;}\qquad(i=1,\dots,n). \tag{17.3}
$$

> [!NOTE]
> **推导：由全微分消去 $\mathrm{d}\dot{\mathbf{q}}$ 导出正则方程**
>
> 视 $\dot{\mathbf{q}}=\dot{\mathbf{q}}(\mathbf{q},\mathbf{p})$ 为独立变量 $(\mathbf{q},\mathbf{p})$ 的隐函数，对 $H(\mathbf{q},\mathbf{p})=\mathbf{p}^\top\dot{\mathbf{q}}-L(\mathbf{q},\dot{\mathbf{q}})$ 取全微分：
>
>
> $$
> \mathrm{d}H=\dot{\mathbf{q}}^\top\mathrm{d}\mathbf{p}+\mathbf{p}^\top\mathrm{d}\dot{\mathbf{q}}
>   -\frac{\partial L}{\partial\mathbf{q}}^\top\mathrm{d}\mathbf{q}-\frac{\partial L}{\partial\dot{\mathbf{q}}}^\top\mathrm{d}\dot{\mathbf{q}} .
> $$
>
>
> 根据 Legendre 定义 $\mathbf{p}=\partial L/\partial\dot{\mathbf{q}}$，含 $\mathrm{d}\dot{\mathbf{q}}$ 的第二项与第四项精确抵消！余下 $\mathrm{d}H=\dot{\mathbf{q}}^\top\mathrm{d}\mathbf{p}-(\partial L/\partial\mathbf{q})^\top\mathrm{d}\mathbf{q}$，逐项比对全微分系数即得 $\dot{\mathbf{q}}=\partial H/\partial\mathbf{p}$ 与 $\partial H/\partial\mathbf{q}=-\partial L/\partial\mathbf{q}$；再将后者代入 Euler–Lagrange 方程 $\dot{\mathbf{p}}=\partial L/\partial\mathbf{q}+\boldsymbol{\tau}$ 立得 $\dot{\mathbf{p}}=-\partial H/\partial\mathbf{q}+\boldsymbol{\tau}$。 $\square$

沿着 [式 (17.3)](#eq-geom-canonical) 求 $H$ 的时间导数，反对称结构令内部功率自动对消：

$$
\dot H=\frac{\partial H}{\partial\mathbf{q}}^\top\dot{\mathbf{q}}+\frac{\partial H}{\partial\mathbf{p}}^\top\dot{\mathbf{p}}
  =\frac{\partial H}{\partial\mathbf{q}}^\top\frac{\partial H}{\partial\mathbf{p}}
   +\frac{\partial H}{\partial\mathbf{p}}^\top\Bigl(-\frac{\partial H}{\partial\mathbf{q}}+\boldsymbol{\tau}\Bigr)
  =\dot{\mathbf{q}}^\top\boldsymbol{\tau} .
$$

当 $\boldsymbol{\tau}=\mathbf{0}$ 时 $\dot H=0$（保守系统机械能守恒）；有驱动时 $\dot H=\dot{\mathbf{q}}^\top\boldsymbol{\tau}$，一行即重现第 12 章动用 $\dot{\mathbf{M}}-2\mathbf{C}$ 斜对称性才证出的无源性恒等式！在矩阵记号下，保守正则方程紧凑地写作 $\dot x=\mathbb{J}\nabla H(x)$，两章能量守恒的共同代数根源正是 $\mathbb{J}^\top=-\mathbb{J}$。

**典则 Poisson 括号与守恒律的代数判据。** 对余切丛上任意两个光滑可观测量 $F(\mathbf{q},\mathbf{p}),G(\mathbf{q},\mathbf{p})$，定义其**典则 Poisson 括号**为

<a id="eq-geom-poisson"></a>

$$
\{F,G\}:=\sum_{i=1}^n\Bigl(\frac{\partial F}{\partial q^i}\frac{\partial G}{\partial p_i}-\frac{\partial F}{\partial p_i}\frac{\partial G}{\partial q^i}\Bigr)
  =(\nabla F)^\top\mathbb{J}\,(\nabla G). \tag{17.4}
$$

典则括号赋予光滑函数空间 $C^\infty(T^*\mathcal{C})$ 李代数结构（满足反对称性、双线性与 Jacobi 恒等式 $\{F,\{G,H\}\}+\{G,\{H,F\}\}+\{H,\{F,G\}\}=0$）及导子乘法律 $\{FG,H\}=F\{G,H\}+\{F,H\}G$，坐标基括号满足 $\{q^i,p_j\}=\delta^i_j$、$\{q^i,q^j\}=\{p_i,p_j\}=0$。任意可观测量沿保守 Hamilton 流的演化率为

<a id="eq-geom-poisson-evolution"></a>

$$
\dot F=\{F,H\}+\frac{\partial F}{\partial t}, \tag{17.5}
$$

因此，**不显含时间的物理量 $F(\mathbf{q},\mathbf{p})$ 沿轨守恒，当且仅当 $\{F,H\}=0$**。

**兑现第 12 章的几何承诺：位形流形上的黎曼度量与自由运动测地线。** 在进入余切丛辛几何之前，我们先在位形流形 $\mathcal{C}$ 上把第 12 章（[洞见 13.5](13_拉格朗日动力学与运动方程.md#ins-lag-christoffel-connection)）留下的黎曼几何图景正式写严。由于质量矩阵 $\mathbf{M}(\mathbf{q})=[M_{ij}(\mathbf{q})]\succ 0$ 处处对称正定，它在位形流形 $\mathcal{C}$ 的每个切空间 $T_{\mathbf{q}}\mathcal{C}$ 上定义了一个内禀**动能黎曼度量**（kinetic-energy Riemannian metric）：

$$
g_{\mathbf{q}}(\mathbf{u},\mathbf{v}):=\mathbf{u}^\top\mathbf{M}(\mathbf{q})\,\mathbf{v} .
$$

记逆质量矩阵元素为 $[M^{k\ell}(\mathbf{q})]:=\mathbf{M}^{-1}(\mathbf{q})$，将第 12 章第一类 Christoffel 符号 $c_{ij\ell}=\frac{1}{2}(\partial_{q^i}M_{\ell j}+\partial_{q^j}M_{\ell i}-\partial_{q^\ell}M_{ij})$（[式 (13.12)](13_拉格朗日动力学与运动方程.md#eq-lag-christoffel)）用逆度量升指标，即得黎曼几何中唯一无挠且保度量的 **Levi–Civita 联络系数**（第二类 Christoffel 符号）：

$$
\Gamma^k_{ij}(\mathbf{q}):=\sum_{\ell=1}^n M^{k\ell}(\mathbf{q})\,c_{ij\ell}(\mathbf{q})
  =\frac{1}{2}\sum_{\ell=1}^n M^{k\ell}(\mathbf{q})\Bigl(\frac{\partial M_{\ell j}}{\partial q^i}+\frac{\partial M_{\ell i}}{\partial q^j}-\frac{\partial M_{ij}}{\partial q^\ell}\Bigr).
$$

在零势能、零外力（$V\equiv 0,\,\boldsymbol{\tau}=\mathbf{0}$）下将拉格朗日方程左乘 $\mathbf{M}^{-1}(\mathbf{q})$，自由多体系统的运动方程直接化为黎曼流形 $(\mathcal{C},\mathbf{M})$ 上的标准**测地线方程**（geodesic equation）：

<a id="eq-geom-geodesic"></a>

$$
\ddot{q}^k+\sum_{i=1}^n\sum_{j=1}^n\Gamma^k_{ij}(\mathbf{q})\,\dot{q}^i\dot{q}^j=0
  \qquad(k=1,\dots,n). \tag{17.6}
$$

这一定理赋予科氏力与离心力极透彻的几何直觉：不受重力与驱动力的多关节机械臂，在以动能 $\mathbf{M}(\mathbf{q})$ 量度距离的弯曲位形空间中，*始终沿着“最直的路径”（测地线）做匀速惯性滑行*；我们在关节坐标下看到的复杂耦合项 $\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}}$，纯粹是弯曲度量随位形变化产生的联络曲率投影。

<a id="ins-geom-legendre-convex"></a>

> [!TIP]
> **洞见 17.1：Legendre 变换的三重凸对偶回响**
>
> Legendre 变换本质上是凸分析中的 Fenchel–Legendre 对偶 $H(\mathbf{q},\mathbf{p})=\sup_{\mathbf{v}}\{\mathbf{p}^\top\mathbf{v}-L(\mathbf{q},\mathbf{v})\}$，$\mathbf{M}(\mathbf{q})\succ 0$ 保证了上确界在 $\mathbf{p}=\mathbf{M}\mathbf{v}$ 处唯一光滑达到且二次对偶还原自身。同一凸对偶结构在机器人学中贯通三处：（1）本章切丛 $T\mathcal{C}\leftrightarrow$ 余切丛 $T^*\mathcal{C}$（Lagrange $\leftrightarrow$ Hamilton）；（2）李代数速度侧 $\mathfrak{g}\leftrightarrow$ 动量对偶侧 $\mathfrak{g}^*$（第 14 章 Euler–Poincaré $\leftrightarrow$ 本章 [第 17.4 节](#sec-geom-poincare) Lie–Poisson）；（3）最优控制中运行代价关于控制速度的对偶（Hamilton–Jacobi–Bellman 偏微分方程与 Pontryagin 协态流，[第 17.6 节](#sec-geom-interface)）。

<a id="exam-geom-2r"></a>

> [!TIP]
> **例 17.1：平面 2R 机械臂的 Hamiltonian 与隐藏在 $\mathbf{M}^{-1}$ 中的科氏力**
>
> 承第 12 章平面 2R 臂（[第 13.6 节](13_拉格朗日动力学与运动方程.md#sec-lag-2r)）闭式质量矩阵 $\mathbf{M}(\boldsymbol{\theta})=\begin{psmallmatrix}\alpha+2\beta\cos\theta_2 & \delta+\beta\cos\theta_2\\ \delta+\beta\cos\theta_2 & \delta\end{psmallmatrix}$（其中 $\det\mathbf{M}=\alpha\delta-\delta^2-\beta^2\cos^2\theta_2>0$）。由 $\mathbf{p}=\mathbf{M}(\boldsymbol{\theta})\dot{\boldsymbol{\theta}}$ 得其 Hamiltonian 为
>
>
> $$
> H(\boldsymbol{\theta},\mathbf{p})=\frac{1}{2}\mathbf{p}^\top\mathbf{M}^{-1}(\boldsymbol{\theta})\,\mathbf{p}+V(\boldsymbol{\theta}),\qquad
>   \mathbf{M}^{-1}(\boldsymbol{\theta})=\frac{1}{\det\mathbf{M}(\boldsymbol{\theta})}
>   \begin{pmatrix}\delta & -(\delta+\beta\cos\theta_2)\\ -(\delta+\beta\cos\theta_2) & \alpha+2\beta\cos\theta_2\end{pmatrix}.
> $$
>
>
> 注意 $\mathbf{M}^{-1}$ 仅显含肘角 $\theta_2$ 而完全不含肩角 $\theta_1$：若置于水平面（$V\equiv 0$），则 $\partial H/\partial\theta_1=0$，正则方程立给 $\dot p_1=0$（绕基座总角动量 $p_1$ 守恒，即循环坐标守恒）；而对 $\theta_2$ 求偏导 $-\frac{1}{2}\mathbf{p}^\top(\partial_{\theta_2}\mathbf{M}^{-1})\mathbf{p}$ 则自动吐出全部离心与科氏耦合力矩，无需显式展开 Christoffel 符号。

> [!CAUTION]
> **陷阱：概念误区：误以为任何坐标下的 Hamiltonian 都恒等于机械能 $T+V$**
>
> 等式 $H=T+V$ 成立的充要前提是系统为定常自然系统（拉格朗日量中动能是 $\dot{\mathbf{q}}$ 的齐次二次型、不含速度一次项，且坐标变换与约束不显含时间 $t$）。一旦在匀速旋转参考系（如自旋卫星随体系或旋转转台）中建模，绝对速度展开会向 $L$ 注入牵连速度一次项，此时 Legendre 对偶 $H=\mathbf{p}^\top\dot{\mathbf{q}}-L$ 将等于守恒的广义 Jacobi 能量（含离心势修正）而*不等于*实验室机械能 $T+V$！务必分清两条独立判据：$\partial H/\partial t=0$（且 $\boldsymbol{\tau}=\mathbf{0}$）决定 $H$ 是否沿轨守恒；系统是否为定常自然系统决定 $H$ 是否等于 $T+V$。

> [!WARNING]
> **练习**
>
> 1.  单摆拉格朗日量为 $L(\theta,\dot\theta)=\frac{1}{2}m\ell^2\dot\theta^2-mg\ell(1-\cos\theta)$。写出广义动量 $p$、哈密顿量 $H(\theta,p)$ 及一阶正则方程，并验证无阻尼时 $\dot H=0$。
>
> 2.  直接由 [式 (17.4)](#eq-geom-poisson) 验证基本括号 $\{q^i,p_j\}=\delta^i_j$，并证明任意光滑函数恒满足 $\{H,H\}=0$。
>
> 3.  利用矩阵求导恒等式 $\partial_{q^i}(\mathbf{M}^{-1})=-\mathbf{M}^{-1}(\partial_{q^i}\mathbf{M})\mathbf{M}^{-1}$，验证正则方程 $\dot{\mathbf{p}}=-\partial_{\mathbf{q}}(\frac{1}{2}\mathbf{p}^\top\mathbf{M}^{-1}\mathbf{p}+V)+\boldsymbol{\tau}$ 代回 $\mathbf{p}=\mathbf{M}\dot{\mathbf{q}}$ 后与标准拉格朗日方程逐项等价。
>
> *参考要点*：（1）$p=m\ell^2\dot\theta$，$H=p^2/(2m\ell^2)+mg\ell(1-\cos\theta)$，$\dot\theta=p/(m\ell^2)$，$\dot p=-mg\ell\sin\theta$，$\dot H=\dot\theta\dot p+mg\ell\sin\theta\,\dot\theta=0$；（2）代入偏导定义即得 $\delta^i_j$，反对称性令 $\{H,H\}=-\{H,H\}=0$；（3）$-\frac{1}{2}\mathbf{p}^\top\partial_{q^i}(\mathbf{M}^{-1})\mathbf{p}=+\frac{1}{2}\dot{\mathbf{q}}^\top(\partial_{q^i}\mathbf{M})\dot{\mathbf{q}}=\partial_{q^i}T$，移项即 $\frac{\mathrm{d}}{\mathrm{d}t}(\mathbf{M}\dot{\mathbf{q}})-\partial_{\mathbf{q}}T+\partial_{\mathbf{q}}V=\boldsymbol{\tau}$。

<a id="sec-geom-symplectic"></a>
## 辛流形与 Hamilton 流保辛定理
上一节正则方程与 Poisson 括号中反复登场的分块反对称矩阵 $\mathbb{J}$，在任意坐标变换下对应余切丛 $T^*\mathcal{C}$ 上的一个内禀几何对象——**典则辛形式**（canonical symplectic form）$\omega$。本节用最精简的微分形式语言给出 Hamilton 流保辛定理的一行证明，并澄清保辛与保相体积的严格强弱关系。

**外微分形式与 Cartan 公式的自包含几何字典。** 流形 $M$ 上的*$1$-形式* $\alpha=\sum_i a_i(x)\,\mathrm{d}x^i$ 在每点处吃进一个切向量、线性输出一个实数（例如功微元 $\sum_i\tau_i\,\mathrm{d}q^i$）；*$2$-形式* $\omega$ 在每点处吃进一对切向量 $(X,Y)$、双线性且*反对称*地输出有向投影面积（$\omega(X,Y)=-\omega(Y,X)$）。两个 $1$-形式的*楔积*定义为 $(\alpha\wedge\beta)(X,Y):=\alpha(X)\beta(Y)-\alpha(Y)\beta(X)$。*外微分*算子 $\mathrm{d}$ 将 $k$-形式映为 $(k+1)$-形式，满足幂零铁律 $\mathrm{d}^2=\mathrm{d}\circ\mathrm{d}=0$（混合二阶偏导对称性与楔积反对称性正交相消）。向量场 $X$ 对 $2$-形式的*内积（缩并）* $\iota_X\omega$ 将第一个槽位填入 $X$ 降为 $1$-形式：$(\iota_X\omega)(Y):=\omega(X,Y)$。光滑映射 $\varphi$ 的*拉回* $(\varphi^*\omega)_x(X,Y):=\omega_{\varphi(x)}(\mathrm{d}\varphi_x X,\mathrm{d}\varphi_x Y)$ 将目标端面积度量拉回源端；沿向量场 $X$ 生成的相流 $\varphi_t$ 求拉回的瞬时变化率即 *Lie 导数* $\mathcal{L}_X\omega:=\frac{\mathrm{d}}{\mathrm{d}t}\big|_{t=0}\varphi_t^*\omega$，它满足著名的 **Cartan 魔术公式**：

$$
\mathcal{L}_X\omega=\mathrm{d}(\iota_X\omega)+\iota_X(\mathrm{d}\omega).
$$

<a id="def-geom-symplectic-manifold"></a>

> [!TIP]
> **定义 17.1：辛流形与余切丛典则辛形式**
>
> 偶数维光滑流形 $M^{2n}$ 配上 $2$-形式 $\omega$ 称为**辛流形** $(M,\omega)$，若 $\omega$ 同时满足：（i）*闭性* $\mathrm{d}\omega=0$；（ii）*处处非退化*，即对任意非零切向量 $X\ne 0$ 恒存在 $Y$ 使 $\omega(X,Y)\ne 0$（局部坐标矩阵可逆）。任意位形流形 $\mathcal{C}$ 的余切丛 $M=T^*\mathcal{C}$ 天然携带无坐标依赖的 *Liouville 重言 $1$-形式* $\theta=\sum_{i=1}^n p_i\,\mathrm{d}q^i$，对其取负外微分即得**典则辛形式**：
>
>
> <a id="eq-geom-canonical-form"></a>
>
> $$
> \omega:=-\,\mathrm{d}\theta=\sum_{i=1}^n\mathrm{d}q^i\wedge\mathrm{d}p_i . \tag{17.7}
> $$
>
>
> 由 $\mathrm{d}^2=0$ 知 $\mathrm{d}\omega=-\mathrm{d}^2\theta=0$ 自动闭，且在局部坐标 $(q^1,\dots,q^n,p_1,\dots,p_n)$ 下其双线性型矩阵恰为可逆阵 $\mathbb{J}$，故一切机器人的余切相空间 $T^*\mathcal{C}$ 天生是辛流形。

奇数维反对称矩阵满足 $\det\mathbb{A}=\det(-\mathbb{A}^\top)=(-1)^{2k+1}\det\mathbb{A}\Rightarrow\det\mathbb{A}=0$，故辛流形维数必为偶数；更有甚者，与拥有局部曲率不变量的黎曼几何截然不同，辛几何局部完全平坦同构：

<a id="thm-geom-darboux"></a>

> [!WARNING]
> **定理 17.1：Darboux 定理：辛流形无局部不变量**
>
> 设 $(M^{2n},\omega)$ 为任意辛流形，则任意点 $x\in M$ 邻域内恒存在局部典则坐标卡 $(q^1,\dots,q^n,p_1,\dots,p_n)$，使得 $\omega=\sum_{i=1}^n\mathrm{d}q^i\wedge\mathrm{d}p_i$ [Arnold, 1989; da Silva, 2008]。

> [!NOTE]
> **证明**
>
> （Moser 同伦路径法骨架）在 $x$ 点取线性坐标使 $\omega_x=(\omega_0)_x$，其中 $\omega_0=\sum_i\mathrm{d}q^i\wedge\mathrm{d}p_i$。构造插值族 $\omega_t=(1-t)\omega_0+t\omega$（$t\in[0,1]$），在小邻域内 $\omega_t$ 闭且保持非退化。由 $\mathrm{d}(\omega-\omega_0)=0$ 及局部 Poincaré 引理，存在 $1$-形式 $\alpha$（满足 $\alpha_x=0$）使 $\omega-\omega_0=\mathrm{d}\alpha$。利用 $\omega_t$ 非退化唯一解出时变向量场 $X_t$ 使 $\iota_{X_t}\omega_t=-\alpha$，设其流为 $\varphi_t$（$\varphi_t(x)=x$），由 Cartan 公式得
>
>
> $$
> \frac{\mathrm{d}}{\mathrm{d}t}\big(\varphi_t^*\omega_t\big)
>   =\varphi_t^*\big(\mathcal{L}_{X_t}\omega_t+\dot\omega_t\big)
>   =\varphi_t^*\big(\mathrm{d}\iota_{X_t}\omega_t+\omega-\omega_0\big)
>   =\varphi_t^*\big(-\mathrm{d}\alpha+\mathrm{d}\alpha\big)=0.
> $$
>
>
> 故 $\varphi_1^*\omega=\varphi_0^*\omega_0=\omega_0$，局部微分同胚 $\varphi_1$ 即给出所求 Darboux 典则坐标。 $\square$

**Hamilton 向量场与流保辛定理。** 给定光滑函数 $H\in C^\infty(M)$，$\omega$ 的非退化性唯一确定一个称为 **Hamilton 向量场**（辛梯度）的切向量场 $X_H$：

<a id="eq-geom-hamvf"></a>

$$
\iota_{X_H}\omega=\mathrm{d}H . \tag{17.8}
$$

在 Darboux 坐标下代入 $X_H=\sum_i(\dot q^i\partial_{q^i}+\dot p_i\partial_{p_i})$，左端 $\iota_{X_H}\omega=\sum_i(\dot q^i\mathrm{d}p_i-\dot p_i\mathrm{d}q^i)$ 与右端 $\mathrm{d}H=\sum_i(\partial_{q^i}H\,\mathrm{d}q^i+\partial_{p_i}H\,\mathrm{d}p_i)$ 逐项相等，当场吐出正则方程 $\dot q^i=\partial_{p_i}H,\,\dot p_i=-\partial_{q^i}H$——正则方程那一对正负号并非人为凑巧，而是辛形式反对称性的直接投影！

<a id="thm-geom-flow-symplectic"></a>

> [!WARNING]
> **定理 17.2：Hamilton 流保辛定理**
>
> 设 $\varphi_t:M\to M$ 为自治（或非自治）Hamilton 向量场 $X_H$ 生成的相流，则对一切时刻 $t$ 恒有 $\varphi_t^*\omega=\omega$。

> [!NOTE]
> **证明**
>
> 对 $\omega$ 沿 $X_H$ 应用 Cartan 魔术公式，仅用 $\mathrm{d}^2=0$ 与 $\mathrm{d}\omega=0$ 两步即得
>
>
> $$
> \mathcal{L}_{X_H}\omega=\mathrm{d}(\iota_{X_H}\omega)+\iota_{X_H}(\mathrm{d}\omega)
>   =\mathrm{d}(\mathrm{d}H)+\iota_{X_H}(0)=0 .
> $$
>
>
> 再由流导数公式 $\frac{\mathrm{d}}{\mathrm{d}t}(\varphi_t^*\omega)=\varphi_t^*(\mathcal{L}_{X_H}\omega)=0$ 及初值 $\varphi_0=\mathrm{id}$，立得 $\varphi_t^*\omega=\omega$。 $\square$

<a id="ins-geom-flow-soul"></a>

> [!TIP]
> **洞见 17.2：由 $\mathcal{L}_{X_H}\omega=0$ 直接流出的四条经典定性定律**
>
> 一行保辛恒等式统摄了保守力学系统的全局定性骨架：（1）*自治能量守恒*：当 $\partial_t H=0$ 时，$\dot H=\mathrm{d}H(X_H)=\omega(X_H,X_H)=0$；（2）*Liouville 相体积不可压缩*：$2n$ 维体积形式 $\Omega=\omega^{\wedge n}/n!$ 满足 $\varphi_t^*\Omega=(\varphi_t^*\omega)^{\wedge n}/n!=\Omega$；（3）*不存在渐近稳定吸引子*：渐近稳定平衡点要求邻域相体积随时间严格收缩至零，与 Liouville 保体积直接矛盾——这从根本上解释了**为什么镇定一台保守机械臂必须由控制器注入阻尼耗散（主动打破辛结构）**；（4）*Poincaré 回归定理*：当相轨被限制在有限测度的紧致等能面内时，几乎所有初值都会无穷多次重返初值任意小邻域。

在局部典则坐标下，光滑映射 $\varphi:\mathbb{R}^{2n}\to\mathbb{R}^{2n}$ 保辛（称为**正则变换**或**辛同胚**）当且仅当其切映射雅可比矩阵 $\mathbb{M}(x)=\partial\varphi/\partial x$ 处处属于实辛群 $\mathrm{Sp}(2n,\mathbb{R})$：

<a id="eq-geom-symplectic-condition"></a>

$$
\mathbb{M}^\top\,\mathbb{J}\,\mathbb{M}=\mathbb{J} . \tag{17.9}
$$

> [!CAUTION]
> **陷阱：概念误区：在多自由度系统中把“保辛”弱化等同于“保相体积”**
>
> 仅在单自由度系统（$n=1$，二维相平面）中，“保面积 $\det\mathbb{M}=1$”与“保辛 $\mathbb{M}^\top\mathbb{J}\mathbb{M}=\mathbb{J}$”等价。一旦自由度数 $n\ge 2$，保辛严格强于保体积！例如在四维相空间 $(q^1,q^2,p_1,p_2)$ 中，线性缩放 $(q^1,p_1,q^2,p_2)\mapsto(2q^1,2p_1,\frac{1}{2}q^2,\frac{1}{2}p_2)$ 的行列式为 $4\times\frac{1}{4}=1$（严格保四维总体积），但拉回辛形式变为 $4\,\mathrm{d}q^1\wedge\mathrm{d}p_1+\frac{1}{4}\mathrm{d}q^2\wedge\mathrm{d}p_2\ne\omega$，不保辛（Gromov 辛骆驼非挤压定理正是这一刚性的著名几何体现）。在数值积分中，仅保体积而不保辛的算法并不具备 [定理 17.7](#thm-geom-backward-error) 的修正哈密顿量结构与长时能量有界性。

<a id="ins-geom-darboux"></a>

> [!TIP]
> **洞见 17.3：位形黎曼几何与相空间辛几何的双层对照**
>
> 同一台机器人同时承载着两层互补几何：在 $n$ 维位形空间 $\mathcal{C}$ 上，对称正定质量矩阵 $\mathbf{M}(\mathbf{q})$ 定义了**黎曼几何**（任意维数、具有局部曲率张量，自由运动走测地线 [式 (17.6)](#eq-geom-geodesic)，保度量等距变换是稀少刚性的有限维群）；在 $2n$ 维余切相空间 $T^*\mathcal{C}$ 上，反对称闭 $2$-形式 $\omega$ 定义了**辛几何**（必偶数维、Darboux 定理消除一切局部曲率，无穷维辛同胚群异常丰富，负责守住全局守恒结构）。看清这两层分工，便打通了拉格朗日测地线视角与哈密顿相流视角。

> [!WARNING]
> **练习**
>
> 1.  由辛矩阵条件 [式 (17.9)](#eq-geom-symplectic-condition) 证明：对任意 $\mathbb{M}\in\mathrm{Sp}(2n,\mathbb{R})$ 必有 $(\det\mathbb{M})^2=1$（更精细的 Pfaffian 论证可定出 $\det\mathbb{M}=+1$）。
>
> 2.  对线性自治哈密顿系统 $\dot x=\mathbb{J}\mathbb{S}x$（其中 Hessian 矩阵 $\mathbb{S}=\mathbb{S}^\top$ 对称），直接求导验证基解矩阵 $\mathbb{M}(t)=\exp(t\mathbb{J}\mathbb{S})$ 对一切 $t\in\mathbb{R}$ 满足 $\mathbb{M}(t)^\top\mathbb{J}\mathbb{M}(t)=\mathbb{J}$。
>
> 3.  证明带线性粘滞阻尼的单摆 $\dot\theta=p/(m\ell^2),\,\dot p=-mg\ell\sin\theta-b\dot\theta$（$b>0$）相流散度恒为负，从而不可能写成标准典则辛形式下的保守 Hamilton 系统。
>
> *参考要点*：（1）两边取行列式得 $(\det\mathbb{M})^2\det\mathbb{J}=\det\mathbb{J}$，因 $\det\mathbb{J}=1$ 立得 $(\det\mathbb{M})^2=1$；（2）$\frac{\mathrm{d}}{\mathrm{d}t}(\mathbb{M}^\top\mathbb{J}\mathbb{M})=\mathbb{M}^\top(-\mathbb{S}\mathbb{J}\mathbb{J}+\mathbb{J}\mathbb{J}\mathbb{S})\mathbb{M}=\mathbf{0}$（因 $\mathbb{J}^2=-\mathbf{I}$），结合 $\mathbb{M}(0)=\mathbf{I}$ 即证；（3）向量场散度 $\partial_\theta\dot\theta+\partial_p\dot p=-b/(m\ell^2)<0$，相面积按 $\mathrm{e}^{-(b/m\ell^2)t}$ 指数收缩，违背 Liouville 定理。

<a id="sec-geom-momentum"></a>
## 动量映射与辛版 Noether 定理
拉格朗日版本的 Noether 定理指出每一维连续对称对应一个守恒标量，但并未揭示多个守恒量之间的代数结构。辛几何通过**动量映射**（momentum map）将“群对称作用 $\to$ 守恒向量 $\to$ 守恒量之间的李代数括号”一气呵成地串联起来，并直接给出重力场下浮基机器人守恒量破缺的精确计数。

设李群 $G$ 保辛地作用于辛流形 $(P,\omega)$：每个群元 $g\in G$ 诱导辛同胚 $\Phi_g:P\to P$（$\Phi_g^*\omega=\omega$）。每个李代数元 $\boldsymbol{\xi}\in\mathfrak{g}$ 在 $P$ 上生成一条*无穷小生成元向量场* $\boldsymbol{\xi}_P(x):=\frac{\mathrm{d}}{\mathrm{d}t}\big|_{t=0}\Phi_{\exp(t\boldsymbol{\xi})}(x)$。

<a id="def-geom-momentum-map"></a>

> [!TIP]
> **定义 17.2：辛作用的动量映射**
>
> 光滑映射 $\mathsf{J}:P\to\mathfrak{g}^*$ 称为李群 $G$ 辛作用的**动量映射**，若对每个 $\boldsymbol{\xi}\in\mathfrak{g}$，其配对标量函数 $\mathsf{J}_{\boldsymbol{\xi}}(x):=\langle\mathsf{J}(x),\boldsymbol{\xi}\rangle$ 恰好是无穷小生成元向量场 $\boldsymbol{\xi}_P$ 的哈密顿生成函数：
>
>
> <a id="eq-geom-momentum-map"></a>
>
> $$
> \iota_{\boldsymbol{\xi}_P}\omega=\mathrm{d}\mathsf{J}_{\boldsymbol{\xi}}
>   \qquad\bigl(\text{等价于 }\ \boldsymbol{\xi}_P=X_{\mathsf{J}_{\boldsymbol{\xi}}}\bigr). \tag{17.10}
> $$
>

位形流形群作用 $\Psi_g:\mathcal{C}\to\mathcal{C}$ 自然提升到余切丛 $T^*\mathcal{C}$ 时，重言 $1$-形式 $\theta$ 保持不变，故动量映射恒存在且显式由 $\mathsf{J}_{\boldsymbol{\xi}}(\mathbf{q},\mathbf{p})=\langle\mathbf{p},\,\boldsymbol{\xi}_{\mathcal{C}}(\mathbf{q})\rangle$ 给出。核验三组经典实例：

- *空间平移群 $G=\mathbb{R}^3$ 作用于 $T^*\mathbb{R}^3$*：$\boldsymbol{\xi}_{\mathbb{R}^3}=\boldsymbol{\xi}$，故 $\mathsf{J}_{\boldsymbol{\xi}}=\mathbf{p}\cdot\boldsymbol{\xi}$，即 $\mathsf{J}(\mathbf{q},\mathbf{p})=\mathbf{p}$（**线动量**）；

- *三维旋转群 $G=\mathrm{SO}(3)$ 作用于 $T^*\mathbb{R}^3$*：$\boldsymbol{\xi}_{\mathbb{R}^3}(\mathbf{q})=\boldsymbol{\omega}\times\mathbf{q}$，故 $\mathsf{J}_{\boldsymbol{\omega}}=\mathbf{p}\cdot(\boldsymbol{\omega}\times\mathbf{q})=(\mathbf{q}\times\mathbf{p})\cdot\boldsymbol{\omega}$，即 $\mathsf{J}(\mathbf{q},\mathbf{p})=\mathbf{q}\times\mathbf{p}$（**绕原点角动量**）；

- *刚体运动群 $G=\mathrm{SE}(3)$ 作用于 $T^*\mathrm{SE}(3)$*：按全卷统一的角速度在前排序 $\boldsymbol{\xi}=[\boldsymbol{\omega};\,\mathbf{v}]\in\mathfrak{se}(3)$，动量映射输出 $\mathsf{J}=(\text{关于原点的角动量},\ \text{线动量})\in\mathfrak{se}(3)^*\cong\mathbb{R}^6$——这正是第 11 章六维空间动量与第 14 章整机质心动量（[第 15.2 节](15_浮动基与约束动力学.md#sec-fb-cmm)）的辛几何母本。

<a id="thm-geom-noether"></a>

> [!WARNING]
> **定理 17.3：辛版 Noether 守恒定理**
>
> 若系统哈密顿量 $H:P\to\mathbb{R}$ 在李群 $G$ 作用下保持不变（即对一切 $g\in G$ 有 $H\circ\Phi_g=H$），则动量映射 $\mathsf{J}$ 沿 Hamilton 流 $\varphi_t$ 严格守恒：$\frac{\mathrm{d}}{\mathrm{d}t}\mathsf{J}(\varphi_t(x))=\mathbf{0}$。

> [!NOTE]
> **证明**
>
> 对任意 $\boldsymbol{\xi}\in\mathfrak{g}$，将 $H(\Phi_{\exp(s\boldsymbol{\xi})}(x))=H(x)$ 在 $s=0$ 求导得无穷小不变性 $\mathrm{d}H(\boldsymbol{\xi}_P)=0$。计算 $\mathsf{J}_{\boldsymbol{\xi}}$ 沿 $X_H$ 的演化率并利用 [式 (17.10)](#eq-geom-momentum-map)、[式 (17.8)](#eq-geom-hamvf) 及 $\omega$ 反对称性：
>
>
> $$
> \frac{\mathrm{d}}{\mathrm{d}t}\mathsf{J}_{\boldsymbol{\xi}}(\varphi_t(x))
>   =\{\mathsf{J}_{\boldsymbol{\xi}},H\}
>   =\omega\big(X_{\mathsf{J}_{\boldsymbol{\xi}}},\,X_H\big)
>   =\omega(\boldsymbol{\xi}_P,\,X_H)
>   =-\,(\iota_{X_H}\omega)(\boldsymbol{\xi}_P)
>   =-\,\mathrm{d}H(\boldsymbol{\xi}_P)=0 .
> $$
>
>
> 由 $\boldsymbol{\xi}\in\mathfrak{g}$ 的任意性即证 $\dot{\mathsf{J}}=\mathbf{0}$。 $\square$

更进一步，由位形提升诱导的动量映射天然满足余伴随等变性 $\mathsf{J}(\Phi_g(x))=\operatorname{Ad}^*_{g^{-1}}\mathsf{J}(x)$，微分化后直接锁死守恒量之间的 Poisson 代数同态：

<a id="eq-geom-momap-algebra"></a>

$$
\big\{\mathsf{J}_{\boldsymbol{\xi}},\,\mathsf{J}_{\boldsymbol{\eta}}\big\}=\mathsf{J}_{[\boldsymbol{\xi},\boldsymbol{\eta}]} . \tag{17.11}
$$

<a id="ins-geom-noether-algebra"></a>

> [!TIP]
> **洞见 17.4：对称破缺阶梯精确裁定哪些动量分量守恒**
>
> 将 [式 (17.11)](#eq-geom-momap-algebra) 应用于 $\mathrm{SO}(3)$，立得角动量三分量的基本括号 $\{L_1,L_2\}=L_3$（及轮换），与 $\mathfrak{so}(3)$ 叉积结构常数一一对应。更重要的是，当环境外场逐步破缺对称群 $G$ 时，剩余不变子群维数*二值而精确地*裁定了惯性系下守恒动量的个数（[表 17.1](#tab-geom-noether)）：无重力太空中 $\mathrm{SE}(3)$ 全对称给出 $6$ 个空间动量守恒；开启竖直均匀重力 $V=mgz$ 后，竖直平移及绕水平轴旋转均改变高度 $z$，不变子群精确缩减为三维水平刚体运动群 $\mathrm{SE}(2)$（两维水平平移加绕竖直 $z$ 轴旋转），故关于固定世界原点仅剩水平线动量 $(l_x,l_y)$ 与竖直轴角动量 $k_z$ 守恒！（注：在腾空飞行相中，若按第 14 章 [定理 15.1](15_浮动基与约束动力学.md#thm-fb-flight-conserve) 将参考点动态跟移到加速下落的整机质心 $\mathbf{p}_G(t)$，由于重力对质心力矩为零，绕质心的全部三个角动量分量 $\mathbf{k}_G$ 均严格守恒。）

<a id="tab-geom-noether"></a>

*表 17.1：外场与约束引起的对称群破缺及固定惯性系守恒动量维数*

| 物理场景 | 保持 $H$ 不变的对称群 $G$ | 固定惯性原点下的 Noether 守恒量（维数） |
|:---|:---|:---|
| 太空中自由漂浮（无外场） | $\mathrm{SE}(3)$ | 全部角动量与线动量 $(\mathbf{k}_O,\mathbf{l})$（$6$ 维） |
| 均匀竖直重力场（腾空飞行相） | $\mathrm{SE}(2)$ | 绕竖轴角动量 $k_z$ $+$ 水平线动量 $(l_x,l_y)$（$3$ 维） |
| 均匀重力场 $+$ 固定轴铰接 | $\mathrm{SO}(2)$（当转轴竖直时） | 仅绕该竖直转轴的角动量 $k_z$（$1$ 维） |

> [!CAUTION]
> **陷阱：思维陷阱：误把 Noether 对称守恒当作随力幅渐变的光滑近似性质**
>
> Noether 守恒与否取决于对称群是否保持 $H$ 不变，是一个离散的“有或无”判据：即便在月球微重力环境下，竖直平移对称同样破缺，长时间内竖直线动量仍按 $-m g_{\mathrm{moon}}t$ 单调漂移而非守恒；反过来，再笨重的人形机器人一旦双脚腾空（忽略风阻），重力对质心严格无力矩，绕质心角动量 $\mathbf{k}_G$ 便在触地前精确守恒，绝不因机器人体重大而打任何折扣。

> [!WARNING]
> **练习**
>
> 1.  在三维质点相空间 $T^*\mathbb{R}^3$ 上，直接按定义 [式 (17.4)](#eq-geom-poisson) 计算角动量分量 $L_1=q^2 p_3-q^3 p_2$ 与 $L_2=q^3 p_1-q^1 p_3$ 的典则 Poisson 括号，验证 $\{L_1,L_2\}=L_3$。
>
> 2.  一台无驱动机器人在倾角为 $\theta\in(0,\pi/2)$ 的无限大光滑无摩擦斜面上自由滑行（受均匀竖直重力作用）。指出保持 $H=T+V$ 不变的连续对称群及对应的守恒动量分量。
>
> *参考要点*：（1）逐项展开偏导仅在 $q^3,p_3$ 槽位非零：$\{L_1,L_2\}=(-q^2)(-p_1)-(p_2)(q^1)=q^1 p_2-q^2 p_1=L_3$；（2）沿斜面水平等高线方向的单参数平移群 $\mathbb{R}$ 保持重力高度 $z$ 与动能同时不变（斜面倾斜同时破坏了绕斜面法向的旋转对称与沿坡向下的平移对称），故仅沿水平等高线方向的线动量分量守恒。

<a id="sec-geom-poincare"></a>
## Lie–Poisson 对称约化、Casimir 辛叶与重陀螺半直积
现在正面解答章首的核心追问：单块自由刚体的完整相空间是 $6$ 维余切丛 $T^*\mathrm{SO}(3)$（或含平动的 $12$ 维 $T^*\mathrm{SE}(3)$），为何 Euler 方程 $\dot{\boldsymbol{\pi}}=\boldsymbol{\pi}\times\boldsymbol{\omega}$ 能在完全不知道姿态 $\mathbf{R}\in\mathrm{SO}(3)$ 的情况下独立演化？几何根源在于自由刚体的哈密顿量对群左平移不变，商掉对称群 $G$ 后，余切丛 $T^*G$ 直接塌缩为奇数或低维的李代数对偶空间 $T^*G/G\cong\mathfrak{g}^*$——这就是与第 14 章速度侧 Euler–Poincaré 方程严格对偶的动量侧 **Lie–Poisson 约化** [Marsden et al., 1999]。

**Poisson 流形与左约化 Lie–Poisson 方程。** 一般**Poisson 流形** $(P,\{\cdot,\cdot\})$ 仅要求括号满足双线性、反对称、Leibniz 导子律与 Jacobi 恒等式，*允许括号退化且允许流形为奇数维*（如三维体角动量空间 $\mathfrak{so}(3)^*\cong\mathbb{R}^3$）。李群 $G$ 的李代数对偶空间 $\mathfrak{g}^*$ 天生携带典则线性 Poisson 结构：

<a id="def-geom-lie-poisson"></a>

> [!TIP]
> **定义 17.3：Lie–Poisson 括号与 Lie–Poisson 运动方程**
>
> 对光滑函数 $F,G\in C^\infty(\mathfrak{g}^*)$，定义其在点 $\boldsymbol{\mu}\in\mathfrak{g}^*$ 处的变分导数 $\delta F/\delta\boldsymbol{\mu}\in\mathfrak{g}$ 满足方向导数配对 $\mathrm{d}F(\boldsymbol{\mu})\cdot\delta\boldsymbol{\mu}=\langle\delta\boldsymbol{\mu},\,\delta F/\delta\boldsymbol{\mu}\rangle$。右/左不变系统诱导的典则 **Lie–Poisson 括号**为
>
>
> <a id="eq-geom-lie-poisson"></a>
>
> $$
> \{F,G\}_\pm(\boldsymbol{\mu}):=\pm\Bigl\langle\boldsymbol{\mu},\,\Bigl[\frac{\delta F}{\delta\boldsymbol{\mu}},\,\frac{\delta G}{\delta\boldsymbol{\mu}}\Bigr]\Bigr\rangle , \tag{17.12}
> $$
>
>
> 其中机体系刚体动力学对应*左不变约化*，取负号“$-$”。对约化哈密顿量 $H:\mathfrak{g}^*\to\mathbb{R}$，由演化律 $\dot F=\{F,H\}_-$、李括号反对称性及全书统一余伴随定义 $\langle\operatorname{ad}^*_{\boldsymbol{\xi}}\boldsymbol{\mu},\boldsymbol{\eta}\rangle=\langle\boldsymbol{\mu},[\boldsymbol{\xi},\boldsymbol{\eta}]\rangle$，对任意检验函数 $F$ 有
>
>
> $$
> \Bigl\langle\dot{\boldsymbol{\mu}},\,\frac{\delta F}{\delta\boldsymbol{\mu}}\Bigr\rangle
>   =-\Bigl\langle\boldsymbol{\mu},\,\Bigl[\frac{\delta F}{\delta\boldsymbol{\mu}},\,\frac{\delta H}{\delta\boldsymbol{\mu}}\Bigr]\Bigr\rangle
>   =+\Bigl\langle\boldsymbol{\mu},\,\Bigl[\frac{\delta H}{\delta\boldsymbol{\mu}},\,\frac{\delta F}{\delta\boldsymbol{\mu}}\Bigr]\Bigr\rangle
>   =\Bigl\langle\operatorname{ad}^*_{\delta H/\delta\boldsymbol{\mu}}\boldsymbol{\mu},\,\frac{\delta F}{\delta\boldsymbol{\mu}}\Bigr\rangle,
> $$
>
>
> 从而导出左不变 **Lie–Poisson 运动方程**：
>
>
> <a id="eq-geom-lp-equation"></a>
>
> $$
> \boxed{\;\dot{\boldsymbol{\mu}}=\operatorname{ad}^*_{\delta H/\delta\boldsymbol{\mu}}\,\boldsymbol{\mu}\;} \tag{17.13}
> $$
>
>
> （若有体坐标外力旋量 $\mathcal{F}_{\mathrm{ext}}\in\mathfrak{g}^*$ 作用，则在右端加上 $+\mathcal{F}_{\mathrm{ext}}$）。

经李代数纤维上的 Legendre 变换 $\boldsymbol{\mu}=\partial\ell/\partial\boldsymbol{\xi}$、$\boldsymbol{\xi}=\delta H/\delta\boldsymbol{\mu}$，[式 (17.13)](#eq-geom-lp-equation) 与第 14 章 Euler–Poincaré 方程 [式 (15.13)](15_浮动基与约束动力学.md#eq-fb-euler-poincare) 逐字等价（单刚体几何结构在本章闭合，多刚体浮基约化与质心动量矩阵已见 [第 15.2 节](15_浮动基与约束动力学.md#sec-fb-cmm)、[第 15.3 节](15_浮动基与约束动力学.md#sec-fb-eulerpoincare)）。

> [!CAUTION]
> **陷阱：符号与物理辨析：$\operatorname{ad}^*_{\mathcal{V}}=+\operatorname{ad}_{\mathcal{V}}^\top=-\mathcal{V}\times^*$，且陀螺项符号写反导致时间反演而非连续层能量发散**
>
> 全书严格统一余伴随算子为 $\operatorname{ad}^*_{\mathcal{V}}:=+\operatorname{ad}_{\mathcal{V}}^\top$，与第 11 章 Featherstone 空间力叉积算子 $[\mathcal{V}]_{\times^*}=-\operatorname{ad}_{\mathcal{V}}^\top$ 满足精确换算桥：
>
>
> $$
> \operatorname{ad}^*_{\mathcal{V}}=+\operatorname{ad}_{\mathcal{V}}^\top=-[\mathcal{V}]_{\times^*}=-\,\mathcal{V}\times^*(\cdot).
> $$
>
>
> 跨读几何力学文献与机器人动力学代码时必须看清这一负号差。同时，务必纠正一个常见的错误因果推断：**在无外力自由刚体方程中，若误漏负号将 $\dot{\boldsymbol{\mu}}=\operatorname{ad}^*_{\mathcal{V}}\boldsymbol{\mu}$ 写成 $-\operatorname{ad}^*_{\mathcal{V}}\boldsymbol{\mu}$，连续微分方程并不会发生“能量凭空注入而爆炸发散”！**因为由李括号反对称性，无论前面取正号还是负号，陀螺耦合项的瞬时机械功率恒严格为零：
>
>
> $$
> \dot H=\Bigl\langle\pm\operatorname{ad}^*_{\delta H/\delta\boldsymbol{\mu}}\boldsymbol{\mu},\,\frac{\delta H}{\delta\boldsymbol{\mu}}\Bigr\rangle
>   =\pm\Bigl\langle\boldsymbol{\mu},\,\Bigl[\frac{\delta H}{\delta\boldsymbol{\mu}},\,\frac{\delta H}{\delta\boldsymbol{\mu}}\Bigr]\Bigr\rangle\equiv 0,
> $$
>
>
> Casimir 模长 $\|\boldsymbol{\pi}\|_2^2$ 同样在正负两种符号下严格守恒！反号真正的物理后果是**时间反演**（$t\to -t$）：刚体自由进动手性与网球拍翻转方向全部倒放，而能量曲线却纹丝不动——这恰恰使该符号错误极其隐蔽，单查能量守恒根本无法检出。仿真中若观察到自由刚体动能单调暴涨，真凶必是采用了显式 Euler 等非辛时间离散格式引入的数值截断漂移（见下节 [第 17.5 节](#sec-geom-integrators)）；唯有在主动计算力矩控制中把反号陀螺项用作前馈抵消时，才会把抵消变成双倍正反馈而向闭环泵入能量。

**两次退化检验：精确还原 $\mathrm{SO}(3)$ Euler 方程与 $\mathrm{SE}(3)$ 空间 Newton–Euler 方程。**

> [!NOTE]
> **推导：$\mathfrak{so}(3)^*$ 与 $\mathfrak{se}(3)^*$ 上的 Lie–Poisson 退化检验**
>
> *（1）纯转动 $\mathfrak{g}=\mathfrak{so}(3)$*：体角动量 $\boldsymbol{\mu}=\boldsymbol{\pi}=\mathbf{I}_c\boldsymbol{\omega}\in\mathbb{R}^3$，李括号为叉积 $[\boldsymbol{\omega},\boldsymbol{\eta}]=\boldsymbol{\omega}\times\boldsymbol{\eta}$，自由刚体哈密顿量 $H(\boldsymbol{\pi})=\frac{1}{2}\boldsymbol{\pi}^\top\mathbf{I}_c^{-1}\boldsymbol{\pi}$ 给出 $\delta H/\delta\boldsymbol{\pi}=\mathbf{I}_c^{-1}\boldsymbol{\pi}=\boldsymbol{\omega}$。由标量三重积轮换 $\langle\operatorname{ad}^*_{\boldsymbol{\omega}}\boldsymbol{\pi},\boldsymbol{\eta}\rangle=\boldsymbol{\pi}\cdot(\boldsymbol{\omega}\times\boldsymbol{\eta})=(\boldsymbol{\pi}\times\boldsymbol{\omega})\cdot\boldsymbol{\eta}$ 读出 $\operatorname{ad}^*_{\boldsymbol{\omega}}\boldsymbol{\pi}=\boldsymbol{\pi}\times\boldsymbol{\omega}$，代入 [式 (17.13)](#eq-geom-lp-equation) 得
>
>
> <a id="eq-geom-euler-rigid"></a>
>
> $$
> \dot{\boldsymbol{\pi}}=\operatorname{ad}^*_{\boldsymbol{\omega}}\boldsymbol{\pi}=\boldsymbol{\pi}\times\boldsymbol{\omega}
>   \qquad\Longleftrightarrow\qquad
>   \mathbf{I}_c\dot{\boldsymbol{\omega}}+\boldsymbol{\omega}\times(\mathbf{I}_c\boldsymbol{\omega})=\mathbf{0}, \tag{17.14}
> $$
>
>
> 逐字还原第 11 章无外力矩 Euler 刚体方程（[式 (12.6)](12_刚体动力学与空间惯量.md#eq-rbd-euler)）。
>
> *（2）六维刚体运动 $\mathfrak{g}=\mathfrak{se}(3)$*：空间动量 $\boldsymbol{\mu}=\mathcal{I}\mathcal{V}\in\mathbb{R}^6$（$\mathcal{V}=[\boldsymbol{\omega};\,\mathbf{v}]$），$H(\boldsymbol{\mu})=\frac{1}{2}\boldsymbol{\mu}^\top\mathcal{I}^{-1}\boldsymbol{\mu}$ 给出 $\delta H/\delta\boldsymbol{\mu}=\mathcal{V}$。代入 [式 (17.13)](#eq-geom-lp-equation) 并应用符号桥 $\operatorname{ad}^*_{\mathcal{V}}=-\mathcal{V}\times^*$：
>
>
> <a id="eq-geom-se3-ne"></a>
>
> $$
> \dot{\boldsymbol{\mu}}=\operatorname{ad}^*_{\mathcal{V}}\boldsymbol{\mu}=-\,\mathcal{V}\times^*(\mathcal{I}\mathcal{V})
>   \qquad\Longleftrightarrow\qquad
>   \mathcal{I}\dot{\mathcal{V}}+\mathcal{V}\times^*(\mathcal{I}\mathcal{V})=\mathbf{0}
>   \quad(\text{加外力旋量即 }+\mathcal{F}_{\mathrm{ext}}\text{ 在右端}), \tag{17.15}
> $$
>
>
> 与第 11 章空间 Newton–Euler 方程（[式 (12.30)](12_刚体动力学与空间惯量.md#eq-rbd-NE)）毫厘不差。 $\square$

<a id="ins-geom-coriolis-throughline"></a>

> [!TIP]
> **洞见 17.5：科氏与陀螺耦合项在全卷中的四副面孔在此合龙**
>
> 回望整个动力学部，非线性的速度耦合项先后以四副等价面孔现身：第 11 章的空间力叉积 $\mathcal{V}\times^*(\mathcal{I}\mathcal{V})$、第 12 章的局部坐标 Christoffel 符号 $c_{ijk}$（即 [式 (17.6)](#eq-geom-geodesic) 测地线联络）、本章 [例 17.1](#exam-geom-2r) 的逆质量矩阵梯度 $-\frac{1}{2}\mathbf{p}^\top(\partial_{\mathbf{q}}\mathbf{M}^{-1})\mathbf{p}$，以及最底层的李代数余伴随算子 $-\operatorname{ad}^*_{\mathcal{V}}\boldsymbol{\mu}$。四套语言刻画同一件几何事实：随体参考系或位形度量随运动旋转时对动量产生的无功平行移动效应。

**Casimir 函数、余伴随轨道辛叶与 Poinsot 中间轴翻转几何。** 退化 Poisson 流形上存在一类比能量守恒更顽强的结构不变量：

<a id="def-geom-casimir"></a>

> [!TIP]
> **定义 17.4：Casimir 不变量**
>
> 光滑函数 $C\in C^\infty(P)$ 称为 Poisson 流形 $(P,\{\cdot,\cdot\})$ 的 **Casimir 函数**，若对*任意*光滑函数 $F\in C^\infty(P)$ 恒有 $\{C,F\}=0$。因此，Casimir 函数在*任何*哈密顿量 $H$ 生成的动力学下都自动守恒。

在 $\mathfrak{so}(3)^*\cong\mathbb{R}^3$ 上，$C(\boldsymbol{\pi})=\|\boldsymbol{\pi}\|_2^2$ 是典则 Casimir 函数：$\{C,F\}_-=-\boldsymbol{\pi}\cdot(2\boldsymbol{\pi}\times\nabla F)=0$——无论刚体惯量张量长成什么奇形怪状，只要无外力矩，机体系下测得的角动量模长永远锁死在初始球面上！而在 $\mathfrak{se}(3)^*\cong\mathbb{R}^6$（$\boldsymbol{\mu}=[\mathbf{m};\,\mathbf{f}]$）上则有两个独立 Casimir 函数：$C_1(\boldsymbol{\mu})=\mathbf{m}\cdot\mathbf{f}$（动量旋量螺距不变量）与 $C_2(\boldsymbol{\mu})=\|\mathbf{f}\|_2^2$。

<a id="thm-geom-kks"></a>

> [!WARNING]
> **定理 17.4：Kirillov–Kostant–Souriau 辛叶分层定理**
>
> 李代数对偶 $\mathfrak{g}^*$ 被群余伴随轨道 $\mathcal{O}_{\boldsymbol{\mu}}:=\{\operatorname{Ad}^*_{g^{-1}}\boldsymbol{\mu}:g\in G\}$ 无交分层，每一片轨道 $\mathcal{O}_{\boldsymbol{\mu}}$ 都是偶数维子流形且携带典则非退化辛形式，称为 $\mathfrak{g}^*$ 的**辛叶**（symplectic leaf）：任意 Lie–Poisson 相轨永远被囚禁在其初值所在的单一辛叶上，并在该辛叶内部构成标准 Hamilton 辛流 [Marsden et al., 1999]。对 $\mathfrak{so}(3)^*$，非零辛叶恰为各半径同心球面 $S^2_r=\{\boldsymbol{\pi}\in\mathbb{R}^3:\|\boldsymbol{\pi}\|_2=r\}$。

<a id="ins-geom-poinsot"></a>

> [!TIP]
> **洞见 17.6：Poinsot 椭球—球面交线一眼读透网球拍中间轴不稳定性**
>
> 有了 [定理 17.4](#thm-geom-kks)，无外力矩三轴不等惯量刚体（主惯量 $I_1>I_2>I_3$）的全部相空间拓扑无需解椭圆函数即可一眼看穿（[图 17.1](#fig-geom-poinsot)）：相轨必落在二维角动量球面辛叶 $\|\boldsymbol{\pi}\|_2^2=r^2$ 与动能等值椭球面 $\frac{\pi_1^2}{2I_1}+\frac{\pi_2^2}{2I_2}+\frac{\pi_3^2}{2I_3}=H$ 的一维交线上！在最大惯量轴极点 $(\pm r,0,0)$（对应给定 $r$ 下的全局能量极小值）与最小惯量轴极点 $(0,0,\pm r)$（全局能量极大值）邻域，椭球与球面截出封闭小椭圆圈，故绕最大轴与最小轴的纯自旋均为 Lyapunov 稳定中心；唯独在**中间惯量轴极点 $(0,\pm r,0)$** 处，交线交叉成“$\times$”字形双曲异宿分界线（鞍点）——稍有微扰，刚体便沿球面大幅游走半周完成 $180^\circ$ 姿态翻转，这正是著名的**网球拍定理 / Dzhanibekov 效应**（在 $\boldsymbol{\omega}=(0,\Omega,0)$ 处线性化亦给出 $\ddot\epsilon_1=\frac{(I_1-I_2)(I_2-I_3)}{I_1 I_3}\Omega^2\epsilon_1$，系数严格为正而指数发散）。若刚体内部含微量柔性耗散（如 1958 年 Explorer 1 卫星的鞭状天线），内力耗散动能 $H$ 却丝毫不改空间角动量模长 $r$，轨迹便必然从高能极点 $I_3$ 跨过分界线跌落至最低能量的最大惯量轴 $I_1$ 定轴旋转。

<a id="fig-geom-poinsot"></a>

![图 17.1](assets/fig_geom_poinsot.svg)

*图 17.1：自由刚体在 $\mathfrak{so}(3)^*$ 动量球面辛叶 $S^2_r$ 上的 Poinsot 几何构造（$I_1>I_2>I_3$）：能量椭球与角动量球面的交线在最大惯量轴 $\pi_1$ 与最小惯量轴 $\pi_3$ 极点周围形成稳定闭合圈，在中间惯量轴 $\pi_2$ 处交成双曲鞍点与异宿分界线。*

<a id="thm-geom-reduction"></a>

> [!WARNING]
> **定理 17.5：Marsden–Weinstein 辛约化定理**
>
> 设李群 $G$ 等变且保辛地作用于辛流形 $(P,\omega)$ 并具有动量映射 $\mathsf{J}:P\to\mathfrak{g}^*$。若 $\boldsymbol{\mu}\in\mathfrak{g}^*$ 为 $\mathsf{J}$ 的正则值，且余伴随迷向子群 $G_{\boldsymbol{\mu}}:=\{g\in G:\operatorname{Ad}^*_{g^{-1}}\boldsymbol{\mu}=\boldsymbol{\mu}\}$ 在水平集 $\mathsf{J}^{-1}(\boldsymbol{\mu})$ 上自由且真（proper）地作用，则商流形
>
>
> <a id="eq-geom-marsden-weinstein"></a>
>
> $$
> P_{\boldsymbol{\mu}}:=\mathsf{J}^{-1}(\boldsymbol{\mu})\big/G_{\boldsymbol{\mu}} \tag{17.16}
> $$
>
>
> 天然继承唯一的非退化约化辛形式 $\omega_{\boldsymbol{\mu}}$，其维数为 $\dim P_{\boldsymbol{\mu}}=\dim P-\dim G-\dim G_{\boldsymbol{\mu}}$ [Marsden et al., 1974]。同时在 Poisson 范畴下恒有 $T^*G/G\cong\mathfrak{g}^*$。

<a id="ins-geom-reduction"></a>

> [!TIP]
> **洞见 17.7：从自由刚体商除姿态、浮基零动量降维到半直积重陀螺方程**
>
> 对称约化把三类机器人核心系统连成一线：
>
> 1.  *单刚体姿态商除*：$P=T^*\mathrm{SO}(3)$（$6$ 维）商掉左 $\mathrm{SO}(3)$ 作用得 $\mathfrak{so}(3)^*\cong\mathbb{R}^3$；若进一步通过动量映射锁死空间角动量 $\boldsymbol{\mu}\ne\mathbf{0}$（$\dim G_{\boldsymbol{\mu}}=\dim\mathrm{SO}(2)=1$），约化辛流形维数为 $6-3-1=2$，恰为 [图 17.1](#fig-geom-poinsot) 的二维球面辛叶 $S^2_{\|\boldsymbol{\mu}\|}$；
>
> 2.  *零动量浮基机器人降维*：无外力腾空人形机器人 $P=T^*(\mathrm{SE}(3)\times\mathbb{R}^n)$（$2(6+n)$ 维），在零初动量 $\boldsymbol{\mu}=\mathbf{0}$ 处迷向群为整个 $G_{\mathbf{0}}=\mathrm{SE}(3)$（$6$ 维），故约化辛相空间维数为 $2(6+n)-6-6=2n$——外部 $12$ 维基座相变量被完整商掉，只剩内部关节形状演化（落猫几何相位即在此商丛联络上积分，见 [洞见 15.5](15_浮动基与约束动力学.md#ins-fb-cat)）；
>
> 3.  *重力破缺下的半直积重陀螺（Heavy Top）约化* [Marsden et al., 1984]：定点支承于原点 $O$ 的对称或非对称重陀螺受均匀重力场 $\mathbf{g}_0=-g\mathbf{e}_z$（$\mathbf{e}_z$ 为世界系**竖直向上**单位轴）作用，完全 $\mathrm{SO}(3)$ 对称破缺为绕 $\mathbf{e}_z$ 的 $\mathrm{SO}(2)$。为在机体系中闭合方程，引入随体平流参数（advected parameter）$\boldsymbol{\Gamma}:=\mathbf{R}^\top\mathbf{e}_z\in\mathbb{R}^3$——即*世界系竖直向上单位轴在机体系下的坐标*。设质心位于机体系 $O$ 点沿第三主轴偏移 $\ell\mathbf{e}_3$ 处，则重力势能为 $V(\boldsymbol{\Gamma})=mg\ell\,\boldsymbol{\Gamma}\cdot\mathbf{e}_3$，约化总机械能为 $E(\boldsymbol{\pi},\boldsymbol{\Gamma})=\frac{1}{2}\boldsymbol{\pi}^\top\mathbf{I}_O^{-1}\boldsymbol{\pi}+mg\ell\,\boldsymbol{\Gamma}\cdot\mathbf{e}_3$。在半直积李代数对偶 $(\mathfrak{so}(3)\ltimes\mathbb{R}^3)^*$ 上立即导出著名的 Euler–Poisson 重陀螺方程：
>
>
> $$
> \dot{\boldsymbol{\pi}}=\boldsymbol{\pi}\times\boldsymbol{\omega}+mg\ell\,\boldsymbol{\Gamma}\times\mathbf{e}_3,
>     \qquad
>     \dot{\boldsymbol{\Gamma}}=\boldsymbol{\Gamma}\times\boldsymbol{\omega}\quad(\text{源于 }\mathbf{e}_z=\mathbf{R}\boldsymbol{\Gamma}\text{ 常值求导}).
> $$
>
>
>     当场核验两项物理自洽性：其一，总机械能严格守恒 $\dot E=\boldsymbol{\omega}\cdot(\boldsymbol{\pi}\times\boldsymbol{\omega}+mg\ell\,\boldsymbol{\Gamma}\times\mathbf{e}_3)+mg\ell\,(\boldsymbol{\Gamma}\times\boldsymbol{\omega})\cdot\mathbf{e}_3=mg\ell\big[\boldsymbol{\omega}\cdot(\boldsymbol{\Gamma}\times\mathbf{e}_3)+(\boldsymbol{\Gamma}\times\boldsymbol{\omega})\cdot\mathbf{e}_3\big]\equiv 0$，且具有两个半直积 Casimir 不变量 $\|\boldsymbol{\Gamma}\|_2^2=1$ 与 $\boldsymbol{\pi}\cdot\boldsymbol{\Gamma}=k_z$（竖直轴空间角动量）；其二，当无自转陀螺直立微倾绕 $+x$ 轴转小角 $\theta>0$ 时，$\boldsymbol{\Gamma}\approx(0,\sin\theta,\cos\theta)^\top$，重力矩 $+mg\ell\,\boldsymbol{\Gamma}\times\mathbf{e}_3=(+mg\ell\sin\theta,0,0)^\top$ 沿 $+x$ 方向进一步推倒陀螺，符号与物理倾覆方向完全吻合！（若误把 $\boldsymbol{\Gamma}$ 定义为向下的重力方向 $\mathbf{R}^\top(-\mathbf{e}_z)$ 却仍套用 $+mg\ell\,\boldsymbol{\Gamma}\times\mathbf{e}_3$，直立重陀螺在无自转时反而会获得重力恢复力矩变成假稳定单摆。）这一半直积约化框架直接统摄带反作用轮姿态控制卫星与水下航行器（Kirchhoff–重浮力耦合）动力学。

> [!WARNING]
> **练习**
>
> 1.  在 $\mathfrak{se}(3)^*$ Lie–Poisson 方程 [式 (17.15)](#eq-geom-se3-ne) 中令线速度 $\mathbf{v}\equiv\mathbf{0}$ 且参考点在质心，验证其前 $3$ 行自动退回 $\mathfrak{so}(3)^*$ 的 Euler 方程 [式 (17.14)](#eq-geom-euler-rigid)。
>
> 2.  对主惯量 $\mathbf{I}_c=\operatorname{diag}(3,2,1)\,\mathrm{kg\cdot m^2}$ 的自由刚体，在稳态自旋 $\boldsymbol{\omega}_0=(0,\Omega,0)^\top$ 附近令 $\boldsymbol{\omega}=(\epsilon_1,\Omega+\epsilon_2,\epsilon_3)^\top$，保留一阶小量写出 $(\epsilon_1,\epsilon_3)$ 的线性化微分方程并求指数发散率。
>
> 3.  对 [洞见 17.7](#ins-geom-reduction) 中的半直积重陀螺方程，直接求导证明 $C_1=\|\boldsymbol{\Gamma}\|_2^2$ 与 $C_2=\boldsymbol{\pi}\cdot\boldsymbol{\Gamma}$ 满足 $\dot C_1=0$ 且 $\dot C_2=0$。
>
> *参考要点*：（1）代入 $\mathcal{I}=\operatorname{diag}(\mathbf{I}_c,m\mathbf{I}_3)$ 与 $\mathbf{v}=\mathbf{0}$，前 $3$ 行为 $\mathbf{I}_c\dot{\boldsymbol{\omega}}+\boldsymbol{\omega}\times(\mathbf{I}_c\boldsymbol{\omega})=\mathbf{0}$；（2）$3\dot\epsilon_1=(2-1)\Omega\epsilon_3=\Omega\epsilon_3$，$\dot\epsilon_3=(3-2)\Omega\epsilon_1=\Omega\epsilon_1$，故 $\ddot\epsilon_1=(\Omega^2/3)\epsilon_1$，不稳定正实特征根为 $|\Omega|/\sqrt{3}$；（3）$\dot C_1=2\boldsymbol{\Gamma}\cdot(\boldsymbol{\Gamma}\times\boldsymbol{\omega})=0$；$\dot C_2=(\boldsymbol{\pi}\times\boldsymbol{\omega}+mg\ell\,\boldsymbol{\Gamma}\times\mathbf{e}_3)\cdot\boldsymbol{\Gamma}+\boldsymbol{\pi}\cdot(\boldsymbol{\Gamma}\times\boldsymbol{\omega})=(\boldsymbol{\pi}\times\boldsymbol{\omega})\cdot\boldsymbol{\Gamma}-(\boldsymbol{\pi}\times\boldsymbol{\omega})\cdot\boldsymbol{\Gamma}=0$。

<a id="sec-geom-integrators"></a>
## 辛积分器、向后误差分析与李群变分积分器
单步局部截断精度更高的经典四阶 Runge–Kutta（RK4）在积分保守轨道长跑时会出现系统性能量单调耗散或膨胀，而仅一阶精度的辛 Euler 与二阶精度的 Störmer–Verlet 却能在指数长的时间跨度内将能量误差锁死在有界微幅振荡带中。本节证明辛格式的保辛矩阵判据，并用向后误差分析揭开“保辛却不精确保能量，为何能量反而长时不漂”的机制。

一步数值推进映射 $\Phi_{\Delta t}:(\mathbf{q}_k,\mathbf{p}_k)\mapsto(\mathbf{q}_{k+1},\mathbf{p}_{k+1})$ 称为**辛积分器**（symplectic integrator），若它本身是相空间上的正则变换 $\Phi_{\Delta t}^*\omega=\omega$，即单步雅可比矩阵 $\mathbb{M}=\partial(\mathbf{q}_{k+1},\mathbf{p}_{k+1})/\partial(\mathbf{q}_k,\mathbf{p}_k)$ 严格满足辛群恒等式 $\mathbb{M}^\top\mathbb{J}\mathbb{M}=\mathbb{J}$（[式 (17.9)](#eq-geom-symplectic-condition)）。

<a id="thm-geom-verlet"></a>

> [!WARNING]
> **定理 17.6：辛 Euler 与 St\"ormer–Verlet 蛙跳格式的严格保辛性**
>
> 对可分哈密顿量 $H(\mathbf{q},\mathbf{p})=T(\mathbf{p})+V(\mathbf{q})$，步长为 $\Delta t$ 的一阶**辛（半隐式）Euler 格式**
>
>
> <a id="eq-geom-symplectic-euler"></a>
>
> $$
> \mathbf{p}_{k+1}=\mathbf{p}_k-\Delta t\,\nabla V(\mathbf{q}_k),\qquad
>   \mathbf{q}_{k+1}=\mathbf{q}_k+\Delta t\,\nabla T(\mathbf{p}_{k+1}) \tag{17.17}
> $$
>
>
> （先用旧位置更新动量，立即用*新动量*更新位置）严格保辛且显式可算；将半步动量更新—全步位置更新—半步动量更新对称复合所得的 **Störmer–Verlet 格式**同样显式保辛，且具备时间可逆性与二阶精度 [Hairer et al., 2006; 冯康等, 2003]。

> [!NOTE]
> **证明**
>
> 记对称 Hessian 矩阵 $V_{qq}:=\nabla^2 V(\mathbf{q}_k)=V_{qq}^\top$、$T_{pp}:=\nabla^2 T(\mathbf{p}_{k+1})=T_{pp}^\top$。对 [式 (17.17)](#eq-geom-symplectic-euler) 求单步切映射雅可比：
>
>
> $$
> \mathbb{M}=\frac{\partial(\mathbf{q}_{k+1},\mathbf{p}_{k+1})}{\partial(\mathbf{q}_k,\mathbf{p}_k)}
>   =\begin{pmatrix}\mathbf{I}-\Delta t^2 T_{pp}V_{qq} & \Delta t\,T_{pp}\\[2pt] -\Delta t\,V_{qq} & \mathbf{I}\end{pmatrix}
>   =:\begin{pmatrix}\mathbf{A}&\mathbf{B}\\\mathbf{C}&\mathbf{D}\end{pmatrix}.
> $$
>
>
> 分块展开 $\mathbb{M}^\top\mathbb{J}\mathbb{M}=\mathbb{J}$ 等价于三条块恒等式：$\mathbf{A}^\top\mathbf{C}$ 对称、$\mathbf{B}^\top\mathbf{D}$ 对称，以及 $\mathbf{A}^\top\mathbf{D}-\mathbf{C}^\top\mathbf{B}=\mathbf{I}$。逐一核验：$\mathbf{A}^\top\mathbf{C}=-(\mathbf{I}-\Delta t^2 V_{qq}T_{pp})\Delta t V_{qq}=-\Delta t V_{qq}+\Delta t^3 V_{qq}T_{pp}V_{qq}$ 显然对称；$\mathbf{B}^\top\mathbf{D}=\Delta t T_{pp}$ 对称；而交叉对消项
>
>
> $$
> \mathbf{A}^\top\mathbf{D}-\mathbf{C}^\top\mathbf{B}
>   =(\mathbf{I}-\Delta t^2 V_{qq}T_{pp})-(-\Delta t V_{qq})(\Delta t T_{pp})=\mathbf{I}
> $$
>
>
> 精确成立！（对比纯显式 Euler：它用旧动量 $\mathbf{p}_k$ 更新 $\mathbf{q}_{k+1}$，左上块变成 $\mathbf{A}=\mathbf{I}$，导致 $\mathbf{A}^\top\mathbf{D}-\mathbf{C}^\top\mathbf{B}=\mathbf{I}+\Delta t^2 V_{qq}T_{pp}\ne\mathbf{I}$，每步以 $1+\omega_n^2\Delta t^2$ 膨胀相面积，对无阻尼振子在任何步长下均数值发散！）Störmer–Verlet 作为一对互伴辛 Euler 半步映射的复合，由辛群乘法封闭性自动保辛。 $\square$

<a id="thm-geom-backward-error"></a>

> [!WARNING]
> **定理 17.7：向后误差分析与修正哈密顿量定理**
>
> 设 $H$ 为实解析哈密顿量，$\Phi_{\Delta t}$ 为 $r$ 阶辛一步法。当步长 $\Delta t<\Delta t^*$ 充分小时，存在形式幂级数**修正哈密顿量**（modified / shadow Hamiltonian）
>
>
> $$
> \tilde{H}(x;\Delta t)=H(x)+\Delta t^r H_{r+1}(x)+\Delta t^{r+1}H_{r+2}(x)+\cdots,
> $$
>
>
> 使得离散数值轨点 $x_k=\Phi_{\Delta t}^k(x_0)$ 以指数小截断余项精确落在自治哈密顿流 $\dot x=X_{\tilde{H}}(x)$ 上，从而在指数长时间窗 $t_k=k\Delta t\le\mathrm{e}^{c/\Delta t}$ 内原始能量误差一致有界：$|H(x_k)-H(x_0)|=O(\Delta t^r)$ [Hairer et al., 2006]。

<a id="ins-geom-backward-error"></a>

> [!TIP]
> **洞见 17.8：辛积分器像一只齿轮齿数完全精确、仅表盘微偏的机械钟**
>
> 根据 Ge–Marsden 定理，对一般非线性不可积系统，不存在既严格保辛又严格保原始能量 $H$ 的固定步长积分器（除非它就是真实流的时间重参数化）。辛积分器的制胜之道并非死保 $H$ 不变，而是通过严格保持辛形式 $\omega$，保证离散映射本身仍然是*某一个 $O(\Delta t^r)$ 邻近哈密顿系统 $\tilde{H}$ 的真实哈密顿流*！既然数值解精确守恒 $\tilde{H}$，原始能量 $H=\tilde{H}-O(\Delta t^r)$ 就只能在初值上下做幅值 $O(\Delta t^r)$ 的有界准周期呼吸振荡，绝不出现单向累积漂移；反之，非辛的显式 Euler 或 RK4 破坏了 $\mathrm{d}\tilde{\omega}=0$，不存在任何全局单值能量函数被它守恒，截断误差逐拍单调累加直至轨道定性失真。

**不可分机器人动能与李群变分积分器。** 多关节机器人的哈密顿量 $H(\mathbf{q},\mathbf{p})=\frac{1}{2}\mathbf{p}^\top\mathbf{M}^{-1}(\mathbf{q})\mathbf{p}+V(\mathbf{q})$ 中动能项同时耦合 $\mathbf{q}$ 与 $\mathbf{p}$（*不可分哈密顿量*），此时式 [式 (17.17)](#eq-geom-symplectic-euler) 右端若仍用 $\mathbf{q}_k$ 求 $\nabla_{\mathbf{p}}H(\mathbf{q}_k,\mathbf{p}_{k+1})$ 将破坏保辛性；严格保辛需采用隐式辛 Euler（一端取 $(\mathbf{q}_k,\mathbf{p}_{k+1})$）、二阶隐式中点法或 Gauss–Legendre 级数法。另一条直接在位形空间构造保辛算法的主流途径是 **变分积分器**（variational integrator，Marsden–West [Marsden et al., 2001]）：直接将连续作用量积分离散化为求和 $S_d=\sum_k L_d(\mathbf{q}_k,\mathbf{q}_{k+1};\Delta t)$ 并做离散固定端点变分 $\delta S_d=0$。由离散 Legendre 变换导出的离散 Euler–Lagrange 步进天然保辛，且具备**离散版 Noether 定理**——只要离散拉格朗日量 $L_d$ 保持群对称不变，离散动量映射便达到机器精度严格守恒！特别在 $\mathrm{SO}(3)$ 与 $\mathrm{SE}(3)$ 李群上采用群乘法更新 $\mathbf{R}_{k+1}=\mathbf{R}_k\mathbf{F}_k$（$\mathbf{F}_k\in\mathrm{SO}(3)$）的李群变分积分器，既免除了四元数事后归一化对辛结构与角动量守恒的破坏，又确保长时姿态演化永不脱离群流形。（注：保结构辛差分算法体系由冯康先生于 1984 年独立创立 [Feng, 1985; 冯康等, 2003]；高阶显式复合分裂可见 Ruth、Forest–Ruth 与 Yoshida 格式 [Ruth, 1983; Forest et al., 1990; Yoshida, 1990]。至于 MuJoCo 等通用接触物理引擎默认的半隐式 Euler，在含非零科氏力与非光滑软硬接触切换时仅是工程近似而非严格保辛格式。）

> [!WARNING]
> **练习**
>
> 1.  对一维无阻尼线性谐振子 $H(q,p)=\frac{1}{2}p^2+\frac{1}{2}\omega_n^2 q^2$，写出步长为 $\Delta t$ 的辛 Euler 单步传递矩阵 $\mathbb{M}$，计算其行列式与特征多项式，导出特征根落在单位圆上的稳定步长充要条件。
>
> 2.  验证上一题中的辛 Euler 精确守恒二次型修正哈密顿量 $\tilde{H}(q,p)=\frac{1}{2}(p^2+\omega_n^2 q^2+\omega_n^2\Delta t\,qp)$（当 $\omega_n\Delta t<2$ 时正定，数值轨迹严格落在该倾斜椭圆上）。
>
> 3.  说明在 $\mathrm{SO}(3)$ 自由刚体仿真中，“用显式 RK4 积分矩阵微分方程 $\dot{\mathbf{R}}=\mathbf{R}[\boldsymbol{\omega}]_\times$ 并在每步后做 SVD 正交化投影”会破坏哪两项几何性质，而李群变分积分器如何同时保住它们。
>
> *参考要点*：（1）$p_{k+1}=p_k-\omega_n^2\Delta t\,q_k$，$q_{k+1}=(1-\omega_n^2\Delta t^2)q_k+\Delta t\,p_k$；$\det\mathbb{M}=1$，特征方程 $\mu^2-(2-\omega_n^2\Delta t^2)\mu+1=0$，当且仅当 $|2-\omega_n^2\Delta t^2|\le 2\iff\omega_n\Delta t\le 2$ 时共轭特征根模长恒为 $1$；（2）将 $(q_{k+1},p_{k+1})$ 代入 $p_{k+1}^2+\omega_n^2 q_{k+1}^2+\omega_n^2\Delta t\,q_{k+1}p_{k+1}$ 展开消项即恒等于 $p_k^2+\omega_n^2 q_k^2+\omega_n^2\Delta t\,q_k p_k$；（3）人为正交投影属于非变分耗散修正，同时破坏相流保辛性与离散 Noether 空间角动量精确守恒；李群变分积分器在群内部取变分 $\mathbf{R}_{k+1}=\mathbf{R}_k\mathbf{F}_k$，构造性驻留 $\mathrm{SO}(3)$ 且满足离散辛性与离散角动量守恒。

<a id="sec-geom-interface"></a>
## 接口：通向最优控制共态辛流、浮基约化与几何采样
**接口一 $\to$ 最优控制理论（《控制理论》卷与本卷轨迹优化章）。** 连续时间最优控制 $\min_{\mathbf{u}(\cdot)}\int_0^T L(\mathbf{x},\mathbf{u})\,\mathrm{d}t$（受控动态 $\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},\mathbf{u})$，$\mathbf{x}\in M$）在几何上恰好提升为状态流形余切丛 $T^*M$ 上的**受控 Hamilton 辛流**。按极小值原理约定定义控制哈密顿量：

<a id="eq-geom-pontryagin"></a>

$$
H(\mathbf{x},\boldsymbol{\lambda},\mathbf{u}):=L(\mathbf{x},\mathbf{u})+\langle\boldsymbol{\lambda},\,\mathbf{f}(\mathbf{x},\mathbf{u})\rangle,\qquad\boldsymbol{\lambda}\in T^*_{\mathbf{x}}M, \tag{17.18}
$$

其中协态（共态）变量 $\boldsymbol{\lambda}$ 正是状态空间的余切动量！代入逐点极小最优控制 $\mathbf{u}^{\star}(\mathbf{x},\boldsymbol{\lambda})=\operatorname*{arg\,min}_{\mathbf{u}}H(\mathbf{x},\boldsymbol{\lambda},\mathbf{u})$ 得到约化哈密顿量 $H^{\star}(\mathbf{x},\boldsymbol{\lambda})$，则状态演化 $\dot{\mathbf{x}}=\partial H^{\star}/\partial\boldsymbol{\lambda}$ 与协态伴随演化 $\dot{\boldsymbol{\lambda}}=-\partial H^{\star}/\partial\mathbf{x}$ 丝毫不差地构成 $T^*M$ 上的典则正则方程（[式 (17.3)](#eq-geom-canonical)）！

**跨卷正负号桥接声明**：《控制理论》卷各章——动态规划与 HJB 方程、LQR、微分动态规划（DDP/iLQR）、可达性分析，以及变分法与 Pontryagin 原理专章——统一采用与上式 [式 (17.18)](#eq-geom-pontryagin) 完全一致的*极小化约定* $H=L+\boldsymbol{\lambda}^\top\mathbf{f}$（此时光滑值函数梯度为正号 $\boldsymbol{\lambda}=\nabla_{\mathbf{x}}V$）。Pontryagin 原著写的是极大化形式 $H_{\mathrm{P}}=\boldsymbol{\lambda}_{\mathrm{P}}^\top\mathbf{f}-L$（对应 $\boldsymbol{\lambda}_{\mathrm{P}}=-\nabla_{\mathbf{x}}V$），两者仅差协态整体变号 $\boldsymbol{\lambda}_{\mathrm{P}}=-\boldsymbol{\lambda}$，物理最优轨线完全相同；对照原著或其他文献时须整套换号，切忌混搭（换算表见 [《控制理论》第 85 章](../控制理论/14_变分法深化与庞特里亚金极大值原理.md)）。

<a id="ins-geom-pontryagin"></a>

> [!TIP]
> **洞见 17.9：协态即余切动量，Riccati 方程即线性化辛流的不变子流形演化**
>
> 站在辛几何高处俯瞰最优控制算法：协态 $\boldsymbol{\lambda}=\nabla_{\mathbf{x}}V$ 度量初始状态微扰引起的最优代价一阶灵敏度，与力学动量 $\mathbf{p}=\partial L/\partial\dot{\mathbf{q}}$ 同居余切丛；LQR 与 DDP 反向扫描求解的矩阵微分/差分 Riccati 方程，几何本质正是跟踪余切丛 $T^*M$ 中一族维度为 $n$ 的 Lagrangian 子流形沿线性化辛流 $\mathbb{J}\nabla^2 H^{\star}$ 的斜率演化；而将上一节变分积分器直接作为动力学等式约束嵌入轨迹优化的“离散力学与最优控制”（DMOC [Kobilarov et al., 2011]）及 $\mathrm{SE}(3)$ 几何跟踪控制 [Lee et al., 2010]，则把离散保辛与无奇异姿态控制直接送入工程落地。

**接口二 $\to$ 浮基多体动力学（回扣本卷 [第 15 章](15_浮动基与约束动力学.md)）与几何机器学习。** 本章建立的单刚体 Lie–Poisson 约化、对称破缺与 Marsden–Weinstein 商空间（[第 17.3 节](#sec-geom-momentum)、[第 17.4 节](#sec-geom-poincare)），在 $\mathrm{SE}(3)\times\mathbb{R}^n$ 乘积流形上展开即给出第 14 章 Euler–Poincaré 方程与质心动量矩阵 $\mathbf{A}_G(\mathbf{q})$ 的完整几何地基。同时，保辛蛙跳积分与可逆保体积性质直接支撑了贝叶斯推断中的哈密顿蒙特卡洛采样（HMC：Störmer–Verlet 的时间可逆性与 $\det\mathbb{M}=1$ 保体积使 Metropolis–Hastings 接受率免算高维雅可比行列式），以及将能量守恒与辛结构编码为物理归纳偏置的哈密顿神经网络（HNN [Greydanus et al., 2019]）。

**非完整约束的几何分野：Lagrange–d’Alembert 原理 vs 完整变分（vakonomic）力学。** 将上面的受控共态辛流 [式 (17.18)](#eq-geom-pontryagin) 与轮式/球面滚动机器人对照时，必须厘清一条关键的几何力学边界 [Bloch, 2015; Murray et al., 1994]：在不可积非完整速度约束 $\mathbf{A}(\mathbf{q})\dot{\mathbf{q}}=\mathbf{0}$ 下，**真实物理滚动系统并不服从对受限曲线空间直接取作用量驻点的完整变分（vakonomic）力学，而是服从虚位移受限的 Lagrange–d’Alembert 原理**！具体而言：

- **Lagrange–d’Alembert 力学（物理非完整动力学）**：不缩小变分前的路径空间，而是在每一时刻要求虚位移满足瞬时零功条件 $\delta\mathbf{q}\in\ker\mathbf{A}(\mathbf{q})$，由 $\big(\frac{\mathrm{d}}{\mathrm{d}t}\frac{\partial L}{\partial\dot{\mathbf{q}}}-\frac{\partial L}{\partial\mathbf{q}}-\boldsymbol{\tau}\big)^\top\delta\mathbf{q}=0$ 导出 $\frac{\mathrm{d}}{\mathrm{d}t}\frac{\partial L}{\partial\dot{\mathbf{q}}}-\frac{\partial L}{\partial\mathbf{q}}=\boldsymbol{\tau}-\mathbf{A}(\mathbf{q})^\top\boldsymbol{\lambda}$（乘子 $\boldsymbol{\lambda}$ 由加速度约束 $\mathbf{A}\ddot{\mathbf{q}}+\dot{\mathbf{A}}\dot{\mathbf{q}}=\mathbf{0}$ 代数唯一确定）。无外力定常时，因理想约束力与真实速度正交（$\dot{\mathbf{q}}^\top\mathbf{A}^\top\boldsymbol{\lambda}=0$），机械能 $H$ 依然精确守恒；但诱导相流一般*不保持*典则辛形式（约束分布曲率产生非闭余项），甚至可以不保相空间体积而出现渐近趋稳行为。

- **完整变分（vakonomic）力学（亚黎曼测地线与运动学最优控制）**：先把容许轨道集限制在满足 $\mathbf{A}(\mathbf{q})\dot{\mathbf{q}}=\mathbf{0}$ 的光滑曲线流形上，再对增广作用量 $\int_0^T\big(L(\mathbf{q},\dot{\mathbf{q}})+\boldsymbol{\mu}(t)^\top\mathbf{A}(\mathbf{q})\dot{\mathbf{q}}\big)\,\mathrm{d}t$ 取固定端点变分驻点，给出微分型乘子方程 $\frac{\mathrm{d}}{\mathrm{d}t}\big(\frac{\partial L}{\partial\dot{\mathbf{q}}}+\mathbf{A}^\top\boldsymbol{\mu}\big)-\frac{\partial L}{\partial\mathbf{q}}-\big(\frac{\partial(\mathbf{A}\dot{\mathbf{q}})}{\partial\mathbf{q}}\big)^\top\boldsymbol{\mu}=\mathbf{0}$。该系统是 $T^*\mathcal{C}$ 上真正的保辛 Hamilton 流（恰对应 [式 (17.18)](#eq-geom-pontryagin) 的最优控制共态流，且额外依赖乘子初值 $\boldsymbol{\mu}(0)$）。

当分布 $\mathcal{D}=\ker\mathbf{A}$ 完全可积（完整约束）时，上述两套方程严格等价；一旦分布**不可积**（$[\mathbf{X},\mathbf{Y}]\notin\mathcal{D}$），“限制到约束分布”与“取变分导数”不再交换，两者给出截然不同的轨道族。例如在自由动能 $L=\frac{1}{2}(\dot x^2+\dot y^2+\dot z^2)$ 与非完整质点约束（Heisenberg 型约束 $\dot z-x\dot y=0$，见 Bloch 经典反例 [Bloch, 2015]）下，从原点 $(0,0,0)$ 以相容初速度 $(1,1,0)$ 出发，Lagrange–d’Alembert 方程给出 $\ddot x\equiv 0$（仅 $x$ 分量保持匀速，而 $y,z$ 方向受约束乘子 $\lambda=-\dot x\dot y/(1+x^2)$ 作用满足 $\ddot y=-x\dot x\dot y/(1+x^2)$、$\ddot z=\dot x\dot y/(1+x^2)$，空间轨迹弯曲但总动能严格守恒），而 vakonomic 方程则给出 $\ddot x=-\mu\dot y\not\equiv 0$，连 $x$ 方向也不再匀速，两族轨迹在相同初值与初速度下即分道扬镳。因此，建立非完整机器人的动力学仿真模型必须采用 Lagrange–d’Alembert 方程，而在给定运动学控制输入下求解最小能量规划路径则归属 Pontryagin / vakonomic 辛流。

## 本章小结

本章以一次 Legendre 凸对偶为枢轴，将机器人动力学从切丛上的二阶常微分方程提升为余切丛辛流形 $(T^*\mathcal{C},\omega)$ 上的一阶辛梯度流：在位形流形一侧，动能度量 $\mathbf{M}(\mathbf{q})$ 决定了无外力自由运动的黎曼测地线；在余切相空间一侧，$\mathrm{d}^2=0$ 与 $\mathrm{d}\omega=0$ 一行证出 Hamilton 流保辛，统摄了能量守恒、Liouville 保体积与无吸引子性质。引入李群辛作用后，等变动量映射与辛版 Noether 定理清晰刻画了从太空自由漂浮到重力场腾空相的对称破缺阶梯；商除左平移对称群所得的 Lie–Poisson 方程 $\dot{\boldsymbol{\mu}}=\operatorname{ad}^*_{\delta H/\delta\boldsymbol{\mu}}\boldsymbol{\mu}$，经全书统一的余伴随换算桥 $\operatorname{ad}^*_{\mathcal{V}}=+\operatorname{ad}_{\mathcal{V}}^\top=-\mathcal{V}\times^*$ 逐字还原出第 11 章的 Euler 方程与六维空间 Newton–Euler 方程，并在动量球面辛叶上直观揭示了中间惯量轴翻转不稳定性与半直积重陀螺守恒结构。最后，保辛与李群变分积分器借助修正哈密顿量保证了指数长时仿真的能量有界性，并经余切协态流与最优控制无缝汇合。

*表：第 16 章核心几何对象与公式速查*

| 核心对象 / 公式 | 几何含义与关键性质 | 正文位置 |
|:---|:---|:---|
| $\mathbf{p}=\mathbf{M}(\mathbf{q})\dot{\mathbf{q}},\ H=\frac{1}{2}\mathbf{p}^\top\mathbf{M}^{-1}\mathbf{p}+V$ | Legendre 凸对偶（因 $\mathbf{M}\succ 0$ 全局可逆；自然系统 $H=T+V$） | [式 (17.1)](#eq-geom-legendre)、[式 (17.2)](#eq-geom-hamiltonian) |
| $\dot q^i=\partial_{p_i}H,\ \dot p_i=-\partial_{q^i}H+\tau_i$ | Hamilton 正则方程（保守部即 $\iota_{X_H}\omega=\mathrm{d}H$；$\dot H=\dot{\mathbf{q}}^\top\boldsymbol{\tau}$） | [式 (17.3)](#eq-geom-canonical)、[式 (17.8)](#eq-geom-hamvf) |
| $\ddot q^k+\sum_{i,j}\Gamma^k_{ij}(\mathbf{q})\dot q^i\dot q^j=0$ | 位形流形 $(\mathcal{C},\mathbf{M})$ 上的自由运动黎曼测地线方程 | [式 (17.6)](#eq-geom-geodesic) |
| $\omega=-\mathrm{d}\theta=\sum_i\mathrm{d}q^i\wedge\mathrm{d}p_i$ | 余切丛典则辛形式（闭且非退化；Darboux 定理消除局部曲率） | [式 (17.7)](#eq-geom-canonical-form)、[定理 17.1](#thm-geom-darboux) |
| $\mathcal{L}_{X_H}\omega=0\ \ (\varphi_t^*\omega=\omega,\ \mathbb{M}^\top\mathbb{J}\mathbb{M}=\mathbb{J})$ | Hamilton 流保辛定理（$n\ge 2$ 时严格强于 Liouville 保体积） | [定理 17.2](#thm-geom-flow-symplectic)、[式 (17.9)](#eq-geom-symplectic-condition) |
| $\iota_{\boldsymbol{\xi}_P}\omega=\mathrm{d}\mathsf{J}_{\boldsymbol{\xi}},\ \{\mathsf{J}_{\boldsymbol{\xi}},\mathsf{J}_{\boldsymbol{\eta}}\}=\mathsf{J}_{[\boldsymbol{\xi},\boldsymbol{\eta}]}$ | 辛动量映射与李代数括号同态；$H$ 群不变 $\Rightarrow\dot{\mathsf{J}}=\mathbf{0}$ | [式 (17.10)](#eq-geom-momentum-map)、[定理 17.3](#thm-geom-noether)、[式 (17.11)](#eq-geom-momap-algebra) |
| $\dot{\boldsymbol{\mu}}=\operatorname{ad}^*_{\delta H/\delta\boldsymbol{\mu}}\boldsymbol{\mu}$ | 左约化 Lie–Poisson 方程（$\operatorname{ad}^*_{\mathcal{V}}=+\operatorname{ad}_{\mathcal{V}}^\top=-\mathcal{V}\times^*$ 还原空间 NE） | [式 (17.13)](#eq-geom-lp-equation)、[式 (17.15)](#eq-geom-se3-ne) |
| $C(\boldsymbol{\pi})=\Vert \boldsymbol{\pi}\Vert _2^2,\ \mathcal{O}_{\boldsymbol{\mu}}\cong S^2_r$ | $\mathfrak{so}(3)^*$ Casimir 与球面辛叶；Poinsot 交线给出中间轴 $I_2$ 双曲鞍点 | [定义 17.4](#def-geom-casimir)、[定理 17.4](#thm-geom-kks)、[洞见 17.6](#ins-geom-poinsot) |
| $\dot{\boldsymbol{\pi}}=\boldsymbol{\pi}\times\boldsymbol{\omega}+mg\ell\,\boldsymbol{\Gamma}\times\mathbf{e}_3,\ \dot{\boldsymbol{\Gamma}}=\boldsymbol{\Gamma}\times\boldsymbol{\omega}$ | 半直积重陀螺方程（$\boldsymbol{\Gamma}=\mathbf{R}^\top\mathbf{e}_z$ 为竖直向上轴体坐标，$\dot E=0$） | [洞见 17.7](#ins-geom-reduction) |
| 辛 Euler / Störmer–Verlet，$\tilde{H}=H+O(\Delta t^r)$ | 精确求解邻近修正哈密顿流，长时能量误差有界振荡不单调漂移 | [定理 17.6](#thm-geom-verlet)、[定理 17.7](#thm-geom-backward-error) |
| $H(\mathbf{x},\boldsymbol{\lambda},\mathbf{u})=L(\mathbf{x},\mathbf{u})+\langle\boldsymbol{\lambda},\mathbf{f}(\mathbf{x},\mathbf{u})\rangle$ | 最优控制极小化约定哈密顿量（协态 $\boldsymbol{\lambda}\in T^*_{\mathbf{x}}M$ 生成余切辛流） | [式 (17.18)](#eq-geom-pontryagin) |

**延伸阅读。** 几何力学、动量映射与对称约化的权威教材见 Marsden 与 Ratiu《Introduction to Mechanics and Symmetry》 [Marsden et al., 1999]（辛约化与半直积重陀螺原始工作见 [Marsden et al., 1974; Marsden et al., 1984]）以及 Holm、Schmah 与 Stoica [Holm et al., 2009]；辛几何与经典分析力学基础可参阅 Arnold [Arnold, 1989]、da Silva [da Silva, 2008] 与 Goldstein [Goldstein et al., 2002]；机器人李群动力学对读见 Lynch–Park [Lynch et al., 2017] 第 8 章与 Murray–Li–Sastry [Murray et al., 1994] 附录 A（注意后者采用线速度在前排序 $[\mathbf{v};\boldsymbol{\omega}]$）；保辛几何数值积分、向后误差分析与离散变分力学可参考 Hairer、Lubich 与 Wanner [Hairer et al., 2006]、冯康与秦孟兆 [Feng, 1985; 冯康等, 2003]、Marsden–West [Marsden et al., 2001] 以及 Kobilarov–Marsden（DMOC） [Kobilarov et al., 2011]、Lee–Leok–McClamroch [Lee et al., 2010]。
