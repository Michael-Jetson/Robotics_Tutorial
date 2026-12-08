<a id="ch-lqr-lqg-riccati"></a>
# 第 16 章　LQR、LQG 与 Riccati 方程深度解析

> 所属卷：[《控制理论》](README.md) · 最优控制

在前三章中，变分正则方程、庞特里亚金极大值原理与 HJB 偏微分方程三条路径在“线性系统配二次型代价”这一基准特例上殊途同归，导出了线性二次型调节器（LQR）的矩阵 Riccati 方程（见 [第 1 章](01_控制导论.md) 的 [第 1.4.4 节](01_控制导论.md#sec-ctrl-lqr-rde)、[式 (1.51)](01_控制导论.md#eq-ctrl-care)、[式 (1.47)](01_控制导论.md#eq-ctrl-dare) 及 [第 13 章](13_最优控制导论：问题提法、变分法与正则方程.md) 的 [第 13.5.4 节](13_最优控制导论：问题提法、变分法与正则方程.md#sec-oc-lqr)）。然而从“会列方程算出增益”到真正掌握现代线性最优与鲁棒控制的核心机制，还有四道关键的理论问题有待严格证明：

1.  **二次矩阵方程凭什么有唯一稳定化解？** 连续与离散代数 Riccati 方程（CARE / DARE）作为矩阵二次方程通常存在多个对称解（甚至不定解），究竟在什么最小结构前提下它恰好拥有**唯一**一个半正定且使闭环渐近稳定的解（对比 [定理 1.9](01_控制导论.md#thm-ctrl-lqr-converge) 的结论陈述），数值求解器又靠什么辛几何结构可靠锁定这一支？

2.  **LQR 的鲁棒稳定裕度从何而来，串入状态估计后为何会突然消失？** 全状态反馈单输入 LQR 天然享有至少 $60^\circ$ 相位裕度与 $[\tfrac12,\infty)$ 增益裕度（[第 1.1.4 节](01_控制导论.md#sec-ctrl-margins)），但一旦用最优滤波器重构不可测状态组成 LQG，稳定裕度却可以坍缩到任意接近零（Doyle 1978 反例）——两者的代数分水岭究竟在哪里？

3.  **含高斯白噪声与部分观测时，最优状态估计与最优控制凭什么能彻底解耦？** 离散时间与连续时间的标准线性高斯 Kalman 滤波器（Kalman / Kalman–Bucy）如何从最小均方误差原理自包含推出，估计与控制独立设计的**分离原理**（[第 1.4.6 节](01_控制导论.md#sec-ctrl-lqe-dual)）依赖哪几条不可动摇的假设？

4.  **如何从平均能量最优跨向最坏扰动对抗最优？** 当外部扰动不再是统计特性已知的白噪声、而是刻意使坏的有界能量对抗信号时，LQR 的 $H_2$ 范数优化如何平滑升级为 $H_\infty$ 零和微分博弈型 Riccati 方程？

本章将上述四个核心问题逐一补齐为严密自足的推导与证明，并系统梳理代数 Riccati 方程的现代数值求解谱系及其与强化学习策略优化的精确代数对应。

> [!NOTE]
> **注：本章记号分工与跨章依赖**
>
> 遵循全卷统一符号纪律（[表 1.8](01_控制导论.md#tab-ctrl-symbols)）：在控制侧，值函数二次型核矩阵记为 $\mathbf P$（取带 $\tfrac12$ 系数的 $V(\mathbf x)=\tfrac12\mathbf x^\top\mathbf P\mathbf x$），状态与输入惩罚权重记为 $\mathbf Q\succeq\mathbf 0,\ \mathbf R\succ\mathbf 0$，负反馈控制律为 $\mathbf u=-\mathbf K\mathbf x$；在状态估计侧，为避免与控制代价权重混淆，过程白噪声与观测白噪声协方差（或连续谱强度）统一记为 $\boldsymbol\Sigma_w\succeq\mathbf 0,\ \boldsymbol\Sigma_v\succ\mathbf 0$，状态估计误差协方差矩阵记为 $\boldsymbol\Sigma$，滤波增益记为 $\mathbf L$。此外，为区分哈密顿标量函数 $\mathcal H$ 与无穷范数空间 $H_\infty$，本章将 $2n\times 2n$ **Hamilton 矩阵**记作 $\mathcal Z=\begin{psmallmatrix}\mathbf A&-\mathbf B\mathbf R^{-1}\mathbf B^\top\\-\mathbf Q&-\mathbf A^\top\end{psmallmatrix}$，标准辛矩阵记作 $\mathbf J=\begin{psmallmatrix}\mathbf 0&\mathbf I_n\\-\mathbf I_n&\mathbf 0\end{psmallmatrix}$。

<a id="sec-lqr-deep-intro"></a>
## 定位与脉络：最优控制理论的“果蝇”基准
为什么现代控制与强化学习文献常把线性二次型调节器比作生物学中的“果蝇”模型 [Tedrake, 2023; Fazel et al., 2018]？因为 $\dot{\mathbf x}=\mathbf A\mathbf x+\mathbf B\mathbf u$ 配二次代价兼具两项罕见的品质：一方面它的代数结构足够透明，允许我们把存在唯一性、谱分解、频域稳定裕度、随机分离与迭代收敛阶每一条性质都解析验证到底；另一方面它并非玩具模型——机械臂关节空间轨迹跟踪、多旋翼悬停机动、倒立摆与双足平衡的局部镇定，乃至非线性微分动态规划（iLQR/DDP）的每一步反向迭代，底层跑的都是同一个 Riccati 算子。

本章在整卷知识网中的承接关系如下图所示：上游承接变分/PMP（[第 14 章](14_变分法深化与庞特里亚金极大值原理.md)）、动态规划/HJB（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)）与状态空间能控能观、李雅普诺夫方程理论（[第 10 章](10_能控性与能观性.md)、[第 11 章](11_李雅普诺夫稳定性基础.md)）；完成本章主干（[第 16.2 节](#sec-lqr-finite-track)、[第 16.3 节](#sec-lqr-existence)、[第 16.4 节](#sec-lqr-symplectic)、[第 16.5 节](#sec-lqr-margins)、[第 16.6 节](#sec-lqr-separation)）后，向下直接输送给频域 $H_\infty/\mu$ 鲁棒综合（[第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf)）、状态空间预测控制与移动时域估计（第五部）、非线性轨迹优化 iLQR/DDP（[第 31 章](31_微分动态规划与iLQR轨迹优化.md)）以及《强化学习》卷的策略梯度收敛分析（[第 16.8 节](#sec-lqr-numerics)、[第 16.9 节](#sec-lqr-frontier)）。

![示意图](assets/fig_lqr_dependency.svg)

<a id="sec-lqr-finite-track"></a>
## 从有限时域到无限时域：指数收敛速率与轨迹跟踪 LQT
对于定常系统 $\dot{\mathbf x}=\mathbf A\mathbf x+\mathbf B\mathbf u$，有限时域 $[0,T]$ 上的最优值函数矩阵满足倒向 Riccati 微分方程（RDE，见 [式 (13.36)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-rde)）：$-\dot{\mathbf P}(t)=\mathbf A^\top\mathbf P(t)+\mathbf P(t)\mathbf A-\mathbf P(t)\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P(t)+\mathbf Q$，终端条件 $\mathbf P(T)=\mathbf Q_f\succeq\mathbf 0$。在进入存在唯一性证明之前，我们先回答两个直接服务工程设计的定量问题：当终端时刻 $T$ 拉远时，$\mathbf P(t)$ 以多快的速度逼近定常稳态 $\mathbf P^\star$？当控制目标不是回原点而是跟踪时变参考轨迹 $\mathbf r(t)$ 时，控制器结构会发生什么变化？

<a id="sec-lqr-rde-converge"></a>
### 有限时域向稳态的指数收敛与预测视界尺度

<a id="thm-lqr-rde-converge"></a>

> [!WARNING]
> **定理 16.1：Riccati 微分方程的指数收敛速率 [Anderson et al., 2007]**
>
> 在无限时域 CARE 良定前提（$(\mathbf A,\mathbf B)$ 可镇定、$(\mathbf A,\mathbf Q^{1/2})$ 可检测，见 [定理 16.2](#thm-lqr-care-exist)）下，对任意对称半正定终端权重 $\mathbf P(T)=\mathbf Q_f\succeq\mathbf 0$，RDE 的解 $\mathbf P(t)$ 在反向时间 $T-t\to\infty$ 时按双倍闭环衰减率指数收敛于唯一稳态解 $\mathbf P^\star$：
>
>
> <a id="eq-lqr-rde-rate"></a>
>
> $$
> \|\mathbf P(t)-\mathbf P^\star\|\le C\,\mathrm e^{-2\alpha(T-t)},\qquad \forall t\le T, \tag{16.1}
> $$
>
>
> 其中 $\alpha:=\min_i\big|\operatorname{Re}\lambda_i(\mathbf A_{\mathrm{cl}}^\star)\big|>0$ 是稳态最优闭环矩阵 $\mathbf A_{\mathrm{cl}}^\star=\mathbf A-\mathbf B\mathbf K^\star$ 最慢模态的实部衰减率（常数 $C>0$ 依赖 $\|\mathbf Q_f-\mathbf P^\star\|$ 与特征向量条件数）。

指数因子中之所以出现 **$2\alpha$**，是因为差矩阵 $\boldsymbol\Delta(t)=\mathbf P(t)-\mathbf P^\star$ 沿最优闭环状态转移矩阵做双侧二次型传播 $\mathrm e^{(\mathbf A_{\mathrm{cl}}^\star)^\top(T-t)}(\cdots)\mathrm e^{\mathbf A_{\mathrm{cl}}^\star(T-t)}$。这条定量估计给出了模型预测控制（MPC）选取预测时域长度 $T$ 的物理标尺：只要预测时长覆盖闭环最慢时间常数 $1/\alpha$ 的 $4$ 倍以上（$T\gtrsim 4/\alpha$），终端截断误差便衰减至 $\mathrm e^{-8}\approx 3.4\times 10^{-4}$ 以下；若更直接在预测末端附加上稳态终端代价 $\tfrac12\mathbf x(T)^\top\mathbf P^\star\mathbf x(T)$（即取 $\mathbf Q_f=\mathbf P^\star$，见 [第 1.5.5 节](01_控制导论.md#sec-ctrl-mpc-lqr) 及本卷第五部），则恒有 $\mathbf P(t)\equiv\mathbf P^\star$，有限视界无约束预测控制与无限时域最优控制完全重合！

<a id="sec-lqr-lqt"></a>
### 线性二次型轨迹跟踪器（LQT）：伴随前馈与稳态静差辨析
机器人关节轨迹跟踪与无人车路径跟随要求的不是把状态压回零点，而是使状态紧跟一条已知光滑参考轨迹 $\mathbf r(t)\in\mathbb R^n$。考虑有限时域**线性二次型跟踪器**（Linear Quadratic Tracker, LQT）性能指标：

<a id="eq-lqt-cost"></a>

$$
J=\frac12\big(\mathbf x(T)-\mathbf r(T)\big)^\top\mathbf Q_f\big(\mathbf x(T)-\mathbf r(T)\big)+\frac12\int_0^T\Big[\big(\mathbf x(t)-\mathbf r(t)\big)^\top\mathbf Q\big(\mathbf x(t)-\mathbf r(t)\big)+\mathbf u(t)^\top\mathbf R\mathbf u(t)\Big]\,\mathrm dt. \tag{16.2}
$$

引入跟踪误差坐标 $\mathbf e(t):=\mathbf x(t)-\mathbf r(t)$，则误差动力学变成含已知外源漂移项 $\mathbf d(t):=\mathbf A\mathbf r(t)-\dot{\mathbf r}(t)$ 的仿射线性系统：$\dot{\mathbf e}=\mathbf A\mathbf e+\mathbf B\mathbf u+\mathbf d(t)$（注意当且仅当参考轨迹 $\mathbf r(t)$ 恰好是无控系统 $\dot{\mathbf r}=\mathbf A\mathbf r$ 的自由响应时才有 $\mathbf d(t)\equiv\mathbf 0$）。由于状态方程多出了非齐次项 $\mathbf d(t)$，误差值函数不再是纯二次型，而须升级为含一次项与常数项的**二次仿射形式**

$$
V(\mathbf e,t)=\frac12\mathbf e^\top\mathbf P(t)\mathbf e+\mathbf e^\top\mathbf g(t)+c(t).
$$

首先在终端时刻 $t=T$ 将上式与终端代价 $V(\mathbf e,T)=\tfrac12\mathbf e^\top\mathbf Q_f\mathbf e$ 对一切 $\mathbf e\in\mathbb R^n$ 逐次幂比对系数：二次项已被 $\mathbf P(T)=\mathbf Q_f$ 完全承担，**因此误差坐标下一次伴随向量与常数项的终端边界条件必定精确为零**：$\mathbf g(T)=\mathbf 0,\ c(T)=0$！（切勿将其与极小化协态 $\boldsymbol\lambda(t)=\nabla_{\mathbf e}V=\mathbf P(t)\mathbf e(t)+\mathbf g(t)$ 在终点处的取值 $\boldsymbol\lambda(T)=\mathbf Q_f\mathbf e(T)$ 混为一谈——若误把 $\mathbf g(T)$ 写成 $\mathbf Q_f\mathbf e(T)$，不仅把终端代价重复计入两遍，还会使离线倒向积分依赖未知的未来末态！）

将 $V(\mathbf e,t)$ 代入 HJB 方程 $V_t+\min_{\mathbf u}\{\tfrac12\mathbf e^\top\mathbf Q\mathbf e+\tfrac12\mathbf u^\top\mathbf R\mathbf u+(\mathbf P\mathbf e+\mathbf g)^\top(\mathbf A\mathbf e+\mathbf B\mathbf u+\mathbf d)\}=0$，对 $\mathbf u$ 求梯度令为零，立得“误差负反馈 $+$ 伴随前馈”双自由度最优跟踪律：

<a id="eq-lqt-u"></a>

$$
\mathbf u^\star(t)=-\mathbf K(t)\big(\mathbf x(t)-\mathbf r(t)\big)-\mathbf R^{-1}\mathbf B^\top\mathbf g(t),\qquad \mathbf K(t)=\mathbf R^{-1}\mathbf B^\top\mathbf P(t), \tag{16.3}
$$

回代按 $\mathbf e$ 的二次项、一次项与零次项分别合并同类项，$\mathbf P(t)$ 依然满足与参考轨迹无关的标准 RDE（$\mathbf P(T)=\mathbf Q_f$），而前馈伴随向量 $\mathbf g(t)$ 满足以闭环转置矩阵驱动的线性倒向常微分方程（标量余项满足 $-\dot c=\mathbf g^\top\mathbf d-\tfrac12\mathbf g^\top\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf g,\ c(T)=0$）：

<a id="eq-lqt-g"></a>

$$
-\dot{\mathbf g}(t)=\big(\mathbf A-\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P(t)\big)^{\!\top}\mathbf g(t)+\mathbf P(t)\,\big(\mathbf A\mathbf r(t)-\dot{\mathbf r}(t)\big),\qquad \mathbf g(T)=\mathbf 0. \tag{16.4}
$$

观察 [式 (16.4)](#eq-lqt-g) 可见两层物理性质：第一，当前时刻 $t$ 的前馈量 $\mathbf g(t)$ 是未来区间 $[t,T]$ 上参考漂移 $\mathbf A\mathbf r-\dot{\mathbf r}$ 按闭环衰减核 $\mathrm e^{(\mathbf A_{\mathrm{cl}})^\top(\tau-t)}$ 加权的逆向卷积——这就是机器人轨迹跟踪与自动驾驶横向控制中**预瞄（preview）前馈**能提前打舵消除相位滞后的数学根源；第二，在无限时域定常参考 $\mathbf r(t)\equiv\mathbf r$ 下（将目标改为稳态时间平均率），由于 $\mathbf A_{\mathrm{cl}}^\star=\mathbf A-\mathbf B\mathbf K^\star$ 为 Hurwitz 矩阵，[式 (16.4)](#eq-lqt-g) 的唯一稳态解由线性方程 $(\mathbf A_{\mathrm{cl}}^\star)^\top\mathbf g_\infty=-\mathbf P^\star\mathbf A\mathbf r$ 给出，常值前馈为 $\mathbf u_{\mathrm{ff}}=-\mathbf R^{-1}\mathbf B^\top\mathbf g_\infty$。

> [!CAUTION]
> **陷阱：加了 LQT 前馈并不自动消除常值稳态跟踪静差**
>
> 初学者极易误以为“加上最优前馈 $-\mathbf R^{-1}\mathbf B^\top\mathbf g_\infty$ 就能实现零稳态跟踪误差 $\mathbf x_{\mathrm{ss}}=\mathbf r$”。**只要指标 [式 (16.2)](#eq-lqt-cost) 惩罚的是控制总量 $\tfrac12\mathbf u^\top\mathbf R\mathbf u$ 且维持 $\mathbf x=\mathbf r$ 需要非零输入（$\mathbf A\mathbf r\ne\mathbf 0$），最优解在稳态就必然保留非零静差！**
>
> 用一行标量算例即可亲手核实：设 $\dot x=-x+u$，$Q=R=1$，跟踪常值目标 $r=1$（维持 $x=1$ 需稳态输入 $u_{\mathrm{ref}}=1\ne 0$）。CARE $-2P-P^2+1=0$ 的正根为 $P^\star=\sqrt 2-1$，反馈增益 $K^\star=\sqrt 2-1$，闭环极点 $A_{\mathrm{cl}}^\star=-\sqrt 2$；稳态伴随方程 $(-\sqrt 2)g_\infty=-(\sqrt 2-1)(-1)(1)$ 解得 $g_\infty=-(\sqrt 2-1)/\sqrt 2$，前馈项 $u_{\mathrm{ff}}=-g_\infty=1-1/\sqrt 2\approx 0.293$。代入闭环平衡方程 $0=-x_{\mathrm{ss}}-K^\star(x_{\mathrm{ss}}-1)+u_{\mathrm{ff}}$，算得真实稳态输出为 **$x_{\mathrm{ss}}=\tfrac12\ne 1$**（虽然比不加前馈时的 $x_{\mathrm{ss}}=1-1/\sqrt 2\approx 0.293$ 改善了不少，但仍留有 $-0.5$ 的静差——这恰是最小化稳态损耗率 $\tfrac12[(x-1)^2+u^2]=\tfrac12[(x-1)^2+x^2]$ 在 $x=\tfrac12$ 处取最小值的忠实结果！）。要在工程上实现**严格零稳态误差**，必须要么已知可行平衡输入 $\mathbf A\mathbf r+\mathbf B\mathbf u_{\mathrm{ref}}=\mathbf 0$ 并将代价改写为惩罚输入偏移 $\tfrac12(\mathbf u-\mathbf u_{\mathrm{ref}})^\top\mathbf R(\mathbf u-\mathbf u_{\mathrm{ref}})$，要么在状态中并入跟踪误差积分器（LQI）或扰动观测器（详见第五部 [第 29 章](29_移动时域估计与输出反馈预测控制.md) 的无静差设计）。

在实际整定权重矩阵 $(\mathbf Q,\mathbf R)$ 时，工程上常以 **Bryson 归一化准则**作为初值起点：取对角矩阵 $Q_{ii}=1/x_{i,\max}^2$、$R_{jj}=1/u_{j,\max}^2$（$x_{i,\max},u_{j,\max}$ 分别为第 $i$ 个状态偏差与第 $j$ 个执行器输入允许的最大物理幅值），先消除米、弧度与牛米之间的量纲鸿沟，再根据时域响应微调权重配比。

<a id="sec-lqr-output-tracker"></a>
### 线性二次型输出跟踪器（LQ Output Tracker）
上一小节假设外部直接给出了全维参考状态 $\mathbf r(t)\in\mathbb R^n$ 且可微；而在机械臂末端任务空间轨迹跟踪与飞行器姿态制导中，参考指令通常仅定义在低维**受控输出空间** $\mathbf y(t)=\mathbf C\mathbf x(t)\in\mathbb R^p$（$p\le n$，$\mathbf C$ 非方阵不可逆，无法直接做全状态相减 $\mathbf x-\mathbf r$，且工程指令 $\mathbf r(t)$ 常含阶跃或折线拐点而不宜求导）。针对连续线性系统 $\dot{\mathbf x}(t)=\mathbf A\mathbf x(t)+\mathbf B\mathbf u(t),\ \mathbf y(t)=\mathbf C\mathbf x(t)$（初态 $\mathbf x(t_0)=\mathbf x_0$ 给定），考察有限时域 $[t_0,t_f]$ 上的**线性二次型输出跟踪器**性能指标 [Lewis et al., 2012; Bryson et al., 1975; Anderson et al., 2007]：

<a id="eq-lqr-out-track-cost"></a>

$$
J=\frac12\big\|\mathbf C\mathbf x(t_f)-\mathbf r(t_f)\big\|_{\mathbf Q_f}^2
    +\frac12\int_{t_0}^{t_f}\Big(\big\|\mathbf C\mathbf x(t)-\mathbf r(t)\big\|_{\mathbf Q_y}^2+\mathbf u(t)^\top\mathbf R\mathbf u(t)\Big)\,\mathrm dt, \tag{16.5}
$$

其中 $\mathbf Q_f\succeq\mathbf 0,\ \mathbf Q_y\succeq\mathbf 0,\ \mathbf R\succ\mathbf 0$。保持本章极小化哈密顿量约定 $\mathcal H(\mathbf x,\mathbf u,\boldsymbol\lambda,t)=\tfrac12(\mathbf C\mathbf x-\mathbf r)^\top\mathbf Q_y(\mathbf C\mathbf x-\mathbf r)+\tfrac12\mathbf u^\top\mathbf R\mathbf u+\boldsymbol\lambda^\top(\mathbf A\mathbf x+\mathbf B\mathbf u)$，一阶正则最优性条件给出：

<a id="eq-lqr-out-track-tpbvp"></a>

$$
\begin{aligned}
  \mathbf u^\ast(t)&=-\mathbf R^{-1}\mathbf B^\top\boldsymbol\lambda(t),\qquad
  \boldsymbol\lambda(t_f)=\mathbf C^\top\mathbf Q_f\mathbf C\mathbf x(t_f)-\mathbf C^\top\mathbf Q_f\mathbf r(t_f),\\
  -\dot{\boldsymbol\lambda}(t)&=\mathbf A^\top\boldsymbol\lambda(t)+\mathbf C^\top\mathbf Q_y\mathbf C\mathbf x(t)-\mathbf C^\top\mathbf Q_y\mathbf r(t).
  \end{aligned} \tag{16.6}
$$

观察终端横截条件与协态方程中的非齐次外源项 $-\mathbf C^\top\mathbf Q_y\mathbf r(t)$，无需切换误差坐标，直接在原状态坐标下引入**仿射协态代换**（扫掠法）：

<a id="eq-lqr-out-track-ansatz"></a>

$$
\boldsymbol\lambda(t)=\mathbf P(t)\mathbf x(t)-\mathbf v(t). \tag{16.7}
$$

在终端时刻 $t=t_f$ 对任意 $\mathbf x(t_f)\in\mathbb R^n$ 比对 [式 (16.6)](#eq-lqr-out-track-tpbvp)、[式 (16.7)](#eq-lqr-out-track-ansatz)，立得两组解耦的终端边界条件 $\mathbf P(t_f)=\mathbf C^\top\mathbf Q_f\mathbf C$ 与 $\mathbf v(t_f)=\mathbf C^\top\mathbf Q_f\mathbf r(t_f)$。进一步对 [式 (16.7)](#eq-lqr-out-track-ansatz) 求导并代入闭环状态动态 $\dot{\mathbf x}=(\mathbf A-\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P)\mathbf x+\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf v$：

$$
-\dot{\boldsymbol\lambda}=-\dot{\mathbf P}\mathbf x-\mathbf P\big(\mathbf A-\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P\big)\mathbf x-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf v+\dot{\mathbf v}
  =\big(\mathbf A^\top\mathbf P+\mathbf C^\top\mathbf Q_y\mathbf C\big)\mathbf x-\mathbf A^\top\mathbf v-\mathbf C^\top\mathbf Q_y\mathbf r.
$$

因该式沿任意初态激起的轨迹恒成立，令 $\mathbf x$ 的一次系数阵与零次外源项分别相等，即完整导出反馈 Riccati 微分方程与**后向伴随前馈微分方程**：

<a id="eq-lqr-out-track-rde"></a>
<a id="eq-lqr-out-track-v"></a>

$$
\begin{align*}
-\dot{\mathbf P}(t)&=\mathbf A^\top\mathbf P(t)+\mathbf P(t)\mathbf A-\mathbf P(t)\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P(t)+\mathbf C^\top\mathbf Q_y\mathbf C,\qquad \mathbf P(t_f)=\mathbf C^\top\mathbf Q_f\mathbf C, \tag{16.8} \\
-\dot{\mathbf v}(t)&=\big(\mathbf A-\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P(t)\big)^{\!\top}\mathbf v(t)+\mathbf C^\top\mathbf Q_y\mathbf r(t),\qquad \mathbf v(t_f)=\mathbf C^\top\mathbf Q_f\mathbf r(t_f), \tag{16.9}
\end{align*}
$$

以及“状态负反馈 $+$ 伴随前馈指令生成”形式的最优输出跟踪控制律：

<a id="eq-lqr-out-track-u"></a>

$$
\mathbf u^\ast(t)=-\mathbf R^{-1}\mathbf B^\top\mathbf P(t)\mathbf x(t)+\mathbf R^{-1}\mathbf B^\top\mathbf v(t)=-\mathbf K(t)\mathbf x(t)+\mathbf R^{-1}\mathbf B^\top\mathbf v(t). \tag{16.10}
$$

与 [第 16.2.2 节](#sec-lqr-lqt) 相比，[式 (16.9)](#eq-lqr-out-track-v) 全程不出现参考导数 $\dot{\mathbf r}(t)$（当 $\mathbf C=\mathbf I_n$ 且 $\mathbf r$ 可微时，通过变量代换 $\mathbf v(t)=\mathbf P(t)\mathbf r(t)-\mathbf g(t)$ 可验证两式精确等价），因此可直接吃进分段连续或阶跃参考轨迹。同时，由线性微分方程解公式 $\mathbf v(t)=\boldsymbol\Phi_{\mathrm{cl}}^\top(t_f,t)\mathbf C^\top\mathbf Q_f\mathbf r(t_f)+\int_t^{t_f}\boldsymbol\Phi_{\mathrm{cl}}^\top(\tau,t)\mathbf C^\top\mathbf Q_y\mathbf r(\tau)\,\mathrm d\tau$ 可以看清**为何最优前馈项必须依赖未来参考信号预瞄（preview）**：受控对象自身具有惯性与相位滞后，且控制能量 $\mathbf u^\top\mathbf R\mathbf u$ 受罚不容许无穷大冲激力矩；只有提前获知 $[t,t_f]$ 内的未来参考走向，控制器才能在参考拐点到来之前柔和地提前施力加速，以极小的超前跟踪偏差换取峰值误差与控制能耗的全局最小。在线实时控制若仅掌握有限预瞄窗口 $[t,t+T_p]$，由于闭环状态转移核 $\boldsymbol\Phi_{\mathrm{cl}}^\top(\tau,t)$ 以 $\mathrm e^{-\alpha(\tau-t)}$ 指数衰减，只需取预瞄时长 $T_p\gtrsim 4/\alpha$ 即可逼近全视界最优前馈。

<a id="sec-lqr-existence"></a>
## 代数 Riccati 方程存在唯一性的完整证明与解集结构
现在正面攻克本章第一块理论基石（补齐导论 [定理 1.9](01_控制导论.md#thm-ctrl-lqr-converge) 与有限时域发散反例 [例 1.1](01_控制导论.md#ex-ctrl-kalman) 背后的严格证明）：为什么在所有对称解中，只需极弱的**可镇定**（stabilizable）与**可检测**（detectable）条件（定义与 PBH 秩判据见 [第 10 章](10_能控性与能观性.md)），CARE 与 DARE 就必定拥有**唯一**一个半正定稳定化解？

<a id="sec-lqr-care-exist"></a>
### CARE 与 DARE 存在唯一稳定化解定理

<a id="thm-lqr-care-exist"></a>

> [!WARNING]
> **定理 16.2：连续代数 Riccati 方程（CARE）存在唯一性定理 [Kalman, 1960; Wonham, 1968; Anderson et al., 2007]**
>
> 设 $\mathbf R\succ\mathbf 0,\ \mathbf Q\succeq\mathbf 0$（作满秩或平方根分解 $\mathbf Q=\mathbf C_q^\top\mathbf C_q$，例如取对称半正定平方根 $\mathbf C_q=\mathbf Q^{1/2}$）。若矩阵对 $(\mathbf A,\mathbf B)$ **可镇定**（所有实部非负的不可控模态为空集），且 $(\mathbf C_q,\mathbf A)$ **可检测**（所有实部非负的不可观模态为空集），则连续代数 Riccati 方程
>
>
> <a id="eq-lqr-care"></a>
>
> $$
> \mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q=\mathbf0 \tag{16.11}
> $$
>
>
> 满足以下结论：
>
> 1.  在全体实对称半正定矩阵锥 $\{\mathbf P=\mathbf P^\top\succeq\mathbf 0\}$ 中，**存在唯一**解 $\mathbf P^\star\succeq\mathbf 0$（更准确地说：当 $(\mathbf C_q,\mathbf A)$ 可检测时，半正定解本身就唯一且必使闭环稳定；即便不预设半正定，使闭环 Hurwitz 的实对称稳定化解在全体对称阵中也唯一且必等于该 $\mathbf P^\star\succeq\mathbf 0$）；
>
> 2.  对应的最优负反馈增益 $\mathbf K^\star=\mathbf R^{-1}\mathbf B^\top\mathbf P^\star$ 使闭环状态矩阵 $\mathbf A_{\mathrm{cl}}^\star=\mathbf A-\mathbf B\mathbf K^\star$ 的全部特征值严格位于开左半平面（**Hurwitz 渐近稳定**）；
>
> 3.  对任意初态 $\mathbf x_0\in\mathbb R^n$，无限时域 LQR 问题的全局最小代价为 $J^\star(\mathbf x_0)=\tfrac12\mathbf x_0^\top\mathbf P^\star\mathbf x_0$，由闭环控制 $\mathbf u^\star(t)=-\mathbf K^\star\mathbf x(t)$ 唯一达到。

> [!NOTE]
> **证明**
>
> 证明由环环相扣的三步组成：
>
> **第一步（由可镇定性证明半正定解存在：单调有界收敛）**：考虑终端权重取零（$\mathbf Q_f=\mathbf 0$）的有限时域 $[0,T]$ LQR 问题，其最优代价为 $\tfrac12\mathbf x_0^\top\mathbf P_T(0)\mathbf x_0=\min_{\mathbf u}\frac12\int_0^T(\mathbf x^\top\mathbf Q\mathbf x+\mathbf u^\top\mathbf R\mathbf u)\,\mathrm dt\ge 0$。由于被积函数处处非负，延长运行时域 $T_1\le T_2$ 只会增加累积积分下确界（在 $[0,T_2]$ 最优轨迹上截断到 $[0,T_1]$ 即为 $[0,T_1]$ 的容许轨迹），故对一切 $\mathbf x_0$ 有 $\mathbf x_0^\top\mathbf P_{T_1}(0)\mathbf x_0\le\mathbf x_0^\top\mathbf P_{T_2}(0)\mathbf x_0$，即对称矩阵族 $\{\mathbf P_T(0)\}_{T>0}$ 在半正定 Loewner 偏序下**单调不减**：$\mathbf 0\preceq\mathbf P_{T_1}(0)\preceq\mathbf P_{T_2}(0)$。
>
> 现在用 $(\mathbf A,\mathbf B)$ **可镇定**构造一致上界：存在常值增益矩阵 $\mathbf K_0$ 使闭环 $\mathbf A_0:=\mathbf A-\mathbf B\mathbf K_0$ 为 Hurwitz 矩阵。将这一个固定的次优控制律 $\mathbf u(t)=-\mathbf K_0\mathbf x(t)$ 代入任意有限时域 $[0,T]$ 的性能指标，必给出最优代价的上界：
>
>
> <a id="eq-lqr-upper-bound"></a>
>
> $$
> \frac12\mathbf x_0^\top\mathbf P_T(0)\mathbf x_0\le\frac12\int_0^T\mathbf x_0^\top\mathrm e^{\mathbf A_0^\top t}\big(\mathbf Q+\mathbf K_0^\top\mathbf R\mathbf K_0\big)\mathrm e^{\mathbf A_0 t}\mathbf x_0\,\mathrm dt\le\frac12\mathbf x_0^\top\bar{\mathbf P}\mathbf x_0,\qquad
>   \bar{\mathbf P}:=\int_0^\infty\mathrm e^{\mathbf A_0^\top t}\big(\mathbf Q+\mathbf K_0^\top\mathbf R\mathbf K_0\big)\mathrm e^{\mathbf A_0 t}\,\mathrm dt. \tag{16.12}
> $$
>
>
> 因 $\mathbf A_0$ Hurwitz，无穷积分 $\bar{\mathbf P}\succeq\mathbf 0$ 绝对收敛且与 $T$ 无关！在有限维对称矩阵空间上，单调不减且有上界 $\mathbf 0\preceq\mathbf P_T(0)\preceq\bar{\mathbf P}$ 的矩阵族必然极限存在（对每个向量 $\mathbf v$，单调有界实数列 $\mathbf v^\top\mathbf P_T(0)\mathbf v$ 收敛，由极化恒等式知矩阵逐元素收敛），记极限为 $\mathbf P^\star:=\lim_{T\to\infty}\mathbf P_T(0)\succeq\mathbf 0$。由时不变性 $\mathbf P_T(t)=\mathbf P_{T-t}(0)$ 及 RDE 右端关于 $\mathbf P$ 的多项式连续性，令 $T\to\infty$ 可知导数趋零且极限 $\mathbf P^\star$ 精确满足代数方程 CARE [式 (16.11)](#eq-lqr-care)。
>
> **第二步（由可检测性证明任意半正定解必使闭环 Hurwitz）**：设 $\mathbf P\succeq\mathbf 0$ 是满足 CARE [式 (16.11)](#eq-lqr-care) 的**任意**对称半正定解，记对应增益 $\mathbf K=\mathbf R^{-1}\mathbf B^\top\mathbf P$ 与闭环矩阵 $\mathbf A_{\mathrm{cl}}=\mathbf A-\mathbf B\mathbf K$。将 $\mathbf A=\mathbf A_{\mathrm{cl}}+\mathbf B\mathbf K$ 代入 [式 (16.11)](#eq-lqr-care) 并合并二次项，得到关键的**闭环 Lyapunov 恒等式**：
>
>
> <a id="eq-lqr-lyap-form"></a>
>
> $$
> \mathbf A_{\mathrm{cl}}^\top\mathbf P+\mathbf P\mathbf A_{\mathrm{cl}}=-\big(\mathbf Q+\mathbf K^\top\mathbf R\mathbf K\big)=-\big(\mathbf C_q^\top\mathbf C_q+\mathbf K^\top\mathbf R\mathbf K\big)\preceq\mathbf 0. \tag{16.13}
> $$
>
>
> 反设 $\mathbf A_{\mathrm{cl}}$ 存在某个实部非负的特征值 $\lambda\in\mathbb C$（$\operatorname{Re}\lambda\ge 0$），设对应的非零右特征向量为 $\mathbf v\in\mathbb C^n\setminus\{\mathbf 0\}$，即 $\mathbf A_{\mathrm{cl}}\mathbf v=\lambda\mathbf v$。在 [式 (16.13)](#eq-lqr-lyap-form) 两侧左乘共轭转置 $\mathbf v^\ast$、右乘 $\mathbf v$：
>
>
> $$
> 2\big(\operatorname{Re}\lambda\big)\,\big(\mathbf v^\ast\mathbf P\mathbf v\big)=-\|\mathbf C_q\mathbf v\|_2^2-\|\mathbf R^{1/2}\mathbf K\mathbf v\|_2^2.
> $$
>
>
> 由于 $\operatorname{Re}\lambda\ge 0$ 且 $\mathbf P\succeq\mathbf 0$，上式左端 $\ge 0$，而右端为两个平方范数之和的相反数 $\le 0$！两端只能同时等于零。由于 $\mathbf R\succ\mathbf 0$ 严格正定，右端为零迫使 **$\mathbf C_q\mathbf v=\mathbf 0$ 且 $\mathbf K\mathbf v=\mathbf 0$**；将 $\mathbf K\mathbf v=\mathbf 0$ 代回闭环特征方程得 $\mathbf A\mathbf v=(\mathbf A_{\mathrm{cl}}+\mathbf B\mathbf K)\mathbf v=\mathbf A_{\mathrm{cl}}\mathbf v=\lambda\mathbf v$！这表明非零向量 $\mathbf v$ 同时满足 $\mathbf A\mathbf v=\lambda\mathbf v$（$\operatorname{Re}\lambda\ge 0$）与 $\mathbf C_q\mathbf v=\mathbf 0$，直接违背 $(\mathbf C_q,\mathbf A)$ 的 PBH 可检测判据！矛盾证明 $\mathbf A_{\mathrm{cl}}$ 的全部特征值必满足 $\operatorname{Re}\lambda<0$，即闭环 Hurwitz 渐近稳定。
>
> *（方法警示：此处绝不能图省事写“取 $V(\mathbf x)=\mathbf x^\top\mathbf P\mathbf x$、$\dot V\le 0$ 再套 LaSalle 不变集原理”——当 $\mathbf Q$ 仅半正定时 $\mathbf P$ 完全可能是奇异半正定阵，例如 $\mathbf A$ 本身 Hurwitz 而取 $\mathbf Q=\mathbf 0$ 时 $\mathbf P^\star=\mathbf 0,\ V\equiv 0$，此时 $V$ 既非正定函数、子水平集也无界不紧，LaSalle 定理前提完全不成立，而上面的特征向量夹逼证明照样严密有效，参见 [第 11 章](11_李雅普诺夫稳定性基础.md)！）*
>
> **第三步（证明半正定解与稳定化解皆唯一）**：由第二步已知任何半正定解都是稳定化解；现设 $\mathbf P_1,\mathbf P_2$ 为任意两个对称稳定化解（即 $\mathbf A_{\mathrm{cl},1}=\mathbf A-\mathbf S\mathbf P_1$ 与 $\mathbf A_{\mathrm{cl},2}=\mathbf A-\mathbf S\mathbf P_2$ 均 Hurwitz，其中记 $\mathbf S:=\mathbf B\mathbf R^{-1}\mathbf B^\top\succeq\mathbf 0$）。令差阵 $\boldsymbol\Delta:=\mathbf P_1-\mathbf P_2$，将两式 CARE 相减并作恒等变形，可得对称的 Sylvester / Lyapunov 关系：
>
>
> <a id="eq-lqr-uniq"></a>
>
> $$
> \mathbf A_{\mathrm{cl},1}^\top\boldsymbol\Delta+\boldsymbol\Delta\mathbf A_{\mathrm{cl},2}=\mathbf 0,
>   \qquad\text{以及等价配方}\qquad
>   \mathbf A_{\mathrm{cl},1}^\top\boldsymbol\Delta+\boldsymbol\Delta\mathbf A_{\mathrm{cl},1}=-\boldsymbol\Delta\mathbf S\boldsymbol\Delta\preceq\mathbf 0. \tag{16.14}
> $$
>
>
> 直接由第一式积分：对任意 $t\ge 0$ 有 $\frac{\mathrm d}{\mathrm dt}\big(\mathrm e^{\mathbf A_{\mathrm{cl},1}^\top t}\boldsymbol\Delta\mathrm e^{\mathbf A_{\mathrm{cl},2}t}\big)=\mathrm e^{\mathbf A_{\mathrm{cl},1}^\top t}\big(\mathbf A_{\mathrm{cl},1}^\top\boldsymbol\Delta+\boldsymbol\Delta\mathbf A_{\mathrm{cl},2}\big)\mathrm e^{\mathbf A_{\mathrm{cl},2}t}=\mathbf 0$！而因 $\mathbf A_{\mathrm{cl},1},\mathbf A_{\mathrm{cl},2}$ 皆为 Hurwitz 矩阵，当 $t\to+\infty$ 时矩阵指数趋于零，故常值函数必恒等于其无穷远极限：$\boldsymbol\Delta=\lim_{t\to\infty}\mathrm e^{\mathbf A_{\mathrm{cl},1}^\top t}\boldsymbol\Delta\mathrm e^{\mathbf A_{\mathrm{cl},2}t}=\mathbf 0$，即 $\mathbf P_1=\mathbf P_2=\mathbf P^\star$！最后对任意使状态趋零的容许控制完成平方积分 $\tfrac12\int_0^\infty(\mathbf x^\top\mathbf Q\mathbf x+\mathbf u^\top\mathbf R\mathbf u)\,\mathrm dt=\tfrac12\mathbf x_0^\top\mathbf P^\star\mathbf x_0+\tfrac12\int_0^\infty\|\mathbf u+\mathbf K^\star\mathbf x\|_{\mathbf R}^2\,\mathrm dt$，立得全局最优性。

完全平行的三步论证（将导数换为差分、虚轴换为单位圆、左半平面 Hurwitz 换为单位圆内 Schur 稳定 $\rho(\cdot)<1$）直接给出数字控制、预测控制与离散 Kalman 滤波共同依赖的离散时间版本：

<a id="thm-lqr-dare-exist"></a>

> [!WARNING]
> **定理 16.3：离散代数 Riccati 方程（DARE）存在唯一性定理 [Lancaster et al., 1995; Anderson et al., 2007]**
>
> 设离散定常系统 $\mathbf x_{k+1}=\mathbf A\mathbf x_k+\mathbf B\mathbf u_k$ 满足 $\mathbf R\succ\mathbf 0,\ \mathbf Q=\mathbf C_q^\top\mathbf C_q\succeq\mathbf 0$。若 $(\mathbf A,\mathbf B)$ 离散可镇定（模长 $\ge 1$ 的模态均可控）且 $(\mathbf C_q,\mathbf A)$ 离散可检测（模长 $\ge 1$ 的模态均可观），则离散代数 Riccati 方程
>
>
> $$
> \mathbf P=\mathbf A^\top\mathbf P\mathbf A-\mathbf A^\top\mathbf P\mathbf B\big(\mathbf R+\mathbf B^\top\mathbf P\mathbf B\big)^{-1}\mathbf B^\top\mathbf P\mathbf A+\mathbf Q
> $$
>
>
> 存在**唯一**对称半正定解 $\mathbf P^\star\succeq\mathbf 0$（注意因 $\mathbf R\succ\mathbf 0,\ \mathbf P\succeq\mathbf 0$，逆项 $\mathbf R+\mathbf B^\top\mathbf P\mathbf B\succ\mathbf 0$ 天然正定可逆），且最优负反馈增益 $\mathbf K^\star=(\mathbf R+\mathbf B^\top\mathbf P^\star\mathbf B)^{-1}\mathbf B^\top\mathbf P^\star\mathbf A$ 使闭环矩阵 $\mathbf A_{\mathrm{cl}}^\star=\mathbf A-\mathbf B\mathbf K^\star$ 严格 Schur 稳定（谱半径 $\rho(\mathbf A_{\mathrm{cl}}^\star)<1$）。（其关联的 $2n\times 2n$ 广义辛矩阵束特征值关于单位圆成共轭倒数配对 $\lambda\leftrightarrow 1/\bar\lambda$ 且单位圆上无特征值。）

<a id="sec-lqr-are-structure"></a>
### 代数 Riccati 方程的权重单调性、极大解性质与多解分支
在工程调参与半定规划松弛中，CARE 解集具有两条极其重要的偏序性质——**特别要留意控制权重 $\mathbf R$ 增大时值函数矩阵的变化方向**！

<a id="thm-lqr-monotone"></a>

> [!WARNING]
> **定理 16.4：CARE 稳定化解关于权重的 Loewner 单调性 [Anderson et al., 2007; Lancaster et al., 1995]**
>
> 设两组权重 $(\mathbf Q_1,\mathbf R_1)$ 与 $(\mathbf Q_2,\mathbf R_2)$ 均满足 [定理 16.2](#thm-lqr-care-exist) 的前提，对应的唯一稳定化半正定解记为 $\mathbf P_1^\star,\mathbf P_2^\star$。若状态权重与控制权重满足半正定偏序 $\mathbf Q_1\preceq\mathbf Q_2$ 且 $\mathbf R_1\preceq\mathbf R_2$（$\mathbf 0\prec\mathbf R_1\preceq\mathbf R_2$），则最优代价核矩阵**同向单调不减**：
>
>
> $$
> \mathbf Q_1\preceq\mathbf Q_2,\quad \mathbf R_1\preceq\mathbf R_2\quad\Longrightarrow\quad \mathbf P_1^\star\preceq\mathbf P_2^\star.
> $$
>

> [!NOTE]
> **证明**
>
> 由最优值函数的极小化表征，对任意初态 $\mathbf x_0\in\mathbb R^n$，记 $\mathbf u_2^\star(t)=-\mathbf K_2^\star\mathbf x_2^\ast(t)$ 为第二组权重 $(\mathbf Q_2,\mathbf R_2)$ 下的稳定化最优控制轨迹（满足 $\mathbf x_2^\ast(t)\to\mathbf 0$）。将其作为第一组权重问题的一条合法次优控制代入，因 $\mathbf Q_1\preceq\mathbf Q_2$ 且 $\mathbf R_1\preceq\mathbf R_2$，被积函数逐时刻满足单调不等式：
>
>
> $$
> \frac12\mathbf x_0^\top\mathbf P_1^\star\mathbf x_0=\min_{\mathbf u}J_1(\mathbf x_0,\mathbf u)\le J_1(\mathbf x_0,\mathbf u_2^\star)\le J_2(\mathbf x_0,\mathbf u_2^\star)=\frac12\mathbf x_0^\top\mathbf P_2^\star\mathbf x_0.
> $$
>
>
> 因该不等式对一切 $\mathbf x_0\in\mathbb R^n$ 恒成立，按定义即证 $\mathbf P_1^\star\preceq\mathbf P_2^\star$！

物理直觉非常清楚：把 $\mathbf Q$ 调大意味着对同一状态偏差罚款更重，把 $\mathbf R$ 调大意味着每出一份力气单价更贵（控制器更不舍得出力，状态回零更慢、累积误差也更大）——**无论调大 $\mathbf Q$ 还是调大 $\mathbf R$，总的最优运行代价 $\tfrac12\mathbf x_0^\top\mathbf P^\star\mathbf x_0$ 都只增不减**（切勿把“$\mathbf R$ 变大导致控制增益变柔和”错记成 $\mathbf P^\star$ 变小！）。同时还要避开另一个常见调参误解：**$\mathbf P^\star$ 在矩阵半正定偏序下随 $\mathbf Q$ 增大，并不意味着反馈增益矩阵 $\mathbf K^\star=\mathbf R^{-1}\mathbf B^\top\mathbf P^\star$ 的每一个元素绝对值 $|K_{ij}^\star|$ 都会单调变大**！由于多维状态之间的交叉动力学耦合，单独加大对角元 $Q_{11}$ 完全可能使对应的增益分量 $|K_1^\star|$ 减小甚至变号——例如二阶可控系统 $\mathbf A=\begin{psmallmatrix}-1&2\\-2&2\end{psmallmatrix},\ \mathbf B=\begin{psmallmatrix}0\\1\end{psmallmatrix},\ R=1$：取 $\mathbf Q_1=\operatorname{diag}(1,1)$ 时 $\mathbf K_1^\star=[-1,\;3]$（$|K_{1,1}^\star|=1$）；把第一状态惩罚放大十倍至 $\mathbf Q_2=\operatorname{diag}(10,1)$ 后，虽然 $\mathbf P_2^\star-\mathbf P_1^\star\succ\mathbf 0$ 严格正定，最优增益却变为 $\mathbf K_2^\star\approx[0.165,\;4.379]$，第一分量幅值反而大幅缩小到了 $0.165$！

如果放开“半正定”限制，考察 CARE 在**全体实对称矩阵**空间（包含负定与不定解，例如 $\mathbf Q=\mathbf 0$ 且 $\mathbf A$ 反稳定时，$\mathbf P^\star\succ\mathbf 0$ 是唯一半正定稳定化解，而 $\mathbf P'=\mathbf 0$ 也是满足 CARE 的半正定反稳定解！）中的位置，稳定化解占据着唯一的顶点地位：

<a id="thm-lqr-maximal"></a>

> [!WARNING]
> **定理 16.5：稳定化解是全体对称解及 Riccati 不等式可行集的最大元**
>
> 在 $(\mathbf A,\mathbf B)$ 可镇定、$\mathbf R\succ\mathbf 0$（此处甚至无需预设 $(\mathbf C_q,\mathbf A)$ 可检测，仅需 CARE 存在稳定化解 $\mathbf P^\star$，例如无虚轴 Hamilton 特征值）下，对**任意**满足代数 Riccati 不等式 $\mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q\succeq\mathbf 0$ 的实对称矩阵 $\mathbf P=\mathbf P^\top$（特别地，包含 CARE 的一切其他实对称解 $\mathbf P'$），恒有 $\mathbf P\preceq\mathbf P^\star$！

> [!NOTE]
> **证明**
>
> 记 $\mathbf S=\mathbf B\mathbf R^{-1}\mathbf B^\top\succeq\mathbf 0$ 与 $\mathbf A_{\mathrm{cl}}^\star=\mathbf A-\mathbf S\mathbf P^\star$（Hurwitz），令 $\boldsymbol\Delta:=\mathbf P^\star-\mathbf P$。用 $\mathbf P^\star$ 满足的等式减去 $\mathbf P$ 满足的半正定不等式，配方整理得
>
>
> $$
> (\mathbf A_{\mathrm{cl}}^\star)^\top\boldsymbol\Delta+\boldsymbol\Delta\mathbf A_{\mathrm{cl}}^\star=-\boldsymbol\Delta\mathbf S\boldsymbol\Delta-\big(\mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf S\mathbf P+\mathbf Q\big)\preceq\mathbf 0.
> $$
>
>
> 由于 $\mathbf A_{\mathrm{cl}}^\star$ 为 Hurwitz 矩阵且右端对称半负定，由连续 Lyapunov 方程正定积分表达式 $\boldsymbol\Delta=\int_0^\infty\mathrm e^{(\mathbf A_{\mathrm{cl}}^\star)^\top t}(\text{半正定阵})\mathrm e^{\mathbf A_{\mathrm{cl}}^\star t}\,\mathrm dt\succeq\mathbf 0$（[《数学基础》第 3 章](../数学基础/03_常微分方程与动力系统.md)、[第 11 章](11_李雅普诺夫稳定性基础.md)）立得 $\mathbf P\preceq\mathbf P^\star$。

[定理 16.5](#thm-lqr-maximal) 直接奠定了后文 [第 16.9 节](#sec-lqr-frontier) 用半定规划（最大化 $\operatorname{tr}(\mathbf P)$）求解 CARE 的理论基础。至于文献中常听到的“$n$ 阶 CARE 最多有 $2^n$ 个实对称解”，使用时须带上严格的谱前提：实对称解与 $2n\times 2n$ Hamilton 矩阵 $\mathcal Z$ 满足互补条件的 $n$ 维共轭闭 Lagrangian 不变子空间一一对应；**仅当 $\mathcal Z$ 无虚轴特征值且 $2n$ 个特征值几何重数均为 $1$（如两两互异）时**，从 $n$ 对关于虚轴对称的特征模式中每对任选一侧才给出至多 $2^n$ 个孤立解（若有重特征值且几何重数大于 $1$，对称解可以构成无穷连续流形 [Lancaster et al., 1995]）。三类核心矩阵方程的退化层级见 [表 16.1](#tab-lqr-ric-lyap)。

<a id="tab-lqr-ric-lyap"></a>

*表 16.1：控制理论三类核心矩阵代数方程的层级关系*

| 矩阵方程名称 | 标准代数形式 | 系统与控制含义 |
|:---|:---|:---|
| Sylvester 方程 | $\mathbf A\mathbf X+\mathbf X\mathbf B=\mathbf C$（关于 $\mathbf X$ 线性） | 两个子系统模态解耦与观测器坐标变换 |
| Lyapunov 方程 | $\mathbf A_K^\top\mathbf P_K+\mathbf P_K\mathbf A_K=-(\mathbf Q+\mathbf K^\top\mathbf R\mathbf K)$（线性对称） | 评估**固定**反馈增益 $\mathbf K$ 产生的闭环二次代价 |
| 代数 Riccati 方程 | $\mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q=\mathbf 0$（含二次项） | 同时内嵌策略极小化得到的**全局最优**闭环代价 |

<a id="sec-lqr-symplectic"></a>
## 辛几何与不变子空间：为什么协态必定线性正比于状态
在推导 Riccati 方程时，初学者往往觉得线性代换 $\boldsymbol\lambda(t)=\mathbf P\mathbf x(t)$ 像是一步凭空猜中的魔术。放在 $2n$ 维状态—协态相空间的辛几何下审视（与导论闭式 [式 (1.54)](01_控制导论.md#eq-ctrl-hamilton-sol) 呼应），这一线性关系其实是无限时域边界条件的**唯一代数必然**。

按极小化约定 $\mathcal H=\tfrac12(\mathbf x^\top\mathbf Q\mathbf x+\mathbf u^\top\mathbf R\mathbf u)+\boldsymbol\lambda^\top(\mathbf A\mathbf x+\mathbf B\mathbf u)$，消去 $\mathbf u^\star=-\mathbf R^{-1}\mathbf B^\top\boldsymbol\lambda$（记 $\mathbf S:=\mathbf B\mathbf R^{-1}\mathbf B^\top\succeq\mathbf 0$）得到 $2n$ 维齐次线性常微分方程组：

<a id="eq-lqr-Z"></a>

$$
\begin{pmatrix}\dot{\mathbf x}\\\dot{\boldsymbol\lambda}\end{pmatrix}
  =\mathcal Z\begin{pmatrix}\mathbf x\\\boldsymbol\lambda\end{pmatrix},\qquad
  \mathcal Z=\begin{pmatrix}\mathbf A&-\mathbf S\\-\mathbf Q&-\mathbf A^\top\end{pmatrix}\in\mathbb R^{2n\times 2n}. \tag{16.15}
$$

<a id="def-lqr-hamiltonian"></a>

> [!TIP]
> **定义 16.1：Hamilton 矩阵与辛李代数**
>
> 设 $2n\times 2n$ 标准反对称辛矩阵为 $\mathbf J=\begin{psmallmatrix}\mathbf 0&\mathbf I_n\\-\mathbf I_n&\mathbf 0\end{psmallmatrix}$（满足 $\mathbf J^\top=-\mathbf J=\mathbf J^{-1}$）。若实矩阵 $\mathcal Z\in\mathbb R^{2n\times 2n}$ 满足 $(\mathbf J\mathcal Z)^\top=\mathbf J\mathcal Z$（等价于 $\mathbf J\mathcal Z+\mathcal Z^\top\mathbf J=\mathbf 0$），则称 $\mathcal Z$ 为 **Hamilton 矩阵**（属于辛李代数 $\mathfrak{sp}(2n,\mathbb R)$）。

<a id="prop-lqr-symplectic"></a>

> [!NOTE]
> **命题 16.1：Hamilton 矩阵的虚轴对称谱二分性**
>
> [式 (16.15)](#eq-lqr-Z) 中的矩阵 $\mathcal Z$ 是 Hamilton 矩阵，其特征多项式是关于 $\mu^2$ 的偶函数，故特征谱关于虚轴严格对称：若 $\mu\in\sigma(\mathcal Z)$，则 $-\mu,-\bar\mu,\bar\mu\in\sigma(\mathcal Z)$（代数重数相同）。此外，在 $(\mathbf A,\mathbf B)$ 可镇定且 $(\mathbf C_q,\mathbf A)$ 可检测的良定条件下，$\mathcal Z$ **在虚轴上没有任何特征值**，因而恰有 $n$ 个特征值位于开左半平面 $\mathbb C_-$、$n$ 个特征值位于开右半平面 $\mathbb C_+$！

> [!NOTE]
> **证明**
>
> 直接分块相乘得 $\mathbf J\mathcal Z=\begin{psmallmatrix}-\mathbf Q&-\mathbf A^\top\\-\mathbf A&\mathbf S\end{psmallmatrix}$，因 $\mathbf Q,\mathbf S$ 对称故 $\mathbf J\mathcal Z$ 对称，从而 $\mathbf J\mathcal Z\mathbf J^{-1}=-\mathcal Z^\top$。相似矩阵同谱给出 $\sigma(\mathcal Z)=\sigma(-\mathcal Z^\top)=-\sigma(\mathcal Z)$；实矩阵特征值共轭成对，故四元对称组 $\{\mu,-\mu,\bar\mu,-\bar\mu\}$ 同属谱集。至于无虚轴特征值，其实已由 [定理 16.2](#thm-lqr-care-exist) 直接蕴含：对稳定化解 $\mathbf P^\star$ 作可逆分块三角相似变换 $\mathbf T=\begin{psmallmatrix}\mathbf I_n&\mathbf 0\\\mathbf P^\star&\mathbf I_n\end{psmallmatrix}$，利用 CARE 等式直接计算得
>
>
> $$
> \mathbf T^{-1}\mathcal Z\mathbf T=\begin{pmatrix}\mathbf I_n&\mathbf 0\\-\mathbf P^\star&\mathbf I_n\end{pmatrix}\begin{pmatrix}\mathbf A&-\mathbf S\\-\mathbf Q&-\mathbf A^\top\end{pmatrix}\begin{pmatrix}\mathbf I_n&\mathbf 0\\\mathbf P^\star&\mathbf I_n\end{pmatrix}
>   =\begin{pmatrix}\mathbf A_{\mathrm{cl}}^\star&-\mathbf S\\\mathbf 0&-(\mathbf A_{\mathrm{cl}}^\star)^\top\end{pmatrix}!
> $$
>
>
> 上三角分块对角元告诉我们：$\mathcal Z$ 的 $2n$ 个特征值**精确由 $\mathbf A_{\mathrm{cl}}^\star$ 的 $n$ 个稳定特征值（$\subset\mathbb C_-$）与 $-(\mathbf A_{\mathrm{cl}}^\star)^\top$ 的 $n$ 个反稳定特征值（$\subset\mathbb C_+$）拼成**，虚轴上空无一物！

这一上三角分块变换瞬间揭开了 $\boldsymbol\lambda(t)=\mathbf P^\star\mathbf x(t)$ 的几何底牌：在无限时域最优轨迹上，状态 $\mathbf x(t)$ 与协态 $\boldsymbol\lambda(t)$ 当 $t\to\infty$ 时都必须衰减趋于零，绝不能激发右半平面那 $n$ 个指数发散的特征模态！因此初始对 $(\mathbf x_0,\boldsymbol\lambda(0))$ 必须严格落在 $\mathcal Z$ 对应于左半平面 $n$ 个特征值的 $n$ 维**稳定不变子空间** $\mathcal V_-\subset\mathbb R^{2n}$ 之中：

<a id="thm-lqr-invsubspace"></a>

> [!WARNING]
> **定理 16.6：稳定 Lagrangian 不变子空间图表示定理 [Laub, 1979; Anderson et al., 2007]**
>
> 在 [定理 16.2](#thm-lqr-care-exist) 条件下，设矩阵 $\begin{psmallmatrix}\mathbf X_1\\\mathbf X_2\end{psmallmatrix}\in\mathbb R^{2n\times n}$（$\mathbf X_1,\mathbf X_2\in\mathbb R^{n\times n}$）的 $n$ 个列向量张成 $\mathcal Z$ 的稳定不变子空间 $\mathcal V_-$，即满足 $\mathcal Z\begin{psmallmatrix}\mathbf X_1\\\mathbf X_2\end{psmallmatrix}=\begin{psmallmatrix}\mathbf X_1\\\mathbf X_2\end{psmallmatrix}\boldsymbol\Lambda$ 且 $\sigma(\boldsymbol\Lambda)\subset\mathbb C_-$。则上半块 $\mathbf X_1$ 必可逆，$\mathcal V_-$ 是辛自正交的 **Lagrangian 子空间**（$\mathbf X_1^\top\mathbf X_2=\mathbf X_2^\top\mathbf X_1$），且 CARE 的唯一稳定化半正定解由基矩阵比值直接给出：
>
>
> $$
> \mathbf P^\star=\mathbf X_2\mathbf X_1^{-1}.
> $$
>

> [!NOTE]
> **证明**
>
> 由前面已证的分块三角化知，矩阵 $\begin{psmallmatrix}\mathbf I_n\\\mathbf P^\star\end{psmallmatrix}$ 的 $n$ 列本身就满足 $\mathcal Z\begin{psmallmatrix}\mathbf I_n\\\mathbf P^\star\end{psmallmatrix}=\begin{psmallmatrix}\mathbf I_n\\\mathbf P^\star\end{psmallmatrix}\mathbf A_{\mathrm{cl}}^\star$ 且 $\sigma(\mathbf A_{\mathrm{cl}}^\star)\subset\mathbb C_-$，故它本身就是 $n$ 维稳定不变子空间 $\mathcal V_-$ 的一组基！因为同一 $n$ 维子空间的任意两组基必通过唯一的可逆基底变换矩阵 $\mathbf M\in\mathbb R^{n\times n}$ 相联，必有 $\begin{psmallmatrix}\mathbf X_1\\\mathbf X_2\end{psmallmatrix}=\begin{psmallmatrix}\mathbf I_n\\\mathbf P^\star\end{psmallmatrix}\mathbf M=\begin{psmallmatrix}\mathbf M\\\mathbf P^\star\mathbf M\end{psmallmatrix}$，由此立证 $\mathbf X_1=\mathbf M$ 非奇异可逆、$\mathbf X_2\mathbf X_1^{-1}=\mathbf P^\star\mathbf M\mathbf M^{-1}=\mathbf P^\star$，且对称性 $\mathbf P^\star=(\mathbf P^\star)^\top$ 等价于辛形式在 $\mathcal V_-$ 上恒零 $\begin{psmallmatrix}\mathbf X_1\\\mathbf X_2\end{psmallmatrix}^\top\mathbf J\begin{psmallmatrix}\mathbf X_1\\\mathbf X_2\end{psmallmatrix}=\mathbf X_1^\top\mathbf X_2-\mathbf X_2^\top\mathbf X_1=\mathbf 0$！

一句话总结：**“协态 $\boldsymbol\lambda=\mathbf P^\star\mathbf x$”不过是说“$2n$ 维相空间中的 $n$ 维稳定 Lagrangian 子空间 $\mathcal V_-$ 恰好是对称线性映射 $\mathbf P^\star$ 的函数图像 $\{(\mathbf x,\mathbf P^\star\mathbf x):\mathbf x\in\mathbb R^n\}$”**！

<a id="sec-lqr-margins"></a>
## LQR 鲁棒稳定裕度的频域证明与 LQG 失裕机理
最优控制理论最令人惊喜的副产品之一，是我们原本只要求最小化时域二次积分代价，求出的全状态反馈 LQR 却自动附赠了一套强悍的频域鲁棒稳定裕度；而更令人警醒的是，一旦状态不可直接测量而改用最优滤波器估计，这套免费午餐会在瞬间灰飞烟灭。

<a id="sec-lqr-return-diff"></a>
### Kalman 回差恒等式与单输入圆盘裕度定理

<a id="def-lqr-return-diff"></a>

> [!TIP]
> **定义 16.2：输入端开环传递矩阵与回差矩阵**
>
> 在受控对象输入端 $\mathbf u$ 处断开反馈回路 $\mathbf u=-\mathbf K^\star\mathbf x$（其中 $\mathbf K^\star=\mathbf R^{-1}\mathbf B^\top\mathbf P^\star$），定义**输入端环路传递矩阵**为 $\mathbf L(s):=\mathbf K^\star(s\mathbf I-\mathbf A)^{-1}\mathbf B\in\mathbb C^{m\times m}$，**回差矩阵**（return difference）为 $\mathbf F(s):=\mathbf I_m+\mathbf L(s)$。

<a id="thm-lqr-kalman-ineq"></a>

> [!WARNING]
> **定理 16.7：Kalman 频域回差恒等式与不等式，1964 [Kalman, 1964]**
>
> 设 $\mathbf P^\star\succeq\mathbf 0$ 满足 CARE [式 (16.11)](#eq-lqr-care)，则对实轴上一切使 $j\omega\notin\sigma(\mathbf A)$ 的角频率 $\omega\in\mathbb R$，回差矩阵精确满足频域二次恒等式与半正定下界：
>
>
> <a id="eq-lqr-return-ineq"></a>
>
> $$
> \mathbf F(j\omega)^\ast\mathbf R\,\mathbf F(j\omega)=\mathbf R+\mathbf B^\top(-j\omega\mathbf I-\mathbf A^\top)^{-1}\mathbf Q\,(j\omega\mathbf I-\mathbf A)^{-1}\mathbf B\succeq\mathbf R. \tag{16.16}
> $$
>

> [!NOTE]
> **证明**
>
> 记 $\boldsymbol\Phi(s):=(s\mathbf I-\mathbf A)^{-1}$。将 CARE 改写为对虚轴频点 $j\omega$ 对称的添减项形式：
>
>
> $$
> (-j\omega\mathbf I-\mathbf A^\top)\mathbf P^\star+\mathbf P^\star(j\omega\mathbf I-\mathbf A)+\mathbf P^\star\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P^\star=\mathbf Q.
> $$
>
>
> 在等式两侧同时左乘 $\mathbf B^\top\boldsymbol\Phi(-j\omega)^\top=\mathbf B^\top\boldsymbol\Phi(j\omega)^\ast$、右乘 $\boldsymbol\Phi(j\omega)\mathbf B$，并代入 $\mathbf B^\top\mathbf P^\star=\mathbf R\mathbf K^\star$ 与 $\mathbf L(j\omega)=\mathbf K^\star\boldsymbol\Phi(j\omega)\mathbf B$，左端三项依次化为 $\mathbf L(j\omega)^\ast\mathbf R+\mathbf R\mathbf L(j\omega)+\mathbf L(j\omega)^\ast\mathbf R\mathbf L(j\omega)$！再在等式两侧同时加上正定矩阵 $\mathbf R$，左端恰好配成完全平方 $\big(\mathbf I+\mathbf L(j\omega)\big)^\ast\mathbf R\,\big(\mathbf I+\mathbf L(j\omega)\big)=\mathbf F(j\omega)^\ast\mathbf R\mathbf F(j\omega)$，右端即为 $\mathbf R+\mathbf B^\top\boldsymbol\Phi(j\omega)^\ast\mathbf Q\boldsymbol\Phi(j\omega)\mathbf B$。因 $\mathbf Q\succeq\mathbf 0$，第二项对一切 $\omega$ 共轭对称半正定，故必有 $\mathbf F(j\omega)^\ast\mathbf R\mathbf F(j\omega)\succeq\mathbf R$！

<a id="thm-lqr-simargin"></a>

> [!WARNING]
> **定理 16.8：单输入全状态 LQR 的保证稳定裕度**
>
> 对于单输入系统（$m=1$，标量控制权 $\mathbf R=r>0$），[式 (16.16)](#eq-lqr-return-ineq) 两端同除以 $r>0$ 化为标量圆盘禁入不等式
>
>
> $$
> \big|1+L(j\omega)\big|\ge 1,\qquad \forall\omega\in\mathbb R\ \big(j\omega\notin\sigma(\mathbf A)\big).
> $$
>
>
> 也就是说，开环 Nyquist 曲线 $L(j\omega)$ **永远不会踏入以临界点 $(-1,j0)$ 为圆心、半径为 $1$ 的开单位圆盘内部**！由此立得：
>
> 1.  **保证增益裕度**：$\mathrm{GM}\in\big[\tfrac12,+\infty\big)$（向上允许环路增益放大任意正倍数而不失稳，向下允许衰减至 $0.5$ 倍即 $-6\,\mathrm{dB}$）；
>
> 2.  **保证相位裕度**：$\mathrm{PM}\ge 60^\circ$（在任意单位增益交界频率 $|L(j\omega_c)|=1$ 处，曲线点同时位于原点单位圆上且在 $(-1,j0)$ 单位圆外，等边三角形几何决定其距负实轴夹角必不小于 $60^\circ$，几何关系见 [图 16.1](#fig-lqr-nyquist-disk)）。

<a id="fig-lqr-nyquist-disk"></a>

![图 16.1](assets/fig_lqr_nyquist_disk.svg)

*图 16.1：单输入全状态 LQR 的 Kalman 回差圆盘裕度几何图解：不等式 $|1+L(\mathrm{j}\omega)|\ge 1$ 将开环 Nyquist 曲线排斥在以 $(-1,\mathrm{j}0)$ 为圆心、半径为 $1$ 的红色禁入单位圆盘之外，从而在实轴上封锁区间 $(-2,0)$（保证增益裕度 $\mathrm{GM}\in[\tfrac12,+\infty)$），在原点单位圆 $|L|=1$ 上卡住交点 $\mathrm{e}^{\pm\mathrm{j}120^\circ}=(-\tfrac12,\pm\mathrm{j}\tfrac{\sqrt3}{2})$（保证相角裕度 $\mathrm{PM}\ge 60^\circ$）。图中蓝线为二阶开环不稳定对象 $\mathbf A=\begin{psmallmatrix}0&1\\1.2&0.4\end{psmallmatrix},\ \mathbf b=\begin{psmallmatrix}0\\1\end{psmallmatrix}$（$P=1$）在 $\mathbf Q=\operatorname{diag}(1,0.2),\ r=1$ 下的真实 LQR 开环曲线，紧贴禁入圆盘外侧逆时针包围 $(-1,\mathrm{j}0)$ 一周（实测 $\mathrm{PM}\approx 61.3^\circ$，$L(0)\approx -2.30<-2$）。*

<a id="sec-lqr-disk-margin"></a>
### 多输入圆盘裕度与工程适用的三项硬前提
推广至多输入系统（$m>1$）时，Safonov 与 Athans（1977） [Safonov et al., 1977] 证明：若输入权重 $\mathbf R=\operatorname{diag}(r_1,\dots,r_m)$ 为**对角阵**，则矩阵不等式 $\mathbf F(j\omega)^\ast\mathbf R\mathbf F(j\omega)\succeq\mathbf R$ 依然保证**所有 $m$ 个输入通道各自独立地同时承受**落在区间 $(\tfrac12,+\infty)$ 内的实增益缩放或 $|\theta_i|\le 60^\circ$ 的纯相移扰动而不失稳（对称圆盘裕度 $\rho\ge\tfrac12$）；反之，若 $\mathbf R$ 含有非零交叉非对角元，单个执行器通道的独立增益/相位裕度就可能低于上述标量下界。此外，在实际机器人系统中应用 LQR 裕度结论必须严守三条前提：（1）**全状态精确直测**（串入动态观测器即打破回差不等式）；（2）**针对执行器输入端乘性增益/相位不确定性**，而非被控对象内部质量/刚度参数大范围摄动；（3）**执行器未进入幅值或速率饱和**（受限控制详见第五部 [第 26 章](26_MPC稳定性：终端约束、终端代价与递归可行性.md)）。

<a id="sec-lqr-doyle"></a>
### LQG 稳定裕度坍缩：Doyle（1978）反例的精确代数解剖
在经典控制直觉里，既然全状态 LQR 拥有 $\ge 60^\circ$ 的相位裕度，而 Kalman 滤波器又是它的完美对偶（本身对偶回路也有 $\ge 60^\circ$ 裕度），把二者按分离原理串成 LQG 控制器，鲁棒裕度理应也不会太差——这一流行信念在 1978 年被 John Doyle 用一篇正文仅一页、摘要仅有四个英文单词（“*There are none.*”）的短文彻底击碎 [Doyle, 1978]！

<a id="ex-lqr-doyle"></a>

> [!TIP]
> **例 16.1：Doyle 1978 反例：完全可控可观系统的 LQG 裕度坍缩至零**
>
> 考虑二阶单输入单输出不稳定系统：
>
>
> <a id="eq-lqr-doyle-sys"></a>
>
> $$
> \mathbf A=\begin{pmatrix}1&1\\0&1\end{pmatrix},\qquad \mathbf B=\begin{pmatrix}0\\1\end{pmatrix},\qquad \mathbf C=\begin{pmatrix}1&0\end{pmatrix}. \tag{16.17}
> $$
>
>
> 先检验能控性与能观性：$\det[\mathbf B,\ \mathbf A\mathbf B]=-1\ne 0$，$\det[\mathbf C^\top,\ \mathbf A^\top\mathbf C^\top]=1\ne 0$，**该系统完全可控且完全可观**！现在取秩 $1$ 状态权重 $\mathbf Q=q\begin{psmallmatrix}1\\1\end{psmallmatrix}\begin{psmallmatrix}1&1\end{psmallmatrix}$（$q>0$）、$R=1$，过程白噪声强度 $\boldsymbol\Sigma_w=\sigma\begin{psmallmatrix}1\\1\end{psmallmatrix}\begin{psmallmatrix}1&1\end{psmallmatrix}$（$\sigma>0$）、量测白噪声强度 $\Sigma_v=1$（易验 $\begin{psmallmatrix}1&1\end{psmallmatrix}$ 与 $\mathbf A$ 可观、$(\mathbf A,\begin{psmallmatrix}1\\1\end{psmallmatrix})$ 可控，CARE 与滤波 Riccati 良定前提全部严格满足！）。
>
> 为免除根号，令参数化 $q=f^2-4$（$f>2$）、$\sigma=d^2-4$（$d>2$），直接代入 CARE 与稳态滤波 Riccati 方程可验证精确闭式正定解为
>
>
> $$
> \mathbf P^\star=\begin{pmatrix}2f+4&f+2\\f+2&f+2\end{pmatrix}\;\Longrightarrow\;\mathbf K^\star=\begin{pmatrix}f+2&f+2\end{pmatrix},\qquad
>   \boldsymbol\Sigma^\star=\begin{pmatrix}d+2&d+2\\d+2&2d+4\end{pmatrix}\;\Longrightarrow\;\mathbf L^\star=\begin{pmatrix}d+2\\d+2\end{pmatrix}.
> $$
>
>
> 在标称单位增益（$m=1$）下，全状态闭环特征多项式为 $s^2+fs+1=0$，滤波误差特征多项式为 $s^2+ds+1=0$，两者全部渐近稳定。然而，一旦受控对象的真实执行器输入存在微小的实际增益比例因子 $m>0$（即真实对象接收 $u_{\mathrm{plant}}=m\,u=-m\mathbf K^\star\hat{\mathbf x}$，而控制器内部的 Kalman 滤波器并不知道这一失配、仍按名义模型输入 $-\mathbf K^\star\hat{\mathbf x}$ 推演 $\dot{\hat{\mathbf x}}=(\mathbf A-\mathbf B\mathbf K^\star-\mathbf L^\star\mathbf C)\hat{\mathbf x}+\mathbf L^\star\mathbf C\mathbf x$），展开四维增广闭环矩阵 $\begin{psmallmatrix}\mathbf A&-m\mathbf B\mathbf K^\star\\\mathbf L^\star\mathbf C&\mathbf A-\mathbf B\mathbf K^\star-\mathbf L^\star\mathbf C\end{psmallmatrix}$ 的特征多项式 $\det(s\mathbf I_4-\mathbf M_{\mathrm{cl}}(m))=s^4+a_3 s^3+a_2 s^2+a_1(m)s+a_0(m)$，其末两项系数精确等于：
>
>
> $$
> a_1(m)=d+f+2(m-1)(d+2)(f+2),\qquad a_0(m)=1+(1-m)(d+2)(f+2)!
> $$
>
>
> 由 Routh–Hurwitz 判据的必要条件 $a_0(m)>0$ 与 $a_1(m)>0$ 一眼可见，闭环保持稳定的增益因子 $m$ 被死死夹在极窄的区间内：
>
>
> $$
> 1-\frac{d+f}{2(d+2)(f+2)}<m<1+\frac{1}{(d+2)(f+2)}.
> $$
>
>
> 当把权重与信噪比推高（$q,\sigma\to\infty$，即 $d,f\to\infty$）时，上界 $1+\frac{1}{(d+2)(f+2)}\downarrow 1$ 且下界 $\uparrow 1$——**哪怕执行器增益只比标称值偏大或偏小百万分之一，四阶 LQG 闭环都会立即发散失稳，增益裕度与相位裕度双双坍缩至零**！

> [!TIP]
> **洞见：Doyle 反例的真实代数机理：传输零点钉死慢极点与开环模型失配**
>
> 仔细观察为什么 [例 16.1](#ex-lqr-doyle) 会发生如此剧烈的裕度坍缩：注意评价输出通道 $\begin{psmallmatrix}1&1\end{psmallmatrix}(s\mathbf I-\mathbf A)^{-1}\mathbf B=\frac{s}{(s-1)^2}$ 与过程噪声通道 $\mathbf C(s\mathbf I-\mathbf A)^{-1}\begin{psmallmatrix}1\\1\end{psmallmatrix}=\frac{s}{(s-1)^2}$ 都恰好在原点 $s=0$ 处有一个**传输零点**！当 $f,d\to\infty$（廉价控制与高增益滤波极限）时，根据对称根轨迹渐近律，调节器极点 $s^2+fs+1=0$ 的一个快根飞向 $-f\to-\infty$，而**另一个慢根被传输零点牢牢吸在虚轴左缘 $-1/f\to 0^-$**；观测器极点同理分裂为 $-d$ 与 $-1/d\to 0^-$。在标称 $m=1$ 时，分离原理靠控制器内部模型 $-\mathbf B\mathbf K^\star\hat{\mathbf x}$ 与对象输入 $-\mathbf B\mathbf K^\star\hat{\mathbf x}$ 的精确代数对消保护住了这两个紧贴虚轴的慢极点；一旦对象输入变成 $-m\mathbf B\mathbf K^\star\hat{\mathbf x}$（$m\ne 1$），未被抵消的残差 $(1-m)$ 立即乘上高增益乘积 $(d+2)(f+2)$，轻轻一推就把贴在 $-1/f,-1/d$ 处的极点踹进了右半平面！这也道出了本质：**Kalman 滤波器内部含有一份受控对象的开环仿真副本，模型失配会打破估计误差与控制输入之间的解耦**，迫使现代控制进一步走向回路传递恢复（LTR）与 $H_\infty/\mu$ 鲁棒综合（[第 16.7 节](#sec-lqr-hinf)、[第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf)）。

<a id="sec-lqr-separation"></a>
## 标准 Kalman 滤波、分离原理与估计—控制对偶
在实际工程（尤其是本卷第五部的状态空间预测控制与移动时域估计）中，系统状态 $\mathbf x$ 很少能全部直接无噪测出，控制器只能在每一拍拿到受噪声污染的输出量测 $\mathbf y$。本节在**完全自包含**的前提下，先后建立离散时间与连续时间标准线性高斯 **Kalman 滤波器**的完整递推方程与最优性简证，进而严格证明 LQG 分离原理与估计—控制对偶性。

<a id="sec-lqr-kalman-disc"></a>
### 离散时间标准线性高斯 Kalman 滤波（滤波形、一步预报形与最优性证明）
考虑含控制输入、过程扰动与量测噪声的离散时间线性时不变（时变情形只需给矩阵添下标 $k$，推导完全不变）随机系统：

$$
\mathbf x_{k+1}=\mathbf A\mathbf x_k+\mathbf B\mathbf u_k+\mathbf G\mathbf w_k,\qquad
  \mathbf y_k=\mathbf C\mathbf x_k+\mathbf v_k,\qquad k=0,1,2,\dots
$$

假设初始状态 $\mathbf x_0\sim\mathcal N(\bar{\mathbf x}_0,\boldsymbol\Sigma_{0\mid -1})$（$\boldsymbol\Sigma_{0\mid -1}\succeq\mathbf 0$），过程白噪声 $\{\mathbf w_k\}$ 与量测白噪声 $\{\mathbf v_k\}$ 为相互独立且与 $\mathbf x_0$ 独立的零均值高斯序列，协方差分别为 $\mathbb E[\mathbf w_k\mathbf w_j^\top]=\boldsymbol\Sigma_w\delta_{kj}$（$\boldsymbol\Sigma_w\succeq\mathbf 0$）、$\mathbb E[\mathbf v_k\mathbf v_j^\top]=\boldsymbol\Sigma_v\delta_{kj}$（$\boldsymbol\Sigma_v\succ\mathbf 0$ 严格正定）；历史控制序列 $\mathbf u_{0:k-1}$ 为因果已知的确定性（或基于历史量测 $\mathcal Y_{k-1}=\{\mathbf y_0,\dots,\mathbf y_{k-1}\}$ 生成的）输入。

记利用直到 $\mathbf y_j$ 为止的全部信息对 $\mathbf x_k$ 给出的线性无偏最小均方误差估计为 $\hat{\mathbf x}_{k\mid j}$，估计误差为 $\tilde{\mathbf x}_{k\mid j}:=\mathbf x_k-\hat{\mathbf x}_{k\mid j}$，对应的误差协方差矩阵为 $\boldsymbol\Sigma_{k\mid j}:=\mathbb E[\tilde{\mathbf x}_{k\mid j}\tilde{\mathbf x}_{k\mid j}^\top]$。

<a id="thm-lqr-kalman-disc"></a>

> [!WARNING]
> **定理 16.9：离散时间标准 Kalman 滤波递推与最优性定理，Kalman 1960 [Kalman, 1960]**
>
> 从先验初值 $\hat{\mathbf x}_{0\mid -1}=\bar{\mathbf x}_0$ 与 $\boldsymbol\Sigma_{0\mid -1}$ 出发，每一采样拍 $k=0,1,\dots$ 的最优状态估计（同时也是高斯后验条件均值 $\hat{\mathbf x}_{k\mid k}=\mathbb E[\mathbf x_k\mid\mathcal Y_k]$ 与最大后验估计）由如下**两半步滤波形式**唯一给出：
>
> 1.  **测量更新步（滤波步，融合当拍新量测 $\mathbf y_k$）**：计算新息协方差 $\mathbf S_k=\mathbf C\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top+\boldsymbol\Sigma_v\succ\mathbf 0$ 与**滤波 Kalman 增益** $\mathbf L_{f,k}$：
>
>
> <a id="eq-lqr-kf-filter"></a>
>
> $$
> \begin{aligned}
>       \mathbf L_{f,k}&=\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top\big(\mathbf C\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top+\boldsymbol\Sigma_v\big)^{-1},\\
>       \hat{\mathbf x}_{k\mid k}&=\hat{\mathbf x}_{k\mid k-1}+\mathbf L_{f,k}\big(\mathbf y_k-\mathbf C\hat{\mathbf x}_{k\mid k-1}\big),\\
>       \boldsymbol\Sigma_{k\mid k}&=(\mathbf I-\mathbf L_{f,k}\mathbf C)\boldsymbol\Sigma_{k\mid k-1}(\mathbf I-\mathbf L_{f,k}\mathbf C)^\top+\mathbf L_{f,k}\boldsymbol\Sigma_v\mathbf L_{f,k}^\top=(\mathbf I-\mathbf L_{f,k}\mathbf C)\boldsymbol\Sigma_{k\mid k-1}.
>     \end{aligned} \tag{16.18}
> $$
>
>
>     （注：第三式中间的对称平方和称为 **Joseph 稳定协方差更新式**，有限字长浮点计算中能有效防止减法舍入破坏对称正定性。）
>
> 2.  **时间更新步（预测步，沿模型推演至下一拍 $k+1$）**：
>
>
> <a id="eq-lqr-kf-time"></a>
>
> $$
> \hat{\mathbf x}_{k+1\mid k}=\mathbf A\hat{\mathbf x}_{k\mid k}+\mathbf B\mathbf u_k,\qquad
>     \boldsymbol\Sigma_{k+1\mid k}=\mathbf A\boldsymbol\Sigma_{k\mid k}\mathbf A^\top+\mathbf G\boldsymbol\Sigma_w\mathbf G^\top. \tag{16.19}
> $$
>
>
> 将上述两个半步首尾合并消去后验中间量 $(\hat{\mathbf x}_{k\mid k},\boldsymbol\Sigma_{k\mid k})$，即得到数字控制回路（当第 $k$ 拍控制必须在 $\mathbf y_k$ 到达前仅凭 $\mathcal Y_{k-1}$ 算出时）与移动时域估计到达代价直接使用的等价**一步预报器（one-step predictor）形式**：记预报增益 $\widetilde{\mathbf L}_k:=\mathbf A\mathbf L_{f,k}=\mathbf A\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top(\mathbf C\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top+\boldsymbol\Sigma_v)^{-1}$，有
>
>
> <a id="eq-lqr-kf-pred"></a>
>
> $$
> \begin{aligned}
>     \hat{\mathbf x}_{k+1\mid k}&=\mathbf A\hat{\mathbf x}_{k\mid k-1}+\mathbf B\mathbf u_k+\widetilde{\mathbf L}_k\big(\mathbf y_k-\mathbf C\hat{\mathbf x}_{k\mid k-1}\big),\\
>     \boldsymbol\Sigma_{k+1\mid k}&=\mathbf A\boldsymbol\Sigma_{k\mid k-1}\mathbf A^\top-\mathbf A\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top\big(\mathbf C\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top+\boldsymbol\Sigma_v\big)^{-1}\mathbf C\boldsymbol\Sigma_{k\mid k-1}\mathbf A^\top+\mathbf G\boldsymbol\Sigma_w\mathbf G^\top,
>   \end{aligned} \tag{16.20}
> $$
>
>
> 其中第二式正是与控制侧 DARE（[定理 16.3](#thm-lqr-dare-exist)）精确对偶的**离散滤波 Riccati 递推方程**！

> [!NOTE]
> **证明**
>
> 采用归纳法与矩阵配方法证明最优性。设在时刻 $k$ 测量更新前已有无偏先验估计 $\hat{\mathbf x}_{k\mid k-1}=\mathbb E[\mathbf x_k\mid\mathcal Y_{k-1}]$（初值 $k=0$ 时 $\hat{\mathbf x}_{0\mid -1}=\bar{\mathbf x}_0$ 显然成立），此时先验误差 $\tilde{\mathbf x}_{k\mid k-1}=\mathbf x_k-\hat{\mathbf x}_{k\mid k-1}$ 零均值、与历史量测 $\mathcal Y_{k-1}$ 正交（高斯下独立），且与当拍新量测噪声 $\mathbf v_k$ 独立。
>
> 考察任意以新息 $\boldsymbol\nu_k:=\mathbf y_k-\mathbf C\hat{\mathbf x}_{k\mid k-1}=\mathbf C\tilde{\mathbf x}_{k\mid k-1}+\mathbf v_k$ 驱动的线性无偏更新器 $\hat{\mathbf x}_k(\mathbf L)=\hat{\mathbf x}_{k\mid k-1}+\mathbf L\boldsymbol\nu_k$（由于 $\mathbb E[\boldsymbol\nu_k]=\mathbf 0$，对任意增益矩阵 $\mathbf L$ 均有无偏性 $\mathbb E[\mathbf x_k-\hat{\mathbf x}_k(\mathbf L)]=\mathbf 0$）。其后验误差为 $\tilde{\mathbf x}_k(\mathbf L)=(\mathbf I-\mathbf L\mathbf C)\tilde{\mathbf x}_{k\mid k-1}-\mathbf L\mathbf v_k$。利用 $\mathbb E[\tilde{\mathbf x}_{k\mid k-1}\mathbf v_k^\top]=\mathbf 0$ 展开后验误差协方差，即得对任意 $\mathbf L$ 成立的 Joseph 公式：
>
>
> $$
> \boldsymbol\Sigma_k(\mathbf L)=(\mathbf I-\mathbf L\mathbf C)\boldsymbol\Sigma_{k\mid k-1}(\mathbf I-\mathbf L\mathbf C)^\top+\mathbf L\boldsymbol\Sigma_v\mathbf L^\top
>   =\boldsymbol\Sigma_{k\mid k-1}-\mathbf L\mathbf C\boldsymbol\Sigma_{k\mid k-1}-\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top\mathbf L^\top+\mathbf L\mathbf S_k\mathbf L^\top,
> $$
>
>
> 其中 $\mathbf S_k=\mathbf C\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top+\boldsymbol\Sigma_v\succ\mathbf 0$。现在对矩阵 $\mathbf L$ **直接配方**（代入 $\mathbf L_{f,k}=\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top\mathbf S_k^{-1}$，即 $\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top=\mathbf L_{f,k}\mathbf S_k$）：
>
>
> $$
> \boldsymbol\Sigma_k(\mathbf L)=\big(\mathbf L-\mathbf L_{f,k}\big)\mathbf S_k\big(\mathbf L-\mathbf L_{f,k}\big)^\top+\boldsymbol\Sigma_{k\mid k-1}-\mathbf L_{f,k}\mathbf S_k\mathbf L_{f,k}^\top!
> $$
>
>
> 因 $\mathbf S_k\succ\mathbf 0$，第一项二次型对一切 $\mathbf L\ne\mathbf L_{f,k}$ 均为非零半正定阵！故 $\mathbf L=\mathbf L_{f,k}$ 在半正定 Loewner 偏序下**全局唯一极小化协方差矩阵 $\boldsymbol\Sigma_k(\mathbf L)$**（从而对任意对称正定权阵 $\mathbf W\succ\mathbf 0$ 同时极小化加权均方误差 $\mathbb E[\|\tilde{\mathbf x}_k\|_{\mathbf W}^2]=\operatorname{tr}(\mathbf W\boldsymbol\Sigma_k(\mathbf L))$），最小协方差即为 $\boldsymbol\Sigma_{k\mid k}=\boldsymbol\Sigma_{k\mid k-1}-\mathbf L_{f,k}\mathbf C\boldsymbol\Sigma_{k\mid k-1}=(\mathbf I-\mathbf L_{f,k}\mathbf C)\boldsymbol\Sigma_{k\mid k-1}$。进一步验证正交性：$\mathbb E[\tilde{\mathbf x}_{k\mid k}\boldsymbol\nu_k^\top]=(\mathbf I-\mathbf L_{f,k}\mathbf C)\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top-\mathbf L_{f,k}\boldsymbol\Sigma_v=\boldsymbol\Sigma_{k\mid k-1}\mathbf C^\top-\mathbf L_{f,k}\mathbf S_k=\mathbf 0$，故 $\tilde{\mathbf x}_{k\mid k}$ 与全部观测 $\mathcal Y_k=(\mathcal Y_{k-1},\boldsymbol\nu_k)$ 不相关；由联合高斯分布的不相关等价于独立（[《数学基础》第 4 章](../数学基础/04_概率论与贝叶斯推断.md)），立得 $\hat{\mathbf x}_{k\mid k}=\mathbb E[\mathbf x_k\mid\mathcal Y_k]$。最后将 $\mathbf x_{k+1}=\mathbf A\mathbf x_k+\mathbf B\mathbf u_k+\mathbf G\mathbf w_k$ 对 $\mathcal Y_k$ 取条件期望（因 $\mathbf u_k$ 已知、$\mathbf w_k$ 独立零均值），即得时间更新式 [式 (16.19)](#eq-lqr-kf-time)，归纳闭合！

<a id="sec-lqr-lqg-setup"></a>
### 连续时间 Kalman–Bucy 滤波器与协方差配方法证明
转向连续时间线性高斯系统（[第 16.6 节](#sec-lqr-separation) 的连续 LQG 被控对象）：

<a id="eq-lqr-lqg-plant"></a>

$$
\dot{\mathbf x}(t)=\mathbf A\mathbf x(t)+\mathbf B\mathbf u(t)+\mathbf G\mathbf w(t),\qquad \mathbf y(t)=\mathbf C\mathbf x(t)+\mathbf v(t), \tag{16.21}
$$

其中零均值高斯连续白噪声由**协方差谱强度矩阵**刻画：$\mathbb E[\mathbf w(t)\mathbf w(\tau)^\top]=\boldsymbol\Sigma_w\delta(t-\tau)$（$\boldsymbol\Sigma_w\succeq\mathbf 0$）、$\mathbb E[\mathbf v(t)\mathbf v(\tau)^\top]=\boldsymbol\Sigma_v\delta(t-\tau)$（$\boldsymbol\Sigma_v\succ\mathbf 0$），$\mathbb E[\mathbf w(t)\mathbf v(\tau)^\top]=\mathbf 0$（严格随机分析下等价于线性随机微分方程 $\mathrm d\mathbf x=(\mathbf A\mathbf x+\mathbf B\mathbf u)\,\mathrm dt+\mathbf G\,\mathrm d\mathbf W_t$、累积量测过程 $\mathrm d\mathbf z_t=\mathbf y(t)\,\mathrm dt=\mathbf C\mathbf x\,\mathrm dt+\mathrm d\mathbf V_t$，其中 $\mathbb E[\mathrm d\mathbf W_t\mathrm d\mathbf W_t^\top]=\boldsymbol\Sigma_w\,\mathrm dt$、$\mathbb E[\mathrm d\mathbf V_t\mathrm d\mathbf V_t^\top]=\boldsymbol\Sigma_v\,\mathrm dt$；正文中标准情形常简记 $\mathbf G=\mathbf I$，保留一般通道矩阵 $\mathbf G$ 只需将 $\boldsymbol\Sigma_w$ 读作 $\mathbf G\boldsymbol\Sigma_w\mathbf G^\top$）。

我们可以从两条路径瞬间得到连续时间 **Kalman–Bucy 滤波器**（Kalman & Bucy 1961 [Kalman et al., 1961]）：

1.  **由离散步长极限 $\Delta t\downarrow 0$ 过渡**：在小采样周期 $\Delta t$ 下离散化 [式 (16.21)](#eq-lqr-lqg-plant)，有 $\mathbf A_d=\mathbf I+\mathbf A\Delta t+o(\Delta t)$、离散过程噪声协方差 $\boldsymbol\Sigma_{w,d}=\boldsymbol\Sigma_w\Delta t+o(\Delta t)$，而短窗口平均量测 $\mathbf y_k=\frac{1}{\Delta t}\int_{t_k}^{t_k+\Delta t}\mathbf y(s)\,\mathrm ds$ 的离散量测噪声协方差按反比缩放为 **$\boldsymbol\Sigma_{v,d}=\boldsymbol\Sigma_v/\Delta t$**！将其代入离散预报增益 [式 (16.20)](#eq-lqr-kf-pred)：$\widetilde{\mathbf L}_k=(\mathbf I+\mathbf A\Delta t)\boldsymbol\Sigma_k\mathbf C^\top(\mathbf C\boldsymbol\Sigma_k\mathbf C^\top+\boldsymbol\Sigma_v/\Delta t)^{-1}=\boldsymbol\Sigma_k\mathbf C^\top\boldsymbol\Sigma_v^{-1}\Delta t+o(\Delta t)$。把 $\hat{\mathbf x}_{k+1}-\hat{\mathbf x}_k$ 与 $\boldsymbol\Sigma_{k+1}-\boldsymbol\Sigma_k$ 同除以 $\Delta t$ 并令 $\Delta t\downarrow 0$，逆矩阵 $(\mathbf C\boldsymbol\Sigma\mathbf C^\top\Delta t+\boldsymbol\Sigma_v)^{-1}$ 干净地退化为常矩阵逆 $\boldsymbol\Sigma_v^{-1}$！

2.  **直接在连续协方差微分方程上配方**：考察一般无偏线性滤波观测器 $\dot{\hat{\mathbf x}}=\mathbf A\hat{\mathbf x}+\mathbf B\mathbf u+\mathbf L(t)(\mathbf y-\mathbf C\hat{\mathbf x})$（$\hat{\mathbf x}(0)=\bar{\mathbf x}_0$）。估计误差 $\tilde{\mathbf x}=\mathbf x-\hat{\mathbf x}$ 服从线性随机微分方程 $\mathrm d\tilde{\mathbf x}=(\mathbf A-\mathbf L\mathbf C)\tilde{\mathbf x}\,\mathrm dt+\mathbf G\,\mathrm d\mathbf W_t-\mathbf L\,\mathrm d\mathbf V_t$。由 Itô 乘积法则计算误差协方差 $\boldsymbol\Sigma(t):=\mathbb E[\tilde{\mathbf x}(t)\tilde{\mathbf x}(t)^\top]$ 的时间导数并关于 $\mathbf L$ 配方（记 $\mathbf L^\star(t):=\boldsymbol\Sigma(t)\mathbf C^\top\boldsymbol\Sigma_v^{-1}$）：

    $$
    \begin{aligned}
    \dot{\boldsymbol\Sigma}&=(\mathbf A-\mathbf L\mathbf C)\boldsymbol\Sigma+\boldsymbol\Sigma(\mathbf A-\mathbf L\mathbf C)^\top+\mathbf G\boldsymbol\Sigma_w\mathbf G^\top+\mathbf L\boldsymbol\Sigma_v\mathbf L^\top \\
    &=\mathbf A\boldsymbol\Sigma+\boldsymbol\Sigma\mathbf A^\top-\boldsymbol\Sigma\mathbf C^\top\boldsymbol\Sigma_v^{-1}\mathbf C\boldsymbol\Sigma+\mathbf G\boldsymbol\Sigma_w\mathbf G^\top+\big(\mathbf L-\mathbf L^\star\big)\boldsymbol\Sigma_v\big(\mathbf L-\mathbf L^\star\big)^\top.
    \end{aligned}
    $$

    由于 $\boldsymbol\Sigma_v\succ\mathbf 0$，在每一时刻选择 $\mathbf L(t)=\mathbf L^\star(t)$ 都使协方差变化率 $\dot{\boldsymbol\Sigma}$ 减少一个半正定项，由微分 Riccati 比较引理知它在任意时刻 $t\ge 0$ 全局极小化误差协方差矩阵 $\boldsymbol\Sigma(t)$！

综上，连续时间最优状态估计 $\hat{\mathbf x}(t)=\mathbb E[\mathbf x(t)\mid\mathcal Y_t]$（以下无歧义时在 $\mathbf G=\mathbf I$ 标准口径下简写）由 **Kalman–Bucy 滤波方程与正向滤波 Riccati 微分方程**给出：

<a id="eq-lqr-kbf"></a>

$$
\dot{\hat{\mathbf x}}=\mathbf A\hat{\mathbf x}+\mathbf B\mathbf u+\mathbf L(\mathbf y-\mathbf C\hat{\mathbf x}),\qquad
  \dot{\boldsymbol\Sigma}=\mathbf A\boldsymbol\Sigma+\boldsymbol\Sigma\mathbf A^\top-\boldsymbol\Sigma\mathbf C^\top\boldsymbol\Sigma_v^{-1}\mathbf C\boldsymbol\Sigma+\boldsymbol\Sigma_w,\qquad \mathbf L(t)=\boldsymbol\Sigma(t)\mathbf C^\top\boldsymbol\Sigma_v^{-1}, \tag{16.22}
$$

初值为 $\hat{\mathbf x}(0)=\bar{\mathbf x}_0,\ \boldsymbol\Sigma(0)=\boldsymbol\Sigma_0$。注意方向差异：控制侧 RDE 从终点 $t=T$ **倒向**积分，而滤波侧 [式 (16.22)](#eq-lqr-kbf) 从起点 $t=0$ **正向**积分！

<a id="sec-lqr-sep-proof"></a>
### LQG 分离原理的严格证明（有限时域期望代价与无限时域平均代价率）
在持续白噪声激励下，状态在原点附近不断随机起伏，无限时域直接积分 $\mathbb E\int_0^\infty(\mathbf x^\top\mathbf Q\mathbf x+\mathbf u^\top\mathbf R\mathbf u)\,\mathrm dt=+\infty$ 发散。因此标准 LQG 问题的精确性能指标在**有限时域 $[0,T]$** 上取总期望代价 $J_T=\tfrac12\mathbb E[\mathbf x(T)^\top\mathbf Q_f\mathbf x(T)+\int_0^T(\mathbf x^\top\mathbf Q\mathbf x+\mathbf u^\top\mathbf R\mathbf u)\,\mathrm dt]$，而在**无限时域稳态**下则取良定的**长期时间平均代价率**：

$$
J_{\mathrm{avg}}=\lim_{T\to\infty}\frac{1}{2T}\,\mathbb E\!\left[\int_0^T\big(\mathbf x(t)^\top\mathbf Q\mathbf x(t)+\mathbf u(t)^\top\mathbf R\mathbf u(t)\big)\,\mathrm dt\right].
$$

<a id="thm-lqr-separation"></a>

> [!WARNING]
> **定理 16.10：LQG 分离原理 / 确定性等价定理 [Wonham, 1968; Kwakernaak et al., 1972; Anderson et al., 2007]**
>
> 在线性动力学、高斯白噪声、二次型性能指标且控制输入仅允许依赖因果历史观测 $\mathcal Y_t$ 的 LQG 问题中：
>
> 1.  **有限时域 $[0,T]$ 最优控制器**精确分解为 Kalman–Bucy 滤波器 $\hat{\mathbf x}(t)$（[式 (16.22)](#eq-lqr-kbf)）级联确定性全状态 LQR 增益 $\mathbf u^\ast(t)=-\mathbf K(t)\hat{\mathbf x}(t)$（其中 $\mathbf K(t)=\mathbf R^{-1}\mathbf B^\top\mathbf P(t)$，$\mathbf P(t)$ 解控制 RDE [式 (13.36)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-rde)）；
>
> 2.  **无限时域稳态最优控制器**（设 $(\mathbf A,\mathbf B)$ 可镇定、$(\mathbf Q^{1/2},\mathbf A)$ 可检测，且 $(\mathbf C,\mathbf A)$ 可检测、$(\mathbf A,\boldsymbol\Sigma_w^{1/2})$ 可镇定）精确分解为稳态 Kalman–Bucy 滤波器（增益 $\mathbf L^\star=\boldsymbol\Sigma^\star\mathbf C^\top\boldsymbol\Sigma_v^{-1}$）级联稳态 LQR 负反馈 $\mathbf u^\ast(t)=-\mathbf K^\star\hat{\mathbf x}(t)$（增益 $\mathbf K^\star=\mathbf R^{-1}\mathbf B^\top\mathbf P^\star$），最小平均代价率为 $J_{\mathrm{avg}}^\star=\tfrac12\operatorname{tr}(\mathbf Q\boldsymbol\Sigma^\star)+\tfrac12\operatorname{tr}(\mathbf P^\star\mathbf L^\star\boldsymbol\Sigma_v\mathbf L^{\star\top})=\tfrac12\operatorname{tr}(\mathbf P^\star\boldsymbol\Sigma_w)+\tfrac12\operatorname{tr}(\mathbf K^{\star\top}\mathbf R\mathbf K^\star\boldsymbol\Sigma^\star)$。
>
> （离散时间 LQG 同理成立：当 $\mathbf u_k$ 可用 $\mathcal Y_k$ 时取 $-\mathbf K_k\hat{\mathbf x}_{k\mid k}$，当 $\mathbf u_k$ 仅可用 $\mathcal Y_{k-1}$ 时取一步预报 $-\mathbf K_k\hat{\mathbf x}_{k\mid k-1}$。）

> [!NOTE]
> **证明**
>
> 以有限时域 $[0,T]$ 展示严密的五步正交配方法（除以 $T$ 令 $T\to\infty$ 即得稳态平均率结论）：
>
> **第一步（条件期望正交分解）**：将真实状态拆分为 $\mathbf x(t)=\hat{\mathbf x}(t)+\tilde{\mathbf x}(t)$，其中 $\hat{\mathbf x}(t)=\mathbb E[\mathbf x(t)\mid\mathcal Y_t]$ 是 $\mathcal Y_t$-可测随机向量。由条件期望的正交投影性质，对任意 $\mathcal Y_t$-可测向量 $\boldsymbol\zeta(t)$（特别是 $\hat{\mathbf x}(t)$ 本身）恒有 $\mathbb E[\tilde{\mathbf x}(t)^\top\boldsymbol\zeta(t)]=\mathbb E\big[\mathbb E[\tilde{\mathbf x}(t)^\top\mid\mathcal Y_t]\boldsymbol\zeta(t)\big]=0$。
>
> **第二步（状态二次代价无交叉拆分）**：对状态惩罚项展开期望，交叉项因 $\tilde{\mathbf x}(t)\perp\hat{\mathbf x}(t)$ 精确归零：
>
>
> <a id="eq-lqr-cost-split"></a>
>
> $$
> \mathbb E\big[\mathbf x(t)^\top\mathbf Q\mathbf x(t)\big]=\mathbb E\big[(\hat{\mathbf x}+\tilde{\mathbf x})^\top\mathbf Q(\hat{\mathbf x}+\tilde{\mathbf x})\big]=\mathbb E\big[\hat{\mathbf x}(t)^\top\mathbf Q\hat{\mathbf x}(t)\big]+\operatorname{tr}\!\big(\mathbf Q\boldsymbol\Sigma(t)\big)+2\underbrace{\mathbb E\big[\hat{\mathbf x}(t)^\top\mathbf Q\tilde{\mathbf x}(t)\big]}_{=\,0}. \tag{16.23}
> $$
>
>
> 终端项同理拆为 $\mathbb E[\hat{\mathbf x}(T)^\top\mathbf Q_f\hat{\mathbf x}(T)]+\operatorname{tr}(\mathbf Q_f\boldsymbol\Sigma(T))$。
>
> **第三步（估计误差协方差与控制策略完全无关——无双效性）**：观察滤波 Riccati 方程 [式 (16.22)](#eq-lqr-kbf)（以及真实状态减估计状态的误差方程 $\mathrm d\tilde{\mathbf x}=(\mathbf A-\mathbf L\mathbf C)\tilde{\mathbf x}\,\mathrm dt+\mathrm d\mathbf W_t-\mathbf L\,\mathrm d\mathbf V_t$）：确定性已知输入 $\mathbf B\mathbf u(t)$ 在相减时**百分之百抵消**！因此不论选用什么因果控制策略 $\mathbf u(\cdot)$，误差协方差轨迹 $\boldsymbol\Sigma(t)$ 都丝毫不变，$\operatorname{tr}(\mathbf Q\boldsymbol\Sigma(t))$ 与 $\operatorname{tr}(\mathbf Q_f\boldsymbol\Sigma(T))$ 纯属与控制无关的固定常数！
>
> **第四步（沿滤波状态随机微分方程作 Itô 二次型配方）**：由创新过程定理，累积新息 $\mathrm d\boldsymbol\nu_t:=\mathrm d\mathbf z_t-\mathbf C\hat{\mathbf x}(t)\,\mathrm dt$ 是适应于观测流 $\mathcal Y_t$、强度等于 $\boldsymbol\Sigma_v\,\mathrm dt$ 的标准布朗鞅增量，因此估计状态自身满足完全可观测的随机微分方程 $\mathrm d\hat{\mathbf x}=(\mathbf A\hat{\mathbf x}+\mathbf B\mathbf u)\,\mathrm dt+\mathbf L(t)\,\mathrm d\boldsymbol\nu_t$。对光滑二次型 $\tfrac12\hat{\mathbf x}(t)^\top\mathbf P(t)\hat{\mathbf x}(t)$ 应用 Itô 公式，代入控制 RDE [式 (13.36)](13_最优控制导论：问题提法、变分法与正则方程.md#eq-oc-rde) 从 $0$ 到 $T$ 积分取期望（鞅随机积分期望为零），把剩余代价一举配成完全平方：
>
>
> $$
> J_T(\mathbf u)=\frac12\bar{\mathbf x}_0^\top\mathbf P(0)\bar{\mathbf x}_0+\frac12\operatorname{tr}\!\big(\mathbf Q_f\boldsymbol\Sigma(T)\big)+\frac12\int_0^T\operatorname{tr}\!\Big(\mathbf Q\boldsymbol\Sigma(t)+\mathbf P(t)\mathbf L(t)\boldsymbol\Sigma_v\mathbf L(t)^\top\Big)\,\mathrm dt+\frac12\mathbb E\!\left[\int_0^T\big\|\mathbf u(t)+\mathbf K(t)\hat{\mathbf x}(t)\big\|_{\mathbf R}^2\,\mathrm dt\right]!
> $$
>
>
> **第五步（读取全局唯一最优控制）**：上式前三项完全不依赖控制策略 $\mathbf u(\cdot)$，唯有最后一项依赖 $\mathbf u$ 且因 $\mathbf R\succ\mathbf 0$ 恒非负；又因 $\hat{\mathbf x}(t)$ 本身就是仅依赖历史量测 $\mathcal Y_t$ 的因果信号，取 $\mathbf u^\ast(t)=-\mathbf K(t)\hat{\mathbf x}(t)$ 合法可行且使该平方积分精确归零，故全局唯一最优！

第三步揭示的“控制输入不影响状态估计误差（absence of dual effect）”是在非线性与受限控制中理解分离原理何时破裂的总抓手（四类失效机制汇总见 [表 16.2](#tab-lqr-sep-fail)）：一旦动力学含状态—输入交叉非线性，不同的控制动作会把系统带往雅可比可观性截然不同的区域，最优控制器就必须在“压低当前代价（利用）”与“故意施加探测激励以缩窄不确定度（探索 / dual control）”之间做折中。在工程实践中，EKF 配 LQR 或约束预测控制（[第 25 章](25_约束预测控制与在线二次规划.md)、[第 29 章](29_移动时域估计与输出反馈预测控制.md)，以及《机器人学基础》下卷的全身力矩控制）只是在小偏差邻域内有效的**确定性等价近似**。

<a id="tab-lqr-sep-fail"></a>

*表 16.2：LQG 分离原理的四类结构前提及违背时的失效机制*

| 被破坏的假设 | 破坏正交配方法与确定性等价的具体机制 |
|:---|:---|
| 非线性状态或量测方程 | 线性化雅可比依赖轨迹位置，控制输入改变未来可观性（产生探索双效性），且 $\mathbb E[\tilde{\mathbf x}\hat{\mathbf x}^\top]\ne\mathbf 0$。 |
| 非高斯重尾或多峰噪声 | 后验分布无法由均值与协方差有限维充分统计量刻画，线性滤波器不再达到条件均值 $\mathbb E[\mathbf x\mid\mathcal Y_t]$。 |
| 非二次型性能指标 | 高阶矩或非对称损失展开出现 $\hat{\mathbf x}$ 与 $\tilde{\mathbf x}$ 的高阶耦合项，最优控制显式依赖当前不确定度协方差 $\boldsymbol\Sigma(t)$。 |
| 输入饱和或状态硬约束 | 最优反馈变为分段非线性映射，估计误差分布宽度决定触发约束越界的概率（须用随机/管道 MPC 处理）。 |

<a id="sec-lqr-duality"></a>
### 控制与滤波的严格数学对偶
并列审视控制 CARE [式 (16.11)](#eq-lqr-care) 与滤波稳态方程 $\mathbf A\boldsymbol\Sigma+\boldsymbol\Sigma\mathbf A^\top-\boldsymbol\Sigma\mathbf C^\top\boldsymbol\Sigma_v^{-1}\mathbf C\boldsymbol\Sigma+\boldsymbol\Sigma_w=\mathbf 0$，两套理论在矩阵转置字典下完美镜像对称（见 [表 16.3](#tab-lqr-duality)）。

<a id="tab-lqr-duality"></a>

*表 16.3：线性二次最优控制（LQR）与线性高斯最优滤波（Kalman）的对偶字典*

| 最优控制侧（后向时间递推） | 最优估计侧（前向时间递推） |
|:---|:---|
| 状态矩阵 $\mathbf A$ | 转置矩阵 $\mathbf A^\top$ |
| 控制输入矩阵 $\mathbf B$ | 量测矩阵转置 $\mathbf C^\top$ |
| 状态代价权重 $\mathbf Q\succeq\mathbf 0$ | 过程噪声协方差/强度 $\mathbf G\boldsymbol\Sigma_w\mathbf G^\top\succeq\mathbf 0$ |
| 控制代价权重 $\mathbf R\succ\mathbf 0$ | 量测噪声协方差/强度 $\boldsymbol\Sigma_v\succ\mathbf 0$ |
| 值函数核矩阵 $\mathbf P^\star$ | 稳态先验/滤波误差协方差 $\boldsymbol\Sigma^\star$ |
| 状态反馈增益 $\mathbf K^\star=\mathbf R^{-1}\mathbf B^\top\mathbf P^\star$ | 滤波增益转置 $(\mathbf L^\star)^\top=\boldsymbol\Sigma_v^{-1}\mathbf C\boldsymbol\Sigma^\star$ |
| $(\mathbf A,\mathbf B)$ 可镇定、$(\mathbf Q^{1/2},\mathbf A)$ 可检测 | $(\mathbf C,\mathbf A)$ 可检测、$(\mathbf A,\mathbf G\boldsymbol\Sigma_w^{1/2})$ 可镇定 |

<a id="prop-lqr-duality"></a>

> [!NOTE]
> **命题 16.2：滤波 Riccati 与对偶系统控制 Riccati 的恒等性**
>
> 在控制 CARE [式 (16.11)](#eq-lqr-care)（或离散 DARE [定理 16.3](#thm-lqr-dare-exist)）中施行参数代换 $(\mathbf A,\mathbf B,\mathbf Q,\mathbf R)\mapsto(\mathbf A^\top,\mathbf C^\top,\mathbf G\boldsymbol\Sigma_w\mathbf G^\top,\boldsymbol\Sigma_v)$，所得代数方程与稳态 Kalman–Bucy（或离散一步预报）误差协方差方程**逐项恒等**，且控制侧的可镇定/可检测良定前提通过转置对偶原理（[第 10 章](10_能控性与能观性.md)）精确映射为滤波侧的“$(\mathbf C,\mathbf A)$ 可检测且 $(\mathbf A,\mathbf G\boldsymbol\Sigma_w^{1/2})$ 可镇定”，从而保证稳态误差协方差 $\boldsymbol\Sigma^\star\succeq\mathbf 0$ 唯一存在且估计误差闭环矩阵 $\mathbf A-\mathbf L^\star\mathbf C$ 严格渐近稳定！

<a id="sec-lqr-levine-athans"></a>
### 静态输出反馈次优控制：Levine–Athans 耦合必要条件
分离原理证明：若允许控制器内部运行一个 $n$ 维动态观测器（LQG），部分观测最优控制可解耦为两道独立的 Riccati 方程。然而在高频嵌入式关节伺服、微型飞行器内环阻尼增稳或固定结构 PID 综合中，算力延迟或结构约束往往要求**不引入动态观测器状态**，直接将传感器量测 $\mathbf y=\mathbf C\mathbf x\in\mathbb R^p$（设 $\operatorname{rank}\mathbf C=p<n$）做静态线性负反馈：

<a id="eq-lqr-sof-law"></a>

$$
\mathbf u(t)=-\mathbf K_y\mathbf y(t)=-\mathbf K_y\mathbf C\mathbf x(t)\qquad\Longrightarrow\qquad
  \dot{\mathbf x}(t)=\big(\mathbf A-\mathbf B\mathbf K_y\mathbf C\big)\mathbf x(t)=:\mathbf A_{\mathrm{cl}}(\mathbf K_y)\mathbf x(t). \tag{16.24}
$$

假设可镇定静态输出反馈增益集 $\mathcal S_y:=\{\mathbf K_y\in\mathbb R^{m\times p}:\mathbf A_{\mathrm{cl}}(\mathbf K_y)\text{ 为 Hurwitz 矩阵}\}$ 非空。对任意给定 $\mathbf K_y\in\mathcal S_y$ 与确定性初态 $\mathbf x(0)=\mathbf x_0$，无穷时域二次代价为 $J(\mathbf x_0;\mathbf K_y)=\tfrac12\int_0^\infty\mathbf x^\top(\mathbf Q+\mathbf C^\top\mathbf K_y^\top\mathbf R\mathbf K_y\mathbf C)\mathbf x\,\mathrm dt=\tfrac12\mathbf x_0^\top\mathbf P\mathbf x_0$，其中 $\mathbf P=\mathbf P^\top\succeq\mathbf 0$ 唯一满足闭环 Lyapunov 方程 $\mathbf A_{\mathrm{cl}}^\top\mathbf P+\mathbf P\mathbf A_{\mathrm{cl}}+\mathbf Q+\mathbf C^\top\mathbf K_y^\top\mathbf R\mathbf K_y\mathbf C=\mathbf 0$。

这里立即浮现出与全状态 LQR 的第一道分水岭：当反馈矩阵被限制在子空间 $\{\mathbf K=\mathbf K_y\mathbf C\}$ 内时，一般不存在单个 $\mathbf K_y$ 能在矩阵半正定偏序下对**所有**初态方向同时极小化 $\mathbf x_0^\top\mathbf P\mathbf x_0$！为此，Levine 与 Athans（1970） [Lewis et al., 2012] 将初态 $\mathbf x_0$ 建模为满足二阶矩正定 $\mathbf X_0:=\mathbb E[\mathbf x_0\mathbf x_0^\top]\succ\mathbf 0$（无先验偏好时常取球对称 $\mathbf X_0=\mathbf I_n$）的随机向量，转而极小化期望性能指标：

<a id="eq-lqr-sof-obj"></a>

$$
\min_{\mathbf K_y\in\mathcal S_y}\;\bar J(\mathbf K_y):=\mathbb E\big[J(\mathbf x_0;\mathbf K_y)\big]=\frac12\operatorname{tr}\!\big(\mathbf P\mathbf X_0\big). \tag{16.25}
$$

<a id="thm-lqr-levine-athans"></a>

> [!WARNING]
> **定理 16.11：Levine–Athans 静态输出反馈一阶必要条件 [Lewis et al., 2012]**
>
> 设 $\mathbf R\succ\mathbf 0,\ \mathbf Q\succeq\mathbf 0,\ \mathbf X_0\succ\mathbf 0$ 且 $\operatorname{rank}\mathbf C=p$。引入对称 Lagrange 乘子矩阵 $\tfrac12\mathbf S=\tfrac12\mathbf S^\top\in\mathbb R^{n\times n}$ 构造矩阵拉格朗日函数：
>
>
> <a id="eq-lqr-sof-lagrangian"></a>
>
> $$
> \mathcal L(\mathbf K_y,\mathbf P,\mathbf S):=\frac12\operatorname{tr}\!\big(\mathbf P\mathbf X_0\big)
>   +\frac12\operatorname{tr}\!\Big[\big(\mathbf A_{\mathrm{cl}}^\top\mathbf P+\mathbf P\mathbf A_{\mathrm{cl}}+\mathbf Q+\mathbf C^\top\mathbf K_y^\top\mathbf R\mathbf K_y\mathbf C\big)\mathbf S\Big]. \tag{16.26}
> $$
>
>
> 在开集 $\mathcal S_y$ 上，期望代价的精确矩阵梯度为 $\dfrac{\partial\bar J}{\partial\mathbf K_y}=\mathbf R\mathbf K_y\mathbf C\mathbf S\mathbf C^\top-\mathbf B^\top\mathbf P\mathbf S\mathbf C^\top$；若 $\mathbf K_y^\star\in\mathcal S_y$ 为局部极小解，则 $(\mathbf K_y^\star,\mathbf P,\mathbf S)$（记 $\mathbf A_{\mathrm{cl}}=\mathbf A-\mathbf B\mathbf K_y^\star\mathbf C$）必同时满足如下三条耦合代数方程：
>
>
> <a id="eq-lqr-la-p"></a>
> <a id="eq-lqr-la-s"></a>
> <a id="eq-lqr-la-k"></a>
>
> $$
> \begin{align*}
> \mathbf 0&=\mathbf A_{\mathrm{cl}}^\top\mathbf P+\mathbf P\mathbf A_{\mathrm{cl}}+\mathbf Q+\mathbf C^\top\mathbf K_y^{\star\top}\mathbf R\mathbf K_y^\star\mathbf C, \tag{16.27} \\
> \mathbf 0&=\mathbf A_{\mathrm{cl}}\mathbf S+\mathbf S\mathbf A_{\mathrm{cl}}^\top+\mathbf X_0, \tag{16.28} \\
> \mathbf K_y^\star&=\mathbf R^{-1}\mathbf B^\top\mathbf P\mathbf S\mathbf C^\top\big(\mathbf C\mathbf S\mathbf C^\top\big)^{-1}. \tag{16.29}
> \end{align*}
> $$
>

> [!NOTE]
> **证明**
>
> 对 $\mathcal L(\mathbf K_y,\mathbf P,\mathbf S)$ 关于乘子 $\mathbf S$ 求驻点 $\partial\mathcal L/\partial\mathbf S=\mathbf 0$ 还原闭环代价 Lyapunov 方程 [式 (16.27)](#eq-lqr-la-p)；利用迹的循环置换性质 $\operatorname{tr}[(\mathbf A_{\mathrm{cl}}^\top\mathbf P+\mathbf P\mathbf A_{\mathrm{cl}})\mathbf S]=\operatorname{tr}[\mathbf P(\mathbf A_{\mathrm{cl}}\mathbf S+\mathbf S\mathbf A_{\mathrm{cl}}^\top)]$，对 $\mathbf P$ 求一阶变分令为零即得状态二阶矩积分 Lyapunov 方程 [式 (16.28)](#eq-lqr-la-s)。因 $\mathbf A_{\mathrm{cl}}$ Hurwitz 且 $\mathbf X_0\succ\mathbf 0$，其唯一解 $\mathbf S=\int_0^\infty\mathrm e^{\mathbf A_{\mathrm{cl}}t}\mathbf X_0\mathrm e^{\mathbf A_{\mathrm{cl}}^\top t}\,\mathrm dt=\mathbb E\int_0^\infty\mathbf x(t)\mathbf x(t)^\top\,\mathrm dt\succ\mathbf 0$ 严格正定，结合 $\operatorname{rank}\mathbf C=p$ 知 $\mathbf C\mathbf S\mathbf C^\top\succ\mathbf 0$ 必可逆。最后固定 $(\mathbf P,\mathbf S)$ 对 $\mathbf K_y$ 施加微扰 $\Delta\mathbf K_y$（注意 $\Delta\mathbf A_{\mathrm{cl}}=-\mathbf B\,\Delta\mathbf K_y\mathbf C$），利用 $\mathbf P,\mathbf S,\mathbf R$ 的对称性合并迹内同型转置项（两倍交叉项恰与前缀 $\tfrac12$ 约消）：
>
>
> $$
> \mathrm d\mathcal L[\Delta\mathbf K_y]
>   =\frac12\cdot 2\operatorname{tr}\!\Big[\Delta\mathbf K_y^\top\big(\mathbf R\mathbf K_y\mathbf C-\mathbf B^\top\mathbf P\big)\mathbf S\mathbf C^\top\Big]
>   =\operatorname{tr}\!\Big[\Delta\mathbf K_y^\top\big(\mathbf R\mathbf K_y\mathbf C\mathbf S\mathbf C^\top-\mathbf B^\top\mathbf P\mathbf S\mathbf C^\top\big)\Big].
> $$
>
>
> 这既严格给出了目标梯度 $\partial\bar J/\partial\mathbf K_y=\mathbf R\mathbf K_y\mathbf C\mathbf S\mathbf C^\top-\mathbf B^\top\mathbf P\mathbf S\mathbf C^\top$，又由驻点条件 $\partial\bar J/\partial\mathbf K_y=\mathbf 0$ 右乘 $(\mathbf C\mathbf S\mathbf C^\top)^{-1}$ 解出 [式 (16.29)](#eq-lqr-la-k)。

审视 [式 (16.27)](#eq-lqr-la-p)、[式 (16.28)](#eq-lqr-la-s)、[式 (16.29)](#eq-lqr-la-k) 可以看清静态输出反馈次优控制与全状态 LQR 的本质区别：当 $\mathbf C=\mathbf I_n$（全状态可测）时，$\mathbf S(\mathbf C\mathbf S\mathbf C^\top)^{-1}=\mathbf S\mathbf S^{-1}=\mathbf I_n$ 将乘子矩阵 $\mathbf S$ 彻底约去，[式 (16.29)](#eq-lqr-la-k)、[式 (16.27)](#eq-lqr-la-p) 退化回与初态分布无关的单一 CARE [式 (16.11)](#eq-lqr-care)；而一旦 $\operatorname{rank}\mathbf C<n$，右端斜投影因子 $\mathbf S\mathbf C^\top(\mathbf C\mathbf S\mathbf C^\top)^{-1}$ 无法消去，导致**最优静态增益 $\mathbf K_y^\star$ 显式依赖初态协方差 $\mathbf X_0$**，且稳定域 $\mathcal S_y$ 本身可能非凸甚至不连通（一般系统的静态输出反馈可镇定性判定属于代数难解问题），三条非线性耦合方程仅为一阶局部驻点条件、不保证存在全局唯一闭式解，工程中须结合阻尼不动点迭代（Moerder–Calise 算法）或带线搜索的拟牛顿法数值求解。

<a id="sec-lqr-hinf"></a>
## $H_2$ 迹恒等式与 $H_\infty$ 零和微分博弈 Riccati 引入
本节站在状态空间代数角度，架起从 $H_2$ 最优控制（LQR）通向 $H_\infty$ 鲁棒控制（频域范数、$\mu$-综合与输出反馈双 Riccati 定理详见本卷第四部 [第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf)）的桥梁。

<a id="sec-lqr-h2"></a>
### LQR 最优代价的精确 $H_2$ 范数迹恒等式
考虑外部扰动经通道矩阵 $\mathbf B_w\in\mathbb R^{n\times p}$ 进入闭环系统 $\dot{\mathbf x}=(\mathbf A-\mathbf B\mathbf K^\star)\mathbf x+\mathbf B_w\mathbf w=\mathbf A_{\mathrm{cl}}^\star\mathbf x+\mathbf B_w\mathbf w$，并定义分块评价输出向量 $\mathbf z(t):=\begin{psmallmatrix}\mathbf Q^{1/2}\mathbf x(t)\\-\mathbf R^{1/2}\mathbf K^\star\mathbf x(t)\end{psmallmatrix}$，使其瞬时欧氏范数平方恰好等于二次型阶段代价 $\|\mathbf z(t)\|_2^2=\mathbf x(t)^\top(\mathbf Q+\mathbf K^{\star\top}\mathbf R\mathbf K^\star)\mathbf x(t)$。从扰动 $\mathbf w$ 到评价输出 $\mathbf z$ 的闭环传递矩阵为 $\mathbf T_{zw}(s)=\begin{psmallmatrix}\mathbf Q^{1/2}\\-\mathbf R^{1/2}\mathbf K^\star\end{psmallmatrix}(s\mathbf I-\mathbf A_{\mathrm{cl}}^\star)^{-1}\mathbf B_w$。由 Parseval 频域—时域能量等距定理与闭环 Lyapunov 方程 [式 (16.13)](#eq-lqr-lyap-form)，传递矩阵的 **$H_2$ 范数平方**精确满足矩阵迹恒等式：

<a id="eq-lqr-h2"></a>

$$
\|\mathbf T_{zw}\|_2^2:=\frac{1}{2\pi}\int_{-\infty}^{+\infty}\operatorname{tr}\!\big(\mathbf T_{zw}(j\omega)^\ast\mathbf T_{zw}(j\omega)\big)\,\mathrm d\omega
  =\int_0^\infty\operatorname{tr}\!\Big(\mathbf B_w^\top\mathrm e^{(\mathbf A_{\mathrm{cl}}^\star)^\top t}\big(\mathbf Q+\mathbf K^{\star\top}\mathbf R\mathbf K^\star\big)\mathrm e^{\mathbf A_{\mathrm{cl}}^\star t}\mathbf B_w\Big)\,\mathrm dt
  =\operatorname{tr}\!\big(\mathbf B_w^\top\mathbf P^\star\mathbf B_w\big)! \tag{16.30}
$$

在多维状态空间（$n>1$）中，[式 (16.30)](#eq-lqr-h2) 给出两种必须严格区分维度的物理读法（切勿误写成各向同性的 $\|\mathbf T_{zw}\|_2^2\|\mathbf x_0\|_2^2$）：

1.  **特定初态冲激输入**：取单列冲激通道 $\mathbf B_w=\mathbf x_0\in\mathbb R^{n\times 1}$ 配标量冲激 $w(t)=\delta(t)$，则 $\operatorname{tr}(\mathbf x_0^\top\mathbf P^\star\mathbf x_0)=\mathbf x_0^\top\mathbf P^\star\mathbf x_0$，此时单个初态的最优代价精确等于 $J^\star(\mathbf x_0)=\tfrac12\mathbf x_0^\top\mathbf P^\star\mathbf x_0=\tfrac12\|\mathbf T_{zw}\|_2^2$；

2.  **各向同性随机初态或白噪声激励**：取全向单位通道 $\mathbf B_w=\mathbf I_n$，若初态零均值且协方差为单位阵 $\mathbb E[\mathbf x_0\mathbf x_0^\top]=\mathbf I_n$，则期望最优代价为 $\mathbb E[J^\star(\mathbf x_0)]=\tfrac12\operatorname{tr}(\mathbf P^\star)=\tfrac12\|\mathbf T_{zw}\|_2^2$。

由此可见，**LQR 本质上就是全状态反馈下的 $H_2$ 范数极小化控制器**。

<a id="sec-lqr-hinf-game"></a>
### 零和微分博弈与 $H_\infty$ 博弈型代数 Riccati 方程
当外部扰动 $\mathbf w(t)\in L^2[0,\infty)$（经 $\dot{\mathbf x}=\mathbf A\mathbf x+\mathbf B\mathbf u+\mathbf D\mathbf w$ 注入）不是统计平均意义下的白噪声，而是针对系统弱点挑选最不利频率攻击的对抗信号时，控制器要求对**一切**非零有限能量扰动都保证最坏能量增益受抑：$\int_0^\infty\|\mathbf z(t)\|_2^2\,\mathrm dt\le\gamma^2\int_0^\infty\|\mathbf w(t)\|_2^2\,\mathrm dt$（初态为零，$\gamma>0$ 为给定的扰动衰减上界，频域等价于 $\|\mathbf T_{zw}\|_\infty\le\gamma$）。这就把单人极小化问题升级为控制方 $\mathbf u$ 与对手扰动方 $\mathbf w$ 之间的**二人零和微分博弈**：

<a id="eq-lqr-hinf-game"></a>

$$
\min_{\mathbf u(\cdot)}\max_{\mathbf w(\cdot)}\,\frac12\int_0^\infty\Big(\mathbf x^\top\mathbf Q\mathbf x+\mathbf u^\top\mathbf R\mathbf u-\gamma^2\mathbf w^\top\mathbf w\Big)\,\mathrm dt. \tag{16.31}
$$

<a id="thm-lqr-game-are"></a>

> [!WARNING]
> **定理 16.12：状态反馈 $H_\infty$ 博弈型代数 Riccati 方程 [Zhou et al., 1996]**
>
> 代入二次型博弈值函数 $V(\mathbf x)=\tfrac12\mathbf x^\top\mathbf P\mathbf x$，静态 Hamilton–Jacobi–Isaacs（HJI）鞍点方程
>
>
> <a id="eq-lqr-isaacs"></a>
>
> $$
> 0=\min_{\mathbf u}\max_{\mathbf w}\left\{\frac12\mathbf x^\top\mathbf Q\mathbf x+\frac12\mathbf u^\top\mathbf R\mathbf u-\frac12\gamma^2\mathbf w^\top\mathbf w+\mathbf x^\top\mathbf P(\mathbf A\mathbf x+\mathbf B\mathbf u+\mathbf D\mathbf w)\right\} \tag{16.32}
> $$
>
>
> 存在唯一局部鞍点策略对 $\mathbf u^\star=-\mathbf R^{-1}\mathbf B^\top\mathbf P\mathbf x$（控制负反馈）与 $\mathbf w^\star=+\gamma^{-2}\mathbf D^\top\mathbf P\mathbf x$（最坏扰动正反馈！），回代消去 $\mathbf x$ 后，$\mathbf P=\mathbf P^\top\succeq\mathbf 0$ 满足**博弈型代数 Riccati 方程（Game ARE）**：
>
>
> <a id="eq-lqr-game-are"></a>
>
> $$
> \mathbf A^\top\mathbf P+\mathbf P\mathbf A+\mathbf P\big(\gamma^{-2}\mathbf D\mathbf D^\top-\mathbf B\mathbf R^{-1}\mathbf B^\top\big)\mathbf P+\mathbf Q=\mathbf0, \tag{16.33}
> $$
>
>
> 其稳定化解要求闭环在最坏扰动下依然渐近稳定，即 $\mathbf A+\big(\gamma^{-2}\mathbf D\mathbf D^\top-\mathbf B\mathbf R^{-1}\mathbf B^\top\big)\mathbf P$ 为 Hurwitz 矩阵。

[式 (16.33)](#eq-lqr-game-are) 完美展示了从 LQR 到 $H_\infty$ 的连续参数同伦：二次项括号内 $-\mathbf B\mathbf R^{-1}\mathbf B^\top\preceq\mathbf 0$ 是控制压低代价的负反馈能力，而 $+\gamma^{-2}\mathbf D\mathbf D^\top\succeq\mathbf 0$ 是最坏扰动抬高代价的破坏力。当放松鲁棒指标令 $\gamma\to+\infty$ 时，$\gamma^{-2}\mathbf D\mathbf D^\top\to\mathbf 0$，博弈 ARE **平滑退化回标准 LQR 的 CARE [式 (16.11)](#eq-lqr-care)**；反之，随着设计者不断收紧 $\gamma$，二次项不再保证定号，一旦 $\gamma$ 压低到越过物理极限 $\gamma^\star=\inf_{\mathbf K}\|\mathbf T_{zw}\|_\infty$，对应 $2n\times 2n$ Hamilton 矩阵的特征值就会撞上虚轴，半正定稳定化解彻底消失！

<a id="sec-lqr-ltr"></a>
### 回路传递恢复（LTR）：修补最小相位 LQG 裕度
回到 [第 16.5.3 节](#sec-lqr-doyle) 的工程痛点：若仍想沿用 LQG 架构，怎样把丢失的输入端稳定裕度找回来？Doyle 与 Stein 提出的**回路传递恢复**（Loop Transfer Recovery, LTR）给出了经典处方 [Anderson et al., 2007]：若被控对象 $(\mathbf A,\mathbf B,\mathbf C)$ 是**最小相位系统**（在闭右半平面无传输零点，且维数匹配或左可逆），我们在设计 Kalman–Bucy 滤波器时故意弃用真实物理过程噪声协方差 $\boldsymbol\Sigma_{w,0}$，改为沿控制输入通道 $\mathbf B$ 注入大强度虚拟噪声 **$\boldsymbol\Sigma_w(q)=\boldsymbol\Sigma_{w,0}+q\,\mathbf B\mathbf B^\top$**（$q\to+\infty$）。当 $q\to+\infty$ 时，LQG 在执行器输入端断开的环路传递函数渐近收敛于全状态反馈 LQR 的环路传递函数 $\mathbf K^\star(s\mathbf I-\mathbf A)^{-1}\mathbf B$，从而重新恢复回差裕度！当然天下没有白吃的午餐：调大虚拟 $q$ 会推高滤波增益 $\mathbf L$，把观测器带宽撑宽，从而将更多高频传感器量测噪声放大送入执行器；对含右半平面非最小相位零点的对象，LTR 则受 Bode 积分约束无法完全恢复，此时应采用 [第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf) 的 $H_\infty/\mu$ 输出反馈综合。

<a id="sec-lqr-numerics"></a>
## 代数 Riccati 方程数值求解谱系与强化学习策略优化桥接
在工程软件中，绝不能通过求特征向量直接算 $\mathbf P^\star=\mathbf X_2\mathbf X_1^{-1}$（遇到重根或近重根时特征向量矩阵极度病态）。现代数值线性代数发展出了以正交变换和二次迭代为核心的四类成熟算法。

<a id="sec-lqr-schur"></a>
### 有序实 Schur 分解法（Laub 1979）
利用正交矩阵保持条件数恒等于 $1$ 的优良数值稳定性，Laub（1979） [Laub, 1979] 用有序实 Schur 分解构造稳定不变子空间正交基，成为 MATLAB、SciPy（`solve_continuous_are`）与 SLICOT 库的默认工业标准：

<a id="algo-lqr-schur"></a>

> [!NOTE]
> **算法 16.1：基于有序实 Schur 分解求解 CARE [Laub, 1979]**
>
> 1.  组装 $2n\times 2n$ Hamilton 矩阵 $\mathcal Z=\begin{psmallmatrix}\mathbf A&-\mathbf B\mathbf R^{-1}\mathbf B^\top\\-\mathbf Q&-\mathbf A^\top\end{psmallmatrix}$；
>
> 2.  调用带特征值排序的实正交 Schur 分解（LAPACK `dgees`）求正交阵 $\mathbf U\in\mathbb R^{2n\times 2n}$ 与实准上三角阵 $\mathbf T=\mathbf U^\top\mathcal Z\mathbf U$，通过平面 Givens 正交旋转交换对角块，使左上 $n\times n$ 子块 $\mathbf T_{11}$ 精确收集全部 $n$ 个实部严格为负的特征值；
>
> 3.  提取 $\mathbf U$ 的前 $n$ 列并上下等分为 $\begin{psmallmatrix}\mathbf U_{11}\\\mathbf U_{21}\end{psmallmatrix}$（$\mathbf U_{11},\mathbf U_{21}\in\mathbb R^{n\times n}$，它们构成稳定不变子空间 $\mathcal V_-$ 的标准正交基）；
>
> 4.  用带主元 LU 分解求解线性矩阵方程 $\mathbf P\,\mathbf U_{11}=\mathbf U_{21}$，并作对称化投影 $\mathbf P^\star\leftarrow\tfrac12(\mathbf P+\mathbf P^\top)$ 消除浮点舍入非对称误差；
>
> 5.  校验相对残差范数与闭环矩阵 $\mathbf A-\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P^\star$ 的 Hurwitz 谱稳定性。（离散 DARE 则对 $2n\times 2n$ 广义辛矩阵束调用有序广义实 Schur / QZ 分解 `dgges`，将单位圆内特征值排至左上块 [Pappas et al., 1980]。）

<a id="tab-lqr-schur-vs-eig"></a>

*表 16.4：朴素特征分解与有序实 Schur 分解求解 ARE 的数值特性对比*

| 比较指标 | 朴素特征分解 $\mathcal Z\mathbf V=\mathbf V\boldsymbol\Lambda$ | 有序实 Schur 分解 $\mathbf U^\top\mathcal Z\mathbf U=\mathbf T$ |
|:---|:---|:---|
| 基底矩阵条件数 | 近重特征值时 $\kappa(\mathbf V)\to\infty$，严重损失有效数字 | $\mathbf U$ 严格正交，$\kappa_2(\mathbf U)\equiv 1$，向后稳定 |
| 数域开销 | 含共轭复特征值时被迫转入复数矩阵运算 | 全程保持实数运算（共轭复根保留为 $2\times 2$ 实块） |
| 计算复杂度 | $\mathcal O(n^3)$ | $\mathcal O(n^3)$（常数因子更低） |

<a id="sec-lqr-newton-kleinman"></a>
### Newton–Kleinman 迭代法：连续空间的策略迭代
当已有良好的稳定初值增益（例如参数缓变系统的在线热启动或大规模稀疏矩阵）时，Kleinman（1968） [Kleinman, 1968] 提出的牛顿迭代把非线性二次 Riccati 方程拆解为一连串线性 Lyapunov 方程求解：

<a id="algo-lqr-kleinman"></a>

> [!NOTE]
> **算法 16.2：Newton–Kleinman 策略迭代算法 [Kleinman, 1968]**
>
> 1.  **稳定初始化**：选取初始反馈增益 $\mathbf K_0$，使闭环矩阵 $\mathbf A_0=\mathbf A-\mathbf B\mathbf K_0$ 为 Hurwitz 矩阵；
>
> 2.  **策略评估（解线性 Lyapunov 方程）**：对 $k=0,1,\dots$，令 $\mathbf A_k=\mathbf A-\mathbf B\mathbf K_k$，求解唯一对称半正定解 $\mathbf P_k$：
>
>
> $$
> \mathbf A_k^\top\mathbf P_k+\mathbf P_k\mathbf A_k+\mathbf Q+\mathbf K_k^\top\mathbf R\mathbf K_k=\mathbf 0;
> $$
>
>
> 3.  **策略改进（贪心更新增益）**：计算 $\mathbf K_{k+1}=\mathbf R^{-1}\mathbf B^\top\mathbf P_k$，直至 $\|\mathbf P_k-\mathbf P_{k-1}\|<\varepsilon$ 停止。

<a id="prop-lqr-kleinman-newton"></a>

> [!NOTE]
> **命题 16.3：Newton–Kleinman 迭代即 CARE 残差算子的精确 Newton 步**
>
> 定义二次残差映射 $\mathcal R(\mathbf P):=\mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q$。其在 $\mathbf P_{k-1}$（记 $\mathbf K_k=\mathbf R^{-1}\mathbf B^\top\mathbf P_{k-1},\ \mathbf A_k=\mathbf A-\mathbf B\mathbf K_k$）处的 Fréchet 导数线性算子为 $\mathcal R'(\mathbf P_{k-1})[\boldsymbol\Delta]=\mathbf A_k^\top\boldsymbol\Delta+\boldsymbol\Delta\mathbf A_k$。将一步牛顿增量 $\boldsymbol\Delta=\mathbf P_k-\mathbf P_{k-1}$ 代入线性化方程 $\mathcal R'(\mathbf P_{k-1})[\boldsymbol\Delta]=-\mathcal R(\mathbf P_{k-1})$，展开整理后二次交叉项抵消，**逐项恒等于 [算法 16.2](#algo-lqr-kleinman) 第 2 步的闭环 Lyapunov 方程**！

<a id="thm-lqr-kleinman-conv"></a>

> [!WARNING]
> **定理 16.13：Newton–Kleinman 全局单调下降与二次收敛定理 [Kleinman, 1968; Hewer, 1971]**
>
> 在 [定理 16.2](#thm-lqr-care-exist) 条件下，从**任意**使 $\mathbf A_0=\mathbf A-\mathbf B\mathbf K_0$ Hurwitz 的初始增益 $\mathbf K_0$ 出发，[算法 16.2](#algo-lqr-kleinman) 生成的序列满足（离散 DARE 对应版本由 Hewer 1971 [Hewer, 1971] 证明）：
>
> 1.  **闭环稳定性全程保持**：对一切 $k\ge 0$，$\mathbf A_k=\mathbf A-\mathbf B\mathbf K_k$ 恒为 Hurwitz 矩阵；
>
> 2.  **全局上方单调递减链**：$\mathbf P_0\succeq\mathbf P_1\succeq\mathbf P_2\succeq\dots\succeq\mathbf P^\star$（注：因为 $\tfrac12\mathbf x^\top\mathbf P_0\mathbf x$ 本身就是稳定策略 $-\mathbf K_0\mathbf x$ 的真实无限时域代价，必支配全局最优值 $\mathbf P^\star$！若不从稳定 $\mathbf K_0$ 起步而直接给定任意对称阵 $\mathbf X_0$ 算 $\mathbf K_1=\mathbf R^{-1}\mathbf B^\top\mathbf X_0$，只要 $\mathbf A_1$ 稳定，单调链则自 $\mathbf P_1\succeq\mathbf P_2\succeq\dots\succeq\mathbf P^\star$ 起生效）；
>
> 3.  **局部二次收敛速率**：存在常数 $c>0$，使 $\|\mathbf P_{k+1}-\mathbf P^\star\|\le c\,\|\mathbf P_k-\mathbf P^\star\|^2$（通常 $5\sim 8$ 步即达双精度机器零）。

<a id="sec-lqr-sda-sign"></a>
### 保结构加倍法（SDA）、矩阵符号函数与广义描述子 ARE
除 Schur 法与牛顿法外，面向大规模并行与奇异约束系统还有三类重要工具：**保结构加倍算法**（Structure-Preserving Doubling Algorithm, SDA）利用离散辛变换每次迭代将预测时域跨度翻倍（$N\to 2N\to 4N\dots$），以 $\mathcal O(\log(1/\varepsilon))$ 步极速收敛；**矩阵符号函数法**（Roberts 1980 [Roberts, 1980]）对 Hamilton 矩阵执行仅含矩阵求逆的牛顿迭代 $\mathcal Z_{k+1}=\tfrac12(\mathcal Z_k+\mathcal Z_k^{-1})\to\operatorname{sign}(\mathcal Z)$，提取左半平面谱投影算子 $\boldsymbol\Pi_-=\tfrac12(\mathbf I-\operatorname{sign}(\mathcal Z))$，极其适合 GPU 大规模矩阵并行；而对含完整代数约束的多体微分—代数系统（DAE）$\mathbf E\dot{\mathbf x}=\mathbf A\mathbf x+\mathbf B\mathbf u$（$\mathbf E$ 奇异），则升级为**广义代数 Riccati 方程** $\mathbf A^\top\mathbf X\mathbf E+\mathbf E^\top\mathbf X\mathbf A-\mathbf E^\top\mathbf X\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf X\mathbf E+\mathbf Q=\mathbf 0$，由广义实 Schur（QZ）分解统一求解。

<a id="sec-lqr-rl-bridge"></a>
### Riccati 迭代与强化学习算法的精确代数同构
将本章的 Riccati 求解器与 [第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md) 的马尔可夫决策过程迭代并排对照（见 [表 16.5](#tab-lqr-rl-map)），经典控制与现代《强化学习》卷之间的墙瞬间消融：倒向递推 DARE 就是连续状态空间上的**值迭代**（线性收敛）；Newton–Kleinman 交替求解 Lyapunov 评估方程与贪心增益改进就是**策略迭代**（二次收敛）；而在直接对增益矩阵 $\mathbf K$ 做无模型参数空间搜索时，Fazel 等（2018） [Fazel et al., 2018] 证明：尽管 LQR 代价函数 $C(\mathbf K)$ 在稳定增益集合上**既非凸函数也非拟凸函数**，但它满足 Polyak–Łojasiewicz（梯度优势）不等式，因此所有驻点皆为全局极小点，普通策略梯度与自然策略梯度均保证全局线性收敛，而步长取 $\tfrac12$ 的 **Gauss–Newton 策略更新步则逐字退化为 Hewer/Kleinman 的一步策略迭代**！

<a id="tab-lqr-rl-map"></a>

*表 16.5：线性二次型 Riccati 数值算法与强化学习核心概念的精确代数映射*

| 线性二次控制（LQR）算法 | 强化学习（RL）对应机制 | 渐近收敛阶 |
|:---|:---|:---|
| DARE 倒向矩阵递推 $\mathbf P_{k+1}=\mathcal T_{\mathrm{Ric}}(\mathbf P_k)$ | 值迭代（Value Iteration / $Q$-迭代） | 一阶线性收敛 |
| Newton–Kleinman 迭代（Lyapunov 评估 $+$ 改进） | 精确策略迭代（Actor–Critic 极限） | 二阶二次收敛 |
| $\mathbf K=(\mathbf R+\mathbf B^\top\mathbf P\mathbf B)^{-1}\mathbf B^\top\mathbf P\mathbf A$ | 对动作值二次型 $Q(\mathbf x,\mathbf u)$ 求贪心 $\arg\min_{\mathbf u}$ | 单步闭式极值 |
| 参数空间梯度下降 $\mathbf K\leftarrow\mathbf K-\eta\nabla C(\mathbf K)$ [Fazel et al., 2018] | 策略梯度法（Policy Gradient） | 满足 PL 条件，全局线性收敛 |
| 状态协方差逆预条件梯度更新 | 自然策略梯度（Natural Policy Gradient） | 尺度不变加速线性收敛 |
| Gauss–Newton 步（步长取 $\tfrac12$） [Fazel et al., 2018] | 二阶信任域 / 精确策略迭代一步 | 二阶二次收敛 |

<a id="sec-lqr-frontier"></a>
## 前沿与扩展出口：流形镇定、在线学习与半定规划松弛
本章建立的 LQR/LQG 理论向现代机器人与控制优化的四个前沿方向自然延伸：

- **李群流形切空间 TVLQR 与 iLQR**：当四旋翼或人形机器人基座状态位于李群 $\mathrm{SO}(3)/\mathrm{SE}(3)$ 上时，利用本书统一的右扰动局部李代数误差坐标 $\delta\boldsymbol\xi\in\mathfrak g$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）将非线性动力学沿标称轨迹一阶线性化为时变系统 $\dot{\delta\boldsymbol\xi}=\mathbf A(t)\delta\boldsymbol\xi+\mathbf B(t)\delta\mathbf u$，倒向求解时变 RDE 便得到轨迹镇定器（TVLQR）——而将“前向非线性仿真 roll-out $+$ 后向 TVLQR 递推”反复迭代，正是本卷第六部 [第 31 章](31_微分动态规划与iLQR轨迹优化.md) 的 iLQR / DDP 算法内核。

- **在线学习控制、分布鲁棒与序列建模连接**：围绕未知线性系统的非渐近样本复杂度（Dean 等 2020 [Dean et al., 2020] 给出 $\tilde{\mathcal O}((n+m)/\varepsilon^2)$ 界）、自适应在线后悔界（Abbasi-Yadkori & Szepesvári 2011 [Abbasi-Yadkori et al., 2011] 的 $\tilde{\mathcal O}(\sqrt T)$ 界）、Wasserstein 球分布鲁棒 LQG（Taşkesen 等 2023 [Taskesen et al., 2023] 证明最坏高斯分布下线性滤波反馈依然最优）、大规模弱耦合多智能体平均场 LQG（Huang 等 2006 [Huang et al., 2006]），以及因果自注意力机制与状态估计的表达关系（在 Garg 等 2022 [Garg et al., 2022] 线性回归上下文学习研究基础上，Goel & Bartlett 2024 [Goel et al., 2024] 构造证明因果 Transformer 可一致逼近可观 LTI 系统的 Kalman 滤波与 LQG 映射；注意前者针对静态回归而非 LQR，后者才是动态滤波对应），LQR 持续充当着理论创新的试金石。

- **代数 Riccati 方程的半定规划（SDP / LMI）精确等价表征**：在多胞体参数不确定鲁棒控制与结构化分散反馈中，常需将 Riccati 条件嵌入线性矩阵不等式（LMI）框架统一求解。设 $\mathbf R\succ\mathbf 0$，对分块对称矩阵应用 **Schur 补半正定引理**（[《数学基础》第 5 章](../数学基础/05_凸分析与凸优化基础.md)）可知：

  $$
  \begin{pmatrix}\mathbf A^\top\mathbf P+\mathbf P\mathbf A+\mathbf Q&\mathbf P\mathbf B\\\mathbf B^\top\mathbf P&\mathbf R\end{pmatrix}\succeq\mathbf 0
      \quad\Longleftrightarrow\quad
      \mathbf A^\top\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf B\mathbf R^{-1}\mathbf B^\top\mathbf P+\mathbf Q\succeq\mathbf 0.
  $$

  **务必注意这只是代数 Riccati 不等式（ARI），绝不能漏写优化目标函数而单拿可行性问题代替 CARE**——因为当 $\mathbf Q\succeq\mathbf 0$ 时，零矩阵 $\mathbf P=\mathbf 0$ 对任意不稳定系统 $\mathbf A$ 都平凡满足上述 LMI！根据极大解定理 [定理 16.5](#thm-lqr-maximal)，CARE 的唯一稳定化解 $\mathbf P^\star$ 是该 LMI 可行锥中的最大元，因此必须求解以矩阵迹最大化为目标的**半定规划（SDP）**（Willems 1971；Boyd 等 1994 [Boyd et al., 1994]，凸半定规划基础见 [《数学基础》第 5 章](../数学基础/05_凸分析与凸优化基础.md)）：

  $$
  \max_{\mathbf P=\mathbf P^\top}\;\operatorname{tr}(\mathbf P)\qquad\text{s.t.}\quad
      \begin{pmatrix}\mathbf A^\top\mathbf P+\mathbf P\mathbf A+\mathbf Q&\mathbf P\mathbf B\\\mathbf B^\top\mathbf P&\mathbf R\end{pmatrix}\succeq\mathbf 0.
  $$

- **廉价控制极限与 Butterworth 极点渐近分布的适用边界**：对于单输入单输出被控对象 $G(s)=\mathbf C_q(s\mathbf I-\mathbf A)^{-1}\mathbf B$（设分子有 $z$ 个零点、分母阶数为 $n$），仅在**廉价控制渐近极限**（固定 $\mathbf Q=\mathbf C_q^\top\mathbf C_q$ 而令标量控制权重 $r\downarrow 0$）下，由对称根轨迹 $1+\frac1r G(-s)G(s)=0$ 可知：其中 $z$ 个闭环极点趋向 $G(s)$ 的最小相位零点（右半平面零点取左半平面镜像），其余 $n-z$ 个快极点以半径 $\propto r^{-1/[2(n-z)]}$ 沿左半平面标准 **Butterworth 等角扇形**趋向无穷远——在一般有限权重 $(\mathbf Q,\mathbf R)$ 下闭环极点并不自动排成 Butterworth 构型。

## 本章总结与延伸阅读

本章作为第三部《最优控制》的收官汇合点，在可镇定与可检测这一最小充要结构假设下，完整锁定了连续与离散代数 Riccati 方程的唯一半正定稳定化解、输出参考预瞄跟踪的前馈伴随方程、权重单调偏序（$\mathbf Q,\mathbf R$ 增大均使最优总代价核矩阵 $\mathbf P^\star$ 单调不减）与相空间稳定 Lagrangian 不变子空间图结构 $\mathbf P^\star=\mathbf X_2\mathbf X_1^{-1}$；从频域回差恒等式证明了全状态 LQR 的圆盘稳定裕度，并用精确四阶特征多项式揭示了 LQG 因开环模型失配与传输零点吸附慢极点而丧失裕度的代数根源；自包含推导了离散时间（两半步滤波形与一步预报形）及连续时间（Kalman–Bucy）标准线性高斯滤波器的递推公式、LQG 确定性等价分离定理，并对照建立了无观测器静态输出反馈的 Levine–Athans 三方程耦合必要条件；最后通过精确 $H_2$ 迹恒等式、$H_\infty$ 零和博弈型 ARE、有序实 Schur / Newton–Kleinman 数值算法以及半定规划迹最大化表征，将经典线性二次理论稳固地连接到本卷后续的鲁棒非线性控制（第四部）、约束模型预测控制与移动时域估计（第五部）以及轨迹优化与可达性分析（第六部）。

**精选延伸阅读。**

- **LQR/LQG 经典教材与 Riccati 代数专著**：Anderson & Moore, *Optimal Control: Linear Quadratic Methods* [Anderson et al., 2007]（涵盖 RDE 收敛、LQT、回差裕度与 LTR）；Kwakernaak & Sivan, *Linear Optimal Control Systems* [Kwakernaak et al., 1972]；Lancaster & Rodman, *Algebraic Riccati Equations* [Lancaster et al., 1995]（ARE 不变子空间与解集结构权威专著）；Kalman（1960） [Kalman, 1960; Kalman, 1960]、Kalman & Bucy（1961） [Kalman et al., 1961] 与 Wonham（1968） [Wonham, 1968] 奠基论文。

- **稳定裕度、Doyle 反例与 $H_\infty$ 状态空间理论**：Kalman（1964） [Kalman, 1964]；Safonov & Athans（1977） [Safonov et al., 1977]；Doyle（1978） [Doyle, 1978]；Zhou, Doyle & Glover, *Robust and Optimal Control* [Zhou et al., 1996] 与 DGKF（1989） [Doyle et al., 1989]；Boyd 等, *Linear Matrix Inequalities in System and Control Theory* [Boyd et al., 1994]。

- **数值求解与学习型 LQR 前沿**：Laub（1979） [Laub, 1979] 与 Pappas, Laub & Sandell（1980） [Pappas et al., 1980]；Kleinman（1968） [Kleinman, 1968] 与 Hewer（1971） [Hewer, 1971]；Roberts（1980） [Roberts, 1980]；Fazel 等（2018） [Fazel et al., 2018]；Dean 等（2020） [Dean et al., 2020]；Goel & Bartlett（2024） [Goel et al., 2024]。
