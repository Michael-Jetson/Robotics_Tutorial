<a id="ch-hj-reachability"></a>
# 第 32 章　Hamilton–Jacobi 可达性分析与安全集计算

> 所属卷：[《控制理论》](README.md) · 数值最优控制与可达性

本卷前几部从三个角度构建了控制系统的性能与安全证书：李雅普诺夫理论（[第 11 章](11_李雅普诺夫稳定性基础.md)、[第 17 章](17_非线性李雅普诺夫稳定性、无源性与反步法.md)）用能量类函数证明轨迹渐近收敛到平衡点；鲁棒与 $H_\infty$ 控制（[第 18 章](18_系统辨识、鲁棒H_inftyH-infinity与滑模控制.md#ch-robust-hinf)）以极小极大视角抑制有界能量或范数干扰；控制屏障函数（CBF，[第 19 章](19_控制屏障函数与安全关键控制.md)）通过零超水平集的正向不变性保证轨迹永不离开安全集。这三条路线有一个共同前提——**设计者手中必须预先握有一个合法的证书函数**（李雅普诺夫函数 $V$ 或控制屏障函数 $h$）。然而，在面对有界输入饱和、强非线性耦合以及有界最坏情况外部扰动时，手工拼凑出的候选屏障函数往往在某些高速逼近边界的状态处无解，导致在线二次规划（CBF-QP）突发不可行而撞穿边界。

本章建立一条不靠手工猜测证书、而是直接从系统动力学与约束几何中**把精确安全集与最优安全控制器算出来**的全局路线——**Hamilton–Jacobi（HJ）可达性分析**。我们将安全验证反过来提成单智能体对抗最坏扰动的最优控制问题：从刻画危险边界的有向距离函数 $\ell(\mathbf{x})$ 出发，通过动态规划导出带障碍记忆项的 Hamilton–Jacobi–Isaacs（HJI）变分不等式；其唯一黏性解的零超水平集精确给出最不保守的最大鲁棒控制不变集（生存核，viability kernel）。随后沿四条主线逐层展开：水平集网格数值求解中的反向时间双曲偏微分方程理论与人工粘性稳定化、将精确 HJ 可达性与在线平滑 CBF-QP 焊接为一体的**控制障碍值函数**（CBVF）、面向高维状态空间的物理信息神经网络逼近（DeepReach），以及将在线快速规划与离线严格安全保证解耦的相对动力学误差界框架（FaSTrack）。

> [!NOTE]
> **注：本章记号与符号约定**
>
> 连续时间系统状态记为 $\mathbf{x}\in\mathbb{R}^n$，控制输入记为 $\mathbf{u}\in\mathcal{U}\subset\mathbb{R}^m$，有界对抗扰动记为 $\mathbf{d}\in\mathcal{D}\subset\mathbb{R}^{n_d}$（$\mathcal{U},\mathcal{D}$ 均为非空紧集）。标量值函数记为 $V(\mathbf{x},t)$，对物理时间 $t$ 的偏导记为 $D_t V\triangleq\frac{\partial V}{\partial t}$，对状态的梯度列向量记为 $\nabla_{\mathbf{x}}V\in\mathbb{R}^n$（对应协态 $\boldsymbol{\lambda}=\nabla_{\mathbf{x}}V$）。
>
> 为确保全章及跨章衔接严密自洽，特声明四项核心约定：
>
> 1.  **危险集与安全符号约定**：用 Lipschitz 连续隐式函数（通常取带符号距离函数）$\ell:\mathbb{R}^n\to\mathbb{R}$ 编码几何安全约束（与 [第 19 章](19_控制屏障函数与安全关键控制.md) 的 [式 (19.21)](19_控制屏障函数与安全关键控制.md#eq-cbvf) 一致；部分可达性文献亦记作 $g(\mathbf{x})$）。约定**危险/失败集为次水平集 $\mathcal{F}\triangleq\{\mathbf{x}\in\mathbb{R}^n:\ell(\mathbf{x})\le 0\}$**（严格安全区满足 $\ell(\mathbf{x})>0$，几何边界为 $\{\ell(\mathbf{x})=0\}$；当强调闭安全集与开危险集 $\{\ell(\mathbf{x})<0\}$ 时，安全值函数的**零超水平集 $\{\mathbf{x}:V(\mathbf{x},t)\ge 0\}$** 即为鲁棒安全集）。
>
> 2.  **哈密顿量极值方向桥接**：[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md) 的单智能体最优控制最小化阶段与终端代价，故采用极小化哈密顿量 $H_{\mathrm{HJB}}(\mathbf{x},\mathbf{p})=\min_{\mathbf{u}}\{L(\mathbf{x},\mathbf{u})+\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u})\}$；本章主线讨论安全验证，没有阶段运行代价（$L\equiv 0$），且 $\ell(\mathbf{x})\ge 0$ 代表安全裕度——控制方 $\mathbf{u}$ 力图**最大化**安全裕度以远离危险集 $\mathcal{F}$，对抗扰动 $\mathbf{d}$ 力图**最小化**安全裕度以将系统推入 $\mathcal{F}$，因此安全验证的博弈哈密顿量定义为 $H(\mathbf{x},\mathbf{p})\triangleq\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$（若反过来求解控制主动进入目标集 $\{\ell\le 0\}$ 的到达问题，则控制取 $\min$、扰动取 $\max$，直接回到 [第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md) 的极小化方向）。
>
> 3.  **正向物理时间 $t$ 与反向演化时间 $\tau$**：终值问题给定终端时刻 $T$（定常问题常平移时间原点取 $T=0$、考察过去时刻 $t\le 0$）；数值求解时一律引入非负**反向演化时间** $\tau\triangleq T-t\ge 0$，将终值问题转化为 $\tau\ge 0$ 上的正向初值问题。
>
> 4.  **同字母作用域隔离**：带维数下标的 $\alpha_i>0$ 专指第 $i$ 维 Lax–Friedrichs 人工粘性系数（[第 32.3 节](#sec-hj-numerics)、[第 32.4 节](#sec-hj-cfl)），不带下标的函数 $\alpha(\cdot)$ 专指 CBF 扩展类 $\mathcal{K}$ 函数（[第 32.5 节](#sec-hj-cbvf)，定义见 [定义 19.4](19_控制屏障函数与安全关键控制.md#def-ext-kinf)）；$\omega_0$ 专指正弦激活网络 SIREN 的频率超参数（[第 32.6 节](#sec-hj-deepreach)）；控制障碍值函数记为 $B_\gamma(\mathbf{x},t)$，指数衰减率记为 $\gamma\ge 0$。

<a id="sec-hj-why"></a>
## 安全验证问题与后向可达管定义
<a id="sec-hj-cbf-limit"></a>
### 手工构造屏障函数的局限与可达性的解决思路
在 [第 19 章](19_控制屏障函数与安全关键控制.md) 中，只要给定一个在安全集 $\mathcal{C}=\{h(\mathbf{x})\ge 0\}$ 上处处满足 $\sup_{\mathbf{u}\in\mathcal{U}}[\nabla h(\mathbf{x})^\top\mathbf{f}(\mathbf{x},\mathbf{u})]\ge -\alpha(h(\mathbf{x}))$ 的控制屏障函数 $h(\mathbf{x})$，就能通过每拍求解一个低开销凸二次规划（CBF-QP）维持闭环安全。然而，对于受输入限幅与外部扰动制约的真实系统，“如何获得合法的 $h(\mathbf{x})$”面临三重本质困难：

1.  **几何距离不等于动力学安全裕度**：直接把离障碍物表面的有向几何距离 $\ell(\mathbf{x})$ 当作 $h(\mathbf{x})$，忽略了系统的惯性与制动极限——高速冲向墙壁的车辆在贴近墙面前早已跨过了物理上来得及刹停的最后界线，此时任何有界制动力都无法满足瞬时 CBF 条件；

2.  **瞬时一步判据缺乏长远预见**：CBF 不等式只检查当前状态处切向速度能否达标，若候选集 $\{\ell(\mathbf{x})\ge 0\}$ 比真实最大控制不变集更大，轨迹踏入两者夹层后终将在有限时间内被迫越界；

3.  **有界对抗扰动的耦合效应难以手算**：在强非线性系统中，扰动 $\mathbf{d}\in\mathcal{D}$ 在不同状态区域的最坏作用方向随值函数梯度旋转，手工添加常值安全裕度（[式 (19.19)](19_控制屏障函数与安全关键控制.md#eq-issf-margin)）要么过于乐观而失守，要么过度保守而锁死工作空间。

HJ 可达性分析通过逆向追问彻底化解这三重困难：**在给定时间窗 $[t,T]$ 内，究竟有哪些初始状态，无论控制器如何竭力躲避，都存在某种容许扰动序列能把系统强行推入危险集？**这一“必败初态集合”称为**后向可达管**（Backward Reachable Tube, BRT）。一旦算出 BRT，它的补集便自动给出该时间窗内可证安全的充要状态集合（当时间窗趋于无穷时即为最大鲁棒控制不变集），而生成它的值函数本身就是最不保守的安全证书（与手工 CBF 的全局对照见 [表 32.1](#tab-hj-cbf-vs-hj)）。

<a id="tab-hj-cbf-vs-hj"></a>

*表 32.1：手工控制屏障函数（CBF）与 Hamilton–Jacobi 可达性分析的对照*

| 比较维度 | 手工控制屏障函数（[第 19 章](19_控制屏障函数与安全关键控制.md)） | HJ 可达性分析（本章） |
|:---|:---|:---|
| 安全证书函数来源 | 依赖解析洞察或启发式手工构造 $h(\mathbf{x})$ | 由动力学 $\mathbf{f}$ 与几何约束 $\ell$ 求解 PDE 自动生成 |
| 安全性考察时域 | 瞬时一步切锥条件 | 有限时域 $[t,T]$ 全程或无限时域极限 |
| 所得安全集性质 | 若构造不当可大于真实不变集（导致不可行） | 精确收敛至最大鲁棒控制不变集（生存核） |
| 有界外部扰动处理 | 常靠李普希茨上界加裕度保守近似 | 建模为非预期对抗玩家，刻画精确最坏边界 |
| 计算阶段与复杂度 | 在线求解低维凸 QP，微秒至毫秒级 | 离线网格求解 PDE（$O(M^n)$）或神经训练 |
| 适用状态维数 | 维数不限（瓶颈在于合法 $h$ 的存在与构造） | 笛卡尔网格法约 $n\le 5\sim 6$，高维需分解或逼近 |

> [!TIP]
> **洞见：离线精确求证与在线平滑滤波的协同**
>
> [表 32.1](#tab-hj-cbf-vs-hj) 中的两条路线并非互斥替代，而是天然的上下游拍档：离线阶段利用 HJ 可达性（特别是 [第 32.5 节](#sec-hj-cbvf) 的控制障碍值函数 CBVF）在低维核心安全子空间上算出精确值函数 $B_\gamma$，彻底解决“合法屏障函数从哪来”的难题；在线运行阶段直接将 $B_\gamma$ 送入鲁棒 CBF-QP 作为安全滤波器，兼得全局精确不变集与平滑低介入控制。

<a id="sec-hj-brs-brt-def"></a>
### 对抗动力学、后向可达集（BRS）与后向可达管（BRT）
考虑受控连续时间非线性系统在有界对抗扰动下的状态方程：

$$
\dot{\mathbf{x}}(s)=\mathbf{f}\bigl(\mathbf{x}(s),\mathbf{u}(s),\mathbf{d}(s)\bigr),\qquad s\in[t,T],\quad \mathbf{x}(t)=\mathbf{x},
$$

其中向量场 $\mathbf{f}:\mathbb{R}^n\times\mathcal{U}\times\mathcal{D}\to\mathbb{R}^n$ 连续且关于状态 $\mathbf{x}$ 全局（或在所论紧域上）Lipschitz 连续，控制函数 $\mathbf{u}(\cdot)\in\mathbb{U}_{[t,T]}$ 与扰动函数 $\mathbf{d}(\cdot)\in\mathbb{D}_{[t,T]}$ 分别取自值域位于紧集 $\mathcal{U},\mathcal{D}$ 内的勒贝格可测函数空间。给定初态 $\mathbf{x}$ 与输入对 $(\mathbf{u}(\cdot),\mathbf{d}(\cdot))$，记唯一解轨迹为 $\boldsymbol{\zeta}(s;\mathbf{x},t,\mathbf{u}(\cdot),\mathbf{d}(\cdot))$。

在安全关键验证中，自然界或未建模不确定性并不会提前向控制器预告未来的扰动波形，但最坏情况验证要求即使扰动能够在每一瞬间利用控制器的当前及历史输入（不能预知控制器严格未来的动作），控制器依然能够守住安全。为此，标准微分博弈框架引入**非预期扰动策略**（non-anticipative strategy）$\boldsymbol{\xi}_d:\mathbb{U}_{[t,T]}\to\mathbb{D}_{[t,T]}$（满足因果性：若两个控制信号在 $[t,\bar{s}]$ 上几乎处处相等，则 $\boldsymbol{\xi}_d$ 输出的扰动信号在 $[t,\bar{s}]$ 上也几乎处处相等；全体非预期扰动策略记为 $\Xi_{[t,T]}$），赋予扰动方瞬时信息优势以获得可证保守（绝不漏报危险）的安全保证 [Mitchell et al., 2005]。

设危险集由 Lipschitz 连续有向距离函数编码为开集 $\mathcal{F}^{\circ}=\{\mathbf{x}:\ell(\mathbf{x})<0\}$（或其闭包 $\mathcal{F}=\{\mathbf{x}:\ell(\mathbf{x})\le 0\}$，下面以严格跌破零阈值 $<0$ 界定失守、以零超水平集 $\{\ge 0\}$ 界定闭安全集，与 [第 19 章](19_控制屏障函数与安全关键控制.md) 及 Choi 等 [Choi et al., 2021] 严格一致；对非退化梯度边界，$\{\le 0\}$ 即为 $\{<0\}$ 的闭包）。区分两种极易混淆的可达集合：

<a id="def-hj-brs-brt"></a>

> [!TIP]
> **定义 32.1：后向可达集（BRS）、后向可达管（BRT）与鲁棒生存集**
>
> 给定终端时刻 $T$ 与初始时刻 $t\le T$：
>
> 1.  **后向可达集（Backward Reachable Set, BRS）**指在最坏非预期扰动下，无论控制器采取何种容许输入，轨迹在**恰好终端时刻 $s=T$** 落入危险集的状态全体：
>
>
> $$
> \mathrm{BRS}(t,T)\triangleq\Bigl\{\mathbf{x}\in\mathbb{R}^n:\ \exists\,\boldsymbol{\xi}_d\in\Xi_{[t,T]},\ \forall\,\mathbf{u}(\cdot)\in\mathbb{U}_{[t,T]},\ \ell\bigl(\boldsymbol{\zeta}(T;\mathbf{x},t,\mathbf{u}(\cdot),\boldsymbol{\xi}_d[\mathbf{u}])\bigr)<0\Bigr\},
> $$
>
>
>     其对应终态博弈值函数定义为 $V_{\mathrm{BRS}}(\mathbf{x},t)\triangleq\inf_{\boldsymbol{\xi}_d\in\Xi_{[t,T]}}\sup_{\mathbf{u}(\cdot)\in\mathbb{U}_{[t,T]}}\ell\bigl(\boldsymbol{\zeta}(T;\mathbf{x},t,\mathbf{u}(\cdot),\boldsymbol{\xi}_d[\mathbf{u}])\bigr)$，满足 $\mathrm{BRS}(t,T)=\{\mathbf{x}:V_{\mathrm{BRS}}(\mathbf{x},t)<0\}$。
>
> 2.  **后向可达管（Backward Reachable Tube, BRT）**指在最坏非预期扰动下，无论控制器采取何种容许输入，轨迹在**时间窗 $[t,T]$ 内至少存在某一时刻 $s\in[t,T]$** 进入危险集的状态全体：
>
>
> $$
> \mathrm{BRT}(t,T)\triangleq\Bigl\{\mathbf{x}\in\mathbb{R}^n:\ \exists\,\boldsymbol{\xi}_d\in\Xi_{[t,T]},\ \forall\,\mathbf{u}(\cdot)\in\mathbb{U}_{[t,T]},\ \min_{s\in[t,T]}\ell\bigl(\boldsymbol{\zeta}(s;\mathbf{x},t,\mathbf{u}(\cdot),\boldsymbol{\xi}_d[\mathbf{u}])\bigr)<0\Bigr\}.
> $$
>
>
>     定义全窗极小有向距离值函数
>
>
> $$
> V(\mathbf{x},t)\triangleq\inf_{\boldsymbol{\xi}_d\in\Xi_{[t,T]}}\sup_{\mathbf{u}(\cdot)\in\mathbb{U}_{[t,T]}}\ \min_{s\in[t,T]}\ell\bigl(\boldsymbol{\zeta}(s;\mathbf{x},t,\mathbf{u}(\cdot),\boldsymbol{\xi}_d[\mathbf{u}])\bigr),
> $$
>
>
>     则不安全可达管为次水平集 $\mathrm{BRT}(t,T)=\{\mathbf{x}:V(\mathbf{x},t)<0\}$（含边界必触集为 $\{V(\mathbf{x},t)\le 0\}$），而其补集——即值函数的**零超水平集 $\mathcal{S}(t,T)\triangleq\{\mathbf{x}:V(\mathbf{x},t)\ge 0\}$**——正是时间窗 $[t,T]$ 上的**鲁棒生存集**（robust viability set）。当定常系统在 $T-t\to+\infty$ 下值函数收敛至 $V_\infty(\mathbf{x})$ 时，$\mathcal{S}_\infty=\{\mathbf{x}:V_\infty(\mathbf{x})\ge 0\}$ 即为全空间**最大鲁棒控制不变集（生存核，viability kernel）**。

<a id="fig-hj-brs-vs-brt"></a>

![图 32.1](assets/fig_hj_brs_vs_brt.svg)

*图 32.1：后向可达集（BRS）与后向可达管（BRT）在二维定速避障系统（$\dot{x}_1=1,\ \dot{x}_2=u\in[-0.5,0.5]$，红色单位圆危险集 $\mathcal{F}=\{x_1^2+x_2^2\le 1\}$）上的本质分野。对于时间窗 $T=1.5\,\mathrm{s}$，仅检查终点时刻状态的 $\mathrm{BRS}(1.5)$ 退缩成左侧一小块蓝色虚线透镜区；从透镜外的圆外初态 $\mathbf{x}_0=(-1.10,0.22)^\top$ 出发，即便全程施加最大向上逃逸控制 $u\equiv +0.5$，轨迹仍在 $s\in(0.144,1.440)\,\mathrm{s}$ 实打实穿入红色危险圆内部发生碰撞（距圆心最近仅 $0.689<1$），随后在终端 $s=1.5\,\mathrm{s}$ 飞出圆外抵达 $(0.40,0.97)^\top$，被 $\mathrm{BRS}(1.5)$ 彻底漏检。相反，检查全窗 $\min_{s\in[0,T]}\ell(\mathbf{x}(s))$ 的有限时窗后向可达管 $\mathrm{BRT}(1.5)$ 通过障碍冻结记忆生成橙色包络——两侧切线段自切点 $(-1/\sqrt{5},\pm 2/\sqrt{5})$ 延伸至 $(-1.95,\pm 0.14)$ 后与 $\mathrm{BRS}(1.5)$ 左端圆弧光滑相切闭合于 $(-2.16,0)$（橙色点线标出 $T\ge 4/\sqrt{5}\approx 1.79\,\mathrm{s}$ 时收敛到的稳态尖点 $(-\sqrt{5},0)$），将该必撞初态严密捕获。*

[图 32.1](#fig-hj-brs-vs-brt) 直观揭示了为什么安全关键验证**绝不能用 BRS 代替 BRT**：物理碰撞、倾覆或结构过载都是不可逆灾难，只要中途某一瞬间踏入危险集，哪怕终端时刻惯性又把系统带回了安全区，事故也已经发生。BRT 通过在泛函内部取轨迹全窗最小值 $\min_{s\in[t,T]}\ell(\mathbf{x}(s))$，永久记录了“曾经撞过”这一不可逆事件。

<a id="sec-hj-history"></a>
### 发展脉络
零和微分博弈与追逃极值方程由 Isaacs 在 1965 年的奠基专著中提出 [Isaacs, 1965]。由于极值轨迹交汇处值函数普遍出现不可微折棱，长期困扰该领域的严格解定义直至 1983 年才由 Crandall 与 Lions 创立的**黏性解**（viscosity solution）理论彻底攻克 [Crandall et al., 1983]（并在 Evans 与 Souganidis 1984 年的工作中推广至零和微分博弈）。数值计算侧，Osher 与 Sethian 于 1988 年创立隐式水平集演化方法 [Osher et al., 1988]；Mitchell、Bayen 与 Tomlin 于 2005 年严格证明了连续动态博弈后向可达管与带障碍截断时变 HJI 方程黏性解零水平集的等价性 [Mitchell et al., 2005]，并发布开源水平集工具箱 ToolboxLS，奠定了工程可达性分析的标准范式（系统综述见 Bansal 等 2017 [Bansal et al., 2017]）。围绕突破高维瓶颈与衔接实时控制，Herbert 等（2017）提出规划—跟踪解耦框架 FaSTrack [Herbert et al., 2017]，Bansal 与 Tomlin（ICRA 2021）提出神经可达求解器 DeepReach [Bansal et al., 2021]，Choi 等（CDC 2021）提出统一可达性与控制屏障函数的 CBVF [Choi et al., 2021]。

<a id="sec-hj-brt-obstacle"></a>
## HJI 变分不等式与动态规划推导
本节不依赖任何外部章节，直接从动态规划最优性原理一步步推导出刻画后向可达管值函数 $V(\mathbf{x},t)$ 的最小—最大 Hamilton–Jacobi–Isaacs（HJI）变分不等式，并厘清定常截断形式与 Isaacs 鞍点条件。

<a id="sec-hj-quantifier"></a>
### 量词对偶结构与博弈哈密顿量
不同可达性任务（安全避险、鲁棒到达、安全到达—避障）之间的区别，完全归结为控制 $\mathbf{u}$ 与扰动 $\mathbf{d}$ 谁希望推高隐式函数 $\ell$、谁希望压低 $\ell$。约定目标集或危险集统一由次水平集 $\{\ell(\mathbf{x})\le 0\}$ 表示，则“希望进入次水平集”的一方极小化 $\ell$，“希望远离次水平集”的一方极大化 $\ell$，由此唯一决定博弈哈密顿量中的 $\min/\max$ 取向（汇总见 [表 32.2](#tab-hj-quantifier)）。

<a id="tab-hj-quantifier"></a>

*表 32.2：三类核心可达性问题的逻辑量词结构与哈密顿量极值取向（约定集合为 $\{\ell(\mathbf{x})\le 0\}$）*

| 可达性问题类型 | 控制方 $\mathbf{u}\in\mathcal{U}$ 角色 | 扰动方 $\mathbf{d}\in\mathcal{D}$ 角色 | 对应博弈哈密顿量 $H(\mathbf{x},\mathbf{p})$ |
|:---|:---|:---|:---|
| 安全避险验证（本章主线 BRT） | 竭力远离危险集（取 $\max$） | 企图推入危险集（取 $\min$） | $\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\,\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$ |
| 鲁棒目标到达（Reach） | 主动驶入目标集（取 $\min$） | 竭力阻挠到达（取 $\max$） | $\min_{\mathbf{u}\in\mathcal{U}}\max_{\mathbf{d}\in\mathcal{D}}\,\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$ |
| 鲁棒到达—避障（Reach–Avoid） | 驶入目标同时避开障碍 | 阻挠到达或推向障碍 | $\min_{\mathbf{u}\in\mathcal{U}}\max_{\mathbf{d}\in\mathcal{D}}\,\mathbf{p}^\top\mathbf{f}$，配双侧障碍不等式 |

在安全避险主线下，博弈哈密顿量固定为 $H(\mathbf{x},\mathbf{p})\triangleq\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$。若仅求终态后向可达集 $\mathrm{BRS}(t,T)$，值函数 $V_{\mathrm{BRS}}(\mathbf{x},t)$ 与 [第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md) 无运行代价的终端 HJB 推导完全平行，满足标准终值 HJI 方程：

$$
D_t V_{\mathrm{BRS}}(\mathbf{x},t)+H\bigl(\mathbf{x},\nabla_{\mathbf{x}}V_{\mathrm{BRS}}(\mathbf{x},t)\bigr)=0,\qquad
  V_{\mathrm{BRS}}(\mathbf{x},T)=\ell(\mathbf{x}),\quad t\le T.
$$

<a id="sec-hj-dpp-obstacle"></a>
### 从动态规划原理导出最小—最大 HJI 变分不等式
现在转向安全验证真正需要的后向可达管值函数 $V(\mathbf{x},t)=\inf_{\boldsymbol{\xi}_d}\sup_{\mathbf{u}(\cdot)}\min_{s\in[t,T]}\ell(\mathbf{x}(s))$（为与 Mitchell 等 [Mitchell et al., 2005]及后文 CBVF 原文 [Choi et al., 2021]记号对齐，以下固定终端时刻 $T=0$、考察 $t\le 0$，一般终端 $T$ 仅需平移时间坐标）。取无穷小步长 $h>0$（使 $t+h\le 0$），将时间窗 $[t,0]$ 上的轨迹极小值拆分为“短区间 $[t,t+h]$ 上的极小值”与“后续剩余窗 $[t+h,0]$ 上的极小值”两者之较小者。当 $h\to 0^+$ 时，短区间首端距离为 $\ell(\mathbf{x})$，应用动态规划原理得一步递推关系：

<a id="eq-hj-dpp-brt"></a>

$$
V(\mathbf{x},t) = \inf_{\boldsymbol{\xi}_d}\sup_{\mathbf{u}(\cdot)}\ \min\Bigl\{\,\underbrace{\ell(\mathbf{x})+O(h)}_{\text{当前时刻安全距离}},\ \ \underbrace{V\bigl(\mathbf{x}(t+h),\,t+h\bigr)}_{\text{后续窗 }[t+h,0]\text{ 最优生存值}}\,\Bigr\}. \tag{32.1}
$$

[式 (32.1)](#eq-hj-dpp-brt) 中的外层取小算子 $\min\{\ell(\mathbf{x}),\,\cdot\}$ 是整个可达管方程的灵魂：首先在 $h=0$（或任一时刻）直接给出上界封顶约束 $V(\mathbf{x},t)\le\ell(\mathbf{x})$——只要初态 $\mathbf{x}$ 此刻已在危险集内（$\ell(\mathbf{x})<0$），无论此后轨迹如何逃回安全区，$V(\mathbf{x},t)$ 都已被永久压死在负值之下。

> [!NOTE]
> **推导：从一步动态规划递推到 HJI 变分不等式与 Mitchell 截断方程**
>
> 假定 $V$ 在 $(\mathbf{x},t)$ 处光滑可微（不可微折棱处按 [定义 15.6](15_动态规划、Bellman方程、HJB与黏性解.md#def-dp-viscosity) 的测试函数超/次微分严格化），将 $V(\mathbf{x}(t+h),t+h)$ 作一阶泰勒展开：$V(\mathbf{x}(t+h),t+h)=V(\mathbf{x},t)+h\bigl[D_t V(\mathbf{x},t)+\nabla_{\mathbf{x}}V(\mathbf{x},t)^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})\bigr]+o(h)$。分两种互补情形讨论 [式 (32.1)](#eq-hj-dpp-brt)：
>
> 1.  **严格低于上界区（$V(\mathbf{x},t)<\ell(\mathbf{x})$）**：由于 $V$ 连续，对充分小的 $h>0$ 恒有 $V(\mathbf{x}(t+h),t+h)<\ell(\mathbf{x})$，[式 (32.1)](#eq-hj-dpp-brt) 右端的 $\min$ 严格取到第二支！两边减去 $V(\mathbf{x},t)$ 再除以 $h>0$ 并令 $h\to 0^+$（注意非预期扰动对瞬时常值动作具有后手极小优势 $\inf_{\boldsymbol{\xi}_d}\sup_{\mathbf{u}}\to\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}$），得到偏微分等式 $D_t V+H(\mathbf{x},\nabla_{\mathbf{x}}V)=0$，同时天然满足 $\ell(\mathbf{x})-V(\mathbf{x},t)>0$。
>
> 2.  **触及障碍封顶区（$V(\mathbf{x},t)=\ell(\mathbf{x})$）**：对任意控制与扰动策略，一步之后的值不能突破当前最优值，而若存在策略使后续值高于 $\ell(\mathbf{x})$，外层 $\min$ 会将其截断在 $\ell(\mathbf{x})$。代入展开式并除以 $h\to 0^+$，可知此时必有 $D_t V+H(\mathbf{x},\nabla_{\mathbf{x}}V)\ge 0$，同时第一支取零 $\ell(\mathbf{x})-V(\mathbf{x},t)=0$。
>
> 将“$\ell-V\ge 0$、$D_t V+H\ge 0$ 且至少一者取等号”这三条互补条件合并为一个紧致等式，即得到**最小—最大 HJI 双侧互补变分不等式**（HJI-VI）：
>
>
> <a id="eq-hj-brt-vi"></a>
>
> $$
> \boxed{\;\min\Bigl\{\,\ell(\mathbf{x})-V(\mathbf{x},t),\ \ D_t V(\mathbf{x},t)+\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\nabla_{\mathbf{x}}V(\mathbf{x},t)^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})\,\Bigr\}=0,\qquad V(\mathbf{x},0)=\ell(\mathbf{x}).\;} \tag{32.2}
> $$
>
>
> 进一步，当**系统动力学 $\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$ 与危险集距离函数 $\ell(\mathbf{x})$ 均为定常（不显式依赖时间 $t$）**时，将时间窗从 $[t,0]$ 向过去拉长至 $[t-\delta,0]$（$\delta>0$）等价于在同一自治轨迹族上扩大 $\min_{s}$ 的取小范围，因此 $V(\mathbf{x},t-\delta)\le V(\mathbf{x},t)$，即 $D_t V(\mathbf{x},t)\ge 0$ 处处成立！在这一前提下，在 $V<\ell$ 处由 $D_t V+H=0$ 知 $H=-D_t V\le 0$，故 $\min\{0,H\}=H$；在 $V=\ell$ 且 $\ell$ 定常（$D_t\ell=0$）处，$D_t V=0$ 且 $H\ge 0$，故 $\min\{0,H\}=0=-D_t V$。于是定常问题下变分不等式 [式 (32.2)](#eq-hj-brt-vi) 与 Mitchell、Bayen 与 Tomlin（2005）的**哈密顿量截断形式** [Mitchell et al., 2005]
>
>
> <a id="eq-hj-brt-mitchell"></a>
>
> $$
> D_t V(\mathbf{x},t)+\min\Bigl\{\,0,\ \ H\bigl(\mathbf{x},\nabla_{\mathbf{x}}V(\mathbf{x},t)\bigr)\,\Bigr\}=0,\qquad V(\mathbf{x},0)=\ell(\mathbf{x}),\quad t\le 0 \tag{32.3}
> $$
>
>
> 拥有完全相同的唯一黏性解！直观上看，$\min\{0,H\}$ 中的“$0$”分支禁止任何点处的 $V$ 在反向推进（$t$ 减小）过程中增大，正好实现了“一旦跌入负值便永久冻结”的物理记忆。

<a id="sec-hj-isaacs"></a>
### Isaacs 鞍点条件与唯一黏性解衔接
在安全验证中我们将哈密顿量写为先对 $\mathbf{d}$ 取 $\min$、再对 $\mathbf{u}$ 取 $\max$ 的下哈密顿量 $H^-(\mathbf{x},\mathbf{p})\triangleq\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$；对称地定义上哈密顿量 $H^+(\mathbf{x},\mathbf{p})\triangleq\min_{\mathbf{d}\in\mathcal{D}}\max_{\mathbf{u}\in\mathcal{U}}\mathbf{p}^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$（恒有 $H^-\le H^+$）。若对一切 $(\mathbf{x},\mathbf{p})$ 都有等式 $H^-(\mathbf{x},\mathbf{p})=H^+(\mathbf{x},\mathbf{p})$，则称系统满足 **Isaacs 鞍点条件**，此时零和微分博弈存在不依赖先后手信息顺序的纯反馈鞍点值。

工程中最常见的机器人动力学对控制与扰动均为仿射可加形式 $\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})=\mathbf{f}_0(\mathbf{x})+\mathbf{G}_u(\mathbf{x})\mathbf{u}+\mathbf{G}_d(\mathbf{x})\mathbf{d}$，此时内积 $\mathbf{p}^\top\mathbf{f}=\mathbf{p}^\top\mathbf{f}_0+(\mathbf{G}_u^\top\mathbf{p})^\top\mathbf{u}+(\mathbf{G}_d^\top\mathbf{p})^\top\mathbf{d}$ 关于 $\mathbf{u}$ 与 $\mathbf{d}$ 完全可加分离，$\max_{\mathbf{u}}$ 与 $\min_{\mathbf{d}}$ 各自独立求取，Isaacs 条件无条件成立。但需要注意，“可加分离”只是 Isaacs 条件的充分条件而非必要条件：

<a id="ex-hj-isaacs-fail"></a>

> [!TIP]
> **例 32.1：乘性双线性耦合下 Isaacs 鞍点依然成立，非凸凹耦合方才破坏鞍点**
>
> 考察一维双线性乘性耦合系统 $\dot{x}=u\cdot d$，其中 $u\in[-1,1]$、$d\in[-1,1]$，哈密顿量被积项 $p\,u\,d$ 不可加性分离。直接按两个次序计算：
>
>
> $$
> \max_{u\in[-1,1]}\min_{d\in[-1,1]}(p\,u\,d)=\max_{u\in[-1,1]}\bigl(-|p|\,|u|\bigr)=0,\qquad
>   \min_{d\in[-1,1]}\max_{u\in[-1,1]}(p\,u\,d)=\min_{d\in[-1,1]}\bigl(|p|\,|d|\bigr)=0.
> $$
>
>
> 两式在鞍点 $(u^\star,d^\star)=(0,0)$ 处精确相等！这并非原点落入区间内部的巧合：即便将控制集平移为不含零的紧凸区间 $u\in[1,2]$，仍有 $\max_{u\in[1,2]}\min_{d\in[-1,1]}(p\,u\,d)=\max_{u\in[1,2]}(-|p|u)=-|p|$，而 $\min_{d\in[-1,1]}\max_{u\in[1,2]}(p\,u\,d)=\min_{d\in[-1,1]}\max\{pd,2pd\}=-|p|$，依然严格相等！其深层数学根源在于：任意双线性形式 $\mathbf{u}^\top\mathbf{M}(\mathbf{x},\mathbf{p})\mathbf{d}$ 固定一方时对另一方均为仿射函数，在两个紧凸集 $\mathcal{U}\times\mathcal{D}$ 上自动满足 Sion 极小极大定理的“对 $\mathbf{u}$ 拟凹、对 $\mathbf{d}$ 拟凸”前提，故鞍点必然存在。
>
> 要真正使 Isaacs 条件失效（$H^-<H^+$ 严格成立），必须破坏紧凸集上的拟凹凸结构：例如动作集离散有限（无纯策略鞍点的猜拳型博弈），或者某一方非线性进入向量场使凹凸性翻转——如 $\dot{x}=-(u-d)^2$（$u,d\in[-1,1]$，$p=1$），此时被积项 $-(u-d)^2$ 对最小化玩家 $d$ 是凹函数，逐点算得 $\max_u\min_d\bigl[-(u-d)^2\bigr]=-1 < 0 = \min_d\max_u\bigl[-(u-d)^2\bigr]$。在此类 Isaacs 失效场合，安全验证一律取下值 $H^-$（赋予扰动后手优势），保证算出的安全集绝不冒进。

与 [第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md) 的单智能体 HJB 完全一样，即使 $\mathbf{f}$ 与 $\ell$ 无穷次光滑，双曲特征线交汇仍会使 $V(\mathbf{x},t)$ 产生不可微折棱。直接沿用本卷 [定义 15.6](15_动态规划、Bellman方程、HJB与黏性解.md#def-dp-viscosity) 的黏性解定义与 [定理 15.10](15_动态规划、Bellman方程、HJB与黏性解.md#thm-dp-comparison)、[定理 15.11](15_动态规划、Bellman方程、HJB与黏性解.md#thm-dp-perron) 的比较原理框架，Evans–Souganidis 与 Mitchell–Bayen–Tomlin 定理保证了：在紧输入集 $\mathcal{U},\mathcal{D}$ 与 Lipschitz 连续向量场及初值 $\ell$ 下，[定义 32.1](#def-hj-brs-brt) 定义的值函数 $V(\mathbf{x},t)$ 是 HJI 变分不等式 [式 (32.2)](#eq-hj-brt-vi)（定常下亦即 [式 (32.3)](#eq-hj-brt-mitchell)）在 $\mathbb{R}^n\times[t,0]$ 上的**唯一一致连续（且 Lipschitz）黏性解** [Mitchell et al., 2005]。一旦求出 $V(\mathbf{x},t)$，在可微点处使外层达到最大的反馈律 $\mathbf{u}^\star(\mathbf{x},t)\in\arg\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\nabla_{\mathbf{x}}V(\mathbf{x},t)^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$ 即给出把轨迹留在鲁棒生存集内的最优对抗安全控制。

<a id="sec-hj-numerics"></a>
## 水平集网格数值方法：反向时间演化与人工粘性
解析求出 HJI 黏性解仅限于极少数一维或二阶定常系统；一般低维非线性系统需要在笛卡尔网格上用水平集有限差分法数值求解。本节严格建立反向时间演化方程与 Lax–Friedrichs（LF）数值哈密顿量，重点澄清**反向时间推进下人工粘性耗散项的正负号法则**——这是手写可达性求解器最容易引发指数级爆炸的关键环节。

<a id="sec-hj-grid"></a>
### 反向演化时间换元与 Lax–Friedrichs 数值通量
在所关心的有界状态盒域上建立 $n$ 维均匀（或逐维定步长 $\Delta x_i$）笛卡尔网格，总节点数为 $\prod_{i=1}^n N_i$。由于原始 HJI 方程 [式 (32.3)](#eq-hj-brt-mitchell) 给定的是终端时刻 $t=0$ 的值 $V(\mathbf{x},0)=\ell(\mathbf{x})$ 并向过去时刻 $t<0$ 倒推，为了使用标准正向时间积分器，我们显式引入非负**反向演化时间** $\tau\triangleq T-t$（在 $T=0$ 下即 $\tau=-t\ge 0$），记正向演化值函数为 $V(\mathbf{x},\tau)$（滥用同一字母而以自变量 $\tau\ge 0$ 标示）。由链式法则 $D_t V=-\partial_\tau V$，终值问题 [式 (32.3)](#eq-hj-brt-mitchell) 严格转化为 $\tau\ge 0$ 上的**标准正向初值问题**：

$$
\partial_\tau V(\mathbf{x},\tau)+\max\Bigl\{\,0,\ \ \widetilde{H}\bigl(\mathbf{x},\nabla_{\mathbf{x}}V(\mathbf{x},\tau)\bigr)\,\Bigr\}=0,\qquad V(\mathbf{x},0)=\ell(\mathbf{x}),
$$

其中等效初值哈密顿量定义为 $\widetilde{H}(\mathbf{x},\mathbf{p})\triangleq -H(\mathbf{x},\mathbf{p})$；移项至右端亦即

$$
\partial_\tau V(\mathbf{x},\tau)=\min\Bigl\{\,0,\ \ H\bigl(\mathbf{x},\nabla_{\mathbf{x}}V(\mathbf{x},\tau)\bigr)\,\Bigr\}\quad
  \text{（时变一般情形则在每步积分后逐点施加障碍封顶 }V\leftarrow\min\{\ell,V\}\text{）}.
$$

在网格节点 $\mathbf{x}_j$ 处，沿第 $i$ 个坐标方向分别计算一阶前向差商 $p_i^+\triangleq\frac{V(\mathbf{x}_j+\Delta x_i\mathbf{e}_i)-V(\mathbf{x}_j)}{\Delta x_i}$ 与一阶后向差商 $p_i^-\triangleq\frac{V(\mathbf{x}_j)-V(\mathbf{x}_j-\Delta x_i\mathbf{e}_i)}{\Delta x_i}$。正如本卷 [式 (15.16)](15_动态规划、Bellman方程、HJB与黏性解.md#eq-dp-LF) 针对正向初值方程 $\partial_\tau V+\widetilde{H}=0$ 所给出的，对 $\widetilde{H}$ 构造单调相容的 Lax–Friedrichs 数值通量必须**减去**人工粘性项：$\widehat{\widetilde{H}}(\mathbf{x},\mathbf{p}^+,\mathbf{p}^-)=\widetilde{H}(\mathbf{x},\frac{\mathbf{p}^++\mathbf{p}^-}{2})-\sum_{i=1}^n\alpha_i\frac{p_i^+-p_i^-}{2}$。将其代回原博弈哈密顿量 $H=-\widetilde{H}$（即出现在 $\partial_\tau V=\min\{0,\hat{H}_{\mathrm{bwd}}\}$ 右端的数值哈密顿量），负负得正——**反向时间推进右端的数值哈密顿量必须取加号人工粘性** [Osher et al., 1988; Mitchell et al., 2005]：

<a id="eq-hj-lf"></a>

$$
\boxed{\;\hat{H}_{\mathrm{bwd}}(\mathbf{x},\mathbf{p}^+,\mathbf{p}^-)
  \triangleq H\!\left(\mathbf{x},\,\frac{\mathbf{p}^++\mathbf{p}^-}{2}\right)
  + \sum_{i=1}^{n}\alpha_i\,\frac{p_i^+-p_i^-}{2},\;} \tag{32.4}
$$

其中人工粘性系数 $\alpha_i\ge\max_{\mathbf{u}\in\mathcal{U},\mathbf{d}\in\mathcal{D}}\bigl|\frac{\partial H}{\partial p_i}\bigr|=\max_{\mathbf{u},\mathbf{d}}|f_i(\mathbf{x},\mathbf{u},\mathbf{d})|$ 取第 $i$ 维状态分量在网格域（全局 LF）或当前节点邻域（局部 LF）上的最大特征传播速率上界。

<a id="sec-hj-upwind"></a>
### 特征线迎风机制与正负扩散稳定性分析
为什么不能简单地用二阶精度的中心差分 $\frac{p_i^++p_i^-}{2}=\frac{V_{j+1}-V_{j-1}}{2\Delta x_i}$ 直接代入 $H$？原因在于 HJI 方程是不含物理二阶导数的一阶双曲型偏微分方程，信息严格沿着特征线单向流动。例如一维输运方程 $\partial_\tau V+a\partial_x V=0$（$a>0$）的精确解为向右平移波 $V(x,\tau)=V_0(x-a\tau)$，某节点下一时刻的值完全由左侧上游节点决定；中心差分强行掺入右侧下游节点的信息，一旦遇到值函数折棱（梯度间断），就会在折棱两侧激发剧烈的网格尺度锯齿伪振荡，甚至收敛到违背熵条件/黏性解判据的假解（如 [例 15.1](15_动态规划、Bellman方程、HJB与黏性解.md#ex-dp-tent) 的倒帐篷函数）。

<a id="sec-hj-lf-diffusion"></a>
### 人工粘性与消失粘性正扩散的精确对应
将前向与后向差商的定义代入 [式 (32.4)](#eq-hj-lf) 的第二项，可以一眼看清为什么式中的符号**只能是加号而绝不能是减号**：

> [!NOTE]
> **推导：反向时间 Lax–Friedrichs 人工粘性的离散正扩散展开**
>
> 计算第 $i$ 维前后差商之差：
>
>
> $$
> +\frac{\alpha_i}{2}(p_i^+-p_i^-)
>   = +\frac{\alpha_i}{2}\left(\frac{V_{j+1}-V_j}{\Delta x_i}-\frac{V_j-V_{j-1}}{\Delta x_i}\right)
>   = +\underbrace{\frac{\alpha_i\,\Delta x_i}{2}}_{\varepsilon_i^{\mathrm{num}}}\,\frac{V_{j+1}-2V_j+V_{j-1}}{\Delta x_i^2}.
> $$
>
>
> 将其放入右端演化方程 $\partial_\tau V_j=\min\{0,\hat{H}_{\mathrm{bwd}}\}$，在未冻结演化区精确等价于求解带二阶正粘性项的对流—扩散方程 $\partial_\tau V = H(\mathbf{x},\nabla_{\mathbf{x}}V)+\sum_{i=1}^n\varepsilon_i^{\mathrm{num}}\frac{\partial^2 V}{\partial x_i^2}$，等效数值扩散系数为：
>
>
> <a id="eq-hj-numdiff"></a>
>
> $$
> \varepsilon_i^{\mathrm{num}} = \frac{\alpha_i\,\Delta x_i}{2} > 0. \tag{32.5}
> $$
>

这一展开式揭示了两条至关重要的结论：

1.  **兑现消失粘性极限**：当网格加密 $\Delta x_i\to 0^+$ 时，$\varepsilon_i^{\mathrm{num}}\propto\Delta x_i\to 0^+$，格式精确模拟了 [式 (15.15)](15_动态规划、Bellman方程、HJB与黏性解.md#eq-dp-vanishing) 用 $+\varepsilon\Delta V$（$\varepsilon\to 0^+$）挑出唯一物理黏性解的消失粘性过程；并且当线性平流取恰当特征速度 $\alpha_i=|a|$ 时，中心差分与人工粘性合并后恰还原为一阶精确迎风差商（参见 [图 32.2](#fig-hj-levelset-evolution)a）。配合满足单调性、稳定性与相容性的时间步进，Barles–Souganidis 定理（[定理 15.12](15_动态规划、Bellman方程、HJB与黏性解.md#thm-dp-barles)）严格保证数值解一致收敛至真黏性解。

2.  **反号即触发反向热方程爆炸**：如果编写代码时忘记 $t\to\tau=-t$ 已经翻转了时间导数符号，在 $\partial_\tau V=\min\{0,\hat{H}\}$ 中直接照抄初值问题的减号 $-\sum_i\alpha_i\frac{p_i^+-p_i^-}{2}$，右端二阶项就变成了**负扩散** $-\varepsilon_i^{\mathrm{num}}\partial_{x_i}^2 V$（不适定的反向热方程）！网格波长最高频模态的放大因子变为 $>1$，$10^{-9}$ 量级的浮点舍入误差在几十个时间步内就会放大到 $10^{12}$ 以上导致全盘崩溃；反过来，若保持减号却用正的 $\Delta t>0$ 沿物理时间 $t$ 往未来走，则危险集非但不会随时间窗扩大而外扩，反而向内萎缩归零！

<a id="fig-hj-levelset-evolution"></a>

![图 32.2](assets/fig_hj_levelset_evolution.svg)

*图 32.2：一维与二维 HJI 值函数及零水平集的反向时间演化。（a）一维对抗扰动问题（$\dot{x}=d\in[-1,1],\ \ell(x)=|x|-1$）：随反向时间从 $\tau=0$ 推进至 $\tau=0.6$，障碍记忆将区间 $[-0.6,0.6]$ 冻结在平底 $-1$，精确黏性解 $V(x,0.6)=\max(0,|x|-0.6)-1$ 的零次水平集从 $[-1,1]$ 向外扩张为 $[-1.6,1.6]$；带正人工粘性的 LF 格式在扭折点 $x=\pm 0.6$ 处平滑过渡且保证总变差不增，而缺失正粘性（或符号写反）则在扭折处激发高频锯齿振荡直至发散。（b）二维双积分器面壁刹车问题（$\dot{x}_1=x_2,\ \dot{x}_2=u\in[-1,1],\ \ell(\mathbf{x})=3-x_1$）：零水平集从 $\tau=0$ 的竖直墙线 $x_1=3$ 经 $\tau=1.0\,\mathrm{s}$ 的折线—抛物线段演化收敛至稳态生存核边界 $x_1+\frac{1}{2}\max(0,x_2)^2=3$，且对一切有限衰减因子 $\gamma\ge 0$，控制障碍值函数 $\{B_{\gamma,\infty}\ge 0\}$ 的零水平集均精确重合于该生存核边界。*

<a id="sec-hj-cfl"></a>
## 时间积分格式、CFL 条件与维数灾难
完成空间半离散后，每个网格节点上的值函数遵循常微分方程组 $\frac{\mathrm{d}V_j}{\mathrm{d}\tau}=L_j(V)\triangleq\min\bigl\{0,\,\hat{H}_{\mathrm{bwd}}(\mathbf{x}_j,\mathbf{p}_j^+,\mathbf{p}_j^-)\bigr\}$（$\tau\ge 0$）。若空间重构升级为五阶加权本质无振荡格式（WENO5），时间推进也须匹配高阶无振荡积分器。

<a id="sec-hj-tvdrk"></a>
### 三阶总变差不增 Runge–Kutta（TVD-RK3）格式
高阶普通 Runge–Kutta 格式虽对光滑解精度高，但包含负组合系数时可能在折棱附近重新引入过冲振荡。水平集求解器标准采用 Shu–Osher 三阶总变差不增（Total Variation Diminishing, TVD-RK3）显式步进格式，以步长 $\Delta\tau>0$ 从第 $n$ 步推进至第 $n+1$ 步（$\tau_{n+1}=\tau_n+\Delta\tau$）：

<a id="eq-hj-tvdrk3"></a>

$$
\begin{aligned}
  V^{(1)} &= V^{n} + \Delta\tau\,L(V^{n}),\\
  V^{(2)} &= \frac{3}{4}V^{n} + \frac{1}{4}\Bigl(V^{(1)} + \Delta\tau\,L(V^{(1)})\Bigr),\\
  V^{n+1} &= \frac{1}{3}V^{n} + \frac{2}{3}\Bigl(V^{(2)} + \Delta\tau\,L(V^{(2)})\Bigr),
\end{aligned} \tag{32.6}
$$

其中空间离散算子为 $L(V)=\min\{0,\hat{H}_{\mathrm{bwd}}\}$（若处理时变约束 $\ell(\mathbf{x},T-\tau)$，则在每个前向 Euler 子步后直接执行逐点投影 $\min\{\ell,(\cdot)\}$）。观察 [式 (32.6)](#eq-hj-tvdrk3) 的结构可知，$V^{(2)}$ 与 $V^{n+1}$ 严格是前向 Euler 算子 $I+\Delta\tau\,L$ 的正系数凸组合；由于总变差半范数 $\mathrm{TV}(V)=\sum_j|V_{j+1}-V_j|$ 是凸泛函，只要单步前向 Euler 满足单调与 TVD 稳定步长条件，整个三阶 TVD-RK3 就严格继承总变差不增性质：$\mathrm{TV}(V^{n+1})\le\mathrm{TV}(V^n)$。

<a id="sec-hj-cfl-derive"></a>
### 多维 CFL 稳定性条件的严格推导
显式步长 $\Delta\tau$ 允许取多大，由 Courant–Friedrichs–Lewy（CFL）数值依赖域条件严格界定。先看一维线性方程 $\partial_\tau V+a\partial_x V=0$（$a>0$，故 $\widetilde{H}(p)=ap$，$H(p)=-ap$，$\alpha_1=a$）：代入 [式 (32.4)](#eq-hj-lf) 得 $\hat{H}_{\mathrm{bwd}}=-a\frac{p^++p^-}{2}+\frac{a}{2}(p^+-p^-)=-a p^-$，前向 Euler 一步更新为

<a id="eq-hj-cfl-1d"></a>

$$
V_j^{n+1} = V_j^n - \frac{a\,\Delta\tau}{\Delta x}\bigl(V_j^n-V_{j-1}^n\bigr)
  = (1-\nu)V_j^n + \nu\,V_{j-1}^n,\qquad \nu\triangleq\frac{a\,\Delta\tau}{\Delta x}. \tag{32.7}
$$

[式 (32.7)](#eq-hj-cfl-1d) 右端是相邻节点值的仿射组合：当且仅当 Courant 数满足 $0\le\nu\le 1$ 时，两个权重 $(1-\nu)$ 与 $\nu$ 同时非负，更新算子成为保序单调的**凸内插**，立得极值原理 $\min_k V_k^n\le V_j^{n+1}\le\max_k V_k^n$ 与总变差不增 $\mathrm{TV}(V^{n+1})\le\mathrm{TV}(V^n)$；一旦 $\nu>1$，系数 $(1-\nu)<0$ 使内插翻转为外推，物理特征线单步跨距 $a\Delta\tau>\Delta x$ 飞出差分模板之外，高频误差按 $|1-2\nu|^n$ 指数爆炸。

推广到 $n$ 维网格上的 Lax–Friedrichs 格式 [式 (32.4)](#eq-hj-lf)，将 $V_j^{n+1}=V_j^n+\Delta\tau\,\hat{H}_{\mathrm{bwd}}$ 对自身节点值 $V_j^n$ 求偏导：前向与后向差商的中心平均项不含 $V_j^n$，粘性项贡献 $-\Delta\tau\sum_{i=1}^n\frac{\alpha_i}{\Delta x_i}V_j^n$。要使格式关于 $V_j^n$ 及全部相邻节点单调非减（$\frac{\partial V_j^{n+1}}{\partial V_j^n}=1-\Delta\tau\sum_{i=1}^n\frac{\alpha_i}{\Delta x_i}\ge 0$），必须满足**多维联合 CFL 条件**：

<a id="eq-hj-cfl-nd"></a>

$$
\boxed{\;\Delta\tau\sum_{i=1}^{n}\frac{\alpha_i}{\Delta x_i}\le 1
  \quad\Longleftrightarrow\quad
  \Delta\tau\le\left(\sum_{i=1}^{n}\frac{\alpha_i}{\Delta x_i}\right)^{-1}.\;} \tag{32.8}
$$

工程求解器通常在每拍动态统计全域最大特征速率 $\alpha_i$，乘安全裕度系数 $0.8$ 自适应设定 $\Delta\tau=0.8\big/\sum_{i=1}^n(\alpha_i/\Delta x_i)$。

<a id="sec-hj-curse"></a>
### 网格维数灾难与开源求解器谱系
笛卡尔网格法虽然拥有严格的黏性解收敛保证，但节点总数 $M=\prod_{i=1}^n N_i$ 随状态维数 $n$ 呈指数爆炸（量化规模见 [表 32.3](#tab-hj-curse)），加之将每维分辨率加密 $2$ 倍不仅使空间点数乘 $2^n$，还通过 [式 (32.8)](#eq-hj-cfl-nd) 迫使时间步长 $\Delta\tau$ 减半，总浮点运算量激增 $2^{n+1}$ 倍！

<a id="tab-hj-curse"></a>

*表 32.3：笛卡尔网格水平集方法的存储规模随状态维数增长表（双精度 float64，每节点 8 字节）*

| 状态空间维数 $n$ | 每维网格点数 $N_i$ | 总网格节点数 | 单张值函数数组内存 |
|:--:|:--:|:--:|:--:|
| 2 | 100 | $1.0\times 10^{4}$ | 80 KB |
| 3 | 100 | $1.0\times 10^{6}$ | 8 MB |
| 4 | 100 | $1.0\times 10^{8}$ | 800 MB |
| 5 | 50 | $3.1\times 10^{8}$ | 2.5 GB |
| 6 | 40 | $4.1\times 10^{9}$ | 32.8 GB |
| 7 | 30 | $2.2\times 10^{10}$ | 175 GB |

受此硬约束限制，直接网格求解 HJI 方程的实用上限约为 $n\le 5\sim 6$（成熟开源工具链包括经典的 MATLAB 工具箱 ToolboxLS / helperOC、C++/CUDA 加速库 BEACLS，以及基于 JAX 自动向量化与即时编译的现代库 `hj_reachability` 与基于异构编译的 `optimized_dp`）。更高维系统的可达性验证必须依靠下文两节介绍的神经函数逼近（[第 32.6 节](#sec-hj-deepreach)）或相对动力学低维分解（[第 32.7 节](#sec-hj-frameworks)）。

<a id="sec-hj-vs-hjb"></a>
### HJI 方程与单智能体 HJB 方程的结构对照
将本章建立的 HJI 变分不等式与本卷第三部 [第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md) 的单智能体 HJB 方程并置对照（[表 32.4](#tab-hj-hjb-hji)），可以看到二者共享同一套一阶非线性偏微分方程黏性解底座与单调迎风数值机器，仅在对抗玩家、代价泛函形态与障碍记忆算子三处存在精确对应。

<a id="tab-hj-hjb-hji"></a>

*表 32.4：单智能体最优控制 HJB（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)）与对抗可达性 HJI（本章）的三维结构对照*

| 结构要素 | 单智能体 HJB（[第 15 章](15_动态规划、Bellman方程、HJB与黏性解.md)） | 安全可达性 HJI-VI（本章） |
|:---|:---|:---|
| 输入与对抗项 | 仅控制输入 $\mathbf{u}\in\mathcal{U}$ | 控制 $\mathbf{u}\in\mathcal{U}$ 对抗最坏扰动 $\mathbf{d}\in\mathcal{D}$ |
| 轨迹泛函形态 | 积分累积代价 $\int_t^T L\,\mathrm{d}s+\Phi(\mathbf{x}(T))$ | 全窗逐点下确界 $\min_{s\in[t,T]}\ell(\mathbf{x}(s))$ |
| 偏微分方程形式 | $D_t V+\min_{\mathbf{u}}\{L+\nabla_{\mathbf{x}}V^\top\mathbf{f}\}=0$ | $\min\{\ell-V,\ D_t V+\max_{\mathbf{u}}\min_{\mathbf{d}}\nabla_{\mathbf{x}}V^\top\mathbf{f}\}=0$ |

<a id="sec-hj-cbvf"></a>
## 控制障碍值函数（CBVF）
经典 HJ 可达性值函数 $V(\mathbf{x},t)$（对应下文 $\gamma=0$）虽然精确刻画了最大鲁棒安全集，但直接拿它的稳态解 $V_\infty(\mathbf{x})$ 在线控制有一个突出的工程痛点：在安全集内部未触及障碍封顶的区域，稳态方程要求 $\max_{\mathbf{u}}\min_{\mathbf{d}}\nabla_{\mathbf{x}}V_\infty^\top\mathbf{f}=0$，即要求安全值函数沿轨迹**寸步不降**（$\dot{V}_\infty\ge 0$）！这迫使控制器即便在远离边界的安全区腹地也早早拒绝靠近边界的名义任务指令，或者采用“内部完全不管、贴到零水平集边界最后一刻猛打满舵（bang-bang）”的剧烈切换策略。

反观 [第 19 章](19_控制屏障函数与安全关键控制.md) 的控制屏障函数（CBF），线性衰减不等式 $\dot{h}\ge -\gamma h$（$\gamma>0$）允许状态在安全集内部（$h>0$）平缓顺滑地驶向边界，只在临近边界（$h\to 0^+$）时渐进收紧制动。Choi、Lee、Sreenath、Tomlin 与 Herbert（CDC 2021）提出的**控制障碍值函数**（Control Barrier-Value Function, CBVF）通过引入指数折扣权重 $\gamma\ge 0$，将这两套机制严丝合缝地统一进同一个变分不等式之中 [Choi et al., 2021]，同时为 [第 19 章](19_控制屏障函数与安全关键控制.md) 的桥接式（[式 (19.21)](19_控制屏障函数与安全关键控制.md#eq-cbvf)）提供严格的理论主证。

<a id="sec-hj-cbvf-vi"></a>
### 带指数衰减因子的 HJI 变分不等式与定常截断等价性
固定终端时刻 $T=0$，对任意给定的衰减率参数 $\gamma\ge 0$ 与初始时刻 $t\le 0$，将 [定义 32.1](#def-hj-brs-brt) 全窗极小距离泛函中的瞬时距离乘上正指数权因子 $\mathrm{e}^{\gamma(s-t)}$，定义**控制障碍值函数** $B_\gamma:\mathbb{R}^n\times(-\infty,0]\to\mathbb{R}$ [Choi et al., 2021]：

$$
B_\gamma(\mathbf{x},t)\triangleq\inf_{\boldsymbol{\xi}_d\in\Xi_{[t,0]}}\sup_{\mathbf{u}(\cdot)\in\mathbb{U}_{[t,0]}}\ \min_{s\in[t,0]}\mathrm{e}^{\gamma(s-t)}\,\ell\bigl(\boldsymbol{\zeta}(s;\mathbf{x},t,\mathbf{u}(\cdot),\boldsymbol{\xi}_d[\mathbf{u}])\bigr).
$$

沿时间区间 $[t,t+h]$ 拆分 $\min_{s\in[t,0]}\mathrm{e}^{\gamma(s-t)}\ell(\mathbf{x}(s))=\min\bigl\{\ell(\mathbf{x}),\ \mathrm{e}^{\gamma h}\min_{s\in[t+h,0]}\mathrm{e}^{\gamma(s-(t+h))}\ell(\mathbf{x}(s))\bigr\}$，利用一阶展开 $\mathrm{e}^{\gamma h}B_\gamma(\mathbf{x}(t+h),t+h)=B_\gamma(\mathbf{x},t)+h\bigl[D_t B_\gamma+\nabla_{\mathbf{x}}B_\gamma^\top\mathbf{f}+\gamma B_\gamma\bigr]+o(h)$ 并重走 [第 32.2.2 节](#sec-hj-dpp-obstacle) 的动态规划极限（Choi 等 2021 定理 3 [Choi et al., 2021]），即证得 $B_\gamma(\mathbf{x},t)$ 是如下**折扣 HJI 变分不等式**的唯一 Lipschitz 连续黏性解：

<a id="eq-hj-cbvf"></a>

$$
\boxed{\;0=\min\Bigl\{\,\ell(\mathbf{x})-B_\gamma(\mathbf{x},t),\ \ D_t B_\gamma(\mathbf{x},t)+\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\nabla_{\mathbf{x}}B_\gamma(\mathbf{x},t)^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})+\gamma\,B_\gamma(\mathbf{x},t)\,\Bigr\},\quad B_\gamma(\mathbf{x},0)=\ell(\mathbf{x}).\;} \tag{32.9}
$$

与未折扣的 [式 (32.2)](#eq-hj-brt-vi) 相比，[式 (32.9)](#eq-hj-cbvf) 仅在哈密顿量分支中多出一项 $+\gamma B_\gamma$，而这恰恰是线性类 $\mathcal{K}$ 屏障衰减项 $\alpha(B)=\gamma B$ 在偏微分算子中的精确内嵌！

> [!NOTE]
> **注：定常前提下 Mitchell 截断形式与双侧变分不等式的等价性**
>
> 在部分文献与数值实现中，CBVF 方程也被写成类 Mitchell 的单截断形式：$D_t B_\gamma+\min\bigl\{0,\,\max_{\mathbf{u}}\min_{\mathbf{d}}\nabla_{\mathbf{x}}B_\gamma^\top\mathbf{f}+\gamma B_\gamma\bigr\}=0$，终值 $B_\gamma(\mathbf{x},0)=\ell(\mathbf{x})$。需要明确其成立前提：**当系统动力学 $\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$ 与约束函数 $\ell(\mathbf{x})$ 均为定常（不显式依赖时间 $t$）时，该截断形式与双侧变分不等式 [式 (32.9)](#eq-hj-cbvf) 严格等价，给出同一个唯一黏性解**。证明只需两句话：在定常系统与定常 $\ell$ 下，权因子 $\mathrm{e}^{\gamma(s-t)}$ 仅依赖相对经过时间 $\tau'=s-t\in[0,-t]$，故 $B_\gamma(\mathbf{x},t)=\inf_{\boldsymbol{\xi}_d}\sup_{\mathbf{u}}\min_{\tau'\in[0,-t]}\mathrm{e}^{\gamma\tau'}\ell(\mathbf{x}(\tau'))$ 随视域 $|t|$ 延长单调非增，即 $D_t B_\gamma(\mathbf{x},t)\ge 0$ 恒成立；于是在 $B_\gamma<\ell$ 处由 [式 (32.9)](#eq-hj-cbvf) 得 $H+\gamma B_\gamma=-D_t B_\gamma\le 0$，截断算子 $\min\{0,H+\gamma B_\gamma\}$ 精确取到 $H+\gamma B_\gamma$，而在 $B_\gamma=\ell$ 处两式同样给出 $D_t B_\gamma=0$ 且 $H+\gamma B_\gamma\ge 0$。若系统动力学或移动障碍 $\ell(\mathbf{x},t)$ 显式时变（可能出现 $D_t\ell<0$），则必须以普遍成立的变分不等式 [式 (32.9)](#eq-hj-cbvf) 为准。

<a id="sec-hj-cbvf-spectrum"></a>
### 零超水平集精确不变性与在线鲁棒 CBVF-QP
关于参数 $\gamma$ 的作用，必须澄清一个极易产生的误解：**引入正衰减率 $\gamma>0$ 绝不会令零超水平集安全边界收缩变保守**！相反，对一切有限 $\gamma\ge 0$，CBVF 的零超水平集精确保持不变：

<a id="prop-hj-cbvf-zero"></a>

> [!NOTE]
> **命题 32.1：$\gamma=0$ 退化为经典 HJ 可达值函数**
>
> 当 $\gamma=0$ 时，[式 (32.9)](#eq-hj-cbvf) 直接退化为未折扣的 HJI 变分不等式 [式 (32.2)](#eq-hj-brt-vi)，$B_0(\mathbf{x},t)\equiv V(\mathbf{x},t)$，其零超水平集 $\{B_0(\cdot,t)\ge 0\}=\mathcal{S}(t,0)$ 为时间窗 $[t,0]$ 上的精确鲁棒生存集（稳态 $t\to -\infty$ 即为最大鲁棒控制不变集/生存核 $\mathcal{S}_\infty$）。

<a id="prop-hj-cbvf-inf"></a>

> [!NOTE]
> **命题 32.2：值函数随 $\gamma$ 的分侧单调性与 $\gamma\to\infty$ 极限形态**
>
> 固定任意 $(\mathbf{x},t)\in\mathbb{R}^n\times(-\infty,0]$：
>
> 1.  在**鲁棒安全侧**（$\mathbf{x}\in\mathcal{S}(t,0)$，即 $B_0(\mathbf{x},t)\ge 0$）：对任意 $0\le\gamma_1\le\gamma_2<\infty$，恒有 $0\le B_0(\mathbf{x},t)\le B_{\gamma_1}(\mathbf{x},t)\le B_{\gamma_2}(\mathbf{x},t)\le\ell(\mathbf{x})$（随 $\gamma$ **单调非减**并被 $\ell(\mathbf{x})$ 封顶）；在严格内部 $\mathrm{int}\,\mathcal{S}(t,0)$ 上，当 $\gamma\to+\infty$ 时，未来时刻 $s>t$ 的正值被 $\mathrm{e}^{\gamma(s-t)}\to+\infty$ 放大，使下确界推向初始时刻 $s=t$，故 $B_\gamma(\mathbf{x},t)\to\ell(\mathbf{x})$。
>
> 2.  在**不安全必撞侧**（$\mathbf{x}\notin\mathcal{S}(t,0)$，即 $B_0(\mathbf{x},t)<0$）：对任意 $0\le\gamma_1\le\gamma_2<\infty$，恒有 $B_{\gamma_2}(\mathbf{x},t)\le B_{\gamma_1}(\mathbf{x},t)\le B_0(\mathbf{x},t)<0$（随 $\gamma$ **单调非增**变得更负）；若首次跌破零发生在严格未来时刻 $s^\star>t$，则当 $\gamma\to+\infty$ 时 $B_\gamma(\mathbf{x},t)\to -\infty$（从而在非不变原始边界 $\{\ell\ge 0\}\setminus\mathcal{S}_\infty$ 处形成陡降悬崖，见下文双积分器算例）。

> [!NOTE]
> **证明**
>
> 由于积分区间内恒有 $s-t\ge 0$，对 $0\le\gamma_1\le\gamma_2$ 有 $1\le\mathrm{e}^{\gamma_1(s-t)}\le\mathrm{e}^{\gamma_2(s-t)}$。若 $\mathbf{x}\in\mathcal{S}(t,0)$，存在控制策略抵抗最坏扰动使全程 $\ell(\mathbf{x}(s))\ge 0$，非负量乘更大的正权重不减，且在 $s=t$ 处恒取 $\mathrm{e}^0\ell(\mathbf{x})=\ell(\mathbf{x})$，故 $0\le B_{\gamma_1}\le B_{\gamma_2}\le\ell(\mathbf{x})$；若 $\mathbf{x}\in\mathrm{int}\,\mathcal{S}(t,0)$，轨迹在 $[t,0]$ 上有严格正下界 $\underline{\ell}>0$，对任意 $\delta>0$，区间 $[t+\delta,0]$ 上的加权值至少为 $\mathrm{e}^{\gamma\delta}\underline{\ell}$，当 $\gamma$ 充分大时超过 $\ell(\mathbf{x})$，最小值被迫落在 $[t,t+\delta]$ 内，由连续性令 $\delta\to 0^+$ 得 $\lim_{\gamma\to\infty}B_\gamma(\mathbf{x},t)=\ell(\mathbf{x})$。反之，若 $B_0(\mathbf{x},t)<0$，对任意控制都存在时刻 $s^\star\in[t,0]$ 使 $\ell(\mathbf{x}(s^\star))\le B_0(\mathbf{x},t)+\varepsilon<0$，负值乘更大的权重 $\mathrm{e}^{\gamma_2(s^\star-t)}\ge\mathrm{e}^{\gamma_1(s^\star-t)}\ge 1$ 单调变得更负。

<a id="thm-hj-cbvf"></a>

> [!WARNING]
> **定理 32.1：CBVF 核心性质定理，Choi et al.\ 2021 命题 2、定理 3 与命题 3**
>
> 设系统定常且约束函数 $\ell$ 定常，对一切有限衰减率 $\gamma\ge 0$，[式 (32.9)](#eq-hj-cbvf) 的唯一黏性解 $B_\gamma(\mathbf{x},t)$ 及其无限时域稳态极限 $B_{\gamma,\infty}(\mathbf{x})\triangleq\lim_{t\to -\infty}B_\gamma(\mathbf{x},t)$（在安全集邻域有限）满足 [Choi et al., 2021]：
>
> 1.  **零超水平集与 $\gamma$ 无关（精确生存核恢复）**：对一切 $t\le 0$ 及一切有限 $\gamma\ge 0$，零超水平集恒等：
>
>
> $$
> \bigl\{\mathbf{x}\in\mathbb{R}^n:\ B_\gamma(\mathbf{x},t)\ge 0\bigr\} \equiv \bigl\{\mathbf{x}\in\mathbb{R}^n:\ B_0(\mathbf{x},t)\ge 0\bigr\} = \mathcal{S}(t,0);
> $$
>
>
>     特别地，稳态零超水平集 $\{B_{\gamma,\infty}(\mathbf{x})\ge 0\}\equiv\mathcal{S}_\infty$ 精确等于最大鲁棒控制不变集（生存核）。
>
> 2.  **零水平集正向不变性与在线鲁棒 CBVF-QP 可行性**：在稳态生存核 $\{B_{\gamma,\infty}(\mathbf{x})\ge 0\}$ 内一切可微点处，$B_{\gamma,\infty}$ 满足鲁棒控制屏障不等式
>
>
> $$
> \max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\nabla_{\mathbf{x}}B_{\gamma,\infty}(\mathbf{x})^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d}) \ge -\gamma\,B_{\gamma,\infty}(\mathbf{x});
> $$
>
>
>     对于控制仿射系统 $\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})=\mathbf{f}_0(\mathbf{x})+\mathbf{G}_u(\mathbf{x})\mathbf{u}+\mathbf{G}_d(\mathbf{x})\mathbf{d}$ 与凸多面体/椭球输入集 $\mathcal{U}$，在线**鲁棒 CBVF-QP 安全滤波器**
>
>
> $$
> \mathbf{u}^\star(\mathbf{x})=\arg\min_{\mathbf{u}\in\mathcal{U}}\frac{1}{2}\|\mathbf{u}-\mathbf{u}_{\mathrm{nom}}(\mathbf{x})\|_2^2
>     \quad\text{s.t.}\quad \nabla_{\mathbf{x}}B_{\gamma,\infty}^\top\mathbf{f}_0+\nabla_{\mathbf{x}}B_{\gamma,\infty}^\top\mathbf{G}_u\mathbf{u}+\min_{\mathbf{d}\in\mathcal{D}}\bigl(\nabla_{\mathbf{x}}B_{\gamma,\infty}^\top\mathbf{G}_d\mathbf{d}\bigr)\ge -\gamma\,B_{\gamma,\infty}(\mathbf{x})
> $$
>
>
>     在可微点处处可行，并严格保证**零超水平集 $\{B_{\gamma,\infty}\ge 0\}$** 在任意容许扰动下鲁棒正向不变。

> [!NOTE]
> **证明**
>
> 性质 1 直接源于指数因子 $\mathrm{e}^{\gamma(s-t)}>0$ 在紧区间 $s\in[t,0]$ 上严格为正且有正下界（$\ge 1$）与有限上界（$\le\mathrm{e}^{\gamma|t|}$）：一条轨迹全程满足 $\ell(\mathbf{x}(s))\ge 0$ 当且仅当全程满足 $\mathrm{e}^{\gamma(s-t)}\ell(\mathbf{x}(s))\ge 0$，两者的零分界线分毫不差。性质 2 由稳态变分不等式（$D_t B_{\gamma,\infty}=0$）的第二支非负性直接读出：$H(\mathbf{x},\nabla_{\mathbf{x}}B_{\gamma,\infty})+\gamma B_{\gamma,\infty}\ge 0$，从而至少存在一个容许输入 $\mathbf{u}\in\mathcal{U}$ 使 QP 线性不等式成立；在零水平集边界 $B_{\gamma,\infty}(\mathbf{x})=0$ 处右端 $-\gamma B_{\gamma,\infty}=0$，退化为 $\dot{B}_{\gamma,\infty}\ge 0$ 的 Nagumo 切锥正向不变条件（[定理 19.4](19_控制屏障函数与安全关键控制.md#thm-cbf-main)）。

> [!CAUTION]
> **陷阱：正向不变性专属于零超水平集 $\{B_\gamma\ge 0\}$，严禁对负阈值水平集做截断**
>
> 当 $\gamma=0$ 时，经典 HJI 方程不含 $V$ 本身的零阶项，若给 $\ell(\mathbf{x})$ 加上常数偏移 $-c$，整个值函数随之刚性平移 $-c$，因此经典可达性的任意水平集 $\{B_{0,\infty}\ge c\}$ 对应膨胀/收缩距离后的不变集。然而**一旦 $\gamma>0$，方程中出现显式线性项 $+\gamma B_\gamma$，平移不变性彻底消失**！在负值区 $B_{\gamma,\infty}(\mathbf{x})=c<0$ 处，不等式右端 $-\gamma c>0$ 严格为正，而稳态 PDE 分支满足 $\dot{B}_{\gamma,\infty}=-\gamma c>0$ 或被障碍支截断，负超水平集 $\{B_{\gamma,\infty}\ge c\}$（$c<0$）根本不再是控制不变集！因此使用 CBVF 时，安全边界必须锁定在零水平集 $\{B_\gamma=0\}$ 上（若需几何安全余量，必须在求解 PDE 之前把余量减进初值函数 $\tilde{\ell}(\mathbf{x})=\ell(\mathbf{x})-\delta_{\mathrm{margin}}$ 里，绝不可事后取负阈值水平集）。

不同 $\gamma$ 取值对值函数形状、在线滤波行为与数值特性的影响汇总于 [表 32.5](#tab-hj-cbvf-spectrum)。

<a id="tab-hj-cbvf-spectrum"></a>

*表 32.5：CBVF 衰减率参数 $\gamma$ 的连续谱效应对照表*

| 衰减率 $\gamma$ | 零超水平集 $\{B_{\gamma,\infty}\ge 0\}$ | 安全集内部值函数与在线滤波行为 | 边界梯度与数值特性 |
|:---|:---|:---|:---|
| $\gamma=0$ | 精确最大鲁棒不变集 $\mathcal{S}_\infty$ | 内部平坦，要求 $\dot{B}_0\ge 0$，过早干预或边界突变 | 边界斜率缓和，稳态收敛慢 |
| 适中 $\gamma\in(0,2]$ | **完全相同**（精确等于 $\mathcal{S}_\infty$） | 允许安全腹地自由巡航、推迟急刹触发（留出控制裕度时平滑过渡） | 兼顾光滑梯度与较快收敛 |
| 很大 $\gamma\gg 1$ | **完全相同**（精确等于 $\mathcal{S}_\infty$） | 内部贴近几何距离 $\ell(\mathbf{x})$，直到贴近边界才急刹 | 生存核边界陡峭成悬崖，网格难分辨 |
| 手设 $\ell$ 充当 CBF | 仅在 $\mathcal{S}_\infty=\{\ell\ge 0\}$ 时合法 | 若 $\{\ell\ge 0\}\supsetneq\mathcal{S}_\infty$，踏入夹层后 QP 无可行解撞墙 | 无需离线解 PDE，但无可行性保证 |

<a id="sec-hj-cbvf-1d"></a>
### 双积分器面壁刹车的双侧完整解析算例
如果只在一阶系统（如 $\dot{x}=u+d$）上看 CBVF，只要最大控制速率压过扰动，整个几何半空间 $\{x\le 3\}$ 本身就是控制不变集，安全侧处处由障碍封顶支给出 $B_{\gamma,\infty}(x)\equiv 3-x$，看不出惯性制动与 $\gamma$ 改变内部斜率的真正威力。下面我们用经典的**二阶双积分器面壁刹车系统**，在相平面 $\mathbb{R}^2$ 的**安全侧与越界必撞侧两边**完整推导出稳态 CBVF 的精确初等闭式解，并逐区验证变分不等式。

<a id="ex-hj-cbvf-double-int"></a>

> [!TIP]
> **例 32.2：双积分器面壁刹车全平面稳态 CBVF 的双侧闭式解与验证**
>
> 设墙壁位于 $x_1=3$，小车状态为位置与速度 $\mathbf{x}=[x_1,x_2]^\top\in\mathbb{R}^2$，动力学为 $\dot{x}_1=x_2$、$\dot{x}_2=u\in[-1,1]$（无外扰，最大制动减速度为 $u=-1$），几何安全距离函数为 $\ell(\mathbf{x})=3-x_1$（危险集为越墙区 $\{x_1>3\}$）。
>
> **第一步：化归为一维轨迹极值并求驻点。** 从任意初态 $(x_1,x_2)\in\mathbb{R}^2$ 出发，在任意控制 $u(\cdot)\in[-1,1]$ 下，经过时间 $\tau\ge 0$ 后的位置满足 $x_1(\tau)\ge x_1+x_2\tau-\frac{1}{2}\tau^2$，且当且仅当全程施加最大制动 $u(\tau)\equiv -1$ 时对一切 $\tau\ge 0$ 同时取等号。由于 $\mathrm{e}^{\gamma\tau}>0$ 严格保序，全程全力制动 $u(\tau)\equiv -1$ 在**全平面每一点（无论安全侧还是越界侧）**都是最大化 $\min_{\tau\ge 0}\mathrm{e}^{\gamma\tau}(3-x_1(\tau))$ 的全局最优控制！定义轨迹加权函数：
>
>
> $$
> \varphi_\gamma(\tau;x_1,x_2)\triangleq\mathrm{e}^{\gamma\tau}\left(3-x_1-x_2\tau+\frac{1}{2}\tau^2\right),\qquad \tau\ge 0.
> $$
>
>
> 注意当 $\tau\to+\infty$ 时，二次项 $+\frac{1}{2}\tau^2$ 主导使 $\varphi_\gamma(\tau)\to +\infty$，因此无限时域稳态值函数 $B_{\gamma,\infty}(x_1,x_2)=\min_{\tau\ge 0}\varphi_\gamma(\tau;x_1,x_2)$ 在整个 $\mathbb{R}^2$ 平面上处处有限且可达！
>
> 当 $\gamma=0$ 时，$\varphi_0(\tau)=3-x_1-x_2\tau+\frac{1}{2}\tau^2$：若 $x_2\le 0$（静止或后退），最小值在 $\tau^\star=0$ 处取到 $3-x_1$；若 $x_2>0$（冲向墙壁），最小值在刹停时刻 $\tau^\star=x_2>0$ 处取到 $3-x_1-\frac{1}{2}x_2^2$。合起来得经典稳态可达值函数 $B_{0,\infty}(x_1,x_2)=3-x_1-\frac{1}{2}\max(0,x_2)^2$，生存核为 $\mathcal{S}_\infty=\{(x_1,x_2):x_1+\frac{1}{2}\max(0,x_2)^2\le 3\}$（见 [图 32.2](#fig-hj-levelset-evolution)b）。
>
> 当 $\gamma>0$ 时，对 $\tau$ 求导并提取正因子 $\frac{1}{2}\mathrm{e}^{\gamma\tau}$：
>
>
> $$
> \frac{\mathrm{d}\varphi_\gamma}{\mathrm{d}\tau}
>   = \frac{\mathrm{e}^{\gamma\tau}}{2}\Bigl[\gamma\tau^2+2(1-\gamma x_2)\tau+2\bigl(\gamma(3-x_1)-x_2\bigr)\Bigr].
> $$
>
>
> 计算方括号内二次三项式的约化判别式，一次交叉项 $-2\gamma x_2$ 与 $+2\gamma x_2$ 恰好抵消：
>
>
> $$
> \Delta_\gamma(x_1,x_2)\triangleq (1-\gamma x_2)^2-2\gamma\bigl(\gamma(3-x_1)-x_2\bigr)
>   = 1-2\gamma^2\left(3-x_1-\frac{1}{2}x_2^2\right).
> $$
>
>
> 由于二次项首项系数 $+\gamma>0$，导数符号遵循“正 $\to$ 负 $\to$ 正”，故较大实根
>
>
> $$
> \tau^\star(x_1,x_2)\triangleq x_2 - \frac{1-\sqrt{\Delta_\gamma(x_1,x_2)}}{\gamma}
> $$
>
>
> 是 $\varphi_\gamma(\tau)$ 在实轴上的唯一局部极小值点（较小实根为局部极大值点）！利用驻点处 $\varphi_\gamma'(\tau^\star)=0$ 消去括号内的二次式 $3-x_1-x_2\tau^\star+\frac{1}{2}(\tau^\star)^2=\frac{x_2-\tau^\star}{\gamma}=\frac{1-\sqrt{\Delta_\gamma}}{\gamma^2}$，得驻点函数值 $\varphi_\gamma(\tau^\star)=\frac{1-\sqrt{\Delta_\gamma}}{\gamma^2}\mathrm{e}^{\gamma\tau^\star}$。比较端点 $\tau=0$（值为 $\ell(\mathbf{x})=3-x_1$）与内点 $\tau^\star>0$，即得**全平面 $\mathbb{R}^2$ 统一精确闭式解**：
>
>
> $$
> B_{\gamma,\infty}(x_1,x_2)=
>   \begin{cases}
>     \min\!\left\{\,3-x_1,\ \ \dfrac{1-\sqrt{\Delta_\gamma(x_1,x_2)}}{\gamma^2}\,\mathrm{e}^{\gamma x_2-1+\sqrt{\Delta_\gamma(x_1,x_2)}}\,\right\}, & \text{若 }\Delta_\gamma(x_1,x_2)>0\text{ 且 }\tau^\star(x_1,x_2)>0,\\[8pt]
>     3-x_1, & \text{其余所有点 }(x_1,x_2)\in\mathbb{R}^2.
>   \end{cases}
> $$
>
>
> **第二步：安全侧与越界侧双边物理分区检验。** 对照上述闭式公式，全平面清晰划分为安全侧与越界必撞侧四个物理子区：
>
> 1.  **安全侧・障碍封顶区**（$x_1\le 3$ 且 $x_2\le 0$，或 $x_2>0$ 但离墙足够远使 $\min_\tau\varphi_\gamma$ 在 $\tau=0$ 取到）：此时 $B_{\gamma,\infty}(x_1,x_2)=3-x_1=\ell(\mathbf{x})\ge 0$。代入稳态变分不等式 [式 (32.9)](#eq-hj-cbvf)：第一支 $\ell-B_{\gamma,\infty}=0$ 激活；第二支 $H+\gamma B_{\gamma,\infty}=-x_2+1\cdot 0+\gamma(3-x_1)=\gamma(3-x_1)-x_2\ge 0$ 非负互补成立！
>
> 2.  **安全侧・近墙制动衰减区**（$x_2>0$，$0\le 3-x_1-\frac{1}{2}x_2^2<\frac{1}{2\gamma^2}$ 且内点值小于 $3-x_1$）：此时 $\Delta_\gamma\in(0,1]$，$\tau^\star>0$，且 $0\le B_{\gamma,\infty}=\varphi_\gamma(\tau^\star)<3-x_1$。直接求偏导得 $\partial_{x_1}B_{\gamma,\infty}=-\mathrm{e}^{\gamma\tau^\star}<0$、$\partial_{x_2}B_{\gamma,\infty}=-\tau^\star\mathrm{e}^{\gamma\tau^\star}<0$，代入第二支 PDE：
>
>
> $$
> x_2\,\partial_{x_1}B_{\gamma,\infty}+\max_{u\in[-1,1]}(u\,\partial_{x_2}B_{\gamma,\infty})+\gamma B_{\gamma,\infty}
>     = (-x_2+\tau^\star)\mathrm{e}^{\gamma\tau^\star}+\frac{1-\sqrt{\Delta_\gamma}}{\gamma}\mathrm{e}^{\gamma\tau^\star}\equiv 0!
> $$
>
>
>     在生存核抛物线边界 $3-x_1-\frac{1}{2}x_2^2=0$（$x_2>0$）上，$\Delta_\gamma\equiv 1$，$\sqrt{\Delta_\gamma}=1$，分子 $1-\sqrt{\Delta_\gamma}=0$——**对一切 $\gamma>0$，$B_{\gamma,\infty}$ 在抛物线 $x_1+\frac{1}{2}x_2^2=3$ 上恒精确取零**！
>
> 3.  **越界必撞侧・高速冲墙或墙后慢退内点极值区**（两类必败点：① 尚在墙前 $x_1\le 3$ 但初速过大 $x_1+\frac{1}{2}x_2^2>3$，此时 $\Delta_\gamma>1$，$\sqrt{\Delta_\gamma}>1$，必有 $\tau^\star>x_2>0$ 且 $\varphi_\gamma(\tau^\star)<0\le 3-x_1$；② 已在墙后 $x_1>3$，且满足 $x_2>0$ 或虽在后退 $x_2\le 0$ 但退速慢于指数膨胀率 $-x_2<\gamma(x_1-3)$，使 $\varphi_\gamma'(0)=\gamma(3-x_1)-x_2<0$）：这两类点均在内点 $\tau^\star>0$ 取到严格负的全局极小值 $B_{\gamma,\infty}=\frac{1-\sqrt{\Delta_\gamma}}{\gamma^2}\mathrm{e}^{\gamma\tau^\star}<3-x_1$，且同样逐点精确满足稳态 PDE $x_2\partial_{x_1}B_{\gamma,\infty}-\partial_{x_2}B_{\gamma,\infty}+\gamma B_{\gamma,\infty}=0$！
>
> 4.  **越界侧・墙后高速退出封顶区**（已在墙后 $x_1>3$，且后退速度足够快使 $-x_2\ge\gamma(x_1-3)$，即 $\varphi_\gamma'(0)\ge 0$）：此时 $\tau^\star\le 0$，$\varphi_\gamma(\tau)$ 在 $[0,\infty)$ 上单调递增，最小值就在初始越界点 $\tau=0$ 取到：$B_{\gamma,\infty}(x_1,x_2)=3-x_1<0$，障碍封顶支激活且第二支 $\gamma(3-x_1)-x_2\ge 0$ 互补成立！
>
> **第三步：双侧代表点数值对照。** 固定前冲速度截面 $x_2=2$（生存核抛物线边界位于 $x_1=3-\frac{1}{2}\times 2^2=1$）及一个墙后慢退点 $(3.5,-0.5)$，计算 $\gamma\in\{0,\,0.5,\,2.0\}$ 下的精确稳态值：
>
> | 状态点 $(x_1,x_2)$ | 所属区域 | $B_{0,\infty}$ | $B_{0.5,\infty}$ | $B_{2.0,\infty}$ |
> |:---|:---|:---|:---|:---|
> | $(0.0,\,2.0)$ | 安全侧内部（$\ell=3>0$） | $+1.0000$ | $+2.3761$ | $+3.0000\ (\text{已达封顶 }\ell=3)$ |
> | $(1.0,\,2.0)$ | 生存核抛物线边界 | $\phantom{+}0.0000$ | $\phantom{+}0.0000$ | $\phantom{+}0.0000\ (\text{恒精确过零})$ |
> | $(2.0,\,2.0)$ | 墙前高速必撞侧（$\ell=1>0$ 却必撞） | $-1.0000$ | $-3.0595$ | $-201.71\ (\text{急剧下探})$ |
> | $(3.5,-0.5)$ | 墙后越界退出侧（$\ell=-0.5<0$） | $-0.5000$ | $-0.5000$ | $-0.5680\ (\text{慢退下探})$ |
>
> 表格数字与 [图 32.3](#fig-hj-cbvf-braking) 的截面曲线将全部理论结论映照得一清二楚：无论 $\gamma$ 怎样变化，抛物线边界点 $(1,2)$ 恒精确为零；安全点 $(0,2)$ 在 $\gamma=0.5$ 时升至 $(4-2\sqrt{2})\mathrm{e}^{\sqrt{2}/2}\approx 2.3761$，在 $\gamma=2.0$ 时因判别式 $\Delta_{2.0}=1-8=-7\le 0$ 已直接进入无干预自由巡航封顶区 $B_{2.0,\infty}=\ell(0,2)=3$；墙前必撞点 $(2,2)$ 虽然当前未碰墙（$\ell=1>0$），却因刹不住而被所有 $B_\gamma$ 一致判为负值并在 $\gamma=2.0$ 下探至 $-\frac{1}{2}\mathrm{e}^6\approx -201.71$；墙后点 $(3.5,-0.5)$ 在 $\gamma=0.5$ 时满足 $-x_2=0.5\ge 0.5\times 0.5=0.25$ 落在障碍封顶支（$-0.5000$），而在 $\gamma=2.0$ 时因退速慢于指数膨胀率（$-x_2=0.5<2.0\times 0.5=1.0$）转入内点极值支下探至 $\frac{1-\sqrt{6}}{4}\mathrm{e}^{\sqrt{6}-2}\approx -0.5680$。

<a id="fig-hj-cbvf-braking"></a>

![图 32.3](assets/fig_hj_cbvf_braking.svg)

*图 32.3：双积分器面壁刹车系统在前冲速度截面 $x_2=2\,\mathrm{m/s}$ 上的稳态控制障碍值函数 $B_{\gamma,\infty}(x_1,2)$ 与在线滤波输出对比。（a）$\gamma=0,\,0.5,\,2.0$ 三条主曲线（及练习 4 对应的 $\gamma=1.0$ 点划线）严格共享同一个生存核零水平点 $(x_1^\star,0)=(1,0)$；随 $\gamma$ 增大，安全侧曲线向上贴合几何距离上界 $\ell(x_1)=3-x_1$（切换点依次位于 $x_1=-1.0\,\mathrm{m}$、$0.584\,\mathrm{m}$ 与 $0.959\,\mathrm{m}$），必撞侧 $x_1>1$ 则急剧下探成陡峭负悬崖。（b）名义指令 $u_{\mathrm{nom}}=+1$ 下，$\gamma=0$ 在整条截面上强制满刹 $u^\star=-1$，而 $\gamma>0$ 在封顶段无干预透传名义加速，将满刹触发推迟至各自切换点之后。*

<a id="sec-hj-deepreach"></a>
## 高维神经逼近：DeepReach
面对 $n>6$ 时笛卡尔网格内存崩溃的瓶颈，Bansal 与 Tomlin（ICRA 2021）提出 **DeepReach** [Bansal et al., 2021]：放弃空间网格，改用神经网络 $V_\theta(\mathbf{x},\tau)$ 直接连续参数化高维时空值函数，依托物理信息神经网络（PINN）与反向模式自动微分（自动微分原理见本卷 [第 30.4.4 节](30_数值最优控制、显式MPC与工程实现.md#sec-mpcnum-ad)）在随机配点上最小化 HJI 偏微分残差，将十维级多机防撞与高自由度系统的近似可达集计算变为可能。

<a id="sec-hj-pinn"></a>
### 正弦表示网络（SIREN）的二阶导数机理
DeepReach 在网络结构上的核心抉择是弃用常规分段线性激活函数（ReLU），转而采用 Sitzmann 等提出的周期正弦表示网络（SIREN） [Sitzmann et al., 2020]，第 $k$ 层前向变换为：

<a id="eq-hj-siren"></a>

$$
\mathbf{z}^{(k+1)}=\sin\!\Bigl(\omega_0\bigl(\mathbf{W}^{(k)}\mathbf{z}^{(k)}+\mathbf{b}^{(k)}\bigr)\Bigr), \tag{32.10}
$$

其中频率尺度超参数默认取 $\omega_0=30$，首层权重按均匀分布 $\mathcal{U}(-1/n_{\mathrm{in}},1/n_{\mathrm{in}})$ 初始化，后续隐藏层权重按 $\mathcal{U}(-c,c)$ 初始化（$c=\sqrt{6/n_{\mathrm{hid}}}/\omega_0$），以保持各层激活分布跨层稳定。

> [!TIP]
> **洞见：为什么训练 HJI 偏微分残差不能用 ReLU 网络**
>
> PINN 的损失函数本身包含值函数的一阶时空导数 $(\partial_\tau V_\theta,\nabla_{\mathbf{x}}V_\theta)$；用梯度下降法对参数 $\theta$ 更新该损失时，反向传播必须计算 $\nabla_\theta(\nabla_{\mathbf{x}}V_\theta)$，这直接涉及激活函数关于输入的**二阶导数**！ReLU 网络本质上是分片仿射函数，在每一块线性胞腔内部 $\nabla_{\mathbf{x}}V_\theta$ 为常向量、二阶导数恒为零，导致 PDE 残差梯度丢失局部曲率引导信号，拟合弯曲零水平集效率极低。正弦函数 $\sin(\omega_0 s)$ 无穷次光滑且任意阶导数仍是相位平移的正余弦波，配合可调频率 $\omega_0$ 能够高保真地表达零水平集折棱附近的陡峭梯度变化。

<a id="sec-hj-curriculum"></a>
### 边界锚定与反向时间课程学习
在反向演化时间 $\tau\in[0,T]$ 上，DeepReach 在状态—时间域 $\Omega\times[0,T]$ 内随机抽取配点，最小化初值边界误差与 HJI 变分不等式残差的加权均方损失（或者直接采用硬边界参数化 $V_\theta(\mathbf{x},\tau)=\ell(\mathbf{x})+\tau\,N_\theta(\mathbf{x},\tau)$ 使 $\tau=0$ 初值恒精确为零误差）：

<a id="eq-hj-deepreach-loss"></a>

$$
\mathcal{L}(\theta)=
  \mathbb{E}_{(\mathbf{x},\tau)\sim\Omega\times[0,\tau_{\mathrm{cur}}]}\!\left[\Bigl|\min\Bigl\{\ell(\mathbf{x})-V_\theta(\mathbf{x},\tau),\ -\partial_\tau V_\theta(\mathbf{x},\tau)+H\bigl(\mathbf{x},\nabla_{\mathbf{x}}V_\theta(\mathbf{x},\tau)\bigr)\Bigr\}\Bigr|^2\right]
  +\lambda_{\mathrm{bc}}\,\mathbb{E}_{\mathbf{x}\sim\Omega}\!\left[\bigl|V_\theta(\mathbf{x},0)-\ell(\mathbf{x})\bigr|^2\right]. \tag{32.11}
$$

如果一开始就在整个长时间区间 $[0,T]$ 上均匀撒点训练，由于 $\tau>0$ 处的真解依赖 $\tau=0$ 沿特征线一步步传过来的信息，初值尚未学准时后段梯度全是误导噪声，极易陷入坏局部极小。DeepReach 采用模仿双曲因果传播的**时间课程学习**（curriculum learning）：先将采样上界锁在极小窗口 $\tau_{\mathrm{cur}}=\epsilon$ 上把初值邻域训准，随后将 $\tau_{\mathrm{cur}}$ 分 $10\sim 20$ 个阶段线性推展至完整时域 $T$（典型超参数见 [表 32.6](#tab-hj-deepreach-hyper)）。

<a id="tab-hj-deepreach-hyper"></a>

*表 32.6：DeepReach 典型训练超参数与诊断方向参考*

| 超参数名称 | 常用基准取值 | 失稳或欠拟合时的调整方向 |
|:---|:---|:---|
| SIREN 隐藏层数 $\times$ 宽度 | $3\times 512$ | 维数 $n>8$ 或几何复杂时增至 $4\sim 5$ 层 |
| 正弦频率因子 $\omega_0$ | $30$ | 损失剧烈震荡时降为 $15$；折棱过度磨平时适度调高 |
| Adam 学习率 | $5\times 10^{-5}$ | PDE 残差出现尖峰跳变时下调一个数量级 |
| 初值权重 $\lambda_{\mathrm{bc}}$ | $100$ | $\tau=0$ 零水平集偏移时改用硬边界结构 $\ell+\tau N_\theta$ |
| 时间课程扩展阶段数 | $10\sim 20$ | 长视域复杂动力学适当加密阶段数 |

必须清醒指出 DeepReach 的理论边界：神经网络逼近不满足 [定理 15.12](15_动态规划、Bellman方程、HJB与黏性解.md#thm-dp-barles)（Barles–Souganidis 定理）的单调性条件，且高维空间随机采样极其稀疏，因此训练所得零超水平集**本身不具备形式化完备安全保证**——除非在训练后结合精确验证器（如 SMT 求解器、平方和规划或基于 Lipschitz 常数与一致性残差上界的概率/确定性水平集收缩补偿）剔除近似误差裕度。

<a id="sec-hj-frameworks"></a>
## 相对动力学解耦与共享安全框架
对于十维以上的移动操作臂或四旋翼，除了用神经网络硬算高维 PDE，另一条兼具严格形式化保证与毫秒级在线重规划能力的工程大道是**模型分层解耦**：让上层运动规划器在极低维的简化模型上自由快速搜索路径，同时用离线低维 HJ 可达性严格标定真实高维系统跟踪简化规划器时的最大可能偏差，将障碍物按该偏差膨胀即可获证全局安全。

<a id="sec-hj-fastrack"></a>
### FaSTrack：相对误差动力学与最小跟踪误差界（TEB）
Herbert、Chen、Han、Bansal、Fisac 与 Tomlin（CDC 2017）提出的 **FaSTrack**（Fast and Safe Tracking）将系统拆分为两层 [Herbert et al., 2017]：

- **高维真实跟踪系统**（tracker）：$\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},\mathbf{u}_t,\mathbf{d})$，状态 $\mathbf{x}\in\mathbb{R}^{n_x}$（如 $6\sim 10$ 维无人机动力学），控制 $\mathbf{u}_t\in\mathcal{U}_t$，外部扰动 $\mathbf{d}\in\mathcal{D}$；

- **低维快速规划模型**（planner）：$\dot{\mathbf{s}}=\mathbf{h}_p(\mathbf{s},\mathbf{u}_p)$，状态 $\mathbf{s}\in\mathbb{R}^{n_s}$（$n_s<n_x$，如三维单积分器质点），规划虚拟输入 $\mathbf{u}_p\in\mathcal{U}_p$。

当系统具有平移对称性时，通过投影与坐标变换构造低维**相对跟踪状态** $\mathbf{e}=\boldsymbol{\Phi}(\mathbf{x},\mathbf{s})\in\mathbb{R}^{n_e}$（其中位置误差分量记为 $\mathbf{p}_e$，例如高维坐标减去规划点坐标 $\mathbf{p}_t-\mathbf{s}$ 连同内部姿态/速度状态，使相对动力学不再显式依赖绝对位置 $\mathbf{s}$）：

<a id="eq-hj-teb-edot"></a>

$$
\dot{\mathbf{e}}=\mathbf{f}_e(\mathbf{e},\mathbf{u}_t,\mathbf{u}_p,\mathbf{d}). \tag{32.12}
$$

FaSTrack 的神来之笔在于：**把上层规划器的未来动作 $\mathbf{u}_p\in\mathcal{U}_p$ 与外部环境扰动 $\mathbf{d}\in\mathcal{D}$ 合并视为联合对抗玩家**！无论上层 RRT、A\* 或人工遥操作下一瞬间如何在 $\mathcal{U}_p$ 内急转弯，底层跟踪控制器 $\mathbf{u}_t\in\mathcal{U}_t$ 都必须拼尽全力压低相对位置偏差范数 $\ell_e(\mathbf{e})\triangleq\|\mathbf{p}_e\|_2$。这构成一个跟踪器极小化、联合对手 $(\mathbf{u}_p,\mathbf{d})$ 极大化的“全窗最大偏差”追逃博弈，其正向视域时长 $\tau\ge 0$ 的误差值函数定义为：

$$
V_e(\mathbf{e},\tau)\triangleq\sup_{\boldsymbol{\xi}_{p,d}}\inf_{\mathbf{u}_t(\cdot)}\ \max_{\sigma\in[0,\tau]}\ell_e\bigl(\mathbf{e}(\sigma)\bigr),\qquad V_e(\mathbf{e},0)=\ell_e(\mathbf{e})=\|\mathbf{p}_e\|_2.
$$

注意此处跟踪方极小化最大误差（算子为 $\max_{\sigma}$ 而非安全避险中的 $\min_s$），对应正向演化时间 $\tau\ge 0$ 的极大值型障碍 HJI 变分不等式为 [Herbert et al., 2017]：

$$
\partial_\tau V_e(\mathbf{e},\tau)=\max\Bigl\{\,0,\ \ \min_{\mathbf{u}_t\in\mathcal{U}_t}\max_{\substack{\mathbf{u}_p\in\mathcal{U}_p\\\mathbf{d}\in\mathcal{D}}}\nabla_{\mathbf{e}}V_e(\mathbf{e},\tau)^\top\mathbf{f}_e(\mathbf{e},\mathbf{u}_t,\mathbf{u}_p,\mathbf{d})\,\Bigr\},\qquad V_e(\mathbf{e},0)=\|\mathbf{p}_e\|_2.
$$

当相对跟踪能力足以抵抗规划机动与外扰时，随 $\tau\to+\infty$ 值函数收敛到有限稳态 $V_{e,\infty}(\mathbf{e})$。由于对任意阈值 $\rho$，次水平集 $\{\mathbf{e}:V_{e,\infty}(\mathbf{e})\le\rho\}$ 一旦非空就是相对误差空间的鲁棒控制不变集（且其中每个点全程满足 $\|\mathbf{p}_e(\sigma)\|\le V_{e,\infty}(\mathbf{e}(0))\le\rho$），我们追求使障碍物膨胀最少、同时仍能维持非空不变跟踪带的**最小**水平集高度 $\underline{V}\triangleq\min_{\mathbf{e}}V_{e,\infty}(\mathbf{e})$！由此单次求解 PDE 即可直接读出**最小跟踪误差界集**及其位置膨胀半径（**Tracking Error Bound, TEB**） [Herbert et al., 2017]：

<a id="eq-hj-teb"></a>

$$
\underline{V}\triangleq\min_{\mathbf{e}\in\mathbb{R}^{n_e}}V_{e,\infty}(\mathbf{e}),\qquad
  \mathcal{B}_{\mathrm{TEB}}\triangleq\bigl\{\mathbf{e}:\ V_{e,\infty}(\mathbf{e})\le\underline{V}\bigr\},\qquad
  \mathrm{TEB}\triangleq\max_{\mathbf{e}\in\mathcal{B}_{\mathrm{TEB}}}\|\mathbf{p}_e\|_2=\underline{V} \tag{32.13}
$$

（等价的集合刻画为误差球 $\{\|\mathbf{p}_e\|\le\rho\}$ 内鲁棒控制不变集 $\mathcal{I}_\infty(\rho)$ 非空的最小半径 $\mathrm{TEB}=\inf\{\rho>0:\mathcal{I}_\infty(\rho)\neq\varnothing\}$；切勿把这里的最小化 $\min/\inf$ 误反写为 $\max$，否则膨胀半径为无穷大而毫无意义！）。例如一维受扰二阶质点 $\ddot{p}_t=u_t+d$（$|u_t|\le\bar{u}_t,\ |d|\le\bar{d}$ 且净加速度 $\bar{u}_t>\bar{d}$）跟踪一阶速度规划点 $\dot{s}=u_p$（$|u_p|\le\bar{v}_p$），相对状态为 $\mathbf{e}=[p_t-s,\,\dot{p}_t]^\top$，规划器在 $\dot{p}_t=+\bar{v}_p$ 瞬间反向跳变为 $u_p=-\bar{v}_p$ 时迫使跟踪器制动掉头，精确解析与二维网格求解一致给出 $\mathrm{TEB}=\underline{V}=\frac{\bar{v}_p^2}{\bar{u}_t-\bar{d}}$。在线运行时，只要上层规划器在按 Minkowski 和膨胀后的障碍环境 $\mathcal{O}\oplus\mathcal{B}_p(\mathrm{TEB})$ 中规划无碰路径，底层按 $\arg\min_{\mathbf{u}_t}\max_{(\mathbf{u}_p,\mathbf{d})}\nabla_{\mathbf{e}}V_{e,\infty}^\top\mathbf{f}_e$ 跟踪即可严格保证高维真机永不碰撞！

<a id="sec-hj-fisac"></a>
### Fisac 最小干预人机共享控制框架
在辅助驾驶、手术机械臂或外骨骼等人机共享控制场景中，人类操作员给出标称指令 $\mathbf{u}_h$，安全监护系统需要在尽量不干扰人类正常操作的前提下兜底绝对安全。Fisac 等（IEEE TAC 2019）基于离线算出的无限时域安全值函数 $V_\infty(\mathbf{x})$（$\{V_\infty\ge 0\}$ 为生存核）提出平滑过渡的最小干预接管律 [Fisac et al., 2019]：给定缓冲警戒阈值 $\epsilon>0$，记边界最优安全控制为 $\mathbf{u}_{\mathrm{safe}}(\mathbf{x})\in\arg\max_{\mathbf{u}\in\mathcal{U}}\min_{\mathbf{d}\in\mathcal{D}}\nabla_{\mathbf{x}}V_\infty(\mathbf{x})^\top\mathbf{f}(\mathbf{x},\mathbf{u},\mathbf{d})$，实际执行输入按三档混合：

<a id="eq-hj-fisac"></a>

$$
\mathbf{u}(\mathbf{x})=
  \begin{cases}
    \mathbf{u}_h, & V_\infty(\mathbf{x})>\epsilon\quad\text{（安全腹地：零干预，完全透传人类指令）},\\[3pt]
    \dfrac{V_\infty(\mathbf{x})}{\epsilon}\,\mathbf{u}_h+\left(1-\dfrac{V_\infty(\mathbf{x})}{\epsilon}\right)\mathbf{u}_{\mathrm{safe}}(\mathbf{x}), & 0<V_\infty(\mathbf{x})\le\epsilon\quad\text{（警戒薄层：线性平滑过渡）},\\[6pt]
    \mathbf{u}_{\mathrm{safe}}(\mathbf{x}), & V_\infty(\mathbf{x})\le 0\quad\text{（生存核边界：全权安全接管）}.
  \end{cases} \tag{32.14}
$$

若希望在警戒区内仅剔除 $\mathbf{u}_h$ 中违背安全衰减的分量而不强行覆盖切向自由度，更通用的做法正是将 $V_\infty$ 升级为 [第 32.5 节](#sec-hj-cbvf) 的 $B_{\gamma,\infty}$ 并执行鲁棒 CBVF-QP 最小范数投影。

<a id="sec-hj-multiagent"></a>
### 多智能体两两分解与保守投影
当 $N_a$ 架无人机共享空域时，联合状态维数为 $n_{\mathrm{joint}}=N_a d$，哪怕 $N_a=3$ 也早已超出网格法极限。Chen、Herbert 等（IEEE TAC 2018）提出两两相对分解近似 [Chen et al., 2018]：只对单对智能体 $(i,j)$ 在低维相对坐标系下离线计算一次防撞 BRT 值函数 $V_{ij}(\mathbf{x}_{i,\mathrm{rel}}\,)$，在线时第 $i$ 架飞机对周围所有邻机取下包络 $V_i(\mathbf{x})=\min_{j\neq i}V_{ij}(\mathbf{x}_{ij,\mathrm{rel}})$，将一次 $O(M^{N_a d})$ 计算降为复用同一张低维表 $\binom{N_a}{2}$ 次。需要注意，当两架以上邻机从不同夹角同时逼近并发生控制输入冲突（即多条两两约束无公共安全控制交集）时，两两下包络只是真实多机生存核的超集（乐观近似），工程上需辅以优先级领航分配或提前扩大警戒裕度；类似地，对高维单机系统沿未直接耦合的子空间作正交分解与极值投影，也能构造出严格内含于真生存核的低维保守安全包络。

<a id="sec-hj-summary"></a>
## 本章小结
本章在《控制理论》卷内自包含地建立了对抗最坏有界扰动的 Hamilton–Jacobi 可达性分析与安全集计算体系（核心公式与结论速查见 [表 32.7](#tab-hj-summary)）：

1.  **后向可达管与 HJI 变分不等式**：针对碰撞不可逆性，通过全窗极小有向距离泛函 $V(\mathbf{x},t)=\inf_{\boldsymbol{\xi}_d}\sup_{\mathbf{u}(\cdot)}\min_{s\in[t,T]}\ell(\mathbf{x}(s))$ 定义后向可达管（BRT），其动态规划极限给出最小—最大 HJI 变分不等式 [式 (32.2)](#eq-hj-brt-vi)（定常动力学与定常约束下等价于 Mitchell 截断方程 [式 (32.3)](#eq-hj-brt-mitchell)），零超水平集精确刻画鲁棒生存集。

2.  **反向时间水平集数值格式**：引入反向演化时间 $\tau=T-t\ge 0$ 后，终值 PDE 转化为正向初值问题 $\partial_\tau V=\min\{0,H\}$；右端 Lax–Friedrichs 数值哈密顿量必须取**加号**人工粘性 $+\sum_i\alpha_i\frac{p_i^+-p_i^-}{2}$（[式 (32.4)](#eq-hj-lf)），以提供等效正扩散 $\varepsilon_i^{\mathrm{num}}=\frac{1}{2}\alpha_i\Delta x_i>0$ 兑现消失粘性极限，配合满足多维 CFL 条件 [式 (32.8)](#eq-hj-cfl-nd) 的三阶 TVD-RK3 步进保证总变差不增。

3.  **CBVF 精确统一与高维突破路径**：引入衰减率 $\gamma\ge 0$ 的控制障碍值函数 $B_\gamma$ 对一切有限 $\gamma\ge 0$ 保持零超水平集 $\{B_{\gamma,\infty}\ge 0\}$ 恒等于精确最大鲁棒控制不变集（生存核），并通过调节安全集内部坡度消除安全腹地的过早保守干预；在维数突破上，DeepReach 借助无穷阶光滑的正弦网络 SIREN 与反向时间课程学习近似高维值函数，FaSTrack 则把规划器输出视为对抗扰动，由相对误差空间稳态最低不变水平集 $\underline{V}=\min_{\mathbf{e}}V_{e,\infty}(\mathbf{e})$ 给出严格形式化的安全膨胀边界。

<a id="tab-hj-summary"></a>

*表 32.7：本章核心方程、数值判据与安全框架速查表*

| 核心主题 | 关键数学方程或性质 | 正文位置 |
|:---|:---|:---|
| HJI 双侧变分不等式 | $\min\{\ell(\mathbf{x})-V,\ D_t V+\max_{\mathbf{u}}\min_{\mathbf{d}}\nabla_{\mathbf{x}}V^\top\mathbf{f}\}=0$ | [式 (32.2)](#eq-hj-brt-vi) |
| 定常 Mitchell 截断式 | $D_t V+\min\{0,H(\mathbf{x},\nabla_{\mathbf{x}}V)\}=0$（$\mathbf{f},\ell$ 均定常） | [式 (32.3)](#eq-hj-brt-mitchell) |
| 反向推进 LF 数值通量 | $\hat{H}_{\mathrm{bwd}}=H(\mathbf{x},\frac{\mathbf{p}^++\mathbf{p}^-}{2})+\sum_i\alpha_i\frac{p_i^+-p_i^-}{2}$（正扩散 $\frac{\alpha_i\Delta x_i}{2}$） | [式 (32.4)](#eq-hj-lf)、[式 (32.5)](#eq-hj-numdiff) |
| 多维联合 CFL 条件 | $\Delta\tau\sum_{i=1}^n(\alpha_i/\Delta x_i)\le 1$ | [式 (32.8)](#eq-hj-cfl-nd) |
| CBVF 折扣变分不等式 | $\min\{\ell-B_\gamma,\ D_t B_\gamma+H+\gamma B_\gamma\}=0$，$\{B_\gamma\ge 0\}\equiv\mathcal{S}(t,0)$ | [式 (32.9)](#eq-hj-cbvf)、[定理 32.1](#thm-hj-cbvf) |
| FaSTrack 最小误差界 | $\mathrm{TEB}=\underline{V}=\min_{\mathbf{e}}V_{e,\infty}(\mathbf{e})$，障碍按 $\mathrm{TEB}$ 膨胀 | [式 (32.13)](#eq-hj-teb) |

**延伸阅读。** 工程可达性分析的系统综述推荐阅读 Bansal、Chen、Herbert 与 Tomlin 的教程论文（CDC 2017） [Bansal et al., 2017]；连续动态博弈可达管的严格黏性解理论奠基见 Mitchell、Bayen 与 Tomlin（IEEE TAC 2005） [Mitchell et al., 2005]、Isaacs《Differential Games》 [Isaacs, 1965] 以及 Crandall 与 Lions（1983） [Crandall et al., 1983]；高阶水平集与 WENO/TVD-RK 数值细节见 Osher 与 Sethian（1988） [Osher et al., 1988]。控制障碍值函数（CBVF）原文见 Choi 等（CDC 2021） [Choi et al., 2021]；高维神经逼近见 Bansal 与 Tomlin（DeepReach, ICRA 2021） [Bansal et al., 2021] 与 Sitzmann 等（SIREN, NeurIPS 2020） [Sitzmann et al., 2020]；规划—控制解耦与人机共享安全见 Herbert 等（FaSTrack, CDC 2017） [Herbert et al., 2017]、Fisac 等（HSCC 2015, IEEE TAC 2019） [Fisac et al., 2015; Fisac et al., 2019] 及 Chen 等（IEEE TAC 2018） [Chen et al., 2018]。至于双机经典追逃博弈（如双车相对坐标系 Air3D 与司机追行人问题）以及多智能体一般和/非合作微分博弈轨迹交互，将在《移动规划与决策》卷进一步展开。

> [!WARNING]
> **练习：本章练习**
>
> 1.  **定常一维系统的 BRS 与 BRT 解析对比。**考虑一维受扰控制点 $\dot{x}=1+u$，其中控制受限 $|u|\le 0.4$（故净速度恒为正，$\dot{x}\in[0.6,1.4]$），危险集为有界闭区间 $\mathcal{F}=[-1,1]$，取有向安全距离函数 $\ell(x)=|x|-1$。求反向时长 $\tau=3\,\mathrm{s}$（即 $t=-3,T=0$）时的终态可达值函数 $V_{\mathrm{BRS}}(x,-3)$ 与后向可达管值函数 $V(x,-3)$ 的分段闭式表达式，写出各自的负次水平集，并找出一个在 $s=0$ 时尚处安全区、中途必穿入 $\mathcal{F}$、但在终端 $s=3$ 前已穿出 $\mathcal{F}$ 的初态 $x_0$。
>
>     *核对要点*：最优躲避在右侧加速远离（$u=+0.4$）、在左侧减速拖延进入（$u=-0.4$）。对终态 BRS：在 $x(0)$ 从 $x_0$ 经 $3\,\mathrm{s}$ 到达 $[x_0+1.8,x_0+4.2]$，控制器可令 $x(0)\notin(-1,1)$ 除非 $[x_0+1.8,x_0+4.2]$ 跨不过 $(-1,1)$——因区间宽 $2.4>2$，控制器总能选 $u=+0.4$ 或 $u=-0.4$ 避开终态落入 $(-1,1)$，故 $\mathrm{BRS}(-3,0)=\varnothing$ 空集！而对全窗 BRT：凡 $x_0\in[-1-0.6\times 3,\,1]=[-2.8,1]$ 的初态，即便全程取最小前进速度 $\dot{x}=0.6$，在 $3\,\mathrm{s}$ 内也必然踏入 $[-1,1]$，故 $\mathrm{BRT}(-3,0)=(-2.8,1)$（含边界 $[-2.8,1]$）。例如 $x_0=-2.0$：任何容许控制下轨迹连续从 $-2.0< -1$ 走到 $\ge -0.2$（若取 $u=+0.4$ 则走到 $+2.2>1$），由介值定理中途必穿过 $[-1,1]$，却在终点可停在 $+2.2$ 安全区。
>
> 2.  **反向时间 Lax–Friedrichs 人工粘性反号放大因子分析。**对一维纯扩散测试或零哈密顿量区（$H\equiv 0$，但保留非零人工粘性系数 $\alpha_1>0$），写出反向时间前向 Euler 格式 $V_j^{n+1}=V_j^n\pm\Delta\tau\,\frac{\alpha_1}{2}\frac{V_{j+1}^n-2V_j^n+V_{j-1}^n}{\Delta x}$ 对网格奈奎斯特最高频锯齿模态 $V_j^n=(-1)^j A_n$ 的单步放大倍率 $G_\pm(\nu)$（其中 $\nu=\frac{\alpha_1\Delta\tau}{\Delta x}\in(0,1]$）。比较取正号（[式 (32.4)](#eq-hj-lf)）与误取负号时 $100$ 步后的振幅比 $|A_{100}/A_0|$（取 $\nu=0.5$）。
>
>     *核对要点*：代入 $(-1)^{j\pm 1}=-(-1)^j$ 得 $V_{j+1}^n-2V_j^n+V_{j-1}^n=-4(-1)^j A_n$。故正确正号格式给出 $G_+(\nu)=1-2\nu\in[-1,1)$，$\nu=0.5$ 时 $G_+(0.5)=0$（一步完全消灭最高频噪声！）；误取负号时给出 $G_-(\nu)=1+2\nu>1$，$\nu=0.5$ 时 $G_-(0.5)=2$，$100$ 步后振幅暴涨 $2^{100}\approx 1.27\times 10^{30}$ 倍！
>
> 3.  **二维面壁刹车的有限时域零水平集推导。**在 [例 32.2](#ex-hj-cbvf-double-int) 的双积分器面壁刹车模型（$\dot{x}_1=x_2,\ \dot{x}_2=u\in[-1,1],\ \ell(\mathbf{x})=3-x_1$）中，不取 $T\to\infty$，而是固定有限时间窗时长 $\tau=1.0\,\mathrm{s}$。求 $\min_{s\in[0,1.0]}(3-x_1-x_2 s+\frac{1}{2}s^2)=0$ 所决定的有限时域安全集边界曲线方程（分 $x_2\le 0$、$0<x_2\le 1$、$x_2>1$ 三段写出），并与 [图 32.2](#fig-hj-levelset-evolution)b 中的点划线对照。
>
>     *核对要点*：$s\in[0,1]$ 上的极小值点为 $s^\star=\operatorname{clip}(x_2,0,1)$。当 $x_2\le 0$ 时 $s^\star=0$，边界为竖直线 $x_1=3$；当 $0<x_2\le 1$ 时 $s^\star=x_2$，边界为抛物线段 $x_1=3-\frac{1}{2}x_2^2$；当 $x_2>1$ 时 $1\,\mathrm{s}$ 内尚未刹停，最大位移发生在窗口末端 $s^\star=1$，代入 $3-x_1-x_2(1)+\frac{1}{2}(1)^2=0$ 得直线段 $x_1=3.5-x_2$（在 $(2.5,1)$ 处与抛物线段 $C^1$ 相切连接）。
>
> 4.  **在线鲁棒 CBVF-QP 消除过早急刹的解析验证。**沿用 [例 32.2](#ex-hj-cbvf-double-int) 的稳态闭式解，考察小车位于安全侧状态 $\mathbf{x}=(0,2)^\top$（距墙尚有 $3\,\mathrm{m}$，距抛物线生存核边界尚有 $1\,\mathrm{m}$ 制动裕度），上层名义控制器希望继续加速而给出 $u_{\mathrm{nom}}=+1$。分别对经典无折扣值函数 $\gamma=0$ 与折扣控制障碍值函数 $\gamma=1.0$ 计算该点处的稳态值 $B_{\gamma,\infty}(0,2)$ 与梯度 $\nabla B_{\gamma,\infty}(0,2)$，求解一维安全滤波二次规划 $\min_{u\in[-1,1]}\frac{1}{2}(u-u_{\mathrm{nom}})^2$ s.t. $x_2\partial_{x_1}B_{\gamma,\infty}+u\partial_{x_2}B_{\gamma,\infty}\ge -\gamma B_{\gamma,\infty}$，并求出 $\gamma=1.0$ 在截面 $x_2=2$ 上开始限制 $u_{\mathrm{nom}}=+1$ 的临界位置 $x_{1,\mathrm{trig}}$。
>
>     *核对要点*：当 $\gamma=0$ 时，对一切 $x_2>0$ 均有 $B_{0,\infty}=3-x_1-\frac{1}{2}x_2^2$、$\nabla B_{0,\infty}=[-1,-x_2]^\top$，在 $(0,2)$ 处约束为 $-2-2u\ge 0\Rightarrow u\le -1$，导致距离墙壁尚远时就被强行锁死在全力急刹 $u^\star=-1$。当 $\gamma=1.0$ 时，$(0,2)$ 处判别式 $\Delta_1=1-2(1)^2(1)=-1<0$，落入障碍封顶自由巡航区 $B_{1,\infty}(x_1,x_2)=3-x_1=3$、$\nabla B_{1,\infty}=[-1,0]^\top$，安全约束 $-2+0\cdot u\ge -3$ 对一切 $u\in[-1,1]$ 恒成立，故滤波器无干预放行 $u^\star=u_{\mathrm{nom}}=+1$。继续沿 $x_2=2$ 前冲时，虽然在 $x_1=0.5\,\mathrm{m}$ 处 $\Delta_1=2x_1-1$ 转正并出现内点驻点 $\tau^\star>0$，但在 $0.5<x_1<0.584\,\mathrm{m}$ 区间内局部极小值 $\varphi_1(\tau^\star)=(1-\sqrt{2x_1-1})\mathrm{e}^{1+\sqrt{2x_1-1}}$ 仍高于初值 $3-x_1$，$B_{1,\infty}$ 依然取 $\tau=0$ 封顶支、约束与 $u$ 无关；真正的分支切换点由 $\varphi_1(\tau^\star)=3-x_1$ 唯一定出为 $x_{1,\mathrm{trig}}\approx 0.584\,\mathrm{m}$！一旦越过 $x_1\approx 0.584\,\mathrm{m}$ 进入内点制动支，利用稳态 PDE 恒等式消去常数项后，导数约束直接化为 $-(u+1)\tau^\star\mathrm{e}^{\gamma\tau^\star}\ge 0\iff u\le -1$，结合盒约束 $u\in[-1,1]$ 安全滤波器直接跳变切换至全力制动 $u^\star=-1$（点明物理本质：如 [图 32.3](#fig-hj-cbvf-braking)(b) 所示，在零裕度硬边界上用同一最坏情形衰减率 $\gamma$ 滤波，只会把全力制动由整条截面（$\gamma=0$ 时该截面上处处要求 $u=-1$）推迟到 $x_1\approx 0.584\,\mathrm{m}$ 之后，越过该点依然触发阶跃满刹；若需连续渐变过渡，须在离线求值函数时留出控制裕度或在在线 QP 中采用放宽衰减率/正安全阈值水平集）。
>
> 5.  **FaSTrack 二阶跟踪器最小误差界（TEB）推导。**设一维受扰二阶质点 $\ddot{p}_t=u_t+d$（$|u_t|\le\bar{u}_t,\ |d|\le\bar{d}$，净制动裕度 $a_{\mathrm{net}}\triangleq\bar{u}_t-\bar{d}>0$）跟踪一阶速度规划点 $\dot{s}=u_p$（$|u_p|\le\bar{v}_p$），取相对状态 $\mathbf{e}=[e_p,v_t]^\top\triangleq[p_t-s,\dot{p}_t]^\top$。写出跟踪器在误差带 $|e_p|\le\rho$ 左右边界内始终来得及对抗最坏反向规划跳变 $u_p=\mp\bar{v}_p$ 与最坏扰动的双向抛物线不变集条件，证明该不变集在 $v_t\in[-\bar{v}_p,\bar{v}_p]$ 上非空的充要条件为 $\rho\ge\frac{\bar{v}_p^2}{\bar{u}_t-\bar{d}}$（即 $\mathrm{TEB}=\underline{V}=\frac{\bar{v}_p^2}{\bar{u}_t-\bar{d}}$），并说明为何 [式 (32.13)](#eq-hj-teb) 对 $V_{e,\infty}(\mathbf{e})$ 取 $\min_{\mathbf{e}}$ 而非 $\max_{\mathbf{e}}$。
>
>     *核对要点*：当 $v_t>-\bar{v}_p$ 且规划器突发取 $u_p=-\bar{v}_p$ 时，相对速度 $\dot{e}_p=v_t+\bar{v}_p>0$，跟踪器全力负向制动 $\dot{v}_t=-a_{\mathrm{net}}$ 将相对速度减至零需位移 $\frac{(v_t+\bar{v}_p)^2}{2a_{\mathrm{net}}}$，故右安全界为 $e_p\le\rho-\frac{(v_t+\bar{v}_p)^2}{2a_{\mathrm{net}}}$；对称地左安全界为 $e_p\ge -\rho+\frac{(\bar{v}_p-v_t)^2}{2a_{\mathrm{net}}}$。要使跟踪器在跟上规划器满速巡航（$v_t=\pm\bar{v}_p$）时左右界仍有非空交集，代入 $v_t=\bar{v}_p$ 得 $-\rho\le\rho-\frac{(2\bar{v}_p)^2}{2a_{\mathrm{net}}}\iff\rho\ge\frac{\bar{v}_p^2}{a_{\mathrm{net}}}$。因 $V_{e,\infty}(\mathbf{e})\ge|e_p|\to+\infty$（$\|\mathbf{e}\|\to\infty$），取 $\max_{\mathbf{e}}V_{e,\infty}=+\infty$ 无意义，而最小不变子水平集高度 $\min_{\mathbf{e}}V_{e,\infty}(\mathbf{e})$ 恰好对应最小可行膨胀半径。
