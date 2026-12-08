<a id="ch-found-trajopt"></a>
# 第 27 章　机器人轨迹优化：从最优控制问题到 DDP 与解析梯度

> 所属卷：[《机器人学基础》](README.md) · 轨迹与最优控制

上一章造轨迹走的是解耦路线:先由规划器定一条几何路径,再给它配一条满足光滑、有界、边界条件的时间律([定义 26.2](26_轨迹生成与时间参数化.md#def-traj-executable))。这条路线简单可靠,工业上大多数点到点任务用它就够。可是把任务往极限推一步,它就撑不住了。让一台四足从站立起跳越过一道沟:跳多远由离地瞬间的质心速度决定,质心速度由蹬地那零点几秒里的关节力矩积累而来,而力矩有上限、腿有位形限制——*往哪蹬*(路径)、*何时蹬多快*(时间律)、*用多大力*(力矩)三件事互相牵制,任何一个先固定,另外两个就再也凑不出最优解。再比如贴着力矩极限跑一条时间最优的过弯轨迹:弯要不要切一点、切的那段要不要慢一点,取决于电机在那一刻还剩多少力矩余量——路径的形状与时间的分配必须*一起*定。上一章的「路径—速度分解」([洞见 26.1](26_轨迹生成与时间参数化.md#ins-traj-decouple))把这两个旋钮锁死了,它给不出这种解。

要表达「以某个综合指标最优为目标、几何与时间与力一起调」的诉求,必须换一个统一的数学对象:把想要什么(代价)、能做什么(动力学)、不能越界什么(约束)写进*同一个*优化问题,让求解器去找折衷。这个对象叫**最优控制问题**(optimal control problem, OCP),解它的这门手艺叫**轨迹优化**(trajectory optimization)。本章先立这门统一语言([第 27.1 节](#sec-to-ocp)),再看解它的两条根本路线([第 27.2 节](#sec-to-methods));然后进入机器人轨迹优化的主力求解器——DDP 与 iLQR,从后向递推一路推到约束处理([第 27.3 节](#sec-to-ddp-robot));接着回答「怎样才解得动、解得快」的两道门槛:解析梯度与流形上的正确性([第 27.4 节](#sec-to-gradients));最后面对机器人轨迹优化最难的结构问题——接触,把「接触信息给多少」的一整根谱系走一遍([第 27.5 节](#sec-to-contact-spectrum))。最优控制的通用理论——变分法与极小值原理、动态规划与 HJB、LQR——《控制理论》卷已经建好([第 85 章](../控制理论/14_变分法深化与庞特里亚金极大值原理.md)、[第 86 章](../控制理论/15_动态规划、Bellman方程、HJB与黏性解.md)、[第 87 章](../控制理论/16_LQR、LQG与Riccati方程深度解析.md)),本章不重推,只把这些方法接到机器人动力学的特有结构上。

<a id="note-to-notation"></a>

> [!NOTE]
> **注 27**
>
> **本章记号.** 状态 $\mathbf{x}\in\mathbb{R}^{n_x}$、控制 $\mathbf{u}\in\mathbb{R}^{n_u}$;连续动力学 $\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},\mathbf{u})$,离散动力学 $\mathbf{x}_{k+1}=\mathbf{f}_d(\mathbf{x}_k,\mathbf{u}_k)$。机器人代入:$\mathbf{x}=[\mathbf{q};\dot{\mathbf{q}}]$、$\mathbf{u}=\boldsymbol{\tau}$。运行代价记 $L$(离散 $\ell$)、终端代价 $\Phi$(离散 $\ell_f$);时域 $T$、节点数 $N$、步长 $\Delta t$。值函数 $V_k(\mathbf{x})$,下标表偏导($\mathbf{f}_x:=\partial\mathbf{f}/\partial\mathbf{x}$、$\mathbf{Q}_{uu}:=\partial^2Q/\partial\mathbf{u}^2$);离散动力学的雅可比记 $\mathbf{A}:=\mathbf{f}_{d,x}$、$\mathbf{B}:=\mathbf{f}_{d,u}$。前馈 $\mathbf{k}$、反馈增益 $\mathbf{K}$;协态 $\boldsymbol{\lambda}(t)$ 与约束乘子 $\boldsymbol{\mu}$ 都叫「乘子」但角色不同,现场区分;接触力也记 $\boldsymbol{\lambda}$,只在接触语境出现、不与协态同场。正则化参数 $\rho$,罚参数 $\varrho$。约束函数 $\mathbf{g},\mathbf{h}$ 与广义重力 $\mathbf{g}(\mathbf{q})$、动力学偏置 $\mathbf{h}(\mathbf{q},\dot{\mathbf{q}})$ 偶有同名,依上下文与参数表区分。浮基状态含 $\mathrm{SE}(3)$ 位姿,导数在切空间表达、用右扰动 $\mathbf{R}\,\mathrm{Exp}(\delta\boldsymbol{\phi})$;twist 一律 $[\boldsymbol{\omega};\mathbf{v}]$ 序。

<a id="sec-to-ocp"></a>
## 最优控制问题：轨迹优化的统一语言
若不引入统一语言,对每个新诉求就只能手工拼一套启发式:省电就加一层挑低速档的规则,避障就加一层势场,力矩超限就回头改时间缩放……这些补丁互相冲突,而且没有任何「这是不是最好的」的判据。OCP 的价值正在于把三种此前散落的东西合并成一个对象。

<a id="def-to-ocp"></a>

> [!TIP]
> **定义 27.1：连续时间最优控制问题(Bolza 型) [Betts, 2010; Kelly, 2017]**
>
> 给定初始状态 $\mathbf{x}(0)=\mathbf{x}_0$,在控制 $\mathbf{u}(\cdot)$(必要时连同终端时刻 $T$)上求解
>
>
> <a id="eq-to-bolza"></a>
>
> $$
> \min_{\mathbf{u}(\cdot),\,T}\ \ \underbrace{\int_0^T L\big(\mathbf{x}(t),\mathbf{u}(t)\big)\,\mathrm{d}t}_{\text{运行代价(Lagrange)}}+\underbrace{\Phi\big(\mathbf{x}(T)\big)}_{\text{终端代价(Mayer)}} \tag{27.1}
> $$
>
>
>
> <a id="eq-to-dyn"></a>
> <a id="eq-to-path"></a>
> <a id="eq-to-boundary"></a>
>
> $$
> \begin{align*}
> \text{s.t.}\quad
>   &\dot{\mathbf{x}}(t)=\mathbf{f}\big(\mathbf{x}(t),\mathbf{u}(t)\big), && \text{(系统动力学)} \tag{27.2} \\
> &\mathbf{g}\big(\mathbf{x}(t),\mathbf{u}(t)\big)\le\mathbf{0},\quad \mathbf{h}\big(\mathbf{x}(t),\mathbf{u}(t)\big)=\mathbf{0}, && \text{(路径约束)} \tag{27.3} \\
> &\mathbf{r}\big(\mathbf{x}(0),\mathbf{x}(T)\big)=\mathbf{0}. && \text{(边界约束)} \tag{27.4}
> \end{align*}
> $$
>
>
> 只含 $L$ 的叫 Lagrange 型、只含 $\Phi$ 的叫 Mayer 型,二者可互化(给 Mayer 型增广一个状态 $\dot{x}_c=L$、$x_c(0)=0$,则 $\int L=x_c(T)$),故 Bolza 型统摄一切。

**把机器人代进去。** [定义 27.1](#def-to-ocp) 是形态无关的抽象壳,机器人是它的一个实例。定基机械臂取状态为位形叠速度 $\mathbf{x}=[\mathbf{q};\dot{\mathbf{q}}]$、控制为关节力矩 $\mathbf{u}=\boldsymbol{\tau}$,动力学 [式 (27.2)](#eq-to-dyn) 就是运动方程([第 13 章](13_拉格朗日动力学与运动方程.md))解出加速度后的一阶化:

<a id="eq-to-robot-dyn"></a>

$$
\dot{\mathbf{x}}
  =\begin{bmatrix}\dot{\mathbf{q}}\\[2pt]\ddot{\mathbf{q}}\end{bmatrix}
  =\mathbf{f}(\mathbf{x},\mathbf{u})
  =\begin{bmatrix}\dot{\mathbf{q}}\\[2pt]\mathbf{M}(\mathbf{q})^{-1}\big(\boldsymbol{\tau}-\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}}-\mathbf{g}(\mathbf{q})\big)\end{bmatrix}
  =\begin{bmatrix}\dot{\mathbf{q}}\\[2pt]\mathrm{FD}(\mathbf{q},\dot{\mathbf{q}},\boldsymbol{\tau})\end{bmatrix}, \tag{27.5}
$$

其中 $\mathrm{FD}$ 是递推算法一章的正动力学(ABA,$O(n)$)。浮动基座机器人(四足、人形,[第 15 章](15_浮动基与约束动力学.md))再多两样东西:基座六个自由度没有电机,接触点上有地面反力。运动方程于是带上选择矩阵与接触雅可比:

<a id="eq-to-robot-contact"></a>

$$
\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{h}(\mathbf{q},\dot{\mathbf{q}})=\mathbf{S}^\top\boldsymbol{\tau}+\mathbf{J}_c(\mathbf{q})^\top\boldsymbol{\lambda}, \tag{27.6}
$$

其中 $\mathbf{h}$ 合并科氏、离心与重力项,$\mathbf{S}$ 把 $n_j$ 维关节力矩映到被驱动的自由度上(基座六维无驱动),$\boldsymbol{\lambda}$ 是各接触点力的堆叠、经接触雅可比 $\mathbf{J}_c$ 作用回广义坐标——这正是后文 Neunert、Katayama 等一系列工作共同的出发形式。代价与约束按任务写:跟踪取 $L=\tfrac12\|\mathbf{x}-\mathbf{x}^d\|_{\mathbf{Q}}^2+\tfrac12\|\boldsymbol{\tau}\|_{\mathbf{R}}^2$,力矩限位与关节限位进 [式 (27.3)](#eq-to-path),起终点条件进 [式 (27.4)](#eq-to-boundary)。[表 27.1](#tab-to-constraints) 归拢机器人轨迹优化里最常见的约束家族。

<a id="tab-to-constraints"></a>

*表 27.1：机器人轨迹优化中的约束家族(对应 [式 (27.3)](#eq-to-path)、[式 (27.4)](#eq-to-boundary))*

| 约束 | 数学形式 | 说明 |
|:---|:---|:---|
| 控制限(力矩) | $\underline{\boldsymbol{\tau}}\le\boldsymbol{\tau}_k\le\overline{\boldsymbol{\tau}}$ | 盒约束,有专门的高效解法([第 27.3.4 节](#subsec-to-constrained)) |
| 状态限(关节/速度) | $\underline{\mathbf{q}}\le\mathbf{q}_k\le\overline{\mathbf{q}}$ | 不等式路径约束,增广拉格朗日或内点 |
| 终端条件 | $\mathbf{x}_N=\mathbf{x}_{\text{goal}}$ 或 $\in\mathcal{X}_f$ | 硬等式或落入终端集(关乎 MPC 递归可行,下一章) |
| 接触互补 | $\phi_i(\mathbf{q})\ge0,\ \lambda_{n,i}\ge0,\ \phi_i\lambda_{n,i}=0$ | 逐接触点、*只对法向分量*写(切向由下一行的摩擦锥管,可正可负);接触把问题变混杂,[第 27.5 节](#sec-to-contact-spectrum) 专门处理 |
| 摩擦锥 | $\Vert \boldsymbol{\lambda}_t\Vert \le\mu\lambda_n$ | 二阶锥约束,足式/抓取必备([第 16.2 节](16_接触与碰撞动力学.md#sec-contact-friction)) |

<a id="subsec-to-cost-model"></a>
### 代价函数是建模决策,不是格式填空
写 OCP 的第一项真功夫不在求解,在*把问题写对*。两处最容易写错。

**「能量最优」先说清优化的是什么能量。** 最常见的运行代价 $\int\boldsymbol{\tau}^\top\mathbf{R}\boldsymbol{\tau}\,\mathrm{d}t$ 度量的是*控制努力*,不是真实能耗。更接近物理能量的候选有好几种,彼此并不等价:机械功率 $\boldsymbol{\tau}^\top\dot{\mathbf{q}}$;只计正功 $\max(\boldsymbol{\tau}^\top\dot{\mathbf{q}},0)$(电机刹车时未必能回收能量);电机铜耗(正比于电流平方乘绕组电阻,而电流大致正比于力矩——于是铜耗与 $\|\boldsymbol{\tau}\|^2$ 同型,但物理含义是发热而非做功);再算上减速器效率、摩擦、轮式平台的滚动阻力。这些定义会产生*完全不同*的最优运动:按力矩平方最优的解偏好小力矩长时间,按正功最优的解则乐于让重力做负功段「白拿」。研究目标若是「能量最优」,第一句话必须交代优化的是控制努力、机械功、正机械功还是电能。

**平滑项要经状态扩展进问题,别在代码里偷看上一步。** 想惩罚加加速度(jerk)或力矩变化率,离散上自然想写 $\sum_k\|\mathbf{u}_{k+1}-\mathbf{u}_k\|^2$——可它让第 $k$ 步的代价依赖*相邻节点*的变量,破坏了「代价只依赖本步 $(\mathbf{x}_k,\mathbf{u}_k)$」的 Markov 结构,后文按时间分解的求解器(DDP 族)吃不下它。正确做法是**状态扩展**:把要惩罚其变化率的那个量提进状态,它的变化率当新的控制。扩展后每步代价仍只看本步变量,结构保住了,平滑性也进了问题。

两种扩展法常被并列提起,但它们与动力学的关系*不同*,选错会悄悄换掉被优化的对象:

- **把力矩提进状态**($\mathbf{x}\leftarrow[\mathbf{q};\dot{\mathbf{q}};\boldsymbol{\tau}]$,新控制是 $\dot{\boldsymbol{\tau}}$)。原来的运动方程一字不动,只在它下面接一条 $\dot{\boldsymbol{\tau}}=\mathbf{u}_{\text{new}}$。动力学仍是完整的刚体动力学,力矩限仍写在同一个 $\boldsymbol{\tau}$ 上。要惩罚力矩变化率时,这是无损的做法。

- **把加速度提进状态**($\mathbf{x}\leftarrow[\mathbf{q};\dot{\mathbf{q}};\ddot{\mathbf{q}}]$,新控制是 jerk)。这一步实际上把动力学*换*成了一串纯积分器——$\ddot{\mathbf{q}}$ 由新控制直接指定,$\mathbf{M},\mathbf{C},\mathbf{g}$ 在方程里不再出现。得到的是一条运动学参考,不是一条力矩可行的轨迹。用它没有错,但必须知道自己在做什么:要么本来就只想生成参考(上一章那一类问题),要么在优化之后补一次逆动力学,把 $\boldsymbol{\tau}=\mathbf{M}\ddot{\mathbf{q}}+\mathbf{C}\dot{\mathbf{q}}+\mathbf{g}$ 算出来、把力矩限当作路径约束重新加回去。省掉这一步,解出来的“最优 jerk 轨迹”可能根本没有一台电机跑得动。

反面则是图省事在代码里直接访问上一节点的变量——问题定义与求解器假设从此对不上,出的错极难排查。

**连续问题必须先离散。** [定义 27.1](#def-to-ocp) 的决策变量是函数 $\mathbf{u}(\cdot)$,无穷维,计算机无法直接优化。一切数值方法的第一步都是把无穷维压成有限维。

<a id="der-to-discretize"></a>

> [!NOTE]
> **推导 27.1.1：从连续 OCP 到离散 OCP**
>
> **第 1 步(时间网格).** 取节点 $t_0<t_1<\cdots<t_N=T$(步长 $\Delta t$),$\mathbf{x}_k\approx\mathbf{x}(t_k)$、$\mathbf{u}_k\approx\mathbf{u}(t_k)$——把函数采样成有限序列,决策空间由无穷维降到 $Nn_u$ 维。 **第 2 步(积分变求和).** 运行代价用数值求积 $\int_0^T L\,\mathrm{d}t\approx\sum_{k=0}^{N-1}\ell(\mathbf{x}_k,\mathbf{u}_k)$,$\ell\approx\Delta t\,L$;$L$ 沿轨迹连续,网格够密时求和逼近积分。 **第 3 步(微分变积分器).** 动力学用单步积分器离散:显式 Euler $\mathbf{x}_{k+1}=\mathbf{x}_k+\Delta t\,\mathbf{f}(\mathbf{x}_k,\mathbf{u}_k)$、半隐式 Euler(先积速度再积位形,机器人常用、能量行为更好)或 Runge–Kutta。记离散映射 $\mathbf{x}_{k+1}=\mathbf{f}_d(\mathbf{x}_k,\mathbf{u}_k)$。 **第 4 步(得离散 OCP).**
>
>
> <a id="eq-to-discrete-ocp"></a>
>
> $$
> \min_{\{\mathbf{u}_k\}}\ \sum_{k=0}^{N-1}\ell(\mathbf{x}_k,\mathbf{u}_k)+\ell_f(\mathbf{x}_N)
>   \quad\text{s.t.}\quad \mathbf{x}_{k+1}=\mathbf{f}_d(\mathbf{x}_k,\mathbf{u}_k),\ \mathbf{x}_0\text{ 给定}. \tag{27.7}
> $$
>
>
> 注意积分器的选择同时决定物理保真与*梯度*质量——对 $\mathbf{f}_d$ 求导就是对 $\mathbf{f}$ 求导再套一层积分器的链式法则([第 27.4 节](#sec-to-gradients)),解析梯度必须一路传到积分器外层。 $\square$

<a id="ins-to-ocp-triple"></a>

> [!TIP]
> **洞见 27.1：OCP 是「代价 $+$ 动力学 $+$ 约束」的三合一**
>
> 把任务写成 OCP,本质是把三种此前散落的东西合并成一个对象:想要什么(代价 $L,\Phi$)、能做什么(动力学 $\mathbf{f}$)、不能越界什么(约束 $\mathbf{g},\mathbf{h},\mathbf{r}$)。这一步的威力是*统一权衡*:省力与快速、贴合与平滑、避障与省时之间的折衷,全部交给同一个 $\min$ 去算。上一章的解耦法是 OCP 的一个特例与近似——先固定形状(等价于把路径当硬约束)、再一维地优化时间;轨迹优化的全部价值,就在于何时值得松开这个特例、把几何与时间放进同一个优化里一起定。

> [!CAUTION]
> **陷阱：概念误区:把「轨迹优化」当成上一章「轨迹生成」的同义词**
>
> 轨迹生成是给定路径配一条可执行时间律,是插值加时间缩放,不含「针对综合代价求最优」;轨迹优化解的是含动力学与约束的 OCP,形状与时间一起被优化。混为一谈的后果是误以为「五次多项式加 TOPP 就是最优轨迹」——那只是*某条给定路径上的*时间最优,路径本身没被优化过。分清诉求:只问「这条路径上跑多快」用上一章;要「连路径带时间一起为某代价最优」才用本章。

<a id="sec-to-methods"></a>
## 直接法与间接法：离散与优化,孰先孰后
离散化交代了「变量怎么有限化」,但「怎么解 [式 (27.7)](#eq-to-discrete-ocp)」之前还有一个更根本的分岔:是先写下*最优解的必要条件*(一组含协态的微分方程)再数值求解,还是先把问题转录成一个*标准非线性规划*(NLP)再交给通用优化器?前者叫**间接法**(先优化、后离散),后者叫**直接法**(先离散、后优化)。这不是口味之争——它决定你要不要推协态、能不能处理不等式、初值好不好给、能不能实时。

### 间接法:先写最优的必要条件

<a id="subsec-to-indirect"></a> 间接法源自变分法与 Pontryagin 极小值原理(PMP)。其纲领是:最优解必然满足一组一阶必要条件,先把它们写出来,再数值求解。引入协态 $\boldsymbol{\lambda}(t)$ 与哈密顿量

<a id="eq-to-hamiltonian"></a>

$$
H(\mathbf{x},\mathbf{u},\boldsymbol{\lambda})=L(\mathbf{x},\mathbf{u})+\boldsymbol{\lambda}^\top\mathbf{f}(\mathbf{x},\mathbf{u}), \tag{27.8}
$$

PMP 给出状态方程 $\dot{\mathbf{x}}=\partial H/\partial\boldsymbol{\lambda}=\mathbf{f}$、协态方程 $\dot{\boldsymbol{\lambda}}=-\partial H/\partial\mathbf{x}$、极小条件 $\mathbf{u}^\star=\arg\min_{\mathbf{u}}H$,加上横截条件 $\boldsymbol{\lambda}(T)=\partial\Phi/\partial\mathbf{x}(T)$——定理陈述、证明与横截条件的完整推导在《控制理论》卷([第 85 章](../控制理论/14_变分法深化与庞特里亚金极大值原理.md)),此处只取用。状态在 $t=0$ 有初值、协态在 $t=T$ 有终值,这是一个*两点边值问题*,用打靶或配点解。

<a id="ins-to-costate"></a>

> [!TIP]
> **洞见 27.2：协态就是「代价对状态的敏感度」**
>
> 协态不是凭空的数学配件:$\boldsymbol{\lambda}(t)=\partial V/\partial\mathbf{x}(t)$,即最优 cost-to-go 对当前状态的梯度——「此刻状态动一点,未来总代价变多少」。这把间接法与动态规划接上了头:HJB 方程([《控制理论》第 86 章](../控制理论/15_动态规划、Bellman方程、HJB与黏性解.md))的 $\partial V/\partial\mathbf{x}$ 沿最优轨迹的取值,正是 PMP 的协态。下一节的 DDP 之所以强大,正在于它*同时*算 $V$ 的一阶(约等于协态)与二阶($\mathbf{V}_{xx}$,一阶必要条件里没有的曲率信息)。

<a id="der-to-costate"></a>

> [!NOTE]
> **推导 27.2.1：DDP 的 $\mathbf{V}_x$ 就是离散协态**
>
> (本推导预告性地借用下一节的值梯度 [式 (27.17)](#eq-to-Vx);初读只需记住结论「协态 $=$ 值函数的一阶」,读完 DDP 后向递推再回看这几行代数。)把 [式 (27.17)](#eq-to-Vx) 只取一阶信息:令标称即最优使 $\mathbf{Q}_u=\mathbf{0}$,则 $\mathbf{V}_x=\mathbf{Q}_x=\ell_x+\mathbf{A}^\top\mathbf{V}'_x$。记 $\boldsymbol{\lambda}_k:=\mathbf{V}_{x,k}$,立得离散协态递推
>
>
> <a id="eq-to-costate-disc"></a>
>
> $$
> \boldsymbol{\lambda}_k=\ell_x(\mathbf{x}_k,\mathbf{u}_k)+\mathbf{A}_k^\top\boldsymbol{\lambda}_{k+1},\qquad \boldsymbol{\lambda}_N=\ell_{f,x}, \tag{27.9}
> $$
>
>
> 正是协态方程 $\dot{\boldsymbol{\lambda}}=-\partial H/\partial\mathbf{x}$ 的离散版,终值即横截条件。于是间接法的协态就是 DDP 值函数的一阶;DDP 多算的 $\mathbf{V}_{xx}$ 是它多出的曲率,也是反馈增益 $\mathbf{K}$ 的来源。两条路不是对立的,是同一座值函数之山的一阶与二阶。 $\square$

### 直接法:先离散成非线性规划

<a id="subsec-to-direct"></a> 直接法把 [式 (27.7)](#eq-to-discrete-ocp) 直接当成一个大型稀疏 NLP,交给 SQP 或内点法。分支只在*哪些量当决策变量、动力学怎么进约束*:

单打靶  
只把控制序列 $\{\mathbf{u}_k\}$ 当决策变量,状态由前向仿真递推得出。变量最少,但病态:末端状态对早期控制的敏感度随时域指数放大,不稳定系统(倒立摆、双足)尤甚——改动第一步控制,整条尾巴跟着甩。

多重打靶 [Bock et al., 1984]  
把各节点状态 $\{\mathbf{x}_k\}$ 也提为决策变量,段内独立仿真,段间用**缺陷约束**缝合:

<a id="eq-to-defect"></a>

$$
\mathbf{x}_{k+1}-\mathbf{f}_d(\mathbf{x}_k,\mathbf{u}_k)=\mathbf{0},\qquad k=0,\dots,N-1. \tag{27.10}
$$

变量多了,换来三样:条件数大幅改善;段间可*并行*(线性化、积分逐段独立);允许从*不可行*初值起步(初始猜测不必满足动力学,缺陷在迭代中收缩到零)。还有一样藏在代数结构里:决策变量按时间排开后,KKT 系统呈*时间块带状*——第 $k$ 步只与 $k\pm1$ 步经 [式 (27.10)](#eq-to-defect) 耦合。结构化求解器(如 HPIPM 一类沿时域做 Riccati 消元的 QP 求解器 [Frison et al., 2020])吃的正是这个带状结构,复杂度对 $N$ 线性。感知 NMPC 一线的实现(Grandia 等 [Grandia et al., 2023])走的就是「多重打靶 $+$ 结构化 QP」这条路,下一章还会见到它的实时版。

直接配点 [Hargraves et al., 1987; Kelly, 2017]  
状态在每段用多项式表示(如 Hermite–Simpson 三次样条),在配点处强制动力学残差为零。状态与控制都是决策变量,动力学变成一组代数缺陷约束,NLP 极稀疏,离线问题最常用。足式的落脚-步态轨迹优化(如 TOWR 的相位式末端参数化 [Winkler et al., 2018],以及把高度图、落脚区域与躯干运动联合优化的地形感知一线)是直接法在四足上的具体化,正文在部六步态一章展开,此处只点名。

<a id="ins-to-defect"></a>

> [!TIP]
> **洞见 27.3：缺陷约束是「把仿真拆成可优化的碎块」**
>
> 单打靶把整条轨迹拴成一根长链:改任何早期控制,后面全被拖动,雅可比稠密且病态。多重打靶与配点的缺陷约束把这根长链剪成 $N$ 段短链,每段只管本段动力学、段间用等式缝合。代价是变量与约束变多,收益是雅可比变成块带状稀疏、条件数好、可并行、可从不可行初值起步。这是「用更多变量换更好结构」——与下一节 DDP 用 Bellman 分解换 $O(N)$ 复杂度,是同一种把「全局耦合」化成「局部 $+$ 缝合」的思想,只是 DDP 把缝合做进了递推、不显式列约束。

### 权衡与 DDP 的位置

<a id="subsec-to-tradeoff"></a> [表 27.2](#tab-to-methods) 对照两条路线。一句话:间接法精、直接法稳。间接法解的是真必要条件、精度高、协态自带敏感度,但要手推协态、初值极难猜(协态无物理直觉)、收敛半径小、不等式路径约束几乎无法处理(得预先知道约束何时激活的切换结构)。直接法把一切交给成熟的 NLP 求解器、不等式天然可入、初值好给,代价是维度高、解的是离散近似。

<a id="tab-to-methods"></a>

*表 27.2：直接法 vs 间接法*

| 维度 | 间接法(PMP,先优化) | 直接法(转录,先离散) |
|:---|:---|:---|
| 未知量 | 状态 $+$ 协态 $\boldsymbol{\lambda}$ | 状态 $+$ 控制(多重打靶/配点) |
| 核心对象 | 两点边值问题 | 大型稀疏 NLP |
| 不等式约束 | 难(需预知切换结构) | 易(NLP 天然支持) |
| 初值 | 协态难猜、收敛半径小 | 状态/控制易猜、鲁棒 |
| 精度 | 高(解真必要条件) | 取决于网格与阶次 |
| 自动化 | 要手推 $\partial H/\partial\mathbf{x}$ | 通用/结构化求解器 |

那 DDP 落在哪?先把归类问题答准:直接与间接的分界是*先离散还是先优化*,这两种情况已经穷尽,不存在第三种。DDP 从 [式 (27.7)](#eq-to-discrete-ocp) 出发——那已经是离散化之后的问题——所以它**属于直接法**,不是与两者并列的第三条路。

它的特别之处在直接法*内部*:同样是先离散,别人把离散 NLP 整个交给通用优化器,DDP 却不这么解。它在结构上像单打靶(只把控制当决策变量、状态由 rollout 得出,不引入节点状态与缺陷约束),却不用稠密 Newton,而是借动态规划把大问题按时间分解,逐时刻解一个小二次子问题。收益有三:避开了单打靶的稠密病态(时间分解替代了那根长链);每次迭代只花 $O(N)$;并且*顺带*得到一族时变反馈增益,而不只是一条开环轨迹。

它与间接法也有一处真实的接头,但那不是分类上的中间态,而是数学上的同一个量:[洞见 27.2.1](#der-to-costate) 会证明 DDP 的值梯度 $\mathbf{V}_x$ 就是离散协态。换句话说,间接法要手推的那组协态,DDP 作为后向递推的副产品自己算了出来,还多算了一阶曲率 $\mathbf{V}_{xx}$——反馈增益正来自这份曲率。对机器人这种高维、强非线性、要实时反馈的系统,DDP/iLQR 谱系成了事实标准,机器人侧的整套实现(SLQ、GNMS、FDDP 等)都在这一族里。下一节以它为主角。

> [!WARNING]
> **练习**
>
> 1.  (辨析)哪条路线会出现「协态终值 $\boldsymbol{\lambda}(T)=\partial\Phi/\partial\mathbf{x}$」这样的横截条件?(线索:间接法。)
>
> 2.  (缺陷约束)多重打靶为何允许从「不满足动力学」的初始猜测起步?(线索:动力学以缺陷等式 [式 (27.10)](#eq-to-defect) 进入,优化过程中才逐步缝合到零。)
>
> 3.  (选型)一个 $200$ 节点、带关节与力矩不等式的机械臂避障问题,先试间接法还是直接法?为什么?(线索:直接法——不等式天然、初值易给、无须手推协态。)

<a id="sec-to-ddp-robot"></a>
## 机器人上的 DDP 与 iLQR：后向递推与前向 rollout
离散 OCP [式 (27.7)](#eq-to-discrete-ocp) 的决策变量有 $Nn_u$ 个,直接上 Newton 要解一个 $Nn_u\times Nn_u$ 的线性系统,代价 $O((Nn_u)^3)$。但这个问题有极强的时间结构:第 $k$ 步的决策只通过 $\mathbf{x}_{k+1}$ 影响未来。动态规划正是吃这个结构的工具——定义最优 cost-to-go

<a id="eq-to-value"></a>

$$
V_k(\mathbf{x})=\min_{\mathbf{u}_k,\dots,\mathbf{u}_{N-1}}\ \sum_{j=k}^{N-1}\ell(\mathbf{x}_j,\mathbf{u}_j)+\ell_f(\mathbf{x}_N),
  \qquad V_N(\mathbf{x})=\ell_f(\mathbf{x}), \tag{27.11}
$$

它满足 Bellman 递推 $V_k(\mathbf{x})=\min_{\mathbf{u}}\big[\ell(\mathbf{x},\mathbf{u})+V_{k+1}(\mathbf{f}_d(\mathbf{x},\mathbf{u}))\big]$(动态规划的一般理论见 [《控制理论》第 86 章](../控制理论/15_动态规划、Bellman方程、HJB与黏性解.md))。理论上这把 $N$ 维联合优化拆成 $N$ 个逐时刻的小优化——可 $V_k$ 是任意函数,没法精确表示。DDP 的突破口(Mayne、Jacobson–Mayne [Mayne, 1966; Jacobson et al., 1970]):**沿一条标称轨迹 $(\bar{\mathbf{x}}_k,\bar{\mathbf{u}}_k)$ 把 Bellman 递推做二阶 Taylor 展开**,每步的小优化变成二次问题,可闭式求解。本节给出机器人装配所需的最小完整推导并逐步自验;收敛性、信赖域与约束 DDP 的一般理论是《控制理论》卷的正题([第 102 章](../控制理论/31_微分动态规划与iLQR轨迹优化.md)),不在此重推。

### 后向递推:值函数的二次模型与 Q 系数

<a id="subsec-to-backward"></a> 设已有 $V_{k+1}$ 在 $\bar{\mathbf{x}}_{k+1}$ 附近的二次模型,系数为梯度 $\mathbf{V}'_x$ 与 Hessian $\mathbf{V}'_{xx}$(撇号表 $k+1$ 步)。定义状态–动作值函数的扰动($\delta\mathbf{x}=\mathbf{x}-\bar{\mathbf{x}}_k$、$\delta\mathbf{u}=\mathbf{u}-\bar{\mathbf{u}}_k$):

<a id="eq-to-Qdef"></a>

$$
Q_k(\delta\mathbf{x},\delta\mathbf{u})=\ell(\bar{\mathbf{x}}_k+\delta\mathbf{x},\bar{\mathbf{u}}_k+\delta\mathbf{u})+V_{k+1}\big(\mathbf{f}_d(\bar{\mathbf{x}}_k+\delta\mathbf{x},\bar{\mathbf{u}}_k+\delta\mathbf{u})\big)-\text{常数}. \tag{27.12}
$$

<a id="der-to-qcoef"></a>

> [!NOTE]
> **推导 27.3.1：Q 函数六系数(逐步自验)**
>
> 把 [式 (27.12)](#eq-to-Qdef) 对 $(\delta\mathbf{x},\delta\mathbf{u})$ 展到二阶。记 $\mathbf{A}=\mathbf{f}_{d,x}$、$\mathbf{B}=\mathbf{f}_{d,u}$,代价的一、二阶为 $\ell_x,\ell_u,\ell_{xx},\ell_{uu},\ell_{ux}$。 **第 1 步(链式法则穿过动力学).** $V_{k+1}(\mathbf{f}_d(\cdot))$ 对 $\delta\mathbf{x}$ 的一阶导为 $\mathbf{A}^\top\mathbf{V}'_x$、对 $\delta\mathbf{u}$ 为 $\mathbf{B}^\top\mathbf{V}'_x$(工具:复合函数求导)。 **第 2 步(二阶导,出现动力学二阶张量).** 再求一次导,Hessian 里既有「雅可比夹 $\mathbf{V}'_{xx}$」的 Gauss–Newton 部分,又有「$\mathbf{V}'_x$ 缩并动力学二阶张量」的部分($\cdot$ 表按 $\mathbf{V}'_x$ 缩并)。合并代价项,得六系数:
>
>
> <a id="eq-to-Qxu"></a>
> <a id="eq-to-Qxxuu"></a>
> <a id="eq-to-Qux"></a>
>
> $$
> \begin{align*}
> \mathbf{Q}_x   &= \ell_x + \mathbf{A}^\top\mathbf{V}'_x, &
>   \mathbf{Q}_u   &= \ell_u + \mathbf{B}^\top\mathbf{V}'_x, \tag{27.13} \\
> \mathbf{Q}_{xx}&= \ell_{xx} + \mathbf{A}^\top\mathbf{V}'_{xx}\mathbf{A} + \mathbf{V}'_x\!\cdot\!\mathbf{f}_{d,xx}, &
>   \mathbf{Q}_{uu}&= \ell_{uu} + \mathbf{B}^\top\mathbf{V}'_{xx}\mathbf{B} + \mathbf{V}'_x\!\cdot\!\mathbf{f}_{d,uu}, \tag{27.14} \\
> \mathbf{Q}_{ux}&= \ell_{ux} + \mathbf{B}^\top\mathbf{V}'_{xx}\mathbf{A} + \mathbf{V}'_x\!\cdot\!\mathbf{f}_{d,ux}. & & \tag{27.15}
> \end{align*}
> $$
>
>
> *自验(维度与退化)*:$\mathbf{Q}_{uu}$ 是 $n_u\times n_u$、$\mathbf{Q}_{ux}$ 是 $n_u\times n_x$,与后面 $\mathbf{k},\mathbf{K}$ 的尺寸自洽;令 $\ell$ 二次、$\mathbf{f}_d$ 线性(二阶张量为零),六系数退化为 LQR 的常系数、递推即离散 Riccati——[例 27.1](#exam-to-lqr) 会把这条一致性检验完整走一遍。 $\square$

<a id="ins-to-ilqr"></a>

> [!TIP]
> **洞见 27.4：iLQR $=$ 扔掉那三个二阶张量**
>
> [式 (27.14)](#eq-to-Qxxuu)、[式 (27.15)](#eq-to-Qux) 里的 $\mathbf{V}'_x\!\cdot\!\mathbf{f}_{d,xx}$ 等三项,是动力学的二阶导数张量被值梯度缩并的结果。对机器人,$\mathbf{f}_{d,xx}$ 是 $n_x\times n_x\times n_x$ 的大张量,要二阶递推($\partial^2\mathrm{RNEA}$ 一类 [Singh et al., 2022])才算得动。**iLQR** [Li et al., 2004; Tassa et al., 2012]直接扔掉这三项,只留 Gauss–Newton 部分。代价是丢了 Newton 的二次收敛:Gauss–Newton 一般只有*线性*收敛,收敛率大致由被扔掉那三项在最优解处相对于保留部分的大小决定——被扔的越小,收敛越快。只有当 $\mathbf{V}'_x\!\cdot\!\mathbf{f}_{d,\cdot\cdot}$ 在解附近趋于可忽略时,才回到超线性乃至二次;非线性最小二乘里把这种情形叫*零残差*问题。所以“iLQR 收敛慢一点”不是一句定性的话,它有一个可以量的对象:同一问题上把二阶张量项算出来看它有多大,就知道这一步让掉了多少。收益则是每步省掉最贵的张量、$\mathbf{Q}_{uu}$ 更易保正定。经验分工:接触丰富、强非线性、追极致精度用完整 DDP;多数机器人实时任务用 iLQR 足够——机器人侧的主力实现(SLQ 连续时间变体、GNMS 多重打靶变体 [Neunert et al., 2018],以及 Crocoddyl [Mastalli et al., 2020]、ALTRO [Howell et al., 2019])默认都走 Gauss–Newton。

### 最优修正:前馈 $\mathbf{k}$ 与反馈增益 $\mathbf{K}$

<a id="subsec-to-gains"></a> $Q_k$ 是 $\delta\mathbf{u}$ 的二次型,逐时刻小优化 $\min_{\delta\mathbf{u}}Q_k$ 有闭式解。

<a id="der-to-gains"></a>

> [!NOTE]
> **推导 27.3.2：前馈、反馈与值函数递推(逐步自验)**
>
> **第 1 步(对 $\delta\mathbf{u}$ 求极小).** $Q_k=\text{const}+\mathbf{Q}_x^\top\delta\mathbf{x}+\mathbf{Q}_u^\top\delta\mathbf{u}+\tfrac12\delta\mathbf{x}^\top\mathbf{Q}_{xx}\delta\mathbf{x}+\delta\mathbf{u}^\top\mathbf{Q}_{ux}\delta\mathbf{x}+\tfrac12\delta\mathbf{u}^\top\mathbf{Q}_{uu}\delta\mathbf{u}$。令 $\partial Q_k/\partial\delta\mathbf{u}=\mathbf{Q}_u+\mathbf{Q}_{uu}\delta\mathbf{u}+\mathbf{Q}_{ux}\delta\mathbf{x}=\mathbf{0}$(工具:二次型驻点;可行因 $\mathbf{Q}_{uu}\succ0$,不满足时见正则化),解出仿射策略
>
>
> <a id="eq-to-kK"></a>
>
> $$
> \delta\mathbf{u}^\star(\delta\mathbf{x})=\underbrace{-\mathbf{Q}_{uu}^{-1}\mathbf{Q}_u}_{\mathbf{k}\ \text{(前馈)}}+\underbrace{(-\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux})}_{\mathbf{K}\ \text{(反馈增益)}}\delta\mathbf{x}=\mathbf{k}+\mathbf{K}\,\delta\mathbf{x}. \tag{27.16}
> $$
>
>
> **第 2 步(回代得 $V_k$ 的二次模型).** 把 [式 (27.16)](#eq-to-kK) 代回 $Q_k$、按 $\delta\mathbf{x}$ 阶次归并:
>
>
> <a id="eq-to-Vx"></a>
> <a id="eq-to-Vxx"></a>
> <a id="eq-to-dV"></a>
>
> $$
> \begin{align*}
> \mathbf{V}_x &= \mathbf{Q}_x+\mathbf{K}^\top\mathbf{Q}_{uu}\mathbf{k}+\mathbf{K}^\top\mathbf{Q}_u+\mathbf{Q}_{ux}^\top\mathbf{k}
>              \;\overset{!}{=}\;\mathbf{Q}_x-\mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_u, \tag{27.17} \\
> \mathbf{V}_{xx} &= \mathbf{Q}_{xx}+\mathbf{K}^\top\mathbf{Q}_{uu}\mathbf{K}+\mathbf{K}^\top\mathbf{Q}_{ux}+\mathbf{Q}_{ux}^\top\mathbf{K}
>              \;\overset{!}{=}\;\mathbf{Q}_{xx}-\mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}, \tag{27.18} \\
> \Delta V_k &= -\tfrac12\,\mathbf{Q}_u^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_u=\tfrac12\,\mathbf{k}^\top\mathbf{Q}_u. \tag{27.19}
> \end{align*}
> $$
>
>
> **自验(两种写法必须一致).** 代 $\mathbf{K}=-\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}$:$\mathbf{K}^\top\mathbf{Q}_{uu}\mathbf{K}=\mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}$,$\mathbf{K}^\top\mathbf{Q}_{ux}=\mathbf{Q}_{ux}^\top\mathbf{K}=-\mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}$,三项相加得 $-\mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}$,与 [式 (27.18)](#eq-to-Vxx) 右式吻合;[式 (27.17)](#eq-to-Vx) 同理。数值上首选左边的「$\mathbf{K}$ 形式」,理由是*对称性*:$\mathbf{K}^\top\mathbf{Q}_{uu}\mathbf{K}$ 与 $\mathbf{K}^\top\mathbf{Q}_{ux}+\mathbf{Q}_{ux}^\top\mathbf{K}$ 逐项都是对称阵之和,浮点下算出来仍严格对称;右式在 $\mathbf{Q}_{uu}$ 近奇异时会因舍入丢失对称性。
>
> 要防止一处误读:这只保对称,*不*保 $\mathbf{V}_{xx}\succeq0$。半正定与写成哪种形式无关,它等价于 $\mathbf{Q}_{xx}\succeq\mathbf{Q}_{ux}^\top\mathbf{Q}_{uu}^{-1}\mathbf{Q}_{ux}$,也就是要求整块 Hessian $\big[\begin{smallmatrix}\mathbf{Q}_{xx}&\mathbf{Q}_{ux}^\top\\\mathbf{Q}_{ux}&\mathbf{Q}_{uu}\end{smallmatrix}\big]\succeq0$——这在远离最优时并不成立。一个标量反例就够:取 $\mathbf{Q}_{xx}=0$、$\mathbf{Q}_{ux}=1$、$\mathbf{Q}_{uu}=1$,则 $\mathbf{K}=-1$,两式都给 $\mathbf{V}_{xx}=0+1-1-1=-1<0$。要真让 $\mathbf{V}_{xx}\succeq0$,得靠下面的正则化把整块 Hessian 抬起来,不能靠换写法。 $\square$

<a id="ins-to-kK"></a>

> [!TIP]
> **洞见 27.5：前馈压代价、反馈抗偏差——DDP 一次给出「轨迹 $+$ 控制器」**
>
> [式 (27.16)](#eq-to-kK) 两项分工鲜明:前馈 $\mathbf{k}$ 是开环修正,把标称控制往代价下降最快的方向推;反馈 $\mathbf{K}\delta\mathbf{x}$ 是闭环修正,真实状态偏离标称时按线性律拉回。这是 DDP 族相对直接法 NLP 的独有优势:*一次求解同时产出开环最优轨迹与一族时变反馈增益*。这不是纸面性质——全身非线性 MPC 在真机上下发的控制器就是 $\mathbf{u}_n(\mathbf{x})=\mathbf{u}^{\mathrm{ff}}_n+\mathbf{K}_n(\mathbf{x}_n-\mathbf{x}_n^{\text{ref}})$ 这一形 [Neunert et al., 2018]:两次重优化之间,机器人靠 $\mathbf{K}_n$ 顶住扰动。间接法的一阶必要条件里根本没有 $\mathbf{K}$,因为它只到值函数的一阶;$\mathbf{K}$ 恰是二阶曲率的产物。

<a id="exam-to-lqr"></a>

> [!TIP]
> **例 27.1：LQR 是 DDP 的线性–二次退化(自验 DDP $\supset$ LQR)**
>
> 取时不变线性动力学 $\mathbf{f}_d=\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}$(三个二阶张量为零)与二次代价 $\ell=\tfrac12\mathbf{x}^\top\mathbf{Q}_c\mathbf{x}+\tfrac12\mathbf{u}^\top\mathbf{R}_c\mathbf{u}$、$\ell_f=\tfrac12\mathbf{x}^\top\mathbf{Q}_f\mathbf{x}$。记第 $k{+}1$ 步的 $\mathbf{V}_{xx}$ 为 $\mathbf{P}_{k+1}$($\mathbf{P}_N=\mathbf{Q}_f$)。六系数化为 $\mathbf{Q}_{xx}=\mathbf{Q}_c+\mathbf{A}^\top\mathbf{P}_{k+1}\mathbf{A}$、$\mathbf{Q}_{uu}=\mathbf{R}_c+\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{B}$、$\mathbf{Q}_{ux}=\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{A}$。代入 [式 (27.16)](#eq-to-kK):
>
>
> $$
> \mathbf{K}=-(\mathbf{R}_c+\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{B})^{-1}\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{A},
> $$
>
>
> 正是离散 LQR 最优增益;代入 [式 (27.18)](#eq-to-Vxx):
>
>
> $$
> \mathbf{P}_k=\mathbf{Q}_c+\mathbf{A}^\top\mathbf{P}_{k+1}\mathbf{A}-\mathbf{A}^\top\mathbf{P}_{k+1}\mathbf{B}(\mathbf{R}_c+\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{B})^{-1}\mathbf{B}^\top\mathbf{P}_{k+1}\mathbf{A},
> $$
>
>
> 正是离散 Riccati 递推(LQR 与 Riccati 的完整理论见 [《控制理论》第 87 章](../控制理论/16_LQR、LQG与Riccati方程深度解析.md))。且线性系统标称即最优使 $\mathbf{Q}_u=\mathbf{0}$、前馈 $\mathbf{k}=\mathbf{0}$、一次迭代即收敛。这坐实了 [式 (27.3.1)](#der-to-qcoef) 的自验断言:DDP 是 LQR 向非线性、非二次的推广;DDP 沿标称二阶展开后,每步的局部子问题恰是一个时变 LQR。

### 前向 rollout、正则化与线搜索

<a id="subsec-to-forward"></a> 后向扫从 $k=N-1$ 递推到 $0$(起点 $\mathbf{V}_N=\ell_{f,x}$、$\mathbf{V}_{N,xx}=\ell_{f,xx}$),存下每步 $(\mathbf{k}_k,\mathbf{K}_k)$;前向扫再用它们生成新轨迹。这里有两处工程要害。

<a id="der-to-forward"></a>

> [!NOTE]
> **推导 27.3.3：前向 rollout 与线搜索:前馈缩放、反馈不缩放**
>
> 从 $\hat{\mathbf{x}}_0=\mathbf{x}_0$ 出发,逐步
>
>
> <a id="eq-to-forward"></a>
>
> $$
> \hat{\mathbf{u}}_k=\bar{\mathbf{u}}_k+\alpha\,\mathbf{k}_k+\mathbf{K}_k(\hat{\mathbf{x}}_k-\bar{\mathbf{x}}_k),\qquad
>   \hat{\mathbf{x}}_{k+1}=\mathbf{f}_d(\hat{\mathbf{x}}_k,\hat{\mathbf{u}}_k). \tag{27.20}
> $$
>
>
> **关键(易错)**:步长 $\alpha\in(0,1]$ 只乘前馈 $\mathbf{k}_k$,不乘反馈 $\mathbf{K}_k$。为什么:$\mathbf{k}$ 是基于线性化的开环增量,走大了会离开二次模型的信赖域,所以要线搜索缩它;而 $\mathbf{K}(\hat{\mathbf{x}}-\bar{\mathbf{x}})$ 是对实际偏差的闭环校正,缩它会让 rollout 失去稳定作用、反而放大偏差 [Tassa et al., 2012]。 **Armijo 准则**:由 [式 (27.19)](#eq-to-dV),沿 $\alpha$ 的期望下降取正量 $\Delta J(\alpha):=-\big[\alpha\sum_k\mathbf{k}_k^\top\mathbf{Q}_{u,k}+\tfrac{\alpha^2}{2}\sum_k\mathbf{k}_k^\top\mathbf{Q}_{uu,k}\mathbf{k}_k\big]$;代入 $\mathbf{k}=-\mathbf{Q}_{uu}^{-1}\mathbf{Q}_u$ 得 $\Delta J(\alpha)=(\alpha-\tfrac{\alpha^2}{2})\sum_k\mathbf{Q}_{u,k}^\top\mathbf{Q}_{uu,k}^{-1}\mathbf{Q}_{u,k}>0$(对 $\alpha\in(0,1]$)。接受 $\alpha$ 当且仅当实际下降 $\ge c\,\Delta J(\alpha)$($c\approx10^{-4}$),否则回溯 $\alpha\leftarrow\beta\alpha$。 $\square$

**正则化:让 $\mathbf{Q}_{uu}$ 可逆且方向下降。** 远离最优时 $\mathbf{Q}_{uu}$ 可能非正定,[式 (27.16)](#eq-to-kK) 的求逆失效或给出上升方向。最简单的补救是控制正则 $\tilde{\mathbf{Q}}_{uu}=\mathbf{Q}_{uu}+\rho\mathbf{I}$,但 $\rho\to\infty$ 时 $\mathbf{k},\mathbf{K}$ 都趋零、迭代原地踏步。更好的是状态正则 [Tassa et al., 2012]:把 $\rho\mathbf{I}$ 加在 $\mathbf{V}'_{xx}$ 上,

<a id="eq-to-reg"></a>

$$
\tilde{\mathbf{Q}}_{uu}=\ell_{uu}+\mathbf{B}^\top(\mathbf{V}'_{xx}+\rho\mathbf{I})\mathbf{B},\qquad
  \tilde{\mathbf{Q}}_{ux}=\ell_{ux}+\mathbf{B}^\top(\mathbf{V}'_{xx}+\rho\mathbf{I})\mathbf{A}, \tag{27.21}
$$

其反馈 $\mathbf{K}$ 不随 $\rho$ 退化,惩罚的是「状态偏离标称」而非「控制变化」。$\rho$ 按信赖域自适应:接受步则减小(趋近 Newton),拒绝步则增大(趋近梯度方向)。这套全局化策略的收敛性分析属《控制理论》卷([第 102 章](../控制理论/31_微分动态规划与iLQR轨迹优化.md)),工程上记住次序即可:先 Cholesky 试 $\mathbf{Q}_{uu}$,失败即加大 $\rho$ 重算本步。

### 约束怎么进 DDP 族

<a id="subsec-to-constrained"></a> 裸 DDP 解的是无约束 OCP,而机器人处处是约束([表 27.1](#tab-to-constraints))。麻烦的根子在结构:DDP 的高效来自 Riccati 型后向递推,而这套递推天然只认「代价 $+$ 动力学」,不等式约束没有位置。工程于是发展出几条把约束*折进*这套递推的路线,每条都有机器人上的实锚:

等式约束:投影消元。  
若等式约束(如摆动足速度跟随、接触点不滑)对控制的雅可比行满秩,可在解 QP 子问题前做一次变量代换 $\delta\mathbf{w}=\mathbf{P}\,\delta\tilde{\mathbf{w}}+\mathbf{p}$,其中

<a id="eq-to-projection"></a>

$$
\nabla\mathbf{G}^\top\mathbf{P}=\mathbf{0},\qquad \nabla\mathbf{G}^\top\mathbf{p}=-\mathbf{G}, \tag{27.22}
$$

即 $\mathbf{P}$ 张成约束雅可比的零空间、$\mathbf{p}$ 修正当前违反量。代换后子问题只剩代价与动力学,Riccati 一遍就解;由于每条约束只涉及单个节点的变量,这一投影保持时间带状稀疏、还能逐节点并行 [Grandia et al., 2023]。

不等式约束:增广拉格朗日(AL)。  
构造增广拉格朗日函数 $\mathcal{L}_A$,把不等式折进代价;**内层**对原变量做一整轮等式约束 DDP/SLQ 求解 $(\mathbf{x}^\star_{k+1},\mathbf{u}^\star_{k+1})=\arg\min\mathcal{L}_A(\cdot,\boldsymbol{\mu}_k)$,**外层**沿对偶方向更新乘子

<a id="eq-to-al"></a>

$$
\boldsymbol{\mu}_{k+1}=\boldsymbol{\Pi}\big(\boldsymbol{\mu}_k,\ \mathbf{h}(\mathbf{x}^\star_{k+1},\mathbf{u}^\star_{k+1})\big), \tag{27.23}
$$

交替至 KKT 点 [Sleiman et al., 2021]。乘子承担「精确满足」的活儿,罚参数只需适中——这正是 AL 优于纯罚函数的根本(一般理论见 [《控制理论》第 102 章](../控制理论/31_微分动态规划与iLQR轨迹优化.md))。ALTRO [Howell et al., 2019] 在 AL 收敛后再接一步投影精修,把约束违反压到求解器容差之下。

不等式约束:松弛障碍。  
把不等式化成障碍函数加进代价、在临界处二次延拓使梯度有界(下一章 [式 (28.14)](28_机器人模型预测控制.md#eq-mpc-relaxed-barrier) 给出显式分段并自验)。它保持问题无约束、实现最简,代价是约束满足从「必须」降为「重罚」;同一框架(如 OCS2)往往 AL 与松弛障碍两条都备,按约束的「红线程度」选用。

控制盒约束:Box-DDP。  
力矩限 $\underline{\boldsymbol{\tau}}\le\boldsymbol{\tau}\le\overline{\boldsymbol{\tau}}$ 最常见,把 $\min_{\delta\mathbf{u}}Q_k$ 换成带盒约束的二次子问题、用投影 Newton 活动集解,$\mathbf{K}$ 只在非激活分量上非零 [Tassa et al., 2014]。廉价、专治控制限。

可行性放松:FDDP。  
允许中间迭代不满足动力学(像多重打靶那样存缺陷 gap),从不可行初值起步、gap 随迭代收缩 [Mastalli et al., 2022]——Crocoddyl 的默认求解器,后文接触隐式一线([第 27.5 节](#sec-to-contact-spectrum))的真机实现用的正是它的盒约束版。

<a id="ins-to-al"></a>

> [!TIP]
> **洞见 27.6：约束 DDP $=$ 把约束折进代价或子问题,骨架仍是后向–前向**
>
> 无论投影、AL、障碍、Box 还是 FDDP,骨架都没变:后向算 Q 系数与 $\mathbf{k},\mathbf{K}$、前向 rollout 加线搜索。它们只是在不同位置各打一个补丁——投影把等式*消元掉*(改变量)、AL 与障碍把不等式*折进代价*(改 $\ell$)、Box 把盒约束*折进 $\delta\mathbf{u}$ 子问题*(改逐步极小化)、FDDP 把*可行性放松*(改 rollout)。这解释了整个谱系为何能共用同一套 $O(N)$ 递推内核、只在边缘改装,也是它相对通用 NLP 求解器的效率来源。

> [!CAUTION]
> **陷阱：思维陷阱:用巨大罚项代替 AL 处理硬约束**
>
> 为省事把约束 $\mathbf{c}=\mathbf{0}$ 写成代价 $\tfrac{\varrho}{2}\|\mathbf{c}\|^2$ 并取巨大 $\varrho$:$\varrho$ 一大,$\mathbf{Q}_{uu}$ 条件数随之爆炸、DDP 病态;$\varrho$ 一小,约束满足不了。AL 的乘子机制正是为此而生——乘子管精确满足,罚只需适中([式 (27.23)](#eq-to-al))。

> [!CAUTION]
> **陷阱：概念误区:把线搜索的 $\alpha$ 也乘到反馈 $\mathbf{K}$ 上**
>
> 见 [第 27.3.3 节](#der-to-forward):$\alpha$ 只缩前馈。把 $\alpha$ 乘 $\mathbf{K}$ 会削弱闭环校正,rollout 对标称的偏差得不到修正、状态越滚越偏,表现为小 $\alpha$ 时轨迹反而炸开、线搜索永远失败。

> [!WARNING]
> **练习**
>
> 1.  (自验)令 $\ell$ 二次、$\mathbf{f}_d$ 线性,从 [式 (27.18)](#eq-to-Vxx) 推出离散 Riccati 方程,对照 [例 27.1](#exam-to-lqr)。
>
> 2.  (iLQR)列出 iLQR 相对完整 DDP 每步省掉的三个张量,并说明为何机器人上它们最贵。(线索:$\mathbf{f}_{d,xx},\mathbf{f}_{d,uu},\mathbf{f}_{d,ux}$;需二阶动力学递推。)
>
> 3.  (约束选型)要给四足加「摆动腿不撞地」的状态不等式,Box-DDP 够吗?(线索:不够——Box 只管控制盒;状态不等式走 AL 或障碍。)

<a id="sec-to-gradients"></a>
## 解得快的两道门槛：解析梯度与流形
上一节的六系数、增益,全都建在动力学雅可比 $\mathbf{A}=\mathbf{f}_{d,x}$、$\mathbf{B}=\mathbf{f}_{d,u}$ 之上——每个节点、每次迭代都要一份。这一节回答两个「解得动之后怎么解得快、解得对」的问题:导数从哪来(解析梯度),以及状态住在流形上时加减法怎么办。

### 为什么解析梯度是实时的分水岭

<a id="subsec-to-whyanalytic"></a> 最省事的做法是有限差分:$\partial\mathbf{f}/\partial x_j\approx[\mathbf{f}(\mathbf{x}+\varepsilon\mathbf{e}_j)-\mathbf{f}(\mathbf{x}-\varepsilon\mathbf{e}_j)]/2\varepsilon$。算一笔账:对 $36$ 自由度人形,中心差分算一次 $\partial\boldsymbol{\tau}/\partial\mathbf{q}$ 要对每个坐标各扰动两次,共 $2\times36+1=73$ 次逆动力学调用;一次求解要在 $50\!\sim\!100$ 个时域节点、$5\!\sim\!20$ 次迭代上各算一份雅可比,一秒钟重解上百次——每秒数千到上万次*雅可比*评估、数十万次逆动力学调用,有限差分在预算内根本算不完。解析路线(递推算法一章的 $\partial\mathrm{RNEA}$,[第 14.6 节](14_牛顿-欧拉递推与空间向量算法.md#sec-rnea-derivatives))把同一份雅可比压到约三倍 RNEA 的代价。这不是快一点,是实时可行与完全不可行的分水岭。

<a id="ins-to-zeromode"></a>

> [!TIP]
> **洞见 27.7：有限差分不只是慢,它还污染 DDP 的稀疏与稳定**
>
> 比慢更隐蔽的是精度之害。系统静止且无重力时,$\partial\boldsymbol{\tau}/\partial\dot{\mathbf{q}}=\mathbf{C}(\mathbf{q},\mathbf{0})$ 理论上严格为零(科氏项对速度双线性);有限差分却给出 $\sim10^{-7}$ 量级的稠密残差。后向递推 [式 (27.15)](#eq-to-Qux) 把这些伪非零当真:本应带状稀疏的结构被误判为稠密、$\mathbf{Q}_{uu}$ 条件数虚高、反馈增益里混进数值噪声,控制器在平衡点持续微抖。解析导数从递推的代数结构直接算,输入为零则相关项自动消失、精确返回零(承 [洞见 14.8](14_牛顿-欧拉递推与空间向量算法.md#ins-rnea-zeromode))。由此一条准则:**梯度要么解析、要么自动微分,绝不有限差分**——有限差分只留作验证解析导数正确性之用。

### 装配 DDP 所需的 $\mathbf{A},\mathbf{B}$

<a id="subsec-to-assembleAB"></a> 递推算法一章的 ID–FD 互逆恒等式([式 (14.18)](14_牛顿-欧拉递推与空间向量算法.md#eq-rnea-idfd))给出正动力学导数、无需直接微分 ABA:$\partial\ddot{\mathbf{q}}/\partial\mathbf{q}=-\mathbf{M}^{-1}\partial\boldsymbol{\tau}/\partial\mathbf{q}$、$\partial\ddot{\mathbf{q}}/\partial\dot{\mathbf{q}}=-\mathbf{M}^{-1}\partial\boldsymbol{\tau}/\partial\dot{\mathbf{q}}$、$\partial\ddot{\mathbf{q}}/\partial\boldsymbol{\tau}=\mathbf{M}^{-1}$。

<a id="der-to-AB"></a>

> [!NOTE]
> **推导 27.4.2：从解析动力学导数到离散 $\mathbf{A},\mathbf{B}$**
>
> **第 1 步(连续雅可比).** 对 $\mathbf{f}=[\dot{\mathbf{q}};\mathrm{FD}]$ 分块求导:
>
>
> <a id="eq-to-continuousAB"></a>
>
> $$
> \frac{\partial\mathbf{f}}{\partial\mathbf{x}}
>   =\begin{bmatrix}\mathbf{0}&\mathbf{I}\\[3pt]-\mathbf{M}^{-1}\partial\boldsymbol{\tau}/\partial\mathbf{q}&-\mathbf{M}^{-1}\partial\boldsymbol{\tau}/\partial\dot{\mathbf{q}}\end{bmatrix},
>   \qquad
>   \frac{\partial\mathbf{f}}{\partial\mathbf{u}}=\begin{bmatrix}\mathbf{0}\\[3pt]\mathbf{M}^{-1}\end{bmatrix}, \tag{27.24}
> $$
>
>
> 其中 $\partial\boldsymbol{\tau}/\partial\dot{\mathbf{q}}$ 与 $\partial\boldsymbol{\tau}/\partial\mathbf{q}$ 由 $\partial\mathrm{RNEA}$ 的解析导数递推([定理 14.8](14_牛顿-欧拉递推与空间向量算法.md#thm-rnea-dqd)、[式 (14.21)](14_牛顿-欧拉递推与空间向量算法.md#eq-rnea-dX)、[式 (14.22)](14_牛顿-欧拉递推与空间向量算法.md#eq-rnea-dq-fwd),跑满 $N_j$ 列总复杂度 $O(N_j^2)$)供给,$\partial\mathrm{FD}/\partial\boldsymbol{\tau}=\mathbf{M}^{-1}$([式 (14.17)](14_牛顿-欧拉递推与空间向量算法.md#eq-rnea-placement))由 [式 (14.16)](14_牛顿-欧拉递推与空间向量算法.md#eq-rnea-minv) 供给 [Carpentier et al., 2018]。 **第 2 步(穿过积分器).** DDP 要的是离散雅可比。对显式 Euler,链式法则给 $\mathbf{A}=\mathbf{I}+\Delta t\,\partial\mathbf{f}/\partial\mathbf{x}$、$\mathbf{B}=\Delta t\,\partial\mathbf{f}/\partial\mathbf{u}$;Runge–Kutta 则对各 stage 求导后按系数组合。 **第 3 步(供后向扫).** 把 $\mathbf{A},\mathbf{B}$ 代入 [式 (27.13)](#eq-to-Qxu)、[式 (27.14)](#eq-to-Qxxuu)、[式 (27.15)](#eq-to-Qux),DDP/iLQR 所需的一阶信息就位;完整 DDP 的二阶张量由 $\partial^2\mathrm{RNEA}$ 的 $O(N_jd^2)$ 递推供给 [Singh et al., 2022] ($N_j$ 为关节数、$d$ 为树深,勿与时域节点数 $N$ 混)。 $\square$

**一次迭代的账:为何对时域线性。** 后向扫每个节点算六系数并做一次 $n_u\times n_u$ 的求逆,$O(Nn_u^3)$;前向扫每节点一次正动力学 rollout(ABA)加一份解析导数(约三倍 RNEA),也是 $O(N)$。合计每次迭代对时域节点数 $N$ 线性——这正是 Bellman 时间分解相对稠密 NLP($O((Nn_u)^3)$)的根本优势,也是 DDP/iLQR 能进实时 MPC 的算法前提。

<a id="ins-to-kernel"></a>

> [!TIP]
> **洞见 27.8：递推算法一章的计算内核在这里兑现**
>
> [第 27.4.2 节](#der-to-AB) 是一条贯穿部二到部四的价值链:递推算法一章造出 RNEA/ABA/Minv 与它们的解析导数,当时说它们是交给最优控制的计算内核([第 14.7.1 节](14_牛顿-欧拉递推与空间向量算法.md#subsec-rnea-interface));本节正是兑现——DDP 每个节点的 $\mathbf{A},\mathbf{B}$ 就是那套导数的直接装配。只要 $\partial\mathrm{RNEA}$ 算好,正动力学导数、进而 DDP 的全部梯度,都只差一次 $\mathbf{M}^{-1}$ 乘。这也是现代机器人轨迹优化框架把「解析动力学导数」当一等公民、与求解器同等重要的原因。

### 流形上的轨迹优化:浮基与 $\mathrm{SE}(3)$

<a id="subsec-to-manifold"></a> 定基机械臂的状态住在 $\mathbb{R}^{n_x}$,前面的 DDP 直接可用。浮动基座机器人的位形含 $\mathrm{SE}(3)$ 位姿——它是流形不是向量空间,$\mathbf{x}+\delta\mathbf{x}$ 没有定义,DDP 的 $\delta\mathbf{x}$ 展开会失效。

<a id="der-to-lie"></a>

> [!NOTE]
> **推导 27.4.3：把 DDP 抬到流形:切空间扰动与 retraction**
>
> **第 1 步(状态差改为流形残差).** 把 $\delta\mathbf{x}=\mathbf{x}-\bar{\mathbf{x}}$ 换成切空间残差 $\delta\mathbf{x}=\mathbf{x}\ominus\bar{\mathbf{x}}$,$\mathrm{SE}(3)$ 部分即右扰动 $\delta\boldsymbol{\phi}=\mathrm{Log}(\bar{\mathbf{T}}^{-1}\mathbf{T})$(承《数学基础》卷李群与递推算法一章的右扰动约定)。本章状态是 $\mathbf{x}=[\mathbf{q};\dot{\mathbf{q}}]$([第 27 章](#note-to-notation)),两块都要算:位形块的扰动住在位形流形的切空间里,维数 $n_v=n_j+6$(浮基,注意 $n_q\neq n_v$);速度块本身就是向量空间,再贡献 $n_v$ 维。所以 $\delta\mathbf{x}$ 住在 $2n_v$ 维切空间,不是 $n_v$ 维——只按位形算会把状态扰动少算一半,后向递推的矩阵尺寸随即全错。 **第 2 步(雅可比在切空间取).** $\mathbf{A},\mathbf{B}$ 改为切空间对切空间的映射 $\mathbf{A}=\partial(\mathbf{f}_d\ominus\bar{\mathbf{x}}')/\partial\delta\mathbf{x}$,用李群右雅可比与伴随修正,返回 $2n_v\times2n_v$($\mathbf{B}$ 则是 $2n_v\times n_u$)。 **第 3 步(rollout 用 retraction).** 前向更新的 $\mathrm{SE}(3)$ 分量用指数映射 $\mathbf{T}\leftarrow\bar{\mathbf{T}}\,\mathrm{Exp}(\delta\boldsymbol{\phi})$ 而非向量加。硬接触时间步进给了一个现成实例:$\mathbf{q}_{i+1}=\mathbf{q}_i\oplus\dot{\mathbf{q}}_{i+1}\,\mathrm{d}t$,位形在 $\mathrm{SE}(3)\times\mathbb{R}^{n_j}$ 上、速度在其切空间里,$\oplus$ 就是这一步 retraction [Kim et al., 2024]。其余后向–前向递推原样不变。 $\square$

<a id="ins-to-lie"></a>

> [!TIP]
> **洞见 27.9：流形 DDP $=$ 把 $+$ 换成 $\oplus$、导数搬到切空间**
>
> 这条改造与全卷「在流形上做微积分」的主线一脉相承:运动学用右扰动定义几何雅可比、递推算法的解析导数在切空间返回 $n_v\times n_v$、浮动基座把基座当六自由度关节——到本章,DDP 只需把「状态相减」理解为切空间残差、「状态更新」理解为 retraction,抽象骨架一字不动。这是把机器人轨迹优化建在形态无关公共基础上的直接好处:同一套 DDP 内核,定基臂、四足、人形一份代码通吃,形态差异全部封装在「流形是谁、切空间多大」里。姿态参数化对*凸*优化的影响(欧拉角小角映射 vs 旋转矩阵变分线性化)是下一章 MPC 的正题,此处按下。

<a id="sec-to-contact-spectrum"></a>
## 接触怎么进优化：从全给定到全交给求解器
腿足与操作的轨迹优化绕不开接触,而接触带来的麻烦是*结构性*的。接触动力学一章立过这组条件([式 (16.1)](16_接触与碰撞动力学.md#eq-contact-signorini)、[式 (16.3)](16_接触与碰撞动力学.md#eq-contact-complementarity)):法向间隙与法向力非负且互补——$\phi(\mathbf{q})\ge0$、$\lambda_n\ge0$、$\phi\,\lambda_n=0$,要么分离无力、要么贴地受力,没有中间态。这意味着系统在「脚着地」与「脚离地」两套光滑动力学之间*切换*:OCP 从一个光滑问题变成**混杂**问题。往哪个方向解,取决于一个问题:*关于接触,你愿意预先告诉优化器多少?*回答从多到少排成一根轴,本节顺着它走三档。贯穿的例子还是那台要跳沟的四足:起跳与落地的*时刻*和*顺序*,是预先排好,还是交给优化自己定?

### 第一档:序列与时刻全给定——分段光滑 OCP

<a id="subsec-to-mode-given"></a> 最工程化的做法:由步态调度器把接触序列连同各段时刻全部排好(先蹬地 $0.3$ 秒、腾空 $0.4$ 秒、落地),每段之内接触集合固定、动力学光滑,段间用切换条件缝合——问题退回一串常规 OCP,前几节的机器一件不改就能用。

段内的动力学要*接触一致*:支撑脚钉在地上不许动。接触动力学一章已把它写成 KKT 系统([式 (16.10)](16_接触与碰撞动力学.md#eq-contact-kkt));就地重述其形:把运动方程 [式 (27.6)](#eq-to-robot-contact) 与接触点加速度约束联立,

<a id="eq-to-contact-fd"></a>

$$
\begin{bmatrix}\ddot{\mathbf{q}}\\-\boldsymbol{\lambda}\end{bmatrix}
  =\begin{bmatrix}\mathbf{M}(\mathbf{q})&\mathbf{J}_c^\top(\mathbf{q})\\ \mathbf{J}_c(\mathbf{q})&\mathbf{0}\end{bmatrix}^{-1}
  \begin{bmatrix}\mathbf{S}^\top\boldsymbol{\tau}-\mathbf{h}(\mathbf{q},\dot{\mathbf{q}})\\ -\mathbf{b}(\mathbf{q},\dot{\mathbf{q}})\end{bmatrix}, \tag{27.25}
$$

加速度与接触力被同一个矩阵一次解出,代入 [式 (27.5)](#eq-to-robot-dyn) 的位置就得到该接触模式下的 $\mathbf{f}(\mathbf{x},\mathbf{u})$。数值上有一处必须打的补丁:约束只写在加速度层($\ddot{\mathbf{p}}_c=\mathbf{0}$),位置违反会随积分误差慢慢累积、脚「陷进」地里。**Baumgarte 稳定化**把约束改写成

<a id="eq-to-baumgarte"></a>

$$
\ddot{\mathbf{p}}_c+2\alpha\,\dot{\mathbf{p}}_c+\beta^2\,\mathbf{p}_c=\mathbf{0}
  \quad\Longleftrightarrow\quad
  \mathbf{b}(\mathbf{q},\dot{\mathbf{q}})=\dot{\mathbf{J}}_c\dot{\mathbf{q}}+2\alpha\,\mathbf{J}_c\dot{\mathbf{q}}+\beta^2\,\mathbf{p}_c(\mathbf{q}), \tag{27.26}
$$

给位置违反装了一个临界阻尼的「回弹」($\alpha=\beta>0$ 常取),违反量指数衰减而非累积 [Katayama et al., 2022]。段间的缝合有两种:只断接触(状态连续),或发生碰撞——碰撞瞬间广义速度按冲量方程跳变,$\mathbf{M}(\mathbf{q})\,\delta\dot{\mathbf{q}}=\mathbf{J}_c^\top\boldsymbol{\Lambda}$($\boldsymbol{\Lambda}$ 为接触冲量),这给 OCP 添一个*跳变映射*。实践中还有一种更轻的写法:动力学始终用同一套带 $\boldsymbol{\lambda}$ 的方程,切换全部体现在*约束*上——支撑脚约束 $\mathbf{v}_c=\mathbf{0}$、悬空脚约束 $\boldsymbol{\lambda}_c=\mathbf{0}$,按预定的模式表随时间激活或休眠 [Sleiman et al., 2021]。两种写法承载同一套物理,后者在多形态、多模式的装配里更顺手。

这一档求解最快、最稳,四足的在线全身 MPC 大多站在这里。代价是明摆着的:跳跃的例子里,「何时起跳」被人写死了——写早了力矩不够、写晚了越不过沟,而优化器无权改它。

### 第二档:序列给定、时刻交给优化——切换时间优化

<a id="subsec-to-sto"></a> 放松一半:接触*顺序*仍由调度器给(先双撑、后腾空、再落地),但各次切换的*时刻* $t_1<\cdots<t_K$ 升格为决策变量,与状态、控制一起优化——这就是**切换时间优化**(switching time optimization, STO)。回到跳跃的例子:优化器现在可以自己决定「蹬多久再离地」。

把它落成 NLP 有一处专门的手艺:时刻一动,离散网格跟着动。做法是*每相等分*——第 $k$ 相取 $N_k$ 个等距步,步长本身成了切换时刻的函数:

<a id="eq-to-sto-step"></a>

$$
\Delta\tau_k=\frac{t_k-t_{k-1}}{N_k}, \tag{27.27}
$$

再配合网格细化:一轮求解后哪一相的 $\Delta\tau_k$ 变得太粗,就往那一相加节点重解。于是 NLP 的变量是 $(\mathbf{X},\mathbf{U},\mathbf{T})$ 三组,约束含缺陷式 [式 (27.10)](#eq-to-defect)(步长换成 $\Delta\tau_k$)、跳变映射与**最短驻留时间**

<a id="eq-to-sto-dwell"></a>

$$
t_{k-1}+\underline{\Delta}_k\le t_k, \tag{27.28}
$$

即每相至少停留 $\underline{\Delta}_k$。这一约束远不止「防止负时长」:驻留下限收窄了 $t_k$ 的搜索范围、显著加快收敛;而它还有一个值得专门说的角色,出现在滚动求解里——某些代价设置下,切换「很贵」,优化器会把切换时刻一直*拖*在时域末端,预测中的起跳永远发生在「再过一个时域」处、真机上永远等不来。工程解法是每个采样周期把*末相*的驻留下限递增一个采样周期,逼着被拖延的切换往前挪、直到真的发生 [Katayama et al., 2022]。求解器一侧,针对切换系统的 Riccati 递推已被推广到把 $t_k$ 一并纳入 Newton 步、复杂度仍对节点数线性;远离最优时对切换时刻的 Hessian 对角加大惩罚,防这几维把整个 Newton 步带病态。这一整套(含 Unitree A1 真机上的多步态验证)见 Katayama–Ohtsuka [Katayama et al., 2022]。

### 第三档:什么都不给——接触隐式轨迹优化

<a id="subsec-to-contact"></a> 最后把顺序也交出去:不告诉优化器哪只脚何时着地,让它*自己发现*接触计划。合法的数学写法现成——把互补条件 $\phi\ge0,\ \lambda_n\ge0,\ \phi\lambda_n=0$ 当作路径约束放进 NLP [Posa et al., 2014],这就是**接触隐式**(contact-implicit)轨迹优化。跳跃的例子走到头:要不要跳、单脚蹬还是双脚蹬,原则上都能从优化里*涌现*。

代价是这组约束在数学上是出了名的坏:互补约束不满足线性无关约束规范(LICQ)——在 $\phi=\lambda_n=0$ 的角点上,两条激活约束的梯度线性相关,而几乎所有现成的 NLP 求解器把 LICQ 当作前提,收敛理论在这里整个失效 [Neunert et al., 2018]。绕开它的两条主流路线,恰好构成一对镜像:

**路线一:把接触模型软化,让力成为状态的光滑函数。** 与其让求解器猜「有没有接触力」这个离散事实,不如换一个*显式*接触模型,把接触力写成状态的光滑函数 $\boldsymbol{\lambda}=\mathbf{g}(\mathbf{x})$、并入动力学——互补约束从问题里消失了。具体构造(在接触坐标系 $C$ 中):

<a id="eq-to-soft-contact"></a>

$$
{}_C\boldsymbol{\lambda}(\mathbf{q},\dot{\mathbf{q}})
  =-k\,\exp\!\big(\alpha_k\,{}_Cp_z(\mathbf{q})\big)\,\hat{\mathbf{n}}
  \;-\;d\,\operatorname{sig}\!\big(\alpha_d\,{}_Cp_z(\mathbf{q})\big)\,{}_C\dot{\mathbf{p}}(\mathbf{q},\dot{\mathbf{q}}), \tag{27.29}
$$

法向是随穿透深度指数增长的弹簧,切向与法向阻尼乘一个随深度过渡的 sigmoid 开关,两个尖锐度参数 $\alpha_k,\alpha_d$ 控制「软」的程度 [Neunert et al., 2018]。妙处有二:整个模型处处光滑,自动微分直接可用,DDP 族一路穿过接触事件;更关键的是指数弹簧使接触力*永不严格为零*——脚还悬在空中时模型已给出一丝极小的力,于是代价的梯度里始终留着「把脚放下去会怎样」的信息,求解器能在接触建立*之前*就对它做打算。这有一点非物理(隔空受力),但把参数调得够尖锐后,四足真机上周期与非周期任务都跑通了,全身非线性 MPC 的求解率到了 $80\!\sim\!190\,\mathrm{Hz}$ 一档(下一章细谈其求解器一侧)。软化的哲学:*让出一点物理保真,换全程光滑的梯度*。

**路线二:接触保持硬,梯度单独松弛。** 镜像的路线把物理保真钉死:前向仿真用严格的硬接触。时间步进的每一步,接触冲量由*速度空间*的互补条件定——$v_{n}\ge0,\ \lambda_n\ge0,\ v_n\lambda_n=0$ 加库仑锥 $\|\boldsymbol{\lambda}_t\|\le\mu\lambda_n$,逐接触点解一个最大耗散意义下的小优化

<a id="eq-to-ci-qcqp"></a>

$$
\min_{\boldsymbol{\lambda}_k}\ \mathbf{v}_{k}^{+\top}\,\mathbf{M}^{\mathrm{app}}_k\,\mathbf{v}_{k}^{+}
  \quad\text{s.t.}\quad \boldsymbol{\lambda}_k\in\mathcal{S}_k,
  \qquad \mathbf{M}^{\mathrm{app}}_k:=\big(\mathbf{J}_k\mathbf{M}^{-1}\mathbf{J}_k^\top\big)^{-1}, \tag{27.30}
$$

$\mathbf{M}^{\mathrm{app}}_k$ 是接触点处的表观惯量(接触动力学一章的最大耗散原理 [式 (16.14)](16_接触与碰撞动力学.md#eq-contact-max-dissipation) 在此落地)。解按模式分三类:分离(零冲量)、粘着(接触点速度归零)、滑动(冲量落在摩擦锥面上),各模式下冲量对状态与控制的*解析梯度*都能由激活的等式条件反解出来。但这套「按当前模式求的梯度」有一个认知盲区:粘着模式的梯度建立在「接触点速度保持为零」上,它给出的搜索方向*维持*接触、从不提示「松开脚可以更优」——从四脚着地的站姿出发优化跳跃,求解器会安然收敛在站姿上。破局的一步是把互补条件只在*梯度端*松弛:$v_n\lambda_n=0$ 放宽为 $v_n\lambda_n=\rho$($\rho>0$ 小量),解沿光滑曲线 $v_n\lambda_n=\rho$ 移动而不是钉死在两根坐标轴上,对法向分量求隐函数导数,得

<a id="eq-to-ci-grad"></a>

$$
\frac{\partial\boldsymbol{\lambda}^{\mathrm{c}}}{\partial\xi}
  =-\big[\mathbf{A}+\rho\,\mathbf{D}\big]^{-1}
  \Big(\frac{\partial\mathbf{A}}{\partial\xi}\,\boldsymbol{\lambda}^{\mathrm{c}}+\frac{\partial\mathbf{b}}{\partial\xi}\Big), \tag{27.31}
$$

其中 $\mathbf{A},\mathbf{b}$ 来自接触速度对冲量的仿射关系 $\mathbf{v}^{+}=\mathbf{A}\boldsymbol{\lambda}^{\mathrm{c}}+\mathbf{b}$,$\mathbf{D}$ 是只在法向分量上取 $1/\lambda_l^2$ 的对角阵;$\rho=0$ 时严格退回原梯度 [Kim et al., 2024]。要害在于:*松弛只进后向传播,前向 rollout 仍由严格互补掌管*——轨迹的物理可行性一分不损,优化器却经由松弛的梯度看见了「破开接触」的方向。$\rho$ 也不是越大越好:松弛过头(该工作实验中 $\rho$ 超过 $4$)后,梯度描绘的世界离物理太远,规划出「隔空借力」的动作、闭环反而退化。这条路线配上盒约束 FDDP,在 $45\,\mathrm{kg}$ 级四足真机上以 $40\,\mathrm{Hz}$ 在线运行,踏步与前腿离地的起立动作都由优化自己发现 [Kim et al., 2024]。硬接触的哲学:*仿真归物理,探索归梯度,两端各用各的互补*。

<a id="ins-to-contact"></a>

> [!TIP]
> **洞见 27.10：接触谱系的轴:把多少接触决策交给优化**
>
> 三档不是对错之分,是「先验换算力」这一根轴上的三个刻度。全给定(第一档)把接触当已知输入:问题光滑、求解快而稳,步态要人工设计,遇到全新地形要重排;STO(第二档)把切换时刻的决定权收回给优化,多付一组变量与驻留约束的代价;接触隐式(第三档)连顺序的决定权也交给优化,能涌现出人想不到的动作,代价是非凸、易陷局部极小、实时最难。工程的常见折衷是错档搭配:离线用第三档发现步态骨架,在线用第一、二档快速跟踪;也有把「选模式」交给学习、把「算力与轨迹」留给优化的混合路线(足式专属部与《强化学习运动控制》卷再见)。这与本章开头「解耦 vs 联合」是同一种张力——*把多少先验交给问题、把多少自由留给优化*,先验越少越通用、越难解,工程总在这条轴上找自己的平衡点。

> [!WARNING]
> **练习**
>
> 1.  (第一档)Baumgarte 稳定化 [式 (27.26)](#eq-to-baumgarte) 中把 $\alpha=\beta=0$ 会剩下什么约束?为什么数值上不够?(线索:只剩加速度层约束,位置违反随积分误差累积。)
>
> 2.  (第二档)解释「切换拖延」现象:为什么优化器会把起跳时刻一直推到时域末端?递增末相驻留下限为什么能治它?
>
> 3.  (第三档)路线二里,若把 $\rho$ 的松弛同时用进前向 rollout,会失去什么?(线索:轨迹的物理可行性——规划开始依赖非物理的隔空接触力。)

<a id="subsec-to-interface"></a>
## 导出接口：从离线最优到在线滚动
本章把「任务写成 OCP、在机器人结构上解得动」这门手艺配齐了:统一语言([第 27.1 节](#sec-to-ocp))、两条路线与 DDP 族([第 27.2 节](#sec-to-methods)、[第 27.3 节](#sec-to-ddp-robot))、实时两道门槛([第 27.4 节](#sec-to-gradients))、接触谱系([第 27.5 节](#sec-to-contact-spectrum))。可它交付的是一条*离线*轨迹——从此刻状态出发、按假设的模型算到底。真机上电机会发热、地面比设想的滑、有人会推一把:模型误差与扰动让真实状态一点点偏离预测,而开环的最优控制序列对偏离一无所知,算得再优也只优在那个假设的世界里。DDP 顺手给的时变反馈 $\mathbf{K}_k$ 能顶一阵小偏差,可它也是沿*旧*标称轨迹线性化的产物,偏差一大同样失效。真正的出路是把「解一次」改成「每个控制周期都拿*最新状态*重解一遍、只执行第一步」——相邻两次问题几乎相同,上一次的解平移一步就是绝好的初值,几次甚至一次迭代就能跟上。这个想法连同它的全部工程后果(实时预算、降阶、热启动),就是下一章的模型预测控制。

## 小结

本章的能力增量:把任务写成 Bolza 型 OCP 并做对代价建模(能量定义、jerk 状态扩展);说清直接/间接两条路线的权衡,以及 DDP 在直接法*内部*的位置(结构像单打靶、解法换成时间分解,并与间接法共用同一个协态);完整走通 DDP/iLQR 的后向递推(六系数、前馈与反馈增益、值递推)与前向 rollout(前馈缩放、反馈不缩放、正则化),并核验 LQR 是其线性–二次退化;把等式投影、增广拉格朗日、松弛障碍、Box 与 FDDP 五条约束路线装回同一套 $O(N)$ 递推;装配解析梯度的 $\mathbf{A},\mathbf{B}$ 并把 DDP 抬到浮基流形;沿「接触信息给多少」的谱轴走完分段 OCP、切换时间优化与接触隐式(软/硬两镜像)三档。落脚-步态轨迹优化的四足具体化在部六步态一章,单刚体凸 MPC 的装配在部六足式控制一章,通用最优控制与 MPC 理论在《控制理论》卷。

**本章知识来源。** OCP 形式化与直接法谱系主要参考 Betts [Betts, 2010]、Kelly [Kelly, 2017]、Bock–Plitt [Bock et al., 1984] 与 Hargraves–Paris [Hargraves et al., 1987];DDP/iLQR 谱系参考 Mayne [Mayne, 1966]、Jacobson–Mayne [Jacobson et al., 1970]、Li–Todorov [Li et al., 2004]、Tassa 等 [Tassa et al., 2012; Tassa et al., 2014]、ALTRO [Howell et al., 2019]、Crocoddyl 与 Box-FDDP [Mastalli et al., 2020; Mastalli et al., 2022];解析导数参考 Carpentier–Mansard [Carpentier et al., 2018] 与二阶递推 [Singh et al., 2022];机器人侧的求解器与约束处理参考 Neunert 等 [Neunert et al., 2018]、Sleiman 等 [Sleiman et al., 2021]、Grandia 等 [Grandia et al., 2023];切换时间优化参考 Katayama–Ohtsuka [Katayama et al., 2022];接触隐式参考 Posa 等 [Posa et al., 2014] 与 Kim 等 [Kim et al., 2024]。
