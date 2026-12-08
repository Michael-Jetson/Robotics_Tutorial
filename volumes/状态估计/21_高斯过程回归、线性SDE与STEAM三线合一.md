<a id="ch-steam"></a>
# 第 21 章　高斯过程回归、线性 SDE 与 STEAM 三线合一

> 所属卷：[《状态估计》](README.md) · 连续时间估计

到这一部为止，连续时间已经被我们拆成三件工具。[第 18 章](18_连续时间随机过程最小工具箱.md) 交代了白噪声与 Itô 演算，让“对一条随机轨迹求导、积分”这件事有了合法的规则；[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 把一条线性 SDE 精确离散化，交出一对 $(\boldsymbol{\Phi}_k,\mathbf{Q}_k)$——转移阵与累积过程噪声；[第 20 章](20_连续时间贝叶斯滤波：FPK、Kalman-Bucy与视角倒转.md) 则把“连续动力学 $+$ 离散观测”的贝叶斯滤波方程立了起来，并说清离散卡尔曼滤波不过是它的精确特例。三件工具各解决一个“怎么算”，但都还停在“给定一个状态空间模型该如何推断”这一层。

这一章要回答的是另一个方向的问题，而且这个问题读者其实早已在工程里撞见过。做连续时间 SLAM 时，有一套现成的配方叫 STEAM（Simultaneous Trajectory Estimation And Mapping，同时轨迹估计与建图）：它给轨迹配一个所谓“白噪声加速度”（white-noise-on-acceleration，WNOA）运动先验，把先验和观测拼成一个批量最小二乘，解出来的信息矩阵竟然是*块三对角*的、复杂度只随轨迹长度线性增长，解完之后还能以 $O(1)$ 的代价查询*任意*时刻的位姿、速度*及其协方差*。这套配方能算、好用、被广泛实现——但它的来历始终没有交代清楚。三个“为什么”始终悬着：

- 那个 WNOA 先验是随手取的吗？它凭什么算“一个先验”，而不是一句“假设速度大致恒定”的口头约定？

- 机器学习里另有一套叫*高斯过程回归*的东西：给定一个核函数、一批带噪观测，直接写出后验均值与协方差。它是一个*稠密*的、$O(n^3)$ 的批量求解，长得和滤波器毫无相似之处。STEAM 张口就把运动先验称作“GP 先验”，凭什么这个稠密的 $O(n^3)$ 对象，一落到轨迹上就退化成块三对角、可以用滤波器 $O(n)$ 地解？

- 既然能 $O(1)$ 查询任意时刻，主解里的状态数是不是就不必等于观测数？这背后是插值，可为什么这个插值*自带*协方差，而普通样条插值没有？

本章就是这一部的*合龙*之处。前三章把地基打到二楼，这一章要把 STEAM 这座“能算”的三楼配方接回地基。合龙的关键，是一条贯穿全章的等价性：**高斯过程回归、线性 SDE、卡尔曼滤波 $+$ RTS 平滑，是同一个对象的三种表示**。一旦看清这一点，上面三个“为什么”会一次性瓦解——WNOA 先验原来与 Matérn$(\nu=3/2)$ 核同属一族白噪声加速度驱动的 SDE，是它在长度尺度趋于无穷时的非平稳极限，它的稀疏来自马尔可夫性，它的 $O(n)$ 来自“批量等于递归”这条我们在 [第 2 章](02_批量最小二乘、递归与因子图.md) 已经证过一次的结构，只不过现在搬到了连续时间。这正是本部的题眼：*离散时间的“批量 $=$ 递归”，在连续时间里长成了“GP 回归 $=$ 线性 SDE $=$ KF/RTS”这个完全体。*

> [!NOTE]
> **注：读者与前置**
>
> 本章默认读者已有：线性代数、概率与多元高斯的条件化／边缘化（[第 1 章](01_状态估计作为概率推断.md)，尤其 [第 1.2.3 节](01_状态估计作为概率推断.md#sec-est-gauss-cond)）；批量最小二乘、因子图、以及“批量 $=$ 递归 $=$ 平滑前向段”的三位一体（[第 2 章](02_批量最小二乘、递归与因子图.md)）；卡尔曼滤波与 RTS 平滑（[第 3 章](03_卡尔曼滤波与RTS平滑.md)）；本部前三章的连续时间工具（[第 18 章](18_连续时间随机过程最小工具箱.md)、[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)、[第 20 章](20_连续时间贝叶斯滤波：FPK、Kalman-Bucy与视角倒转.md)）；以及 $\mathrm{SE}(3)$ 上的李群运动学与右扰动约定（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。读完本章，读者应能：把一个平稳核判定为“有没有等价 SDE”，会为 Matérn 半整数核写出它的伴随型 SDE，理解 STEAM 每一步（从局部先验到查询协方差）背后的理论根据，并把“连续时间轨迹估计”安放进“同一步条件化”这张全卷总图里。
>
> *读法。*骨干是三条等价线（[第 21.1 节](#sec-gpsde-reg)、[第 21.2 节](#sec-gpsde-cov2sde)、[第 21.3 节](#sec-gpsde-kfrts)）与 STEAM 主配方（[第 21.5 节](#sec-est-steam) 的先验、因子、批量 MAP 三小节）。查询协方差的完整装配（[第 21.5.4 节](#sec-est-steam-query)）与参数样条一支（[第 21.5.5 节](#sec-est-steam-spline)）标*进阶*，第一遍可只取结论。

<a id="sec-gpsde-reg"></a>
## 高斯过程回归：批量、核视角与它的代价
先把“高斯过程回归”这一面摆清楚——它是三种表示里最不像滤波、也最容易和 STEAM 对不上号的一面。我们从它的定义、批量解，一直讲到它那个*令人却步*的计算代价；正是这个代价，逼出了后两节的 SDE 表示。

**高斯过程：把“随机函数”说成“处处联合高斯”。** 读者已经熟悉随机*向量*的高斯分布。高斯过程（Gaussian process, GP）把它推广到随机*函数*：一条 $\mathbf{x}(\boldsymbol{\xi})$，输入 $\boldsymbol{\xi}$（本章绝大多数时候就是时间 $t$），输出是随机的，且满足一个极强的自洽条件——你在*任意*有限个输入点上取值，取出的这组随机变量总是*联合高斯*的。

<a id="def-gpsde-gp"></a>

> [!TIP]
> **定义 21.1：高斯过程**
>
> 称随机函数 $\mathbf{x}(\boldsymbol{\xi})$ 是一个*高斯过程*，若对任意有限点集 $\boldsymbol{\xi}_1,\dots,\boldsymbol{\xi}_n$，随机向量 $(\mathbf{x}(\boldsymbol{\xi}_1),\dots,\mathbf{x}(\boldsymbol{\xi}_n))$ 服从多元高斯分布。一个 GP 由其*均值函数*与*协方差函数（核）*完全刻画：
>
>
> <a id="eq-gpsde-def"></a>
>
> $$
> \mathbf{m}(\boldsymbol{\xi})=\mathrm{E}[\mathbf{x}(\boldsymbol{\xi})],\qquad
>   \mathbf{C}(\boldsymbol{\xi},\boldsymbol{\xi}')=\mathrm{E}\big[(\mathbf{x}(\boldsymbol{\xi})-\mathbf{m}(\boldsymbol{\xi}))(\mathbf{x}(\boldsymbol{\xi}')-\mathbf{m}(\boldsymbol{\xi}'))^\top\big], \tag{21.1}
> $$
>
>
> 记作 $\mathbf{x}(\boldsymbol{\xi})\sim\mathcal{GP}(\mathbf{m}(\boldsymbol{\xi}),\mathbf{C}(\boldsymbol{\xi},\boldsymbol{\xi}'))$。

> [!TIP]
> **洞见：核就是“先验的形状”**
>
> 均值给平均轨迹，*核*才是 GP 的灵魂：$\mathbf{C}(\boldsymbol{\xi},\boldsymbol{\xi}')$ 度量两个时刻的取值有多相关，从而隐式规定了“容许的函数”长什么样——核衰减得慢，轨迹就平缓、长程相关；核只在近处非零，轨迹就毛糙、健忘。选核，就是选先验。后面会看到，STEAM 里那个“白噪声加速度先验”，本质上就是选了一个特定的核。

值得先记住一句：由线性 SDE 生成的过程（[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的解）恰恰是马尔可夫过程、且转移密度是高斯的，故其有限维分布联合高斯——*它本身就是一个高斯过程*。这句话是本章后两节的伏笔：SDE 不是 GP 的对立面，SDE 生成的正是一类特殊的 GP。

**高斯过程回归：条件化一次就得后验。** 现在做推断。设待估函数是一条零均值 GP 的样本 $x(\boldsymbol{\xi})\sim\mathcal{GP}(0,C(\boldsymbol{\xi},\boldsymbol{\xi}'))$，我们在观测点 $\{\boldsymbol{\xi}_k\}_{k=1}^n$ 拿到带噪测量

<a id="eq-gpsde-obs"></a>

$$
y_k=x(\boldsymbol{\xi}_k)+\varepsilon_k,\qquad \varepsilon_k\sim\mathcal{N}(0,\sigma_{\mathrm n}^2), \tag{21.2}
$$

要问的是任意测试点 $\boldsymbol{\xi}_\star$ 处的“干净”函数值 $x(\boldsymbol{\xi}_\star)$。因为观测与函数值*联合高斯*，把观测向量 $\mathbf{y}_{\mathrm o}$ 与测试向量 $\mathbf{x}_\star$ 堆在一起，其联合协方差由核在三组点上取值填成分块矩阵。对联合高斯做*条件化*（[第 1.2.3 节](01_状态估计作为概率推断.md#sec-est-gauss-cond) 的舒尔补条件化机器，一次调用），后验仍是高斯，均值与协方差为

<a id="eq-gpsde-batch"></a>

$$
\mathrm{E}[\mathbf{x}_\star\mid\mathbf{y}_{\mathrm o}]
  =\mathbf{C}_{\star\mathrm o}\big(\mathbf{C}_{\mathrm{oo}}+\sigma_{\mathrm n}^2\mathbf{I}\big)^{-1}\mathbf{y}_{\mathrm o},\qquad
  \mathrm{Cov}[\mathbf{x}_\star\mid\mathbf{y}_{\mathrm o}]
  =\mathbf{C}_{\star\star}-\mathbf{C}_{\star\mathrm o}\big(\mathbf{C}_{\mathrm{oo}}+\sigma_{\mathrm n}^2\mathbf{I}\big)^{-1}\mathbf{C}_{\star\mathrm o}^\top, \tag{21.3}
$$

其中 $[\mathbf{C}_{\mathrm{oo}}]_{ij}=C(\boldsymbol{\xi}_i,\boldsymbol{\xi}_j)$ 是观测点间核矩阵，$[\mathbf{C}_{\star\mathrm o}]_{ij}=C(\boldsymbol{\xi}_{\star,i},\boldsymbol{\xi}_j)$ 是测试与观测的互协方差，$[\mathbf{C}_{\star\star}]$ 是测试点间核矩阵 [Rasmussen et al., 2006]。这两式就是高斯过程回归的全部——没有参数、没有迭代，条件化一次即得后验；它甚至定义了一整条*后验 GP*，可在任意测试点取值。这是 GP 回归的*批量、核*视角：一切都摆在一个大高斯里，一次全局求解。

<a id="ex-gpsde-batch"></a>

> [!TIP]
> **例 21.1：Matérn 核下的批量回归**
>
> 一个常用核是 Matérn 核。取光滑参数 $\nu=3/2$ 时它写作
>
>
> <a id="eq-gpsde-matern32-cov"></a>
>
> $$
> C_{\mathrm{Mat}}(t,t')=\sigma^2\Big(1+\tfrac{\sqrt3\,|t-t'|}{\ell}\Big)\exp\!\Big(-\tfrac{\sqrt3\,|t-t'|}{\ell}\Big), \tag{21.4}
> $$
>
>
> $\ell$ 是特征*长度尺度*（相关随距离衰减的快慢），$\sigma^2$ 是幅度尺度。把一批带噪观测代进 [式 (21.3)](#eq-gpsde-batch)，就得到整段区间上的后验均值与边缘方差——数据密处方差收窄、数据疏处方差张开。记住这个核，[第 21.2 节](#sec-gpsde-cov2sde) 会把它*原地*换成一个 SDE。

**代价：为什么这套批量解不能直接用在轨迹上。** [式 (21.3)](#eq-gpsde-batch) 干净，但藏着一个致命的数量级。核矩阵 $\mathbf{C}_{\mathrm{oo}}$ 是 $n\times n$ 的*稠密*矩阵（$n$ 为观测数），求 $(\mathbf{C}_{\mathrm{oo}}+\sigma_{\mathrm n}^2\mathbf{I})^{-1}$（实际是解一个稠密线性系统）需 $O(n^3)$ 运算、$O(n^2)$ 存储。

把这个数量级摆到机器人轨迹上看：一段几分钟的行驶，IMU 以 $200\,\mathrm{Hz}$ 计、激光雷达逐点，观测时刻轻松到 $n\sim10^5$ 乃至 $10^6$。$n=10^5$ 时 $n^3=10^{15}$——一次求解就是千万亿次浮点，$n^2=10^{10}$ 的稠密矩阵光存储就是几十上百 GB。而且轨迹是*流式*的：数据源源不断到来，$n$ 只增不减，$O(n^3)$ 每来一批就得从头再算。结论很硬：**核视角的批量 GP 回归，直接用在轨迹估计上不可行。**

这个不可行，正是后两节的动机。出路不是放弃 GP，而是发现：当输入是*一维时间*、且核由一个 SDE 生成时，那个稠密的 $n\times n$ 核矩阵背后其实*藏着*一个稀疏结构，可以用滤波器把 $O(n^3)$ 压成 $O(n)$。下一节先揭示“核 $=$ SDE”这一层。

<a id="sec-gpsde-cov2sde"></a>
## 从协方差核到线性 SDE：Matérn 伴随型
把输入限定为一维时间 $\xi=t$。问题变成：什么样的核，其 GP 能被一个线性 SDE*生成*？一旦能，$O(n^3)$ 的稠密求解就有救了——因为 SDE 生成的过程是*马尔可夫*的，而马尔可夫性正是稀疏的来源。本节先用最简单的核把“核 $\to$ SDE”这件事看穿，再给出一般判据，最后落到 Matérn 伴随型——STEAM 的 WNOA 先验，谜底就在这里。

**最简单的一例：指数核就是 Ornstein–Uhlenbeck 过程。** 取零均值 GP，核为指数（又称 Ornstein–Uhlenbeck，OU）核

<a id="eq-gpsde-ou-cov"></a>

$$
C(t,t')=\frac{q}{2\lambda}\exp(-\lambda|t-t'|). \tag{21.5}
$$

这个核*恰好*是下面这条标量线性 SDE 的（平稳）协方差函数：

<a id="eq-gpsde-ou-sde"></a>

$$
\mathrm{d}x=-\lambda x\,\mathrm{d}t+\mathrm{d}\beta,\qquad \beta\ \text{的扩散系数为}\ q, \tag{21.6}
$$

即一个受白噪声驱动、带线性回复力的一阶系统 [S, 2019]。这句话立刻兑现了一个承诺：用 [式 (21.5)](#eq-gpsde-ou-cov) 这个核做的 GP 回归 [式 (21.3)](#eq-gpsde-batch)，与在 SDE [式 (21.6)](#eq-gpsde-ou-sde) 上跑一遍平滑器，*算的是同一个后验*。核视角和 SDE 视角在这里第一次对上号。

> [!TIP]
> **洞见：为什么“核 $=$ SDE”不是巧合：谱密度**
>
> 凭什么一个核能对应一条 SDE？关键在*谱密度*。平稳核 $C(\tau)$ 与其谱密度 $S(\omega)$ 是傅里叶对（Wiener–Khinchin 定理，[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的谱路径已用过它）。而一条线性时不变 SDE 输出的谱密度，总是 $\omega$ 的*有理函数*（分子分母都是 $\omega^2$ 的多项式）。于是判据浮出水面：**一个平稳核的谱密度若是有理函数，就一定存在一条 LTI SDE，使其平稳输出恰好具有这个核** [S, 2019]。构造这条 SDE 的手段，正是 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 讲的谱分解。谱密度不是有理函数的核（如下文的平方指数核），则只能用有理函数去*逼近*谱密度，得到一个近似的有限维 SDE。

于是目标明确：找一条形如

<a id="eq-gpsde-lti"></a>

$$
\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta},\qquad
  y(t)=\mathbf{H}\mathbf{x}(t) \tag{21.7}
$$

的 LTI SDE（状态 $\mathbf{x}(t)$ 堆着 $y$ 及其若干阶导数，$\boldsymbol{\beta}$ 是扩散阵为 $\mathbf{Q}_C$ 的布朗运动），使输出 $y(t)=\mathbf{H}\mathbf{x}(t)$ 的协方差等于我们想要的核 $C(t,t')$。这样一来，对 $y$ 的 GP 回归就变成了对状态空间模型 [式 (21.7)](#eq-gpsde-lti) 的平滑。

**Matérn 类与伴随型。** 最有用的一族是 Matérn 核，一般形式为

<a id="eq-gpsde-matern"></a>

$$
C_{\mathrm{Mat}}(t,t')=\sigma^2\frac{2^{1-\nu}}{\Gamma(\nu)}\Big(\frac{\sqrt{2\nu}\,|t-t'|}{\ell}\Big)^{\nu}\mathrm{K}_\nu\!\Big(\frac{\sqrt{2\nu}\,|t-t'|}{\ell}\Big), \tag{21.8}
$$

$\mathrm{K}_\nu$ 是第二类修正贝塞尔函数，$\nu$ 是*光滑参数*：当 $\nu>k$ 时对应过程 $k$ 次可微。$\nu$ 的意义很直观——它决定容许轨迹有多光滑，$\nu=1/2$ 退化为上面那个连续但不可微的 OU 核，$\nu\to\infty$ 趋于无穷光滑的平方指数核。

关键事实是：对*半整数* $\nu$（即 $\nu=1/2,3/2,5/2,\dots$），Matérn 核的谱密度是有理函数，故有*精确*的有限维 LTI SDE 表示。设 $\lambda=\sqrt{2\nu}/\ell$、状态维 $D=\nu+1/2$，这条 SDE 取所谓*伴随型*（companion form） [S, 2019]：

<a id="eq-gpsde-companion"></a>

$$
\mathbf{F}=\begin{bmatrix}0&1&&\\[-2pt]\vdots&0&1&\\[-2pt]&&\ddots&\ddots\\[-2pt]-a_1\lambda^{D}&-a_2\lambda^{D-1}&\cdots&-a_D\lambda\end{bmatrix},\qquad
  \mathbf{L}=\begin{bmatrix}0\\\vdots\\0\\1\end{bmatrix},\qquad
  \mathbf{H}=\begin{bmatrix}1&0&\cdots&0\end{bmatrix}, \tag{21.9}
$$

其中系数 $a_i=\binom{D}{i-1}$ 是二项式系数，扩散系数

<a id="eq-gpsde-q"></a>

$$
q=\sigma^2\frac{[(D-1)!]^2}{(2D-2)!}(2\lambda)^{2D-1}, \tag{21.10}
$$

初态协方差取模型的稳态协方差 $\mathbf{P}_\infty$。

> [!TIP]
> **洞见：怎么读伴随型这个矩阵**
>
> 不要被 [式 (21.9)](#eq-gpsde-companion) 吓到，它的结构一句话就能读：状态 $\mathbf{x}=(y,\dot y,\ddot y,\dots)$ 堆着输出及其各阶导数，$\mathbf{F}$ 的上方那一排 $1$ 只是在陈述“$\dot y$ 是 $y$ 的导数、$\ddot y$ 是 $\dot y$ 的导数”这种平凡关系；*唯有最后一行*是真正的动力学——它用二项式系数把最高阶导数写成低阶导数的线性组合再加白噪声。白噪声 $\mathbf{L}$ 只从*最高阶*那一维进入，$\mathbf{H}$ 只从*最低阶*那一维读出。这个“导数链 $+$ 末行动力学”的骨架，下一段的 WNOA 会以最裸露的形式再现。

<a id="ex-gpsde-matern32"></a>

> [!TIP]
> **例 21.2：Matérn $\nu=3/2$ 的 SDE 表示**
>
> 取 $\nu=3/2$，过程连续且一次可微，核就是 [式 (21.4)](#eq-gpsde-matern32-cov)。此时 $D=2$、$\lambda=\sqrt3/\ell$，伴随型 [式 (21.9)](#eq-gpsde-companion) 具体化为
>
>
> <a id="eq-gpsde-matern32-sde"></a>
>
> $$
> \mathbf{F}=\begin{bmatrix}0&1\\-\lambda^2&-2\lambda\end{bmatrix},\qquad
>   \mathbf{L}=\begin{bmatrix}0\\1\end{bmatrix},\qquad
>   \mathbf{P}_\infty=\begin{bmatrix}\sigma^2&0\\0&\lambda^2\sigma^2\end{bmatrix},\qquad
>   \mathbf{H}=\begin{bmatrix}1&0\end{bmatrix}, \tag{21.11}
> $$
>
>
> 布朗运动扩散系数 $q=4\lambda^3\sigma^2$ [S, 2019]。状态是 $(y,\dot y)$——位置与速度；末行说“加速度 $=-\lambda^2 y-2\lambda\dot y+$ 白噪声”，是一个受白噪声驱动的阻尼二阶系统。

**题眼：WNOA 先验就是这一族里的一员。** 现在把 STEAM 的运动先验拿来对照。STEAM 说“白噪声进加速度”，即让状态 $(y,\dot y)$ 的*二阶导受白噪声驱动*——$\ddot y=w$，写成一阶就是

$$
\frac{\mathrm{d}}{\mathrm{d}t}\begin{bmatrix}y\\\dot y\end{bmatrix}
  =\begin{bmatrix}0&1\\0&0\end{bmatrix}\begin{bmatrix}y\\\dot y\end{bmatrix}+\begin{bmatrix}0\\1\end{bmatrix}w .
$$

把它和 Matérn $\nu=3/2$ 的 [式 (21.11)](#eq-gpsde-matern32-sde) 并排：状态同为 $(y,\dot y)$、白噪声同从速度那一维进入、$\mathbf{H}=[1\ 0]$ 同样只读位置、样本轨迹同为*一次可微*。**二者是同一族“白噪声进加速度、一次可微”的伴随型 SDE**——WNOA 先验因此不是随手取的口头约定，而是 Matérn$(\nu=3/2)$ 在长度尺度趋于无穷时的非平稳极限（下面的注把对应关系说准）。这正是本节要兑现的题眼：STEAM 那个看似临时的“常速度先验”，背后站着整套 GP 核理论。

<a id="note-gpsde-wnoa"></a>

> [!NOTE]
> **注 21.2：精确的对应关系（诚实标注）**
>
> 两条 SDE 的唯一差别，在 $\mathbf{F}$ 的*末行*：Matérn $\nu=3/2$ 有回复项 $[-\lambda^2\ -2\lambda]$，WNOA 的末行是 $[0\ 0]$。因此严格说，二者*并非逐字相同的同一条 SDE*，而是同一*家族*里的两个成员：
>
> - Matérn $\nu=3/2$ 是*平稳*版——回复项把过程拉回均值，方差有界，对应有限长度尺度 $\ell<\infty$；
>
> - WNOA 是它在 $\ell\to\infty$（即 $\lambda=\sqrt3/\ell\to0$，回复项消失、$\mathbf{F}$ 末行退成零）的*非平稳极限*。取这个极限时要让扩散强度 $q=4\lambda^3\sigma^2$（[式 (21.10)](#eq-gpsde-q) 取 $D=2$）保持不变，即 $\sigma^2$ 随 $\ell^3$ 一起增大；若固定 $\sigma^2$，$\ell\to\infty$ 时 $q\to0$，过程就没有扩散了。极限过程也正是“一次积分 Wiener 过程”（Wiener 速度模型），其协方差随时间无界增长
>
>
> <a id="eq-gpsde-wv"></a>
>
> $$
> C_{\mathrm{WV}}(t,t')=q\Big(\frac{\min^3(t,t')}{3}+|t-t'|\frac{\min^2(t,t')}{2}\Big). \tag{21.12}
> $$
>
>
> 换言之，两者*共享伴随型骨架与一次可微的光滑类*，WNOA 是“去掉均值回归”的那个极限。工程上用 WNOA 而非平稳 Matérn，恰因为轨迹估计*不*希望先验把位姿拉向某个固定均值——非平稳正是想要的。本章据此采用精确表述“WNOA 与 Matérn$(\nu=3/2)$ 同属白噪声加速度伴随型、WNOA 是其 $\ell\to\infty$ 非平稳极限”，而不写成“二者是同一条 SDE”。

**核的加减，就是 SDE 的拼装。** 建更复杂的先验，通常靠把简单核*相加或相乘*。这在 SDE 侧有对应的机械操作：两个核之*和* $C=C_1+C_2$ 对应把两条 SDE 的状态*堆叠*、系统阵取块对角，观测阵取并排 $\mathbf{H}=[\mathbf{H}_1\ \mathbf{H}_2]$：

<a id="eq-gpsde-sum"></a>

$$
\mathbf{F}=\mathrm{blkdiag}(\mathbf{F}_1,\mathbf{F}_2),\quad
  \mathbf{L}=\mathrm{blkdiag}(\mathbf{L}_1,\mathbf{L}_2),\quad
  \mathbf{Q}_C=\mathrm{blkdiag}(\mathbf{Q}_{C,1},\mathbf{Q}_{C,2}); \tag{21.13}
$$

两个核之*积* $C=C_1C_2$ 的情形要分两步，而且第二步不能照着第一步的样子套。先说能套的那一半：把两个状态张量化之后，生成元取 Kronecker 和，观测阵取 Kronecker 积，

<a id="eq-gpsde-prod"></a>

$$
\mathbf{F}=\mathbf{F}_1\otimes\mathbf{I}+\mathbf{I}\otimes\mathbf{F}_2,\quad
  \mathbf{H}=\mathbf{H}_1\otimes\mathbf{H}_2 . \tag{21.14}
$$

这一步是对的：两个独立平稳过程之积，其自相关正是两个自相关之积，衰减率相加，而 Kronecker 和的谱恰好是两组特征值之和。

不能套的是扩散那一半。**$\mathbf{L}$ 与 $\mathbf{Q}_C$ 不能取 Kronecker 积**，因为稳态协方差与扩散强度之间隔着一个 Lyapunov 方程，而 Lyapunov 方程对 Kronecker 积不是齐次的。一个标量反例就够：取两个 OU 核 $C_i(\tau)=P_i\mathrm{e}^{-\lambda_i|\tau|}$，其积仍是 OU 核，衰减率 $\lambda_1+\lambda_2$、方差 $P_1P_2$；标量 OU 的稳态关系是 $L^2q=2\lambda P$，故乘积过程*需要*的扩散强度是 $2(\lambda_1+\lambda_2)P_1P_2$。而按 Kronecker 积拼出来的是 $(L_1^2q_1)(L_2^2q_2)=(2\lambda_1P_1)(2\lambda_2P_2)=4\lambda_1\lambda_2P_1P_2$。代入 $\lambda_1=1,\lambda_2=2,P_1=P_2=1$：需要 $6$，拼出来是 $8$。两者只在 $2(\lambda_1+\lambda_2)=4\lambda_1\lambda_2$ 这条曲线上碰巧相等（例如 $\lambda_1=\lambda_2=1$），所以拿对称情形去试是试不出问题的。

正确做法是*反求*：目标稳态协方差 $\mathbf{P}_\infty$ 由两个核之积决定（对上式的 OU 例即 $P_1P_2$），把它与已定的 $\mathbf{F}$ 一起代入连续 Lyapunov 方程

<a id="eq-gpsde-prod-lyap"></a>

$$
\mathbf{F}\mathbf{P}_\infty+\mathbf{P}_\infty\mathbf{F}^\top+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top=\mathbf{0}, \tag{21.15}
$$

解出 $\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top$ 即可（[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 给过这条方程与它的可解条件）。于是“选一个丰富的先验”这件事，在 SDE 侧成了“把几块伴随型积木拼起来、再由目标稳态协方差反求扩散”——例如把长尺度平稳核乘上周期核得到准周期先验 [S, 2019]。这一段的用处在下一部工程实践里：换先验只换 $\mathbf{F},\mathbf{L}$，求解与查询的机理一律不变。

> [!NOTE]
> **注：有理谱密度是边界，不是全部**
>
> 诚实地圈出适用范围：只有谱密度为有理函数的核（含所有半整数 $\nu$ 的 Matérn）才有*精确*的有限维 SDE。平方指数核 $C_{\mathrm{se}}=\sigma^2\exp(-|t-t'|^2/2\ell^2)$ 无穷光滑，精确表示需要无穷多阶导数堆进状态，只能用泰勒或 Padé 逼近谱密度、得到一个*有限维近似* SDE [S, 2019]。对轨迹估计而言这不是障碍——机器人运动本就只需一两次可微，Matérn$(3/2)$／$(5/2)$ 这类低半整数核绰绰有余。

<a id="sec-gpsde-kfrts"></a>
## 高斯过程回归经卡尔曼滤波与 RTS 平滑：$O(n^3)$ 降为 $O(n)$
上一节把核换成了 SDE，这一节收网：一旦核由 SDE 生成，那个*令人却步*的 $O(n^3)$ 批量 GP 回归，就能用一趟卡尔曼滤波加一趟 RTS 平滑*精确*算出，复杂度 $O(n)$。这是本部题眼的正面兑现，也是三种表示合一的枢纽。

**把 SDE 离散化，问题就交给了滤波器。** 线索已经齐了。[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 告诉我们：线性 SDE [式 (21.7)](#eq-gpsde-lti) 在离散时刻上可*精确离散化*成一个离散状态空间模型，交出转移阵 $\boldsymbol{\Phi}_k$ 与累积过程噪声 $\mathbf{Q}_k$。[第 3 章](03_卡尔曼滤波与RTS平滑.md) 告诉我们：线性高斯状态空间模型的推断，由卡尔曼滤波（前向）与 RTS 平滑（后向）*精确*求解。把两句拼起来：

<a id="thm-gpsde-kfrts"></a>

> [!WARNING]
> **定理 21.1：GP 回归 $=$ 卡尔曼滤波 $+$ RTS 平滑**
>
> 若 GP 先验的核有等价的 LTI SDE 表示 [式 (21.7)](#eq-gpsde-lti)，则批量 GP 回归后验 [式 (21.3)](#eq-gpsde-batch) 与如下序贯过程给出*完全相同*的结果（至浮点误差）：把 SDE 精确离散化为 $(\boldsymbol{\Phi}_k,\mathbf{Q}_k)$，在观测时刻跑一趟卡尔曼滤波得到前向边缘，再跑一趟 RTS 平滑得到后向修正；平滑输出的边缘均值与方差，即 [式 (21.3)](#eq-gpsde-batch) 在各测量时刻的取值 [S, 2019]。

> [!NOTE]
> **证明：归约提要**
>
> 三步归约。**其一**，核由线性 SDE [式 (21.7)](#eq-gpsde-lti) 生成，故过程*马尔可夫*——先验只耦合相邻时刻，其信息（精度）矩阵*块三对角*。**其二**，块三对角信息矩阵的批量最小二乘，其稀疏 Cholesky 的前向消元恰是卡尔曼滤波、后向回代恰是 RTS 平滑——这正是 [第 2 章](02_批量最小二乘、递归与因子图.md) 已证的“批量 $=$ 递归 $=$ 平滑两遍扫描”，此处只把离散运动先验换成连续时间 SDE、结构一字未变。**其三**，两条路解的是*同一个*块三对角正规方程，故给出相同的边缘均值与方差（至浮点误差）。稠密的 $O(n^3)$ 来自显式对稠密核矩阵求逆，稀疏的 $O(n)$ 来自只在块三对角的信息侧扫两遍——量的是同一个后验。

这个定理的分量，全在复杂度上。批量式 [式 (21.3)](#eq-gpsde-batch) 直接解，$O(n^3)$；而卡尔曼滤波与 RTS 平滑每步只碰*相邻*状态、代价与 $n$ 无关，全程 $O(n)$。对长轨迹、乃至无界的流式数据，这是“能算”与“不能算”的分界。前一节那个 $n=10^5$、$n^3=10^{15}$ 的死局，就这么被解开了。

> [!TIP]
> **洞见：为什么能从 $O(n^3)$ 掉到 $O(n)$：马尔可夫性**
>
> 稠密的 $n\times n$ 核矩阵 $\mathbf{C}_{\mathrm{oo}}$ 看着处处相关，但它是*由一条 SDE 生成*的，而 SDE 的解是*马尔可夫*的——当前时刻只通过转移阵依赖*紧邻*的前一时刻。但要看准是谁马尔可夫：是 SDE 的*完整状态* $\mathbf{x}=(y,\dot y,\dots)$，而不是输出 $y$ 本身。所以输出核矩阵 $\mathbf{C}_{\mathrm{oo}}$ 稠密，它的逆一般也稠密（只有一维 O–U 这类状态就是输出的情形例外）；把 $y$ 扩成完整状态之后，状态轨迹的协方差之逆（精度矩阵）才是*块三对角*的稀疏阵。稠密的是协方差，稀疏的是扩维后状态的信息——这正是 [第 2 章](02_批量最小二乘、递归与因子图.md) 里“运动链 $\Rightarrow$ 带状信息阵”的同一件事。滤波器之所以 $O(n)$，就是因为它一直在这个扩维后的稀疏信息侧工作，从不显式形成那个稠密的核矩阵；“把 $y$ 扩成状态”这一步正是稀疏性的来源。

**完整后验协方差：选择性稀疏逆。** 卡尔曼滤波与 RTS 平滑直接给的是各时刻的*边缘*均值与方差。若还想要*跨时刻*的协方差 $\mathrm{Cov}[\mathbf{x}_i,\mathbf{x}_j]$（$i>j$），不必回到稠密逆，用平滑量拼即可：

<a id="eq-gpsde-covrec"></a>

$$
\boldsymbol{\Sigma}_{i,j}=\mathbf{H}\,\mathbf{P}_i^{\mathrm s}\Big(\prod_{k=j}^{i-1}\mathbf{G}_k\Big)^{\!\top}\mathbf{H}^\top,\qquad i>j, \tag{21.16}
$$

其中 $\mathbf{P}_i^{\mathrm s}$ 是平滑协方差、$\mathbf{G}_k$ 是 RTS 平滑增益 [S, 2019]，连乘按 $k$ 从小到大排列。次序与转置都不能省：由相邻一步的结果 $\mathrm{Cov}[\mathbf{x}_{k+1},\mathbf{x}_k]=\mathbf{P}_{k+1}^{\mathrm s}\mathbf{G}_k^\top$ 向前递推，得 $\mathrm{Cov}[\mathbf{x}_i,\mathbf{x}_j]=\mathbf{P}_i^{\mathrm s}\mathbf{G}_{i-1}^\top\mathbf{G}_{i-2}^\top\cdots\mathbf{G}_j^\top$，把这一串逆序的转置收成 $(\mathbf{G}_j\cdots\mathbf{G}_{i-1})^\top$ 才是上式。写成"增益连乘在左、平滑协方差在右"会得到它的转置，即 $\mathrm{Cov}[\mathbf{x}_j,\mathbf{x}_i]$——标量情形下两者数值相同，看不出来，一到矩阵就错。[式 (21.16)](#eq-gpsde-covrec) 只回收*需要的*那几条协方差、绝不显式求整个稠密逆——这正是 [第 2 章](02_批量最小二乘、递归与因子图.md) 讲过的“选择性稀疏逆”（Takahashi 递推）。查询协方差反复要用它，这个 $O(1)$／稀疏的抽取能力，是连续时间方法实用性的一半（另一半是均值插值，下面 STEAM 一节兑现）。

> [!TIP]
> **洞见：本部题眼的第一次坐实：一个对象，三种表示**
>
> 把这一节和上一节合起来读，三种表示已经串成一条线：
>
> - **GP 回归**（批量、核视角）：一个稠密的 $n\times n$ 高斯，条件化一次得后验，$O(n^3)$；
>
> - **线性 SDE**（连续时间视角）：核由 $\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$ 生成，用 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 离散化；
>
> - **KF $+$ RTS**（递归视角）：前向滤波 $+$ 后向平滑，$O(n)$。
>
> 三者*算的是同一个后验*，只是把同一个联合高斯从三个方向看。这不是新道理，是 [第 2 章](02_批量最小二乘、递归与因子图.md) 那条“批量 $=$ 递归 $=$ 平滑前向段”在连续时间里的*完全体*——离散时刻换成连续轨迹、离散运动模型换成 SDE，结构一字不变。而且由 [第 20 章](20_连续时间贝叶斯滤波：FPK、Kalman-Bucy与视角倒转.md) 的视角倒转，“在 SDE 上跑卡尔曼滤波”并非近似：连续动力学 $+$ 离散观测的贝叶斯滤波，离散 KF 本就是它的精确特例。三条线到此合一。剩下的问题只有一个：位姿活在 $\mathrm{SE}(3)$ 上、不是向量空间，这套等价性怎么落地？那就是 STEAM。

<a id="sec-gpsde-vecspace"></a>
## 向量空间的连续时间批量估计
在跳上 $\mathrm{SE}(3)$ 之前，先在*向量空间*把“连续时间批量估计 $=$ GP 回归”的机械走一遍。这一步是过渡：它把上一节标量／LTI 的等价性，扩成一个可直接优化的、块三对角的批量最小二乘，正是 STEAM 将要在李群上复用的那套机械。

> [!NOTE]
> **推导：连续时间批量估计（高斯过程回归）**
>
> 把先验从离散运动链换成连续时间随机微分方程 $\dot{\mathbf{x}}(t)=f(\mathbf{x},\mathbf{v},\mathbf{w},t)$（白噪声功率谱密度 $\mathbf{w}\sim\mathcal{GP}(\mathbf{0},\mathbf{Q}_C\,\delta(t-t'))$），围绕工作轨迹 $\mathbf{x}_{\mathrm{op}}(t)$ 线性化得 LTV 形式 $\dot{\mathbf{x}}\approx\mathbf{A}(t)\mathbf{x}+\boldsymbol{\nu}(t)+\mathbf{L}(t)\mathbf{w}$（连续系统矩阵记 $\mathbf{A}(t)$、白噪声 PSD 记 $\mathbf{Q}_C$，字母与 [第 21.5 节](#sec-est-steam) 的 STEAM、[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的精确离散化一致；离散累积过程噪声记 $\mathbf{Q}_k$，与连续谱密度 $\mathbf{Q}_C$ 相区分），则 $\mathbf{x}(t)$ 是高斯过程，均值/协方差由转移函数 $\boldsymbol{\Phi}(t,s)$ 积分给出。在量测时刻堆叠成 lifted 先验 $\mathbf{x}\sim\mathcal{N}(\mathbf{F}\boldsymbol{\nu},\mathbf{F}\mathbf{Q}_k\mathbf{F}^\top)$（此处 $\mathbf{F}$ 为*堆叠*转移阵、$\mathbf{Q}_k$ 为离散累积过程噪声，对应 [第 21.5 节](#sec-est-steam) 的 $\mathbf{F}^{-1}$ 与 $\mathbf{Q}(\Delta t)$），与离散批量*同形*地得 GN 更新 $(\mathbf{F}^{-\top}\mathbf{Q}_k^{-1}\mathbf{F}^{-1}+\mathbf{G}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{\prime-1}\mathbf{G})\delta\mathbf{x}^*=\cdots$，仍块三对角。优点：可在*任意*时刻 $O(1)$ 高斯插值查询轨迹 $\mathbf{x}_{\mathrm{op}}(s)=\check{\mathbf{x}}(s)+\check{\boldsymbol{\Sigma}}(s)\check{\boldsymbol{\Sigma}}^{-1}(\mathbf{x}_{\mathrm{op}}-\check{\mathbf{x}})$（$\check{\boldsymbol{\Sigma}}$ 为先验/查询协方差），适合异步/高频传感器（对接 STEAM、[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md)）。转移函数 $\boldsymbol{\Phi}(t,s)=\boldsymbol{\Upsilon}(t)\boldsymbol{\Upsilon}(s)^{-1}$ 可由归一化基本阵 $\dot{\boldsymbol{\Upsilon}}=\mathbf{A}(t)\boldsymbol{\Upsilon},\ \boldsymbol{\Upsilon}(0)=\mathbf{I}$ 数值积分得到；每次迭代代价仍随轨迹长度线性 [Barfoot, 2024]。0220END

> [!TIP]
> **洞见：这一步买到了什么**
>
> 向量空间里，“连续时间估计 $=$ GP 回归”已经完全落地：先验是一个 lifted 高斯，其精度矩阵块三对角，GN 更新与*离散*批量最小二乘*逐字同形*——把 [式 (21.7)](#eq-gpsde-lti) 的 $(\mathbf{F},\mathbf{L})$ 换成堆叠转移阵 $\mathbf{F}$ 与离散噪声 $\mathbf{Q}_k$，其余照搬。这告诉我们：连续时间没有引入任何新的求解机械，只是把“运动先验”从离散链换成了 SDE。真正的新麻烦只有一个——位姿在 $\mathrm{SE}(3)$ 上，最自然的连续先验是*非线性*的。解决它的办法，是把 GP 定义在*局部*李代数坐标上，让随机积分重新有闭式。这就是下一节 STEAM 做的事。

<a id="sec-est-steam"></a>
## 连续时间轨迹估计与 STEAM
现在把三线合一的理论落到 $\mathrm{SE}(3)$ 上。前几节的等价性都在向量空间成立，位姿却活在李群上；这一节要处理这个几何障碍，得到**同时轨迹估计与建图**（Simultaneous Trajectory Estimation And Mapping, STEAM） [Anderson et al., 2015]——SLAM 的连续时间变体：解一次批量 MAP 后，能以 $O(1)$ 代价查询*任意*时刻的位姿、速度*及其协方差*。

**测量并不发生在同一批时刻。** 迄今我们仍把轨迹想成一串*离散*状态 $\{\mathbf{x}_k\}$，每个 $k$ 对应一个测量时刻。这对同步触发的相机够用，现代传感器组合却不满足：滚动快门逐行曝光、激光雷达逐点扫描、IMU 高频而相机低频、多传感器各有时钟——*测量根本不发生在同一批时刻*。强行对齐到公共时刻，要么插值、要么丢数据。更彻底的视角是把状态当成时间的*连续函数* $\mathbf{x}(t)$，需要哪个时刻的位姿就*查询*哪个。把轨迹写成连续函数有*两条*路 [carlone2026handbook, 2026]：**参数法（样条）**把位姿写成一组*已知*时间基函数的加权和，待估的是有限个系数；**非参数法（高斯过程）**用核刻画轨迹分布、由线性 SDE 运动先验生成，待估的是若干估计时刻的状态。本书主线走 GP 这一支——它把运动先验显式写成因子、与观测在同一 MAP 里权衡，并自然给出查询协方差；样条一支的取舍留到 [第 21.5.5 节](#sec-est-steam-spline)。前几节的等价性保证：这条 GP 主线不是新范式，正是“GP 回归 $=$ 线性 SDE $=$ KF/RTS”落在 $\mathrm{SE}(3)$ 上。

**朴素地把 GP 搬上李群会卡住。** 向量空间里，[第 21.4 节](#sec-gpsde-vecspace) 已把“连续时间估计 $=$ GP 回归”走通：用线性 SDE 作先验、状态就是 GP、批量解块三对角、可 $O(1)$ 插值。但位姿活在 $\mathrm{SE}(3)$ 上，最自然的连续先验

<a id="eq-steam-global-sde"></a>

$$
\dot{\mathbf{T}}(t)=\boldsymbol{\varpi}(t)^\wedge\mathbf{T}(t),\qquad
  \dot{\boldsymbol{\varpi}}(t)=\mathbf{w}(t),\qquad
  \mathbf{w}\sim\mathcal{GP}\big(\mathbf{0},\,\mathbf{Q}_C\,\delta(t-t')\big) \tag{21.17}
$$

是*非线性*的（$\mathbf{T}\in\mathrm{SE}(3)$、$\boldsymbol{\varpi}\in\mathbb{R}^6$，第一式右端含 $\boldsymbol{\varpi}^\wedge\mathbf{T}$）。这里 $\boldsymbol{\varpi}=[\boldsymbol{\omega};\boldsymbol{\nu}]$ 是*世界系*（空间）广义速度（角速度 $+$ 线速度，与 $\mathfrak{se}(3)$ 坐标 $[\boldsymbol{\phi};\boldsymbol{\rho}]$ 同为转动在前；Barfoot 原书写作平移在前的 $[\boldsymbol{\nu};\boldsymbol{\omega}]$，差一个块置换 $\boldsymbol{\Pi}$）。这个定名不能含糊：按 [《数学基础》定理 7.6](../数学基础/07_李群与李代数.md#thm-se3-kinematics)，$\boldsymbol{\varpi}_w^\wedge=\dot{\mathbf{T}}\mathbf{T}^{-1}$ 是世界系速度、$\boldsymbol{\varpi}_b^\wedge=\mathbf{T}^{-1}\dot{\mathbf{T}}$ 才是机体系速度；上式把 $\boldsymbol{\varpi}^\wedge$ 写在 $\mathbf{T}$ *左*边，等价于 $\boldsymbol{\varpi}^\wedge=\dot{\mathbf{T}}\mathbf{T}^{-1}$，因此它是世界系的那一个。本章此后一律取这个约定（要换成机体系速度时用 $\boldsymbol{\varpi}_w=\mathrm{Ad}(\mathbf{T})\boldsymbol{\varpi}_b$ 换算）。白噪声 $\mathbf{w}$ 注入广义*加速度*：无噪声时 $\boldsymbol{\varpi}$ 恒定——这就是白噪声加速度（WNOA）或“常速度”先验，也正是 [21.2](#note-gpsde-wnoa) 认出的、Matérn$(\nu=3/2)$ 伴随型的 $\mathrm{SE}(3)$ 版本。麻烦在于：非线性 SDE *无法*像线性 SDE 那样闭式随机积分，前几节的等价性不直接适用。直接在全局变量上做 GP 会卡死在“积不出转移函数”这一步。

**用一串*局部* GP 把轨迹缝起来。** 精确稀疏的 GP 运动先验由 Barfoot、Tong 与 Särkkä 提出 [Barfoot et al., 2014]，用局部 GP 把它搬到 $\mathrm{SE}(3)$ 上的做法则由 Anderson 与 Barfoot 给出 [Anderson et al., 2015]：既然全局非线性、局部却近线性，那就*分段*。沿轨迹选一串估计时刻 $t_0<t_1<\dots<t_K$，在每段 $[t_k,t_{k+1}]$ 引入一个*局部*李代数变量 $\boldsymbol{\xi}_k(t)\in\mathfrak{se}(3)$，把全局位姿*复合*在该段起点上：

<a id="eq-steam-local"></a>

$$
\mathbf{T}(t)=\exp\!\big(\boldsymbol{\xi}_k(t)^\wedge\big)\,\mathbf{T}(t_k),
  \qquad\Longleftrightarrow\qquad
  \boldsymbol{\xi}_k(t)=\ln\!\big(\mathbf{T}(t)\mathbf{T}(t_k)^{-1}\big)^\vee. \tag{21.18}
$$

只要该段内转动不过大，$\boldsymbol{\xi}_k(t)$ 就是全局位姿的良好局部坐标。*在局部变量上*定义 GP，可把先验取成线性 SDE，于是随机积分有闭式。这与 [《数学基础》定理 7.5](../数学基础/07_李群与李代数.md#thm-so3-kinematics)/[《数学基础》定理 7.6](../数学基础/07_李群与李代数.md#thm-se3-kinematics) 同源——那里把连续旋转/位姿的非线性运动学用李代数坐标率 $\dot{\boldsymbol{\xi}}=\boldsymbol{\mathcal{J}}_r^{-1}\boldsymbol{\varpi}$ 线性化为切空间里的向量动力学，正是这里“化非线性为局部线性”的几何根。

<a id="sec-est-steam-prior"></a>
### 局部 LTI 先验与闭式随机积分
我们把 WNOA 先验*间接*定义在局部变量上：令局部坐标的二阶导受白噪声驱动，

<a id="eq-steam-local-sde"></a>

$$
\ddot{\boldsymbol{\xi}}_k(t)=\mathbf{w}_k(t),\qquad \mathbf{w}_k\sim\mathcal{GP}\big(\mathbf{0},\,\mathbf{Q}_C\,\delta(t-t')\big), \tag{21.19}
$$

$\mathbf{Q}_C\in\mathbb{R}^{6\times6}$ 是*功率谱密度*（power spectral density, PSD），调节六自由度上的平滑度。引入 $\boldsymbol{\psi}_k:=\dot{\boldsymbol{\xi}}_k$，把 [式 (21.19)](#eq-steam-local-sde) 写成*一阶线性*（LTI）SDE，状态 $\boldsymbol{\gamma}_k:=[\boldsymbol{\xi}_k;\boldsymbol{\psi}_k]\in\mathbb{R}^{12}$：

<a id="eq-steam-lti"></a>

$$
\dot{\boldsymbol{\gamma}}_k(t)
  =\underbrace{\begin{bmatrix}\mathbf{0}&\mathbf{I}\\\mathbf{0}&\mathbf{0}\end{bmatrix}}_{\mathbf{A}}\boldsymbol{\gamma}_k(t)
  +\underbrace{\begin{bmatrix}\mathbf{0}\\\mathbf{I}\end{bmatrix}}_{\mathbf{L}}\mathbf{w}_k(t). \tag{21.20}
$$

（注意 $\boldsymbol{\psi}_k=\dot{\boldsymbol{\xi}}_k$ 是*局部坐标率*，与世界系广义速度 $\boldsymbol{\varpi}$ 经 $\boldsymbol{\psi}_k=\boldsymbol{\mathcal{J}}_l(\boldsymbol{\xi}_k)^{-1}\boldsymbol{\varpi}$ 相联，二者并不相等。这里配的是*左*雅可比，因为 [式 (21.18)](#eq-steam-local) 用的是左复合 $\mathbf{T}(t)=\exp(\boldsymbol{\xi}_k^\wedge)\mathbf{T}(t_k)$：对 $\mathbf{S}=\exp(\boldsymbol{\xi}_k^\wedge)$ 有 $\dot{\mathbf{S}}\mathbf{S}^{-1}=(\boldsymbol{\mathcal{J}}_l\dot{\boldsymbol{\xi}}_k)^\wedge$，而 $\dot{\mathbf{S}}\mathbf{S}^{-1}=\dot{\mathbf{T}}\mathbf{T}^{-1}=\boldsymbol{\varpi}^\wedge$，锚点 $\mathbf{T}(t_k)$ 在两边约掉。）这条 [式 (21.20)](#eq-steam-lti) 正是 [第 21.2 节](#sec-gpsde-cov2sde) 的伴随型 SDE [式 (21.9)](#eq-gpsde-companion) 在“白噪声进二阶导、$D=2$、六维分量”下的实例——把标量 $(y,\dot y)$ 换成六维 $(\boldsymbol{\xi}_k,\boldsymbol{\psi}_k)$、并取 $\mathbf{F}$ 末行为零（WNOA 是 Matérn$(3/2)$ 的 $\ell\to\infty$ 极限，[21.2](#note-gpsde-wnoa)）。线性 SDE 可*闭式*随机积分（这正是切换到局部变量的目的）：$\boldsymbol{\gamma}_k(t)$ 是一个 GP，

<a id="eq-steam-gp"></a>

$$
\boldsymbol{\gamma}_k(t)\sim\mathcal{GP}\Big(\underbrace{\boldsymbol{\Phi}(t,t_k)\check{\boldsymbol{\gamma}}_k(t_k)}_{\text{均值}},\ \underbrace{\boldsymbol{\Phi}(t,t_k)\check{\mathbf{P}}_k\boldsymbol{\Phi}(t,t_k)^\top+\mathbf{Q}(t-t_k)}_{\text{协方差}}\Big), \tag{21.21}
$$

其中*转移函数*与*累积过程噪声*由 $\mathbf{A},\mathbf{L}$ 解得（标量化 PSD 写 $\mathbf{Q}_C$）：

<a id="eq-steam-Phi-Q"></a>

$$
\boldsymbol{\Phi}(t,s)=\exp\!\big(\mathbf{A}(t-s)\big)=\begin{bmatrix}\mathbf{I}&(t-s)\mathbf{I}\\\mathbf{0}&\mathbf{I}\end{bmatrix},\quad
  \mathbf{Q}(\Delta t)=\begin{bmatrix}\tfrac13\Delta t^3\,\mathbf{Q}_C&\tfrac12\Delta t^2\,\mathbf{Q}_C\\[2pt]\tfrac12\Delta t^2\,\mathbf{Q}_C&\Delta t\,\mathbf{Q}_C\end{bmatrix}. \tag{21.22}
$$

> [!NOTE]
> **推导：闭式 $\boldsymbol{\Phi}$ 与 $\mathbf{Q}$ 的来历**
>
> 转移函数解 $\dot{\boldsymbol{\Phi}}=\mathbf{A}\boldsymbol{\Phi}$、$\boldsymbol{\Phi}(s,s)=\mathbf{I}$。因 $\mathbf{A}^2=\mathbf{0}$（幂零），矩阵指数级数*只剩两项*：$\boldsymbol{\Phi}(t,s)=\mathbf{I}+\mathbf{A}(t-s)$，即 [式 (21.22)](#eq-steam-Phi-Q) 左式——上三角块 $(t-s)\mathbf{I}$ 表达“位置 $=$ 旧位置 $+$ 速度 $\times$ 时间”。累积过程噪声是 LTI SDE 的标准结果（连续 $\to$ 离散的过程噪声积分，与 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 一致）：
>
>
> $$
> \mathbf{Q}(\Delta t)=\int_0^{\Delta t}\boldsymbol{\Phi}(\Delta t,s)\,\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\,\boldsymbol{\Phi}(\Delta t,s)^\top\,\mathrm{d}s .
> $$
>
>
> 代入 $\boldsymbol{\Phi}(\Delta t,s)\mathbf{L}=[(\Delta t-s)\mathbf{I};\,\mathbf{I}]$，逐块积分 $\int_0^{\Delta t}(\Delta t-s)^2\mathrm{d}s=\tfrac13\Delta t^3$、$\int_0^{\Delta t}(\Delta t-s)\mathrm{d}s=\tfrac12\Delta t^2$、$\int_0^{\Delta t}\mathrm{d}s=\Delta t$，即得 [式 (21.22)](#eq-steam-Phi-Q) 右式。0297END

> [!NOTE]
> **注：WNOA 因幂零才可手算；一般 SDE 走 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)**
>
> [式 (21.22)](#eq-steam-Phi-Q) 的闭式，靠的是 WNOA 的 $\mathbf{A}^2=\mathbf{0}$（幂零）这一巧合——矩阵指数级数只剩两项，才可手算。换成回复项非零的平稳 Matérn、或下文的 Singer 模型，$\mathbf{A}$ 不再幂零（WNOJ 是个例外，见下文），$\boldsymbol{\Phi},\mathbf{Q}$ 应由 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的精确离散化（Van Loan 矩阵指数法／矩阵分数分解）统一机械算出。换言之，本节手算的 $(\boldsymbol{\Phi},\mathbf{Q})$ 只是那套通用离散化在 WNOA 上的一个能手算的特例。

> [!TIP]
> **洞见：GP 先验的稀疏性来自马尔可夫性**
>
> 通常 GP 回归要在*所有*待估时刻两两之间建核矩阵（稠密，[第 21.1 节](#sec-gpsde-reg) 的 $\mathbf{C}_{\mathrm{oo}}$）。但由 [式 (21.20)](#eq-steam-lti) 这个 LTI SDE 构造的 GP，其*逆核*（精度矩阵）天然稀疏：状态 $\boldsymbol{\gamma}_k$ 是*马尔可夫*的——$t$ 时刻只通过 $\boldsymbol{\Phi}$ 依赖*紧邻*的前一时刻，不直接依赖更早。于是先验只在*相邻*估计时刻间产生约束，精度矩阵 $\boldsymbol{\Lambda}_{\text{prior}}=\mathbf{F}^{-\top}\mathbf{Q}^{-1}\mathbf{F}^{-1}$ 是**块三对角**的（[式 (21.30)](#eq-steam-Finv) 给出 $\mathbf{F}^{-1}$ 的块下双对角形）。这与 [第 2 章](02_批量最小二乘、递归与因子图.md) 里“离散运动链 $\Rightarrow$ 块三对角”*同一根源*（马尔可夫性 $\to$ 局部耦合 $\to$ 带状信息阵），也正是 [第 21.3 节](#sec-gpsde-kfrts) 说“稠密协方差、稀疏信息”的具体化——只是先验从离散运动模型换成了连续时间 SDE。SDE 阶数越高（如下文 WNOJ）带越宽，但仍是常数带宽。

<a id="sec-est-steam-factor"></a>
### 运动先验因子与线性化
要把这先验放进 MAP，须把它写成代价项（先验的负对数似然）。[式 (21.21)](#eq-steam-gp) 的 GP 给出相邻状态的条件分布，先在*局部*变量上定义*二元因子*误差（首时刻为锚定的一元因子）：把 $\boldsymbol{\gamma}_{k-1}(t)$ 在 $t_k$ 的实际值与“由 $t_{k-1}$ 经转移函数 $\boldsymbol{\Phi}$ 推到 $t_k$ 的预测值”相减，

<a id="eq-steam-error-local"></a>

$$
\mathbf{e}_{v,k}=
  \begin{cases}
    \begin{bmatrix}-\ln\!\big(\mathbf{T}(t_0)\check{\mathbf{T}}_0^{-1}\big)^\vee\\[2pt]\check{\boldsymbol{\varpi}}_0-\boldsymbol{\varpi}(t_0)\end{bmatrix}, & k=0,\\[12pt]
    \boldsymbol{\Phi}(t_k,t_{k-1})\big(\boldsymbol{\gamma}_{k-1}(t_{k-1})-\check{\boldsymbol{\gamma}}_{k-1}(t_{k-1})\big)-\big(\boldsymbol{\gamma}_{k-1}(t_k)-\check{\boldsymbol{\gamma}}_{k-1}(t_k)\big), & k>0,
  \end{cases} \tag{21.23}
$$

其结构正是 [式 (21.21)](#eq-steam-gp) 的*GP 转移条件残差*：若局部状态 $\boldsymbol{\gamma}_{k-1}(t_k)$ 恰好等于由 $\boldsymbol{\gamma}_{k-1}(t_{k-1})$ 经 $\boldsymbol{\Phi}(t_k,t_{k-1})$ 传播得到的均值，误差即为零；偏离越大，先验负对数似然（即代价 $J_{v,k}$，见下）越高——这把“相邻两态是否符合常速度先验”量化成一个二元因子（GP 的稀疏马尔可夫性保证只连相邻两态）。最后用 [式 (21.18)](#eq-steam-local)（$\boldsymbol{\xi}_k=\ln(\mathbf{T}\mathbf{T}_k^{-1})^\vee$）与它对应的局部运动学 $\boldsymbol{\psi}=\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\varpi}$（[式 (21.18)](#eq-steam-local) 把全局位姿*左*乘复合在段起点上，故配*左*雅可比、速度取世界系 $\boldsymbol{\varpi}_w$；见 [式 (21.5.2)](#note-steam-barfoot)）把局部变量换回*全局*变量 $\{\mathbf{T}_k,\boldsymbol{\varpi}_k\}$，得可直接优化的等价形式：

<a id="eq-steam-error"></a>

$$
\mathbf{e}_{v,k}=
  \begin{cases}
    \begin{bmatrix}-\ln\!\big(\mathbf{T}_0\check{\mathbf{T}}_0^{-1}\big)^\vee\\[2pt]\check{\boldsymbol{\varpi}}_0-\boldsymbol{\varpi}_0\end{bmatrix}, & k=0,\\[14pt]
    \begin{bmatrix}(t_k-t_{k-1})\,\boldsymbol{\varpi}_{k-1}-\ln\!\big(\mathbf{T}_k\mathbf{T}_{k-1}^{-1}\big)^\vee\\[4pt]
    \boldsymbol{\varpi}_{k-1}-\boldsymbol{\mathcal{J}}_l\!\big(\ln(\mathbf{T}_k\mathbf{T}_{k-1}^{-1})^\vee\big)^{-1}\boldsymbol{\varpi}_k\end{bmatrix}, & k>0,
  \end{cases} \tag{21.24}
$$

代价 $J_v=\sum_{k=0}^{K}\tfrac12\,\mathbf{e}_{v,k}^\top\mathbf{Q}_k^{-1}\mathbf{e}_{v,k}$，其中 $\mathbf{Q}_k=\mathbf{Q}(t_k-t_{k-1})$（$k>0$）、$\mathbf{Q}_0=\check{\mathbf{P}}_0$ 为初态协方差。[式 (21.24)](#eq-steam-error) 的两行各有清晰含义：第一行说“两位姿之差应等于‘速度 $\times$ 时间’”（常速度先验），第二行说“两端速度应一致”（经 $\boldsymbol{\mathcal{J}}_l^{-1}$ 把 $\boldsymbol{\varpi}_k$ 搬到 $t_{k-1}$ 的局部坐标率上比较，用的正是 [式 (21.18)](#eq-steam-local) 左乘复合所对应的 $\boldsymbol{\psi}=\dot{\boldsymbol{\xi}}=\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\varpi}_w$）。该误差*只含全局变量* $\{\mathbf{T}_k,\boldsymbol{\varpi}_k\}$，可直接优化。

<a id="note-steam-barfoot"></a>

> [!NOTE]
> **注 21.5.2：与 Barfoot 记号的对照（照录换算声明）**
>
> 本节的运动先验因子与其线性化*沿用* Barfoot [Barfoot, 2024] 第 11 章的*左*扰动约定：位姿扰动写作 $\mathbf{T}_k=\exp(\boldsymbol{\epsilon}_k^\wedge)\mathbf{T}_{\mathrm{op},k}$（$\exp$ 在*左*），配*左*雅可比 $\boldsymbol{\mathcal{J}}_l$（即 Barfoot 的 $\boldsymbol{\mathcal{J}}$）——[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的左乘一阶 BCH $\ln(\exp(\boldsymbol{\delta}^\wedge)\mathbf{T})^\vee\approx\ln\mathbf{T}^\vee+\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\delta}$ 与逆展开 $\boldsymbol{\mathcal{J}}_l^{-1}\approx\mathbf{I}-\tfrac12(\cdot)^\curlywedge$ 正是下文线性化所用。之所以在此*局部*偏离全书*右*扰动主线（$\mathbf{T}\,\mathrm{Exp}(\boldsymbol{\epsilon})$，[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)），是因为*相对位姿因子* $\mathbf{T}_k\mathbf{T}_{k-1}^{-1}$ 用左扰动最自然：其伴随恰落在*相对*位姿上 $\boldsymbol{\mathcal{T}}=\mathrm{Ad}(\mathbf{T}_{\mathrm{op},k}\mathbf{T}_{\mathrm{op},k-1}^{-1})$，而改用右扰动会引入两端*绝对*位姿的伴随、反而繁琐。两套约定经伴随 $\mathrm{Ad}(\mathbf{T})$ *精确*互换（[《数学基础》第 7.5 节](../数学基础/07_李群与李代数.md#sec-adjoint)），结论完全一致。与之配套，速度一侧也统一在世界系：[式 (21.17)](#eq-steam-global-sde) 的 $\boldsymbol{\varpi}$ 是 $\boldsymbol{\varpi}_w=(\dot{\mathbf{T}}\mathbf{T}^{-1})^\vee$，因子的局部率–速度项 [式 (21.24)](#eq-steam-error) 因此配*左*雅可比 $\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\varpi}$，与 [式 (21.27)](#eq-steam-Jinv-taylor) 起的线性化同侧。
>
> **一条必须写出的换算，别把它当成恒等式。** 若读者手里拿的是*机体系*速度 $\boldsymbol{\varpi}_b$，换算式是
>
>
> <a id="eq-steam-lr-convert"></a>
>
> $$
> \boldsymbol{\mathcal{J}}_l(\boldsymbol{\xi})^{-1}\boldsymbol{\varpi}_w
>   =\boldsymbol{\mathcal{J}}_r(\boldsymbol{\xi})^{-1}\,\mathrm{Ad}(\mathbf{T}_{k-1})\,\boldsymbol{\varpi}_b,
>   \qquad \boldsymbol{\xi}=\ln(\mathbf{T}_k\mathbf{T}_{k-1}^{-1})^\vee, \tag{21.25}
> $$
>
>
> 中间那个 $\mathrm{Ad}(\mathbf{T}_{k-1})$ *不能省*。理由：由 $\boldsymbol{\mathcal{J}}_l(\boldsymbol{\xi})=\mathrm{Ad}(\exp(\boldsymbol{\xi}^\wedge))\boldsymbol{\mathcal{J}}_r(\boldsymbol{\xi})$ 与 $\exp(\boldsymbol{\xi}^\wedge)=\mathbf{T}_k\mathbf{T}_{k-1}^{-1}$，有 $\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\varpi}_w=\boldsymbol{\mathcal{J}}_r^{-1}\mathrm{Ad}(\mathbf{T}_{k-1}\mathbf{T}_k^{-1})\mathrm{Ad}(\mathbf{T}_k)\boldsymbol{\varpi}_b=\boldsymbol{\mathcal{J}}_r^{-1}\mathrm{Ad}(\mathbf{T}_{k-1})\boldsymbol{\varpi}_b$。写成 $\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\varpi}_w=\boldsymbol{\mathcal{J}}_r^{-1}\boldsymbol{\varpi}_b$（即漏掉这个伴随）只有在锚点 $\mathbf{T}_{k-1}$ 恰为单位元时才成立，一般情形下两端相差一整个 $\mathrm{Ad}$。这类"两边看着都对称、于是以为可以互换"的地方，值得用一条曲线数值验一遍再落笔。Barfoot 把信息阵记作 $\mathbf{I}$，本书一律记 $\boldsymbol{\Lambda}$。

**线性化得块下双对角的 $\mathbf{F}^{-1}$。** 为用高斯牛顿（[第 12 章](12_批量非线性最小二乘与因子图优化.md)），在工作点 $\mathbf{x}_{\mathrm{op}}$ 处线性化。位姿用*左*扰动 $\mathbf{T}_k=\exp(\boldsymbol{\epsilon}_k^\wedge)\mathbf{T}_{\mathrm{op},k}$（$\exp$ 在左，沿 Barfoot 惯例，见上注）、速度用加性扰动 $\boldsymbol{\varpi}_k=\boldsymbol{\varpi}_{\mathrm{op},k}+\boldsymbol{\eta}_k$，堆为 $\boldsymbol{\varepsilon}_k=[\boldsymbol{\epsilon}_k;\boldsymbol{\eta}_k]\in\mathbb{R}^{12}$。下面分三步做：先把位姿差线性化，再把逆左雅可比线性化，最后把两者代回误差式、读出雅可比块。

*第一步（位姿差的 BCH 一阶）*：代入扰动到 $\ln(\mathbf{T}_k\mathbf{T}_{k-1}^{-1})^\vee$，先用伴随把两端扰动并到一处 $\exp(\boldsymbol{\epsilon}_k^\wedge)\mathbf{T}_{\mathrm{op},k}\mathbf{T}_{\mathrm{op},k-1}^{-1}\exp(-\boldsymbol{\epsilon}_{k-1}^\wedge)\approx\exp\!\big((\boldsymbol{\epsilon}_k-\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}\boldsymbol{\epsilon}_{k-1})^\wedge\big)\mathbf{T}_{\mathrm{op},k}\mathbf{T}_{\mathrm{op},k-1}^{-1}$，再用左乘 BCH 一阶 $\ln(\exp(\boldsymbol{\delta}^\wedge)\mathbf{T})^\vee\approx\ln(\mathbf{T})^\vee+\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\delta}$（左乘配左雅可比，[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）：

<a id="eq-steam-bch"></a>

$$
\ln\!\big(\mathbf{T}_k\mathbf{T}_{k-1}^{-1}\big)^\vee\approx\ln\!\big(\mathbf{T}_{\mathrm{op},k}\mathbf{T}_{\mathrm{op},k-1}^{-1}\big)^\vee+\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}\big(\boldsymbol{\epsilon}_k-\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}\boldsymbol{\epsilon}_{k-1}\big), \tag{21.26}
$$

记 $\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}=\mathrm{Ad}(\mathbf{T}_{\mathrm{op},k}\mathbf{T}_{\mathrm{op},k-1}^{-1})$、$\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}=\boldsymbol{\mathcal{J}}_l(\ln(\mathbf{T}_{\mathrm{op},k}\mathbf{T}_{\mathrm{op},k-1}^{-1})^\vee)$（左雅可比，见上注）。

*第二步（逆左雅可比的 Taylor）*：误差第二行含 $\boldsymbol{\mathcal{J}}_l(\cdot)^{-1}\boldsymbol{\varpi}$（世界系，见 [式 (21.5.2)](#note-steam-barfoot)），其内部已由 [式 (21.26)](#eq-steam-bch) 线性化，故对逆*左*雅可比做一阶 Taylor $\boldsymbol{\mathcal{J}}_l^{-1}(\mathbf{x})\approx\mathbf{I}-\tfrac12\mathbf{x}^\curlywedge$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）：

<a id="eq-steam-Jinv-taylor"></a>

$$
\boldsymbol{\mathcal{J}}_l\!\big(\ln(\mathbf{T}_k\mathbf{T}_{k-1}^{-1})^\vee\big)^{-1}\approx\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}-\tfrac12\Big(\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}\big(\boldsymbol{\epsilon}_k-\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}\boldsymbol{\epsilon}_{k-1}\big)\Big)^\curlywedge. \tag{21.27}
$$

*$\tfrac12\boldsymbol{\varpi}^\curlywedge$ 项的由来*：把 [式 (21.27)](#eq-steam-Jinv-taylor) 代入第二行的 $-\boldsymbol{\mathcal{J}}_l(\cdot)^{-1}\boldsymbol{\varpi}_k$（取 $\boldsymbol{\varpi}_k\approx\boldsymbol{\varpi}_{\mathrm{op},k}$，扰动$\times$扰动二阶项舍去），出现 $+\tfrac12\big(\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}(\boldsymbol{\epsilon}_k-\boldsymbol{\mathcal{T}}\boldsymbol{\epsilon}_{k-1})\big)^\curlywedge\boldsymbol{\varpi}_{\mathrm{op},k}$；用 $6\times6$ 伴随（cross）算子的反对称性 $\mathbf{a}^\curlywedge\mathbf{b}=-\mathbf{b}^\curlywedge\mathbf{a}$（李括号反对称，见 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）改写为 $-\tfrac12\boldsymbol{\varpi}_{\mathrm{op},k}^\curlywedge\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}(\boldsymbol{\epsilon}_k-\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}\boldsymbol{\epsilon}_{k-1})$——这恰是 [式 (21.29)](#eq-steam-FE) 中 $\mathbf{E}_k,\mathbf{F}_{k-1}$ 第二行块里 $\tfrac12\boldsymbol{\varpi}_{\mathrm{op},k}^\curlywedge\boldsymbol{\mathcal{J}}^{-1}(\cdots)$ 项的来历。

*第三步（代回、读出雅可比块）*：把 [式 (21.26)](#eq-steam-bch)、[式 (21.27)](#eq-steam-Jinv-taylor) 代回 [式 (21.24)](#eq-steam-error) 的两行即得

<a id="eq-steam-lin"></a>

$$
\mathbf{e}_{v,k}(\mathbf{x})\approx\mathbf{e}_{v,k}(\mathbf{x}_{\mathrm{op}})+\mathbf{F}_{k-1}\boldsymbol{\varepsilon}_{k-1}-\mathbf{E}_k\boldsymbol{\varepsilon}_k, \tag{21.28}
$$

其中（$k>0$，$\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1},\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}$ 同 [式 (21.26)](#eq-steam-bch)）

<a id="eq-steam-FE"></a>

$$
\mathbf{F}_{k-1}=\begin{bmatrix}\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}&(t_k-t_{k-1})\mathbf{I}\\[2pt]\tfrac12\boldsymbol{\varpi}_{\mathrm{op},k}^\curlywedge\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}\boldsymbol{\mathcal{T}}_{\mathrm{op},k,k-1}&\mathbf{I}\end{bmatrix},\quad
  \mathbf{E}_k=\begin{bmatrix}\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}&\mathbf{0}\\[2pt]\tfrac12\boldsymbol{\varpi}_{\mathrm{op},k}^\curlywedge\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}&\boldsymbol{\mathcal{J}}_{\mathrm{op},k,k-1}^{-1}\end{bmatrix}. \tag{21.29}
$$

（$k=0$ 的一元*锚*因子由 [式 (21.24)](#eq-steam-error) 的 $k=0$ 情形线性化，只含单端块 $\mathbf{E}_0=\mathrm{diag}\big(\boldsymbol{\mathcal{J}}_l(\ln(\mathbf{T}_{\mathrm{op},0}\check{\mathbf{T}}_0^{-1})^\vee)^{-1},\ \mathbf{I}\big)$——位姿行由左乘 BCH 给出逆左雅可比、速度行由加性扰动给出 $\mathbf{I}$；它把首时刻位姿/速度锚在先验 $(\check{\mathbf{T}}_0,\check{\boldsymbol{\varpi}}_0)$ 上，即 [式 (21.30)](#eq-steam-Finv) 左上角那个 $\mathbf{E}_0$。） 堆叠全部时刻，运动先验的雅可比是*块下双对角*的（与离散运动先验同结构，故沿用记号 $\mathbf{F}^{-1}$）：

<a id="eq-steam-Finv"></a>

$$
\mathbf{F}^{-1}=\begin{bmatrix}\mathbf{E}_0&&&\\-\mathbf{F}_0&\mathbf{E}_1&&\\&\ddots&\ddots&\\&&-\mathbf{F}_{K-1}&\mathbf{E}_K\end{bmatrix},\quad
  \mathbf{Q}=\mathrm{diag}(\check{\mathbf{P}}_0,\mathbf{Q}_1,\dots,\mathbf{Q}_K), \tag{21.30}
$$

先验代价的二次近似 $J_v\approx\tfrac12(\mathbf{e}_v(\mathbf{x}_{\mathrm{op}})-\mathbf{F}^{-1}\delta\mathbf{x}_1)^\top\mathbf{Q}^{-1}(\mathbf{e}_v(\mathbf{x}_{\mathrm{op}})-\mathbf{F}^{-1}\delta\mathbf{x}_1)$，$\delta\mathbf{x}_1=[\boldsymbol{\varepsilon}_0;\dots;\boldsymbol{\varepsilon}_K]$。

<a id="sec-est-steam-map"></a>
### STEAM：把运动先验与观测拼成批量 MAP
现在加入对路标的观测，得到完整 STEAM 问题。待估状态*同时*含位姿、广义速度与路标：

<a id="eq-steam-state"></a>

$$
\mathbf{x}=\{\mathbf{T}_0,\boldsymbol{\varpi}_0,\dots,\mathbf{T}_K,\boldsymbol{\varpi}_K,\ \mathbf{p}_1,\dots,\mathbf{p}_M\}. \tag{21.31}
$$

每个观测 $\mathbf{y}_{jk}=\mathbf{s}(\mathbf{T}_k\mathbf{p}_j)+\mathbf{n}_{jk}$（$\mathbf{s}$ 为非线性传感器模型，如立体相机；$\mathbf{n}_{jk}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v},jk})$），与离散 SLAM 完全相同。线性化观测误差 $\mathbf{e}_{y,jk}(\mathbf{x}_{\mathrm{op}})=\mathbf{y}_{jk}-\mathbf{s}(\mathbf{T}_{\mathrm{op},k}\mathbf{p}_{\mathrm{op},j})$，其对位姿/速度块 $\delta\mathbf{x}_1$ 与对路标块 $\delta\mathbf{x}_2$ 的雅可比为

<a id="eq-steam-G"></a>

$$
\mathbf{G}_{1,jk}=\big[\;\mathbf{S}_{jk}(\mathbf{T}_{\mathrm{op},k}\mathbf{p}_{\mathrm{op},j})^\odot\quad \mathbf{0}\;\big],\qquad
  \mathbf{G}_{2,jk}=\mathbf{S}_{jk}\mathbf{T}_{\mathrm{op},k}\mathbf{D}, \tag{21.32}
$$

$\mathbf{S}_{jk}=\partial\mathbf{s}/\partial(\mathbf{T}\mathbf{p})$ 为传感器雅可比，$(\cdot)^\odot$ 是把齐次点变为 $4\times6$ 矩阵的算子（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 $\partial(\mathbf{T}\tilde{\mathbf{p}})/\partial\delta\boldsymbol{\xi}=(\mathbf{T}\tilde{\mathbf{p}})^\odot$），$\mathbf{D}$ 为齐次坐标的 $4\times3$ 投影。**与离散 SLAM 唯一的差别**：$\mathbf{G}_{1,jk}$ 末尾多出一个零块——因为速度 $\boldsymbol{\varpi}_k$ *不参与*对路标的观测（观测只看位姿与路标）。把先验与观测拼起来，

<a id="eq-steam-J"></a>

$$
J(\mathbf{x})=J_v(\mathbf{x})+J_y(\mathbf{x})\approx J(\mathbf{x}_{\mathrm{op}})-\mathbf{b}^\top\delta\mathbf{x}+\tfrac12\delta\mathbf{x}^\top\mathbf{A}\,\delta\mathbf{x}, \tag{21.33}
$$

<a id="eq-steam-A"></a>

$$
\mathbf{A}=\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{H},\quad
  \mathbf{H}=\begin{bmatrix}\mathbf{F}^{-1}&\mathbf{0}\\\mathbf{G}_1&\mathbf{G}_2\end{bmatrix},\quad
  \mathbf{W}=\begin{bmatrix}\mathbf{Q}&\mathbf{0}\\\mathbf{0}&\boldsymbol{\Sigma}_{\mathbf{v}}\end{bmatrix}, \tag{21.34}
$$

正规方程 $\mathbf{A}\,\delta\mathbf{x}^\star=\mathbf{b}$ 与 [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量正规方程 $\boldsymbol{\Lambda}\hat{\mathbf{x}}=\boldsymbol{\eta}$ *同形*。解出后按各自规则更新——位姿左乘 $\mathbf{T}_{\mathrm{op},k}\leftarrow\exp(\boldsymbol{\epsilon}_k^{\star\wedge})\mathbf{T}_{\mathrm{op},k}$（$\exp$ 在左，与本节 [式 (21.5.2)](#note-steam-barfoot) 声明的左扰动一致）、速度加性 $\boldsymbol{\varpi}_{\mathrm{op},k}\leftarrow\boldsymbol{\varpi}_{\mathrm{op},k}+\boldsymbol{\eta}_k^\star$、路标 $\mathbf{p}_{\mathrm{op},j}\leftarrow\mathbf{p}_{\mathrm{op},j}+\mathbf{D}\boldsymbol{\zeta}_j^\star$——迭代至收敛。*运动先验的可解性意义*：真实轨迹中常出现某位姿*只观测到一个*路标（如螺旋下降时每帧只瞥见一个特征），仅凭这一个观测无法定姿；此时正是 WNOA 运动先验（[式 (21.24)](#eq-steam-error) 的二元因子）把相邻位姿“拉”在常速度轨迹上、补足缺失的约束，才使整个 STEAM 问题可解——这与 [第 2.1.2 节](02_批量最小二乘、递归与因子图.md#sec-est-observability) “先验补足可观测性、消除 gauge 自由度”是同一回事。

<a id="prop-steam-sparse"></a>

> [!NOTE]
> **命题 21.1：STEAM 不破坏 SLAM 的稀疏结构**
>
> 按位姿/速度（块 1）与路标（块 2）分块，[式 (21.34)](#eq-steam-A) 的 $\mathbf{A}$ 仍是*箭头矩阵*，且
>
>
> <a id="eq-steam-arrow"></a>
>
> $$
> \mathbf{A}=\begin{bmatrix}\mathbf{A}_{11}&\mathbf{A}_{12}\\\mathbf{A}_{12}^\top&\mathbf{A}_{22}\end{bmatrix}
>   =\begin{bmatrix}\mathbf{F}^{-\top}\mathbf{Q}^{-1}\mathbf{F}^{-1}+\mathbf{G}_1^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_1&\mathbf{G}_1^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_2\\\mathbf{G}_2^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_1&\mathbf{G}_2^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_2\end{bmatrix}, \tag{21.35}
> $$
>
>
> 其中路标块 $\mathbf{A}_{22}=\mathbf{G}_2^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_2$ *块对角*（各路标互不直接耦合），位姿/速度块 $\mathbf{A}_{11}=\underbrace{\mathbf{F}^{-\top}\mathbf{Q}^{-1}\mathbf{F}^{-1}}_{\text{先验，块三对角}}+\underbrace{\mathbf{G}_1^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_1}_{\text{观测}}$ *块三对角*。

> [!NOTE]
> **证明**
>
> $\mathbf{A}_{12},\mathbf{A}_{22}$ 的形式与离散 SLAM（[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 BA 箭头矩阵）逐字相同：路标只被各自的观测因子触及，故 $\mathbf{A}_{22}$ 块对角、$\mathbf{A}_{12}$ 稀疏。$\mathbf{A}_{11}$ 的先验项 $\mathbf{F}^{-\top}\mathbf{Q}^{-1}\mathbf{F}^{-1}$ 由 [式 (21.30)](#eq-steam-Finv) 的块下双对角 $\mathbf{F}^{-1}$ 与块对角 $\mathbf{Q}^{-1}$ 相乘，结果块三对角（块下双对角阵的“$\mathbf{B}^\top\mathbf{B}$”型乘积只在主对角与相邻对角非零）；观测项 $\mathbf{G}_1^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{G}_1$ 块对角（每个观测只连一个位姿）。二者之和仍块三对角。[式 (21.32)](#eq-steam-G) 末尾的零块不引入新耦合，故结构与离散 SLAM 一致。

> [!TIP]
> **洞见：因此 STEAM 求解与离散 SLAM 同样高效**
>
> [命题 21.1](#prop-steam-sparse) 是 STEAM 实用性的关键：连续时间先验*没有*让矩阵变稠密。于是 [第 2 章](02_批量最小二乘、递归与因子图.md)／[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的整套稀疏武器照搬——若路标多，先 Schur 消元路标块 $\mathbf{A}_{22}$（块对角，逆廉价）得位姿/速度上的约简系统；若位姿/速度多，则直接对块三对角的 $\mathbf{A}_{11}$ 做稀疏 Cholesky（此时优于 Schur，因无需构造稠密的 $\mathbf{A}_{11}^{-1}$）。把稀疏 GP 先验嵌入 iSAM 的增量框架（[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 的 Bayes 树）也已实现 [Anderson et al., 2015]。概括：*STEAM 把“连续时间查询”的能力加到了离散 SLAM 上，而渐近复杂度不变*。这也正兑现了 [第 21.3 节](#sec-gpsde-kfrts) 的承诺——批量 GP 回归之所以能 $O(n)$ 地解，就因为它的信息阵稀疏。

<a id="sec-est-steam-query"></a>
### 任意时刻查询：GP 插值与外推
连续时间方法相对离散方法的核心优势在此：解完测量时刻的状态后，可查询*任意*时刻 $\tau$ 的位姿、速度及协方差，单次查询 $O(1)$。

**均值插值（$t_k\le\tau<t_{k+1}$）。** 因状态马尔可夫，查询 $\tau$ *只需*两端 $t_k,t_{k+1}$。GP 后验插值（向量空间通式，[第 21.4 节](#sec-gpsde-vecspace)）给出局部状态

<a id="eq-steam-interp"></a>

$$
\hat{\boldsymbol{\gamma}}_k(\tau)=\boldsymbol{\Lambda}(\tau)\,\hat{\boldsymbol{\gamma}}_k(t_k)+\boldsymbol{\Psi}(\tau)\,\hat{\boldsymbol{\gamma}}_k(t_{k+1}), \tag{21.36}
$$

其中插值权由先验的 $\boldsymbol{\Phi},\mathbf{Q}$ 组成（$\mathbf{Q}_\tau=\mathbf{Q}(\tau-t_k)$、$\mathbf{Q}_{k+1}=\mathbf{Q}(t_{k+1}-t_k)$）：

<a id="eq-steam-LambdaPsi"></a>

$$
\boldsymbol{\Lambda}(\tau)=\boldsymbol{\Phi}(\tau,t_k)-\mathbf{Q}_\tau\,\boldsymbol{\Phi}(t_{k+1},\tau)^\top\mathbf{Q}_{k+1}^{-1}\boldsymbol{\Phi}(t_{k+1},t_k),\qquad
  \boldsymbol{\Psi}(\tau)=\mathbf{Q}_\tau\,\boldsymbol{\Phi}(t_{k+1},\tau)^\top\mathbf{Q}_{k+1}^{-1}. \tag{21.37}
$$

把局部量按 [式 (21.18)](#eq-steam-local) 换回全局位姿（$\boldsymbol{\Lambda}=[\boldsymbol{\Lambda}_1;\boldsymbol{\Lambda}_2]$、$\boldsymbol{\Psi}=[\boldsymbol{\Psi}_1;\boldsymbol{\Psi}_2]$ 按位姿/速度分块）：

<a id="eq-steam-Tquery"></a>

$$
\hat{\mathbf{T}}(\tau)=\exp\!\Big(\big(\boldsymbol{\Lambda}_1(\tau)\hat{\boldsymbol{\gamma}}_k(t_k)+\boldsymbol{\Psi}_1(\tau)\hat{\boldsymbol{\gamma}}_k(t_{k+1})\big)^\wedge\Big)\hat{\mathbf{T}}_k, \tag{21.38}
$$

速度 $\hat{\boldsymbol{\varpi}}(\tau)$ 由 $\boldsymbol{\varpi}=\boldsymbol{\mathcal{J}}_l(\boldsymbol{\xi})\boldsymbol{\psi}$ 关系恢复（左雅可比，理由同 [式 (21.20)](#eq-steam-lti) 下方那条注）。在常速度（WNOA）先验下，[式 (21.36)](#eq-steam-interp) 恰好退化为*三次 Hermite 多项式插值*（位置三次、速度二次）——这给了“为什么连续时间查询常被实现成三次样条”一个*先验层面*的解释。

**协方差插值。** 均值之外还要查询时刻的不确定度。收敛后正规方程左端 $\mathbf{A}=\hat{\mathbf{P}}^{-1}$ 是全轨迹估计的逆协方差（拉普拉斯近似，[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的收敛后协方差）。查询 $\tau$ 的协方差*只需*两端状态的边缘块

<a id="eq-steam-cov-bracket"></a>

$$
\mathrm{cov}(\delta\mathbf{x}_{k:k+1}^\star)=\begin{bmatrix}\hat{\mathbf{P}}(t_k,t_k)&\hat{\mathbf{P}}(t_k,t_{k+1})\\\hat{\mathbf{P}}(t_{k+1},t_k)&\hat{\mathbf{P}}(t_{k+1},t_{k+1})\end{bmatrix}, \tag{21.39}
$$

它可*利用箭头结构高效抽取*——这正是*选择性稀疏逆*（selected inverse / Takahashi 方程，[第 21.3 节](#sec-gpsde-kfrts) 的 [式 (21.16)](#eq-gpsde-covrec)）的用武之地：只回收 $\hat{\mathbf{P}}=\boldsymbol{\Lambda}^{-1}$ 中*需要的*块，绝不显式求整个稠密逆（[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的“按需回代特定块”即此，连续时间下因要反复查询而尤为关键）。

拿到两端边缘之后，装配分三步。把原本连接 $t_k,t_{k+1}$ 的单个先验因子*替换*为经过 $\tau$ 的两段先验因子（[式 (21.29)](#eq-steam-FE) 取相应时间差），对仅含 $\{t_k,\tau,t_{k+1}\}$ 三状态的小问题装配 $36\times36$ 逆协方差——它由*三部分*相加：(i) 主解给的两端边缘当先验、(ii) 经 $\tau$ 串联的两段新先验因子、(iii) *减去*原来直连 $t_k,t_{k+1}$ 的那个先验因子（它已含在两端边缘内，须扣除以免重复计入）：

<a id="eq-steam-cov-assembly"></a>

$$
\hat{\mathbf{P}}_{\mathrm{interp}}^{-1}=
  \underbrace{\mathbf{M}_1^\top\!\begin{bmatrix}\hat{\mathbf{P}}(t_k,t_k)&\hat{\mathbf{P}}(t_k,t_{k+1})\\\hat{\mathbf{P}}(t_{k+1},t_k)&\hat{\mathbf{P}}(t_{k+1},t_{k+1})\end{bmatrix}^{-1}\!\mathbf{M}_1}_{\text{(i) 两端边缘作先验}}
  +\underbrace{\mathbf{M}_2^\top\!\begin{bmatrix}\mathbf{Q}_{\tau,k}&\mathbf{0}\\\mathbf{0}&\mathbf{Q}_{k+1,\tau}\end{bmatrix}^{-1}\!\mathbf{M}_2}_{\text{(ii) 经 }\tau\text{ 的两段新因子}}
  -\underbrace{\begin{bmatrix}-\mathbf{F}_k^\top\\\mathbf{0}\\\mathbf{E}_{k+1}^\top\end{bmatrix}\!\mathbf{Q}_{k+1}^{-1}\!\begin{bmatrix}-\mathbf{F}_k&\mathbf{0}&\mathbf{E}_{k+1}\end{bmatrix}}_{\text{(iii) 扣除原直连因子}}, \tag{21.40}
$$

其中选择阵 $\mathbf{M}_1=\big[\begin{smallmatrix}\mathbf{I}&\mathbf{0}&\mathbf{0}\\\mathbf{0}&\mathbf{0}&\mathbf{I}\end{smallmatrix}\big]$（按 $t_k,t_{k+1}$ 取块、跳过 $\tau$），两段因子雅可比 $\mathbf{M}_2=\big[\begin{smallmatrix}-\mathbf{F}_{\tau,k}&\mathbf{E}_{\tau,k}&\mathbf{0}\\\mathbf{0}&-\mathbf{F}_{k+1,\tau}&\mathbf{E}_{k+1,\tau}\end{smallmatrix}\big]$（$\mathbf{F}_{\tau,k},\mathbf{E}_{\tau,k}$ 同 [式 (21.29)](#eq-steam-FE) 取时间 $\tau,k$，$\mathbf{Q}_{\tau,k}=\mathbf{Q}(\tau-t_k),\ \mathbf{Q}_{k+1,\tau}=\mathbf{Q}(t_{k+1}-\tau)$）。由于均值已在上一段插得，这里只需装好这一次高斯牛顿的左端逆协方差（拉普拉斯近似），无须再迭代。再对 $t_k,t_{k+1}$ 两块做*边缘化*（信息形式舒尔补，[式 (1.15)](01_状态估计作为概率推断.md#eq-info-marginal)），剩 $\tau$ 块即所求：

<a id="eq-steam-cov-interp"></a>

$$
\hat{\mathbf{P}}(\tau,\tau)^{-1}
  =\mathbf{E}_{\tau,k}^\top\mathbf{Q}_{\tau,k}^{-1}\mathbf{E}_{\tau,k}+\mathbf{F}_{k+1,\tau}^\top\mathbf{Q}_{k+1,\tau}^{-1}\mathbf{F}_{k+1,\tau}
  -\mathbf{U}^\top\boldsymbol{\Xi}^{-1}\mathbf{U}, \tag{21.41}
$$

其中 $\tau$ 与两端的耦合块 $\mathbf{U}=\big[\begin{smallmatrix}\mathbf{F}_{\tau,k}^\top\mathbf{Q}_{\tau,k}^{-1}\mathbf{E}_{\tau,k}\\\mathbf{E}_{k+1,\tau}^\top\mathbf{Q}_{k+1,\tau}^{-1}\mathbf{F}_{k+1,\tau}\end{smallmatrix}\big]$，被边缘化的 $24\times24$ 两端块 $\boldsymbol{\Xi}$ 是 [式 (21.40)](#eq-steam-cov-assembly) 中 $\{t_k,t_{k+1}\}$ 的主子块（即两端边缘逆、两段新因子的对角贡献 $\mathrm{diag}(\mathbf{F}_{\tau,k}^\top\mathbf{Q}_{\tau,k}^{-1}\mathbf{F}_{\tau,k},\ \mathbf{E}_{k+1,\tau}^\top\mathbf{Q}_{k+1,\tau}^{-1}\mathbf{E}_{k+1,\tau})$、以及扣除项三者之和）。求逆 $\hat{\mathbf{P}}(\tau,\tau)=(\,\cdots)^{-1}$ 即得查询时刻协方差，单次 $O(1)$。[式 (21.41)](#eq-steam-cov-interp) 与已全式给出的*外推*协方差 [式 (21.43)](#eq-steam-extrap-cov) 现在深度对称——插值是“两端夹 $\tau$”、外推是“单端悬臂 $\tau$”，同一套“先验因子装配 $+$ 边缘化”机理。

**外推（预测未来态，$\tau>t_K$）。** 比插值更简单：以最后一态“悬臂”外推。均值直接用常速度先验

<a id="eq-steam-extrap"></a>

$$
\hat{\mathbf{T}}(\tau)=\exp\!\big((\tau-t_K)\,\hat{\boldsymbol{\varpi}}(t_K)^\wedge\big)\hat{\mathbf{T}}(t_K),\qquad
  \hat{\boldsymbol{\varpi}}(\tau)=\hat{\boldsymbol{\varpi}}(t_K). \tag{21.42}
$$

协方差用仅含 $\{t_K,\tau\}$ 的两状态小问题，边缘化 $t_K$、再用 SMW（[引理 1.1](01_状态估计作为概率推断.md#lem-smw)）化简，得

<a id="eq-steam-extrap-cov"></a>

$$
\hat{\mathbf{P}}(\tau,\tau)=\mathbf{E}_{\tau,K}^{-1}\big(\mathbf{F}_{\tau,K}\,\hat{\mathbf{P}}(t_K,t_K)\,\mathbf{F}_{\tau,K}^\top+\mathbf{Q}_{\tau,K}\big)\mathbf{E}_{\tau,K}^{-\top}, \tag{21.43}
$$

$\mathbf{F}_{\tau,K},\mathbf{E}_{\tau,K}$ 同 [式 (21.29)](#eq-steam-FE)（时间取 $\tau,K$）、$\mathbf{Q}_{\tau,K}=\mathbf{Q}(\tau-t_K)$。[式 (21.43)](#eq-steam-extrap-cov) 形如卡尔曼滤波的协方差*预测步* $\check{\boldsymbol{\Sigma}}=\mathbf{F}\hat{\boldsymbol{\Sigma}}\mathbf{F}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$（[定理 2.3](02_批量最小二乘、递归与因子图.md#thm-kf-from-map)），但适配到 $\mathrm{SE}(3)\times\mathbb{R}^6$ 状态——连续时间外推与滤波预测在此漂亮地打通，正是 [第 21.3 节](#sec-gpsde-kfrts) 那句“同一对象、三种表示”的又一例证。

> [!TIP]
> **洞见：三套时间戳可解耦：测量时刻 $\ne$ 估计时刻 $\ne$ 查询时刻**
>
> 既然能插值，主解里的状态数就*不必*等于测量数。可让三套时间戳各司其职：(i) *测量*时刻（数据到来，通常很多）、(ii) *估计*时刻（主 MAP 实际求解的状态，可少）、(iii) *查询*时刻（事后要取的位姿，可任意多）。测量时刻的因子通过插值“挂”到相邻估计状态上，从而*大幅压缩主解规模*。这正是连续时间方法应对高频/异步传感器的威力之源，也与 [《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md) 里“用连续轨迹融合 IMU 与相机”一脉相承。

> [!CAUTION]
> **陷阱：把约束式插值误当成 GP 先验插值**
>
> **错误想法**：“连续时间无非就是在两关键帧之间插个值，跟 [《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md) 将用到的‘强制匀速’几何插值一回事。”**现象**：把先验当成*硬约束*（强制段内恒定广义速度），于是先验既不可调权重、也无协方差可言，查询协方差无从谈起。**根本原因**：二者范式不同。约束式插值*规定*轨迹形状（一条确定曲线）；STEAM 的 GP 先验*定义一整个轨迹分布*，用代价项*鼓励*（而非强制）解贴近常速度，并与观测*权衡*——故先验有 PSD $\mathbf{Q}_C$ 可调、查询有协方差可算。**正确做法**：把运动先验当*带权重的因子*（[式 (21.24)](#eq-steam-error) 的 $\mathbf{Q}_k^{-1}$ 即权），PSD 小则先验强（轨迹更平滑、更不信观测），PSD 大则先验弱。**自检**：你的“插值”能不能输出协方差？能，才是 GP 先验插值。

> [!TIP]
> **洞见：同一框架的高阶与跨域推广**
>
> 本节用 WNOA（白噪声加速度）推导了机理，但这*不是*唯一选择，框架可直接换更高阶或物理化的 SDE——这正是 [第 21.2 节](#sec-gpsde-cov2sde) 说“换先验只换 $\mathbf{F},\mathbf{L}$、拼装积木”的落地。**(1) WNOJ（白噪声加加速度，white-noise-on-jerk）** [Tang et al., 2019]：把白噪声注入*三阶*导（$\dddot{\boldsymbol{\xi}}=\mathbf{w}$），先验鼓励*常加速度*，状态扩为 $[\boldsymbol{\xi};\boldsymbol{\psi};\dot{\boldsymbol{\psi}}]$、$\mathbf{A}$ 带宽加一，仍块带状、仍 $O(K)$。**注意**：WNOA 因 $\mathbf{A}^2=\mathbf{0}$ 幂零才可手算出 [式 (21.22)](#eq-steam-Phi-Q) 的闭式 $\boldsymbol{\Phi},\mathbf{Q}$；WNOJ 把链再接长一节，$\mathbf{A}$ 成了三阶的严格上移块阵，满足 $\mathbf{A}^3=\mathbf{0}$，*仍然幂零*——只是级数多留一项、手算更繁，闭式依旧存在。真正丢掉幂零性的是带回复项的 Singer 模型（$\mathbf{A}$ 的对角块非零），此时 $\boldsymbol{\Phi},\mathbf{Q}$ 应由 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的精确离散化统一机械算出。**(2) Singer 模型** [Wong et al., 2020]：在加速度上加一阶马尔可夫衰减（介于常速度与常加速度之间，可由数据拟合衰减时间常数），更贴合真实运动谱——它只在最高阶带回复项，位姿与速度仍是其积分，所以是一个整体含积分器的*非平稳*先验：不再幂零，也没有稳态，这一点与 [例 21.2](#ex-gpsde-matern32) 的平稳 Matérn 不同。**(3) 连续体机器人** [Lilge et al., 2022]：把“时间”换成“弧长”，本节几乎原样搬到连续体机器人的状态估计——其简化的 Cosserat 杆先验与 WNOA 轨迹先验在数学上高度相似。这些都印证了连续时间 GP 框架的统一性：换 SDE 只换 $\mathbf{A},\mathbf{L},\boldsymbol{\Phi},\mathbf{Q}$，整套稀疏求解与查询机理不变。

> [!WARNING]
> **练习**
>
> 1.  （推导）验证 [式 (21.22)](#eq-steam-Phi-Q)：由 $\mathbf{A}^2=\mathbf{0}$ 证 $\boldsymbol{\Phi}(t,s)=\mathbf{I}+\mathbf{A}(t-s)$，并对 $\mathbf{Q}(\Delta t)$ 的积分逐块算出 $\tfrac13\Delta t^3,\tfrac12\Delta t^2,\Delta t$ 三个系数。
>
> 2.  （概念）解释 [式 (21.24)](#eq-steam-error) 第二行为何要乘 $\boldsymbol{\mathcal{J}}_l^{-1}$：从左复合 [式 (21.18)](#eq-steam-local) 出发导出 $\boldsymbol{\psi}=\boldsymbol{\mathcal{J}}_l^{-1}\boldsymbol{\varpi}$，说明局部坐标率与世界系广义速度之别；再用 [式 (21.25)](#eq-steam-lr-convert) 说明换成机体系速度时为什么会多出一个 $\mathrm{Ad}(\mathbf{T}_{k-1})$。
>
> 3.  由 [命题 21.1](#prop-steam-sparse) 说明：当路标数 $\gg$ 位姿数时为何 Schur 消元路标更优；当位姿/速度数 $\gg$ 路标数时为何反而该直接对 $\mathbf{A}_{11}$ 做稀疏 Cholesky（提示：$\mathbf{A}_{11}^{-1}$ 稠密、$\mathbf{A}_{22}$ 块对角）。
>
> 4.  （连接 [第 21.2 节](#sec-gpsde-cov2sde)）证明常速度（WNOA）先验下 [式 (21.36)](#eq-steam-interp) 退化为三次 Hermite 插值：取 $\boldsymbol{\Phi},\mathbf{Q}$ 的标量化形式，验证位置关于 $\tau$ 是三次、速度是二次；并说明这与 Matérn$(\nu=3/2)$ 一次可微的光滑类是否一致。
>
> 5.  （跨章综合）把 [式 (21.43)](#eq-steam-extrap-cov) 与 [定理 2.3](02_批量最小二乘、递归与因子图.md#thm-kf-from-map) 的协方差预测 $\check{\boldsymbol{\Sigma}}=\mathbf{F}\hat{\boldsymbol{\Sigma}}\mathbf{F}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$ 对照，指出 $\mathbf{E}_{\tau,K},\mathbf{F}_{\tau,K},\mathbf{Q}_{\tau,K}$ 各自对应卡尔曼滤波里的什么量。
>
> 6.  （概念，连接 [第 21.3 节](#sec-gpsde-kfrts)）为什么连续时间下“查询协方差”离不开*选择性稀疏逆*（Takahashi，[式 (21.16)](#eq-gpsde-covrec)）？若每次查询都显式求 $\boldsymbol{\Lambda}^{-1}$ 全阵，复杂度会怎样退化？

<a id="sec-est-steam-spline"></a>
### 另一条路：参数样条与 GP 的取舍
本节开头说连续时间有*两条*路；上面把 GP（非参数）一支讲到了底。这里补全*参数*一支——样条，并点明二者的本质区别。两者都把轨迹写成连续函数、都用局部支撑换稀疏，差别只在“正则从哪来”。

**参数样条：位姿 $=$ 已知基函数的加权和。** 把轨迹写成有限个*控制点* $\mathbf{c}_k$ 与*已知*时间基函数 $\psi_k(t)$ 的加权和 [carlone2026handbook, 2026]（向量空间先讲，李群版见下）

<a id="eq-steam-spline-basis"></a>

$$
\mathbf{p}(t)=\sum_{k=1}^{K}\psi_k(t)\,\mathbf{c}_k,\qquad
  \dot{\mathbf{p}}(t)=\sum_{k=1}^{K}\dot{\psi}_k(t)\,\mathbf{c}_k . \tag{21.44}
$$

待估的不再是“每个时刻的状态”，而是这*一组系数*。基函数取 B 样条等*局部支撑*函数：在某时刻 $t$ 只有少数几个 $\psi_k(t)\ne0$，于是一条观测 $\mathbf{z}_i=h_i(\mathbf{p}(t_i),\boldsymbol{\ell})+\mathbf{n}_i$ 只触及那几个邻近控制点（再加它看到的路标），化为一个*小定义域因子*——因子图照样稀疏。速度、加速度由*对基函数求导* [式 (21.44)](#eq-steam-spline-basis) 直接得到，故依赖速度的传感器（如 IMU）也能用同一组系数表达。线性化、白化、稀疏分解与离散 SLAM*逐字相同*，只是变量从“位姿”换成“系数”。

**累积形式与李群样条。** 直接用 [式 (21.44)](#eq-steam-spline-basis) 把李群元素“加权求和”没有意义（$\mathrm{SE}(3)$ 不是向量空间）。出路是*累积*（cumulative）形式：先锚在首控制点，再叠加相邻控制点之*差*

<a id="eq-steam-spline-cumul"></a>

$$
\mathbf{p}(t)=\psi_1^c(t)\,\mathbf{c}_1+\sum_{k=2}^{K}\psi_k^c(t)\,(\mathbf{c}_k-\mathbf{c}_{k-1}),
  \qquad \psi_k^c(t)=\sum_{\ell=k}^{K}\psi_\ell(t), \tag{21.45}
$$

其中累积基 $\psi_k^c$ 是普通基的*尾和*。把“求和”换成李群乘法、把“差”换成*相对位姿* $\mathbf{T}_k\mathbf{T}_{k-1}^{-1}$、用 $\exp/\ln$ 进出代数，即得 $\mathrm{SE}(3)$ 上的累积样条。以一阶（线性）样条为例，当 $\tau\in[t_{k-1},t_k)$、记归一时间 $\alpha=\tfrac{\tau-t_{k-1}}{t_k-t_{k-1}}\in[0,1)$、$\psi_k^c(\tau)=\alpha$：

<a id="eq-steam-spline-lie"></a>

$$
\mathbf{T}(\tau)=\exp\!\Big(\big(\alpha\,\ln(\mathbf{T}_k\mathbf{T}_{k-1}^{-1})^\vee\big)^{\wedge}\Big)\,\mathbf{T}_{k-1}
  =\big(\mathbf{T}_k\mathbf{T}_{k-1}^{-1}\big)^{\alpha}\,\mathbf{T}_{k-1}, \tag{21.46}
$$

即“沿相对位姿走比例 $\alpha$”。高阶样条只是激活更多控制点、累积基更光滑，结构不变。

> [!NOTE]
> **注：扰动取在哪一侧（照录换算声明）**
>
> [式 (21.46)](#eq-steam-spline-lie) 把插值增量*左乘*在 $\mathbf{T}_{k-1}$ 上；同一条插值也可写成右乘形式 $\mathbf{T}(\tau)=\mathbf{T}_{k-1}\,\mathrm{Exp}(\alpha\,\boldsymbol{\psi}_{k-1,k})$，$\boldsymbol{\psi}_{k-1,k}=\ln(\mathbf{T}_{k-1}^{-1}\mathbf{T}_k)^\vee$（两式只差一次共轭，数值相同）。部分文献（含 Handbook [carlone2026handbook, 2026]、Barfoot [Barfoot, 2024]）取*左*扰动，雅可比用左乘形式的 $\ln(\mathbf{T}_k\mathbf{T}_{k-1}^{-1})^\vee$ 配左雅可比；本书统一*右*扰动主线（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)），就要换成右乘形式的 $\boldsymbol{\psi}_{k-1,k}$ 配右雅可比。两种写法经伴随 $\boldsymbol{\mathcal{T}}=\mathrm{Ad}(\mathbf{T})$ 精确互换，但这一步换算不能省：把左扰动的式子直接配上右扰动，得到的雅可比是错的。沿用本书右扰动 $\mathbf{T}_k=\mathbf{T}_{\mathrm{op},k}\,\mathrm{Exp}(\boldsymbol{\epsilon}_k)$ 时，把控制点扰动 $\boldsymbol{\epsilon}_{k-1},\boldsymbol{\epsilon}_k$ 传到插值位姿扰动 $\boldsymbol{\epsilon}(\tau)$（$\mathbf{T}(\tau)=\mathbf{T}_{\mathrm{op}}(\tau)\,\mathrm{Exp}(\boldsymbol{\epsilon}(\tau))$）的一阶关系为
>
>
> <a id="eq-steam-spline-jac"></a>
>
> $$
> \boldsymbol{\epsilon}(\tau)\approx\big(\mathbf{I}-\boldsymbol{\mathcal{A}}(\alpha)\big)\boldsymbol{\epsilon}_{k-1}+\boldsymbol{\mathcal{A}}(\alpha)\,\boldsymbol{\epsilon}_k,
>   \qquad \boldsymbol{\mathcal{A}}(\alpha)=\alpha\,\boldsymbol{\mathcal{J}}_r\!\big(\alpha\,\boldsymbol{\psi}_{k-1,k}\big)\,\boldsymbol{\mathcal{J}}_r\!\big(\boldsymbol{\psi}_{k-1,k}\big)^{-1}, \tag{21.47}
> $$
>
>
> 其中 $\boldsymbol{\psi}_{k-1,k}=\ln(\mathbf{T}_{\mathrm{op},k-1}^{-1}\mathbf{T}_{\mathrm{op},k})^\vee$、$\boldsymbol{\mathcal{J}}_r$ 为 $\mathrm{SE}(3)$ 的右雅可比（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。把 [式 (21.47)](#eq-steam-spline-jac) 代进观测残差的链式法则，就得到样条因子对两端控制点的雅可比——与 STEAM 把误差线性化到相邻状态（[式 (21.28)](#eq-steam-lin)）的做法同构。

> [!TIP]
> **洞见：样条 vs GP：差别落在"正则项从哪来、带不带不确定度"**
>
> [式 (21.46)](#eq-steam-spline-lie) 与 GP 在常速度先验下的查询式 [式 (21.36)](#eq-steam-interp)/[式 (21.38)](#eq-steam-Tquery) 都把查询时刻的位姿写成两端状态的局部组合，但组合方式不同：一阶样条只用两端位姿，是位姿的李群*线性*插值；WNOA 下的 GP 查询同时用两端的位姿与速度，是*三次* Hermite 插值（[第 21.5.4 节](#sec-est-steam-query)），只有两端速度恰与相对位姿一致时二者才重合。更要紧的区别不在插值，而在*解出控制点的目标里有什么*：
>
> - **样条**：控制点只被*观测*约束。光滑性来自基函数的选择（阶数、节点密度）。控制点太多易*过拟合*、太少则*过平滑*，且常需额外加一个正则项 $\|\mathbf{c}\|^2$ 压描述长度 [carlone2026handbook, 2026]。
>
> - **GP（STEAM）**：除观测外，相邻估计时刻间还有一族*运动先验因子*（[式 (21.24)](#eq-steam-error)，权重为 $\mathbf{Q}_k^{-1}$）。这族因子*就是*正则项，由 SDE（如 WNOA）自动给出、可调 PSD，并*附带协方差*——故 GP 能算查询不确定度而纯样条不能（[第 21.5.4 节](#sec-est-steam-query) 的协方差插值无对应物）。
>
> 概括：*GP $=$ 样条 $+$ 一族自洽的运动先验因子* [carlone2026handbook, 2026]。这解释了本书为何以 GP 为主线（运动先验与观测在同一 MAP 里权衡、查询有协方差）；而 [式 (21.47)](#eq-steam-spline-jac) 表明，若已用样条，也可借同样的“控制点插值”把多个测量时刻*挂*到少数控制点上，与 GP 用插值减少估计时刻（inducing points，[第 21.5.4 节](#sec-est-steam-query) 的三套时间戳）异曲同工。需要说明的是，二者并非互斥——给样条补上运动先验因子，也能获得类似的正则 [carlone2026handbook, 2026]。这一点还可以说得更强：把样条的正则项取成"对某阶导数的平方积分"（即所谓*光滑样条*，smoothing spline），它的解与某个特定核下的 GP 后验均值*完全一致*——这是统计学里一条经典结论，正则化强度对应先验的功率谱密度。所以"有没有运动先验因子"不是两条路线不可逾越的分界，而是*默认*配置的差别：GP 把先验显式写成因子、连带给出协方差；样条通常只给一条曲线，除非另行构造后验分布。真正稳定的差别是后一条——**能不能报出查询时刻的不确定度**。

<a id="sec-gpsde-converge"></a>
## 本质收敛：一个对象，三种表示
回到本章开篇的三个“为什么”，现在可以一并结清了。

- *WNOA 先验是随手取的吗？*不是。[第 21.2 节](#sec-gpsde-cov2sde) 认出它与 Matérn 核同出一族——是 Matérn$(\nu=3/2)$ 伴随型在 $\ell\to\infty$、扩散强度 $q$ 不变下的非平稳极限（[21.2](#note-gpsde-wnoa)），一个有来历、有明确光滑类的先验。

- *稠密 $O(n^3)$ 的 GP 回归，凭什么滤波器能 $O(n)$ 地解？*因为核由 SDE 生成、SDE 的解马尔可夫，稠密协方差的*逆*是块三对角的（[第 21.5.1 节](#sec-est-steam-prior) 的洞见）；批量与递归算的是同一后验（[定理 21.1](#thm-gpsde-kfrts)），滤波器一直在稀疏的信息侧工作。

- *查询插值为什么自带协方差？*因为 GP 先验*定义一整个轨迹分布*而非一条确定曲线，查询时刻的不确定度就是这个分布的边缘（[第 21.5.4 节](#sec-est-steam-query)），用选择性稀疏逆 $O(1)$ 抽取；纯样条只规定曲线形状，没有分布可言（[第 21.5.5 节](#sec-est-steam-spline)）。

三个答案共指一件事：高斯过程回归、线性 SDE、卡尔曼滤波 $+$ RTS 平滑，是同一个对象的三种表示。[表 21.1](#tab-gpsde-three) 把它们并排。

<a id="tab-gpsde-three"></a>

*表 21.1：连续时间轨迹估计的三种等价表示（本章题眼）*

|  | **GP 回归** | **线性 SDE** | **KF $+$ RTS** |
|:---|:---|:---|:---|
| 视角 | 批量 / 核 | 连续时间 / 生成 | 递归 / 序贯 |
| 先验载体 | 协方差核 $C(t,t')$ | $\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$ | 转移 $(\boldsymbol{\Phi}_k,\mathbf{Q}_k)$ |
| 求解对象 | 稠密 $\mathbf{C}_{\mathrm{oo}}+\sigma^2\mathbf{I}$ | 谱密度有理 $\Rightarrow$ 存在等价 SDE | 块三对角信息阵 |
| 复杂度 | $O(n^3)$ | —（生成模型） | $O(n)$ |
| 连接 | [式 (21.3)](#eq-gpsde-batch) | [式 (21.7)](#eq-gpsde-lti)、[式 (21.9)](#eq-gpsde-companion) | [定理 21.1](#thm-gpsde-kfrts) |

> [!TIP]
> **洞见：这是“批量 $=$ 递归”在连续时间的完全体**
>
> [第 2 章](02_批量最小二乘、递归与因子图.md) 证过一次“批量 $=$ 递归 $=$ 平滑前向段”：离散状态链的稀疏 Cholesky 就是 RTS 平滑的两遍扫描，前向段截断即卡尔曼滤波。本章把这条结构*原封搬到连续时间*——离散时刻换成连续轨迹 $\mathbf{x}(t)$、离散运动模型换成线性 SDE、离散信息阵换成 GP 逆核，而“批量的稠密解 $=$ 递归的稀疏扫描”一字未变。多出来的只有两样：一是核／SDE 这层新表示（让先验可以按谱密度设计、按 Matérn 光滑类挑选），二是*连续查询*的能力（任意时刻 $O(1)$ 插值、且带协方差）。STEAM 则是这一切落在 $\mathrm{SE}(3)$ 上的工程完全体：把 GP 定义在局部李代数坐标、随机积分恢复闭式，其余照搬。至此，从 [第 18 章](18_连续时间随机过程最小工具箱.md) 的白噪声、到 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的离散化、到 [第 20 章](20_连续时间贝叶斯滤波：FPK、Kalman-Bucy与视角倒转.md) 的连续时间滤波，四章合龙——连续时间不再是离散时间的补丁，而是它的母体。

\*小结：本章的能力增量。 读完本章，读者手里多了三样能力。其一，能在“核 $\leftrightarrow$ SDE $\leftrightarrow$ KF/RTS”三种表示间自由换乘：给一个平稳核，会判断它有没有等价 SDE（看谱密度是否有理）、会为 Matérn 半整数核写出伴随型、会用滤波器把批量 $O(n^3)$ 降成 $O(n)$。其二，理解了 STEAM 的每一步都不是配方而是这套等价性的推论——WNOA 先验的身份、块三对角的来源、$O(1)$ 查询协方差的合法性，都有了根据。其三，掌握了连续时间轨迹估计的完整工程落地：局部 GP 缝合、运动先验因子、批量 MAP、任意时刻插值/外推、以及样条这条替代路的取舍。这些能力将在传感器融合章（[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md) 的 IMU$+$相机连续轨迹、激光雷达连续时间去畸变）直接兑现。

\*本章知识与主要公式来源。 连续时间轨迹估计的工程配方（局部 GP、运动先验因子、STEAM 批量 MAP、插值/外推）主要来自 Barfoot《State Estimation for Robotics》第 11 章 [Barfoot, 2024] 及 Anderson–Barfoot 的 STEAM 原始工作 [Anderson et al., 2015; Barfoot et al., 2014]；高斯过程回归、协方差核与线性 SDE 的等价性、Matérn 伴随型、以及“批量 GP 回归 $=$ 卡尔曼滤波 $+$ RTS 平滑”的复杂度等价，主要来自 Särkkä–Solin《Applied Stochastic Differential Equations》第 12 章 [S, 2019] 与 Rasmussen–Williams《Gaussian Processes for Machine Learning》 [Rasmussen et al., 2006]；样条与 GP 两条路的并列取舍来自 SLAM Handbook 第 2 章 [carlone2026handbook, 2026]。WNOJ/Singer 等高阶先验见 [Tang et al., 2019; Wong et al., 2020]，连续体机器人的弧长版见 [Lilge et al., 2022]。
