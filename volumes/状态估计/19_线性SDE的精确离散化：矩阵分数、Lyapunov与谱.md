<a id="ch-sde-disc"></a>
# 第 19 章　线性 SDE 的精确离散化：矩阵分数、Lyapunov 与谱

> 所属卷：[《状态估计》](README.md) · 连续时间估计

上一章把连续时间的随机过程搭了起来：一条线性随机微分方程（SDE）$\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$ 的解是一个高斯过程，它的均值和协方差各自满足一条矩微分方程（[第 18 章](18_连续时间随机过程最小工具箱.md)）。那是一幅*连续*的图景：时间是实数轴，状态在每个瞬间都有定义。可机器人上真正在跑的估计器——卡尔曼滤波（[第 3 章](03_卡尔曼滤波与RTS平滑.md)）、因子图批量优化（[第 2 章](02_批量最小二乘、递归与因子图.md)）、连续时间轨迹估计 STEAM（[第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md)）——无一例外地工作在*离散*时刻：传感器每隔 $\Delta t$ 采一次，状态被组织成 $\mathbf{x}_0,\mathbf{x}_1,\dots$ 一串。要把一条连续的 SDE 运动先验*纳入*这些离散求解器，就必须先回答一个具体的问题：把这条 SDE 在采样步长 $\Delta t$ 上精确采样，得到的离散系统长什么样？

答案的形状是确定的。线性 SDE 的转移密度是高斯的，所以采样后的离散系统一定是线性高斯的

<a id="eq-sdedisc-disc"></a>

$$
\mathbf{x}_{k+1}=\boldsymbol{\Phi}\,\mathbf{x}_k+\mathbf{q}_k,\qquad \mathbf{q}_k\sim\mathcal{N}(\mathbf{0},\,\mathbf{Q}_k), \tag{19.1}
$$

只剩两块东西要算：*状态转移矩阵* $\boldsymbol{\Phi}$ 和*离散过程噪声协方差* $\mathbf{Q}_k$。第一块好办——它就是一次矩阵指数，$\boldsymbol{\Phi}=\exp(\mathbf{F}\Delta t)$，成熟稳定的数值算法（scaling-and-squaring）随手可得。真正难办的是第二块：$\mathbf{Q}_k$ 是一个被 $\exp(\mathbf{F}s)$ 与其转置夹起来的*矩阵积分*，一般没有简单闭式。我们在 STEAM 的白噪声加速度（WNOA）先验里之所以能*手算*出闭式的 $\boldsymbol{\Phi},\mathbf{Q}_k$（[式 (21.22)](21_高斯过程回归、线性SDE与STEAM三线合一.md#eq-steam-Phi-Q)），全靠那里的系统矩阵恰好*幂零*（$\mathbf{F}^2=\mathbf{0}$，矩阵指数级数只剩两项）。可幂零是运气，不是常态：白噪声加加速度（WNOJ）的系统矩阵仍幂零（$\mathbf{F}^3=\mathbf{0}$），闭式还在，只是更繁；换成 Singer 模型、或后面 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 要用的 Matérn 先验，系统矩阵就不再幂零，那个积分也不再是多项式，手算闭式繁琐到不实用。

于是本章的任务很清楚：给出计算 $(\boldsymbol{\Phi},\mathbf{Q}_k)$ 的*通用*办法——不依赖幂零这种巧合，对任意线性 SDE 都能算。我们会给出三条路径，加上已经学过的第四条（Van Loan 单指数法，[《前言与记号约定》定理 A.4](../前言与记号约定/04_矩阵求导附录.md#thm-matderiv-vanloan)）。四条路殊途同归，求的是*同一个* $(\boldsymbol{\Phi},\mathbf{Q}_k)$；它们的分别不在结果，而在*代价*与*适用场景*。写完四条，本章末尾会收成一张“何时用哪条”的对照表——这正是工程里最缺的那一格判断。

> [!WARNING]
> **练习：前置自测**
>
> 开始之前先试答。若卡住，前三题指向 [第 18 章](18_连续时间随机过程最小工具箱.md)、后两题正是本章要解决的。
>
> 1.  线性 SDE $\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$ 的解为什么是高斯过程？它的协方差 $\mathbf{P}(t)$ 满足哪条微分方程？
>
> 2.  对 WNOA 先验（$\mathbf{F}=\big[\begin{smallmatrix}\mathbf{0}&\mathbf{I}\\\mathbf{0}&\mathbf{0}\end{smallmatrix}\big]$），为什么 $\boldsymbol{\Phi}=\exp(\mathbf{F}\Delta t)$ 只有两项？把 $\mathbf{F}$ 换成*非*幂零的矩阵，这个手算还成立吗？
>
> 3.  一个矩阵指数 $\exp(\mathbf{M}\Delta t)$，当 $\mathbf{M}$ 是分块上三角时，它的对角块和右上块分别由什么决定？
>
> 4.  如果你*只*想知道这个过程跑了很久以后的稳态不确定度、而不关心暂态，还需要算那个随 $\Delta t$ 变的积分吗？
>
> 5.  若手上拿到的不是 SDE、而是过程的*协方差函数* $\mathbf{C}(\tau)$（或它的功率谱），能不能反过来定出离散的 $(\boldsymbol{\Phi},\mathbf{Q}_k)$？

## 本章目标

学完本章，你应当能够：

1.  **说清**离散等价 [式 (19.1)](#eq-sdedisc-disc) 中 $\boldsymbol{\Phi}$ 易算、$\mathbf{Q}_k$ 难算的根源，以及为什么 WNOA 的手算是幂零带来的特例、不可推广；

2.  **用矩阵分数分解**把 $\mathbf{Q}_k$ 的矩阵积分化为一次增广矩阵指数，并说明它为何是*最通用*的一条——时变 $\mathbf{F}(t),\mathbf{L}(t)$ 与带常数输入项都能统一处理，而 LTI 特例恰是已学的 Van Loan 法；

3.  **解代数 Lyapunov 方程**求稳态协方差 $\mathbf{P}_\infty$，并由此用 $\mathbf{Q}_k=\mathbf{P}_\infty-\boldsymbol{\Phi}\mathbf{P}_\infty\boldsymbol{\Phi}^\top$ 省掉增广指数；同时说清这条捷径*只*对稳定（Hurwitz）的 SDE 成立、对 WNOA 这类积分型先验失效；

4.  **用谱密度与 Wiener–Khinchin 定理**从频域得到协方差函数与 $\mathbf{P}_\infty$，再由协方差函数读出 $(\boldsymbol{\Phi},\mathbf{Q}_k)$，并认出“有理谱密度 $\Leftrightarrow$ LTI SDE $\Leftrightarrow$ 平稳 GP 核”正是 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 把 Matérn 先验写成 SDE 的技术基础；

5.  **在具体模型上选路**：给定一条运动先验 SDE，依“要暂态还是只要稳态、系统是否稳定、是否带输入、是否从核出发”判断该走哪条路径。

> [!NOTE]
> **注**
>
> **记号与承接（一次说清，后文不再重复）。** 本章沿用 SDE 文献的记号：$\mathbf{F}$ 是*连续*系统矩阵，$\mathbf{L}$ 是噪声输入矩阵，$\mathbf{Q}_C$ 是驱动白噪声的*功率谱密度*（即 $\mathbb{E}[\mathrm{d}\boldsymbol{\beta}\,\mathrm{d}\boldsymbol{\beta}^\top]=\mathbf{Q}_C\,\mathrm{d}t$，见 [第 18 章](18_连续时间随机过程最小工具箱.md)）；离散侧 $\boldsymbol{\Phi}=\exp(\mathbf{F}\Delta t)$ 是转移矩阵、$\mathbf{Q}_k$ 是离散过程噪声协方差。STEAM 一章（[第 21.5 节](21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam)）与附录的 Van Loan 定理（[《前言与记号约定》定理 A.4](../前言与记号约定/04_矩阵求导附录.md#thm-matderiv-vanloan)）把这个连续系统矩阵记作 $\mathbf{A}$——那是*同一个对象换了个字母*，转移矩阵 $\boldsymbol{\Phi}$、离散噪声 $\mathbf{Q}_k$、功率谱密度 $\mathbf{Q}_C$ 三者的含义与那两处逐字一致。读到本章式子与 [式 (21.22)](21_高斯过程回归、线性SDE与STEAM三线合一.md#eq-steam-Phi-Q) 对照时，把 $\mathbf{F}$ 读成那里的 $\mathbf{A}$ 即可。

<a id="sec-sdedisc-problem"></a>
## 问题所在：一个难算的矩阵积分
先把要算的东西写死。把 [式 (19.1)](#eq-sdedisc-disc) 的两块对着连续 SDE 写出来，$\boldsymbol{\Phi}$ 与 $\mathbf{Q}_k$ 分别是

<a id="eq-sdedisc-PhiQ"></a>

$$
\boldsymbol{\Phi}=\boldsymbol{\Phi}(\Delta t)=\exp(\mathbf{F}\,\Delta t),\qquad
  \mathbf{Q}_k=\mathbf{Q}(\Delta t)=\int_{0}^{\Delta t}\!\exp(\mathbf{F}s)\,\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\,\exp(\mathbf{F}s)^\top\,\mathrm{d}s. \tag{19.2}
$$

这两式的来历在 [第 18 章](18_连续时间随机过程最小工具箱.md) 已经交代：$\boldsymbol{\Phi}$ 解齐次方程 $\dot{\boldsymbol{\Phi}}=\mathbf{F}\boldsymbol{\Phi}$、$\boldsymbol{\Phi}(0)=\mathbf{I}$；$\mathbf{Q}_k$ 是把 SDE 解里噪声项的协方差用白噪声的 $\delta$ 相关性 $\mathbb{E}[\mathrm{d}\boldsymbol{\beta}(\tau)\,\mathrm{d}\boldsymbol{\beta}(\tau')^\top]=\mathbf{Q}_C\,\delta(\tau-\tau')\,\mathrm{d}\tau$ 积出来的结果。两式一比，难易立判：$\boldsymbol{\Phi}$ 是一次矩阵指数，交给数值库即可；$\mathbf{Q}_k$ 却是一个*被矩阵指数夹心的积分*，被积函数里 $\exp(\mathbf{F}s)$ 和它的转置同时出现，一般既没有解析原函数、直接数值积分又要在每个 $s$ 上重算一次矩阵指数，既慢又易累积误差。

**幂零是运气：为什么 WNOA 能手算。** 最省事的一类情形，是 $\mathbf{F}$ 幂零——此时 $\mathrm{e}^{\mathbf{F}t}$ 的级数在有限项截断，积分退化成多项式积分。这不是*唯一*能手算的情形：只要 $\mathrm{e}^{\mathbf{F}t}$ 写得出闭式、被积函数又是初等的，就有希望，下一段的标量 O–U（$\mathbf{F}=-\lambda\ne0$，显然不幂零）就当场手算到底。幂零的特别之处在于它把超越函数直接换成了多项式，所以推广到高阶时最省力。STEAM 的 WNOA 先验（把白噪声注入加速度、$\ddot{\boldsymbol{\xi}}=\mathbf{w}$）取

$$
\mathbf{F}=\begin{bmatrix}\mathbf{0}&\mathbf{I}\\\mathbf{0}&\mathbf{0}\end{bmatrix},\qquad \mathbf{L}=\begin{bmatrix}\mathbf{0}\\\mathbf{I}\end{bmatrix},
$$

此时 $\mathbf{F}^2=\mathbf{0}$，矩阵指数级数在两项后截断：$\boldsymbol{\Phi}=\mathbf{I}+\mathbf{F}\Delta t=\big[\begin{smallmatrix}\mathbf{I}&\Delta t\,\mathbf{I}\\\mathbf{0}&\mathbf{I}\end{smallmatrix}\big]$，被积函数于是退化成 $s$ 的低次多项式，逐块积分就得到 [式 (21.22)](21_高斯过程回归、线性SDE与STEAM三线合一.md#eq-steam-Phi-Q) 里那个漂亮的 $\big[\tfrac13\Delta t^3,\tfrac12\Delta t^2;\,\tfrac12\Delta t^2,\Delta t\big]\mathbf{Q}_C$。这份闭式好用，但它*完全依赖*幂零：一旦系统矩阵有非零特征值，指数级数不再截断，被积函数里就出现 $\mathrm{e}^{\lambda s}$ 型的项，逐块手算立刻失控。运动先验里这样的例子并不稀奇——WNOJ 把状态扩到含加加速度、$\mathbf{F}$ 带宽加一但仍幂零，可 Singer 模型在加速度上加了一阶马尔可夫衰减、Matérn 先验带一族负实部极点，它们的 $\mathbf{F}$ 都*不*幂零（[式 (21.22)](21_高斯过程回归、线性SDE与STEAM三线合一.md#eq-steam-Phi-Q) 附近的讨论已经预告了这一点）。对这些先验，$\mathbf{Q}_k$ 必须靠通用机械算出。

**一个贯穿全章的例子：Ornstein–Uhlenbeck 过程。** 为了让四条路径可以并排对账，我们选一个*非*幂零、却又简单到能一路算到底的标量模型——Ornstein–Uhlenbeck（O–U）过程

<a id="eq-sdedisc-ou"></a>

$$
\mathrm{d}x=-\lambda x\,\mathrm{d}t+\mathrm{d}\beta,\qquad \lambda>0,\ \ \beta\ \text{的功率谱密度}\ q>0. \tag{19.3}
$$

它是最简单的*均值回复*过程：漂移项 $-\lambda x$ 把状态往零拉，扩散项 $\mathrm{d}\beta$ 不停扰动，两者相持，最终达到一个平衡。这里 $\mathbf{F}=-\lambda$（标量、特征值 $-\lambda<0$，稳定但非零，故非幂零）、$\mathbf{L}=1$、$\mathbf{Q}_C=q$。它的离散等价其实早有闭式可作*标准答案*：直接从 [式 (19.2)](#eq-sdedisc-PhiQ) 积分（标量下积分能算出来）得

<a id="eq-sdedisc-ou-answer"></a>

$$
\boldsymbol{\Phi}=\mathrm{e}^{-\lambda\Delta t},\qquad
  \mathbf{Q}_k=\int_0^{\Delta t}\mathrm{e}^{-\lambda s}\,q\,\mathrm{e}^{-\lambda s}\,\mathrm{d}s=\frac{q}{2\lambda}\big(1-\mathrm{e}^{-2\lambda\Delta t}\big). \tag{19.4}
$$

下面每讲完一条路径，就用它在 O–U 上跑一遍，看是不是都回到这同一个 $\big(\mathrm{e}^{-\lambda\Delta t},\,\tfrac{q}{2\lambda}(1-\mathrm{e}^{-2\lambda\Delta t})\big)$。四法结果一致，不是巧合——本章末尾会点破它的根源。

<a id="sec-sdedisc-matfrac"></a>
## 矩阵分数分解
先解决最要紧的事：把 [式 (19.2)](#eq-sdedisc-PhiQ) 那个夹心积分*一次*算掉。办法是把它转成一个纯矩阵指数——后者有成熟数值算法，而积分没有。

<a id="sec-sdedisc-matfrac-lti"></a>
### 把积分换成一次增广矩阵指数
构造一个 $2n\times2n$ 的*增广矩阵*，让它的矩阵指数把 $\boldsymbol{\Phi}$ 和 $\mathbf{Q}_k$ 一并吐出来 [S, 2019]：

<a id="eq-sdedisc-mf-aug"></a>

$$
\boldsymbol{\Xi}(\Delta t)\;\triangleq\;\exp\!\left[\begin{pmatrix}\mathbf{F}&\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\\[2pt]\mathbf{0}&-\mathbf{F}^\top\end{pmatrix}\Delta t\right]
  \;=\;\begin{pmatrix}\boldsymbol{\Phi}&\mathbf{M}_{12}\\[2pt]\mathbf{0}&\boldsymbol{\Phi}^{-\top}\end{pmatrix}. \tag{19.5}
$$

右端的分块形状不是凑的，是被增广矩阵的分块上三角结构*逼出来*的，而两块非平凡量恰好装着我们要的东西：

<a id="eq-sdedisc-mf-readout"></a>

$$
\boxed{\ \boldsymbol{\Phi}=\exp(\mathbf{F}\Delta t),\qquad \mathbf{Q}_k=\mathbf{M}_{12}\,\boldsymbol{\Phi}^\top\ } \tag{19.6}
$$

其中 $\mathbf{M}_{12}$ 是 [式 (19.5)](#eq-sdedisc-mf-aug) 的右上 $n\times n$ 块。注意读出 $\mathbf{Q}_k$ 时用到的是右下块的*转置* $\boldsymbol{\Phi}^\top$，而不需要真去求逆——这正是这套写法省事的地方。

> [!NOTE]
> **推导：为什么这一次指数就把两块都算齐了**
>
> 增广矩阵分块上三角，其指数也分块上三角、且两个对角块各自是子块的指数：左上块 $\exp(\mathbf{F}\Delta t)=\boldsymbol{\Phi}$，右下块 $\exp(-\mathbf{F}^\top\Delta t)=\boldsymbol{\Phi}^{-\top}$，这给出 [式 (19.5)](#eq-sdedisc-mf-aug) 的两个对角块。关键在右上块 $\mathbf{M}_{12}$。令 $\mathbf{U}(t)=\exp\!\big[\big(\begin{smallmatrix}\mathbf{F}&\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\\\mathbf{0}&-\mathbf{F}^\top\end{smallmatrix}\big)t\big]$，由 $\dot{\mathbf{U}}=\big(\begin{smallmatrix}\mathbf{F}&\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\\\mathbf{0}&-\mathbf{F}^\top\end{smallmatrix}\big)\mathbf{U}$ 取 $(1,2)$ 块，得一条一阶线性矩阵 ODE
>
>
> $$
> \dot{\mathbf{M}}_{12}(t)=\mathbf{F}\,\mathbf{M}_{12}(t)+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\,\mathrm{e}^{-\mathbf{F}^\top t},\qquad \mathbf{M}_{12}(0)=\mathbf{0}.
> $$
>
>
> 用积分因子 $\mathrm{e}^{-\mathbf{F}t}$ 解出 $\mathbf{M}_{12}(\Delta t)=\int_0^{\Delta t}\mathrm{e}^{\mathbf{F}(\Delta t-s)}\,\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\,\mathrm{e}^{-\mathbf{F}^\top s}\,\mathrm{d}s$。右乘 $\boldsymbol{\Phi}^\top=\mathrm{e}^{\mathbf{F}^\top\Delta t}$ 并把 $\mathrm{e}^{-\mathbf{F}^\top s}\mathrm{e}^{\mathbf{F}^\top\Delta t}=\mathrm{e}^{\mathbf{F}^\top(\Delta t-s)}$ 合并，再令 $u=\Delta t-s$ 换元：
>
>
> $$
> \mathbf{M}_{12}(\Delta t)\,\boldsymbol{\Phi}^\top=\int_0^{\Delta t}\mathrm{e}^{\mathbf{F}u}\,\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\,\mathrm{e}^{\mathbf{F}^\top u}\,\mathrm{d}u,
> $$
>
>
> 右端恰是 [式 (19.2)](#eq-sdedisc-PhiQ) 定义的 $\mathbf{Q}_k$。故 $\mathbf{Q}_k=\mathbf{M}_{12}\boldsymbol{\Phi}^\top$，即 [式 (19.6)](#eq-sdedisc-mf-readout)。0098END

> [!NOTE]
> **注**
>
> **这就是 Van Loan，换了个摆法。** 眼熟吗？附录里已经证过的 Van Loan 定理（[《前言与记号约定》定理 A.4](../前言与记号约定/04_矩阵求导附录.md#thm-matderiv-vanloan)）做的是同一件事，只是增广矩阵取的是*镜像*的另一种标准写法——那里把 $-\mathbf{A}$ 放左上、$+\mathbf{A}^\top$ 放右下，从右下块转置读出 $\boldsymbol{\Phi}$。两种写法都对，都把那个夹心积分转成一次矩阵指数、都给出同一个 $(\boldsymbol{\Phi},\mathbf{Q}_k)$；差别仅是符号约定与从哪个块读数。本章之所以从 [式 (19.5)](#eq-sdedisc-mf-aug) 这个 $+\mathbf{F}/-\mathbf{F}^\top$ 的版本讲起，是因为它直接落在下一小节要展开的“矩阵分数”框架里。换句话说：**你已经会的 Van Loan 法，就是本章这条通用方法在 LTI 情形下的特例**。

<a id="algo-sdedisc-matfrac"></a>

> [!NOTE]
> **算法 19.1：矩阵分数法：算 LTI SDE 的离散等价 $(\boldsymbol{\Phi},\mathbf{Q}_k)$**
>
> 输入连续系统 $(\mathbf{F},\mathbf{L},\mathbf{Q}_C)$ 与步长 $\Delta t$：
>
> 1.  拼出 $2n\times2n$ 增广矩阵 $\big(\begin{smallmatrix}\mathbf{F}&\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\\\mathbf{0}&-\mathbf{F}^\top\end{smallmatrix}\big)$，对它乘 $\Delta t$ 后取一次矩阵指数（`expm`），得 $\boldsymbol{\Xi}(\Delta t)$；
>
> 2.  取左上 $n\times n$ 块作 $\boldsymbol{\Phi}$，右上块作 $\mathbf{M}_{12}$；
>
> 3.  $\mathbf{Q}_k=\mathbf{M}_{12}\,\boldsymbol{\Phi}^\top$（不必求逆）。
>
> 全程只调用一次矩阵指数，数值上稳、快，且对*任意*（不必幂零）的 $\mathbf{F}$ 都适用。

> [!NOTE]
> **推导：例：O–U 过程走矩阵分数法**
>
> 对 [式 (19.3)](#eq-sdedisc-ou) 的 O–U 过程，$\mathbf{F}=-\lambda$、$\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top=q$，增广矩阵是 $2\times2$ 的 $\big(\begin{smallmatrix}-\lambda&q\\0&\lambda\end{smallmatrix}\big)$。它分块上三角、两对角元 $\mp\lambda$ 相异，指数有标准闭式
>
>
> $$
> \exp\!\left[\begin{pmatrix}-\lambda&q\\0&\lambda\end{pmatrix}\Delta t\right]
>   =\begin{pmatrix}\mathrm{e}^{-\lambda\Delta t}&\dfrac{q\,(\mathrm{e}^{\lambda\Delta t}-\mathrm{e}^{-\lambda\Delta t})}{2\lambda}\\[6pt]0&\mathrm{e}^{\lambda\Delta t}\end{pmatrix}.
> $$
>
>
> 读出 $\boldsymbol{\Phi}=\mathrm{e}^{-\lambda\Delta t}$、$\mathbf{M}_{12}=\tfrac{q}{2\lambda}(\mathrm{e}^{\lambda\Delta t}-\mathrm{e}^{-\lambda\Delta t})$，再按 [式 (19.6)](#eq-sdedisc-mf-readout) 乘 $\boldsymbol{\Phi}^\top=\mathrm{e}^{-\lambda\Delta t}$：
>
>
> $$
> \mathbf{Q}_k=\mathbf{M}_{12}\,\mathrm{e}^{-\lambda\Delta t}=\frac{q}{2\lambda}\big(\mathrm{e}^{\lambda\Delta t}-\mathrm{e}^{-\lambda\Delta t}\big)\mathrm{e}^{-\lambda\Delta t}=\frac{q}{2\lambda}\big(1-\mathrm{e}^{-2\lambda\Delta t}\big).
> $$
>
>
> 与标准答案 [式 (19.4)](#eq-sdedisc-ou-answer) 逐字相符。0124END

<a id="sec-sdedisc-matfrac-general"></a>
### 它为什么叫“矩阵分数”，又为什么最通用
[式 (19.5)](#eq-sdedisc-mf-aug) 只是冰山一角。它背后是一个更一般的技巧，能解释两件事：为什么这条路对*时变*系统仍然管用，以及“分数”这个名字从哪来。

问题的根子在协方差满足的那条微分方程。连续时间下，$\mathbf{P}(t)$ 服从*Lyapunov 微分方程*

<a id="eq-sdedisc-lyap-ode"></a>

$$
\frac{\mathrm{d}\mathbf{P}}{\mathrm{d}t}=\mathbf{F}(t)\,\mathbf{P}+\mathbf{P}\,\mathbf{F}(t)^\top+\mathbf{L}(t)\mathbf{Q}_C\mathbf{L}(t)^\top. \tag{19.7}
$$

它难对付，是因为未知量 $\mathbf{P}$ 被*两边*夹乘（左边一个 $\mathbf{F}$、右边一个 $\mathbf{F}^\top$）——这不是一条“正常”的线性 ODE（正常的线性 ODE 只从*一侧*乘未知量）。矩阵分数的想法是：把 $\mathbf{P}$ 写成两个矩阵的“商”

<a id="eq-sdedisc-mf-frac"></a>

$$
\mathbf{P}(t)=\mathbf{C}(t)\,\mathbf{D}(t)^{-1}, \tag{19.8}
$$

则可以验证：只要 $(\mathbf{C},\mathbf{D})$ 满足下面这条*两侧未知量都在右边、因而是正常线性*的 ODE，$\mathbf{P}=\mathbf{C}\mathbf{D}^{-1}$ 就解 [式 (19.7)](#eq-sdedisc-lyap-ode) [S, 2019]：

<a id="eq-sdedisc-mf-cd"></a>

$$
\frac{\mathrm{d}}{\mathrm{d}t}\begin{pmatrix}\mathbf{C}\\\mathbf{D}\end{pmatrix}
  =\begin{pmatrix}\mathbf{F}(t)&\mathbf{L}(t)\mathbf{Q}_C\mathbf{L}(t)^\top\\\mathbf{0}&-\mathbf{F}(t)^\top\end{pmatrix}\begin{pmatrix}\mathbf{C}\\\mathbf{D}\end{pmatrix},
  \qquad \begin{pmatrix}\mathbf{C}(t_0)\\\mathbf{D}(t_0)\end{pmatrix}=\begin{pmatrix}\mathbf{P}(t_0)\\\mathbf{I}\end{pmatrix}. \tag{19.9}
$$

名字就来自 [式 (19.8)](#eq-sdedisc-mf-frac)：$\mathbf{P}$ 被表示成矩阵的“分式”。妙处在于把一个左右夹乘的病态方程，换成了一个只从左边乘系数、可以用标准手段解的线性系统。

这条一般形式立刻解释了这条路径为什么*最通用*——它涵盖两种 Van Loan 单指数不便直接处理的情形：

- **时变系统 $\mathbf{F}(t),\mathbf{L}(t)$。** 此时转移不再是单一矩阵指数，[式 (19.9)](#eq-sdedisc-mf-cd) 也没有闭式；但它*仍是一条普通的线性 ODE*，交给任何一个线性 ODE 数值积分器即可，$\mathbf{P}(t)=\mathbf{C}(t)\mathbf{D}(t)^{-1}$ 沿程都拿得到。反观直接积 [式 (19.7)](#eq-sdedisc-lyap-ode)，两侧夹乘的结构让数值处理别扭得多。LTI 是它的特例：$\mathbf{F},\mathbf{L}$ 常值时 [式 (19.9)](#eq-sdedisc-mf-cd) 的解就是一次矩阵指数，取初值 $(\mathbf{C},\mathbf{D})(0)=(\mathbf{0},\mathbf{I})$（即只求噪声积累那部分、令 $\mathbf{P}(t_0)=\mathbf{0}$），读出的正是 [式 (19.5)](#eq-sdedisc-mf-aug)——上一小节的增广指数只是这里的“常系数、零初值”专例。

- **带常数输入项。** 机器人先验常写成 $\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{u}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$，多一项常值漂移 $\mathbf{u}$。乍看离散化机械对不上，但把 $\mathbf{u}$ 当成一个*导数为零的附加状态*并进去（$\mathrm{d}\mathbf{u}=\mathbf{0}$），对增广状态 $(\mathbf{x};\mathbf{u})$ 跑同一套离散化，就多掉出一块输入系数 $\mathbf{B}(\Delta t)$ [S, 2019]：

  <a id="eq-sdedisc-input"></a>

  $$
  \mathbf{x}_{k+1}=\boldsymbol{\Phi}\,\mathbf{x}_k+\mathbf{B}(\Delta t)\,\mathbf{u}+\mathbf{q}_k,\qquad
      \mathbf{B}(\Delta t)=\int_0^{\Delta t}\exp(\mathbf{F}s)\,\mathrm{d}s\ \big(=\mathbf{F}^{-1}(\boldsymbol{\Phi}-\mathbf{I})\ \text{当}\ \mathbf{F}\ \text{可逆}\big). \tag{19.10}
  $$

  这块 $\mathbf{B}(\Delta t)$ 正是控制里熟知的*零阶保持*（ZOH）输入矩阵；若输入随时间变，同一思路配更高阶保持还能构造更精的近似。要点是：*增广 $+$ 同一套指数*就把输入统一收了进来，不必为 $\mathbf{B}$ 另立一套积分。

一句话收束这条路径：**矩阵分数分解把协方差的两侧夹乘方程化成普通线性 ODE，LTI 零输入时它塌成 Van Loan 单指数，时变与带输入时它照样成立**——这就是我们把它当作通用首选的理由。

<a id="sec-sdedisc-lyapunov"></a>
## 稳态捷径：代数 Lyapunov 方程
矩阵分数法求的是随 $\Delta t$ 变化的完整 $(\boldsymbol{\Phi},\mathbf{Q}_k)$。但工程里有一大类场景，你*只*关心过程跑到平稳以后的不确定度——例如给滤波器一个定常的先验协方差、或评估传感器噪声在长期运行下的稳态水平。这时不必动那个增广指数，有一条更省的路。

设想过程已经跑了足够久（形式上从 $t_0\to-\infty$ 起步），统计量不再随时间变，均值和协方差的时间导数都归零。对 LTI SDE $\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$，令 [式 (19.7)](#eq-sdedisc-lyap-ode) 的左端为零，就得到一个不含时间的代数方程——*代数 Lyapunov 方程*：

<a id="eq-sdedisc-alyap"></a>

$$
\mathbf{F}\,\mathbf{P}_\infty+\mathbf{P}_\infty\,\mathbf{F}^\top+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top=\mathbf{0}. \tag{19.11}
$$

稳态协方差 $\mathbf{P}_\infty$ 从这条方程*代数地*解出（稳态均值则恒为零：$\mathbf{F}\mathbf{m}_\infty=\mathbf{0}$ 给 $\mathbf{m}_\infty=\mathbf{0}$）。它对 $\mathbf{P}_\infty$ 是*线性*的，但不能靠一次简单求逆解——因为 $\mathbf{F}$ 同时出现在 $\mathbf{P}_\infty$ 的左右两侧。把它拉直成向量方程看得最清楚：用 $\operatorname{vec}$ 算子与 Kronecker 积，[式 (19.11)](#eq-sdedisc-alyap) 等价于线性系统 $(\mathbf{I}\otimes\mathbf{F}+\mathbf{F}\otimes\mathbf{I})\operatorname{vec}(\mathbf{P}_\infty)=-\operatorname{vec}(\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top)$，一个 $n^2$ 维的普通线性方程组。实践中直接调数学库的 Lyapunov 求解例程（如 `lyap`）即可，一次调用了事。

> [!NOTE]
> **注**
>
> **有稳态的前提：$\mathbf{F}$ 稳定，而且噪声要到得了每一个方向。** 这里要分成两条，合成一条会出错。第一条：若 $\mathbf{F}$ 是 Hurwitz 矩阵，即所有特征值实部*严格*小于零，则 [式 (19.11)](#eq-sdedisc-alyap) 有*唯一*解，它半正定，并且正是协方差的稳态极限。直觉上这就是要求漂移项真的把状态往回拉、扩散注入的能量被耗散掉，二者达到平衡；否则方差会一直涨、没有稳态可言。反方向不能直接倒过来用：方程唯一可解只要求 $\mathbf{F}$ 任意两个特征值之和不为零。例如 $\mathbf{F}=\operatorname{diag}(-1,2)$、$\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top=\operatorname{diag}(1,0)$ 时唯一解 $\operatorname{diag}(1/2,0)$ 也半正定，但那个不稳定的分量没被噪声激励，这个“解”并不是谁的稳态。要从“有正定解”反推 Hurwitz，还得加上下一条的可控性。
>
> 第二条：这个唯一解*未必非奇异*。要它正定，还需要 $(\mathbf{F},\mathbf{L}\mathbf{Q}_C^{1/2})$ 可控——直白地说，噪声必须能（经动力学传导）搅动到状态空间的每一个方向。反例很便宜：取 $\mathbf{F}=-\mathbf{I}_2$、$\mathbf{L}=[1;0]$、$\mathbf{Q}_C=1$，$\mathbf{F}$ 显然 Hurwitz，代入 [式 (19.11)](#eq-sdedisc-alyap) 解得 $\mathbf{P}_\infty=\operatorname{diag}(1/2,\,0)$——第二个分量上根本没有噪声注入，它按 $\mathrm{e}^{-t}$ 衰到零且再无扰动，稳态方差就是零，$\mathbf{P}_\infty$ 奇异。所以"非奇异稳态解存在 $\iff$ Hurwitz"是错的：Hurwitz 只买到"唯一且半正定"，正定要另外付可控性这笔账。这个稳定性前提是本条捷径的*硬门槛*，下面会看到它把一大类机器人先验挡在门外。

**由 $\mathbf{P}_\infty$ 反推离散噪声：连稳态都省下增广指数。** 稳态协方差还带来一个额外便利。离散等价 [式 (19.1)](#eq-sdedisc-disc) 在稳态下必须自洽——平稳过程（没有观测）经一步传播后协方差不变，也就是离散版的 Lyapunov 关系

<a id="eq-sdedisc-dlyap"></a>

$$
\mathbf{P}_\infty=\boldsymbol{\Phi}\,\mathbf{P}_\infty\,\boldsymbol{\Phi}^\top+\mathbf{Q}_k. \tag{19.12}
$$

把它反解，离散过程噪声立刻现成：

<a id="eq-sdedisc-Qk-from-Pinf"></a>

$$
\boxed{\ \mathbf{Q}_k=\mathbf{P}_\infty-\boldsymbol{\Phi}\,\mathbf{P}_\infty\,\boldsymbol{\Phi}^\top\ } \tag{19.13}
$$

于是只要先算好 $\mathbf{P}_\infty$（一次代数 Lyapunov）和 $\boldsymbol{\Phi}=\exp(\mathbf{F}\Delta t)$（一次矩阵指数），$\mathbf{Q}_k$ 就是一次矩阵乘减——[第 19.2 节](#sec-sdedisc-matfrac) 的 $2n\times2n$ 增广指数根本不必用到。这是三条路径里对稳态问题*最省算力*的一条。

> [!NOTE]
> **推导：例：O–U 过程走 Lyapunov**
>
> 对 O–U 过程（[式 (19.3)](#eq-sdedisc-ou)，$\mathbf{F}=-\lambda$、$\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top=q$），代数 Lyapunov [式 (19.11)](#eq-sdedisc-alyap) 是标量方程 $-2\lambda P_\infty+q=0$，直接给
>
>
> $$
> P_\infty=\frac{q}{2\lambda}.
> $$
>
>
> 再用 [式 (19.13)](#eq-sdedisc-Qk-from-Pinf)，$\boldsymbol{\Phi}=\mathrm{e}^{-\lambda\Delta t}$：
>
>
> $$
> \mathbf{Q}_k=P_\infty-\boldsymbol{\Phi}^2 P_\infty=\frac{q}{2\lambda}\big(1-\mathrm{e}^{-2\lambda\Delta t}\big),
> $$
>
>
> 又回到标准答案 [式 (19.4)](#eq-sdedisc-ou-answer)。O–U 是稳定的（$\lambda>0$），故这条捷径可用。0185END

> [!NOTE]
> **注**
>
> **诚实的边界：稳态路对积分型先验失效。** 别把这条捷径用错地方。它*只*给稳态、不给暂态，且要求 $\mathbf{F}$ 稳定。而 STEAM 的 WNOA 先验 $\mathbf{F}=\big[\begin{smallmatrix}\mathbf{0}&\mathbf{I}\\\mathbf{0}&\mathbf{0}\end{smallmatrix}\big]$ 特征值*全为零*——不是 Hurwitz，它是个*积分器*：白噪声加速度积成随机游走的速度、再积成位置，方差随时间无界增长（$\sim\Delta t^3$），*根本没有*稳态协方差。所以代数 Lyapunov 对 WNOA、WNOJ 这类积分型运动先验*无解、不适用*；对它们只能走 [第 19.2 节](#sec-sdedisc-matfrac) 的矩阵分数/Van Loan。反过来，对 O–U、Matérn 这些*均值回复*（稳定）的先验，稳态路是最省的选择。Singer 模型要单独当心：它只对*加速度*分量均值回复，位置与速度仍是加速度的积分，$\mathbf{F}=\big[\begin{smallmatrix}0&1&0\\0&0&1\\0&0&-\alpha\end{smallmatrix}\big]$ 的特征值为 $0,0,-\alpha$，整体既不幂零也不稳定，没有稳态协方差，同样要走矩阵分数/Van Loan。一句话记住分工：**积分型先验找矩阵分数，稳定型先验且只要稳态时找 Lyapunov。**

<a id="sec-sdedisc-spectral"></a>
## 谱路径：Fourier 与 Wiener–Khinchin
第三条路径换一个完全不同的舞台——频域。它的独到之处不在省算力，而在*入口*：当你手上的信息不是状态空间的 $(\mathbf{F},\mathbf{L})$、而是过程的*功率谱*或*协方差函数*时，谱路径让你不必先反推出 SDE、就能直接定出离散的 $(\boldsymbol{\Phi},\mathbf{Q}_k)$。这个能力后面 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 会重度使用，所以这一节既是一条独立路径、也是通往 GP 与 SDE 等价性的桥。

对已达平稳的 LTI SDE $\dot{\mathbf{x}}=\mathbf{F}\mathbf{x}+\mathbf{L}\mathbf{w}$（$\mathbf{w}$ 是功率谱密度为 $\mathbf{Q}_C$ 的白噪声，$\mathbf{F}$ 稳定），对两端取形式 Fourier 变换、解出 $\mathbf{X}(\mathrm{i}\omega)=(\mathrm{i}\omega\,\mathbf{I}-\mathbf{F})^{-1}\mathbf{L}\mathbf{W}(\mathrm{i}\omega)$，其*谱密度矩阵*便是 [S, 2019]

<a id="eq-sdedisc-specdens"></a>

$$
\mathbf{S}_{\mathbf{x}}(\omega)=(\mathbf{F}-\mathrm{i}\omega\,\mathbf{I})^{-1}\,\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\,(\mathbf{F}+\mathrm{i}\omega\,\mathbf{I})^{-\top}. \tag{19.14}
$$

它把过程在各个频率上的“能量分布”一次写清。谱密度与协方差函数由*Wiener–Khinchin 定理*互为 Fourier 变换对：

<a id="eq-sdedisc-wk"></a>

$$
\mathbf{C}_{\mathbf{x}}(\tau)=\mathcal{F}^{-1}\big[\mathbf{S}_{\mathbf{x}}(\omega)\big],\qquad
  \mathbf{C}_{\mathbf{x}}(\tau)=\mathbb{E}\big[\mathbf{x}(t)\mathbf{x}(t+\tau)^\top\big]. \tag{19.15}
$$

（说“形式”变换，是因为白噪声的 Fourier 变换严格说不存在、要靠积分 Fourier 变换补严谨；只要停在线性系统里，结果不受影响。）这条路给了一个不经状态空间积分、直接算协方差函数的通道。特别地，在 $\tau=0$ 取值就得到稳态协方差

<a id="eq-sdedisc-Pinf-spec"></a>

$$
\mathbf{P}_\infty=\mathbf{C}_{\mathbf{x}}(0)=\frac{1}{2\pi}\int_{-\infty}^{\infty}(\mathbf{F}-\mathrm{i}\omega\,\mathbf{I})^{-1}\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top(\mathbf{F}+\mathrm{i}\omega\,\mathbf{I})^{-\top}\,\mathrm{d}\omega, \tag{19.16}
$$

它给出稳态 Lyapunov 方程 [式 (19.11)](#eq-sdedisc-alyap) 的又一条求解通道（有时这个频域积分比直接解 Lyapunov 更好算）。

**从协方差函数直接读出离散等价。** 谱路径能一路走到 $(\boldsymbol{\Phi},\mathbf{Q}_k)$。平稳过程的协方差函数只依赖时间差，且有 $\mathbf{C}_{\mathbf{x}}(\tau)=\mathbf{P}_\infty\exp(\tau\mathbf{F})^\top$（$\tau>0$）。在 $\tau=\Delta t$ 处取值、转置再右乘 $\mathbf{P}_\infty^{-1}$，转移矩阵便被*读*了出来 [S, 2019]：

<a id="eq-sdedisc-Phi-from-cov"></a>

$$
\boldsymbol{\Phi}=\mathbf{C}_{\mathbf{x}}(\Delta t)^\top\,\mathbf{P}_\infty^{-1}, \tag{19.17}
$$

随后 $\mathbf{Q}_k$ 照 [式 (19.13)](#eq-sdedisc-Qk-from-Pinf) 由 $\mathbf{P}_\infty$ 与 $\boldsymbol{\Phi}$ 得到。也就是说：**只要知道一个平稳 LTI 过程的完整协方差函数，就能不经其状态空间形式、直接形成它的离散等价**。

> [!NOTE]
> **推导：例：O–U 过程走谱路径**
>
> O–U 过程（[式 (19.3)](#eq-sdedisc-ou)）的谱密度由 [式 (19.14)](#eq-sdedisc-specdens) 特化为标量
>
>
> $$
> S_x(\omega)=\frac{q}{|\mathrm{i}\omega+\lambda|^2}=\frac{q}{\omega^2+\lambda^2}.
> $$
>
>
> 对它作逆 Fourier 变换（一个标准的洛伦兹谱对），得协方差函数
>
>
> $$
> C_x(\tau)=\frac{q}{2\lambda}\,\mathrm{e}^{-\lambda|\tau|}.
> $$
>
>
> 于是稳态方差 $P_\infty=C_x(0)=\tfrac{q}{2\lambda}$（与 Lyapunov 一节一致）；由 [式 (19.17)](#eq-sdedisc-Phi-from-cov)，$\boldsymbol{\Phi}=C_x(\Delta t)/P_\infty=\mathrm{e}^{-\lambda\Delta t}$；再由 [式 (19.13)](#eq-sdedisc-Qk-from-Pinf)，$\mathbf{Q}_k=\tfrac{q}{2\lambda}(1-\mathrm{e}^{-2\lambda\Delta t})$。第三次回到标准答案 [式 (19.4)](#eq-sdedisc-ou-answer)。0210END

> [!TIP]
> **洞见：谱路径通向 STEAM：有理谱密度 $\Leftrightarrow$ LTI SDE $\Leftrightarrow$ 平稳 GP 核**
>
> 留意 O–U 的协方差函数 $C_x(\tau)=\tfrac{q}{2\lambda}\mathrm{e}^{-\lambda|\tau|}$——它正是一个*平稳高斯过程的核函数*（指数核，即 Matérn 族中 $\nu=\tfrac12$ 的那个）。这不是巧合：[式 (19.14)](#eq-sdedisc-specdens) 显示，一个 LTI SDE 的谱密度总是 $\omega$ 的*有理函数*；反过来，凡谱密度为有理函数的平稳 GP，都存在一条 LTI SDE 使它的边际/稳态协方差恰好等于那个核。这条“有理谱密度 $\Leftrightarrow$ LTI SDE $\Leftrightarrow$ 平稳 GP 核”的双向对应，就是 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 把 Matérn GP 先验改写成*companion form* SDE、从而让本该 $O(n^3)$ 的批量 GP 回归降到在 SDE 上跑 $O(n)$ 卡尔曼滤波的技术基础。本章只需记住谱路径提供了这座桥的“进出口”；桥怎么走通、STEAM 的 WNOA 先验如何被认成某个 Matérn 的 SDE 表示，留到 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 展开。

> [!NOTE]
> **注**
>
> **谱路径的边界。** 它同样要求 $\mathbf{F}$ 稳定（否则谱密度 [式 (19.14)](#eq-sdedisc-specdens) 的稳态解释不成立），且一般得算一个*解析*的逆 Fourier 变换——对一次性的数值离散化，这比直接调 `lyap` 或 `expm` 更重。它的价值不在替代前两条做通用数值离散化，而在*入口在频域/核*时提供唯一顺手的通道，以及它揭示的 GP–SDE 等价性。

<a id="sec-sdedisc-when"></a>
## 四条路径合流：本质与“何时用哪条”
<a id="sec-sdedisc-converge"></a>
### 为什么四法必然一致
O–U 例子上，直接积分、矩阵分数、Lyapunov、谱四条路径给出*同一个* $\big(\mathrm{e}^{-\lambda\Delta t},\,\tfrac{q}{2\lambda}(1-\mathrm{e}^{-2\lambda\Delta t})\big)$。这不该被当成四个碰巧相等的结果，而应看成*同一个对象的四种量法*。

> [!TIP]
> **洞见：本质：离散化就是取线性 SDE 的边际协方差**
>
> 四条路径求的从来是同一件东西——**线性 SDE 的解在采样时刻的边际（联合）统计量**。转移矩阵 $\boldsymbol{\Phi}$ 是解的均值传播算子，离散噪声 $\mathbf{Q}_k$ 是一步内积累的协方差，二者合起来就是转移密度 $p(\mathbf{x}_{k+1}\mid\mathbf{x}_k)$ 的两个参数。四法只是从不同侧面逼近它：矩阵分数*沿时间积*那份协方差、Lyapunov 取它的*时间不动点*、谱路径在*频域*算它的能量分布再变回来、Van Loan 把积分*收进一次指数*。侧面不同，量的是同一个高斯。这正是本卷反复出现的一个主题——同一个对象，可以从不同侧面去量、去表示：[第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 的 GP 先验、本章的 LTI SDE、离散的 $(\boldsymbol{\Phi},\mathbf{Q}_k)$，说到底是连续时间那条运动先验在三种表示下的样子。

这也解释了为什么稳态一节的离散关系 [式 (19.12)](#eq-sdedisc-dlyap) 和连续的代数 Lyapunov [式 (19.11)](#eq-sdedisc-alyap) 长得如此像，为什么谱路径的 $\mathbf{P}_\infty=\mathbf{C}_{\mathbf{x}}(0)$ 又接回 Lyapunov 的解：它们本就是同一个稳态协方差在连续侧、离散侧、频域侧的三种写法。

<a id="sec-sdedisc-table"></a>
### 选路对照表
四条路径既然殊途同归，选择就只关乎*代价*与*入口*。下表是本章要交到读者手里的那格判断。

<a id="tab-sdedisc-when"></a>

*表 19.1：线性 SDE 精确离散化的四条路径：求什么、何时用、代价与边界。四者给出同一个 $(\boldsymbol{\Phi},\mathbf{Q}_k)$；Van Loan 是矩阵分数在 LTI 零输入时的特例。*

<table>
<thead>
<tr>
<th style="text-align: left;">路径</th>
<th style="text-align: left;">直接求什么</th>
<th style="text-align: left;">何时用它</th>
<th style="text-align: left;">代价</th>
<th style="text-align: left;">边界/前提</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;">Van Loan 单指数<br />
（已有，[《前言与记号约定》定理 A.4](../前言与记号约定/04_矩阵求导附录.md#thm-matderiv-vanloan)）</td>
<td style="text-align: left;">$(\boldsymbol{\Phi},\mathbf{Q}_k)$ 一次算齐</td>
<td style="text-align: left;">定步长 LTI、要精确 $\mathbf{Q}_k$、无输入（或输入可增广）——工程默认引擎</td>
<td style="text-align: left;">一次 $2n\times2n$ 矩阵指数</td>
<td style="text-align: left;">时变 $\mathbf{F}$ 需分段；纯要稳态时偏重</td>
</tr>
<tr>
<td style="text-align: left;">矩阵分数分解<br />
（最通用，[第 19.2 节](#sec-sdedisc-matfrac)）</td>
<td style="text-align: left;">$\mathbf{P}(t)$ 全轨迹 / $(\boldsymbol{\Phi},\mathbf{Q}_k)$</td>
<td style="text-align: left;">时变 $\mathbf{F}(t),\mathbf{L}(t)$；带常数输入项；要沿程 $\mathbf{P}(t)$；<em>积分型</em>先验（WNOA/WNOJ/Singer）</td>
<td style="text-align: left;">解一条线性 ODE；LTI 时即一次矩阵指数</td>
<td style="text-align: left;">最通用；纯要稳态时比 Lyapunov 重</td>
</tr>
<tr>
<td style="text-align: left;">稳态 Lyapunov<br />
（[第 19.3 节](#sec-sdedisc-lyapunov)）</td>
<td style="text-align: left;">$\mathbf{P}_\infty$，再得 $\mathbf{Q}_k$</td>
<td style="text-align: left;"><em>只</em>需稳态协方差、系统稳定、定常先验够用——最省算力</td>
<td style="text-align: left;">一次代数 Lyapunov 求解</td>
<td style="text-align: left;">仅稳态、不给暂态；要 $\mathbf{F}$ Hurwitz（积分型先验<em>无解</em>）</td>
</tr>
<tr>
<td style="text-align: left;">Fourier/谱<br />
（[第 19.4 节](#sec-sdedisc-spectral)）</td>
<td style="text-align: left;">$\mathbf{S}_{\mathbf{x}}(\omega),\mathbf{C}_{\mathbf{x}}(\tau),\mathbf{P}_\infty$</td>
<td style="text-align: left;">入口在<em>谱/核</em>、或要协方差函数（通向 GP 与 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md)）</td>
<td style="text-align: left;">一次（多为解析）逆 Fourier</td>
<td style="text-align: left;">要 $\mathbf{F}$ 稳定；一次性数值离散化偏重</td>
</tr>
</tbody>
</table>

**回到机器人运动先验。** 把这张表放回 STEAM 的语境，脉络就完整了。WNOA 先验（[式 (21.22)](21_高斯过程回归、线性SDE与STEAM三线合一.md#eq-steam-Phi-Q)）能*手算*出闭式 $(\boldsymbol{\Phi},\mathbf{Q}_k)$，靠的是 $\mathbf{F}$ 幂零这个巧合——那是运气好的特例，不是通法。真到了 WNOJ（仍幂零，但手算更繁）、Singer、连续体机器人的弧长先验、或 [第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 的 Matérn 先验，就得回到本章：*积分型*的（WNOA/WNOJ，以及只对加速度回复、整体仍含两重积分器的 Singer，都无稳态）走矩阵分数/Van Loan；*均值回复且只要稳态*的（O–U、Matérn）可用 Lyapunov 捷径；*从核或谱出发*的（Matérn）走谱路径。无论走哪条，交到下游手里的都是同一个离散 $(\boldsymbol{\Phi},\mathbf{Q}_k)$——它被卡尔曼滤波（[第 3 章](03_卡尔曼滤波与RTS平滑.md)）当作一步预测、被因子图（[第 2 章](02_批量最小二乘、递归与因子图.md)）当作一个运动因子、被 STEAM（[第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md)）当作 GP 先验的转移块。这也正是 [《SLAM与感知》第 32.3.3 节](../SLAM与感知/03_IMU模型与预积分.md#subsec-cont-disc-noise) 里 IMU 预积分那步“连续 $\to$ 离散噪声换算”所做的同一件事：把连续时间的噪声协方差，积分成离散一步的 $\mathbf{Q}_k$。本章给的，就是这步换算在*任意*线性先验下的通用做法，以及挑路的判断。

<a id="sec-sdedisc-summary"></a>
## 小结
本章解决一个具体而关键的机械问题：把一条连续线性 SDE 运动先验，精确采样成离散求解器能吃的 $(\boldsymbol{\Phi},\mathbf{Q}_k)$。转移矩阵 $\boldsymbol{\Phi}=\exp(\mathbf{F}\Delta t)$ 好算，难的是那个被矩阵指数夹心的过程噪声积分 $\mathbf{Q}_k$——WNOA 能手算纯属幂零的运气，通用情形要靠下面几条路：

- **矩阵分数分解（最通用，[第 19.2 节](#sec-sdedisc-matfrac)）**。把协方差的两侧夹乘 Lyapunov 微分方程 [式 (19.7)](#eq-sdedisc-lyap-ode) 换成普通线性 ODE [式 (19.9)](#eq-sdedisc-mf-cd)；LTI 零输入时塌成一次增广矩阵指数 [式 (19.5)](#eq-sdedisc-mf-aug)，即已学的 Van Loan 法（[《前言与记号约定》定理 A.4](../前言与记号约定/04_矩阵求导附录.md#thm-matderiv-vanloan)）；时变系统与带常数输入项（ZOH，[式 (19.10)](#eq-sdedisc-input)）都能统一处理，是四条里最通用的一条。

- **稳态 Lyapunov（[第 19.3 节](#sec-sdedisc-lyapunov)）**。只需稳态时，解代数 Lyapunov 方程 [式 (19.11)](#eq-sdedisc-alyap) 得 $\mathbf{P}_\infty$，再由 [式 (19.13)](#eq-sdedisc-Qk-from-Pinf) 一步得 $\mathbf{Q}_k$，最省算力；但要求 $\mathbf{F}$ 稳定，对 WNOA 这类积分型先验*无解*。

- **Fourier/谱（[第 19.4 节](#sec-sdedisc-spectral)）**。谱密度 [式 (19.14)](#eq-sdedisc-specdens) 加 Wiener–Khinchin 给出协方差函数，进而 $\mathbf{P}_\infty$ 与 $(\boldsymbol{\Phi},\mathbf{Q}_k)$；入口在谱/核时唯一顺手，并揭示“有理谱密度 $\Leftrightarrow$ LTI SDE $\Leftrightarrow$ 平稳 GP 核”——[第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md) 的 Matérn companion form 的技术基础。

四条路径求的是同一个对象——线性 SDE 在采样时刻的边际协方差（[第 19.5.1 节](#sec-sdedisc-converge)）；分别只在代价与入口，收在 [表 19.1](#tab-sdedisc-when) 的选路表里。你现在能为*任意*线性 SDE 运动先验（不止幂零的 WNOA）算出精确离散等价，并知道该伸手取哪条路。

这项能力是本部往后两章的地基。[第 20 章](20_连续时间贝叶斯滤波：FPK、Kalman-Bucy与视角倒转.md)（连续时间贝叶斯滤波）会用到“连续动力学如何精确落到离散时刻”这一层，把 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 埋下的“离散是连续的可推导特例”补上严格证明；[第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md)（GP $\leftrightarrow$ 线性 SDE $\leftrightarrow$ STEAM 三线合一）则直接接过本章谱路径揭示的 GP–SDE 等价性，把 Matérn 先验的 companion form SDE 建起来、并证明批量 $O(n^3)$ 与序贯 $O(n)$ 的等价。本章交出的那个离散 $(\boldsymbol{\Phi},\mathbf{Q}_k)$，正是那条 $O(n)$ 递归里每一步要用的转移块。

*本章的连续 $\to$ 离散离散化、矩阵分数分解、稳态 Lyapunov 与谱分析主要吸收自 Särkkä–Solin《Applied Stochastic Differential Equations》第 6 章 [S, 2019]；Van Loan 单指数法见 [Van Loan, 1978]（本书 [《前言与记号约定》定理 A.4](../前言与记号约定/04_矩阵求导附录.md#thm-matderiv-vanloan)）；与机器人运动先验、STEAM 的接口见 [Barfoot, 2024] 及 [第 21.5 节](21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam)。*
