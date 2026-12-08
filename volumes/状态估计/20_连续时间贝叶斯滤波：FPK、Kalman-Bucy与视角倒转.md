<a id="ch-kb-theory"></a>
# 第 20 章　连续时间贝叶斯滤波：FPK、Kalman–Bucy 与视角倒转

> 所属卷：[《状态估计》](README.md) · 连续时间估计

线性高斯部（[第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md)）把线性高斯滤波沿“时间”推到了尽头，交到你手里两台好用的引擎：**连续–离散贝叶斯滤波**（预测走 Fokker–Planck–Kolmogorov 方程、更新走贝叶斯规则）和 **Kalman–Bucy 滤波**（连续观测极限下的一对耦合微分方程）。可那一章用它们的时候，两次都欠了一张借条。

第一张：预测步凭什么是 FPK 方程？当时只说“FPK 是概率密度在随机微分方程下的守恒律，此处按结论使用”，来历记在本部账上。第二张：Kalman–Bucy 被称作“离散递推在 $\Delta t\to0$ 的连续极限”，方程直接给了，却从未真正从随机微分方程推一遍。本章把这两张借条都兑现——它*不给你新算法*（你要跑的滤波器，线性高斯部与非线性部已经齐了），而是回到 [第 18 章](18_连续时间随机过程最小工具箱.md) 与 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 打好的 SDE 地基上，为你*已经在用*的这些滤波器补上严格的出处。

补出处的过程里，会顺带翻转一个你可能从没质疑过的前提。你最早学卡尔曼滤波、后来学 EKF/UKF 时，状态方程 $\mathbf{x}_k=\mathbf{A}_{k-1}\mathbf{x}_{k-1}+\mathbf{q}_{k-1}$ 的“离散一步”总是*起点*：状态一步步跳、观测一步步来，天经地义。可一旦把动力学如实写成连续时间的微分方程，这个“离散一步”就不再是公理，而是一个*可以推导出来*的结果——它是连续 SDE 在采样区间上被精确离散化、再只读采样时刻所留下的一个截面。于是主次颠倒：**连续时间的贝叶斯滤波才是母体，我们最熟的离散卡尔曼滤波是它的一个精确特例**。这就是本章标题里的“视角倒转”，也是 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 结尾埋下、这里要展开的那条线。

> [!WARNING]
> **练习：前置自测**
>
> 开始之前先试答。三题都只考前置（[第 2 章](02_批量最小二乘、递归与因子图.md)、[第 3 章](03_卡尔曼滤波与RTS平滑.md)、[第 18 章](18_连续时间随机过程最小工具箱.md)、[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)），若卡住，正说明本章要为你补的地基还没搭稳。
>
> 1.  离散贝叶斯滤波的*预测–更新*递归里，预测步用的是哪条方程、更新步用的是哪条？（提示：一条是对状态转移求全概率的积分，一条是贝叶斯规则。）
>
> 2.  一个线性 SDE $\mathrm{d}\mathbf{x}=\mathbf{F}\mathbf{x}\,\mathrm{d}t+\mathbf{L}\,\mathrm{d}\boldsymbol{\beta}$，从 $t_{k-1}$ 到 $t_k$ 的*转移分布* $p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))$ 是什么分布？它的均值、协方差随时间怎么演化（承 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 的精确离散化）？
>
> 3.  FPK 方程描述的是什么对象随时间前向演化？对一个*高斯*初值、*线性*漂移，这条演化能不能一直保持高斯？

## 本章目标

学完本章，你应当能够：

1.  **立起**连续与连续–离散状态空间模型（作为 Itô SDE），说清 batch / filtering / smoothing 三类问题的分工与“为什么工程上走递归滤波”；

2.  **推导**连续–离散贝叶斯滤波（FPK 预测 $+$ 贝叶斯更新），并说清“先精确离散化、再跑离散贝叶斯”与“直接积分 FPK”两条预测路殊途同归；

3.  **证明**离散卡尔曼滤波是连续–离散贝叶斯滤波在“线性高斯 $+$ 只看采样时刻”下的*精确特例*——从而看清“离散时间”是可被推导的、不是必须假设的前提；

4.  **从**离散递推的连续观测极限**逐步推出**Kalman–Bucy 滤波，闭合 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 留下的第二张借条——这条推导在极限那一步是启发式的（[第 20.4 节](#sec-kbt-kalmanbucy) 末的"严格性边界"会说清它欠在哪里、严格版要走什么路），结论正确但不宜自称完全严格；并识别 Kushner–Stratonovich / Zakai 方程是非线性连续滤波的母方程、通向粒子滤波的理论根源。

<a id="sec-kbt-model"></a>
## 把滤波问题严格立起来：连续与连续–离散状态空间模型
先把要估计的对象写清楚。一个物理系统的理想动力学是一条确定性常微分方程

<a id="eq-kbt-ode"></a>

$$
\frac{\mathrm{d}\mathbf{x}(t)}{\mathrm{d}t}=\mathbf{f}(\mathbf{x}(t),t), \tag{20.1}
$$

但真实系统总有未建模的扰动。把扰动记成一个白噪声过程 $\mathbf{w}(t)$ 注入进来，得到*白噪声驱动*的微分方程 $\dot{\mathbf{x}}=\mathbf{f}(\mathbf{x},t)+\mathbf{L}(\mathbf{x},t)\mathbf{w}$。[第 18 章](18_连续时间随机过程最小工具箱.md) 已经讲清：白噪声不是普通函数、这条方程只能在 Itô 意义下才严格成立，正式写法是一条 Itô 随机微分方程

<a id="eq-kbt-sde"></a>

$$
\mathrm{d}\mathbf{x}(t)=\mathbf{f}(\mathbf{x}(t),t)\,\mathrm{d}t+\mathbf{L}(\mathbf{x}(t),t)\,\mathrm{d}\boldsymbol{\beta}(t), \tag{20.2}
$$

其中 $\boldsymbol{\beta}(t)$ 是扩散矩阵为 $\mathbf{Q}_C$ 的布朗运动（[第 18 章](18_连续时间随机过程最小工具箱.md)）。$\mathbf{f}$ 是*漂移*、$\mathbf{L}$ 是*扩散矩阵*。这就是状态侧的模型。

观测侧有两种写法，区别只在“传感器多快采样”。理想观测是状态的函数 $\mathbf{y}(t)=\mathbf{h}(\mathbf{x}(t),t)$，加上噪声后要落地成能算的模型，就分两路。

**连续观测：积分观测过程。** 若传感器*连续*输出读数，为了让含噪观测也能写成 SDE，引入一个*积分观测过程* $\mathbf{z}(t)$，令形式上 $\mathbf{y}(t)=\mathrm{d}\mathbf{z}(t)/\mathrm{d}t$，于是观测模型写作 $\mathrm{d}\mathbf{z}=\mathbf{h}(\mathbf{x},t)\,\mathrm{d}t+\mathrm{d}\boldsymbol{\eta}$，其中 $\boldsymbol{\eta}$ 是扩散矩阵为 $\mathbf{R}_{\mathrm{obs}}$ 的布朗运动。这与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 里 Kalman–Bucy 用的记号（[式 (4.2)](04_稳态、连续时间与连续-离散卡尔曼滤波.md#eq-kb-model) 附近）是同一件事：我们平时说的“观测 $\mathbf{y}$”是 $\mathbf{z}$ 的*时间导数*，把它写成 $\mathrm{d}\mathbf{z}$ 才能纳入 Itô 的语言。

<a id="def-kbt-ct-ssm"></a>

> [!TIP]
> **定义 20.1：连续时间状态空间模型 [S, 2019]**
>
> 连续时间状态空间模型由动力学与观测两条 Itô SDE 组成：
>
>
> $$
> \mathrm{d}\mathbf{x}=\mathbf{f}(\mathbf{x},t)\,\mathrm{d}t+\mathbf{L}(\mathbf{x},t)\,\mathrm{d}\boldsymbol{\beta},\qquad
>   \mathrm{d}\mathbf{z}=\mathbf{h}(\mathbf{x},t)\,\mathrm{d}t+\mathrm{d}\boldsymbol{\eta},
> $$
>
>
> 其中 $\mathbf{x}(t)\in\mathbb{R}^D$ 是状态过程，$\mathbf{z}(t)\in\mathbb{R}^M$ 是积分观测过程，$\boldsymbol{\beta},\boldsymbol{\eta}$ 是相互独立、扩散矩阵分别为 $\mathbf{Q}_C,\mathbf{R}_{\mathrm{obs}}$ 的布朗运动。

**离散观测：机器人的标准形。** 但数字电路与计算机控制的传感器*不*连续出数，而是在离散时刻 $t_1,t_2,\dots$ 采样。这时观测写成 $\mathbf{y}_k=\mathbf{h}_k(\mathbf{x}(t_k))+\mathbf{r}_k$，$\mathbf{r}_k\sim\mathcal{N}(\mathbf{0},\mathbf{R}_{\mathrm{obs},k})$；更一般地，允许非高斯观测，就写成一个条件分布 $\mathbf{y}_k\sim p(\mathbf{y}_k\mid\mathbf{x}(t_k))$。动力学仍是连续 SDE[式 (20.2)](#eq-kbt-sde)——于是“连续动力学 $+$ 离散观测”配成一对。

<a id="def-kbt-cd-ssm"></a>

> [!TIP]
> **定义 20.2：连续–离散状态空间模型 [S, 2019]**
>
> 连续–离散状态空间模型由一段连续时间 SDE 动力学与一列离散时刻观测组成：
>
>
> <a id="eq-kbt-cd-model"></a>
>
> $$
> \mathrm{d}\mathbf{x}=\mathbf{f}(\mathbf{x},t)\,\mathrm{d}t+\mathbf{L}(\mathbf{x},t)\,\mathrm{d}\boldsymbol{\beta},\qquad
>   \mathbf{y}_k\sim p(\mathbf{y}_k\mid\mathbf{x}(t_k)),\quad k=1,2,\dots \tag{20.3}
> $$
>
>
> 观测在给定状态下条件独立。若观测加性高斯，则 $p(\mathbf{y}_k\mid\mathbf{x}(t_k))=\mathcal{N}(\mathbf{y}_k\mid\mathbf{h}_k(\mathbf{x}(t_k)),\mathbf{R}_{\mathrm{obs},k})$。

[定义 20.2](#def-kbt-cd-ssm) 正是 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 用过的那个模型（[定义 4.1](04_稳态、连续时间与连续-离散卡尔曼滤波.md#def-kfcd-ssm)）——那里作为“机器人真正在跑的标准形”直接给出并使用，这里补上它作为 SDE 的正式身份。相机每 $33\,\text{ms}$ 一帧、激光雷达每转一圈一批点、IMU 高频但仍是采样：这些系统的状态由物理定律*连续*演化、传感器却在*离散*时刻触发，都落在[定义 20.2](#def-kbt-cd-ssm) 里。它是本章的主线模型（**M1 主线**）。

**三类估计问题：为什么走递归滤波。** 给定模型，我们想从含噪观测反推状态。按“想知道哪个时刻的状态、用到哪些观测”，分三类：

- **批量**（batch）：重建整条轨迹 $\{\mathbf{x}(\tau):0\le\tau\le t_T\}$，求联合后验 $p(\mathbf{x}(t_0),\dots,\mathbf{x}(t_T)\mid\mathbf{y}_{1:T})$。由马尔可夫性与观测条件独立，联合后验可写成先验链 $\prod_k p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))$ 乘似然链 $\prod_k p(\mathbf{y}_k\mid\mathbf{x}(t_k))$，再由贝叶斯规则归一。原则上能算，代价则取决于*怎么*算，这里要说准，否则会与本书前面的结论打架。若不管稀疏结构、把整个联合协方差当稠密矩阵求逆，代价随观测数 $T$ 立方增长；但上面那条链式分解本身就意味着信息矩阵是*块三对角*的，按 [第 2 章](02_批量最小二乘、递归与因子图.md) 的稀疏 Cholesky 一趟前向一趟后向即可，代价只是 $O(T)$——那一章已经证过"批量 $=$ 递归 $=$ 平滑前向段"。所以批量的真正短板不在总代价，而在*增量性*：每来一个新观测，批量解要把整条后验重算一遍（$O(T)$ 而非 $O(1)$），且必须等数据攒齐才能开算，在线机器人等不起。递归滤波换来的正是这一点——每步固定代价、观测一到就出结果。

- **滤波**（filtering）：只求*当前*状态、只用*已到*的观测，即 $p(\mathbf{x}(t)\mid\mathbf{y}_{1:k})$（$t_k\le t$）。它把批量后验拆成一步步*递归*，避免重算，是在线导航的用法。

- **平滑**（smoothing）：求每个历史时刻的状态、*也用未来*的观测 $p(\mathbf{x}(\tau)\mid\mathbf{y}_{1:T})$，精度更高，用于离线重估。本章聚焦滤波；连续时间平滑不在此展开。

批量“能算但重”、滤波“递归可在线”——这条取舍与 [第 2 章](02_批量最小二乘、递归与因子图.md) 里“批量 vs 递归”是同一条，只是现在的先验链由连续 SDE 的*转移密度*给出。下一节就把这条递归在连续–离散模型上写清楚。

<a id="sec-kbt-cd-bayes"></a>
## 连续–离散贝叶斯滤波：FPK 预测 $+$ 贝叶斯更新
滤波要求的是 $p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k})$，更一般地还想要两次采样之间任意 $t\in[t_k,t_{k+1})$ 的 $p(\mathbf{x}(t)\mid\mathbf{y}_{1:k})$。贝叶斯滤波的预测–更新递归结构在连续–离散模型上*原样成立*，只是预测步换了引擎。它有两种等价的组织方式，看清它们*为什么等价*，正是本节要补的溯源。

**路一：先解转移密度，再跑离散贝叶斯滤波。** 最直接的一条路：先从 Fokker–Planck–Kolmogorov 前向方程解出 SDE 的*转移密度* $p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))$（把它当成从 $\mathbf{x}(t_{k-1})$ 出发、演化 $\Delta t_{k-1}$ 后落点的分布），一旦有了它，连续–离散问题就*退化成一个标准的离散时间滤波问题*

<a id="eq-kbt-disc-problem"></a>

$$
\mathbf{x}(t_k)\sim p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1})),\qquad
  \mathbf{y}_k\sim p(\mathbf{y}_k\mid\mathbf{x}(t_k)), \tag{20.4}
$$

于是 [第 2 章](02_批量最小二乘、递归与因子图.md) 那套离散贝叶斯滤波递归（[第 2 章](02_批量最小二乘、递归与因子图.md)、[第 3 章](03_卡尔曼滤波与RTS平滑.md)）*直接搬来就用* [S, 2023]：从先验 $p(\mathbf{x}(t_0))$ 出发，对每个 $k$，

<a id="eq-kbt-ck"></a>
<a id="eq-kbt-bayes"></a>

$$
\begin{align*}
\text{预测：}\quad & p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k-1})=\int p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))\,p(\mathbf{x}(t_{k-1})\mid\mathbf{y}_{1:k-1})\,\mathrm{d}\mathbf{x}(t_{k-1}), \tag{20.5} \\
\text{更新：}\quad & p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k})=\frac{1}{Z_k}\,p(\mathbf{y}_k\mid\mathbf{x}(t_k))\,p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k-1}), \tag{20.6}
\end{align*}
$$

归一常数 $Z_k=\int p(\mathbf{y}_k\mid\mathbf{x}(t_k))\,p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k-1})\,\mathrm{d}\mathbf{x}(t_k)$。[式 (20.5)](#eq-kbt-ck) 是 Chapman–Kolmogorov 方程（对上一步后验按状态转移求全概率），[式 (20.6)](#eq-kbt-bayes) 是贝叶斯规则。缺失观测只需跳过更新步。这条路的好处是把“连续”全*纳入*转移密度里，剩下的完全是熟悉的离散递归。

**路二：直接把 FPK 积过去。** 另一条路不显式形成转移密度，而是把*整条滤波密度*沿 FPK 方程前向积分。回忆 [第 18 章](18_连续时间随机过程最小工具箱.md)：概率密度 $p(\mathbf{x},t)$ 在 SDE[式 (20.2)](#eq-kbt-sde) 下的演化由 FPK 方程给出，可紧凑地写成

<a id="eq-kbt-fpk"></a>

$$
\frac{\partial p(\mathbf{x},t)}{\partial t}=\mathcal{A}^{*}p(\mathbf{x},t),\qquad
  \mathcal{A}^{*}p=-\sum_i\frac{\partial}{\partial x_i}\big[f_i\,p\big]+\frac12\sum_{i,j}\frac{\partial^2}{\partial x_i\partial x_j}\Big\{\big[\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\big]_{ij}\,p\Big\}, \tag{20.7}
$$

其中 $\mathcal{A}^{*}$ 是 Fokker–Planck–Kolmogorov 算子（它是 SDE 生成元 $\mathcal{A}$ 的伴随，显式形式与分部积分推导见 [第 18 章](18_连续时间随机过程最小工具箱.md) 的 [式 (18.5)](18_连续时间随机过程最小工具箱.md#der-fpk-execute)、[式 (18.19)](18_连续时间随机过程最小工具箱.md#eq-fpk-adjoint)）：第一项（漂移项）平移概率质量，第二项（扩散项）把它摊薄。预测步就是*以上一步的滤波密度为初值、把 [式 (20.7)](#eq-kbt-fpk) 从 $t_{k-1}$ 积分到 $t_k$*，得到预测密度 $p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k-1})$；更新步仍是贝叶斯规则[式 (20.6)](#eq-kbt-bayes)。这正是 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 直接给出并使用的连续–离散贝叶斯滤波（[算法 4.2](04_稳态、连续时间与连续-离散卡尔曼滤波.md#algo-kfcd-bayes)，其中的 FPK 式即 [式 (4.9)](04_稳态、连续时间与连续-离散卡尔曼滤波.md#eq-kfcd-fpk)）。

<a id="algo-kbt-cd-bayes"></a>

> [!NOTE]
> **算法 20.1：连续–离散贝叶斯滤波 [S, 2019]**
>
> 从先验 $p(\mathbf{x}(t_0))$ 出发，对每个 $k=1,2,\dots$：
>
> 预测步  
> 以 $t_{k-1}$ 的滤波密度为初值，沿 FPK 方程[式 (20.7)](#eq-kbt-fpk) 把 $p(\mathbf{x},t)$ 积分到 $t_k$，得 $p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k-1})$；
>
> 更新步  
> 用贝叶斯规则[式 (20.6)](#eq-kbt-bayes) 结合新观测 $\mathbf{y}_k$，得后验 $p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k})$。
>
> 若要两次观测之间的密度 $p(\mathbf{x}(t)\mid\mathbf{y}_{1:k})$（$t>t_k$），从当前后验再沿 FPK 积分即可。

**两条路是同一件事。** 路一先解转移密度、再对上一步后验做 Chapman–Kolmogorov 积分[式 (20.5)](#eq-kbt-ck)；路二直接把上一步后验当 FPK 初值积过去。它们给出*同一个*预测密度，原因很干净：**转移密度恰是 FPK 方程的基本解（格林函数）**。也就是说，$p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))$ 作为 $\mathbf{x}$ 的函数，本身满足 FPK 方程、且初值是集中在 $\mathbf{x}(t_{k-1})$ 的 $\delta$ 分布；由 FPK 的*线性*，以任意初值 $\rho_0$ 积分的结果就是 $\int p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))\,\rho_0(\mathbf{x}(t_{k-1}))\,\mathrm{d}\mathbf{x}(t_{k-1})$——正是路一的积分。于是“先解格林函数再叠加”与“直接把整条密度演化过去”只是同一个线性演化的两种算法。选哪条只关乎工程：转移密度可解析、或步长固定要复用时，路一预算好更省；动力学时变、步长不规则时，路二的自适应积分更灵活（何时用哪条、精确离散化怎么算，见 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)）。

**锯齿形态与闭式的边界。** 这个滤波器有一个鲜明的“锯齿”形态：两次观测之间只有预测步在跑，不确定度沿 FPK 方程连续*演化*；到采样时刻 $t_k$，贝叶斯更新令后验*瞬间收紧*。于是滤波协方差随时间画出观测点陡降、观测之间由预测演化决定的锯齿线——它把“物理连续、传感离散”直接画了出来（与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 的锯齿讨论[第 4.3 节](04_稳态、连续时间与连续-离散卡尔曼滤波.md#sec-kfcd-continuous-discrete) 是同一件事，那里给了直觉、这里补了它作为 FPK 前向演化 $+$ 贝叶斯条件化的机理）。预测段是不是"爬升"要看动力学：FPK 的扩散项恒把密度摊宽，漂移项则可宽可窄，线性情形下净效果是 $\dot{\mathbf{P}}=\mathbf{F}\mathbf{P}+\mathbf{P}\mathbf{F}^\top+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top$——纯积分型（$\mathbf{F}=\mathbf{0}$）单调爬升，稳定动力学则被推向稳态值、已在稳态值之上时预测段反而下降（[第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 的 O–U 例给了这条界限的闭式）。

与离散情形一样，[算法 20.1](#algo-kbt-cd-bayes) 一般*无闭式解*——FPK 是偏微分方程、贝叶斯积分有维数灾难。存在少数可闭式求解的非线性特例（如 Beneš–Daum 滤波，其转移密度恰能写成解析形式），但那属孤例、非机器人常态；一般非线性要靠非线性部的近似手段——把 FPK 预测与贝叶斯更新分别近似（高斯滤波 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)、[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)、蒙特卡洛粒子滤波 [第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）。而当模型*线性高斯*时，这条锯齿滤波器可以精确闭合成一个我们再熟悉不过的东西——下一节就来看这个特例，它会把“离散时间”这个前提整个翻过来。

<a id="sec-kbt-inversion"></a>
## 视角倒转：离散卡尔曼滤波是精确特例
现在把[定义 20.2](#def-kbt-cd-ssm) 特化到*线性高斯*：动力学是线性 SDE、观测线性加性高斯，

<a id="eq-kbt-lg-cd"></a>

$$
\mathrm{d}\mathbf{x}=\mathbf{F}(t)\,\mathbf{x}\,\mathrm{d}t+\mathbf{L}(t)\,\mathrm{d}\boldsymbol{\beta},\qquad
  \mathbf{y}_k=\mathbf{H}_k\,\mathbf{x}(t_k)+\mathbf{r}_k,\quad\mathbf{r}_k\sim\mathcal{N}(\mathbf{0},\mathbf{R}_{\mathrm{obs},k}), \tag{20.8}
$$

这里 $\mathbf{F}(t)$ 是*连续时间生成元*（不是离散一步转移，二者差一个矩阵指数，见下），$\mathbf{H}_k,\mathbf{R}_{\mathrm{obs},k}$ 即 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 离散 KF 里的观测矩阵 $\mathbf{C}_k$ 与观测噪声 $\boldsymbol{\Sigma}_{\mathbf{v}}$，只是随源记号写作 $\mathbf{H},\mathbf{R}_{\mathrm{obs}}$。这个模型正是 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 用矩 ODE 预测跑过的连续–离散 KF（[算法 4.3](04_稳态、连续时间与连续-离散卡尔曼滤波.md#algo-kfcd-kf)）。现在我们换一条路走到同一个滤波器，并在路上看清一件被默认已久的事。

**关键一步：线性 SDE 的转移密度恰好精确高斯。** 对线性 SDE，[第 20.2 节](#sec-kbt-cd-bayes) 路一里那个转移密度*不必近似、恰好是高斯*。[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 已把它算清楚：在区间 $[t_{k-1},t_k]$ 上把连续动力学*精确离散化*，

<a id="eq-kbt-transition"></a>

$$
p(\mathbf{x}(t_k)\mid\mathbf{x}(t_{k-1}))=\mathcal{N}\big(\mathbf{x}(t_k)\,\big|\,\mathbf{A}_{k-1}\mathbf{x}(t_{k-1}),\,\mathbf{Q}_{k-1}\big), \tag{20.9}
$$

其中一步转移矩阵 $\mathbf{A}_{k-1}=\boldsymbol{\Phi}(t_k,t_{k-1})$（时不变时 $\mathbf{A}_{k-1}=e^{\mathbf{F}\Delta t_{k-1}}$），过程噪声协方差 $\mathbf{Q}_{k-1}$ 由矩阵指数积分（Van Loan／矩阵分数分解等，[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)）给出。之所以*恰好*高斯而非近似，是因为线性漂移 $+$ 常扩散下 FPK 方程[式 (20.7)](#eq-kbt-fpk) 对高斯初值精确闭合于前两阶矩——高斯进、高斯出，没有任何截断。

于是连续–离散模型[式 (20.8)](#eq-kbt-lg-cd) 被*精确*地改写成一个纯离散时间线性高斯模型

<a id="eq-kbt-lg-disc"></a>

$$
\mathbf{x}(t_k)=\mathbf{A}_{k-1}\mathbf{x}(t_{k-1})+\mathbf{q}_{k-1},\quad\mathbf{q}_{k-1}\sim\mathcal{N}(\mathbf{0},\mathbf{Q}_{k-1}),\qquad
  \mathbf{y}_k=\mathbf{H}_k\mathbf{x}(t_k)+\mathbf{r}_k. \tag{20.10}
$$

注意这里的“$=$”是精确的，不是欧拉离散那种近似——这一点马上就是整个视角倒转的支点。

**把线性高斯代进递归，落回卡尔曼滤波。** 模型[式 (20.10)](#eq-kbt-lg-disc) 一切皆高斯，[第 20.2 节](#sec-kbt-cd-bayes) 路一的预测[式 (20.5)](#eq-kbt-ck) 与更新[式 (20.6)](#eq-kbt-bayes) 里的积分都能闭式算完，且后验始终保持高斯。把递归里的密度用充分统计量 $(\mathbf{m}_k,\mathbf{P}_k)$ 表示，就落回 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 的离散卡尔曼滤波。

> [!NOTE]
> **推导：线性高斯下贝叶斯递归化为卡尔曼滤波**
>
> 设 $t_{k-1}$ 的后验 $p(\mathbf{x}(t_{k-1})\mid\mathbf{y}_{1:k-1})=\mathcal{N}(\mathbf{m}_{k-1},\mathbf{P}_{k-1})$。
>
> ① 预测  
> 高斯经线性变换 $\mathbf{A}_{k-1}(\cdot)+\mathbf{q}_{k-1}$ 仍高斯，Chapman–Kolmogorov 积分[式 (20.5)](#eq-kbt-ck) 给出
>
>
> <a id="eq-kbt-kf-predict"></a>
>
> $$
> \mathbf{m}_k^-=\mathbf{A}_{k-1}\mathbf{m}_{k-1},\qquad
>     \mathbf{P}_k^-=\mathbf{A}_{k-1}\mathbf{P}_{k-1}\mathbf{A}_{k-1}^\top+\mathbf{Q}_{k-1}. \tag{20.11}
> $$
>
>
> ② 更新  
> 高斯先验 $\times$ 线性高斯似然，贝叶斯规则[式 (20.6)](#eq-kbt-bayes) 经配方（Gaussian 共轭，逐步代数见 [第 3 章](03_卡尔曼滤波与RTS平滑.md)）给出
>
>
> <a id="eq-kbt-kf-update"></a>
>
> $$
> \mathbf{S}_k=\mathbf{H}_k\mathbf{P}_k^-\mathbf{H}_k^\top+\mathbf{R}_{\mathrm{obs},k},\quad
>     \mathbf{K}_k=\mathbf{P}_k^-\mathbf{H}_k^\top\mathbf{S}_k^{-1},\quad
>     \mathbf{m}_k=\mathbf{m}_k^-+\mathbf{K}_k(\mathbf{y}_k-\mathbf{H}_k\mathbf{m}_k^-),\quad
>     \mathbf{P}_k=\mathbf{P}_k^--\mathbf{K}_k\mathbf{S}_k\mathbf{K}_k^\top. \tag{20.12}
> $$
>
>
> 这恰是 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 的卡尔曼滤波，只是这里的一步转移 $(\mathbf{A}_{k-1},\mathbf{Q}_{k-1})$ 是从连续 SDE[式 (20.8)](#eq-kbt-lg-cd) *精确离散化得来*，而非模型直接给定。0102END

<a id="thm-kbt-inversion"></a>

> [!WARNING]
> **定理 20.1：视角倒转：离散 KF 是连续时间贝叶斯滤波的精确特例 [S, 2019]**
>
> 对线性高斯连续–离散模型[式 (20.8)](#eq-kbt-lg-cd)，只要一步转移矩阵 $\mathbf{A}_{k-1}$ 与过程噪声协方差 $\mathbf{Q}_{k-1}$ 取连续 SDE 的*精确离散化*（[式 (20.9)](#eq-kbt-transition)，[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)），则 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 的离散卡尔曼滤波（[式 (20.11)](#eq-kbt-kf-predict)、[式 (20.12)](#eq-kbt-kf-update)）给出的就是连续时间滤波密度在采样时刻的*精确*后验：
>
>
> $$
> p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k})=\mathcal{N}(\mathbf{x}(t_k)\mid\mathbf{m}_k,\mathbf{P}_k),\qquad
>   p(\mathbf{x}(t_k)\mid\mathbf{y}_{1:k-1})=\mathcal{N}(\mathbf{x}(t_k)\mid\mathbf{m}_k^-,\mathbf{P}_k^-).
> $$
>
>
> 换言之，离散卡尔曼滤波 $=$ 连续–离散贝叶斯滤波（[算法 20.1](#algo-kbt-cd-bayes)）在“线性高斯 $+$ 只看采样时刻 $+$ 转移密度取精确离散化”下的特例，且这个特例是*精确*的（无近似进入）。

<a id="algo-kbt-kf"></a>

> [!NOTE]
> **算法 20.2：离散卡尔曼滤波（作为特例） [S, 2019]**
>
> 从先验 $(\mathbf{m}_0,\mathbf{P}_0)$ 出发，对每个 $k=1,2,\dots$：由[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 算出该步的 $(\mathbf{A}_{k-1},\mathbf{Q}_{k-1})$，预测走[式 (20.11)](#eq-kbt-kf-predict)、更新走[式 (20.12)](#eq-kbt-kf-update)。缺失观测跳过更新步；要预测到非采样时刻 $t$，就用 $t_k\!\to\!t$ 的离散化矩阵再做一次预测步。

**倒转在哪里（本章题眼）。** [定理 20.1](#thm-kbt-inversion) 表面只是“线性高斯下贝叶斯滤波退化为 KF”，但它戳破了一个我们一路默认、却从未言明的前提。学卡尔曼滤波、乃至后来学 EKF/UKF 时，模型[式 (20.10)](#eq-kbt-lg-disc) 那样的“离散一步” $\mathbf{x}_k=\mathbf{A}_{k-1}\mathbf{x}_{k-1}+\mathbf{q}_{k-1}$ 总被当作*给定的起点*：状态一步步跳、观测一步步来，天经地义，$(\mathbf{A}_{k-1},\mathbf{Q}_{k-1})$ 是模型的一部分。可[定理 20.1](#thm-kbt-inversion) 表明，那个离散一步*并非公理*——真实系统的动力学是连续 SDE[式 (20.8)](#eq-kbt-lg-cd)，$(\mathbf{A}_{k-1},\mathbf{Q}_{k-1})$ 是把它在采样区间上*精确离散化、再只读采样时刻*切下来的一个截面。

把主次颠倒过来说：**连续时间的贝叶斯滤波（FPK 预测 $+$ 贝叶斯更新）才是母体，我们最熟的离散卡尔曼滤波是它的一个精确特例**。这不是把 KF 贬低成“近似”——恰恰相反，正因线性 SDE 的转移密度精确高斯、精确离散化无截断，这个特例是*精确*的；离散 KF 之所以对，是因为它*暗中*用对了连续动力学的精确离散化。这也解释了 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 里“两条通向预测的路殊途同归”（[第 4.3 节](04_稳态、连续时间与连续-离散卡尔曼滤波.md#sec-kfcd-continuous-discrete)）：路①“先离散化再跑离散 KF”就是本节的[算法 20.2](#algo-kbt-kf)，路②“直接积矩 ODE”（[算法 4.3](04_稳态、连续时间与连续-离散卡尔曼滤波.md#algo-kfcd-kf)）则是[第 20.2 节](#sec-kbt-cd-bayes) 路二在高斯下的落地——两者算的本就是同一条连续密度的演化。

<a id="ex-kbt-ou-disc"></a>

> [!TIP]
> **例 20.1：同一个 Ornstein–Uhlenbeck，离散 KF 视角 [S, 2019]**
>
> 取 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 贯穿用的一维 O–U 模型 $\mathrm{d}x=-\lambda x\,\mathrm{d}t+\mathrm{d}\beta$（扩散系数 $q$）、离散观测 $y_k=x(t_k)+r_k$（$r_k\sim\mathcal{N}(0,r)$，随 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 记号仍用 $r$）。它的转移密度精确离散化为（[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)）
>
>
> $$
> a_{k-1}=e^{-\lambda\Delta t_{k-1}},\qquad
>   \Sigma_{k-1}=\frac{q}{2\lambda}\big[1-e^{-2\lambda\Delta t_{k-1}}\big],
> $$
>
>
> 于是离散 KF（[式 (20.11)](#eq-kbt-kf-predict)、[式 (20.12)](#eq-kbt-kf-update)）为
>
>
> $$
> m_k^-=e^{-\lambda\Delta t_{k-1}}m_{k-1},\quad
>   P_k^-=e^{-2\lambda\Delta t_{k-1}}P_{k-1}+\tfrac{q}{2\lambda}\big[1-e^{-2\lambda\Delta t_{k-1}}\big],\quad
>   m_k=m_k^-+\tfrac{P_k^-}{P_k^-+r}(y_k-m_k^-),\quad
>   P_k=P_k^--\tfrac{(P_k^-)^2}{P_k^-+r}.
> $$
>
>
> 这与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 用矩 ODE 预测算出的连续–离散 KF（[例 4.2](04_稳态、连续时间与连续-离散卡尔曼滤波.md#ex-kfcd-ou-cd)）*逐字一致*：$P_k^-$ 的闭式解 $e^{-2\lambda\Delta t}P_{k-1}+\frac{q}{2\lambda}(1-e^{-2\lambda\Delta t})$ 正是那对矩 ODE $\dot P=-2\lambda P+q$ 从 $P_{k-1}$ 积一步的结果。同一个滤波器、两条推导路径给出同一批数——精确离散化与积分矩 ODE 是一回事。

<a id="sec-kbt-kalmanbucy"></a>
## Kalman–Bucy 滤波：从连续观测极限导出
[第 20.3 节](#sec-kbt-inversion) 走的是“动力学连续、观测离散”这一极端。现在走*另一*极端：让观测也*连续*到来（传感器以无穷高频采样的理想极限）。[第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 里 Kalman–Bucy 滤波（[算法 4.1](04_稳态、连续时间与连续-离散卡尔曼滤波.md#algo-kfcd-kb)）的方程是*直接给出*的，只说它是“离散递推在 $\Delta t\to0$ 的连续极限”。本节把这句话兑现成一条完整推导——恰好用上一节刚落地的离散卡尔曼滤波，让 $\Delta t\to0$，一步步逼出 Kalman–Bucy。

线性高斯连续模型 $+$ 连续观测写成 Itô 形式（即 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 的 [式 (4.5)](04_稳态、连续时间与连续-离散卡尔曼滤波.md#eq-kfcd-kb-ito)）：

<a id="eq-kbt-kb-ito"></a>

$$
\mathrm{d}\mathbf{x}=\mathbf{F}(t)\,\mathbf{x}\,\mathrm{d}t+\mathbf{L}(t)\,\mathrm{d}\boldsymbol{\beta},\qquad
  \mathrm{d}\mathbf{z}=\mathbf{H}(t)\,\mathbf{x}\,\mathrm{d}t+\mathrm{d}\boldsymbol{\eta}, \tag{20.13}
$$

$\boldsymbol{\beta},\boldsymbol{\eta}$ 独立、扩散矩阵 $\mathbf{Q}_C,\mathbf{R}_{\mathrm{obs}}$。思路：把区间 $[t,t+\Delta t]$ 上的“连续观测增量” $\Delta\mathbf{z}=\mathbf{z}(t+\Delta t)-\mathbf{z}(t)$ 当成一次离散观测，套[算法 20.2](#algo-kbt-kf) 的预测 $+$ 更新，再令 $\Delta t\to0$。

> [!NOTE]
> **推导：Kalman–Bucy 作为 $\Delta t\to0$ 的连续极限**
>
> 记 $t$ 时刻后验充分统计量 $(\mathbf{m},\mathbf{P})$。
>
> 预测（$O(\Delta t)$ 展开）  
> 由[式 (20.11)](#eq-kbt-kf-predict) 与精确离散化 $\mathbf{A}=\mathbf{I}+\mathbf{F}\Delta t+o(\Delta t)$、$\boldsymbol{\Sigma}=\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\Delta t+o(\Delta t)$，
>
>
> $$
> \mathbf{m}^-=\mathbf{m}+\mathbf{F}\mathbf{m}\,\Delta t+o(\Delta t),\qquad
>     \mathbf{P}^-=\mathbf{P}+\big(\mathbf{F}\mathbf{P}+\mathbf{P}\mathbf{F}^\top+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top\big)\Delta t+o(\Delta t).
> $$
>
>
> 把连续观测当一次离散观测  
> 由[式 (20.13)](#eq-kbt-kb-ito)，$\Delta\mathbf{z}=\mathbf{H}\mathbf{x}\,\Delta t+\Delta\boldsymbol{\eta}$，其中 $\Delta\boldsymbol{\eta}\sim\mathcal{N}(\mathbf{0},\mathbf{R}_{\mathrm{obs}}\,\Delta t)$。即“观测” $\mathbf{y}\triangleq\Delta\mathbf{z}$ 对应*有效*观测矩阵 $\widetilde{\mathbf{H}}=\mathbf{H}\,\Delta t$（因 $\Delta\mathbf{z}$ 以 $\mathbf{H}\Delta t$ 映射状态）与观测噪声协方差 $\mathbf{R}_{\mathrm{obs}}\,\Delta t$。
>
> 更新（取 $\Delta t$ 主阶）  
> 新息协方差 $\mathbf{S}=\widetilde{\mathbf{H}}\mathbf{P}^-\widetilde{\mathbf{H}}^\top+\mathbf{R}_{\mathrm{obs}}\Delta t =\mathbf{R}_{\mathrm{obs}}\,\Delta t+O(\Delta t^2),$ 增益
>
>
> $$
> \widetilde{\mathbf{K}}=\mathbf{P}^-\widetilde{\mathbf{H}}^\top\mathbf{S}^{-1}
>     =\mathbf{P}^-(\mathbf{H}\Delta t)^\top(\mathbf{R}_{\mathrm{obs}}\Delta t)^{-1}+o(1)
>     =\mathbf{P}^-\mathbf{H}^\top\mathbf{R}_{\mathrm{obs}}^{-1}+o(1),
> $$
>
>
> 两个 $\Delta t$ *上下抵消*，增益是 $O(1)$。记 $\mathbf{K}\triangleq\mathbf{P}\mathbf{H}^\top\mathbf{R}_{\mathrm{obs}}^{-1}$（连续时间卡尔曼增益，主阶用 $\mathbf{P}^-=\mathbf{P}+O(\Delta t)$ 与 $\mathbf{P}$ 同阶）。
>
> 均值  
> $\displaystyle\mathbf{m}(t+\Delta t)=\mathbf{m}^-+\widetilde{\mathbf{K}}\big(\Delta\mathbf{z}-\widetilde{\mathbf{H}}\mathbf{m}^-\big) =\mathbf{m}+\mathbf{F}\mathbf{m}\,\Delta t+\mathbf{K}\big(\Delta\mathbf{z}-\mathbf{H}\mathbf{m}\,\Delta t\big)+o(\Delta t)$，除以 $\Delta t$、令 $\Delta t\to0$：
>
>
> $$
> \mathrm{d}\mathbf{m}=\mathbf{F}(t)\mathbf{m}\,\mathrm{d}t+\mathbf{K}\big[\mathrm{d}\mathbf{z}-\mathbf{H}(t)\mathbf{m}\,\mathrm{d}t\big].
> $$
>
>
> 协方差  
> 最优增益下 $\mathbf{P}^+=\mathbf{P}^--\widetilde{\mathbf{K}}\mathbf{S}\widetilde{\mathbf{K}}^\top$，而 $\widetilde{\mathbf{K}}\mathbf{S}\widetilde{\mathbf{K}}^\top =(\mathbf{P}^-\mathbf{H}^\top\mathbf{R}_{\mathrm{obs}}^{-1})(\mathbf{R}_{\mathrm{obs}}\Delta t)(\mathbf{R}_{\mathrm{obs}}^{-1}\mathbf{H}\mathbf{P}^-) =\mathbf{K}\mathbf{R}_{\mathrm{obs}}\mathbf{K}^\top\Delta t,$ 故 $\mathbf{P}(t+\Delta t)=\mathbf{P}+(\mathbf{F}\mathbf{P}+\mathbf{P}\mathbf{F}^\top+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top-\mathbf{K}\mathbf{R}_{\mathrm{obs}}\mathbf{K}^\top)\Delta t+o(\Delta t)$，令 $\Delta t\to0$：
>
>
> $$
> \frac{\mathrm{d}\mathbf{P}}{\mathrm{d}t}=\mathbf{F}(t)\mathbf{P}+\mathbf{P}\mathbf{F}^\top(t)+\mathbf{L}(t)\mathbf{Q}_C\mathbf{L}^\top(t)-\mathbf{K}\mathbf{R}_{\mathrm{obs}}\mathbf{K}^\top.
> $$
>
>
> 0160END

**推导后注（严格性边界）**：上面“把 $\Delta\mathbf{z}$ 增量当一次离散观测、噪声取 $\mathcal{N}(\mathbf{0},\mathbf{R}_{\mathrm{obs}}\Delta t)$”是*启发式*的极限论证——它给出的方程正确、也是 Jazwinski 与 Särkkä 等书采用的标准通法，但测度论层面的严格版要走*新息过程*（innovation process）与*鞅表示定理*，本教材不展开（新息途径见 Kailath 1968 [Kailath, 1968]，鞅表示的严格滤波理论见 Fujisaki、Kallianpur 与 Kunita 1972 [Fujisaki et al., 1972]；Kalman 与 Bucy 1961 的原文走的则是正交投影与 Wiener–Hopf 积分方程）。注意协方差方程是一条*确定性*微分 Riccati 方程（不含数据），无 Itô 修正之虞；均值方程才是被观测 $\mathrm{d}\mathbf{z}$ 驱动的 Itô SDE。三项各司其职：$\mathbf{F}\mathbf{P}+\mathbf{P}\mathbf{F}^\top$ 是开环协方差传播、$+\mathbf{L}\mathbf{Q}_C\mathbf{L}^\top$ 是过程噪声*注入*不确定度、$-\mathbf{K}\mathbf{R}_{\mathrm{obs}}\mathbf{K}^\top$ 是连续观测*抽走*不确定度——离散 KF 里“预测涨、校正落”的一涨一落，在连续观测下合成了同一条 ODE 里此消彼长的两项。

<a id="algo-kbt-kb"></a>

> [!NOTE]
> **算法 20.3：Kalman–Bucy 滤波 [S, 2019]**
>
> 对系统[式 (20.13)](#eq-kbt-kb-ito)，后验 $p(\mathbf{x}(t)\mid\mathcal{Z}_t)=\mathcal{N}(\mathbf{x}(t)\mid\mathbf{m}(t),\mathbf{P}(t))$ 的充分统计量满足
>
>
> <a id="eq-kbt-kb"></a>
>
> $$
> \mathbf{K}=\mathbf{P}\mathbf{H}^\top(t)\mathbf{R}_{\mathrm{obs}}^{-1},\quad
>   \mathrm{d}\mathbf{m}=\mathbf{F}(t)\mathbf{m}\,\mathrm{d}t+\mathbf{K}\big[\mathrm{d}\mathbf{z}-\mathbf{H}(t)\mathbf{m}\,\mathrm{d}t\big],\quad
>   \frac{\mathrm{d}\mathbf{P}}{\mathrm{d}t}=\mathbf{F}(t)\mathbf{P}+\mathbf{P}\mathbf{F}^\top(t)+\mathbf{L}(t)\mathbf{Q}_C\mathbf{L}^\top(t)-\mathbf{K}\mathbf{R}_{\mathrm{obs}}\mathbf{K}^\top. \tag{20.14}
> $$
>

**同一物、多棱镜（本质收敛）。** [式 (20.14)](#eq-kbt-kb) 与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 的 Kalman–Bucy（[算法 4.1](04_稳态、连续时间与连续-离散卡尔曼滤波.md#algo-kfcd-kb)，均值[式 (4.3)](04_稳态、连续时间与连续-离散卡尔曼滤波.md#eq-kb-mean)、协方差[式 (4.4)](04_稳态、连续时间与连续-离散卡尔曼滤波.md#eq-kb-cov)）*逐字相同*——但两处的来历完全不同：[第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 把它作为“连续观测极限”的*结果*直接给出、用来收束线性高斯的时间形态；本章把它*从离散递推的 $\Delta t\to0$ 极限一步步推出来*。同一个 Kalman–Bucy 滤波，在 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md)（用）与本章（严格推）两处出现、推导路径不同，是“同一物、多棱镜”的一个典范：结果不变，理解它的通道换了一条，读者对“它为什么长这样”的把握也就更牢。这条 $\Delta t\to0$ 的极限，也顺带印证了 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 的另一句话——协方差方程[式 (20.14)](#eq-kbt-kb) 的稳态即连续代数 Riccati 方程（[式 (4.8)](04_稳态、连续时间与连续-离散卡尔曼滤波.md#eq-kfcd-care)），是离散 DARE 在 $\Delta t\to0$ 的极限。

<a id="ex-kbt-ou-kb"></a>

> [!TIP]
> **例 20.2：同一个 Ornstein–Uhlenbeck，Kalman–Bucy 视角 [S, 2019]**
>
> 把[例 20.1](#ex-kbt-ou-disc) 的同一个 O–U 模型改成*连续*观测 $\mathrm{d}z=x\,\mathrm{d}t+\mathrm{d}\eta$（扩散系数 $r$）。代入[式 (20.14)](#eq-kbt-kb)（$\mathbf{F}=-\lambda,\mathbf{H}=1,\mathbf{Q}_C=q,\mathbf{R}_{\mathrm{obs}}=r$）：
>
>
> $$
> \mathrm{d}m=-\lambda m\,\mathrm{d}t+\frac{P}{r}(\mathrm{d}z-m\,\mathrm{d}t),\qquad
>   \frac{\mathrm{d}P}{\mathrm{d}t}=-2\lambda P+q-\frac{P^2}{r}.
> $$
>
>
> 这与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 的 [例 4.1](04_稳态、连续时间与连续-离散卡尔曼滤波.md#ex-kfcd-ou-kb) 逐字一致。把它和[例 20.1](#ex-kbt-ou-disc) 的离散 KF 版并排看，同一个 O–U 走出了三副面孔：离散 KF（预测 $-2\lambda P+q$ 爬升、更新时方差陡降，锯齿）、连续–离散 KF（同上，只是预测用矩 ODE）、Kalman–Bucy（把 $-P^2/r$ 揉进同一条协方差 ODE，锯齿被磨成光滑曲线）。差别只在*观测的时间结构*——离散观测把“抽走不确定度”集中在采样点、连续观测把它摊到每一刻——底下是同一个母体。

**非线性情形只给梗概。** 若动力学或观测非线性，把[式 (20.14)](#eq-kbt-kb) 里的 $\mathbf{F},\mathbf{H}$ 换成 Jacobian、或用 sigma 点近似期望，就得到*扩展* Kalman–Bucy 滤波、连续时间 sigma 点滤波——它们正是非线性部 EKF/UKF（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)、[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）在连续时间的对应物，此处不展开。真正的非线性连续滤波*母方程*是下一节要点到的 Kushner–Stratonovich 方程，上述近似都可看成对它的高斯化。

<a id="sec-kbt-ks-zakai"></a>
## Kushner–Stratonovich 与 Zakai：非线性连续滤波的母方程
前面两节的干净闭式（离散 KF、Kalman–Bucy）都靠了*线性高斯*。抽掉这层假设，连续时间滤波的一般答案是什么？这一节只点到、不展开——目的是给读者一个总览，看清本章走过的一切都坐落在同一棵母体–特例树上。

对连续观测的*一般*（可非线性、非高斯）模型[定义 20.1](#def-kbt-ct-ssm)，滤波密度 $p(\mathbf{x},t\mid\mathcal{Z}_t)$ 满足 **Kushner–Stratonovich（KS）方程**（Kushner 1964；Bucy 1965） [S, 2019]：

<a id="eq-kbt-ks"></a>

$$
\mathrm{d}p(\mathbf{x},t\mid\mathcal{Z}_t)=\mathcal{A}^{*}\,p\,\mathrm{d}t
  +\big(\mathbf{h}(\mathbf{x},t)-\mathrm{E}[\mathbf{h}\mid\mathcal{Z}_t]\big)^\top\mathbf{R}_{\mathrm{obs}}^{-1}\big(\mathrm{d}\mathbf{z}-\mathrm{E}[\mathbf{h}\mid\mathcal{Z}_t]\,\mathrm{d}t\big)\,p, \tag{20.15}
$$

其中 $\mathcal{A}^{*}$ 是 [式 (20.7)](#eq-kbt-fpk) 的 FPK 算子、$\mathrm{E}[\mathbf{h}\mid\mathcal{Z}_t]=\int\mathbf{h}\,p\,\mathrm{d}\mathbf{x}$。它是一条*随机偏微分方程*：$\mathcal{A}^{*}p\,\mathrm{d}t$ 是预测（同 FPK），后一项是观测经新息 $\mathrm{d}\mathbf{z}-\mathrm{E}[\mathbf{h}]\mathrm{d}t$ 的连续更新。它既是偏微分方程、又*非线性*（条件期望里含 $p$ 自身）、还被观测过程随机驱动——三重困难叠加，一般无从直接求解。

非线性可以*去掉*：改追踪*未归一化*的密度 $q(\mathbf{x},t\mid\mathcal{Z}_t)$，得到线性的 **Zakai 方程**（Zakai 1969） [S, 2019]

<a id="eq-kbt-zakai"></a>

$$
\mathrm{d}q(\mathbf{x},t\mid\mathcal{Z}_t)=\mathcal{A}^{*}q\,\mathrm{d}t+\mathbf{h}^\top(\mathbf{x},t)\mathbf{R}_{\mathrm{obs}}^{-1}\,\mathrm{d}\mathbf{z}\,q, \tag{20.16}
$$

再归一 $p=q/\!\int q\,\mathrm{d}\mathbf{x}$ 即得滤波密度。KS 与 Zakai 只在个别特例有闭式解（如 Beneš 滤波：$\mathrm{d}x=\tanh(x)\mathrm{d}t+\mathrm{d}\beta$ 的精确解）；线性高斯特例就是 Kalman–Bucy（[第 20.4 节](#sec-kbt-kalmanbucy)）。

**母体–特例树（本章的总览）。** 把本章所有滤波器排到一起，是一棵由“母方程逐步加约束”得到的树：

- **Kushner–Stratonovich / Zakai**（[式 (20.15)](#eq-kbt-ks)、[式 (20.16)](#eq-kbt-zakai)）——最一般：非线性、连续观测、连续时间。是所有其余的母方程。

- **Kalman–Bucy**（[第 20.4 节](#sec-kbt-kalmanbucy)）——KS 加“线性高斯”：连续观测下的精确闭式。

- **连续–离散贝叶斯滤波**（[第 20.2 节](#sec-kbt-cd-bayes)）——把观测换成离散采样：FPK 预测 $+$ 贝叶斯更新。

- **离散卡尔曼滤波**（[第 20.3 节](#sec-kbt-inversion)）——再加“线性高斯 $+$ 只看采样时刻 $+$ 精确离散化”：树的最底端，也正是读者最早学的那个 KF。

读者是从树的*底端*（离散 KF）一路学上来的；本章做的，是把这棵树*从顶端*重新画一遍——这就是“视角倒转”的完整含义：不是某一个滤波器的技巧，而是整套连续时间滤波理论里“谁是母体、谁是特例”的次序。

**通向粒子滤波的理论根源，只给梗概。** KS/Zakai 一般无闭式解，但它们*可以数值逼近*。当把连续时间离散化、再用一族带权样本去表示未归一化密度 $q$ 并沿 Zakai 方程演化，得到的正是*粒子滤波*（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）——粒子滤波本质上是 Zakai/KS 方程的蒙特卡洛解。所以非线性部那套“重要性采样 $+$ 重采样”的粒子滤波，理论根就扎在这两条母方程上；本章只把这个根点出来，不展开其非线性理论（那是一整门学问）。

<a id="sec-kbt-summary"></a>
## 小结
本章不添新算法，只做两件事：给 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 用过的滤波器补严格出处，并把“离散 vs 连续”的主次颠倒过来。

- **立模型、分问题**（[第 20.1 节](#sec-kbt-model)）。连续（[定义 20.1](#def-kbt-ct-ssm)）与连续–离散（[定义 20.2](#def-kbt-cd-ssm)）状态空间模型作为 Itô SDE 立起；batch 能算但重、filtering 递归可在线——与 [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量/递归取舍同源。

- **连续–离散贝叶斯滤波**（[第 20.2 节](#sec-kbt-cd-bayes)）。第一张借条兑现：预测走 FPK 方程[式 (20.7)](#eq-kbt-fpk)、更新走贝叶斯规则[式 (20.6)](#eq-kbt-bayes)；“先解转移密度再跑离散贝叶斯”与“直接积 FPK”两条路殊途同归，因为*转移密度就是 FPK 的基本解*。协方差随时间画出“预测爬升、观测跌落”的锯齿。

- **视角倒转**（[第 20.3 节](#sec-kbt-inversion)）。线性 SDE 的转移密度*精确*高斯（[式 (20.9)](#eq-kbt-transition)，承 [第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md)），故连续–离散模型精确改写成离散线性高斯模型，贝叶斯递归精确落回离散卡尔曼滤波（[定理 20.1](#thm-kbt-inversion)）。于是“离散时间”不是公理、而是连续 SDE 在采样时刻的精确截面——离散 KF 是连续时间贝叶斯滤波的*精确特例*，回指 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md)。

- **Kalman–Bucy 的来历**（[第 20.4 节](#sec-kbt-kalmanbucy)）。第二张借条兑现：从离散递推的 $\Delta t\to0$ 连续观测极限，一步步推出耦合微分方程（取极限那一步是启发式的，严格版走新息过程与鞅表示，本书不展开）[式 (20.14)](#eq-kbt-kb)。它与 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 逐字相同、来历不同——那一章用、本章推，“同一物、多棱镜”的本质收敛。

- **母方程**（[第 20.5 节](#sec-kbt-ks-zakai)）。Kushner–Stratonovich（[式 (20.15)](#eq-kbt-ks)）与 Zakai（[式 (20.16)](#eq-kbt-zakai)）是非线性连续滤波的母方程，本章其余滤波器都是它加约束的特例；它们也是粒子滤波（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）的理论根源。

至此，本部的地基已经打到滤波这一层：[第 18 章](18_连续时间随机过程最小工具箱.md) 给了 SDE 与 FPK 的几何、[第 19 章](19_线性SDE的精确离散化：矩阵分数、Lyapunov与谱.md) 给了精确离散化的机械、本章用它们把线性高斯部与非线性部的滤波器重新奠基，并倒转了“连续/离散”的主次。下一章（[第 21 章](21_高斯过程回归、线性SDE与STEAM三线合一.md)）会把同一套 SDE 机器用到另一个方向——不是滤波、而是*回归*：批量高斯过程回归、线性 SDE、KF/RTS 三者其实是同一对象的三种表示，那正是我们已经在用的 STEAM 连续时间轨迹估计“为什么能这样做”的理论根基。

*本章的模型、方程与推导线主要来源于 Särkkä & Solin《Applied Stochastic Differential Equations》第 10 章（§10.1、§10.3–§10.6） [S, 2019]；离散贝叶斯滤波的递归结构见  [S, 2023]，与机器人状态估计的工程语境对照见  [Barfoot, 2024]。Kalman–Bucy 的 $\Delta t\to0$ 极限推导为经典通法，其测度论严格版（新息过程/鞅表示）见 Kailath 1968 的新息途径与 Fujisaki–Kallianpur–Kunita 1972 的鞅方法；Kalman–Bucy 1961 原文走正交投影与 Wiener–Hopf 方程，Jazwinski 1970 以 Itô 演算的形式推导为主。*
