<a id="ch-nlfilter-lin"></a>
# 第 5 章　线性化路线：从 EKF 到迭代与流形 IEKF

> 所属卷：[《状态估计》](README.md) · 非线性/非高斯——四条路线并陈

上一部把卡尔曼滤波（KF）讲成了线性高斯世界里的*精确*递归：先验是高斯，运动与观测都是线性映射，于是每一步预测与校正都不离开高斯族，后验的均值、众数、以及 KF 所跟踪的那唯一一点，三者重合。这份精确性完全建立在一个事实上——**高斯分布过一个*线性*映射之后仍是高斯**。

真实机器人几乎处处违背这个前提。相机把三维点投影成像素，深度以 $1/x$ 进入视差；惯导把角速度积成姿态，旋转活在流形上；轮速、激光点到面的距离，无一是状态的线性函数。一旦运动模型 $\mathbf{f}$ 或观测模型 $\mathbf{h}$ 非线性，**一个高斯过非线性后就不再是高斯**——它会被拉偏、变得非对称，均值不再等于众数，而贝叶斯滤波赖以闭式求解的那个积分也随之失去解析解。精确的后验依然存在（贝叶斯滤波在原理上永远成立），只是我们再也算不动它。

于是本部要回答一个问题：*当后验不再是（可精确维护的）高斯，怎么办？* 历史给出了四条互补的路线，它们的分歧不在“要不要近似”，而在“**用什么表示、怎样传播那份不确定度**”——

- **线性化**（本章）：把非线性在某个工作点一阶泰勒展开，换成局部线性映射，于是上一部的整套高斯机器立刻复用；

- **矩匹配 / 统计线性化**（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）：不求雅可比，改用一组确定性采样点算出“输入分布过非线性后的矩”，再拟合一个最优仿射近似；

- **样本**（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）：彻底放弃高斯，用一批带权随机样本直接表示任意后验；

- **集合**（[第 8 章](08_集合表示：EnKF族与四路线选型.md)）：用远少于状态维数的集合成员隐式表示协方差，专治高维。

四条路线各有母问题，部末（[第 8 章](08_集合表示：EnKF族与四路线选型.md)）会用一张选型表把它们放在一起比。本章是第一条、也是读者最熟的一条：**线性化路线**。它的叙事主线只有一句——*在工作点把非线性拉直，让高斯滤波重新可用*——但把这句话追到底，会一路长出扩展卡尔曼滤波（EKF）、它的迭代版 IEKF、以及流形上的 IEKF，并在终点与*批量优化第一次接上头*：我们会证明 IEKF 收敛时恰好是在解一个单步的最大后验（MAP）问题，用的正是高斯牛顿——高斯牛顿本身要到批量优化部的 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 才系统展开，本章只用到它的一步迭代式，用到时会就地写出。这条“滤波的极限就是优化”的暗线，是本章最值得带走的东西。

> [!NOTE]
> **注**
>
> **本章前置与记号.** 读者应已具备：[第 1 章](01_状态估计作为概率推断.md) 的高斯工具箱（联合高斯的边缘化与舒尔补条件化 [第 1.2.3 节](01_状态估计作为概率推断.md#sec-est-gauss-cond)、矩阵求逆引理 SMW [引理 1.1](01_状态估计作为概率推断.md#lem-smw)、MAP $=$ 最小化负对数后验）与[第 3 章](03_卡尔曼滤波与RTS平滑.md) 的卡尔曼滤波（贝叶斯滤波的预测–校正递归 [式 (3.3)](03_卡尔曼滤波与RTS平滑.md#eq-bayes-filter)、KF 的三条推导路径 [定理 3.2](03_卡尔曼滤波与RTS平滑.md#thm-kf)、一致性诊断 [第 3.5 节](03_卡尔曼滤波与RTS平滑.md#sec-consistency)）；[第 5.6 节](#sec-manifold-iekf) 用到[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的李群 $\boxplus/\boxminus$、指数/对数映射与左右雅可比。
>
> *一处要提前打招呼的前置*：本章后半（[定理 5.1](#thm-bell-cathey) 及其后的阻尼与线搜索讨论）会用到**高斯牛顿**这一优化方法，以及它的两个稳健化补丁（Levenberg–Marquardt 阻尼、Armijo 线搜索）。这些属于批量优化部 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的正题，本章并不预设读者已经学过：凡用到的，都在用到处就地写出那一步的更新式，读者按式子跟着走即可；要问“为什么这样迭代会收敛、阻尼参数怎么选”，则须等到 [第 12 章](12_批量非线性最小二乘与因子图优化.md)。之所以不把这一段推迟到那里，是因为“IEKF 收敛时就是在做一次高斯牛顿”这条结论*属于线性化路线自身的终点*，挪走它，本章就讲不完整。
>
> 记号沿用全卷统一约定：状态 $\mathbf{x}_k$；运动模型 $\mathbf{f}$、观测模型 $\mathbf{h}$；其雅可比 $\mathbf{F}=\partial\mathbf{f}/\partial\mathbf{x}|_{\hat{\mathbf{x}}_{k-1}}$、$\mathbf{H}=\partial\mathbf{h}/\partial\mathbf{x}|_{\check{\mathbf{x}}_k}$；输入 $\mathbf{u}_k$；观测噪声 $\mathbf{v}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v}})$、过程噪声 $\mathbf{w}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{w}})$；先验/预测记 $\check{(\cdot)}$、后验/校正记 $\hat{(\cdot)}$；状态协方差 $\mathbf{P}$（先验 $\check{\mathbf{P}}$、后验 $\hat{\mathbf{P}}$）；信息矩阵 $\boldsymbol{\Lambda}=\boldsymbol{\Sigma}^{-1}$；卡尔曼增益 $\mathbf{K}_k$；新息协方差 $\mathbf{S}_k$。字母 $\mathbf{R}$ 一律留给旋转矩阵，绝不用作观测噪声协方差。 *跨书雷区*：Barfoot [Barfoot, 2024] 用 $\mathbf{v}$ 记*输入*、$\mathbf{n}$ 记观测噪声、观测模型记 $\mathbf{g}$、$\mathbf{Q}/\mathbf{R}$ 记过程/观测协方差；十四讲 [高翔等, 2019] 的过程/观测协方差字母与 Barfoot *相反*。引用时按本书记号映射，不再逐处声明。

<a id="sec-ekf"></a>
## 高斯过非线性即失去高斯性：扩展卡尔曼滤波
要看清非线性到底带来什么麻烦，最省事的办法是取一个*一维*例子，把“先验、观测都是高斯，后验却偏斜”这件事直接算出来。

**立体相机测距：后验为何偏斜。** Barfoot [Barfoot, 2024] 的一维立体相机模型是个好标本：待估的是路标深度 $x$，观测是视差 $z$，二者关系 $z=\dfrac{fb}{x}+v$，其中 $v\sim\mathcal{N}(0,\sigma_v^2)$、$f$ 是焦距、$b$ 是基线。深度越大视差越小，$1/x$ 把线性彻底破坏。设先验 $p(x)=\mathcal{N}(\check{x},\check{P})$，贝叶斯后验为

<a id="eq-stereo-bayes"></a>

$$
p(x\mid z)=\frac{p(z\mid x)\,p(x)}{\int p(z\mid x)\,p(x)\,\mathrm{d}x},\qquad
  p(z\mid x)=\mathcal{N}\!\Big(\frac{fb}{x},\,\sigma_v^2\Big). \tag{5.1}
$$

先验高斯、似然也高斯，可它们的乘积因 $1/x$ 而**非对称（偏斜）**——被非线性观测拉向一侧，虽仍单峰，却不再是高斯。偏斜一出现，“报告哪一点作为估计”就有了分歧，两个此前重合的目标就此分家：

- **完全贝叶斯**：报告后验*均值* $\bar{x}=\mathbb{E}[x\mid z]$——它要那个一般算不出的分母积分；

- **最大后验（MAP）**：只找后验*众数*（峰所在），等价于最小化负对数后验

  <a id="eq-stereo-map"></a>

  $$
  \hat{x}_{\text{map}}=\arg\min_x\Big[\underbrace{\tfrac{1}{2\sigma_v^2}\big(z-\tfrac{fb}{x}\big)^2}_{-\ln p(z\mid x)}+\underbrace{\tfrac{1}{2\check{P}}(\check{x}-x)^2}_{-\ln p(x)}\Big]. \tag{5.2}
  $$

观测线性时众数恰是均值、二者一致（这正是上一部 KF 精确的原因）；观测非线性时**众数 $\ne$ 均值**，而众数偏离了真正的“平均位置”，所以 **MAP 作为对真值的估计是有偏的**。这个“均值 vs 众数”的分岔，是本章乃至整个非线性部的暗线：找众数的方法（MAP / 迭代线性化 / IEKF）与找均值的方法（蒙特卡洛 / sigma 点，[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）会一路分道扬镳。

要把“偏多少、准不准”说清楚，一个度量不够，得*两个*。其一是*均值误差*

<a id="eq-e-mean-def"></a>

$$
\hat{e}_{\text{mean}}(\hat{x})=\mathbb{E}_{XN}[\hat{x}-x_{\text{true}}]=\mathbb{E}_{XN}[\hat{x}]-\check{x}, \tag{5.3}
$$

下标 $XN$ 表示*同时*对先验抽真值 $x_{\text{true}}$、对噪声抽 $v$ 取期望（因 $x_{\text{true}}$ 独立于 $v$，故 $\mathbb{E}_{XN}[x_{\text{true}}]=\check{x}$）；它只量*偏差*。但 $\hat{e}_{\text{mean}}$ 单独不够——一个平凡到无用的估计器“直接报先验均值 $\hat{x}=\check{x}$”就能让 $\hat{e}_{\text{mean}}=0$，偏差为零却毫无信息。所以必须补第二个度量*均方误差* $\hat{e}_{\text{sq}}(\hat{x})=\mathbb{E}_{XN}[(\hat{x}-x_{\text{true}})^2]$，它把偏差与方差*合在一起*算（机器学习里的偏差–方差权衡），能把“塌回先验”这种零偏差、高方差的退化解揪出来。**两个度量都好，才算合格的估计器。**

把这两个度量放到一个具体数字上量一遍。取 $\check{x}=20$ m、$\check{P}=9$ m$^2$、$f=400$ px、$b=0.1$ m、$\sigma_v^2=0.09$ px$^2$，做 $10^6$ 次试验（每次从先验抽新 $x_{\text{true}}$、从观测模型抽新 $z$），MAP 给出 $\hat{e}_{\text{mean}}(\hat{x}_{\text{map}})\approx-33.0$ cm（一个小而非零的系统偏差）、$\hat{e}_{\text{sq}}(\hat{x}_{\text{map}})\approx4.41$ m$^2$ [Barfoot, 2024]。这里真值恰抽自估计器所用的先验尚且有偏；实务中先验并不准，偏差通常更大。留一个方法论提醒在此：**评判一个非线性滤波器之前，先问它逼近的是完整后验的*哪个方面***（均值？还是众数？）——目标不同，谈“谁更准”并不公平。

<a id="fig-map-bias-hist"></a>

![图 5.1](assets/fig_map_bias_hist.svg)

*图 5.1：立体相机 MAP 估计值在 $10^6$ 次试验下的直方图（每次从先验抽新 $x_{\text{true}}$、从观测模型抽新 $z$）：虚线为先验均值 $\check{x}$、实线为估计期望 $\mathbb{E}[\hat{x}_{\text{map}}]$，两者之差即偏差 $\hat{e}_{\text{mean}}\approx-33$cm（仿 Barfoot 重绘）。众数系统性偏离均值，这份偏差正是“找众数”类方法的固有代价；改去*找均值*的统计线性化路线（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）能把它压小。这里只说方向、不给数字：带具体数字的三方对照（找众数、找均值、变分）要到 [第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 才算得出来，因为它需要那一章的高斯变分推断作第三个参照物。*

**EKF：在当前最佳估计处把模型拉直。** 偏斜的后验既然算不动，最直接的对策是**把非线性拉直**：在一个工作点对 $\mathbf{f},\mathbf{h}$ 做一阶泰勒展开，用局部线性映射代替它们，于是上一部“高斯过线性仍高斯”的整套机器立刻复用。这就是扩展卡尔曼滤波（EKF）的全部念头，落到三步：*(i)* 约束置信度为高斯，*(ii)* 假设噪声高斯，*(iii)* *在当前最佳估计处*线性化模型，从而闭式完成贝叶斯滤波的积分 [Barfoot, 2024; 高翔等, 2019]。把运动/观测在工作点展开（噪声可藏在非线性内部，其雅可比折进等效协方差，记带撇号者 $\boldsymbol{\Sigma}_{\mathbf{w}}'$、$\boldsymbol{\Sigma}_{\mathbf{v}}'$；加性噪声时撇号即原协方差）：

<a id="eq-ekf-lin-f"></a>
<a id="eq-ekf-lin-h"></a>

$$
\begin{align*}
\mathbf{x}_k&\approx\check{\mathbf{x}}_k+\mathbf{F}(\mathbf{x}_{k-1}-\hat{\mathbf{x}}_{k-1})+\mathbf{w}_k',\quad
  \check{\mathbf{x}}_k=\mathbf{f}(\hat{\mathbf{x}}_{k-1},\mathbf{u}_k,\mathbf{0}),\quad
  \mathbf{F}=\left.\frac{\partial\mathbf{f}}{\partial\mathbf{x}_{k-1}}\right|_{\hat{\mathbf{x}}_{k-1},\mathbf{u}_k,\mathbf{0}}, \tag{5.4} \\
\mathbf{z}_k&\approx\check{\mathbf{z}}_k+\mathbf{H}(\mathbf{x}_k-\check{\mathbf{x}}_k)+\mathbf{v}_k',\quad
  \check{\mathbf{z}}_k=\mathbf{h}(\check{\mathbf{x}}_k,\mathbf{0}),\quad
  \mathbf{H}=\left.\frac{\partial\mathbf{h}}{\partial\mathbf{x}_k}\right|_{\check{\mathbf{x}}_k,\mathbf{0}}. \tag{5.5}
\end{align*}
$$

关键在工作点的选取：[式 (5.4)](#eq-ekf-lin-f) 在*上一步后验均值* $\hat{\mathbf{x}}_{k-1}$ 处展开、[式 (5.5)](#eq-ekf-lin-h) 在*本步预测均值* $\check{\mathbf{x}}_k$ 处展开——都取“当前手上最好的那一点”，因为真值不可知。展开之后，$p(\mathbf{x}_k\mid\mathbf{x}_{k-1},\mathbf{u}_k)$ 与 $p(\mathbf{z}_k\mid\mathbf{x}_k)$ 各退化为线性高斯，代入贝叶斯滤波 [式 (3.3)](03_卡尔曼滤波与RTS平滑.md#eq-bayes-filter)：积分项（高斯过线性映射仍高斯）给出预测先验 $\mathcal{N}(\check{\mathbf{x}}_k,\mathbf{F}\hat{\mathbf{P}}_{k-1}\mathbf{F}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}')$，再乘观测似然（两高斯归一化乘积）即得后验。整理即为：

<a id="prop-ekf"></a>

> [!NOTE]
> **命题 5.1：EKF 递归**
>
>
> <a id="eq-ekf-predict"></a>
> <a id="eq-ekf-correct"></a>
>
> $$
> \begin{align*}
> &\check{\mathbf{x}}_k=\mathbf{f}(\hat{\mathbf{x}}_{k-1},\mathbf{u}_k), &
>   &\check{\mathbf{P}}_k=\mathbf{F}\hat{\mathbf{P}}_{k-1}\mathbf{F}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}', \tag{5.6} \\
> &\mathbf{K}_k=\check{\mathbf{P}}_k\mathbf{H}^\top\big(\mathbf{H}\check{\mathbf{P}}_k\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}'\big)^{-1}, \\
> &\hat{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}_k\big(\mathbf{z}_k-\mathbf{h}(\check{\mathbf{x}}_k)\big), &
>   &\hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H})\check{\mathbf{P}}_k. \tag{5.8}
> \end{align*}
> $$
>
>
> 与线性高斯 KF（[定理 3.2](03_卡尔曼滤波与RTS平滑.md#thm-kf)）相比只差两处：*均值*改用非线性 $\mathbf{f},\mathbf{h}$ 传播，*协方差*改用雅可比 $\mathbf{F},\mathbf{H}$ 传播。一句话记忆——“EKF $=$ 把 KF 里的转移/观测矩阵换成线性化雅可比 $\mathbf{F},\mathbf{H}$，并用原非线性模型传均值” [高翔等, 2019]。

到这里，EKF 已经能跑。但“换成雅可比”这句话背后其实有一个更干净、也更能统摄全局的推导方式，值得单独拎出来——它会把 EKF 放进一个更大的家族里，也正是本部四条路线共同的起点。

<a id="sec-ggf"></a>
## 广义高斯滤波：所有高斯滤波器共用的总接口
[命题 5.1](#prop-ekf) 是“先线性化、再代入贝叶斯滤波”一路推下来的。换个次序会看得更透：*不先线性化*，而是一上来就假设“估计始终是高斯”，只用高斯的条件化来做校正。这条更干净的路，我们在推导 KF 的贝叶斯路径时已经走过一遍。

<a id="prop-ggf"></a>

> [!NOTE]
> **命题 5.2：广义高斯滤波：EKF 的更干净推导**
>
> 设预测先验为 $\mathcal{N}(\check{\mathbf{x}}_k,\check{\mathbf{P}}_k)$。把状态与最新观测写成一个*联合高斯* $\mathcal{N}\big([\boldsymbol{\mu}_{x,k};\boldsymbol{\mu}_{y,k}],[\boldsymbol{\Sigma}_{xx,k},\boldsymbol{\Sigma}_{xy,k};\boldsymbol{\Sigma}_{yx,k},\boldsymbol{\Sigma}_{yy,k}]\big)$， 其中 $\boldsymbol{\mu}_{x,k}=\check{\mathbf{x}}_k$、$\boldsymbol{\Sigma}_{xx,k}=\check{\mathbf{P}}_k$。观测已知后，按舒尔补对 $\mathbf{x}_k$ 条件化（[第 1.2.3 节](01_状态估计作为概率推断.md#sec-est-gauss-cond)），即得通用校正步 [Barfoot, 2024]
>
>
> <a id="eq-ggf"></a>
>
> $$
> \mathbf{K}_k=\boldsymbol{\Sigma}_{xy,k}\boldsymbol{\Sigma}_{yy,k}^{-1},\qquad
>   \hat{\mathbf{P}}_k=\check{\mathbf{P}}_k-\mathbf{K}_k\boldsymbol{\Sigma}_{xy,k}^\top,\qquad
>   \hat{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}_k(\mathbf{z}_k-\boldsymbol{\mu}_{y,k}). \tag{5.9}
> $$
>

这三行没有出现任何“线性化”——它只是舒尔补条件化的直接誊写。全部难点被逼到*三个矩*上：观测的均值 $\boldsymbol{\mu}_{y,k}$、观测协方差 $\boldsymbol{\Sigma}_{yy,k}$、状态–观测互协方差 $\boldsymbol{\Sigma}_{xy,k}$。**一处下标的说明，免得跨章对不上**：这里的 $y$ 指“模型输出的那个量”，也就是预测的观测 $\mathbf{y}=\mathbf{h}(\mathbf{x})$；后面 [第 8 章](08_集合表示：EnKF族与四路线选型.md) 等章把*同样*这三个矩写成 $\boldsymbol{\mu}_z,\boldsymbol{\Sigma}_{zz},\boldsymbol{\Sigma}_{xz}$（直接用观测的字母 $\mathbf{z}$）。两套下标指的是同一组对象，读到哪一套都按“预测观测的均值 / 它的协方差 / 它与状态的互协方差”去理解即可。除非 $\mathbf{h}$ 线性，这三个矩都无法精确算——因为“一个高斯过非线性，出来的一般不是高斯”，它的矩没有闭式。于是有一个干净的结论：

> ***用什么方法近似算 $\boldsymbol{\mu}_{y,k},\boldsymbol{\Sigma}_{yy,k},\boldsymbol{\Sigma}_{xy,k}$ 这三个矩，就决定了你得到哪一种高斯滤波器。***

[式 (5.9)](#eq-ggf) 因此是统一*所有*高斯滤波器的“总接口”：条件化的骨架人人共用，各家滤波器的差别只在“怎样估这三个矩”这一处。EKF 的答案是*线性化*——把 $\mathbf{h}$ 在 $\check{\mathbf{x}}_k$ 处一阶展开，于是 $\boldsymbol{\mu}_{y,k}\approx\mathbf{h}(\check{\mathbf{x}}_k)$、$\boldsymbol{\Sigma}_{yy,k}\approx\mathbf{H}\check{\mathbf{P}}_k\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}'$、$\boldsymbol{\Sigma}_{xy,k}\approx\check{\mathbf{P}}_k\mathbf{H}^\top$，代回 [式 (5.9)](#eq-ggf) 立刻退回 [命题 5.1](#prop-ekf)。

这个“总接口”视角不是我们独有的巧思，它在文献里有一个更响亮的名字。Särkkä 与 Svensson [S, 2023] 把它叫作*启用型线性化*（enabling linearization）：他们指出，几乎每一个“把后验递归地近似成高斯”的滤波器，骨子里都在做同样两步——*(1) 把运动与观测模型近似成仿射 $+$ 高斯噪声；(2) 套用卡尔曼滤波的预测–校正公式。* 因为第二步对所有滤波器*完全相同*，各家的唯一分野就落在第一步：**用什么方式把模型线性化**。EKF 用的是一阶泰勒展开——这只是最简单的一种“启用型线性化”。这一视角把话说到了本质：[命题 5.2](#prop-ggf) 里“怎样估那三个矩”与 Särkkä–Svensson 的“怎样把模型线性化”是同一件事的两种说法，而 EKF 的泰勒展开只是其中一个实例。下一节我们就把“让一个高斯过非线性”的办法系统地摆出来，看清 EKF 站在什么位置、还有哪些邻居——那几个邻居，正是本部另外三条路线的种子。

先把 EKF 这一条走到底时会撞上的墙点破，它同时是后面几节的分岔口：

> [!CAUTION]
> **陷阱：EKF 的三大缺陷：工作点偏差、只线性化一次、破坏马尔可夫性**
>
> EKF 并不保证对一般非线性系统够用，三个根本问题决定了后面每一节的去向 [Barfoot, 2024; 高翔等, 2019]：
>
> 1.  **工作点是估计均值而非真值**：线性化点取在 $\hat{\mathbf{x}}$ 而非未知的 $\mathbf{x}_{\text{true}}$。这“看似微小”的错位在强非线性下能让 EKF *剧烈发散*，常见后果是*有偏 $+$ 不一致*（报告的协方差比真实误差乐观，[第 3.5 节](03_卡尔曼滤波与RTS平滑.md#sec-consistency) 量化）。——治它要*迭代*地把工作点挪到更好的点，即 [第 5.4 节](#sec-iekf)。
>
> 2.  **只线性化一次**：EKF 在工作点展开一次就把后验算出，默认这个一阶近似在整个后验范围内都成立；离工作点远时一阶泰勒根本不成立。——要么迭代重线性化（[第 5.4 节](#sec-iekf)），要么干脆换一种“不靠泰勒”的过非线性办法（[第 5.3 节](#sec-three-methods) 引出的 [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)、[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）。
>
> 3.  **把马尔可夫结构写死进了估计器**：这里要分清两件常被混作一谈的事。*模型*的马尔可夫性是一条关于真实系统的条件独立假设，它成不成立与我们用什么算法无关，近似动不了它。被近似破坏的是另一件事——*估计器*只保留"当前时刻的一个高斯"，等于假定"过去对未来的全部影响都已经装进这个高斯里"；一旦线性化引入误差，这个假定就不再准确，而误差已经被折叠进当前协方差、无法回溯修正。**这种"只留当前一步"的结构一旦内建进滤波器就再也拿不掉**，这才是“批量优化是更干净的起点”的理论依据：批量保留整条轨迹，因而可以回头重新线性化。——它把线性化路线一路推到[第 5.7 节](#sec-lineage) 的谱系与 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的滤波–优化会师。
>
> 一句可操作的选型话：*若*非线性弱 $\to$ EKF 够用；*若*强非线性但可重线性化 $\to$ 迭代（IEKF）或改批量；*若*雅可比难求或模型非光滑 $\to$ 改走 sigma 点等免雅可比的路（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）。归根到底一句话：**“EKF 大致只是优化里的*一次*迭代”**——这句话本章后半会兑现成一条定理。

## 让一个高斯过非线性：三种办法，四条路线的种子

<a id="sec-three-methods"></a> <a id="sec-nonlin-pdf"></a>

[命题 5.2](#prop-ggf) 把一切高斯滤波器归到一个问题上：*怎样让一个高斯过非线性 $\mathbf{y}=\mathbf{g}(\mathbf{x})$，算出它的矩？* 这个问题有三种经典答案 [Barfoot, 2024]——蒙特卡洛、线性化、sigma 点。三者精度与代价各异，也正是本部四条路线的种子。本节只把*框架*立起来、看清 EKF 的邻居，各路线的深展留给后续各章。

**办法一：蒙特卡洛（以样本换精度，作基准）。** 从输入密度抽大量样本 $\mathbf{x}_i$，每个*精确*过非线性 $\mathbf{y}_i=\mathbf{g}(\mathbf{x}_i)$，再由变换后的样本算统计矩。大数定律保证样本数 $\to\infty$ 时收敛到真值。它几乎不挑条件：适用任意 PDF、任意非线性（不要求可微甚至连续）、不需 $\mathbf{g}$ 的解析式（黑箱也行），且是“anytime”算法（拿样本数换精度）。代价是低效，高维尤甚。有一个反例能一眼说清它为何比线性化更忠实：$x\sim\mathrm{Uniform}[0,1]$、$y=x^2$，输入均值 $1/2$ 过非线性给 $1/4$，但真实输出均值是 $\int_0^1 x^2\,\mathrm{d}x=1/3$——**输出的均值不等于输入均值过非线性**。蒙特卡洛能逼近这个 $1/3$，而下面的线性化不能。把“用样本表示分布”推到底、并配上重采样，就是[第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 的粒子滤波（第三条路线）。

**办法二：线性化（EKF 用的那一种）。** 均值*精确*过非线性、协方差过*线性化版本*，工作点取均值。它不准的根源有四层：*(i)* 高斯过非线性非高斯，只保前两阶矩、丢弃高阶；*(ii)* 用线性化近似真实输出协方差；*(iii)* 工作点常是估计均值而非真先验均值；*(iv)* 用输入均值过非线性近似输出均值，并不等于真输出均值。此外还要算雅可比（解析、数值，或——现代实现的主流——自动微分：让计算图对 $\mathbf{f},\mathbf{h}$ 反向求导，既免手推、又无有限差分的截断误差 [S, 2023]）。它也有独到之处：轻非线性 $+$ 高斯输入时简单快速，且若非线性局部可逆，则*整个过程可逆*（可由输出 PDF 过逆非线性精确恢复输入 PDF）——sigma 点变换就没有这个可逆性。

**办法三：sigma 点 / 无迹变换。** 不线性化、不求雅可比，而是用一组*确定性*采样点（sigma 点）表示输入高斯，各点精确过非线性，再由变换后的点重组矩 [Barfoot, 2024]。由 $\mathcal{N}(\boldsymbol{\mu}_x,\boldsymbol{\Sigma}_{xx})$（维度 $L$）生成 $2L+1$ 个点（Cholesky $\mathbf{L}\mathbf{L}^\top=\boldsymbol{\Sigma}_{xx}$，$\kappa$ 为用户参数）：

<a id="eq-sigma-points"></a>

$$
\mathbf{x}_0=\boldsymbol{\mu}_x,\quad
  \mathbf{x}_i=\boldsymbol{\mu}_x+\sqrt{L+\kappa}\,\mathrm{col}_i\mathbf{L},\quad
  \mathbf{x}_{i+L}=\boldsymbol{\mu}_x-\sqrt{L+\kappa}\,\mathrm{col}_i\mathbf{L},\quad i=1\dots L, \tag{5.10}
$$

配权 $\alpha_0=\tfrac{\kappa}{L+\kappa}$、$\alpha_i=\tfrac{1}{2(L+\kappa)}\,(i\ne0)$（和为 $1$，可验证 $\boldsymbol{\mu}_x=\sum_i\alpha_i\mathbf{x}_i$、$\boldsymbol{\Sigma}_{xx}=\sum_i\alpha_i(\mathbf{x}_i-\boldsymbol{\mu}_x)(\mathbf{x}_i-\boldsymbol{\mu}_x)^\top$）。各点过非线性 $\mathbf{y}_i=\mathbf{g}(\mathbf{x}_i)$，重组 $\boldsymbol{\mu}_y=\sum_i\alpha_i\mathbf{y}_i$、$\boldsymbol{\Sigma}_{yy}=\sum_i\alpha_i(\mathbf{y}_i-\boldsymbol{\mu}_y)(\mathbf{y}_i-\boldsymbol{\mu}_y)^\top$。它优于线性化的地方：免雅可比、只用基本线性代数（Cholesky/外积/求和）、成本与“数值雅可比的线性化”相当、也不要求 $\mathbf{g}$ 光滑。[式 (5.10)](#eq-sigma-points) 只是这一族里最朴素的一个；把它系统化为无迹/容积/高斯–厄米求积规则、并证明它其实是“统计线性化”的特例，是第二条路线的正题，留给[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)。（“unscented”这名字源自 Julier 的一个玩笑，与某款“无香型”除臭剂同词 [Barfoot, 2024]。）

下面这个例子把三种办法放在同一非线性上算一遍，一眼看清线性化输在哪里——它也是“为什么需要另外几条路线”的最短论据。

<a id="ex-three-methods"></a>

> [!TIP]
> **例 5.1：$f(x)=x^2$：三法对比，看清线性化为何过自信**
>
> 输入 $\mathcal{N}(\mu_x,\sigma_x^2)$。 *蒙特卡洛/精确*：$y=(\mu_x+\delta x)^2=\mu_x^2+2\mu_x\delta x+\delta x^2$，用高斯矩 $\mathbb{E}[\delta x]=0,\ \mathbb{E}[\delta x^2]=\sigma_x^2,\ \mathbb{E}[\delta x^3]=0,\ \mathbb{E}[\delta x^4]=3\sigma_x^4$：
>
>
> $$
> \mu_y=\mu_x^2+\sigma_x^2,\qquad \sigma_y^2=4\mu_x^2\sigma_x^2+2\sigma_x^4.
> $$
>
>
> *线性化*：$y\approx\mu_x^2+2\mu_x\delta x$，得 $\mu_y=\mu_x^2$、$\sigma_y^2=4\mu_x^2\sigma_x^2$。两相对比：**线性化均值有偏（漏了 $\sigma_x^2$）、方差偏小（过自信，漏了 $2\sigma_x^4$）**——它算出的协方差比真实的小，正对应 [第 3.5 节](03_卡尔曼滤波与RTS平滑.md#sec-consistency) 说的“不一致/过自信”。 *sigma 点*（$L=1$，三点 $x_0=\mu_x$、$x_{1,2}=\mu_x\pm\sqrt{1+\kappa}\,\sigma_x$）：重组得 $\mu_y=\mu_x^2+\sigma_x^2$（*与 $\kappa$ 无关，恰等真值*）、$\sigma_y^2=4\mu_x^2\sigma_x^2+\kappa\sigma_x^4$。**取 $\kappa=2$ 时 $\sigma_y^2=4\mu_x^2\sigma_x^2+2\sigma_x^4$，与真值完全相同。** 为什么是 $\kappa=2$？因为 $\kappa$ 缩放点到均值的距离，不影响前三阶矩（均值、方差、零偏度），只调四阶矩；令 sigma 点的四阶矩 $=$ 高斯真实峰度 $3\sigma_x^4$，解出 $\kappa=2$（一维高斯）。结论：*要捕获真均值，sigma 点优于线性化；而变换后 PDF 非高斯，其均值 $\ne$ 众数*——这最后半句，正是下一节要把 EKF“找众数”与 sigma 点“找均值”分成两条支线的伏笔。

至此框架已立。三种办法在非线性部里各自长成一条路线：*线性化*就是本章（第一条）；*sigma 点 / 矩匹配*长成[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)（第二条），并会证明泰勒与矩匹配都是“统计线性回归”的特例；*样本*长成[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)（第三条）；再加上专治高维的*集合*表示（[第 8 章](08_集合表示：EnKF族与四路线选型.md)，第四条）。[例 5.1](#ex-three-methods) 已经点破：线性化过自信，是这条路线的软肋。本章接下来不换路线，而是把线性化这一条*做到极致*——既然一次线性化不够，那就迭代它。

<a id="sec-iekf"></a>
## 迭代扩展卡尔曼滤波：把工作点挪到更好的点
回到 EKF 三大缺陷之首：*工作点取在先验均值 $\check{\mathbf{x}}_k$，而它未必靠近真后验的众数*。[命题 5.2](#prop-ggf) 那个更干净的推导恰好给了修补它的入口——那里我们把观测在*固定*工作点 $\check{\mathbf{x}}_k$ 展开；如果换成*任意*工作点 $\mathbf{x}_{\text{op}}$，校正步会多出一个“搬移项”，而 $\mathbf{x}_{\text{op}}$ 本身可以被反复更新到更好的位置。把观测在任意 $\mathbf{x}_{\text{op}}$ 线性化、并反复令 $\mathbf{x}_{\text{op}}\leftarrow\hat{\mathbf{x}}_k$ 重新线性化，就是*迭代 EKF*（IEKF） [Barfoot, 2024]：

<a id="eq-iekf"></a>

$$
\hat{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}_k\big(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_{\text{op}})-\mathbf{H}(\check{\mathbf{x}}_k-\mathbf{x}_{\text{op}})\big),\qquad
  \mathbf{x}_{\text{op}}\leftarrow\hat{\mathbf{x}}_k. \tag{5.11}
$$

首次取 $\mathbf{x}_{\text{op}}=\check{\mathbf{x}}_k$ 时搬移项为零，[式 (5.11)](#eq-iekf) 退回 EKF——即 **EKF $=$ IEKF 的第一次迭代**；协方差只在均值收敛后算一次。

[式 (5.11)](#eq-iekf) 的紧凑写法在工程实现上极易漏掉一项，值得把完整式子摆出来。以 $\hat{\mathbf{x}}^{(0)}=\check{\mathbf{x}}_k$ 初始化，$j=0,1,\dots$，完整迭代为 [Barfoot, 2024; Bell et al., 1993]

<a id="eq-iekf-full"></a>

$$
\hat{\mathbf{x}}^{(j+1)}=\check{\mathbf{x}}_k+\mathbf{K}^{(j)}\Big[\mathbf{z}_k-\mathbf{h}(\hat{\mathbf{x}}^{(j)})-\underbrace{\mathbf{H}^{(j)}\big(\check{\mathbf{x}}_k-\hat{\mathbf{x}}^{(j)}\big)}_{\text{先验搬移项}}\Big],\quad
  \mathbf{K}^{(j)}=\check{\mathbf{P}}_k\mathbf{H}^{(j)\top}\big(\mathbf{H}^{(j)}\check{\mathbf{P}}_k\mathbf{H}^{(j)\top}+\boldsymbol{\Sigma}_{\mathbf{v}}\big)^{-1}, \tag{5.12}
$$

其中 $\mathbf{H}^{(j)}=\partial\mathbf{h}/\partial\mathbf{x}|_{\hat{\mathbf{x}}^{(j)}}$。**先验搬移项 $-\mathbf{H}^{(j)}(\check{\mathbf{x}}_k-\hat{\mathbf{x}}^{(j)})$ 不可省**：它的作用是把先验从“以 $\check{\mathbf{x}}_k$ 为均值”搬到当前工作点 $\hat{\mathbf{x}}^{(j)}$ 的线性化坐标系下——因为每次迭代都在新的 $\hat{\mathbf{x}}^{(j)}$ 处重新展开，而先验的信息仍挂在原来的 $\check{\mathbf{x}}_k$ 上，两者的落差必须补回来。$j=0$ 时 $\hat{\mathbf{x}}^{(0)}=\check{\mathbf{x}}_k$ 使该项为零、[式 (5.12)](#eq-iekf-full) 退回 EKF（再次印证 EKF $=$ IEKF 首次迭代）；*若漏写此项*，每次迭代都会“忘记先验”，把后验越拉越偏，最终收敛到一个只顾观测、不认先验的错解。收敛后协方差只算一次：$\hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}^{(j^\star)}\mathbf{H}^{(j^\star)})\check{\mathbf{P}}_k$，用的是收敛点 $j^\star$ 处的雅可比。

这个“反复在更好的点重新线性化”的动作看着像个工程 trick，但它其实有精确的优化身份——它把 EKF 的一步，补成了一个时间步内的*完整*优化。这正是下一节要坐实的事，也是本章的焊点。

<a id="sec-iekf-gn"></a>
## IEKF 就是高斯牛顿：滤波与优化的第一次握手
[第 5.4 节](#sec-iekf) 反复说 IEKF“逼近众数”，却还没说清*凭什么*。本节补上这个“为什么”，并且它的答案会把两个此前互不相干的世界——递归贝叶斯滤波与批量非线性优化——第一次接到一起。这是本章脉络的骨干节点。

**先看一次线性化为何常常不够。** 取观测 $h(x)=\arctan(x)$。若先验均值落在 $\check{x}=5$，那里的斜率 $H=1/(1+25)\approx0.038$ 极平——雅可比几乎为零，意味着“再大的新息也几乎推不动估计”，EKF 一步更新后 $\hat{x}$ 基本还赖在 $5$ 附近动弹不得。可真后验的众数也许在 $x=1$ 附近，那里 $H=1/2$，线性化质量好得多 [Barfoot, 2024]。EKF 的问题不在公式，而在*它把雅可比求在了一个坏点上*。IEKF 的迭代正是反复挪到新的、更好的点重新求雅可比，逐步逼近众数。下面证明：这个“逐步逼近”不是模糊的直觉，而恰好是高斯牛顿法。

<a id="thm-bell-cathey"></a>

> [!WARNING]
> **定理 5.1：Bell–Cathey：IEKF $=$ 对单步 MAP 做高斯牛顿**
>
> 在加性高斯观测 $\mathbf{z}_k=\mathbf{h}(\mathbf{x}_k)+\mathbf{v}_k$、$\mathbf{v}_k\sim\mathcal{N}(\boldsymbol{0},\boldsymbol{\Sigma}_{\mathbf{v}})$ 下，IEKF 迭代 [式 (5.12)](#eq-iekf-full) 与对*单步*负对数后验
>
>
> <a id="eq-iekf-cost"></a>
>
> $$
> J(\mathbf{x})=\tfrac12\big\|\mathbf{x}-\check{\mathbf{x}}_k\big\|_{\check{\mathbf{P}}_k^{-1}}^2+\tfrac12\big\|\mathbf{z}_k-\mathbf{h}(\mathbf{x})\big\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2 \tag{5.13}
> $$
>
>
> 做高斯牛顿（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）**逐式相同**。故 IEKF 若收敛，其定点是该单步 MAP 目标的一阶驻点（众数），与 [第 5.4 节](#sec-iekf) 的“IEKF $\to$ 众数”一致 [Bell et al., 1993; Barfoot, 2024]。

> [!NOTE]
> **证明**
>
> 设 Cholesky 分解 $\mathbf{L}_P\mathbf{L}_P^\top=\check{\mathbf{P}}_k$、$\mathbf{L}_R\mathbf{L}_R^\top=\boldsymbol{\Sigma}_{\mathbf{v}}$，把 [式 (5.13)](#eq-iekf-cost) 写成堆叠残差的平方 $J=\tfrac12\|\mathbf{r}(\mathbf{x})\|^2$，其中
>
>
> $$
> \mathbf{r}(\mathbf{x})=\begin{bmatrix}\mathbf{L}_P^{-1}(\mathbf{x}-\check{\mathbf{x}}_k)\\[2pt] \mathbf{L}_R^{-1}\big(\mathbf{z}_k-\mathbf{h}(\mathbf{x})\big)\end{bmatrix},\qquad
>   \mathbf{J}_r^{(j)}=\frac{\partial\mathbf{r}}{\partial\mathbf{x}}\Big|_{\hat{\mathbf{x}}^{(j)}}=\begin{bmatrix}\mathbf{L}_P^{-1}\\[2pt] -\mathbf{L}_R^{-1}\mathbf{H}^{(j)}\end{bmatrix}.
> $$
>
>
> 上半块是先验残差（把状态偏离先验白化），下半块是观测残差（把新息白化）。于是 GN 的近似 Hessian 为 $\mathbf{J}_r^{(j)\top}\mathbf{J}_r^{(j)}=\check{\mathbf{P}}_k^{-1}+\mathbf{H}^{(j)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}^{(j)}$——正是先验信息加观测信息。高斯牛顿步 $\boldsymbol{\Delta}^{(j)}=-(\mathbf{J}_r^\top\mathbf{J}_r)^{-1}\mathbf{J}_r^\top\mathbf{r}(\hat{\mathbf{x}}^{(j)})$ 展开为
>
>
> $$
> \boldsymbol{\Delta}^{(j)}=-\big(\check{\mathbf{P}}_k^{-1}+\mathbf{H}^{(j)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}^{(j)}\big)^{-1}\Big[\check{\mathbf{P}}_k^{-1}(\hat{\mathbf{x}}^{(j)}-\check{\mathbf{x}}_k)-\mathbf{H}^{(j)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\big(\mathbf{z}_k-\mathbf{h}(\hat{\mathbf{x}}^{(j)})\big)\Big].
> $$
>
>
> 对中间的信息矩阵之逆用矩阵求逆引理（SMW，[第 1 章](01_状态估计作为概率推断.md)），可得两条恒等式
>
>
> $$
> \big(\check{\mathbf{P}}_k^{-1}+\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}\big)^{-1}\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}=\mathbf{K},\qquad
>   \big(\check{\mathbf{P}}_k^{-1}+\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}\big)^{-1}\check{\mathbf{P}}_k^{-1}=\mathbf{I}-\mathbf{K}\mathbf{H},
> $$
>
>
> 其中 $\mathbf{K}$ 同 [式 (5.12)](#eq-iekf-full) 的增益。把这两条代入 $\boldsymbol{\Delta}^{(j)}$，并用 $\hat{\mathbf{x}}^{(j+1)}=\hat{\mathbf{x}}^{(j)}+\boldsymbol{\Delta}^{(j)}$，整理即得
>
>
> $$
> \hat{\mathbf{x}}^{(j+1)}=\check{\mathbf{x}}_k+\mathbf{K}^{(j)}\big[\mathbf{z}_k-\mathbf{h}(\hat{\mathbf{x}}^{(j)})-\mathbf{H}^{(j)}(\check{\mathbf{x}}_k-\hat{\mathbf{x}}^{(j)})\big],
> $$
>
>
> ——正是 [式 (5.12)](#eq-iekf-full)，且先验搬移项自然从 $\check{\mathbf{P}}_k^{-1}(\hat{\mathbf{x}}^{(j)}-\check{\mathbf{x}}_k)$ 那一项里长出来。0189END

> [!TIP]
> **洞见**
>
> **IEKF 的本质不是“多做几次 EKF 更新”，而是“在 MAP 目标 [式 (5.13)](#eq-iekf-cost) 上做高斯牛顿”。** 每次迭代改善的是*线性化点的质量*，而不是往后验里注入更多信息——所以**收敛点与最大迭代数 $J_{\max}$ 无关**（在凸邻域里始终收敛到同一个 MAP 解），$J_{\max}$ 只决定“能不能到达”。最终协方差由收敛点的 Hessian 一次定死：$\hat{\mathbf{P}}_k^{-1}=\check{\mathbf{P}}_k^{-1}+\mathbf{H}^{(j^\star)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}^{(j^\star)}$。由此有一个可操作的推论：先验若已准（$\check{\mathbf{x}}_k$ 近众数），一次迭代足矣、退回 EKF；先验差或观测强非线性时，多迭代才显著改善。这也解释了 FAST-LIO2 把 `max_iteration` 默认设成 $3$–$4$——激光点到面残差在配准良好后已近线性，再迭代无收益 [Xu et al., 2022]。Bell 更进一步证明*迭代平滑 $=$ 整条轨迹的高斯牛顿* [Bell, 1994]，这是本章末“IEKF $=$ 单步、BA $=$ 全步”谱系（[式 (5.15)](#eq-iekf-bridge)）的理论基石。

> [!CAUTION]
> **陷阱：概念误区：把 IEKF 迭代当成“多次利用同一观测”**
>
> 一个诱人的错想法：“IEKF 对同一个 $\mathbf{z}_k$ 更新了 $J_{\max}$ 次，信息被用了 $J_{\max}$ 倍，协方差应当越缩越小。” 并非如此。由上面的洞见，$J_{\max}$ 次迭代收敛到的定点*与 $J_{\max}$ 无关*（凸条件下始终是同一个 MAP 解），迭代次数只影响*能否到达*、不影响到达后的协方差；最终协方差只由收敛点的 Hessian 一次决定，绝不按迭代次数累乘。若真按次数累乘，那就等于“用一条观测人为制造 $J_{\max}$ 倍信息”，是典型的过自信病。**迭代改善的是线性化点，不是信息量**——这一句请记牢。

**阻尼与线搜索：当纯高斯牛顿不收敛。** 既然 IEKF 就是高斯牛顿，优化里对付 GN 不收敛的两套标准补丁便可原样搬来 [Barfoot, 2024]：

- **LM–IEKF**（Levenberg–Marquardt 化）：在近似 Hessian 上加阻尼 $\mathbf{A}_\lambda^{(j)}=\check{\mathbf{P}}_k^{-1}+\mathbf{H}^{(j)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}^{(j)}+\lambda\mathbf{I}$；$\lambda$ 大时趋最速下降（小步稳），$\lambda$ 小时趋纯 GN（大步快），按代价升降自适应调整（接受步就缩小 $\lambda$、拒绝步就放大 $\lambda$）。

- **线搜索 IEKF**：求出 GN 方向 $\boldsymbol{\Delta}^{(j)}$ 后取 $\hat{\mathbf{x}}^{(j+1)}=\hat{\mathbf{x}}^{(j)}+\alpha\boldsymbol{\Delta}^{(j)}$，让步长 $\alpha\in(0,1]$ 满足 Armijo 充分下降条件，否则回溯 $\alpha\leftarrow\alpha/2$。

这两套补丁与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 LM / 线搜索*是同一套东西*——又一次印证“IEKF 就是优化”。收敛判据也照优化的惯例：状态增量 $\|\hat{\mathbf{x}}^{(j+1)}-\hat{\mathbf{x}}^{(j)}\|<\varepsilon$ 或代价相对下降小于阈值，工程上常把 $J_{\max}$ 设成 $3$–$5$。

值得点一句的是，若把 [式 (5.12)](#eq-iekf-full) 里的*解析*线性化换成[第 5.3 节](#sec-three-methods) 的*sigma 点*来估等效雅可比，就得到**迭代 sigma 点滤波**（iterated sigma-point Kalman filter，文献缩写 **ISPKF**；本书后文出现这个缩写时，指的就是这里这一条）——它与 [定理 5.1](#thm-bell-cathey) 对偶，收敛到后验的*均值*而非众数（根源在 [例 5.1](#ex-three-methods)：sigma 点近似的是期望积分、对应均值，泰勒近似的是点处梯度、对应众数）。García-Fernández 等把这一差异系统化为“迭代后验线性化滤波” [Garc'i, 2015]，它属于第二条路线的正题，留待[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 展开。这里只需记住：**同是“迭代改进线性化点”，用泰勒就走向众数、用矩匹配就走向均值**——两条路线在“迭代到收敛”这件事上是一体两面。

<a id="sec-manifold-iekf"></a>
## 流形 IEKF：把迭代抬到李群上
机器人状态里最要紧的量——姿态、位姿——并不住在欧氏空间，而住在李群 $\mathrm{SO}(3)$、$\mathrm{SE}(3)$、$\mathrm{SE}_2(3)$ 上。这时 [式 (5.12)](#eq-iekf-full) 里的“减法” $\check{\mathbf{x}}_k-\hat{\mathbf{x}}^{(j)}$ 与“加法” $\check{\mathbf{x}}_k+\mathbf{K}(\cdots)$ 都不再合法：两个旋转矩阵相减不是旋转矩阵，把一个切空间向量直接加到群元上会跑出流形。补救办法是把加减换成[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 $\boxplus/\boxminus$（右扰动约定下 $\mathbf{x}\boxplus\mathbf{u}=\mathbf{x}\cdot\mathrm{Exp}(\mathbf{u})$，$\boxminus$ 为其逆），让每一步扰动都在切空间里做、再*收回*流形。

He、Xu 与 Zhang 的 IKFoM（Iterated Kalman Filter on Manifold） [He et al., 2021] 给出了这套迭代的规范形式。误差态记 $\delta\mathbf{x}^{(j)}\triangleq\mathbf{x}\boxminus\hat{\mathbf{x}}^{(j)}$，与欧氏 IEKF 相比多出一个**流形曲率雅可比** $\mathbf{J}^{(j)}$——它的职责是把切空间扰动从当前工作点 $\hat{\mathbf{x}}^{(j)}$ 搬到先验工作点 $\check{\mathbf{x}}_k$（在欧氏空间里这个“搬运”是恒等映射，正因流形有曲率才需要它）。高斯牛顿增量为

<a id="eq-ikfom-gn"></a>

$$
\delta^{(j+1)}=-\big(\mathbf{J}^{(j)\top}\check{\mathbf{P}}_k^{-1}\mathbf{J}^{(j)}+\mathbf{H}^{(j)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}^{(j)}\big)^{-1}\Big[\mathbf{J}^{(j)\top}\check{\mathbf{P}}_k^{-1}\big(\hat{\mathbf{x}}^{(j)}\boxminus\check{\mathbf{x}}_k\big)+\mathbf{H}^{(j)\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\big(\mathbf{h}(\hat{\mathbf{x}}^{(j)})-\mathbf{z}_k\big)\Big], \tag{5.14}
$$

随后 $\hat{\mathbf{x}}^{(j+1)}=\hat{\mathbf{x}}^{(j)}\boxplus\delta^{(j+1)}$，收敛后 $\hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}\mathbf{H})\,\mathbf{J}^{-1}\check{\mathbf{P}}_k\mathbf{J}^{-\top}$。对 $\mathrm{SO}(3)$，$\mathbf{J}^{(j)}$ 是先验残差 $(\hat{\mathbf{x}}^{(j)}\boxplus\boldsymbol{\delta})\boxminus\check{\mathbf{x}}_k$ 对 $\boldsymbol{\delta}$ 的导数，由 $\mathrm{Log}\big(\mathrm{Exp}(\mathbf{u})\mathrm{Exp}(\boldsymbol{\delta})\big)\approx\mathbf{u}+\mathbf{J}_r^{-1}(\mathbf{u})\,\boldsymbol{\delta}$，它就是 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的*右*雅可比之逆 $\mathbf{J}_r^{-1}$ 在 $\mathbf{u}=\hat{\mathbf{x}}^{(j)}\boxminus\check{\mathbf{x}}_k$ 处的值（协方差式里的 $\mathbf{J}^{-1}$ 因而是 $\mathbf{J}_r(\mathbf{u})$）。为什么是右而不是左，本书自己的约定就能定死：这里的 $\boxplus$ 取 $\mathbf{x}\boxplus\mathbf{u}=\mathbf{x}\cdot\mathrm{Exp}(\mathbf{u})$，扰动乘在*右*边、量在机体系，而 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 已经把“机体系配右雅可比、世界系配左雅可比”立成铁律。读到以左雅可比写成的文献时不必两头猜，用 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 给的恒等式 $\mathbf{J}_l=\mathbf{R}\mathbf{J}_r$（取逆即 $\mathbf{J}_l^{-1}=\mathbf{J}_r^{-1}\mathbf{R}^\top$，其中 $\mathbf{R}=\mathrm{Exp}(\mathbf{u})$）换算即可，两者精确互通。关键的对照是：在 $\mathbb{R}^n$ 上 $\mathbf{J}=\mathbf{I}$、$\boxminus$ 退回减、$\boxplus$ 退回加，[式 (5.14)](#eq-ikfom-gn) 就*原样退回*欧氏 IEKF [式 (5.12)](#eq-iekf-full)——流形版并没有换一套数学，只是给欧氏 IEKF 补上了“在弯曲空间里做加法”的代价，这个代价就是 $\mathbf{J}$。**略去它（误当 $\mathbf{J}=\mathbf{I}$）会在大角度更新时引入系统误差。**

IKFoM 是 FAST-LIO / FAST-LIO2 的核心 [Xu et al., 2021; Xu et al., 2022]：用户只需填 $\mathbf{f},\ \partial\mathbf{f}/\partial\mathbf{x},\ \partial\mathbf{f}/\partial\mathbf{w},\ \mathbf{h},\ \partial\mathbf{h}/\partial\mathbf{x}$，模板自动处理 $\boxplus/\boxminus$ 与曲率雅可比 $\mathbf{J}$。它之所以能实时，还靠一个信息形式的增益 $\mathbf{K}=(\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}+\check{\mathbf{P}}_k^{-1})^{-1}\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$——它的复杂度只随状态维 $n\approx23$ 增长，而不随测量维 $m\sim10^3$–$10^4$（一帧成千上万个激光点）增长，这正是[命题 3.1](03_卡尔曼滤波与RTS平滑.md#prop-info-filter) 的信息形式“校正即相加、免大矩阵求逆”在流形迭代上的落地。

必须把边界划清：本节只做到“把欧氏 IEKF 的迭代用 $\boxplus/\boxminus$ 抬上流形”这一步——它仍是 [定理 5.1](#thm-bell-cathey) 那条线性化路线，只是加减换了记号。真正利用流形*几何结构*的滤波器——误差态卡尔曼滤波（ESKF）、群仿射系统与不变卡尔曼滤波（InEKF）、等变滤波（EqF），它们的误差动力学*自治于状态*、从而带来一致性与收敛半径的实质改善——是另一个主题，留给流形部系统展开（[第 9 章](09_误差状态卡尔曼滤波.md)、[第 10 章](10_不变卡尔曼滤波与流形滤波族.md)）。换句话说：[式 (5.14)](#eq-ikfom-gn) 回答的是“怎样在流形上*做*迭代”，流形部回答的是“怎样选一个让误差活得更漂亮的*几何*”。

<a id="sec-lineage"></a>
## 从 EKF 到 BA：线性化路线的谱系
把本章的几步串起来，会看到一条比“又一个滤波器”深得多的线索。[定理 5.1](#thm-bell-cathey) 说 IEKF 是对*单步*负对数后验做高斯牛顿。那么很自然要问：如果不止对单步、而是对*整条轨迹*的联合负对数后验做高斯牛顿，会得到什么？答案是[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的光束法平差（Bundle Adjustment, BA）/全图 SLAM。于是 IEKF 与 BA 并非两种东西，而是同一个优化在“保留多少历史”上的两个端点。

把这条谱系写全 [Barfoot, 2024; Xu et al., 2022]：

<a id="eq-iekf-bridge"></a>

$$
\underbrace{\text{EKF}}_{\text{单步、一次线性化}}\ \subset\ \underbrace{\text{IEKF}}_{\text{单步、迭代 GN（\cref{thm:bell-cathey}）}}\ \subset\ \underbrace{\text{SWF/MHE}}_{\text{窗口 GN}}\ \subset\ \underbrace{\text{BA / 全图 SLAM}}_{\text{全轨迹 GN}}. \tag{5.15}
$$

四者只差一个参数——*窗口大小* $N$，也就是“保留多少历史来重线性化”。$N=1$、只迭代校正步，就是 IEKF；$N=5$–$20$ 的滑动窗口，就是滑窗滤波（SWF）/滚动时域估计（MHE），VINS-Mono 等滑窗方法走的是这一格；$N\to\infty$、保留整条轨迹，就是离线全局 BA。窗口越大，能重线性化的历史越多，精度与一致性越好，但算力、内存、延迟也越高。这把“滤波还是优化”从一道二选一题，升级成*一条可连续调节的谱*：MSCKF 不过是保留若干相机位姿、把特征投影到零空间消去的*部分联合* EKF（窗口内的位姿一同更新，但每次只线性化一次、不迭代），FAST-LIO2 不过是 $23$ 维流形上的*单步* MAP [Xu et al., 2022; Mourikis et al., 2007]。“滤波 vs 优化”的工程取舍，部末[第 8.8 节](08_集合表示：EnKF族与四路线选型.md#sec-filter-vs-opt) 会正式收口。

[式 (5.15)](#eq-iekf-bridge) 在本章只是*预告*：它把递归滤波与批量优化第一次挂上钩，但“$\subset$”这个符号背后的等价关系还欠一个证明。这个证明是批量优化部的正题——[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 会证明“把非线性 RTS 平滑*迭代*到收敛，恰等于对整条轨迹做批量 MAP/高斯牛顿”（IEKS $\equiv$ 批量 MAP），从而把 [式 (5.15)](#eq-iekf-bridge) 中 SWF/MHE 那一格坐实；而窗口收缩时“边缘化最旧状态 $=$ 在保留变量上留一个先验块”的可执行实现，则在[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 的因子图/Bayes 树里给出。本章只需读者带走一句话：**线性化滤波的极限，就是批量优化。**

> [!TIP]
> **洞见**
>
> **本质收敛：线性化路线的尽头，是“迭代改进线性化点”。** 回看整章：EKF 在一个点线性化一次；IEKF 迭代地把这个点挪到更好的位置（[定理 5.1](#thm-bell-cathey)）；SWF/BA 则在整条轨迹上迭代地重线性化（[式 (5.15)](#eq-iekf-bridge)）。贯穿始终的，是同一个动作——*不断改进线性化点，直到收敛*。而这个动作并不为线性化路线所独有：第二条路线（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 的统计线性化）把线性化点从先验迭代改到后验，走的是同一个套路，只是把“泰勒展开”换成了“矩匹配”；批量优化部的高斯牛顿更是明摆着在做同一件事。三条数学血统不同的路径——泰勒线性化（本章）、统计线性化（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）、批量高斯牛顿（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）——在“迭代改进线性化点直到收敛”这一点上殊途同归。这份“同归”会在[第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 用一张三路径对照表正式收口。所有这些方法，归根到底都在近似同一个东西：[第 1 章](01_状态估计作为概率推断.md) 立下的那一步条件化——它们的全部差别，只在于*怎样表示并传播那份不确定度*。本章这三条路都作了同一个选择：把后验按高斯记账，只追前两阶矩；下一部会看到不作这个选择的路线（粒子与集合），那时“表示”这个自由度才真正打开。

## 本章小结

本章沿一条主线走完了非线性滤波的第一条路线——线性化：

- **起点**：高斯过*非线性*即失去高斯性，后验偏斜、均值 $\ne$ 众数（[式 (5.1)](#eq-stereo-bayes)），精确贝叶斯滤波的积分随之算不动。这逼出“找众数”与“找均值”两条支线，也逼出本部四条路线。

- **EKF**（[命题 5.1](#prop-ekf)）：在当前最佳估计处一阶泰勒展开，让上一部的高斯机器复用；**广义高斯滤波**（[命题 5.2](#prop-ggf)）把它抬成“所有高斯滤波器共用的总接口”——差别只在“怎样估观测的三个矩”，EKF 的答案是线性化，Särkkä–Svensson 称之为“启用型线性化”的一个实例。

- **三种过非线性的办法**（[第 5.3 节](#sec-three-methods)）：蒙特卡洛、线性化、sigma 点，是本部四条路线的种子；[例 5.1](#ex-three-methods) 点破线性化过自信，为其余路线埋因。

- **IEKF**（[式 (5.12)](#eq-iekf-full)）：迭代地把工作点挪到更好的点，先验搬移项不可省。

- **焊点**（[定理 5.1](#thm-bell-cathey)）：IEKF $=$ 对单步 MAP 做高斯牛顿——这是本书证明此事的*唯一权威处*。由此，阻尼/线搜索与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的优化补丁通用，收敛点与迭代次数无关。

- **流形 IEKF**（[式 (5.14)](#eq-ikfom-gn)）：用 $\boxplus/\boxminus$ 把迭代抬上李群，是 FAST-LIO2 的核心；真正利用几何结构的不变滤波留给流形部。

- **谱系**（[式 (5.15)](#eq-iekf-bridge)）：EKF $\subset$ IEKF $\subset$ SWF/MHE $\subset$ BA，只差窗口大小 $N$；线性化滤波的极限就是批量优化，批量优化部予以严格接合。

一句话带走：**线性化路线，就是“把非线性在一个点拉直、让高斯滤波复用”，而把这个点*迭代*到最好，你手里的 IEKF 已经是一台单步优化器了。**

> [!WARNING]
> **练习**
>
> 1.  对观测 $h(x)=\tfrac{fb}{x}$（立体相机视差–深度），写出 $H=\partial h/\partial x$，并讨论 $x$ 较小时线性化误差为何变大。（要点：$H=-fb/x^2$，$x$ 小则曲率大、一阶泰勒失效。）
>
> 2.  由 [命题 5.2](#prop-ggf) 出发，把观测设为线性 $\mathbf{z}=\mathbf{C}\mathbf{x}+\mathbf{v}$，验证 $\boldsymbol{\mu}_y=\mathbf{C}\check{\mathbf{x}}$、$\boldsymbol{\Sigma}_{yy}=\mathbf{C}\check{\mathbf{P}}\mathbf{C}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}$、$\boldsymbol{\Sigma}_{xy}=\check{\mathbf{P}}\mathbf{C}^\top$，从而 [式 (5.9)](#eq-ggf) 退回线性 KF（[定理 3.2](03_卡尔曼滤波与RTS平滑.md#thm-kf)）。
>
> 3.  把 $\mathcal{N}(\mu_x,\sigma_x^2)$ 过 $f(x)=x^3$，分别用线性化与 sigma 点（含均值点）求输出均值，说明线性化为何漏掉与 $\sigma_x^2$ 有关的项。（提示：用 $\mathbb{E}[\delta x^4]=3\sigma_x^4$。）
>
> 4.  说明取 $\mathbf{x}_{\text{op}}=\check{\mathbf{x}}_k$ 时 IEKF 首次迭代恰为 EKF（把它代入 [式 (5.12)](#eq-iekf-full)，确认先验搬移项为零）。
>
> 5.  沿 [定理 5.1](#thm-bell-cathey) 证明用到的两条 SMW 恒等式，独立把高斯牛顿步 $\boldsymbol{\Delta}^{(j)}$ 化简到 [式 (5.12)](#eq-iekf-full)，确认先验搬移项的来历。
>
> 6.  用 $h(x)=\arctan(x)$、先验 $\check{x}=5$、$\check{P}=4$、$\boldsymbol{\Sigma}_{\mathbf{v}}=0.1$、观测 $z=\arctan(1)$，手算 EKF 一步与 IEKF 两步，比较 $\hat{x}$ 是否更靠近 $x=1$，体会“重线性化改善线性化点”。
>
> 7.  （概念）解释“IEKF 收敛点与 $J_{\max}$ 无关、只与是否到达有关”，并说明这为何反驳“迭代 $J_{\max}$ 次 $=$ 信息用 $J_{\max}$ 倍”。（答错回看 [第 5.5 节](#sec-iekf-gn) 的洞见与陷阱。）
>
> 8.  （流形）在 [式 (5.14)](#eq-ikfom-gn) 中令 $\mathcal{M}=\mathbb{R}^n$（$\mathbf{J}=\mathbf{I}$、$\boxminus$ 为减、$\boxplus$ 为加），验证它退回欧氏 IEKF [式 (5.12)](#eq-iekf-full)。
>
> 9.  （综合）用一句话把 EKF、IEKF、SWF、BA 沿 [式 (5.15)](#eq-iekf-bridge) 的窗口大小 $N$ 串起来，并说明为何“窗口越大精度越好、代价越高”。
