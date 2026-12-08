<a id="ch-kf"></a>
# 第 3 章　卡尔曼滤波与 RTS 平滑

> 所属卷：[《状态估计》](README.md) · 线性高斯闭式

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。若已能流畅作答，可只速读本章各式与小结；若卡住，正是本章要为你解决的。答错某题，可按括号指引回看对应小节。
>
> 1.  卡尔曼滤波与 地基部的“批量最小二乘 / 批量 MAP”是两套不同的东西，还是同一个问题的两种算法？（[第 3.3 节](#sec-kf)）
>
> 2.  卡尔曼增益 $\mathbf{K}$ 在“相信预测”与“相信观测”之间如何权衡？观测噪声趋于零时 $\mathbf{K}$ 会怎样？（[第 3.3 节](#sec-kf)）
>
> 3.  有人从“最小化后验方差”推卡尔曼滤波、有人从“配方后验高斯”推、有人从“联合高斯条件化”推——三条路为什么给出*同一个*增益？（[第 3.3 节](#sec-kf)）
>
> 4.  “滤波”只用当前及过去数据，“平滑”还能用未来数据。既然滤波已给出估计，为什么平滑还能更准？多出来的信息从哪来？（[第 3.4 节](#sec-rts)）
>
> 5.  一个滤波器报告的协方差 $\hat{\mathbf{P}}_k$ 若比真实误差“乐观”，会有什么后果？怎样在没有真值时诊断它？（[第 3.5 节](#sec-consistency)）

## 本章目标

学完本章，你应当能够：

1.  **推导**贝叶斯滤波的预测–校正递归，说清它为何“精确但一般不可实现”，并把一切实用滤波器都定位成“对同一条递归的某种近似”；

2.  **写出**线性高斯卡尔曼滤波（KF）的预测步、增益与校正步，并能用*三条互不依赖的推导*——MAP 配方、高斯条件化、增益（方差最小化 / BLUE）——各推一遍，说清三者为何在线性高斯下殊途同归；

3.  **解释**卡尔曼增益、新息与信息形式，并说清协方差形式与信息形式的*代价对偶*；

4.  **说清** KF 是地基部批量 MAP 在马尔可夫结构下的*精确递归*（非近似），并从因子图角度看出“滤波=边缘化历史、只留当前”；

5.  **推导** RTS 平滑器的前向–后向递归，说清平滑协方差为何恒不大于滤波协方差；

6.  **诊断**估计器的无偏与一致性（NEES/NIS），并理解未补偿的偏置如何使 KF 系统性过自信、何时可用状态增广把偏置估出（可观测性）。

### 前置知识桥接（读者带进来什么）

本章默认读者已修完本卷第一部（[第 1 章](01_状态估计作为概率推断.md)、[第 2 章](02_批量最小二乘、递归与因子图.md)），具备两样东西。其一（[第 1 章](01_状态估计作为概率推断.md)）：把状态估计看成对隐藏状态的贝叶斯推断，会用*联合高斯*的条件化与边缘化（[第 1.2.3 节](01_状态估计作为概率推断.md#sec-est-gauss-cond)）——尤其是舒尔补条件化 $\boldsymbol{\mu}_{x}+\boldsymbol{\Sigma}_{xy}\boldsymbol{\Sigma}_{yy}^{-1}(\mathbf{y}-\boldsymbol{\mu}_y)$、$\boldsymbol{\Sigma}_{xx}-\boldsymbol{\Sigma}_{xy}\boldsymbol{\Sigma}_{yy}^{-1}\boldsymbol{\Sigma}_{yx}$（[定理 1.1](01_状态估计作为概率推断.md#thm-schur-cond)）与矩阵求逆引理（SMW，[引理 1.1](01_状态估计作为概率推断.md#lem-smw)），以及“协方差 $\leftrightarrow$ 信息 $\boldsymbol{\Lambda}=\boldsymbol{\Sigma}^{-1}$”的对偶。其二（[第 2 章](02_批量最小二乘、递归与因子图.md)）：把 SLAM 一类问题归结为*批量 MAP $=$ 最小二乘*，其正规方程 $(\tilde{\mathbf{H}}^\top\mathbf{W}^{-1}\tilde{\mathbf{H}})\hat{\mathbf{x}}=\tilde{\mathbf{H}}^\top\mathbf{W}^{-1}\tilde{\mathbf{z}}$ 的信息矩阵因马尔可夫性而*块三对角*；该章已从结构上证明“批量 $=$ 递归”、并把“卡尔曼滤波恰是批量 MAP 的*前向*段”作为一条*结构等价*（[定理 2.3](02_批量最小二乘、递归与因子图.md#thm-kf-from-map)）点破，其证明里已经把预测步、增益与校正步写了出来。**那本章还做什么**：那里的五式是作为"批量解的前向段长什么样"顺带落地的，只有一条来历；本章把它立成独立的算法，给出三条互不依赖的推导（MAP 配方、高斯条件化、增益最优），补上信息形式、RTS 平滑与一致性诊断，并证明它与批量 MAP *逐时刻数值相等*（[定理 3.3](#thm-kf-map)）而不只是结构同型。

**本章补上的正是这一步**：把 [第 2 章](02_批量最小二乘、递归与因子图.md) 那条结构等价*兑现*成一个因果、在线、每步常数代价的递归——卡尔曼滤波；再把它的“事后回看”版本——RTS 平滑器——一并建起来。所以本章不是另起炉灶：[第 2 章](02_批量最小二乘、递归与因子图.md) 已经从消元结构上把这台发动机的*存在性与形状*证清楚了，本章做的是把它写成可以直接实现的滤波器形式，配齐两种等价写法与数值注意事项，并补上平滑器。

### 记号与约定

> [!NOTE]
> **注**
>
> 状态 $\mathbf{x}_k$；线性系统*转移矩阵* $\mathbf{A}_{k-1}$、*观测矩阵* $\mathbf{H}_k$；*输入* $\mathbf{u}_k$。过程噪声 $\mathbf{w}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{w}})$、观测噪声 $\mathbf{v}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v}})$。先验/预测量记 $\check{(\cdot)}$、后验/校正量记 $\hat{(\cdot)}$；状态协方差 $\mathbf{P}$（先验 $\check{\mathbf{P}}$、后验 $\hat{\mathbf{P}}$）；信息矩阵 $\boldsymbol{\Lambda}=\mathbf{P}^{-1}$；卡尔曼增益 $\mathbf{K}_k$；新息协方差 $\mathbf{S}_k$。字母 $\mathbf{R}$ 一律留给*旋转矩阵*（本章用不到，但为与后续流形滤波一致，绝不用作观测噪声协方差）。系统时不变时省去下标直接写 $\mathbf{H}$，它仍是*单步*观测矩阵。
>
> **承前：本章有三处记号与前两章不同，这里一次交代清楚。** 这不是笔误，而是本卷两条脉络各自的通用写法在此交汇：[第 1 章](01_状态估计作为概率推断.md)、[第 2 章](02_批量最小二乘、递归与因子图.md) 走的是*批量/因子图*那条线（随 SER2 与 Dellaert 的传统），[第 3 章](#) 起转入*递归滤波*那条线（随 BFS 的传统），后续非线性、流形各章都沿用后者。三处对照如下，读者回看前两章时按此换算即可：
>
> | 对象                    | [第 1 章](01_状态估计作为概率推断.md)、[第 2 章](02_批量最小二乘、递归与因子图.md)  | 本章起            |
> |:------------------------|:------------------|:------------------|
> | 单步观测矩阵            | $\mathbf{C}_k$ | $\mathbf{H}_k$ |
> | 状态协方差（先验/后验） | $\check{\boldsymbol{\Sigma}},\hat{\boldsymbol{\Sigma}}$ | $\check{\mathbf{P}},\hat{\mathbf{P}}$ |
> | 整批堆叠雅可比          | $\mathbf{H}$ | $\tilde{\mathbf{H}}$ |
>
> 第三行需要一句解释：[第 2 章](02_批量最小二乘、递归与因子图.md) 用 $\mathbf{H}$ 表示把*整条轨迹*的全部运动因子与观测因子摞在一起的那个大矩阵，而本章的 $\mathbf{H}_k$ 表示*单个时刻*的观测矩阵——两者不是同一个东西，$\mathbf{H}$ 也*不是*诸 $\mathbf{H}_k$ 竖着摞起来的结果（它还含运动因子那些行）。若沿用同一个字母，读者会把 $\mathbf{H}_k$ 误读成 $\mathbf{H}$ 的第 $k$ 个分块。故本章凡指整批堆叠雅可比，一律加一条波浪线写作 $\tilde{\mathbf{H}}$。
>
> **跨书雷区**：本章把 Särkkä 与 Svensson [S, 2023]（下称 BFS）、Barfoot [Barfoot, 2024]（下称 SER2）、十四讲 [高翔等, 2019] 三条脉络融为一炉，而三书的字母互相冲突：BFS 用 $\mathbf{A},\mathbf{H},\mathbf{Q},\mathbf{R}$ 表转移/观测矩阵与过程/观测协方差；SER2 用 $\mathbf{A},\mathbf{C},\mathbf{Q},\mathbf{R}$ 且 $\mathbf{v}_k$ 表*输入*、$\mathbf{n}_k$ 表观测噪声；十四讲的过程/观测协方差字母与 SER2 *相反*。**本章及其后的递归滤波各章**统一为上段记号（观测矩阵取 BFS 的 $\mathbf{H}$、过程/观测噪声协方差取带下标的 $\boldsymbol{\Sigma}_{\mathbf{w}}/\boldsymbol{\Sigma}_{\mathbf{v}}$、字母 $\mathbf{R}$ 只留旋转），引用三书公式时按此映射，不再每处声明。注意这句话的范围就到这里为止：它*不*追溯到前两章。**与前两章的对照就这三行，用时照搬即可**：观测矩阵，前两章记 $\mathbf{C}_k$、本章起记 $\mathbf{H}_k$（同一个对象）；状态协方差，前两章记 $\check{\boldsymbol{\Sigma}}_k,\hat{\boldsymbol{\Sigma}}_k$、本章起记 $\check{\mathbf{P}}_k,\hat{\mathbf{P}}_k$（同一个对象）；信息矩阵 $\boldsymbol{\Lambda}$ 在两边都是该协方差之逆。另有一处同形不同义要当心：[第 2 章](02_批量最小二乘、递归与因子图.md) 里的 $\mathbf{H}$ 是*整条轨迹的堆叠雅可比*（[式 (2.3)](02_批量最小二乘、递归与因子图.md#eq-lg-stack)），与本章的单时刻观测矩阵 $\mathbf{H}_k$ 不是一个东西——本章凡不带时间下标的 $\mathbf{H}$ 只在引述那一章的正规方程时出现。

### 本章路线

主干只有一条主线：先立*贝叶斯滤波*这一“预测–校正”的总框架（[第 3.2 节](#sec-bayes-filter)），它对任何模型都精确、却一般不可算；再把*线性高斯*这一最干净的特例代进去，得到闭式可算的*卡尔曼滤波*（[第 3.3 节](#sec-kf)）——这是全卷唯一有“精确闭式”的一类问题，务必讲透，它是后面一切近似的黄金参照。KF 讲完，顺手把它的对偶算法（信息滤波）与事后版本（*RTS 平滑*，[第 3.4 节](#sec-rts)）建起来，最后给出诊断滤波器“健康度”的标准工具（[第 3.5 节](#sec-consistency)）。

[图 3.1](#fig-kf-roadmap) 把这条路线画了出来。看图时请盯住两件事：其一，*贝叶斯滤波*是唯一的入口，KF 只是把线性高斯代进去之后的产物，不是并列的第二套理论；其二，图右下角那两个灰框（RTS 与健康度诊断）都挂在 KF 之后，它们要用的正是 KF 每一步存下的量。

<a id="fig-kf-roadmap"></a>

![图 3.1](assets/fig_kf_real_engine.svg)

*图 3.1：本章路线图。上排是主干：[第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP 给出结构等价（[定理 2.3](02_批量最小二乘、递归与因子图.md#thm-kf-from-map)），贝叶斯滤波给出"预测–校正"总框架，线性高斯代入后闭式落地成卡尔曼滤波。下排是 KF 之后的两件配套工作：事后回看得到 RTS 平滑，在线自查得到 NEES/NIS 健康度诊断。最左侧的*非线性部*不是这条链的延续，而是它的*出口*：一旦模型非线性，图中"闭式"这一格失效，那一部的四条路线各自去近似它。*

<a id="sec-eskf-why"></a>
## 从批量到递归：滤波的动机
**数据是流式到来的。** 地基部的批量 MAP 把所有时刻一次解出，适合*事后处理*，却不能*实时*：每来一帧观测都要重解整条轨迹，代价随轨迹长度增长。但机器人的数据是*逐时刻*到来的，我们希望始终持有一个“当前估计”，用新数据*增量*地更新它，而不是推倒重来。这就是*递归 / 滤波*的动机。用十四讲 [高翔等, 2019] 的分法：把状态分布“从 $k-1$ 时刻推到 $k$ 时刻、只维护均值与协方差”的*渐进（incremental）*做法就是滤波；把“不仅用过去、也用未来信息更新过去状态”的*批量（batch）*做法就是平滑 / 优化。

要看清递归到底省下了什么，不妨算一笔账。若坚持每来一帧就重解整条 $\{\mathbf{x}_0,\dots,\mathbf{x}_k\}$，第 $k$ 步要解一个维度正比于 $k$ 的线性系统。这里必须分清两种解法，否则会把账算成一个吓人但不诚实的数字：*当作稠密矩阵*解，单次 $O(k^3)$、累计到第 $K$ 步是 $O(K^4)$；但 [第 2 章](02_批量最小二乘、递归与因子图.md) 已经证明这个信息矩阵是*块三对角*的，用那里的稀疏 Cholesky 解，单次只要 $O(k)$、累计 $O(K^2)$。也就是说，本书自己早就把 $O(K^4)$ 那一档淘汰掉了，拿它来吓唬读者是不公平的。真正的要害不在指数是 $4$ 还是 $2$，而在**只要每帧都重解整条轨迹，单帧代价就必然随轨迹长度增长**——$O(k)$ 也是增长，跑上几分钟同样会撞上实时性的墙。递归的全部意义，就是把“重解整条轨迹”换成“在*固定大小*的状态上做一次*常数*代价的更新”：单帧代价与 $k$ 无关，这才是量变到质变的那一步。而本章将证明，在线性高斯下这份“省”是*免费*的：递归与批量给出*完全相同*的答案，一分精度不损。

**为什么免费是可能的：马尔可夫性 $\Rightarrow$ 稀疏 $\Rightarrow$ 前向消元。** 免费的根子在 [第 2 章](02_批量最小二乘、递归与因子图.md) 已经讲过的一件事：因为运动只耦合相邻时刻（一阶马尔可夫）、观测只耦合同时刻，批量信息矩阵 $\tilde{\mathbf{H}}^\top\mathbf{W}^{-1}\tilde{\mathbf{H}}$ 是*块三对角*的；对块三对角矩阵做 Cholesky 分解，其因子保持*下双对角*，于是“前代–回代”各只需 $O(K)$ 步（详见 [第 2.2.1 节](02_批量最小二乘、递归与因子图.md#sec-est-sparsity) 的稀疏 Cholesky 平滑器 [算法 2.1](02_批量最小二乘、递归与因子图.md#alg-est-cholesky-smoother)，此处不重推）。[第 2 章](02_批量最小二乘、递归与因子图.md) 已把结论点破：对块三对角批量正规方程做稀疏 Cholesky，其*前向*消元逐式等于**卡尔曼滤波**、*前向 $+$ 后向*等于 **RTS 平滑器**。本章要做的，是把这两句“结构等价”兑现成两台真正能在线跑的递归——先是滤波（本节到 [第 3.3 节](#sec-kf)），再是平滑（[第 3.4 节](#sec-rts)）。

**因果性：滤波与平滑之别。** 两台发动机的分界是*因果性*。*滤波器*（filter）在时刻 $k$ 只用 $\le k$ 的数据估计 $\mathbf{x}_k$——因果、可在线；*平滑器*（smoother）允许用*未来*数据回估过去状态——非因果，需离线或滞后。把这件事写成公式最清楚：线性高斯下，任一时刻状态的完整后验可*精确因式分解*成“前向 $\times$ 后向”两个独立因子之积 [Barfoot, 2024]

<a id="eq-eskf-fwd-bwd"></a>

$$
p(\mathbf{x}_k\mid\mathbf{u},\mathbf{z})=\eta\,
  \underbrace{p(\mathbf{x}_k\mid\check{\mathbf{x}}_0,\mathbf{u}_{1:k},\mathbf{z}_{0:k})}_{\text{前向（只用 }\le k\text{ 的数据）}}\,
  \underbrace{p(\mathbf{x}_k\mid\mathbf{u}_{k+1:K},\mathbf{z}_{k+1:K})}_{\text{后向（只用 }>k\text{ 的数据）}} , \tag{3.1}
$$

$\eta$ 为归一化常数。这一因式分解不是断言：把批量 $\tilde{\mathbf{H}}$ 按时刻分块、用一次行操作隔离 $\mathbf{x}_k$，可*显式*化简出 $\hat{\mathbf{P}}_k^{-1}=\hat{\mathbf{P}}_{k,f}^{-1}+\hat{\mathbf{P}}_{k,b}^{-1}$——前向、后向两个估计器的信息*相加*（这正是 [第 1 章](01_状态估计作为概率推断.md) “独立高斯相乘 $=$ 信息相加”的落地，逐式见 [3.5](#der-factor-batch)）。[式 (3.1)](#eq-eskf-fwd-bwd) 给了本章的两步计划：[第 3.3 节](#sec-kf) 把“前向”因子做成递归滤波器，[第 3.4 节](#sec-rts) 用“后向”信息把它修成平滑器。滤波是平滑的前向半程；两者在 $k=K$、用满全部数据时给出同一估计。

**一个贯穿全章的图像：预测使不确定度增大，观测使它减小。** 在进入公式之前，先记住滤波的物理节律。想象蒙着眼在未知地方走路：尽管知道每步走多远，随时间流逝却越来越不确定自己在哪，位置的不确定度*越来越大*；一旦睁开眼、不断观测外部场景，位置估计就会*收紧*、越来越自信。若用协方差椭圆表示不确定度，无观测时它随运动*膨胀*、有正确观测时它*收缩*并趋于稳定（[图 3.2](#fig-eskf-predict-correct)）。滤波就是这“预测（膨胀）–校正（收缩）”的不断交替；下面几节要做的，无非是把这条节律写成精确的代数。

<a id="fig-eskf-predict-correct"></a>

![图 3.2](assets/fig_eskf_predict_correct.svg)

*图 3.2：滤波的“预测（虚线，膨胀）–校正（实线，收缩）”交替：协方差椭圆随运动放大、随观测缩小并趋于稳定。（仿  [高翔等, 2019] 重绘）*

<a id="sec-bayes-filter"></a>
## 贝叶斯滤波：递归的总框架
在给线性高斯下结论之前，先把*一般*的递归框架立起来——这样后面的卡尔曼滤波才不是从天上掉下来的公式，而是这个总框架代入特例的结果。这一步的最干净讲法来自 BFS [S, 2023]：它把滤波化成一对反复交替的操作——*预测*与*更新*，别无其他。

**把“估计现在的分布”写成对“上一时刻分布”的递推。** 设系统满足一阶马尔可夫的运动 / 观测模型

<a id="eq-bf-model"></a>

$$
\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1},\mathbf{u}_k,\mathbf{w}_k),\qquad
  \mathbf{z}_k=\mathbf{h}(\mathbf{x}_k,\mathbf{v}_k). \tag{3.2}
$$

注意噪声*可以进入非线性内部*（不必是加性的），这是 SER2 [Barfoot, 2024] 的一般写法；加性是其特例 $\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1},\mathbf{u}_k)+\mathbf{w}_k$、$\mathbf{z}_k=\mathbf{h}(\mathbf{x}_k)+\mathbf{v}_k$。我们要的不是一个点估计，而是*置信度*（belief）——即在已知初始先验、全部输入与全部观测下、当前状态的*整个*概率密度 $p(\mathbf{x}_k\mid\check{\mathbf{x}}_0,\mathbf{u}_{1:k},\mathbf{z}_{0:k})$。要这个整分布而非只要均值，是因为“有多确定”本身就是后续决策要用的信息。

<a id="thm-bayes-filter"></a>

> [!WARNING]
> **定理 3.1：贝叶斯滤波**
>
> 在模型 [式 (3.2)](#eq-bf-model) 的马尔可夫假设下，置信度满足递归
>
>
> <a id="eq-bayes-filter"></a>
>
> $$
> \underbrace{p(\mathbf{x}_k\mid\mathbf{u}_{1:k},\mathbf{z}_{0:k})}_{\text{后验置信度}}
>   =\eta\,\underbrace{p(\mathbf{z}_k\mid\mathbf{x}_k)}_{\text{观测（校正）}}
>   \int \underbrace{p(\mathbf{x}_k\mid\mathbf{x}_{k-1},\mathbf{u}_k)}_{\text{运动（预测）}}\,
>   \underbrace{p(\mathbf{x}_{k-1}\mid\mathbf{u}_{1:k-1},\mathbf{z}_{0:k-1})}_{\text{先验置信度}}\,\mathrm{d}\mathbf{x}_{k-1}, \tag{3.3}
> $$
>
>
> $\eta$ 为归一化常数（为简洁，记号上省去对初始先验 $\check{\mathbf{x}}_0$ 的条件依赖，它始终被携带）。

> [!NOTE]
> **证明**
>
> 四步，每步不跳（SER2 [Barfoot, 2024] §4.2、十四讲 [高翔等, 2019] §9.1）。
>
> *(1) 分出最新观测.* 因各观测在给定状态后条件独立，用贝叶斯规则（[式 (1.4)](01_状态估计作为概率推断.md#eq-bayes)）把 $\mathbf{z}_k$ 与 $\mathbf{x}_k$ 互换：
>
>
> $$
> p(\mathbf{x}_k\mid\check{\mathbf{x}}_0,\mathbf{u}_{1:k},\mathbf{z}_{0:k})
>   =\eta\,p(\mathbf{z}_k\mid\mathbf{x}_k)\,p(\mathbf{x}_k\mid\check{\mathbf{x}}_0,\mathbf{u}_{1:k},\mathbf{z}_{0:k-1}).
> $$
>
>
> *(2) 引入隐状态 $\mathbf{x}_{k-1}$ 并积分（边缘化的逆，无近似）.*
>
>
> $$
> p(\mathbf{x}_k\mid\cdots,\mathbf{z}_{0:k-1})
>   =\int p(\mathbf{x}_k\mid\mathbf{x}_{k-1},\check{\mathbf{x}}_0,\mathbf{u}_{1:k},\mathbf{z}_{0:k-1})\,
>    p(\mathbf{x}_{k-1}\mid\check{\mathbf{x}}_0,\mathbf{u}_{1:k},\mathbf{z}_{0:k-1})\,\mathrm{d}\mathbf{x}_{k-1}.
> $$
>
>
> *(3) 用马尔可夫性化简（此步微妙，是递归诸多局限之源）.* 给定 $\mathbf{x}_{k-1}$ 与最新输入 $\mathbf{u}_k$，$\mathbf{x}_k$ 与更早历史无关；而 $\mathbf{x}_{k-1}$ 又与未来输入 $\mathbf{u}_k$ 无关：
>
>
> $$
> p(\mathbf{x}_k\mid\mathbf{x}_{k-1},\dots)=p(\mathbf{x}_k\mid\mathbf{x}_{k-1},\mathbf{u}_k),\qquad
>   p(\mathbf{x}_{k-1}\mid\mathbf{u}_{1:k},\mathbf{z}_{0:k-1})=p(\mathbf{x}_{k-1}\mid\mathbf{u}_{1:k-1},\mathbf{z}_{0:k-1}).
> $$
>
>
> *(4) 回代*即得 [式 (3.3)](#eq-bayes-filter)。首步 $k=0$ 是只含 $\mathbf{z}_0$ 校正的特例，约定滤波器以 $p(\mathbf{x}_0\mid\check{\mathbf{x}}_0,\mathbf{z}_0)$ 初始化。

读一遍 [式 (3.3)](#eq-bayes-filter) 的结构：积分项用运动模型把上一时刻的置信度*前推*成本时刻的预测——这是*预测步*；外面乘上观测似然 $p(\mathbf{z}_k\mid\mathbf{x}_k)$ 完成*校正步*。整个滤波无非是这两步反复交替。而它也*精确地暴露*出核心难点——要让积分项算得出来，得让一个概率密度*穿过非线性函数* $\mathbf{f},\mathbf{h}$，一般没有闭式。这个难点，正是本章下一节（线性高斯下它恰好消失）与整个非线性部（非线性下如何近似它）的分水岭。

**它精确，但一般不可实现。** [定理 3.1](#thm-bayes-filter) 是*精确*的，却往往只是数学产物、不能直接算 [Barfoot, 2024]，堵在两处。其一是*表示*：置信度是*无穷维*的密度函数，要用无穷多参数才能完整刻画——除非它恰好属于某个有限参数族（如高斯，只需前两阶矩）。其二是*积分*：[式 (3.3)](#eq-bayes-filter) 里那个积分一般极昂贵，精确求需无穷算力。于是一切实用滤波器都是对同一条 [式 (3.3)](#eq-bayes-filter) 的*近似*，差别只在两件事——**用什么表示那个密度**，与**用什么办法算那个积分**。而且要记住：*一旦近似，严格的马尔可夫因子化就被破坏了*；这一点看似无害，却是后面理解“为何批量优化常是更稳的起点”的关键（批量优化部 会回到它）。

**最朴素的可实现版：直方图（离散贝叶斯）滤波。** 在“压成高斯”（KF/EKF，本章与非线性部）与“撒样本”（粒子滤波，非线性部）之间，还夹着一支最朴素、却最先“能算”的实现，值得先看一眼，因为它把 [式 (3.3)](#eq-bayes-filter) 的抽象结构变得一目了然：**直方图滤波**（又称网格滤波，或离散贝叶斯滤波） [Thrun et al., 2005]。它的近似不在密度的形状上，而在*状态空间本身*——把状态空间离散化成有限个互不重叠的小格 $\{\mathcal{X}_1,\dots,\mathcal{X}_n\}$，每格配一个概率质量 $p_{k,i}\approx\Pr(\mathbf{x}_k\in\mathcal{X}_i)$。于是无穷维密度退化成一张*有限概率表*，积分退化成*有限求和*，预测与校正都成了对这张表的逐格更新：

<a id="eq-histogram-filter"></a>

$$
\text{预测：}\ \check{p}_{k,i}=\sum_{j}p(\mathcal{X}_i\mid\mathcal{X}_j,\mathbf{u}_k)\,\hat{p}_{k-1,j};\qquad
  \text{校正：}\ \hat{p}_{k,i}=\eta\,p(\mathbf{z}_k\mid\mathcal{X}_i)\,\check{p}_{k,i}. \tag{3.4}
$$

它是*非参数*的（不假设单峰、不假设高斯），故能表示*多峰*置信度——这正是栅格定位能处理“机器人可能在好几个长得一样的走廊口之一”这类全局歧义的原因：每个候选位置都保有一份概率质量，直到观测把假峰压下去。当状态与观测都取有限离散值时，[式 (3.4)](#eq-histogram-filter) 的预测式恰是*隐马尔可夫模型*（HMM）“前向算法”的一步（转移概率对应格间转移、观测似然对应发射概率），本卷不展开这条离散支线，只点明它与连续滤波共用同一条 [式 (3.3)](#eq-bayes-filter)。直方图滤波的代价是维度灾难：格数随状态维*指数*增长，故只在低维（如平面位置 $(x,y)$ 或 $(x,y,\theta)$）实用，高维要么改自适应网格、要么让位给粒子滤波（用样本代替规则格、把算力集中到高概率区）。

把三种实用近似按“如何表示那个密度”排在一起，就得到一条清晰的下降链：*离散直方图*（有限格、任意形状、维度灾难）$\to$*高斯*（前两阶矩、单峰、最省，即本章的 KF 及非线性部 的 EKF/UKF）$\to$*样本*（粒子、任意形状、靠重要性采样把算力集中到高概率区）。本章余下只钻研这条链上最规整的一环——高斯，而且是它最纯的形态：线性高斯。三种表示各自的完整谱系与选型，留到非线性部 系统展开。

> [!WARNING]
> **练习**
>
> 1.  写出 [定理 3.1](#thm-bayes-filter) 证明第 (1) 步用到的贝叶斯规则，并说明 $\eta$ 为什么可以“先不管、最后归一化”。
>
> 2.  （概念）解释为什么第 (3) 步的两条马尔可夫化简，在“近似实现”后不再严格成立。要点：近似把后验从精确密度换成高斯 / 样本，预测–校正不再是精确的条件分布，历史信息被压扁进有限参数。

<a id="sec-kf"></a>
## 卡尔曼滤波：线性高斯的最优解
现在把 [式 (3.2)](#eq-bf-model) 收窄到它最规整的特例——*线性高斯*（LG）系统：

<a id="eq-lg-model"></a>

$$
\mathbf{x}_k=\mathbf{A}_{k-1}\mathbf{x}_{k-1}+\mathbf{u}_k+\mathbf{w}_k,\qquad
  \mathbf{z}_k=\mathbf{H}_k\mathbf{x}_k+\mathbf{v}_k, \tag{3.5}
$$

$\mathbf{w}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{w}})$、$\mathbf{v}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v}})$。这一步收窄的*全部*用意，是让 [第 3.2 节](#sec-bayes-filter) 那个卡人的难点——“密度穿过非线性”——恰好消失：运动 / 观测都是*线性*的，噪声与先验都是*高斯*的，而“线性变换把高斯映成高斯、两个高斯相乘（归一化后）还是高斯”这两条性质保证了置信度*精确*保持高斯，[式 (3.3)](#eq-bayes-filter) 的积分与乘积都有闭式。"线性 $+$ 高斯"这个假设撑着后面所有的闭式，值得三问一遍：*用在哪*？——用在上面那两条高斯保形性上。*删了崩在哪*？——若模型非线性，预测 / 校正后置信度不再高斯，[式 (3.3)](#eq-bayes-filter) 的积分没有闭式（这正是非线性部要近似的地方）。*可否弱化*？——可去掉高斯假设：只要噪声零均值、不相关、方差已知，下面的滤波器仍是*最优线性无偏估计*（BLUE），只是不再给出“完整后验”而只给前两阶矩（这一点会在第三条推导路径上自然浮现）。

既然置信度全程是高斯，我们只需追踪它的均值与协方差。下面用三条*互不依赖*的推导，各自独立地得到同一组预测–校正公式。三条路都值得走一遍，不是重复：每条揭示这台滤波器的一个不同侧面——一条把它看成求*众数*的优化、一条看成求*条件均值*的推断、一条看成*方差最小*的线性估计——而它们在线性高斯下*殊途同归*这件事本身，是本节最深的结论。

### 推导一：MAP 配方法（求后验众数）

<a id="par-kf-map-route"></a> 第一条路把卡尔曼滤波建在最大后验（MAP）上——后验 $\propto$ 似然 $\times$ 先验，两侧都是高斯，只需*比较指数里的二次型*并配方，是十四讲 [高翔等, 2019] 的路线，也最直观。先做*预测*：线性变换下高斯仍是高斯，对 [式 (3.5)](#eq-lg-model) 的运动式取期望与协方差（交叉项因 $\mathbf{w}_k$ 独立于 $\mathbf{x}_{k-1}$ 而为零），

<a id="eq-kf-map-predict"></a>

$$
\check{\mathbf{x}}_k=\mathbf{A}_{k-1}\hat{\mathbf{x}}_{k-1}+\mathbf{u}_k,\qquad
  \check{\mathbf{P}}_k=\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}. \tag{3.6}
$$

再做*校正*：观测似然 $p(\mathbf{z}_k\mid\mathbf{x}_k)=\mathcal{N}(\mathbf{H}_k\mathbf{x}_k,\boldsymbol{\Sigma}_{\mathbf{v}})$，设后验 $\mathcal{N}(\hat{\mathbf{x}}_k,\hat{\mathbf{P}}_k)\propto\mathcal{N}(\mathbf{H}_k\mathbf{x}_k,\boldsymbol{\Sigma}_{\mathbf{v}})\cdot\mathcal{N}(\check{\mathbf{x}}_k,\check{\mathbf{P}}_k)$，对齐两侧关于 $\mathbf{x}_k$ 的指数二次型：

<a id="eq-kf-quadform"></a>

$$
(\mathbf{x}_k-\hat{\mathbf{x}}_k)^\top\hat{\mathbf{P}}_k^{-1}(\mathbf{x}_k-\hat{\mathbf{x}}_k)
  =(\mathbf{z}_k-\mathbf{H}_k\mathbf{x}_k)^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}(\mathbf{z}_k-\mathbf{H}_k\mathbf{x}_k)
  +(\mathbf{x}_k-\check{\mathbf{x}}_k)^\top\check{\mathbf{P}}_k^{-1}(\mathbf{x}_k-\check{\mathbf{x}}_k)
  \;+\;c_k . \tag{3.7}
$$

**那个 $c_k$ 不能省，也不是可有可无的尾巴。**两侧本来就不可能逐项相等：左边是 $-2\ln p(\mathbf{x}_k\mid\mathbf{z}_{0:k})$ 去掉它自己的对数行列式常数，右边是 $-2\ln\big[p(\mathbf{z}_k\mid\mathbf{x}_k)p(\mathbf{x}_k\mid\mathbf{z}_{0:k-1})\big]$ 去掉它的，而这两者按贝叶斯公式相差的正是 $-2\ln p(\mathbf{z}_k\mid\mathbf{z}_{0:k-1})$ 加上几个对数行列式——全都*与 $\mathbf{x}_k$ 无关*，所以统统归进 $c_k$。写成等号而不写 $c_k$，会让读者以为取 $\mathbf{x}_k=\hat{\mathbf{x}}_k$ 时右端也为零，那是不对的。$c_k$ 的存在不影响下面的做法：我们只比较 $\mathbf{x}_k$ 的*二次项*与*一次项*系数，常数项自动被排除在外。而 $c_k$ 本身也不是废料——它恰好装着这一步观测的*边缘似然*，[第 3.5 节](#sec-consistency) 会把它取出来用（[式 (3.26)](#eq-kf-evidence)）。

比较 $\mathbf{x}_k$ 的*二次项*系数（两侧各取 $\mathbf{x}_k^\top(\cdot)\mathbf{x}_k$ 的中间块）：

<a id="eq-kf-info-P"></a>

$$
\hat{\mathbf{P}}_k^{-1}=\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k+\check{\mathbf{P}}_k^{-1}. \tag{3.8}
$$

这是**信息形式的协方差更新**，读法极清楚：后验信息 $=$ 先验信息 $+$ 观测信息 $\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k$，一次观测就往信息账上加一笔。定义增益雏形 $\mathbf{K}=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$。接下来两步乘法，*顺序就是下面写的顺序*：**先**在 [式 (3.8)](#eq-kf-info-P) 两边*左*乘 $\hat{\mathbf{P}}_k$，得到中间那个恒等式；**再**把它两边*右*乘 $\check{\mathbf{P}}_k$，才得到末尾的协方差更新式：

<a id="eq-kf-Phat"></a>

$$
\mathbf{I}=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k+\hat{\mathbf{P}}_k\check{\mathbf{P}}_k^{-1}
  =\mathbf{K}\mathbf{H}_k+\hat{\mathbf{P}}_k\check{\mathbf{P}}_k^{-1}
  \;\Longrightarrow\;\hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}\mathbf{H}_k)\check{\mathbf{P}}_k. \tag{3.9}
$$

再比较 $\mathbf{x}_k$ 的*一次项*系数 $-2\hat{\mathbf{x}}_k^\top\hat{\mathbf{P}}_k^{-1}\mathbf{x}_k=-2\mathbf{z}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k\mathbf{x}_k-2\check{\mathbf{x}}_k^\top\check{\mathbf{P}}_k^{-1}\mathbf{x}_k$，转置整理得**信息形式的均值更新**：

<a id="eq-kf-info-x"></a>

$$
\hat{\mathbf{P}}_k^{-1}\hat{\mathbf{x}}_k=\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{z}_k+\check{\mathbf{P}}_k^{-1}\check{\mathbf{x}}_k. \tag{3.10}
$$

两边左乘 $\hat{\mathbf{P}}_k$，代入 $\mathbf{K}=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$ 与 [式 (3.9)](#eq-kf-Phat) 的 $\hat{\mathbf{P}}_k\check{\mathbf{P}}_k^{-1}=\mathbf{I}-\mathbf{K}\mathbf{H}_k$：

<a id="eq-kf-xhat"></a>

$$
\hat{\mathbf{x}}_k=\mathbf{K}\mathbf{z}_k+(\mathbf{I}-\mathbf{K}\mathbf{H}_k)\check{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}(\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k). \tag{3.11}
$$

后验均值 $=$ 预测 $+$ 增益 $\times$ 新息。把 [式 (3.8)](#eq-kf-info-P) 的信息形式增益 $\mathbf{K}=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$ 用矩阵求逆引理（SMW，[引理 1.1](01_状态估计作为概率推断.md#lem-smw)）翻成只含先验量的*协方差形式* $\mathbf{K}=\check{\mathbf{P}}_k\mathbf{H}_k^\top(\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$，便得到工程上直接用的一组式子：

<a id="thm-kf"></a>

> [!WARNING]
> **定理 3.2：卡尔曼滤波**
>
> 设上一时刻后验 $p(\mathbf{x}_{k-1}\mid\cdot)=\mathcal{N}(\hat{\mathbf{x}}_{k-1},\hat{\mathbf{P}}_{k-1})$，则时刻 $k$ 的预测与校正为
>
>
> <a id="eq-kf-predict"></a>
> <a id="eq-kf-gain"></a>
> <a id="eq-kf-correct"></a>
>
> $$
> \begin{align*}
> \text{预测：}\quad
>   &\check{\mathbf{x}}_k=\mathbf{A}_{k-1}\hat{\mathbf{x}}_{k-1}+\mathbf{u}_k, &
>   &\check{\mathbf{P}}_k=\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}; \tag{3.12} \\
> \text{增益：}\quad
>   &\mathbf{K}_k=\check{\mathbf{P}}_k\mathbf{H}_k^\top\big(\underbrace{\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}}}_{=\,\mathbf{S}_k\ \text{新息协方差}}\big)^{-1}; \tag{3.13} \\
> \text{校正：}\quad
>   &\hat{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}_k\big(\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k\big), &
>   &\hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{P}}_k. \tag{3.14}
> \end{align*}
> $$
>
>
> 其中 $\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k$ 称*新息*（innovation）——观测里“预测没料到”的那部分。[式 (3.13)](#eq-kf-gain) 的协方差形式增益与上文信息形式 $\mathbf{K}=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$ 经 SMW 等价。

### 推导二：高斯条件化（求后验条件均值）

第一条路走优化（求众数），第二条走推断（求条件均值），而且更干净——不必先“配方”，只要一开始就承认置信度是高斯，然后用 [第 1 章](01_状态估计作为概率推断.md) 现成的条件化机器。预测与 [式 (3.12)](#eq-kf-predict) 相同。校正这一步，把状态与观测写成*联合高斯*：

$$
p(\mathbf{x}_k,\mathbf{z}_k\mid\cdot)=\mathcal{N}\!\left(\begin{bmatrix}\check{\mathbf{x}}_k\\\mathbf{H}_k\check{\mathbf{x}}_k\end{bmatrix},
  \begin{bmatrix}\check{\mathbf{P}}_k & \check{\mathbf{P}}_k\mathbf{H}_k^\top\\ \mathbf{H}_k\check{\mathbf{P}}_k & \mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}}\end{bmatrix}\right),
$$

其中互协方差 $\boldsymbol{\Sigma}_{xz}=\check{\mathbf{P}}_k\mathbf{H}_k^\top$、观测协方差 $\boldsymbol{\Sigma}_{zz}=\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}}=\mathbf{S}_k$，都直接由 [式 (3.5)](#eq-lg-model) 取矩得到。观测 $\mathbf{z}_k$ 来了，就把它*条件化*掉：代入 [第 1 章](01_状态估计作为概率推断.md) 的舒尔补条件化公式（[定理 1.1](01_状态估计作为概率推断.md#thm-schur-cond)）$\boldsymbol{\mu}_{x}+\boldsymbol{\Sigma}_{xz}\boldsymbol{\Sigma}_{zz}^{-1}(\mathbf{z}_k-\boldsymbol{\mu}_z)$、$\boldsymbol{\Sigma}_{xx}-\boldsymbol{\Sigma}_{xz}\boldsymbol{\Sigma}_{zz}^{-1}\boldsymbol{\Sigma}_{zx}$，令 $\mathbf{K}_k=\boldsymbol{\Sigma}_{xz}\boldsymbol{\Sigma}_{zz}^{-1}=\check{\mathbf{P}}_k\mathbf{H}_k^\top(\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$，条件均值与条件协方差恰好就是 [式 (3.13)](#eq-kf-gain)、[式 (3.14)](#eq-kf-correct)。这条路一行没配方、全靠 [第 1 章](01_状态估计作为概率推断.md) 的条件化机器，把卡尔曼增益直接读成“互协方差除以观测协方差”——它推广到非线性就是非线性部的广义高斯滤波（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)）：那时 $\boldsymbol{\mu}_z,\boldsymbol{\Sigma}_{zz},\boldsymbol{\Sigma}_{xz}$ 不再能精确算，*用什么办法近似这三个矩*，就分出了 EKF、UKF 等一族方法。

### 推导三：增益优化（最小方差线性无偏估计 / BLUE）

前两条路都用了高斯假设（一条比二次型、一条用高斯条件化）。第三条*不用*——它只问一个纯优化问题：在所有形如 $\hat{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}(\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k)$ 的*线性无偏*估计里，哪个 $\mathbf{K}$ 让后验误差方差最小？这正是 Kalman 1960 年原始推导的精神（他用的是“观测张成的线性流形上的正交投影”，与此等价 [S, 2023]）。记预测误差 $\check{\mathbf{e}}_k=\check{\mathbf{x}}_k-\mathbf{x}_k$，代入 [式 (3.5)](#eq-lg-model) 的观测式 $\mathbf{z}_k=\mathbf{H}_k\mathbf{x}_k+\mathbf{v}_k$，后验误差

$$
\hat{\mathbf{e}}_k=\hat{\mathbf{x}}_k-\mathbf{x}_k
  =(\mathbf{I}-\mathbf{K}\mathbf{H}_k)\check{\mathbf{e}}_k+\mathbf{K}\mathbf{v}_k .
$$

只要预测无偏（$\mathbb{E}[\check{\mathbf{e}}_k]=\mathbf{0}$），任何 $\mathbf{K}$ 都保持无偏，故只剩最小化方差。因 $\check{\mathbf{e}}_k$ 与 $\mathbf{v}_k$ 独立，后验误差协方差是*Joseph 形*

$$
\hat{\mathbf{P}}_k(\mathbf{K})=(\mathbf{I}-\mathbf{K}\mathbf{H}_k)\check{\mathbf{P}}_k(\mathbf{I}-\mathbf{K}\mathbf{H}_k)^\top+\mathbf{K}\boldsymbol{\Sigma}_{\mathbf{v}}\mathbf{K}^\top .
$$

对 $\operatorname{tr}\hat{\mathbf{P}}_k(\mathbf{K})$ 关于 $\mathbf{K}$ 求导并置零（用 $\partial\operatorname{tr}(\mathbf{K}\mathbf{M}\mathbf{K}^\top)/\partial\mathbf{K}=2\mathbf{K}\mathbf{M}$）：

$$
-2(\mathbf{I}-\mathbf{K}\mathbf{H}_k)\check{\mathbf{P}}_k\mathbf{H}_k^\top+2\mathbf{K}\boldsymbol{\Sigma}_{\mathbf{v}}=\mathbf{0}
  \;\Longrightarrow\;
  \mathbf{K}\big(\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}}\big)=\check{\mathbf{P}}_k\mathbf{H}_k^\top ,
$$

即 $\mathbf{K}=\check{\mathbf{P}}_k\mathbf{H}_k^\top(\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$——与 [式 (3.13)](#eq-kf-gain) *一字不差*。这条路的收获不在又得一遍公式，而在它*全程没用到高斯假设*：卡尔曼滤波是最小方差的*线性无偏*估计（BLUE），只要噪声零均值、不相关、方差已知即成立，与噪声是否高斯无关（高斯–马尔可夫定理）。高斯只是让它*恰好*又是完整贝叶斯后验而已。

### 三路殊途同归：一处深层的和谐

三条推导给出同一个 $\mathbf{K}_k$，这不是巧合，而是线性高斯世界的一处深层和谐，值得一句句点破。推导一找的是后验*众数*（最小化负对数后验），推导二找的是后验*条件均值*，推导三找的是*最小方差线性无偏*估计。三者本可以是三个不同的量，但在线性高斯下它们塌成同一个：其一，后验*精确*是高斯，而高斯的众数 $=$ 均值，故推导一 $=$ 推导二；其二，高斯的条件均值恰是数据的*线性*函数、且是所有估计里（不止线性）方差最小的，故推导二 $=$ 推导三。三点合一，卡尔曼滤波才同时是“最优 MAP”“完整贝叶斯后验”“最优线性估计”。

这处和谐还向上接到 [第 2 章](02_批量最小二乘、递归与因子图.md)，那一章已从批量层面证过“同一个线性高斯 MAP 有三条殊途同归的推导”（[定理 2.2](02_批量最小二乘、递归与因子图.md#thm-map-bayes)），并把“卡尔曼滤波是批量 MAP 的*前向*段”作为结构等价点破（[定理 2.3](02_批量最小二乘、递归与因子图.md#thm-kf-from-map)）。两处的三条并不是一一对应，别硬凑：那一章的三条是*优化 / 贝叶斯 / 信息*三种*看同一个批量解*的视角，本节的三条是*三种把同一组递归式推出来*的办法；真正逐条对得上的是"MAP 配方 $\leftrightarrow$ 优化视角""高斯条件化 $\leftrightarrow$ 贝叶斯视角"两对，而本节的第三条（增益最优）对应的是那一章正文里单列的"卡尔曼增益的第三种来历"，不在它那三条之内。共同点只有一句：把“一次解整条轨迹”压成“每步解一小块”。所以卡尔曼滤波不是一套新理论，而是地基部那个批量 MAP 的因果递归实现（[定理 3.3](#thm-kf-map) 会把这句话坐实成逐时刻数值相等）。

更要紧的是记住这处和谐*何时破裂*：一旦模型非线性，后验不再高斯、偏斜，众数 $\ne$ 均值，线性最小方差估计也不再等于条件均值——三条路当场*分岔*。非线性部的四条路线，本质上就是在这个分岔口各选一支：有的去追众数（迭代线性化 / MAP），有的去追均值（sigma 点 / 矩匹配）。本章之所以要把线性高斯讲到三路合一，正是为了让读者*看着*这份和谐，才能在非线性部看清它破裂后各条路线到底在争什么。

### 增益的物理意义与两种形式的对偶

**增益按精度折中先验与观测。** 由 [式 (3.14)](#eq-kf-correct)，后验 $=$ 预测 $+$ 增益 $\times$ 新息，增益 $\mathbf{K}_k$ 的角色是“按可信度给新息配权重”。两个极端最能说明：观测极准 $\boldsymbol{\Sigma}_{\mathbf{v}}\to\mathbf{0}$ 时 $\mathbf{K}_k$ 使 $\mathbf{H}_k\mathbf{K}_k\to\mathbf{I}$（$\mathbf{H}_k$ 方阵可逆时即 $\mathbf{K}_k\to\mathbf{H}_k^{-1}$），$\hat{\mathbf{x}}_k$ 在被观测的方向上几乎完全采纳观测，这些方向上的后验方差趋于零（$\mathbf{H}_k\hat{\mathbf{P}}_k\mathbf{H}_k^\top\to\mathbf{0}$；只有 $\mathbf{H}_k$ 方阵可逆、观测覆盖全部状态时才有 $\hat{\mathbf{P}}_k\to\mathbf{0}$，其余方向仍有不确定度）；反之观测极差 $\boldsymbol{\Sigma}_{\mathbf{v}}\to\infty$ 或先验极准 $\check{\mathbf{P}}_k\to\mathbf{0}$ 时 $\mathbf{K}_k\to\mathbf{0}$、$\hat{\mathbf{x}}_k\to\check{\mathbf{x}}_k$，新息被忽略。这与地基部加权最小二乘里 $\boldsymbol{\Sigma}^{-1}$ 给残差配权重是同一思想的递归化 [Barfoot, 2024]。

**协方差形式与信息形式的代价对偶。** 细看两组更新会发现一处漂亮的对偶。*校正*步在*信息形式*（[式 (3.8)](#eq-kf-info-P)、[式 (3.10)](#eq-kf-info-x)）下只是*相加*——多个传感器逐个把 $\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}$、$\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{z}$ 叠上去即可，无需求 $M\times M$ 的新息逆；但*预测*步在*协方差形式* $\mathbf{A}\hat{\mathbf{P}}\mathbf{A}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$ 下更省（信息形式的预测要两次求逆）。所以两种形式在预测 / 校正的代价上*互补*：观测多、预测少的场景偏爱信息形式，反之偏爱协方差形式。这正是 [第 1 章](01_状态估计作为概率推断.md) “独立高斯相乘 $=$ 信息相加”的递归落地。既然两种形式各有所长，就把信息形式收成一组独立命名的递归。记信息矩阵 $\boldsymbol{\Lambda}=\mathbf{P}^{-1}$ 与*信息向量* $\boldsymbol{\eta}=\boldsymbol{\Lambda}\,\mathbf{x}$（注意 $\boldsymbol{\eta}$ 不是状态本身，要状态时须解 $\mathbf{x}=\boldsymbol{\Lambda}^{-1}\boldsymbol{\eta}$）。

<a id="prop-info-filter"></a>

> [!NOTE]
> **命题 3.1：信息滤波（IF）递归**
>
> 线性高斯系统 [式 (3.5)](#eq-lg-model) 的卡尔曼滤波在*信息形式*下为 [Thrun et al., 2005; Barfoot, 2024]：
>
>
> <a id="eq-if-predict"></a>
> <a id="eq-if-correct"></a>
>
> $$
> \begin{align*}
> \text{预测：}\quad
>   &\check{\boldsymbol{\Lambda}}_k=\big(\mathbf{A}_{k-1}\hat{\boldsymbol{\Lambda}}_{k-1}^{-1}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}\big)^{-1},
>   &&\check{\boldsymbol{\eta}}_k=\check{\boldsymbol{\Lambda}}_k\big(\mathbf{A}_{k-1}\hat{\boldsymbol{\Lambda}}_{k-1}^{-1}\hat{\boldsymbol{\eta}}_{k-1}+\mathbf{u}_k\big); \tag{3.15} \\
> \text{校正：}\quad
>   &\hat{\boldsymbol{\Lambda}}_k=\check{\boldsymbol{\Lambda}}_k+\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k,
>   &&\hat{\boldsymbol{\eta}}_k=\check{\boldsymbol{\eta}}_k+\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{z}_k. \tag{3.16}
> \end{align*}
> $$
>
>
> 它与 KF（[定理 3.2](#thm-kf)）给出*完全相同*的估计，只是*代价结构对偶*：校正只是*两项相加*（多个独立观测可逐个累加，无需求 $M\times M$ 新息逆），而预测要*两次求逆*。

> [!NOTE]
> **证明：要点**
>
> 校正即 [式 (3.8)](#eq-kf-info-P)、[式 (3.10)](#eq-kf-info-x) 两式（信息相加），改记 $\boldsymbol{\Lambda},\boldsymbol{\eta}$ 即得。预测把协方差形式 $\check{\mathbf{P}}_k=\mathbf{A}\hat{\mathbf{P}}_{k-1}\mathbf{A}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$ 两边求逆得 $\check{\boldsymbol{\Lambda}}_k$，均值式由 $\check{\boldsymbol{\eta}}_k=\check{\boldsymbol{\Lambda}}_k\check{\mathbf{x}}_k$、$\check{\mathbf{x}}_k=\mathbf{A}\hat{\mathbf{x}}_{k-1}+\mathbf{u}_k$、$\hat{\mathbf{x}}_{k-1}=\hat{\boldsymbol{\Lambda}}_{k-1}^{-1}\hat{\boldsymbol{\eta}}_{k-1}$ 代入得到。0213END

信息形式还有两处协方差形式做不到的事。其一，它能表达“*全局无知*”——令 $\boldsymbol{\Lambda}\to\mathbf{0}$ 即“对状态一无所知”的弥散先验（协方差形式要写 $\mathbf{P}\to\infty$，无法数值表示），故信息滤波适合无先验启动与多机融合（各方信息直接相加）。其二，在 SLAM 里信息矩阵天然*近似稀疏*（远处路标间几乎无直接信息耦合），*稀疏扩展信息滤波*（SEIF [Thrun et al., 2005]）正是主动把 $\boldsymbol{\Lambda}$ 的弱元素置零以换近常数时间更新——但这一步稀疏化是*近似*（丢了弱耦合），其一致性争议也促成了后来向因子图*精确*稀疏（批量优化部）的转向。

### 卡尔曼滤波就是批量 MAP 的因果递归

现在可以把本章与地基部的批量 MAP 正式接上：不只是形状相同，而是每个时刻的数值都相同。

<a id="thm-kf-map"></a>

> [!WARNING]
> **定理 3.3：KF $\equiv$ 批量 MAP 的递归**
>
> 在线性高斯下，卡尔曼滤波在每个时刻给出的 $\hat{\mathbf{x}}_k,\hat{\mathbf{P}}_k$，与*用至 $k$ 时刻全部数据*的批量 MAP（[第 2 章](02_批量最小二乘、递归与因子图.md)）的边缘后验*完全相同*，并非近似。

> [!NOTE]
> **证明：证明思路**
>
> 把“至 $k-1$ 的全部历史数据”用一个等价先验 $\{\hat{\mathbf{x}}_{k-1},\hat{\mathbf{P}}_{k-1}\}$ 代替（马尔可夫性保证线性高斯下这一替代精确），构造仅含 $\{\hat{\mathbf{x}}_{k-1},\mathbf{u}_k,\mathbf{z}_k\}$ 的小批量最小二乘，解其正规方程、用舒尔补消去 $\mathbf{x}_{k-1}$，再用 SMW 化简，恰好得到 [式 (3.12)](#eq-kf-predict)、[式 (3.13)](#eq-kf-gain)、[式 (3.14)](#eq-kf-correct)。完整代数见 [3.5](#sec-eskf-appendix)。根因仍是那处和谐：线性高斯后验精确高斯、均值 $=$ 众数，故 MAP 与贝叶斯同解。

[第 2 章](02_批量最小二乘、递归与因子图.md) 已从结构上证明“批量 $=$ 递归”“KF 是批量 MAP 的前向段”（[定理 2.3](02_批量最小二乘、递归与因子图.md#thm-kf-from-map)）；[定理 3.3](#thm-kf-map) 补上最后一块——不只是结构同型，而是*每个时刻的数值都逐位相等*。合起来这句话可以放心地记住：**滤波不是另一套理论，而是批量 MAP 的因果递归实现**。它也已经预告了非线性的分水岭——一旦模型非线性，后验不再高斯、均值 $\ne$ 众数，KF 的各种推广就沿着“追众数”与“追均值”两条路分化开去（非线性部）。

**把这句话画到因子图上：滤波 $=$ 边缘化历史、只留当前。** 用 [第 2 章](02_批量最小二乘、递归与因子图.md) 的因子图语言（[定义 2.1](02_批量最小二乘、递归与因子图.md#def-factor-graph)）看这台滤波器，本质会更透。每来一个时刻，图上就长出一个新状态节点 $\mathbf{x}_k$、挂上一条连接 $\mathbf{x}_{k-1}$ 与 $\mathbf{x}_k$ 的运动因子，再挂上一条 $\mathbf{x}_k$ 的观测因子。卡尔曼滤波的*预测步*做的事，正是把旧节点 $\mathbf{x}_{k-1}$ *边缘化掉*（用舒尔补消元），只保留它对 $\mathbf{x}_k$ 的边缘置信度；*校正步*再把观测因子并进来。而在线性高斯下，边缘化一个高斯节点*仍是精确的*（高斯边缘还是高斯），这正是 KF “精确”二字的几何来源——它不丢任何信息，只是把历史压缩进当前节点的均值与协方差里。

这一句同时为非线性部 立好了问题。当模型非线性时，边缘化一个节点*不再*让置信度精确保持高斯——那个被 [式 (3.3)](#eq-bayes-filter) 的积分卡住的难点重新出现。于是非线性部 的四条路线（线性化、矩匹配、样本、集合），本质上就是*四种近似这一步边缘化*的办法。读者可以带着这个问题往下走：当“边缘化历史”不再精确，我们该用什么代价把它近似回来？

> [!CAUTION]
> **陷阱：数值实现：协方差更新别直接用 $(\mathbf{I}-\mathbf{K}\mathbf{H})\check{\mathbf{P}}$**
>
> [式 (3.14)](#eq-kf-correct) 的 $\hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{P}}_k$ 在浮点下*不保证对称正定*（减法相消、$\mathbf{K}$ 略有误差就破坏对称），长跑后 $\hat{\mathbf{P}}$ 可能出现负特征值致滤波发散。对策：用对称形式 $\hat{\mathbf{P}}_k=\check{\mathbf{P}}_k-\mathbf{K}_k\mathbf{S}_k\mathbf{K}_k^\top$，或对任意（哪怕次优）$\mathbf{K}$ 都给出对称正定结果的 **Joseph 形式**
>
>
> $$
> \hat{\mathbf{P}}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{P}}_k(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)^\top+\mathbf{K}_k\boldsymbol{\Sigma}_{\mathbf{v}}\mathbf{K}_k^\top,
> $$
>
>
> 工程实现强烈推荐后者。更彻底的稳健化是*平方根滤波*：直接传播协方差的平方根因子（Cholesky 因子或其变体）而非 $\mathbf{P}$ 本身，把条件数从 $\kappa(\mathbf{A})^2$ 开方回 $\kappa(\mathbf{A})$；其理由与优化侧的 $\sqrt{}$SAM 完全同源，完整数值论证集中放在 [第 12.6 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-solve)（批量优化部），此处只点明滤波侧同理（经典实现是平方根信息滤波 SRIF 与 Bierman 的 UD 分解）。

<a id="ex-kf-1d"></a>

> [!TIP]
> **例 3.1：一维定位的两步 KF 手算**
>
> 一维常速模型 $x_k=x_{k-1}+u_k+w_k$、$z_k=x_k+v_k$，$\boldsymbol{\Sigma}_{\mathbf{w}}=Q$、$\boldsymbol{\Sigma}_{\mathbf{v}}=R$（标量）。由 [定理 3.2](#thm-kf)：预测 $\check{x}_k=\hat{x}_{k-1}+u_k$、$\check{P}_k=\hat{P}_{k-1}+Q$；增益 $K_k=\check{P}_k/(\check{P}_k+R)\in(0,1)$；校正 $\hat{x}_k=\check{x}_k+K_k(z_k-\check{x}_k)=(1-K_k)\check{x}_k+K_k z_k$（预测与观测的凸组合）、$\hat{P}_k=(1-K_k)\check{P}_k=\dfrac{R}{\check{P}_k+R}\check{P}_k$。可见 $\hat{P}_k<\check{P}_k$ 且 $\hat{P}_k<R$——后验比先验和单次观测都更确定，这正是 [图 3.2](#fig-eskf-predict-correct) 椭圆“先胀后缩”的标量版。（对应 SER2 习题 4.7。）

> [!WARNING]
> **练习**
>
> 1.  由 [式 (3.8)](#eq-kf-info-P)、[式 (3.10)](#eq-kf-info-x) 与 SMW 推出 [式 (3.13)](#eq-kf-gain) 的两种等价增益 $\mathbf{K}_k=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}=\check{\mathbf{P}}_k\mathbf{H}_k^\top(\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$。要点：对 $\hat{\mathbf{P}}_k^{-1}=\check{\mathbf{P}}_k^{-1}+\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}$ 用 SMW（[引理 1.1](01_状态估计作为概率推断.md#lem-smw)）求 $\hat{\mathbf{P}}_k$ 再代入。
>
> 2.  接 [例 3.1](#ex-kf-1d)：取 $\hat{x}_0=0,\hat{P}_0=1,Q=1,R=1/2$，手算 $k=1$（$u_1=1,z_1=2$）的 $\check{P}_1,K_1,\hat{P}_1,\hat{x}_1$，并观察 $\hat{P}_1$ 如何先因预测变大、再因观测变小。
>
> 3.  （概念）为什么推导三“方差最小化”不需要高斯假设，而推导一、二需要？它们各自求的到底是后验的什么量（众数 / 条件均值 / 最小方差线性估计）？

<a id="sec-rts"></a>
## RTS 平滑：用未来数据回修过去
卡尔曼滤波是*因果*的：估计 $\mathbf{x}_k$ 时只用了 $\le k$ 的数据。但很多任务允许离线——建图、标定、轨迹重放——这时 $k$ 时刻之后的观测也已到手，[式 (3.1)](#eq-eskf-fwd-bwd) 的*后向*因子不再是空的。把未来数据也用上去回估过去状态，就是*平滑*。它凭什么更准？——因为它多用了信息：估 $\mathbf{x}_k$ 时，未来的观测通过运动链条也约束了 $\mathbf{x}_k$（“站在未来回看你当时该在哪”），而滤波把这份约束丢掉了。所以问题不是平滑*要不要*更准，而是*怎样*把这份未来信息高效地加回去。

在动手写 RTS 的具体公式之前，先补上一层它所在的*分布层母方程*。滤波有一条对任何模型都精确的贝叶斯滤波方程（[定理 3.1](#thm-bayes-filter)），平滑同样有一条与之*对偶*的母方程——一切平滑器（线性 RTS、非线性 EKS/UKS/CKS、粒子 FFBS）都是它在不同近似下的落地。先立住它，下面的 RTS 就不再是凭空写出的公式，而是它在线性高斯下的精确特例。

<a id="thm-bayes-smoother"></a>

> [!WARNING]
> **定理 3.4：一般贝叶斯平滑方程**
>
> 在模型 [式 (3.2)](#eq-bf-model) 的马尔可夫假设下，平滑分布满足一条从末端 $k=K$ 向前的*后向*递归 [S, 2023]：
>
>
> <a id="eq-bayes-smoother"></a>
>
> $$
> \underbrace{p(\mathbf{x}_k\mid\mathbf{z}_{0:K})}_{\text{平滑后验}}
>   =\underbrace{p(\mathbf{x}_k\mid\mathbf{z}_{0:k})}_{\text{滤波后验}}
>   \int \frac{\overbrace{p(\mathbf{x}_{k+1}\mid\mathbf{x}_k)}^{\text{转移核}}\;
>    \overbrace{p(\mathbf{x}_{k+1}\mid\mathbf{z}_{0:K})}^{\text{下一时刻平滑后验}}}
>    {\underbrace{p(\mathbf{x}_{k+1}\mid\mathbf{z}_{0:k})}_{\text{下一时刻预测}}}\,\mathrm{d}\mathbf{x}_{k+1}, \tag{3.17}
> $$
>
>
> 以末端滤波后验 $p(\mathbf{x}_K\mid\mathbf{z}_{0:K})$ 为起点向前迭代。（为简洁省去对输入 $\mathbf{u}_{1:K}$ 与初始先验的条件依赖，它们始终被携带；转移核 $p(\mathbf{x}_{k+1}\mid\mathbf{x}_k)$ 含当步输入 $\mathbf{u}_{k+1}$。）

> [!NOTE]
> **证明**
>
> 四步，全靠马尔可夫性、无近似。*(1) 后向条件独立.* 给定 $\mathbf{x}_{k+1}$，未来数据 $\mathbf{z}_{k+1:K}$ 只透过 $\mathbf{x}_{k+1}$ 才能影响 $\mathbf{x}_k$，故 $\mathbf{x}_k$ 与未来*条件独立*：
>
>
> $$
> p(\mathbf{x}_k\mid\mathbf{x}_{k+1},\mathbf{z}_{0:K})=p(\mathbf{x}_k\mid\mathbf{x}_{k+1},\mathbf{z}_{0:k}).
> $$
>
>
> *(2) 贝叶斯翻转.* 对右端用贝叶斯规则（[式 (1.4)](01_状态估计作为概率推断.md#eq-bayes)）把 $\mathbf{x}_{k+1},\mathbf{x}_k$ 互换，并用“运动只依赖当前态” $p(\mathbf{x}_{k+1}\mid\mathbf{x}_k,\mathbf{z}_{0:k})=p(\mathbf{x}_{k+1}\mid\mathbf{x}_k)$：
>
>
> $$
> p(\mathbf{x}_k\mid\mathbf{x}_{k+1},\mathbf{z}_{0:k})
>   =\frac{p(\mathbf{x}_{k+1}\mid\mathbf{x}_k)\,p(\mathbf{x}_k\mid\mathbf{z}_{0:k})}{p(\mathbf{x}_{k+1}\mid\mathbf{z}_{0:k})}.
> $$
>
>
> *(3) 用 $\mathbf{x}_{k+1}$ 的平滑分布边缘化.*
>
>
> $$
> p(\mathbf{x}_k\mid\mathbf{z}_{0:K})=\int p(\mathbf{x}_k\mid\mathbf{x}_{k+1},\mathbf{z}_{0:K})\,p(\mathbf{x}_{k+1}\mid\mathbf{z}_{0:K})\,\mathrm{d}\mathbf{x}_{k+1}.
> $$
>
>
> *(4)* 把 (1) 的等式与 (2) 的结果代入 (3)，并将不含 $\mathbf{x}_{k+1}$ 的滤波后验 $p(\mathbf{x}_k\mid\mathbf{z}_{0:k})$ 提到积分外，即得 [式 (3.17)](#eq-bayes-smoother)。0283END

把它与滤波母方程 [式 (3.3)](#eq-bayes-filter) 并读，滤波$\leftrightarrow$平滑的对称一目了然：滤波*前向*递推、每步乘观测似然收紧信念；平滑*后向*递推、每步用“下一时刻已平滑的信念”回修当前——二者共用同一套转移核与滤波后验，只是信息流方向相反。[式 (3.17)](#eq-bayes-smoother) 是*一切*平滑器的共同根：线性高斯下它退化为下面的 RTS（[定理 3.5](#thm-rts)）；高斯近似下退化为非线性 RTS 族 EKS/UKS/CKS（[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)）；样本近似下退化为粒子平滑 FFBS（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)，其后向核正是 [式 (3.17)](#eq-bayes-smoother) 的被积核）。正如贝叶斯滤波方程是 KF 与粒子滤波的共同根，这条平滑母方程给了所有平滑器统一的出发点，也补齐了滤波与平滑之间那本该对称的另一半。

> [!NOTE]
> **注：离散状态侧的对称：前向–后向与 Viterbi**
>
> [第 3.2 节](#sec-bayes-filter) 已点出，状态离散时贝叶斯滤波退化为 HMM 的*前向*算法（[式 (3.4)](#eq-histogram-filter)）。平滑侧完全对称：[式 (3.17)](#eq-bayes-smoother) 在离散状态上即 HMM 的*前向–后向*算法（求每时刻的边缘后验）；若把其中的“求和/积分”换成“取最大”，则得*Viterbi* 算法（求最可能的整条状态路径，即离散版 MAP 平滑）。本卷主线走连续状态、不展开这条离散支线，读者只需知道它与连续平滑共用同一条母方程 [式 (3.17)](#eq-bayes-smoother) [S, 2023]。

线性高斯下，这条母方程有最干净的落地——它就是 BFS [S, 2023] 的*前向–后向*组织：先前向跑一遍卡尔曼滤波、把每步的滤波量存下，再从末端 $k=K$ 起*后向*递推，每步用“未来已平滑好的 $\mathbf{x}_{k}$”去修正“当时只知道过去的 $\mathbf{x}_{k-1}$”。Rauch–Tung–Striebel（RTS）平滑器把这件事写成一组和卡尔曼滤波对称的公式。

<a id="thm-rts"></a>

> [!WARNING]
> **定理 3.5：RTS 平滑器（线性）**
>
> 先前向跑一遍 KF，记滤波量为 $\hat{\mathbf{x}}_{k,f},\hat{\mathbf{P}}_{k,f}$ 与预测量 $\check{\mathbf{x}}_{k,f},\check{\mathbf{P}}_{k,f}$；再从 $k=K$（此时平滑 $=$ 滤波，$\hat{\mathbf{x}}_K=\hat{\mathbf{x}}_{K,f}$）起后向递推，
>
>
> <a id="eq-rts"></a>
> <a id="eq-rts-cov"></a>
>
> $$
> \begin{align*}
> \mathbf{G}_{k-1}&=\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top\check{\mathbf{P}}_{k,f}^{-1}, \tag{3.18} \\
> \hat{\mathbf{x}}_{k-1}&=\hat{\mathbf{x}}_{k-1,f}+\mathbf{G}_{k-1}\big(\hat{\mathbf{x}}_k-\check{\mathbf{x}}_{k,f}\big),\qquad
>   \hat{\mathbf{P}}_{k-1}=\hat{\mathbf{P}}_{k-1,f}+\mathbf{G}_{k-1}\big(\hat{\mathbf{P}}_k-\check{\mathbf{P}}_{k,f}\big)\mathbf{G}_{k-1}^\top, \tag{3.19}
> \end{align*}
> $$
>
>
> $\mathbf{G}_{k-1}$ 称*平滑增益*。RTS 用整段数据精确求解原批量问题、无近似，复杂度仍 $O(K)$。

上一段说 RTS 是母方程 [式 (3.17)](#eq-bayes-smoother) 在线性高斯下的精确特例，这句话必须当场兑现，否则 [定理 3.5](#thm-rts) 就成了凭空写下的一组公式。下面就把母方程代进线性高斯，一路推到 [式 (3.18)](#eq-rts)、[式 (3.19)](#eq-rts-cov)。全程只用两件已有的工具：[命题 1.2](01_状态估计作为概率推断.md#prop-lin-change)（高斯经仿射映射仍是高斯）与 [定理 1.1](01_状态估计作为概率推断.md#thm-schur-cond)（联合高斯的条件化），不需要矩阵求逆引理。

> [!NOTE]
> **证明：[定理 3.5](#thm-rts) 的证明：把 [式 (3.17)](#eq-bayes-smoother) 代入线性高斯**
>
> 母方程 [式 (3.17)](#eq-bayes-smoother) 的被积核是*后向核* $p(\mathbf{x}_{k-1}\mid\mathbf{x}_k,\mathbf{z}_{0:k-1})$——注意它的条件里只有*到 $k-1$ 为止*的观测，这是马尔可夫性给的：一旦 $\mathbf{x}_k$ 已知，$k$ 时刻及以后的观测就不再给 $\mathbf{x}_{k-1}$ 添任何信息。于是整条推导分三步。
>
> *第一步：写出 $(\mathbf{x}_{k-1},\mathbf{x}_k)$ 在 $\mathbf{z}_{0:k-1}$ 下的联合分布。*前向 KF 跑完 $k-1$ 步后手里有 $p(\mathbf{x}_{k-1}\mid\mathbf{z}_{0:k-1})=\mathcal{N}(\hat{\mathbf{x}}_{k-1,f},\hat{\mathbf{P}}_{k-1,f})$；再由运动模型 [式 (3.5)](#eq-lg-model) 的 $\mathbf{x}_k=\mathbf{A}_{k-1}\mathbf{x}_{k-1}+\mathbf{u}_k+\mathbf{w}_k$，把两个时刻摞成一个向量：
>
>
> $$
> \begin{bmatrix}\mathbf{x}_{k-1}\\\mathbf{x}_k\end{bmatrix}
>   =\begin{bmatrix}\mathbf{I}\\\mathbf{A}_{k-1}\end{bmatrix}\mathbf{x}_{k-1}
>   +\begin{bmatrix}\mathbf{0}\\\mathbf{u}_k\end{bmatrix}
>   +\begin{bmatrix}\mathbf{0}\\\mathbf{w}_k\end{bmatrix}.
> $$
>
>
> 右端是同一个高斯向量的仿射映射（$\mathbf{u}_k$ 是已知输入，只平移均值）加一个独立高斯，按 [命题 1.2](01_状态估计作为概率推断.md#prop-lin-change) 结果仍是高斯，均值与协方差直接算出：
>
>
> $$
> \begin{bmatrix}\mathbf{x}_{k-1}\\\mathbf{x}_k\end{bmatrix}\Bigg|\,\mathbf{z}_{0:k-1}\ \sim\ \mathcal{N}\!\left(
>   \begin{bmatrix}\hat{\mathbf{x}}_{k-1,f}\\ \check{\mathbf{x}}_{k,f}\end{bmatrix},\
>   \begin{bmatrix}
>     \hat{\mathbf{P}}_{k-1,f} & \hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top\\
>     \mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1,f} & \check{\mathbf{P}}_{k,f}
>   \end{bmatrix}\right).
> $$
>
>
> 下块的均值 $\mathbf{A}_{k-1}\hat{\mathbf{x}}_{k-1,f}+\mathbf{u}_k$ 与协方差 $\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$ 正是 KF 的预测步 [式 (3.12)](#eq-kf-predict)，所以直接记成 $\check{\mathbf{x}}_{k,f},\check{\mathbf{P}}_{k,f}$；交叉块 $\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top$ 来自 $\mathbb{E}[(\mathbf{x}_{k-1}-\hat{\mathbf{x}}_{k-1,f})(\mathbf{x}_k-\check{\mathbf{x}}_{k,f})^\top]$，其中 $\mathbf{w}_k$ 与 $\mathbf{x}_{k-1}$ 独立故不贡献。
>
> *第二步：对 $\mathbf{x}_k$ 条件化，得到后向核。*把上式代进 [式 (1.12)](01_状态估计作为概率推断.md#eq-schur-cond)（取 $\mathbf{x}\!\leftarrow\!\mathbf{x}_{k-1}$、$\mathbf{y}\!\leftarrow\!\mathbf{x}_k$）：
>
>
> $$
> p(\mathbf{x}_{k-1}\mid\mathbf{x}_k,\mathbf{z}_{0:k-1})
>   =\mathcal{N}\!\Big(\hat{\mathbf{x}}_{k-1,f}+\mathbf{G}_{k-1}(\mathbf{x}_k-\check{\mathbf{x}}_{k,f}),\ \ \hat{\mathbf{P}}_{k-1,f}-\mathbf{G}_{k-1}\check{\mathbf{P}}_{k,f}\mathbf{G}_{k-1}^\top\Big),
> $$
>
>
> 其中 $\mathbf{G}_{k-1}=\boldsymbol{\Sigma}_{xy}\boldsymbol{\Sigma}_{yy}^{-1}=\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top\check{\mathbf{P}}_{k,f}^{-1}$——这就是 [式 (3.18)](#eq-rts)。**平滑增益里为什么是 $\mathbf{A}$ 而不是 $\mathbf{H}$，到这一步就有了答案**：条件化用的交叉协方差是 $\mathbf{x}_{k-1}$ 与 $\mathbf{x}_k$ 之间的，而把这两者联系起来的是转移矩阵；观测矩阵 $\mathbf{H}$ 只在前向那一遍里出现过，它的作用已经吸收进 $\hat{\mathbf{P}}_{k-1,f}$ 了。
>
> *第三步：对 $\mathbf{x}_k$ 求积分，把“后向核”变成“平滑分布”。*母方程 [式 (3.17)](#eq-bayes-smoother) 要求用已经平滑好的 $p(\mathbf{x}_k\mid\mathbf{z}_{0:K})=\mathcal{N}(\hat{\mathbf{x}}_k,\hat{\mathbf{P}}_k)$ 去积掉 $\mathbf{x}_k$。第二步的条件均值是 $\mathbf{x}_k$ 的仿射函数、条件协方差与 $\mathbf{x}_k$ 无关，正好是 [命题 1.2](01_状态估计作为概率推断.md#prop-lin-change) 那类结构，于是均值与协方差各自合成：
>
>
> $$
> \begin{aligned}
> \hat{\mathbf{x}}_{k-1}&=\mathbb{E}\big[\hat{\mathbf{x}}_{k-1,f}+\mathbf{G}_{k-1}(\mathbf{x}_k-\check{\mathbf{x}}_{k,f})\big]
>   =\hat{\mathbf{x}}_{k-1,f}+\mathbf{G}_{k-1}(\hat{\mathbf{x}}_k-\check{\mathbf{x}}_{k,f}), \\
> \hat{\mathbf{P}}_{k-1}&=\underbrace{\hat{\mathbf{P}}_{k-1,f}-\mathbf{G}_{k-1}\check{\mathbf{P}}_{k,f}\mathbf{G}_{k-1}^\top}_{\text{条件协方差（对 }\mathbf{x}_k\text{ 为常量）}}
>   +\underbrace{\mathbf{G}_{k-1}\hat{\mathbf{P}}_k\mathbf{G}_{k-1}^\top}_{\text{条件均值随 }\mathbf{x}_k\text{ 波动的贡献}}
>   =\hat{\mathbf{P}}_{k-1,f}+\mathbf{G}_{k-1}\big(\hat{\mathbf{P}}_k-\check{\mathbf{P}}_{k,f}\big)\mathbf{G}_{k-1}^\top,
> \end{aligned}
> $$
>
>
> 即 [式 (3.19)](#eq-rts-cov)。第二式用的是“条件方差的期望加条件均值的方差”这条全方差分解，在高斯下它是精确的。0328END

这条推导可以在两个极限上当场核对，都取标量、$A_{k-1}=1$、$\hat{P}_{k-1,f}=P$、$\Sigma_{\mathbf{w}}=Q$，此时 $\check{P}_{k,f}=P+Q$、$G_{k-1}=P/(P+Q)$。运动完全无噪声（$Q\to0$）时 $G_{k-1}\to1$：$\mathbf{x}_{k-1}$ 与 $\mathbf{x}_k$ 由确定映射相连，未来学到的东西一分不打折地传回过去。运动噪声压倒一切（$Q\to\infty$）时 $G_{k-1}\to0$：这一步转移把过去和未来彻底切断，未来的观测对 $\mathbf{x}_{k-1}$ 无话可说，平滑值退回滤波值。中间取 $P=Q=1$、并设后一时刻平滑后 $\hat{P}_k=0.5$，则 $G_{k-1}=0.5$、$\hat{P}_{k-1}=1+0.25\times(0.5-2)=0.625<1=\hat{P}_{k-1,f}$——未来数据确实收窄了过去的不确定度。

三处细节值得读进去。其一，*结构对称*：平滑增益 $\mathbf{G}_{k-1}$（[式 (3.18)](#eq-rts)）与卡尔曼增益 [式 (3.13)](#eq-kf-gain) 同型，只是“观测矩阵”换成了转移矩阵 $\mathbf{A}_{k-1}$、“新息”换成了“未来平滑值减当时预测值” $\hat{\mathbf{x}}_k-\check{\mathbf{x}}_{k,f}$——后向这一遍，把“未来”当成了对过去的一次“观测”。其二，*修正而非替换*：[式 (3.19)](#eq-rts-cov) 是在滤波量 $\hat{\mathbf{x}}_{k-1,f}$ 上加一个修正项，未来信息只在预测与平滑*不一致*（$\hat{\mathbf{x}}_k\ne\check{\mathbf{x}}_{k,f}$）时才起作用。其三，*平滑总不逊于滤波*：因 $\hat{\mathbf{P}}_k-\check{\mathbf{P}}_{k,f}$ 恒半负定（未来数据只会增加信息、收缩不确定度），[式 (3.19)](#eq-rts-cov) 的平滑协方差恒*不大于*对应滤波协方差；只有末端 $k=K$ 二者相等（那里本就没有未来）。

这台平滑器与 [第 2 章](02_批量最小二乘、递归与因子图.md) 那句“稀疏 Cholesky 的前向 $=$ 滤波、前向 $+$ 后向 $=$ 平滑”严丝合缝：前向那遍就是 KF，后向这遍就是 [式 (3.18)](#eq-rts)、[式 (3.19)](#eq-rts-cov)，合起来正是块三对角信息矩阵的一次完整“前代–回代”（[算法 2.1](02_批量最小二乘、递归与因子图.md#alg-est-cholesky-smoother)）。换个视角，SER2 [Barfoot, 2024] 则把它看成 [式 (3.1)](#eq-eskf-fwd-bwd) 的“前向 $\times$ 后向”两因子相乘——BFS 的“后向修正”与 SER2 的“后向因子”是同一件事的两种记法，殊途同归。这里要说清两条推导路的分工，免得读者以为其中一条是多余的：上面那条从平滑母方程条件化下来，回答的是“RTS 凭什么成立”，它只用概率工具、与如何求解无关；附录里另有一条从块三对角信息矩阵的 Cholesky 后向回代出发、经多次 SMW 化简到同一组式子（逐式见 [3.5](#sec-eskf-appendix)），回答的是“RTS 与上一章的批量解法是同一次消元”。两条路终点相同、出发点不同，读完一条就能用，两条都读才看得见概率视角与线性代数视角在此重合。

> [!WARNING]
> **练习**
>
> 1.  对 [例 3.1](#ex-kf-1d) 的一维模型写出标量 RTS：$G_{k-1}=\hat{P}_{k-1,f}/\check{P}_{k,f}$，并说明为何 $G_{k-1}\in(0,1)$、平滑方差 $\hat{P}_{k-1}\le\hat{P}_{k-1,f}$。
>
> 2.  （概念）为什么 RTS 的后向递推必须从末端 $k=K$ 起？若从中间某步起，缺了什么？

<a id="sec-consistency"></a>
## 估计器的健康度：无偏、一致与偏置
前面证过：线性高斯下卡尔曼滤波报告的协方差 $\hat{\mathbf{P}}_k$ *恰好*等于真实误差协方差，滤波器对自己的信心分寸不差。但真实系统里模型总有出入——噪声协方差设错、有未建模的偏置——这时滤波器可能*过自信*（报告的协方差比真实误差乐观），自信地走向错误。本节给出诊断这件事的标准工具，并算清一个未补偿的偏置到底如何、以及多严重地毁掉一致性。这一节是选型与调参的依据，也为非线性部的滤波器选型（一致性作判据之一）与批量优化部的优化侧一致性预置工具。

**无偏与一致：定义与统计检验。** 设估计 $\mathcal{N}(\hat{\mathbf{x}}_k,\hat{\mathbf{P}}_k)$、有真值 $\mathbf{x}_{\text{true},k}$，单步误差 $\hat{\mathbf{e}}_k=\hat{\mathbf{x}}_k-\mathbf{x}_{\text{true},k}$。**无偏**指 $\mathbb{E}[\hat{\mathbf{e}}_k]=\mathbf{0}$（误差在零附近徘徊）；**一致**指误差大体落在 $\pm3\sigma_k$ 包络内（$99.7\%$），标量化为 $\mathbb{E}[\hat{e}_k^2/\hat{P}_k]=1$ [Barfoot, 2024]。实践上用*遍历假设*（沿时间平均代替沿试验平均）配统计检验：样本均值落入置信区间判无偏，卡方检验 $\sum_k\hat{e}_k^2/\hat{P}_k$ 落入 $95\%$ 区间判一致。多维情形要把“误差平方 / 方差”换成马氏距离，这就是 NEES 与 NIS。

<a id="def-nees-nis"></a>

> [!TIP]
> **定义 3.1：NEES 与 NIS**
>
> $N$ 维估计的一致性用*归一化估计误差平方*（NEES）：
>
>
> <a id="eq-nees"></a>
>
> $$
> \epsilon_{\text{nees},k}=\hat{\mathbf{e}}_k^\top\hat{\mathbf{P}}_k^{-1}\hat{\mathbf{e}}_k,\qquad
>   \mathbb{E}[\epsilon_{\text{nees},k}]=N\ \text{（一致）}, \tag{3.20}
> $$
>
>
> 即平方马氏距离；$\mathbb{E}[\epsilon_{\text{nees}}]<N$ 称*欠自信*、$>N$ 称*过自信*。无真值时用*归一化新息平方*（NIS）：
>
>
> <a id="eq-nis"></a>
>
> $$
> \epsilon_{\text{nis},k}=\mathbf{e}_{y,k}^\top\mathbf{S}_k^{-1}\mathbf{e}_{y,k},\quad
>   \mathbf{e}_{y,k}=\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k,\quad
>   \mathbf{S}_k=\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}},\quad
>   \mathbb{E}[\epsilon_{\text{nis},k}]=M. \tag{3.21}
> $$
>

NIS 只用*预测态* $\check{\mathbf{x}}_k$ 算新息（$\mathbf{z}_k$ 尚未并入），故可*在线*评估、无需真值——这使它成为工程里最常用的健康度探针。自然会想照此定义一个“运动 NIS”，单独检查 $\boldsymbol{\Sigma}_{\mathbf{w}}$，但无真值时这条路走不通。能算出的预测误差只有 $\mathbf{f}(\hat{\mathbf{x}}_{k-1},\mathbf{u}_k)-\hat{\mathbf{x}}_k=\check{\mathbf{x}}_k-\hat{\mathbf{x}}_k=-\mathbf{K}_k\mathbf{e}_{y,k}$，它只是观测新息经增益映射的结果：协方差是 $\check{\mathbf{P}}_k-\hat{\mathbf{P}}_k=\mathbf{K}_k\mathbf{S}_k\mathbf{K}_k^\top$（秩不超过 $M$，一般奇异），而不是 $\check{\mathbf{P}}_k=\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$。误配成 $\check{\mathbf{P}}_k$ 时，一致的滤波器也只给出 $\mathbb{E}[\epsilon]=N-\operatorname{tr}(\check{\mathbf{P}}_k^{-1}\hat{\mathbf{P}}_k)<N$；改用 $\mathbf{K}_k\mathbf{S}_k\mathbf{K}_k^\top$ 的伪逆归一化，则在 $\mathbf{H}_k$ 行满秩时它与观测 NIS 逐项相等，不带来新信息。要单独检查 $\boldsymbol{\Sigma}_{\mathbf{w}}$，只能借助真值：对预测态做 NEES，即用 $\check{\mathbf{x}}_k-\mathbf{x}_{\text{true},k}$ 配 $\check{\mathbf{P}}_k$，一致时 $\mathbb{E}[\epsilon]=N$。只看观测 NIS 时，两种噪声设错的效应混在同一个新息里，运动模型的协方差错误可能被误读成观测问题。长轨迹（$K>100$）时直接查卡方分位数 $Q_{\chi^2(K)}$ 不便，可用标准正态分位数闭式逼近 [Barfoot, 2024]

<a id="eq-chi2-largeK"></a>

$$
Q_{\chi^2(K)}(y)\approx\tfrac12\big(Q_{\mathcal{N}(0,1)}(y)+\sqrt{2K-1}\big)^2, \tag{3.22}
$$

便于手算长轨迹检验的上下界。还有一处易被忽略：沿时间平均的“遍历版”默认各时刻误差*独立*，但同一条轨迹的估计在不同时刻通常*高度相关*，独立假设失效、逐时刻卡方边界不再可信。此时改用*整条轨迹的单样本聚合 NEES*：把全轨迹误差堆成 $\hat{\mathbf{e}}=[\hat{\mathbf{e}}_0;\dots;\hat{\mathbf{e}}_K]$、配*含时刻间相关块*的完整协方差 $\hat{\mathbf{P}}$，

<a id="eq-nees-aggregate"></a>

$$
\epsilon_{\text{nees}}=\hat{\mathbf{e}}^\top\hat{\mathbf{P}}^{-1}\hat{\mathbf{e}},\qquad \mathbb{E}[\epsilon_{\text{nees}}]=N(K+1), \tag{3.23}
$$

判据为 $N(K+1)$（因只有一条全轨迹样本） [Barfoot, 2024]。**维数别数错**：$k$ 从 $0$ 数到 $K$ 共 $K+1$ 个时刻、每个 $N$ 维，故堆起来是 $N(K+1)$ 维而不是 $NK$ 维；长轨迹下这一格之差只占 $1/(K+1)$，但短轨迹上会把判据系统性地压低一格。

**未补偿的偏置：一致性如何被系统性地毁掉。** 一致性最常见的杀手不是噪声设错，而是*偏置*——加速度计的零偏、观测的系统性偏移。下面这条定理算清它的破坏力，且结论对偏置正负一视同仁。

<a id="thm-bias-overconfident"></a>

> [!WARNING]
> **定理 3.6：未补偿偏置使 KF 过自信（不可观模态无界、可观模态趋有限稳态偏差）**
>
> 设带偏置的线性时不变系统 $\mathbf{x}_k=\mathbf{A}\mathbf{x}_{k-1}+\mathbf{B}(\mathbf{u}_k+\bar{\mathbf{u}})+\mathbf{w}_k$、$\mathbf{z}_k=\mathbf{H}\mathbf{x}_k+\bar{\mathbf{z}}+\mathbf{v}_k$，其中 $\bar{\mathbf{u}},\bar{\mathbf{z}}$ 为未知输入 / 观测偏置，但 KF 按*零偏置*模型运行。则 KF 估计*有偏*（$\mathbb{E}[\hat{\mathbf{e}}_k]\ne\mathbf{0}$）、且报告的 $\hat{\mathbf{P}}_k$ 比真实的*均方误差* $\mathbb{E}[\hat{\mathbf{e}}_k\hat{\mathbf{e}}_k^\top]$ 偏小（过自信、不一致），无论偏置正负皆如此。这里说的是均方误差而不是协方差，区别要紧：常值偏置只平移误差分布、不改变它的*中心*二阶矩，所以 $\hat{\mathbf{P}}_k$ 仍然等于误差的协方差 $\mathbb{E}[\hat{\mathbf{e}}\hat{\mathbf{e}}^\top]-\mathbb{E}[\hat{\mathbf{e}}]\mathbb{E}[\hat{\mathbf{e}}]^\top$；协方差递推本身没错，错的是拿它当"离真值多远"的度量——而一致性检验（NEES）量的正是后者，即均方误差。至于偏差随时间的走向：*不可观 / 未校正*的偏置模态随 $k$ 无界累积，而*可观测*模态因滤波误差动力学稳定，其均值偏差收敛到有限的*稳态*有偏值。

> [!NOTE]
> **证明：误差动力学（逐步代数）**
>
> 定义预测 / 校正误差 $\check{\mathbf{e}}_k=\check{\mathbf{x}}_k-\mathbf{x}_k$、$\hat{\mathbf{e}}_k=\hat{\mathbf{x}}_k-\mathbf{x}_k$。由 KF 递推与真实（带偏置）动力学相减，得误差动力学
>
>
> $$
> \check{\mathbf{e}}_k=\mathbf{A}\hat{\mathbf{e}}_{k-1}-(\mathbf{B}\bar{\mathbf{u}}+\mathbf{w}_k),\qquad
>   \hat{\mathbf{e}}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H})\check{\mathbf{e}}_k+\mathbf{K}_k(\bar{\mathbf{z}}+\mathbf{v}_k).
> $$
>
>
> 取期望（$\mathbb{E}[\mathbf{w}_k]=\mathbb{E}[\mathbf{v}_k]=\mathbf{0}$，$\mathbb{E}[\hat{\mathbf{e}}_0]=\mathbf{0}$）：$\mathbb{E}[\check{\mathbf{e}}_1]=-\mathbf{B}\bar{\mathbf{u}}$、$\mathbb{E}[\hat{\mathbf{e}}_1]=-(\mathbf{I}-\mathbf{K}_1\mathbf{H})\mathbf{B}\bar{\mathbf{u}}+\mathbf{K}_1\bar{\mathbf{z}}$——只要 $\bar{\mathbf{u}}\ne\mathbf{0}$ 或 $\bar{\mathbf{z}}\ne\mathbf{0}$ 即*有偏*。再算二阶矩：把 $\check{\mathbf{e}}_1$ 写成“零均值部分 $+$ 偏置常量 $-\mathbf{B}\bar{\mathbf{u}}$”，外积取期望、交叉项因零均值部分期望为零而消，得
>
>
> $$
> \mathbb{E}[\check{\mathbf{e}}_1\check{\mathbf{e}}_1^\top]=\check{\mathbf{P}}_1+(\mathbf{B}\bar{\mathbf{u}})(\mathbf{B}\bar{\mathbf{u}})^\top
>   \;\Longrightarrow\;
>   \check{\mathbf{P}}_1=\mathbb{E}[\check{\mathbf{e}}_1\check{\mathbf{e}}_1^\top]-\mathbb{E}[\check{\mathbf{e}}_1]\mathbb{E}[\check{\mathbf{e}}_1]^\top,
> $$
>
>
> 即 KF 报告的 $\check{\mathbf{P}}_1$ *比真实的均方误差小*了一个偏置外积（恒半正定）；注意左边那个恒等式同时说明 $\check{\mathbf{P}}_1$ 仍然*等于*误差的中心协方差，被偏置抬高的是原点二阶矩。校正同理 $\hat{\mathbf{P}}_1=\mathbb{E}[\hat{\mathbf{e}}_1\hat{\mathbf{e}}_1^\top]-\mathbb{E}[\hat{\mathbf{e}}_1]\mathbb{E}[\hat{\mathbf{e}}_1]^\top$。因偏置外积*非负且与偏置正负无关*，KF 恒过自信。至于偏置*均值*随时间的传播，由误差动力学的转移阵 $\mathbf{A}(\mathbf{I}-\mathbf{K}\mathbf{H})$ 驱动：在*不可观 / 无阻尼*（如积分型）模态上它随 $k$ 无界累积；而当该转移阵 Schur 稳定时（可观测、可检测下成立，[第 4.1 节](04_稳态、连续时间与连续-离散卡尔曼滤波.md#sec-kfcd-steadystate) 由 DARE 证其谱半径 $<1$），可观测模态的偏差收敛到*有限稳态*。故*过自信*对一切模态成立，*无界*只发生在不可观模态 [Barfoot, 2024]。

**已知偏置直接补偿；未知偏置状态增广。** 若偏置已知，把它代入 KF 五式即恢复无偏一致（预测均值加 $\mathbf{B}\bar{\mathbf{u}}$、校正新息减 $\bar{\mathbf{z}}$）。但偏置通常未知且随时间漂移，此时把它建成*随机游走* $\bar{\mathbf{u}}_k=\bar{\mathbf{u}}_{k-1}+\mathbf{s}_k$（$\mathbf{s}_k\sim\mathcal{N}(\mathbf{0},\mathbf{W})$）纳入*增广状态* $\mathbf{x}_k'=[\mathbf{x}_k;\bar{\mathbf{u}}_k]$，得增广系统 $\mathbf{A}'=\big[\begin{smallmatrix}\mathbf{A}&\mathbf{B}\\\mathbf{0}&\mathbf{I}\end{smallmatrix}\big]$、$\boldsymbol{\Sigma}_{\mathbf{w}}'=\mathrm{diag}(\boldsymbol{\Sigma}_{\mathbf{w}},\mathbf{W})$、$\mathbf{H}'=[\mathbf{H}\ \mathbf{0}]$，回到无偏系统再跑 KF。能否估出，取决于*增广可观测性*（[第 2.1.2 节](02_批量最小二乘、递归与因子图.md#sec-est-observability)）：原系统 $\mathrm{rank}\,\mathcal{O}=N$ 不够，须 $\mathrm{rank}\,\mathcal{O}'=N+U$（$U=\dim\bar{\mathbf{u}}$），其中 $\mathcal{O}'=[\mathbf{H}';\mathbf{H}'\mathbf{A}';\dots;\mathbf{H}'\mathbf{A}'^{(N+U-1)}]$。

<a id="ex-bias-obs"></a>

> [!TIP]
> **例 3.2：偏置可观测性三例**
>
> 取小车 $\mathbf{A}=\big[\begin{smallmatrix}1&1\\0&1\end{smallmatrix}\big]$、$\mathbf{H}=[1\ 0]$（位置可测），原系统 $\mathrm{rank}\,\mathcal{O}=2=N$ 可观 [Barfoot, 2024]。
>
> - **加速度上的输入偏置**（$\mathbf{B}=[0;1]$，$U=1$）：$\mathcal{O}'=\big[\begin{smallmatrix}1&0&0\\1&1&0\\1&2&1\end{smallmatrix}\big]$，$\mathrm{rank}=3=N+U$，*可观*——偏置能估出。
>
> - **速度与加速度上都有输入偏置**（$\mathbf{B}=\mathbf{I}_2$，$U=2$）：$\mathcal{O}'$ 第 2、3 列相同，$\mathrm{rank}=3<4=N+U$，*不可观*——估不出。
>
> - **测量偏置（极简 SLAM）**（$\bar{\mathbf{z}}\ne\mathbf{0}$，$\mathbf{H}'=[\mathbf{H}\ 1]$，$U=1$）：$\mathcal{O}'=\big[\begin{smallmatrix}1&0&1\\1&1&1\\1&2&1\end{smallmatrix}\big]$ 第 1、3 列相同，$\mathrm{rank}=2<3$，*不可观*，零空间 $\mathrm{span}\{[1,0,-1]^\top\}$ 表示“把小车与地标一起平移、测量不变”。此时批量解有*无穷多解*、KF 把偏置*停在初值*。这正是 SLAM 全局平移不可观的极简原型。

**增广不可观时的第三条路：Schmidt-KF（“考虑”参数而不估它）。** 上例第三种情形（测量偏置不可观）暴露了状态增广的边界：*增广可观测性不足时，把参数放进状态只会让它停在初值*，同时白白增大状态维、还给出一个假装“已估出”的数值。此时还有一条不那么贪心的路——*Schmidt-KF*（又称“考虑参数”滤波，consider-parameter filter）：把标定残余、安装角、尺度因子这类*缓变讨厌参数*的不确定度**计入协方差传播，但不把它们当状态去估**。做法是在协方差里保留参数块与状态块的交叉项（于是参数的不确定度会*正确地*放大状态协方差），却不对参数施加校正。代价是估计精度不如可观测情形下的增广 KF，换来的是**诚实**：滤波不再对自己一无所知的量假装有知，也就不会因此过自信（[定理 3.6](#thm-bias-overconfident) 那条“未补偿偏置使 KF 过自信”正是不诚实的后果）。$\Rightarrow$ **三选一的判据是增广可观测性**：可观就增广估出来；不可观且影响可忽略就直接补偿或忽略；不可观但影响不可忽略，就用 Schmidt-KF 把它的不确定度*携带*起来。本卷不展开其递推式，读者可从 Anderson 与 Moore 的《Optimal Filtering》 [Anderson et al., 2007] 一线追下去。

**协方差从哪来：监督式 vs 自适应估计。** KF 的 $\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}}$ 常靠数据手册或试错，设不准就直接导致不一致。两条从数据估出协方差的系统办法 [Barfoot, 2024]。其一*监督式*（有真值）：在有高质量真值的训练集上用真值算出运动误差 $\mathbf{e}_{v,k}=\mathbf{x}_{\text{true},k}-\mathbf{A}_{k-1}\mathbf{x}_{\text{true},k-1}-\mathbf{u}_k$ 与观测误差 $\mathbf{e}_{y,k}=\mathbf{z}_k-\mathbf{H}_k\mathbf{x}_{\text{true},k}$（注意这里的 $\mathbf{e}_{y,k}$ 用真值，不是 [式 (3.21)](#eq-nis) 的新息），先算误差样本均值去偏，再用 Bessel 修正的样本协方差估

<a id="eq-eskf-supcov"></a>

$$
\boldsymbol{\Sigma}_{\mathbf{w}}=\frac{1}{K-1}\sum_{k=1}^{K}(\mathbf{e}_{v,k}-\bar{\mathbf{e}}_v)(\mathbf{e}_{v,k}-\bar{\mathbf{e}}_v)^\top,\quad
  \boldsymbol{\Sigma}_{\mathbf{v}}=\frac{1}{K}\sum_{k=0}^{K}(\mathbf{e}_{y,k}-\bar{\mathbf{e}}_y)(\mathbf{e}_{y,k}-\bar{\mathbf{e}}_y)^\top, \tag{3.24}
$$

估出后用于无真值的实际运行（用 [定义 3.1](#def-nees-nis) 在独立验证集上核质量）。其二*自适应*（无真值）：用拖尾窗 $L$ 个新息的样本协方差 $\mathbf{S}_{y,k}$，令其等于理论新息协方差 $\mathbf{H}\check{\mathbf{P}}\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}$ 反解

<a id="eq-eskf-adapcov"></a>

$$
\boldsymbol{\Sigma}_{\mathbf{v},k}=\mathbf{S}_{y,k}-\frac{1}{L}\sum_{\ell=k-L}^{k-1}\mathbf{H}_\ell\check{\mathbf{P}}_\ell\mathbf{H}_\ell^\top. \tag{3.25}
$$

这条式子直接用会出事，三点必须补上。其一，右端是两个估计量相减，样本涨落完全可能让结果*不是半正定*的——甚至出现负对角元，代回滤波器立刻发散。工程上的做法是把结果投影回半正定锥（取对称化后作特征分解、把负特征值截为零或一个小正下限），或者直接对 $\boldsymbol{\Sigma}_{\mathbf{v}}$ 的对角元设下限。其二，窗内的新息并非独立同分布——它们由同一条滤波轨迹产生，前后相关，故样本协方差 $\mathbf{S}_{y,k}$ 的有效样本数小于 $L$，$L$ 取小了估计噪声很大、取大了跟不上真实噪声的变化；实用做法是换成带遗忘因子的指数加权递推，用一个参数同时控制这两头。其三，这条反解假设了模型其余部分（$\mathbf{H},\check{\mathbf{P}}$）是对的：若真正的病因是偏置或模型失配，它会把这份误差错误地记到 $\boldsymbol{\Sigma}_{\mathbf{v}}$ 头上，越调越偏——所以自适应之前应先用 [定义 3.1](#def-nees-nis) 判一次病因。 *过程噪声*也能反解，但要用对协方差。无真值时可用的是状态修正量 $\Delta\mathbf{x}_k=\hat{\mathbf{x}}_k-\check{\mathbf{x}}_k=\mathbf{K}_k\mathbf{e}_{y,k}$，上文讨论“运动 NIS”时已算出它的理论协方差是 $\check{\mathbf{P}}_k-\hat{\mathbf{P}}_k=\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}-\hat{\mathbf{P}}_k$；令窗内样本协方差 $\mathbf{S}_{\Delta x,k}$ 等于它，得

$$
\boldsymbol{\Sigma}_{\mathbf{w},k}=\mathbf{S}_{\Delta x,k}+\hat{\mathbf{P}}_k-\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{A}_{k-1}^\top .
$$

若漏掉 $\hat{\mathbf{P}}_k$ 一项（即误把 $\check{\mathbf{P}}_k$ 当作修正量的协方差），估出的 $\boldsymbol{\Sigma}_{\mathbf{w}}$ 会系统性偏小。$\Delta\mathbf{x}_k$ 的原料仍是新息，所以这条式子并不提供独立于新息的信息，上面三条注意事项照样适用。它假设滤波器在估协方差前已无偏一致、噪声加性、协方差变化不太快——本质就是*让滤波器按 NIS 检验变得一致*（把这条“反解协方差令一致”的思想搬到优化侧、为每条边膨胀协方差，就是批量优化部鲁棒化 [第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 的做法）。

**那个被扔掉的常数：边缘似然与能量函数。** 现在把 [式 (3.7)](#eq-kf-quadform) 里搁置的 $c_k$ 取回来。它装的是 $p(\mathbf{z}_k\mid\mathbf{z}_{0:k-1})$——在只知道 $k$ 时刻之前的数据时，这一帧观测“本该长什么样”的分布，称为该步的*边缘似然*（marginal likelihood）或*证据*（evidence）。线性高斯下它有闭式，而且所有零件本节都已备齐：把观测式 $\mathbf{z}_k=\mathbf{H}_k\mathbf{x}_k+\mathbf{v}_k$ 里的 $\mathbf{x}_k$ 按预测分布 $\mathcal{N}(\check{\mathbf{x}}_k,\check{\mathbf{P}}_k)$ 积掉，线性变换加独立噪声仍是高斯，直接取矩即得

<a id="eq-kf-evidence"></a>

$$
p(\mathbf{z}_k\mid\mathbf{z}_{0:k-1})=\mathcal{N}\big(\mathbf{z}_k;\;\mathbf{H}_k\check{\mathbf{x}}_k,\;\mathbf{S}_k\big),\qquad
  \mathbf{S}_k=\mathbf{H}_k\check{\mathbf{P}}_k\mathbf{H}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}} . \tag{3.26}
$$

右端的两个量正是 [式 (3.13)](#eq-kf-gain) 里已经算过的新息均值与新息协方差——**KF 每跑一步，顺手就把这一步的边缘似然算出来了，不需要任何额外计算**。取负对数，记 $\boldsymbol{\nu}_k=\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k$ 为新息，得该步的*能量函数*

<a id="eq-kf-energy"></a>

$$
\varphi_k=-\ln p(\mathbf{z}_k\mid\mathbf{z}_{0:k-1})
  =\tfrac12\ln\det(2\pi\mathbf{S}_k)+\tfrac12\,\boldsymbol{\nu}_k^\top\mathbf{S}_k^{-1}\boldsymbol{\nu}_k
  =\tfrac12\ln\det(2\pi\mathbf{S}_k)+\tfrac12\,\epsilon_{\text{nis},k}, \tag{3.27}
$$

最后一步用的就是 [式 (3.21)](#eq-nis) 的 NIS——**NIS 不是一个临时凑出来的诊断量，它是能量函数的数据项**。再对整条序列用一次概率的链式法则 $p(\mathbf{z}_{0:K})=\prod_k p(\mathbf{z}_k\mid\mathbf{z}_{0:k-1})$，得到*预测误差分解*

<a id="eq-kf-pred-error-decomp"></a>

$$
-\ln p(\mathbf{z}_{0:K})=\sum_{k=0}^{K}\varphi_k . \tag{3.28}
$$

一句话：*整条数据序列的负对数似然，等于把 KF 每步的能量加起来*。

这条式子的用处不在“又多一个公式”，而在它把上一段那个反解式的地位摆正了。$\varphi_k$ 的两项互相拉扯：$\tfrac12\epsilon_{\text{nis},k}$ 要求 $\mathbf{S}_k$ 大一点好让新息显得正常，$\tfrac12\ln\det(2\pi\mathbf{S}_k)$ 却惩罚 $\mathbf{S}_k$ 变大——于是 $\sum_k\varphi_k$ 有一个真正的极小点，把 $\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}}$ 当参数去极小化它，就是这两个协方差的*极大似然*估计。可核验的一点：把全部噪声协方差 $\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}},\check{\mathbf{P}}_0$ 共同乘以一个标量 $\alpha$，则 $\check{\mathbf{P}}_k,\hat{\mathbf{P}}_k,\mathbf{S}_k$ 都按 $\alpha$ 缩放，而增益与新息不变，于是 $\varphi_k=\tfrac{1}{2\alpha}\epsilon_{\text{nis},k}+\tfrac M2\ln\alpha+\text{常数}$（$\epsilon_{\text{nis},k}$ 按 $\alpha=1$ 计算），$\partial\sum_k\varphi_k/\partial\alpha=0$ 给出的条件恰是“按缩放后的协方差算，平均 NIS 等于 $M$”——与 [定义 3.1](#def-nees-nis) 的一致性判据*同一个方程*。只调 $\boldsymbol{\Sigma}_{\mathbf{v}}$ 的一个标量倍数则不然：增益、新息与 $\check{\mathbf{P}}_k$ 都随之改变，驻点条件一般不化成“平均 NIS 等于 $M$”。这解释了上一段那条自适应反解式为什么“看起来像在拼凑、却往往管用”：它是这个极大似然问题的一步近似解，而不是一条经验规则。代价是它只走了一步、且假设模型其余部分正确，所以前面列的三条注意事项一条都不能省。更一般的、把这条思路做成完整迭代（对参数做 EM 或直接优化 $\sum_k\varphi_k$）的处理，属于参数估计部的正题。

> [!CAUTION]
> **陷阱：思维陷阱：把 NEES/NIS 当“越小越好”**
>
> 新手以为 $\epsilon_{\text{nees}}$ 越小估计越准。实际判据是 $\mathbb{E}[\epsilon_{\text{nees}}]=N$：太大（过自信，协方差设小或偏置未补偿，[定理 3.6](#thm-bias-overconfident)）与太小（欠自信，协方差设大）*都是病*。过自信尤其危险——滤波自信地走向错误，新息被错误地小权处理，最终发散。正确做法：跑一致性检验，过自信就增大 $\boldsymbol{\Sigma}$ 或排查偏置，欠自信就减小 $\boldsymbol{\Sigma}$。

> [!WARNING]
> **练习**
>
> 1.  对 [例 3.2](#ex-bias-obs) 第一例，写出 $\mathbf{A}',\mathbf{H}'$ 并自行算 $\mathcal{O}'$ 验证 $\mathrm{rank}=3$。
>
> 2.  （证明）由 [定理 3.6](#thm-bias-overconfident) 的 $\hat{\mathbf{P}}_k=\mathbb{E}[\hat{\mathbf{e}}_k\hat{\mathbf{e}}_k^\top]-\mathbb{E}[\hat{\mathbf{e}}_k]\mathbb{E}[\hat{\mathbf{e}}_k]^\top$ 说明：为什么不管 $\bar{\mathbf{u}}$ 正负 KF 都过自信？要点：减去的是外积（半正定），与符号无关。
>
> 3.  （开放）某滤波器跑出 $\sum_k\epsilon_{\text{nis},k}\approx 3MK$（远超 $MK$），列出三种可能原因与排查。要点：协方差设太小 / 偏置未补偿 / 模型失配，分别对应增大 $\boldsymbol{\Sigma}$、状态增广、查模型。

## 本章小结

本章把 [第 2 章](02_批量最小二乘、递归与因子图.md) 证明存在的那台发动机，真正装了起来。按章首列的六条目标逐条回收：

1.  **贝叶斯滤波这条总递归已经立住**（[定理 3.1](#thm-bayes-filter)、[式 (3.3)](#eq-bayes-filter)）：预测一步靠转移密度做积分、校正一步靠贝叶斯公式做加权，别无其他。它对*任何*模型都精确，却一般*不可实现*——因为那个积分在非线性非高斯下没有闭式、维数一高连数值积分也做不动。所以本卷后面每一种滤波器，都不是新原理，而是这条递归在某种近似下的落地：换分布族（高斯）、换积分方法（线性化、确定性采样、随机采样），母方程始终是这一条。

2.  **KF 五式给了三遍独立推导**（[定理 3.2](#thm-kf)、[式 (3.12)](#eq-kf-predict)、[式 (3.13)](#eq-kf-gain)、[式 (3.14)](#eq-kf-correct)）：一条走 MAP 配方（[第 3.3.1 节](#par-kf-map-route)，比二次型系数），一条走高斯条件化（把预测与观测拼成联合高斯再作舒尔补），一条走增益最优（在线性无偏估计里让后验方差最小，即 BLUE，且这一条*不用*高斯假设）。三条为何殊途同归，根子在线性高斯这一层特殊性上：高斯的众数等于均值，于是「最可能」与「均方最优」重合；而高斯经线性映射仍是高斯，于是「只更新前两阶矩」不损失任何信息。这两条一旦破掉（非线性或非高斯），三条路就会分岔——[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 起要处理的正是这个分岔。

3.  **增益、新息与两种形式的代价对偶已经讲清**：增益 $\mathbf{K}_k$ 是「该信自己还是信测量」的权重，其大小由预测协方差与观测噪声之比决定；新息 $\mathbf{z}_k-\mathbf{H}_k\check{\mathbf{x}}_k$ 是滤波器唯一能观察到的「意外」，它的理论协方差 $\mathbf{S}_k$ 是后面一切一致性检验的基准。协方差形式与信息形式互为对偶：校正在信息形式下只是*相加*（多传感器逐个叠加，无需求逆），预测在协方差形式下只是*线性传播*；两种形式各有一步便宜、另一步昂贵（[命题 3.1](#prop-info-filter)、[式 (3.15)](#eq-if-predict)、[式 (3.16)](#eq-if-correct)），选哪一种由「测量多还是状态维数高」决定。

4.  **KF 与批量 MAP 的关系是*精确*的，不是近似**（[定理 3.3](#thm-kf-map)，完整代数见 [3.5](#sec-eskf-appendix)）：马尔可夫结构使批量信息矩阵块三对角，对它做 Cholesky 的*前向*一遍恰好就是 KF。因子图上看得更直白——滤波就是*边缘化历史节点、只留当前*，而边缘化在信息形式下是舒尔补，会在被消变量的邻居间补边，这正是滤波的信息矩阵随时间变稠密、而平滑保持稀疏的原因。

5.  **RTS 平滑器已经建起**（[定理 3.5](#thm-rts)、[式 (3.18)](#eq-rts)、[式 (3.19)](#eq-rts-cov)）：前向跑一遍 KF 存下每步的量，再从末端后向递推，用「未来已平滑好的状态」修正「当时只知道过去的状态」。平滑协方差恒不大于滤波协方差（[式 (3.19)](#eq-rts-cov)），理由不必算就能说清：平滑的条件集合是 $\mathbf{z}_{1:K}$，滤波的是 $\mathbf{z}_{1:k}$，前者包含后者——*条件的信息更多，后验只可能更窄*。这也解释了平滑为什么不能在线用：它要等未来的数据。

6.  **健康度诊断的工具与它的失效模式都给了**：NEES 查状态误差与自报协方差是否匹配、NIS 在无真值时查新息（[定义 3.1](#def-nees-nis)、[式 (3.20)](#eq-nees)、[式 (3.21)](#eq-nis)、[式 (3.23)](#eq-nees-aggregate)）。最需要记住的一条是 [定理 3.6](#thm-bias-overconfident)：未补偿的偏置会让 KF *系统性过自信*，而且与偏置的正负无关——因为真实的均方误差里被减掉的是一个均值外积（半正定）；被低估的是均方误差，不是协方差。补救是把偏置*增广进状态*估出来，但能不能估出来是一个*可观测性*问题，[例 3.2](#ex-bias-obs) 给了一个可观、一个不可观的对照。本节最后还取回了推导一里被搁置的那个常数：它是每步观测的边缘似然，负对数即能量函数 $\varphi_k$（[式 (3.26)](#eq-kf-evidence)、[式 (3.27)](#eq-kf-energy)），整条序列的负对数似然就是它逐步相加（[式 (3.28)](#eq-kf-pred-error-decomp)）。这条式子让 NIS 从“一个诊断量”升级为“能量函数的数据项”，也把“协方差怎么调”从经验规则接回极大似然。

**一句话收口**：线性高斯是本卷唯一有精确闭式解的一类问题，本章把它彻底算清楚了。它此后的作用不再是「一种方法」，而是*尺子*——后面每一种近似滤波器，衡量它的方式都是「在这把尺子上差多少」，以及「让它退化回这把尺子的条件是什么」。

**本章留下的三件事，交给下一章**。收口之前，先请读者回头看一眼 [式 (3.12)](#eq-kf-predict)、[式 (3.13)](#eq-kf-gain)、[式 (3.14)](#eq-kf-correct) 这三式的右端：里面出现的是 $\mathbf{A}_{k-1},\mathbf{H}_k,\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}}$ 与上一步的 $\hat{\mathbf{P}}_{k-1}$，*没有一处出现观测数据 $\mathbf{z}_k$*。这意味着协方差与增益的整条递推与数据无关，原则上可以在机器人开机之前就离线算完，只把 $\{\mathbf{K}_k\}$ 存成一张表。这件事本章不再展开，但它正是下一章第一个问题的起点。三件事分别是：

1.  既然协方差递推不看数据，它会不会收敛到一个固定值？若会，是否可以一劳永逸地只算一次？——这引出*稳态卡尔曼滤波*与离散代数 Riccati 方程。

2.  采样越来越快、$\Delta t\to0$ 时，这套离散递推的极限是什么？——这引出 *Kalman–Bucy 滤波*，把递推写成一对微分方程。

3.  真实机器人的动力学是连续的、传感器却在离散时刻采样，两者不同步时该怎么写？——这引出*连续–离散*贝叶斯滤波，也是工程中真正在用的标准形。

这三问都在 [第 4 章](04_稳态、连续时间与连续-离散卡尔曼滤波.md) 逐条回答。它们共同的性质是：本章的模型假设一个也没有放松（仍是线性高斯），改的只是对*时间*的处理方式。所以下一章读起来不会有新的近似要担心，它是本章的收尾，不是新的一族方法。

<a id="sec-eskf-appendix"></a>
## 附录：本章推导补遗

> [!NOTE]
> **推导：KF $\equiv$ 批量 MAP 的递归（[定理 3.3](#thm-kf-map)）**
>
> 用等价先验 $\{\hat{\mathbf{x}}_{k-1},\hat{\mathbf{P}}_{k-1}\}$ 代替全部历史（马尔可夫性，线性高斯下精确），构造小批量
>
>
> $$
> \mathbf{z}=\begin{bmatrix}\hat{\mathbf{x}}_{k-1}\\\mathbf{u}_k\\\mathbf{z}_k\end{bmatrix},\quad
>   \tilde{\mathbf{H}}=\begin{bmatrix}\mathbf{I}&\\-\mathbf{A}_{k-1}&\mathbf{I}\\&\mathbf{H}_k\end{bmatrix},\quad
>   \mathbf{W}=\operatorname{diag}(\hat{\mathbf{P}}_{k-1},\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}}).
> $$
>
>
> 其正规方程 $(\tilde{\mathbf{H}}^\top\mathbf{W}^{-1}\tilde{\mathbf{H}})[\hat{\mathbf{x}}_{k-1}';\hat{\mathbf{x}}_k]=\tilde{\mathbf{H}}^\top\mathbf{W}^{-1}\mathbf{z}$ 的 $(2,2)$ 块为 $\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}+\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k$，$(1,1)$ 块为 $\hat{\mathbf{P}}_{k-1}^{-1}+\mathbf{A}_{k-1}^\top\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\mathbf{A}_{k-1}$。用舒尔补消去不需要的 $\hat{\mathbf{x}}_{k-1}'$（被未来数据更新的过去），$\hat{\mathbf{x}}_k$ 的系数化为
>
>
> $$
> \underbrace{\big(\boldsymbol{\Sigma}_{\mathbf{w}}+\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{A}_{k-1}^\top\big)^{-1}}_{=\,\check{\mathbf{P}}_k^{-1}\ (\text{SMW})}+\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}_k,
> $$
>
>
> 即信息形式 [式 (3.8)](#eq-kf-info-P)，再经 SMW 还原为协方差形式 [式 (3.12)](#eq-kf-predict)、[式 (3.13)](#eq-kf-gain)、[式 (3.14)](#eq-kf-correct)。前向递推这一过程即 KF；附加后向修正即 RTS。0537END

<a id="der-factor-batch"></a>

> [!NOTE]
> **推导 3.5：另一条路线：把批量解直接因式分解为前向 $\times$ 后向（[式 (3.1)](#eq-eskf-fwd-bwd)）**
>
> [定理 3.3](#thm-kf-map) 走“小三块 MAP”。这里给 SER2 [Barfoot, 2024] 等价但更显式的*因式分解*路线，直接坐实 [式 (3.1)](#eq-eskf-fwd-bwd) 的“前向 $\times$ 后向”。把按时刻重排的批量正规方程按“$0\!:\!k\!-\!1$ / $k$ / $k\!+\!1\!:\!K$”三段写成块三对角
>
>
> $$
> \begin{bmatrix}\mathbf{L}_{11}&\mathbf{L}_{12}&\\ \mathbf{L}_{12}^\top&\mathbf{L}_{22}&\mathbf{L}_{32}^\top\\ &\mathbf{L}_{32}&\mathbf{L}_{33}\end{bmatrix}
>   \begin{bmatrix}\hat{\mathbf{x}}_{0:k-1}\\\hat{\mathbf{x}}_k\\\hat{\mathbf{x}}_{k+1:K}\end{bmatrix}
>   =\begin{bmatrix}\mathbf{r}_1\\\mathbf{r}_2\\\mathbf{r}_3\end{bmatrix}.
> $$
>
>
> 左乘行操作矩阵 $\big[\,\mathbf{I};\ -\mathbf{L}_{12}^\top\mathbf{L}_{11}^{-1}\ \ \mathbf{I}\ \ -\mathbf{L}_{32}^\top\mathbf{L}_{33}^{-1};\ \mathbf{I}\,\big]$（初等行变换，不改变解），把 $\hat{\mathbf{x}}_{0:k-1}$ 与 $\hat{\mathbf{x}}_{k+1:K}$ 同时*边缘化*、孤立出 $\hat{\mathbf{x}}_k$：
>
>
> $$
> \underbrace{\big(\mathbf{L}_{22}-\mathbf{L}_{12}^\top\mathbf{L}_{11}^{-1}\mathbf{L}_{12}-\mathbf{L}_{32}^\top\mathbf{L}_{33}^{-1}\mathbf{L}_{32}\big)}_{\hat{\mathbf{P}}_k^{-1}}\hat{\mathbf{x}}_k
>   =\underbrace{\big(\mathbf{r}_2-\mathbf{L}_{12}^\top\mathbf{L}_{11}^{-1}\mathbf{r}_1-\mathbf{L}_{32}^\top\mathbf{L}_{33}^{-1}\mathbf{r}_3\big)}_{\mathbf{q}_k}.
> $$
>
>
> 回代各 $\mathbf{L}_{ij}$ 块、对每段用 SMW，$\hat{\mathbf{P}}_k^{-1}$ 与 $\mathbf{q}_k$ *恰好*各裂成只依赖 $\le k$ 数据的“前向”项与只依赖 $>k$ 数据的“后向”项：
>
>
> $$
> \hat{\mathbf{P}}_k^{-1}=\hat{\mathbf{P}}_{k,f}^{-1}+\hat{\mathbf{P}}_{k,b}^{-1},\qquad
>   \hat{\mathbf{P}}_k^{-1}\hat{\mathbf{x}}_k=\hat{\mathbf{P}}_{k,f}^{-1}\hat{\mathbf{x}}_{k,f}+\hat{\mathbf{P}}_{k,b}^{-1}\hat{\mathbf{x}}_{k,b},
> $$
>
>
> 正是*两个高斯的归一化乘积*（[第 1 章](01_状态估计作为概率推断.md) 的“独立高斯相乘 $=$ 信息相加”），对应 [式 (3.1)](#eq-eskf-fwd-bwd) 的 $p(\mathbf{x}_k\mid\le k)\,p(\mathbf{x}_k\mid>k)$。前向估计器 $\{\hat{\mathbf{x}}_{k,f},\hat{\mathbf{P}}_{k,f}\}$ 递归化即 KF；后向估计器*只*用未来数据（注意它*不是*在修正前向，与 RTS 后向*修正*不同），二者相乘即完整平滑后验。这条路线比 [定理 3.3](#thm-kf-map) 更直白地暴露了“滤波 $=$ 前向因子”。0556END

<a id="der-kf-unbiased-consistent"></a>

> [!NOTE]
> **推导 3.5：KF 无偏与一致的数学归纳证（BLUE/CRLB 的根基）**
>
> 由误差 $\check{\mathbf{e}}_k=\check{\mathbf{x}}_k-\mathbf{x}_k$、$\hat{\mathbf{e}}_k=\hat{\mathbf{x}}_k-\mathbf{x}_k$，KF 递推减真实动力学得误差动力学（即 [定理 3.6](#thm-bias-overconfident) 令偏置 $\bar{\mathbf{u}}=\bar{\mathbf{z}}=\mathbf{0}$ 的无偏置特例）
>
>
> $$
> \check{\mathbf{e}}_k=\mathbf{A}_{k-1}\hat{\mathbf{e}}_{k-1}-\mathbf{w}_k,\qquad
>   \hat{\mathbf{e}}_k=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{e}}_k+\mathbf{K}_k\mathbf{v}_k.
> $$
>
>
> **无偏**（$\mathbb{E}[\hat{\mathbf{e}}_k]=\mathbf{0}$），归纳：$k=0$ 由 $\mathbb{E}[\hat{\mathbf{e}}_0]=\mathbf{0}$ 成立；设 $\mathbb{E}[\hat{\mathbf{e}}_{k-1}]=\mathbf{0}$，取期望
>
>
> $$
> \mathbb{E}[\check{\mathbf{e}}_k]=\mathbf{A}_{k-1}\underbrace{\mathbb{E}[\hat{\mathbf{e}}_{k-1}]}_{\mathbf{0}}-\underbrace{\mathbb{E}[\mathbf{w}_k]}_{\mathbf{0}}=\mathbf{0},\quad
>   \mathbb{E}[\hat{\mathbf{e}}_k]=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\underbrace{\mathbb{E}[\check{\mathbf{e}}_k]}_{\mathbf{0}}+\mathbf{K}_k\underbrace{\mathbb{E}[\mathbf{v}_k]}_{\mathbf{0}}=\mathbf{0}.
> $$
>
>
> **一致**（$\mathbb{E}[\hat{\mathbf{e}}_k\hat{\mathbf{e}}_k^\top]=\hat{\mathbf{P}}_k$），归纳：$k=0$ 由 $\mathbb{E}[\hat{\mathbf{e}}_0\hat{\mathbf{e}}_0^\top]=\hat{\mathbf{P}}_0$ 成立；设 $\mathbb{E}[\hat{\mathbf{e}}_{k-1}\hat{\mathbf{e}}_{k-1}^\top]=\hat{\mathbf{P}}_{k-1}$。预测误差外积（交叉项因 $\mathbf{w}_k$ 与 $\hat{\mathbf{e}}_{k-1}$ 独立而为零）
>
>
> $$
> \mathbb{E}[\check{\mathbf{e}}_k\check{\mathbf{e}}_k^\top]=\mathbf{A}_{k-1}\underbrace{\mathbb{E}[\hat{\mathbf{e}}_{k-1}\hat{\mathbf{e}}_{k-1}^\top]}_{\hat{\mathbf{P}}_{k-1}}\mathbf{A}_{k-1}^\top+\underbrace{\mathbb{E}[\mathbf{w}_k\mathbf{w}_k^\top]}_{\boldsymbol{\Sigma}_{\mathbf{w}}}=\check{\mathbf{P}}_k,
> $$
>
>
> 恰为 [式 (3.12)](#eq-kf-predict)。校正误差外积（交叉项同理为零）给 Joseph 形，再用 $\mathbf{K}_k=\hat{\mathbf{P}}_k\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$（即 $\hat{\mathbf{P}}_k\mathbf{H}_k^\top=\mathbf{K}_k\boldsymbol{\Sigma}_{\mathbf{v}}$）坍缩回规范形：
>
>
> $$
> \begin{aligned}
> \mathbb{E}[\hat{\mathbf{e}}_k\hat{\mathbf{e}}_k^\top]
>   &=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{P}}_k(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)^\top+\mathbf{K}_k\boldsymbol{\Sigma}_{\mathbf{v}}\mathbf{K}_k^\top \\
> &=(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{P}}_k-\underbrace{(\mathbf{I}-\mathbf{K}_k\mathbf{H}_k)\check{\mathbf{P}}_k\mathbf{H}_k^\top}_{=\,\hat{\mathbf{P}}_k\mathbf{H}_k^\top}\mathbf{K}_k^\top+\mathbf{K}_k\boldsymbol{\Sigma}_{\mathbf{v}}\mathbf{K}_k^\top
>   =\hat{\mathbf{P}}_k\underbrace{-\hat{\mathbf{P}}_k\mathbf{H}_k^\top\mathbf{K}_k^\top+\mathbf{K}_k\boldsymbol{\Sigma}_{\mathbf{v}}\mathbf{K}_k^\top}_{=\,\mathbf{0}}=\hat{\mathbf{P}}_k,
> \end{aligned}
> $$
>
>
> 恰为 [式 (3.14)](#eq-kf-correct)。故对一切 $k$ 一致——KF 报告的 $\hat{\mathbf{P}}_k$ *正是*真实误差协方差，这是“KF 最优 / BLUE / 达克拉默–拉奥下界（[定理 1.3](01_状态估计作为概率推断.md#thm-crlb)）”的根基。（此处期望对随机变量*全体实现*取集合平均、非时间平均：单条轨迹的误差并不为零。）0574END

> [!NOTE]
> **推导：RTS 规范形：从块三对角 Cholesky 后向回代到 [式 (3.18)](#eq-rts)、[式 (3.19)](#eq-rts-cov)（多次 SMW）**
>
> 前一条已把*前向*消元化简为 KF。*后向*回代给出平滑量，化成规范 RTS 需*多次*用 SMW。记前向滤波量 $\hat{\mathbf{P}}_{k-1,f}$、$\check{\mathbf{P}}_{k,f}=\mathbf{A}_{k-1}\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$，块三对角信息矩阵的下双对角 Cholesky 因子记为 $\mathbf{L}$（对角块 $\mathbf{L}_{k-1}$、次对角块 $\mathbf{L}_{k,k-1}$，构造见 [第 2.2.1 节](02_批量最小二乘、递归与因子图.md#sec-est-sparsity)），并定义平滑增益 $\mathbf{G}_{k-1}=\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top\check{\mathbf{P}}_{k,f}^{-1}$。
>
> **均值（规范）.**后向回代式代入因子块、用一次 SMW
>
>
> $$
> \big(\hat{\mathbf{P}}_{k-1,f}^{-1}+\mathbf{A}_{k-1}^\top\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\mathbf{A}_{k-1}\big)^{-1}\mathbf{A}_{k-1}^\top\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}
>   =\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top\check{\mathbf{P}}_{k,f}^{-1}=\mathbf{G}_{k-1},
> $$
>
>
> 整理出 $\hat{\mathbf{x}}_{k-1}=\hat{\mathbf{x}}_{k-1,f}+\mathbf{G}_{k-1}(\hat{\mathbf{x}}_k-\check{\mathbf{x}}_{k,f})$，即 [式 (3.18)](#eq-rts)。
>
> **协方差（规范）.**后向协方差回代式需两条 SMW：
>
>
> $$
> \begin{aligned}
> \mathbf{L}_{k,k-1}\mathbf{L}_{k-1}^{-1}&=-\big(\hat{\mathbf{P}}_{k-1,f}\mathbf{A}_{k-1}^\top\check{\mathbf{P}}_{k,f}^{-1}\big)^\top=-\mathbf{G}_{k-1}^\top, \\
> \mathbf{L}_{k-1}^{-\top}\mathbf{L}_{k-1}^{-1}&=\big(\hat{\mathbf{P}}_{k-1,f}^{-1}+\mathbf{A}_{k-1}^\top\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\mathbf{A}_{k-1}\big)^{-1}
>   \overset{\text{SMW}}{=}\hat{\mathbf{P}}_{k-1,f}-\mathbf{G}_{k-1}\check{\mathbf{P}}_{k,f}\mathbf{G}_{k-1}^\top.
> \end{aligned}
> $$
>
>
> 代入即
>
>
> $$
> \hat{\mathbf{P}}_{k-1}=\hat{\mathbf{P}}_{k-1,f}-\mathbf{G}_{k-1}\check{\mathbf{P}}_{k,f}\mathbf{G}_{k-1}^\top+\mathbf{G}_{k-1}\hat{\mathbf{P}}_k\mathbf{G}_{k-1}^\top
>   =\hat{\mathbf{P}}_{k-1,f}+\mathbf{G}_{k-1}\big(\hat{\mathbf{P}}_k-\check{\mathbf{P}}_{k,f}\big)\mathbf{G}_{k-1}^\top,
> $$
>
>
> 以 $\hat{\mathbf{P}}_K=\hat{\mathbf{P}}_{K,f}$ 起向后迭代，即 [式 (3.19)](#eq-rts-cov)。主对角上下的互协方差块由 $\hat{\mathbf{P}}_{k,k-1}=\hat{\mathbf{P}}_k\mathbf{G}_{k-1}^\top$ 给出（插值额外时刻时需要） [Barfoot, 2024]。它给每步平滑边缘协方差，恒不大于对应滤波协方差（未来数据只增信息）。0584END
