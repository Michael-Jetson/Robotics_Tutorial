<a id="ch-enkf"></a>
# 第 8 章　集合表示：EnKF 族与四路线选型

> 所属卷：[《状态估计》](README.md) · 非线性/非高斯——四条路线并陈

到这一部为止，我们已经把“放弃后验精确高斯之后怎么办”这个问题追了三条路。[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的**线性化**把非线性在工作点拉直，让上一部的高斯机器复用；[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 的**矩匹配**改用一组确定性采样点算“输入分布过非线性后的矩”，免去雅可比；[第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 的**样本**表示则彻底放弃高斯，用一批带权随机样本直接逼近任意后验。三条路各有母问题，也各有软肋——而其中*最刺眼*的那个软肋，正好把第四条路逼了出来。

那个软肋是**维度**。粒子滤波用样本表示后验，样本数要多到能“铺满”后验的支撑集；可高维空间里后验被稀释得极快，要维持同样的覆盖密度，粒子数须随维度*指数*增长（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 的样本贫化与权重退化正是它的两副面孔）。于是粒子滤波在几维、十几维尚可，一旦状态上千、上万乃至更高，它就退化到不可用。偏偏很多真实问题就是超高维：地球物理里一套海洋预报系统的状态可达 $\mathcal{O}(10^{8})$ 个变量、每步同化 $\mathcal{O}(10^{5})$ 个观测 [Evensen et al., 2022]；机器人这边，稠密地图、大规模多机器人协同的联合状态也在往这个尺度走。对这类问题，“用样本表示*任意*后验”是奢望——我们负担不起那么多样本。

第四条路线的出发点，是一次*克制的让步*：**如果我们愿意像 EKF/UKF 那样，假设*更新那一步*近似线性高斯**（即后验只需前两阶矩就够描述），那么就不必再表示任意后验，只需估出协方差。而协方差——这是关键——**可以用远少于状态维数的一小撮样本来隐式表示**。这撮样本，我们称之为*集合*（ensemble）。集合滤波用 $N\ll n$ 个状态实现（realization）来承载 $n\times n$ 的协方差，既躲开了粒子滤波的维度灾难（因为放弃了“表示任意后验”这个过强的目标），又躲开了 EKF 显式存储与传播巨型协方差矩阵的代价（因为协方差从不被显式写出，只以样本形式隐式存在）。这就是**集合卡尔曼滤波**（ensemble Kalman filter, EnKF）及其家族的立身之本。

把四条路线的分工一句话摆清，本章的坐标就定了——它们的差别全在*用什么样的样本、对样本作多强的分布假设*：

- **sigma 点**（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）：*确定性*的一小撮点（$2n+1$ 个），点的位置由协方差精确算出，精确到分布的某一阶矩；样本数*固定*、由维度定死。

- **粒子**（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）：*大量*随机样本，表示*任意*分布、不设高斯假设；代价是维度灾难。

- **集合**（本章）：*随机*样本，但只用来表示协方差、并*假设更新阶段近似线性高斯*——正因放弃了“表示任意后验”，样本数才可以 $N\ll n$。

这三者不是三个孤立的算法，而是同一根轴上的三个刻度。本章会把两处关系点透，读者不妨先记在心里、到正文里逐一兑现：**EnKF 就是“把更新阶段近似成线性高斯”的粒子滤波**——它像粒子滤波一样让每个集合成员*精确*过非线性传播，却不用重要性权重、而用一个卡尔曼式的线性校正来吸收观测，于是绕开了权重退化；反过来，**UKF 就是“集合大小固定为 $2n+1$、采样点的选取是确定性”的 EnKF**——两者的更新公式同形，差别只在“这撮点是随机抽的还是按规则摆的”。看清这两句，四条路线就连成了一张网，而不是四本各说各话的书。

本章循如下顺序展开：先讲清*高维为何要一条新路*（[第 8.1 节](#sec-enkf-why)）；再把集合表示协方差的记号立起来（[第 8.2 节](#sec-enkf-ensemble)）；然后推导核心的 **EnKF 更新**——从集合协方差近似一路走到卡尔曼增益（[第 8.3 节](#sec-enkf-update)），并顺势揭示它更深的身份：集合子空间里的一步高斯牛顿；接着是两个重要变体——**ESMDA**（把一次更新拆成多次、治强非线性，[第 8.4 节](#sec-esmda)）与**平方根 EnKF**（确定性、免采样噪声，[第 8.5 节](#sec-sqrt-enkf)）；随后只*点破*高维下局地化与膨胀*为何必需*（完整技巧下放 [第 22 章](22_高维状态估计：局地化、膨胀与机器人大规模展望.md)，[第 8.6 节](#sec-enkf-loc-motivation)）；最后用一张**四路线选型总表**收口整个非线性部（[第 8.7 节](#sec-four-routes)），并接上“滤波 vs 优化”的工程分水岭，把读者送往批量优化部（[第 8.8 节](#sec-filter-vs-opt)）。

> [!NOTE]
> **注**
>
> **本章前置与记号.** 读者应已具备：[第 1 章](01_状态估计作为概率推断.md) 的高斯工具箱（联合高斯的条件化与舒尔补 [第 1.2.3 节](01_状态估计作为概率推断.md#sec-est-gauss-cond)、MAP $=$ 最小化负对数后验）、[第 3 章](03_卡尔曼滤波与RTS平滑.md) 的卡尔曼滤波（预测–校正递归、一致性诊断 [第 3.5 节](03_卡尔曼滤波与RTS平滑.md#sec-consistency)）、[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的广义高斯滤波“总接口”（[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 与 [式 (5.9)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-ggf)：校正即对联合高斯条件化，难点全在观测三矩 $\boldsymbol{\mu}_z,\boldsymbol{\Sigma}_{zz},\boldsymbol{\Sigma}_{xz}$）、[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 的 sigma 点族、[第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 的粒子滤波（[算法 7.2](07_样本表示：粒子滤波与粒子平滑.md#algo-pf) 与维度灾难）。
>
> 记号沿用全卷统一约定：状态 $\mathbf{x}\in\mathbb{R}^n$、观测 $\mathbf{z}\in\mathbb{R}^m$、观测模型 $\mathbf{h}$、运动模型 $\mathbf{f}$；先验/预测记 $\check{(\cdot)}$、后验/校正记 $\hat{(\cdot)}$；过程噪声 $\mathbf{w}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{w}})$、观测噪声 $\mathbf{v}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v}})$；状态协方差 $\mathbf{P}$。集合专用记号本章新引入并在 [第 8.2 节](#sec-enkf-ensemble) 就地建造：*集合大小* $N$（成员数，$N\ll n$）、成员上标 $(j)$、集合矩阵 $\mathbf{X}$、状态扰动（异常）矩阵 $\mathbf{A}$、预测观测扰动矩阵 $\mathbf{Y}$、观测扰动矩阵 $\mathbf{E}$；带上划线者（如 $\bar{\mathbf{P}}$）一律表示“由集合近似得到的”协方差，以别于真协方差。 *跨书雷区*：本章主源 Evensen [Evensen et al., 2022] 用 $\mathbf{z}$ 记*状态*、$\mathbf{d}$ 记*测量*、$\mathbf{g}$ 记观测算子、$\mathbf{C}_{zz}/\mathbf{C}_{dd}$ 记先验/测量协方差，恰与本书相反；引用其公式时已按本书记号（状态 $\mathbf{x}$、测量 $\mathbf{z}$、观测模型 $\mathbf{h}$、$\check{\mathbf{P}}/\boldsymbol{\Sigma}_{\mathbf{v}}$）逐一映射，不再逐处声明。

<a id="sec-enkf-why"></a>
## 从粒子到集合：高维为何要一条新路
先把粒子滤波撞的墙说透，因为集合方法的每一处设计都是冲着这堵墙去的。

**粒子滤波在高维失效：样本铺不满后验。** 粒子滤波用一批带权样本 $\{\mathbf{x}^{(j)},w^{(j)}\}$ 表示后验（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）。它之所以在高维失效，根子在*重要性采样*：观测似然 $p(\mathbf{z}\mid\mathbf{x})$ 在高维状态空间里往往集中在一个极薄的区域，而先验抽出的粒子绝大多数落在这个区域*之外*，于是归一化后几乎所有权重塌到一两个粒子上——有效样本数 $N_{\text{eff}}$ 崩到个位数，滤波退化。要维持足够的 $N_{\text{eff}}$，粒子数须随“独立观测数 / 有效维度”*指数*上升 [Evensen et al., 2022]。几维尚可，$\mathcal{O}(10^{6})$ 维的稠密地图或海洋场就彻底不可行。

**放弃“表示任意后验”，改为只跟踪前两阶矩。** 问题的要害是“表示*任意*后验”这个目标定得太高。回看 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的 EKF 与 [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 的 UKF：它们从不试图表示任意后验，只*假设后验近似高斯*，于是只需跟踪前两阶矩（均值与协方差）。这个假设在更新一步上通常够用（观测把先验收窄，收窄后的后验多半仍近似单峰对称）。EnKF 接过的正是这个让步：

> *只要愿意假设更新阶段近似线性高斯，我们就不必表示任意后验，只需估出协方差；而协方差可以用 $N\ll n$ 个样本隐式表示。*

为什么“协方差能被少量样本表示”能省掉维度灾难？因为协方差是个*二阶*统计量，它的“信息含量”被秩所限：$N$ 个成员张成的样本协方差，秩至多 $N-1$。也就是说，我们不去逼近后验的*全部*细节（那要指数级样本），只去逼近它的*一个低秩二阶近似*（这只要 $N$ 个样本）。这正是集合方法的核心近似，Evensen 把它列为一条独立的近似假设 [Evensen et al., 2022]：

<a id="def-ensemble-approx"></a>

> [!TIP]
> **定义 8.1：集合近似**
>
> 一个 $n\times n$ 的协方差矩阵，可以用一个成员数*少于*状态维数（$N\ll n$）的低秩状态集合来近似表示。由此，估计被限制在该集合张成的子空间内求解。

**集合的一步：预测像粒子一样精确传播，校正像卡尔曼一样线性。** 一个集合成员就是状态空间里的一个完整实现 $\mathbf{x}^{(j)}$。预测步和粒子滤波*一模一样*：每个成员*精确*地过一遍非线性运动模型 $\check{\mathbf{x}}^{(j)}=\mathbf{f}(\hat{\mathbf{x}}^{(j)},\mathbf{u},\mathbf{w}^{(j)})$（各带一份独立过程噪声抽样 $\mathbf{w}^{(j)}$）。于是集合的*散布*（spread）自动携带了预测协方差——不必像 EKF 那样显式算 $\mathbf{F}\hat{\mathbf{P}}\mathbf{F}^\top+\boldsymbol{\Sigma}_{\mathbf{w}}$，也不必像 UKF 那样按规则摆点，只要让这撮随机成员各自跑一遍非线性即可。区别全在*校正步*：粒子滤波用重要性权重吸收观测（这一步在高维会退化），而 EnKF 改用一个*卡尔曼式的线性校正*——把每个成员按“集合估出的增益”朝观测方向搬一下。线性校正不挑维度、不会权重塌缩，代价是它*默认*了更新阶段的线性高斯近似。

这就兑现了本章开头那句话的前半：**EnKF $=$ 把更新阶段近似成线性高斯的粒子滤波**。它保留了粒子滤波“逐成员精确过非线性”的优点（因此预测阶段能处理强非线性、非高斯的过程模型），只在吸收观测时退回线性高斯，用这个退让换来了对维度的免疫。至于后半句“UKF $=$ 确定性 $2n+1$ 集合的 EnKF”，要等 [第 8.3 节](#sec-enkf-update) 把更新公式摆出来后才能点实——那时会看到二者的增益*同形*，唯一的差别是那撮点*随机抽*还是*按无迹规则摆*。

> [!TIP]
> **洞见**
>
> **三条“样本类”路线的一张谱.**确定性 sigma 点、随机粒子、随机集合，三者都用“一撮样本 $+$ 让样本各自过非线性”来传播不确定度，差别只在两个旋钮：*样本数由谁定*（sigma 点由维度定死 $2n+1$；粒子、集合由用户定 $N$）与*对后验作多强的分布假设*（sigma 点/集合假设后验近似高斯、只保二阶矩；粒子不设假设、表示任意分布）。旋钮一旦这样一拧，三者的适用域立刻分开：sigma 点适合中维、要求精度到二阶矩；粒子适合低维、后验强非高斯；集合适合超高维、后验仍近似高斯。[第 8.7 节](#sec-four-routes) 的选型总表会把这三格连同线性化一格一起量化。

<a id="sec-enkf-ensemble"></a>
## 集合矩阵与集合近似协方差
要把上一节的想法变成公式，先得有一套记号，能把“一撮成员”与“它们隐式表示的协方差”干净地联系起来。本节就地建造这套记号 [Evensen et al., 2022]——它极简，全部落在几个矩阵的乘积上。

**集合矩阵与异常矩阵。** 把 $N$ 个先验成员 $\check{\mathbf{x}}^{(j)}\in\mathbb{R}^n$ 逐列码成*集合矩阵*

<a id="eq-ensemble-matrix"></a>

$$
\mathbf{X}=\big[\,\check{\mathbf{x}}^{(1)},\ \check{\mathbf{x}}^{(2)},\ \dots,\ \check{\mathbf{x}}^{(N)}\,\big]\in\mathbb{R}^{n\times N}. \tag{8.1}
$$

集合均值 $\bar{\mathbf{x}}=\frac{1}{N}\sum_{j}\check{\mathbf{x}}^{(j)}=\frac{1}{N}\mathbf{X}\mathbf{1}$（$\mathbf{1}\in\mathbb{R}^N$ 是全一向量）。真正有用的不是成员本身，而是它们*偏离均值*的部分，因为协方差只由偏差决定。定义一个 $N\times N$ 的*中心化投影*

<a id="eq-centering-projection"></a>

$$
\boldsymbol{\Pi}=\Big(\mathbf{I}_N-\tfrac{1}{N}\mathbf{1}\mathbf{1}^\top\Big)\big/\sqrt{N-1}, \tag{8.2}
$$

右乘它做两件事：$\mathbf{I}_N-\frac{1}{N}\mathbf{1}\mathbf{1}^\top$ 从每个成员减去集合均值，再除以 $\sqrt{N-1}$ 把结果缩放到“样本标准差”的量纲。于是得到*（缩放后的）异常矩阵*

<a id="eq-anomaly-matrix"></a>

$$
\mathbf{A}=\mathbf{X}\boldsymbol{\Pi}\in\mathbb{R}^{n\times N},\qquad
  \text{其第 }j\text{ 列为 }\ \big(\check{\mathbf{x}}^{(j)}-\bar{\mathbf{x}}\big)\big/\sqrt{N-1}. \tag{8.3}
$$

异常矩阵的意义一步到位：它的列外积之和*就是*样本协方差。这正是我们要的“协方差的集合表示”——

<a id="eq-ensemble-cov"></a>

$$
\boxed{\ \bar{\mathbf{P}}=\mathbf{A}\mathbf{A}^\top=\frac{1}{N-1}\sum_{j=1}^{N}\big(\check{\mathbf{x}}^{(j)}-\bar{\mathbf{x}}\big)\big(\check{\mathbf{x}}^{(j)}-\bar{\mathbf{x}}\big)^\top\ }\ \in\mathbb{R}^{n\times n}. \tag{8.4}
$$

上划线提醒我们：$\bar{\mathbf{P}}$ 不是真协方差 $\check{\mathbf{P}}$，而是它的一个*低秩样本估计*（$\operatorname{rank}\bar{\mathbf{P}}\le N-1$）。[定义 8.1](#def-ensemble-approx) 的“低秩”正体现在这里：$n$ 可以上百万，但只要 $N=100$，$\bar{\mathbf{P}}$ 的秩就顶多 $99$。**关键在于：我们从不真的把 $n\times n$ 的 $\bar{\mathbf{P}}$ 写出来**——它只是概念上等于 $\mathbf{A}\mathbf{A}^\top$，实际计算里出现的永远是瘦长的 $\mathbf{A}$（$n\times N$）。这是集合方法省内存、省算力的全部秘密。

**观测侧的异常：把成员喂进观测模型。** 校正要用到状态与观测的*互*协方差、以及观测本身的协方差。集合方法算它们的办法同样朴素：把每个成员过一遍观测模型 $\mathbf{h}$，得到*预测观测集合* $\mathbf{h}(\mathbf{X})=[\mathbf{h}(\check{\mathbf{x}}^{(1)}),\dots,\mathbf{h}(\check{\mathbf{x}}^{(N)})]\in\mathbb{R}^{m\times N}$，再同样中心化、缩放，得*预测观测异常矩阵*

<a id="eq-pred-meas-anomaly"></a>

$$
\mathbf{Y}=\mathbf{h}(\mathbf{X})\,\boldsymbol{\Pi}\in\mathbb{R}^{m\times N},\qquad
  \text{第 }j\text{ 列为 }\ \big(\mathbf{h}(\check{\mathbf{x}}^{(j)})-\overline{\mathbf{h}(\mathbf{x})}\big)\big/\sqrt{N-1}. \tag{8.5}
$$

注意这里*又*是“逐成员精确过非线性”——$\mathbf{h}$ 的非线性被每个成员如实地穿过，没有任何雅可比、没有泰勒展开。由此立刻得到两个集合协方差：*状态–观测互协方差*与*预测观测协方差*（只含 $\mathbf{h}(\mathbf{x})$ 的散布，不含观测噪声）

<a id="eq-ensemble-cross-cov"></a>

$$
\bar{\mathbf{P}}_{xz}=\mathbf{A}\mathbf{Y}^\top\in\mathbb{R}^{n\times m},\qquad
  \bar{\mathbf{P}}_{zz}=\mathbf{Y}\mathbf{Y}^\top\in\mathbb{R}^{m\times m}. \tag{8.6}
$$

把它们和 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的广义高斯滤波“总接口”对照一眼就懂：那里校正需要的三个矩 $\boldsymbol{\mu}_z,\boldsymbol{\Sigma}_{zz},\boldsymbol{\Sigma}_{xz}$，EKF 用雅可比估、UKF 用 sigma 点估，而**EnKF 用集合估**——$\boldsymbol{\mu}_z\approx\overline{\mathbf{h}(\mathbf{x})}$、$\boldsymbol{\Sigma}_{zz}\approx\bar{\mathbf{P}}_{zz}+\boldsymbol{\Sigma}_{\mathbf{v}}$（观测的协方差含观测噪声，集合只估出前一项，噪声另加；下文也可换成它的集合版）、$\boldsymbol{\Sigma}_{xz}\approx\bar{\mathbf{P}}_{xz}$。四条路线在这个“总接口”上再次会合，差别只在“拿什么估这三个矩”。

**观测扰动：为后面的“随机”更新备料。** 最后备一样东西，它的用处要到 [第 8.3 节](#sec-enkf-update) 才显：把真实观测 $\mathbf{z}$ 加噪，造 $N$ 个*扰动观测* $\mathbf{z}^{(j)}=\mathbf{z}+\mathbf{v}^{(j)}$，其中 $\mathbf{v}^{(j)}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v}})$。码成矩阵 $\mathbf{Z}=[\mathbf{z}^{(1)},\dots,\mathbf{z}^{(N)}]=\mathbf{z}\mathbf{1}^\top+\sqrt{N-1}\,\mathbf{E}$，其中*观测扰动异常矩阵* $\mathbf{E}\in\mathbb{R}^{m\times N}$ 的各列是 $\mathbf{v}^{(j)}/\sqrt{N-1}$。于是观测噪声协方差也有了集合表示 $\bar{\boldsymbol{\Sigma}}_{\mathbf{v}}=\mathbf{E}\mathbf{E}^\top$。后面的算法既可用完整的 $\boldsymbol{\Sigma}_{\mathbf{v}}$、也可用它的集合版 $\mathbf{E}\mathbf{E}^\top$；高维下 $\boldsymbol{\Sigma}_{\mathbf{v}}$ 常被迫近似为对角（等于*丢掉*观测误差相关性，后果可能严重），而集合表示 $\mathbf{E}\mathbf{E}^\top$ 能把相关性一并带上，只需把集合略微加大以压住额外采样误差 [Evensen et al., 2022]。

至此“一撮成员 $\to$ 全部协方差”的机器就位。所有后续更新公式，无非是把 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的条件化公式里的真协方差，换成这里的集合版 $\bar{\mathbf{P}}_{xz},\bar{\mathbf{P}}_{zz}$。下一节就做这件事。

<a id="sec-enkf-update"></a>
## EnKF 更新：从集合协方差到卡尔曼增益
现在把观测吸收进集合。做法只有一句话：**拿 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的广义高斯滤波校正公式，把里面的真协方差全换成上一节的集合估计**。剩下的都是把这句话写清楚，并看清它为什么必须“逐成员各更新一份”。

**一步到位的集合增益。** 广义高斯滤波的校正（[式 (5.9)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-ggf)，也即线性更新的“测量空间”形式）是

<a id="eq-ggf-recall"></a>

$$
\hat{\mathbf{x}}=\check{\mathbf{x}}+\boldsymbol{\Sigma}_{xz}\boldsymbol{\Sigma}_{zz}^{-1}\big(\mathbf{z}-\boldsymbol{\mu}_z\big). \tag{8.7}
$$

其中 $\boldsymbol{\Sigma}_{zz}$ 是观测的协方差，已含观测噪声。把 $\boldsymbol{\Sigma}_{xz}\!\to\!\bar{\mathbf{P}}_{xz}=\mathbf{A}\mathbf{Y}^\top$、$\boldsymbol{\Sigma}_{zz}\!\to\!\bar{\mathbf{P}}_{zz}+\bar{\boldsymbol{\Sigma}}_{\mathbf{v}}=\mathbf{Y}\mathbf{Y}^\top+\mathbf{E}\mathbf{E}^\top$（观测噪声一项用集合版 $\mathbf{E}\mathbf{E}^\top$，也可用完整 $\boldsymbol{\Sigma}_{\mathbf{v}}$）、$\boldsymbol{\mu}_z\!\to\!\overline{\mathbf{h}(\mathbf{x})}$，就得到*集合卡尔曼增益*

<a id="eq-enkf-gain"></a>

$$
\boxed{\ \bar{\mathbf{K}}=\bar{\mathbf{P}}_{xz}\big(\bar{\mathbf{P}}_{zz}+\bar{\boldsymbol{\Sigma}}_{\mathbf{v}}\big)^{-1}=\mathbf{A}\mathbf{Y}^\top\big(\mathbf{Y}\mathbf{Y}^\top+\mathbf{E}\mathbf{E}^\top\big)^{-1}\ }\in\mathbb{R}^{n\times m}. \tag{8.8}
$$

这里的求逆需要一句限制条件，否则照式实现会崩。$\mathbf{Y}$ 与 $\mathbf{E}$ 都经过了中心化（右乘投影阵 $\boldsymbol{\Pi}$），各自的秩至多 $N-1$，因此 $m\times m$ 的 $\mathbf{Y}\mathbf{Y}^\top+\mathbf{E}\mathbf{E}^\top$ 的秩至多 $2(N-1)$。观测维数 $m>2(N-1)$ 时它*结构性*奇异——这不是数值病态，是秩本身不够，普通逆根本不存在。数据同化里这是常态：$N=100$ 个成员配 $m$ 达上万的观测。两条出路：其一，观测噪声用*已知*的 $\boldsymbol{\Sigma}_{\mathbf{v}}$ 而不用集合估计 $\mathbf{E}\mathbf{E}^\top$，即取 $\bar{\mathbf{K}}=\mathbf{A}\mathbf{Y}^\top(\mathbf{Y}\mathbf{Y}^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$，$\boldsymbol{\Sigma}_{\mathbf{v}}$ 正定就保证了整个括号正定可逆，这也是标准随机 EnKF 的做法；其二，坚持用 $\mathbf{E}\mathbf{E}^\top$ 时必须改成伪逆或加正则项（Tikhonov、截断奇异值），并把秩条件写进实现的前置检查。下面把这两种写法统称为 $\bar{\boldsymbol{\Sigma}}_{\mathbf{v}}$。

和标准卡尔曼增益 $\mathbf{K}=\check{\mathbf{P}}\mathbf{H}^\top(\mathbf{H}\check{\mathbf{P}}\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$ 逐项对应：$\check{\mathbf{P}}\mathbf{H}^\top$（状态–观测互协方差）被 $\mathbf{A}\mathbf{Y}^\top$ 取代，$\mathbf{H}\check{\mathbf{P}}\mathbf{H}^\top$（预测观测协方差）被 $\mathbf{Y}\mathbf{Y}^\top$ 取代——雅可比 $\mathbf{H}$ 从未出现，它的作用被“成员过非线性后的异常”$\mathbf{Y}$ 隐式替代了。这是 EnKF 免雅可比的根源，也是它与 UKF 血缘的所在（UKF 的互协方差与预测观测协方差同样由采样点的异常外积给出，只是点是确定性的）。

**为什么必须扰动观测：一次不做就会“过自信”。** 现在到了最容易出错、也最能体现集合方法精髓的一步：**校正必须逐成员做，且每个成员配一份*不同*的扰动观测**。更新式为

<a id="eq-enkf-update"></a>

$$
\hat{\mathbf{x}}^{(j)}=\check{\mathbf{x}}^{(j)}+\bar{\mathbf{K}}\big(\mathbf{z}^{(j)}-\mathbf{h}(\check{\mathbf{x}}^{(j)})\big),\qquad j=1,\dots,N, \tag{8.9}
$$

写成矩阵形式 $\hat{\mathbf{X}}=\check{\mathbf{X}}+\bar{\mathbf{K}}\big(\mathbf{Z}-\mathbf{h}(\check{\mathbf{X}})\big)$。这里的 $\mathbf{z}^{(j)}=\mathbf{z}+\mathbf{v}^{(j)}$ 就是上一节备下的*扰动观测*——不是拿同一个真实 $\mathbf{z}$ 去更新所有成员，而是每个成员看到一个略有不同的、加了噪的观测。这个看似多此一举的扰动，是 Burgers、van Leeuwen 与 Evensen 的关键修正 [Burgers et al., 1998]，理由是一个精确的方差账：

> 若所有成员都用*同一个*观测 $\mathbf{z}$ 更新，则更新后集合的散布会被系统性地*压小*——它只反映了增益 $\bar{\mathbf{K}}$ 对先验散布的收缩，却漏掉了观测噪声本身注入的那份不确定度。结果是集合“看起来”比真实误差更确定，即**过自信/不一致**（[第 3.5 节](03_卡尔曼滤波与RTS平滑.md#sec-consistency) 的老病）。给每个成员配一份独立的观测扰动 $\mathbf{v}^{(j)}$，恰好把这份漏掉的观测噪声方差补回集合散布里，使更新后的集合协方差*无偏地*逼近真实后验协方差 $(\mathbf{I}-\bar{\mathbf{K}}\mathbf{H})\check{\mathbf{P}}$。

用扰动观测的这一支，称为*随机*（stochastic）EnKF。它简单、通用，代价是扰动本身引入了一份*采样噪声*——这正是 [第 8.5 节](#sec-sqrt-enkf) 的平方根 EnKF 要用确定性手段避开的东西。

> [!CAUTION]
> **陷阱：概念误区：把 $\mathbf{v}^{(j)}$ 当成“又加了一遍观测噪声”**
>
> 一个常见的错想法是：“观测本来就有噪声 $\boldsymbol{\Sigma}_{\mathbf{v}}$，现在又给每个成员加一份 $\mathbf{v}^{(j)}$，岂不是把噪声算了两遍、让结果更差？”并非如此。$\boldsymbol{\Sigma}_{\mathbf{v}}$ 进入的是*增益* $\bar{\mathbf{K}}$（决定“信多少观测”），而 $\mathbf{v}^{(j)}$ 进入的是*各成员的散布*（决定“更新后集合有多分散”）。二者一个管均值移动的力度、一个管协方差的大小，作用在不同的量上、缺一不可。漏掉 $\mathbf{v}^{(j)}$ 不会让均值更准，只会让报告的协方差偏小——把一个本该诚实的估计器变成过自信的。

**子空间形式：更新永远是先验成员的线性组合。** [式 (8.9)](#eq-enkf-update) 里出现了 $n\times m$ 的增益 $\bar{\mathbf{K}}$，高维下它既大又是低秩的（$\operatorname{rank}\bar{\mathbf{K}}\le N-1$）——**显式构造 $\bar{\mathbf{K}}$ 是浪费**。把 [式 (8.8)](#eq-enkf-gain) 代入 [式 (8.9)](#eq-enkf-update) 并利用 $\hat{\mathbf{X}}=\check{\mathbf{X}}+\mathbf{A}\mathbf{W}$，可以把整个更新压进 $N$ 维的*集合子空间* [Evensen et al., 2022]：

<a id="eq-enkf-subspace"></a>

$$
\hat{\mathbf{X}}=\check{\mathbf{X}}+\mathbf{A}\underbrace{\mathbf{Y}^\top\big(\mathbf{Y}\mathbf{Y}^\top+\mathbf{E}\mathbf{E}^\top\big)^{-1}\big(\mathbf{Z}-\mathbf{h}(\check{\mathbf{X}})\big)}_{\textstyle \mathbf{W}\ \in\ \mathbb{R}^{N\times N}}. \tag{8.10}
$$

读一眼这个式子就明白了集合方法一条深刻的结构性质：$\hat{\mathbf{X}}=\check{\mathbf{X}}+\mathbf{A}\mathbf{W}$ 意味着**每个更新后的成员，都是*先验*成员的一个线性组合**（因为 $\mathbf{A}$ 的列张成的就是先验集合的偏差空间）。换句话说，*EnKF 的更新永远走不出先验集合张成的那个 $(N-1)$ 维子空间*。这句话是把双刃剑：一面，它让计算成本降到 $\mathcal{O}(nN^2)$（只需算 $N\times N$ 的 $\mathbf{W}$、再左乘瘦长的 $\mathbf{A}$），是 EnKF 敢碰百万维的根本；另一面，它也是高维下必须打*局地化*补丁的病根——观测能提供的信息若超出这个 $(N-1)$ 维子空间，就会被无声地丢掉（[第 8.6 节](#sec-enkf-loc-motivation) 点破，[第 22 章](22_高维状态估计：局地化、膨胀与机器人大规模展望.md) 详治）。

<a id="algo-enkf"></a>

> [!NOTE]
> **算法 8.1：EnKF 更新（随机 / 扰动观测，子空间实现）**
>
> 输入：先验集合 $\check{\mathbf{X}}\in\mathbb{R}^{n\times N}$，观测 $\mathbf{z}$ 与协方差 $\boldsymbol{\Sigma}_{\mathbf{v}}$。
>
> 1.  过观测模型：$\mathbf{h}(\check{\mathbf{X}})=[\mathbf{h}(\check{\mathbf{x}}^{(1)}),\dots,\mathbf{h}(\check{\mathbf{x}}^{(N)})]$；异常 $\mathbf{Y}=\mathbf{h}(\check{\mathbf{X}})\boldsymbol{\Pi}$，状态异常 $\mathbf{A}=\check{\mathbf{X}}\boldsymbol{\Pi}$。
>
> 2.  造扰动观测：$\mathbf{v}^{(j)}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v}})$，$\mathbf{Z}=\mathbf{z}\mathbf{1}^\top+[\mathbf{v}^{(1)},\dots,\mathbf{v}^{(N)}]$，$\mathbf{E}=[\mathbf{v}^{(j)}]\boldsymbol{\Pi}$。
>
> 3.  解 $N\times N$（或 $m\times m$，取小者）线性系统得 $\mathbf{W}=\mathbf{Y}^\top(\mathbf{Y}\mathbf{Y}^\top+\bar{\boldsymbol{\Sigma}}_{\mathbf{v}})^{-1}(\mathbf{Z}-\mathbf{h}(\check{\mathbf{X}}))$。这里 $\bar{\boldsymbol{\Sigma}}_{\mathbf{v}}$ 默认取*已知*的 $\boldsymbol{\Sigma}_{\mathbf{v}}$；只有确认 $m\le2(N-1)$ 时才可以换成集合版 $\mathbf{E}\mathbf{E}^\top$，否则括号内的矩阵秩不足、不可逆（见 [式 (8.8)](#eq-enkf-gain) 下的秩条件），须改用伪逆或正则化。
>
> 4.  更新集合：$\hat{\mathbf{X}}=\check{\mathbf{X}}+\mathbf{A}\mathbf{W}$。（后验估计 $=$ 集合均值 $\hat{\mathbf{x}}=\frac{1}{N}\hat{\mathbf{X}}\mathbf{1}$，后验协方差 $=$ 更新后集合散布，隐式存于 $\hat{\mathbf{X}}$。）
>
> 成本 $\mathcal{O}(nN^2)$；全程不显式构造 $n\times n$ 协方差或 $n\times m$ 增益。观测多而集合小（$m>N$）时，$m\times m$ 的求逆可用 [式 (8.10)](#eq-enkf-subspace) 的等价 $N\times N$ 形式规避。

**兑现前面的预告：EnKF 与 UKF 同形。** 现在可以兑现本章开头“UKF $=$ 确定性 $2n+1$ 集合的 EnKF”了。UKF 的校正（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）是 $\hat{\mathbf{x}}=\check{\mathbf{x}}+\mathbf{P}_{xz}\mathbf{P}_{zz}^{-1}(\mathbf{z}-\boldsymbol{\mu}_z)$，其中 $\mathbf{P}_{xz},\mathbf{P}_{zz}$ 由 sigma 点的异常外积（配无迹权）算出。EnKF 的 [式 (8.8)](#eq-enkf-gain) 结构*完全相同*，只是异常来自随机集合而非确定性 sigma 点、权全取 $1/(N-1)$。于是二者的分野只剩一句：**UKF 的“集合”是按无迹规则*摆*出的 $2n+1$ 个点（点数由维度定死、位置确定），EnKF 的集合是*抽*出的 $N$ 个点（点数由用户定、位置随机）**。维度小时 UKF 的确定性采样更省更准；维度大到 $2n+1$ 个点都摆不起时，EnKF 用 $N\ll n$ 个随机点接管。同一个校正骨架，两种采样策略，两块适用域。

<a id="sec-enkf-rml"></a>
### 更深一层：EnKF 是集合子空间里的一步高斯牛顿
[式 (8.9)](#eq-enkf-update) 把 EnKF 讲成了“集合版卡尔曼校正”。这个讲法够用，但藏住了一件更漂亮的事——它*也*是一个优化问题的一步解，这条线索会把 EnKF 接回本部反复出现的“迭代改进线性化点”本质，并为下一节的 ESMDA 埋好根。

**把更新写成一个子空间上的代价函数。** 既然更新后成员必是先验成员的线性组合 $\mathbf{x}^{(j),a}=\check{\mathbf{x}}^{(j)}+\mathbf{A}\mathbf{w}^{(j)}$（[式 (8.10)](#eq-enkf-subspace)），我们不妨*直接*在系数 $\mathbf{w}^{(j)}\in\mathbb{R}^N$ 上求解。把每个成员的最大后验代价（先验项 $+$ 观测项）改写到 $\mathbf{w}^{(j)}$ 坐标下，得 [Evensen et al., 2022]

<a id="eq-enkf-cost"></a>

$$
\mathcal{J}(\mathbf{w}^{(j)})=\tfrac12\,\mathbf{w}^{(j)\top}\mathbf{w}^{(j)}
  +\tfrac12\big(\mathbf{h}(\check{\mathbf{x}}^{(j)}+\mathbf{A}\mathbf{w}^{(j)})-\mathbf{z}^{(j)}\big)^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\big(\mathbf{h}(\check{\mathbf{x}}^{(j)}+\mathbf{A}\mathbf{w}^{(j)})-\mathbf{z}^{(j)}\big). \tag{8.11}
$$

第一项 $\tfrac12\mathbf{w}^{(j)\top}\mathbf{w}^{(j)}$ 是先验项在集合子空间里的样子——它替代了原本 $\tfrac12(\mathbf{x}-\check{\mathbf{x}}^{(j)})^\top\check{\mathbf{P}}^{-1}(\mathbf{x}-\check{\mathbf{x}}^{(j)})$，因为在集合子空间里 $\mathbf{A}^\top\bar{\mathbf{P}}^{-1}\mathbf{A}=\mathbf{I}$（异常自身把先验协方差“白化”了[^1]）。这一步是集合方法的关键红利：**高维状态空间里那个巨大的先验协方差 $\check{\mathbf{P}}^{-1}$ 不见了**，问题从 $n$ 维缩到 $N$ 维，只需对每个成员解一个 $\mathbf{w}^{(j)}\in\mathbb{R}^N$。

**EnKF $=$ 第一步高斯牛顿。** 对 [式 (8.11)](#eq-enkf-cost) 做高斯牛顿（把 $\mathbf{h}$ 在当前点线性化、丢二阶项），从 $\mathbf{w}^{(j)}=\mathbf{0}$（即从先验成员出发）迈*第一步*、步长取 $1$，得到的正是 [式 (8.10)](#eq-enkf-subspace) 的 $\mathbf{W}$ [Evensen et al., 2022]。也就是说：

> **EnKF 的一次更新 $=$ 对集合子空间 MAP 代价 [式 (8.11)](#eq-enkf-cost) 做*一步*高斯牛顿。**

这句话把 EnKF 稳稳接回了 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)——那里证明了 IEKF 是对单步 MAP 做高斯牛顿。二者是同一支配方在两种协方差表示下的落点：IEKF 用显式雅可比与完整协方差、*迭代*到收敛（找众数）；EnKF 用集合隐式协方差、只走*一步*（因此默认了更新的线性高斯近似）。一旦看清 EnKF 是“一步 GN”，两条推广路便自然浮现：*多迭代几步*就得到集合版的迭代平滑（EnRML，几何/石油史匹配的主力，本书点到为止）；*把观测分几批渐进引入*就得到下一节的 ESMDA。两者都在做同一件本部的老事——**迭代改进线性化点直到收敛**，只不过舞台换到了集合子空间。

**一个统一的名字：RML 采样。**回头看这套“给每个集合成员配一份扰动观测、再让它各自极小化一个 MAP 代价”的做法，它在数据同化里有一个统一的名字——*随机极大似然*（randomized maximum likelihood, RML）采样 [Evensen et al., 2022]。RML 的一般原理，是把“求单个 MAP 估计”随机化成“抽一族后验样本”：给先验样本与观测各加一份随机扰动，再对每个扰动样本极小化其 MAP 代价；在*线性高斯*下这族极小值点*恰好*是后验的精确样本，非线性下则是对后验的近似采样。本章的扰动观测更新（[式 (8.9)](#eq-enkf-update)）正是 RML 的一步高斯牛顿落地；沿这条线，多迭代几步得 EnRML、把观测分批渐进引入得 ES-MDA（下节）、把整个时间窗一并纳入得集合型 4D-Var（En4DVar）——它们都是同一个 RML 框架下的不同算法。RML 还点破了 EnKF “免雅可比”的根：那个本该出现的观测雅可比 $\mathbf{H}$，被集合的观测异常 $\mathbf{Y}$（平均意义下的模型灵敏度）隐式替代了，故全程无需对 $\mathbf{h}$ 求导。

<a id="sec-esmda"></a>
## ESMDA：把一次更新拆成多次，治强非线性
上一节末尾点破了 EnKF 的软肋：它只走一步高斯牛顿，因此*默认线性化在整个更新幅度内都成立*。观测很强、把先验拉得很远时，这个一步近似会*过冲*，把集合更新到一个不该去的地方（这与 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 里 EKF“只线性化一次”的病同源）。ESMDA（ensemble smoother with multiple data assimilation，多重数据同化的集合平滑器）是 Emerick 与 Reynolds 给的一剂解药 [Emerick et al., 2013]：**不要一口气把观测全吃进去，分几小口、每口都重新线性化**。

**似然回火：把一次同化拆成 $N_{\mathrm{mda}}$ 次。** 想法来自一个恒等式。取一组膨胀系数 $\alpha^{1},\dots,\alpha^{N_{\mathrm{mda}}}$ 满足

<a id="eq-esmda-alpha"></a>

$$
\sum_{i=1}^{N_{\mathrm{mda}}}\frac{1}{\alpha^{i}}=1, \tag{8.12}
$$

则贝叶斯后验可以把似然按指数拆开（“回火 / tapering”）：

<a id="eq-esmda-tapering"></a>

$$
p(\mathbf{x}\mid\mathbf{z})\ \propto\ p(\mathbf{z}\mid\mathbf{x})\,p(\mathbf{x})
  =\Big[p(\mathbf{z}\mid\mathbf{x})^{1/\alpha^{N_{\mathrm{mda}}}}\cdots\,p(\mathbf{z}\mid\mathbf{x})^{1/\alpha^{2}}\,p(\mathbf{z}\mid\mathbf{x})^{1/\alpha^{1}}\Big]\,p(\mathbf{x}). \tag{8.13}
$$

每个 $p(\mathbf{z}\mid\mathbf{x})^{1/\alpha^{i}}$ 是一个*加宽了*的高斯似然——把它当成一次“观测误差被放大到 $\alpha^{i}\boldsymbol{\Sigma}_{\mathbf{v}}$”的同化。于是原本一次的强更新，被换成 $N_{\mathrm{mda}}$ 次*温和*的递归 EnKF 更新：第 $i$ 步用膨胀协方差 $\alpha^{i}\boldsymbol{\Sigma}_{\mathbf{v}}$（等价地，观测扰动重抽自 $\mathcal{N}(\mathbf{0},\alpha^{i}\boldsymbol{\Sigma}_{\mathbf{v}})$），跑一遍 [算法 8.1](#algo-enkf)。每步更新幅度小，线性化因而更可信；步与步之间集合被重新过一遍非线性、重新算异常，等价于*重新线性化*。这正是“把一步高斯牛顿拆成几步、每步重线性化”的集合版落地。

<a id="algo-esmda"></a>

> [!NOTE]
> **算法 8.2：ESMDA（一个同化窗口）**
>
> 输入：先验集合 $\mathbf{X}$，观测 $\mathbf{z}$、$\boldsymbol{\Sigma}_{\mathbf{v}}$，步数 $N_{\mathrm{mda}}$ 与满足 [式 (8.12)](#eq-esmda-alpha) 的 $\{\alpha^{i}\}$（最简单取 $\alpha^{i}=N_{\mathrm{mda}}$ 恒定）。
>
> 1.  for $i=1,\dots,N_{\mathrm{mda}}$：
>
>     1.  （若含动力学）把集合过一遍模型得预测观测异常 $\mathbf{Y}$；
>
>     2.  重抽观测扰动 $\mathbf{v}^{(j)}\sim\mathcal{N}(\mathbf{0},\alpha^{i}\boldsymbol{\Sigma}_{\mathbf{v}})$，造 $\mathbf{Z}$、$\mathbf{E}$；
>
>     3.  调用 [算法 8.1](#algo-enkf) 的更新（用膨胀后的 $\alpha^{i}\boldsymbol{\Sigma}_{\mathbf{v}}$）得新集合 $\mathbf{X}$。
>
> $N_{\mathrm{mda}}=1$（此时 $\alpha^1=1$）时退回单步 EnKF。

**它收敛到什么，要跑几步。** 两点性质值得记住 [Emerick et al., 2013; Evensen et al., 2022]：其一，**$N_{\mathrm{mda}}=1$ 时 ESMDA 恰好退回一次 EnKF 更新**（[式 (8.12)](#eq-esmda-alpha) 强制 $\alpha^1=1$）——ESMDA 是 EnKF 的多步推广，而非另起炉灶。其二，在线性高斯情形、集合无穷大的极限下，ESMDA *精确*收敛到集合平滑器（也即一次性处理全部观测的批量解）；非线性情形下它*收敛到什么*至今没有干净的理论答案，但工程上多数情况给出可接受的解。所需步数由非线性强度定：Evensen 等在一个 SARS-CoV-2 疫情模型的例子里发现需 $16$–$32$ 步 [Evensen et al., 2022]。一个实现上的坑：步数越多、观测扰动被放大得越狠（$\alpha^{i}$ 大），扰动观测可能取到*非物理*的值（如负浓度）导致算法崩溃——用平方根形式的更新（下一节）可回避此坑。

> [!TIP]
> **洞见**
>
> **ESMDA 与 IEKS 是同一个念头的两种落地.**“把一次非线性更新拆成多次、每次重线性化”，在显式雅可比 $+$ 完整协方差那一侧就是迭代扩展 RTS 平滑（IEKS，[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 将证明它等价于整条轨迹的批量 MAP），在集合隐式协方差这一侧就是 ESMDA。二者算的都是同一个“迭代改进线性化点”的道理，只是一个把不确定度写成协方差矩阵、一个写成一撮成员。这是本部“本质收敛”在集合世界里的又一次现身。

<a id="sec-sqrt-enkf"></a>
## 平方根 EnKF：确定性、免采样噪声
随机 EnKF（[第 8.3 节](#sec-enkf-update)）靠扰动观测把后验散布补对，但扰动本身是随机数，会注入一份*采样噪声*——集合越小，这份噪声越显眼，$\mathcal{O}(10)$ 量级的集合尤甚。平方根 EnKF 换一条路：**不抽扰动观测，而是*确定性*地把先验异常矩阵变换成一个新异常矩阵，使其外积*恰好*等于卡尔曼后验协方差** [Evensen et al., 2022]。它假设后验高斯、协方差就取 KF 的解析后验协方差，因此避开了随机扰动，代价是放弃了“逼近真实（可能非高斯）后验”的野心。

**把后验协方差分解到集合上。** 出发点是 KF 的后验协方差更新（[第 3 章](03_卡尔曼滤波与RTS平滑.md)）$\hat{\mathbf{P}}=\check{\mathbf{P}}-\check{\mathbf{P}}\mathbf{H}^\top(\mathbf{H}\check{\mathbf{P}}\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}\mathbf{H}\check{\mathbf{P}}$。把其中的协方差全换成集合表示（$\check{\mathbf{P}}=\mathbf{A}\mathbf{A}^\top$、$\check{\mathbf{P}}\mathbf{H}^\top=\mathbf{A}\mathbf{Y}^\top$、$\mathbf{H}\check{\mathbf{P}}\mathbf{H}^\top=\mathbf{Y}\mathbf{Y}^\top$），要求后验异常矩阵 $\mathbf{A}^{a}$ 满足 $\mathbf{A}^{a}\mathbf{A}^{a\top}=\hat{\mathbf{P}}$：

<a id="eq-sqrt-factor"></a>
<a id="eq-sqrt-middle"></a>

$$
\begin{align*}
\mathbf{A}^{a}\mathbf{A}^{a\top}
  &=\mathbf{A}\mathbf{A}^\top-\mathbf{A}\mathbf{Y}^\top\big(\mathbf{Y}\mathbf{Y}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}\big)^{-1}\mathbf{Y}\mathbf{A}^\top \tag{8.14} \\
&=\mathbf{A}\big(\mathbf{I}_N-\mathbf{Y}^\top\mathbf{C}^{-1}\mathbf{Y}\big)\mathbf{A}^\top,\qquad \mathbf{C}\triangleq\mathbf{Y}\mathbf{Y}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}, \tag{8.15}
\end{align*}
$$

中间因子 $\mathbf{I}_N-\mathbf{Y}^\top\mathbf{C}^{-1}\mathbf{Y}$ 是一个 $N\times N$ 对称半正定矩阵[^2]。对它作特征分解 $\mathbf{Q}\boldsymbol{\Lambda}\mathbf{Q}^\top=\mathbf{I}_N-\mathbf{Y}^\top\mathbf{C}^{-1}\mathbf{Y}$（$\mathbf{Q}$ 正交、$\boldsymbol{\Lambda}\ge\mathbf{0}$ 对角），就得到 $\mathbf{A}^{a}\mathbf{A}^{a\top}=\mathbf{A}\mathbf{Q}\boldsymbol{\Lambda}\mathbf{Q}^\top\mathbf{A}^\top=(\mathbf{A}\mathbf{Q}\boldsymbol{\Lambda}^{1/2})(\mathbf{A}\mathbf{Q}\boldsymbol{\Lambda}^{1/2})^\top$。于是后验异常有了一个*确定性*的构造，无需任何随机扰动。

**单边 vs 对称：一个保均值的细节。** 最直接的取法是*单边平方根*

<a id="eq-sqrt-onesided"></a>

$$
\mathbf{A}^{a}=\mathbf{A}\mathbf{Q}\boldsymbol{\Lambda}^{1/2}. \tag{8.16}
$$

但这个非对称构造有个坏毛病：它*不保集合均值*，且会造出少数几个吃掉大部分方差的离群成员 [Evensen et al., 2022]。补救是右乘一个 $\mathbf{Q}^\top$，用*对称平方根*

<a id="eq-sqrt-symmetric"></a>

$$
\boxed{\ \mathbf{A}^{a}=\mathbf{A}\mathbf{Q}\boldsymbol{\Lambda}^{1/2}\mathbf{Q}^\top\ } \tag{8.17}
$$

它同样满足 $\mathbf{A}^{a}\mathbf{A}^{a\top}=\hat{\mathbf{P}}$（因为多乘的 $\mathbf{Q}^\top$ 是正交阵、不改外积），却*保证后验异常均值为零*——更新后的集合是沿各特征方向“对称、缩放地收缩”，不产生离群成员。这个对称平方根变换正是集合变换卡尔曼滤波（ETKF）及其局地化版 LETKF 的核心 [Hunt et al., 2007]。均值另按标准卡尔曼增益 $\hat{\bar{\mathbf{x}}}=\bar{\mathbf{x}}+\bar{\mathbf{K}}(\mathbf{z}-\overline{\mathbf{h}(\mathbf{x})})$ 更新一次（用真实 $\mathbf{z}$、不加扰动），异常按 [式 (8.17)](#eq-sqrt-symmetric) 更新——均值与散布分开处理，这是平方根族与随机族最大的形式差别。

> [!TIP]
> **洞见**
>
> **EnKF 的两支：随机 vs 确定性.**同一个“集合版卡尔曼校正”，有两种落地。*随机*支（[第 8.3 节](#sec-enkf-update)）给每个成员配独立扰动观测，把后验散布补对，简单通用、但注入采样噪声；*确定性*支（本节）用对称平方根变换把异常精确调到卡尔曼后验协方差，免采样噪声、但假设后验高斯。小集合（$\mathcal{O}(10)$）下平方根显著更稳；集合到 $\mathcal{O}(100)$ 时两者结果趋于一致 [Evensen et al., 2022]。选哪支，是“实现简单、能带非高斯散布”与“小集合下更稳、更省噪声”之间的工程权衡——和 [第 8.3 节](#sec-enkf-update) 里 EnKF 与 UKF 的“随机采样 vs 确定采样”之分，是同一条哲学在更新侧的回响。

<a id="sec-enkf-loc-motivation"></a>
## 局地化与膨胀：高维为何必需（只点必要性）
前面一直在说“$N\ll n$”是集合方法的福气。但这份福气有代价：用一撮成员去表示一个巨型协方差，必然带来采样误差，而采样误差在真正的高维应用里会累积成致命问题。本节只把*“为什么高维非打补丁不可”*点破——它是理解 EnKF 何时能直接用、何时必须加料的分水岭；完整的局地化与膨胀技术下放到 [第 22 章](22_高维状态估计：局地化、膨胀与机器人大规模展望.md) 系统处理，以免在这里喧宾夺主。

采样误差有两副面孔，都直接源于集合的低秩 [Evensen et al., 2022]：

- **伪相关（spurious correlations）**：有限个成员算出的互协方差 $\bar{\mathbf{P}}_{xz}$，在两个物理上*本无关联*的远距离状态间，会因采样涨落而出现非零的*假*相关。后果是一个局部观测被这条假相关“传导”到整个状态域，在远处胡乱更新，并*不真实地压小*那里的集合方差——方差一旦被反复压小到不足，滤波就发散。

- **更新困在集合子空间**：[式 (8.10)](#eq-enkf-subspace) 已证更新恒是先验成员的线性组合，因此更新至多有 $N-1$ 个自由度。当独立观测数远超 $N$（高维系统里稀松平常），观测携带的信息*超出*了这个 $(N-1)$ 维子空间的容量，超出的部分被 EnKF 无声地*丢弃*。举个尺度感：一套海洋预报系统状态 $\mathcal{O}(10^{8})$、每步同化 $\mathcal{O}(10^{5})$ 个观测，集合却只有 $100$——子空间严重欠采样，没有补丁根本跑不起来 [Evensen et al., 2022]。

两副面孔对应两剂药，这里只给出它们*是什么、治什么*：

- **局地化（localization）**：按物理距离*截断*长程相关——只让每个观测影响其邻近的状态，远处的（多半是假的）相关被强行阻断。这既压掉伪相关，又通过“让状态空间不同区域用不同的成员线性组合”*有效地把集合协方差的秩提高若干数量级*，从而容纳远超 $N$ 的独立观测。

- **膨胀（inflation）**：直接把异常矩阵放大一点，

  <a id="eq-inflation"></a>

  $$
  \mathbf{A}\ \leftarrow\ \rho\,\mathbf{A},\qquad \rho\gtrsim 1, \tag{8.18}
  $$

  以补偿低秩近似与伪相关造成的方差*系统性低估*，防止集合过度自信、进而防止滤波发散 [Anderson et al., 1999]。$\rho$ 是个需按“集合与观测的吻合度”标定的小因子。

对机器人读者，这里有一条实用的界线：**若你的状态是中等维度、观测数不超过集合大小**（很多机器人融合问题就是如此），EnKF 的低秩子空间足以容纳信息，局地化与膨胀*未必*需要，直接用 [算法 8.1](#algo-enkf) 即可；**只有当状态维度巨大、独立观测数远超集合大小**（稠密地图、地球物理尺度）时，这两剂药才从“可选”变成“必需”。看清这条界线，就知道 EnKF 这条路线的真正主场在哪里——它是为“超高维 $+$ 观测海量”而生的，这也决定了它在下一节选型总表里的独特生态位。

<a id="sec-four-routes"></a>
## 四路线选型：非线性部的收口
四条路线到齐了。本节先用一张总表把它们放在同一组坐标下比较，作为整个非线性部的收口；再点破一件贯穿始终的事——它们其实在近似*同一个*东西。

**一张选型总表。** 非线性/非高斯滤波的四条路线，沿五个工程上最要紧的维度对照如下（[表 8.1](#tab-four-routes)）。读表的方式是：*先看你的问题落在哪一格，再回到对应章节取具体算法*。

读表之前要补一条这张表*没有*的维度，否则会选错：**输出频率与延迟预算**。表里的“计算成本”一列给的是相对复杂度（“低”“中”“高”），它回答的是“同一台机器上谁更费”，不回答“能不能在 $5$ 毫秒内出一帧”。而机器人里最常见的约束恰恰是后者——估计结果若要进控制回路，它的输出频率必须跟上控制频率（腿足机器人的状态估计通常要 $200$ 至 $1000$ Hz），并且每一帧的耗时要有*上界*，不能平均快、偶尔慢。这条约束会直接淘汰掉一些在表上看起来不差的选项：粒子数上千的粒子滤波单帧耗时随粒子数线性增长且抖动大，进不了硬实时回路；矩匹配路线的 $2n+1$ 次模型传播在 $n$ 上二十以后也开始吃紧。所以工程上高频回路里几乎清一色是线性化路线（尤其它在流形上的误差状态形式，[第 9 章](09_误差状态卡尔曼滤波.md)），而矩匹配、样本、集合三条路线多用在频率要求低一档的位置。这条判据在 [第 8.8 节](#sec-filter-vs-opt) 的“何时仍选滤波”里另有一次展开，那里是从“滤波 vs 优化”的角度讲的，判据是同一条。

<a id="tab-four-routes"></a>

*表 8.1：非线性/非高斯滤波四路线选型总表（非线性部收口）*

<table>
<thead>
<tr>
<th style="text-align: left;">路线</th>
<th style="text-align: left;">正态性假设</th>
<th style="text-align: left;">维度适应性</th>
<th style="text-align: left;">计算成本</th>
<th style="text-align: left;">需雅可比?</th>
<th style="text-align: left;">一致性保证</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;"><strong>线性化</strong><br />
EKF/IEKF<br />
（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)）</td>
<td style="text-align: left;">先验、后验均设高斯；靠泰勒展开</td>
<td style="text-align: left;">中–高维（信息形式友好）</td>
<td style="text-align: left;">低（单步）<br />
至中（迭代 GN）</td>
<td style="text-align: left;">是<br />
（$\mathbf{F},\mathbf{H}$）</td>
<td style="text-align: left;">弱：一次线性化易过自信/不一致；IEKF 迭代改善（[第 3.5 节](03_卡尔曼滤波与RTS平滑.md#sec-consistency)）</td>
</tr>
<tr>
<td style="text-align: left;"><strong>矩匹配</strong><br />
UKF/CKF/GHKF/SLR<br />
（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）</td>
<td style="text-align: left;">先验、后验均设高斯；靠矩匹配</td>
<td style="text-align: left;">中维（$2n+1$ 点，$n$ 大则点多）</td>
<td style="text-align: left;">中（$2n{+}1$ 次传播）</td>
<td style="text-align: left;">否<br />
（免雅可比）</td>
<td style="text-align: left;">较好：捕获到二阶矩、优于一次线性化；仍设后验高斯</td>
</tr>
<tr>
<td style="text-align: left;"><strong>样本</strong><br />
粒子滤波<br />
（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）</td>
<td style="text-align: left;">无：表示任意后验</td>
<td style="text-align: left;">低维（维度灾难：$N$ 需指数增长）</td>
<td style="text-align: left;">高（大量粒子 $+$ 重采样）</td>
<td style="text-align: left;">否</td>
<td style="text-align: left;">渐近精确（$N\!\to\!\infty$）；有限 $N$ 权重退化/样本贫化</td>
</tr>
<tr>
<td style="text-align: left;"><strong>集合</strong><br />
EnKF/ESMDA/平方根<br />
（本章）</td>
<td style="text-align: left;">仅设<em>更新阶段</em>线性高斯；预报阶段任意</td>
<td style="text-align: left;">超高维（$N\ll n$，专治大维）</td>
<td style="text-align: left;">中（$N$ 次传播，$\mathcal{O}(nN^2)$ 子空间）</td>
<td style="text-align: left;">否<br />
（集合隐式）</td>
<td style="text-align: left;">需局地化$+$膨胀防坍缩；小 $N$ 有采样误差（[第 8.6 节](#sec-enkf-loc-motivation)）</td>
</tr>
</tbody>
</table>

这张表把前几章反复用的“三种过非线性的办法”（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的蒙特卡洛/线性化/sigma 点）扩成了完整的四路线，并补上第四条“集合”专治的那一格——*超高维 $+$ 后验近似高斯*，正是粒子滤波（维度灾难）与 EKF/UKF（显式协方差存不下）都够不着的空白。四路线不是四选一的竞品，而是按“维度、正态性、是否有雅可比、要不要一致性”切出的*互补分区*：低维强非高斯用粒子，中维要精度用 sigma 点，中高维有解析雅可比用（迭代）线性化，超高维用集合。

**谱系速查表。**同一组四路线，还可按“母问题—代表算法—适用面”另列一张谱系表（[表 8.2](#tab-filter-taxo)），供跨章检索：它与 [表 8.1](#tab-four-routes) 互补——后者按“选型指标”横比，前者理清各路线的*来历与彼此关系*。

<a id="tab-filter-taxo"></a>

*表 8.2：四路线滤波族谱系：母问题、代表算法与适用面（与 [表 8.1](#tab-four-routes) 互补）*

| 路线 | 母问题（近似什么） | 代表算法 | 适用面 |
|:---|:---|:---|:---|
| **线性化** | 工作点处一阶泰勒把模型拉直；迭代改进线性化点、趋后验*众数*（MAP） | EKF、IEKF、流形 IEKF（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)） | 中–高维、有解析雅可比、后验近高斯 |
| **矩匹配 / 统计线性化** | 用确定性点估“分布过非线性”的矩；迭代趋后验*均值* | UKF/CKF/GHKF、ISPKF、IPLF（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)） | 中维、免雅可比、后验近高斯 |
| **样本** | 用带权随机粒子直接表示*任意*后验 | 粒子滤波（SIR/APF/RBPF）、FFBS 平滑（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)） | 低维、强非高斯/多峰（维度灾难） |
| **集合** | 用 $N\ll n$ 个随机成员隐式表示协方差、更新阶段退回线性高斯 | EnKF、ESMDA、平方根 EnKF（本章） | 超高维、后验近高斯 |

**本质收敛：四条路都在近似同一个条件化。** 表面上四条路线迥异——泰勒展开、确定性求积、随机粒子、随机集合——但它们回答的**是同一个问题**：[第 1 章](01_状态估计作为概率推断.md) 立下的那一步贝叶斯条件化，即“给定观测，求状态的条件分布”。分歧出现在下一层：*用什么形状去装这个条件分布*。这里要把四条路分成两组，不能一概而论。线性化、确定性求积、集合这三条都作了同一个选择——只保留前两阶矩，于是校正一步退回 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的广义高斯滤波总接口：“对状态与观测的联合*高斯*近似，按观测条件化”，难点全部归到观测的三个矩 $\boldsymbol{\mu}_z,\boldsymbol{\Sigma}_{zz},\boldsymbol{\Sigma}_{xz}$，三条路的区别只在*怎样让不确定度过非线性去估这三个矩*——

- **表示**：线性化用“均值 $+$ 解析协方差”，矩匹配用“确定性 sigma 点”，样本用“带权随机粒子”，集合用“随机成员的异常矩阵”；

- **传播**：线性化用雅可比把协方差过*线性化*模型，其余三条都让样本/点*精确*过非线性、再从变换后的样本重组矩。

剩下的那条——随机粒子——没有作“只保留前两阶矩”这个选择。它把整个后验按带权样本原样带着走，校正一步是给权重乘上似然再归一化，而不是对一个高斯做条件化。所以它能表示多峰、偏斜、重尾的后验，代价是样本数随维度暴涨（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 的维度灾难）。把这条差别说透，才不至于把“同一步条件化”误读成“同一个高斯”：条件化这个动作对任何联合分布都有定义，高斯只是其中唯一能闭式做完的形状；前三条路选择了这个形状以换取闭式，第四条路放弃闭式以换取形状自由。

换言之，[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 末尾那句“所有方法归根到底都在近似同一步条件化，差别只在怎样表示并传播那份不确定度”，到这里被四条路线*共同*坐实了。这也是为什么本部能用同一套“先立主线、再多棱镜对照、最后收束到本质”的框架一路讲下来：底下是同一个推断问题，四条路线是它在四种不确定度表示下的具体做法。

有了这张全景，最后一个工程问题自然浮现：这四条路线*全都*是递归滤波器——它们都在“边缘化掉历史、只维护当前”。可批量最小二乘（地基部的 [第 2 章](02_批量最小二乘、递归与因子图.md) 已经建立、批量优化部还要深化）却*保留整条轨迹*。二者到底怎么选？这就把我们从“滤波的四条路”送到了“滤波还是优化”的分水岭。

<a id="sec-filter-vs-opt"></a>
## 滤波与优化的分水岭：通向批量优化
ESKF 等滤波器在嵌入式、高频惯性融合上仍是主力；但现代视觉 SLAM 后端的主流是 BA/因子图*优化*（平滑）。本节给工程抉择依据，并补上让两类方法都不可或缺的*鲁棒化*（离群点处理），把读者从本部的递归滤波送往批量优化部。

**EKF-SLAM 的四条局限（转向优化的论据）。** [高翔等, 2019] 下面这四条与 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 列的“EKF 三大缺陷”不是同一张清单，先说清两者的关系免得读者以为在重复：那一章列的是*线性化这个动作*本身的毛病（工作点偏、只线性化一次、只留当前一步），与状态里装什么无关；这里列的是*把路标也塞进滤波状态*之后额外冒出来的毛病。两张清单只有“只线性化一次”这一条是共有的，其余各说各的一面——第 3 条“协方差随状态平方增长”只在状态含路标时才发生，纯位姿链的 KF 没有这个问题（[第 2.3.5 节](02_批量最小二乘、递归与因子图.md#sec-est-smooth-filter) 已辨析过）。

1.  **马尔可夫假设难处理回环**：滤波只用邻近时刻，当前帧与很久前数据相关（回环）时难以利用；优化（Full-SLAM）用全部历史，回环天然纳入。

2.  **只线性化一次 $\Rightarrow$ 不一致**：EKF 在固定点线性化一次就定后验；优化每次迭代在新估计点*重新*线性化，状态变化大时更稳。“EKF 约等于优化的一次迭代”（[命题 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ekf) 与 [式 (5.11)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf) 已坐实）。

3.  **协方差随状态平方增长**：把路标纳入状态时，EKF 要维护稠密协方差，存储/计算 $O(n^2)$，且边缘化历史会让信息矩阵*稠密化*（fill-in），不适合大场景；优化（平滑）的信息矩阵*保持稀疏*（块三对角 / 箭头形），可扩展到百万级 [carlone2026handbook, 2026]。

4.  **无异常检测易发散**：滤波无内建外点剔除，而视觉匹配/光流常有误匹配；优化可加鲁棒核函数（见下）。

**为什么优化保稀疏、滤波却稠密——共视的代价。** 回顾 [第 1 章](01_状态估计作为概率推断.md)、预览 [第 12 章](12_批量非线性最小二乘与因子图优化.md)：BA 的信息矩阵 $\mathbf{H}=\mathbf{J}^\top\mathbf{J}$ 因“每条观测只连一个相机一个路标”而*块稀疏*，按相机/路标分块为 $\big[\begin{smallmatrix}\mathbf{B}&\mathbf{E}\\\mathbf{E}^\top&\mathbf{C}\end{smallmatrix}\big]$（$\mathbf{B},\mathbf{C}$ 对角块），用舒尔补 $\mathbf{S}=\mathbf{B}-\mathbf{E}\mathbf{C}^{-1}\mathbf{E}^\top$ 边缘化路标得位姿子问题——$\mathbf{S}$ 的非零块恰对应两相机有*共视*路标。而滤波*每步都把过去状态边缘化掉*，边缘化会在被消去变量的邻居间引入新边（fill-in），信息矩阵逐渐稠密化。**对偶要点**：批量/平滑保留全部变量、只在求解时利用稀疏；滤波强制边缘化、以稠密化换常数维度。这就是“同等算力下优化更优”的结构性原因。滑窗滤波（SWF/MHE，[式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的谱系）正是用“窗口内不消、只消出窗者”在两者间取平衡。

**滤波 vs 平滑：一张对照表。**

<a id="tab-filter-vs-opt"></a>

*表 8.3：滤波（filtering）与优化/平滑（smoothing）的工程对照*

| 维度 | 滤波（KF/EKF/ESKF） | 优化 / 平滑（BA/因子图） |
|:---|:---|:---|
| 时间范围 | 马尔可夫，邻近时刻 | Full-SLAM，全部历史 |
| 线性化 | 固定点一次 | 每次迭代重线性化 |
| 回环 | 难 | 天然纳入 |
| 信息矩阵 | 边缘化历史 $\Rightarrow$ 稠密（fill-in） | 保持稀疏、可扩展 |
| 外点 | 无内建机制 | 鲁棒核 / RANSAC |
| 计算 | 高频、轻量、在线、常数时间 | 较重、可后台慢跑、非常数时间 |
| 典型场合 | 惯性融合、嵌入式、高频 | 视觉 SLAM 后端、离线建图 |

理论与实践比较都表明：*同等计算量*下，非线性优化在精度与鲁棒性上通常优于滤波 [高翔等, 2019; carlone2026handbook, 2026]。这正是 [第 1 章](01_状态估计作为概率推断.md) 把 SLAM 归结为“因子图上的 MAP”、并留待 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 专门求解的原因。但这*不*意味着滤波过时——

> [!TIP]
> **洞见**
>
> **何时仍选滤波**：算力/内存受限的嵌入式平台；状态维度低、模型简单；需要*高频*输出（如 IMU 200–1000 Hz 的 ESKF 预测）。常见的现代架构是*混合*：用 ESKF/滤波做高频前端传播，用因子图优化做低频后端精修——自 PTAM 起，后端优化就被认为“无须实时响应每帧”，故与前端分线程运行 [高翔等, 2019]。VIO（[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md)）正是这种分工的典型。选型决策语：*若*需高频且算力紧 $\to$ ESKF；*若*要回环 $+$ 大地图 $+$ 高精度 $\to$ 因子图优化；*若*两者都要 $\to$ ESKF 前端 $+$ 优化后端混合。

**先有正确对应：数据关联（外部 vs 内部）。** 离群点处理的上游是*数据关联*（data association）——弄清哪条测量对应模型/地图里的哪个元素 [Barfoot, 2024]。它分两类：*外部关联*（external，又称“已知关联”）用估计问题之外的专门信息建立对应，如 GPS 卫星在时戳消息里嵌唯一码、视觉条形码、给目标涂唯一颜色——把对应在工程上事先做掉，估计问题随之简化；*内部关联*（internal，又称“未知关联”）只能用测量与模型本身做对应，常基于“给定模型时该测量的似然”，最简单是取*最可能*的关联，复杂者把多关联假设一并带入估计。*两个对照范例把这条分界讲清* [Barfoot, 2024]：GPS 定位中，卫星轨道作为时间的函数已知、测距靠时戳消息里嵌的*唯一码*识别来自哪颗卫星，对应被工程*事先做掉*（外部关联，随后 trilateration 解出位置即可），是“易关联”的样板；而*星敏定姿*（star tracker）以预先编绘的*星图*（用自然界作地图、事先测绘）为参照、传感器只看到一堆亮点，“这个亮点对应星图里哪颗星”必须*在估计内部*用观测本身判定（内部关联），远比 GPS 难——它正是“内部 / 难关联”的经典动机范例。对这类三维地标/星表，常用地标*星座*（constellation）辅助：点对间距离可作唯一标识，如 DARCES（数据对齐刚性约束穷举搜索，Chen 1999 [Chen et al., 1999]）。**一条工程铁律**：估计器一旦发散，头号嫌疑往往是坏的数据关联，而非滤波公式本身——因此必须承认误关联会发生，并用下面的离群点机制把它挡在估计之外。

**鲁棒化：离群点为什么必须专门处理。** 即便关联正确，仍有测量本身很差（GPS 多径反射给出过长伪距、视线被遮挡时接收机无从分辨）。*离群点*（outlier）即按测量模型判断极不可能的测量（一维常以偏离均值 $>3\sigma$ 为界）。无论滤波还是优化，二范数平方代价对离群点极敏感：单个大误差项主导二次代价、梯度巨大，会把解“拉”过去以迎合一条本不该存在的边 [高翔等, 2019]。两条经典对策（可单用或合用） [Barfoot, 2024]：*RANSAC*（预处理，随机抽最小子集拟合、按内点数投票）与*M-估计/鲁棒核*（改代价形状）。RANSAC 单次迭代五步（以直线拟合为例）：(1) 随机取最小子集作*假设内点*（拟合直线取两点）；(2) 对假设内点拟合模型；(3) 用其余数据按残差判内点/离群，内点太少则本次作废；(4) 用*假设内点 $+$ 已判内点*重拟合；(5) 以全部内点残差评估。多次迭代取残差最小者。所需迭代次数由“至少一次抽到全内点子集”的概率 $1-p=(1-w^n)^k$ 反解：

<a id="eq-eskf-ransac"></a>

$$
k=\frac{\ln(1-p)}{\ln(1-w^n)}, \tag{8.19}
$$

$p$ 目标置信、$w$ 单点内点率、$n$ 子集大小；现实中数据多为顺序选取（非独立），[式 (8.19)](#eq-eskf-ransac) 是*上界*。

**鲁棒核与 IRLS。** 把二范数 $\rho(u)=\tfrac12u^2$（$u_i=\sqrt{\mathbf{e}_i^\top\boldsymbol{\Sigma}_i^{-1}\mathbf{e}_i}$）换成增长更慢、仍光滑的 $\rho(u)$，即*鲁棒核* [高翔等, 2019; Barfoot, 2024]（此处只列滤波侧最常用的三款，与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的鲁棒核*是同一套*——[第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 给出含 Tukey 在内的全家福与完整 M-估计理论，本节字母 $\boldsymbol{\Sigma}_i,\mathbf{Y}_i$ 亦与之对齐）：

<a id="eq-robust-kernels"></a>

$$
\rho_{\text{Huber}}(u)=\begin{cases}\tfrac12u^2,&|u|\le\delta\\ \delta(|u|-\tfrac12\delta),&|u|>\delta\end{cases},\quad
  \rho_{\text{Cauchy}}(u)=\tfrac{c^2}{2}\ln\!\Big(1+\tfrac{u^2}{c^2}\Big),\quad
  \rho_{\text{GM}}(u)=\tfrac12\frac{u^2}{1+u^2}. \tag{8.20}
$$

（Cauchy 写成带尺度参数 $c$ 的形式，与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 一致；取 $c=1$ 即简化版 $\tfrac12\ln(1+u^2)$。）Huber 在 $|u|>\delta$ 后由二次转一次（限梯度上界、保光滑）；Cauchy、Geman–McClure（GM）增长更慢。对鲁棒代价 $J'=\sum_i\alpha_i\rho(u_i(\mathbf{x}))$ 求梯度并整理，可写回“加权最小二乘”的形式，只是协方差被*膨胀*：

<a id="eq-irls-weight"></a>

$$
\frac{\partial J'}{\partial\mathbf{x}}=\sum_i\mathbf{e}_i^\top\mathbf{Y}_i^{-1}\frac{\partial\mathbf{e}_i}{\partial\mathbf{x}},\qquad
  \mathbf{Y}_i^{-1}=\frac{\alpha_i}{u_i}\frac{\partial\rho}{\partial u_i}\boldsymbol{\Sigma}_i^{-1}. \tag{8.21}
$$

在上一迭代点 $\mathbf{x}_{\text{op}}$ 处冻结 $\mathbf{Y}_i(\mathbf{x}_{\text{op}})$、每步解一个普通加权最小二乘，即*迭代重加权最小二乘*（IRLS）：收敛时梯度与原鲁棒问题相同、故收敛点是原问题的*驻点*，只是路径不同。说驻点而不说极小是有意的：鲁棒代价非凸，驻点可以是局部极小、也可以是鞍点，IRLS 停在哪一个取决于初值。以 Cauchy（取 $c=1$）为例 $\mathbf{Y}_i(\mathbf{x}_{\text{op}})=\tfrac1{\alpha_i}(1+\mathbf{e}_i^\top\boldsymbol{\Sigma}_i^{-1}\mathbf{e}_i)\boldsymbol{\Sigma}_i$——正是“误差越大、信任越低”的协方差膨胀（与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 同一结果，$\mathbf{Y}_i$ 记法一致）。

<a id="thm-robust-iw"></a>

> [!WARNING]
> **定理 8.1：（选读）鲁棒核 $=$ 协方差逆 Wishart 先验下的 MAP**
>
> 把每项协方差 $\mathbf{M}_i$ 也当未知量、加*逆 Wishart* 先验 $\mathbf{M}_i\sim\mathcal{W}^{-1}(\boldsymbol{\Psi}_i,\nu_i)$ 做联合 MAP，对 $\mathbf{M}_i^{-1}$ 求导置零得最优协方差
>
>
> <a id="eq-iw-cov"></a>
>
> $$
> \mathbf{M}_i(\mathbf{x})=\tfrac{1}{\alpha_i}\boldsymbol{\Psi}_i+\tfrac{1}{\alpha_i}\mathbf{e}_i(\mathbf{x})\mathbf{e}_i(\mathbf{x})^\top\qquad(\alpha_i=\nu_i+M_i+2), \tag{8.22}
> $$
>
>
> 代回消去 $\mathbf{M}$，目标函数化为 $J'(\mathbf{x})=\tfrac12\sum_i\alpha_i\ln(1+\mathbf{e}_i^\top\boldsymbol{\Psi}_i^{-1}\mathbf{e}_i)$——当 $\boldsymbol{\Psi}_i=\boldsymbol{\Sigma}_i$ 时**恰是加权 Cauchy 鲁棒代价**。（这是与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 共享的结论；含 Sherman–Morrison 的*完整*逐步证明见 [第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust)，本处只给要点。）

> [!NOTE]
> **证明：要点**
>
> 逆 Wishart 负对数似然含 $\tfrac12(\mathbf{e}_i^\top\mathbf{M}_i^{-1}\mathbf{e}_i-\alpha_i\ln\det\mathbf{M}_i^{-1}+\operatorname{tr}(\boldsymbol{\Psi}_i\mathbf{M}_i^{-1}))$，对 $\mathbf{M}_i^{-1}$ 用 $\partial\ln\det\mathbf{M}^{-1}/\partial\mathbf{M}^{-1}=\mathbf{M}$、$\partial\operatorname{tr}(\boldsymbol{\Psi}\mathbf{M}^{-1})/\partial\mathbf{M}^{-1}=\boldsymbol{\Psi}$ 求导置零即得 [式 (8.22)](#eq-iw-cov)（含一个“常数 $+$ 残差膨胀”结构，与 IRLS 的 $\mathbf{Y}_i$ 同形）；代回并丢弃与 $\mathbf{x}$ 无关项得 Cauchy 型代价 [Barfoot, 2024]。

> [!TIP]
> **洞见**
>
> **本质洞察**：鲁棒核不是“临时补丁”，而是对“噪声协方差本身有不确定性”这一事实的 MAP 解——**所有鲁棒代价都可看成对协方差矩阵的某种先验分布的特定选择** [Barfoot, 2024]。这把“离群点处理”从工程技巧提升为概率推断，与本卷“一切估计都是 MAP/贝叶斯”的主线一以贯之。

**选哪个核、怎么避免坏局部极小（GNC）。** 鲁棒代价虽抑制离群点，却把目标变*非凸*，IRLS 易陷入差的局部极小。两条现代缓解 [Barfoot, 2024]：(1) *自适应核族*——Barron（arXiv:1701.03077）证明 $L_2$/伪 Huber（Charbonnier）/Cauchy/Geman–McClure/Welsch 等可统一为单参数族 $\rho(u;\beta)$（分段定义的 Huber 本身不在族内，只由光滑的伪 Huber 近似），在估计中*自适应*地学出形状参数 $\beta$，省去手调核宽 [Barron, 2019]；(2) *逐步非凸化*（graduated non-convexity, GNC；方法源自 Blake 与 Zisserman 1987 的视觉重建 [Blake et al., 1987]，Yang 等 2020 把它与 Black–Rangarajan 对偶结合，用于鲁棒的空间感知 [Yang et al., 2020]）——先用接近二次（凸）的代价求一个好初值，再沿一个连续参数把代价*逐步*收紧到目标鲁棒核，使解平滑地从凸问题过渡到非凸问题，显著降低落入坏极小的风险。工程上 GNC 已成为位姿图/点云配准对抗高比例离群点的标配（[《SLAM与感知》第 37 章](../SLAM与感知/08_激光SLAM.md)、[《SLAM与感知》第 36 章](../SLAM与感知/07_视觉惯性里程计VIO.md) 会再用）。

## 本章小结

本章沿一条主线走完了非线性滤波的第四条、也是最后一条路线——集合，并用它收口整个非线性部：

- **起点**：粒子滤波的维度灾难（[第 8.1 节](#sec-enkf-why)）逼出一次克制的让步——只假设*更新阶段*近似线性高斯，就能用 $N\ll n$ 个成员*隐式*表示协方差（[定义 8.1](#def-ensemble-approx)），既躲维度灾难、又躲显式巨型协方差。

- **集合表示**（[第 8.2 节](#sec-enkf-ensemble)）：异常矩阵 $\mathbf{A}=\mathbf{X}\boldsymbol{\Pi}$ 让 $\bar{\mathbf{P}}=\mathbf{A}\mathbf{A}^\top$（[式 (8.4)](#eq-ensemble-cov)），全程不显式写出 $n\times n$ 协方差；观测侧异常 $\mathbf{Y}$ 免雅可比地给出互协方差与预测观测协方差。

- **EnKF 更新**（[第 8.3 节](#sec-enkf-update)）：把 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的三个矩换成集合估计，得集合增益 $\bar{\mathbf{K}}=\mathbf{A}\mathbf{Y}^\top(\mathbf{Y}\mathbf{Y}^\top+\mathbf{E}\mathbf{E}^\top)^{-1}$（[式 (8.8)](#eq-enkf-gain)）；*扰动观测*把后验散布补对、防过自信；子空间形式 [式 (8.10)](#eq-enkf-subspace) 揭示更新恒在先验集合张成的 $(N-1)$ 维子空间内，成本 $\mathcal{O}(nN^2)$。更深一层，EnKF $=$ 集合子空间 MAP（[式 (8.11)](#eq-enkf-cost)）的*一步*高斯牛顿，与 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 的 IEKF$=$GN 同源。

- **两个变体**：ESMDA（[第 8.4 节](#sec-esmda)）把一次更新按 [式 (8.12)](#eq-esmda-alpha) 拆成多步、每步重线性化，治强非线性、$N_{\mathrm{mda}}=1$ 退回 EnKF；平方根 EnKF（[第 8.5 节](#sec-sqrt-enkf)）用对称平方根 [式 (8.17)](#eq-sqrt-symmetric) 确定性地调异常、免采样噪声。

- **高维必需品**（[第 8.6 节](#sec-enkf-loc-motivation)）：低秩集合带来伪相关与“更新困在子空间”，故超高维下需局地化（提秩）与膨胀（[式 (8.18)](#eq-inflation)，防坍缩）——只点必要性，完整技巧在 [第 22 章](22_高维状态估计：局地化、膨胀与机器人大规模展望.md)。

- **四路线收口**（[第 8.7 节](#sec-four-routes)）：选型总表 [表 8.1](#tab-four-routes) 沿正态性/维度/成本/雅可比/一致性五维把四条路放在一起比；**本质收敛**——四条路都在近似 [第 1 章](01_状态估计作为概率推断.md) 的同一步条件化，差别在怎样表示并传播不确定度：前三条把后验按高斯记账、校正退回广义高斯滤波接口，粒子这条不作此限制、校正是权重重加权。

- **分水岭**（[第 8.8 节](#sec-filter-vs-opt)）：四条路线全是递归滤波，而批量优化保留整条轨迹；[表 8.3](#tab-filter-vs-opt) 给出工程抉择，并接上鲁棒化——把读者送往批量优化部。

一句话带走：**集合路线，就是“用一撮远少于状态维数的样本隐式扛起协方差、只在吸收观测时退回线性高斯”，它是超高维状态估计的专用解；而四条路线殊途同归，都在近似同一步贝叶斯条件化，只是选了不同的形状去装那个后验——下一步，我们跨过滤波与优化的分水岭，去看批量优化如何把整条轨迹一次解出。**

> [!WARNING]
> **练习**
>
> 1.  （集合协方差）给定 $N=3$ 个二维成员 $\check{\mathbf{x}}^{(1)}=(0,0)$、$\check{\mathbf{x}}^{(2)}=(2,0)$、$\check{\mathbf{x}}^{(3)}=(1,3)$，按 [式 (8.2)](#eq-centering-projection)、[式 (8.3)](#eq-anomaly-matrix) 写出异常矩阵 $\mathbf{A}$，再由 [式 (8.4)](#eq-ensemble-cov) 算集合协方差 $\bar{\mathbf{P}}$，并说明为什么 $\operatorname{rank}\bar{\mathbf{P}}\le 2$。
>
> 2.  （免雅可比）解释 EnKF 的增益 [式 (8.8)](#eq-enkf-gain) 里为何不出现观测雅可比 $\mathbf{H}$，而观测非线性 $\mathbf{h}$ 的信息藏在何处。（要点：$\mathbf{Y}=\mathbf{h}(\mathbf{X})\boldsymbol{\Pi}$ 由成员精确过 $\mathbf{h}$ 得到，替代了 $\mathbf{H}\mathbf{A}$。）
>
> 3.  （扰动观测）用一维标量证明：若所有成员用同一 $\mathbf{z}$ 更新（不加扰动），更新后集合方差会系统性小于真实后验方差 $(1-\bar K H)\check P$；给每成员配独立 $v^{(j)}\sim\mathcal{N}(0,\Sigma_v)$ 恰好补回缺口。答错回看 [第 8.3 节](#sec-enkf-update) 的方差账。
>
> 4.  （EnKF$=$UKF 之别）列出 EnKF 与 UKF 校正的相同点与唯一差别，说明为什么维度小时选 UKF、维度大到 $2n+1$ 个点都摆不起时选 EnKF。（要点：增益同形；差别在采样点随机抽 vs 无迹规则摆、点数用户定 vs 维度定死。）
>
> 5.  （ESMDA）说明 $N_{\mathrm{mda}}=1$ 时 ESMDA 为何退回单步 EnKF（用 [式 (8.12)](#eq-esmda-alpha) 反解 $\alpha^1$），并解释“把观测分多步渐进引入”为何缓解强非线性下的过冲。
>
> 6.  （EnKF$=$一步 GN）从集合子空间代价 [式 (8.11)](#eq-enkf-cost) 出发，写出其在 $\mathbf{w}^{(j)}=\mathbf{0}$ 处的高斯牛顿一步，验证它给出 [式 (8.10)](#eq-enkf-subspace) 的 $\mathbf{W}$，从而印证“EnKF $=$ 集合子空间 MAP 的一步高斯牛顿”。（可与 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 的 IEKF$=$GN 对照。）
>
> 7.  （平方根 EnKF）说明对称平方根 [式 (8.17)](#eq-sqrt-symmetric) 相比单边平方根 [式 (8.16)](#eq-sqrt-onesided) 的好处，并验证右乘正交阵 $\mathbf{Q}^\top$ 不改外积 $\mathbf{A}^a\mathbf{A}^{a\top}$。
>
> 8.  （高维必需品）用 [式 (8.10)](#eq-enkf-subspace) 解释“独立观测数远超集合大小 $N$ 时，观测信息为何会被丢弃”，据此论证为何海洋/稠密地图这类应用非局地化不可，而中维机器人融合可省。
>
> 9.  （选型）用 [表 8.1](#tab-four-routes) 为下列三个场景各选一条路线并说明理由：(a) 低维、后验强双峰的目标跟踪；(b) 有解析雅可比的中维 IMU/GNSS 融合、要高频；(c) $\mathcal{O}(10^6)$ 维的大气/海洋状态、后验近高斯。
>
> 10. （分水岭）由 [式 (8.19)](#eq-eskf-ransac)：内点率 $w=0.5$、子集 $n=2$、目标置信 $p=0.99$，估计 RANSAC 至少需多少次迭代？再讨论内点率从 $0.5$ 降到 $0.3$ 时迭代数为何激增。答案要点：$k=\ln(0.01)/\ln(1-0.25)\approx16$；$w^n$ 随 $w$ 下降使 $\ln(1-w^n)\to0^-$，$k$ 发散。
>
> 11. （选读）由 [定理 8.1](#thm-robust-iw) 出发，验证 $\boldsymbol{\Psi}_i=\boldsymbol{\Sigma}_i$ 时消去 $\mathbf{M}$ 的目标 $\tfrac12\alpha_i\ln(1+\mathbf{e}_i^\top\boldsymbol{\Sigma}_i^{-1}\mathbf{e}_i)$ 的梯度，与 [式 (8.21)](#eq-irls-weight) 的 Cauchy $\mathbf{Y}_i$ 一致。答错回看 [式 (8.21)](#eq-irls-weight) 与 [定理 8.1](#thm-robust-iw)。

[^1]: 须点破一处：$\bar{\mathbf{P}}=\mathbf{A}\mathbf{A}^\top$ 的秩至多 $N-1$、在 $n$ 维状态空间里*奇异*，故此处 $\bar{\mathbf{P}}^{-1}$ 并非通常的逆，而应理解为*集合子空间上的伪逆*（Evensen 的子空间写法）；等式 $\mathbf{A}^\top\bar{\mathbf{P}}^{-1}\mathbf{A}=\mathbf{I}$ 也只在该 $(N-1)$ 维子空间上成立。

[^2]: Evensen 原书印刷式把中间因子写作 $\mathbf{I}-\mathbf{Y}\mathbf{C}^{-1}\mathbf{Y}$；按维度，$\mathbf{Y}$ 为 $m\times N$、$\mathbf{C}$ 为 $m\times m$，欲被 $\mathbf{A}\,(n\times N)$ 与 $\mathbf{A}^\top\,(N\times n)$ 夹乘，中间因子须为 $N\times N$，故正确式应为 $\mathbf{I}_N-\mathbf{Y}^\top\mathbf{C}^{-1}\mathbf{Y}$，与 ETKF 文献一致；本书按维度正确式书写。
