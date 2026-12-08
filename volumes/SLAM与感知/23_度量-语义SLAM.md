<a id="ch-semantic"></a>
# 第 23 章　度量-语义 SLAM

> 所属卷：[《SLAM与感知》](README.md) · 学习时代的 SLAM 与空间 AI

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。它们勾勒了本章——把几何地图升维成*语义*地图——要回答的核心疑问。若已能流畅作答，可只速读本章的框架图与速查表；若卡住，正是本章要为你打通的。
>
> 1.  经典 SLAM 的路标是一个三维点 $\mathbf{y}_j\in\mathbb{R}^3$；现在我想把“路标”升级成“一把椅子、一辆车”。除了位置，这个物体路标还得带哪些量？它送入后端的因子，会不会推翻 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的因子图框架？
>
> 2.  给定一帧 RGB 图像和它的物体检测框（bounding box），如何把“地图里那个三维物体投到像平面，应该长出怎样的框”写成一条残差，再交给 Gauss–Newton 去最小化？
>
> 3.  [第 16 章](16_稠密建图.md) 的占据栅格每个体素存一个标量——占据概率的对数几率（log-odds）。如果现在每个体素不止要回答“空不空”，还要回答“它是路面、还是车、还是植被”，那个标量该升级成什么？更新公式还能保持“乘法变加法”的优雅吗？
>
> 4.  语义类别（“椅子”“桌子”）是*离散*的，物体的位姿与形状是*连续*的。把它们*一起*估计，目标函数会变成什么样的怪物？为什么说它比纯几何 SLAM“多了一维组合爆炸”？
>
> 5.  一个公寓里有上千个体素、几十个物体、几个房间、一层楼。把它们平铺成一张巨大的因子图去优化，慢得发指。若改成“体素 $\to$ 物体 $\to$ 房间 $\to$ 楼层”的*分层*结构，凭什么能算得更快？

## 本章目标

学完本章，你应当能够：

1.  **说清**度量-语义 SLAM 的统一立场——它*不*另起炉灶，而是把经典 SLAM 的两端各升一维：稀疏端把*点路标*推广为*物体路标*（带类别/位姿/尺度/形状）、稠密端把*二值占据*推广为*多类占据*，二者仍进入同一条 MAP 母方程（[《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)）；

2.  **定义**物体路标 $\boldsymbol\ell=(\sigma,\mathbf{q},\lambda,\mathbf{s}^{\mathrm{sh}})$ 并写出四种形状表示（语义关键点、二次曲面/椭球、网格、隐式 SDF）各自的物体观测因子，理解它们都是重投影/几何残差的推广；

3.  **推导**二次曲面物体因子：对偶二次曲面如何解析地投影成对偶圆锥、与检测框拟合的椭圆作差，并*用本书右扰动*对相机位姿 $\mathbf{T}$ 与物体位姿 $\mathbf{q}$ 求导；

4.  **建立**离散-连续混合 MAP（语义类别离散 $+$ 位姿/形状连续 $+$ 数据关联离散）的因子图分解，并掌握交替最小化（DC-SAM）、EM（软关联）、连续松弛三条求解策略；

5.  **推导**多类贝叶斯体素建图：把本书二值 log-odds（[式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)）推广为*多类 log-odds 向量* $\mathbf{h}_{t,i}\in\mathbb{R}^{K+1}$ $+$ softmax，写出加性贝叶斯更新与分段常数观测模型，并把多类八叉树（OctoMap 的语义推广）讲清；

6.  **讲清**网格语义与 PGMO（用嵌入形变图把回环形变化简为位姿图优化），理解它如何复用 [第 6 章](06_回环检测.md) 的 PGO；

7.  **掌握**分层度量-语义地图与 3D 场景图：分层图定义、内存复杂度三级、treewidth 界与“小树宽 $\to$ 多项式时间推断”，以及场景图与因子图的联合优化；

8.  **辨析**闭集语义的边界，理解为何开放词汇/开集（语言嵌入）要留到 [第 24 章](24_开放世界空间AI.md)，并把本章看作“闭集 $\to$ 开集”递进的前一站。

### 本章知识导航

本章是全书“几何 SLAM $\to$ 语义 SLAM”的一跃。它紧承 [第 16 章](16_稠密建图.md)：那一章把地图分成度量/拓扑/度量-语义/混合四类（[表 16.1](16_稠密建图.md#tab-dense-maptypes)），并说度量-语义 $=$ 几何 $+$“这是什么”；本章*兑现*这句承诺——如何把语义*织进*几何。我们沿“稀疏物体级 $\to$ 离散-连续求解 $\to$ 稠密语义 $\to$ 分层场景图”四级展开，恰好对应经典 SLAM 的“稀疏路标 $\to$ 后端优化 $\to$ 稠密建图 $\to$ 拓扑/混合地图”各自的语义升维。结构如下：

![示意图](assets/06_metric_semantic_slam_forest_1.svg)

**推荐路径**：[第 23.1 节](#sec-semantic-frame)（统一立场，把语义框进母方程与 log-odds）是全章的“锚”，任何读者都应先读；[第 23.2 节](#sec-semantic-object)（稀疏物体级）含本章理论最完整的二次曲面物体因子推导，是稀疏端的语义升维；[第 23.3 节](#sec-semantic-hybrid)（离散-连续混合 MAP）解释“离散类别 $+$ 连续位姿”怎么联合优化，是后端的语义升维；[第 23.4 节](#sec-semantic-dense)（稠密语义与多类 log-odds）把本书的二值占据直接推广到多类，是稠密端的语义升维；[第 23.5 节](#sec-semantic-graph)（分层与 3D 场景图）把语义组织成可高效推断的层级。带（选读）标记的隐式 SDF 物体、mesh 可微渲染因子、permanent 软关联、treewidth 证明面向研究，可选读。

### 前置知识桥接

本章把前几部的几何工具与“语义”视角缝在一起，请先确认下列前置工具已经在手：

- **MAP 母方程与因子图**（[《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)；[《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map)、[《状态估计》表 9.3](../状态估计/02_批量最小二乘、递归与因子图.md#tab-factors)）：$\arg\min_{\mathbf{x}}\sum_i\|\mathbf{e}_i(\mathbf{x}_i)\|^2_{\boldsymbol\Sigma_i^{-1}}$ 是本章一切“物体因子”“语义因子”的接驳口——物体级 SLAM 只是把因子里的*路标*从点换成物体，残差仍用同一后端。

- **重投影与 BA**（[第 5.4.3 节](05_视觉里程计.md#sec-vo-pnp-ba)、[《状态估计》第 19.8 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-ba)）：本章的物体观测残差与重投影残差同构（都是“把三维结构按位姿投到像平面、比对观测”），只是观测从*像素点*换成*检测框/分割掩膜*。

- **右扰动与流形求导**（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)、[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）：物体因子要对相机位姿 $\mathbf{T}$ 与物体位姿 $\mathbf{q}$ 求导，本章一律用右扰动 $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$、$\mathbf{q}\,\mathrm{Exp}(\delta\boldsymbol\phi)$，与全书一致。

- **二值占据与 log-odds**（[第 16.4 节](16_稠密建图.md#sec-dense-octomap)；[式 (16.32)](16_稠密建图.md#eq-dense-octo-logit)、[式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)、[式 (16.35)](16_稠密建图.md#eq-dense-octo-clamp)）：**本章稠密一节的直接前置**。多类语义建图是那条二值更新式的*逐字推广*——本章会把它升成 $K{+}1$ 维向量、用 softmax 取代 sigmoid，并复用 clamping 与八叉树剪枝。

- **回环与位姿图优化**（[第 6 章](06_回环检测.md)；[第 8.11.1 节](08_激光SLAM.md#sec-lidar-pgo)）：网格语义的 PGMO 把“回环触发的稠密形变”化简为一个 PGO；语义辅助回环与本书的词袋/ScanContext 交叉引用。

- **变量消元 $=$ 稀疏分解**（[《状态估计》第 9.3.4 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-elimination)、[《状态估计》定理 9.5](../状态估计/02_批量最小二乘、递归与因子图.md#thm-elimination)）：3D 场景图的“小树宽 $\to$ 多项式时间推断”是那条图论结论在分层语义图上的回响。

- **学习赋能 SLAM**（[第 18 章](18_学习赋能的SLAM.md)）：本章的语义前端（检测/分割网络）正是那一章“网络出观测”的实例——网络负责从像素里榨出类别与掩膜，几何后端负责把它们一致地融成地图。

### 如果跳过本章会怎样

- 你会以为“语义 SLAM”是与经典 SLAM*无关*的另一套东西，从而既看不出物体因子其实仍在解 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)，也看不出多类语义建图不过是 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds) 的多类版；

- 在 [第 24 章](24_开放世界空间AI.md)（开放世界）你会反复遇到“地图元素 $=$ 几何 $+$ 语义特征”“range-feature 观测”“分层场景图”这几样东西——它们都是本章*闭集*框架的开集推广；跳过本章，开放世界一章的每个概念都要从头解释。

> [!NOTE]
> **注**
>
> **本章记号与约定.** 本章在前几部记号上新增一层“语义层”符号，并*严格避让*全书已占用者，登记如下。 **语义类别**记 $\sigma\in\mathcal{K}:=\{0,1,\dots,K\}$（离散标签，$\sigma{=}0$ 约定为*自由/空*类，作枢轴；$K$ 为前景类别数）；类别分布写 $\mathbf{p}=[p_0,\dots,p_K]^\top$（单纯形上的概率向量）。 **物体路标**记 $\boldsymbol\ell=(\sigma,\mathbf{q},\lambda,\mathbf{s}^{\mathrm{sh}})$：类别 $\sigma$、位姿 $\mathbf{q}\in\mathrm{SE}(3)$、尺度 $\lambda\in\mathbb{R}_{>0}$、形状参数 $\mathbf{s}^{\mathrm{sh}}\in\mathbb{R}^{d}$（**上标 sh 区别于**本书已占用的尺度因子/视差 $s$，[第 16 章](16_稠密建图.md)）。**注意本章 $\mathbf{q}$ 专指物体位姿 $\in\mathrm{SE}(3)$**，与全书 [《主要符号与记号约定》](../前言与记号约定/02_主要符号与记号约定.md#ch-notation) 表中的单位四元数 $\mathbf{q}=[\,w,\mathbf{v}\,]$ 共用字母而异义；本章通篇不涉四元数（旋转一律以 $\mathrm{SO}(3)/\mathrm{SE}(3)$ 矩阵与右扰动表达），故不致歧义。**相机位姿**沿用 $\mathbf{T}\in\mathrm{SE}(3)$ 与*本书帧下标* $\mathbf{T}_{wc}$（相机系到世界系；**Handbook 原文的上下标式 $\mathbf{T}_i^w$、$\mathbf{q}^{-1}\mathbf{T}$ 一律改写为本书下标式**，见 [《主要符号与记号约定》](../前言与记号约定/02_主要符号与记号约定.md#ch-notation)）；带尺度的相似变换记 $\mathrm{Sim}(3)$。 **扰动以右扰动为主线**：$\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$、物体位姿 $\mathbf{q}\,\mathrm{Exp}(\delta\boldsymbol\phi)$（[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）。 **二次曲面**记对称阵 $\mathbf{Q}_s\in\mathbb{R}^{4\times4}$、其对偶 $\mathbf{Q}_s^{*}$；图像*圆锥*记 $\mathbf{C}\in\mathbb{R}^{3\times3}$、对偶圆锥 $\mathbf{C}^{*}$（**注意**与协方差 $\boldsymbol\Sigma$ 区分，圆锥用 $\mathbf{C}$、协方差一律 $\boldsymbol\Sigma$/信息 $\boldsymbol\Sigma^{-1}$、$\boldsymbol\Lambda$）。 **多类 log-odds** 记 $\mathbf{h}_{t,i}\in\mathbb{R}^{K+1}$（第 $i$ 个体素、$t$ 时刻；以自由类 $\sigma{=}0$ 为枢轴），softmax 记 $\boldsymbol\varsigma$（与二值的 sigmoid $\sigma(\cdot)$ 同根，但本章 $\sigma$ 已留给类别，故 softmax 用 $\boldsymbol\varsigma$）；观测模型 log-odds 增量记 $\Delta\mathbf{h}_i(\mathbf{z})$（与累积量 $\mathbf{h}_{t,i}$ 同族——它就是后者的单次增量）。**此处不用 $\boldsymbol\ell$：本章 $\boldsymbol\ell$ 已专指物体路标**（四元组 $(\sigma,\mathbf{q},\lambda,\mathbf{s}^{\mathrm{sh}})$，见上段），粗体同名会撞；二值标量 log-odds 仍记 $\ell$。 **数据关联**记 $\mathcal{D}$（观测到路标的指派），网络/检测前端沿用 [第 18 章](18_学习赋能的SLAM.md) 的 $f_\theta$。**互信息**记 $I(\cdot;\cdot)$，与 [《状态估计》第 8.2 节](../状态估计/01_状态估计作为概率推断.md#sec-est-gauss) 一致。

<a id="sec-semantic-frame"></a>
## 统一立场：把语义框进母方程与 log-odds
**地图为什么要“认得东西”。** 经典 SLAM 把环境抽象成两样东西：相机轨迹与几何地图（点、面、体素）。[《数学基础》第 1 章](../数学基础/01_初识SLAM.md) 早已点出，SLAM 的另一半使命是*支撑上层任务*——可一旦任务带上语义（“导航到办公室里那台笔记本”“房间里有人就别进会议室”），纯几何就不够了 [carlone2026handbook, 2026]。导航代价也是如此：同样一块自由空间，是马路、人行道还是植被，可通行代价天差地别 [Maturana et al., 2018]。**语义不仅服务下游，还反哺 SLAM 本身**：语义上有意义的特征（一把椅子、一辆车）比像素级角点*更独特、更视角不变*，能改善数据关联与回环 [Bowman et al., 2017; Civera et al., 2011]；语义还能帮助识别动态实体（[第 22 章](22_动态与可变形SLAM.md)），把不利于运动估计的“会动的东西”择出来 [Rosinol et al., 2021]。

**把语义织进几何的三个层次。** 怎么把语义放进地图？顺着 [第 16 章](16_稠密建图.md) 的稀疏/稠密两支，语义有三种织法 [carlone2026handbook, 2026]：

1.  **稀疏（物体级）**：给*路标*加语义——把经典的三维点路标推广成*物体*，带类别、位姿、尺度、形状。观测模型也从“低层视觉角点”升级为“高层检测”：检测框 [Nicholson et al., 2019]、分割掩膜 [He et al., 2017]、物体部件关键点 [Pavlakos et al., 2017]。

2.  **稠密（逐元素语义）**：给*稠密表示*的每个元素（点、面元、网格面、体素）贴语义——把占据从*二值*（自由/占据）推广为*多类*（语义类别）。

3.  **分层（区域级）**：给*整片自由空间*赋语义（室内的房间、室外的停车场），并把物体、区域、楼层组织成*分层*的 3D 场景图。

> [!TIP]
> **洞见：本章的统一立场——一句话**
>
> **度量-语义 SLAM 不是另起炉灶，而是把经典 SLAM 的两端各*升一维*：**稀疏端，*点路标 $\mathbf{y}_j$* 升为*物体路标 $\boldsymbol\ell=(\sigma,\mathbf{q},\lambda,\mathbf{s}^{\mathrm{sh}})$*，物体观测因子是重投影因子的推广，仍进入 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的同一后端；稠密端，*二值占据*升为*多类占据*，多类贝叶斯更新是 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds) 二值更新的推广（二值是 $K{=}1$ 的特例）。几何骨架（因子图 $+$ log-odds）原样保留，只是变量与残差里多了一个*语义维度*。本章四节正是按这条“升维”主线排列的。

**两条升维线，一张对照表。** [表 23.1](#tab-semantic-lift) 把本章四块主干内容放进同一坐标：每一块都标明它*升维自*本书的哪个经典构件、*接回*哪条母方程。这张表就是本章的地图。

<a id="tab-semantic-lift"></a>

*表 23.1：度量-语义 SLAM 的“几何 $\to$ 语义”升维：每块主干内容接回本书哪个经典构件*

| 本章主干 | 升维自（本书经典构件） | 接回的母方程/更新式 | 本章 |
|:---|:---|:---|:---|
| **物体级因子** | 点路标 $\mathbf{y}_j$（[第 5.4.3 节](05_视觉里程计.md#sec-vo-pnp-ba)） | 重投影残差 $\to$ 物体观测因子，仍是 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)/[《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map) | [第 23.2 节](#sec-semantic-object) |
| **离散-连续 MAP** | 数据关联 $+$ BA（[《状态估计》第 9.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg)） | 因子图加*离散*类别/关联变量，混合分解 | [第 23.3 节](#sec-semantic-hybrid) |
| **多类 log-odds 体素** | 二值占据（[式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)） | $\mathbf{h}\in\mathbb{R}^{K+1}$ $+$ softmax，加性更新（二值是特例） | [第 23.4 节](#sec-semantic-dense) |
| **3D 场景图** | 拓扑/混合地图（[表 16.1](16_稠密建图.md#tab-dense-maptypes)） | 分层图 $+$ treewidth；联合优化扩展 PGO | [第 23.5 节](#sec-semantic-graph) |

**语义从哪来：前端的进化。** 要建语义地图，前端就得给出比角点更丰富的信息 [carlone2026handbook, 2026]。深度学习（[第 18 章](18_学习赋能的SLAM.md)）让这成为可能：*物体检测*给出框、*语义分割*给每个像素一个类别 [Long et al., 2015]、*实例分割*把同类的不同个体分开 [He et al., 2017]、*全景分割*把背景语义与前景实例*合二为一* [Kirillov et al., 2019]；还有*语义关键点* [Pavlakos et al., 2017]（车的轮子、后视镜、车牌等中层部件）。本章把这些前端产物*当作观测*——网络负责它擅长的（从像素榨语义），几何后端负责它擅长的（用刚体约束把语义一致地融成地图）。这正是 [第 18 章](18_学习赋能的SLAM.md) “把几何留在环里”立场在语义场景下的延续。

> [!NOTE]
> **注**
>
> **本章只讲闭集语义.**本章假定语义来自一个*固定、有限*的词典（如 $100$–$1000$ 个类别：‘椅子’‘桌子’‘办公室’），称*闭集（closed-set）语义* [carlone2026handbook, 2026]。如何让地图回答*任意*概念（开放词汇、语言嵌入）——即*开集（open-set）*——留到 [第 24 章](24_开放世界空间AI.md)。这不是回避：闭集是开集的基座，本章把闭集的几何骨架（物体因子、多类 log-odds、场景图）打牢，[第 24 章](24_开放世界空间AI.md) 只需把“离散类别”换成“连续语言特征向量”、把“多类分布”换成“特征融合”，骨架一概沿用。读到本章末尾，我们会把这条“闭集 $\to$ 开集”的递进交接出去。

<a id="sec-semantic-object"></a>
## 稀疏度量-语义：物体级 SLAM
考虑一个路标即*物体*的 SLAM 问题——地图由若干*物体路标*组成，每个物体带位置、朝向、形状等*度量*属性与类别等*语义*属性。我们称之为**稀疏度量-语义 SLAM** [carlone2026handbook, 2026]。它是经典稀疏 SLAM 最自然的语义升维。

<a id="sec-semantic-object-def"></a>
### 从点路标到物体路标：母方程原封不动
**把残差先摆出来。** 回忆 [《数学基础》第 1 章](../数学基础/01_初识SLAM.md)：基于路标的 SLAM 是一个非线性最小二乘，每个路标观测在目标函数里贡献一个平方项 $r_i(\mathbf{x}_i)^2$，残差形如

<a id="eq-semantic-obj-residual"></a>

$$
r_i(\mathbf{x}_i)=\big\|\,\mathbf{z}_i-\mathbf{h}_i(\mathbf{T}_i,\boldsymbol\ell_i)\,\big\|_{\boldsymbol\Sigma_i},
  \qquad \mathbf{x}_i=(\mathbf{T}_i,\boldsymbol\ell_i), \tag{23.1}
$$

其中 $\mathbf{z}_i$ 是观测、状态 $\mathbf{x}_i$ 含相机位姿 $\mathbf{T}_i$ 与路标 $\boldsymbol\ell_i$ [carlone2026handbook, 2026]。下标 $i$ 仍指因子图里由“观测 $\mathbf{z}_i$ $+$ 状态 $\mathbf{x}_i$”（已知数据关联）诱导的那个因子，与前几章*完全一致*。在视觉 SLAM（[第 5 章](05_视觉里程计.md)）里，路标 $\boldsymbol\ell_i$ 是三维点、观测 $\mathbf{z}_i$ 是它投影到像平面的二维像素。**物体级 SLAM 唯一改的，是把 $\boldsymbol\ell_i$ 从点推广成物体、把 $\mathbf{z}_i$ 从像素推广成物体检测、把 $\mathbf{h}_i$ 从点投影推广成物体投影**——母方程 [式 (23.1)](#eq-semantic-obj-residual) 与 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 一字不差。

> [!TIP]
> **洞见：一句话看穿物体级 SLAM**
>
> [式 (23.1)](#eq-semantic-obj-residual) 与 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)、[《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map) 的 [《状态估计》式 (9.21)](../状态估计/02_批量最小二乘、递归与因子图.md#eq-fg-ls) *同形*。所以物体级 SLAM *没有*新后端：它就是 [《状态估计》表 9.3](../状态估计/02_批量最小二乘、递归与因子图.md#tab-factors) 那张“因子清单”里多了一类**物体观测因子**——连接相机位姿与物体路标，残差是“物体按位姿投到像平面 $\textbf{vs}$ 检测到的物体”。你在 GTSAM/g2o 里搭好的因子图，照样能解。读本节四种形状表示时，每遇到一种，先问一句：*它的 $\mathbf{z}_i$ 是什么（框/掩膜/关键点/距离）？$\mathbf{h}_i$ 怎么把物体投成 $\mathbf{z}_i$ 的同类量？*

<a id="def-semantic-object"></a>

> [!TIP]
> **定义 23.1：物体路标**
>
> 一个*物体路标*是一个四元组 $\boldsymbol\ell=(\sigma,\mathbf{q},\lambda,\mathbf{s}^{\mathrm{sh}})$，含*语义类别* $\sigma\in\mathcal{K}$（如“车”“椅子”“桌子”）、*位姿* $\mathbf{q}\in\mathrm{SE}(3)$、*尺度* $\lambda\in\mathbb{R}_{>0}$、*形状* $\mathbf{s}^{\mathrm{sh}}\in\mathbb{R}^d$ [carlone2026handbook, 2026]。位姿 $\mathbf{q}$ 给出物体坐标系相对世界系的位置与朝向；尺度 $\lambda$ 之所以单列，是为容纳“同类同形但大小不同”的个体（真车 vs 玩具车）。形状 $\mathbf{s}^{\mathrm{sh}}$ 可用*显式*模型（点、椭球、网格）或*隐式*模型（占据函数、SDF 场）表示——这与 [第 16 章](16_稠密建图.md) 稠密曲面建模的“显式/隐式”二分（[表 16.2](16_稠密建图.md#tab-dense-quadrant)）*完全同源*，只是这里描述*单个物体*而非整个场景。

> [!NOTE]
> **注**
>
> **物体路标含 $\mathrm{SE}(3)$ 位姿——比点路标“多了三个旋转自由度”.**点路标只有三维位置；物体路标多了朝向 $\mathbf{R}\in\mathrm{SO}(3)$（藏在 $\mathbf{q}$ 里）。这意味着物体因子要对 $\mathbf{q}$ 求导——本章一律用*右扰动* $\mathbf{q}\,\mathrm{Exp}(\delta\boldsymbol\phi)$，雅可比按 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的右雅可比组织，与相机位姿 $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$ 同一套约定。带尺度时则在相似群 $\mathrm{Sim}(3)$ 上做（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 已给 $\mathrm{Sim}(3)$ 的右雅可比闭式），这是本章与全书扰动约定对齐的关键一笔。

<a id="sec-semantic-object-shape"></a>
### 四种形状表示与各自的物体因子
物体的“形状”怎么参数化，决定了观测因子 $\mathbf{h}_i$ 长什么样。我们按“从离散点到连续隐式”的顺序给出四种 [carlone2026handbook, 2026]。

**(一) 语义关键点：物体即一簇带名字的点。** 最朴素的形状模型，是把物体表示成一簇稀疏三维点 $\{\mathbf{s}^{\mathrm{sh}}_j\}_j$，称*语义关键点*——它们对应物体的显著部件（车的轮子、后视镜、车牌）。但若只当成无结构点云，后端无从把三维点关联到二维观测。于是用一个*可变形（主动）形状模型* [Cootes et al., 1995]把每个关键点参数化：

<a id="eq-semantic-keypoint-shape"></a>

$$
\mathbf{s}^{\mathrm{sh}}_j=\mathbf{b}_{j,0}+\sum_k c_k\,\mathbf{b}_{j,k}, \tag{23.2}
$$

其中 $\mathbf{b}_{j,0}$ 是*类别平均*形状的第 $j$ 个关键点，$\mathbf{b}_{j,k}$ 是由 PCA 得到的若干*形变模态*，$c_k\in\mathbb{R}$ 是形变系数 [Pavlakos et al., 2017]。系数取值**可正可负**：PCA 模态是去均值后协方差矩阵的特征向量，它描述的是“相对类别平均形状的偏离方向”，同一个模态朝正方向走得到轿跑那样的低矮车身、朝负方向走得到 SUV 那样的高车身，把 $c_k$ 限死为非负会砍掉一半形状空间、并把平均形状推到取值范围的边界上。若确实希望限制形状不要偏离得太离谱，正确的做法是加一项与主成分方差匹配的二次正则 $\sum_k c_k^2/\varsigma_k^2$（$\varsigma_k^2$ 为第 $k$ 个主成分的方差），而不是限制符号。例如“车”的平均形状由 $\mathbf{b}_{j,0}$ 给出，要容纳不同车型就沿主模态 $\mathbf{b}_{j,k}$ 形变。[式 (23.2)](#eq-semantic-keypoint-shape) 的作用正在于此：直接优化 $\{\mathbf{s}^{\mathrm{sh}}_j\}$ 会得到*不像车的点堆*，而优化形变系数 $c_k$ 则*强制*关键点描出*合理*的物体形状（形状先验）。每个三维关键点 $\mathbf{s}^{\mathrm{sh}}_j$ 投到像平面得*二维语义关键点* $\mathbf{z}_j$（卷积网络出的热力图峰值 [Pavlakos et al., 2017]）。残差就是透视投影下的重投影误差：

<a id="eq-semantic-keypoint-residual"></a>

$$
r_i(\mathbf{x}_i)^2=\sum_j\big\|\,\mathbf{z}_{i,j}-\boldsymbol\pi\!\big(\mathbf{T}_{ci}\,\mathbf{q}_i,\ \lambda_i\,\mathbf{s}^{\mathrm{sh}}_{i,j}\big)\,\big\|_{\boldsymbol\Sigma_i}^2, \tag{23.3}
$$

其中 $\boldsymbol\pi(\mathbf{T},\mathbf{s})$ 是把三维点 $\mathbf{s}$ 按位姿 $\mathbf{T}$ 投到像平面的透视投影（[第 1 章](01_相机模型.md)），$\mathbf{T}_{ci}\,\mathbf{q}_i$ 是“先把物体系点经物体位姿 $\mathbf{q}_i$ 抬到世界系、再用相机位姿的逆 $\mathbf{T}_{ci}=\mathbf{T}_{wc_i}^{-1}$ 变到相机系”的复合变换（本书下标式，对应 Handbook 原文的 $\mathbf{q}_i^{-1}\mathbf{T}_i$），关键点先按尺度 $\lambda_i$ 缩放。**这就是 [第 5.4.3 节](05_视觉里程计.md#sec-vo-pnp-ba) 的重投影 BA——只不过点带了语义标签、并受 [式 (23.2)](#eq-semantic-keypoint-shape) 的形状先验约束。**

**(二) 二次曲面/椭球：可解析投影的物体因子。** 更紧凑的显式模型，是把物体形状建成一个*椭球* [Nicholson et al., 2019; Rubino et al., 2018]。它的好处在于：*椭球到像平面的投影可以解析地求出，并能直接与检测框比较*——这使它成为本章**最适合作样板的物体因子推导**。详见 [第 23.2.3 节](#sec-semantic-object-quadric)。

**(三) 网格：可微渲染的物体因子（选读）。** 更具表达力的是*三角网格*，顶点 $\mathcal{V}=\{\mathbf{s}^{\mathrm{sh}}_j\}$、面 $\mathcal{F}$。要把它接进后端，需用*可微渲染* [Kato et al., 2018; Liu et al., 2019]把网格投影并光栅化到像平面，与*分割掩膜* $\mathbf{z}_i$ 比对。一种常用残差取掩膜与渲染投影的*交并比（IoU）的倒数*：

<a id="eq-semantic-mesh-residual"></a>

$$
r_i(\mathbf{x}_i)=\frac{\boldsymbol\rho\big(\{\boldsymbol\pi(\mathbf{T}_{ci}\mathbf{q}_i,\lambda_i\mathbf{s}^{\mathrm{sh}}_{i,j})\}_j,\,\mathcal{F}\big)\cup\mathbf{z}_i}{\boldsymbol\rho\big(\{\boldsymbol\pi(\mathbf{T}_{ci}\mathbf{q}_i,\lambda_i\mathbf{s}^{\mathrm{sh}}_{i,j})\}_j,\,\mathcal{F}\big)\cap\mathbf{z}_i}, \tag{23.4}
$$

其中 $\boldsymbol\rho(\mathcal{V},\mathcal{F})$ 是*可微光栅化*函数 [Loper et al., 2014]；也可用 $\ell_2$ 损失或二值交叉熵 [Wang et al., 2020]。

这里“可微”是要专门做出来的，不是自动成立的。标准光栅化每像素只画最前面的面、输出一张非零即一的掩膜，顶点挪动一点点，掩膜要么不变、要么某个像素整格翻转——它是分段常值函数，梯度几乎处处为零、边界处不存在，IoU 随之呈阶梯状，没法回传梯度。可微渲染器正是为解决这一点而设计：把硬性的“最前面的面胜出”换成按深度的*软加权*混合、把像素是否被三角形覆盖换成随距离连续衰减的*软覆盖概率*（Soft Rasterizer [Liu et al., 2019] 即此路），或者只在可见性不变的前提下对边界做局部近似（OpenDR [Loper et al., 2014]）。软化之后掩膜取值连续，IoU 才成为可微函数。所以实现时不能把普通渲染管线的输出直接接进 [式 (23.4)](#eq-semantic-mesh-residual)——那样优化器会看到一个梯度恒为零的目标，报告“已收敛”而实际一步没动。顶点同样可直接优化或经形变系数（[式 (23.2)](#eq-semantic-keypoint-shape)）间接优化。这里的可微渲染与 [第 16 章](16_稠密建图.md) 末尾“可微渲染地图（NeRF/3DGS）”是*同一类思想*（让像素级误差的梯度回流去更新三维参数），只是这里渲染的是*单个物体的掩膜*而非整个场景的颜色。

**(四) 隐式 SDF：神经解码器即形状先验（选读）。** 最后是*隐式*形状：用一个*空间标量函数*的某个水平集表示物体表面（[第 16 章](16_稠密建图.md) 的隐式曲面同理）。常用占据函数 [Mescheder et al., 2019]、SDF [Park et al., 2019]、NeRF [Mildenhall et al., 2020]。以 SDF 为例：物体形状是一个集合 $\mathcal{S}\subset\mathbb{R}^3$，其 SDF $d_{\mathcal{S}}(\mathbf{x})$ 给出查询点 $\mathbf{x}$ 到表面 $\partial\mathcal{S}$ 的*带符号*距离（内负外正、表面为零，与 [第 16.5 节](16_稠密建图.md#sec-dense-tsdf) 的 TSDF 同义）。用一个神经网络解码器 $d_\theta(\mathbf{x},\mathbf{s}^{\mathrm{sh}})$ 逼近它——给定查询点 $\mathbf{x}$ 与*形状码* $\mathbf{s}^{\mathrm{sh}}$，输出符号距离；变动 $\mathbf{s}^{\mathrm{sh}}$ 即可在同一解码器下表示同类物体的不同形状 [Park et al., 2019; Wang et al., 2021]。给定深度/激光测量 $\{\mathbf{y}_{i,j},z_{i,j}\}_j$（$\mathbf{y}$ 为近表面点、$z$ 为到表面的距离），残差比对 SDF 预测与实测：

<a id="eq-semantic-sdf-residual"></a>

$$
r_i(\mathbf{x}_i)^2=\sum_j\Big|\,z_{i,j}-d_\theta\big(\lambda_i^{-1}\,\mathbf{q}_i^{-1}\,\mathbf{T}_{wc_i}\,\mathbf{y}_{i,j},\ \mathbf{s}^{\mathrm{sh}}_i\big)\Big|_{\sigma_i}^2, \tag{23.5}
$$

其中 $\lambda_i^{-1}\mathbf{q}_i^{-1}\mathbf{T}_{wc_i}\mathbf{y}_{i,j}$ 把测量点先从相机系变到世界系、再变到物体系、最后按 $\lambda_i^{-1}$ 缩放，得物体规范系下的查询点 [Ortiz et al., 2022]。

尺度这一步要在残差两端都做，否则量纲对不上。解码器 $d_\theta$ 是在*规范尺度*的物体上训练的，它输出的距离也以规范尺度计量；而 $z_{i,j}$ 是真实世界里量到的*物理*距离（单位米）。查询点按 $\lambda_i^{-1}$ 缩小后送进解码器，出来的值必须再乘回 $\lambda_i$ 才能与 $z_{i,j}$ 相减：

<a id="eq-semantic-sdf-residual-scaled"></a>

$$
r_i(\mathbf{x}_i)^2=\sum_j\Big|\,z_{i,j}-\lambda_i\,d_\theta\big(\lambda_i^{-1}\,\mathbf{q}_i^{-1}\,\mathbf{T}_{wc_i}\,\mathbf{y}_{i,j},\ \mathbf{s}^{\mathrm{sh}}_i\big)\Big|_{\sigma_i}^2 . \tag{23.6}
$$

漏掉这个 $\lambda_i$ 的后果不是残差略偏，而是残差里混进了一个与真实误差无关的项：物体尺度 $\lambda_i=3$ 时，一个本该为零的观测会给出 $|z-d_\theta|=|3d_\theta-d_\theta|=2d_\theta$ 的假残差，优化器会通过扭曲位姿和形状去消它。等价的写法是把测量也除以 $\lambda_i$、两端都在规范尺度下比较，但不能一端缩、另一端不缩。*训练*时（离线）假定位姿/尺度已知、对 $\theta$ 与形状码优化；*测试*时（在线）解码器 $\theta$ 冻结，对状态 $\mathbf{x}_i=(\mathbf{T}_{wc_i},\mathbf{q}_i,\lambda_i,\mathbf{s}^{\mathrm{sh}}_i)$ 优化——即同时估出相机位姿与物体位姿/尺度/形状。常另加 Eikonal 正则（约束 $\|\nabla d_\theta\|{=}1$）等 [Gropp et al., 2020]。

<a id="tab-semantic-shape"></a>

*表 23.2：物体形状的四种表示与各自的物体观测因子（残差 $r_i$）*

| 形状表示 | 显/隐式 | 观测 $\mathbf{z}_i$ | 投影 $\mathbf{h}_i$ | 升维自 |
|:---|:---|:---|:---|:---|
| 语义关键点 | 显式·点 | 2D 关键点 | 透视投影（[式 (23.3)](#eq-semantic-keypoint-residual)） | 点重投影 BA |
| 二次曲面/椭球 | 显式·面 | 检测框 | 对偶圆锥（[式 (23.11)](#eq-semantic-quadric-residual)） | 重投影（解析） |
| 网格 | 显式·面 | 分割掩膜 | 可微渲染（[式 (23.4)](#eq-semantic-mesh-residual)） | 可微渲染地图 |
| 隐式 SDF | 隐式 | 距离测量 | 神经解码器（[式 (23.5)](#eq-semantic-sdf-residual)） | TSDF/隐式曲面 |

<a id="sec-semantic-object-quadric"></a>
### 样板推导：二次曲面物体因子（右扰动）
椭球物体因子数学最完整，值得逐步推导，作为“语义因子”的样板。我们沿“椭球 $\to$ 对偶二次曲面 $\to$ 解析投影成对偶圆锥 $\to$ 与检测框比较 $\to$ 向量化 $\to$ 右扰动求导”一条链推到底。

**椭球与其对偶二次曲面。** 半轴长 $\mathbf{s}^{\mathrm{sh}}=[s_1,s_2,s_3]^\top$ 的椭球 $\mathcal{E}_{\mathbf{s}}\subset\mathbb{R}^3$ 定义为 $\{\mathbf{x}:\mathbf{x}^\top\operatorname{diag}(\mathbf{s}^{\mathrm{sh}})^{-2}\mathbf{x}\le1\}$。在齐次坐标下，它由一个对称阵 $\mathbf{Q}_s\in\mathbb{R}^{4\times4}$ 刻画：

<a id="eq-semantic-quadric-Qs"></a>

$$
\mathcal{E}_{\mathbf{s}}=\left\{\mathbf{x}\in\mathbb{R}^3:\begin{bmatrix}\mathbf{x}\\1\end{bmatrix}^\top
  \underbrace{\begin{bmatrix}\operatorname{diag}(\mathbf{s}^{\mathrm{sh}})^{-2}&\mathbf{0}\\\mathbf{0}^\top&-1\end{bmatrix}}_{\mathbf{Q}_s}
  \begin{bmatrix}\mathbf{x}\\1\end{bmatrix}\le0\right\}. \tag{23.7}
$$

*椭球到圆锥的投影没有简洁的显式形式，但它的**对偶**（切平面集合）有* [Rubino et al., 2018]。$\mathbf{Q}_s$ 的对偶 $\mathbf{Q}_s^{*}$ 是其伴随矩阵 $\operatorname{adj}(\mathbf{Q}_s)$；对椭球 $\mathbf{Q}_s$ 可逆，故（在“对偶定义对尺度不变”意义下）$\mathbf{Q}_s^{*}\propto\mathbf{Q}_s^{-1}$。对偶二次曲面是*所有与椭球相切的超平面*的集合。

**把物体二次曲面摆到世界系。** 带位姿 $\mathbf{q}$、尺度 $\lambda$ 的物体二次曲面，从物体规范系缩放并变换到世界系：

<a id="eq-semantic-quadric-Ql"></a>

$$
\mathbf{Q}_\ell^{*}\propto\mathbf{q}\,\mathbf{S}_\lambda\,\mathbf{Q}_s^{*}\,\mathbf{S}_\lambda^\top\,\mathbf{q}^\top,
  \qquad \mathbf{S}_\lambda=\begin{bmatrix}\lambda\mathbf{I}_3&\mathbf{0}\\\mathbf{0}^\top&1\end{bmatrix}, \tag{23.8}
$$

其中 $\mathbf{q}$ 在此用其 $4\times4$ 齐次矩阵表示 [Rubino et al., 2018]。

**对偶二次曲面解析投影成对偶圆锥。** 设相机位姿 $\mathbf{T}\in\mathrm{SE}(3)$（世界系到相机系记 $\mathbf{T}_{cw}=\mathbf{T}^{-1}$）。对偶二次曲面 $\mathbf{Q}_\ell^{*}$ 投影到像平面，得一个*对偶圆锥* $\mathbf{C}^{*}_{\mathbf{x}}\in\mathbb{R}^{3\times3}$：

<a id="eq-semantic-quadric-proj"></a>

$$
\mathbf{C}^{*}_{\mathbf{x}}\propto\tfrac{1}{\beta}\,\mathbf{P}\,\mathbf{T}^{-1}\,\mathbf{Q}_\ell^{*}\,\mathbf{T}^{-\top}\,\mathbf{P}^\top,
  \qquad \mathbf{P}=[\,\mathbf{I}_3\ \ \mathbf{0}\,]\in\mathbb{R}^{3\times4}, \tag{23.9}
$$

$\mathbf{P}$ 丢掉齐次最后一维、$\beta$ 吸收深度尺度；下标 $\mathbf{x}=(\mathbf{T},\boldsymbol\ell)$ 强调它由相机位姿与物体一起决定 [Rubino et al., 2018]。**椭球表示的价值正在于这条解析投影**——它把“三维物体投到像平面”一步算到底，无须采样、无须渲染。

**与检测框拟合的椭圆作差。** 物体检测框 $\mathbf{z}=[u,v,w,h]^\top$（左下角归一化坐标 $+$ 宽高）。框内*内切轴对齐椭圆*对应的对偶圆锥为

<a id="eq-semantic-quadric-Cz"></a>

$$
\mathbf{C}^{*}_{\mathbf{z}}\propto
  \begin{bmatrix}1&0&c_u\\0&1&c_v\\0&0&1\end{bmatrix}
  \begin{bmatrix}(w/2)^2&0&0\\0&(h/2)^2&0\\0&0&-1\end{bmatrix}
  \begin{bmatrix}1&0&c_u\\0&1&c_v\\0&0&1\end{bmatrix}^\top, \tag{23.10}
$$

框中心 $(c_u,c_v)=(u{+}w/2,\,v{+}h/2)$。物体因子的残差，就是“物体投出的圆锥 $\mathbf{C}^{*}_{\mathbf{x}}$”与“检测框拟出的圆锥 $\mathbf{C}^{*}_{\mathbf{z}}$”之差：

<a id="eq-semantic-quadric-residual"></a>

$$
r_i(\mathbf{x}_i)=\big\|\,\mathcal{N}(\mathbf{C}^{*}_{\mathbf{z}_i})-\mathcal{N}(\mathbf{C}^{*}_{\mathbf{x}_i})\,\big\|_{\boldsymbol\Sigma_i}. \tag{23.11}
$$

两个圆锥矩阵不能直接相减，必须先各自**归一化**，这就是 $\mathcal{N}(\cdot)$ 的作用。原因在 [式 (23.9)](#eq-semantic-quadric-proj) 那个 $\propto$ 上：对偶圆锥只定义到一个非零比例常数，$\mathbf{C}^{*}$ 与 $3\mathbf{C}^{*}$ 描述的是*同一条*圆锥曲线，而 [式 (23.9)](#eq-semantic-quadric-proj) 里的 $\beta$ 恰恰是未知的深度尺度。两个都只定到比例的量作差，差值没有几何意义：同一个圆锥的两种代表元 $\mathbf{C}^{*}$ 与 $3\mathbf{C}^{*}$ 直接相减会给出一个明显非零的“残差”（取 $\mathbf{C}^{*}=\operatorname{diag}(1,2,-4)$ 算，Frobenius 范数是 $9.165$），而真实误差是零；先按 $(3,3)$ 元归一化，两者的差就精确为零。归一化的常用取法是把 $\mathbf{C}^{*}$ 的某个固定元素定为 $1$（对偶圆锥的 $(3,3)$ 元在物体位于相机前方时非零，是自然的枢轴），或者把整个矩阵除以其 Frobenius 范数并统一符号。任选一种，只要*两侧用同一种*，同一圆锥的不同代表元就都被映到同一点，上面那个例子的残差随之归零。下面的半向量化写法里，$1/\beta_i$ 就承担这个归一化职责——$\beta_i$ 不是一个可以随手略去的常数，它必须由归一化条件定出来。

> [!NOTE]
> **推导：避免矩阵范数：半向量化把因子写成标准最小二乘**
>
> [式 (23.11)](#eq-semantic-quadric-residual) 里是*矩阵*范数，不便接进按向量残差组织的后端。利用对偶圆锥是*对称*阵，用*半向量化* $\operatorname{vech}(\cdot)$（只取上三角的 $6$ 个独立元）把它压成向量。令 $\mathbf{b}_i=\operatorname{vech}(\mathbf{C}^{*}_{\mathbf{z}_i})$、$\mathbf{v}(\mathbf{T}_i,\boldsymbol\ell_i)=\operatorname{vech}(\mathbf{T}_i^{-1}\mathbf{Q}_{\ell_i}^{*}\mathbf{T}_i^{-\top})$。再引入两个常数选择阵：$\mathbf{D}\in\mathbb{R}^{6\times9}$（$\operatorname{vech}(\mathbf{Q})=\mathbf{D}\operatorname{vec}(\mathbf{Q})$）、$\mathbf{E}\in\mathbb{R}^{16\times10}$（$\operatorname{vec}(\mathbf{Q})=\mathbf{E}\operatorname{vech}(\mathbf{Q})$），令 $\mathbf{A}=\mathbf{D}(\mathbf{P}\otimes\mathbf{P})\mathbf{E}$（$\otimes$ 为 Kronecker 积）。利用 $\operatorname{vec}(\mathbf{P}\mathbf{X}\mathbf{P}^\top)=(\mathbf{P}\otimes\mathbf{P})\operatorname{vec}(\mathbf{X})$，[式 (23.11)](#eq-semantic-quadric-residual) 化为标准的向量加权最小二乘
>
>
> $$
> r_i(\mathbf{x}_i)=\Big\|\,\mathbf{b}_i-\tfrac{1}{\beta_i}\mathbf{A}\,\mathbf{v}(\mathbf{T}_i,\boldsymbol\ell_i)\,\Big\|_{\boldsymbol\Sigma_i}.
> $$
>
>
> 于是它就成了 [式 (23.1)](#eq-semantic-obj-residual) 那种残差，可直接送进 [《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map) 的因子图 [Nicholson et al., 2019; Rubino et al., 2018]。

> [!NOTE]
> **推导：物体因子对相机位姿与物体位姿的右扰动雅可比**
>
> 后端要 $r_i$ 对 $\mathbf{T}_i$、$\mathbf{q}_i$ 的雅可比。本节沿本书*主线*的*右扰动*（[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）：令 $\mathbf{T}_i\leftarrow\mathbf{T}_i\,\mathrm{Exp}(\delta\boldsymbol\xi)$、$\mathbf{q}_i\leftarrow\mathbf{q}_i\,\mathrm{Exp}(\delta\boldsymbol\phi)$，对残差关于 $\delta\boldsymbol\xi,\delta\boldsymbol\phi$ 在零点取一阶项（书中另有沿源文献范式、明确声明为*左*扰动的节，那里雅可比、更新乘法侧与协方差*一律在左*，同样自洽；**要点是三者同侧，不是统一到哪一侧**）。链式法则分三段：
>
> 1.  *投影段*：$r_i$ 经 $\mathbf{v}=\operatorname{vech}(\mathbf{T}_i^{-1}\mathbf{Q}_{\ell_i}^{*}\mathbf{T}_i^{-\top})$ 依赖位姿，$\partial r_i/\partial\mathbf{v}=-\tfrac1{\beta_i}\mathbf{A}$（白化后再左乘 $\boldsymbol\Sigma_i^{-1/2}$）；
>
> 2.  *位姿段（相机）*：注意 $\mathbf{T}_i^{-1}\!\big(\mathbf{T}_i\mathrm{Exp}(\delta\boldsymbol\xi)\big)=\mathrm{Exp}(\delta\boldsymbol\xi)$，故扰动经伴随作用在 $\mathbf{Q}_\ell^{*}$ 两侧：$\delta\big(\mathbf{T}^{-1}\mathbf{Q}_\ell^{*}\mathbf{T}^{-\top}\big)=-(\delta\boldsymbol\xi)^\wedge\big(\mathbf{T}^{-1}\mathbf{Q}_\ell^{*}\mathbf{T}^{-\top}\big)-\big(\mathbf{T}^{-1}\mathbf{Q}_\ell^{*}\mathbf{T}^{-\top}\big)(\delta\boldsymbol\xi)^{\wedge\top}$，再 $\operatorname{vech}$ 取线性项即得 $\partial\mathbf{v}/\partial\delta\boldsymbol\xi$；
>
> 3.  *位姿段（物体）*：对 [式 (23.8)](#eq-semantic-quadric-Ql)（$\mathbf{Q}_\ell^{*}\propto\mathbf{q}\,\mathbf{M}\,\mathbf{q}^\top$，其中 $\mathbf{M}=\mathbf{S}_\lambda\mathbf{Q}_s^{*}\mathbf{S}_\lambda^\top$ 与 $\mathbf{q}$ 无关）用 $\mathbf{q}\leftarrow\mathbf{q}\,\mathrm{Exp}(\delta\boldsymbol\phi)$ 展开。物体位姿 $\mathbf{q}$ 居于*两侧外层*，故右扰动的生成元须被 $\mathbf{q}$ *共轭*（即经伴随 $\mathrm{Ad}_{\mathbf{q}}$ 搬运）：
>
>
> $$
> \delta\mathbf{Q}_\ell^{*}=\big(\mathbf{q}(\delta\boldsymbol\phi)^\wedge\mathbf{q}^{-1}\big)\mathbf{Q}_\ell^{*}+\mathbf{Q}_\ell^{*}\big(\mathbf{q}(\delta\boldsymbol\phi)^\wedge\mathbf{q}^{-1}\big)^{\!\top},
> $$
>
>
>     再 $\operatorname{vech}$ 取线性项得 $\partial\mathbf{v}/\partial\delta\boldsymbol\phi$。**切勿**漏掉这层共轭而写成 $(\delta\boldsymbol\phi)^\wedge\mathbf{Q}_\ell^{*}+\mathbf{Q}_\ell^{*}(\delta\boldsymbol\phi)^{\wedge\top}$——那其实是*左*扰动 $\mathbf{q}\leftarrow\mathrm{Exp}(\delta\boldsymbol\phi)\,\mathbf{q}$ 的结果（数值上与真扰动差一个量级）。相机侧（上一条）之所以无此共轭，正因 $\mathbf{T}^{-1}\!\big(\mathbf{T}\mathrm{Exp}(\delta\boldsymbol\xi)\big)=\mathrm{Exp}(\delta\boldsymbol\xi)$ 把扰动留在了*内层*；物体侧位姿在外层，扰动须经 $\mathrm{Ad}_{\mathbf{q}}$ 共轭穿出——这正是"统一右扰动"在物体因子上的精确落实。
>
> 三段相乘即雅可比 $\mathbf{J}_{\boldsymbol\xi}=\partial r_i/\partial\delta\boldsymbol\xi$、$\mathbf{J}_{\boldsymbol\phi}=\partial r_i/\partial\delta\boldsymbol\phi$。**关键是两处扰动都*右乘***——这正是本书相对 Handbook 原文（未固定左/右扰动）所做的统一，确保物体因子与全书其他因子（重投影、IMU、激光）的雅可比同侧、可拼进同一个 $\mathbf{H}^\top\boldsymbol\Sigma^{-1}\mathbf{H}$。

> [!CAUTION]
> **陷阱：椭球因子的“两病”：尺度退化与朝向不可观**
>
> 椭球物体因子优雅，却有两个易踩的坑。**其一，单帧检测框定不出深度尺度。**一个框与无穷多个“大而远 / 小而近”的椭球一致（与单目尺度不确定性 [《数学基础》定理 1.2](../数学基础/01_初识SLAM.md#thm-intro-scale) 同源）——*必须多视约束*才能定出 $\mathbf{q},\lambda$，正如点路标三角化要基线。**其二，轴对称物体的朝向不可观。**一个旋转对称的椭球（如近似圆柱的瓶子）绕对称轴转动不改变任何检测框，$\mathbf{q}$ 的对应旋转自由度*不可观*——后端会在该方向自由漂移。对策是固定（gauge）该自由度，或退而只估位置与尺度。这两病都是“几何 SLAM 可观测性”在物体级的回响，不是语义带来的新麻烦。

<a id="ex-semantic-objgraph"></a>

> [!TIP]
> **例 23.1：一个最小物体级 SLAM 因子图**
>
> 设相机三帧 $\mathbf{T}_{w1},\mathbf{T}_{w2},\mathbf{T}_{w3}$、两个物体路标 $\boldsymbol\ell_1$（椅子）、$\boldsymbol\ell_2$（桌子）。因子图（[图 23.1](#fig-semantic-objgraph)）含：相邻帧间*里程计因子*（来自 VO/IMU，[《状态估计》表 9.3](../状态估计/02_批量最小二乘、递归与因子图.md#tab-factors)）、每次看到物体生一个*物体观测因子*（[式 (23.11)](#eq-semantic-quadric-residual)，连接该帧位姿与该物体）、可选的*物体类别先验*（“这更像椅子”）。把所有因子拢进 [《状态估计》式 (9.21)](../状态估计/02_批量最小二乘、递归与因子图.md#eq-fg-ls) 一起优化，即*同时*估出轨迹与物体地图。与 [《状态估计》图 9.1](../状态估计/02_批量最小二乘、递归与因子图.md#fig-factor-graph) 的纯几何因子图*结构同型*——只是路标圆圈里装的是物体、连边的因子是物体投影。

<a id="fig-semantic-objgraph"></a>

![图 23.1](assets/fig_semantic_objgraph.svg)

*图 23.1：物体级 SLAM 因子图。圆为变量（相机位姿 $\mathbf{T}_{wi}$、物体路标 $\boldsymbol\ell_j$），蓝方块为里程计/物体观测因子，主色小方块为物体*类别先验*。与 [《状态估计》图 9.1](../状态估计/02_批量最小二乘、递归与因子图.md#fig-factor-graph) 的几何因子图同型——升维只在“路标变物体、观测因子变物体投影（[式 (23.11)](#eq-semantic-quadric-residual)）”。物体类别 $\sigma$ 是*离散*变量，引出 [第 23.3 节](#sec-semantic-hybrid) 的离散-连续混合 MAP。*

<a id="sec-semantic-hybrid"></a>
## 离散-连续混合 MAP 与求解
物体级 SLAM 带来一个新东西：它把*离散*信息（语义类别）与*连续*信息（位姿、尺度、形状）耦在了一起 [carlone2026handbook, 2026]。本节把这种耦合形式化为*离散-连续混合 MAP*，并给出三条求解策略——它们都建在 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的因子图/优化之上。

<a id="sec-semantic-hybrid-why"></a>
### 为什么离散变量让问题“多了一维”
**两类离散变量。** 离散变量从两处进入物体级 SLAM [carlone2026handbook, 2026]：*其一，语义类别* $\sigma$ 本身离散，且类别能反哺形状（知道是“椅子”就约束了形状先验，反之亦然 [Wang et al., 2021]），有时物体还带离散对称 [Teng et al., 2021]、或前端给出*多个*位姿假设要一并跟踪 [Hsiao et al., 2019]；*其二*，与纯几何 SLAM 一样，**数据关联** $\mathcal{D}$（[第 6 章](06_回环检测.md)）——“这次检测对应哪个物体”——本身就是离散的，而且物体级里它与类别天然耦合：知道物体类别能在杂乱中把它认出来。

**联合 MAP 与组合爆炸。** 把“同时估计相机轨迹、物体（几何 $+$ 离散类别）、数据关联”写成 MAP 推断（[《数学基础》第 1 章](../数学基础/01_初识SLAM.md)）：

<a id="eq-semantic-hybrid-map"></a>

$$
\hat{X},\hat{L},\hat{\mathcal{D}}=\arg\max_{X,L,\mathcal{D}}\,p(X,L,\mathcal{D}\mid Z), \tag{23.12}
$$

$Z$ 是全部观测（含语义）、$X$ 相机位姿集、$L$ 物体路标集（几何 $+$ 离散类别）、$\mathcal{D}$ 观测到路标的关联集 [carlone2026handbook, 2026]。**关键洞见**：物体的离散类别可与“本就离散”的数据关联*合二为一*——知道类别帮助消歧关联。但代价是：[式 (23.12)](#eq-semantic-hybrid-map) 在纯几何 SLAM 的非凸、高维之外，*又多了组合优化*——离散状态空间随离散变量数*指数*增长。

> [!TIP]
> **洞见：“多了一维组合爆炸”，但骨架没变**
>
> 纯几何 SLAM 是*连续*非凸优化（[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)）；物体级 SLAM 在其上叠了一层*离散*搜索。直觉是：*若离散变量已知*（知道每个物体的类别与关联），剩下的就是一个普通的连续 BA——“易”；*若连续变量已知*（位姿/形状定死），剩下的是一个离散因子图，可用最大乘积变量消元求全局最优——但仍可能要遍历指数多个离散态。难就难在两者*耦合*。好消息是：这层离散是*加*在因子图上的，因子图与最小二乘的骨架（[《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map)）原样保留，只是某些因子的定义域里多了离散坐标。所以下面三条求解策略，本质都是“想办法把离散那一维高效地消化掉，把连续那部分仍交给 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的 GN/iSAM2”。

<a id="sec-semantic-hybrid-decomp"></a>
### 混合因子图与条件独立分解
把 [式 (23.12)](#eq-semantic-hybrid-map) 写成*混合离散-连续因子图*的分解 [Doherty et al., 2022]。记连续变量集 $\Theta$、离散变量集 $\mathcal{D}$，后验分解为因子之积

<a id="eq-semantic-hybrid-factor"></a>

$$
p(\Theta,\mathcal{D}\mid Z)\propto\prod_k\phi_k(\mathcal{V}_k), \tag{23.13}
$$

每个因子 $\phi_k$ 对应一个测量似然或先验，$\mathcal{V}_k$ 是它涉及的变量。因子分三类：*纯离散* $\phi_k(\mathcal{D}_k)$、*纯连续* $\phi_k(\Theta_k)$、*离散-连续* $\phi_k(\Theta_k,\mathcal{D}_k)$。取负对数（与 [《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map) 同手法），MAP 化为

<a id="eq-semantic-hybrid-neglog"></a>

$$
\Theta^{*},\mathcal{D}^{*}=\arg\min_{\Theta,\mathcal{D}}\ \underbrace{\sum_k-\log\phi_k(\mathcal{V}_k)}_{\triangleq\,\mathcal{L}(\Theta,\mathcal{D})}. \tag{23.14}
$$

和纯几何一样，常把离散-连续因子写成可接入 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 工具（如 iSAM2 [Kaess et al., 2012]）的非线性最小二乘形式 $-\log\phi_k(\Theta_k,\mathcal{D}_k)=\|r_k(\Theta_k,\mathcal{D}_k)\|_2^2$（$r_k$ 对 $\Theta$ 可微） [Doherty et al., 2022]。

**条件独立 $\Rightarrow$ 分块。** 高效求解的钥匙，是 [《状态估计》第 9.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg) 那条老规矩——*局部性 $\Rightarrow$ 可分解*。把离散态切成互斥子集 $\mathcal{D}_j$，若它们在给定连续态下*条件独立*：

<a id="eq-semantic-hybrid-condind"></a>

$$
p(\mathcal{D}\mid\Theta,Z)\propto\prod_j p(\mathcal{D}_j\mid\Theta,Z), \tag{23.15}
$$

则最大化拆成独立子问题 $\max_{\mathcal{D}}p(\mathcal{D}\mid\Theta,Z)\propto\prod_j[\max_{\mathcal{D}_j}p(\mathcal{D}_j\mid\Theta,Z)]$ [Doherty et al., 2022]。当每个 $\mathcal{D}_j$ 都*小*（$|\mathcal{D}_j|\ll|\mathcal{D}|$）时，离散搜索就便宜了——“积的最大 $=$ 各最大之积”，正是 [《状态估计》定理 9.5](../状态估计/02_批量最小二乘、递归与因子图.md#thm-elimination) 变量消元化指数为多项式的同一思想。点云配准（关联变量）、鲁棒 PGO（外点开关变量）、物体级 SLAM（关联 $+$ 类别）都适用这套“友好”分解 [carlone2026handbook, 2026]。

<a id="sec-semantic-hybrid-solve"></a>
### 三条求解策略
**(一) 交替最小化（DC-SAM）。** 最直接的是*块坐标下降*：固定连续态 $\Theta^{(t)}$ 解离散、再固定离散态解连续，交替到收敛 [Doherty et al., 2022]：

<a id="eq-semantic-hybrid-dcsam"></a>

$$
\mathcal{D}^{(t+1)}=\arg\min_{\mathcal{D}}\mathcal{L}(\Theta^{(t)},\mathcal{D}),
  \qquad
  \Theta^{(t+1)}=\arg\min_{\Theta}\mathcal{L}(\Theta,\mathcal{D}^{(t+1)}). \tag{23.16}
$$

连续子问题用 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的 GN/LM、离散子问题用变量消元——*每个子问题都不必解到最优*，且可推广为更细的分块。说到底，它把“离散 $+$ 连续”这个难题，拆成了两个我们都已经会解的子问题，交替求解。

**(二) EM 与软关联（permanent，选读）。** 另一条是*期望最大化（EM）* [Bowman et al., 2017]：E 步固定位姿与路标、算*数据关联概率*与类别（*软*关联——不硬指派，按概率加权）；M 步固定这些概率、用按关联概率*加权*的测量优化位姿与路标。如此渐近收敛到 [式 (23.12)](#eq-semantic-hybrid-map) 的局部最优。这里还有一个值得记住的结论：E 步那些软关联概率可由*矩阵积和式（permanent）精确*恢复，近似地算 permanent 即可高效地近似它 [Atanasov et al., 2016]。EM 的“软”比 DC-SAM 的“硬指派”更平滑，常更不易陷坏局部极小。

**(三) 多假设与连续松弛。** *多假设*法 [Hsiao et al., 2019]显式搜索若干离散指派、用启发式剪枝控制指数爆炸（如 MH-iSAM2）。*连续松弛*则把离散优化*化为连续* [S, 2017]：把 $K$ 类标签的概率放到 $(K{-}1)$ 维单纯形上当连续变量优化——与 [第 6 章](06_回环检测.md) 的鲁棒外点开关同思路，只是从二选一推广到多类。也有方法把所有离散态*边缘化*掉、用非高斯求解器近似那个混合后验 [Fourie et al., 2016]。

<a id="tab-semantic-solve"></a>

*表 23.3：离散-连续混合 MAP 的三条求解策略*

| 策略 | 怎么处理离散 | 接回本书 |
|:---|:---|:---|
| 交替最小化（DC-SAM） | 硬指派，固定连续解离散、固定离散解连续 | 连续步用 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) GN/iSAM2 |
| EM 软关联 | 按关联概率加权（permanent 精确恢复） | 加权最小二乘（[《状态估计》第 8.4 节](../状态估计/01_状态估计作为概率推断.md#sec-est-ls)） |
| 多假设 / 连续松弛 | 搜索剪枝 / 放到单纯形当连续变量 | 松弛与鲁棒外点开关同源（[第 6 章](06_回环检测.md)） |

<a id="sec-semantic-dense"></a>
## 稠密度量-语义：多类贝叶斯建图
转到稠密一支。本节把 [第 16 章](16_稠密建图.md) 的稠密表示（点、面元、体素、网格）升维成*带语义*的版本。核心是**把二值占据推广为多类占据**——它是本书 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) 二值 log-odds 的直接多类化。

<a id="sec-semantic-dense-point"></a>
### 点与面元的语义融合：冲突即降信
**逐点语义与空间融合难题。** 有了大规模标注数据，可直接在点云上学语义/全景分割 [Milioto et al., 2019; Behley et al., 2019]，于是激光 SLAM 可*逐点*带语义建图 [Chen et al., 2019]。语义不仅入图，还反哺：用语义辅助里程计的对应（只匹配*语义相容*的特征）、用语义场景描述子辅助回环（[第 6 章](06_回环检测.md)） [Li et al., 2021; Kim et al., 2018]。语义之所以适合做回环，是因为*类别标签本身不随外观变*——同一把椅子在白天、夜里、换个季节看仍是“椅子”，而像素级描述子早就漂走了；把“这里有椅子、桌子、门，且如此排布”写成描述子，就能在外观已面目全非时仍认出同一处地方。但有个核心难题：*每帧分割可能互相冲突*（同一面元这帧标“车”、下帧标“路”），如何把逐帧语义*一致地*融成一张图？

**面元置信：冲突标签降信、低信滤除。** 一种早期且有效的做法（SuMa++ [Chen et al., 2019]）：给每个*面元*（[第 16.6 节](16_稠密建图.md#sec-dense-surfel)）附*语义类别 $+$ 置信分数*，用语义置信与测量不确定度一起更新面元置信，使*冲突*的语义标签*压低*该面元置信；置信过低的面元（要么测量不准、要么语义不准）被滤除 [Chen et al., 2019]。一个反直觉的发现：*不要*单凭语义把所有“可能会动”的物体一律删掉——城市里车极多，把车全删会丢掉对 ICP 配准有用的结构；只删*语义冲突*处更好 [Chen et al., 2019]。这与 [第 16.6 节](16_稠密建图.md#sec-dense-surfel) 面元置信融合*同一套机制*，只是把“几何置信”扩成“几何 $+$ 语义置信”。

<a id="sec-semantic-dense-voxel"></a>
### 多类 log-odds 体素：二值占据的直接推广
这是本节的核心。我们把 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) 的二值占据 log-odds（[式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)）逐字推广到*多类*。

**从二值占据到多类语义。** 回忆 [第 16.4 节](16_稠密建图.md#sec-dense-octomap)：体素地图把环境切成不重叠的小方块，每块存*占据*（自由/占据二态）。多类语义建图把环境 $\mathcal{E}$ 切成不相交子集 $\mathcal{E}_k$（$k\in\mathcal{K}=\{0,\dots,K\}$，$\mathcal{E}_0$ 为自由空间、$k{>}0$ 为各物体类如建筑、车、地形） [Asgharivaskasi et al., 2023]。传感器沿每条射线 $\boldsymbol\eta_b$ 给出*距离 $+$ 类别*：把相机/激光测量送入语义分割（[第 18 章](18_学习赋能的SLAM.md)），得*range-category 观测* $\mathcal{Z}_t=\{\mathbf{z}_{t,b}\}_b$，$\mathbf{z}=(r,y)\in\mathbb{R}_{>0}\times\mathcal{K}$（沿射线 $\mathbf{R}_t\boldsymbol\eta_b+\mathbf{p}_t$ 的距离 $r$ 与类别 $y$） [Asgharivaskasi et al., 2023]。目标：增量地建一张*多类*地图——每个体素 $i$ 标一个类别 $m_i\in\mathcal{K}$。这就是把二值占据的“占据/自由”换成“$K{+}1$ 类”。

**贝叶斯更新的形式与二值版完全同构。** 设 $p_t(\mathbf{m})$ 是给定到 $t$ 时刻轨迹与观测的地图后验 PMF。来一帧新观测 $\mathcal{Z}_{t+1}$，贝叶斯更新与 [式 (16.31)](16_稠密建图.md#eq-dense-octo-bayes) *同型*：

<a id="eq-semantic-bayes"></a>

$$
p_{t+1}(\mathbf{m})\propto p(\mathcal{Z}_{t+1}\mid\mathbf{m})\,p_t(\mathbf{m}). \tag{23.17}
$$

为保证关于地图大小 $N$ 的*线性*复杂度，仍如二值版假设体素间*独立*，$p_t(\mathbf{m})=\prod_{i=1}^N p_t(m_i)$ [Asgharivaskasi et al., 2023]（这正是 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) “逐体素独立”假设的多类沿用）。

**多类 log-odds 向量：标量升成向量、sigmoid 升成 softmax。** 二值版把单个体素的占据概率存成*一个标量* log-odds $\ell=\log\frac{p}{1-p}$（[式 (16.32)](16_稠密建图.md#eq-dense-octo-logit)）。多类版把它升成*一个向量*——以*自由类* $\sigma{=}0$ 为枢轴，存各类相对自由类的对数似然比：

<a id="eq-semantic-logodds-vec"></a>

$$
\mathbf{h}_{t,i}:=\Big[\,\underbrace{0}_{k=0}\ \ \log\tfrac{p_t(m_i=1)}{p_t(m_i=0)}\ \cdots\ \log\tfrac{p_t(m_i=K)}{p_t(m_i=0)}\,\Big]^\top\in\mathbb{R}^{K+1}, \tag{23.18}
$$

（首元约定为 $\log\tfrac{p_t(m_i=0)}{p_t(m_i=0)}{=}0$，即自由类自身比值为 $1$、对数为 $0$[^1]）。给定 $\mathbf{h}_{t,i}$，体素类别 PMF 由*softmax* $\boldsymbol\varsigma:\mathbb{R}^{K+1}\to\mathbb{R}^{K+1}$ 恢复（二值版 sigmoid 的多类推广）：

<a id="eq-semantic-softmax"></a>

$$
p_t(m_i=k)=\varsigma_{k+1}(\mathbf{h}_{t,i})=\frac{\exp(h_{t,i,k})}{\sum_{k'=0}^{K}\exp(h_{t,i,k'})}. \tag{23.19}
$$

> [!TIP]
> **洞见：二值占据是 $K{=}1$ 的特例——一脉相承**
>
> 取 $K{=}1$（只有“占据”一类 $+$ 自由类 $\sigma{=}0$），[式 (23.18)](#eq-semantic-logodds-vec) 退化成*单*元向量 $\mathbf{h}_{t,i}=[\,0,\ \log\tfrac{p(\text{占据})}{p(\text{自由})}\,]$，第二元正是 [式 (16.32)](16_稠密建图.md#eq-dense-octo-logit) 的二值 log-odds $\ell$；[式 (23.19)](#eq-semantic-softmax) 的 softmax 退化成 [式 (16.32)](16_稠密建图.md#eq-dense-octo-logit) 的 sigmoid。**即 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) 的整套二值占据建图，是本节多类建图在 $K{=}1$ 时的特例。**这不是巧合——多项式 logit 之于二项 logit，正如多类占据之于二值占据。读这一节，就是把 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) 你已熟的那套“log-odds 加性更新 $+$ clamping $+$ 八叉树”，整体往“多类”方向平移一格。

**加性贝叶斯更新：乘法仍变加法。** 二值版最优雅处是 log-odds 下“贝叶斯乘法变加法”（[式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)）。多类版*原样保持*——[式 (23.17)](#eq-semantic-bayes) 对 $\mathbf{h}_{t,i}$ 的更新是*向量加法*：

<a id="eq-semantic-logodds-update"></a>

$$
\boxed{\ \mathbf{h}_{t+1,i}=\mathbf{h}_{t,i}+\sum_{\mathbf{z}\in\mathcal{Z}_{t+1}}\Delta\mathbf{h}_i(\mathbf{z})\ } \tag{23.20}
$$

其中观测模型 log-odds 增量 $\Delta\mathbf{h}_i(\mathbf{z})\in\mathbb{R}^{K+1}$（同样以自由类为枢轴）：

<a id="eq-semantic-logodds-obs"></a>

$$
\Delta\mathbf{h}_i(\mathbf{z}):=\Big[\,0\ \ \log\tfrac{p(\mathbf{z}\mid m_i=1)}{p(\mathbf{z}\mid m_i=0)}\ \cdots\ \log\tfrac{p(\mathbf{z}\mid m_i=K)}{p(\mathbf{z}\mid m_i=0)}\,\Big]^\top, \tag{23.21}
$$

首元约定为 $0$ [Asgharivaskasi et al., 2023]。把 [式 (23.20)](#eq-semantic-logodds-update) 与 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds) 并排：二值是标量相加、多类是向量相加，更新规则*一模一样*——预先算好每个观测的 $\Delta\mathbf{h}_i(\mathbf{z})$，更新时连对数都不必再算。**这就是把 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds) 从标量升成向量。**

> [!NOTE]
> **推导：[式 (23.20)](#eq-semantic-logodds-update) 由贝叶斯更新逐行得出（多项式 logit）**
>
> 对 [式 (23.17)](#eq-semantic-bayes) 取“类 $k$ 比枢轴类 $0$”的对数比：
>
>
> $$
> \log\frac{p_{t+1}(m_i{=}k)}{p_{t+1}(m_i{=}0)}
>   =\log\frac{p(\mathbf{z}\mid m_i{=}k)}{p(\mathbf{z}\mid m_i{=}0)}+\log\frac{p_t(m_i{=}k)}{p_t(m_i{=}0)},
> $$
>
>
> 归一化常数在比值中*消掉*（这正是取枢轴比的目的，与二值版消去 $p(\mathbf{z})$ 同理）。逐 $k$ 写成向量即 [式 (23.20)](#eq-semantic-logodds-update)，多个观测的 log-odds 增量再相加。这是 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) “从 [式 (16.31)](16_稠密建图.md#eq-dense-octo-bayes) 到 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)”那段二值推导的逐分量复制——把标量的“占据/自由”换成向量的“各类/枢轴”。

**分段常数观测模型。** 还需一个具体的观测模型 $\Delta\mathbf{h}_i(\mathbf{z})$。射线沿途的语义信息分三种情形（与 [式 (16.34)](16_稠密建图.md#eq-dense-octo-sensor) 二值逆传感器模型同构）：射线*终点*所在体素被观测为*占据*且属类别 $y$；终点*之前*沿途体素被观测为*自由*；射线*未穿过*的体素无信息。于是把 $\Delta\mathbf{h}_i(\mathbf{z})$ 参数化为沿射线的*分段常数* [Asgharivaskasi et al., 2023]：

<a id="eq-semantic-obs-piecewise"></a>

$$
\Delta\mathbf{h}_i\big((r,y)\big):=
  \begin{cases}
    \boldsymbol\phi^{+}+\mathbf{E}_{y+1}\boldsymbol\psi^{+}, & r\ \text{指示}\ m_i\ \text{占据},\\
    \boldsymbol\phi^{-}, & r\ \text{指示}\ m_i\ \text{自由},\\
    \mathbf{0}, & \text{否则},
  \end{cases} \tag{23.22}
$$

$\mathbf{E}_k:=\mathbf{e}_k\mathbf{e}_k^\top$、参数向量 $\boldsymbol\psi^{+},\boldsymbol\phi^{-},\boldsymbol\phi^{+}\in\mathbb{R}^{K+1}$（首元置 $0$ 以保证 $\Delta\mathbf{h}_i$ 是合法语义 log-odds）；这些参数可手调或从数据学 [Asgharivaskasi et al., 2023; Gan et al., 2020]。直观：终点体素既增“占据”证据（$\boldsymbol\phi^{+}$）又专门增*观测到的那一类* $y$ 的证据（$\mathbf{E}_{y+1}\boldsymbol\psi^{+}$），沿途体素增“自由”证据（$\boldsymbol\phi^{-}$）。[式 (23.22)](#eq-semantic-obs-piecewise) 的三段，正是 [式 (16.34)](16_稠密建图.md#eq-dense-octo-sensor) 二值“占据/自由”两态*加上类别那一维*的推广。

<a id="sec-semantic-dense-octree"></a>
### 多类八叉树与协同建图
**多类 OctoMap：八叉树存语义 log-odds 向量。** 规则栅格存储/计算开销大；[第 16.4 节](16_稠密建图.md#sec-dense-octomap) 的 OctoMap [Hornung et al., 2013] 用八叉树合并等占据体素来省内存。多类版把它推广为*多类八叉树* [Asgharivaskasi et al., 2023]：每个节点存一个语义 log-odds 向量 $\mathbf{h}_{t,i}$（而非二值标量）。更新一帧时同样*光线投射*找被观测叶节点，对每个待更新叶节点递归展开到最小分辨率、用 [式 (23.20)](#eq-semantic-logodds-update) 更新其语义 log-odds。*父节点聚合*两种策略（与 [第 16.4 节](16_稠密建图.md#sec-dense-octomap) 的“平均 vs 最大”同理）：保守地取占据概率最高的子节点语义、或取子节点语义 log-odds 的*平均*。要留意后者*不是*贝叶斯融合。贝叶斯融合处理的是*同一个*随机变量的多个独立证据，做法是 log-odds **相加**（这正是 [式 (23.20)](#eq-semantic-logodds-update) 沿时间做的事）；而这里的 $8$ 个子体素是*不同*的随机变量——它们描述空间中八个不同的小方块，取平均得到的是一个**几何意见池**（logarithmic opinion pool），即各子概率的归一化几何平均，用来给父节点一个有代表性的摘要。二者的差别可以直接看出来：$8$ 个子节点都以 $0.9$ 的概率属于同一类时，相加会把父节点推到接近 $1$（八份独立证据叠加），取平均则仍是 $0.9$（八个方块各自有九成把握，合起来对“这一整块是什么”的把握并不因此变成十成）。这里要的是后者——父节点是子节点的*摘要*，不是它们的*证据合并*。*剪枝*：每帧更新后自底向上检查，若某内节点的 $8$ 个子全为叶且语义 log-odds*相等*，则合并为一个叶——大片自由空间由此压成少数大叶，正如二值八叉树。

> [!CAUTION]
> **陷阱：多类八叉树两个工程坑：剪枝率随 $K$ 跌、信息封顶**
>
> **坑一：剪枝概率随类别数 $K$ *指数*下降。**二值时两个体素同占据概率就能合并；多类时要 $K{+}1$ 维 log-odds*全相等*才能合并——$K$ 越大越难凑齐，剪枝越稀，内存与计算*线性*涨而剪枝机会*指数*减 [Asgharivaskasi et al., 2023]。对策：只为*最可能的 $\bar K$ 类*存 log-odds，其余归并进一个“others”维——大幅提剪枝、降复杂度。**坑二：log-odds 须封顶（clamping），与 [式 (16.35)](16_稠密建图.md#eq-dense-octo-clamp) 同因。**传感器噪声使同类体素难达*完全相同*的 log-odds，剪枝难触发；给 log-odds 各元设上下限，让体素到达*稳定态*，更易凑相等而剪枝——这正是 [式 (16.35)](16_稠密建图.md#eq-dense-octo-clamp) 的二值 clamping 在多类下的搬用，代价同样是靠近 $p{=}1$ 处的微小信息损失。

**协同多机器人语义建图（选读）。** 多机器人可*协同*建多类八叉树。一种做法（ROAM [Asgharivaskasi et al., 2024]）把它写成*图上的优化*：节点变量是各机器人的局部八叉树，加一个*共识约束*要求机器人对地图达成一致；基于分布式黎曼优化、只靠*一跳*通信即可达成共识并有最优性保证。多机的难处也正在这里：数据是*分布式*采到的，全传给一台机器会撞上通信瓶颈，可数据量与问题规模又大到单机吃不下；更麻烦的是，多机 SLAM *没有*一个共用的初值——各机器人可能各用各的坐标系，鲁棒性与外点剔除（[第 6 章](06_回环检测.md)）的压力随之陡增 [carlone2026handbook, 2026]。首个分布式多机器人度量-语义 SLAM 是 Kimera-Multi [Tian et al., 2022]。这与 [第 18 章](18_学习赋能的SLAM.md) 末尾、[第 24 章](24_开放世界空间AI.md) 将讨论的多机协作是同一脉络——把单机的语义地图“拼”成全局一致的共享地图。

<a id="sec-semantic-dense-mesh"></a>
### 网格语义与 PGMO：把回环形变化简为 PGO
**为什么要网格。** 体素图便于概率融合，却有两个不足 [Rosinol et al., 2021]：存储贵（八叉树仅部分缓解），且*回环来时难形变*——回环会让轨迹与地图大幅变形，而体素图要*反积分再重积分*旧观测，极贵。*网格*（[第 16.7 节](16_稠密建图.md#sec-dense-mesh)）的存储随场景复杂度而非体积增长，且*易形变*：常先建局部体素图、随体素离开活动窗口增量转成网格 [Rosinol et al., 2021]。本节讲网格如何随回环形变——一种叫*位姿图与网格联合优化（PGMO）*的方法 [Rosinol et al., 2021]。

**嵌入形变图。** PGMO 建在*嵌入形变图（embedded deformation graph）*上 [Sumner et al., 2007]：把原网格降采样成一组*控制节点*，每个节点附一个局部坐标系，整图通过一个*强制图边局部刚性*的优化来形变；解出控制节点的形变后，再*插值*回稠密网格。对稠密度量-语义 SLAM，形变图由*机器人位姿图* $+$ *降采样网格*共同构成：位姿顶点 $\mathbf{X}_i$（机器人位姿）按位姿图连边、网格顶点 $\mathbf{M}_k$ 按简化网格的边连边，若网格顶点 $k$ 对位姿 $i$ 的传感器可见则在二者间连边。

**回环触发的形变即一个 PGO。** 一旦触发形变（检测到回环），优化形变图，代价含三项 [Rosinol et al., 2021]：

<a id="eq-semantic-pgmo"></a>

$$
\min_{\{\mathbf{X}_i\},\{\mathbf{M}_k\}\in\mathrm{SE}(3)}
  \underbrace{\sum_{ij}\|\mathbf{X}_i\mathbf{Z}_{ij}-\mathbf{X}_j\|^2_{\boldsymbol\Omega_{ij}}}_{\text{(1) PGO}}
  +\underbrace{\sum_{k}\sum_{l}\|\mathbf{R}_k^M(\mathbf{g}_l-\mathbf{g}_k)+\mathbf{t}_k^M-\mathbf{t}_l^M\|^2_{\boldsymbol\Omega_{kl}}}_{\text{(2) 网格-网格刚性}}
  +\underbrace{\sum_{i}\sum_{l}\|\mathbf{R}_i^X\tilde{\mathbf{g}}_{il}+\mathbf{t}_i^X-\mathbf{t}_l^M\|^2_{\boldsymbol\Omega_{il}}}_{\text{(3) 位姿-网格刚性}}, \tag{23.23}
$$

第一项就是普通*位姿图优化*（[第 8.11.1 节](08_激光SLAM.md#sec-lidar-pgo)），第二项罚相邻网格顶点的相对形变（局部刚性）、第三项罚位姿顶点与其可见网格顶点的相对形变；$\mathbf{g}_k$ 是网格顶点初始位置、$\tilde{\mathbf{g}}_{il}$ 是顶点 $l$ 在位姿 $i$ 局部系下的初始位置 [Rosinol et al., 2021]。**关键结论**：把每条边的相对变换统一记 $\mathbf{E}_{ij}$、顶点记 $\mathbf{T}_i$，[式 (23.23)](#eq-semantic-pgmo) 可*整体重写成一个经典 PGO*

<a id="eq-semantic-pgmo-pgo"></a>

$$
\min_{\{\mathbf{T}_i\}\in\mathrm{SE}(3)}\ \sum_{\mathbf{E}_{ij}}\|\mathbf{T}_i\mathbf{E}_{ij}-\mathbf{T}_j\|^2_{\boldsymbol\Omega_{ij}}. \tag{23.24}
$$

于是*回环形变 $=$ 一次位姿图优化*——本书 [第 8.11.1 节](08_激光SLAM.md#sec-lidar-pgo) 那套 PGO 求解器原样可用。解完后，每个网格顶点由其最近 $m$ 个控制节点的形变*加权插值*更新：$\tilde{\mathbf{v}}_i=\sum_{j}w_j(\mathbf{v}_i)[\mathbf{R}_j^M(\mathbf{v}_i-\mathbf{g}_j)+\mathbf{t}_j^M]$，权重按到控制节点的距离平方衰减 [Rosinol et al., 2021]。

> [!TIP]
> **洞见：PGMO 的关键：把“稠密形变”降维成“稀疏位姿图”**
>
> 回环要形变*整张*稠密网格（百万顶点），直接优化不可行。PGMO 的关键是：用少量控制节点（位姿 $+$ 降采样网格）撑起形变、把它写成 [式 (23.24)](#eq-semantic-pgmo-pgo) 的*稀疏 PGO*（顶点数 $\ll$ 网格顶点数），解完再*插值*回稠密网格。**这与本书一贯的稀疏化做法同源**——[《状态估计》第 9.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg) 用稀疏因子图避开稠密大矩阵、[第 18 章](18_学习赋能的SLAM.md) 的 DROID 用 Schur 消元处理稠密深度，PGMO 则用控制节点把稠密形变压成稀疏位姿图。语义网格的回环修正，就这样*完全落回*本书已有的 PGO 后端。

<a id="sec-semantic-graph"></a>
## 分层度量-语义表示与 3D 场景图
至此稀疏（[第 23.2 节](#sec-semantic-object)）与稠密（[第 23.4 节](#sec-semantic-dense)）各有所长：稀疏便于操纵物体，稠密擅长编码自由空间与可通行性。本节给出把二者*统一*的**分层**表示——它把语义组织成多层级（稠密曲面 $\to$ 物体 $\to$ 区域 $\to$ 楼层），不仅省内存，还能高效推断。这是 [表 16.1](16_稠密建图.md#tab-dense-maptypes) 那行“混合地图（度量 $+$ 拓扑 $+$ 语义分层）”的兑现。

<a id="sec-semantic-graph-mem"></a>
### 符号落地与分层省内存
**符号落地问题。** 我们一直处理的闭集语义类别，是*符号*（symbol）的*落地（grounding）*——把对人有意义的概念（‘椅子’）关联到机器人传感数据 [Harnad, 1990]。人发的高层指令（“去把椅子搬来”）天然含符号；机器人要执行，就得把符号‘椅子’落地到它所在的物理位置。直接把符号落到*原始传感数据*（每个像素贴标签）不可扩展——图像采样率高、存储贵。于是需要*中间（子符号）*表示，把原始数据压成紧凑格式再落地符号。本章前几节的几何表示（点/面元/体素/网格），正是这些*子符号*表示。

**分层把内存从“处处冗余”降到“按层组织”。** 最朴素的符号落地，是*每个体素*都存“是否含某符号”（$L$ 个关心的符号）。分辨率 $\delta$、体积 $V$ 的体素栅格内存为

<a id="eq-semantic-mem-flat"></a>

$$
m=\mathcal{O}\!\big(L\cdot V/\delta^3\big). \tag{23.25}
$$

但关心的符号常*自带层次*（室内有物体、房间、楼层）。与其在每个体素冗余存，不如按层次*重排*成一张*图*：节点是物体/房间/楼层，边表*包含*关系（楼的子节点是房间、房间的子节点是物体） [Hughes et al., 2022]。内存降为

<a id="eq-semantic-mem-hier"></a>

$$
m=\mathcal{O}\!\big(V/\delta^3+N_{\text{物体}}+N_{\text{房间}}+\dots+N_{\text{楼层}}\big), \tag{23.26}
$$

且这是*无损*压缩——原稠密体素栅格可从分层表示恢复 [Hughes et al., 2022]。若子符号本身用更省的表示（八叉树或自由空间聚类）替代稠密体素，内存进一步降为

<a id="eq-semantic-mem-lossy"></a>

$$
m=\mathcal{O}\!\big(N_{\text{子符号}}+N_{\text{物体}}+N_{\text{房间}}+\dots+N_{\text{楼层}}\big), \tag{23.27}
$$

$N_{\text{子符号}}\ll V/\delta^3$，但此时常为*有损* [Hughes et al., 2022]。

<a id="sec-semantic-graph-tw"></a>
### 分层图、treewidth 与可高效推断
**分层图的定义。** 分层省的不只是内存，还有*计算*。先把“分层”形式化 [Hughes et al., 2022]：

<a id="def-semantic-hier-graph"></a>

> [!TIP]
> **定义 23.2：分层图**
>
> 图 $\mathcal{G}=(\mathcal{V},\mathcal{E})$ 称*分层*，若顶点 $\mathcal{V}$ 可划分为 $l$ 层（$\mathcal{V}=\bigcup_{i\in1:l}\mathcal{V}_i$，第 $1$ 层最低、第 $l$ 层最高），满足：
>
> 1.  **单亲**：子节点 $v\in\mathcal{V}_i$ 与父节点 $u\in\mathcal{V}_{i+1}$ 若有边，则 $v$ 不再与 $\mathcal{V}_{i+1}$ 中其它节点有边；
>
> 2.  **局部性**：任意跨层边只在*相邻*两层间（无 $(u,v)$ 满足 $u\in\mathcal{V}_i,v\in\mathcal{V}_j,|i-j|>1$）；
>
> 3.  **子节点不相交**：同层任意两节点 $u,v\in\mathcal{V}_{i+1}$ 的子节点集 $\mathcal{C}(u),\mathcal{C}(v)$ 不相交（无边相连）。

这三条意味着：任一节点 $v\in\mathcal{V}_i$ 的后代树，与同层任何其它节点的后代树*不相交* [Hughes et al., 2022]。

**treewidth 界：小树宽即可多项式时间推断。** [定义 23.2](#def-semantic-hier-graph) 的结构允许存在一个*分层树分解*，并给出分层图*树宽（treewidth）*的界 [Hughes et al., 2022]：

<a id="eq-semantic-treewidth"></a>

$$
\operatorname{tw}[\mathcal{G}]\ \le\ \max_{v\in\mathcal{V}}\operatorname{tw}\big[\mathcal{G}[\mathcal{C}(v)]\big]+1, \tag{23.28}
$$

$\mathcal{G}[\mathcal{C}(v)]$ 是 $v$ 的子节点诱导的子图。树宽是图上推断*计算复杂度*的关键度量 [Koller et al., 2009]：一般图上的推断 NP-难（[《状态估计》第 9.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg) 已见），而树宽小是走向高效精确推断的必要一步。[式 (23.28)](#eq-semantic-treewidth) 说：只要每个节点的*子节点子图*树宽小，整张分层图的树宽就小——这对一大类称*3D 场景图*的分层图在实践中成立 [Hughes et al., 2022]。

不过“树宽小 $\Rightarrow$ 多项式时间精确推断”这条结论有前提，用之前要先核对。标准结论是：**变量取值域有限**（离散且状态数 $s$ 有界）时，团树消元的代价是 $O(n\,s^{\,\mathrm{tw}+1})$，树宽有界即多项式；**全是线性高斯因子**时，消元就是稀疏 Cholesky 分解，代价同样由树宽控制。这两类正是本书用得最多的情形——语义类别是离散有限集，位姿与地图点因子在线性化后是高斯的，所以场景图上的推断确实吃到了这条红利。但换成一般的*连续非高斯*因子（比如带多模态的数据关联似然、混合模型），消元每一步要做的积分没有闭式，团上的中间信念也没有有限维参数化，此时树宽小只保证了*图结构*上的稀疏，不保证每一步消元本身可算——通常还得退回采样或变分近似。所以准确的说法是：小树宽 $+$ 可精确消元的因子类型（有限离散域或线性高斯），才推得出多项式时间的精确推断。

> [!TIP]
> **洞见：treewidth 界 $=$ [《状态估计》定理 9.5](../状态估计/02_批量最小二乘、递归与因子图.md#thm-elimination) 在分层语义图上的回响**
>
> [《状态估计》第 9.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg) 讲过：因子图的*变量消元*等价于稀疏矩阵分解，而消元的代价由*fill-in*（即树宽）决定，求最小 fill-in 排序 NP-难、靠 COLAMD 等启发式（[《状态估计》第 9.3.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg-linear)）。[式 (23.28)](#eq-semantic-treewidth) 是同一故事的语义版：分层结构*天然*保证小树宽，于是*不必*靠启发式去找好排序——层次本身就给了一个好的消元序。**这正是“几何 SLAM 的稀疏性洞见”在语义地图上的升维**：经典 SLAM 靠因子图局部性获得稀疏可解，分层语义地图靠层次结构获得小树宽可解，背后是同一条“结构 $\Rightarrow$ 高效推断”的主线。

<a id="sec-semantic-graph-scene"></a>
### 3D 场景图：分层度量-语义地图
**定义与谱系。** *3D 场景图*是把场景的语义与空间信息组织成分层图的具体落地。本书把它定义为图 $\mathcal{G}=(\mathcal{V},\mathcal{E})$：每个节点 $v$ 带属性 $\mathbf{x}_v$（含*位置*信息——场景图*空间地*落地符号），每条边 $e$ 带属性 $\mathbf{x}_e$（空间关系，如*包含*、*之上*、*邻近*）。通常按层划分 $\mathcal{V}=\bigcup_i\mathcal{V}_i$ [Armeni et al., 2019; Rosinol et al., 2021]。这一概念在不同社区略有差异：有的把它定义为物体及其关系的图 [Wald et al., 2020]、有的强调度量-语义分层（物体、房间、自由空间“地点”，乃至动态实体如人） [Rosinol et al., 2021]；本书取*在线、全分层、全局一致*的版本——第一个能在线产出含物体、地点、房间且可*校正回环以保持全局一致*的分层场景图 [Hughes et al., 2022]（[图 23.2](#fig-semantic-scenegraph)）。场景图常*从*稠密度量或度量-语义表示*聚类/分割*得来（把稠密表示压成稀疏的物体符号落地），更省算。

<a id="fig-semantic-scenegraph"></a>

![图 23.2](assets/fig_semantic_scenegraph.svg)

*图 23.2：3D 场景图（分层度量-语义地图，仿  [Hughes et al., 2022; Rosinol et al., 2021] 重绘）。自底向上：度量层（多类八叉树/网格，[第 23.4 节](#sec-semantic-dense)）$\to$ 自由空间地点（拓扑）$\to$ 物体（[第 23.2 节](#sec-semantic-object)）$\to$ 房间 $\to$ 楼层。层间边表*包含*关系，满足 [定义 23.2](#def-semantic-hier-graph) 的单亲/局部性/子节点不相交，故树宽小（[式 (23.28)](#eq-semantic-treewidth)）、可高效推断。它统一了本章的稀疏（物体）与稠密（体素/网格）两支。*

**层间边与关系。** 层间边常编码*空间包含*（房间-物体边表“物体在房间内”），由此构成分层图、可高效推断 [Hughes et al., 2022]。边也可编码*之上*、*邻近*等关系（常在物体间），可*有向*（“书*在*桌上”方向有别） [Wald et al., 2020]。注意*左/右、后方*这类*视角相关*关系在 3D 场景图里意义不大（不像 2D 场景图）。

**因子图与场景图的联合优化。** 和稠密图一样，场景图也要*随回环高效校正*。一种做法 [Hughes et al., 2022]把场景图与底层稠密表示*联合优化*：在 [式 (23.23)](#eq-semantic-pgmo) 的 PGMO（位姿 $+$ 网格控制点）里*再加入“地点”层*一起优化，给出结构先验；解完用它*插值精化*其余层（而非从头重建）。也有方法 [Bavle et al., 2023]在场景图各层间加更多因子、一次性优化整张场景图来纠漂移——代价是不再能写成纯 PGO（[式 (23.24)](#eq-semantic-pgmo-pgo)）。**无论哪种，场景图的优化都坐落在本书因子图后端（[《状态估计》第 9.3 节](../状态估计/02_批量最小二乘、递归与因子图.md#sec-est-fg)）之上**——回环修正是 PGO 的扩展、推断高效靠小树宽，全是本书已建立的工具。

> [!CAUTION]
> **陷阱：3D 场景图不是事后补画的静态注释**
>
> 易把场景图当成事后画上去的注释图。实则它是*在线、随 SLAM 一起增量构建并随回环校正*的*活*地图：层（房间、楼层）要在线*分割*出来、回环要把整张分层图*形变*回全局一致（[式 (23.24)](#eq-semantic-pgmo-pgo)）。难点恰在此：层定义在室外/非结构场景里难界定，层的划分常*硬编码*而非自适应任务，且*分层、混离散连续*变量的*不确定性量化*（[《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md) 在纯几何 SLAM 已成熟）至今基本空白。这些是 3D 场景图的活跃前沿，也是它区别于“一张语义示意图”的本质。

<a id="sec-semantic-closing"></a>
## 从闭集到开集：交接给开放世界
**本章止于闭集。** 本章自始至终在*闭集*语义下工作——类别来自一个固定有限的词典。在这一假设下，我们把经典 SLAM 的两端各升了一维：稀疏端的*物体级因子*（[第 23.2 节](#sec-semantic-object)）是重投影 BA 的推广、稠密端的*多类 log-odds*（[第 23.4 节](#sec-semantic-dense)）是二值占据的推广、离散类别经*混合 MAP*（[第 23.3 节](#sec-semantic-hybrid)）接进因子图、分层*3D 场景图*（[第 23.5 节](#sec-semantic-graph)）靠小树宽高效推断。几何骨架（因子图 $+$ log-odds $+$ PGO）一概沿用——语义是*升维*，不是另起炉灶。

**闭集词表的固有限制。** 但固定词典也划下了一条边界。机器人一旦遇到词典外的概念（一个没训过的物件、一句“把那个*毛茸茸*的东西拿开”里的属性查询、一个*功能性*查询“我能坐哪”），闭集系统就*答不出*——它只认识训练时定义的那 $K$ 类。要让地图回答*任意*概念，就得把“离散类别 $\sigma$”换成*连续*的*语言特征向量*：用视觉-语言模型（VLM）把图像区域编码成与*文本*对齐的嵌入，落地到地图元素上，查询时比对文本嵌入与地图嵌入的相似度。这就是*开集（open-set）*/开放词汇语义。

**交接：骨架沿用，离散变连续。** [第 24 章](24_开放世界空间AI.md) 接续这条递进——而本章铺好的骨架*原样可用*：那里的“地图元素 $=$ 几何 $+$ 语义特征”是 [定义 23.1](#def-semantic-object) 物体路标的开集版（类别 $\sigma$ 换成特征向量）、“range-feature 观测”是 [第 23.4.2 节](#sec-semantic-dense-voxel) range-category 观测的开集版（类别 $y$ 换成特征）、“开放词汇场景图”是 [第 23.5.3 节](#sec-semantic-graph-scene) 3D 场景图的开集版。换言之，**把本章的“离散语义”整体换成“连续语言特征”，闭集 SLAM 就过渡到开放世界空间 AI**。这正是 [第 24 章](24_开放世界空间AI.md) 的起点，也是本书“经典 $\to$ 学习 $\to$ 具身”弧线（[《数学基础》第 1.7 节](../数学基础/01_初识SLAM.md#sec-intro-frontier)）在语义维度上的下一站。

## 本章常见误解汇总

| **常见误解** | **正确理解** |
|:---|:---|
| 语义 SLAM 是与经典 SLAM 无关的另一套 | 它是经典 SLAM 两端的升维：物体级因子（[式 (23.1)](#eq-semantic-obj-residual)）= 重投影推广、多类 log-odds（[式 (23.20)](#eq-semantic-logodds-update)）= 二值占据推广 |
| 物体路标和点路标一样只有位置 | 物体多了朝向 $\mathrm{SO}(3)$、尺度 $\lambda$、形状 $\mathbf{s}^{\mathrm{sh}}$，因子要对 $\mathbf{q}$ 右扰动求导（[定义 23.1](#def-semantic-object)） |
| 单帧检测框就能定出物体三维位姿与尺度 | 与单目尺度不确定性同源，须多视约束；轴对称物体朝向不可观（[第 23.2.3 节](#sec-semantic-object-quadric) 的两病） |
| 多类语义建图要全新的更新公式 | 它就是 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds) 二值 log-odds 的向量化；二值是 $K{=}1$ 特例（[式 (23.19)](#eq-semantic-softmax) 退化为 sigmoid） |
| softmax/多类 log-odds 与占据栅格无关 | softmax 是 sigmoid 的多类推广、多类 log-odds 是标量 log-odds 升向量，加性更新规则一字不差 |
| 类别离散、位姿连续，必须分两个系统 | 写成离散-连续混合 MAP（[式 (23.12)](#eq-semantic-hybrid-map)），用 DC-SAM/EM/松弛在*同一*因子图上联合解 |
| 回环要直接形变整张稠密网格 | PGMO 用控制节点把它降成稀疏 PGO（[式 (23.24)](#eq-semantic-pgmo-pgo)），复用本书 [第 8.11.1 节](08_激光SLAM.md#sec-lidar-pgo) 后端 |
| 3D 场景图只是事后画的注释图 | 它在线增量构建、随回环联合优化校正；靠分层小树宽（[式 (23.28)](#eq-semantic-treewidth)）才高效 |
| 分层省的只是内存 | 还省计算：分层结构天然小树宽，是 [《状态估计》定理 9.5](../状态估计/02_批量最小二乘、递归与因子图.md#thm-elimination) 稀疏可解在语义图上的回响 |
| 本章能处理任意语言查询 | 本章只讲闭集（固定词典）；开放词汇/开集留给 [第 24 章](24_开放世界空间AI.md)，把离散类别换成语言特征 |

## 本章小结

*表：符号表*

| 符号 | 含义 | 首次出现 |
|:---|:---|:---|
| $\sigma\in\mathcal{K}$ | 语义类别（$\sigma{=}0$ 为自由类，作枢轴） | [定义 23.1](#def-semantic-object) |
| $\boldsymbol\ell=(\sigma,\mathbf{q},\lambda,\mathbf{s}^{\mathrm{sh}})$ | 物体路标：类别/位姿/尺度/形状 | [定义 23.1](#def-semantic-object) |
| $\mathbf{q}\in\mathrm{SE}(3),\,\lambda,\,\mathbf{s}^{\mathrm{sh}}$ | 物体位姿（右扰动 $\mathbf{q}\mathrm{Exp}(\delta\boldsymbol\phi)$）/尺度/形状参数 | [定义 23.1](#def-semantic-object) |
| $\mathbf{Q}_s,\mathbf{Q}_s^{*},\mathbf{Q}_\ell^{*}$ | 二次曲面 / 其对偶 / 世界系物体对偶二次曲面 | [式 (23.7)](#eq-semantic-quadric-Qs)、[式 (23.8)](#eq-semantic-quadric-Ql) |
| $\mathbf{C}^{*}_{\mathbf{x}},\mathbf{C}^{*}_{\mathbf{z}}$ | 物体投影的对偶圆锥 / 检测框拟合的对偶圆锥 | [式 (23.9)](#eq-semantic-quadric-proj)、[式 (23.10)](#eq-semantic-quadric-Cz) |
| $\mathcal{D}$ | 数据关联（观测到路标的指派，离散） | [式 (23.12)](#eq-semantic-hybrid-map) |
| $\Theta,\mathcal{D}$ | 混合因子图的连续 / 离散变量集 | [式 (23.13)](#eq-semantic-hybrid-factor) |
| $\mathbf{h}_{t,i}\in\mathbb{R}^{K+1}$ | 多类 log-odds 向量（以自由类为枢轴） | [式 (23.18)](#eq-semantic-logodds-vec) |
| $\boldsymbol\varsigma(\cdot)$ | softmax（二值 sigmoid 的多类推广） | [式 (23.19)](#eq-semantic-softmax) |
| $\Delta\mathbf{h}_i(\mathbf{z})$ | 观测模型 log-odds 增量（分段常数） | [式 (23.21)](#eq-semantic-logodds-obs)、[式 (23.22)](#eq-semantic-obs-piecewise) |
| $\mathbf{X}_i,\mathbf{M}_k$ | PGMO 位姿顶点 / 网格控制顶点 | [式 (23.23)](#eq-semantic-pgmo) |
| $\operatorname{tw}[\mathcal{G}]$ | 图的树宽（推断复杂度度量） | [式 (23.28)](#eq-semantic-treewidth) |

*表：定理/公式速查表*

| 公式 | 一句话说明 | 对应 |
|:---|:---|:---|
| 物体观测残差 [式 (23.1)](#eq-semantic-obj-residual) | 与母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 同形，路标换成物体 | [第 23.2.1 节](#sec-semantic-object-def) |
| 二次曲面投影 [式 (23.9)](#eq-semantic-quadric-proj) | 对偶二次曲面解析投成对偶圆锥 | [第 23.2.3 节](#sec-semantic-object-quadric) |
| 椭球因子残差 [式 (23.11)](#eq-semantic-quadric-residual) | 物体圆锥 vs 检测框圆锥之差（右扰动求导） | [第 23.2.3 节](#sec-semantic-object-quadric) |
| 混合 MAP [式 (23.12)](#eq-semantic-hybrid-map) | 轨迹 $+$ 物体（含离散类别）$+$ 关联联合估计 | [第 23.3.1 节](#sec-semantic-hybrid-why) |
| 条件独立分解 [式 (23.15)](#eq-semantic-hybrid-condind) | 离散态分块 $\Rightarrow$ 化指数为多项式 | [第 23.3.2 节](#sec-semantic-hybrid-decomp) |
| 多类 log-odds 更新 [式 (23.20)](#eq-semantic-logodds-update) | 二值 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds) 的向量化，乘法变加法 | [第 23.4.2 节](#sec-semantic-dense-voxel) |
| softmax 恢复 [式 (23.19)](#eq-semantic-softmax) | 二值 sigmoid 的多类推广（$K{=}1$ 退化） | [第 23.4.2 节](#sec-semantic-dense-voxel) |
| 分段常数观测 [式 (23.22)](#eq-semantic-obs-piecewise) | 占据/自由/无信息三段 $+$ 类别维 | [第 23.4.2 节](#sec-semantic-dense-voxel) |
| PGMO 化 PGO [式 (23.24)](#eq-semantic-pgmo-pgo) | 回环网格形变 = 一次位姿图优化 | [第 23.4.4 节](#sec-semantic-dense-mesh) |
| treewidth 界 [式 (23.28)](#eq-semantic-treewidth) | 分层 $\Rightarrow$ 小树宽 $\Rightarrow$ 多项式时间推断 | [第 23.5.2 节](#sec-semantic-graph-tw) |

*表：知识点总表*

| \# | 知识点 | 核心要点 | 难度 |
|:--:|:---|:---|:---|
| 1 | 语义升维的统一立场 | 稀疏端点$\to$物体、稠密端二值$\to$多类，仍进入母方程 | $\bigstar\bigstar$ |
| 2 | 物体路标与四种形状因子 | 关键点/二次曲面/网格/SDF；皆重投影推广 | $\bigstar\bigstar\bigstar$ |
| 3 | 二次曲面物体因子 | 对偶圆锥解析投影、半向量化、右扰动雅可比 | $\bigstar\bigstar\bigstar\bigstar$ |
| 4 | 离散-连续混合 MAP | 类别/关联离散、位姿连续；混合因子图分解 | $\bigstar\bigstar\bigstar$ |
| 5 | 三条混合求解策略 | DC-SAM 交替 / EM 软关联 / 连续松弛 | $\bigstar\bigstar\bigstar$ |
| 6 | 多类贝叶斯 log-odds | $\mathbf{h}\in\mathbb{R}^{K+1}$ $+$ softmax；二值是 $K{=}1$ 特例 | $\bigstar\bigstar\bigstar$ |
| 7 | 多类八叉树 | 节点存语义向量；剪枝随 $K$ 跌、需 clamping | $\bigstar\bigstar$ |
| 8 | 网格语义与 PGMO | 嵌入形变图把回环形变化简为 PGO | $\bigstar\bigstar\bigstar$ |
| 9 | 分层图与 treewidth | 分层定义、内存三级、小树宽高效推断 | $\bigstar\bigstar\bigstar\bigstar$ |
| 10 | 3D 场景图 | 在线分层度量-语义地图；联合优化校正回环 | $\bigstar\bigstar\bigstar$ |

## 延伸阅读

- **系统综述**：SLAM Handbook [carlone2026handbook, 2026] 第 16 章——度量-语义 SLAM 的稀疏物体级、稠密语义融合、分层 3D 场景图（本章框架与四块主干内容的出处）。

- **物体级 SLAM**：Bowman 等 [Bowman et al., 2017]（概率数据关联 + EM 软关联，物体级 SLAM 奠基）；二次曲面 QuadricSLAM [Nicholson et al., 2019] 与 Rubino 等 [Rubino et al., 2018]（对偶二次曲面解析投影）；语义关键点 [Pavlakos et al., 2017]；隐式 ELLIPSDF [Wang et al., 2021] 与 DeepSDF [Park et al., 2019]。

- **离散-连续推断**：Doherty 等 [Doherty et al., 2022]（DC-SAM，混合因子图）；矩阵积和式软关联 [Atanasov et al., 2016]；连续松弛 [S, 2017]。

- **稠密语义融合**：多类贝叶斯八叉树 [Asgharivaskasi et al., 2023]（多类 log-odds，本章 [第 23.4.2 节](#sec-semantic-dense-voxel) 全部）；面元语义 SuMa++ [Chen et al., 2019]；语义 KITTI 数据集 [Behley et al., 2019]。

- **网格与场景图**：Kimera [Rosinol et al., 2021]（PGMO、度量-语义网格、首个含动态实体的 3D 场景图）；嵌入形变图 [Sumner et al., 2007]；3D 场景图谱系 Armeni 等 [Armeni et al., 2019]、Wald 等 [Wald et al., 2020]；Hydra [Hughes et al., 2022]（首个在线全分层、全局一致场景图，treewidth 界出处）。

- **多机协同**：分布式多机语义 SLAM Kimera-Multi [Tian et al., 2022]；分布式多类八叉树 ROAM [Asgharivaskasi et al., 2024]。

- **递进到开集**：开放词汇/开集语义见 [第 24 章](24_开放世界空间AI.md)；其几何骨架沿用本章。

## 本章与相邻章节的关系

| 章节 | 关系 | 本章如何衔接 |
|:---|:---|:---|
| [《数学基础》第 1 章](../数学基础/01_初识SLAM.md) 母方程 | [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 是物体因子的接驳口 | 物体观测残差 [式 (23.1)](#eq-semantic-obj-residual) 与之同形 |
| [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 因子图/优化 | 混合 MAP 的连续步用其 GN/iSAM2 | 离散-连续因子图建其上（[第 23.3 节](#sec-semantic-hybrid)） |
| [第 16 章](16_稠密建图.md) 稠密建图 | 二值 log-odds、隐式曲面、网格 | 多类 log-odds 是二值推广；形状表示同源 |
| [第 6 章](06_回环检测.md) 回环 | PGO 后端、语义辅助回环 | PGMO 化归 PGO（[式 (23.24)](#eq-semantic-pgmo-pgo)） |
| [第 18 章](18_学习赋能的SLAM.md) 学习赋能 | 语义前端（检测/分割）= 网络出观测 | 网络榨语义、几何后端融地图 |
| [第 22 章](22_动态与可变形SLAM.md) 动态可变形 | 语义助判动态实体 | 语义剔除/降权会动的物体 |
| [第 24 章](24_开放世界空间AI.md) 开放世界 | 闭集 $\to$ 开集递进 | 离散类别换连续语言特征（[第 23.6 节](#sec-semantic-closing)） |

> [!WARNING]
> **练习：本章习题**
>
> 1.  **（升维对照）**把 [《状态估计》表 9.3](../状态估计/02_批量最小二乘、递归与因子图.md#tab-factors) 的“观测/重投影因子”与本章 [式 (23.1)](#eq-semantic-obj-residual) 的物体观测因子并排，逐项说明：变量、观测 $\mathbf{z}_i$、残差函数 $\mathbf{h}_i$ 各自如何从“点路标”推广到“物体路标”。为什么说后端（[《状态估计》定理 9.4](../状态估计/02_批量最小二乘、递归与因子图.md#thm-fg-map)）一行都不用改？
>
> 2.  **（二次曲面因子）**从 [式 (23.7)](#eq-semantic-quadric-Qs) 出发，验证椭球的对偶 $\mathbf{Q}_s^{*}\propto\mathbf{Q}_s^{-1}$；再说明 [式 (23.9)](#eq-semantic-quadric-proj) 为何只能对*对偶*二次曲面（而非二次曲面本身）写出简洁的解析投影。
>
> 3.  **（右扰动雅可比）**沿 [第 23.2.3 节](#sec-semantic-object-quadric) 的推导，写出椭球因子残差 [式 (23.11)](#eq-semantic-quadric-residual) 对相机位姿 $\mathbf{T}$ 的右扰动雅可比 $\partial r_i/\partial\delta\boldsymbol\xi$ 的前两项；与 [第 5 章](05_视觉里程计.md) 重投影因子的位姿雅可比比较其结构相似处。
>
> 4.  **（二值是特例）**在 [式 (23.18)](#eq-semantic-logodds-vec)、[式 (23.19)](#eq-semantic-softmax)、[式 (23.20)](#eq-semantic-logodds-update) 中令 $K{=}1$，逐式验证它们分别退化为 [式 (16.32)](16_稠密建图.md#eq-dense-octo-logit)（logit）、sigmoid 与 [式 (16.33)](16_稠密建图.md#eq-dense-octo-logodds)（二值加性更新）。这说明二值占据建图是多类的什么？
>
> 5.  **（混合 MAP）**对 [例 23.1](#ex-semantic-objgraph) 的因子图，写出其离散-连续混合后验 [式 (23.13)](#eq-semantic-hybrid-factor) 的因子分解（标出哪些是纯连续、哪些是离散-连续因子）；再用 DC-SAM（[式 (23.16)](#eq-semantic-hybrid-dcsam)）给出一轮交替最小化的具体步骤。
>
> 6.  **（剪枝随 $K$）**解释为何多类八叉树的剪枝概率随类别数 $K$ *指数*下降；“只存最可能 $\bar K$ 类 $+$ others”为何能缓解，它牺牲了什么？（提示：联系 [式 (23.18)](#eq-semantic-logodds-vec) 与 [式 (16.35)](16_稠密建图.md#eq-dense-octo-clamp) 的 clamping。）
>
> 7.  **（PGMO 化 PGO）**说明 [式 (23.23)](#eq-semantic-pgmo) 三项中，为何第二、三项只优化平移就能把整体写成 [式 (23.24)](#eq-semantic-pgmo-pgo) 的经典 PGO；这与 [第 8.11.1 节](08_激光SLAM.md#sec-lidar-pgo) 的位姿图优化是否同一个求解器？
>
> 8.  **（分层与树宽）**用 [定义 23.2](#def-semantic-hier-graph) 验证 [图 23.2](#fig-semantic-scenegraph) 满足单亲/局部性/子节点不相交三条；再用 [式 (23.28)](#eq-semantic-treewidth) 论证：若每个房间内的物体子图是一棵树（树宽 $1$），整张场景图的树宽至多为多少？据此说明它为何可多项式时间推断（联系 [《状态估计》定理 9.5](../状态估计/02_批量最小二乘、递归与因子图.md#thm-elimination)）。
>
> 9.  **（闭集到开集）**本章只处理闭集语义。设想把 [定义 23.1](#def-semantic-object) 的物体路标推广到*开放词汇*：类别 $\sigma$ 该换成什么？[第 23.4.2 节](#sec-semantic-dense-voxel) 的 range-category 观测又该换成什么？（开放式思考，正式答案见 [第 24 章](24_开放世界空间AI.md)。）

[^1]: Handbook 源文此处有印刷笔误，首项印成 $\log\frac{p_t(m_i=0)}{p_t(m_i=0)}$ 之外又重复了一次 $m_i{=}0$；本书按多项式 logit 模型的标准定义改正：枢轴类自身对数比为 $0$，其余各类相对枢轴。
