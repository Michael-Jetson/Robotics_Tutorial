<a id="ch-learning"></a>
# 第 18 章　学习赋能的 SLAM

> 所属卷：[《SLAM与感知》](README.md) · 学习时代的 SLAM 与空间 AI

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。它们勾勒了本章——也是*学习时代*这一部——要回答的核心疑问。若已能流畅作答，可只速读本章的框架图与速查表；若卡住，正是本章要为你打通的。
>
> 1.  经典后端的母方程 $\arg\min_X\sum_k\|h_k(X_k)-\mathbf{z}_k\|^2_{\boldsymbol\Omega_k}$ 里，残差函数 $h_k$ 与权重 $\boldsymbol\Omega_k$ 是*谁*设计的？如果把它们交给一个神经网络去学，整套框架会塌掉吗？
>
> 2.  一个网络直接输入两张图、输出相对位姿 $\mathbf{T}\in\mathrm{SE}(3)$，听上去很美。可为什么这类“端到端回归位姿”往往*打不过*老老实实做几何的经典 SfM？问题出在哪一环？
>
> 3.  “可微分 BA”里那个 BA 还是你在 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 学的那个光束法平差吗？如果是，它怎么会“可微”——梯度要从 Gauss–Newton 的解*反向*穿回到网络权重，这一步凭什么算得动？
>
> 4.  DROID-SLAM 用稠密*光流*当中间表示、再交给 BA。为什么不让网络直接出深度和位姿，偏要绕一道光流？光流比位姿“好学”在哪里？
>
> 5.  DUSt3R 干脆把整条 SLAM 流水线（找对应、建因子图、解优化）压成*一次网络前向*，从两张*无标定无位姿*的图直接输出三维点云。这是否意味着因子图与 BA 被淘汰了？大场景重建里它还需要优化吗？

## 本章目标

学完本章，你应当能够：

1.  **说清**“学习赋能 SLAM”的统一立场——它*不*推翻 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的 MAP 母方程，而是把方程里的*残差* $\mathbf{e}_\theta$、*权重* $\boldsymbol\Sigma_\theta$、乃至*状态表示*（pointmap）换成可学习的，并据此把本章三条主线（替换组件、端到端可微分 BA、pointmap 全栈）排进同一坐标；

2.  **复述**用网络预测三维属性（单图深度、相对位姿、光度不确定性）增强经典 SLAM 的几条路径，并解释为何“位姿直接回归”不如把几何*嵌进*系统（D3VO/DVSO 的因子化思路）；

3.  **推导**把*光流*当视觉测量的因子图（[式 (18.8)](#eq-learn-flow-cost)）：由位姿与逆深度诱导的光流预测函数、以及“给定光流反解位姿与深度”的最小二乘——并说清它与 [第 5 章](05_视觉里程计.md) 重投影 BA 的同构关系；

4.  **解释**可微分 BA 的核心思想（用网络“塑造”代价函数 $J(\mathbf{x})=\|\mathbf{e}_\theta\|^2_{\boldsymbol\Sigma_\theta}$，[式 (18.9)](#eq-learn-diffba-cost)），并**看懂** DROID-SLAM 的迭代更新算子：相关金字塔 $\to$ Conv-GRU $\to$ 光流修正 $\delta\mathbf{f}$ 与置信 $w$ $\to$ 展开式 BA；其反传机理交给 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt)，本章只用其结论；

5.  **掌握** pointmap 范式（[式 (18.13)](#eq-learn-pointmap)）：DUSt3R 如何从无标定无位姿图像对回归同坐标系点图 $\mathbf{X}$ 与置信图，以及如何从点图下游恢复内参、相对位姿与多图全局对齐（仍是一个因子图！）；MASt3R 的匹配头与 SLAM 化；

6.  **辨析**三条主线的取舍与失效边界（端到端回归的泛化与累积、可微分 BA 的回环能力、pointmap 的两视局限与全局对齐成本），并把每条线*定位*回经典框架的哪一块。

### 本章知识导航

本章是全书“经典 $\to$ 学习”弧线（[《数学基础》第 1.7 节](../数学基础/01_初识SLAM.md#sec-intro-frontier)）的**桥梁**：前面整部 SLAM（[第 5 章](05_视觉里程计.md)、[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)、[第 6 章](06_回环检测.md)、[第 16 章](16_稠密建图.md)）把残差、权重、对应关系都*手工*设计好；本章问的是——*当这些手工件被神经网络逐步接管，因子图与 BA 还在不在？*答案是：在，而且成了*可微的一层*。我们沿“替换组件 $\to$ 端到端可微分 BA $\to$ pointmap 全栈”三级深入，深度学习介入得一级比一级彻底，却始终扣着同一条母方程。结构如下：

![示意图](assets/fig_learn_differentiable_layer.svg)

**推荐路径**：[第 18.1 节](#sec-learning-frame)（统一立场，把学习框进母方程）是全章的“锚”，任何读者都应先读；[第 18.2 节](#sec-learning-predict)（用网络预测深度/位姿/特征/光流增强经典系统）门槛最低，是替换组件这一级；[第 18.3 节](#sec-learning-diffba)（可微分 BA 与 DROID-SLAM）是全章理论核心，含光流因子图与迭代更新算子的完整解剖——其反传机理 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 已完整推导，这里只用结论；[第 18.4 节](#sec-learning-pointmap)（pointmap 范式）是介入最彻底的一级。带（选读）标记的 DPVO patch 图、MASt3R-SLAM 系统细节、近期趋势面向研究，可按需深读。

### 前置知识桥接

本章把前几部的工具与这一部的“学习”视角缝在一起，请先确认下列前置工具已经在手：

- **MAP 母方程与因子图**（[《数学基础》第 1.4.6 节](../数学基础/01_初识SLAM.md#sec-intro-two-views)、[《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)；[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)）：$\arg\min_X\sum_k\|h_k(X_k)-\mathbf{z}_k\|^2_{\boldsymbol\Omega_k}$ 是本章一切“学习层”的接驳口——可微分 BA 只是把 $h_k,\boldsymbol\Omega_k$ 换成网络，pointmap 全局对齐仍是它的一个实例。

- **重投影误差与 BA**（[第 5.4.3 节](05_视觉里程计.md#sec-vo-pnp-ba)、[《状态估计》第 19.8 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-ba)）：本章的“光流因子”与重投影因子同构（都是“把三维结构按位姿投到像平面、比对观测”），[式 (18.7)](#eq-learn-flow-pred) 的光流预测函数即重投影之差。

- **光流与直接法**（[第 5.6 节](05_视觉里程计.md#sec-vo-flow)、[第 5.7 节](05_视觉里程计.md#sec-vo-direct)）：经典 Lucas–Kanade 把光流写成灰度不变下的优化；本章的 RAFT 把它换成“相关体 $+$ 迭代更新”的学习器，是 [第 5.6 节](05_视觉里程计.md#sec-vo-flow) 的网络化升级。

- **可微优化（双层优化 / 隐式微分 / HVP）**（[《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt)）：**本章最关键的前置**。“梯度如何从 BA 的最优解反传回网络权重”——展开式微分、隐函数定理、海森-向量积——已在那里完整推导。本章只取用这套通用机理的结论、在用到处 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 引过去，聚焦“BA 作为一层”在 SLAM 架构里怎么搭。

- **深度地点识别**（[第 6.10 节](06_回环检测.md#sec-loop-dl)）：那里已讲过 NetVLAD、并点到位姿回归（PoseNet 类）用于*重定位/回环*；本章补的是位姿回归用于*里程计*时的累积误差。

- **单目稠密与深度滤波**（[第 16.2.4 节](16_稠密建图.md#sec-dense-depth-filter)）：本章的学习式单图深度与多视稠密，可与那里的概率深度滤波对照——“学习式稠密”某种意义上是“把逐像素深度滤波器换成一个在海量数据上训练过的网络”。

### 如果跳过本章会怎样

- 你会看到 DROID-SLAM、DPVO、DUSt3R/MASt3R 这些近年在各大基准上领跑的系统，却以为它们是与经典 SLAM *无关*的“另一套深度学习”，从而既学不会把网络*接进*自己的因子图，也读不懂它们其实仍在解 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的母方程；

- 在后续各章——动态与可变形（[第 22 章](22_动态与可变形SLAM.md)）、度量-语义（[第 23 章](23_度量-语义SLAM.md)）、开放世界（[第 24 章](24_开放世界空间AI.md)）——你会反复遇到“网络出残差 / 网络出特征 / 网络出表示”的套路；本章是这一整部的*方法论入口*，跳过它，后面每章都要从头解释“学习怎么接进几何”。

> [!NOTE]
> **注**
>
> **本章记号与约定.** 本章在前几部记号上新增一层“学习层”符号，并*严格避让*全书已占用者，登记如下。 **网络**统一记 $f_\theta$（下标 $\theta$ 为可学习参数；与 [第 6.10 节](06_回环检测.md#sec-loop-dl) 的 NetVLAD 描述子记法一致）；网络产出的*学习式残差*记 $\mathbf{e}_\theta$、*学习式协方差/信息*记 $\boldsymbol\Sigma_\theta$（与全书 $\boldsymbol\Sigma/\boldsymbol\Omega=\boldsymbol\Sigma^{-1}$ 同体系，只是由网络给出）。 **相机位姿**沿用 $\mathbf{T}\in\mathrm{SE}(3)$ 与*本书帧下标* $\mathbf{T}_{ij}$（把 $j$ 系坐标变到 $i$ 系；**Handbook 原文的上下标式 $\mathbf{T}_i^j$ 一律改写为本书下标式**，见 [《主要符号与记号约定》](../前言与记号约定/02_主要符号与记号约定.md#ch-notation)）；扰动**以右扰动为主线** $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$（局部参数化，正合 [《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）。 **逆深度**沿用 $\rho_{\mathrm{inv}}=1/d$（[第 16.2.4 节](16_稠密建图.md#sec-dense-depth-filter)），稠密深度图记 $\mathbf{d}$。 **光流场**记 $\mathbf{f}^{\mathrm{flow}}$、其网络修正量记 $\delta\mathbf{f}$、逐像素*置信权重*记 $w$（**注意**：本书 [第 16 章](16_稠密建图.md) 用 $\mathbf{f}$ 表“单位视线方向”、$\mathbf{w}$ 表过程噪声，故本章光流一律带上标 $^{\mathrm{flow}}$、置信权重用标量 $w_{ij}$ 并组成对角阵 $\boldsymbol\Sigma_{ij}^{-1}=\mathrm{diag}\,w_{ij}$ 以避歧义）。 **pointmap（点图）**记 $\mathbf{X}\in\mathbb{R}^{W\times H\times 3}$（一张二维像格上每点配一个三维坐标），其逐像素*置信图*记 $\mathbf{C}$；$\mathbf{X}^{m}$ 读作“在 $m$ 号相机坐标系下表达的点图”。 **相关体**记 $\mathbf{C}^{\mathrm{corr}}$（与置信图 $\mathbf{C}$ 区分）。帧图（frame graph）记 $\mathcal{G}=(\mathcal V,\mathcal E)$，与因子图同构。投影/反投影记 $\boldsymbol\pi,\boldsymbol\pi^{-1}$（[第 1 章](01_相机模型.md)）。

<a id="sec-learning-frame"></a>
## 统一立场：把学习框进母方程
深度学习在图像分割、光流、蛋白质结构预测上的成功，靠的是“大规模标注数据 $+$ 高度过参数化的网络 $+$ 强表示”，从输入直接学到标签的映射 [Teed et al., 2026]。一个自然的问题是：能不能把这套成功搬到 SLAM？最朴素的想法是“端到端”——让一个网络输入视频、直接输出轨迹和地图。但只要回到母方程，就会看清：这既不必要，也不是最好的切入点。回忆 [《数学基础》第 1.4.6 节](../数学基础/01_初识SLAM.md#sec-intro-two-views) 推出的、贯穿全书后端的**MAP 母方程**（[《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)）：现代 SLAM 的后端，本质上是在因子图上解一个非线性最小二乘

<a id="eq-learn-mother"></a>

$$
X^\star=\arg\min_X\ \sum_{i} \big\|\mathbf{e}_i(\mathbf{x}_i)\big\|_{\boldsymbol\Sigma_i^{-1}}^2,
  \qquad \mathbf{e}_i(\mathbf{x}_i)=\mathbf{z}_i-\mathbf{h}_i(\mathbf{x}_i), \tag{18.1}
$$

其中 $\mathbf{e}_i$ 是“世界模型与观测之差”的*残差*（特征点法里它是重投影误差、直接法里是光度误差，[第 5 章](05_视觉里程计.md)），$\boldsymbol\Sigma_i$ 是它的*权重*（信息矩阵 $\boldsymbol\Sigma_i^{-1}$，[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)）。整本书前半部，测量函数 $\mathbf{h}_i$ 与权重 $\boldsymbol\Sigma_i$ 都是*人*根据几何与传感器物理*手工*写下的。

> [!TIP]
> **洞见：本章的统一立场——一句话**
>
> **“学习赋能 SLAM”不是推翻 [式 (18.1)](#eq-learn-mother)，而是把方程里手工设计的几样东西逐一交给网络去学：**残差 $\mathbf{e}_i\!\to\!\mathbf{e}_\theta$、权重 $\boldsymbol\Sigma_i\!\to\!\boldsymbol\Sigma_\theta$、对应关系（数据关联）、乃至*状态表示本身*（从“位姿 $+$ 路标”换成 pointmap）。介入越深，被网络接管的部分越多，但*优化即推断*这条主干始终未变——因子图与 BA 不仅没被淘汰，反而成了网络可以*反向传播穿过*的一层。本章三节正是按“介入深度”递增排列的。

**三级介入，一条母方程。** [表 18.1](#tab-learn-spectrum) 把本章三条主线放进同一坐标：它们的差别只在“母方程的哪些零件被网络接管”。这张表就是本章的地图。

<a id="tab-learn-spectrum"></a>

*表 18.1：学习赋能 SLAM 的三级介入：被网络接管的母方程零件*

<table>
<thead>
<tr>
<th style="text-align: left;">介入级别</th>
<th style="text-align: left;">网络接管了什么</th>
<th style="text-align: left;">母方程怎么变</th>
<th style="text-align: left;">本章</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;"><strong>替换组件</strong><br />
（最浅）</td>
<td style="text-align: left;">单图深度、相对位姿、特征/描述子、光流——当作<em>额外观测</em>或更好的对应</td>
<td style="text-align: left;">在 [式 (18.1)](#eq-learn-mother) 里<em>新增因子</em>（深度因子、位姿因子）或替换 $\mathbf{z}_i$（学习式光流/匹配作测量）</td>
<td style="text-align: left;">[第 18.2 节](#sec-learning-predict)</td>
</tr>
<tr>
<td style="text-align: left;"><strong>可微分 BA</strong><br />
（端到端）</td>
<td style="text-align: left;">残差 $\mathbf{e}_\theta$ 与协方差 $\boldsymbol\Sigma_\theta$ 一起由网络给出；优化层<em>可反传</em>、端到端训练</td>
<td style="text-align: left;">$J(\mathbf{x})=\|\mathbf{e}_\theta(\mathbf{z},\mathbf{x})\|^2_{\boldsymbol\Sigma_\theta(\mathbf{z},\mathbf{x})}$（[式 (18.9)](#eq-learn-diffba-cost)）；网络“塑造”代价地形</td>
<td style="text-align: left;">[第 18.3 节](#sec-learning-diffba)</td>
</tr>
<tr>
<td style="text-align: left;"><strong>pointmap 全栈</strong><br />
（最深）</td>
<td style="text-align: left;">连<em>状态表示</em>都换：一次前向从无标定无位姿图像直出三维点图</td>
<td style="text-align: left;">因子图被压进网络；但多图拼接<em>仍要</em>一个全局对齐因子图（[式 (18.15)](#eq-learn-pointmap-align)）</td>
<td style="text-align: left;">[第 18.4 节](#sec-learning-pointmap)</td>
</tr>
</tbody>
</table>

> [!CAUTION]
> **陷阱：把“学习式 SLAM”当成“扔掉几何、纯靠网络”**
>
> 最常见的误解，是以为深度学习要把 [第 5 章](05_视觉里程计.md)、[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的对极几何、三角化、BA 统统替换成一个黑箱网络。事实恰相反：本章最成功的几个系统（DROID-SLAM、DUSt3R/MASt3R）都*保留*了几何核心——前者把 BA 做成可微的一层、后者在多图重建时又退回因子图全局对齐。**几何不是被学习取代，而是被学习*包裹***：网络负责它擅长的（从像素里榨出鲁棒的对应、深度、置信），几何负责它擅长的（用刚体约束把这些证据*一致地*融成轨迹与地图）。读本章时，每遇到一个系统，先问一句：*它把母方程的哪个零件换成了网络？几何核心还在哪里？*

**端到端直接回归位姿，系统性地不如把几何嵌进系统。** 也有人确实尝试过最激进的路线——网络直接输入视频、回归整条轨迹。本章 [第 18.2 节](#sec-learning-predict) 会看到，这类方法（PoseNet/DeepVO 一系）虽可行，却*系统性地打不过*把几何嵌进系统的做法 [Teed et al., 2026]。直觉上的原因，正是本书一以贯之的立场：几何约束（对极、刚体、投影）是*免费的、精确的先验*，硬要网络从数据里把它们“重新学一遍”，既浪费样本、又难泛化。所以本章真正的主角，是*把几何留在环里、让网络只补它补得最好的那块*——这也解释了为何介入最浅的“替换组件”和介入最深的“pointmap”都没有丢掉因子图。

<a id="sec-learning-predict"></a>
## 替换组件：用网络预测深度、位姿、特征与光流
介入最浅的一级，是*保留*经典流水线、只把其中某个手工模块换成网络。换法又分两类：(i) 让网络直接预测*三维属性*（深度、位姿），当作母方程的*额外因子*或初值（本节前半）；(ii) 让网络预测更鲁棒的*观测*（特征、匹配、光流），即母方程里的 $\mathbf{z}_i$（本节后半）。后者往往比前者更可靠——道理我们在 [第 18.1 节](#sec-learning-frame) 已点破：让网络补它擅长的（从像素榨证据），把几何留在环里。

<a id="sec-learning-depth"></a>
### 学习式深度：抵御单目尺度漂移
**从单图回归深度。** 给定海量“图像-深度”配对（来自深度相机、激光雷达，或渲染引擎合成的三维数据集），网络可学到从单张图像到稠密深度图的映射 $f_\theta:\;I\mapsto\mathbf{d}$ [Teed et al., 2026]。这一思路自 Eigen 等 [Eigen et al., 2014] 用卷积网络首次实现以来持续演进；现代单图深度网络多用预训练的视觉 Transformer（ViT，[第 18.4 节](#sec-learning-pointmap) 还会再遇到它）做主干、配卷积解码器上采样，并在二十余个真实与合成数据集的并集上训练以求泛化 [Ranftl, 2021]。

**单目 SLAM 需要它来钉住尺度。** 回忆 [《数学基础》定理 1.2](../数学基础/01_初识SLAM.md#thm-intro-scale)：单目 SLAM 有*尺度不确定性*，且单纯靠视差恢复的尺度会随里程*漂移*。若网络能直接给出*度量*深度（带真实单位的米），就能用它*钉住*尺度——把“预测深度”与“SLAM 解出的深度”的一致性写成母方程里的*一个深度因子*，迫使单目重建不再漂移 [Teed et al., 2026]。这也正是 [第 18.3 节](#sec-learning-diffba) 里 DROID-SLAM 推广到 RGB-D 时所加的那个深度因子（[式 (18.11)](#eq-learn-droid-rgbd)）的雏形——只不过那里的“深度”来自传感器，这里来自网络。除抵御尺度漂移外，深度先验还能增强系统在*纯旋转*、*相机参数突变*、*动态物体*等经典退化情形下的鲁棒性，避免跟踪失败。

**从稀疏到稠密：代价体与动态掩膜（选读）。** 特征点法的重建是*稀疏*的，弱纹理处几乎没有点。要补成稠密，最直接是为每帧预测稠密深度、再用 SLAM 位姿把所有像素抬进三维累积。但单图深度网络逐帧预测会在相邻帧间*几何不一致*，且动态物体会在静态重建里拖出“鬼影”。一种代表性补救（如 MonoRec [Wimbauer et al., 2021]）是：为每帧 $I_t$ 沿邻帧聚合一个*代价体*（cost volume）$C_t(\rho_{\mathrm{inv}})$——在若干离散（逆）深度上比对各像素的光度一致性，给网络更多多视上下文以产出几何一致的深度；同时另起一个*掩膜网络*从代价体预测*运动物体分割*，把动态像素在抬入三维时剔除。这其实是把 [第 16.2.4 节](16_稠密建图.md#sec-dense-depth-filter) 的“多视深度估计 $+$ 外点剔除”整体网络化了。更进一步，有方法（如 BTS）不预测深度图而预测*体积密度场* $\phi(\mathbf{x}):\mathbb{R}^3\to\mathbb{R}^+$——给相机视锥内任一点一个密度，连*遮挡背后*的区域也补全；从密度场经体渲染即可合成新视角。体渲染的积分形式本书已在 [第 16.10.1 节](16_稠密建图.md#sec-dense-radiance-nerf) 给出，此处只取其“稠密化”用途。

<a id="sec-learning-pose"></a>
### 学习式位姿回归：为何不如把几何嵌进系统
**两视位姿回归及其误差累积。** 对称地，网络也能接收一对图像 $I_1,I_2$、直接回归相对位姿 $\mathbf{T}_{12}=f_\theta(I_1,I_2)\in\mathrm{SE}(3)$。训练时以真值位姿 $\mathbf{T}_{12}^\star$ 监督，损失取*本书右扰动度量*下两位姿之差（把 Handbook 原文抽象的 $\|(\mathbf{T}_1^2)^{-1}\mathbf{T}_1^{2\star}\|$ 落到本书记号）：

<a id="eq-learn-pose-loss"></a>

$$
\mathcal{L}_{\mathrm{pose}}
  =\big\|\,\mathrm{Log}\!\big(\mathbf{T}_{12}^{-1}\,\mathbf{T}_{12}^{\star}\big)\big\|^2,
  \qquad \mathbf{T}_{12}=f_\theta(I_1,I_2), \tag{18.2}
$$

其中 $\mathrm{Log}:\mathrm{SE}(3)\to\mathbb{R}^6$ 把“预测与真值之差”这个相对位姿拉回李代数度量（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）；也可只罚旋转角或四元数距离。把相邻帧的相对位姿*链式相乘*即得整条轨迹。这正是 [第 6.10 节](06_回环检测.md#sec-loop-dl) 点到的*位姿回归*一系（PoseNet 类）——那里点的是它*用于重定位*；这里补它*用于里程计*时的要害。DeepVO 则把它推广到*序列*。

> [!TIP]
> **洞见：位姿回归用于里程计的累积病，与经典漂移同源**
>
> 两视回归的相对位姿误差，会沿链式相乘*累积*成长程漂移——这与 [《数学基础》例 1.1](../数学基础/01_初识SLAM.md#ex-intro-drift) 里经典 VO 的“一度之差”*同源*：都是“相邻估计独立、误差只进不出”。补救之一是用*循环网络*（DeepVO 的 LSTM）输入一*段*帧、输出一*段*位姿，让网络隐式记住更长历史；另一是给输入补上预测光流与内参（TartanVO）以改善泛化。但即便如此，**直接回归位姿仍系统性地不如把几何深植于系统的经典 SfM/SLAM** [Teed et al., 2026]：几何约束（对极、投影）是精确的免费先验，硬让网络从数据里重学既费样本又难泛化，且这类网络易*过拟合*训练分布。这条经验，正是 [第 18.1 节](#sec-learning-frame) “把几何留在环里”立场的实证，也直接催生了下一级——可微分 BA：与其让网络*替代*几何，不如让网络为几何*供给更好的证据*。

**自监督：用视图合成代替三维真值。** 监督深度/位姿都需三维真值，未必易得。一条绕开真值的路是*视图合成*（view synthesis）自监督 [Godard, 2017; Zhou et al., 2017]：给定 $I_1,I_2$ 与相对位姿 $\mathbf{T}_{12}$、深度图 $\mathbf{d}$，可把 $I_2$ 的像素*反向映射*（warp）到 $I_1$ 视角。记投影 $\boldsymbol\pi$、反投影 $\boldsymbol\pi^{-1}$（[第 1 章](01_相机模型.md)），像素 $\mathbf{x}^1$（深度 $d^1$）在 $I_2$ 里的对应是

<a id="eq-learn-warp"></a>

$$
\mathbf{x}^2=\boldsymbol\pi\!\big(\mathbf{T}_{21}\,\boldsymbol\pi^{-1}(\mathbf{x}^1,d^1)\big)
  =\omega_{1\to2}(\mathbf{x}^1,d^1), \tag{18.3}
$$

于是到 $I_2$ 里按这个坐标取样，就合成出第 $1$ 视角下的图 $\tilde I_1(\mathbf{x})=I_2\big(\omega_{1\to2}(\mathbf{x},\mathbf{d}_1(\mathbf{x}))\big)$（$\mathbf{d}_1$ 是 $I_1$ 视角的深度，$I_2(\cdot)$ 取*双线性插值*），光度损失比对 $\tilde I_1$ 与 $I_1$。双线性插值对像素坐标*局部可微*，故合成图对深度与位姿可导——把“合成图与真实图的光度差”当损失，就能*无三维真值*地联合训练深度网与位姿网。注意 [式 (18.3)](#eq-learn-warp) 与 [第 5.7 节](05_视觉里程计.md#sec-vo-direct) 直接法的*光度残差*是同一个 warp，只是这里用它训网络、那里用它估运动。

**把网络预测“因子化”进直接法：DVSO 与 D3VO。** 比“纯回归”更有效的用法，是把网络预测*当作因子*接进经典系统。本书直述两种代表方法。*其一*，把视图合成自监督训出的*单目深度*加进直接法 VO（如 DSO，[第 5.7 节](05_视觉里程计.md#sec-vo-direct)）：在代价里添一项“鼓励 SLAM 深度贴合网络深度”的因子，单目系统由此获得近乎双目的精度与*度量尺度*（DVSO 称之“虚拟双目”——网络替单目“幻视”出第二个相机） [Yang et al., 2018]。*其二*，更进一步把*深度、相对位姿与光度不确定性*三样一起作为因子接进系统（D3VO [Yang et al., 2020]）：真实世界的光度一致性对*非朗伯面*（金属、玻璃）不成立，显式建模反射代价太高；于是训一个网络预测“哪里的颜色跨帧可靠”，把不可靠处的光度残差*降权*——这恰是给母方程的权重 $\boldsymbol\Sigma_i$ 注入*学习式*的逐像素不确定性，已经一只脚踏进了下一节的“可微分 BA”。

> [!TIP]
> **洞见：降权非朗伯面 $=$ 学习式鲁棒核**
>
> D3VO 用网络预测光度不确定性、再据此给残差降权，与 [《状态估计》第 19.11 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 的*鲁棒核*（M-估计）异曲同工：鲁棒核按*残差大小*自适应降权（“看上去像外点就少信”），D3VO 则按*网络对该像素的信心*降权（“网络觉得这里颜色不可靠就少信”）。前者是*手工设计*的权函数、后者是*从数据学*的权函数——又一次印证本章主线：母方程的零件（这里是权重 $\boldsymbol\Sigma_i$）正被逐个换成可学习的。

<a id="sec-learning-feature"></a>
### 学习式特征与匹配：升级母方程里的对应关系
**学习关键点与描述子。** 特征点法（[第 5.1 节](05_视觉里程计.md#sec-vo-feature)）靠手工检测子（FAST/Harris）找关键点、手工描述子（ORB/BRIEF）做匹配。网络可*同时*学这两件事：如 SuperPoint [DeTone et al., 2018] 用一个卷积网络既*检测*显著点、又给每个点*赋*描述子；通常以*对比损失*训练——让匹配点的描述子相近、非匹配点的相远。训好后即可*即插即用*地替换经典前端的特征模块，在弱纹理、强光照变化下往往更鲁棒。这与 [第 6.10 节](06_回环检测.md#sec-loop-dl) 的 NetVLAD 同属“学习式视觉表示”，只是那里学*全图*描述子做地点识别、这里学*局部*描述子做几何匹配。

**学习匹配：注意力出分配矩阵。** 给定两图的关键点集，匹配本身也能交给网络。SuperGlue [Sarlin et al., 2020] 用*自注意力*（图内点互相看）与*交叉注意力*（跨图点互相看）反复更新每个关键点的特征向量，最后输出一个*分配矩阵*——每个点匹配到另一图各点（外加一个“不匹配”列）的似然；LightGlue [Lindenberger et al., 2023] 在精度与速度上进一步改良。它们的共性，是把“匹配”从硬性的最近邻搜索，升级为*可学习、带全局上下文*的软分配。

**无检测器稠密匹配。** SuperGlue/LightGlue 仍受限于*稀疏*关键点，弱纹理处可匹配的点本就少。LoFTR [Sun et al., 2021] 干脆*不检测关键点*，直接在稠密特征格上做自/交叉注意力、产出*稠密*匹配（先在粗分辨率匹配、再在细分辨率精化以省算力）。无论稀疏还是稠密，这些网络产出的匹配都可*直接*当作母方程里的视觉测量 $\mathbf{z}_i$ 及其因子——几何后端*原样不动*，只是拿到了更干净的对应。

<a id="sec-learning-flow"></a>
### 学习式光流：RAFT 作为 DROID 的基石
**光流即逐像素运动，可当视觉测量。** 光流（optical flow）是匹配的“稠密极限”——估计一对帧间*每个像素*的运动，得到一个流场 $\mathbf{f}^{\mathrm{flow}}$。这个流场可直接当作因子图 SLAM 的视觉测量（[第 18.3 节](#sec-learning-diffba) 正是这么用的）。经典上，光流被写成“数据项（视觉相似）$+$ 正则项（运动平滑）”的优化（[第 5.6 节](05_视觉里程计.md#sec-vo-flow) 的 Lucas–Kanade 即一例）；近年学习式光流后来居上，其中 RAFT [Teed et al., 2020] 因是 DROID-SLAM 的基石，值得作为“学习式光流”的样板拆开看。

**RAFT 的三个关键部件：相关体、查找、迭代更新。** RAFT 巧妙地把深度学习与“一阶迭代优化”的思想缝在一起，三个关键件如下 [Teed et al., 2020]：

*（1）相关体（correlation volume）。*先用一对残差网络把两图编码成低分辨率特征图（默认 $1/8$ 分辨率）。设 $g_\theta(I_1),g_\theta(I_2)$ 为两图特征，对*所有*像素对取内积，得一个四维相关体

<a id="eq-learn-raft-corr"></a>

$$
\mathbf{C}^{\mathrm{corr}}_{ijkl}
  =\big\langle g_\theta(I_1)_{ij},\ g_\theta(I_2)_{kl}\big\rangle
  =\sum_m g_\theta(I_1)_{ijm}\,g_\theta(I_2)_{klm}, \tag{18.4}
$$

它一次性算出“$I_1$ 每点与 $I_2$ 每点的视觉相似度”（实现上是一次 GPU 友好的矩阵乘）。相关体本身形如 $h\times w\times h\times w$（$h,w$ 为特征图边长，即输入的 $1/8$）。再对其*后两维*（$I_2$ 一侧）反复平均池化，堆成 $4$ 级多分辨率*相关金字塔* $\{\mathbf{C}^{\mathrm{corr},0},\dots,\mathbf{C}^{\mathrm{corr},3}\}$，其中第 $l$ 级 $\mathbf{C}^{\mathrm{corr},l}$ 形如 $h\times w\times \tfrac{h}{2^l}\times\tfrac{w}{2^l}$——*只缩 $I_2$ 一侧、保 $I_1$ 全分辨率*，于是同一像素既能借细层看清小位移、又能借粗层覆盖大位移。

*（2）查找算子（lookup）。*给定*当前*光流估计 $\mathbf{f}^{\mathrm{flow}}$，对 $I_1$ 中像素 $(u,v)$ 先算其在 $I_2$ 的估计对应 $(u',v')=(u,v)+\mathbf{f}^{\mathrm{flow}}(u,v)$，再以 $(u',v')$ 为心、取一个半径 $r$（超参）的*邻域网格*

<a id="eq-learn-raft-lookup"></a>

$$
N(u',v')=\big\{\,(u'+\Delta u,\ v'+\Delta v)\ \big|\ \Delta u,\Delta v\in\{-r,\dots,r\}\,\big\}, \tag{18.5}
$$

即一张 $(2r+1)\times(2r+1)$ 的整数偏移格。用它在最细层 $\mathbf{C}^{\mathrm{corr},0}$ 上*双线性插值*采样；在第 $l$ 粗层则换用按比例缩放、以 $N(u'/2^l,\,v'/2^l)$ 为心的网格采样。把各层采到的相关特征*拼接*成一个向量——它就是“当前流估计下，这块邻域的视觉证据长什么样”，并因金字塔多层并采，*同时*握有小位移的细节与大位移的概览。

*（3）迭代更新算子（update operator）。*从零流场 $\mathbf{f}^{\mathrm{flow},0}=\mathbf{0}$ 出发，反复用一个*权重共享*的卷积 GRU 更新流场。每步取用四样——上一步隐状态、上下文特征、当前流估计、查找来的相关特征——输出流场的*增量* $\delta\mathbf{f}$，叠加得下一步：

<a id="eq-learn-raft-iter"></a>

$$
\mathbf{f}^{\mathrm{flow},k+1}=\mathbf{f}^{\mathrm{flow},k}+\delta\mathbf{f}^{k}. \tag{18.6}
$$

卷积让信息在图像上空间传播，权重共享与有界激活鼓励迭代收敛到一个*不动点*。

> [!TIP]
> **洞见：RAFT $=$“学过的”迭代优化器**
>
> [式 (18.6)](#eq-learn-raft-iter) 这种“当前估计 $\to$ 算增量 $\to$ 更新”的循环，与本书一以贯之的迭代优化（GN/LM 每步算 $\Delta\mathbf{x}$ 再更新，[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)）*形式完全一致*——区别在增量怎么来：GN 由解析雅可比与正规方程算出，RAFT 由一个*学过怎么走*的 GRU 直接输出。可以说 RAFT 是一台“从数据里学到了下降方向”的迭代优化器。正因这种“迭代更新”的骨架与 BA 的“迭代求解”天然合拍，下一节 DROID-SLAM 才能把 RAFT 的更新算子与一个*真正的* BA 优化层无缝串起来——这是从“替换组件”跨入“可微分 BA”的关键一跃。

<a id="sec-learning-diffba"></a>
## 可微分光束法平差与 DROID-SLAM
这是本章理论的核心，也是“经典 $\to$ 学习”缝合得最紧的一节。[第 18.2 节](#sec-learning-predict) 的“替换组件”有一处弱点：各模块*各自*训练，前一模块的误差会传给后一模块、层层放大——光流网络是按“光流准不准”训的，并不直接对“位姿准不准”负责 [Teed et al., 2026]。治本之道，是把*优化层本身*（BA）做成网络的一层、让监督信号从最终的位姿误差*反向穿过*它，端到端地把整条链一起训出来。本节先把“光流当测量”的因子图写清楚（[第 18.3.1 节](#sec-learning-diffba-flow)），再点出“可微分 BA”的核心思想（[第 18.3.2 节](#sec-learning-diffba-core)），最后解剖 DROID-SLAM 怎么用它（[第 18.3.3 节](#sec-learning-diffba-droid)）。

<a id="sec-learning-diffba-flow"></a>
### 光流即测量：与重投影 BA 同构的因子图
**由位姿与逆深度诱导的光流。** 先看几何方向：*静态*场景里，一对帧间的光流完全由*深度与相对位姿*决定。设两帧 $I_i,I_j$ 位姿为 $\mathbf{T}_{wi},\mathbf{T}_{wj}$（相机到世界，本书下标式）。像素 $(u,v)$ 配深度 $d$，先反投影到三维、再变到 $j$ 系、最后投到 $j$ 的像平面，与原像素之差即*诱导光流*：

<a id="eq-learn-flow-pred"></a>

$$
\mathbf{h}_{ij}(\mathbf{T}_{wi},\mathbf{T}_{wj},\mathbf{d}_i)
  =\boldsymbol\pi\!\Big(\mathbf{T}_{ji}\,\boldsymbol\pi^{-1}(u,v,\mathbf{d}_i)\Big)-\begin{bmatrix}u\\v\end{bmatrix},
  \qquad \mathbf{T}_{ji}=\mathbf{T}_{wj}^{-1}\,\mathbf{T}_{wi}, \tag{18.7}
$$

这里 $\boldsymbol\pi,\boldsymbol\pi^{-1}$ 已重载为作用在整张 $h\times w$ 像格上的稠密版本，$\mathbf{d}_i$ 是一张稠密（逆）深度图。把 [式 (18.7)](#eq-learn-flow-pred) 与 [第 5.4.3 节](05_视觉里程计.md#sec-vo-pnp-ba) 的重投影模型并排：重投影 BA 把*路标点*按位姿投到像平面、比对*观测像素*；这里把*深度图抬出的点*按相对位姿投到另一帧、比对*光流*。**两者是同一件事的两种记法**——都是“用位姿与结构预测一个像平面量、再与观测作差”。

**给定光流，反解位姿与深度。** 有了预测函数，就能反过来用因子图*求解*：取一组帧 $\{I_1,\dots,I_n\}$，建*帧图* $\mathcal{G}$——边 $(i,j)\in\mathcal{E}$ 表示我们对帧 $i,j$ 间有一个光流测量 $\mathbf{z}_{ij}$（每条边生一个因子）。状态是所有位姿 $\{\mathbf{T}_{wi}\}$ 与稠密深度图 $\{\mathbf{d}_i\}$。把“状态应诱导出的光流”与“观测到的光流”之差写成最小二乘，即得*光流因子图*的代价

<a id="eq-learn-flow-cost"></a>

$$
J(\mathbf{x})
  =\sum_{(i,j)\in\mathcal{E}}
  \big\|\,\mathbf{z}_{ij}-\mathbf{h}_{ij}(\mathbf{T}_{wi},\mathbf{T}_{wj},\mathbf{d}_i)\,\big\|_{\boldsymbol\Sigma_{ij}^{-1}}^2. \tag{18.8}
$$

这*正是* [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 母方程的一个实例（残差 $\mathbf{e}_{ij}=\mathbf{z}_{ij}-\mathbf{h}_{ij}$），其因子图每个因子牵三个变量：源帧位姿、目标帧位姿、源帧深度（[图 18.1](#fig-learn-flowgraph)）。两点参数化沿用全书约定：深度用*逆深度* $\rho_{\mathrm{inv}}$（[第 16.2.4 节](16_稠密建图.md#sec-dense-depth-filter)，使代价更接近二次、局部近似更好），位姿用*右扰动*局部参数化 $\mathbf{T}_{wi}\,\mathrm{Exp}(\delta\boldsymbol\xi_i)$（[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）。

<a id="fig-learn-flowgraph"></a>

![图 18.1](assets/fig_learn_flowgraph.svg)

*图 18.1：光流因子图（仿  [Teed et al., 2026; Teed et al., 2021] 重绘）。圆圈为变量（位姿 $\mathbf{T}_{wi}$、稠密深度图 $\mathbf{d}_i$），黑方块为光流因子——每条帧图边生一个因子，牵*源位姿、目标位姿、源深度*三者，残差为“诱导光流 [式 (18.7)](#eq-learn-flow-pred) 与观测光流之差”。实线为时序相邻边，虚线为帧间光流距离小于阈值时加入的长程边（中距回环，[第 18.3.3 节](#sec-learning-diffba-droid)）。它是 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 母方程在“光流测量”下的实例。*

**绕一道光流比直接回归位姿更好学、也更好泛化。** [式 (18.8)](#eq-learn-flow-cost) 解答了本章前置自测的第 4 问。直接回归位姿（[第 18.2.2 节](#sec-learning-pose)）要网络从零学会多视几何（深度、位姿、内参怎样耦合），*难学又难泛化*；而光流是*逐像素的局部对应*，只关乎“这块纹理移到哪了”，远比全局位姿*好学、好泛化* [Teed et al., 2026]。把好学的光流交给网络、把多视几何交给 [式 (18.8)](#eq-learn-flow-cost) 的 BA——*各司其职*，正是 DROID-SLAM 取胜的关键设计。

<a id="sec-learning-diffba-core"></a>
### 可微分 BA 的核心思想：让网络“塑造”代价地形
**把残差与权重都交给网络。** [式 (18.8)](#eq-learn-flow-cost) 里测量 $\mathbf{z}_{ij}$ 是网络给的、权重 $\boldsymbol\Sigma_{ij}$ 还是手工的。可微分 BA 把*这两样都*交给网络：定义一个网络 $\mathbf{e}_\theta$，接收当前状态 $\mathbf{x}$（位姿等）与测量 $\mathbf{z}$（图像等），*同时*输出残差向量与（参数化的）协方差，把母方程写成

<a id="eq-learn-diffba-cost"></a>

$$
\boxed{\;J(\mathbf{x})=\big\|\,\mathbf{e}_\theta(\mathbf{z},\mathbf{x})\,\big\|_{\boldsymbol\Sigma_\theta(\mathbf{z},\mathbf{x})}^{2}\;} \tag{18.9}
$$

对比 [式 (18.1)](#eq-learn-mother)：经典后端*手工*写 $\mathbf{e}_i,\boldsymbol\Sigma_i$，这里让网络 $\mathbf{e}_\theta,\boldsymbol\Sigma_\theta$ 去*塑造*整个代价地形——网络可以决定“信哪个残差、信多少”，把优化的极小值*往对的地方挪*。这是 [表 18.1](#tab-learn-spectrum) 中“可微分 BA”一级的数学核心，也是本章统一立场（残差 $+$ 权重换成可学的）最直白的体现。BANet [Tang et al., 2019] 是把 BA 接进端到端可训练架构的早期代表（它在网络抽取的特征图上定义光度误差）。

**梯度如何穿过优化层：机理见 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt)。** 要端到端训练，就得让损失对网络参数 $\theta$ 的梯度*穿过* [式 (18.9)](#eq-learn-diffba-cost) 的优化层——也就是求“BA 最优解 $\mathbf{x}^\star$ 如何随网络输出（残差/权重）而变”，再链式回传到 $\theta$。**这套“梯度如何穿过一个优化层”的通用机理，本书已在 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 完整推导**：它把“学习前端 $+$ 几何后端”写成*双层优化*（[《状态估计》式 (22.29)](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#eq-nlopt-blo)），并给了两条求间接梯度 $\partial\mathbf{x}^\star/\partial\theta$ 的路——*展开式微分*（把 GN 的每步迭代摊成可自动微分的计算图、对整条链反传，见 [《状态估计》式 (22.29)](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#eq-nlopt-blo) 及其后文）与*隐式微分*（对最优性条件用隐函数定理求导，得 $\partial\mathbf{x}^\star/\partial\theta=-\mathbf{H}_{xx}^{-1}\mathbf{H}_{x\theta}$，[《状态估计》式 (22.33)](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#eq-nlopt-implicit-grad)），并用*海森-向量积*（HVP，[《状态估计》式 (22.35)](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#eq-nlopt-hvp)）避免显式求海森逆。

> [!TIP]
> **洞见：反传机理为何不在本章重推**
>
> 因为“可微优化”是一套*通用*机理——它对任何把优化嵌进学习的场景都成立，不专属于 SLAM，本书把它安放在非线性优化章（[《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt)），并已在那里用右扰动约定推导了展开式/隐式微分与 HVP。**本章只取其结论，聚焦“BA 作为一层”在 SLAM 架构里怎么搭**——即下面 DROID-SLAM 怎样把更新算子与 BA 层串起来。还有一处呼应：[《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 指出过“把 BA 当网络一层”的陷阱——若监督仍只来自真值位姿、前后端未真正双向相连，效果常*次优*——它与本章 [第 18.2.2 节](#sec-learning-pose) 位姿回归的累积病同根：真正的好处来自让前端从*几何优化本身*学习。

<a id="sec-learning-diffba-droid"></a>
### DROID-SLAM：迭代更新算子 $+$ 展开式 BA
DROID-SLAM [Teed et al., 2021] 是把上述思想跑通的第一个成功系统——可视为“RAFT 的迭代更新算子”与“[式 (18.8)](#eq-learn-flow-cost) 的光流 BA”的结合体。它输入一段图像与一个帧图、输出位姿与深度序列。

**架构：复用 RAFT，按帧图边并行。** DROID 复用 RAFT（[第 18.2.4 节](#sec-learning-flow)）的两支特征提取器（上下文编码器 $+$ 外观编码器，均出 $1/8$ 分辨率特征），并*为帧图每条边* $(i,j)$ 建一个相关金字塔。更新算子（一个卷积 GRU）*对称地作用在每条边上*：每次迭代，用*当前*位姿与深度经 [式 (18.7)](#eq-learn-flow-pred) 算出每条边的诱导光流，查找相关特征，再输出该边的光流修正 $\delta\mathbf{f}_{ij}$ 与一张逐像素*置信图* $w_{ij}$（[图 18.2](#fig-learn-droid)）。

<a id="fig-learn-droid"></a>

![图 18.2](assets/fig_learn_droid.svg)

*图 18.2：DROID-SLAM 一次迭代的数据流（仿  [Teed et al., 2021; Teed et al., 2026] 重绘）。当前位姿/深度经 [式 (18.7)](#eq-learn-flow-pred) 算诱导光流 $\to$ 查找相关特征 $\to$ Conv-GRU 出光流修正 $\delta\mathbf{f}_{ij}$ 与置信 $w_{ij}$ $\to$ 送入可微分 BA（[式 (18.10)](#eq-learn-droid-cost)），展开数步 Gauss–Newton 更新位姿与深度 $\to$ 回灌下一迭代。反传穿过每步 GN（机理见 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt)），端到端训练。*

**可微分 BA 层：让光流修正驱动状态更新。** 关键在于：网络不直接出位姿，而是出光流修正与置信，再由一个 BA 层把它们*翻译*成位姿与深度的更新。把置信 $w_{ij}$ 摆成对角权重 $\boldsymbol\Sigma_{ij}^{-1}=\mathrm{diag}\,w_{ij}$，构造代价

<a id="eq-learn-droid-cost"></a>

$$
J(\mathbf{x})
  =\sum_{(i,j)\in\mathcal{E}}
  \Big\|\,\delta\mathbf{f}_{ij}-\big[\mathbf{h}_{ij}(\mathbf{x}_{ij})-\mathbf{h}_{ij}(\mathbf{x}_{ij}^{0})\big]\,\Big\|_{\boldsymbol\Sigma_{ij}^{-1}}^2, \tag{18.10}
$$

其中 $\mathbf{x}_{ij}^0$ 是本次迭代起点的位姿与深度。这个代价在说：*更新状态，使诱导光流的变化量 $\mathbf{h}_{ij}(\mathbf{x}_{ij})-\mathbf{h}_{ij}(\mathbf{x}_{ij}^0)$ 去匹配网络预测的修正 $\delta\mathbf{f}_{ij}$*；置信 $w_{ij}$ 让网络给“自己有把握的像素”更大的权重——这正是 [式 (18.9)](#eq-learn-diffba-cost) 让网络*塑造*代价地形的具体落地。位姿与深度的更新由*展开数步* Gauss–Newton 得到（[《状态估计》第 19.4 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-gn)），训练时梯度穿过每一步 GN（用 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 的展开式微分）。这条因子图的稀疏结构（位姿少、逐像素深度多）与 [《状态估计》第 19.7 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse) 的 BA 稀疏性同型，故同样用 Schur 消元高效求解。

**训练：合成数据 $+$ 位姿损失 $+$ 光流损失。** DROID 在带真值深度与位姿的合成数据集 TartanAir 上训练，损失是*位姿损失*（预测位姿与真值之差，用 [式 (18.2)](#eq-learn-pose-loss) 式的右扰动度量）与*光流损失*（预测位姿/深度诱导的光流 [式 (18.7)](#eq-learn-flow-pred) 与真值诱导光流之差）的加权和 [Teed et al., 2021]。正因有了端到端可微，位姿损失才能一路反传、教会前端“出怎样的光流修正与置信才让最终位姿最准”。

**在线推断：关键帧、帧图与中距回环。** 训练在固定帧数下进行；在线运行需几处改造 [Teed et al., 2021]：*运动滤波*——新帧来时先建一条单边帧图跑一次更新算子，若光流修正 $\delta\mathbf{f}$ 幅度低于阈值（运动太小）就丢弃，否则留作关键帧；*初始化*——积累到足够关键帧后，把时序相邻帧两两连边、跑若干轮更新算子即可（这一简单策略在各基准上都工作良好，纯旋转情形除外）；*前端*——新关键帧与时序近邻双向连边，并用诱导光流算*所有*关键帧对的距离、给高共视对加边（辅以非极大抑制免边过密）；*后端全局优化*——对全帧图联合优化，并在*光流距离小于阈值*的帧对间加*长程边*（[图 18.1](#fig-learn-flowgraph) 虚线），实现**中距回环**。这一步的收益是实打实的：在 EuRoC V1_02_medium 序列上，全局优化把绝对轨迹误差（ATE）从 $16.5$ cm 降到 $1.2$ cm [Teed et al., 2021]。

> [!CAUTION]
> **陷阱：DROID 能关“中距”回环，但关不上“大”回环**
>
> DROID 的长程边靠“光流距离小”来发现回环——这只在*漂移不大*时成立。一旦轨迹漂移严重、回到旧地时两帧已对不上光流，就发现不了这个回环。**DROID 本身不含重定位模块，故*大尺度*回环关不上** [Teed et al., 2021]。这与 [第 6 章](06_回环检测.md) 的立场一脉相承：消大漂移要靠*外观*地点识别（词袋/NetVLAD）做长期数据关联，而非几何邻近。换言之，DROID 把*里程计与中距回环*做得很强，但全局一致仍需 [第 6 章](06_回环检测.md) 那套重定位——两者互补，不冲突。

**免重训推广到多模态。** [式 (18.10)](#eq-learn-droid-cost) 是因子图，故*加因子*即可推广 DROID 到新传感器、*无须*重训网络 [Teed et al., 2026]。最典型是 RGB-D：在原代价上添一项“鼓励预测深度贴合传感器深度”的深度因子

<a id="eq-learn-droid-rgbd"></a>

$$
J(\mathbf{x})
  =\sum_{(i,j)\in\mathcal{E}}\big\|\mathbf{z}_{ij}-\mathbf{h}_{ij}(\mathbf{x})\big\|^2
  +\sum_{i}\big\|\bar{\mathbf{d}}_i-\mathbf{d}_i\big\|_{\boldsymbol\Sigma_d^{-1}}^2, \tag{18.11}
$$

$\bar{\mathbf{d}}_i$ 为传感器深度（稀疏时 $\boldsymbol\Sigma_d^{-1}$ 在缺测处置零）。同理可加“左右目同名点”因子推广到*双目*（顺带解掉尺度漂移）、加 IMU 预积分因子（[第 7 章](07_视觉惯性里程计VIO.md)）推广到*视觉-惯性*、乃至推广到*事件相机*（[第 14 章](14_事件相机SLAM.md)）。这正是 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) “后端只面对因子、不关心传感器”统一性的又一次兑现——只不过现在因子图里多了一层可学习的残差。

**DPVO：稀疏 patch 版（选读）。** DROID 在稠密像素上跑，算力开销大。DPVO [Teed et al., 2023] 改在*稀疏图像块*（patch）上工作：用*patch 图*（二部图，边连 patch 与帧）记录每个 patch 的生命周期，每个 patch 视为场景中一小块*与像平面平行的平面*（fronto-parallel），故整块 patch 只用*单个*逆深度参数化；重投影函数相应改为对 patch 的版本，更新算子加入跨 patch 生命周期的*时间卷积*与跨帧/跨 patch 的聚合层，展开*两步* GN。稀疏化不仅省算力，精度反而常更高。DPVO 是纯里程计；其扩展 DPVS [Lipson et al., 2024] 补上重定位驱动的长程回环与全局优化，可在单块 GPU 上实时——恰好补上了上面那个“关不上大回环”的缺口。

<a id="sec-learning-pointmap"></a>
## Pointmap 范式：把整条流水线压进一次前向
介入最深的一级，连*状态表示*都换掉了。[第 18.3 节](#sec-learning-diffba) 仍把 SLAM 拆成熟悉的步骤——找对应、建因子图、解优化——只是每步插了网络。Pointmap 范式（DUSt3R [Wang et al., 2024] 一系）则更激进：*仅给图像*，让一个网络*一次前向*直接输出相机位姿、稠密深度、甚至内参，*无须*任何显式求解器或迭代算法。它甚至不假设输入图像有时序关系，故不止于 SLAM，更通向运动恢复结构（SfM）与稠密三维重建。但读到最后会看到一个意味深长的结论：要把许多张图拼成大场景，*因子图与优化又回来了*——这恰是本章统一立场最有力的注脚。

<a id="sec-learning-pointmap-def"></a>
### 什么是 pointmap：像素到三维点的稠密场
*点图*（pointmap）是一张二维像格上、每个像素配一个三维点坐标的稠密场 $\mathbf{X}\in\mathbb{R}^{W\times H\times 3}$ [Wang et al., 2024]。它与同分辨率的 RGB 图像 $I$ 一一对应：像素 $(i,j)$ 对应三维点 $\mathbf{X}_{i,j}$（假设每条相机光线只打中一个不透明点）。给定内参 $\mathbf{K}$ 与深度图 $\mathbf{D}$，点图可直接由 $\mathbf{X}_{i,j}=\mathbf{K}^{-1}\mathbf{D}_{i,j}[i,j,1]^\top$ 得到（此时 $\mathbf{X}$ 表达在该相机系下）。记 $\mathbf{X}^{n\to m}$ 为“$n$ 号相机的点图、表达在 $m$ 号相机坐标系下”，用本书帧下标与齐次变换即

<a id="eq-learn-pointmap-frame"></a>

$$
\mathbf{X}^{n\to m}=\mathbf{T}_{mn}\,\mathbf{X}^{n\to n},
  \qquad \mathbf{T}_{mn}=\mathbf{T}_{wm}^{-1}\,\mathbf{T}_{wn}, \tag{18.12}
$$

（对每个三维点施齐次变换；$\mathbf{T}_{mn}$ 把 $n$ 系坐标变到 $m$ 系，正合本书 $\mathbf{R}_{ab}$ 下标约定）。点图同时编码了三样东西：*场景几何*（三维点本身）、*像素与点的对应*（一一映射）、*两视关系*（若两张点图表达在同一坐标系）。

**核心做法：让两图的点图落在*同一*坐标系。** DUSt3R 的网络 $f_\theta$ 输入一对图像 $I^1,I^2$，输出两张点图 $\mathbf{X}^{1\to1},\mathbf{X}^{2\to1}$ 及对应*置信图* $\mathbf{C}^{1},\mathbf{C}^{2}$ [Wang et al., 2024]。**要害是：两张点图都表达在第一张图 $I^1$ 的坐标系里**（上标 $\to1$）。这一步把许多经典步骤一并解决了——既然两图的三维点已在同一坐标系，那么两图的*相对位姿*、*稠密对应*、*各自深度*都已隐含其中，下游只需*读出*（[第 18.4.3 节](#sec-learning-pointmap-down)），无须再解对极几何或三角化。

<a id="eq-learn-pointmap"></a>

$$
(\mathbf{X}^{1\to1},\,\mathbf{C}^{1}),\ (\mathbf{X}^{2\to1},\,\mathbf{C}^{2})=f_\theta(I^1,I^2). \tag{18.13}
$$

<a id="sec-learning-pointmap-net"></a>
### 网络与训练：Siamese ViT $+$ 置信加权回归
**架构。** $f_\theta$ 是一对结构相同的分支（[图 18.3](#fig-learn-dust3r)）。两图先经*共享权重*的 ViT 编码器以 Siamese 方式编码成 token 表示 $F^1,F^2$；再各进一个带*交叉注意力*的 Transformer 解码器——每个解码块先做自注意力（看本图 token）、再做交叉注意力（看*另一图* token）、最后过 MLP。**两支在解码全程不断交换信息**（每块都注意对方分支的 token），这是输出能落在同一坐标系的关键。最后各接一个回归头，输出点图与置信图。注意这套通用架构*从不显式*施加任何几何约束，全靠在“几何一致的点图”上训练让网络自己学到几何与形状先验（如纹理推形、轮廓推形）。

<a id="fig-learn-dust3r"></a>

![图 18.3](assets/fig_learn_dust3r.svg)

*图 18.3：DUSt3R 网络架构（仿  [Wang et al., 2024; Teed et al., 2026] 重绘）。两图经共享 ViT 编码器，再各进带交叉注意力的解码器、全程交换信息（虚线双箭头），最后回归两张点图与置信图。两张点图*都*表达在 $I^1$ 坐标系（上标 $\to1$），故相对位姿、稠密对应、深度皆隐含其中。*

**置信加权回归损失。** 训练只用一个*三维回归损失*：在有真值的像素上，罚预测点与真值点的欧氏距离。为消解*尺度*歧义（预测与真值各差一个全局尺度），先各按“所有有效点到原点的平均距离” $z,\bar z$ 归一化，再比对。逐像素回归损失为 $\ell_{\mathrm{regr}}(v,i)=\big\|\tfrac1z\mathbf{X}^{v\to1}_i-\tfrac1{\bar z}\hat{\mathbf{X}}^{v\to1}_i\big\|$（$v\in\{1,2\}$ 标视图、$\hat{(\cdot)}$ 为真值）。但天空、半透明物体等处的三维点*本就病态*、难预测；于是让网络*同时*输出每像素一个置信分 $\mathbf{C}^v_i$、用它*加权*回归损失并加一个对数正则：

<a id="eq-learn-dust3r-loss"></a>

$$
\mathcal{L}_{\mathrm{conf}}
  =\sum_{v\in\{1,2\}}\sum_{i}\Big(\mathbf{C}^v_i\,\ell_{\mathrm{regr}}(v,i)-\alpha\log\mathbf{C}^v_i\Big),
  \qquad \mathbf{C}^v_i=1+\exp c^v_i>0, \tag{18.14}
$$

$\alpha$ 是正则权重。直觉很清楚：网络可对*难预测*的像素调低 $\mathbf{C}$ 以削弱该处回归损失的影响，但 $-\alpha\log\mathbf{C}$ 又惩罚“一味调低”，逼它在*有把握*处给高置信。这样*无须显式监督*就学出了置信图。注意它与 DROID 的置信 $w_{ij}$（[式 (18.10)](#eq-learn-droid-cost)）异曲同工——都是让网络自报“信我几分”，再融进几何。

<a id="sec-learning-pointmap-down"></a>
### 下游：从点图读出几何，以及——又一个因子图
**读出内参与相对位姿。** 点图的丰富性让所有相机参数都能*直接*解出，且每步都化归为本书已讲过的小优化 [Wang et al., 2024]。*内参*：因 $\mathbf{X}^{1\to1}$ 表达在 $I^1$ 系，设主点居中、像素为方，只剩焦距 $f_1$ 待估，解一个置信加权的最小二乘 $f_1^\star=\arg\min_{f_1}\sum_{i,j}\mathbf{C}^1_{i,j}\big\|(i',j')-f_1(\mathbf{X}^{1\to1}_{i,j,0:1}/\mathbf{X}^{1\to1}_{i,j,2})\big\|$（$i',j'$ 为去中心化像素），可用 Weiszfeld 迭代几步求得。*相对位姿*：比对两张表达在不同视图系的点图（$\mathbf{X}^{1\to1}\!\leftrightarrow\!\mathbf{X}^{1\to2}$），用*带尺度的 Procrustes 对齐*（[第 5 章](05_视觉里程计.md) 已讲 3D-3D 的 SVD 闭式对齐，含尺度的 Umeyama 版见 [第 4 章](04_点云处理.md)）即得 $\sigma^\star[\mathbf{R}^\star|\mathbf{t}^\star]$；Procrustes 对噪声/外点敏感，更鲁棒的做法是配 RANSAC $+$ PnP（[第 5.4 节](05_视觉里程计.md#sec-vo-pnp)）。

**多图全局对齐：再解一次因子图上的优化。** 单次前向只接收*两张*图。要重建大场景（成百上千张图），DUSt3R 的办法是——*再解一个全局优化* [Wang et al., 2024]。先建连通图 $\mathcal{G}=(\mathcal V,\mathcal E)$：$N$ 张图为顶点，共视的图对连边（用检索或网络置信筛选）。每条边 $e=(n,m)$ 跑一次网络得成对点图。再求一组*全局对齐*的点图 $\{\boldsymbol\chi^n\}$、每条边一个相对位姿 $\mathbf{P}_e$ 与尺度 $\sigma_e$，最小化

<a id="eq-learn-pointmap-align"></a>

$$
\{\boldsymbol\chi^\star,\mathbf{P}^\star,\sigma^\star\}
  =\arg\min_{\boldsymbol\chi,\mathbf{P},\sigma}
  \sum_{e\in\mathcal{E}}\sum_{v\in e}\sum_{i}
  \mathbf{C}^{v,e}_i\,\big\|\,\boldsymbol\chi^v_i-\sigma_e\,\mathbf{P}_e\,\mathbf{X}^{v,e}_i\,\big\|, \tag{18.15}
$$

即“同一条边的刚体变换 $\mathbf{P}_e$ 应把该边的两张点图都对齐到全局点图”，并约束 $\prod_e\sigma_e=1$ 防止退化到零。

> [!TIP]
> **洞见：最深的介入，仍逃不出母方程**
>
> 盯住 [式 (18.15)](#eq-learn-pointmap-align)：它是*置信加权*（$\mathbf{C}^{v,e}_i$ 即 [式 (18.14)](#eq-learn-dust3r-loss) 学出的置信，扮演 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 里的信息权重）的最小二乘，变量是全局点云与逐边相对位姿——**这分明又是一张因子图、又在解母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)**！DUSt3R 把*两视*重建压进了网络，但*多视*拼接仍退回因子图全局优化。再把 [式 (18.15)](#eq-learn-pointmap-align) 里的 $\boldsymbol\chi^n$ 用标准针孔模型 $\boldsymbol\chi^n=\mathbf{T}_{wn}\,h\big(\mathbf{K}_n^{-1}\mathbf{D}^n_{ij}[i,j,1]^\top\big)$ 重参数化（逐像素反投影后齐次化 $h(\cdot)$，再由相机到世界的 $\mathbf{T}_{wn}$ 变到世界系；DUSt3R 原文写成 $P_n^{-1}$，是因为它的 $P_n$ 指世界到相机），优化变量就直接变回*相机位姿 $+$ 内参 $+$ 深度图*——*标准的 BA 变量*。这就是本章统一立场（[第 18.1 节](#sec-learning-frame)）最有力的证据：介入再深，“优化即推断、几何把证据融成一致解”这条主干始终不倒。这也回答了本章前置自测的第 5 问——因子图与 BA 没被淘汰。

<a id="sec-learning-pointmap-mast3r"></a>
### MASt3R：补一个匹配头，再 SLAM 化（选读）
**点图本身给不出亚像素对应，因此要加匹配头。** DUSt3R 其实*也能*从点图里找对应——在某个不变特征空间里寻找*互为最近邻*的点即可，这套办法即便在*极端视角变化*下也照样可用 [Leroy et al., 2024]。但它的对应*不够精确*，原因有二：(i) 回归输出天生带噪；(ii) DUSt3R *从未*为“匹配”这件事专门训练过。对要求亚像素对应的下游（相对位姿、三角化）来说，这是一处明显的不足。MASt3R 的对策很直接：给 DUSt3R *并联一个匹配头*，专门输出可做高精度匹配的稠密描述子。

**匹配头：稠密局部描述子。** 匹配头与点图回归头*共用同一主干*，只在每个分支再接一个浅头，输出一张稠密*局部描述子*图（记 $\boldsymbol\Phi^v$，避让本章深度图 $\mathbf{D}$；源文记 $D$）：

<a id="eq-learn-mast3r-desc"></a>

$$
\boldsymbol\Phi^1=\mathrm{Head}^1_{\mathrm{desc}}\big([\,F^1,\,G^1\,]\big),\qquad
  \boldsymbol\Phi^2=\mathrm{Head}^2_{\mathrm{desc}}\big([\,F^2,\,G^2\,]\big), \tag{18.16}
$$

其中 $F^v$ 为 [式 (18.13)](#eq-learn-pointmap) 那对编码器 token、$G^v$ 为对应分支的解码器 token，$[\,\cdot,\cdot\,]$ 表拼接；$\mathrm{Head}_{\mathrm{desc}}$ 仅是*两层 MLP 夹一个 GELU 激活*的浅网络。两图各得 $\boldsymbol\Phi^1,\boldsymbol\Phi^2\in\mathbb{R}^{W\times H\times d_\Phi}$（逐像素一个 $d_\Phi$ 维描述子），并把每个描述子*归一化到单位范数* $\|\boldsymbol\Phi^v_i\|=1$，使后续相似度退化为方向余弦。

**匹配目标：InfoNCE，且是“分类”而非“回归”。** 有了描述子，MASt3R 的目标是：*一图里每个局部描述子，至多只与另一图中“同一三维点”的那*一个*描述子匹配*。形式上，在真值对应集 $\hat{\mathcal{M}}=\{(i,j)\mid \hat{\mathbf{X}}^{1\to1}_i=\hat{\mathbf{X}}^{2\to1}_j\}$（像素 $i\in I^1$ 与 $j\in I^2$ 打中*同一*三维点）上施 *InfoNCE* 对比损失。先以温度 $\tau$ 定义相似度

<a id="eq-learn-mast3r-stau"></a>

$$
s_\tau(i,j)=\exp\!\big[\,\tau\,(\boldsymbol\Phi^1_i)^{\top}\boldsymbol\Phi^2_j\,\big],\qquad \tau=1/T>0, \tag{18.17}
$$

再令匹配损失为两个方向的对称交叉熵

<a id="eq-learn-mast3r-match"></a>

$$
\mathcal{L}_{\mathrm{match}}
  =-\!\!\sum_{(i,j)\in\hat{\mathcal{M}}}\!\!\left[
  \log\frac{s_\tau(i,j)}{\sum_{k\in\mathcal{P}^1}s_\tau(k,j)}
  +\log\frac{s_\tau(i,j)}{\sum_{k\in\mathcal{P}^2}s_\tau(i,k)}\right], \tag{18.18}
$$

其中 $\mathcal{P}^1=\{i\mid(i,j)\in\hat{\mathcal{M}}\}$、$\mathcal{P}^2=\{j\mid(i,j)\in\hat{\mathcal{M}}\}$ 是两图中参与匹配的像素子集。第一项把分母对 $I^1$ 的候选像素配分（softmax）、奖励“选中真值 $i$”，第二项对称地对 $I^2$ 配分。最终训练目标把它与置信回归损失（[式 (18.14)](#eq-learn-dust3r-loss)）加权相加：

<a id="eq-learn-mast3r-total"></a>

$$
\mathcal{L}_{\mathrm{total}}=\mathcal{L}_{\mathrm{conf}}+\beta\,\mathcal{L}_{\mathrm{match}}, \tag{18.19}
$$

$\beta$ 为权重。

> [!TIP]
> **洞见：“回归到附近”与“分类到正确像素”之别**
>
> [式 (18.18)](#eq-learn-mast3r-match) 与 [第 18.2.3 节](#sec-learning-feature) 的 SuperPoint *同根*——都是*对比损失*（拉近真匹配、推远假匹配）。但它点破 DUSt3R 回归与 MASt3R 匹配的关键分野：回归损失（[式 (18.14)](#eq-learn-dust3r-loss)）按欧氏距离惩罚，*预测落在真值附近就给奖励*；而 InfoNCE 是*交叉熵分类*，**只有命中*那一个*正确像素才得分，落到旁边一格也算错**。正是这种“非对即错”的分类压力把匹配逼向*亚像素级高精度*——这也呼应本章主线：要更准的对应（母方程里的 $\mathbf{z}_i$），就把“按距离回归”换成“按身份分类”的可学损失。

**从两视先验到完整系统：三条路线。** 有了*快速、精确*的两视重建与匹配，就能据以搭起完整的 SfM/SLAM 系统。难点其实是同一个：DUSt3R/MASt3R 本质上*只处理图像对*，面对成百上千张图时既有“成对点图各落在不同坐标系、须全局后处理”的麻烦，又有“两两组合数 $O(N^2)$”的复杂度之忧。下面三条代表路线，正是对这一两难的不同回应 [Leroy et al., 2024]。

**MASt3R-SfM：检索压掉平方复杂度、两步梯度下降免去 RANSAC。** MASt3R-SfM 要处理*完全不受限*的图像集合——从单张图到大场景、甚至毫无相机运动皆可。针对 MASt3R“只接收图像对、对大集合伸缩性差”的弱点，它*复用冻结的编码器*做*快速图像检索*（额外开销可忽略），只在检索出的相关对上跑网络，把复杂度压到*近线性*。又借 MASt3R 对外点的强鲁棒性，*彻底去掉 RANSAC*；在冻结的局部重建之上分*两次*梯度下降求解全局结构——先用*三维空间*的匹配损失对齐，再用*二维重投影*损失精修前一步的估计。

**MUSt3R：对称架构 $+$ 工作记忆，直接同坐标系。** 当图像更多时，DUSt3R/MASt3R 的*成对*本性从优点变成累赘：每对点图各自落在“该对第一张图”的坐标系里，必须再做全局后处理才能拼合，朴素做法很快不可行（且是二次复杂度）。MUSt3R 另辟蹊径，改造 DUSt3R 架构——*令其对称*并加一套*工作记忆*机制（复杂度增量有限），使*所有*图的点图*一次性*落在*同一*坐标系、免去成对后处理，且能*高帧率*推断。如此一来，同一个网络无须改架构即可“身兼两职”：既做无序集合的离线 SfM，又做视频流的在线稠密 VO/SLAM。

**MASt3R-SLAM：两视先验作统一基座。** MASt3R-SLAM 把两视先验当作*跟踪、建图、重定位*的*统一基座*。与离线、无序的 SfM 不同，SLAM *增量*收数据、且须*实时*，这就对低延迟匹配、谨慎的地图维护与高效的大规模优化提出要求。

它的做法正合本章 [第 18.3 节](#sec-learning-diffba) 的滤波/优化思想：*前端*对点图做*局部滤波*、*后端*做*大规模全局优化*；又像 MASt3R 一样*不假设*具体相机模型（只要求所有光线过同一光心），于是得到一个*免相机模型*、可处理*时变内参*的实时稠密单目 SLAM——已知标定时，其轨迹精度与稠密几何均达当时最优。

可以看到，越往系统层走，越是“网络两视先验”与“因子图全局优化”的再度联手。

**近期趋势（选读）。** 两条线在快速演进 [Teed et al., 2026]：一是继续*扩规模*的前馈网络（如 VGGT）一次重建上百张图、直接出位姿/内参/深度/点图/特征轨迹，但若要*高精度*仍用预测的特征轨迹再跑一遍 BA——*因子图依然不可或缺*；用于长序列时（如 VGGT-SLAM）则用网络重建局部子图、再用因子图对齐到全局。二是继续精炼*因子图 $+$ 网络*的组合（如 MegaSAM、ViPE），在高度动态、无标定场景下*联合*优化内参、融合多模型预测——它们都*依赖因子图*融合多个网络的预测。这些系统本书只作研究指引；其共性再次印证本章主线：**学习与几何不是替代，而是互补——网络榨证据、因子图融一致**。开放词汇、语义、基础模型驱动的更高层表示，则留待本部后续章节（[第 23 章](23_度量-语义SLAM.md)、[第 24 章](24_开放世界空间AI.md)）。

<a id="sec-learning-myths"></a>
## 常见误解

> [!CAUTION]
> **陷阱：误解一：深度学习要把几何 SLAM 整个替换掉**
>
> 本章反复证伪了这一点。最成功的学习式系统都*保留*几何核心：DROID-SLAM 把 BA 做成可微的一层（[式 (18.10)](#eq-learn-droid-cost)），DUSt3R 多图拼接退回因子图全局对齐（[式 (18.15)](#eq-learn-pointmap-align)），VGGT 高精度时仍补一遍 BA。正确图景是*互补*：网络榨证据（鲁棒的深度/对应/置信），几何融一致（用刚体约束把证据融成轨迹与地图）。判断任何“学习式 SLAM”的第一问永远是：*它把母方程的哪个零件换成了网络？几何核心还在哪里？*

> [!CAUTION]
> **陷阱：误解二：端到端回归位姿“最先进”，几何过时了**
>
> 恰相反。直接回归相对位姿（[第 18.2.2 节](#sec-learning-pose)）*系统性地*不如把几何嵌进系统的方法：几何约束是免费且精确的先验，硬让网络从数据重学既费样本又难泛化、易过拟合训练分布，且相对位姿误差会沿链*累积*（与 [《数学基础》例 1.1](../数学基础/01_初识SLAM.md#ex-intro-drift) 经典漂移同源）。DROID 之所以绕道*光流*再交给 BA，正因光流是好学的局部对应、位姿是难学的全局量——各司其职才胜出。

> [!CAUTION]
> **陷阱：误解三：“可微分 BA”是一种新的优化器**
>
> 不是。[式 (18.10)](#eq-learn-droid-cost) 里那个 BA 仍是 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的光束法平差、仍用 Gauss–Newton 解、仍靠 Schur 消元利用稀疏性。“可微”指的是*训练时*让梯度*反向穿过*这个优化层（机理见 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 的展开式/隐式微分 $+$ HVP），从而端到端训练前端网络。推断时它就是一次普通 BA。把它当“新优化器”，会错失它真正的价值——让前端从*几何优化本身*学习（而非从外部真值），这才是它优于“分开训练各模块”的根源。

> [!CAUTION]
> **陷阱：误解四：pointmap 一次前向出三维，因子图被淘汰了**
>
> 对*两视*成立，对*多视*不成立。DUSt3R 把两图重建压进网络，但拼成大场景要解 [式 (18.15)](#eq-learn-pointmap-align) 的全局对齐——那是一张置信加权的因子图，重参数化后变量就是标准 BA 的位姿 $+$ 内参 $+$ 深度。MASt3R-SLAM、VGGT-SLAM 等系统级方案，无一例外仍用因子图融合网络预测。pointmap 改了*状态表示*与*两视求解方式*，没改“多视一致性靠优化”这条主干。

> [!CAUTION]
> **陷阱：误解五：把光流场 $\mathbf{f}^{\mathrm{flow}}$ 与视线方向 $\mathbf{f}$、把置信图 $\mathbf{C}$ 与相关体 $\mathbf{C}^{\mathrm{corr}}$ 混为一谈**
>
> 本章记号有几处易混，已在“本章记号与约定”框严格区分：光流场带上标 $\mathbf{f}^{\mathrm{flow}}$（区别于 [第 16 章](16_稠密建图.md) 的单位视线方向 $\mathbf{f}$）、其修正量 $\delta\mathbf{f}$、逐像素置信用标量 $w_{ij}$；pointmap 的置信图记 $\mathbf{C}$、RAFT/DROID 的相关体记 $\mathbf{C}^{\mathrm{corr}}$。读公式时认准上标与字体，免得把“逐像素相似度”当成“逐像素置信”。

## 本章小结

本章是全书“经典 $\to$ 学习”弧线（[《数学基础》第 1.7 节](../数学基础/01_初识SLAM.md#sec-intro-frontier)）的桥梁，也是“学习时代”这一部的方法论入口。一条主线贯穿始终：**学习赋能 SLAM 不推翻 MAP 母方程（[《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)），而是把其中手工设计的残差、权重、乃至状态表示逐一换成可学习的**——介入越深，被网络接管的越多，但“优化即推断、几何融证据”这条主干始终不倒。三级介入：*替换组件*（深度/位姿/特征/光流作额外因子或更好测量）$\to$ *可微分 BA*（残差与权重都由网络给、优化层可反传、端到端训练，DROID-SLAM/DPVO）$\to$ *pointmap 全栈*（连表示都换，但多视拼接又退回因子图，DUSt3R/MASt3R）。可微分 BA 的反传机理已由 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 完整推导，本章只用其结论、聚焦“BA 作为一层”在架构里怎么搭。

*表：符号表*

| 符号 | 含义 | 首次出现 |
|:---|:---|:---|
| $f_\theta$ | 可学习网络（$\theta$ 为参数） | [第 18.2.1 节](#sec-learning-depth) |
| $\mathbf{e}_\theta,\ \boldsymbol\Sigma_\theta$ | 学习式残差 / 学习式协方差（信息 $\boldsymbol\Sigma_\theta^{-1}$） | [式 (18.9)](#eq-learn-diffba-cost) |
| $\mathbf{T}_{ij}\in\mathrm{SE}(3)$ | 把 $j$ 系坐标变到 $i$ 系的相对位姿（本书下标式） | [式 (18.2)](#eq-learn-pose-loss) |
| $\rho_{\mathrm{inv}},\ \mathbf{d}$ | 逆深度 / 稠密深度图 | [式 (18.8)](#eq-learn-flow-cost) |
| $\mathbf{f}^{\mathrm{flow}},\ \delta\mathbf{f}$ | 光流场 / 其网络修正量（区别于视线 $\mathbf{f}$） | [式 (18.6)](#eq-learn-raft-iter) |
| $w_{ij},\ \boldsymbol\Sigma_{ij}^{-1}=\mathrm{diag}\,w_{ij}$ | 逐像素置信权重 / 对角信息阵 | [式 (18.10)](#eq-learn-droid-cost) |
| $\mathbf{C}^{\mathrm{corr}}$ | 四维相关体（RAFT/DROID） | [式 (18.4)](#eq-learn-raft-corr) |
| $\mathbf{h}_{ij}$ | 由位姿与深度诱导的光流预测函数 | [式 (18.7)](#eq-learn-flow-pred) |
| $\mathcal{G}=(\mathcal V,\mathcal E)$ | 帧图（与因子图同构） | [式 (18.8)](#eq-learn-flow-cost) |
| $\mathbf{X}\in\mathbb{R}^{W\times H\times3}$ | 点图（pointmap）；$\mathbf{X}^{n\to m}$ 表达在 $m$ 系 | [式 (18.12)](#eq-learn-pointmap-frame) |
| $\mathbf{C}$ | pointmap 逐像素置信图 | [式 (18.13)](#eq-learn-pointmap) |
| $\boldsymbol\Phi^1,\boldsymbol\Phi^2$ | MASt3R 稠密局部描述子图（单位范数；避让深度 $\mathbf{D}$） | [式 (18.16)](#eq-learn-mast3r-desc) |
| $\boldsymbol\chi^n,\ \mathbf{P}_e,\ \sigma_e$ | 全局对齐点图 / 逐边相对位姿 / 逐边尺度 | [式 (18.15)](#eq-learn-pointmap-align) |

*表：定理 / 公式速查表*

| 公式 | 一句话说明 | 对应 |
|:---|:---|:---|
| 统一立场 [式 (18.1)](#eq-learn-mother) | 把母方程的残差/权重/表示换成可学的 | [第 18.1 节](#sec-learning-frame) |
| 位姿损失 [式 (18.2)](#eq-learn-pose-loss) | 右扰动度量下预测与真值之差；用于里程计会累积 | [第 18.2.2 节](#sec-learning-pose) |
| 视图合成 warp [式 (18.3)](#eq-learn-warp) | 双线性插值可微 $\Rightarrow$ 自监督训深度/位姿 | [第 18.2.2 节](#sec-learning-pose) |
| RAFT 相关体 [式 (18.4)](#eq-learn-raft-corr) | 全对像素内积；多分辨率金字塔 | [第 18.2.4 节](#sec-learning-flow) |
| RAFT 迭代 [式 (18.6)](#eq-learn-raft-iter) | “学过的”迭代优化器，输出流场增量 | [第 18.2.4 节](#sec-learning-flow) |
| RAFT 查找 [式 (18.5)](#eq-learn-raft-lookup) | 邻域网格 $\times$ 金字塔多层采样 | [第 18.2.4 节](#sec-learning-flow) |
| 光流预测函数 [式 (18.7)](#eq-learn-flow-pred) | 与重投影 BA 同构 | [第 18.3.1 节](#sec-learning-diffba-flow) |
| 光流因子图 [式 (18.8)](#eq-learn-flow-cost) | 母方程在“光流测量”下的实例 | [图 18.1](#fig-learn-flowgraph) |
| 可微分 BA [式 (18.9)](#eq-learn-diffba-cost) | 网络出 $\mathbf{e}_\theta,\boldsymbol\Sigma_\theta$ 塑造代价地形 | [第 18.3.2 节](#sec-learning-diffba-core) |
| DROID BA [式 (18.10)](#eq-learn-droid-cost) | 光流修正 $+$ 置信驱动状态更新，展开 GN | [图 18.2](#fig-learn-droid) |
| DROID RGB-D [式 (18.11)](#eq-learn-droid-rgbd) | 加深度因子即推广，免重训 | [第 18.3.3 节](#sec-learning-diffba-droid) |
| pointmap 帧变换 [式 (18.12)](#eq-learn-pointmap-frame) | 同坐标系点图编码相对位姿/对应/深度 | [第 18.4.1 节](#sec-learning-pointmap-def) |
| DUSt3R 输出 [式 (18.13)](#eq-learn-pointmap) | 一次前向出两张同系点图 $+$ 置信 | [第 18.4.1 节](#sec-learning-pointmap-def) |
| 置信回归损失 [式 (18.14)](#eq-learn-dust3r-loss) | 加权 $+$ 对数正则，自学置信 | [第 18.4.2 节](#sec-learning-pointmap-net) |
| 全局对齐 [式 (18.15)](#eq-learn-pointmap-align) | 多视拼接又是因子图（解母方程） | [第 18.4.3 节](#sec-learning-pointmap-down) |

*表：知识点总表*

| \# | 知识点 | 核心要点 | 难度 |
|:--:|:---|:---|:---|
| 1 | 统一立场 | 学习 = 换母方程的零件，几何不倒 | $\bigstar\bigstar$ |
| 2 | 学习式深度 | 度量深度钉住单目尺度、抗漂移 | $\bigstar\bigstar$ |
| 3 | 位姿回归与其累积病 | 不如嵌几何；右扰动损失；链式累积 | $\bigstar\bigstar\bigstar$ |
| 4 | 视图合成自监督 | warp 可微，无三维真值训深度/位姿 | $\bigstar\bigstar\bigstar$ |
| 5 | 学习式特征/匹配 | SuperPoint/SuperGlue/LoFTR 升级对应 | $\bigstar\bigstar$ |
| 6 | 学习式光流 RAFT | 相关体 $+$ 查找 $+$ 迭代更新 | $\bigstar\bigstar\bigstar$ |
| 7 | 光流即测量 | 光流因子图，与重投影 BA 同构 | $\bigstar\bigstar\bigstar$ |
| 8 | 可微分 BA 思想 | 网络塑造代价；反传见 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) | $\bigstar\bigstar\bigstar\bigstar$ |
| 9 | DROID-SLAM | 更新算子 $+$ 展开 BA；中距回环 | $\bigstar\bigstar\bigstar\bigstar$ |
| 10 | 因子图加因子推广 | RGB-D/双目/VI 免重训 | $\bigstar\bigstar\bigstar$ |
| 11 | pointmap 范式 | 同系点图，一次前向出三维 | $\bigstar\bigstar\bigstar\bigstar$ |
| 12 | 全局对齐 = 因子图 | 多视拼接退回母方程 | $\bigstar\bigstar\bigstar\bigstar$ |

## 延伸阅读

- **本章蓝本**：SLAM Handbook [Teed et al., 2026] 第 13 章《Boosting SLAM with Deep Learning》——学习式深度/位姿、学习式特征/光流、可微分 BA 与 pointmap 的系统综述（本章框架与系统选择的出处）。

- **可微分 BA 与 DROID 系**：DROID-SLAM [Teed et al., 2021]、DPVO [Teed et al., 2023]、DPVS [Lipson et al., 2024]；早期端到端 BA 的 BANet [Tang et al., 2019]。可微优化的反传机理见本书 [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt)。

- **学习式光流/特征/匹配**：RAFT [Teed et al., 2020]、SuperPoint [DeTone et al., 2018]、SuperGlue [Sarlin et al., 2020]、LightGlue [Lindenberger et al., 2023]、LoFTR [Sun et al., 2021]。

- **深度/位姿预测与因子化**：单图深度 [Eigen et al., 2014; Ranftl, 2021]、自监督 [Godard, 2017; Zhou et al., 2017]、DVSO [Yang et al., 2018]、D3VO [Yang et al., 2020]、稠密化 MonoRec [Wimbauer et al., 2021]。

- **pointmap 范式**：DUSt3R [Wang et al., 2024]、MASt3R [Leroy et al., 2024]。

## 本章与前后章节的关系

| 章节 | 关系 | 衔接点 |
|:---|:---|:---|
| [《数学基础》第 1 章](../数学基础/01_初识SLAM.md) 初识 SLAM | 提供 MAP 母方程与前沿弧线 | [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)、[《数学基础》第 1.7 节](../数学基础/01_初识SLAM.md#sec-intro-frontier) 是本章的锚 |
| [第 5 章](05_视觉里程计.md) 视觉里程计 | 重投影 BA、光流、直接法 | 光流因子与重投影同构；RAFT 升级 LK |
| [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 非线性优化 | BA、GN、稀疏性、*可微优化* | [《状态估计》第 22.3 节](../状态估计/15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 给可微分 BA 反传机理 |
| [第 6 章](06_回环检测.md) 回环检测 | 深度地点识别、长期数据关联 | 补 DROID 关不上的大回环；位姿回归互补 |
| [第 16 章](16_稠密建图.md) 稠密建图 | 深度滤波、稠密表示 | 学习式稠密 = 深度滤波器的网络化 |
| [第 22 章](22_动态与可变形SLAM.md) 动态可变形 | 网络出残差/掩膜 | 本章是“学习接进几何”的方法论入口 |
| [第 23 章](23_度量-语义SLAM.md) 度量-语义 | 网络出语义因子 | 闭集语义沿用本章“学习层接母方程” |
| [第 24 章](24_开放世界空间AI.md) 开放世界 | 基础模型、开放词汇 | 把表示推到语言嵌入；ViT 主干同源 |

## 习题

1.  **统一立场的落地。**对下列四个系统，各指出它把母方程 [式 (18.1)](#eq-learn-mother) 的*哪个*零件（残差 $\mathbf{e}_i$ / 权重 $\boldsymbol\Sigma_i$ / 测量 $\mathbf{z}_i$ / 状态表示）换成了网络，几何核心保留在何处：(a) 用 SuperGlue 替换前端匹配的 ORB-SLAM；(b) D3VO；(c) DROID-SLAM；(d) DUSt3R 多图重建。

2.  **光流因子与重投影 BA 同构。**写出 [式 (18.7)](#eq-learn-flow-pred) 的光流预测函数，并与 [第 5.4.3 节](05_视觉里程计.md#sec-vo-pnp-ba) 的重投影模型逐项对应：哪个量对应“路标点”、哪个对应“观测像素”？再说明为何这里用*逆深度* $\rho_{\mathrm{inv}}$ 而非深度 $d$ 参数化（提示：回看 [第 16.2.4 节](16_稠密建图.md#sec-dense-depth-filter) 与“局部二次近似”）。

3.  **位姿回归的累积病。**设网络对每对相邻帧的相对旋转有固定偏差 $+1^\circ$（绕同一轴）。链式相乘 $N$ 帧后，估计朝向与真值差多少？把它与 [《数学基础》例 1.1](../数学基础/01_初识SLAM.md#ex-intro-drift) 经典 VO 的“一度之差”对照，说明二者同源；再说明 DeepVO 的循环网络为何能*缓解*（而非根除）它。

4.  **可微分 BA 为何“可微”。**用一段话向同学解释：DROID 训练时，损失对网络参数 $\theta$ 的梯度如何*穿过* [式 (18.10)](#eq-learn-droid-cost) 的 BA 层？指出本书在哪一节（给标签）完整推导了这套机理，并说出“展开式微分”与“隐式微分”各自的一句话要点（不必重抄推导）。

5.  **为何绕道光流。**论证“让网络出光流、再交给 BA”为何优于“让网络直接回归位姿”。从*可学性*（局部对应 vs 全局量）与*泛化*（几何先验是否被重学）两个角度各给一条理由。

6.  **加因子推广 DROID。**照 [式 (18.11)](#eq-learn-droid-rgbd) 的样式，为*双目* DROID 写出新增的因子（提示：左右目同一时刻、相对位姿已知且固定）。说明为何双目顺带解掉了单目的尺度漂移（回看 [《数学基础》定理 1.2](../数学基础/01_初识SLAM.md#thm-intro-scale)）。

7.  **中距回环的边界。**DROID 用“光流距离小”发现回环边。举一个它*发现不了*的回环场景，并说明为什么；再说明要补上这个能力，应接入 [第 6 章](06_回环检测.md) 的哪类技术（外观地点识别 vs 几何邻近）。

8.  **pointmap 仍逃不出母方程。**把 [式 (18.15)](#eq-learn-pointmap-align) 的全局点图 $\boldsymbol\chi^n$ 用标准针孔模型 $\boldsymbol\chi^n=\mathbf{T}_{wn}\,h\big(\mathbf{K}_n^{-1}\mathbf{D}^n_{ij}[i,j,1]^\top\big)$ 重参数化，写出此时的优化变量。论证“它本质上就是一个带尺度的 BA”，并指出置信图 $\mathbf{C}^{v,e}$ 在 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 里扮演什么角色。

9.  **（选读）置信图的自监督。**解释 [式 (18.14)](#eq-learn-dust3r-loss) 里 $-\alpha\log\mathbf{C}$ 这一项为何不可或缺：若去掉它，网络会把所有像素的置信 $\mathbf{C}$ 学成什么？这与 [《状态估计》第 19.11 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 的鲁棒核“按残差大小降权”有何相通之处？

10. **（选读）综述式定位。**查阅 VGGT 或 MegaSAM/ViPE 的原文，用本章统一立场（[表 18.1](#tab-learn-spectrum)）给它定位：它把母方程的哪些零件交给网络？为何即便“一次前向出三维”，高精度时仍要因子图/BA？
