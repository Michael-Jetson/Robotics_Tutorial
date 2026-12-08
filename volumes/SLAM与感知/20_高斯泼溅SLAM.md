<a id="ch-gsslam"></a>
# 第 20 章　高斯泼溅 SLAM

> 所属卷：[《SLAM与感知》](README.md) · 学习时代的 SLAM 与空间 AI

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题——它们勾勒了本章要回答的核心疑问。若已能流畅作答，可只速读框架图与速查表；若卡住，正是本章要为你打通的。
>
> 1.  [第 16.10.3 节](16_稠密建图.md#sec-dense-radiance-slam) 给可微渲染 SLAM 下过一句断语：“实时性 $<5$ fps、跟踪精度尚落后，重在*重建/渲染*”。可仅一年后，一批高斯 SLAM 已能在线、跟踪精度还反超经典稠密法。它们*在哪一步*补上了这道差距？
>
> 2.  “渲染即跟踪”——把当前位姿下渲出的图与实拍比对、反传调位姿。这与 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的最小二乘母方程是*同一回事*吗？残差被换成了什么？自由变量还是位姿吗？
>
> 3.  同样拿 3DGS 当地图：MonoGS *对着地图渲染*来跟踪，HI-SLAM2 的跟踪却*根本不碰*那张高斯图。这两种范式分在哪一根轴上？各自的代价是什么？
>
> 4.  单目没有绝对尺度。一个纯靠渲染损失优化的高斯 SLAM，尺度从哪来、为什么会漂、要在*哪个群*（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的哪一个）上做回环才治得了？
>
> 5.  回环闭合后要把一段漂掉的地图“整体挪正”。为什么*显式*的 3DGS 地图能瞬间挪、而*隐式*的神经辐射场（NeRF）地图做不到？这对多机地图拼接意味着什么？

## 本章目标

学完本章，你应当能够：

1.  **说清**可微渲染地图从“表示”（[第 16.10 节](16_稠密建图.md#sec-dense-radiance)）跨到“在线 SLAM 范式”的那一步——高斯 SLAM 并未推翻 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的母方程，而是把*地图表示*换成可渲染高斯、把*残差*换成光度渲染误差；

2.  **推导**“渲染即跟踪”的 $\mathrm{SE}(3)$ 位姿雅可比（[第 20.2 节](#sec-gs-track)）：以 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的右扰动与齐次点扰动算子 $(\cdot)^\odot$ 为骨架，并看清它与重投影 BA、点到面 ICP 的雅可比*同一副骨架*；

3.  **辨析** map-centric / pose-centric / hybrid *三*范式——靠 litmus（回环解谁）分在哪根轴、各自代价与失效边界，并把每个系统*定位*回母方程的哪个零件被换；

4.  **复述**解耦式几何感知高斯 SLAM 的装配（DROID 打底 $+$ 单目深度/法向先验对齐 $+$ $\mathrm{Sim}(3)$ 治尺度 $+$ 几何感知地图），以 HI-SLAM2 为范例；

5.  **解释**几何感知建图（无偏深度、法向监督）为何能让高斯既*渲得真*又*测得准*，以及最终网格如何经 TSDF 融合（[第 16.5 节](16_稠密建图.md#sec-dense-tsdf)、[第 16.7 节](16_稠密建图.md#sec-dense-mesh)）导出；

6.  **定位**高斯 SLAM 相对经典稠密（[第 16 章](16_稠密建图.md)）与激光 SLAM（[第 8 章](08_激光SLAM.md)）的异同，把“可渲染地图”放回你的传感器直觉。

### 本章知识导航

本章是“经典稠密 $\to$ 可微渲染”弧线（[第 16.10 节](16_稠密建图.md#sec-dense-radiance)）的**在线化落点**。前面把 3DGS 当一种*地图表示*讲清；本章问的是——*当这张可渲染地图被放进在线 SLAM 的环里，跟踪、回环、尺度该怎么办？*全章沿两件事展开：**三条表示底座**（3DGS / 神经场 / 点图）与 **map / pose / hybrid 范式坐标**。结构如下。

![示意图](assets/fig_gsslam_map_meets_online.svg)

**推荐路径**：[第 20.1 节](#sec-gs-online)（兑现悬念、把渲染地图框进母方程）是全章的“锚”，任何读者都应先读；[第 20.2 节](#sec-gs-track)（渲染即跟踪）是 map-centric 一支的理论核心，含 $\mathrm{SE}(3)$ 渲染雅可比的完整推导；[第 20.3 节](#sec-gs-paradigm)（范式坐标）是全章的*分类骨架*，把后面所有系统挂上 map / pose / hybrid；[第 20.4 节](#sec-gs-decoupled)（HI-SLAM2 解耦式几何感知）是当前精度最强的一支、也是本章工程落点，[第 20.5 节](#sec-gs-pointmap)（前馈点图 MASt3R-SLAM）补上第三条表示底座；[第 20.7 节](#sec-gs-geom)（几何与网格）与 [第 20.8 节](#sec-gs-pitfalls)（误解与对照）收束。多机协作留待*下一章*。

### 前置知识桥接

本章把前几部的工具与“可渲染地图”缝在一起，请先确认下列前置工具已经在手：

- **MAP 母方程**（[《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)；[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)）：$\arg\min_X\sum_i\|\mathbf{e}_i\|^2_{\boldsymbol\Sigma_i^{-1}}$ 是本章一切“渲染层”的接驳口——渲染即跟踪只是把残差 $\mathbf{e}_i$ 换成*光度渲染误差*、把状态表示换成可渲染高斯，优化即推断的主干未变。

- **3DGS 作为地图表示**（原理见专章 [第 19 章](19_三维高斯泼溅：从高斯基元到实时可微渲染.md)，速写见 [第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)）：各向异性高斯 $\boldsymbol\Sigma_i=\mathbf{R}_i\mathbf{S}_i\mathbf{S}_i^\top\mathbf{R}_i^\top$、投影 $+$ 深度排序 $+$ $\alpha$ 合成（[式 (16.53)](16_稠密建图.md#eq-dense-gs-blend)）。**本章不重讲表示**，直接拿来当“地图”，聚焦它*进环*后的跟踪/回环/尺度。

- **李群与扰动**（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)；[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）：相机位姿 $\mathbf{T}\in\mathrm{SE}(3)$、*右扰动*局部参数化、齐次点扰动算子 $(\cdot)^\odot$——渲染雅可比 [第 20.2 节](#sec-gs-track) 即建在它上；单目尺度漂移的回环要在 $\mathrm{Sim}(3)$（含尺度的 7 自由度群）上解。

- **可微稠密 SLAM：DROID**（[第 18 章](18_学习赋能的SLAM.md)）：解耦式高斯 SLAM 的*跟踪骨架*是 DROID 的“光流即测量 $+$ 可微 BA”，本章*引用其结论*（输出关键帧位姿与逐像素逆深度），只在其上挂高斯地图与尺度对齐。

- **稀疏化与 Schur 消元**（[第 5.8.2 节](05_视觉里程计.md#sec-vo-schur)；[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)）：尺度/深度联合对齐（JDSA）靠“边缘化逐像素深度、解小尺度系统”的 Schur 补，与 BA 的结构-运动消元同一套。

- **经典稠密与网格**（[第 16.5 节](16_稠密建图.md#sec-dense-tsdf)、[第 16.6 节](16_稠密建图.md#sec-dense-surfel)、[第 16.7 节](16_稠密建图.md#sec-dense-mesh)）：高斯地图的*网格出口*仍是把渲染深度做 TSDF 融合；面元（surfel）则是“带朝向的点”，把它换成带不透明度的高斯椭球正是本章的地图基元（[第 16.6 节](16_稠密建图.md#sec-dense-surfel) 已埋此过渡）。

### 如果跳过本章会怎样

- 你会把 MonoGS、SplaTAM、HI-SLAM2、Splat-SLAM 这些近年在各基准上领先的稠密重建系统，当成与经典 SLAM *无关*的“另一套渲染玩法”，既看不出它们仍在解 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的母方程，也分不清“对着地图渲染来跟踪”和“跟踪根本不碰地图”是两条*代价迥异*的范式；

- 你会以为 [第 16.10.3 节](16_稠密建图.md#sec-dense-radiance-slam) 那句“辐射场 SLAM 重在重建、跟踪落后”是*定论*——而本章恰恰要展示这道差距如何在一年内被几何感知与 DROID 打底*补上*；

- 下一章《多机协作高斯 SLAM》直接建在本章“显式高斯地图可被刚体搬运”之上，跳过本章，多机拼接为何*偏偏选高斯*而非神经场就无从理解。

> [!NOTE]
> **注**
>
> **本章记号.** 本章在前几部记号上新增“可渲染高斯地图”一层，并*严格避让*全书已占用者。 **高斯基元**记 $g_i$：*均值*（三维位置）记 $\boldsymbol\mu_i$、*协方差*记 $\boldsymbol\Sigma_i=\mathbf{R}_i\mathbf{S}_i\mathbf{S}_i^\top\mathbf{R}_i^\top$（**注意**：与全书*噪声*协方差 $\boldsymbol\Sigma$ 同字母，本章高斯协方差*一律带下标* $\boldsymbol\Sigma_i$ 并称“高斯协方差”以避歧义；分解沿用 [第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)：旋转 $\mathbf{R}_i$、尺度 $\mathbf{S}_i=\operatorname{diag}(\mathbf{s}_i)$）、*不透明度* $o_i\in[0,1]$、*颜色* $\mathbf{c}_i$。 **渲染**沿用 [第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs) 的 $\alpha$ 合成（[式 (16.53)](16_稠密建图.md#eq-dense-gs-blend)）：渲染图记 $\hat{\mathbf{I}}$、渲染深度记 $\hat{\mathbf{D}}$（帽子表“由地图渲出”，与估计帽子靠语境区分）。 **相机位姿**沿用 $\mathbf{T}\in\mathrm{SE}(3)$ 与本书帧下标 $\mathbf{T}_{wc}$（[《主要符号与记号约定》](../前言与记号约定/02_主要符号与记号约定.md#ch-notation)）；扰动*以右扰动为主线* $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$（[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)），位姿雅可比用齐次点扰动算子 $(\cdot)^\odot$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)），$\delta\boldsymbol\xi=[\delta\boldsymbol\phi;\delta\boldsymbol\rho]$ 转动在前，故 $3\times6$ 雅可比前 $3$ 列对旋转（MonoGS 等平移在前的代码与此差块交换置换 $\boldsymbol\Pi$）。 **尺度群**：单目尺度漂移的回环在 $\mathrm{Sim}(3)$（含尺度的 7 自由度群，[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）上解；逐帧尺度因子记标量 $s$。投影/反投影记 $\boldsymbol\pi,\boldsymbol\pi^{-1}$（[第 1 章](01_相机模型.md)）。 **单目先验**（来自预测网络，[第 18 章](18_学习赋能的SLAM.md)）：深度先验记 $\check{\mathbf{d}}$、法向先验记 $\check{\mathbf{n}}$（先验帽 $\check{}$，与后验 $\hat{}$ 相对）。

<a id="sec-gs-online"></a>
## 从可微渲染地图到在线 SLAM：兑现一道悬念
### 一道悬念：可微渲染 SLAM 当真“重在重建”吗

[第 16.10.3 节](16_稠密建图.md#sec-dense-radiance-slam) 收尾时，给可微渲染 SLAM 下过一句谨慎的断语：辐射场地图虽能渲出逼真新视角，但“实时性 $<5$ fps、跟踪精度尚落后，重在*重建/渲染*”——那里把跟踪精度的参照系写作*经典稀疏法*。那是 2023 至 2024 年初的快照。本章要讲的，恰是这道断语*怎样在一年内被改写*——到 2024–2025 年，一批以 3D 高斯泼溅（3DGS，[第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)） [Kerbl et al., 2023] 为地图的系统已能在线运行、跟踪精度反超经典*稠密*法（与经典稀疏法的差距则另当别论），并成为多机协作稠密建图的首选底座。

它们补上的不是某个孤立技巧，而是*把可渲染地图正确地接回了 SLAM 的优化主干*。要看清这一点，先把它放回母方程。

> [!TIP]
> **洞见：高斯 SLAM 没有另起炉灶**
>
> 无论“渲染即跟踪”听上去多新，高斯 SLAM 解的仍是全书那条 MAP 母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)：$\arg\min_{X}\sum_i\lVert\mathbf e_i\rVert^2_{\boldsymbol\Sigma_i^{-1}}$。它只换两个零件——状态 $X$ 里的“地图”从稀疏路标 / TSDF 体素换成一堆*可渲染高斯*，残差 $\mathbf e_i$ 从重投影 / 点到面换成*光度渲染误差*（按当前位姿渲一张图、与实拍相减）。优化即推断的主干、右扰动求解（[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）、信息矩阵加权——一概照旧。**把“新范式”翻译回母方程的哪个零件被换，是本章反复要做的动作。**

### 它是不是一套“完整 SLAM”

可渲染 SLAM 的论文几乎都冠名 “SLAM”，但这名字得先打个问号。立尺为先（判据出自 [第 17 章](17_设计一个视觉SLAM系统.md)）：**里程计**只估增量运动、漂移随路程*无界累积*；**完整 SLAM** $=$ 里程计 $+$ 后端，后端靠*回环检测 $+$ 全局优化*把累积漂移摊匀纠正，使轨迹与地图*全局一致*。一句话判据：*重访去过的地方，系统能否纠正累积漂移？*能则 SLAM，不能则里程计。

拿这把尺量这一代高斯 SLAM，会照出两个阵营（[表 20.1](#tab-gs-camps)）。

<a id="tab-gs-camps"></a>

*表 20.1：可渲染 SLAM 的两个阵营：3DGS 当引擎，还是当渲染器*

|  | **A “GS 原生”** | **B “经典 SLAM $+$ GS 渲染器”** |
|:---|:---|:---|
| 定位 $+$ 全局优化 | GS 自己做（渲染损失跟踪 $+$ 自建回环） | 交给成熟经典 SLAM（DROID / ORB $+$ 全局 BA） |
| 完整 SLAM？ | 多数否 / 少数弱后端 | 是，完整 |
| 3DGS 角色 | 既当地图、又想当引擎 | 纯渲染器，重建才是顺带的 |
| 代表 | MonoGS（[第 20.2 节](#sec-gs-track)）、子图刚体派 | HI-SLAM2（[第 20.4 节](#sec-gs-decoupled)）、Splat-SLAM |

**一个看似矛盾的事实**：真正“GS 只顺带做重建”的，恰是 GS *不*当引擎的 B 营；而“看着还不太像完整 SLAM”的，正是想让 GS 自己当引擎、后端还没长成的 A 营  [Matsuki et al., 2024]。A 营卡在“里程计 $+$ 重建”有三个结构性原因：*稠密全局 BA 太贵*（百万基元重渲染反传，只能退回廉价的子图刚体位姿图）、*刚体搬图太省力*（3DGS 支持闭式刚体变换，整块搬最省力；非刚性形变难，于是被回避）、*范式年轻*（3DGS 2023 才出现，回环 / 全局 BA 是 2024 之后才补的浪潮）。这是*发展阶段的快照，不是架构死胡同*。

> [!CAUTION]
> **陷阱：冠名“GS-SLAM” $\ne$ 几何由 GS 算**
>
> **错误**：见系统冠名 “GS-SLAM”、又有高斯地图参与，便以为它的深度 / 位姿 / 尺度都是 3DGS 算的。**后果**：完全看错系统的能力边界与计算瓶颈——把下游渲染开销当成定位开销，或高估 GS 的几何能力。**根因**：3DGS 完全可以只当*下游渲染器*。HI-SLAM2 的深度 / 位姿 / 尺度*全在 DROID 那层算完*，3DGS 只是搭在成熟几何骨架上的下游模块（取用算好的深度 / 位姿去建图渲染，不反过来参与定位）；反过来 MonoGS 那种才是“渲染本身就是跟踪器”。**正确**：读一篇 “GS-SLAM”，先问一句——*几何引擎到底是不是 GS？*（这正是 [第 20.3 节](#sec-gs-paradigm) 范式坐标要钉的事。）

### 地图表示之争：为什么偏偏是高斯

地图*表示*是高斯 SLAM 的地基——它直接决定**回环能不能搬地图、多机能不能拼、跑得快不快**。早期可渲染 SLAM 多用*隐式神经场*（NeRF  [Mildenhall et al., 2020] $\to$ iMAP / NICE-SLAM），有三条根本局限，头一个最致命：

1.  **神经场天然不支持刚体变换。**地图是烘进网络权重的函数 $f_{\boldsymbol\theta}(\mathbf x)$，$\mathbf x$ 是世界坐标——*没有一个可被直接重定位的显式基元*。回环闭合后想把一段漂掉的地图整体“挪正”，无法给它乘一个变换矩阵，只能重训 / 重编码，或去 warp 查询坐标（会扭曲已学到的特征）。多机对齐、回环纠正、全局合并因此极昂贵。

2.  **定位精度受限**——神经式位姿优化在真实噪声面前挣扎。

3.  **慢**——逐像素 ray marching，渲染与优化都重。

3DGS 取而代之的根本原因，正落在第一条的反面：

> [!TIP]
> **洞见：闭式刚体可搬 $=$ 高斯赢下多机的根**
>
> 3DGS 地图是一堆*显式*高斯，每个带均值 $\boldsymbol\mu_i$（3D 位置）与协方差 $\boldsymbol\Sigma_i=\mathbf R_i\mathbf S_i\mathbf S_i^\top\mathbf R_i^\top$（[第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)）。要对一段地图做刚体变换 $\mathbf T=(\mathbf R,\mathbf t)$，直接*闭式*：
>
>
> <a id="eq-gs-rigid"></a>
>
> $$
> \boldsymbol\mu_i \leftarrow \mathbf R\,\boldsymbol\mu_i+\mathbf t,\qquad
> \boldsymbol\Sigma_i \leftarrow \mathbf R\,\boldsymbol\Sigma_i\,\mathbf R^\top \tag{20.1}
> $$
>
>
> 瞬间、精确、无需重训。回环纠正就是这样“搬高斯”（下一章多机后端），多机把各自子图拼成全局图，也是给整块子图乘一个 $\mathbf T$。**“高斯天然适合多 Agent 位姿计算”的根，就是 [式 (20.1)](#eq-gs-rigid) 这两行闭式变换**——神经场没有它，点云有它但不可渲染。

把所有备选表示横着比一遍（不止 vs 神经场），高斯是“一身集齐”那个：

<a id="tab-gs-repr"></a>

*表 20.2：地图表示横向对比：高斯如何避开各家不足*

| 表示 | 不足 | 高斯如何避开 |
|:---|:---|:---|
| 体素（KinectFusion） | 内存大、分辨率有界、难大幅 warp | 自适应稀疏摆放 |
| 网格 | 拓扑难融合 | 无拓扑、点状基元 |
| surfel / 点云 | 不连续、难梯度优化 | 平滑连续可微 |
| 神经场（NeRF） | 逐像素 raycast 慢、刚体搬运难 | splatting 光栅化 $+$ 闭式刚体搬（[式 (20.1)](#eq-gs-rigid)） |

高斯 $=$ 似点 / surfel 的效率与可 warp 性 $+$ 平滑连续可微 $+$ 显卡 splatting 快——这正是 MonoGS  [Matsuki et al., 2024] 敢拿它当*唯一*表示的底气（[第 20.2 节](#sec-gs-track)）。

**第三条路：点图（point-map）。**还有一脉既不用神经场、也不用高斯，而让*前馈基石模型*直接输出逐像素点图当几何底座——MASt3R-SLAM  [Leroy et al., 2024] 一系（[第 20.5 节](#sec-gs-pointmap)）。三条表示底座的取舍轴是*可渲染性* $\times$（*刚体可搬性* / *优化代价* / *是否需位姿先验*）：3DGS 强在可渲染 $+$ 刚体可搬，神经场弱在刚体搬运，点图强在*免位姿先验*的前端关联。本章随后按这三条底座各立一个单机锚：MonoGS（3DGS / map-centric，[第 20.2 节](#sec-gs-track)）、HI-SLAM2（3DGS / hybrid 解耦，[第 20.4 节](#sec-gs-decoupled)）、MASt3R-SLAM（点图，[第 20.5 节](#sec-gs-pointmap)）；它们的多机子代留待下一章。

但在立锚之前，先把“渲染怎么就成了跟踪”这件最反直觉的事，从母方程一路推到 $\mathrm{SE}(3)$ 雅可比——这是 [第 20.2 节](#sec-gs-track) 的任务。

<a id="sec-gs-track"></a>
## 渲染即跟踪：把光度残差接进母方程
### 三步：取初值、冻结地图、对地图精化位姿

最反直觉的一步，是“渲染”怎么就成了“跟踪”。把它拆成三步，与 [第 20.3 节](#sec-gs-paradigm) 将定义的 map-centric 前端一一对应：

1.  **取初值**——先用廉价方法给当前帧一个粗位姿（恒速外推、帧到帧配准、或外部里程计）。纯光度优化有局部极小，初值好坏值不值得投入，留到本节末再谈。

2.  **冻结地图**——锁死所有高斯（$\boldsymbol\mu_i,\boldsymbol\Sigma_i,o_i,\mathbf c_i$ 全不动），只留相机位姿 $\mathbf T\in\mathrm{SE}(3)$ 当唯一变量。

3.  **对地图精化位姿**——按该位姿把冻结的高斯地图*渲*成图 $\hat{\mathbf I}(\mathbf T)$，与实拍 $\bar{\mathbf I}$ 相减，最小化光度残差、反传调位姿（analysis-by-synthesis / frame-to-model）。

写成母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的样子，这一步就是

<a id="eq-gs-track"></a>

$$
\mathbf T^\star=\arg\min_{\mathbf T\in\mathrm{SE}(3)}\sum_{\mathbf p}\big\lVert\,\hat{\mathbf I}_{\mathbf p}(\mathbf T)-\bar{\mathbf I}_{\mathbf p}\,\big\rVert_1 , \tag{20.2}
$$

（RGB-D 再加深度残差 $\lVert\hat{\mathbf D}_{\mathbf p}(\mathbf T)-\bar{\mathbf D}_{\mathbf p}\rVert_1$。）**与母方程比对**：状态退化为单帧位姿 $\mathbf T$，残差 $\mathbf e_{\mathbf p}=\hat{\mathbf I}_{\mathbf p}(\mathbf T)-\bar{\mathbf I}_{\mathbf p}$ 是*光度渲染误差*，地图冻结不动、只作参照。这与 [第 16 章](16_稠密建图.md) 的“先重建后渲染”正好倒过来——*用渲染损失直接驱动位姿*。要解出它，缺的只有一件：$\hat{\mathbf I}$ 对 $\mathbf T$ 的雅可比。

### 位姿雅可比：与 BA 同一套骨架

渲染 $\hat{\mathbf I}$ 经一长串映射依赖 $\mathbf T$，但这串的*头*与*尾*早是熟面孔：

> [!NOTE]
> **推导：渲染对位姿的雅可比链**
>
> 单个高斯投影到像面，链为
>
>
> $$
> \mathbf e_{\mathbf p}\ \xrightarrow{\ \alpha\text{ 合成}\ }\ \{\boldsymbol\mu_I,\boldsymbol\Sigma_I\}\ \xrightarrow{\ \text{投影}\ }\ \boldsymbol\mu_c=\mathbf T_{cw}\,\boldsymbol\mu_w\ \xrightarrow{\ \text{右扰动}\ }\ \mathbf T .
> $$
>
>
> **头一段**（残差 $\to$ 2D 高斯参数 $\boldsymbol\mu_I,\boldsymbol\Sigma_I$）是 3DGS 原生的 $\alpha$ 合成导数（[第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)），与位姿无关、CUDA 光栅器自带。**要补的只有末段**（2D 高斯参数 $\to$ 位姿），它又拆成两个已知块：
>
> 1.  *投影雅可比*（针孔，[第 1 章](01_相机模型.md)）：唯一的非线性是透视除法 $\div z$，
>
>
> <a id="eq-gs-projjac"></a>
>
> $$
> \mathbf J_\pi=\frac{\partial\boldsymbol\pi}{\partial\boldsymbol\mu_c}=\begin{bmatrix}f_x/z & 0 & -f_x x/z^2\\[2pt] 0 & f_y/z & -f_y y/z^2\end{bmatrix}\ (2\times3),\quad \boldsymbol\mu_c=(x,y,z)^\top . \tag{20.3}
> $$
>
>
> 2.  *位姿扰动雅可比*（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）：本书右扰动落在 $\mathbf T_{wc}$ 上——$\mathbf T_{wc}\!\leftarrow\!\mathbf T_{wc}\mathrm{Exp}(\delta\boldsymbol\xi)$，而点要经 $\mathbf T_{cw}=\mathbf T_{wc}^{-1}$ 变到相机系，*求逆把增量反号*：$\mathbf T_{cw}\!\leftarrow\!\mathrm{Exp}(-\delta\boldsymbol\xi)\mathbf T_{cw}$，故 $\tilde{\boldsymbol\mu}_c\!\leftarrow\!\mathrm{Exp}(-\delta\boldsymbol\xi)\tilde{\boldsymbol\mu}_c$。用恒等式 $\boldsymbol\xi^\wedge\tilde{\mathbf p}=\tilde{\mathbf p}^{\,\odot}\boldsymbol\xi$ 读出增量 $-\tilde{\boldsymbol\mu}_c^{\,\odot}\delta\boldsymbol\xi$——恰是齐次点扰动算子 $(\cdot)^\odot$ 的非零部分*取负*，增量落*相机系*：
>
>
> <a id="eq-gs-posejac"></a>
>
> $$
> \frac{\mathcal D\boldsymbol\mu_c}{\mathcal D\boldsymbol\xi}=-\,\tilde{\boldsymbol\mu}_c^{\,\odot}\Big|_{3\times6}=\big[\,\boldsymbol\mu_c^\wedge\ \ \ -\mathbf I_3\,\big]\ (3\times6). \tag{20.4}
> $$
>
>
> 两块相乘即位姿雅可比 $\dfrac{\mathcal D\boldsymbol\mu_I}{\mathcal D\boldsymbol\xi}=\mathbf J_\pi\big[\,\boldsymbol\mu_c^\wedge\ \ -\mathbf I_3\,\big]\ (2\times6)$；协方差支路 $\boldsymbol\Sigma_I=\mathbf J_\pi\,\mathbf R_{cw}\,\boldsymbol\Sigma_w\,\mathbf R_{cw}^\top\mathbf J_\pi^\top$（EWA 仿射近似，[第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)）再补一条同构链。整条梯度 $\sum_{\mathbf p}\frac{\partial\mathbf e}{\partial\hat{\mathbf I}}\frac{\partial\hat{\mathbf I}}{\partial\{\boldsymbol\mu_I,\boldsymbol\Sigma_I\}}\frac{\mathcal D\{\boldsymbol\mu_I,\boldsymbol\Sigma_I\}}{\mathcal D\boldsymbol\xi}$ 喂一阶优化器（Adam）即可。

> [!TIP]
> **洞见：渲染即跟踪的“新”，新在残差、不在雅可比**
>
> [式 (20.4)](#eq-gs-posejac) 的 $\pm\tilde{\boldsymbol\mu}_c^{\,\odot}$ 不是 3DGS 发明的——它与重投影 BA（[《状态估计》第 19.8 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-ba)）里点对相机位姿的雅可比、点到面 ICP、乃至 [第 8 章](08_激光SLAM.md) 里 FAST-LIO 点面残差 $\mathbf n^\top(\mathbf T\boldsymbol\mu-\mathbf q)$ 对位姿那条 $[\,-\boldsymbol\mu^\wedge\ \mathbf I\,]$，是*同一副骨架*（彼此差一个整体符号与一个伴随——因位姿指向与扰动侧不同）。**render-as-tracking 真正换掉的只是母方程里的*残差***：把重投影 / 点面误差换成*光度渲染误差*，前面的投影 $\mathbf J_\pi$ 与位姿块 $(\cdot)^\odot$ 原封不动。所以它一点不神秘——是 BA 的骨架接进了一条新的、可微渲染的观测链。

**代码：原版 3DGS 光栅器:投影雅可比就在 computeCov2D 里**

```cpp
// cuda_rasterizer/forward.cu :: computeCov2D  (EWA affine projection)
float3 t = transformPoint4x3(mean, viewmatrix);    // Gaussian center -> camera frame  mu_c
glm::mat3 J = glm::mat3(                            // pinhole projection Jacobian  J_pi
    focal_x / t.z, 0.0f, -(focal_x * t.x) / (t.z * t.z),
    0.0f, focal_y / t.z, -(focal_y * t.y) / (t.z * t.z),
    0, 0, 0);
glm::mat3 W = ...;                                  // 3x3 rotation R_cw from viewmatrix
glm::mat3 T = W * J;
glm::mat3 cov = transpose(T) * transpose(Vrk) * T; // Sigma' = J_pi R Sigma R^T J_pi^T  (EWA)
```

这段把 [式 (20.3)](#eq-gs-projjac) 坐实在真代码里——那个 `J` 逐元素就是针孔投影雅可比 $\mathbf J_\pi$，协方差支路 $\boldsymbol\Sigma_I=\mathbf J_\pi\mathbf R\boldsymbol\Sigma\mathbf R^\top\mathbf J_\pi^\top$ 也是光栅器*原生自带*（EWA 仿射近似，[第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)）。但看第一行：`viewmatrix` 是*常量*传进来的——原版 3DGS 是离线 SfM 定位，只把高斯的 $\{\boldsymbol\mu,\boldsymbol\Sigma,o,\mathbf c\}$ 当变量、*从不回传位姿梯度*。render-as-tracking 要补的“末段”（[式 (20.4)](#eq-gs-posejac)），正是让 `viewmatrix` 升格成待求位姿 $\mathbf T$ 后多挂的那条链——**怎么挂**，就是下面 MonoGS（显式手推）与 SplaTAM（隐式自动微分）的分野。

### 左扰动还是右扰动：殊途同归

[式 (20.4)](#eq-gs-posejac) 用本书右扰动主线，MonoGS 代码里却是*左*扰动 $\mathbf T\leftarrow\mathrm{Exp}(\boldsymbol\tau)\mathbf T$——不矛盾，关键看*位姿存哪个方向*：

> [!NOTE]
> **注**
>
> 扰动落哪个系，由“右扰动落源系 / 左扰动落目标系”与位姿指向共同决定（[《状态估计》第 19.10 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）。MonoGS 存 $\mathbf T_{cw}$（world$\to$camera），*左*扰动 $\mathrm{Exp}(\delta\boldsymbol\tau)\mathbf T_{cw}$ 把增量落*相机系*，得 $+\tilde{\boldsymbol\mu}_c^{\,\odot}=[\,-\boldsymbol\mu_c^\wedge\ \mathbf I_3\,]$（MonoGS 代码平移在前，写作 $[\,\mathbf I_3\ -\boldsymbol\mu_c^\wedge\,]$，即本式右乘 $\boldsymbol\Pi$），雅可比直接用相机系点 $\boldsymbol\mu_c$、光栅器手头就有；本书存 $\mathbf T_{wc}$（camera$\to$world），*右*扰动同样把增量落相机系，得 $-\tilde{\boldsymbol\mu}_c^{\,\odot}$（[式 (20.4)](#eq-gs-posejac)）——*整体差一个负号*，因为两套增量互为相反数：$\mathrm{Exp}(\delta\boldsymbol\tau)\mathbf T_{cw}=\big(\mathbf T_{wc}\mathrm{Exp}(-\delta\boldsymbol\tau)\big)^{-1}$，即 $\delta\boldsymbol\tau=-\delta\boldsymbol\xi$。**殊途同归**：两边都把增量钉在*传感器系*，这个负号被“雅可比与更新同侧”这条铁律*原样抵消*，最终解出的位姿更新完全相同——反过来说，抄来一条异侧雅可比却*不*换算，梯度方向就整个反了。这与 [第 8 章](08_激光SLAM.md) 里 FAST-LIO 存 $\mathbf R_{wb}$、用右扰动把误差落*机体系*以配 IMU 噪声，是同一套用心。

### 范式锚一：MonoGS

> [!WARNING]
> **论文精读：MonoGS：把渲染本身当跟踪器**
>
> **简称 & 出处**：MonoGS（*Gaussian Splatting SLAM*，Matsuki 等，CVPR 2024 Highlight，arXiv:2312.06741） [Matsuki et al., 2024]。
>
> **问题**：3DGS  [Kerbl et al., 2023] 惊艳，却要*离线 SfM 先给好所有相机位姿*才能优化高斯。能否把位姿也变成在线待求量，让一套 3D 高斯同时服务*跟踪 / 建图 / 渲染*？
>
> **核心思想**：以 3D 高斯为*唯一*表示。跟踪 $=$ 冻结地图、对其渲染配准求位姿（[式 (20.2)](#eq-gs-track)），靠首次显式给出的 $\mathrm{SE}(3)$ 解析位姿雅可比（[式 (20.4)](#eq-gs-posejac) 接进 EWA/3DGS 链）走 $\ge\!50$ 次 Adam 迭代/帧；建图 $=$ 窗口内联合优化高斯参数与关键帧位姿。
>
> **关键结果**：纯单目即可在线 SLAM，新视角合成与轨迹估计达当时 SOTA，甚至重建微小、半透明物体。显式表示带来两项额外好处：各向同性正则 $E_{iso}=\sum_i\lVert\mathbf s_i-\tilde s_i\rVert_1$ 压住高斯沿视线方向拉长的伪影；几何验证剪枝删多视不一致的新高斯。无显式回环，靠窗口联合优化 $+$ 每迭代随机回采 2 帧历史关键帧防遗忘维持全局一致，实际运行 $\sim\!3$ fps。
>
> **与本书关系**：MonoGS 是 [第 20.3 节](#sec-gs-paradigm) *map-centric* 范式的当代锚、本节渲染即跟踪的范本——把 [第 16.10.3 节](16_稠密建图.md#sec-dense-radiance-slam) 提到的 ElasticFusion “map-centric”哲学从面元延续到高斯。它解的仍是母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)，只是地图与位姿在窗口里*一起*当自由变量。
>
> **局限**：每帧对重高斯地图渲染配准既*贵*（$\sim\!3$ fps）又*脆*（光度残差易陷局部极小、地图没建好时跟踪跟着飘），单目尺度也脆。这三条弱点，正是 [第 20.4 节](#sec-gs-decoupled) 那条“脱钩前端”路线要绕开的。

### 显式还是隐式：SplaTAM 把跟踪交给自动微分

MonoGS 把 [式 (20.4)](#eq-gs-posejac) 那条解析位姿雅可比*亲手*推出、写进 CUDA 光栅器的反传里，由光栅器直接给出位姿梯度，再交给一阶 Adam 更新位姿——这是*显式求导*一极。同属 3DGS / map-centric / 渲染即跟踪、却走向另一极的，是把高斯与 SLAM 正式接上的开篇之作 SplaTAM：它*一行位姿雅可比都不写*，把位姿当可微变量，让光度残差经自动微分自己反传回来。

> [!WARNING]
> **论文精读：SplaTAM：把位姿交给自动微分的 RGB-D 高斯 SLAM**
>
> **简称 & 出处**：SplaTAM（*Splat, Track & Map 3D Gaussians for Dense RGB-D SLAM*，Keetha 等，CVPR 2024，arXiv:2312.02126） [Keetha et al., 2024]。
>
> **问题**：与 MonoGS 同一抱负——让一套 3D 高斯同时跟踪 / 建图 / 渲染；但问得更激进：*能否完全不手推位姿雅可比*，把定位交给可微渲染的自动微分？
>
> **核心思想**：三件事让在线自动微分跑得稳。**(1) 各向同性简化**——丢球谐、令 $\boldsymbol\Sigma_i=r_i^2\mathbf I_3$，每个高斯只剩 $8$ 参（颜色 $\mathbf c_i$、中心 $\boldsymbol\mu_i$、半径 $r_i$、不透明度 $o_i$），投影退化成各向同性圆盘，前 / 反向都更轻（各向同性是*论文默认*、非硬约束，官方后续提交已加回各向异性）。**(2) 轮廓掩码**——把 $\alpha$ 合成的“这束光线被挡住多少”累成一张可见性图 $S(\mathbf p)=\sum_i f_i(\mathbf p)\prod_{j<i}\big(1-f_j(\mathbf p)\big)$（$f_i$ 为第 $i$ 个高斯对该像素的有效不透明度，即 [式 (16.53)](16_稠密建图.md#eq-dense-gs-blend) 的 $\alpha_i$），编码*地图的认知不确定性*：$S\!\approx\!1$ 已建图实体、$S\!\approx\!0$ 未探索虚空。**(3) 隐式跟踪**——把当前帧位姿 $(\mathbf q_t,\mathbf t_t)$ 注册成可微叶子张量、冻结全部高斯，最小化轮廓门控的 RGB-D 残差
>
>
> $$
> L_t=\sum_{\mathbf p}\mathbf 1\!\big(S(\mathbf p)>0.99\big)\Big(\lVert\hat{\mathbf D}_{\mathbf p}-\bar{\mathbf D}_{\mathbf p}\rVert_1+0.5\,\lVert\hat{\mathbf I}_{\mathbf p}-\bar{\mathbf I}_{\mathbf p}\rVert_1\Big),
> $$
>
>
> 靠 `loss.backward()` $+$ Adam 一阶下降把梯度反传到位姿——*全程没有正规方程、没有* $\mathbf J^\top\mathbf J$。
>
> **关键结果**：纯靠“自动微分 $+$ 恒速初值 $+$ 轮廓门控”，RGB-D 在线跟踪与建图达当时 SOTA。最有力的一条消融——*去掉轮廓掩码，跟踪彻底失败*：新帧里“地图还没建到”的像素若也进残差，会把位姿往错处拉。
>
> **与本书关系**：SplaTAM 与 MonoGS 同解母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)、同走渲染即跟踪，唯一分水岭是*位姿梯度怎么来*——一个显式解析、一个隐式自动微分。这条轴就是下面这则洞见。
>
> **局限**：(1) 一阶 Adam 无二阶曲率，跟踪*很依赖初值*（靠恒速外推给出）；(2) 跟踪 / 建图*交替冻结*、并非位姿 $+$ 高斯联合 BA（代码里联合分支恒关）；(3) 各向同性牺牲视角相关外观，深度梯度亦未回传。

**代码：隐式跟踪骨架（SplaTAM，精简）:一个开关让位姿拿梯度**

```python
# get_loss(): one differentiable renderer; a switch picks who receives gradients
transformed = transform_to_frame(params, t_idx,
                gaussians_grad=not tracking,   # tracking: freeze the whole map
                camera_grad=tracking)          # tracking: only camera pose is a leaf var
im, _, depth, sil = Renderer(...)(transformed) # differentiable raster: color / depth / silhouette
mask = (sil > 0.99)                             # silhouette gate: trust well-mapped pixels only
loss = l1(depth, gt_depth, mask) + 0.5 * l1(im, gt_im, mask)
loss.backward(); optimizer.step(); optimizer.zero_grad()   # autodiff -> pose, no normal equations
```

> [!TIP]
> **洞见：显式解析雅可比 vs 隐式自动微分：同一条轴的两极**
>
> 同一个渲染即跟踪、同一个光度残差，*位姿梯度的来路*却分两极：
>
> - *显式*（MonoGS）：亲手写出 $\partial\boldsymbol\mu_c/\partial\boldsymbol\tau=[\,\mathbf I_3\ -\boldsymbol\mu_c^\wedge\,]$（MonoGS 的平移在前列序，即本书 $[\,-\boldsymbol\mu_c^\wedge\ \mathbf I_3\,]$ 右乘 $\boldsymbol\Pi$），写进 CUDA 光栅器的反传，位姿梯度由光栅器直接算出，再交给一阶 Adam——代价是要自己推导、自己接进光栅器。
>
> - *隐式*（SplaTAM）：位姿设成可微叶子，让自动微分替你反传——人不碰雅可比，同样用一阶梯度下降更新。
>
> 两者算出的梯度同样精确，喂的也都是一阶优化器，分野只在*谁来求导*（手写解析梯度 vs 自动微分）；这与 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 里“自己写雅可比装进 Gauss–Newton / LM、借 $\mathbf J^\top\mathbf J$ 近似二阶曲率”的那条分野不是一回事。**还要分清“显式 / 隐式”的两层义**：在*表示*层，3D 高斯是*显式*几何基元（对照 NeRF 把场景藏进 MLP 的*隐式*场，[第 16.10.2 节](16_稠密建图.md#sec-dense-radiance-gs)）；在*位姿求导*层，SplaTAM 用的是*隐式*自动微分（对照 MonoGS 的显式解析雅可比）。两层正交，一句话收口——**SplaTAM $=$ 显式表示 $+$ 隐式（自动微分）位姿求导**。

> [!NOTE]
> **注**
>
> 本节开头问过：初值值不值得投入？答案是值得。[式 (20.2)](#eq-gs-track) 是非凸光度优化，两条路线都只用一阶 Adam，只有梯度方向、没有曲率信息帮忙，都得靠好初值落进收敛盆地：初值一远（急转、抖动、丢帧打破恒速假设）就易陷局部极小，甚至把错位高斯写进地图、酿成不可逆漂移。所以 SplaTAM 必须配两道辅助——*恒速外推*给初值、*轮廓门控*限残差，把起点摆进盆地、把残差压在可信像素上。这与 [第 8 章](08_激光SLAM.md) 里 FAST-LIO 拿*IMU 预积分*给每帧一个强初值，是同一套用心；SplaTAM 没有 IMU，只能退而用恒速模型，初值自然更脆。

> [!CAUTION]
> **陷阱：“渲染即跟踪” $\ne$ 不需要初值**
>
> **错误**：以为靠渲染配准求位姿，就能从任意位姿收敛。**后果**：低纹理 / 弱光度梯度（白墙、过曝）或初值太差时跟踪发散，却归咎“高斯不行”。**根因**：[式 (20.2)](#eq-gs-track) 是*非凸*光度优化，收敛盆地有限、依赖第一步的初值；MonoGS 的“宽收敛盆地”是相对而言、非无条件。**正确**：仍要给一个像样的初值（恒速外推 / 帧到帧），并配置信度 / 掩码（$\alpha$、silhouette）压低没建好、不可信区的权重，只让可信像素主导。

<a id="sec-gs-paradigm"></a>
## 范式坐标：跟踪对齐谁、回环解谁
### 一个最小二乘，三个岔路

[第 20.1 节](#sec-gs-online) 立了一根轴（完整 SLAM vs 里程计，后端纠不纠漂）。本节立*另一根正交的轴*：跟踪对着谁、回环又解谁。这根轴在传统稀疏 SLAM 是个*假问题*，到 NeRF / 3DGS 才第一次成真——是**相对传统 SLAM 唯一真正新的那一极**，也最容易让人混淆。

任何稠密 SLAM 都在反复解 $\min_{\mathbf x}\lVert\mathbf y-f(\mathbf x)\rVert^2$（母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)）。范式之争只看三个*先后相扣*的岔路——前一个锁死后一个的可选范围，故有顺序、非彼此独立：

岔路 0 · 观测归宿（前置，定生死）  
每帧观测*留 body 系当相对量*（焊关键帧、全局地图 $\mathbf p^W=\mathbf T(\mathbf x)\,\mathbf p^B$ 临时拼出），还是*融进一张全局地图*（surfel / TSDF、丢相对性）？这一选决定地图*有没有独立几何自由度*，也就锁死岔路 2 能不能选“地图”。

岔路 1 · 跟踪参照（求位姿）  
每帧残差参照*地图*（render / 配准）还是*帧间*（光流 / 特征）？这步 $\mathbf x$ 永远是位姿。

岔路 2 · 回环自由变量（纠漂）  
纠漂时被解的 $\mathbf x$ 选*位姿*还是*地图几何*？

**为什么传统没有岔路 1。**传统地图稀疏、不可渲染，没人“渲染稀疏点云来跟踪”——选项根本不存在，脱钩是默认。NeRF / 3DGS 让地图*又重、又可微可渲染*，“要不要对着这张重地图 analysis-by-synthesis 跟踪”第一次成了真选择。*所以真正新的是“对重地图跟”那半；脱钩那半本就是 ORB-SLAM 套 3DGS。*（[第 20.2 节](#sec-gs-track) 的显式 / 隐式之分，整个活在“对地图跟”这一侧内部。）

### 三个名字，一格一列一行

> [!TIP]
> **洞见：litmus：被解的自由变量 $\mathbf x$ 是谁**
>
> 判一篇稠密 SLAM 的耦合范式，只问*回环纠漂时优化器解的 $\mathbf x$ 是什么*：解*地图几何* $\Rightarrow$ **map-centric**（且前端也对地图，纯粹形态，占 2$\times$2 一个*格*）；解*位姿* $\Rightarrow$ **pose-centric**（后端解位姿这*一整列*）；前端*根本不碰地图* $\Rightarrow$ **hybrid**（前端脱钩这*一整行*）。一格、一列、一行，形状都不同，自然不是三兄弟。

把前端（对不对地图）作行、后端（解谁）作列，2$\times$2 摆开（[表 20.3](#tab-gs-paradigm)）：

<a id="tab-gs-paradigm"></a>

*表 20.3：耦合范式 2$\times$2：行 $=$ 前端跟不跟地图，列 $=$ 后端解谁*

| 前端 $\downarrow$／后端 $\rightarrow$ | 解地图 | 解位姿 | 无回环（里程计） |
|:---|:---|:---|:---|
| **对地图跟** | ElasticFusion〔纯 map-centric〕 | FAST-LIO-SLAM、ORB-SLAM | 裸 FAST-LIO2、MonoGS$^\ast$ |
| **不碰地图（hybrid）** | 罕见 / 空 | **HI-SLAM2**、MAGiC | 纯 DROID-VO |

$^\ast$ MonoGS 对渲染昂贵的地图做跟踪、无显式回环，靠窗口联合优化近似全局一致。**读法**：map-centric $=$ 左上一格；pose-centric $=$“解位姿”整列；hybrid $=$“不碰地图”整行。HI-SLAM2 落在 hybrid 行 $\cap$ pose-centric 列 $=$ *既是 hybrid 又是 pose-centric*（两标签答不同岔路、不打架）。

### 逐个范式：用自由变量的语言

map-centric（地图为自由变量）  
观测融进全局可形变地图、丢 body 系相对性 $\Rightarrow$ 地图长出独立几何自由度。前端残差对地图（render / 对 surfel 的 ICP），地图此刻冻结不动、解位姿；后端 $\mathbf x=$*地图几何*（移 surfel / 形变节点），位姿 $=h(\mathbf x)$ 是副产品——其代表作 ElasticFusion 的论文标题就写着 *Without a Pose Graph*。弱点：每帧对重地图配准贵、光度陷局部最小、地图质量差 $\to$ 跟踪跟着差。

pose-centric（位姿为自由变量）  
观测留 body 系相对量焊关键帧；地图 $\mathbf p^W=\mathbf T(\mathbf x)\,\mathbf p^B$ 临时拼、无独立自由度 $\Rightarrow$ *只能解位姿*。前端不限定（对地图如 FAST-LIO、对帧如 ORB），解的都是位姿；后端 $\mathbf x=$*位姿*，地图无独立自由度，按新位姿刚体重贴（[式 (20.1)](#eq-gs-rigid)）。弱点：地图只能*刚体重贴*，关键帧 / 子图*内部*漂移焊死——这是低成本换来的局限。

hybrid（脱钩前端 $+$ 借来的位姿后端）  
观测也留 body 系相对量。前端残差*只在帧间*、式里*没有地图项* $\mathbf y=\check{\mathbf p}_{ij}-\boldsymbol\pi\big(\mathbf T_{ij}(\mathbf x)\,\boldsymbol\pi^{-1}(\mathbf p_i,d_i)\big)$，地图（3DGS）纯下游、连跟踪都不看它；后端照搬 pose-centric。本质：**hybrid $=$“脱钩前端”$+$“pose-centric 后端”的合称**，不是与 pose-centric 并列的第三极。动因：躲开 map-centric“每帧对重高斯地图跟、又贵又脆”那个坑。

### 一个回环，两种修法（与一个易错点）

绕屋一圈回起点、地图现裂缝。两种修法各钉一次自由变量：**pose-centric** 调每个相机位姿、误差摊位姿图，地图跟着位姿归位（*动轨迹*）；**map-centric** 直接让地图表面形变、误差摊给地图（*动地图*）。

> [!CAUTION]
> **陷阱：“改关键帧来改地图” $=$ pose-centric，不是 map-centric**
>
> **错误**：见回环后地图被纠正，就以为是 map-centric。**后果**：把 FAST-LIO-SLAM、HI-SLAM2、子图刚体派全误判成 map-centric，litmus 失灵。**根因**：纯 map-centric（ElasticFusion）改的是*地图节点*（deformation graph 直接形变面元）；而“改关键帧位姿 $\to$ 拖动地图”解的仍是*位姿*，是 pose-centric。**正确**：只问 litmus——优化器的自由变量 $\mathbf x$ 是地图几何还是位姿。子图刚体派（MAGiC / LoopSplat）整块高斯子图刚体挪位，解的是子图位姿，仍归 pose-centric。

> [!NOTE]
> **注**
>
> **LiDAR 锚点：FAST-LIO-SLAM $\leftrightarrow$ HI-SLAM2 同构.** 读者的母语里早有这套坐标（[第 8 章](08_激光SLAM.md)）。**FAST-LIO2**（裸里程计）对 ikd-Tree 地图做点面配准求位姿、地图冻结不动——“对地图跟”行、无回环格。挂上 **FAST-LIO-SLAM**（Scan Context $+$ GTSAM 外挂位姿图回环）后，回环解位姿、地图跟着刚体归位——*pose-centric*。这与 HI-SLAM2“DROID 前端 $+$ $\mathrm{Sim}(3)$ 位姿图回环、3DGS 只作下游”*结构同构*，只是前端测量从点面换光流、地图从点云换高斯。换言之：把 FAST-LIO-SLAM 的点云地图换成可渲染高斯、点面前端换成可微渲染或光流，就得到本章的系统。

<a id="sec-gs-decoupled"></a>
## 解耦式几何感知高斯 SLAM
### 装配：DROID 打底，高斯当下游

HI-SLAM2 是 [第 20.3 节](#sec-gs-paradigm) 那张 2$\times$2 表里 hybrid 行 $\cap$ pose-centric 列的本体，也是 [第 20.1 节](#sec-gs-online) “完整 SLAM” B 营的代表。它把四件事分给四个成熟模块（[表 20.4](#tab-gs-hislam2)），*没有一件让 3DGS 去算几何*：

<a id="tab-gs-hislam2"></a>

*表 20.4：HI-SLAM2 四模块：几何全在 DROID/PGBA 那层，3DGS 是下游*

| 模块 | 干什么 | 来路 |
|:---|:---|:---|
| 在线跟踪 | 学习式稠密 BA 估位姿 $+$ 逐像素深度 | DROID 光流 BA（[第 18 章](18_学习赋能的SLAM.md)） |
| 在线回环 | 光流距离检测 $+$ $\mathrm{Sim}(3)$ PGBA | 治单目尺度漂移 |
| 连续建图 | 增量几何感知 3DGS（深度 / 法向监督） | 3DGS 只作下游渲染 |
| 离线精修 | 全 BA $+$ 位姿-地图联合 $+$ TSDF 网格 | 三段收尾（[第 20.7 节](#sec-gs-geom)） |

**跟踪 $=$ DROID 稠密光流 BA  [Teed et al., 2021]。**RAFT 式循环光流给出逐像素对应 $\check{\mathbf p}_{ij}=\mathbf p_i+\mathbf f$，最小化重投影残差（HI-SLAM2 论文 Eq.1）

<a id="eq-gs-droidba"></a>

$$
\arg\min_{\mathbf T,\,\mathbf d}\sum_{(i,j)\in\mathcal E}\big\lVert\,\check{\mathbf p}_{ij}-\boldsymbol\pi\big(\mathbf T_{ij}\,\boldsymbol\pi^{-1}(\mathbf p_i,\mathbf d_i)\big)\big\rVert^2_{\boldsymbol\Sigma_{ij}} , \tag{20.5}
$$

权 $\boldsymbol\Sigma_{ij}$ 是光流置信度（遮挡 / 弱纹理降权），*位姿 $\mathbf T$ 与逆深度 $\mathbf d$ 一起解*（稠密 BA、非仅位姿；Schur 先位姿后回代深度，[第 5.8.2 节](05_视觉里程计.md#sec-vo-schur)）。这正是 [第 20.3 节](#sec-gs-paradigm) 说的 hybrid 前端——式里*没有一个高斯项*。[第 18 章](18_学习赋能的SLAM.md) 已完整推导 DROID，此处原样借用，只接一层*深度代理*：DROID 输出的逐像素逆深度反投影成点云，当高斯地图的种子。

### JDSA：把单目深度先验的尺度对齐（头号原创）

DROID 的稠密深度在低纹理、低光流置信区是空的；补一张单目深度先验（Omnidata 预测网，[第 18 章](18_学习赋能的SLAM.md)）能填洞，但*先验是相对深度、尺度逐区不一致*，直接用会把几何拉歪。HI-SLAM2 的核心设计 JDSA（Joint Depth-Scale Alignment）用一张*逐像素空间变化的 scale 网格*对齐：每张先验配一个 $2\times2$ 的 scale 网格 $\mathbf s_i$，像素处 scale 由双线性插值 $\mathrm{Bi}(\mathbf p_i,\mathbf s_i)$ 给出，先验因子

<a id="eq-gs-jdsa"></a>

$$
r_d=\big\lVert\,\check{\mathbf d}_i\cdot\mathrm{Bi}(\mathbf p_i,\mathbf s_i)-\mathbf d_i\,\big\rVert^2 , \tag{20.6}
$$

$\check{\mathbf d}_i$ 是相对深度先验、$\mathbf d_i$ 是系统深度。**JDSA 单独解、不混进主 BA**——否则尺度自由度会让尺度漂移难收敛。它靠一次 Schur 消元（[第 5.8.2 节](05_视觉里程计.md#sec-vo-schur)）：scale 块小、深度块对角，先解 $\Delta\mathbf s$ 再回代 $\Delta\mathbf d$。

> [!TIP]
> **洞见：为什么深度块对角——Schur 才便宜**
>
> JDSA 的深度块 $\mathbf C$ 是*对角*的，关键在 [式 (20.6)](#eq-gs-jdsa) 里 scale 只乘在*先验常量* $\check{\mathbf d}_i$ 上、不跨像素耦合深度变量——于是逐像素深度彼此独立，$\mathbf C$ 对角、Schur 补里的 $\mathbf C^{-1}$ 廉价。这与重投影 BA“结构块（路标）对角、先消结构”是*同一个便宜*（[《状态估计》第 19.8 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-ba)），只是这里被消的是逐像素深度、留下一个小小的 scale 系统。去掉 JDSA，低纹理区要么空洞、要么被未对齐的先验拉歪——它是 HI-SLAM2 几何质量的关键环节。

> [!NOTE]
> **注**
>
> **论文与代码的口径差.**JDSA 在*视差*（逆深度）空间做，故 [式 (20.6)](#eq-gs-jdsa) 的深度雅可比 $\mathbf J_d=\mathbf 1$ 精确（`geom/ba.py` 里精确逆深度雅可比 $-1/\mathbf d^2$ 被注释掉、直接置一）；深度 / 法向先验网是 Omnidata（两个单任务 DPT，非 Metric3D）。这些是“论文没明说、读代码才见”的口径。

### $\mathrm{Sim}(3)$ 回环：治单目尺度漂移

单目重建的尺度随路程缓慢漂移，回环闭合时两端尺度对不上。**为何用 $\mathrm{Sim}(3)$（7 自由度、含尺度）而非 $\mathrm{SE}(3)$**：$\mathrm{SE}(3)$ 锁死 scale$=1$、纠不了尺度漂移；$\mathrm{Sim}(3)$ 多出的那一维相似变换正好吸收尺度差（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。

**回环检测无外观描述子**——纯*光流距离*（共视几何）：三闸把关（光流距离够近、相机朝向夹角够小、帧序在窗口外），每次取 top-$k$ 候选。这与下一章 MAGiC 一脉用 DINOv2 外观描述子检索回环*走相反路线*（几何 vs 外观），是两类多机系统的一个分水岭。

检出后做 $\mathrm{Sim}(3)$ 位姿图优化（PGBA）：位姿升到 $\mathrm{Sim}(3)$，相对位姿误差

<a id="eq-gs-sim3pgo"></a>

$$
\mathbf e_{ij}=\mathrm{Log}\big(\mathbf S_{ij}^{-1}\,\mathbf S_i^{-1}\,\mathbf S_j\big),\qquad \mathbf S\in\mathrm{Sim}(3), \tag{20.7}
$$

就是 [《状态估计》第 19.9 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-posegraph) 的位姿图、把群换成含尺度的 $\mathrm{Sim}(3)$；几步高斯牛顿解完，每帧得一个尺度校正 $\Delta s$。位姿一动，地图*跟着*动——高斯均值与朝向按相对 $\mathrm{SE}(3)$、scale 按 $\mathrm{Sim}(3)$ 闭式形变（HI-SLAM2 论文 Eq.12），正是 [第 20.3 节](#sec-gs-paradigm) 里“pose-centric 回环、地图按新位姿刚体重贴”那一步（[式 (20.1)](#eq-gs-rigid) 的含尺度版）。

### 几何感知建图：既渲得真、又测得准

种子高斯由关键帧逆深度反投影点云得到（均值 $\boldsymbol\mu$、scale 取最近 3 邻均距、颜色直接取像素 RGB 而非球谐——省 view-dependent 一路，回环搬高斯也不必重算颜色）。建图损失在光度之外叠两条*几何监督*：

<a id="eq-gs-geoloss"></a>

$$
\mathcal L=\lambda_c\mathcal L_c+\lambda_d\mathcal L_d+\lambda_n\mathcal L_n+\lambda_s\mathcal L_s , \tag{20.8}
$$

$\mathcal L_n$ 法向项（渲染深度梯度叉积出的法向 vs Omnidata 法向先验、cosine 对齐）、$\mathcal L_s$ scale 正则。再加一项*无偏深度*（RaDe-GS）：取光线与高斯的*实际交点*深度、而非高斯*均值*深度，去掉中心偏置——这一步让渲染深度可信，下游 TSDF 才融得准（[第 20.7 节](#sec-gs-geom)）。

> [!TIP]
> **洞见：“几何引擎不是 GS”在这里落地**
>
> 回看 [第 20.1 节](#sec-gs-online) 那条 pitfall：HI-SLAM2 的深度、位姿、尺度全在 DROID/PGBA 那层算完，3DGS 只是*取用*算好的深度 / 位姿去建图、再用法向 / scale 正则把面贴平。所以它“渲得真”靠 3DGS、“测得准”靠几何监督 $+$ 无偏深度，而*定位精度*靠的根本不是高斯——这正是 B 营“GS 当渲染器”的样板。

### 范式锚二：HI-SLAM2

> [!WARNING]
> **论文精读：HI-SLAM2：给可渲染地图配一套成熟几何后端**
>
> **简称 & 出处**：HI-SLAM2（*Geometry-Aware Gaussian SLAM for Fast Monocular Scene Reconstruction*，Wei Zhang 等，IEEE T-RO 2025，arXiv:2411.17982） [Zhang et al., 2025]。
>
> **问题**：MonoGS 那类 map-centric（[第 20.2 节](#sec-gs-track)）每帧对重高斯地图渲染配准——又贵又脆、单目尺度脆、且无真回环。能否给可渲染高斯地图配一套*成熟、准、有真全局优化*的几何后端？
>
> **核心思想**：彻底脱钩（[第 20.3 节](#sec-gs-paradigm) 的 hybrid）。跟踪交给 DROID 稠密光流 BA（[式 (20.5)](#eq-gs-droidba)）、回环交给 $\mathrm{Sim}(3)$ PGBA（[式 (20.7)](#eq-gs-sim3pgo)），3DGS 退为*几何感知*的下游地图。真正的单点原创是 JDSA 的 $2\times2$ scale 网格（[式 (20.6)](#eq-gs-jdsa)）与接 3DGS 的地图形变。
>
> **关键结果**：纯单目 RGB 的*完整*稠密 SLAM，在线跟踪精度反超经典稠密法，几何感知高斯经 TSDF 出可测网格——正面兑现了 [第 16.10.3 节](16_稠密建图.md#sec-dense-radiance-slam) 留下的“辐射场 SLAM 重在重建”那道悬念。
>
> **与本书关系**：它是 [第 20.3 节](#sec-gs-paradigm) hybrid $\cap$ pose-centric 的本体、与 [第 8 章](08_激光SLAM.md) FAST-LIO-SLAM 结构同构；其两支多机扩展（MCGS、MAGS）是下一章的主线之一。
>
> **局限**：跟踪 / 回环*不在 GS 上重新发明*、而是继承 DROID 与前作 HI-SLAM 的 $\mathrm{Sim}(3)$ PGBA——“GS-SLAM”名字陷阱（[第 20.1 节](#sec-gs-online)）的典型；后端是*离线*收尾（全 BA $+$ 联合精修跑完才补一次全局），运行时各帧仍以未校正位姿前进；子图 / 关键帧*内部*漂移仍焊死（pose-centric 通病，[第 20.3 节](#sec-gs-paradigm)）。

<a id="sec-gs-pointmap"></a>
## 前馈点图 SLAM：另一条表示底座
### 第三条表示底座：点图

[第 20.1 节](#sec-gs-online) 列过三条表示底座，前两节走的是 3DGS 一支（MonoGS 的 map-centric、HI-SLAM2 的 hybrid）。第三条*既不用高斯、也不用神经场*：让前馈基石模型直接输出*逐像素 3D 点图*（point-map）当几何底座。

基石模型（MASt3R  [Leroy et al., 2024]，[第 18 章](18_学习赋能的SLAM.md)）输入两张图、直接回归出*同一坐标系下*的逐像素 3D 点 $\mathbf X$（带置信度 $\mathbf C$）——一步给出几何*与*跨图对应，*不需要相机位姿、甚至不需要内参先验*。这正是点图相对 3DGS / 神经场的取舍轴落点（[第 20.1 节](#sec-gs-online)）：*强在免位姿先验的前端关联*（前馈直接给几何对应），*弱在不可渲染*（要新视角得再转一道）。

> [!NOTE]
> **注**
>
> **点图底座的家谱.**MASt3R 不是孤例，而是 DUSt3R 开创的*前馈点图*一脉的一支。原型 **DUSt3R** 把“先求相机、再求几何”的传统链整个倒过来：一个 Transformer 输入两张*无位姿、无内参*的图，直接回归*统一在第一相机系*下的逐像素点图，内外参反倒是*事后从点图反解*——几何不再过 SfM 前端。**MASt3R** 在其上加一个稠密描述子头，换来度量级的局部匹配（MASt3R-SLAM 的射线匹配正用它）。同脉兄弟各补一块在线 / 多视不足：**Spann3R** 加空间记忆做增量、**CUT3R** 用递归持久状态做在线、**Fast3R** 一次前向处理多图、**VGGT** 一张大网同出位姿 / 深度 / 点图（**MonST3R** 则把它推广到动态视频，呼应 [第 22 章](22_动态与可变形SLAM.md)）。MASt3R-SLAM 取这家谱里*最适合做匹配*的 MASt3R 当地基、再套上 SLAM 回路——*底座给免位姿的关联，SLAM 给时序与闭环*。

### 点图怎么撑起一套 SLAM

把双视先验做成实时单机稠密 SLAM，要回答“匹配 / 跟踪 / 建图 / 回环 / 后端”各用什么。MASt3R-SLAM 的答案每一格都把点图用到底：

- **匹配**：不暴力搜描述子，而把参考帧点图归一化成*射线图*（每像素一条单位射线 $\psi(\mathbf X)=\mathbf X/\lVert\mathbf X\rVert$），对来帧每个 3D 点迭代调它在参考帧的像素位置、直到*射线角误差*最小（CUDA 里 10 轮 LM、约 2 ms）。

- **跟踪**：通用相机模型 $\psi$ $+$ ray/range 残差 $E_r=\sum\lVert\psi(\tilde{\mathbf X}_k^k)-\psi(\mathbf T_{kf}\mathbf X_f^f)\rVert$，对相对 $\mathrm{Sim}(3)$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）做高斯牛顿——*无内参也能跑*。

- **建图**：置信度加权点图融合（多视滑动平均压噪）。

- **回环**：同一网络特征做 ASMK 增量检索、解码加边。

- **后端**：二阶 $\mathrm{Sim}(3)$ 全局高斯牛顿、稀疏 Cholesky、钉死首帧消 gauge 自由度（[《状态估计》第 19.9 节](../状态估计/12_批量非线性最小二乘与因子图优化.md#sec-nlopt-posegraph)）。

> [!TIP]
> **洞见：比方向、不比点——ray 残差为何抗错**
>
> 全文最值得学的一个选择，是跟踪残差比*射线方向*而非*3D 点本身*。直接最小化 3D 点误差对*深度预测错误*极敏感（基石模型的深度时常不一致）；把点归一化成单位射线、只比*方向*，对深度错误天然不敏感、角误差还有界抗外点。代价是纯旋转下射线全平行、解不出平移（退化），于是再加一个*小权重*的距离残差补住这个退化方向。“ray 主 $+$ dist 辅 $+$ 通用相机”这一组设计是它免内参能力的关键——也是继 [第 20.2 节](#sec-gs-track) 光度残差、[式 (20.5)](#eq-gs-droidba) 重投影残差之后，又一种把母方程残差*换皮*的范例。

### 范式锚三：MASt3R-SLAM

> [!WARNING]
> **论文精读：MASt3R-SLAM：拿前馈三维先验当 SLAM 地基**
>
> **简称 & 出处**：MASt3R-SLAM（*Real-Time Dense SLAM with 3D Reconstruction Priors*，Murai、Dexheimer、Davison，CVPR 2025，arXiv:2412.12392） [Murai et al., 2025]。
>
> **问题**：经典稠密 SLAM 要标定相机、要从零估深度与对应。能否直接*借用*一个输入两张图就输出逐像素 3D 点的基石模型当 SLAM 的几何地基——*连内参都不要*？
>
> **核心思想**：以点图为唯一几何表示。点图迭代投影*匹配*替光流、ray/range 残差 $+$ 通用相机 $\psi$ 做*跟踪*、置信度加权*融合*做地图、ASMK *检索*回环、二阶 $\mathrm{Sim}(3)$ 全局 GN 做*后端*。
>
> **关键结果**：实时（约 15 FPS）单机稠密 SLAM，*不假设任何参数相机模型*（只设单一光心），无内参也能跑。
>
> **与本书关系**：它是 [第 20.1 节](#sec-gs-online) 三条表示底座里*点图*那条的当代锚——与 3DGS 两支（[第 20.2 节](#sec-gs-track)、[第 20.4 节](#sec-gs-decoupled)）并列；其单机点图栈，是下一章 CoMo3R 多机扩展*逐件复制*的源头。
>
> **局限**：点图*不可渲染*（要逼真新视角得再接一层渲染）；几何精度受基石模型深度一致性所限（ray 残差正为绕开这点而设）；尺度仍是 $\mathrm{Sim}(3)$ 的自由度（相对、非度量）。

<a id="sec-gs-gallery"></a>
## 更广的谱系：3DGS 当点云、当 HDR、当跨模态底座
前面立了四个*深锚*（MonoGS / SplaTAM 的渲染即跟踪、HI-SLAM2 的解耦、MASt3R-SLAM 的点图），把范式坐标（[第 20.3 节](#sec-gs-paradigm)）撑开。但 2024–25 的 3DGS-SLAM 远不止这四家。本节不再逐系统深挖，而是把一批代表作*挂回*已立好的母方程 $+$ 范式坐标——看它们各自换掉了哪个零件。贯穿这一批的，是一条朴素的观察。

> [!TIP]
> **洞见：剥掉外观，3DGS 就是一朵点云**
>
> 一个 3D 高斯 $g_i=\{\boldsymbol\mu_i,\boldsymbol\Sigma_i,o_i,\mathbf c_i\}$，若*略去*可渲染那部分附加属性（球谐颜色 $\mathbf c_i$、不透明度 $o_i$、乃至协方差 $\boldsymbol\Sigma_i$），剩下的均值 $\boldsymbol\mu_i$ 就是一个*三维点*——整张高斯地图于是*本就是一朵点云*。这条朴素观察打开一扇门：**凡成熟的点云算法（ICP 配准、ORB 关键点、点面残差、激光配准），都能直接架到 3DGS 上**，换来这些经典方法在真实世界里被反复验证过的*稳定性与工程实用性*，而“可渲染”成了顺带的收获。下面三类系统，正是从这扇门里走出来的。

### 3DGS 当点云：把跟踪交还给 ICP 与 ORB

这一类*不*让渲染当跟踪器（与 [第 20.2 节](#sec-gs-track) 的 map-centric 相反），而把定位*整段交还*给经典几何前端，3DGS 退为下游可渲染地图——正是 [表 20.1](#tab-gs-camps) 那张表里 B 营“经典 SLAM $+$ GS 渲染器”的具体落地：

- **Photo-SLAM**（CVPR 2024）把 **ORB-SLAM**（特征跟踪见 [第 5 章](05_视觉里程计.md)）的*稀疏特征跟踪 $+$ 关键帧位姿图*整套搬来当前端，3DGS 只取用算好的位姿去增量建图、渲染——与 HI-SLAM2 同属“GS 当渲染器”，只是前端从 DROID 换成更轻的稀疏 ORB。

- **GS-ICP SLAM**（2024）更直白：把高斯均值当点云、用 **G-ICP**（广义 ICP，[第 4.9 节](04_点云处理.md#sec-pc-gicp)）做*帧到地图*配准求位姿——跟踪残差就是 [第 8 章](08_激光SLAM.md) 里点面 / 点点那条 $[\,-\boldsymbol\mu^\wedge\ \ \mathbf I\,]$ 骨架（[表 20.6](#tab-gs-lidar)），与渲染*无关*。

- **RTG-SLAM**（SIGGRAPH 2024）在 ICP 跟踪之上再接*ORB 关键点后端优化*，并刻意维持*紧凑*高斯（不透明度趋零即删、按需新增），换来*实时 $+$ 准 $+$ 高工程可用性*——把“GS 当点云接经典”这条路推到了落地。

> [!NOTE]
> **注**
>
> **这一类几乎都是 B 营：3DGS 只当渲染器、几何靠经典.**按 [第 20.3 节](#sec-gs-paradigm) 的 litmus，它们的*几何引擎*是 ICP / ORB（不是 GS）：跟踪对着*经典几何*（稀疏特征图 / 当点云的高斯）做配准、回环解*位姿*（位姿图 / 关键点 BA），3DGS 退为下游可渲染地图。这正坐实 [第 20.1 节](#sec-gs-online) 那条 pitfall——读到“GS-ICP / Photo-SLAM”别被“GS”三字误导成 map-centric：*几何根本不是 GS 算的*。唯一的例外是下面 I$^2$-SLAM，它反过来真让渲染当跟踪器（A 营）。

### 反向用复杂光场：I$^2$-SLAM 的物理渲染与 HDR

前一类*弱化*高斯的外观、当点云用；**I$^2$-SLAM**（ECCV 2024）走*反*方向——把 3DGS “能精细建模复杂光场”这一长处用到底。它在 3DGS 的渲染链里*补回真实成像的物理过程*：运动模糊（曝光期间相机位姿连续变化的积分）与色调映射（HDR 辐射 $\to$ LDR 像素的非线性 tone-mapping）。如此一来，渲染损失比对的不再是“理想小孔成像”出的一张干净图，而是*物理上更逼真*的一张图，于是能在重建*HDR 辐射场*的同时把相机位姿*估得更准*——因为运动模糊 / 曝光不再被当成噪声，而被显式建模进残差。这与 [第 20.5 节](#sec-gs-pointmap) MASt3R-SLAM 的 ray 残差“换皮母方程”是一类思路：都在母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls) 的*观测模型*上做文章，只不过 I$^2$-SLAM 加细的是*成像物理*、而非*几何关联*。

### 跨模态底座：LiDAR $+$ 3DGS

3DGS 当点云的另一项好处，是*天然易与激光融合*。一批 LiDAR $+$ 3DGS 系统（2024–25）把激光点云的*度量几何*与 3DGS 的*可渲染外观*缝在一张图里：激光给准距离 / 准尺度（绕开单目尺度漂移，[第 20.4 节](#sec-gs-decoupled)）、3DGS 给逼真渲染与稠密外观。其意义不在某个具体系统，而在坐实一个判断——**3DGS 可充当*跨多种传感器模态*的统一地图表示**：RGB、RGB-D、激光都能往这张高斯图上“泼”。这与 [第 20.8 节](#sec-gs-pitfalls) “与激光 SLAM 对照”一表互为表里：那里把高斯地图*对照*激光栈逐件拆解，这里则是两者*合体*。

<a id="tab-gs-gallery"></a>

*表 20.5：把谱系挂回 [表 20.1](#tab-gs-camps) 的 A/B 营：3DGS 是引擎还是渲染器*

| 系统 | 传感器 | 跟踪用什么（换的“残差”零件） | 3DGS 角色 |
|:---|:---|:---|:---|
| Photo-SLAM | 单目 / RGB-D | ORB 稀疏特征重投影 | 渲染器（几何 $=$ ORB-SLAM，B 营） |
| GS-ICP SLAM | RGB-D | 高斯当点云、G-ICP 配准 | 渲染器（几何 $=$ ICP，B 营） |
| RTG-SLAM | RGB-D | ICP $+$ ORB 关键点后端 | 渲染器（几何 $=$ ICP/ORB，B 营） |
| I$^2$-SLAM | 单目 | 物理渲染光度（含模糊 / tone-map） | 引擎（渲染即跟踪，A 营） |
| LiDAR $+$ 3DGS | 激光 $+$ 相机 | 激光点面配准 | 渲染器（几何 $=$ 激光，B 营） |

读法与 [表 20.1](#tab-gs-camps)、[表 20.3](#tab-gs-paradigm) 一致：这一整张表里没有一个系统跳出母方程 [《数学基础》式 (1.14)](../数学基础/01_初识SLAM.md#eq-intro-nls)，它们各自只换了*残差*（ORB 重投影 / ICP 点配准 / 物理渲染光度 / 点面）这一个零件，骨架（右扰动位姿雅可比、Schur、位姿图）原样。把一篇新 “GS-SLAM” 读懂的最快办法，仍是 [第 20.1 节](#sec-gs-online) 那句：*先问它换了母方程的哪个零件。*

<a id="sec-gs-geom"></a>
## 从高斯到网格：几何感知与表面导出
### 高斯先贴成面，深度才可信

3DGS 的高斯本是*体*椭球，直接取深度有偏，出网格会噪。要出可测网格，得先让高斯*贴面*：[第 20.4 节](#sec-gs-decoupled) 的法向监督 $\mathcal L_n$ 与 scale 正则 $\mathcal L_s$ 把椭球压扁、把朝向对齐表面法向；再用无偏深度（取光线-高斯交点、而非均值深度，[第 20.4 节](#sec-gs-decoupled)）去掉中心偏置。两步之后，渲染深度才够准、可拿去融。

### 网格出口：渲染深度过 TSDF

有了可信的渲染深度，出网格就*不必另起炉灶*——直接复用经典稠密那条成熟管线（[第 16 章](16_稠密建图.md)）：把各关键帧的渲染深度做 TSDF 融合（[第 16.5 节](16_稠密建图.md#sec-dense-tsdf)）、再 Marching Cubes 抽等值面（[第 16.7 节](16_稠密建图.md#sec-dense-mesh)）。HI-SLAM2 的实现就是一个*独立脚本*（SLAM 跑完单独执行 `tsdf_integrate.py`、Open3D 体素块网格、voxel $0.03$），不在建图回路内。

> [!NOTE]
> **注**
>
> **与面元一脉相承.**[第 16.6 节](16_稠密建图.md#sec-dense-surfel) 说过一句：把带朝向的“小圆盘”面元换成带不透明度的三维高斯椭球，就通向可渲染地图。本章正是那句的兑现——而出网格时，高斯又被*压扁回*近似面元的薄片、走和面元 / TSDF 同一条网格化老路。**表示换了皮，几何出口仍是经典那套**（[第 16 章](16_稠密建图.md)）。

<a id="sec-gs-pitfalls"></a>
## 常见误解与传统对照
### 三个最常见的误读

前面各节已沿途破了几个名字陷阱（[第 20.1 节](#sec-gs-online) 冠名陷阱、[第 20.2 节](#sec-gs-track) 初值、[第 20.3 节](#sec-gs-paradigm) 改关键帧）。这里收拢三个跨系统的高频误读：

> [!CAUTION]
> **陷阱：“稠密”不等于“map-centric”**
>
> **错误**：见系统用稠密地图，就归它 map-centric。**后果**：把 DROID、HI-SLAM2 这类*稠密但脱钩*的系统误判。**根因**：map-centric 由 litmus（回环解地图几何）定，与地图稠不稠密无关——DROID 地图稠密，前端却根本不对地图跟、后端解位姿，是 hybrid（[第 20.3 节](#sec-gs-paradigm)）。**正确**：先问 litmus，别看地图密度。

> [!CAUTION]
> **陷阱：以为 GS-SLAM “抛弃了传统几何”**
>
> **错误**：把可渲染 SLAM 当成与经典 SLAM 决裂的新物种。**后果**：看不出它们仍解母方程、仍靠 BA / 位姿图 / Schur。**根因**：3DGS 换的只是*地图表示*与*一种残差*；HI-SLAM2 的定位全在 DROID 几何栈、MASt3R-SLAM 的后端是 $\mathrm{Sim}(3)$ GN——经典几何一点没少。**正确**：把每个系统翻回母方程的哪个零件被换（[第 20.1 节](#sec-gs-online)）。

> [!CAUTION]
> **陷阱：“渲染深度 $=$ 高斯中心深度”**
>
> **错误**：以为渲染出的深度就是高斯均值沿光线的深度。**后果**：TSDF 融合带中心偏置、网格糊。**根因**：高斯是*体*、有展布，均值深度有偏；无偏深度取*光线-高斯交点*（[第 20.7 节](#sec-gs-geom)）。**正确**：要出可测网格，用无偏深度、别用中心深度。

### 与激光 SLAM 对照

读者的母语是激光（[第 8 章](08_激光SLAM.md)）。把这一章逐件摆到 FAST-LIO 旁边（[表 20.6](#tab-gs-lidar)）：

<a id="tab-gs-lidar"></a>

*表 20.6：可渲染 GS-SLAM 与激光 SLAM 逐件对照*

|  | 激光（FAST-LIO 一脉） | 可渲染 GS-SLAM |
|:---|:---|:---|
| 地图 | ikd-Tree 点云 | 3D 高斯（可渲染、可刚体搬） |
| 跟踪残差 | 点到面 $\mathbf n^\top(\mathbf T\boldsymbol\mu-\mathbf q)$ | 光度渲染 / 重投影 / ray |
| 位姿雅可比 | $[\,-\boldsymbol\mu^\wedge\ \mathbf I\,]$ | $[\,\boldsymbol\mu_c^\wedge\ \ -\mathbf I_3\,]$（同骨架，但差一个整体符号与伴随） |
| 回环 | Scan Context $+$ GTSAM PGO | 光流距离 / DINOv2 $+$ $\mathrm{Sim}(3)$ PGO |
| 尺度 | 激光天然度量 | 单目靠 $\mathrm{Sim}(3)$ 治漂 |

> [!NOTE]
> **注**
>
> **母语桥.**FAST-LIO2 “对 ikd-Tree 地图做点面配准求位姿”这套*对地图跟*的做法，与 map-centric 跟踪同源——但 litmus 不同：FAST-LIO-SLAM 回环*解位姿*（pose-centric），不是 ElasticFusion 那样解地图。换皮三处：点云 $\to$ 高斯、点到面 $\to$ 光度渲染、激光度量 $\to$ 单目 $\mathrm{Sim}(3)$，骨架（母方程 $+$ 右扰动 $+$ 位姿图）原样。**把这一章当成“激光 SLAM 换上可渲染地图与可微残差”，就抓住了。**

<a id="sec-gs-summary"></a>
## 本章小结与速查
<a id="tab-gs-points"></a>
### 知识点总表
*表 20.7：本章知识点与难度（$\star$ 必学 / $\star\star$ 核心 / $\star\star\star$ 进阶）*

| 知识点 | 难度 | 落点 |
|:---|:--:|:---|
| 高斯 SLAM 仍解母方程（换表示 $+$ 残差） | $\star\star$ | [第 20.1 节](#sec-gs-online) |
| 闭式刚体可搬 [式 (20.1)](#eq-gs-rigid) | $\star\star$ | [第 20.1 节](#sec-gs-online) |
| 渲染即跟踪 $\mathrm{SE}(3)$ 位姿雅可比 | $\star\star\star$ | [第 20.2 节](#sec-gs-track) |
| 范式坐标 map / pose / hybrid 与 litmus | $\star\star\star$ | [第 20.3 节](#sec-gs-paradigm) |
| JDSA $2\times2$ scale 网格 $+$ Schur | $\star\star\star$ | [第 20.4 节](#sec-gs-decoupled) |
| $\mathrm{Sim}(3)$ 回环治单目尺度漂 | $\star\star$ | [第 20.4 节](#sec-gs-decoupled) |
| 点图 ray/range 残差与通用相机 | $\star\star\star$ | [第 20.5 节](#sec-gs-pointmap) |
| 无偏深度 $+$ TSDF 出网格 | $\star\star$ | [第 20.7 节](#sec-gs-geom) |

<a id="tab-gs-trouble"></a>
### 故障排查
*表 20.8：高斯 SLAM 常见故障排查*

| 症状 | 可能原因 | 排查 / 对策（相关节） |
|:---|:---|:---|
| 跟踪发散 / 漂 | 初值差、低纹理光度梯度弱 | 查初值源（恒速 / 帧到帧），加置信度 / silhouette 掩码（[第 20.2 节](#sec-gs-track)） |
| 网格糊 / 有偏 | 用了高斯中心深度、高斯没贴面 | 开法向 / scale 正则，用无偏深度（[第 20.7 节](#sec-gs-geom)） |
| 单目尺度持续漂 | 回环用 $\mathrm{SE}(3)$ 锁死尺度 | 换 $\mathrm{Sim}(3)$ PGBA（[第 20.4 节](#sec-gs-decoupled)） |
| 低纹理区几何空洞 | 无深度先验或先验未对齐 | 上 JDSA 逐像素 scale 网格（[第 20.4 节](#sec-gs-decoupled)） |
| 范式判错 | 看了地图密度而非 litmus | 只问“回环解谁”（[第 20.3 节](#sec-gs-paradigm)） |

### 过渡：通向多机

本章把单机可渲染 SLAM 的*三条表示底座*（3DGS / 神经场 / 点图）与*范式坐标*（map / pose / hybrid）立清，并各立一个锚：MonoGS（map-centric 渲染即跟踪）、HI-SLAM2（hybrid 解耦 $+$ 几何感知）、MASt3R-SLAM（前馈点图）。

下一章把它们*复制到多机*。核心依托正是 [式 (20.1)](#eq-gs-rigid) 那两行*闭式刚体可搬*：每个 agent 各建一块子图，回环 / 合并时给整块高斯子图乘一个 $\mathbf T$ 就拼进全局——神经场做不到、点云不可渲染，唯独高斯一身集齐。三个单机锚于是各长出一脉多机系统：HI-SLAM2 一脉（MCGS、MAGS）、MASt3R-SLAM 一脉（CoMo3R）、RGB-D 子图一脉（MAGiC、Coko）。它们怎么分子图、怎么搬高斯、怎么检测跨机回环、怎么省带宽，是下一章的事。
