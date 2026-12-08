<a id="ch-advanced-opt"></a>
# 第 15 章　变分推断与可证最优前沿：GVI/ESGVI、SE-Sync 与可微优化

> 所属卷：[《状态估计》](README.md) · 批量优化与变分

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。若已能流畅作答，可只速读本章的三路径对照表与小结；若卡住，正是本章要为你解决的。答错某题，可按括号指引回看对应处。
>
> 1.  **众数还是均值**：[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 GN/LM 求的是后验的众数还是均值？观测非线性时二者相差多远、这个差是"偏差"的根源吗？（[第 15.1 节](#sec-advopt-convergence)）
>
> 2.  **三条路径**：机器人后端里"变分推断""统计线性化（sigma 点/UKF）""高斯牛顿"常被当作三套彼此无关的技术。它们求的是三个不同的问题，还是同一件事的三种血统？（[第 15.1 节](#sec-advopt-convergence)）
>
> 3.  **GVI 比 MAP 多给了什么**：把"点估计 $+$ 逆海森"升级成"整个最优高斯"，代价与收益各是什么？为什么它能在同一张因子图、同一套稀疏分解上做到？（[第 15.2 节](#sec-nlopt-gvi)）
>
> 4.  **梯度穿过优化**：如何对一个优化问题的*解* $\mathbf{x}^\star$ 关于问题*参数* $\mathbf{y}$ 求导，从而让学习前端从几何后端反传受益？为什么不能直接求海森逆？（[第 15.3 节](#sec-nlopt-diffopt)）
>
> 5.  **不靠初值的全局最优**：GN/LM 只保证局部最优、还*不自知*。能否不依赖初值、可证全局最优地解位姿图，并附一张可独立核验的最优性证书？（[第 15.4 节](#sec-nlopt-certifiable)）
>
> *答案线索*：(1) 众数；非线性使后验不对称、众数 $\ne$ 均值，正是 ML/MAP 系统性偏差之源（[表 15.2](#tab-nlopt-gvi-stereo) 里 MAP 偏约 $-33$ cm）。(2) 同一件事——三条血统在"迭代改进线性化点直到收敛"上等价（[第 15.1 节](#sec-advopt-convergence) 的对照表）。(3) 收益是校准的均值与协方差、代价是每步的边缘期望；靠似然因式分解得精确稀疏逆协方差（ESGVI）。(4) 隐式微分：对下层最优性条件用隐函数定理求导，得 $\partial\mathbf{x}^\star/\partial\mathbf{y}=-\mathbf{H}_{xx}^{-1}\mathbf{H}_{xy}$，再用海森-向量积避免求逆。(5) 能——半定松弛 $+$ SE-Sync $+$ 事后证书。

## 本章目标

学完本章，你应当能够：

1.  **看清**本卷最深一层*本质收敛*：变分推断（KL/ELBO）、统计线性回归（矩匹配）、高斯牛顿（Taylor）三条血统迥异的路径，在"迭代改进线性化点直到收敛"这件事上等价，并*说清各等价在前文哪一处证过*（不在此重证）；

2.  **推导**高斯变分推断（GVI）：从 $\mathrm{KL}(q\Vert p)$ 与负 ELBO 立损失，得对均值与信息阵的类牛顿更新，理解 MAP$+$Laplace 是它"只用均值算期望"的退化，并用 Stein 引理把更新化成无导数形式；

3.  **掌握**精确稀疏 ESGVI：由似然因式分解得精确稀疏逆协方差、用 Takahashi 递归只回收要用的协方差块，从而在 BA/平滑的同一张因子图、同一套稀疏分解上把"点估计"升级成"分布估计"，并把它用于 EM 系统辨识与单步滤波校正（先验 vs 后验统计线性化）；

4.  **推导**可微优化：把"学习前端 $+$ 几何后端"写成双层优化，用*展开微分*与*隐式微分*（隐函数定理）求间接梯度 $\partial\mathbf{x}^\star/\partial\mathbf{y}$，并用海森-向量积（HVP）避免显式求海森逆；

5.  **掌握**可证最优：把非凸 QCQP 经 Shor 松弛成凸 SDP，理解"松弛精确 $\Rightarrow$ 全局最优 $+$ 事后证书"，并跟通 SE-Sync 三步（只含旋转的 QCQP $\to$ 精确性定理 $\to$ Riemannian Staircase）与其向地标/测距/各向异性/外点的扩展边界。

### 本章知识导航

本章是批量优化部的*收口与前沿*。前四章已从三个第一性视角把"整轨迹批量优化"讲透：最小二乘引擎（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）、变分/伴随（[第 13 章](13_变分与伴随视角：4D-Var.md)）、增量 Bayes 树（[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md)），并在 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 把"递归平滑 $\equiv$ 批量 MAP"焊为一体。本章先站在这个高处，把**三条求解路径的会师**一次看清（[第 15.1 节](#sec-advopt-convergence)，全卷最深一层本质收敛）；随后展开三个把优化*再抬高一层*的前沿主题——GVI 升级*输出*（点 $\to$ 分布，[第 15.2 节](#sec-nlopt-gvi)），可微优化升级*接口*（让梯度穿过优化，[第 15.3 节](#sec-nlopt-diffopt)），可证最优升级*保证*（局部 $\to$ 全局 $+$ 证书，[第 15.4 节](#sec-nlopt-certifiable)）。

![示意图](assets/fig_advopt_three_bloodlines.svg)

**推荐路径**：[第 15.1 节](#sec-advopt-convergence) 是全章的*锚*，把批量优化部（乃至全卷非线性部与批量优化部）的会师一次点破，任何读者都应先读；[第 15.2 节](#sec-nlopt-gvi)（GVI/ESGVI）是本章主体，含 Stein 引理、精确稀疏后端、EM 系统辨识与立体相机三方对照；[第 15.3 节](#sec-nlopt-diffopt)（可微优化）是连接经典几何优化与数据驱动感知的关键接口（学习型前端与可微分光束法平差的反传机理在此完整推导）；[第 15.4 节](#sec-nlopt-certifiable)（可证最优）给出不靠初值的全局求解与证书。三个前沿主题彼此独立，可按需单取。

### 前置知识桥接

本章几乎不引入新*问题*，只把已解的问题*再抬高一层*，读者应先备：[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的"MAP $=$ 加权最小二乘"（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map)）、高斯牛顿正规方程（[式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)）、稀疏 Schur/变量消元（[第 12.7 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse)）、流形右扰动（[第 12.10 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）、收敛后协方差与偏差（[第 12.12 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-cov)）、鲁棒核与 IRLS（[第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust)）；[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 的统计线性回归（SLR/PLF/IPLF）与 sigma 点族；[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的"IEKS $\equiv$ 批量 MAP"；[第 1 章](01_状态估计作为概率推断.md) 的概率基元——尤其*Stein 引理*（[式 (1.32)](01_状态估计作为概率推断.md#eq-stein)）与高斯熵（[式 (1.24)](01_状态估计作为概率推断.md#eq-gauss-entropy)）；以及 [第 2 章](02_批量最小二乘、递归与因子图.md) 的因子图（[第 2.3 节](02_批量最小二乘、递归与因子图.md#sec-est-fg)）。本章在用到处会就地重述。位姿在流形上，扰动一律用右扰动 $\boxplus$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。

<a id="sec-advopt-convergence"></a>
## 三条路径殊途同归：变分、统计线性回归与高斯牛顿
读到这里，非线性状态估计已被我们从三个看似毫不相干的出发点各自推到了收敛：高斯牛顿（[第 12 章](12_批量非线性最小二乘与因子图优化.md)，前面几章）、统计线性回归（[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)），以及本章即将展开的变分推断。三条路径分属三个不同的数学传统，用三套不同的语言，讲三个不同的故事：

- **高斯牛顿（Taylor 路径，[第 12 章](12_批量非线性最小二乘与因子图优化.md)）**出自*微积分*。它把负对数后验在当前工作点作二阶泰勒展开，解一个正规方程往下走，迭代重线性化直到收敛。语言是"残差–雅可比–正规方程"。

- **统计线性回归（矩匹配路径，[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)）**出自*统计*。它不算雅可比，而问"给定一个输入分布、把非线性过一遍，最优的*仿射*近似是什么"（[定义 6.2](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#def-sl) 的统计线性化与 [定义 6.3](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#def-slr) 的统计线性回归给的正是这个问题的两种提法），用 sigma 点/求积把这个最优仿射近似估出来。语言是"撒点–过非线性–回归"。它的迭代版（PLF/IPLF）把撒点的分布从*先验*一步步改到*后验*，那一步的定义是 [定义 6.5](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#def-posterior-lin)。

- **变分推断（KL/ELBO 路径，本章 [第 15.2 节](#sec-nlopt-gvi)）**出自*信息论*。它直接问"哪一个高斯 $q$ 与真后验 $p$ 的 KL 散度最小"，把推断变成对 $q$ 的优化，联合估均值与协方差。语言是"负 ELBO–自然梯度"。

三套语言、三个社区、三本教科书，以至于工程实践里"上滤波/上因子图/上变分"常被当作互斥的路线来抉择。本节要点破的，是批量优化部里对读者认知冲击最大的一件事：**这三条血统迥异的路径，在"迭代改进线性化点直到收敛"这件事上是同一个算法。**它们的差别，归根到底只在一件事——*把线性化点撒在哪个分布上*：一个点（GN）、先验（SLF/ISPKF）、还是不断改进的后验（IPLF/GVI）。撒点分布这一个选择，就决定了迭代收敛到后验的*众数*（GN，故有偏）还是*均值*（GVI，故几乎无偏）——同一套迭代骨架，不同的落点。变分推断这一条的完整展开在下一节（[第 15.2 节](#sec-nlopt-gvi)），此处先把三者的会师一次看清。

这不是又一个需要新证明的断言：*每一段等价，前文都已单独证过*，本节只把它们收在一处、点破更深的结构。逐条指路：

- **高斯牛顿 $\leftrightarrow$ 统计线性回归**：[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 已证 Taylor/EKF 是 SLR 在"用解析梯度估那个最优仿射近似"表示下的*特例*，sigma 点是它在"用确定性求积点估"表示下的*特例*——同一个 SLR 母问题，两种估法。

- **统计线性回归 $\leftrightarrow$ 变分推断**：[第 15.2.7 节](#sec-nlopt-gvi-filter) 将证明，GVI 的滤波校正与 ISPKF *同形*，唯一本质差别是撒点分布——ISPKF 按*先验*线性化、GVI 按*后验*线性化。于是 GVI *就是* [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 那个后验统计线性化（PLF/IPLF）的变分版本，只不过它由一个明确的泛函（负 ELBO）而非"匹配前两阶矩"的启发式驱动。

- **变分推断 $\leftrightarrow$ 高斯牛顿**：[式 (15.12)](#eq-gvi-stein) 将证明 GVI 更新的形式与 MAP 牛顿步*一模一样*，只把"在均值处求导"换成"对 $q$ 取期望"；一旦把期望塌成均值点（[定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map) 的退化），GVI 就退回 MAP$+$Laplace，也即 IEKF$=$高斯牛顿。而在线性高斯下，GVI 一步收敛、恰好恢复批量正规方程（[式 (15.21)](#eq-gvi-linear)）。

- **递归 $\leftrightarrow$ 批量**：把这三条路径从"单步/滤波"放大到"整条轨迹"，[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 已把递归的迭代平滑（IEKS）与批量的高斯牛顿焊为一体、收敛为同一个 MAP——纵向（滤波$\to$批量）与横向（三路径）的会师在此合流。

把这些散落的等价收成一张表，就是批量优化部的*收口*：

<a id="tab-advopt-three-paths"></a>

*表 15.1：三条路径的会师（列出各自血统、目标、线性化点，以及*等价在前文何处证过*；本节不重证）。三者在线性高斯下都一步退回精确批量解；非线性时它们的目标本就不同，共用的只是"迭代改进线性化点"这一机制，解一般不重合。*

<table>
<thead>
<tr>
<th style="text-align: left;">路径（血统）</th>
<th style="text-align: left;">目标/原理</th>
<th style="text-align: left;">线性化点撒在</th>
<th style="text-align: left;">非线性时抓到的</th>
<th style="text-align: left;">等价之证（散见处）</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;">高斯牛顿<br />
（微积分：Taylor）</td>
<td style="text-align: left;">负对数后验的二阶展开、正规方程</td>
<td style="text-align: left;">当前工作点<br />
（一个点）</td>
<td style="text-align: left;">后验<em>众数</em>（有偏）</td>
<td style="text-align: left;">[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map)、[式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）</td>
</tr>
<tr>
<td style="text-align: left;">统计线性回归<br />
（统计：回归）</td>
<td style="text-align: left;">给定输入分布求最优<em>仿射</em>近似</td>
<td style="text-align: left;">先验（SLF/ISPKF）$\to$ 后验（PLF/IPLF）</td>
<td style="text-align: left;">后验<em>均值</em>（近似）</td>
<td style="text-align: left;">[第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)（SLR $\supset$ Taylor/sigma；PLF/IPLF）</td>
</tr>
<tr>
<td style="text-align: left;">变分推断 GVI<br />
（信息论：KL/ELBO）</td>
<td style="text-align: left;">最小化 $\mathrm{KL}(q\Vert p)$ $=$ 最大化 ELBO、联合优 $\boldsymbol{\mu},\boldsymbol{\Sigma}$</td>
<td style="text-align: left;">不断改进的<em>后验</em> $\mathbf{P}_{\mathrm{op}}$</td>
<td style="text-align: left;">反向 KL 意义下最贴近真后验的那个高斯（<em>不</em>是后验均值，见表下说明）</td>
<td style="text-align: left;">[定理 15.1](#thm-nlopt-gvi-conv)、[式 (15.21)](#eq-gvi-linear)、[第 15.2.7 节](#sec-nlopt-gvi-filter)（本章）</td>
</tr>
<tr>
<td colspan="5" style="text-align: left;"><em>纵向合流</em>：把上三行从"单步/滤波"放大到"整条轨迹"，递归迭代平滑 IEKS $\equiv$ 批量高斯牛顿 $\equiv$ 因子图 MAP——这条 $\equiv$ 带条件：同一模型、同一组线性化点、不加阻尼与线搜索时逐步相同，且指的是收敛到同一个驻点，不是"都能找到全局 MAP"（[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)）。</td>
</tr>
</tbody>
</table>

第三行那一格要单独说明，因为它最容易被记成"GVI 直接给后验均值"。GVI 最小化的是*反向* KL 即 $\mathrm{KL}(q\Vert p)$，它惩罚的是"$q$ 有质量而 $p$ 没有"的区域，因此倾向于把 $q$ 收进 $p$ 的一个主要峰里；而"最优高斯的均值 $=\mathbb{E}_p[\mathbf{x}]$"是*正向* KL 即 $\mathrm{KL}(p\Vert q)$ 的性质（那才是矩匹配，也正是 SLR 一行所抓的东西）。一个一维反例足以把两者分开：取 $p(x)\propto0.7\,\mathcal{N}(x;0,1)+0.3\,\mathcal{N}(x;6,1)$，真后验均值是 $1.80$；正向 KL 的最优高斯确实取到均值 $1.80$（标准差 $2.93$），而反向 KL 的最优高斯落在 $0.00$（标准差 $1.00$）——它锁进了那个占 $70\%$ 质量的峰，与后验均值差了 $1.80$。所以准确的说法是：**GVI 抓的是"反向 KL 下最贴近真后验的高斯"；只有当真后验本身接近单峰高斯时，这个高斯的均值才接近后验均值。**下文立体相机例中 GVI 的偏差只有 $0.28$ cm，正是因为那个后验虽被非线性拉偏、却仍是单峰且轻度偏斜；这是该例的性质，不是 GVI 的一般保证。三条路径在*线性高斯*下确实退回同一个精确批量解，但在非线性下它们的不动点一般*不*重合——表里"会师"指的是共用"迭代改进线性化点"这一机制，不是同一个解。

**把三条路径系在一起的代数支点：Stein 引理。** 为什么这三条血统迥异的路径能收敛成一件事？代数上的枢纽是 [第 1 章](01_状态估计作为概率推断.md) 的*Stein 引理*（[式 (1.32)](01_状态估计作为概率推断.md#eq-stein)：$\mathbb{E}_q[(\mathbf{x}-\boldsymbol{\mu})f]=\boldsymbol{\Sigma}\,\mathbb{E}_q[\partial f/\partial\mathbf{x}^\top]$）。它把"坐标 $\times$ 函数"的*期望*（统计与变分的语言）与"函数的*导数*"（微积分的语言）划上等号——正是这座桥，让 GVI 的期望更新（[式 (15.4)](#eq-gvi-derivs)）能化成牛顿式的导数更新（[式 (15.12)](#eq-gvi-stein)），又能反过来化回无导数的求积形式（sigma 点）。当 $q$ 塌成均值点，期望退化为点值，变分/统计线性化就退回泰勒展开；当 $q$ 逼近真后验，三者给出同一个（校准的）估计。更深的一层收口在 [第 1 章](01_状态估计作为概率推断.md) 的总纲：**一切方法都在近似同一步条件化；本节这三条路又都进一步选择用一个高斯去近似后验，于是分歧收窄成"如何摆放并传播那个高斯的线性化点"。**三条路径里，变分推断的 GVI *目标最明确*——它把"线性化点该撒在哪"从匹配前两阶矩的启发式，升级成"最小化与真后验的 KL"。下面就展开它。

<a id="sec-nlopt-gvi"></a>
## 高斯变分推断：MAP 与拉普拉斯的推广

> [!NOTE]
> **注**
>
> **本节定位：进阶 / 选读 / 前沿。** 前面所有方法（GN/LM、Laplace 协方差）求的都是后验*众数*加一个“以众数为心”的高斯近似——这对 SLAM 主管线（BA、位姿图、VIO）已足够，初读可跳过本节。但若你在意*后验的形状本身*（均值、不确定度是否被系统性低估），或想把“估状态”与“估系统参数/协方差/偏置”纳入*同一*框架，本节给出的*高斯变分推断*（Gaussian Variational Inference，GVI）正是 MAP$+$Laplace 的严格推广。它与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的主线无缝衔接：其 [第 12.12 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-cov) 把“GN 左端 $=$ 逆协方差”讲成 Laplace 近似，本节将证明*这恰是 GVI 在“只用均值算期望”时的退化*；它也接回 [第 2.3 节](02_批量最小二乘、递归与因子图.md#sec-est-fg) 的因子图——GVI 同样*精确稀疏*，可复用 BA/平滑的稀疏后端。本节主要吸收 Barfoot [Barfoot, 2024] 第 5 章（其原始论文为 Barfoot–Forbes–Yoon 的 ESGVI [Barfoot et al., 2020]），并对照 Opper–Archambeau [Opper et al., 2009] 的机器学习路线与 Amari [Amari, 1998] 的自然梯度。

**点估计丢掉了后验的“形状”。** 到 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 为止，我们把状态估计当成*优化*：找一个点 $\hat{\mathbf{x}}$ 使代价最小，再用逆海森补一个协方差。这是*自底向上*的视角（从线性高斯出发、逐步推广到非线性）。但贝叶斯的本来目标（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map) 的 Step 1）是*整个后验* $p(\mathbf{x}\mid\mathbf{z})$，不只是它的峰值。当观测非线性、后验被扭歪时（[第 5.1 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-ekf) 立体相机例），“峰值 $+$ 逆海森”这套近似会:(i) 把估计固定在*众数*上而非*均值*（[第 12.12 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-cov) 的 ML 偏差之源）；(ii) 协方差*过自信*（Laplace 只看峰值附近的曲率，看不到分布的真实展宽）。本节换一个*自顶向下*的视角：直接问“哪一个*高斯* $q(\mathbf{x})$ 最像真后验 $p(\mathbf{x}\mid\mathbf{z})$”，并把*均值与协方差一起优化*。

**为什么不干脆用更多 sigma 点 / 粒子？** [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)（sigma 点族 UKF/ISPKF）与 [第 7 章](07_样本表示：粒子滤波与粒子平滑.md)（粒子滤波）已给出“抓均值”的采样路线。但它们是*滤波*式的：在*先验*处布点、过非线性、重组矩——点是按*先验*协方差撒的（[式 (5.10)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-sigma-points)）。问题是后验往往比先验窄得多、且位置偏移，先验点未必落在后验的高概率区。GVI 的关键差别是*在不断改进的**后验**估计处布点*（下文“先验 vs 后验统计线性化”），并以一个明确的*泛函*（而非“匹配前两阶矩”的启发式）为优化目标。粒子滤波则受维度灾难所限（[表 8.2](08_集合表示：EnKF族与四路线选型.md#tab-filter-taxo)），批量大状态下不可行。GVI 在“有明确目标 $+$ 可扩展到大状态”两点上同时改进。

**变分推断与 GVI 的由来。** *变分推断*（variational inference / variational Bayes）源自机器学习 [Barfoot, 2024]：用一族简单分布 $q$ 逼近难算的后验 $p$，把“积分推断”变成“优化 $q$”。早期多用*可因式分解*（mean-field）的 $q$；用*多元高斯* $q$ 的做法（即 GVI）一度因参数量 $O(N^2)$（协方差有 $N^2$ 个元）而被冷落，直到 Opper–Archambeau [Opper et al., 2009] 指出“高斯先验 $+$ 可因式分解似然”下变分参数其实只有 $O(N)$，并给出对高斯参数求导的关键公式。Barfoot 等 [Barfoot et al., 2020] 把它系统地接进机器人批量估计，利用似然因式分解得到*精确稀疏*的逆协方差（ESGVI），并配上 cubature/sigma 点实现*无导数*推断。本节即沿这条线展开。

<a id="sec-nlopt-gvi-elbo"></a>
### 损失泛函：负 ELBO 与 KL 散度
**为什么用 $\mathrm{KL}(q\Vert p)$ 而非 $\mathrm{KL}(p\Vert q)$。** 我们要让高斯 $q(\mathbf{x})=\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 尽量接近真后验 $p(\mathbf{x}\mid\mathbf{z})$，用 KL 散度（[第 1 章](01_状态估计作为概率推断.md) 的 [式 (1.24)](01_状态估计作为概率推断.md#eq-gauss-entropy) 一带）度量“接近”。KL 不对称，有两种取法 [Barfoot, 2024]：

<a id="eq-gvi-kl-two"></a>

$$
\mathrm{KL}(p\Vert q)=\mathbb{E}_p\!\big[\ln p(\mathbf{x}\mid\mathbf{z})-\ln q(\mathbf{x})\big],\qquad
  \mathrm{KL}(q\Vert p)=\mathbb{E}_q\!\big[\ln q(\mathbf{x})-\ln p(\mathbf{x}\mid\mathbf{z})\big]. \tag{15.1}
$$

二者的本质差别在*期望对谁取*：$\mathrm{KL}(p\Vert q)$ 的期望对*真后验* $p$（我们*不知道*、正想求的东西，无法直接算）；$\mathrm{KL}(q\Vert p)$ 的期望对*我们自己的高斯估计* $q$（已知、可采样）。**这一点是 GVI 选 $\mathrm{KL}(q\Vert p)$ 的全部理由**：它把推断变成“对 $q$ 取期望再优化 $q$”的可迭代问题。[^1]

**推导负 ELBO 损失 $V(q)$。** 代入贝叶斯式 $p(\mathbf{x}\mid\mathbf{z})=p(\mathbf{x},\mathbf{z})/p(\mathbf{z})$ 到 $\mathrm{KL}(q\Vert p)$：

<a id="eq-gvi-kl-expand"></a>

$$
\mathrm{KL}(q\Vert p)=\mathbb{E}_q[-\ln p(\mathbf{x},\mathbf{z})]
  \underbrace{-\tfrac12\ln\!\big((2\pi e)^N\det\boldsymbol{\Sigma}\big)}_{-(\text{$q$ 的熵})}
  +\underbrace{\ln p(\mathbf{z})}_{\text{常数}}, \tag{15.2}
$$

其中用了高斯熵 $-\mathbb{E}_q[\ln q]=\tfrac12\ln((2\pi e)^N\det\boldsymbol{\Sigma})$（[式 (1.24)](01_状态估计作为概率推断.md#eq-gauss-entropy)）。末项 $\ln p(\mathbf{z})$（对数证据/log-evidence）*不含 $q$*，优化时可丢。定义待最小化的*损失泛函*

<a id="eq-gvi-V"></a>

$$
\boxed{\ V(q)=\mathbb{E}_q\big[\phi(\mathbf{x})\big]+\tfrac12\ln\!\big(\det\boldsymbol{\Sigma}^{-1}\big),\qquad \phi(\mathbf{x})=-\ln p(\mathbf{x},\mathbf{z}).\ } \tag{15.3}
$$

这里*刻意*把熵项写成 $+\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$（差一常数 $-\tfrac{N}{2}\ln(2\pi e)$），因为后文要利用*信息阵* $\boldsymbol{\Sigma}^{-1}$ 的稀疏（协方差 $\boldsymbol{\Sigma}$ 稠密、$\boldsymbol{\Sigma}^{-1}$ 稀疏，[第 2.3 节](02_批量最小二乘、递归与因子图.md#sec-est-fg)）——故全程用 $(\boldsymbol{\mu},\boldsymbol{\Sigma}^{-1})$ 作为 $q$ 的完整描述。$\phi(\mathbf{x})=-\ln p(\mathbf{x},\mathbf{z})$ 就是本卷一路用的*负对数联合*（即 [定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map) 那个 $\tfrac12\sum\|\mathbf{e}\|_{\boldsymbol{\Sigma}}^2$ 加常数）。

> [!TIP]
> **洞见：$V(q)$ 的两项在“拔河”，以及与 ELBO 的关系**
>
> $V(q)$ 第一项 $\mathbb{E}_q[\phi]$ 拉 $q$ 去*贴合数据*（让高概率区落在低代价处）；第二项 $\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$ 惩罚 $q$ *过于自信*（$\boldsymbol{\Sigma}^{-1}$ 越大、即越确定，惩罚越大）。两者平衡出“既贴数据又不过分确定”的高斯。$V(q)$ 恰是所谓*证据下界*（Evidence Lower BOund，ELBO）的*相反数*：由 [式 (15.2)](#eq-gvi-kl-expand) 且 $\mathrm{KL}\ge0$ 得 $\ln p(\mathbf{z})\ge-V(q)+\text{const}$，即 $-V(q)$ 是对数证据 $\ln p(\mathbf{z})$ 的一个下界。*最小化 $V$* $=$ *最大化 ELBO* $=$ *令 $q$ 逼近 $p$*（KL 最小）——三句话同义。这把 [定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map) 的“MAP $=$ 最小化负对数”升级成了“GVI $=$ 最小化负 ELBO”。（一个常见诱惑：给两项加一个相对权重去调性能——但那样就*不再*是真 KL/ELBO，是另立的元参数目标，须自知已偏离本义。）

<a id="sec-nlopt-gvi-update"></a>
### GVI 更新：对均值与信息阵的牛顿式迭代
**$V(q)$ 对高斯参数的导数。** 要极小化 $V$，需它对 $\boldsymbol{\mu}$ 与 $\boldsymbol{\Sigma}^{-1}$ 的导数。经一番矩阵微积分（分子布局，记号同本章；推导见 [15.4.3](#der-nlopt-gvi-deriv)），可得 [Opper et al., 2009; Barfoot, 2024]

<a id="eq-gvi-derivs"></a>
<a id="eq-gvi-dmu"></a>
<a id="eq-gvi-d2mu"></a>
<a id="eq-gvi-dSinv"></a>

$$
\begin{align*}
\frac{\partial V}{\partial\boldsymbol{\mu}^\top}&=\boldsymbol{\Sigma}^{-1}\,\mathbb{E}_q\big[(\mathbf{x}-\boldsymbol{\mu})\,\phi(\mathbf{x})\big], \tag{15.4a} \\
\frac{\partial^2 V}{\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}}&=\boldsymbol{\Sigma}^{-1}\,\mathbb{E}_q\big[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top\phi(\mathbf{x})\big]\boldsymbol{\Sigma}^{-1}-\boldsymbol{\Sigma}^{-1}\,\mathbb{E}_q[\phi(\mathbf{x})], \tag{15.4b} \\
\frac{\partial V}{\partial\boldsymbol{\Sigma}^{-1}}&=-\tfrac12\mathbb{E}_q\big[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top\phi(\mathbf{x})\big]+\tfrac12\boldsymbol{\Sigma}\,\mathbb{E}_q[\phi(\mathbf{x})]+\tfrac12\boldsymbol{\Sigma}. \tag{15.4c}
\end{align*}
$$

对比 [式 (15.4b)](#eq-gvi-d2mu) 与 [式 (15.4c)](#eq-gvi-dSinv)，消去公共的 $\mathbb{E}_q[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top\phi]$ 项，得一条**关键的 Hessian–梯度关系**：

<a id="eq-gvi-hessgrad"></a>

$$
\frac{\partial^2 V}{\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}}=\boldsymbol{\Sigma}^{-1}-2\,\boldsymbol{\Sigma}^{-1}\frac{\partial V}{\partial\boldsymbol{\Sigma}^{-1}}\boldsymbol{\Sigma}^{-1}. \tag{15.5}
$$

它把“对 $\boldsymbol{\Sigma}^{-1}$ 的一阶导”与“对 $\boldsymbol{\mu}$ 的二阶导”绑在一起——正是构造更新格式的支点。

**迭代格式（类牛顿）。** 一阶条件 $\partial V/\partial\boldsymbol{\mu}=\mathbf{0}$、$\partial V/\partial\boldsymbol{\Sigma}^{-1}=\mathbf{0}$ 一般无法对 $(\boldsymbol{\mu},\boldsymbol{\Sigma}^{-1})$ 解析求解，故迭代。把 $V$ 在当前 $q^{(i)}$ 处展开（对 $\delta\boldsymbol{\mu}$ 取二阶、对 $\delta\boldsymbol{\Sigma}^{-1}$ 取一阶——后者二阶导难算且协方差本就是 $\mathbf{x}$ 的二次量），令其下降。*协方差更新*：在 [式 (15.5)](#eq-gvi-hessgrad) 中令 $\partial V/\partial\boldsymbol{\Sigma}^{-1}=\mathbf{0}$（取极值），立得

<a id="eq-gvi-cov-update"></a>

$$
\big(\boldsymbol{\Sigma}^{-1}\big)^{(i+1)}=\frac{\partial^2 V}{\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}}\bigg|_{q^{(i)}}. \tag{15.6}
$$

*均值更新*：仿 MAP 的牛顿步（[式 (12.13)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-newton)），对 $\delta\boldsymbol{\mu}$ 求导置零，得*线性系统*

<a id="eq-gvi-mean-update"></a>

$$
\underbrace{\Big(\tfrac{\partial^2 V}{\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}}\big|_{q^{(i)}}\Big)}_{(\boldsymbol{\Sigma}^{-1})^{(i+1)}}\,\delta\boldsymbol{\mu}=-\Big(\tfrac{\partial V}{\partial\boldsymbol{\mu}^\top}\big|_{q^{(i)}}\Big),\qquad \boldsymbol{\mu}^{(i+1)}=\boldsymbol{\mu}^{(i)}+\delta\boldsymbol{\mu}. \tag{15.7}
$$

**注意更新后的信息阵 $(\boldsymbol{\Sigma}^{-1})^{(i+1)}$ 正好充当均值更新的系数矩阵**（左端），与 GN 正规方程 [式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal) 同构——这不是巧合，而是“信息阵 $=$ 代价的曲率”这一主线在 GVI 中的再现。

<a id="thm-nlopt-gvi-conv"></a>

> [!WARNING]
> **定理 15.1：GVI 的局部下降关系（二阶近似意义下）**
>
> 按 [式 (15.6)](#eq-gvi-cov-update)、[式 (15.7)](#eq-gvi-mean-update) 更新，只要 $\delta\boldsymbol{\mu},\delta\boldsymbol{\Sigma}^{-1}$ 不同时为零，损失的*二阶近似*严格下降（注意下式中间是 $\approx$ 而不是 $=$，结论只在该近似成立的邻域内有效）：
>
>
> <a id="eq-gvi-descent"></a>
>
> $$
> V\!\big(q^{(i+1)}\big)-V\!\big(q^{(i)}\big)\approx
>   -\tfrac12\underbrace{\delta\boldsymbol{\mu}^\top\big(\boldsymbol{\Sigma}^{-1}\big)^{(i+1)}\delta\boldsymbol{\mu}}_{\ge0}
>   -\tfrac12\underbrace{\operatorname{tr}\!\big(\boldsymbol{\Sigma}^{(i)}\delta\boldsymbol{\Sigma}^{-1}\boldsymbol{\Sigma}^{(i)}\delta\boldsymbol{\Sigma}^{-1}\big)}_{\ge0}\ \le 0. \tag{15.8}
> $$
>
>
> 两项分别在 $\delta\boldsymbol{\mu}=\mathbf{0}$、$\delta\boldsymbol{\Sigma}^{-1}=\mathbf{0}$ 时取等。所以在泰勒展开站得住的邻域里，迭代降低 $V$，停在 $\partial V/\partial\boldsymbol{\mu},\partial V/\partial\boldsymbol{\Sigma}^{-1}$ 同时为零的*驻点*处。
>
> 要把这条保证的边界说清楚，有两处不能含糊。其一，上式是*近似*关系而非等式：被丢掉的高阶项在步长大时可以翻盘，因此裸的迭代并不保证每一步真的下降，"单调下降"这句话在全局意义上不成立。其二，本节没有给 GVI 配任何*强制*下降的机制——没有线搜索，也没有信赖域（对照 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的 IEKS，那里明写了用 LM 与线搜索加强）。工程上要让它稳，标准做法是在均值更新上加一次回溯线搜索（步长减半直到 $V$ 真的下降），或者给协方差更新加信赖域约束；加上之后才谈得上"单调"。所以这条定理的准确身份是：*驻点附近的局部下降关系*，与牛顿/GN 未加全局化手段时的处境相同，不是全局收敛定理。

> [!NOTE]
> **证明**
>
> 把 [式 (15.6)](#eq-gvi-cov-update)、[式 (15.7)](#eq-gvi-mean-update) 代回 $V$ 的二阶（对 $\delta\boldsymbol{\mu}$）／一阶（对 $\delta\boldsymbol{\Sigma}^{-1}$）泰勒展开即得 [式 (15.8)](#eq-gvi-descent)（细节见 [15.4.3](#der-nlopt-gvi-deriv)）。第一项 $\ge0$ 因 $(\boldsymbol{\Sigma}^{-1})^{(i+1)}$ 正定（作为协方差的逆）。第二项 $\ge0$ 需证：对实正定 $\mathbf{A}=\boldsymbol{\Sigma}^{(i)}$、实对称 $\mathbf{B}=\delta\boldsymbol{\Sigma}^{-1}$，有 $\operatorname{tr}(\mathbf{A}\mathbf{B}\mathbf{A}\mathbf{B})\ge0$ 且等号 $\iff\mathbf{B}=\mathbf{0}$。用 $\operatorname{vec}$ 与 Kronecker 积（[《前言与记号约定》A](../前言与记号约定/04_矩阵求导附录.md) 的 $\operatorname{tr}(\mathbf{X}^\top\mathbf{Y})=\operatorname{vec}(\mathbf{X})^\top\operatorname{vec}(\mathbf{Y})$、$\operatorname{vec}(\mathbf{A}\mathbf{B}\mathbf{A})=(\mathbf{A}\otimes\mathbf{A})\operatorname{vec}(\mathbf{B})$）：
>
>
> $$
> \operatorname{tr}(\mathbf{A}\mathbf{B}\mathbf{A}\mathbf{B})=\operatorname{vec}(\mathbf{A}\mathbf{B}\mathbf{A})^\top\operatorname{vec}(\mathbf{B})=\operatorname{vec}(\mathbf{B})^\top(\mathbf{A}\otimes\mathbf{A})\operatorname{vec}(\mathbf{B})\ge0,
> $$
>
>
> 因 $\mathbf{A}$ 正定 $\Rightarrow\mathbf{A}\otimes\mathbf{A}$ 正定，二次型非负、且 $=0\iff\operatorname{vec}(\mathbf{B})=\mathbf{0}\iff\mathbf{B}=\mathbf{0}$。0173END

> [!TIP]
> **洞见：GVI $\Rightarrow$ MAP$+$Laplace 是“只用均值算期望”的退化**
>
> [式 (15.6)](#eq-gvi-cov-update)、[式 (15.7)](#eq-gvi-mean-update) 里的期望 $\mathbb{E}_q[\cdot]$ 若*只用 $q$ 的均值点近似*（即把分布塌成一个点 $\delta(\mathbf{x}-\boldsymbol{\mu})$，等价于只取一个 sigma 点），则（用下文 [式 (15.12)](#eq-gvi-stein) 的 Stein 形式）更新退化为
>
>
> $$
> (\boldsymbol{\Sigma}^{-1})^{(i+1)}=\tfrac{\partial^2\phi}{\partial\mathbf{x}^\top\partial\mathbf{x}}\Big|_{\boldsymbol{\mu}},\qquad
>   (\boldsymbol{\Sigma}^{-1})^{(i+1)}\delta\boldsymbol{\mu}=-\tfrac{\partial\phi}{\partial\mathbf{x}^\top}\Big|_{\boldsymbol{\mu}},
> $$
>
>
> 这*正是* [第 12.12 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-cov) 的 MAP 牛顿步 $+$ Laplace 协方差（$\boldsymbol{\Sigma}^{-1}=$ 代价海森）！**所以 MAP$+$Laplace 是 GVI 的一阶（单点）近似**：GVI 用*整个高斯*上的期望取代“只在峰值求导”，从而看见后验的展宽与偏移。这条退化关系是本节与 [第 12.12 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-cov) 的正式接缝。

<a id="sec-nlopt-gvi-natgrad"></a>
### 自然梯度视角
**GVI 更新 $=$ 自然梯度下降。** 上面的更新还有一个漂亮的几何解读：它就是在变分参数上做*自然梯度下降*（natural gradient descent，NGD） [Amari, 1998]。把 $q$ 的参数堆成一列 $\boldsymbol{\alpha}=[\boldsymbol{\mu};\operatorname{vec}(\boldsymbol{\Sigma}^{-1})]$。*普通*梯度下降 $\delta\boldsymbol{\alpha}=-\partial V/\partial\boldsymbol{\alpha}^\top$ 在欧氏几何里走；但概率分布族的“距离”不是欧氏的（参数差一点、分布可能差很多），其自然度规是*费舍尔信息阵* $\boldsymbol{\mathcal{I}}_{\boldsymbol{\alpha}}$（[式 (12.64)](12_批量非线性最小二乘与因子图优化.md#eq-laplace) 的费舍尔信息在此推广到“对变分参数”）。NGD 用它预条件：

<a id="eq-gvi-ngd"></a>

$$
\delta\boldsymbol{\alpha}=-\boldsymbol{\mathcal{I}}_{\boldsymbol{\alpha}}^{-1}\frac{\partial V}{\partial\boldsymbol{\alpha}^\top}. \tag{15.9}
$$

对高斯 $q$，其变分参数的费舍尔信息恰好块对角 $\boldsymbol{\mathcal{I}}_{\boldsymbol{\alpha}}=\operatorname{diag}\!\big(\boldsymbol{\Sigma}^{-1},\,\tfrac12\boldsymbol{\Sigma}\otimes\boldsymbol{\Sigma}\big)$。代入 [式 (15.9)](#eq-gvi-ngd) 并用 $\operatorname{vec}(\mathbf{A}\mathbf{B}\mathbf{C})=(\mathbf{C}^\top\otimes\mathbf{A})\operatorname{vec}(\mathbf{B})$ 拆开，得

<a id="eq-gvi-ngd-components"></a>

$$
\boldsymbol{\Sigma}^{-1}\delta\boldsymbol{\mu}=-\frac{\partial V}{\partial\boldsymbol{\mu}^\top},\qquad
  \delta\boldsymbol{\Sigma}^{-1}=-2\,\boldsymbol{\Sigma}^{-1}\frac{\partial V}{\partial\boldsymbol{\Sigma}^{-1}}\boldsymbol{\Sigma}^{-1}, \tag{15.10}
$$

**与 [第 15.2.2 节](#sec-nlopt-gvi-update) 的更新逐字相同**（第二式即把 [式 (15.6)](#eq-gvi-cov-update) 写成增量形）。于是“类牛顿的 GVI 更新”与“自然梯度下降”是同一件事——这解释了 GVI 为何收敛得比朴素（欧氏）梯度快：它沿信息几何的“最陡”方向走。

<a id="sec-nlopt-gvi-stein"></a>
### Stein 引理：把期望化成无导数形式
**用 Stein 引理改写更新。** [式 (15.4)](#eq-gvi-derivs) 里的期望含 $\phi$ 与 $(\mathbf{x}-\boldsymbol{\mu})$ 的乘积，直接算需 $\phi$ 的高阶矩。[第 1 章](01_状态估计作为概率推断.md) 的*Stein 引理*（[式 (1.32)](01_状态估计作为概率推断.md#eq-stein)：$\mathbb{E}_q[(\mathbf{x}-\boldsymbol{\mu})f(\mathbf{x})]=\boldsymbol{\Sigma}\,\mathbb{E}_q[\partial f/\partial\mathbf{x}^\top]$）能把“坐标 $\times$ 函数”的期望换成“函数导数”的期望。它还有一条*二阶*版（对二次可微 $f$）：

<a id="eq-gvi-stein2"></a>

$$
\mathbb{E}_q\big[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top f(\mathbf{x})\big]
  =\boldsymbol{\Sigma}\,\mathbb{E}_q\!\Big[\tfrac{\partial^2 f}{\partial\mathbf{x}^\top\partial\mathbf{x}}\Big]\boldsymbol{\Sigma}+\boldsymbol{\Sigma}\,\mathbb{E}_q[f], \tag{15.11}
$$

（由 [式 (1.32)](01_状态估计作为概率推断.md#eq-stein) 对 $\boldsymbol{\mu}$ 再求一次导、或直接分部积分可得。）把 [式 (15.11)](#eq-gvi-stein2) 与 [式 (1.32)](01_状态估计作为概率推断.md#eq-stein) 用到 [式 (15.6)](#eq-gvi-cov-update)、[式 (15.7)](#eq-gvi-mean-update)（取 $f=\phi$），更新*大幅简化*为

<a id="eq-gvi-stein"></a>

$$
\boxed{\ \big(\boldsymbol{\Sigma}^{-1}\big)^{(i+1)}=\mathbb{E}_{q^{(i)}}\!\Big[\tfrac{\partial^2\phi}{\partial\mathbf{x}^\top\partial\mathbf{x}}\Big],\qquad
  \big(\boldsymbol{\Sigma}^{-1}\big)^{(i+1)}\delta\boldsymbol{\mu}=-\mathbb{E}_{q^{(i)}}\!\Big[\tfrac{\partial\phi}{\partial\mathbf{x}^\top}\Big].\ } \tag{15.12}
$$

即*“信息阵 $=$ 代价 Hessian 的期望、梯度 $=$ 代价梯度的期望”*——形式与 MAP 牛顿步*一模一样*，唯一差别是“在均值处求值”换成“对 $q$ 取期望”。这立刻坐实了前述退化洞见：只取均值点 $\Rightarrow$ 期望塌成点值 $\Rightarrow$ MAP$+$Laplace。

> [!TIP]
> **洞见：Stein 引理的双向用法**
>
> Stein 引理在 GVI 里*两次*出场、方向相反：(i) *正用*（[式 (15.4)](#eq-gvi-derivs)$\to$[式 (15.12)](#eq-gvi-stein)）把“坐标$\times\phi$”的期望换成“$\phi$ 的导数”的期望，导出免高阶矩的牛顿式更新；(ii) *反用*（下文 [第 15.2.5 节](#sec-nlopt-gvi-sparse)）再把“$\phi$ 的导数”的期望换回“坐标$\times\phi$”的期望，从而*绕过对 $\phi$ 求导*——为 cubature/sigma 点的*无导数*实现铺路。一来一回，既得到了简洁更新、又卸掉了可微性要求。

**两条派生恒等式（统计雅可比/EM 求导的工具）。** [Barfoot, 2024] 由 Stein 还可派生两条以后反复要用的恒等式，单列备查（对二次可微 $f$、高斯 $q=\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$）：

<a id="eq-gvi-stein-id"></a>

$$
\frac{\partial}{\partial\boldsymbol{\mu}^\top}\,\mathbb{E}_q[f]=\mathbb{E}_q\!\Big[\tfrac{\partial f}{\partial\mathbf{x}^\top}\Big]\ \ (\text{Bonnet}),
  \qquad
  \frac{\partial^2}{\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}}\,\mathbb{E}_q[f]=-2\,\boldsymbol{\Sigma}^{-1}\Big(\frac{\partial\,\mathbb{E}_q[f]}{\partial\boldsymbol{\Sigma}^{-1}}\Big)\boldsymbol{\Sigma}^{-1}\ \ (\text{Price}). \tag{15.13}
$$

第一条说"对均值求导 $=$ 期望里求导"，第二条把"对均值的二阶导"与"对信息阵的一阶导"系住——它正是 [式 (15.5)](#eq-gvi-hessgrad) Hessian–梯度关系的来源、也是 [第 15.2.6 节](#sec-nlopt-gvi-param) 里对系统参数 $\boldsymbol{\theta}$ 求 M 步导数的引擎。

<a id="sec-nlopt-gvi-sparse"></a>
### 精确稀疏 ESGVI：接回因子图后端
**因式分解 $\Rightarrow$ 期望只需边缘。** 朴素 GVI 每步 $O(N^3)$（要 $N\times N$ 的稠密 $\boldsymbol{\Sigma}$），大状态下不可行。救星与 BA 同源：*似然因式分解*。SLAM/BA 的联合似然按因子拆开（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map) 的独立性、[定义 2.1](02_批量最小二乘、递归与因子图.md#def-factor-graph) 的因子图），故负对数联合可写成因子之和

<a id="eq-gvi-factored"></a>

$$
\phi(\mathbf{x})=\sum_{k=1}^{K}\phi_k(\mathbf{x}_k),\qquad \phi_k(\mathbf{x}_k)=-\ln p(\mathbf{x}_k,\mathbf{z}_k),\quad \mathbf{x}_k=\mathbf{P}_k\mathbf{x}, \tag{15.14}
$$

其中 $\mathbf{x}_k$ 是第 $k$ 个因子涉及的*少数*变量（$\mathbf{P}_k$ 为抽取它们的投影/膨胀矩阵）。代入 [式 (15.12)](#eq-gvi-stein) 的期望（以 Hessian 项为例）：

<a id="eq-gvi-esgvi-hess"></a>

$$
\mathbb{E}_q\!\Big[\tfrac{\partial^2\phi}{\partial\mathbf{x}^\top\partial\mathbf{x}}\Big]
  =\sum_{k=1}^{K}\mathbf{P}_k^\top\,\mathbb{E}_{q}\!\Big[\tfrac{\partial^2\phi_k}{\partial\mathbf{x}_k^\top\partial\mathbf{x}_k}\Big]\mathbf{P}_k
  =\sum_{k=1}^{K}\mathbf{P}_k^\top\,\mathbb{E}_{q_k}\!\Big[\tfrac{\partial^2\phi_k}{\partial\mathbf{x}_k^\top\partial\mathbf{x}_k}\Big]\mathbf{P}_k. \tag{15.15}
$$

**最后一步是 ESGVI 成立的关键**：因 $\phi_k$ 只依赖 $\mathbf{x}_k$，对其余变量求导为零，故对*全*高斯 $q$ 的期望*精确*退化为对*边缘* $q_k(\mathbf{x}_k)=\mathcal{N}(\mathbf{P}_k\boldsymbol{\mu},\,\mathbf{P}_k\boldsymbol{\Sigma}\mathbf{P}_k^\top)$ 的期望（*不是近似*）。标量项 $\mathbb{E}_q[\phi]=\sum_k\mathbb{E}_{q_k}[\phi_k]$、梯度项同理。

> [!TIP]
> **洞见：ESGVI $=$ GVI 接回 BA 稀疏后端**
>
> [式 (15.15)](#eq-gvi-esgvi-hess) 有三层含义，每层都把 GVI 拉回 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的批量优化主线：
>
> 1.  **逆协方差精确稀疏**：$\boldsymbol{\Sigma}^{-1}=\sum_k\mathbf{P}_k^\top(\cdots)\mathbf{P}_k$ 的非零块由因子结构决定，且*迭代中稀疏模式不变*——与 [第 2.3 节](02_批量最小二乘、递归与因子图.md#sec-est-fg) 的“$\boldsymbol{\Lambda}$ 稀疏镜像因子图”一字不差（批量轨迹估计是块三对角、SLAM 是箭头阵，正是 [式 (12.26)](12_批量非线性最小二乘与因子图优化.md#eq-ba-block) 的结构）。
>
> 2.  **永不构造稠密 $\boldsymbol{\Sigma}$**：只需各因子边缘 $q_k$，即只需 $\boldsymbol{\Sigma}$ 中*对应 $\boldsymbol{\Sigma}^{-1}$ 非零块*的那些子块——巨大节省。均值更新 [式 (15.7)](#eq-gvi-mean-update) 的左端 $\boldsymbol{\Sigma}^{-1}$ 稀疏，可*复用 BA 的稀疏 Cholesky/Schur 求解器*（[第 12.6 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-solve)、[第 12.7 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse)）。
>
> 3.  **同阶复杂度**：ESGVI 与 MAP *同* $O(N)$ 量级（瓶颈都是稀疏分解），只是系数更大（要算边缘期望，而非单点求导）。
>
> 一句话：**GVI 不是另起炉灶，而是在 BA/平滑的同一张因子图、同一套稀疏分解之上，把“点估计”升级成“分布估计”**。

> [!NOTE]
> **注**
>
> 本节先用 Stein 改写、再因式分解。其实*反过来*也成立：先把损失按因子拆开、再对各因子直接最小化，可得*同一条*更新而*无须*经 Stein、也*不必假设* $\phi_k$ 可微——即"最小化"与"因式分解"两个操作*可换序*（Barfoot 用一张交换图刻画这一等价）。这给了无导数 ESGVI 一条更干净的来路：因子级期望本就只需*求值*。

**Takahashi 稀疏协方差回收：只回收要用的协方差块。** 还差一步：边缘 $q_k$ 需要 $\boldsymbol{\Sigma}$ 的子块 $\boldsymbol{\Sigma}_{kk}=\mathbf{P}_k\boldsymbol{\Sigma}\mathbf{P}_k^\top$，而我们手里只有稀疏的 $\boldsymbol{\Sigma}^{-1}$、不愿求整个稠密 $\boldsymbol{\Sigma}=(\boldsymbol{\Sigma}^{-1})^{-1}$。*Takahashi 等*（1973，源于电路理论；Erisman–Tinney 1975 证明其封闭性）给出只回收*需要的*协方差块的递归。先对信息阵作稀疏 $\mathbf{L}\mathbf{D}\mathbf{L}^\top$ 分解（$\mathbf{D}$ 对角、$\mathbf{L}$ 单位下三角且稀疏，$\boldsymbol{\Sigma}^{-1}=\mathbf{L}\mathbf{D}\mathbf{L}^\top$）。由 $\mathbf{L}\mathbf{D}\mathbf{L}^\top\boldsymbol{\Sigma}=\mathbf{I}$ 左乘 $(\mathbf{L}\mathbf{D})^{-1}$ 得 $\mathbf{L}^\top\boldsymbol{\Sigma}=\mathbf{D}^{-1}\mathbf{L}^{-1}$，转置并两边加 $\boldsymbol{\Sigma}-\boldsymbol{\Sigma}\mathbf{L}$：

<a id="eq-gvi-takahashi"></a>

$$
\boldsymbol{\Sigma}=\mathbf{L}^{-\top}\mathbf{D}^{-1}+\boldsymbol{\Sigma}(\mathbf{I}-\mathbf{L}). \tag{15.16}
$$

因 $\boldsymbol{\Sigma}$ 对称、且 $\mathbf{L}^{-\top}$ 只影响上半块（可丢），[式 (15.16)](#eq-gvi-takahashi) 给出*后向*递归（$j\ge k$，$\delta$ 为 Kronecker delta）：

<a id="eq-gvi-takahashi-rec"></a>

$$
\boldsymbol{\Sigma}_{j,k}=\delta(j,k)\,\mathbf{D}_{k,k}^{-1}-\sum_{\ell=k+1}^{K}\boldsymbol{\Sigma}_{j,\ell}\,\mathbf{L}_{\ell,k}. \tag{15.17}
$$

**关键封闭性**：计算 $\boldsymbol{\Sigma}^{-1}$ 非零块对应的 $\boldsymbol{\Sigma}$ 块时，[式 (15.17)](#eq-gvi-takahashi-rec) 右端只用到*已在计算清单上*的块（外加“盒子四角”规则补的几块：若 $\mathbf{L}_{k,i},\mathbf{L}_{j,i}\ne\mathbf{0}$ 则 $\mathbf{L}_{j,k}\ne\mathbf{0}$）——故*只回收稀疏 $\boldsymbol{\Sigma}^{-1}$ 所需的那些协方差块即可*，不必碰稠密的其余部分。对批量估计（块三对角 $\boldsymbol{\Sigma}^{-1}$），这套回收可*附带*在均值求解 [式 (15.7)](#eq-gvi-mean-update) 的同一次分解上完成，复杂度同阶。这与 [式 (12.28)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-elim-cond) 变量消元的 $\boldsymbol{\Sigma}_j=(\mathbf{R}_j^\top\mathbf{R}_j)^{-1}$ 协方差回收是同一思想的完整版。*封闭性的归纳要点*：按 $k$ 从 $K$ 倒序算，求清单上的 $\boldsymbol{\Sigma}_{j,k}$ 时，[式 (15.17)](#eq-gvi-takahashi-rec) 右端只对 $\mathbf{L}_{\ell,k}\ne\mathbf{0}$ 的 $\ell>k$ 求和；由"盒子四角"填充规则，$\mathbf{L}_{\ell,k}\ne\mathbf{0}$ 且 $(j,k)$ 在模式内 $\Rightarrow(j,\ell)$ 也在模式内，而 $\ell>k$ 故 $\boldsymbol{\Sigma}_{j,\ell}$ 已在更早步算出——递归对清单*自洽封闭*（Erisman–Tinney）。

*同一次分解的另一个附带收益：测收敛/回溯*。优化时需一个标量来判收敛与做回溯线搜，用负 ELBO 损失本身最自然：$V=\sum_k\mathbb{E}_{q_k}[\phi_k]+\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$（[式 (15.3)](#eq-gvi-V)）。其对数行列式项可直接利用已为 Takahashi 算好的 $\mathbf{L}\mathbf{D}\mathbf{L}^\top$：$\ln\det\boldsymbol{\Sigma}^{-1}=\ln\det\mathbf{D}=\sum_i\ln d_{ii}$，故 $V=\sum_k\mathbb{E}_{q_k}[\phi_k]+\tfrac12\sum_i\ln d_{ii}$，*零额外成本*。

**cubature / sigma 点：无导数实现。** 最后用 Stein 引理*反用*（[式 (15.11)](#eq-gvi-stein2)、[式 (1.32)](01_状态估计作为概率推断.md#eq-stein)）把“$\phi_k$ 的导数期望”换回“坐标$\times\phi_k$ 的期望”，再用*cubature*（高斯求积，即 sigma 点）数值算这些边缘期望。一个 $N_k$ 维因子，取 $L$ 个 sigma 点 $\mathbf{x}_{k,\ell}=\boldsymbol{\mu}_k+\sqrt{\boldsymbol{\Sigma}_{kk}}\,\boldsymbol{\xi}_{k,\ell}$（$\boldsymbol{\xi}$ 为单位 sigma 点），则

<a id="eq-gvi-cubature"></a>

$$
\mathbb{E}_{q_k}[\phi_k]\approx\sum_{\ell}w_{k,\ell}\,\phi_k(\mathbf{x}_{k,\ell}),\quad
  \mathbb{E}_{q_k}[(\mathbf{x}_k-\boldsymbol{\mu}_k)\phi_k]\approx\sum_{\ell}w_{k,\ell}(\mathbf{x}_{k,\ell}-\boldsymbol{\mu}_k)\phi_k(\mathbf{x}_{k,\ell}), \tag{15.18}
$$

二阶矩同理。权 $w$ 与单位点 $\boldsymbol{\xi}$ 取法即各种 cubature 规则（$\mathbf{1}_i$ 记第 $i$ 个标准基向量）：*无迹变换*用 $2N_k{+}1$ 点 $\boldsymbol{\xi}_0=\mathbf{0}$、$\boldsymbol{\xi}_{\pm i}=\pm\sqrt{N_k+\kappa}\,\mathbf{1}_i$，权 $w_0=\kappa/(N_k+\kappa)$、$w_{\pm i}=1/\!\big(2(N_k+\kappa)\big)$；*球面–径向*（cubature KF）丢掉中心点、用 $2N_k$ 点 $\boldsymbol{\xi}_{\pm i}=\pm\sqrt{N_k}\,\mathbf{1}_i$、等权 $1/(2N_k)$；*Gauss–Hermite* 取一维高斯–埃尔米特节点的张量积，$M$ 阶对 $\le2M{-}1$ 次多项式精确，但需 $M^{N_k}$ 点。**因期望在*因子*级（$N_k$ 小），点数可控**，故 Gauss–Hermite 在机器人问题里反而常可负担。

> [!TIP]
> **洞见：ESGVI 的无导数推断：连鲁棒核都“免实现 IRLS”**
>
> 反用 Stein 后，*无需对 $\phi_k$ 求任何导数*——只要能*求值* $\phi_k(\mathbf{x}_{k,\ell})$。这有两个深远后果：(i) 观测/运动模型可以是*黑箱*（不可微也行），与 UKF 同样的“免雅可比”优点，但作用在*整个因子*（含先验项）上而非仅观测模型；(ii) 若因子里含*鲁棒核*（[第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust)），它被*自动*吸收进 $\phi_k$ 的取值里，**无须再单独实现 IRLS 重加权**（[式 (12.52)](12_批量非线性最小二乘与因子图优化.md#eq-irls)）——cubature 把“非线性 $+$ 鲁棒”一并处理。这是 ESGVI 相对 MAP$+$IRLS 的一个实在便利。

**$\dagger$ Gauss–Newton 型变体 ESGVI-GN 与正定性。** 若负对数因子取最小二乘形 $\phi(\mathbf{x})=\tfrac12\mathbf{e}(\mathbf{x})^\top\mathbf{W}^{-1}\mathbf{e}(\mathbf{x})$，可对 $V$ 用 Jensen 不等式构造一个*更省*的代用泛函 $V'(q)=\tfrac12\mathbb{E}_q[\mathbf{e}]^\top\mathbf{W}^{-1}\mathbb{E}_q[\mathbf{e}]+\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$（把期望挪进二次型外），它*隐式*地以 $\bar{\mathbf{E}}^\top\mathbf{W}^{-1}\bar{\mathbf{E}}$ 近似 Hessian（$\bar{\mathbf{E}}=\mathbb{E}_q[\partial\mathbf{e}/\partial\mathbf{x}]$ 为*统计雅可比*），从而像 GN 一样*绕过牛顿的二阶项*：

<a id="eq-gvi-gn"></a>

$$
\big(\boldsymbol{\Sigma}^{-1}\big)^{(i+1)}=\bar{\mathbf{E}}^\top\mathbf{W}^{-1}\bar{\mathbf{E}},\qquad
  \bar{\mathbf{E}}^\top\mathbf{W}^{-1}\bar{\mathbf{E}}\,\delta\boldsymbol{\mu}=-\bar{\mathbf{E}}^\top\mathbf{W}^{-1}\bar{\mathbf{e}}. \tag{15.19}
$$

这*就是*把 GN（[式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)）里的“单点雅可比/残差”换成“对 $q$ 的期望版” $\bar{\mathbf{E}},\bar{\mathbf{e}}$。**为什么是个合法的下界、且更保守**：因 $\mathbf{x}\mapsto\mathbf{x}^\top\mathbf{W}^{-1}\mathbf{x}$ 凸，Jensen 不等式给 $\mathbb{E}_q[\mathbf{e}]^\top\mathbf{W}^{-1}\mathbb{E}_q[\mathbf{e}]\le\mathbb{E}_q[\mathbf{e}^\top\mathbf{W}^{-1}\mathbf{e}]$，故 $V'(q)\le V(q)$（$V'$ 是 $V$ 的一个下界代用泛函，二者之差即"Jensen 间隙"）。其给的信息阵 $(\boldsymbol{\Sigma}^{-1})_{V'}=\bar{\mathbf{E}}^\top\mathbf{W}^{-1}\bar{\mathbf{E}}$ 是 Gram 型、故 $\succeq0$（$\bar{\mathbf{E}}$ 列满秩时*正定*）。把它与 full ESGVI 的信息阵对照，记 $\mathbf{E}=\partial\mathbf{e}/\partial\mathbf{x}$，后者可以拆成两项：

<a id="eq-gvi-gn-conserv"></a>

$$
(\boldsymbol{\Sigma}^{-1})_{V}=\mathbb{E}_q\!\Big[\tfrac{\partial^2\phi}{\partial\mathbf{x}^\top\partial\mathbf{x}}\Big]
  =\mathbb{E}_q\big[\mathbf{E}^\top\mathbf{W}^{-1}\mathbf{E}\big]+\mathbb{E}_q\Big[\textstyle\sum_i(\mathbf{W}^{-1}\mathbf{e})_i\,\tfrac{\partial^2e_i}{\partial\mathbf{x}^\top\partial\mathbf{x}}\Big]. \tag{15.20}
$$

第一项不小于 $\bar{\mathbf{E}}^\top\mathbf{W}^{-1}\bar{\mathbf{E}}$，两者之差 $\mathbb{E}_q[(\mathbf{E}-\bar{\mathbf{E}})^\top\mathbf{W}^{-1}(\mathbf{E}-\bar{\mathbf{E}})]\succeq0$ 是雅可比在 $q$ 下的散布；第二项是“残差 $\times$ 残差二阶导”，符号不定。所以 $V'$ 做了两件事：像 GN 一样丢掉第二项，又丢掉雅可比的散布。残差小、第二项可以忽略时，$(\boldsymbol{\Sigma}^{-1})_{V'}\preceq(\boldsymbol{\Sigma}^{-1})_{V}$，$V'$ 给*更小*的信息阵、*更大*的协方差——这就是它*更保守*（不过自信）、缓解 $\mathrm{KL}(q\Vert p)$ 固有"低估方差"倾向的含义。残差大时第二项可能为负，这一序关系不再有保证：例如 $e(x)=x^2-1$、$W=1$、$q=\mathcal{N}(0,\sigma^2)$ 时 $\bar{E}=0$，而 $\mathbb{E}_q[\partial^2\phi/\partial x^2]=6\sigma^2-2$ 在 $\sigma^2<1/3$ 时为负。注意标量间隙 $V-V'=\tfrac12\operatorname{tr}\big(\mathbf{W}^{-1}\mathrm{Cov}_q[\mathbf{e}]\big)$ 是代价之差，不是两个信息阵之差。两个好处：cubature 积分阶数减半（$\mathbf{e}$ 而非 $\phi\sim\mathbf{e}^2$，点数 $M^{N_k}$ 中 $M$ 减半，常是“可算/不可算”之差）；且 $(\boldsymbol{\Sigma}^{-1})_{V'}$ 恒半正定，免去 full ESGVI 偶发非正定之忧（上面的例子就是一次）。代价是多一层近似，是否优于 MAP 视问题而定，常作 full ESGVI 的*廉价预处理器*。另注：GVI 是*无约束*优化，未强制 $\boldsymbol{\Sigma}^{-1}\succ0$；初值差时可能跑出非正定——补救是先跑 MAP$+$Laplace 到收敛再用其结果*热启动* GVI（实践极有效、也省算力，因只在后期才用全期望精修），或借自然梯度（[第 15.2.3 节](#sec-nlopt-gvi-natgrad)）做带约束更新 [Barfoot, 2024]。

<a id="sec-nlopt-gvi-param"></a>
### $\dagger$ GVI 看线性系统与参数估计（EM/系统辨识）
**线性高斯：GVI 恢复批量解。** GVI 推广 MAP，自然应在*线性高斯*时退回经典批量解。把线性提升模型 $\phi(\mathbf{x})=\tfrac12(\mathbf{B}\mathbf{u}-\mathbf{A}^{-1}\mathbf{x})^\top\mathbf{Q}^{-1}(\mathbf{B}\mathbf{u}-\mathbf{A}^{-1}\mathbf{x})+\tfrac12(\mathbf{y}-\mathbf{C}\mathbf{x})^\top\mathbf{R}^{-1}(\mathbf{y}-\mathbf{C}\mathbf{x})$（提升记号同 [第 2 章](02_批量最小二乘、递归与因子图.md) 的 [式 (2.9)](02_批量最小二乘、递归与因子图.md#eq-lifted-Ainv)）代入 [式 (15.12)](#eq-gvi-stein)：因 $\phi$ 是 $\mathbf{x}$ 的*二次*型，其 Hessian 为常数、期望与分布无关，立得

<a id="eq-gvi-linear"></a>

$$
\hat{\boldsymbol{\Sigma}}^{-1}=\underbrace{\mathbf{A}^{-\top}\mathbf{Q}^{-1}\mathbf{A}^{-1}+\mathbf{C}^\top\mathbf{R}^{-1}\mathbf{C}}_{\text{块三对角}},\qquad
  \hat{\boldsymbol{\Sigma}}^{-1}\hat{\mathbf{x}}=\mathbf{A}^{-\top}\mathbf{Q}^{-1}\mathbf{B}\mathbf{u}+\mathbf{C}^\top\mathbf{R}^{-1}\mathbf{y}, \tag{15.21}
$$

*正是* [第 2 章](02_批量最小二乘、递归与因子图.md) 的线性高斯批量正规方程（块三对角信息阵，等价 RTS 平滑）。即**线性时 GVI 一步收敛、与批量 MAP 重合；非线性时才给出与 MAP 不同（更接近均值）的解**——这与 [定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map) 那个“线性时一步出解”的例子首尾呼应。

**EM 估参数：把 $\boldsymbol{\theta}$ 也学出来。** $\mathrm{KL}(q\Vert p)$ 的选择带来一个 MAP 难以提供的好处：把系统*参数* $\boldsymbol{\theta}$（如 $\mathbf{A},\mathbf{B},\mathbf{C}$ 与协方差 $\mathbf{Q},\mathbf{R}$）也一并估。引入 $\boldsymbol{\theta}$ 后，数据负对数似然分解为 $-\ln p(\mathbf{z}\mid\boldsymbol{\theta})=-\mathrm{KL}(q\Vert p)+V(q\mid\boldsymbol{\theta})$，其中 $V(q\mid\boldsymbol{\theta})=\mathbb{E}_q[\phi(\mathbf{x}\mid\boldsymbol{\theta})]+\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$ 仍是负 ELBO。*期望最大化*（EM）交替：**E 步**固定 $\boldsymbol{\theta}$、跑 GVI 至收敛得 $q(\mathbf{x})$（这步 ESGVI 已现成）；**M 步**固定 $q$、令 $\partial V(q\mid\boldsymbol{\theta})/\partial\boldsymbol{\theta}=\mathbf{0}$ 解 $\boldsymbol{\theta}$。因似然因式分解，M 步导数 $\partial V/\partial\boldsymbol{\theta}=\sum_k\mathbb{E}_{q_k}[\partial\phi_k/\partial\boldsymbol{\theta}]$ 同样只需*边缘*期望（仍用 E 步已回收的 $\boldsymbol{\Sigma}$ 块 $+$ cubature）。例：估观测协方差 $\mathbf{W}$，对 $\mathbf{W}^{-1}$ 求导置零得

<a id="eq-gvi-em-W"></a>

$$
\mathbf{W}=\frac1K\sum_{k=1}^{K}\mathbb{E}_{q_k}\!\big[\mathbf{e}_k(\mathbf{x}_k)\mathbf{e}_k(\mathbf{x}_k)^\top\big], \tag{15.22}
$$

即“误差外积的（边缘期望）样本平均”——形似滤波式*自适应*协方差（从新息在线估 $\mathbf{Q},\mathbf{R}$），但这里用*平滑*估计且*含状态不确定度的膨胀*修正（期望 $\mathbb{E}_{q_k}$ 自动把 $\boldsymbol{\Sigma}_{kk}$ 算进去）。这就是用结构化隐变量学系统矩阵的*系统辨识*，且*始终不需稠密 $\boldsymbol{\Sigma}$*。[^2]

**worked 例：线性动态系统（LDS）的 EM 系统辨识。** [Barfoot, 2024] 把上面框架落到一个具体且经典的对象——离散 LTI 系统

<a id="eq-gvi-lds-model"></a>

$$
\mathbf{x}_k=\mathbf{A}\mathbf{x}_{k-1}+\mathbf{B}\mathbf{u}_k+\mathbf{w}_k,\ \mathbf{w}_k\sim\mathcal{N}(\mathbf{0},\mathbf{Q});\qquad
  \mathbf{y}_k=\mathbf{C}\mathbf{x}_k+\mathbf{n}_k,\ \mathbf{n}_k\sim\mathcal{N}(\mathbf{0},\mathbf{R}), \tag{15.23}
$$

参数 $\boldsymbol{\theta}=\{\mathbf{A},\mathbf{B},\mathbf{C},\check{\mathbf{P}}_0,\mathbf{Q},\mathbf{R}\}$ *未知*（即经典系统辨识）。负对数联合按单时步展开，是本卷一路的 $\tfrac12\|\cdot\|^2$ 之和，但现在多了*依赖 $\boldsymbol{\theta}$ 的归一化项* $\tfrac12 K\ln\det\mathbf{Q}+\tfrac12(K{+}1)\ln\det\mathbf{R}+\tfrac12\ln\det\check{\mathbf{P}}_0$，故 $\phi$ 显含 $\boldsymbol{\theta}$。EM 交替：

**E 步**（固定 $\boldsymbol{\theta}$）跑 ESGVI 得 $q(\mathbf{x})=\mathcal{N}(\hat{\mathbf{x}},\hat{\mathbf{P}})$（即本节 $\boldsymbol{\mu},\boldsymbol{\Sigma}$，这里记 $\hat{\mathbf{x}},\hat{\mathbf{P}}$ 以合 LDS 惯例）。**"只需边缘"在此具体化**：$\hat{\mathbf{P}}$ 虽稠密，下面 M 步只用到*主对角块* $\hat{\mathbf{P}}_k$ 与*一条次对角块* $\hat{\mathbf{P}}_{k,k-1}$——而这恰是块三对角信息阵下 RTS/Cholesky 平滑*顺手*回收的块（[式 (15.17)](#eq-gvi-takahashi-rec)），无须算稠密 $\hat{\mathbf{P}}$。

**M 步**（固定 $q$）令 $\mathbb{E}_q[\partial\phi/\partial\boldsymbol{\theta}]=\mathbf{0}$，用二阶矩 $\mathbb{E}_q[\mathbf{x}_k\mathbf{x}_{k-1}^\top]=\hat{\mathbf{x}}_k\hat{\mathbf{x}}_{k-1}^\top+\hat{\mathbf{P}}_{k,k-1}$ 等。因 $\mathbf{A},\mathbf{B}$ 在 $\mathbf{Q}^{-1}$ 项里*耦合*，二者联立闭式更新；$\mathbf{C}$ 独立：

<a id="eq-gvi-lds-update"></a>
<a id="eq-gvi-lds-AB"></a>
<a id="eq-gvi-lds-C"></a>

$$
\begin{align*}
[\mathbf{A}\ \ \mathbf{B}]&=\Big[\textstyle\sum_k(\hat{\mathbf{x}}_k\hat{\mathbf{x}}_{k-1}^\top+\hat{\mathbf{P}}_{k,k-1})\ \ \ \sum_k\hat{\mathbf{x}}_k\mathbf{u}_k^\top\Big]
  \begin{bmatrix}\textstyle\sum_k(\hat{\mathbf{x}}_{k-1}\hat{\mathbf{x}}_{k-1}^\top+\hat{\mathbf{P}}_{k-1})&\textstyle\sum_k\hat{\mathbf{x}}_{k-1}\mathbf{u}_k^\top \\
[3pt]\textstyle\sum_k\mathbf{u}_k\hat{\mathbf{x}}_{k-1}^\top&\textstyle\sum_k\mathbf{u}_k\mathbf{u}_k^\top\end{bmatrix}^{-1}\!\!, \tag{15.24a} \\
\mathbf{C}&=\Big(\textstyle\sum_k\mathbf{y}_k\hat{\mathbf{x}}_k^\top\Big)\Big(\textstyle\sum_k(\hat{\mathbf{x}}_k\hat{\mathbf{x}}_k^\top+\hat{\mathbf{P}}_k)\Big)^{-1}. \tag{15.24b}
\end{align*}
$$

解出 $\mathbf{A},\mathbf{B},\mathbf{C}$ 后再更新协方差（记 $\mathbf{e}_{w,k}=\hat{\mathbf{x}}_k-\mathbf{A}\hat{\mathbf{x}}_{k-1}-\mathbf{B}\mathbf{u}_k$）：

<a id="eq-gvi-lds-Q"></a>
<a id="eq-gvi-lds-R"></a>

$$
\begin{align*}
\mathbf{Q}&=\tfrac1K\textstyle\sum_{k=1}^K\big(\mathbf{e}_{w,k}\mathbf{e}_{w,k}^\top+\hat{\mathbf{P}}_k-\hat{\mathbf{P}}_{k,k-1}\mathbf{A}^\top-\mathbf{A}\hat{\mathbf{P}}_{k,k-1}^\top+\mathbf{A}\hat{\mathbf{P}}_{k-1}\mathbf{A}^\top\big), \tag{15.25} \\
\mathbf{R}&=\tfrac1{K+1}\textstyle\sum_{k=0}^K\big((\mathbf{y}_k-\mathbf{C}\hat{\mathbf{x}}_k)(\mathbf{y}_k-\mathbf{C}\hat{\mathbf{x}}_k)^\top+\mathbf{C}\hat{\mathbf{P}}_k\mathbf{C}^\top\big) \tag{15.26}
\end{align*}
$$

（初始协方差 $\check{\mathbf{P}}_0=(\hat{\mathbf{x}}_0-\check{\mathbf{x}}_0)(\hat{\mathbf{x}}_0-\check{\mathbf{x}}_0)^\top+\hat{\mathbf{P}}_0$ 同理）。回 E 步、迭代至收敛——这与 HMM 的 Baum–Welch *逐字同构*（E 步推断隐轨迹、M 步闭式更新参数）。注意 [式 (15.24b)](#eq-gvi-lds-C) 的 $\mathbf{C}$ 与 [式 (15.22)](#eq-gvi-em-W) 的 $\mathbf{W}$ 同型，只是这里把"估观测协方差"换成"估观测矩阵"——同一套 EM 框架的另一种用法。想亲手把这几式*推出来*的读者，下框把 M 步那一跳逐矩阵梯度补齐。

<a id="der-gvi-lds-mstep"></a>

> [!NOTE]
> **推导 15.2.6：（可跳读详证）M 步逐矩阵梯度（Barfoot 6.96a–f）**
>
> 把 [式 (15.23)](#eq-gvi-lds-model) 的负对数联合代入 $V(q\mid\boldsymbol{\theta})=\mathbb{E}_q[\phi(\mathbf{x}\mid\boldsymbol{\theta})]+\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$，与 $\boldsymbol{\theta}$ 有关的项为
>
>
> $$
> V\doteq\tfrac12\!\sum_{k=1}^{K}\mathbb{E}_q\!\big[\|\mathbf{e}_{w,k}\|_{\mathbf{Q}^{-1}}^2\big]-\tfrac{K}{2}\ln\det\mathbf{Q}^{-1}
>   +\tfrac12\!\sum_{k=0}^{K}\mathbb{E}_q\!\big[\|\mathbf{e}_{v,k}\|_{\mathbf{R}^{-1}}^2\big]-\tfrac{K{+}1}{2}\ln\det\mathbf{R}^{-1}
>   +\tfrac12\mathbb{E}_q\!\big[\|\mathbf{x}_0-\check{\mathbf{x}}_0\|_{\check{\mathbf{P}}_0^{-1}}^2\big]-\tfrac12\ln\det\check{\mathbf{P}}_0^{-1},
> $$
>
>
> 其中 $\mathbf{e}_{w,k}=\mathbf{x}_k-\mathbf{A}\mathbf{x}_{k-1}-\mathbf{B}\mathbf{u}_k$、$\mathbf{e}_{v,k}=\mathbf{y}_k-\mathbf{C}\mathbf{x}_k$。用 $\partial\big(\tfrac12\|\mathbf{a}-\mathbf{M}\mathbf{b}\|_{\boldsymbol{\Omega}}^2\big)/\partial\mathbf{M}=-\boldsymbol{\Omega}(\mathbf{a}-\mathbf{M}\mathbf{b})\mathbf{b}^\top$ 与 $\partial\ln\det\mathbf{X}/\partial\mathbf{X}=\mathbf{X}^{-\top}$，并代入二阶矩 $\mathbb{E}_q[\mathbf{x}_k\mathbf{x}_{k-1}^\top]=\hat{\mathbf{x}}_k\hat{\mathbf{x}}_{k-1}^\top+\hat{\mathbf{P}}_{k,k-1}$、$\mathbb{E}_q[\mathbf{x}_k\mathbf{x}_k^\top]=\hat{\mathbf{x}}_k\hat{\mathbf{x}}_k^\top+\hat{\mathbf{P}}_k$，对六组参数逐矩阵求梯度并置零：
>
>
> $$
> \begin{aligned}
> \partial V/\partial\mathbf{A}&=\mathbf{Q}^{-1}\!\textstyle\sum_k\!\big(\mathbf{A}\,\mathbb{E}[\mathbf{x}_{k-1}\mathbf{x}_{k-1}^\top]+\mathbf{B}\mathbf{u}_k\hat{\mathbf{x}}_{k-1}^\top-\mathbb{E}[\mathbf{x}_k\mathbf{x}_{k-1}^\top]\big)=\mathbf{0}, &\text{(6.96a)} \\
> \partial V/\partial\mathbf{B}&=\mathbf{Q}^{-1}\!\textstyle\sum_k\!\big(\mathbf{A}\hat{\mathbf{x}}_{k-1}\mathbf{u}_k^\top+\mathbf{B}\mathbf{u}_k\mathbf{u}_k^\top-\hat{\mathbf{x}}_k\mathbf{u}_k^\top\big)=\mathbf{0}, &\text{(6.96b)} \\
> \partial V/\partial\mathbf{C}&=\mathbf{R}^{-1}\!\textstyle\sum_k\!\big(\mathbf{C}\,\mathbb{E}[\mathbf{x}_k\mathbf{x}_k^\top]-\mathbf{y}_k\hat{\mathbf{x}}_k^\top\big)=\mathbf{0}, &\text{(6.96c)} \\
> \partial V/\partial\mathbf{Q}^{-1}&=\tfrac12\textstyle\sum_{k=1}^K\mathbb{E}_q[\mathbf{e}_{w,k}\mathbf{e}_{w,k}^\top]-\tfrac{K}{2}\mathbf{Q}=\mathbf{0}, &\text{(6.96d)} \\
> \partial V/\partial\mathbf{R}^{-1}&=\tfrac12\textstyle\sum_{k=0}^K\mathbb{E}_q[\mathbf{e}_{v,k}\mathbf{e}_{v,k}^\top]-\tfrac{K{+}1}{2}\mathbf{R}=\mathbf{0}, &\text{(6.96e)} \\
> \partial V/\partial\check{\mathbf{P}}_0^{-1}&=\tfrac12\mathbb{E}_q[(\mathbf{x}_0-\check{\mathbf{x}}_0)(\mathbf{x}_0-\check{\mathbf{x}}_0)^\top]-\tfrac12\check{\mathbf{P}}_0=\mathbf{0}. &\text{(6.96f)}
> \end{aligned}
> $$
>
>
> (6.96a–b) 左乘可逆的 $\mathbf{Q}$ 后，因 $\mathbf{A},\mathbf{B}$ 同在 $\mathbf{Q}^{-1}$ 项里*耦合*须联立，堆成分块正规方程即 [式 (15.24a)](#eq-gvi-lds-AB)；(6.96c) 左乘 $\mathbf{R}$ 得 [式 (15.24b)](#eq-gvi-lds-C)。后三式是对（对称正定的）逆协方差求导、置零——把 $\mathbb{E}_q[\mathbf{e}_{w,k}\mathbf{e}_{w,k}^\top]$ 按 $\mathbf{e}_{w,k}$ 展开、代入上述二阶矩，(6.96d) 即给含膨胀修正项的 [式 (15.25)](#eq-gvi-lds-Q)，(6.96e) 给 [式 (15.26)](#eq-gvi-lds-R)，(6.96f) 给初始协方差更新。至此六组闭式 M 步全部由“逐矩阵梯度置零”一步落定。

> [!TIP]
> **洞见：系统辨识的“膨胀”修正：平滑 vs 滤波**
>
> [式 (15.25)](#eq-gvi-lds-Q)、[式 (15.26)](#eq-gvi-lds-R) 与滤波式*自适应*协方差（从新息在线估 $\mathbf{Q},\mathbf{R}$）都用“误差外积”估 $\mathbf{Q},\mathbf{R}$，但有一处要命差别。自适应协方差用*滤波*估计（与所测误差*不相关*），故按状态不确定度*收缩*（deflate）协方差；这里 EM 用*平滑*估计 $\hat{\mathbf{x}}_k$（与误差*相关*，因 $\hat{\mathbf{x}}_k$ 部分由 $\mathbf{y}_k$ 拟合而来），故须按状态协方差*膨胀*（inflate）修正——这正是 [式 (15.25)](#eq-gvi-lds-Q) 里 $+\hat{\mathbf{P}}_k-\hat{\mathbf{P}}_{k,k-1}\mathbf{A}^\top-\cdots$ 那几项、[式 (15.26)](#eq-gvi-lds-R) 里 $+\mathbf{C}\hat{\mathbf{P}}_k\mathbf{C}^\top$ 的来历。漏掉它们会*系统性低估*噪声协方差。

<a id="sec-nlopt-gvi-filter"></a>
### GVI 滤波校正步：与 ISPKF 的“先验 vs 后验线性化”对照
**把 GVI 用在单步校正。** GVI 不止用于批量，也能只做*一步滤波校正*（这恰是立体相机例的设定）。预测步给出先验 $\check{\mathbf{x}},\check{\mathbf{P}}$，校正把先验项与观测项相加 $\phi(\mathbf{x})=\tfrac12(\mathbf{x}-\check{\mathbf{x}})^\top\check{\mathbf{P}}^{-1}(\mathbf{x}-\check{\mathbf{x}})+\tfrac12(\mathbf{y}-\mathbf{g}(\mathbf{x}))^\top\mathbf{R}^{-1}(\mathbf{y}-\mathbf{g}(\mathbf{x}))$。设当前 GVI 后验 $q=\mathcal{N}(\mathbf{x}_{\mathrm{op}},\mathbf{P}_{\mathrm{op}})$，用 [式 (15.12)](#eq-gvi-stein)（GN 近似 $\phi$ 的二阶项）得更新

<a id="eq-gvi-filter"></a>

$$
\mathbf{P}_{\mathrm{op}}\leftarrow\Big(\check{\mathbf{P}}^{-1}+\mathbb{E}_q\big[\mathbf{G}^\top\mathbf{R}^{-1}\mathbf{G}\big]\Big)^{-1},\quad
  \mathbf{x}_{\mathrm{op}}\leftarrow\mathbf{x}_{\mathrm{op}}+\mathbf{P}_{\mathrm{op}}\Big(\mathbb{E}_q\big[\mathbf{G}^\top\mathbf{R}^{-1}(\mathbf{y}-\mathbf{g})\big]+\check{\mathbf{P}}^{-1}(\check{\mathbf{x}}-\mathbf{x}_{\mathrm{op}})\Big), \tag{15.27}
$$

$\mathbf{G}=\partial\mathbf{g}/\partial\mathbf{x}$，期望用 cubature 算（亦可反用 Stein 走无导数）。切换到 GN 型代用泛函（[式 (15.19)](#eq-gvi-gn)）并施 SMW，可整理成标准卡尔曼形 $\mathbf{K}=\check{\mathbf{P}}\bar{\mathbf{G}}^\top(\mathbf{R}+\bar{\mathbf{G}}\check{\mathbf{P}}\bar{\mathbf{G}}^\top)^{-1}$，其中 $\bar{\mathbf{G}}=\mathbb{E}_q[\partial\mathbf{g}/\partial\mathbf{x}]$ 是*统计雅可比*——可用 Stein 反式 $\bar{\mathbf{G}}=\mathbb{E}_q[(\mathbf{g}-\bar{\mathbf{g}})(\mathbf{x}-\mathbf{x}_{\mathrm{op}})^\top]\mathbf{P}_{\mathrm{op}}^{-1}$ 由 sigma 点算出。完整的卡尔曼形（记 $\bar{\mathbf{g}}=\mathbb{E}_q[\mathbf{g}]$）为

<a id="eq-gvi-filter-kalman"></a>

$$
\mathbf{P}_{\mathrm{op}}=(\mathbf{I}-\mathbf{K}\bar{\mathbf{G}})\check{\mathbf{P}},\qquad
  \mathbf{x}_{\mathrm{op}}=\check{\mathbf{x}}+\mathbf{K}\big(\mathbf{y}-\bar{\mathbf{g}}-\bar{\mathbf{G}}(\check{\mathbf{x}}-\mathbf{x}_{\mathrm{op}})\big), \tag{15.28}
$$

与 [定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map) 的 IEKF 更新 [式 (5.11)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf) 逐字同构，唯二替换：单点雅可比 $\mathbf{G}\to$ 统计雅可比 $\bar{\mathbf{G}}$、单点求值 $\mathbf{g}(\mathbf{x}_{\mathrm{op}})\to$ 期望 $\bar{\mathbf{g}}$——这把"先验 vs 后验线性化"的差别落到了可写出的两式上。

> [!TIP]
> **洞见：先验 vs 后验统计线性化：GVI 与 ISPKF 的分水岭**
>
> [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 的 ISPKF（[例 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#ex-three-methods)、[表 8.2](08_集合表示：EnKF族与四路线选型.md#tab-filter-taxo)）也“用 sigma 点统计线性化、迭代趋均值”，与 [式 (15.27)](#eq-gvi-filter) 形似，但有一处*本质*差别——**sigma 点按哪个分布撒**：
>
> - **ISPKF：先验线性化**。sigma 点按*先验*协方差 $\check{\mathbf{P}}$ 撒（迭代只动均值/工作点，撒点的协方差仍是先验）。故称*先验统计线性化*。
>
> - **GVI：后验线性化**。sigma 点按*不断改进的后验*协方差 $\mathbf{P}_{\mathrm{op}}$ 撒（[式 (15.27)](#eq-gvi-filter) 里期望 $\mathbb{E}_q$ 的 $q$ 就是当前后验）。故称*后验统计线性化*。
>
> 后验通常比先验*窄且偏移*，按后验撒点更贴近真正起作用的高概率区，故 GVI 的线性化更准、更逼近真后验。这是 GVI 在下例几乎无偏的根本原因，也是它*不*等同于 ISPKF 的关键 [Barfoot, 2024]。

**（选读）立体相机：GVI vs MAP/IEKF vs ISPKF 三方对照（闭环既有贯穿例）。** 回到 [第 5.1 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-ekf) 那个贯穿全书的一维立体相机例（深度 $x$、视差 $y=fb/x+n$，参数同 [式 (5.1)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-stereo-bayes) 一带）。[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 已定性说明：在“众数 vs 均值”上，IEKF/MAP 落在被非线性拉偏的*众数*、ISPKF 接近*均值*（机理见 [例 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#ex-three-methods)：泰勒近似的是点处梯度、对应众数；sigma 点近似的是期望积分、对应均值）。本节把这两条与 GVI 放在同一算例上算出具体数值，见下方 [表 15.2](#tab-nlopt-gvi-stereo)：$\hat{x}_{\text{iekf}}=\hat{x}_{\text{map}}=24.5694$、$\hat{x}_{\text{ispkf}}=24.7414$、真后验均值 $\bar{x}=24.7770$。现在加入 GVI：用 $M=3$ 个 sigma 点、按*后验*协方差迭代估均值与方差，得 $\hat{x}_{\text{gvi}}=24.7792$——在所有方法里*最贴近真后验均值* $\bar{x}=24.7770$。

<a id="tab-nlopt-gvi-stereo"></a>

*表 15.2：立体相机校正步：四法对照（参数同 [第 5.1 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-ekf)；$\bar{x}=24.7770$ 为真后验均值；偏差为 $10^5$ 次试验的 $\hat{e}_{\text{mean}}=\mathbb{E}[\hat{x}]-\check{x}$）。GVI 几乎无偏，因它*显式*地最小化“与真后验的 KL”、且按后验线性化。*

| 方法 | 线性化在何处 | 抓后验的 | 单步估 $\hat{x}$ \[m\] | 系统偏差 $\hat{e}_{\text{mean}}$ |
|:---|:---|:---|:---|:---|
| MAP / IEKF | 工作点（$\to$众数） | 众数 | $24.5694$ | $\approx-33.0$ cm |
| ISPKF | *先验* $\check{\mathbf{P}}$ | 均值（近似） | $24.7414$ | $\approx-3.84$ cm |
| GVI（本节） | *后验* $\mathbf{P}_{\mathrm{op}}$ | 均值$+$形状（KL 最优） | $\mathbf{24.7792}$ | $\boldsymbol{\approx0.28}$ **cm** |
| 真后验（基准） | — | — | $\bar{x}=24.7770$ | — |

在“系统偏差”这一指标上，GVI（$\approx0.28$ cm）比 MAP（$\approx-33.0$ cm）小*两个数量级*、也优于 ISPKF（$\approx-3.84$ cm）；均方误差三者相当（$\hat{e}_{\text{sq}}\approx4.28$ m$^2$，与 [第 5.1 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-ekf) 的 $4.41$ m$^2$ 同量级）。**为什么 GVI 几乎无偏**：它*直接*以“与真后验的 KL 最小”为目标（而非顺手取个峰值），且按后验撒点使统计线性化落在对的位置——于是它估到的均值几乎就是真后验均值，而“偏差 $=$ 估计期望 $-$ 真值期望”自然趋零。这正是 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 开头 [第 12.1 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-map) 那个“MAP 给众数、众数 $\ne$ 均值故有偏”pitfall 的*彻底解药*：要无偏，就别只取众数，去估*整个*（最优）高斯。

<a id="sec-nlopt-gvi-iekf"></a>
### $\dagger$ GVI 的单点退化：IEKF $=$ 单步 MAP
上节说 GVI“只用均值算期望时退回 MAP/IEKF”。把这句话认到底，就落回一个已被反复用到的结论：**单步滤波校正的 IEKF 迭代，收敛到该步后验的*众数*，也即单步 MAP**。这一结论的完整陈述已在批量最小二乘语境给出（[定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map)，[第 12 章](12_批量非线性最小二乘与因子图优化.md)——单步 MAP 代价 [式 (12.16)](12_批量非线性最小二乘与因子图优化.md#eq-iekf-map-cost) 是批量 MAP 的两因子特例）；而“IEKF 每步 $=$ 对该代价做一次高斯牛顿、经 Sherman–Morrison–Woodbury 整理成‘增益 $+$ 创新’更新、不动点即驻点（$=$ 众数）”这条等价的完整证明，已在滤波侧一次性给过（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)，[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)），此处不重推。

它与 GVI 的关系，正是本章 [式 (15.12)](#eq-gvi-stein) 点破的那句：一旦把 $q$ 的期望*塌成均值点*，GVI 的滤波校正更新 [式 (15.27)](#eq-gvi-filter) 就把 [式 (15.28)](#eq-gvi-filter-kalman) 里的统计雅可比与统计求值退化为单点值 $\bar{\mathbf{G}}\to\mathbf{G}(\mathbf{x}_{\mathrm{op}})$、$\bar{\mathbf{g}}\to\mathbf{g}(\mathbf{x}_{\mathrm{op}})$——恰好落回 IEKF/MAP 的更新。换言之，GVI 是“对整个后验取期望”，MAP/IEKF 是“只在均值点取值”的*单点退化*：[定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map) 就是这条退化线的落点。

> [!TIP]
> **洞见**
>
> [定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map) 把三条线缝在一起：**IEKF（滤波）$=$ 单步 MAP 的 GN（优化）$=$ GVI 只用均值算期望的退化（推断）**。沿这条缝看：EKF 是其“只迭代一次”的草率版（[命题 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ekf)）；ISPKF 把求众数换成求均值（[表 8.2](08_集合表示：EnKF族与四路线选型.md#tab-filter-taxo)）；GVI 则把“点 $+$ 逆海森”升级成“整个最优高斯”。滤波、优化、变分推断，本是同一个推断问题的三条求解路线。

> [!CAUTION]
> **陷阱：概念误区：GVI 只是“迭代更多次的 UKF / 带 sigma 点的 MAP”**
>
> 三者貌合神离。**UKF/ISPKF** 按*先验*撒点、以“匹配前两阶矩”为启发式、无统一目标泛函；**MAP$+$Laplace** 只在*众数*处求导、协方差是事后补的逆海森（GVI 的单点退化）；**GVI** 有明确目标——最小化与真后验的 $\mathrm{KL}(q\Vert p)$（即负 ELBO [式 (15.3)](#eq-gvi-V)），按*后验*撒点，*联合*优化均值与协方差。后果上的差别：GVI 的均值几乎无偏（[表 15.2](#tab-nlopt-gvi-stereo)）、协方差不像 Laplace 那样系统性过自信。但 GVI 也更贵（每步要边缘期望 $+$ 协方差回收），且 $\mathrm{KL}(q\Vert p)$ 仍可能轻微低估方差（用 [式 (15.19)](#eq-gvi-gn) 的保守变体缓解）、对多峰后验只抓一个峰。*选型*：SLAM 主管线点估计够用就 MAP/GN；要校准的不确定度或联合估参数/协方差，才上 GVI。

> [!CAUTION]
> **陷阱：实现陷阱：在朴素 GVI 里显式构造稠密 $\boldsymbol{\Sigma}$**
>
> GVI 的 $\boldsymbol{\Sigma}$ 一般*稠密*（$N\times N$），大状态下既存不下也求不动逆。**切勿**照搬 [式 (15.6)](#eq-gvi-cov-update) 字面去求整个 $\boldsymbol{\Sigma}=(\boldsymbol{\Sigma}^{-1})^{-1}$。正解是 ESGVI（[第 15.2.5 节](#sec-nlopt-gvi-sparse)）：只存稀疏 $\boldsymbol{\Sigma}^{-1}$、用 Takahashi 递归（[式 (15.17)](#eq-gvi-takahashi-rec)）只回收因子边缘要用的那几个 $\boldsymbol{\Sigma}$ 块、复用 BA 的稀疏分解。把它当“点估计 BA 多带一组协方差块回收”来实现，复杂度同阶。

> [!WARNING]
> **练习**
>
> 1.  （推导）由 $\mathrm{KL}(q\Vert p)$ 与高斯熵 [式 (1.24)](01_状态估计作为概率推断.md#eq-gauss-entropy) 推出负 ELBO 损失 [式 (15.3)](#eq-gvi-V)，说明为何末项 $\ln p(\mathbf{z})$ 可丢、为何用 $\boldsymbol{\Sigma}^{-1}$ 而非 $\boldsymbol{\Sigma}$ 记熵项。
>
> 2.  （推导，草稿纸）用 Hessian–梯度关系 [式 (15.5)](#eq-gvi-hessgrad) 导出协方差更新 [式 (15.6)](#eq-gvi-cov-update)；再把更新代回泰勒展开验证下降式 [式 (15.8)](#eq-gvi-descent) 第一项。
>
> 3.  证明 [定理 15.1](#thm-nlopt-gvi-conv) 用到的 $\operatorname{tr}(\mathbf{A}\mathbf{B}\mathbf{A}\mathbf{B})\ge0$（$\mathbf{A}\succ0$、$\mathbf{B}$ 对称），并说明等号条件。
>
> 4.  （概念）解释“只用 $q$ 的均值点近似期望”为何让 GVI 退回 MAP$+$Laplace（[式 (15.12)](#eq-gvi-stein)），并据此说明 MAP 为何有偏。
>
> 5.  （核心）说清 ESGVI 的两步如何接回因子图：(i) 似然因式分解 $\Rightarrow$ 期望只需边缘 $q_k$、$\boldsymbol{\Sigma}^{-1}$ 精确稀疏（[式 (15.15)](#eq-gvi-esgvi-hess)）；(ii) Takahashi 递归只回收稀疏 $\boldsymbol{\Sigma}^{-1}$ 对应的 $\boldsymbol{\Sigma}$ 块（[式 (15.17)](#eq-gvi-takahashi-rec)）。与 [第 12.7 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse) 的 Schur/变量消元对照。
>
> 6.  （对照）用“先验 vs 后验统计线性化”一句话说清 GVI 与 ISPKF（[例 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#ex-three-methods)）的本质差别，并解释 [表 15.2](#tab-nlopt-gvi-stereo) 中 GVI 偏差为何远小于 MAP。
>
> 7.  （编程，选做）对一维立体相机例（[式 (5.2)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-stereo-map)）实现 [式 (15.27)](#eq-gvi-filter) 的 GVI 校正（$M=3$ sigma 点、按 $\mathbf{P}_{\mathrm{op}}$ 撒点、迭代），复现 $\hat{x}_{\text{gvi}}\approx24.78$ 与偏差 $\approx0.28$ cm，并与 MAP/IEKF、ISPKF 对比。
>
> 8.  （证明）完整重做 [定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map)：从 [式 (12.16)](12_批量非线性最小二乘与因子图优化.md#eq-iekf-map-cost) 的 GN 步出发，经 SMW 化成 IEKF 更新 [式 (5.11)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf)，再说明不动点 $=$ 后验众数。

<a id="sec-nlopt-diffopt"></a>
## 可微优化：把后端嵌进端到端学习

> [!NOTE]
> **注**
>
> **本节定位：进阶 / 选读 / 前沿。**到 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 为止，我们都把优化当作*给定*的问题来*解*（GN/LM 求最优解、Laplace/GVI 求最优解附近的分布）。本节反过来问一个新问题：*如何对优化的解 $\mathbf{x}^*$ 关于问题的参数 $\mathbf{y}$ 求导*——从而让一个*学习前端*（神经网络）能从*几何后端*（BA/位姿图）的最优解反向受益。这与 [第 15.2 节](#sec-nlopt-gvi) 的 GVI 同属“优化的高阶视角”：GVI 升级*输出*（点$\to$分布），本节升级*接口*（让梯度穿过优化）。它接回 [第 12.12 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-cov) 的“最优解二阶结构”（隐式微分要用海森）与 [定理 12.3](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-iekf-map) 的 IEKF（同样关心最优解对扰动如何变）。SLAM 主管线点估计够用就不必本节；要把“学习的前端”与“几何的后端”缝成*端到端可训练*的系统，才需要它。本节方法用本书口吻陈述，库放[第 12.13 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-practice) 与延伸。

**分开训练前后端会累积误差。** [carlone2026handbook, 2026] 现代 SLAM 常*前端学习 $+$ 后端几何*：前端用神经网络做特征检测/匹配或运动初估（[《SLAM与感知》第 34 章](../SLAM与感知/05_视觉里程计.md)），后端用几何优化（BA/位姿图）求全局一致解。若只把学习前端的输出*单向*传给后端，两模块各自为政、误差累积。一个新趋势是让信息*双向*流动：后端把它的最优解*反馈*给前端，使前端直接从后端估计里学习。这天然是一个*双层优化*（bilevel optimization，BLO）：上层训练前端（参数 $\mathbf{y}$，无物理意义，如网络权重），*约束于*下层的几何优化（参数 $\mathbf{x}$，有物理意义，如相机位姿/路标）。

**双层优化的结构。** [carlone2026handbook, 2026] 记上层损失 $\mathcal{U}(\mathbf{y},\mathbf{x}^*)$、下层非线性最小二乘 $\mathcal{L}(\mathbf{y},\mathbf{x})$：

<a id="eq-nlopt-blo"></a>

$$
\mathbf{y}^*=\arg\min_{\mathbf{y}}\ \mathcal{U}\big(\mathbf{y},\mathbf{x}^*(\mathbf{y})\big)
  \quad\text{s.t.}\quad
  \mathbf{x}^*(\mathbf{y})=\arg\min_{\mathbf{x}}\ \mathcal{L}(\mathbf{y},\mathbf{x}). \tag{15.29}
$$

*两例（SLAM 语境）*：(a) **学习特征 $+$ BA**——前端网络（参数 $\mathbf{y}$）做特征提取/匹配，后端 BA（变量 $\mathbf{x}=$ 位姿$+$路标）解重投影最小二乘；上层 $\mathcal{U}$ 取特征匹配误差、下层 $\mathcal{L}$ 取重投影误差，最优位姿 $\mathbf{x}^*$ 充当训练网络的监督信号，故优化 [式 (15.29)](#eq-nlopt-blo) 可经“反传 BA 重投影误差”进一步压低匹配误差。(b) **学习前端 $+$ 位姿图**——前端网络估相对位姿、后端位姿图（[第 12.9 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-posegraph)）消漂移；上下层都用位姿图误差，差别只在上层优化 $\mathbf{y}$、下层优化 $\mathbf{x}$，于是前端能经“反传后端位姿残差”学到*全局*几何一致性。求解 BLO 靠对 $\mathbf{y}$ 做梯度下降，故需上层梯度

<a id="eq-nlopt-blo-grad"></a>

$$
\nabla_{\mathbf{y}}\mathcal{U}
  =\frac{\partial\mathcal{U}(\mathbf{y},\mathbf{x}^*)}{\partial\mathbf{y}}
  +\frac{\partial\mathcal{U}(\mathbf{y},\mathbf{x}^*)}{\partial\mathbf{x}^*}\,
  \frac{\partial\mathbf{x}^*(\mathbf{y})}{\partial\mathbf{y}}. \tag{15.30}
$$

两个*直接*梯度项易得；难点是*间接*项 $\partial\mathbf{x}^*/\partial\mathbf{y}$——“最优解如何随问题参数变”。有两条求法：*展开微分*（unrolled）与*隐式微分*（implicit）。

**途径一：展开微分。** [carlone2026handbook, 2026] 把下层迭代器（如 GN/梯度下降的每步 $\mathbf{x}_t=\Phi_t(\mathbf{x}_{t-1};\mathbf{y})$）*展开*成一张可自动微分（AutoDiff）的计算图，用 $\mathbf{x}_T\approx\mathbf{x}^*$ 代入、对整条链 $\mathbf{x}_T=(\Phi_T\circ\cdots\circ\Phi_0)(\mathbf{y})$ 反传即得 $\partial\mathbf{x}_T/\partial\mathbf{y}$。可用反向模式（reverse-mode，类似 BP）或前向模式。缺点：迭代步数 $T$ 大、$\mathbf{x}$ 与 $\mathbf{y}$ 高维时*费时费内存*（要存全部中间量）。补救：*截断展开*（只存最后 $M$ 步，理论上梯度质量可与完整展开相当）；更极端地只做*一步*梯度迭代 $\mathbf{x}_1=\mathbf{x}_0-\eta\,\partial\mathcal{L}(\mathbf{x}_0,\mathbf{y})/\partial\mathbf{x}_0$，其对参数的导数恰是一个*交叉海森* $\partial\mathbf{x}_1/\partial\mathbf{y}=-\eta\,\partial^2\mathcal{L}(\mathbf{x}_0,\mathbf{y})/(\partial\mathbf{x}_0\partial\mathbf{y})$；为绕过这个显式海森，再用*有限差分*——对 $\mathbf{x}_0^\pm=\mathbf{x}_0\pm\epsilon\,\partial\mathcal{U}/\partial\mathbf{x}_1$ 算 $\big(\partial\mathcal{L}(\mathbf{x}_0^+,\mathbf{y})/\partial\mathbf{y}-\partial\mathcal{L}(\mathbf{x}_0^-,\mathbf{y})/\partial\mathbf{y}\big)/(2\epsilon)$ 近似间接项整体。*注意*：若变量在流形（李群），扰动须用*右扰动* $\boxplus$（[第 12.10 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）而非普通加法，雅可比/海森-向量积也按右扰动算（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。

**途径二：隐式微分。** [carlone2026handbook, 2026] 展开微分要把整个迭代过程记下来；隐式微分则*绕开迭代*、直接对下层的*最优性条件*求导，是本节的核心。其思想即微积分里的隐函数求导：由方程 $R(\mathbf{x},\mathbf{y})=\mathbf{0}$ 定义的隐函数 $\mathbf{x}(\mathbf{y})$，不必显式解出 $\mathbf{x}$，只需对 $R=\mathbf{0}$ 两边*全微分*再解出 $\mathrm{d}\mathbf{x}/\mathrm{d}\mathbf{y}$。一个最小例可建立直觉：由 $x+y+5=0$ 两边对 $x$ 全微分得 $\tfrac{\mathrm{d}y}{\mathrm{d}x}+1+0=0$，即 $\tfrac{\mathrm{d}y}{\mathrm{d}x}=-1$——*全程没解出* $y(x)$。在这里，下层最优解 $\mathbf{x}^*(\mathbf{y})$ 是驻点，满足一阶最优性条件（设 $\mathcal{L}$ 对 $\mathbf{x},\mathbf{y}$ 二次可微）

<a id="eq-nlopt-implicit-opt"></a>

$$
\frac{\partial\mathcal{L}\big(\mathbf{x}^*(\mathbf{y}),\mathbf{y}\big)}{\partial\mathbf{x}^*}=\mathbf{0}. \tag{15.31}
$$

把 [式 (15.31)](#eq-nlopt-implicit-opt) 看成关于 $\mathbf{y}$ 的恒等式，两边对 $\mathbf{y}$ 求全导数（用链式法则，注意 $\mathbf{x}^*$ 经 $\mathbf{y}$ 隐含依赖）：

<a id="eq-nlopt-implicit-totaldiff"></a>

$$
\underbrace{\frac{\partial^2\mathcal{L}}{\partial\mathbf{x}^*\partial\mathbf{y}}}_{\textstyle\mathbf{H}_{xy}}
  +\underbrace{\frac{\partial^2\mathcal{L}}{\partial\mathbf{x}^*\partial\mathbf{x}^*}}_{\textstyle\mathbf{H}_{xx}}\,
  \frac{\partial\mathbf{x}^*(\mathbf{y})}{\partial\mathbf{y}}=\mathbf{0}. \tag{15.32}
$$

$\mathbf{H}_{xx}=\partial^2\mathcal{L}/\partial\mathbf{x}^*\partial\mathbf{x}^*$ 是下层海森（在 NLS 里即 [定理 12.2](12_批量非线性最小二乘与因子图优化.md#thm-gn) 的 $\boldsymbol{\Lambda}=\mathbf{J}^\top\mathbf{W}^{-1}\mathbf{J}$ 之类的近似海森），$\mathbf{H}_{xy}=\partial^2\mathcal{L}/\partial\mathbf{x}^*\partial\mathbf{y}$ 是交叉二阶导。$\mathbf{x}^*$ 是极小、$\mathbf{H}_{xx}\succ0$ 可逆，解出*间接梯度*

<a id="eq-nlopt-implicit-grad"></a>

$$
\boxed{\ \frac{\partial\mathbf{x}^*(\mathbf{y})}{\partial\mathbf{y}}=-\,\mathbf{H}_{xx}^{-1}\,\mathbf{H}_{xy}\ } \tag{15.33}
$$

这就把“变量 $\mathbf{x},\mathbf{y}$ 间的间接梯度”化成了“$\mathcal{L}$ 的直接二阶导”，代价是一次海森求逆。代入 [式 (15.30)](#eq-nlopt-blo-grad) 得

<a id="eq-nlopt-implicit-final"></a>

$$
\nabla_{\mathbf{y}}\mathcal{U}
  =\frac{\partial\mathcal{U}}{\partial\mathbf{y}}
  -\underbrace{\frac{\partial\mathcal{U}}{\partial\mathbf{x}^*}}_{\textstyle\mathbf{v}^\top}\,
  \mathbf{H}_{xx}^{-1}\,\mathbf{H}_{xy}
  =\frac{\partial\mathcal{U}}{\partial\mathbf{y}}-\mathbf{q}^\top\mathbf{H}_{xy},
  \qquad \mathbf{q}:=\mathbf{H}_{xx}^{-1}\mathbf{v}. \tag{15.34}
$$

**为何不直接求海森逆：海森-向量积。** [carlone2026handbook, 2026] [式 (15.33)](#eq-nlopt-implicit-grad) 的 $\mathbf{H}_{xx}^{-1}$ 直接算*不现实*：上下层若各含一个仅 $10^6$ 参数的网络，参数本身存 $4$ MB，其海森却要 $(10^6)^2\times4$ Byte $=4$ TB——存都存不下。但 [式 (15.34)](#eq-nlopt-implicit-final) 只需 $\mathbf{q}=\mathbf{H}_{xx}^{-1}\mathbf{v}$ 这*一个*向量，等价于解线性系统 $\mathbf{H}_{xx}\mathbf{q}=\mathbf{v}$（与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 一贯的“分解/迭代解线性系统、绝不显式求逆”[第 12.6 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-solve) 同调）。用共轭梯度或梯度下降解它，每步只需*海森-向量积*（Hessian-vector product，HVP）$\mathbf{H}_{xx}\mathbf{q}$，而*HVP $=$“梯度-向量积”的梯度*：

<a id="eq-nlopt-hvp"></a>

$$
\mathbf{H}_{xx}\,\mathbf{q}=\frac{\partial^2\mathcal{L}}{\partial\mathbf{x}\partial\mathbf{x}}\,\mathbf{q}
  =\frac{\partial}{\partial\mathbf{x}}\Big(\underbrace{\tfrac{\partial\mathcal{L}}{\partial\mathbf{x}}\cdot\mathbf{q}}_{\text{标量}}\Big), \tag{15.35}
$$

即先算梯度 $\partial\mathcal{L}/\partial\mathbf{x}$ 与 $\mathbf{q}$ 的内积（一个标量），再对它做一次 AutoDiff——**全程不显式构造或存储 $\mathbf{H}_{xx}$**。同理 [式 (15.34)](#eq-nlopt-implicit-final) 末项的 $\mathbf{H}_{xy}\mathbf{q}$ 也用 HVP 算。*"解 $\mathbf{H}_{xx}\mathbf{q}=\mathbf{v}$"的变分来历*：它等价于最小化二次型

<a id="eq-nlopt-implicit-quad"></a>

$$
\mathbf{q}^*=\arg\min_{\mathbf{q}}\ Q(\mathbf{q})=\tfrac12\mathbf{q}^\top\mathbf{H}_{xx}\mathbf{q}-\mathbf{q}^\top\mathbf{v}, \tag{15.36}
$$

因 $\partial Q/\partial\mathbf{q}=\mathbf{H}_{xx}\mathbf{q}-\mathbf{v}$，置零即 $\mathbf{H}_{xx}\mathbf{q}=\mathbf{v}$（$\mathbf{H}_{xx}\succ0$ 时 $Q$ 凸、解唯一）。这把"反传穿过 BA"落成了可执行的算法：

<a id="alg-nlopt-implicit"></a>

> [!NOTE]
> **算法 15.1：隐式微分 via 线性系统**
>
> 给上层变量 $\mathbf{y}$ 与已收敛的下层最优解 $\mathbf{x}^*$。 (1) 取 $\mathbf{v}=\partial\mathcal{U}/\partial\mathbf{x}^*$； (2) **解线性系统** $\mathbf{H}_{xx}\mathbf{q}=\mathbf{v}$：梯度下降 $\mathbf{q}\leftarrow\mathbf{q}-\eta(\mathbf{H}_{xx}\mathbf{q}-\mathbf{v})$（或共轭梯度），其中 $\mathbf{H}_{xx}\mathbf{q}$ 由 HVP [式 (15.35)](#eq-nlopt-hvp) 算，迭代至收敛； (3) **回代**上层梯度 $\nabla_{\mathbf{y}}\mathcal{U}=\partial\mathcal{U}/\partial\mathbf{y}-\mathbf{q}^\top\mathbf{H}_{xy}$（末项的 $\mathbf{H}_{xy}\mathbf{q}$ 同样用 HVP）。

全程只解一个以近似海森为系数的小线性系统、配 HVP，不碰稠密海森。

> [!TIP]
> **洞见：展开 vs 隐式：存计算图还是解线性系统**
>
> 两条途径各有取舍。*展开微分*把下层迭代当普通计算图、复用深度学习的 AutoDiff，实现直接，但要存全部中间迭代（$T$ 步、高维时昂贵），且梯度质量依赖展开够不够长。*隐式微分*只用最优性条件 [式 (15.31)](#eq-nlopt-implicit-opt)，与到达 $\mathbf{x}^*$ 的*路径无关*、内存省（只解一个线性系统 [式 (15.35)](#eq-nlopt-hvp)），但要求 $\mathbf{x}^*$ *确实收敛到驻点*、且实现更繁。一个常用近似：*忽略*间接项、只取直接梯度 $\nabla_{\mathbf{y}}\mathcal{U}\approx\partial\mathcal{U}/\partial\mathbf{y}|_{\mathbf{x}_T}$（等价于把下层解 $\mathbf{x}_T$ 当上层的*常量*），更省但引入误差 $\sim|\partial\mathcal{U}/\partial\mathbf{x}^*\cdot\partial\mathbf{x}^*/\partial\mathbf{y}|$——当间接梯度含*小*二阶导之积时可接受。

> [!CAUTION]
> **陷阱：把可微 BA 当“BA 只是网络的一层”**
>
> 有一类做法只把位姿误差“穿过”BA 反传、监督仍来自*真值位姿*（BA 退化成网络的一个特殊层）——这*没*真正双向连接前后端，前端学不到后端的几何先验，常*次优*。真正的 BLO（[式 (15.29)](#eq-nlopt-blo)）让前端从*几何优化本身*（而非外部真值）学习，可*无需外部监督*就改进。实现上别忘了：下层变量含位姿时，[式 (15.33)](#eq-nlopt-implicit-grad)、[式 (15.35)](#eq-nlopt-hvp) 的导数都按*右扰动*（[第 12.10 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）算，否则梯度方向与流形几何不符（现代库已支持李群的 Jacobian-/Hessian-向量积）。

**生态与趋势。** [carlone2026handbook, 2026; Agarwal et al., 2012] 把可微优化嵌进学习的库有 Theseus、PyPose、CvxpyLayer 等（在 PyTorch 等框架上提供可微 NLS 层、并支持李群 AutoDiff 与二阶优化器）；它们与 [第 12 章](12_批量非线性最小二乘与因子图优化.md)（[第 12.13 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-practice)）的 Ceres/g2o 互补——后者解几何优化、前者让该优化*可微*。[第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 介绍的 FastTriggs（[式 (12.54)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-fasttriggs)：只用一阶导 $\rho'$ 的鲁棒核校正，比需 $\rho''$ 的 Triggs 更稳）正出自此类库（PyPose）。代表系统：把 BA 层挂进网络的 BA-Net、DROID-SLAM，优化“位姿-码图”的 DeepFactors，以及*双向*连接前后端、无外部监督即提升的 iSLAM。注意这些库/系统本节只作指引；方法本身（unrolled/implicit/HVP）上文已完整给出。

<a id="sec-nlopt-certifiable"></a>
## 可证最优：从局部到全局

> [!NOTE]
> **注**
>
> **本节定位：进阶 / 选读 / 前沿。**[第 12.2 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-why) 说过 GN/LM 只保证*局部*最优、初值差易陷局部极小（一个经典反例是同一位姿图实例从不同随机初值收敛到多个不同的局部极小），并提到“可证最优求解器（SE-Sync）留作前沿”；[第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 末也把它列为应对鲁棒 SLAM 的前沿出路。本节正是要回答 [第 12.2 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-why) 没答的那个问题：*能否不靠初值、可证全局最优地解位姿图*？答案是*半定松弛*（semidefinite relaxation）——把非凸的二次约束二次规划（QCQP）松弛成凸的半定规划（SDP），在松弛*精确*时还附带一张事后*最优性证书*。这与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 主线（GN/LM 求局部解）形成“局部 vs 全局”的对照，与 [第 15.3 节](#sec-nlopt-diffopt)/[第 15.2 节](#sec-nlopt-gvi) 同属“非线性优化的高阶视角”。方法用本书口吻陈述，定理“陈述 $+$ 引用证明”但陈述完整。（注：本节只讲*求解器*；“最优解离真值多近”的信息论极限——费舍尔信息与图拉普拉斯的联系——属估计精度的范畴，见 [第 2.4 节](02_批量最小二乘、递归与因子图.md#sec-est-fim-laplacian)。）

**背景：SLAM 非凸，却常意外收敛——但并非总是。** [carlone2026handbook, 2026; Rosen et al., 2019] 位姿图、旋转平均等 SLAM 子问题已知*NP 难*，一般无高效全局算法（除非 P$=$NP）。早期 SLAM 用里程计初值（漂移可压到行程的 $1\%$）常意外收敛到接近真值的解，一度被归功于好初值；但后续发现即便初值差，随机梯度下降/LM/预条件共轭梯度也常恢复近最优解——说明 SLAM *有内在结构*使它格外好解。然而反例也存在：现成的局部优化（梯度下降、拟牛顿）在*良定*的 SLAM 实例上仍可能给出离谱错误（如停车场多层位姿图从随机初值陷入劣质局部极小 [Rosen et al., 2019]），且局部法*无法判别*自己是否陷在局部极小，带来可靠性隐患。这催生了基于*凸松弛*（而非局部优化）的*可证最优*（certifiably correct/optimal）方法：算出解后能量化其离全局最优有多远、甚至证明其为全局最优。这不与 NP 难矛盾——最坏情形下它仍可能给不出证书、只给次优界；但实践中它对绝大多数 SLAM 问题都能出证书，且*给不出证书本身就是预警*（提示下游别信任此估计、或令机器人启动失效保护）。

<a id="sec-nlopt-certifiable-shor"></a>
### Shor 松弛：QCQP 到 SDP
**母机：把秩-1 提升后丢掉秩约束。** [Rosen et al., 2019; carlone2026handbook, 2026] 许多 SLAM 问题可写成*二次约束二次规划*（quadratically constrained quadratic program，QCQP）——目标与约束都是二次型：

<a id="eq-nlopt-qcqp"></a>

$$
p^*=\min_{\mathbf{x}\in\mathbb{R}^n}\ \mathbf{x}^\top\mathbf{C}\mathbf{x}
  \quad\text{s.t.}\quad \mathbf{x}^\top\mathbf{A}_i\mathbf{x}=b_i,\ i=1,\dots,m, \tag{15.37}
$$

$\mathbf{C},\mathbf{A}_i$ 对称。*Shor 松弛*用几步代数把它松成凸问题。先用迹的循环性把二次型写成线性形：对任意对称 $\mathbf{M}$，$\mathbf{x}^\top\mathbf{M}\mathbf{x}=\operatorname{tr}(\mathbf{M}\mathbf{x}\mathbf{x}^\top)$。于是 [式 (15.37)](#eq-nlopt-qcqp) 里 $\mathbf{x}$ *只经外积* $\mathbf{X}\triangleq\mathbf{x}\mathbf{x}^\top$ 出现。注意：$\mathbf{X}=\mathbf{x}\mathbf{x}^\top$ *当且仅当* $\mathbf{X}$ 对称、半正定（$\mathbf{X}\succeq0$）且*秩 1*。代换变量得等价问题

<a id="eq-nlopt-qcqp-lifted"></a>

$$
p^*=\min_{\mathbf{X}\in\mathbb{S}^n}\ \operatorname{tr}(\mathbf{C}\mathbf{X})
  \quad\text{s.t.}\quad \operatorname{tr}(\mathbf{A}_i\mathbf{X})=b_i,\ \mathbf{X}\succeq0,\ \operatorname{rank}(\mathbf{X})=1. \tag{15.38}
$$

目标与等式约束现在对矩阵变量 $\mathbf{X}$ *线性*、$\mathbf{X}\succeq0$ *凸*——唯一的非凸来自*秩-1*约束。Shor 松弛就一步：**丢掉秩约束**，得凸的*半定规划*

<a id="eq-nlopt-sdp"></a>

$$
d^*=\min_{\mathbf{X}\in\mathbb{S}^n}\ \operatorname{tr}(\mathbf{C}\mathbf{X})
  \quad\text{s.t.}\quad \operatorname{tr}(\mathbf{A}_i\mathbf{X})=b_i,\ \mathbf{X}\succeq0. \tag{15.39}
$$

SDP 是凸的、可多项式时间解。

**次优性界与“松弛精确即全局最优”。** [Rosen et al., 2019] 因 [式 (15.39)](#eq-nlopt-sdp) 把可行集*放大*了（丢了秩约束），$d^*\le p^*$。这已经有用：对任一局部解 $\hat{\mathbf{x}}$（如 GN/LM 得到的），其次优性被 $f(\hat{\mathbf{x}})-p^*\le f(\hat{\mathbf{x}})-d^*$ 界住（$f(\mathbf{x})=\mathbf{x}^\top\mathbf{C}\mathbf{x}$），右端可算（$d^*$ 由 SDP 给出）——无需知道真正的 $p^*$。更妙：若解出的 SDP 最优 $\mathbf{X}^*$ *恰好秩 1*，$\mathbf{X}^*=\mathbf{x}^*\mathbf{x}^{*\top}$，则 $\mathbf{x}^*$ 在原 [式 (15.37)](#eq-nlopt-qcqp) 可行且达到 $d^*$，故*就是原非凸问题的全局最优*。关键事实是：对许多 SLAM 任务，这一“秩 1（精确）”情形*真的经常发生*，于是能从凸 SDP 反解出非凸问题的全局解。（“提升”的代价是维度从 $n$ 涨到 $\tfrac{n(n+1)}{2}$——这既解释了松弛为何能绕开非凸，也提示大问题需专用求解器。）

<a id="sec-nlopt-certifiable-sesync"></a>
### SE-Sync：可证最优的位姿图优化
把 Shor 松弛用到*位姿图优化*（PGO，[第 12.9 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-posegraph)）即得 SE-Sync [Rosen et al., 2019]——一个可证最优的 PGO 求解器。PGO 是最简单常用的 SLAM 形式，也是第一个被证明可凸松弛的 SLAM 问题，思路后被推广到一大类问题。分三步：化 PGO 为只含旋转的 QCQP $\to$ Shor 松弛并证其精确 $\to$ 用 Riemannian Staircase 高效求解。

> [!TIP]
> **洞见：前置：代数图论（关联阵、拉普拉斯、Fiedler 值）**
>
> SE-Sync 的化简离不开把图写成矩阵（与 [第 12.7 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse) 的“稀疏镜像因子图”一脉相承）。对有向图 $\overrightarrow{\mathcal{G}}=(\mathcal{V},\mathcal{E})$（$n$ 节点、$m$ 边）：*关联矩阵*（incidence）$\mathbf{A}\in\mathbb{R}^{m\times n}$ 每行对应一条边 $e=(i,j)$，仅第 $i$ 列为 $-1$、第 $j$ 列为 $+1$；*拉普拉斯矩阵* $\mathbf{L}\triangleq\mathbf{A}^\top\mathbf{A}\in\mathbb{R}^{n\times n}$ 的对角元 $\mathbf{L}_{ii}$ 是节点 $i$ 的度、非对角元 $\mathbf{L}_{ij}=-1$（$i,j$ 间有边、不论方向）。$\mathbf{L}$ 的最小特征值恒为 $0$（对应全 $1$ 向量，因每行和为零）；零特征值的个数 $=$ 连通分量数，故连通图恰有一个零特征值，其*第二小*特征值衡量图“连得多好”，称*代数连通度*或 *Fiedler 值*。后文 SE-Sync 的数据矩阵正由*加权*拉普拉斯（边权为测量精度）搭成；图连得越好，松弛越易精确。这里出现的关联矩阵、拉普拉斯与 Fiedler 值，正是 [第 2.4 节](02_批量最小二乘、递归与因子图.md#sec-est-fim-laplacian) 里那一套：那一节证明了已知朝向的位姿图其费舍尔信息矩阵就等于加权拉普拉斯（[定理 2.6](02_批量最小二乘、递归与因子图.md#thm-fim-laplacian)），于是“图连得牢”同时意味着“估得准”与“松弛更容易精确”——同一个矩阵，在那里读作精度上界，在这里读作松弛紧不紧。

**第一步：PGO 的极大似然与只含旋转的 QCQP。** [Rosen et al., 2019] PGO 由相对位姿测量 $\tilde{\mathbf{T}}_{ij}\approx\mathbf{T}_i^{-1}\mathbf{T}_j$ 估一组位姿 $\mathbf{T}_i=(\mathbf{t}_i,\mathbf{R}_i)\in\mathrm{SE}(d)$。取一个让 MLE 代数形式简单的噪声模型：平移 $\tilde{\mathbf{t}}_{ij}$ 受各向同性高斯噪声（精度 $\tau_{ij}$）、旋转 $\tilde{\mathbf{R}}_{ij}$ 受*各向同性 Langevin 噪声*（精度 $\kappa_{ij}$；Langevin 分布 $\mathcal{L}(\mathbf{M},\kappa)$ 是旋转流形 $\mathrm{SO}(d)$ 上类比高斯的指数族分布，密度 $p(\mathbf{R};\mathbf{M},\kappa)\propto\exp(\kappa\operatorname{tr}(\mathbf{M}^\top\mathbf{R}))$，$\mathbf{M}$ 为众数、$\kappa$ 为集中度）。它有简洁的*生成式*采样，坐实"流形上的高斯"这一直觉，但两个维度的转角分布*不一样*，不能照抄。

$d{=}2$：$\tilde{\mathbf{R}}=\mathbf{M}\,\mathbf{R}(\theta)$，$\theta\sim\mathrm{vonMises}(0,2\kappa)$。这里 $\operatorname{tr}(\mathbf{M}^\top\tilde{\mathbf{R}})=2\cos\theta$，密度 $\propto\mathrm{e}^{2\kappa\cos\theta}$；而 $\mathrm{SO}(2)$ 上的 Haar 测度就是 $\mathrm{d}\theta$（均匀），两者相乘仍是 $\mathrm{e}^{2\kappa\cos\theta}$，正是冯·米塞斯分布。

$d{=}3$：$\tilde{\mathbf{R}}=\mathbf{M}\exp(\theta\mathbf{v}^\wedge)$，轴 $\mathbf{v}\sim\mathcal{U}(S^2)$ 在单位球面均匀采、与 $\theta$ 独立，而转角的边缘密度是

<a id="eq-sesync-langevin-angle"></a>

$$
p(\theta)\propto(1-\cos\theta)\,\mathrm{e}^{2\kappa\cos\theta},\qquad \theta\in[0,\pi]. \tag{15.40}
$$

它*不*是冯·米塞斯分布。差的那个因子 $(1-\cos\theta)$ 来自 Haar 测度：$\mathrm{SO}(3)$ 上的均匀分布在轴角坐标下并不给出均匀的 $\theta$，其转角密度是 $(1-\cos\theta)/\pi$。把它乘上 $\operatorname{tr}(\mathbf{M}^\top\tilde{\mathbf{R}})=1+2\cos\theta$ 带来的权重 $\mathrm{e}^{2\kappa\cos\theta}$，才得到 [式 (15.40)](#eq-sesync-langevin-angle)。两者的差别不是细节：$(1-\cos\theta)$ 在 $\theta=0$ 处为零，所以真实的转角密度在原点*取零*并在某个中间角度取峰；而冯·米塞斯密度在 $\theta=0$ 处最大。照冯·米塞斯采出来的旋转会系统性地过于集中在 $\mathbf{M}$ 附近。$d{=}2$ 之所以没有这个因子，是因为 $\mathrm{SO}(2)$ 的 Haar 测度本来就均匀——这正是"从低维照搬到高维"最容易踩空的地方。这给出极大似然

<a id="eq-nlopt-pgo-mle"></a>

$$
p^*_{\mathrm{MLE}}=\min_{\substack{\mathbf{t}_i\in\mathbb{R}^d,\ \mathbf{R}_i\in\mathrm{SO}(d)}}
  \sum_{(i,j)\in\overrightarrow{\mathcal{E}}}\kappa_{ij}\big\|\mathbf{R}_j-\mathbf{R}_i\tilde{\mathbf{R}}_{ij}\big\|_F^2
  +\tau_{ij}\big\|\mathbf{t}_j-\mathbf{t}_i-\mathbf{R}_i\tilde{\mathbf{t}}_{ij}\big\|_2^2. \tag{15.41}
$$

目标是*二次*最小二乘，约束 $\mathbf{R}_i\in\mathrm{SO}(d)$ 在 $d{=}2,3$ 可写成二次约束——故这是 QCQP。*关键化简*：固定旋转 $\mathbf{R}$，[式 (15.41)](#eq-nlopt-pgo-mle) 对平移 $\mathbf{t}$ 是线性最小二乘，可*解析消去*平移 $\mathbf{t}^*(\mathbf{R})$（解含加权拉普拉斯 $\mathbf{L}(\mathcal{W}^\tau)$ 的伪逆，正是上面 insight 的对象），代回得*只含旋转*的等价问题

<a id="eq-nlopt-pgo-rot"></a>

$$
p^*_{\mathrm{MLE}}=\min_{\mathbf{R}\in\mathrm{SO}(d)^n}\ \operatorname{tr}\!\big(\tilde{\mathbf{Q}}\,\mathbf{R}^\top\mathbf{R}\big), \tag{15.42}
$$

$\mathbf{R}=(\mathbf{R}_1,\dots,\mathbf{R}_n)\in\mathbb{R}^{d\times dn}$ 把各旋转横排，$\tilde{\mathbf{Q}}\in\mathbb{S}^{dn}$ 是*数据矩阵*（非过程噪声 $\boldsymbol{\Sigma}_w$，只是沿用 Handbook 记号）。它"由谁搭成"全部源自上面 insight 的图矩阵，故*稀疏*、可高效构造——下面把这台"代价矩阵机器"写显式。

<a id="der-nlopt-sesync-Q"></a>

> [!NOTE]
> **推导 15.4.2：SE-Sync 数据矩阵 $\tilde{\mathbf{Q}}$ 的显式构造**
>
> 记 $\{i,k\}$ 取遍与 $i$ 相邻的边。先给两个*加权拉普拉斯*：以平移精度 $\tau_{ij}$ 为边权的标量*平移权拉普拉斯* $\mathbf{L}(\mathcal{W}^\tau)\in\mathbb{S}^n_+$（$n\times n$），以及把旋转测量编进 $d\times d$ 分块的*旋转连接拉普拉斯* $\mathbf{L}(\tilde{G}^\rho)\in\mathbb{S}^{dn}_+$：
>
>
> <a id="eq-nlopt-sesync-laplacians"></a>
>
> $$
> \mathbf{L}(\mathcal{W}^\tau)_{ij}=\begin{cases}\textstyle\sum_{\{i,k\}\in\mathcal{E}}\tau_{ik},&i=j,\\-\tau_{ij},&\{i,j\}\in\mathcal{E},\\0,&\text{否则},\end{cases}
>   \qquad
>   \mathbf{L}(\tilde{G}^\rho)_{ij}=\begin{cases}\big(\textstyle\sum_{\{i,k\}\in\mathcal{E}}\kappa_{ik}\big)\mathbf{I}_d,&i=j,\\-\kappa_{ij}\tilde{\mathbf{R}}_{ij},&(i,j)\in\overrightarrow{\mathcal{E}},\\-\kappa_{ji}\tilde{\mathbf{R}}_{ji}^\top,&(j,i)\in\overrightarrow{\mathcal{E}},\\\mathbf{0},&\text{否则}.\end{cases} \tag{15.43}
> $$
>
>
> 连接拉普拉斯的非对角块带*旋转测量* $\tilde{\mathbf{R}}_{ij}$——这正是"连接"二字的由来：它不只记图的连通性，还沿每条边记一个 $\mathrm{SO}(d)$ 元。再由平移观测搭两块：$\tilde{\mathbf{V}}\in\mathbb{R}^{n\times dn}$ 的 $(1{\times}d)$ 块在 $i=j$ 时取 $\sum_{(j,k)\in\overrightarrow{\mathcal{E}}}\tau_{jk}\tilde{\mathbf{t}}_{jk}^\top$、在 $(j,i)\in\overrightarrow{\mathcal{E}}$ 时取 $-\tau_{ji}\tilde{\mathbf{t}}_{ji}^\top$（余为零）；$\tilde{\mathbf{D}}\in\mathbb{R}^{m\times dn}$ 行按边 $e$、列按节点 $k$ 索引，$(e,k)$ 块在 $e=(k,j)$ 时取 $-\tilde{\mathbf{t}}_{kj}^\top$（余为零）；$\boldsymbol{\Omega}=\operatorname{Diag}(\tau_{e_1},\dots,\tau_{e_m})\in\mathbb{S}^m$ 收集各边平移精度。
>
> 固定 $\mathbf{R}$，[式 (15.41)](#eq-nlopt-pgo-mle) 对 $\mathbf{t}$ 是线性最小二乘，闭式最优平移为
>
>
> <a id="eq-nlopt-sesync-tstar"></a>
>
> $$
> \mathbf{t}^*(\mathbf{R})=-\operatorname{vec}\!\big(\mathbf{R}\,\tilde{\mathbf{V}}^\top\mathbf{L}(\mathcal{W}^\tau)^\dagger\big) \tag{15.44}
> $$
>
>
> （$\dagger$ 为伪逆，因 $\mathbf{L}(\mathcal{W}^\tau)$ 含全 $\mathbf{1}$ 零空间——平移只能定到一个公共偏移）。把 [式 (15.44)](#eq-nlopt-sesync-tstar) 代回 [式 (15.41)](#eq-nlopt-pgo-mle) 消去平移，数据矩阵即
>
>
> <a id="eq-nlopt-sesync-Q"></a>
>
> $$
> \tilde{\mathbf{Q}}=\underbrace{\mathbf{L}(\tilde{G}^\rho)}_{\text{旋转连接拉普拉斯}}+\underbrace{\tilde{\mathbf{D}}^\top\boldsymbol{\Omega}^{1/2}\,\boldsymbol{\Pi}\,\boldsymbol{\Omega}^{1/2}\tilde{\mathbf{D}}}_{\text{平移测量经投影 }\boldsymbol{\Pi}}, \tag{15.45}
> $$
>
>
> 其中 $\boldsymbol{\Pi}\in\mathbb{R}^{m\times m}$ 是到*加权关联阵* $\mathbf{A}(\overrightarrow{\mathcal{G}})\boldsymbol{\Omega}^{1/2}$ 核空间的正交投影。$\boldsymbol{\Pi}$ 一般稠密，但因源自图 $\overrightarrow{\mathcal{G}}$，可经约化关联阵 $\bar{\mathbf{A}}(\overrightarrow{\mathcal{G}})$ 的一次*薄 LQ 分解*写成 $\boldsymbol{\Pi}=\mathbf{I}_m-\boldsymbol{\Omega}^{1/2}\bar{\mathbf{A}}^\top\boldsymbol{\Theta}\bar{\mathbf{A}}\boldsymbol{\Omega}^{1/2}$（$\boldsymbol{\Theta}$ 由 LQ 的下三角因子构成），其因子在 $\overrightarrow{\mathcal{G}}$ 稀疏时也稀疏——这条稀疏分解正是 SE-Sync 能高效构造 $\tilde{\mathbf{Q}}$ 的关键。

[式 (15.42)](#eq-nlopt-pgo-rot) 形如标准*多旋转平均*（multiple rotation averaging），只是数据矩阵 [式 (15.45)](#eq-nlopt-sesync-Q) 更复杂。

**第二步：Shor 松弛及其精确性。** [Rosen et al., 2019] 先把 $\mathbf{R}\in\mathrm{SO}(d)^n$ 松到 $\mathbf{R}\in\mathrm{O}(d)^n$（正交阵由二次正交性约束定义，使之成齐次 QCQP），再仿 [式 (15.39)](#eq-nlopt-sdp)：把 $\mathbf{R}^\top\mathbf{R}$ 换成一个秩-$d$ 的 $\mathbf{Z}\succeq0$、丢秩约束，得 PGO 的半定松弛

<a id="eq-nlopt-pgo-sdp"></a>

$$
p^*_{\mathrm{SDP}}=\min_{\mathbf{Z}\in\mathbb{S}^{dn}_+}\ \operatorname{tr}(\tilde{\mathbf{Q}}\mathbf{Z})
  \quad\text{s.t.}\quad \operatorname{BlockDiag}_{d\times d}(\mathbf{Z})=(\mathbf{I}_d,\dots,\mathbf{I}_d), \tag{15.46}
$$

（块对角约束即每个 $d\times d$ 对角块为 $\mathbf{I}_d$，对应正交性）。由 Shor 松弛 $p^*_{\mathrm{SDP}}\le p^*_{\mathrm{MLE}}$；若解出的 $\mathbf{Z}^*$ 能分解为 $\mathbf{Z}^*=\mathbf{R}^{*\top}\mathbf{R}^*$ 且 $\mathbf{R}^*\in\mathrm{SO}(d)^n$，则 $\mathbf{R}^*$ 即 [式 (15.42)](#eq-nlopt-pgo-rot) 的全局最优。能否如此，由下面定理保证（证明见 [Rosen et al., 2019]）。

<a id="thm-nlopt-sesync-exact"></a>

> [!WARNING]
> **定理 15.2：PGO 半定松弛的精确性**
>
> 设 $\bar{\mathbf{Q}}$ 是用*真值*相对位姿构造的数据矩阵。存在常数 $\beta(\bar{\mathbf{Q}})>0$，使得当测量噪声足够小（$\|\tilde{\mathbf{Q}}-\bar{\mathbf{Q}}\|_2<\beta$）时：(1) 半定松弛 [式 (15.46)](#eq-nlopt-pgo-sdp) 有*唯一*解 $\mathbf{Z}^*$；(2) $\mathbf{Z}^*=\mathbf{R}^{*\top}\mathbf{R}^*$，其中 $\mathbf{R}^*\in\mathrm{SO}(d)^n$ 是极大似然 [式 (15.42)](#eq-nlopt-pgo-rot) 的全局最小。

即：噪声不太大时，解凸的 [式 (15.46)](#eq-nlopt-pgo-sdp) 就能恢复 PGO 的*全局*最优（再经 $\mathbf{t}^*(\mathbf{R}^*)$ 回平移）。这是 SE-Sync 之所以可证最优的根。

**第三步：Riemannian Staircase 高效解 SDP。** [Rosen et al., 2019; carlone2026handbook, 2026] 直接解 [式 (15.46)](#eq-nlopt-pgo-sdp)（稠密 $\mathbf{Z}$ 维度 $dn$）对通用内点法太大。诀窍是*利用低秩解*：[定理 15.2](#thm-nlopt-sesync-exact) 表明欲求的 $\mathbf{Z}^*$ 秩为 $d$、即便不精确也秩不大，故可用 *Burer–Monteiro 分解* $\mathbf{Z}=\mathbf{Y}^\top\mathbf{Y}$（$\mathbf{Y}\in\mathbb{R}^{r\times dn}$，$r$ 略大于 $d$）把 [式 (15.46)](#eq-nlopt-pgo-sdp) 重写成

<a id="eq-nlopt-pgo-bm"></a>

$$
\min_{\mathbf{Y}\in\mathrm{St}(d,r)^n}\ \operatorname{tr}\!\big(\tilde{\mathbf{Q}}\,\mathbf{Y}^\top\mathbf{Y}\big),
  \qquad \mathrm{St}(d,r)=\{\mathbf{Y}\in\mathbb{R}^{r\times d}:\mathbf{Y}^\top\mathbf{Y}=\mathbf{I}_d\}, \tag{15.47}
$$

块对角约束化为“每块 $\mathbf{Y}_i$ 的列是标准正交标架”，即 $\mathbf{Y}_i$ 在*Stiefel 流形* $\mathrm{St}(d,r)$ 上——于是 $\mathbf{Y}^\top\mathbf{Y}\succeq0$ 自动满足、无需显式半定约束，且变量从 $\tfrac{dn(dn+1)}{2}$ 降到 $rnd$（$r\ll dn$）。[式 (15.47)](#eq-nlopt-pgo-bm) 的可行集是 Stiefel 流形之积，可*复用 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的流形优化机器*（[第 12.10 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold) 的 retraction $+$ 二阶黎曼优化）求局部解，远快于通用约束规划。重引入正交约束又带来非凸，但下面定理给出“何时局部解即全局解”：

<a id="thm-nlopt-staircase"></a>

> [!WARNING]
> **定理 15.3：全局最优的充分条件**
>
> 若 $\mathbf{Y}\in\mathrm{St}(d,r)^n$ 是 [式 (15.47)](#eq-nlopt-pgo-bm) 的一个*行秩亏*的二阶临界点，则 $\mathbf{Y}$ 是 [式 (15.47)](#eq-nlopt-pgo-bm) 的全局最小，且 $\mathbf{Z}^*=\mathbf{Y}^\top\mathbf{Y}$ 是半定松弛 [式 (15.46)](#eq-nlopt-pgo-sdp) 的解。

这立刻给出 *Riemannian Staircase*（黎曼阶梯）：从小秩 $r\ge d{+}1$ 起，用二阶黎曼局部优化解 [式 (15.47)](#eq-nlopt-pgo-bm) 得二阶临界点 $\mathbf{Y}^*$；若 $\mathbf{Y}^*$ 行秩亏，[定理 15.3](#thm-nlopt-staircase) 证它已是全局最优；否则*升一级* $r\leftarrow r{+}1$ 再解。因 $r\ge dn{+}1$ 时任意 $\mathbf{Y}$ 必行秩亏，阶梯有限步必终止——而实践常一两级即足。它像一个*轻量元算法*“裹住”SLAM 常用的快速二阶局部求解器：既保留其速度，又*额外*保证全局最优。

**舍入与最优性证书。** [Rosen et al., 2019] 得低秩因子 $\mathbf{Y}^*$ 后*舍入*回 $\mathrm{SO}(d)^n$：松弛精确时 $\mathbf{Y}^*$ 实秩为 $d$，对其作*薄 SVD* 即得 $\mathbf{R}^*$；不精确时取 $\mathbf{Y}^*$ 的秩-$d$ 最优近似、再把各 $d\times d$ 块用 SVD 投影回 $\mathrm{SO}(d)$ 得可行近似解 $\hat{\mathbf{R}}$。最后给*最优性证书*：SE-Sync 返回可行解 $\hat{\mathbf{T}}$ 与下界 $p^*_{\mathrm{SDP}}\le p^*_{\mathrm{MLE}}$，从而任一可行 $\mathbf{T}$ 的次优性被 $F(\tilde{\mathbf{Q}}\mathbf{R}^\top\mathbf{R})-p^*_{\mathrm{SDP}}$ 界住；*当松弛精确时*舍入解*达到*该下界

<a id="eq-nlopt-sesync-cert"></a>

$$
F\!\big(\tilde{\mathbf{Q}}\hat{\mathbf{R}}^\top\hat{\mathbf{R}}\big)=p^*_{\mathrm{SDP}}, \tag{15.48}
$$

事后验证 [式 (15.48)](#eq-nlopt-sesync-cert) 成立即*证明* $\hat{\mathbf{T}}$ 为全局最优——这就是“可证最优”一词的实义：不只给解，还给一张可独立核验的最优性证书。SE-Sync 在标准 PGO 基准上恢复全局最优，且速度不逊于（甚至快于）传统局部求解器。把三步合起来即得完整流程：

<a id="alg-nlopt-sesync"></a>

> [!NOTE]
> **算法 15.2：SE-Sync**
>
> **输入**：初始点 $\mathbf{Y}\in\mathrm{St}(d,r_0)^n$，$r_0\ge d{+}1$。**输出**：可行估计 $\hat{\mathbf{T}}\in\mathrm{SE}(d)^n$ 与 PGO 最优值的下界 $p^*_{\mathrm{SDP}}$。
>
> 1.  $\mathbf{Y}^*\leftarrow\textsc{RiemannianStaircase}(\mathbf{Y})$：从 $r_0$ 起逐级升秩、二阶黎曼局部优化解 [式 (15.47)](#eq-nlopt-pgo-bm)，至得行秩亏二阶临界点（[定理 15.3](#thm-nlopt-staircase) 证其全局最优）。
>
> 2.  $p^*_{\mathrm{SDP}}\leftarrow F(\tilde{\mathbf{Q}}\,\mathbf{Y}^{*\top}\mathbf{Y}^*)$：记录半定松弛最优值（即下界）。
>
> 3.  $\hat{\mathbf{R}}\leftarrow\textsc{RoundSolution}(\mathbf{Y}^*)$：对 $\mathbf{Y}^*$ 取秩-$d$ 薄 SVD、各块投影回 $\mathrm{SO}(d)$。
>
> 4.  由 [式 (15.44)](#eq-nlopt-sesync-tstar) 的 $\mathbf{t}^*(\hat{\mathbf{R}})$ 恢复平移 $\hat{\mathbf{t}}$，令 $\hat{\mathbf{T}}=(\hat{\mathbf{t}},\hat{\mathbf{R}})$。
>
> 5.  **返回** $\{\hat{\mathbf{T}},\,p^*_{\mathrm{SDP}}\}$；事后验 [式 (15.48)](#eq-nlopt-sesync-cert) 即得最优性证书。

> [!TIP]
> **洞见：可证最优 $=$ 凸松弛 $+$ 事后证书；与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 局部法互补**
>
> SE-Sync 把 [第 12.2 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-why) 那个“局部法可能陷局部极小、还*不自知*”的隐患*对症解决*：凸松弛绕过初值依赖、证书让你*知道*解是否全局最优。但它*不取代* GN/LM——Riemannian Staircase 内层用的正是 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的二阶流形局部优化；可证最优是“在局部求解器外裹一层全局保证”。两者关系恰如快与稳的分工：局部法快、可证法稳而有保证。给不出证书时（极端噪声）退化为“给一个次优界 $+$ 预警”，仍比盲目相信局部解强。

<a id="sec-nlopt-certifiable-ext"></a>
### 扩展：地标、测距、各向异性与外点
SE-Sync 的机器可推广到更多 SLAM 问题，但不同问题对“松弛是否精确”给出不同答案 [Rosen et al., 2019; carlone2026handbook, 2026]。

**地标 SLAM：路标当纯平移变量。** [Rosen et al., 2019] 带方位$+$距离（即相对位置）测量的地标 SLAM 可*原样*套用 SE-Sync——把路标 $\mathbf{m}_k\in\mathbb{R}^d$ 当“无旋转分量的位姿”（纯平移变量）并入即可。设路标测量 $\tilde{\mathbf{m}}_{ik}$（路标 $k$ 在位姿 $i$ 系下的相对位置）也受各向同性高斯噪声（精度 $\mu_{ik}$），极大似然只比 [式 (15.41)](#eq-nlopt-pgo-mle) 多一组平移型项：

<a id="eq-nlopt-landmark-mle"></a>

$$
\min_{\substack{\mathbf{R}_i\in\mathrm{SO}(d),\ \mathbf{t}_i,\mathbf{m}_k\in\mathbb{R}^d}}
  \sum_{(i,j)\in\overrightarrow{\mathcal{E}}_r}\!\Big(\kappa_{ij}\|\mathbf{R}_j-\mathbf{R}_i\tilde{\mathbf{R}}_{ij}\|_F^2+\tau_{ij}\|\mathbf{t}_j-\mathbf{t}_i-\mathbf{R}_i\tilde{\mathbf{t}}_{ij}\|_2^2\Big)
  +\sum_{(i,k)\in\overrightarrow{\mathcal{E}}_m}\!\mu_{ik}\|\mathbf{m}_k-\mathbf{t}_i-\mathbf{R}_i\tilde{\mathbf{m}}_{ik}\|_2^2. \tag{15.49}
$$

其余推导*逐字照搬*：只把权阵 $\boldsymbol{\Omega}$、测量阵 $\tilde{\mathbf{D}}$ 与投影 $\boldsymbol{\Pi}$ 扩充以纳入地标边（*连接拉普拉斯 $\mathbf{L}(\tilde{G}^\rho)$ 不变*，因路标无旋转），最优旋转照解、再由 [式 (15.44)](#eq-nlopt-sesync-tstar) 的扩充版一并恢复 $\mathbf{t}^*,\mathbf{m}^*$。当路标数 $\gg$ 位姿数时，瓶颈在构造数据矩阵 $\tilde{\mathbf{Q}}$；此处用*Schur 补技巧*（正是 [式 (12.27)](12_批量非线性最小二乘与因子图优化.md#eq-schur) 边缘化路标那一步）可使其复杂度*随路标数线性*。有趣的是，*增加*路标数与位姿-路标连通度反而*改善*松弛的精确性（容许更大噪声仍精确）——呼应上文 insight“图连得越好越易精确”。

**测距辅助 SLAM：引入单位向量凑成 QCQP。** [carlone2026handbook, 2026] 纯距离测量 $\tilde{r}_{ij}$（如 UWB）给出 $(\|\mathbf{t}_j-\mathbf{t}_i\|-\tilde{r}_{ij})^2$ 项，含*未平方*的范数、*非*二次，Shor 松弛不直接适用。一个巧法：引入辅助*单位向量* $\mathbf{b}_{ij}$（$\|\mathbf{b}_{ij}\|=1$），把该项重写成 $\gamma_{ij}\|\mathbf{t}_j-\mathbf{t}_i-\tilde{r}_{ij}\mathbf{b}_{ij}\|^2$——既推断出 $i,j$ 间方位 $\mathbf{b}_{ij}$、又使该项*二次*（单位范数约束也二次），于是整体复成 QCQP，再 Shor 松弛 $+$ Riemannian Staircase 求解（即 CORA 算法）。但测距 SLAM 的松弛*不再*对有界噪声一概精确：多机仅靠机间*测距*（无相对位姿）通常不精确；图连通度再次是松弛精确与否的关键。

**各向异性噪声与外点：超出 QCQP，需矩松弛。** [carlone2026handbook, 2026; Yang et al., 2021] 真实传感器噪声常*各向异性*（如双目沿视线方向更不确定，地标项变 $\|\mathbf{R}_i^\top(\mathbf{m}_k-\mathbf{t}_i)-\tilde{\mathbf{m}}_{ik}\|_{\mathbf{W}_{ik}}^2$ 含非标量 $\mathbf{W}_{ik}$）；而 [第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 的外点要用鲁棒核。这两类问题严格说*不再是* QCQP——各向异性使地标项变成*四次*多项式（$\mathbf{W}_{ik}$ 各向同性时才退回 [式 (15.49)](#eq-nlopt-landmark-mle) 的二次）；外点把地标项换成鲁棒核 $\rho$、再经 B-R 对偶（[定理 12.4](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-br)）引入权 $w_{ik}\in[0,1]$ 后写成

<a id="eq-nlopt-outlier-br"></a>

$$
\min_{\substack{\mathbf{R}_i\in\mathrm{SO}(d),\ \mathbf{t}_i\\ w_{ik}\in[0,1]}}
  \!\!\sum_{(i,j)\in\overrightarrow{\mathcal{E}}_o}\!\!\big(\kappa_{ij}\|\cdots\|_F^2+\tau_{ij}\|\cdots\|_2^2\big)
  +\!\!\sum_{(i,k)\in\overrightarrow{\mathcal{E}}_m}\!\!\Big(w_{ik}\mu_{ik}\|\mathbf{m}_k-\mathbf{t}_i-\mathbf{R}_i\tilde{\mathbf{m}}_{ik}\|_2^2+(1-w_{ik})\beta^2\Big), \tag{15.50}
$$

目标含*三次*项（$w_{ik}$ 乘二次项）、约束仍至多二次——但都属*多项式优化问题*（POP，目标与约束皆多项式）。Shor 松弛有个推广叫*矩松弛*（moment / Lasserre 松弛）专治 POP，思想用一个小例最易看清。

<a id="der-nlopt-moment"></a>

> [!NOTE]
> **推导 15.4.3：矩松弛 worked 例：从单项式向量到矩矩阵**
>
> 设 $\mathbf{x}=[x_1;x_2]$，目标 $p(\mathbf{x})$ 与约束 $h_i(\mathbf{x})=0$ 都是次数 $\le4$ 的多项式。取阶 $r{=}2$，列出次数 $\le r$ 的*单项式向量*
>
>
> <a id="eq-nlopt-moment-vec"></a>
>
> $$
> [\mathbf{x}]_2=[\,1,\ x_1,\ x_2,\ x_1^2,\ x_1x_2,\ x_2^2\,]^\top\in\mathbb{R}^6, \tag{15.51}
> $$
>
>
> 作其外积得 $6\times6$ 对称*矩矩阵*
>
>
> <a id="eq-nlopt-moment-matrix"></a>
>
> $$
> \mathbf{X}_4\triangleq[\mathbf{x}]_2[\mathbf{x}]_2^\top=
>   \begin{bmatrix}
>   1 & x_1 & x_2 & x_1^2 & x_1x_2 & x_2^2\\
>   x_1 & x_1^2 & x_1x_2 & x_1^3 & x_1^2x_2 & x_1x_2^2\\
>   x_2 & x_1x_2 & x_2^2 & x_1^2x_2 & x_1x_2^2 & x_2^3\\
>   x_1^2 & x_1^3 & x_1^2x_2 & x_1^4 & x_1^3x_2 & x_1^2x_2^2\\
>   x_1x_2 & x_1^2x_2 & x_1x_2^2 & x_1^3x_2 & x_1^2x_2^2 & x_1x_2^3\\
>   x_2^2 & x_1x_2^2 & x_2^3 & x_1^2x_2^2 & x_1x_2^3 & x_2^4
>   \end{bmatrix}. \tag{15.52}
> $$
>
>
> **关键观察**：任意次数 $\le4$ 的多项式都是 $\mathbf{X}_4$ 各元的*线性组合*（如 $x_1^2x_2^2$ 在矩阵里现成）。于是原 POP 可改写成对矩阵变量 $\mathbf{X}$ *线性*的问题 $\min_{\mathbf{X}}\operatorname{tr}(\mathbf{C}\mathbf{X})$ s.t. $\operatorname{tr}(\mathbf{H}_i\mathbf{X})=0$、$\mathbf{X}=[\mathbf{x}]_2[\mathbf{x}]_2^\top$。仿 Shor，把 $\mathbf{X}=[\mathbf{x}]_2[\mathbf{x}]_2^\top$ 换成 $\mathbf{X}\succeq0$、$\operatorname{rank}(\mathbf{X})=1$，再丢秩约束即得 SDP。矩松弛还系统地加*冗余约束*提质：(i) 矩矩阵*重复元相等*（如 $x_1x_2$ 在 [式 (15.52)](#eq-nlopt-moment-matrix) 的 $(1,5)$ 与 $(2,3)$ 两个独立位置各出现一次，连同对称位置共 $4$ 处，须强制相等；$x_1^2x_2^2$ 也出现在 $(4,6)$ 与 $(5,5)$ 两处）；(ii) $h_i(\mathbf{x})=0\Rightarrow x_1h_i(\mathbf{x})=0,\ x_2h_i(\mathbf{x})=0$（用单项式乘约束）。这些约束对原问题*无关紧要*，却显著收紧松弛。

把阶 $r$ 一路调大即得一个*松弛层级*（越大越紧、SDP 也越大），温和条件下有限阶必精确（SLAM 的各向异性/外点问题常在*低阶*即精确，且用*稀疏*单项式基可缩小 SDP）。**代价**：矩松弛的大量冗余约束使 SDP *退化*（degenerate），令 Riemannian Staircase *失效*（约束规范条件不成立、对偶解不唯一），需专用且较慢的求解器——这是可证最优在鲁棒/各向异性问题上仍待突破处。点云配准的 TEASER [Yang et al., 2021]（截断最小二乘 $+$ 半定松弛 $+$ 事后证书）是这条线在前端配准的代表（[《SLAM与感知》第 34 章](../SLAM与感知/05_视觉里程计.md)）。

**前沿：可证最优尚未攻克的三道坎。** [carlone2026handbook, 2026] 诚实地说，这条线远未圆满，至少三个开放问题悬而未决：(1) **有些 SLAM 还进不了这套机器**——视觉 SLAM 的透视投影在目标里是*有理函数*而非多项式（可引辅助变量改写成 POP，但每个像素观测加一个变量*不实际*）；IMU 测量的建模也*不利于*构造证书。(2) **除少数能用 Riemannian Staircase 的问题外，SDP 仍难解**——通用内点法在前端低维问题上又快又好，但搬到大规模后端*慢到不可用*；专用求解器虽更可扩展，仍*显著慢于*局部求解器。近期工作转向更快的 SDP 求解器、*稀疏化单项式基*缩小矩松弛、或*削减冗余约束*使 SDP 非退化。(3) **何时松弛精确尚无统一理论**——当下都是*逐实例*事后出证书，缺乏"给定噪声/外点比例下松弛是否精确"的先验刻画，仅个别特定问题有精确性条件。这三点连同上文 max-mixture/多假设（list-decodable regression）一起，是可证最优 SLAM 的活跃前沿。

> [!WARNING]
> **练习**
>
> 1.  （推导）由 [式 (15.37)](#eq-nlopt-qcqp) 经 $\mathbf{x}^\top\mathbf{M}\mathbf{x}=\operatorname{tr}(\mathbf{M}\mathbf{x}\mathbf{x}^\top)$ 推出提升形 [式 (15.38)](#eq-nlopt-qcqp-lifted)，说明“非凸只剩秩-1 约束”。
>
> 2.  （概念）解释 $d^*\le p^*$ 为何成立，以及“SDP 解秩 1 $\Rightarrow$ 原 QCQP 全局最优”。由此说明最优性证书 [式 (15.48)](#eq-nlopt-sesync-cert) 的含义。
>
> 3.  （概念）SE-Sync 三步里，“解析消去平移得只含旋转的 QCQP [式 (15.42)](#eq-nlopt-pgo-rot)”用到了哪个图矩阵？它与 [第 12.7 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-sparse) 的 Schur 消元有何相似？
>
> 4.  （概念）Riemannian Staircase 为何能复用 [第 12 章](12_批量非线性最小二乘与因子图优化.md)（[第 12.10 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-manifold)）的流形优化？[定理 15.3](#thm-nlopt-staircase) 的“行秩亏二阶临界点”起什么作用？
>
> 5.  （概念）为什么测距项 $(\|\mathbf{t}_j-\mathbf{t}_i\|-\tilde r_{ij})^2$ 不是二次、而引入单位向量 $\mathbf{b}_{ij}$ 后就是 QCQP？各向异性/外点为何要用矩松弛而非 Shor？

<a id="sec-advopt-appendix"></a>
## 附录：本章推导补遗

<a id="der-nlopt-gvi-deriv"></a>

> [!NOTE]
> **推导 15.4.3：（选读）GVI 损失导数与下降式（[式 (15.4)](#eq-gvi-derivs)、[式 (15.8)](#eq-gvi-descent)）**
>
> *对 $\boldsymbol{\mu}$ 的导数（[式 (15.4a)](#eq-gvi-dmu)）*。损失 $V(q)=\mathbb{E}_q[\phi]+\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$ 的熵项不含 $\boldsymbol{\mu}$，故 $\partial V/\partial\boldsymbol{\mu}^\top=\partial\mathbb{E}_q[\phi]/\partial\boldsymbol{\mu}^\top$。把期望写成积分 $\mathbb{E}_q[\phi]=\int\phi(\mathbf{x})\,\mathcal{N}(\mathbf{x};\boldsymbol{\mu},\boldsymbol{\Sigma})\,\mathrm{d}\mathbf{x}$，对 $\boldsymbol{\mu}$ 求导只作用在高斯上。用 $\partial\mathcal{N}/\partial\boldsymbol{\mu}=\boldsymbol{\Sigma}^{-1}(\mathbf{x}-\boldsymbol{\mu})\mathcal{N}$（对高斯指数求导）得 $\partial\mathbb{E}_q[\phi]/\partial\boldsymbol{\mu}^\top=\boldsymbol{\Sigma}^{-1}\mathbb{E}_q[(\mathbf{x}-\boldsymbol{\mu})\phi]$，即 [式 (15.4a)](#eq-gvi-dmu)。再求一次（用 $\partial[(\mathbf{x}-\boldsymbol{\mu})\mathcal{N}]/\partial\boldsymbol{\mu}=[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top\boldsymbol{\Sigma}^{-1}-\mathbf{I}]\mathcal{N}$）得 [式 (15.4b)](#eq-gvi-d2mu)。 *对 $\boldsymbol{\Sigma}^{-1}$ 的导数（[式 (15.4c)](#eq-gvi-dSinv)）*。熵项 $\tfrac12\ln\det\boldsymbol{\Sigma}^{-1}$ 对 $\boldsymbol{\Sigma}^{-1}$ 求导给 $\tfrac12\boldsymbol{\Sigma}$（用 $\partial\ln\det\mathbf{X}/\partial\mathbf{X}=\mathbf{X}^{-\top}$，[《前言与记号约定》A](../前言与记号约定/04_矩阵求导附录.md)）。期望项用 $\partial\mathcal{N}/\partial\boldsymbol{\Sigma}^{-1}=\tfrac12[\boldsymbol{\Sigma}-(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top]\mathcal{N}$ 得 $-\tfrac12\mathbb{E}_q[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top\phi]+\tfrac12\boldsymbol{\Sigma}\mathbb{E}_q[\phi]$，合并即 [式 (15.4c)](#eq-gvi-dSinv)。（此处按忽略 $\boldsymbol{\Sigma}^{-1}$ 对称性的“朴素”导数算；对称矩阵求导的修正 $\mathbf{A}\mapsto\mathbf{A}+\mathbf{A}^\top-\mathbf{A}\circ\mathbf{I}$ 不改“令导数为零”的零点，故求极值时可直接用朴素式，见 [《前言与记号约定》A](../前言与记号约定/04_矩阵求导附录.md)。） *Hessian–梯度关系（[式 (15.5)](#eq-gvi-hessgrad)）*。比较 [式 (15.4b)](#eq-gvi-d2mu) 与 [式 (15.4c)](#eq-gvi-dSinv)：后者含的 $\mathbb{E}_q[(\mathbf{x}-\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})^\top\phi]$ 可由前者解出，代入即得 $\partial^2 V/\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}=\boldsymbol{\Sigma}^{-1}-2\boldsymbol{\Sigma}^{-1}(\partial V/\partial\boldsymbol{\Sigma}^{-1})\boldsymbol{\Sigma}^{-1}$。 *下降式（[式 (15.8)](#eq-gvi-descent)）*。把 $V$ 对 $(\delta\boldsymbol{\mu},\delta\boldsymbol{\Sigma}^{-1})$ 展成“$\delta\boldsymbol{\mu}$ 二阶 $+$ $\delta\boldsymbol{\Sigma}^{-1}$ 一阶”：
>
>
> $$
> V(q^{(i+1)})\approx V(q^{(i)})+\Big(\tfrac{\partial V}{\partial\boldsymbol{\mu}^\top}\Big)^\top\delta\boldsymbol{\mu}+\tfrac12\delta\boldsymbol{\mu}^\top\Big(\tfrac{\partial^2 V}{\partial\boldsymbol{\mu}^\top\partial\boldsymbol{\mu}}\Big)\delta\boldsymbol{\mu}+\operatorname{tr}\!\Big(\tfrac{\partial V}{\partial\boldsymbol{\Sigma}^{-1}}\delta\boldsymbol{\Sigma}^{-1}\Big).
> $$
>
>
> 均值更新 [式 (15.7)](#eq-gvi-mean-update) 给 $(\partial V/\partial\boldsymbol{\mu}^\top)=-(\boldsymbol{\Sigma}^{-1})^{(i+1)}\delta\boldsymbol{\mu}$，代入前三项得 $-\tfrac12\delta\boldsymbol{\mu}^\top(\boldsymbol{\Sigma}^{-1})^{(i+1)}\delta\boldsymbol{\mu}$。协方差更新取 $\delta\boldsymbol{\Sigma}^{-1}=-2\boldsymbol{\Sigma}^{(i)}{}^{-1}(\partial V/\partial\boldsymbol{\Sigma}^{-1})\boldsymbol{\Sigma}^{(i)}{}^{-1}$（[式 (15.10)](#eq-gvi-ngd-components)），代入末项得 $-\tfrac12\operatorname{tr}(\boldsymbol{\Sigma}^{(i)}\delta\boldsymbol{\Sigma}^{-1}\boldsymbol{\Sigma}^{(i)}\delta\boldsymbol{\Sigma}^{-1})$，合并即 [式 (15.8)](#eq-gvi-descent)。0887END

## 本章小结

本章把 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的非线性最小二乘引擎*再抬高一层*，落到三个前沿主题，并在开篇收口了全卷最深一层本质收敛。

- **三路径会师**（[第 15.1 节](#sec-advopt-convergence)）：变分推断、统计线性回归、高斯牛顿三条血统迥异的路径，共用"迭代改进线性化点直到收敛"这一套机制，区别在线性化点撒在哪个分布（点/先验/后验）以及各自的目标是什么；线性高斯下三者退回同一个精确解，非线性下不动点一般不重合——GVI 抓反向 KL 最优的高斯（不等于后验均值）、SLR 抓矩匹配、高斯牛顿抓众数。各等价散见 [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md)、[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 与本章 [第 15.2 节](#sec-nlopt-gvi)，代数支点是 Stein 引理（[式 (1.32)](01_状态估计作为概率推断.md#eq-stein)），更深处是"一切都是同一步条件化，三者又都用高斯去近似它"（[第 1 章](01_状态估计作为概率推断.md)）。

- **GVI/ESGVI**（[第 15.2 节](#sec-nlopt-gvi)）：以负 ELBO 为目标联合优均值与协方差，MAP$+$Laplace 是其"只用均值算期望"的退化；靠似然因式分解得精确稀疏逆协方差、复用 BA 的稀疏后端，把点估计升级成分布估计，并统一容纳 EM 系统辨识与噪声自适应。

- **可微优化**（[第 15.3 节](#sec-nlopt-diffopt)）：把学习前端 $+$ 几何后端写成双层优化，用展开/隐式微分求间接梯度、海森-向量积避免求海森逆——让梯度穿过 BA，构成端到端可微光束法平差与学习型里程计的反传机理。

- **可证最优**（[第 15.4 节](#sec-nlopt-certifiable)）：Shor 半定松弛把非凸 QCQP 松成凸 SDP，松弛精确时给全局最优 $+$ 事后证书；SE-Sync 是其在位姿图上的完整落地，并可扩展到地标/测距/各向异性/外点（后两者需矩松弛，仍是活跃前沿）。

[^1]: 两种取法的几何后果不同：$\mathrm{KL}(q\Vert p)$ 是*零强迫*（zero-forcing/mode-seeking）——$q$ 倾向贴住后验的一个主峰、可能低估展宽（多峰时只抓一个峰）；$\mathrm{KL}(p\Vert q)$ 是*矩匹配*（mass-covering）——倾向覆盖整个支撑、可能跨峰摊平。Bishop [Bishop, 2006] 对此有详细讨论。机器人后验通常单峰，故 $\mathrm{KL}(q\Vert p)$ 的代价（轻微低估方差）可接受，而它带来的可计算性是决定性的。$\mathrm{KL}(q\Vert p)$ 的选择还自然引出对系统*参数*的估计（[第 15.2.6 节](#sec-nlopt-gvi-param)）。

[^2]: 这把 [第 12.11 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-robust) 的“鲁棒核 $=$ 协方差逆 Wishart 先验 MAP”推向更一般的“在变分框架内联合估计状态与噪声模型”：鲁棒化、协方差自适应、系统辨识，在 GVI 里是同一套框架的不同用法。
