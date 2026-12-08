<a id="ch-ieks-bridge"></a>
# 第 11 章　递归平滑与批量优化的会师：非线性 RTS 与 IEKS $\equiv$ 批量 MAP

> 所属卷：[《状态估计》](README.md) · 批量优化与变分

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。若已能流畅作答，可只速读本章的对照表与小结；若卡住，正是本章要为你解决的。答错某题，可按括号指引回看对应处。
>
> 1.  **线性 RTS 与批量 MAP**：线性高斯下，前向–后向 RTS 平滑器与“把整条轨迹拼成大向量求批量 MAP”，得到的是同一个解还是两个近似？（[第 11.2 节](#sec-rts-family)）
>
> 2.  **IEKF 收敛到哪**：IEKF 迭代收敛后，落在哪个目标的驻点上——单个时间步的后验众数，还是整条轨迹的联合后验众数？（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）
>
> 3.  **ERTSS 的线性化点**：扩展 RTS 平滑器（ERTSS）把动力学 $\mathbf{f}$ 在*哪一点*线性化？这个点用到了未来的观测吗？它还能更好吗？（[第 11.2 节](#sec-rts-family)）
>
> 4.  **两套语言，几个算法**：机器人后端里“卡尔曼滤波/平滑”和“因子图/BA 优化”常被当成两条互斥的技术路线。在*非线性平滑*这件事上，它们求的是同一个最优化问题，还是两个不同的问题？（本章 [第 11.4 节](#sec-ieks-batch-bridge)）
>
> 5.  **谱系的另一端**：[式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的谱系 $\text{EKF}\subset\text{IEKF}\subset\text{SWF/MHE}\subset\text{BA}$ 里，最右端“全轨迹 BA”如果用*递归*语言写出来，会长成什么算法？（本章 [第 11.5 节](#sec-three-traditions)）
>
> *答案线索*：(1) 同一个解（[定理 11.1](#thm-rts-views) 视角 3，块三对角 Cholesky 的前向消元 $=$ KF、后向回代 $=$ RTS）；(2) 单步众数——IEKF 只在更新步做局部高斯牛顿（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)），不到整条轨迹的联合 MAP；(3) 在*滤波*均值 $\mathbf{m}_k$ 处，只用到了 $\le k$ 的观测，还能更好——用条件于*全部*观测的平滑均值重新线性化就更准；(4) 同一个问题——本章证明它们是同一 MAP 的两条独立推导路径；(5) 迭代扩展 RTS 平滑器（IEKS），本章的主角。

## 本章目标

学完本章，你应当能够：

1.  **写出**非线性 RTS 平滑器族（EKS/UKS/CKS），说清它们与“一个高斯过非线性”的三种近似一一对应，只差“怎么算滤波–预测交叉协方差”；

2.  **掌握** RTS 的三种等价视角，尤其把线性高斯平滑还原为“块三对角信息阵的稀疏 Cholesky：前向消元 $=$ KF、后向回代 $=$ RTS”这一视角；

3.  **推导**迭代扩展 RTS 平滑器（IEKS）：写出整条轨迹的负对数联合后验代价，说清它是高斯牛顿可处理的形式，并把 IEKS 的每一次迭代读成“在当前平滑轨迹处同时重新线性化*全部*动力学与观测模型、再跑一遍仿射 RTS”；

4.  **说清** IEKS 与 IEKF 的本质差别——IEKF 只在单个更新步做局部高斯牛顿、其代价只覆盖*单步*；IEKS 对*整条轨迹*做高斯牛顿、在 Bell 条件下收敛到批量 MAP 代价的（局部）驻点，其代价覆盖整条轨迹；

5.  **把** IEKS 的代价与因子图/光束法平差（Bundle Adjustment, BA）的代价*逐项对上*，从而理解“递归贝叶斯滤波/平滑”与“批量非线性最小二乘/因子图”是同一个 MAP 的*两条独立推导路径*，并在 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的谱系上把“滤波极限”坐实为“批量”；

6.  **区分**三大传统（批量高斯牛顿、递归迭代 RTS、增量 Bayes 树）对“非线性平滑到底是什么”的三个答案，并说清它们如何会师于同一条轨迹 MAP。

### 本章知识导航

本章是一处*焊点*：几乎不引入新数学，而是把两条各自独立发展、看似分属两个学科的技术血脉，在一个交汇点上焊为一体、收敛为同一个算法。主线是——**把非线性 RTS 平滑器*迭代*到收敛，得到 IEKS；IEKS 的每一步恰是对整条轨迹做一次高斯牛顿；而它最小化的代价，与因子图/BA 逐项相同**。于是“卡尔曼滤波/平滑”与“因子图优化”这两套语言，在非线性平滑上收敛为同一件事。

![示意图](assets/fig_ieks_weld_point.svg)

**推荐路径**：[第 11.2 节](#sec-rts-family) 是前身，把非线性 RTS 与“平滑 $=$ 消元 $+$ 回代”讲清（承 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 的线性 RTS）；[第 11.3 节](#sec-ieks) 是核心新内容，从 ERTSS 迭代长出 IEKS，给出它 $=$ 整轨迹高斯牛顿的证明提要；[第 11.4 节](#sec-ieks-batch-bridge) 是焊点本体，把 IEKS 与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的因子图代价逐项对上；[第 11.5 节](#sec-three-traditions) 收束为三大传统的会师，并桥向 [第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md)。

### 前置知识桥接

本章不重推任何已建机器，只做等价陈述与桥接。

本章要接的是 [第 8 章](08_集合表示：EnKF族与四路线选型.md) 末尾留下的那个出口：非线性部 四条路线比完之后，那里的结论是“滤波与批量优化各有适用面”，并把“两者到底是不是同一件事”留了下来。这个问题就在本章回答。

**读者此刻已经具备的**：[第 3 章](03_卡尔曼滤波与RTS平滑.md) 的贝叶斯滤波与线性 RTS（[式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov)）、KF $\equiv$ 批量 MAP 的结构等价（[定理 3.3](03_卡尔曼滤波与RTS平滑.md#thm-kf-map)）；[第 8 章](08_集合表示：EnKF族与四路线选型.md) 的四路线选型与 [第 8.8 节](08_集合表示：EnKF族与四路线选型.md#sec-filter-vs-opt) 的“滤波 vs 优化”对照；[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的 IEKF $=$ 对单步 MAP 做高斯牛顿（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）与滤波$\to$优化谱系 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge)；[第 2 章](02_批量最小二乘、递归与因子图.md) 的因子图（[第 2.3 节](02_批量最小二乘、递归与因子图.md#sec-est-fg)，[定义 2.1](02_批量最小二乘、递归与因子图.md#def-factor-graph)）与变量消元 $=$ 稀疏分解（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）。

**本章要借用、而正式讲解在下一章的**：批量优化那一侧的“MAP $=$ 加权最小二乘”（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map)，[式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls)）与高斯牛顿增量方程（[定理 12.2](12_批量非线性最小二乘与因子图优化.md#thm-gn)）。这是有意为之：本章要焊的正是“递归平滑”与“批量优化”两条血脉，缺了任一侧就无从焊起，而把批量那侧完整讲一遍又会喧宾夺主。所以此处只借用它的*结论*——整条轨迹的负对数后验是一个加权最小二乘代价，高斯牛顿在当前点把残差线性化、解一次正规方程 $(\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J})\delta=-\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{e}$ 得增量。读懂本章只需要这一句话；这个代价从何而来、正规方程怎么解、稀疏性怎么利用，全部在*紧邻的*[第 12 章](12_批量非线性最小二乘与因子图优化.md) 正式展开，本章不留白账。

记号沿用全卷统一约定：状态 $\mathbf{x}_k$、观测 $\mathbf{z}_k$、非线性运动 $\mathbf{f}$ 与观测 $\mathbf{h}$、其雅可比 $\mathbf{F},\mathbf{H}$、过程/观测噪声 $\boldsymbol{\Sigma}_{\mathbf{w}},\boldsymbol{\Sigma}_{\mathbf{v}}$、先验 $\check{(\cdot)}$ 与后验 $\hat{(\cdot)}$、平滑均值 $\mathbf{m}_k^{\mathrm{s}}$。

<a id="sec-ieks-motivation"></a>
## 两条独立发展的技术路线，一个交汇点
到本部为止，我们已经从*两个互不相同的第一性原理*出发，各自把状态估计做到了非线性。

**第一条血脉是递归贝叶斯**（[第 3 章](03_卡尔曼滤波与RTS平滑.md) 及其后的非线性部与流形部）。它的出发点是一条置信度的*递归传播*：用运动模型把先验前推成预测，再乘观测似然完成校正；要用上未来的数据，就在前向滤波之外再加一趟后向修正，得到 RTS 平滑器。这条血脉的语言是“预测–更新–后向修正”，它的自然栖息地是在线滤波、惯导融合、LIO/VIO 的滤波式后端。

**第二条血脉是批量优化**（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）。它的出发点是把*整条轨迹*的联合后验一次性写下来，取负对数得到一个加权最小二乘代价（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map)），再用高斯牛顿/LM 在因子图上迭代求解。这条血脉的语言是“残差–雅可比–正规方程–稀疏 Cholesky”，它的自然栖息地是离线建图、光束法平差（BA）、位姿图优化、GTSAM/Ceres 式的因子图后端。

这两条血脉发展于不同的社区、写在不同的教科书里，用不同的记号、讲不同的故事，以至于工程实践中“上滤波”还是“上因子图”常被当作*两条互斥的技术路线*来抉择。本章要说清的，是一件对读者认知冲击最大的事：**在非线性平滑这件事上，这两条血脉不是两个竞争的方法，而是同一个算法的两条独立推导路径。**

线索其实已经埋下。线性高斯时，[定理 3.3](03_卡尔曼滤波与RTS平滑.md#thm-kf-map) 已把“批量 MAP”与“卡尔曼滤波”缝在一起——KF 不过是批量 MAP 的因果递归。本章把这条缝合线*推广到非线性、并延伸到整条轨迹*：把非线性 RTS 平滑器*迭代*到收敛，得到迭代扩展 RTS 平滑器（IEKS）；而 IEKS 的每一次迭代，恰是对整条轨迹做一次高斯牛顿——它最小化的，正是 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 那个因子图代价。于是两条血脉在此交汇。

交汇之前，先把第一条血脉走到非线性平滑的尽头：非线性 RTS 平滑器族，以及它最要紧的那个“三视角”——因为其中的批量视角，正是焊点的种子。这就是下一节（作为 IEKS 的前身）要交代的。

<a id="sec-rts-family"></a>
## 平滑器族的统一：非线性 RTS（EKS/UKS/CKS）与三视角
[第 3.3 节](03_卡尔曼滤波与RTS平滑.md#sec-kf) 已给*线性*RTS 平滑器（前向 KF $+$ 后向修正，[式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov)），并指出它精确求解原批量问题、$O(K)$。本节补两件事：(i) 把 RTS 推广到*非线性*（EKS/UKS/CKS），它们与 [第 5.3 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-nonlin-pdf)、[第 6.2 节](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#sec-sigma-family) 的“过非线性三法”一一对应；(ii) 给出 RTS 的**三种等价视角**与一个*可复算的 1D 数值示例*，把“平滑利用未来信息”从公式落成数字。其中视角 3（批量）是本章焊点的种子，务必掌握。

**滤波只用过去，离线时未来数据本可让过去更准。** [第 3.1 节](03_卡尔曼滤波与RTS平滑.md#sec-eskf-why) 已分清滤波（因果、只用 $\le k$）与平滑（非因果、可用未来）。**反面**：若有一条含*异常观测*的序列，滤波在该时刻只能被异常值带偏、无从挽回；但事后看，其*后续*观测往往“证明”了系统并未真的偏离——平滑器正是把这份未来信息向后传回，修正过去的估计。线性时这由 [式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts) 精确完成；非线性时则需把后向递推里的“矩与交叉协方差”改用近似算法。

**非线性 RTS：换的只是“怎么算交叉协方差”。** Särkkä [S, 2023] 把非线性平滑统一为*高斯 RTS 家族*：后向递推的核心是*滤波–预测交叉协方差* $\mathbf{D}_{k}=\mathrm{Cov}(\mathbf{x}_k,\mathbf{x}_{k+1}\mid\mathbf{z}_{0:k})$ 与预测协方差 $\check{\mathbf{P}}_{k+1}$，平滑增益 $\mathbf{G}_k=\mathbf{D}_k\check{\mathbf{P}}_{k+1}^{-1}$，再套 [式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov) 形式的修正。*怎么近似 $\mathbf{D}_k,\check{\mathbf{P}}_{k+1}$* 决定了得到哪种平滑器——与 [第 5.3 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-nonlin-pdf) 的“过非线性三法”严格对应：

<a id="tab-nonlinear-rts"></a>

*表 11.1：非线性 RTS 平滑器家族（后向递推套 [式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov)，仅近似 $\mathbf{D}_k,\check{\mathbf{P}}_{k+1}$ 的方法不同）*

| 平滑器 | 近似方式 | 对应滤波器 | 雅可比 | 权重正定 |
|:---|:---|:---|:---|:---|
| EKS | 一阶泰勒 $\mathbf{F}=\partial\mathbf{f}/\partial\mathbf{x}$ | EKF（[命题 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ekf)） | 需 | — |
| UKS / URTSS | 无迹变换，$2n+1$ 点 | UKF（[算法 6.1](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#algo-ukf-predict)） | 免 | $n\le3$ 常正 |
| CKS | 三阶球面径向容积，$2n$ 点 | CKF（[命题 6.2](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#prop-ckf-ukf)） | 免 | **始终正** |

EKS 在后向 [式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts) 中用 $\mathbf{F}=\partial\mathbf{f}/\partial\mathbf{x}|_{\hat{\mathbf{x}}_{k,f}}$ 替线性 $\mathbf{A}_k$；UKS [S, 2008] 与 CKS [Arasaratnam et al., 2011] 则用各自 sigma/容积点重组 $\mathbf{D}_k,\check{\mathbf{P}}_{k+1}$（CKS 因 [式 (6.11)](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#eq-ckf-points) 权重全正而数值最稳）。*迭代 EKS*（对整条 RTS 再做 GN）等价于整条轨迹 MAP 的高斯牛顿，是 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 的 Bell 推广在平滑上的自然延伸 [Bell, 1994]——这正是 [第 11.3 节](#sec-ieks) 的主角。流形版 RTS（IRTS/ERTS）把 [式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts) 的减/加换成 $\boxminus/\boxplus$、增量经 $\boxplus$ 注入；在群仿射系统下，不变 RTS 的雅可比与状态估计无关，其一致性优势与 InEKF（[论文 9.1](09_误差状态卡尔曼滤波.md#paper-inekf)）同源 [van der Laan et al., 2020]（van der Laan, Cohen, Arsenault, Forbes,《The Invariant Rauch–Tung–Striebel Smoother》, IEEE RA-L 5(4):5067–5074, 2020）。

<a id="thm-rts-views"></a>

> [!WARNING]
> **定理 11.1：RTS 的三种等价视角**
>
> 线性高斯下，下列三者给出*相同*的平滑边缘后验 $\{\hat{\mathbf{x}}_{k\mid K},\hat{\mathbf{P}}_{k\mid K}\}$ [Barfoot, 2024; S, 2023]：
>
> 1.  **前向–后向 RTS**：前向跑 KF，再后向修正 [式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov)（单向存储、实现最省）；
>
> 2.  **双滤波器（Fraser–Potter）**：前向 KF 与一个*后向信息滤波器*，二者在每时刻融合；后向初值须用信息形式 $\boldsymbol{\Lambda}\to\boldsymbol{0}$（弥散先验，[命题 3.1](03_卡尔曼滤波与RTS平滑.md#prop-info-filter) 的“全局无知”）；
>
> 3.  **批量 MAP**：把 $\mathbf{x}_{0:K}$ 拼成大向量，其信息矩阵块三对角，做 Cholesky——**前向消元 $=$ KF、后向回代 $=$ RTS**。

> [!NOTE]
> **证明：要点**
>
> 视角 3 是 [定理 3.3](03_卡尔曼滤波与RTS平滑.md#thm-kf-map) 与 [3.5](03_卡尔曼滤波与RTS平滑.md#sec-eskf-appendix) 推导的直接推论：块三对角信息矩阵的稀疏 Cholesky，前向消元逐式即 KF（[式 (3.12)](03_卡尔曼滤波与RTS平滑.md#eq-kf-predict)、[式 (3.13)](03_卡尔曼滤波与RTS平滑.md#eq-kf-gain)、[式 (3.14)](03_卡尔曼滤波与RTS平滑.md#eq-kf-correct)），后向回代逐式即 RTS（[式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov)）。视角 1$\leftrightarrow$3 的等价已在 [3.5](03_卡尔曼滤波与RTS平滑.md#sec-eskf-appendix) 的 RTS 后向协方差推导中由矩阵求逆引理坐实。视角 2 由“后验 $=$ 前向因子 $\times$ 后向因子”（[式 (3.1)](03_卡尔曼滤波与RTS平滑.md#eq-eskf-fwd-bwd)）两因子各自递归、再相乘（信息相加）得到。0052END

> [!TIP]
> **洞见**
>
> **教学上务必掌握视角 3**：它把“滤波 vs 平滑”还原为“消元 vs 回代”，与 [第 3.1 节](03_卡尔曼滤波与RTS平滑.md#sec-eskf-why) 的“滤波 $=$ 批量 MAP 的因果递归”一脉相承，也为 [第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 的 Bayes 树（增量重排消元顺序）打地基。一句话：*KF 是从过去往未来消元、RTS 是从未来往过去回代，二者合起来恰好解完整条轨迹的那个块三对角系统*。[第 11.4 节](#sec-ieks-batch-bridge) 会把这句话从*线性*提升到*非线性*——那正是本章的焊点。

<a id="ex-rts-1d"></a>

> [!TIP]
> **例 11.1：1D 匀速模型：5 步 KF$+$RTS，看“未来信息”修正过去**
>
> 取状态 $\mathbf{x}_k=(p_k,v_k)^\top$（位置、速度），$\mathbf{A}=\big[\begin{smallmatrix}1&1\\0&1\end{smallmatrix}\big]$（$\Delta t=1$）、$\mathbf{C}=[1\ 0]$（只测位置）、$\boldsymbol{\Sigma}_{\mathbf{w}}=0.25\mathbf{I}_2$、$\boldsymbol{\Sigma}_{\mathbf{v}}=[1]$、初值 $\hat{\mathbf{x}}_{0}=(0,1)^\top$、$\hat{\mathbf{P}}_0=\mathbf{I}_2$。真实轨迹匀速 $v=1$（$p_{\text{true}}=0,1,2,3,4$），含噪观测 $\mathbf{z}=(0.2,0.8,2.5,2.7,4.3)$。前向 KF 与后向 RTS（[式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov)）的位置分量结果如下（表内数值由本节末代码框复算核对，取两位小数）：
>
> | 时刻 $k$ | 观测 $z_k$ | 滤波 $\hat{p}_{k\mid k}$ | 平滑 $\hat{p}_{k\mid K}$ | 真值 $p_{\text{true}}$ | 滤波 $P_{11}$ / 平滑 $P_{11}$ |
> |:--:|:--:|:--:|:--:|:--:|:--:|
> | 0 | 0.2 | 0.10 | 0.06 | 0 | 0.50 / 0.39 |
> | 1 | 0.8 | 0.91 | 1.05 | 1 | 0.64 / 0.33 |
> | 2 | 2.5 | 2.30 | 2.11 | 2 | 0.71 / 0.34 |
> | 3 | 2.7 | 2.92 | 3.07 | 3 | 0.70 / 0.38 |
> | 4 | 4.3 | 4.15 | 4.15 | 4 | 0.69 / 0.69 |
>
> 三个关键观察：(1) **平滑方差恒不大于滤波方差**（$P_{k\mid K}\preceq P_{k\mid k}$，因 $\check{\mathbf{P}}_{k+1\mid K}-\check{\mathbf{P}}_{k+1}\preceq\mathbf{0}$，未来数据只增信息），$k=4$ 处二者相等（最后一步无未来可用）；(2) **$k=3$ 修正显著**：偏低观测 $z_3=2.7$ 把滤波估计拉到 $\hat{p}_{3\mid3}=2.92$，平滑后被后续观测 $z_4=4.3$（暗示速度未降）向上修正到 $\hat{p}_{3\mid K}=3.07$（越过真值 $3.0$ 一点，体现“未来信息”的反向拉动）；(3) **中间时刻协方差改善最大**（$k=1,2$ 同受前后观测约束，降近 $50\%$）。这与 [定理 11.1](#thm-rts-views) 视角 3 一致：平滑 $=$ 同时考虑全部观测、解一个块三对角系统。

> [!CAUTION]
> **陷阱：陷阱：对含延迟观测的系统直接套 RTS**
>
> 某些传感器有固定延迟（如视觉管线 $50$ ms）。若把延迟观测按*接收*时戳对齐就跑 RTS，会出现“平滑后反而比滤波差、残差统计异常”。根因：RTS 假设 $\mathbf{z}_k$ 是 $\mathbf{x}_k$ 的观测；若 $\mathbf{z}_k$ 实为 $\mathbf{x}_{k-d}$ 的观测（$d$ 为延迟步），直接套用会把“未来观测信息”错误归因到当前状态。正确做法：(a) 把状态增广为 $(\mathbf{x}_k,\dots,\mathbf{x}_{k-d})$ 让延迟观测对应正确分量；(b) 用固定滞后平滑器（fixed-lag smoother）显式处理延迟窗；(c) 在因子图中把延迟观测连到正确时刻节点。

**代码：1D 匀速 KF+RTS 复算（验证 ex:rts-1d 的 P_smooth <= P_filt）**

```python
import numpy as np
# system: x=(p,v); A const-velocity, C observes position only
A = np.array([[1.0, 1.0], [0.0, 1.0]])
C = np.array([[1.0, 0.0]])
Sw = 0.25 * np.eye(2)          # process noise cov
Sv = np.array([[1.0]])         # measurement noise cov
x = np.array([0.0, 1.0]); P = np.eye(2)
z = [0.2, 0.8, 2.5, 2.7, 4.3]
xf, Pf, xp, Pp = [], [], [], []          # filter / predicted stores
for k in range(len(z)):
    if k > 0:                            # predict (k=0 starts from prior)
        x = A @ x; P = A @ P @ A.T + Sw
    xp.append(x.copy()); Pp.append(P.copy())
    S = C @ P @ C.T + Sv                 # innovation cov
    K = P @ C.T @ np.linalg.inv(S)
    x = x + K @ (np.array([z[k]]) - C @ x)
    P = (np.eye(2) - K @ C) @ P
    xf.append(x.copy()); Pf.append(P.copy())
xs = [None]*len(z); Ps = [None]*len(z)   # smoothed stores
xs[-1], Ps[-1] = xf[-1].copy(), Pf[-1].copy()
for k in range(len(z)-2, -1, -1):        # RTS backward pass
    G = Pf[k] @ A.T @ np.linalg.inv(Pp[k+1])
    xs[k] = xf[k] + G @ (xs[k+1] - xp[k+1])
    Ps[k] = Pf[k] + G @ (Ps[k+1] - Pp[k+1]) @ G.T
    assert np.all(np.linalg.eigvals(Pf[k] - Ps[k]) >= -1e-9)  # P_smooth <= P_filt
for k in range(len(z)):
    print("k=
```

> [!WARNING]
> **练习**
>
> 1.  跑上面的代码框，核对 [例 11.1](#ex-rts-1d) 表内数字；观察 $k=3$ 的位置如何被未来观测 $z_4$ 拉回真值。
>
> 2.  （概念）把 [表 11.1](#tab-nonlinear-rts) 的三种非线性平滑器与 [第 5.3 节](05_线性化路线：从EKF到迭代与流形IEKF.md#sec-nonlin-pdf)、[第 6.2 节](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#sec-sigma-family) 的“过非线性三法”一一对应，说明 CKS 为何数值最稳。答案要点：CKS 用 [式 (6.11)](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md#eq-ckf-points) 全正权重容积规则。
>
> 3.  把 [例 11.1](#ex-rts-1d) 扩为 2D（状态 $(p_x,v_x,p_y,v_y)$、$\mathbf{A}$ 块对角、$\mathbf{C}=[\mathbf{I}_2\ \mathbf{0}]$），生成含转弯的 10 步轨迹，验证逐步 $P_{k\mid K}\preceq P_{k\mid k}$，并解释为何转弯处平滑改善大于直线段。

<a id="sec-ieks"></a>
## 迭代到收敛：从 ERTSS 到 IEKS
[第 11.2 节](#sec-rts-family) 的扩展 RTS 平滑器（ERTSS）虽用上了未来数据，却仍带着 EKF 的老毛病——*只线性化一次，而且线性化点未必好*。本节顺着这个不足，把平滑器*迭代*起来，长出迭代扩展 RTS 平滑器（IEKS），并说清它为什么恰好是整条轨迹的批量 MAP。

**ERTSS 的线性化点还能更好。** 回看 ERTSS（[表 11.1](#tab-nonlinear-rts) 的 EKS 行）：它把动力学 $\mathbf{f}$ 在*滤波*均值 $\mathbf{m}_k$ 处一阶泰勒展开，把观测 $\mathbf{h}$ 在预测均值处展开，然后走一趟后向修正 [S, 2023]。问题在于：滤波均值 $\mathbf{m}_k$ 只用到了 $\le k$ 的观测；而平滑本可以给出条件于*全部*观测 $\mathbf{z}_{1:T}$ 的均值 $\mathbf{m}_k^{\mathrm{s}}$——那是一个*更靠近真值、因而线性化更准*的点。既然一趟 ERTSS 已经交出了这样一条更好的轨迹，何不**在这条平滑轨迹上、同时对*所有*时刻重新线性化，再跑一遍平滑**？重复这个动作，就是 IEKS（也叫迭代扩展 RTS 平滑器 IERTSS、迭代卡尔曼平滑器） [S, 2023; Bell, 1994]。

> [!NOTE]
> **注：IEKS 与 IEKF：同一招，作用范围不同**
>
> 两者都用“重新线性化 $+$ 高斯牛顿”这一招，但作用范围本质不同（这是本节最要紧的分辨）：
>
> - **IEKF**（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）只在*单个时间步*的*更新步*里，反复重新线性化*观测*模型 $\mathbf{h}$，对*单步*后验（[式 (5.13)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-cost)）做局部高斯牛顿——它改善的是*当前一步*的众数。
>
> - **IEKS** 在每次迭代里，沿当前平滑轨迹*同时*重新线性化*全部*时刻的*动力学与观测*模型 $\mathbf{f},\mathbf{h}$，对*整条轨迹*的联合后验做高斯牛顿——它改善的是*整条轨迹*的众数。
>
> 一句话：IEKF 是“单步 MAP 的迭代”，IEKS 是“整轨迹 MAP 的迭代”。这个差别的后果（代价覆盖单步 vs 整条轨迹）由 [定理 11.2](#thm-ieks-map) 定案。

**整条轨迹的批量 MAP。** 要把上面这个直觉做实，先把整条轨迹的联合后验写下来。由一阶马尔可夫结构（[第 3 章](03_卡尔曼滤波与RTS平滑.md) 的运动/观测模型），联合后验按因子分解 [S, 2023]：

<a id="eq-ieks-joint"></a>

$$
p(\mathbf{x}_{0:T}\mid\mathbf{z}_{1:T})\;\propto\; p(\mathbf{x}_0)\prod_{k=1}^{T} p(\mathbf{z}_k\mid\mathbf{x}_k)\,p(\mathbf{x}_k\mid\mathbf{x}_{k-1}), \tag{11.1}
$$

整条轨迹的 MAP 即 $\mathbf{x}_{0:T}^{\text{MAP}}=\arg\max_{\mathbf{x}_{0:T}}p(\mathbf{x}_{0:T}\mid\mathbf{z}_{1:T})$。与单步情形（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）一样，取负对数把“最大化乘积”变成“最小化求和”。当模型为加性高斯

$$
p(\mathbf{x}_k\mid\mathbf{x}_{k-1})=\mathcal{N}\big(\mathbf{x}_k\mid\mathbf{f}(\mathbf{x}_{k-1}),\boldsymbol{\Sigma}_{\mathbf{w},k-1}\big),\qquad
  p(\mathbf{z}_k\mid\mathbf{x}_k)=\mathcal{N}\big(\mathbf{z}_k\mid\mathbf{h}(\mathbf{x}_k),\boldsymbol{\Sigma}_{\mathbf{v},k}\big),
$$

且初始 $p(\mathbf{x}_0)=\mathcal{N}(\mathbf{x}_0\mid\mathbf{m}_0,\mathbf{P}_0)$ 时，负对数联合后验为 [S, 2023]

<a id="eq-ieks-cost"></a>

$$
\begin{aligned}
  L(\mathbf{x}_{0:T})=C
  &+\tfrac12\underbrace{\big\|\mathbf{x}_0-\mathbf{m}_0\big\|_{\mathbf{P}_0^{-1}}^2}_{\text{初始先验}}
  +\tfrac12\sum_{k=1}^{T}\underbrace{\big\|\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\big\|_{\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}}^2}_{\text{观测残差}}\\
  &+\tfrac12\sum_{k=1}^{T}\underbrace{\big\|\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})\big\|_{\boldsymbol{\Sigma}_{\mathbf{w},k-1}^{-1}}^2}_{\text{动力学残差}}
  \end{aligned} \tag{11.2}
$$

其中 $\|\mathbf{a}\|_{\boldsymbol{\Lambda}}^2\triangleq\mathbf{a}^\top\boldsymbol{\Lambda}\mathbf{a}$，$C$ 是与状态无关的常数。整条轨迹的 MAP 就是 [式 (11.2)](#eq-ieks-cost) 的极小点。**请记住这个代价的三块结构——初始先验、观测残差、动力学残差——**[第 11.4 节](#sec-ieks-batch-bridge) 会证明它与因子图/BA 的代价*逐项相同*。

**对整条轨迹做高斯牛顿。** [式 (11.2)](#eq-ieks-cost) 是若干“残差平方的马氏加权和”，正是高斯牛顿能处理的形式（与 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 里单步代价 [式 (5.13)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-cost) 同型，只是残差从单步扩成了整条轨迹）。高斯牛顿从某条初始轨迹 $\mathbf{x}_{0:T}^{(0)}$ 出发（例如用一趟非迭代 ERTSS 得到），在第 $i$ 次迭代把*所有*时刻的 $\mathbf{f},\mathbf{h}$ 在*当前轨迹* $\mathbf{x}_{0:T}^{(i-1)}$ 处一阶泰勒展开 [S, 2023]：

<a id="eq-ieks-linearize"></a>

$$
\mathbf{f}(\mathbf{x}_{k-1})\simeq \mathbf{A}_{k-1}\mathbf{x}_{k-1}+\mathbf{u}_{k-1},\qquad
  \mathbf{h}(\mathbf{x}_{k})\simeq \mathbf{H}_{k}\mathbf{x}_{k}+\mathbf{d}_{k}, \tag{11.3}
$$

其中雅可比 $\mathbf{A}_{k-1}=\mathbf{F}(\mathbf{x}_{k-1}^{(i-1)})$、$\mathbf{H}_{k}=\mathbf{H}(\mathbf{x}_{k}^{(i-1)})$，把泰勒展开的常数项单独提出记为 $\mathbf{u}_{k-1}=\mathbf{f}(\mathbf{x}_{k-1}^{(i-1)})-\mathbf{A}_{k-1}\mathbf{x}_{k-1}^{(i-1)}$、$\mathbf{d}_{k}=\mathbf{h}(\mathbf{x}_{k}^{(i-1)})-\mathbf{H}_{k}\mathbf{x}_{k}^{(i-1)}$。把 [式 (11.3)](#eq-ieks-linearize) 代回 [式 (11.2)](#eq-ieks-cost)，代价变成一个*仿射高斯*模型的负对数

<a id="eq-ieks-affine"></a>

$$
p(\mathbf{x}_k\mid\mathbf{x}_{k-1})\simeq\mathcal{N}\big(\mathbf{x}_k\mid\mathbf{A}_{k-1}\mathbf{x}_{k-1}+\mathbf{u}_{k-1},\,\boldsymbol{\Sigma}_{\mathbf{w},k-1}\big),\qquad
  p(\mathbf{z}_k\mid\mathbf{x}_k)\simeq\mathcal{N}\big(\mathbf{z}_k\mid\mathbf{H}_{k}\mathbf{x}_{k}+\mathbf{d}_{k},\,\boldsymbol{\Sigma}_{\mathbf{v},k}\big). \tag{11.4}
$$

对仿射高斯模型，均值与 MAP 重合，故这个线性化子问题的极小点可*精确*求出——而求它的最省办法，正是 [第 11.2 节](#sec-rts-family) 的线性机器：**对 [式 (11.4)](#eq-ieks-affine) 跑一遍前向仿射 KF $+$ 后向仿射 RTS**，得到的平滑均值序列 $\mathbf{m}_{0:T}^{\mathrm{s}}$ 就是该子问题的解，也就是下一个迭代点 $\mathbf{x}_{0:T}^{(i)}$。整个流程即：

<a id="algo-ieks"></a>

> [!NOTE]
> **算法 11.1：迭代扩展 RTS 平滑器 IEKS（整轨迹高斯牛顿）**
>
> 从初始轨迹 $\mathbf{x}_{0:T}^{(0)}$ 出发（可用一趟非迭代 ERTSS 得到）。对 $i=1,2,\dots,I_{\max}$：
>
> 1.  **重新线性化**：在当前轨迹 $\mathbf{x}_{0:T}^{(i-1)}$ 处，对*所有*时刻同时按 [式 (11.3)](#eq-ieks-linearize) 线性化 $\mathbf{f},\mathbf{h}$，得仿射模型 [式 (11.4)](#eq-ieks-affine)。
>
> 2.  **前向仿射滤波**：从 $\mathbf{m}_0^{(i)}=\mathbf{m}_0,\ \mathbf{P}_0^{(i)}=\mathbf{P}_0$ 起，对 $k=1,\dots,T$ 跑仿射 KF（[式 (3.12)](03_卡尔曼滤波与RTS平滑.md#eq-kf-predict)、[式 (3.13)](03_卡尔曼滤波与RTS平滑.md#eq-kf-gain)、[式 (3.14)](03_卡尔曼滤波与RTS平滑.md#eq-kf-correct) 的仿射版；预测均值加搬移项 $\mathbf{f}(\mathbf{x}_{k-1}^{(i-1)})+\mathbf{A}_{k-1}(\mathbf{m}_{k-1}^{(i)}-\mathbf{x}_{k-1}^{(i-1)})$，观测同理）。
>
> 3.  **后向仿射平滑**：从 $\mathbf{m}_T^{\mathrm{s},(i)}=\mathbf{m}_T^{(i)}$ 起，对 $k=T{-}1,\dots,0$ 跑仿射 RTS（[式 (3.18)](03_卡尔曼滤波与RTS平滑.md#eq-rts)、[式 (3.19)](03_卡尔曼滤波与RTS平滑.md#eq-rts-cov) 的仿射版），得平滑均值 $\mathbf{m}_{0:T}^{\mathrm{s},(i)}$ 与协方差 $\mathbf{P}_{0:T}^{\mathrm{s},(i)}$。
>
> 4.  **更新迭代点**：令 $\mathbf{x}_{0:T}^{(i)}=\mathbf{m}_{0:T}^{\mathrm{s},(i)}$；若增量 $\|\mathbf{x}_{0:T}^{(i)}-\mathbf{x}_{0:T}^{(i-1)}\|$ 或代价相对下降小于阈值则停。
>
> 输出 $\mathbf{m}_{0:T}^{\mathrm{s}}=\mathbf{m}_{0:T}^{\mathrm{s},(I_{\max})}$（及协方差）为整条轨迹 MAP 的高斯牛顿解。

与非迭代 ERTSS（[表 11.1](#tab-nonlinear-rts)）的唯一差别，全在第 1 步的*线性化点*：ERTSS 在*滤波*均值 $\mathbf{m}_k$ 处线性化、只走一遍；IEKS 在*平滑*轨迹 $\mathbf{x}_k^{(i-1)}$ 处线性化、迭代到收敛。*线性化点更好*是 IEKS 全部收益的来源 [S, 2023]。

<a id="thm-ieks-map"></a>

> [!WARNING]
> **定理 11.2：IEKS $=$ 对整条轨迹批量 MAP 做高斯牛顿**
>
> 在加性高斯模型 [式 (11.2)](#eq-ieks-cost) 下，[算法 11.1](#algo-ieks) 的每一次迭代*逐式等于*对批量 MAP 代价 $L(\mathbf{x}_{0:T})$ 做一步高斯牛顿。因此在*同一初值*下，IEKS 迭代 $\equiv$ 对批量 MAP 代价的高斯牛顿迭代——二者产生同一条迭代轨迹，并在 Bell 给出的良态条件下收敛到 $L$ 的同一个*驻点*（后验众数） [Bell, 1994]。此与 IEKF（[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）形成对照：IEKF 的代价只覆盖*单步*，IEKS 的代价 [式 (11.2)](#eq-ieks-cost) 覆盖*整条轨迹*——这正是此处“全轨迹”的含义（*不是*“落点独立于初值的全局最优”）。须注意 [式 (11.2)](#eq-ieks-cost) 因 $\mathbf{f},\mathbf{h}$ 非线性而一般*非凸*，高斯牛顿只保证局部收敛到驻点、初值影响收敛与所达驻点；问题良态（近强凸／好初值）时该驻点即整条轨迹的 MAP，否则须用 LM／线搜索加强（见后文关于 LM/线搜索的 note）。

> [!NOTE]
> **证明**
>
> 记本次迭代的展开点为 $\mathbf{x}^{(i-1)}_{0:T}$，并把待求的新轨迹写成 $\mathbf{x}_k=\mathbf{x}_k^{(i-1)}+\boldsymbol{\delta}_k$——下面把*高斯牛顿子问题*与*仿射平滑子问题*都化成同一个关于 $\boldsymbol{\delta}_{0:T}$ 的二次函数，等式就自明了。
>
> **第一步：写出高斯牛顿这一侧的子问题。**高斯牛顿的定义动作是把 $L$ 的每一条残差在当前点作一阶泰勒展开、再极小化所得的二次函数。[式 (11.2)](#eq-ieks-cost) 的三块残差逐条展开为
>
>
> <a id="eq-ieks-gn-prior"></a>
> <a id="eq-ieks-gn-dyn"></a>
> <a id="eq-ieks-gn-obs"></a>
>
> $$
> \begin{align*}
> \mathbf{x}_0-\mathbf{m}_0&=\big(\mathbf{x}_0^{(i-1)}-\mathbf{m}_0\big)+\boldsymbol{\delta}_0, \tag{11.5} \\
> \mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})&\simeq\underbrace{\big(\mathbf{x}_k^{(i-1)}-\mathbf{f}(\mathbf{x}_{k-1}^{(i-1)})\big)}_{\text{当前动力学失配}}+\boldsymbol{\delta}_k-\mathbf{A}_{k-1}\boldsymbol{\delta}_{k-1}, \tag{11.6} \\
> \mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)&\simeq\underbrace{\big(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k^{(i-1)})\big)}_{\text{当前观测残差}}-\mathbf{H}_k\boldsymbol{\delta}_k. \tag{11.7}
> \end{align*}
> $$
>
>
> 第一条是恒等式而非近似——先验残差本来就是 $\mathbf{x}_0$ 的仿射函数，泰勒展开不损失任何东西。把这三条按 [式 (11.2)](#eq-ieks-cost) 的权重平方求和，就是高斯牛顿在本次迭代要极小化的二次函数，记作 $Q(\boldsymbol{\delta}_{0:T})$。
>
> **第二步：把仿射平滑这一侧也化到同一变量上。**[式 (11.4)](#eq-ieks-affine) 的负对数由三项组成，把 $\mathbf{x}_k=\mathbf{x}_k^{(i-1)}+\boldsymbol{\delta}_k$ 与 [式 (11.3)](#eq-ieks-linearize) 给出的常数项定义代进去。动力学项：
>
>
> $$
> \mathbf{x}_k-\mathbf{A}_{k-1}\mathbf{x}_{k-1}-\mathbf{u}_{k-1}
>   =\mathbf{x}_k^{(i-1)}+\boldsymbol{\delta}_k-\mathbf{A}_{k-1}\big(\mathbf{x}_{k-1}^{(i-1)}+\boldsymbol{\delta}_{k-1}\big)-\mathbf{f}(\mathbf{x}_{k-1}^{(i-1)})+\mathbf{A}_{k-1}\mathbf{x}_{k-1}^{(i-1)},
> $$
>
>
> 两个 $\mathbf{A}_{k-1}\mathbf{x}_{k-1}^{(i-1)}$ 相消，余下的恰是 [式 (11.6)](#eq-ieks-gn-dyn) 的右端。观测项同理：
>
>
> $$
> \mathbf{z}_k-\mathbf{H}_k\mathbf{x}_k-\mathbf{d}_k
>   =\mathbf{z}_k-\mathbf{H}_k\big(\mathbf{x}_k^{(i-1)}+\boldsymbol{\delta}_k\big)-\mathbf{h}(\mathbf{x}_k^{(i-1)})+\mathbf{H}_k\mathbf{x}_k^{(i-1)},
> $$
>
>
> 两个 $\mathbf{H}_k\mathbf{x}_k^{(i-1)}$ 相消，余下的恰是 [式 (11.7)](#eq-ieks-gn-obs) 的右端。先验项两侧都没被线性化动过。权重也两侧相同（都是 $\mathbf{P}_0^{-1},\boldsymbol{\Sigma}_{\mathbf{w},k-1}^{-1},\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}$）。所以*仿射模型的负对数，作为 $\boldsymbol{\delta}_{0:T}$ 的函数，逐项等于 $Q$*（相差一个与 $\boldsymbol{\delta}$ 无关的常数，不影响极小点）。这一步是全证明的枢纽：[式 (11.3)](#eq-ieks-linearize) 里那两个看似只为“凑仿射形式”而引入的常数项 $\mathbf{u}_{k-1},\mathbf{d}_k$，作用正是把泰勒展开的零阶项搬进模型，使两侧的残差逐字相同。
>
> **第三步：两侧求的是同一个极小点。**仿射高斯模型的后验仍是高斯，其均值与众数重合，故 [式 (11.4)](#eq-ieks-affine) 的 MAP 就是它的平滑均值；而 [算法 11.1](#algo-ieks) 第 2–3 步的前向仿射 KF $+$ 后向仿射 RTS 求的正是这个均值（[定理 11.1](#thm-rts-views) 视角 1$\leftrightarrow$3：这两趟扫描就是块三对角正规方程的前向消元 $+$ 后向回代）。既然两侧极小化的是同一个二次函数，极小点必然相同：
>
>
> $$
> \mathbf{m}_{0:T}^{\mathrm{s},(i)}=\mathbf{x}_{0:T}^{(i-1)}+\boldsymbol{\delta}^{\mathrm{GN}}_{0:T},
> $$
>
>
> 即 [算法 11.1](#algo-ieks) 第 4 步的更新恰是一步高斯牛顿。
>
> **一处值得留意的对应**：高斯牛顿用的是*近似*海森 $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}$，丢掉了残差的二阶导数项；而仿射模型的海森也正是 $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}$——两侧丢的是同一项。这解释了为什么这里得到的是“高斯牛顿”而不是“牛顿”：把 $\mathbf{f},\mathbf{h}$ 换成仿射模型，与在优化侧丢掉残差二阶项，是同一个近似的两种说法。
>
> 至于收敛性：这是高斯牛顿在 Bell 良态条件下的标准结论 [Bell, 1994]——收敛到代价 [式 (11.2)](#eq-ieks-cost) 的一个*驻点*；此处强调“整条轨迹”是因该代价覆盖整条轨迹（不像 IEKF 只覆盖单步），而非“全局最优”。0164END

<a id="ex-ieks-gn-check"></a>

> [!TIP]
> **例 11.2：把定理算一遍：单摆上一次 IEKS 迭代 $=$ 一步批量高斯牛顿**
>
> 上面的证明说两侧解的是同一个二次子问题。这条命题可以直接算出来核对，而且只需要一次迭代——它是逐式相等，不是“迭代很多次以后差不多”。取一个非线性模型：单摆 $\mathbf{x}=(\theta,\dot\theta)^\top$，$\mathbf{f}(\mathbf{x})=(\theta+\Delta t\,\dot\theta,\ \dot\theta-\Delta t\,g\sin\theta)^\top$（$\Delta t=0.1$、$g=9.81$），只测角度的正弦 $\mathbf{h}(\mathbf{x})=\sin\theta$——运动与观测*都*非线性。取 $T=4$、$\mathbf{m}_0=(1.5,0)^\top$、$\mathbf{P}_0=\mathrm{diag}(0.5,0.5)$、$\boldsymbol{\Sigma}_{\mathbf{w}}=\mathrm{diag}(0.01,0.04)$、$\boldsymbol{\Sigma}_{\mathbf{v}}=[0.09]$、观测 $\mathbf{z}_{1:4}=(0.99,0.90,0.62,0.15)$，展开点取一条明显偏离真值的初始轨迹
>
>
> $$
> \mathbf{x}^{(0)}_{0:4}=\big[(1.4,0.1),\ (1.3,-0.3),\ (1.1,-0.6),\ (0.9,-0.8),\ (0.6,-1.0)\big].
> $$
>
>
> 两条路各算一遍：**(A)** 按 [算法 11.1](#algo-ieks) 第 1–3 步，在 $\mathbf{x}^{(0)}$ 处线性化、跑一趟前向仿射 KF 加一趟后向仿射 RTS；**(B)** 直接把 $L$ 的 $2+8+4=14$ 条白化残差与其雅可比堆成 $\mathbf{J}\in\mathbb{R}^{14\times10}$，解一次正规方程 $(\mathbf{J}^\top\mathbf{J})\boldsymbol{\delta}=-\mathbf{J}^\top\mathbf{r}$ 得 $\mathbf{x}^{(0)}+\boldsymbol{\delta}$。两者给出*同一条*轨迹（取六位小数）：
>
>
> $$
> \big[(1.066441,-0.307297),\ (1.026174,-1.239176),\ (0.888749,-2.127936),\ (0.656338,-2.915727),\ (0.345968,-3.535586)\big],
> $$
>
>
> 逐分量最大偏差 $7.1\times10^{-15}$，即双精度舍入量级。**反向对照**（确认这个判据有分辨力、不是恒真）：把 (A) 的线性化点故意挪开 $0.3$、其余一切不变，两条轨迹的最大偏差立刻变成 $2.4\times10^{-1}$——相差约 $10^{13}$ 倍。这说明相等不是来自算法的某种普遍巧合，而正是来自“两侧在*同一点*线性化”这一条件，与证明第二步所依赖的东西一致。

> [!TIP]
> **洞见**
>
> **IEKS 把 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 从“单步”推广到“整轨迹”。** [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 说 IEKF $=$ 对单步 MAP 做高斯牛顿；本定理说 IEKS $=$ 对整轨迹 MAP 做高斯牛顿。两者是同一句话在不同“窗口大小”下的版本——这正预示了 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的谱系：单步（IEKF）$\to$ 窗口（SWF/MHE）$\to$ 全轨迹（IEKS/BA），只差保留多少历史来重新线性化。[第 11.4 节](#sec-ieks-batch-bridge) 把这条谱系在“全轨迹”一端焊为一体。

**数值证据：迭代到收敛确有收益。** Särkkä [S, 2023] 在两个标准非线性基准上给出对照（RMSE，越小越好）：

<a id="tab-ieks-numerics"></a>

*表 11.2：ERTSS 与 IEKS（IERTSS）相对 EKF 的误差改善（数据取自  [S, 2023] ch13）*

| 基准问题     |        EKF        |       ERTSS       |  IEKS（IERTSS）   |
|:-------------|:-----------------:|:-----------------:|:-----------------:|
| 单摆跟踪     | $0.17$ | $0.06$ | $\mathbf{0.03}$ |
| 协同转弯模型 | $0.31$ | $0.016$ | $\mathbf{0.015}$ |

两点读法：(1) **平滑普遍胜滤波**——ERTSS 用上未来数据，误差已远低于因果的 EKF；(2) **迭代在强非线性处收益明显**——单摆（强非线性）从 ERTSS 的 $0.06$ 再降到 IEKS 的 $0.03$；协同转弯（较温和）则 ERTSS 已近饱和，迭代只从 $0.016$ 微降到 $0.015$。这与 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 旁的经验一致：先验/线性化点已准时一步足矣，强非线性或初值差时多迭代才显著改善。

> [!NOTE]
> **注：LM 与线搜索加强；以及“趋众数 vs 趋均值”的平滑版对偶**
>
> 与 IEKF 一样，纯高斯牛顿在强非线性、初值差时可能不下降；标准加强是把 IEKS 的高斯牛顿换成 Levenberg–Marquardt 或加入线搜索 [S, 2023]：LM 可实现为在每步给上一迭代 $\mathbf{x}_k^{(i-1)}$ 加一个“伪观测”（等价于给近似 Hessian 加阻尼）；线搜索则把新迭代取为 $\mathbf{x}_{0:T}^{(i)}=\mathbf{x}_{0:T}^{(i-1)}+\gamma(\mathbf{m}_{0:T}^{\mathrm{s},(i)}-\mathbf{x}_{0:T}^{(i-1)})$、$\gamma\in(0,1]$ 满足充分下降。二者与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 LM/线搜索*是同一套*——又一处印证“IEKS 就是优化”。
>
> 另有一条与 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的“IEKF$\to$众数、ISPKF$\to$均值”平行的平滑版对偶：IEKS 用*泰勒*线性化，收敛到后验*众数*（MAP）；若改用*统计线性回归*（SLR）在*平滑*分布上做后验线性化，则得迭代后验线性化平滑器（IPLS），收敛到 KL 意义下的最优高斯（趋后验*均值*） [S, 2023]。这正是 [第 6 章](06_矩匹配与统计线性化：sigma点、SLR与后验线性化.md) 把 IEKF/ISPKF 一般化为 IPLF 的思想在平滑侧的镜像——泰勒分支给 MAP、SLR 分支给均值。本章焊点走泰勒分支（IEKS $=$ MAP），因它正对因子图后端的“MAP/众数”语义。

<a id="sec-ieks-batch-bridge"></a>
## 交汇点：IEKS $\equiv$ 批量 MAP $\equiv$ 因子图优化
现在到了本章的交汇点。[第 11.3 节](#sec-ieks) 从递归贝叶斯血脉出发，把非线性平滑迭代到收敛，落在代价 [式 (11.2)](#eq-ieks-cost) 的极小点上。而 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 从批量优化血脉出发，把整条轨迹的联合后验取负对数，落在代价 [式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls) 的极小点上。本节证明：**这两个代价是同一个，两套算法在解同一个最优化问题。**

**两个代价逐项相同。** 把两式并排看。IEKS 的代价（[式 (11.2)](#eq-ieks-cost)）与因子图/BA 的代价（[定理 12.1](12_批量非线性最小二乘与因子图优化.md#thm-nlopt-map) 的 [式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls)，其简写形式 [式 (12.10)](12_批量非线性最小二乘与因子图优化.md#eq-nls)）逐项对应如下：

<a id="tab-ieks-fg-correspondence"></a>

*表 11.3：IEKS 代价（[式 (11.2)](#eq-ieks-cost)）与因子图/BA 代价（[式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls)）的逐项对应*

| IEKS 代价项（递归贝叶斯血脉） | 因子图/BA 代价项（批量优化血脉） | 因子图元件 |
|:---|:---|:---|
| $\tfrac12\Vert \mathbf{x}_0-\mathbf{m}_0\Vert _{\mathbf{P}_0^{-1}}^2$（初始先验） | 初值/先验项 | **一元先验因子**（连 $\mathbf{x}_0$） |
| $\tfrac12\sum_k\Vert \mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})\Vert _{\boldsymbol{\Sigma}_{\mathbf{w},k-1}^{-1}}^2$（动力学残差） | $\sum_k\mathbf{e}_{u,k}^\top\boldsymbol{\Sigma}_{w,k}^{-1}\mathbf{e}_{u,k}$ | **二元运动/里程计因子**（连 $\mathbf{x}_{k-1},\mathbf{x}_k$） |
| $\tfrac12\sum_k\Vert \mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\Vert _{\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}}^2$（观测残差） | $\sum_{k,j}\mathbf{e}_{z,k,j}^\top\boldsymbol{\Sigma}_{v,k,j}^{-1}\mathbf{e}_{z,k,j}$ | **观测因子**（连 $\mathbf{x}_k$，及路标 $\mathbf{y}_j$） |

其中动力学残差 $\mathbf{e}_{u,k}=\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1},\mathbf{u}_k)$（输入 $\mathbf{u}_k$ 已并入 $\mathbf{f}$）、观测残差 $\mathbf{e}_{z,k}=\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)$。两处仅有的形式差别都无关紧要：(a) 系数 $\tfrac12$ 只为求导方便、不改极小点（[式 (12.10)](12_批量非线性最小二乘与因子图优化.md#eq-nls) 已注明）；(b) [式 (11.2)](#eq-ieks-cost) 是*纯轨迹*情形（观测只连状态、无路标 $\mathbf{y}_j$，因子图是一条*链*），而 [式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls) 是加了路标与回环的*一般*因子图——前者是后者在“链结构”下的特例。除此之外，**两个代价一模一样**。

<a id="thm-ieks-batch-equiv"></a>

> [!WARNING]
> **定理 11.3：IEKS $\equiv$ 因子图批量 MAP 的高斯牛顿**
>
> 纯轨迹加性高斯模型下，IEKS（[算法 11.1](#algo-ieks)）与对因子图批量 MAP 代价（[式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls) 在无路标、链结构下的特例）做高斯牛顿，*在每一次迭代上求解同一个线性化正规方程*，因而（在同一初值下）产生同一条迭代轨迹、收敛到同一条轨迹 MAP。二者的唯一差别在*如何解每步的线性化子问题*：
>
> - **递归贝叶斯解法**（IEKS）：对仿射模型 [式 (11.4)](#eq-ieks-affine) 跑前向仿射 KF $+$ 后向仿射 RTS；
>
> - **因子图解法**（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）：对同一正规方程做稀疏 Cholesky/QR 变量消元（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）。
>
> 而由 [定理 11.1](#thm-rts-views) 视角 3，链结构下这两种解法*是同一套线性代数*：块三对角信息阵的前向消元 $=$ KF、后向回代 $=$ RTS。

> [!NOTE]
> **证明：提要**
>
> 代价相同已由 [表 11.3](#tab-ieks-fg-correspondence) 及其后的说明逐项坐实。两算法都是对同一代价做高斯牛顿：每次迭代都在当前点线性化残差、解同一个线性化正规方程 $(\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J})\,\delta=-\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{e}$（[定理 12.2](12_批量非线性最小二乘与因子图优化.md#thm-gn)）。差别只在解这个稀疏正规方程的次序：IEKS 用“时间前向消元 $+$ 后向回代”（[定理 11.1](#thm-rts-views) 视角 3），因子图后端用 COLAMD 之类的一般消元序（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）。链结构（块三对角）下，按时间序的消元恰是 KF$+$RTS 两趟扫描，故两者逐式相同。加入路标/回环后信息阵不再块三对角，一般消元序（及其增量化，[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md)）把 RTS 的后向回代推广到任意图。0231END

**本质收敛：滤波极限 $=$ 批量。** 到此，两条血脉合流为一了。“递归贝叶斯滤波/平滑”（线性高斯部与非线性部的第一性视角）与“批量非线性最小二乘/因子图”（[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的第一性视角），**不是两个方法，而是同一个 MAP 问题的两条独立推导路径**：一条从置信度的递归传播长出，一条从整条轨迹的负对数后验长出，最终落在同一条轨迹 MAP 上、解同一套稀疏线性代数。这把 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 埋下的谱系

$$
\underbrace{\text{EKF}}_{\text{单步、一次线性化}}\ \subset\ \underbrace{\text{IEKF}}_{\text{单步、迭代 GN}}\ \subset\ \underbrace{\text{SWF/MHE}}_{\text{窗口 GN}}\ \subset\ \underbrace{\text{BA / 全图 SLAM}}_{\text{全轨迹 GN}}
$$

在*最右端*第一次坐实：全轨迹 BA，用递归语言写出来就是 IEKS；它是“窗口大小 $N\to\infty$、迭代到收敛”的极限。谱系从滤波一端（IEKF，[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）与批量一端（BA，[第 12 章](12_批量非线性最小二乘与因子图优化.md)）两头长起，在本章中间会合——所谓“滤波的极限就是批量”，指的正是这件事。

> [!TIP]
> **洞见**
>
> **为什么这处焊点性价比最高**：它几乎不需要新数学（[式 (11.2)](#eq-ieks-cost) 的每一块都在 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 见过，[算法 11.1](#algo-ieks) 的每一趟扫描都在 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 见过），却一次性消解了机器人后端里最常见的一个二分法误解——“滤波派 vs 优化派”。理解了它，读者再看 MSCKF（滤波式 VIO）与 ORB-SLAM 的 BA（优化式 SLAM）之争，就不再是“两条路线”，而是“同一谱系上取了不同的窗口大小与是否迭代”。按同一把尺子也能看清 FAST-LIO2 这类“迭代 EKF”的位置：它仍是单步 IEKF（窗口 $N=1$，[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)），每帧只在当前状态的更新步里迭代、历史状态不保留也不重线性化；它的精度主要来自一帧上千个点到面观测，使单步后验已经很尖锐。要真正往 IEKS/BA 这一端移动，必须保留并重线性化历史状态，例如改用滑窗或因子图后端。

<a id="sec-three-traditions"></a>
## 三条传统给出同一个对象：非线性平滑是什么
焊点一旦看清，“非线性（全区间）平滑到底是什么”这个问题，就有了三个来自不同社区、却算同一条轨迹 MAP 的标准答案。它们分别以三个不同的*第一性视角*起头，最终会师于 [式 (11.2)](#eq-ieks-cost)/[式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls) 那个唯一的代价：

1.  **批量优化 / 变分传统**（Barfoot [Barfoot, 2024]，[第 12 章](12_批量非线性最小二乘与因子图优化.md)）：直接对整条轨迹的负对数后验做高斯牛顿/LM，稀疏 Cholesky 解正规方程。第一性视角 $=$ *优化*。

2.  **递归贝叶斯传统**（Särkkä [S, 2023]，本章）：迭代非线性 RTS（IEKS），每次迭代前向 KF $+$ 后向 RTS。第一性视角 $=$ *贝叶斯滤波/平滑递归*。

3.  **增量因子图传统**（GTSAM/iSAM2 [Dellaert et al., 2017]，[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md)）：把因子图消元成 Bayes 树，增量重排消元、只更新受影响的子树。第一性视角 $=$ *增量图推断*。

三者是同一个 MAP 的三种*落地*，差别只在“保留多少历史、如何组织求解”，可摆成一张表：

<a id="tab-three-traditions"></a>

*表 11.4：非线性平滑的三大传统：三个第一性视角，一条轨迹 MAP*

|  | 批量优化（[第 12 章](12_批量非线性最小二乘与因子图优化.md)） | 递归迭代 RTS（本章） | 增量 Bayes 树（[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md)） |
|:---|:---|:---|:---|
| 第一性视角 | 优化（NLS） | 贝叶斯递归 | 增量图推断 |
| 求解引擎 | 稀疏 Cholesky/QR 变量消元 | 前向 KF $+$ 后向 RTS | Bayes 树局部重排回代 |
| 线性化点 | 当前迭代整条轨迹 | 当前平滑整条轨迹 | 受影响子树的当前估计 |
| 收敛目标 | 整轨迹 MAP（众数） | 整轨迹 MAP（众数） | 整轨迹 MAP（众数） |
| 增量能力 | 需重解（$\sqrt{}$SAM 部分增量） | 需重跑（固定滞后可窗口化） | **原生增量** |
| 代表实现 | Ceres/g2o 的 BA | IEKS/IERTSS/IPLS | GTSAM `ISAM2` |

把这张表和滤波器谱系（[式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge)）合读，全景就清楚了：*滤波*（EKF/IEKF）是“只保留当前节点、把历史边缘化”的因果特例；*固定延迟平滑/MHE* 是“保留一个有限窗口”的中间地带；*全区间平滑/BA*（本章的 IEKS、[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 BA、[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 的批量 iSAM2）是“保留整条轨迹”的极限。三大传统只是在这条“保留多少历史”的连续谱上，选了不同的组织方式来解那唯一的轨迹 MAP。

> [!TIP]
> **洞见**
>
> **这正是本卷“多源会师、自建架构”的一处集中体现**：没有任何一本源教材*独占*这张全景——Barfoot 的批量 GN、Särkkä 的递归 IEKS、GTSAM 的增量 Bayes 树，各讲了同一头大象的一条腿。把它们摆到同一张“保留多少历史 $\times$ 如何求解”的坐标上，读者才第一次看清：*它们求的是同一个东西*。这不是三个方法的并列介绍，而是三条推导路径向同一个 MAP 的收敛。

<a id="sec-ieks-summary"></a>
## 小结与桥接
本章是一处焊点，核心只有一句话：**把非线性 RTS 平滑器迭代到收敛得到 IEKS，而 IEKS 的每一步恰是对整条轨迹做一次高斯牛顿，它最小化的代价（[式 (11.2)](#eq-ieks-cost)）与因子图/BA 的代价（[式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls)）逐项相同。** 于是“递归贝叶斯滤波/平滑”与“批量因子图优化”这两条独立血脉，在非线性平滑上收敛为同一个算法的两条推导路径（[定理 11.3](#thm-ieks-batch-equiv)），并把 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的谱系在全轨迹一端坐实为“滤波极限 $=$ 批量”。

*表：本章要点速查*

| 要点 | 一句话 | 出处 |
|:---|:---|:---|
| 非线性 RTS 族 | 后向递推套 RTS，仅换交叉协方差近似（EKS/UKS/CKS） | [表 11.1](#tab-nonlinear-rts) |
| RTS 三视角 | 前向后向 / 双滤波器 / 批量（消元 $=$ KF、回代 $=$ RTS） | [定理 11.1](#thm-rts-views) |
| IEKS $=$ 整轨迹 GN | 在平滑轨迹处重新线性化全部 $\mathbf{f},\mathbf{h}$，收敛到批量 MAP 代价的驻点 | [定理 11.2](#thm-ieks-map) |
| IEKS vs IEKF | 整轨迹 MAP vs 单步 MAP；代价覆盖整轨迹 vs 单步 | [定理 11.2](#thm-ieks-map) |
| 两条路线的交汇 | IEKS 代价 $\equiv$ 因子图/BA 代价（逐项对应） | [表 11.3](#tab-ieks-fg-correspondence) |
| 三条传统同解 | 批量 GN / 递归 IEKS / 增量 Bayes 树 $=$ 同一轨迹 MAP | [表 11.4](#tab-three-traditions) |

**桥接下一章：SWF/MHE 与固定延迟平滑。** 本章坐实了 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 谱系的两端（单步 IEKF 与全轨迹 IEKS/BA），中间还留着“有限窗口”一格——SWF（滑窗滤波）/ MHE（移动时域估计）。它正是工程上最常落地的折中：既非只保当前（滤波太糙），也非保留整条轨迹（BA 太贵），而是保留一个滑动窗口、对窗内做 IEKS 式的整段高斯牛顿、把滑出窗口的旧状态边缘化成先验。这套“滑动窗口 $+$ 增量重线性化 $+$ 边缘化”的落地，正是 [第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 的固定延迟 iSAM2 与增量 Bayes 树要讲的；而它作为*约束*状态估计的完整稳定性理论（i-IOSS、到达代价、约束 MHE），归于控制卷的 MHE 专章。一句话预告：**固定延迟平滑 $=$ 本章 IEKS 谱系在“滑动窗口 $+$ 增量重线性化”极限下的工程实现**——[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 会把本章、[第 12 章](12_批量非线性最小二乘与因子图优化.md) 与 MHE 连成一线。

> [!WARNING]
> **练习**
>
> 1.  **（推导）**写出 [式 (11.2)](#eq-ieks-cost) 的三块代价，并把它与 [式 (12.2)](12_批量非线性最小二乘与因子图优化.md#eq-nlopt-batch-ls) 逐项对上；说明其中系数 $\tfrac12$ 与“有无路标 $\mathbf{y}_j$”这两处差别为何都不改变极小点。
>
> 2.  **（概念）**用一句话说清 IEKS 与 IEKF 的本质差别，并解释为何 IEKF 收敛后一般*到不了*整条轨迹的联合 MAP（提示：看两者各自最小化的是哪个代价——单步 [式 (5.13)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-cost) 还是整轨迹 [式 (11.2)](#eq-ieks-cost)）。
>
> 3.  **（实现）**对一个单摆跟踪模型（非线性运动、含噪角度观测），先实现非迭代 ERTSS，再按 [算法 11.1](#algo-ieks) 加一层“重新线性化 $+$ 重跑平滑”的外循环得到 IEKS；比较二者 RMSE，验证 [表 11.2](#tab-ieks-numerics) 的量级（EKF $0.17$ / ERTSS $0.06$ / IEKS $0.03$）。
>
> 4.  **（概念）**把纯轨迹（无路标）情形的因子图画出来，指出它为什么是一条*链*、其信息矩阵为什么*块三对角*；再说明加入一条“回环观测”（连 $\mathbf{x}_k$ 与远处的 $\mathbf{x}_{k'}$）后，为什么信息矩阵不再块三对角、于是 RTS 的后向回代必须推广为一般变量消元（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)，[第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md)）。
>
> 5.  **（对照）**在 [表 11.4](#tab-three-traditions) 上定位下列系统各属哪一格：(a) 离线用 Ceres 做一次性 BA；(b) FAST-LIO2 的迭代 EKF；(c) GTSAM 增量建图。并说明它们“保留多少历史”各是多少。
