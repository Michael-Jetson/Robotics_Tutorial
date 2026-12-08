<a id="ch-slr"></a>
# 第 6 章　矩匹配与统计线性化：sigma 点、SLR 与后验线性化

> 所属卷：[《状态估计》](README.md) · 非线性/非高斯——四条路线并陈

*预备知识*：本章默认读者已掌握微积分、线性代数与概率（高斯分布、条件化、协方差），并已学过线性卡尔曼滤波（[第 3 章](03_卡尔曼滤波与RTS平滑.md)）、贝叶斯滤波与*广义高斯滤波*这一总框架（[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf)）、以及线性化路线的 EKF/IEKF（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)）。本章要教给读者的是**第二条**处理非线性的路线——不算雅可比、只用"分布过非线性后的矩"——并把这条路线与第一条（线性化）收进同一个母问题里，最后打开一个新自由度：*在哪里线性化*。

上一章（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)）走的是**线性化路线**：在某个工作点对 $\mathbf{f},\mathbf{h}$ 取一阶泰勒展开，把非线性系统就地换成一个线性高斯系统，再套卡尔曼滤波。这条路线很成功，却有两处代价读者应当记牢。其一，它*要雅可比*——$\mathbf{f},\mathbf{h}$ 必须可微、且导数要能解析或数值地算出来；一旦模型是黑箱、含查表、或根本不光滑，泰勒展开就无从下手。其二，它*只在一个点上准*：一阶泰勒在工作点处精确，离开这个点误差随距离迅速增大，而先验分布往往有相当的展布，落在离工作点较远处的那部分概率质量，被线性化处理得很差。

于是有一个朴素而关键的问题：既然我们真正要的只是"一个高斯 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 过非线性 $\mathbf{y}=\mathbf{g}(\mathbf{x})$ 之后的前两阶矩"（[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 已把整个校正步归结为算三个矩 $\boldsymbol{\mu}_y,\boldsymbol{\Sigma}_{yy},\boldsymbol{\Sigma}_{xy}$），能不能*不动雅可比*、也不只盯着一个点，而是让**整条分布**穿过非线性、直接量出这三个矩？这正是本章第一条主线——**sigma 点 / 无迹变换**——要做的事：用一小组确定性选取的样本点代表输入高斯，各点精确过非线性，再由变换后的点重组矩。它免雅可比、只用基本线性代数，且因保留了展布信息而比一阶线性化多抓两阶精度。

但很快会冒出一个更深的困惑。一旦开始"用点算矩"，方案就多了起来：无迹变换的 $2n+1$ 个点、容积规则的 $2n$ 个点、高斯–厄米的 $m^n$ 个点……它们像一袋各自为政的技巧（UKF、CKF、GHKF），彼此的关系并不显然。有没有一个*母问题*，能把这一袋技巧——连同上一章的泰勒/EKF——都收成同一件事的不同实例？有。它叫**统计线性回归**（statistical linear regression, SLR）：给定输入分布，求*最优的仿射近似加噪声*。看清这个母问题之后，还会自然长出一个上一章不曾拥有的新自由度——*在哪个分布下求这个最优仿射近似*。在先验下求，就回到矩匹配；改在*后验*下求，就得到本章最后的**后验线性化**（PLF/IPLF）。本章就沿"sigma 点 $\to$ 求积族统一 $\to$ SLR 母问题 $\to$ 后验线性化"这条线，把第二条路线讲透，并顺手把它与第一条路线接合到一起。

> [!NOTE]
> **注**
>
> **本章记号约定（sigma 点 vs 观测）.**沿全卷铁律，*观测*恒记 $\mathbf{z}$（[第 3 章](03_卡尔曼滤波与RTS平滑.md)）。为免混淆，本章**sigma 点一律记 $\boldsymbol{\chi}$**——它们是确定性选取的采样点、不是观测；[第 6.2 节](#sec-sigma-family) 的缩放无迹变换沿用来源文献记号 $\boldsymbol{\mathcal{X}}$（输入点）与 $\boldsymbol{\mathcal{Y}}$（其像），与 $\boldsymbol{\chi}$ 同指一类点。预测/校正里把状态与噪声堆叠成的*增广向量*记 $\boldsymbol{\mu}^a,\boldsymbol{\Sigma}^a$（上标 $a$ 表 augmented）。观测的预测矩沿用广义高斯滤波 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的记号 $\boldsymbol{\mu}_y,\boldsymbol{\Sigma}_{yy},\boldsymbol{\Sigma}_{xy}$（下标 $y$ 泛指"过非线性后的输出"，在校正步即预测观测）。

<a id="sec-ut-ukf"></a>
## 无迹变换与 UKF：不算雅可比的矩匹配
[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 告诉我们：只要能算出"输入高斯过非线性"后的均值 $\boldsymbol{\mu}_y$、协方差 $\boldsymbol{\Sigma}_{yy}$ 与互协方差 $\boldsymbol{\Sigma}_{xy}$，预测步与校正步就都有闭式。EKF 的做法是把 $\mathbf{g}$ 一阶线性化再算这三个矩，代价是要雅可比、且只在工作点准。无迹变换换一个思路：**不近似函数，而近似分布**——用一组确定性点表示输入高斯，让每个点*精确*过非线性，再从变换后的点把矩重组回来。[例 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#ex-three-methods) 已用一维 $g(x)=x^2$ 的例子点破过这条路线的好处：输入 $\mathcal{N}(\mu_x,\sigma_x^2)$，真实输出均值是 $\mu_x^2+\sigma_x^2$，而线性化只给 $\mu_x^2$（少了 $\sigma_x^2$、且方差偏小、过自信），确定性选点却能同时抓住真均值与更高阶的矩。本节把这条一维直觉推成任意维的滤波器。

**无迹变换：生成—过非线性—重组三步。** 这组式子读者在 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 的 [式 (5.10)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-sigma-points) 已经见过一次——那里是作为“三种过非线性的办法”之一被点到的，只说了怎么撒点、没说为什么这样撒才对。这里从头写全并把理由补上，因为本章此后每一种方法都建立在它之上。设 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu}_x,\boldsymbol{\Sigma}_{xx})$，维度 $L$。取 Cholesky 分解 $\boldsymbol{\Sigma}_{xx}=\mathbf{L}\mathbf{L}^\top$（$\mathrm{col}_i\mathbf{L}$ 记其第 $i$ 列），$\kappa$ 为用户参数，生成 $2L+1$ 个*sigma 点*

<a id="eq-ut-basic"></a>

$$
\mathbf{x}_0=\boldsymbol{\mu}_x,\quad
  \mathbf{x}_i=\boldsymbol{\mu}_x+\sqrt{L+\kappa}\,\mathrm{col}_i\mathbf{L},\quad
  \mathbf{x}_{i+L}=\boldsymbol{\mu}_x-\sqrt{L+\kappa}\,\mathrm{col}_i\mathbf{L},\quad i=1\dots L, \tag{6.1}
$$

配权 $\alpha_0=\tfrac{\kappa}{L+\kappa}$、$\alpha_i=\tfrac{1}{2(L+\kappa)}\,(i\ne0)$（诸权之和为 $1$）。这组点*恰好*复现输入的前两阶矩——可直接验证 $\boldsymbol{\mu}_x=\sum_i\alpha_i\mathbf{x}_i$、$\boldsymbol{\Sigma}_{xx}=\sum_i\alpha_i(\mathbf{x}_i-\boldsymbol{\mu}_x)(\mathbf{x}_i-\boldsymbol{\mu}_x)^\top$（对称点对使一阶偏差相消、二阶偏差按 $\sqrt{L+\kappa}$ 的平方还原协方差）。让每个点精确过非线性 $\mathbf{y}_i=\mathbf{g}(\mathbf{x}_i)$，再*用同一组权*重组

<a id="eq-ut-recombine"></a>

$$
\boldsymbol{\mu}_y=\sum_{i=0}^{2L}\alpha_i\mathbf{y}_i,\quad
  \boldsymbol{\Sigma}_{yy}=\sum_{i=0}^{2L}\alpha_i(\mathbf{y}_i-\boldsymbol{\mu}_y)(\mathbf{y}_i-\boldsymbol{\mu}_y)^\top,\quad
  \boldsymbol{\Sigma}_{xy}=\sum_{i=0}^{2L}\alpha_i(\mathbf{x}_i-\boldsymbol{\mu}_x)(\mathbf{y}_i-\boldsymbol{\mu}_y)^\top. \tag{6.2}
$$

这就是**无迹变换**（unscented transform, UT） [Barfoot, 2024; Julier et al., 1997]。它相对线性化有三点便利：免雅可比（不需任何解析导数）、只用基本线性代数（Cholesky、外积、求和）、$\mathbf{g}$ 可为黑箱且不必光滑。（"unscented" 一名源自 Julier 的玩笑，与"无香除臭剂"同词，本无深意 [Barfoot, 2024]。）

**UKF：把预测与校正各当一次无迹变换。** 把状态与噪声一起用 sigma 点表示、各过运动/观测模型，即得*无迹卡尔曼滤波*（unscented Kalman filter, UKF），亦称 sigma 点卡尔曼滤波（SPKF） [Barfoot, 2024]。它把预测与校正各视作一次独立的无迹变换（[式 (6.1)](#eq-ut-basic)、[式 (6.2)](#eq-ut-recombine) 的"生成—过非线性—重组"三步），逐式如下，每一步都写全、不省略中间量。

<a id="algo-ukf-predict"></a>

> [!NOTE]
> **算法 6.1：UKF 预测步**
>
> 由先验 $\{\hat{\mathbf{x}}_{k-1},\hat{\mathbf{P}}_{k-1}\}$ 得预测 $\{\check{\mathbf{x}}_k,\check{\mathbf{P}}_k\}$ [Barfoot, 2024]：
>
> 1.  **堆叠先验与过程噪声**（因二者都携不确定度），增广均值/协方差记 $\boldsymbol{\mu}^a,\boldsymbol{\Sigma}^a$（上标 $a$ 表增广堆叠向量），$L=\dim\boldsymbol{\mu}^a$：
>
>
> <a id="eq-ukf-pred-stack"></a>
>
> $$
> \boldsymbol{\mu}^a=\begin{bmatrix}\hat{\mathbf{x}}_{k-1}\\\mathbf{0}\end{bmatrix},\qquad
>     \boldsymbol{\Sigma}^a=\begin{bmatrix}\hat{\mathbf{P}}_{k-1}&\mathbf{0}\\\mathbf{0}&\boldsymbol{\Sigma}_{\mathbf{w}}\end{bmatrix}. \tag{6.3}
> $$
>
>
> 2.  **生成 $2L+1$ 个 sigma 点**（Cholesky $\mathbf{L}\mathbf{L}^\top=\boldsymbol{\Sigma}^a$）：$\boldsymbol{\chi}_0=\boldsymbol{\mu}^a$，$\boldsymbol{\chi}_i=\boldsymbol{\mu}^a+\sqrt{L+\kappa}\,\mathrm{col}_i\mathbf{L}$，$\boldsymbol{\chi}_{i+L}=\boldsymbol{\mu}^a-\sqrt{L+\kappa}\,\mathrm{col}_i\mathbf{L}$（$i=1\dots L$），权 $\alpha_i$ 同 [式 (6.1)](#eq-ut-basic)。
>
> 3.  **拆分并过运动模型**：把 $\boldsymbol{\chi}_i=[\hat{\mathbf{x}}_{k-1,i};\mathbf{w}_{k,i}]$ 拆为状态与噪声分量，各*精确*过非线性
>
>
> <a id="eq-ukf-pred-pass"></a>
>
> $$
> \check{\mathbf{x}}_{k,i}=\mathbf{f}(\hat{\mathbf{x}}_{k-1,i},\mathbf{u}_k,\mathbf{w}_{k,i}),\qquad i=0\dots 2L. \tag{6.4}
> $$
>
>
> 4.  **重组预测矩**：
>
>
> <a id="eq-ukf-pred-recombine"></a>
>
> $$
> \check{\mathbf{x}}_k=\sum_{i=0}^{2L}\alpha_i\,\check{\mathbf{x}}_{k,i},\qquad
>     \check{\mathbf{P}}_k=\sum_{i=0}^{2L}\alpha_i(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)^\top. \tag{6.5}
> $$
>

<a id="algo-ukf-correct"></a>

> [!NOTE]
> **算法 6.2：UKF 校正步**
>
> 第二次无迹变换，得 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 校正所需的 $\boldsymbol{\mu}_{y,k},\boldsymbol{\Sigma}_{yy,k},\boldsymbol{\Sigma}_{xy,k}$ [Barfoot, 2024]：
>
> 1.  **堆叠预测态与观测噪声**：$\boldsymbol{\mu}^a=[\check{\mathbf{x}}_k;\mathbf{0}]$、$\boldsymbol{\Sigma}^a=\mathrm{diag}(\check{\mathbf{P}}_k,\boldsymbol{\Sigma}_{\mathbf{v}})$，重取 $L=\dim\boldsymbol{\mu}^a$、按上式重生成 sigma 点 $\boldsymbol{\chi}_i=[\check{\mathbf{x}}_{k,i};\mathbf{v}_{k,i}]$。
>
> 2.  **过观测模型**：$\check{\mathbf{z}}_{k,i}=\mathbf{h}(\check{\mathbf{x}}_{k,i},\mathbf{v}_{k,i})$，$i=0\dots2L$。
>
> 3.  **重组观测矩与互协方差**：
>
>
> <a id="eq-ukf-corr-moments"></a>
> <a id="eq-ukf-corr-cross"></a>
>
> $$
> \begin{align*}
> \boldsymbol{\mu}_{y,k}&=\sum_{i=0}^{2L}\alpha_i\,\check{\mathbf{z}}_{k,i},\qquad
>     \boldsymbol{\Sigma}_{yy,k}=\sum_{i=0}^{2L}\alpha_i(\check{\mathbf{z}}_{k,i}-\boldsymbol{\mu}_{y,k})(\check{\mathbf{z}}_{k,i}-\boldsymbol{\mu}_{y,k})^\top, \tag{6.6} \\
> \boldsymbol{\Sigma}_{xy,k}&=\sum_{i=0}^{2L}\alpha_i(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)(\check{\mathbf{z}}_{k,i}-\boldsymbol{\mu}_{y,k})^\top. \tag{6.7}
> \end{align*}
> $$
>
>
> 4.  **代入广义高斯校正步**（[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf)）：$\mathbf{K}_k=\boldsymbol{\Sigma}_{xy,k}\boldsymbol{\Sigma}_{yy,k}^{-1}$、$\hat{\mathbf{x}}_k=\check{\mathbf{x}}_k+\mathbf{K}_k(\mathbf{z}_k-\boldsymbol{\mu}_{y,k})$、$\hat{\mathbf{P}}_k=\check{\mathbf{P}}_k-\mathbf{K}_k\boldsymbol{\Sigma}_{xy,k}^\top$。

一个必须点破的疑问是：sigma 点滤波到底比 EKF"新"在哪？下面这条命题给出精确回答——**在轻非线性极限下，UKF 与 EKF 一模一样**；两者的差别只在强非线性时显现。

<a id="prop-ukf-ekf-limit"></a>

> [!NOTE]
> **命题 6.1：轻非线性极限下 UKF 退回 EKF 增益**
>
> 把观测模型在预测态*线性化*（仅为分析等价性，算法本身不线性化）$\check{\mathbf{z}}_{k,i}\approx\mathbf{h}(\check{\mathbf{x}}_k,\mathbf{0})+\mathbf{H}(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)+\mathbf{v}_{k,i}'$，代入 [式 (6.6)](#eq-ukf-corr-moments)、[式 (6.7)](#eq-ukf-corr-cross)，则 UKF 校正退回 EKF 校正（[命题 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ekf)）。

> [!NOTE]
> **证明**
>
> 线性化给 $\check{\mathbf{z}}_{k,i}-\boldsymbol{\mu}_{y,k}\approx\mathbf{H}(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)+\mathbf{v}_{k,i}'$。代入 [式 (6.6)](#eq-ukf-corr-moments) 的 $\boldsymbol{\Sigma}_{yy,k}$ 并展开外积，因 $\boldsymbol{\Sigma}^a$ *块对角*（状态与噪声 sigma 点不相关），交叉求和 $\sum_i\alpha_i(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)\mathbf{v}_{k,i}'^\top=\mathbf{0}$，余下
>
>
> $$
> \boldsymbol{\Sigma}_{yy,k}\approx\mathbf{H}\underbrace{\Big(\sum_i\alpha_i(\check{\mathbf{x}}_{k,i}-\check{\mathbf{x}}_k)(\cdot)^\top\Big)}_{=\check{\mathbf{P}}_k}\mathbf{H}^\top+\underbrace{\sum_i\alpha_i\mathbf{v}_{k,i}'\mathbf{v}_{k,i}'^\top}_{=\boldsymbol{\Sigma}_{\mathbf{v}}'}=\mathbf{H}\check{\mathbf{P}}_k\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}'.
> $$
>
>
> 同理 [式 (6.7)](#eq-ukf-corr-cross) 给 $\boldsymbol{\Sigma}_{xy,k}\approx\check{\mathbf{P}}_k\mathbf{H}^\top$。于是 $\mathbf{K}_k=\boldsymbol{\Sigma}_{xy,k}\boldsymbol{\Sigma}_{yy,k}^{-1}\approx\check{\mathbf{P}}_k\mathbf{H}^\top(\mathbf{H}\check{\mathbf{P}}_k\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}}')^{-1}$——正是 EKF 增益。故**UKF 在轻非线性极限与 EKF 一致，强非线性时因保留了高阶矩而更准** [Barfoot, 2024]。

> [!NOTE]
> **注**
>
> **加性观测噪声下只需 $2N+1$ 点.**若观测噪声加性 $\mathbf{z}=\mathbf{h}(\mathbf{x})+\mathbf{v}$（$N=\dim\mathbf{x}$），因校正步 $\boldsymbol{\Sigma}^a=\mathrm{diag}(\check{\mathbf{P}}_k,\boldsymbol{\Sigma}_{\mathbf{v}})$ 块对角，$2L+1$ 点里的"噪声点"其确定部分相同、随机部分对称相消，可折进权重，只剩 $2N+1$ 个"状态点"，观测噪声以 $+\boldsymbol{\Sigma}_{\mathbf{v}}$ 解析补到 $\boldsymbol{\Sigma}_{yy,k}$；再配矩阵求逆引理（SMW），可把 $\boldsymbol{\Sigma}_{yy,k}^{-1}$ 的求逆规模从测量维 $M$ 降到 $(2N{+}1)$ 维，测量维远高于状态维时显著省算 [Barfoot, 2024]。这一简化不引入任何近似，读者初读可略过，实现时再回看。完整的两步提速推导见 [命题 6.1](#der-spkf-additive)。

<a id="der-spkf-additive"></a>

> [!NOTE]
> **推导 6.1：加性观测噪声下 SPKF 只需 $2N+1$ 点（$\beta$ 重加权 $+$ SMW 降维）**
>
> 设 $\mathbf{z}_k=\mathbf{h}(\mathbf{x}_k)+\mathbf{v}_k$（噪声加性），堆叠维 $L=N+M$（$N=\dim\mathbf{x}$、$M=\dim\mathbf{v}$）。因校正步 $\boldsymbol{\Sigma}_{zz}=\mathrm{diag}(\check{\mathbf{P}}_k,\boldsymbol{\Sigma}_{\mathbf{v}})$ *块对角*，$2L+1$ 个 sigma 点可按块分成 $2N+1$ 个“状态点”（噪声分量取 $\mathbf{0}$）与 $2M$ 个“噪声点”（状态分量取 $\check{\mathbf{x}}_k$）。过观测模型后
>
>
> $$
> \check{\mathbf{z}}_{k,j}=\begin{cases}\mathbf{h}(\check{\mathbf{x}}_{k,j}),& j=0\dots2N\ (\text{状态点}),\\[2pt] \mathbf{h}(\check{\mathbf{x}}_k)+\mathbf{v}_{k,j},& j=2N+1\dots2L\ (\text{噪声点}).\end{cases}
> $$
>
>
> **第一步：把噪声点折进权重（$\beta$ 重加权）。** 噪声点的确定部分 $\mathbf{h}(\check{\mathbf{x}}_k)$ 相同、随机部分 $\mathbf{v}_{k,j}$ 关于 $\mathbf{0}$ 对称（成对相消），代入 $\boldsymbol{\mu}_{y,k}=\sum_j\alpha_j\check{\mathbf{z}}_{k,j}$ 后噪声点之和退化为 $\mathbf{h}(\check{\mathbf{x}}_k)\sum_{j>2N}\alpha_j$，于是只剩 $2N+1$ 个状态点、权重重组为
>
>
> $$
> \beta_0=\alpha_0+\!\!\sum_{j=2N+1}^{2L}\!\!\alpha_j,\qquad \beta_i=\alpha_i\ (i=1\dots2N),
> $$
>
>
> （仍和为 $1$、与原权同形）使 $\boldsymbol{\mu}_{y,k}=\sum_{j=0}^{2N}\beta_j\check{\mathbf{z}}_{k,j}$，且*无近似*地
>
>
> $$
> \boldsymbol{\Sigma}_{yy,k}=\sum_{j=0}^{2N}\beta_j(\check{\mathbf{z}}_{k,j}-\boldsymbol{\mu}_{y,k})(\check{\mathbf{z}}_{k,j}-\boldsymbol{\mu}_{y,k})^\top+\boldsymbol{\Sigma}_{\mathbf{v}}.
> $$
>
>
> 代价上只调用 $\mathbf{h}$ 共 $2N+1$ 次（不再随测量维 $M$ 增长）。**第二步：SMW 把 $M\times M$ 求逆降到 $(2N+1)\times(2N+1)$。** 记 $\mathrm{col}_j\mathbf{Z}_k=\sqrt{\beta_j}\,(\check{\mathbf{z}}_{k,j}-\boldsymbol{\mu}_{y,k})$（$\mathbf{Z}_k$ 为 $M\times(2N+1)$），则 $\boldsymbol{\Sigma}_{yy,k}=\mathbf{Z}_k\mathbf{Z}_k^\top+\boldsymbol{\Sigma}_{\mathbf{v}}$，对其用矩阵求逆引理（SMW，[第 1 章](01_状态估计作为概率推断.md)）
>
>
> $$
> \boldsymbol{\Sigma}_{yy,k}^{-1}=\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}-\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{Z}_k\big(\underbrace{\mathbf{Z}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{Z}_k+\mathbf{I}}_{(2N+1)\times(2N+1)}\big)^{-1}\mathbf{Z}_k^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1},
> $$
>
>
> 括号内只是 $(2N+1)$ 维求逆。当 $\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}$ 易得（如 $\boldsymbol{\Sigma}_{\mathbf{v}}=\sigma^2\mathbf{I}\Rightarrow\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}=\sigma^{-2}\mathbf{I}$）、测量维 $M\gg N$ 时省算显著（对应 Barfoot [Barfoot, 2024] 式 4.91–4.97）。0120END

到此，主线的"最熟一法"已经站住：UKF 免雅可比、比 EKF 多抓两阶精度、只用基本线性代数。但它留下两个待补的缺口，正是下一节的动机。其一，[式 (6.1)](#eq-ut-basic) 的单参数 $\kappa$ 版在*高维*会出事——展开半径 $\sqrt{L+\kappa}$ 随维度增大、点被推进强非线性区，而要让半径合理又逼得中心权 $\alpha_0$ 为负、协方差可能失去正定。其二，无迹变换只是"用点算矩"的*一种*选点法；容积规则、高斯–厄米各有一套点，它们彼此什么关系？下一节先补齐工程实用的选点族（缩放 UT、CKF、GHKF），并把它们归一为"同一广义高斯滤波、只换一条求积规则"。

<a id="sec-sigma-family"></a>
## Sigma 点族的统一：缩放无迹变换、CKF 与 GHKF
[第 6.1 节](#sec-ut-ukf) 已把*无迹变换*（UT）与 UKF 讲完整——[式 (6.1)](#eq-ut-basic) 的"生成—过非线性—重组"、[算法 6.1](#algo-ukf-predict)、[算法 6.2](#algo-ukf-correct) 的预测/校正逐式、[命题 6.1](#prop-ukf-ekf-limit) 的"轻非线性退回 EKF 增益"。本节直接取用这些结论，转而*补齐缺口*：(i) 工程实际用的**缩放无迹变换**（Scaled UT，三参数 $\alpha,\beta,\kappa$），它修正了 [式 (6.1)](#eq-ut-basic) 单参数 $\kappa$ 版在高维下 sigma 点飞太远的弊病；(ii) **球面径向容积卡尔曼滤波**（CKF）与它是 Scaled UT 特例的证明；(iii) **高斯–厄米卡尔曼滤波**（GHKF）与稀疏网格，并把整族归一为"同一广义高斯滤波 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf)、只换求积规则"的统一观点。**本节不能跳过**：后面 [算法 6.4](#algo-iplf) 的迭代后验线性化、[式 (6.22)](#eq-srukf-qr) 的平方根实现，以及 [第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 里用 sigma 点造建议分布的做法，都要用到这里的缩放 UT 与容积规则。若只想先走通主线，可以先读到“CKF 是 Scaled UT 的特例”为止，稀疏网格那一段留到用时再回看。

**单参数 $\kappa$ 的 sigma 点在高维会发散。** [式 (6.1)](#eq-ut-basic) 的展开半径是 $\sqrt{L+\kappa}$（$L$ 为被采样维度）。维度 $L$ 一大，半径随 $\sqrt{L}$ 增长，sigma 点被推到离均值很远处——落进 $\mathbf{g}$ 的强非线性区，重组出的均值反而偏差更大 [van der Merwe, 2004]。更糟的是 [式 (6.1)](#eq-ut-basic) 的中心权 $\alpha_0=\kappa/(L+\kappa)$：要让半径合理就得取 $\kappa<0$（如 $\kappa=3-L$ 在 $L\ge3$ 时），于是 $\alpha_0<0$，重组协方差可能丢失正定。**反面**：这个代价可以当场算出来。取一个 $15$ 维的组合导航状态、按 $\kappa=3-L$ 的老规矩取 $\kappa=-12$，则中心权 $\alpha_0=\kappa/(L+\kappa)=-12/3=-4$——重组协方差里那一项要*减去*四倍的中心点外积。只要中心点那一项的贡献稍大，重组出来的矩阵就不再半正定，而滤波器下一步要对它做 Cholesky 分解，分解会直接失败。注意这不是“可能有点误差”，是算法当场不能继续。Scaled UT 正是为解耦“展开半径”与“高阶矩补偿”而生。Scaled UT 正是为解耦"展开半径"与"高阶矩补偿"而生。

<a id="def-scaled-ut"></a>

> [!TIP]
> **定义 6.1：缩放无迹变换（Scaled UT）**
>
> 对 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$、$\mathbf{x}\in\mathbb{R}^n$，引入三参数 $\alpha,\beta,\kappa$，令复合标度
>
>
> <a id="eq-sut-lambda"></a>
>
> $$
> \lambda=\alpha^2(n+\kappa)-n,\qquad \gamma=\sqrt{n+\lambda}, \tag{6.8}
> $$
>
>
> 取 $\boldsymbol{\Sigma}=\mathbf{L}\mathbf{L}^\top$（Cholesky，$\mathrm{col}_i\mathbf{L}$ 为第 $i$ 列），生成 $2n+1$ 个 sigma 点
>
>
> <a id="eq-sut-points"></a>
>
> $$
> \boldsymbol{\mathcal{X}}_0=\boldsymbol{\mu},\quad
>   \boldsymbol{\mathcal{X}}_i=\boldsymbol{\mu}+\gamma\,\mathrm{col}_i\mathbf{L},\quad
>   \boldsymbol{\mathcal{X}}_{i+n}=\boldsymbol{\mu}-\gamma\,\mathrm{col}_i\mathbf{L},\quad i=1\dots n, \tag{6.9}
> $$
>
>
> **均值权与协方差权分开**（这是与 [式 (6.1)](#eq-ut-basic) 单权版的关键差别）：
>
>
> <a id="eq-sut-weights"></a>
>
> $$
> W_0^m=\frac{\lambda}{n+\lambda},\quad
>   W_0^c=\frac{\lambda}{n+\lambda}+(1-\alpha^2+\beta),\quad
>   W_i^m=W_i^c=\frac{1}{2(n+\lambda)}\ (i\ge1). \tag{6.10}
> $$
>
>
> 非线性传播 $\boldsymbol{\mathcal{Y}}_i=\mathbf{g}(\boldsymbol{\mathcal{X}}_i)$ 后用*对应*权重重组：$\boldsymbol{\mu}_y=\sum_i W_i^m\boldsymbol{\mathcal{Y}}_i$、$\boldsymbol{\Sigma}_{yy}=\sum_i W_i^c(\boldsymbol{\mathcal{Y}}_i-\boldsymbol{\mu}_y)(\boldsymbol{\mathcal{Y}}_i-\boldsymbol{\mu}_y)^\top$、$\boldsymbol{\Sigma}_{xy}=\sum_i W_i^c(\boldsymbol{\mathcal{X}}_i-\boldsymbol{\mu})(\boldsymbol{\mathcal{Y}}_i-\boldsymbol{\mu}_y)^\top$。

三参数各司其职 [Julier, 2002; van der Merwe, 2004]：

- $\alpha\in[10^{-4},1]$ 控制*展开半径*。$\alpha$ 越小 sigma 点越贴近 $\boldsymbol{\mu}$、抑制高阶非线性误差；它把半径从 $\sqrt{n+\kappa}$ 缩成 $\alpha\sqrt{n+\kappa}$（由 $\gamma=\alpha\sqrt{n+\kappa}$，因 $n+\lambda=\alpha^2(n+\kappa)$），再用 $W_0^c$ 里的 $(1-\alpha^2+\beta)$ 项把协方差"补"回来——这就是"先缩放、再补偿"。

- $\beta\ge0$ 修正*先验分布形状*。**$\beta=2$ 对严格高斯最优**（匹配四阶矩，峰度 $3$）；$\beta=0$ 即不修正。

- $\kappa\in\mathbb{R}$ 为次级自由度，常取 $\kappa=0$ 或 $\kappa=3-n$。

**推荐默认**（van der Merwe 博士论文 [van der Merwe, 2004]）：$\alpha=10^{-3},\beta=2,\kappa=0$，适用于多数机器人状态估计。把 [定义 6.1](#def-scaled-ut) 的点与权代入 [算法 6.1](#algo-ukf-predict)、[算法 6.2](#algo-ukf-correct)（用 $W^m$ 算均值、$W^c$ 算协方差，其余不变）即得工程版 UKF；[式 (6.1)](#eq-ut-basic) 的单参数版是其 $\alpha=1,\beta=0$ 特例（此时 $\lambda=\kappa$、$W_0^m=W_0^c=\kappa/(n+\kappa)$、$W_i=1/2(n+\kappa)$，恰为 [第 6.1 节](#sec-ut-ukf) 的权）。

> [!NOTE]
> **注**
>
> **精度阶（与 [例 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#ex-three-methods) 衔接）.**对称 sigma 点对 $\boldsymbol{\mathcal{X}}_i,\boldsymbol{\mathcal{X}}_{i+n}$ 关于 $\boldsymbol{\mu}$ 成中心对称，故重组时*奇数阶*泰勒项两两抵消：UKF 的*均值估计精确到三阶*泰勒、*协方差精确到二阶*，$\beta=2$ 再令四阶矩系数对齐高斯。相形之下 EKF 均值、协方差均仅一阶。这把 [例 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#ex-three-methods) 一维 $x^2$ 的"sigma 点取 $\kappa=2$ 命中真四阶矩"推广到了任意维：在同为 $O(n^3)$ 的代价下，UKF 比 EKF"免费"多两阶精度且免雅可比 [Barfoot, 2024; Julier, 2002]。

**容积卡尔曼滤波（CKF）：取消中心点、全正权重。** UKF 在高维有两处不适 [Arasaratnam et al., 2009]：(a) $\alpha$ 选差则点飞远；(b) 中心协方差权 $W_0^c$ 可能为负（[式 (6.10)](#eq-sut-weights)，当 $\alpha<1$ 时 $1-\alpha^2>0$ 虽缓解，但 $\lambda<0$ 主导时仍可负），破坏正定。Arasaratnam 与 Haykin [Arasaratnam et al., 2009] 不从"采样高斯"而从*数值积分*重新出发：广义高斯滤波要算的本质是高斯加权积分 $\int_{\mathbb{R}^n}\mathbf{g}(\mathbf{x})\,\mathcal{N}(\mathbf{x};\boldsymbol{0},\mathbf{I})\,\mathrm{d}\mathbf{x}$，对它施*三阶球面径向（spherical-radial）容积规则*，得到一个**无中心点、$2n$ 个点、权重一律 $1/(2n)$** 的方案。

<a id="der-ckf-rule"></a>

> [!NOTE]
> **推导 6.2：三阶球面径向容积规则**
>
> 目标积分 $I[\mathbf{g}]=\int_{\mathbb{R}^n}\mathbf{g}(\mathbf{x})\,\mathcal{N}(\mathbf{x};\boldsymbol{0},\mathbf{I})\,\mathrm{d}\mathbf{x}$。作球坐标分离 $\mathbf{x}=r\,\mathbf{y}$（$\mathbf{y}^\top\mathbf{y}=1$，$r\in[0,\infty)$），高斯权拆成径向与球面两部分 [Arasaratnam et al., 2009]：
>
>
> $$
> I[\mathbf{g}]=\frac{1}{(2\pi)^{n/2}}\int_0^\infty\!\!\int_{\mathcal{U}_n}\mathbf{g}(r\mathbf{y})\,r^{n-1}e^{-r^2/2}\,\mathrm{d}\sigma(\mathbf{y})\,\mathrm{d}r,
> $$
>
>
> $\mathcal{U}_n$ 为单位球面。*球面*部分用三阶对称规则——取 $2n$ 个交点 $\{\pm\mathbf{e}_i\}_{i=1}^n$（$\mathbf{e}_i$ 为坐标轴单位向量），对球面上三阶以下多项式精确；*径向*部分用一阶广义高斯–拉盖尔规则，单结点落在 $r^2=n$（即 $r=\sqrt{n}$）处。两者合并：
>
>
> <a id="eq-ckf-points"></a>
>
> $$
> I[\mathbf{g}]\approx\sum_{i=1}^{2n}\frac{1}{2n}\,\mathbf{g}(\boldsymbol{\xi}_i),\qquad
>   \boldsymbol{\xi}_i=\sqrt{n}\,\mathbf{e}_i,\ \ \boldsymbol{\xi}_{n+i}=-\sqrt{n}\,\mathbf{e}_i\ \ (i=1\dots n), \tag{6.11}
> $$
>
>
> 对任意三阶以下多项式 $\mathbf{g}$ 精确。0200END

CKF 算法即把 [式 (6.11)](#eq-ckf-points) 的标准点平移缩放到 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$：取 $\boldsymbol{\Sigma}=\mathbf{L}\mathbf{L}^\top$，容积点 $\boldsymbol{\mathcal{X}}_i=\boldsymbol{\mu}+\mathbf{L}\boldsymbol{\xi}_i$，其余预测/校正完全套用 [算法 6.1](#algo-ukf-predict)、[算法 6.2](#algo-ukf-correct) 的结构——只是*只有 $2n$ 个点、权重一律 $1/(2n)$，没有 $\alpha,\beta,\kappa$、没有负权重*。Arasaratnam–Haykin 原文定理证明该协方差更新保持对称正定。

<a id="prop-ckf-ukf"></a>

> [!NOTE]
> **命题 6.2：CKF $=$ Scaled UT 在 $(\alpha,\beta,\kappa)=(1,0,0)$ 的特例**
>
> 取 $\alpha=1,\beta=0,\kappa=0$ 代入 [定义 6.1](#def-scaled-ut)，则 Scaled UT 退化为 CKF。

> [!NOTE]
> **证明**
>
> 代 [式 (6.8)](#eq-sut-lambda)：$\lambda=\alpha^2(n+\kappa)-n=1\cdot(n+0)-n=0$。于是
>
>
> $$
> \gamma=\sqrt{n+\lambda}=\sqrt{n}\ (\text{与 \cref{eq:ckf-points} 半径一致}),\quad
>   W_0^m=\frac{\lambda}{n+\lambda}=0,\quad
>   W_0^c=0+(1-1+0)=0,\quad
>   W_i^m=W_i^c=\frac{1}{2(n+\lambda)}=\frac{1}{2n}.
> $$
>
>
> 中心点权为零（等价于取消中心点），其余 $2n$ 点半径 $\sqrt{n}$、权 $1/(2n)$——与 CKF 完全相同。0214END

> [!TIP]
> **洞见**
>
> **CKF 与 UKF 不是"谁更准"，而是"要不要 $\beta$ 自由度"**。二者在三阶精度下等价（[命题 6.2](#prop-ckf-ukf)）；真正的区别是 CKF 用*全正权重*消除了 UKF 的"中心负权致协方差病态"风险，代价是放弃 $\beta$ 提供的四阶矩调节。工程准则极简：*若*不确定 $\alpha,\beta,\kappa$ 怎么选、或状态维 $>10$ $\to$ 直接用 CKF；*若*强非线性、低维、想用 $\beta=2$ 贴四阶矩 $\to$ 用 UKF [Arasaratnam et al., 2009]。CKF 在航天器姿态、深空导航与高维状态空间模型中比 UKF 更受欢迎。其平滑版 CKS（连同 EKS/UKS 一族的非线性 RTS 平滑）见 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)，五阶 CKF（$2n^2+1$ 点）与连续–离散 CD-CKF 为进阶变体 [Arasaratnam et al., 2011]。

**高斯–厄米卡尔曼滤波（GHKF）与稀疏网格：精度可任意、但维度灾难。** 若要更高精度，可换*高斯–厄米*（Gauss–Hermite）求积 [Ito et al., 2000]：一维 $m$ 点规则对 $\le 2m-1$ 阶多项式精确，结点 $\xi_i$ 取（概率论约定）厄米多项式 $He_m(x)$ 的根、权由结点处多项式导数定。把它推到 $n$ 维需作**张量积**：$m^n$ 个点。$m=3,n=10$ 即 $3^{10}=59049$ 点，$n=15$ 已逾千万——**这正是 GHKF 只能用于 $n\le4$ 的根本原因**，故它的舞台是航天器姿态（$n=3$ 或 $6$）、化工过程（$n=2\text{--}4$）这类低维高精度场景。缓解维度灾难的标准手段是*稀疏网格*（Smolyak [Jia et al., 2012]）：从张量积里挑"精度预算最有效"的子集，点数从 $m^n$ 降到固定稀疏等级 $\ell$ 下随维数多项式增长（约 $O(n^{\ell-1})$，$\ell=2$ 时为 $2n+1$ 点），把点数对维度的依赖从指数压成多项式，可覆盖 $n\approx8\text{--}12$ 的中维问题 [Jia et al., 2012]。

> [!TIP]
> **洞见**
>
> **统一观点：所有高斯滤波器只差一条求积规则** [Barfoot, 2024]。[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 把校正归结为算三个矩 $\boldsymbol{\mu}_y,\boldsymbol{\Sigma}_{yy},\boldsymbol{\Sigma}_{xy}$，而它们都是*高斯加权积分*。于是 EKF、UKF、CKF、GHKF 的全部分歧，就是**用什么数值积分规则近似这些积分**（[表 6.1](#tab-gauss-quadrature)）。这把"一堆看似无关的滤波器"收束为同一模板的不同实例。**但请记住：这只是"如何算这三个积分"层面的统一——它没有回答"为什么算这三个矩就得到一个好滤波器"。** 下一节的统计线性回归会给出这个更深的答案，并把连 EKF、IEKF 也一并收进来。

<a id="tab-gauss-quadrature"></a>

*表 6.1：高斯滤波器 $=$ 广义高斯滤波（[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf)）$+$ 不同求积规则*

| 滤波器 | 求积规则 | 点数 | 高斯下精度阶（两把尺，见表下说明） | 调参 |
|:---|:---|:---|:---|:---|
| EKF | 一阶泰勒（伪积分） | $1$（仅 $\boldsymbol{\mu}$） | $1$ | 无 |
| 二阶 EKF | 二阶泰勒（含 Hessian） | $1+$Hessian | $2$ | 无 |
| UKF / Scaled UT | 无迹（球面对称） | $2n+1$ | 均值 $3$、协方差 $2$ | $\alpha,\beta,\kappa$ |
| CKF | 三阶球面径向容积 | $2n$ | $3$ | 无 |
| 五阶 CKF | 五阶球面径向容积 | $2n^2+1$ | $5$ | 无 |
| GHKF($m$) | $m$ 阶高斯–厄米张量积 | $m^n$ | $2m-1$ | $m$ |
| 稀疏网格 GHKF($\ell$) | Smolyak 稀疏网格 | $\sim O(n^{\ell-1})$ | 约 $2\ell-1$ | $\ell$ |

**“精度阶”这一列用了两把不同的尺子，必须先说清，否则跨行比较是无效的。***泰勒阶*（EKF、二阶 EKF、UKF 三行）问的是：把 $\mathbf{g}$ 在 $\boldsymbol{\mu}$ 处展开，重组出的矩与真实矩的泰勒级数从第几阶开始不一致。*多项式精确度*（CKF、五阶 CKF、GHKF、稀疏网格四行）问的是另一件事：对多高次的*多项式*被积函数，该求积规则给出的积分*精确无误差*。两者不是同一个量，所以“CKF 是 $3$、UKF 均值是 $3$”并不表示两者精度相同——它们回答的根本不是同一个问题。

那为什么这两把尺子会被混在一张表里？因为在一个具体参数下它们*重合*了：取 $\alpha=1,\beta=0,\kappa=0$，缩放 UT 的 $\lambda=\alpha^2(n+\kappa)-n=0$，于是中心点权重 $W_0^m=W_0^c=\lambda/(n+\lambda)=0$（中心点被彻底权重为零）、其余 $2n$ 个点权重 $1/(2(n+\lambda))=1/(2n)$、展开半径 $\sqrt{n+\lambda}=\sqrt{n}$——这与三阶球面径向容积规则的点集与权重*逐个相同*（$n=1,3,5,10$ 各代一次均逐位吻合）。也就是说，那组参数下 UKF *就是* CKF，两把尺子量的是同一组点，自然给出同一个数字。参数一离开这组值（例如工程常用的 $\alpha=10^{-3}$），中心点重新拿回权重，两者就分开了：此时 UKF 那一行只能按泰勒阶读，不能拿去与 CKF 的多项式精确度对比。

> [!CAUTION]
> **陷阱：编程陷阱：用协方差对角线而非 Cholesky 因子撒点**
>
> 生成 sigma/容积点时，**必须**用 $\mathbf{L}=\mathrm{chol}(\boldsymbol{\Sigma})$ 的列向量作展开方向（[式 (6.9)](#eq-sut-points)、[式 (6.11)](#eq-ckf-points)）。若图省事只沿坐标轴用 $\sqrt{\Sigma_{ii}}$ 撒点，则当 $\boldsymbol{\Sigma}$ *非对角*（状态间有相关）时会*完全丢弃交叉协方差*，传播后的均值与协方差都错。原因：$\mathbf{L}$ 的列向量编码了状态间的完整相关结构，而对角线没有。高维、强相关时后果尤烈。

<a id="sec-slr"></a>
## 统计线性化与统计线性回归：把整族收进一个母问题
[第 6.2 节](#sec-sigma-family) 把 EKF/UKF/CKF/GHKF 归一成"同一广义高斯滤波、只换求积规则"。这是一层真实的统一，却停在*算法实现*层面：它告诉你怎么算那三个矩，没告诉你这些滤波器*对模型做了什么*。本节换一个视角，回答那个更深的问题，并给出一个能把**连 EKF、IEKF 也一并收进来**的母问题。

**一个统一的做法：一切高斯滤波器都是"先把模型近似成仿射、再跑线性卡尔曼滤波"。** 回看所有把后验递归近似成高斯的滤波器，会发现它们*都*分两步走 [S, 2023]：

1.  把运动/观测模型*近似成带加性高斯噪声的仿射模型*——$\mathbf{y}\simeq\mathbf{A}\mathbf{x}+\mathbf{b}+\tilde{\mathbf{e}}$，$\tilde{\mathbf{e}}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Lambda})$；

2.  对这个仿射模型跑*线性*卡尔曼滤波的预测/校正闭式。

第二步对所有滤波器*完全一样*——就是那套线性 KF 公式。既然如此，**不同滤波器的全部差别，只在第一步：怎样把模型线性化**。这正是 [第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 已经点出的*启用型线性化*（enabling linearization，Särkkä 与 Svensson 的说法 [S, 2023]）：这一步近似“启用”了后续的闭式 KF，全书统一用这个译名，源书里出现的 enabling approximation 指的是同一件事。EKF/IEKF 是最简单的例子——它们用一阶泰勒展开做这个仿射近似，区别只在展开点（EKF 取预测均值、IEKF 取迭代逼近的后验众数）。但泰勒并非唯一选择：既然只要一个"带噪声的仿射近似"，我们完全有自由用别的准则去挑 $\mathbf{A},\mathbf{b},\boldsymbol{\Lambda}$。

**统计线性化（SL）：在整条输入分布上最小二乘地拟合仿射。** 最自然的准则是：让仿射近似在*整条输入分布上*平均最准，而不是只在一个点上精确。

<a id="def-sl"></a>

> [!TIP]
> **定义 6.2：统计线性化 SL**
>
> 设 $\mathbf{x},\mathbf{y}$ 为两个随机变量，称 $\mathbf{y}\simeq\mathbf{A}\mathbf{x}+\mathbf{b}$ 为一个*统计线性化*，若 $\mathbf{A},\mathbf{b}$ 选来最小化均方误差
>
>
> <a id="eq-sl-mse"></a>
>
> $$
> \mathrm{MSE}(\mathbf{A},\mathbf{b})=\mathbb{E}\!\left[(\mathbf{y}-\mathbf{A}\mathbf{x}-\mathbf{b})^\top(\mathbf{y}-\mathbf{A}\mathbf{x}-\mathbf{b})\right]. \tag{6.12}
> $$
>

<a id="thm-sl"></a>

> [!WARNING]
> **定理 6.1：SL 的解**
>
> 设 $\boldsymbol{\mu}=\mathbb{E}[\mathbf{x}]$、$\boldsymbol{\Sigma}=\mathrm{Cov}[\mathbf{x}]$、$\boldsymbol{\mu}_y=\mathbb{E}[\mathbf{y}]$、$\boldsymbol{\Sigma}_{xy}=\mathrm{Cov}[\mathbf{x},\mathbf{y}]$。[式 (6.12)](#eq-sl-mse) 的最小值在
>
>
> <a id="eq-sl-solution"></a>
>
> $$
> \mathbf{A}=\boldsymbol{\Sigma}_{xy}^\top\boldsymbol{\Sigma}^{-1},\qquad
>   \mathbf{b}=\boldsymbol{\mu}_y-\mathbf{A}\boldsymbol{\mu} \tag{6.13}
> $$
>
>
> 处取得。当 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 时，SL 给出 $(\mathbf{x},\mathbf{y})$ 的联合高斯近似，其中 $\mathbf{y}$ 的近似协方差为 $\boldsymbol{\Sigma}_{yy}^{\mathrm{SL}}=\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top$。

> [!NOTE]
> **证明**
>
> 把 [式 (6.12)](#eq-sl-mse) 对 $\mathbf{A},\mathbf{b}$ 求导置零。对 $\mathbf{b}$ 求导得 $\mathbf{b}=\boldsymbol{\mu}_y-\mathbf{A}\boldsymbol{\mu}$；回代后对 $\mathbf{A}$ 求导得 $\mathbb{E}[(\mathbf{y}-\mathbf{A}\mathbf{x})(\mathbf{x}-\boldsymbol{\mu})^\top]=\mathbf{0}$，即 $\boldsymbol{\Sigma}_{yx}=\mathbf{A}\boldsymbol{\Sigma}$，故 $\mathbf{A}=\boldsymbol{\Sigma}_{yx}\boldsymbol{\Sigma}^{-1}=\boldsymbol{\Sigma}_{xy}^\top\boldsymbol{\Sigma}^{-1}$。联合高斯近似的协方差 $\mathrm{Cov}[\mathbf{A}\mathbf{x}+\mathbf{b}]=\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top$，互协方差 $\mathrm{Cov}[\mathbf{x},\mathbf{A}\mathbf{x}+\mathbf{b}]=\boldsymbol{\Sigma}\mathbf{A}^\top=\boldsymbol{\Sigma}_{xy}$。0306END

现在把 SL 和上一章的泰勒放在一起，差别一目了然。对可微的 $\mathbf{g}$，高斯随机变量有一条恒等式（Stein 引理的矩阵形式，其证明用 $\partial_{\mathbf{x}}\mathcal{N}(\mathbf{x};\boldsymbol{\mu},\boldsymbol{\Sigma})=-\boldsymbol{\Sigma}^{-1}(\mathbf{x}-\boldsymbol{\mu})\mathcal{N}$ 分部积分即得）：$\mathbb{E}[(\mathbf{x}-\boldsymbol{\mu})\mathbf{g}(\mathbf{x})^\top]=\boldsymbol{\Sigma}\,\mathbb{E}[\mathbf{G}_{\mathbf{x}}(\mathbf{x})]^\top$，其中 $\mathbf{G}_{\mathbf{x}}$ 是 $\mathbf{g}$ 的雅可比。代入 [式 (6.13)](#eq-sl-solution) 得 $\mathbf{A}=\mathbb{E}[\mathbf{G}_{\mathbf{x}}(\mathbf{x})]$。于是

<a id="eq-sl-taylor"></a>

$$
\underbrace{\mathbf{g}(\mathbf{x})\simeq\mathbf{G}_{\mathbf{x}}(\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})+\mathbf{g}(\boldsymbol{\mu})}_{\text{一阶泰勒（EKF）}},
  \qquad
  \underbrace{\mathbf{g}(\mathbf{x})\simeq\mathbb{E}[\mathbf{G}_{\mathbf{x}}(\mathbf{x})](\mathbf{x}-\boldsymbol{\mu})+\mathbb{E}[\mathbf{g}(\mathbf{x})]}_{\text{统计线性化（SL）}}. \tag{6.14}
$$

**泰勒用工作点处的雅可比 $\mathbf{G}_{\mathbf{x}}(\boldsymbol{\mu})$ 与函数值 $\mathbf{g}(\boldsymbol{\mu})$；SL 用它们在整条 $\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 上的*期望*** [S, 2023]。这就是"整条分布过非线性"相对"一个点过非线性"的精确含义：把"在均值处取值"换成"对分布取期望"。SL 因此比泰勒更全局；且它不必真去求雅可比（那些期望本身就是高斯加权积分，可用 [第 6.2 节](#sec-sigma-family) 的求积规则算），故也免解析导数。

> [!NOTE]
> **注**
>
> **SL 会低估协方差.**把 [定理 6.1](#thm-sl) 用到 $\mathbf{y}=\mathbf{g}(\mathbf{x})+\mathbf{q}$（$\mathbf{q}\sim\mathcal{N}(\mathbf{0},\mathbf{Q})$），SL 给出的 $\boldsymbol{\mu}_y,\boldsymbol{\Sigma}_{xy}$ 与[第 6.2 节](#sec-sigma-family) 矩匹配的一致，但输出协方差 $\boldsymbol{\Sigma}_{yy}^{\mathrm{SL}}=\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top+\mathbf{Q}$ 恒有 $\boldsymbol{\Sigma}_{yy}^{\mathrm{SL}}\le\boldsymbol{\Sigma}_{yy}^{\text{矩匹配}}$——因为 SL 是*确定性*近似（没有为"把 $\mathbf{g}$ 硬拗成仿射"付出的误差留位置），会*过自信* [S, 2023]。这个缺陷正是下面 SLR 要补的。

**统计线性回归（SLR）：给仿射近似配上"线性化误差"这一噪声项。** SL 的病根是它假装 $\mathbf{y}$ 与 $\mathbf{x}$ 之间是*无噪声*的仿射关系。可即便真关系 $\mathbf{y}=\mathbf{g}(\mathbf{x})$ 是确定性的，"把它拗成仿射"这件事本身就引入了误差——诚实的做法是把这份误差显式记成一个噪声项。这就是**统计线性回归**。

<a id="def-slr"></a>

> [!TIP]
> **定义 6.3：统计线性回归 SLR**
>
> 设 $\mathbf{x},\mathbf{y}$ 为两个随机变量，称 $\mathbf{y}\simeq\mathbf{A}\mathbf{x}+\mathbf{b}+\tilde{\mathbf{e}}$、$\tilde{\mathbf{e}}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Lambda})$ 为一个*统计线性回归*，若 $\mathbf{A},\mathbf{b}$ 仍按 [式 (6.12)](#eq-sl-mse) 最小化 MSE 选取，而噪声协方差取为近似误差的协方差
>
>
> <a id="eq-slr-Lambda-def"></a>
>
> $$
> \boldsymbol{\Lambda}=\mathbb{E}\!\left[(\mathbf{y}-\mathbf{A}\mathbf{x}-\mathbf{b})(\mathbf{y}-\mathbf{A}\mathbf{x}-\mathbf{b})^\top\right]. \tag{6.15}
> $$
>

<a id="thm-slr"></a>

> [!WARNING]
> **定理 6.2：SLR 的解**
>
> 记 $\boldsymbol{\mu}=\mathbb{E}[\mathbf{x}]$、$\boldsymbol{\Sigma}=\mathrm{Cov}[\mathbf{x}]$、$\boldsymbol{\mu}_y=\mathbb{E}[\mathbf{y}]$、$\boldsymbol{\Sigma}_{yy}=\mathrm{Cov}[\mathbf{y}]$、$\boldsymbol{\Sigma}_{xy}=\mathrm{Cov}[\mathbf{x},\mathbf{y}]$，则 SLR 的参数为
>
>
> <a id="eq-slr-solution"></a>
>
> $$
> \mathbf{A}=\boldsymbol{\Sigma}_{xy}^\top\boldsymbol{\Sigma}^{-1},\qquad
>   \mathbf{b}=\boldsymbol{\mu}_y-\mathbf{A}\boldsymbol{\mu},\qquad
>   \boldsymbol{\Lambda}=\boldsymbol{\Sigma}_{yy}-\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top, \tag{6.16}
> $$
>
>
> 且当 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 时，它给出的 $(\mathbf{x},\mathbf{y})$ 联合高斯近似
>
>
> <a id="eq-slr-joint"></a>
>
> $$
> \begin{pmatrix}\mathbf{x}\\\mathbf{y}\end{pmatrix}\sim
>   \mathcal{N}\!\left(\begin{pmatrix}\boldsymbol{\mu}\\\boldsymbol{\mu}_y\end{pmatrix},
>   \begin{pmatrix}\boldsymbol{\Sigma}&\boldsymbol{\Sigma}_{xy}\\\boldsymbol{\Sigma}_{xy}^\top&\boldsymbol{\Sigma}_{yy}\end{pmatrix}\right) \tag{6.17}
> $$
>
>
> 的前两阶矩*精确复现*原联合分布的前两阶矩。

> [!NOTE]
> **证明**
>
> $\mathbf{A},\mathbf{b}$ 与 SL 同（[定理 6.1](#thm-sl)）。$\boldsymbol{\Lambda}$ 由定义 [式 (6.15)](#eq-slr-Lambda-def) 展开：$\boldsymbol{\Lambda}=\mathrm{Cov}[\mathbf{y}-\mathbf{A}\mathbf{x}]=\boldsymbol{\Sigma}_{yy}+\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top-\mathbf{A}\boldsymbol{\Sigma}_{xy}-\boldsymbol{\Sigma}_{xy}^\top\mathbf{A}^\top$；代 $\boldsymbol{\Sigma}_{xy}=\boldsymbol{\Sigma}\mathbf{A}^\top$ 得 $\boldsymbol{\Lambda}=\boldsymbol{\Sigma}_{yy}-\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top$。于是 $\mathbf{A}\mathbf{x}+\mathbf{b}+\tilde{\mathbf{e}}$ 的均值为 $\mathbf{A}\boldsymbol{\mu}+\mathbf{b}=\boldsymbol{\mu}_y$、协方差为 $\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top+\boldsymbol{\Lambda}=\boldsymbol{\Sigma}_{yy}$、与 $\mathbf{x}$ 的互协方差为 $\boldsymbol{\Sigma}\mathbf{A}^\top=\boldsymbol{\Sigma}_{xy}$，正是 [式 (6.17)](#eq-slr-joint)。0346END

SLR 与 SL 的 $\mathbf{A},\mathbf{b}$ 相同，只多了噪声项 $\tilde{\mathbf{e}}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Lambda})$。而这一项 $\boldsymbol{\Lambda}=\boldsymbol{\Sigma}_{yy}-\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top\ge\mathbf{0}$，恰好是"把 $\mathbf{g}$ 拗成仿射所丢失的那部分协方差"——把它加回来，SLR 就不再过自信，且如 [式 (6.17)](#eq-slr-joint) 所示，*精确匹配了原联合分布的前两阶矩*。这一步补噪声看似平凡，却是本章的枢纽——因为它让 SLR 与矩匹配严丝合缝地对上了号。

<a id="prop-slr-momentmatch"></a>

> [!NOTE]
> **命题 6.3：显式串联：先验 SLR $\equiv$ 矩匹配，故 UKF/CKF/GHKF 都在做 SLR**
>
> 对加性变换 $\mathbf{y}=\mathbf{g}(\mathbf{x})+\mathbf{q}$、$\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$、$\mathbf{q}\sim\mathcal{N}(\mathbf{0},\mathbf{Q})$，SLR 所用的三个矩
>
>
> <a id="eq-slr-moments"></a>
>
> $$
> \begin{align*}
> \boldsymbol{\mu}_y&=\int\mathbf{g}(\mathbf{x})\,\mathcal{N}(\mathbf{x};\boldsymbol{\mu},\boldsymbol{\Sigma})\,\mathrm{d}\mathbf{x}, \\
> \boldsymbol{\Sigma}_{xy}&=\int(\mathbf{x}-\boldsymbol{\mu})(\mathbf{g}(\mathbf{x})-\boldsymbol{\mu}_y)^\top\mathcal{N}(\mathbf{x};\boldsymbol{\mu},\boldsymbol{\Sigma})\,\mathrm{d}\mathbf{x}, \tag{6.18} \\
> \boldsymbol{\Sigma}_{yy}&=\int(\mathbf{g}(\mathbf{x})-\boldsymbol{\mu}_y)(\mathbf{g}(\mathbf{x})-\boldsymbol{\mu}_y)^\top\mathcal{N}(\mathbf{x};\boldsymbol{\mu},\boldsymbol{\Sigma})\,\mathrm{d}\mathbf{x}+\mathbf{Q},
> \end{align*}
> $$
>
>
> 与广义高斯滤波（[命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf)）矩匹配用的积分*逐字相同*。因此，把 SLR 得到的仿射模型代入线性 KF，所得滤波器与直接对这三个矩跑广义高斯滤波*完全恒等* [S, 2023]。

> [!NOTE]
> **证明**
>
> 把 [式 (6.16)](#eq-slr-solution) 代入线性 KF 的校正式：增益 $\mathbf{K}=\boldsymbol{\Sigma}\mathbf{A}^\top(\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top+\boldsymbol{\Lambda})^{-1}$。由 $\boldsymbol{\Sigma}\mathbf{A}^\top=\boldsymbol{\Sigma}_{xy}$ 与 $\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top+\boldsymbol{\Lambda}=\boldsymbol{\Sigma}_{yy}$（[定理 6.2](#thm-slr)），立得 $\mathbf{K}=\boldsymbol{\Sigma}_{xy}\boldsymbol{\Sigma}_{yy}^{-1}$，均值更新 $\hat{\mathbf{x}}=\boldsymbol{\mu}+\mathbf{K}(\mathbf{z}-\boldsymbol{\mu}_y)$、协方差更新 $\hat{\mathbf{P}}=\boldsymbol{\Sigma}-\mathbf{K}\boldsymbol{\Sigma}_{yy}\mathbf{K}^\top$——与 [命题 5.2](05_线性化路线：从EKF到迭代与流形IEKF.md#prop-ggf) 的校正式一字不差。而 [式 (6.18)](#eq-slr-moments) 的积分即 [式 (6.2)](#eq-ut-recombine) 所重组的矩。0361END

对这种加性模型要留意一处记账：$\boldsymbol{\Sigma}_{yy}$ 已含观测噪声 $\mathbf{Q}$，所以 [式 (6.16)](#eq-slr-solution) 的 $\boldsymbol{\Lambda}=\boldsymbol{\Omega}+\mathbf{Q}$，其中 $\boldsymbol{\Omega}=\mathrm{Cov}[\mathbf{g}(\mathbf{x})]-\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top$ 才是“把 $\mathbf{g}$ 拗成仿射所丢失的那部分”，$\mathbf{Q}$ 是观测本身的噪声。比较线性化好坏时看的是 $\boldsymbol{\Omega}$。

这条命题一举把 [第 6.2 节](#sec-sigma-family) 那"一袋技巧"收成同一件事的不同侧面。请读者停下来体会它的分量：

- **殊途同归——整族都是 SLR**。UKF、CKF、GHKF、乃至上一章的 EKF，全是同一个 SLR 母问题在"如何估计那三个矩（即那个最优仿射近似的期望）"上的不同实例：用*解析梯度*估 $\Rightarrow$ 泰勒 $\Rightarrow$ EKF（严格说，泰勒/EKF 只在 $\boldsymbol{\Sigma}\to\mathbf{0}$ 的极限下才与 SLR 重合，见下一条）；用*确定性求积点*估 $\Rightarrow$ 无迹/容积/高斯–厄米 $\Rightarrow$ UKF/CKF/GHKF；用*蒙特卡洛样本*估 $\Rightarrow$ 蒙特卡洛卡尔曼滤波 [S, 2023]。它们的"选点/求积"之别，只是估同一批积分的手段之别。历史上 UKF 先由 Julier 提出、随后 Lefebvre 等（2002）用 SLR 重新推导 [Lefebvre et al., 2002]，正说明了这一点：矩匹配与统计线性化，本是同一枚硬币的两面。

- **泰勒是 SLR 的确定性退化**。当输入协方差 $\boldsymbol{\Sigma}\to\mathbf{0}$，"对分布取期望"退化为"在均值处取值"，SL/SLR 都收敛到无噪声的一阶泰勒 $\mathbf{y}\approx\mathbf{g}(\boldsymbol{\mu})+\mathbf{G}_{\mathbf{x}}(\boldsymbol{\mu})(\mathbf{x}-\boldsymbol{\mu})$。故 EKF 是 SLR 在"分布窄到一个点"时的极限。

- **SLR 的额外收获不在算法、在视角**。既然 SLR 滤波器与广义高斯滤波恒等，纯从"能算出什么"看，SLR 没带来新滤波器。它带来的是一个*统一的描述*——把所有高斯滤波器都看成"对状态空间模型的某种线性化"——以及由这个视角长出的**新自由度**：既然线性化只是"在某个分布下求最优仿射近似"，那*在哪个分布下求*就成了可调的一维。下一节就拧动这一维。

<a id="sec-plf"></a>
## 后验线性化：把线性化点从先验迭代到后验
[命题 6.3](#prop-slr-momentmatch) 里有一个被默默用掉、却大可质疑的选择：SLR 是在 $\mathbf{x}$ 的*先验（预测）*分布 $\mathcal{N}(\check{\mathbf{x}}_k,\check{\mathbf{P}}_k)$ 下求那个最优仿射近似的。这在没看观测时是对的——那时我们对 $\mathbf{x}$ 的全部信念就是先验。可校正的*目的*恰恰是"看了观测之后更新信念"：一旦拿到观测 $\mathbf{z}_k$，$\mathbf{x}$ 的后验往往集中到与先验不同的地方、且窄得多。既然线性化是为了算后验，为什么要在 $\mathbf{x}$ *已经不太可能待着*的先验上求这个线性化？把仿射近似做得"在后验的支撑集上最准"，岂不更合理？这就是**后验线性化**的全部动机——它是上一节那个新自由度最有价值的一次拧动。

**广义 SLR：把线性化分布解耦出来。** 先把"在哪个分布下线性化"显式地拎成一个自由参数。

<a id="def-gslr"></a>

> [!TIP]
> **定义 6.4：广义统计线性回归 GSLR**
>
> 设 $\pi(\mathbf{x})$ 为任意*线性化分布*。称 $\mathbf{y}\simeq\mathbf{A}\mathbf{x}+\mathbf{b}+\tilde{\mathbf{e}}$、$\tilde{\mathbf{e}}\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Lambda})$ 为关于 $\pi$ 的*广义统计线性回归*，若 $\mathbf{A},\mathbf{b}$ 最小化在 $\pi$ 下取期望的 MSE、且 $\boldsymbol{\Lambda}$ 为在 $\pi$ 下的近似误差协方差。记 $\pi$ 下的矩为 $\boldsymbol{\mu}_\pi,\boldsymbol{\Sigma}_\pi,\boldsymbol{\mu}_{y,\pi},\boldsymbol{\Sigma}_{yy,\pi},\boldsymbol{\Sigma}_{xy,\pi}$，则
>
>
> <a id="eq-gslr-solution"></a>
>
> $$
> \mathbf{A}=\boldsymbol{\Sigma}_{xy,\pi}^\top\boldsymbol{\Sigma}_\pi^{-1},\qquad
>   \mathbf{b}=\boldsymbol{\mu}_{y,\pi}-\mathbf{A}\boldsymbol{\mu}_\pi,\qquad
>   \boldsymbol{\Lambda}=\boldsymbol{\Sigma}_{yy,\pi}-\mathbf{A}\boldsymbol{\Sigma}_\pi\mathbf{A}^\top. \tag{6.19}
> $$
>

关键在于：当线性化分布 $\pi(\mathbf{x})$ *不同于* $\mathbf{x}$ 自身的分布时，广义 SLR **不再退回矩匹配**——因为 [式 (6.19)](#eq-gslr-solution) 的矩是在 $\pi$ 下算的、而不是在 $\mathbf{x}$ 的真实分布下算的（读者可验证：$\pi$ 取 $\mathbf{x}$ 的真实分布时，[式 (6.19)](#eq-gslr-solution) 恰好退回 [式 (6.16)](#eq-slr-solution)）。这正是我们要的松绑：先验 SLR 是 $\pi=$ 先验的特例，而我们真正想要的是 $\pi=$ 后验。

<a id="def-posterior-lin"></a>

> [!TIP]
> **定义 6.5：后验线性化 PL**
>
> 设观测 $\mathbf{z}$ 导出后验 $p(\mathbf{x}\mid\mathbf{z})$。取线性化分布 $\pi(\mathbf{x})=p(\mathbf{x}\mid\mathbf{z})$、按 [定义 6.4](#def-gslr) 做广义 SLR，称为*后验线性化*（posterior linearization, PL） [S, 2023; Garc'i, 2015]。相应地，$\pi=$ 先验的 SLR 称*先验 SLR*。

**线性化点与后验互为前提，用迭代解开。** 后验线性化有一个显眼的循环依赖：要在后验上线性化，得先有后验；可算后验又正是线性化要帮我们做的事。上一章的 IEKF 早已遇到过同一个循环，并给出了破局之道——**迭代**：不必一步到位，只要每次都用*当前手上最好的后验近似*去线性化，再用线性化的模型更新出一个更好的后验近似，如此往复。这就是*迭代后验线性化*（iterated posterior linearization, IPL） [S, 2023]。

<a id="algo-ipl"></a>

> [!NOTE]
> **算法 6.3：迭代后验线性化 IPL**
>
> 给定加性模型 $\mathbf{y}=\mathbf{g}(\mathbf{x})+\mathbf{q}$、$\mathbf{q}\sim\mathcal{N}(\mathbf{0},\mathbf{Q})$、先验 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 与观测 $\mathbf{z}$：
>
> 1.  **初始化**：$\mathbf{m}^{(0)}=\boldsymbol{\mu}$、$\mathbf{P}^{(0)}=\boldsymbol{\Sigma}$（首轮的最好后验近似就是先验）。
>
> 2.  **对 $i=1,2,3,\dots$**：
>
>     1.  **线性化**：在*当前后验近似* $\mathcal{N}(\mathbf{m}^{(i-1)},\mathbf{P}^{(i-1)})$ 下做广义 SLR，按 [式 (6.19)](#eq-gslr-solution) 求 $\mathbf{A}^{(i)},\mathbf{b}^{(i)},\boldsymbol{\Lambda}^{(i)}$（其矩在 $\mathcal{N}(\mathbf{m}^{(i-1)},\mathbf{P}^{(i-1)})$ 下算）。
>
>     2.  **更新**：*始终用原先验* $\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 配最新线性化模型 $\mathbf{y}\simeq\mathbf{A}^{(i)}\mathbf{x}+\mathbf{b}^{(i)}+\tilde{\mathbf{e}}$ 做一次线性 KF 校正
>
>
> <a id="eq-ipl-update"></a>
>
> $$
> \begin{aligned}
>         \boldsymbol{\mu}^{(i)}&=\mathbf{A}^{(i)}\boldsymbol{\mu}+\mathbf{b}^{(i)},\quad
>         \mathbf{S}^{(i)}=\mathbf{A}^{(i)}\boldsymbol{\Sigma}(\mathbf{A}^{(i)})^\top+\boldsymbol{\Lambda}^{(i)},\quad
>         \mathbf{K}^{(i)}=\boldsymbol{\Sigma}(\mathbf{A}^{(i)})^\top(\mathbf{S}^{(i)})^{-1},\\
>         \mathbf{m}^{(i)}&=\boldsymbol{\mu}+\mathbf{K}^{(i)}(\mathbf{z}-\boldsymbol{\mu}^{(i)}),\quad
>         \mathbf{P}^{(i)}=\boldsymbol{\Sigma}-\mathbf{K}^{(i)}\mathbf{S}^{(i)}(\mathbf{K}^{(i)})^\top.
>       \end{aligned} \tag{6.20}
> $$
>
>
> 3.  **收敛后**取 $\hat{\mathbf{x}}=\mathbf{m}^{(i)}$、$\hat{\mathbf{P}}=\mathbf{P}^{(i)}$。

两处细节值得点破。其一，更新步 [式 (6.20)](#eq-ipl-update) 里被"卡尔曼更新"的*始终是原先验* $\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$——最新后验近似 $\mathcal{N}(\mathbf{m}^{(i-1)},\mathbf{P}^{(i-1)})$ 只用来*线性化模型*，不进更新式；否则会把观测信息重复吸收。其二，首轮 $i=1$ 用先验线性化、其结果与矩匹配（先验 SLR）一致，故 **IPL 的第一次迭代就是普通 UKF/CKF 那一步**；后续迭代才把线性化点逐步挪向后验。

**贯穿例：一个能手算的 $x^3$。** BFS 给了一个可复算的一维例子，把先验 SLR 与后验 SLR 的差别看得一清二楚 [S, 2023]。取先验 $x\sim\mathcal{N}(1,0.1)$、观测模型 $y=x^3+q$、$q\sim\mathcal{N}(0,0.1)$，并设我们观测到 $y=5$。

- **先验 SLR**（$=$ 矩匹配 $=$ UKF 那一步）在先验均值 $x=1$ 附近把 $x^3$ 拟合成仿射，线性化误差 $\Omega=\Lambda-Q$ 的标准差 $\sqrt{\Omega}\simeq0.43$；

- 观测 $y=5$ 把*后验*拉到 $x\simeq1.7$ 附近，且比先验窄得多。**后验 SLR**（PL）改在 $x\simeq1.7$ 处拟合，那里 $x^3$ 更接近仿射，线性化误差骤降到 $\sqrt{\Omega}\simeq0.01$（$\Lambda$ 则降到观测噪声本身的 $Q=0.1$ 附近）。

- 结果：后验 SLR 算出的后验密度与*真*后验几乎重合，而先验 SLR 的后验方差偏大、均值也偏。

把 IPL 跑起来（[算法 6.3](#algo-ipl)）：第一次迭代给出与先验 SLR 相同的结果；第二次迭代后已相当准；第三次迭代后就难以和真后验区分了 [S, 2023]。这就是"迭代把线性化点挪到后验"带来的实打实的精度。

**IPLF：把 IPL 放进滤波器的校正步。** 把 IPL 用作滤波器的校正即得*迭代后验线性化滤波*（IPLF）：预测步与普通高斯滤波（[算法 6.1](#algo-ukf-predict)）一样，校正步换成 IPL 迭代。

<a id="algo-iplf"></a>

> [!NOTE]
> **算法 6.4：迭代后验线性化滤波 IPLF**
>
> 加性噪声模型的 IPLF：
>
> - **预测**：同 [算法 6.1](#algo-ukf-predict)，得 $\check{\mathbf{x}}_k,\check{\mathbf{P}}_k$。
>
> - **校正**：以预测密度 $\mathbf{m}_k^{(0)}=\check{\mathbf{x}}_k,\mathbf{P}_k^{(0)}=\check{\mathbf{P}}_k$ 起，按 [算法 6.3](#algo-ipl) 迭代——每轮在 $\mathcal{N}(\mathbf{m}_k^{(i-1)},\mathbf{P}_k^{(i-1)})$ 下对观测模型 $\mathbf{h}$ 做广义 SLR（三个矩用 [第 6.2 节](#sec-sigma-family) 的 sigma 点/容积规则数值算），再用 [式 (6.20)](#eq-ipl-update)（其中先验换成预测密度 $\check{\mathbf{x}}_k,\check{\mathbf{P}}_k$）更新，直至 $\mathbf{m}_k^{(i)}$ 收敛，取 $\hat{\mathbf{x}}_k,\hat{\mathbf{P}}_k$。
>
> 非加性噪声与一般条件分布模型只需改动三个矩的算法、其余不变 [S, 2023]。

> [!TIP]
> **洞见**
>
> **给现有洞察一个名字：先验 vs 后验统计线性化.**这枚种子读者其实已经见过一次：[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 在 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey) 之后指出，把迭代 EKF 里的解析线性化换成 sigma 点，就得到迭代 sigma 点滤波（ISPKF），二者*对偶*——一个趋后验的*众数*、一个趋后验的*均值*。当时只说了这层对偶，没有给它一个统一的名字。（把这层对偶变成一张带数字的三方对照表——GVI、MAP/IEKF、ISPKF 在同一个一维立体相机例上各算一遍——要到 [第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 才做；本章不搬那张表。）现在这枚种子有了统一的名字与框架：**先验 SLR $\to$ 后验 SLR（PL）$\to$ 迭代版 IPLF**，正是"把线性化分布从先验换到后验"的一般化。三组"先验/后验"配对整齐并列，读者宜一并记住：
>
> | 线性化手段 | 在先验处（单步） | 迭代到后验处 |
> |:---|:---|:---|
> | 一阶泰勒（解析梯度） | EKF | IEKF（趋众数/MAP，[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md)） |
> | sigma 点 / 矩匹配 | UKF/CKF/GHKF | IPLF（趋后验，本节）；ISPKF（[第 5 章](05_线性化路线：从EKF到迭代与流形IEKF.md) 引入，那里称“迭代 sigma 点滤波”） |
> | 统计线性回归（一般） | 先验 SLR $\equiv$ 矩匹配 | 后验 SLR（PL）$\to$ IPL/IPLF |
>
> 它们是同一条脊柱：*用当前最好的后验去决定在哪里线性化*。SER2 的高斯变分推断（GVI）把后验 SLR 又叫作"后验统计线性化"、把 ISPKF 叫"先验统计线性化"，是同一图像的变分表述——其完整处理见 [第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md)，本章只建立这层对应、不搬其正文。

至此，第二条路线（矩匹配/统计线性化）已经走完，并且已经和第一条路线（线性化/IEKF）在"迭代到后验"这件事上握了手。但握手背后其实藏着一个更深的等价——IEKF 用泰勒、IPLF 用 SLR，两者迭代的*目标*是不是同一个？下一节回答这个问题，并把它接到后面变分与优化的路线上。

<a id="sec-linearization-optimality"></a>
## 线性化的最优性：三条路径为何会师
我们一路见了好几种线性化：泰勒（确定性、局部）、SL/SLR（在某分布上最优）、迭代后验线性化。它们各自"最优"在什么意义下？把这个问题问清楚，三条看似血统不同的路径就会在同一处会师。这一节是*埋点*——把等价关系立起来，完整的三路径对照表留到后面的变分与优化前沿章（[第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md)）收口。

- **泰勒**：在工作点 $\boldsymbol{\mu}$ 处*无穷小邻域*内最优——它在该点精确，离开则误差随距离迅速增大。

- **统计线性化 SL**：在均方误差意义下、对整条 $\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 最优（[式 (6.12)](#eq-sl-mse)）；比泰勒不那么局部。$\boldsymbol{\Sigma}\to\mathbf{0}$ 时退回泰勒。

- **统计线性回归 SLR**：[第 6.3 节](#sec-slr) 里 SLR 是按"匹配 $(\mathbf{x},\mathbf{y})$ 的矩"来定的。但它其实还最小化一个*信息论*判据。注意 $\mathbf{y}=\mathbf{g}(\mathbf{x})+\mathbf{q}$ 与其仿射近似分别对应条件分布 $p(\mathbf{y}\mid\mathbf{x})=\mathcal{N}(\mathbf{y};\mathbf{g}(\mathbf{x}),\mathbf{Q})$ 与 $q(\mathbf{y}\mid\mathbf{x})=\mathcal{N}(\mathbf{y};\mathbf{A}\mathbf{x}+\mathbf{b},\boldsymbol{\Lambda})$；它们的 KL 散度对 $\mathbf{x}\sim\mathcal{N}(\boldsymbol{\mu},\boldsymbol{\Sigma})$ 取期望，得判据

  <a id="eq-slr-mkl"></a>

  $$
  \mathrm{MKL}(\mathbf{A},\mathbf{b},\boldsymbol{\Lambda})
      =\mathbb{E}_{\mathbf{x}}\!\big[\mathrm{KL}\!\left(p(\mathbf{y}\mid\mathbf{x})\,\|\,q(\mathbf{y}\mid\mathbf{x})\right)\big], \tag{6.21}
  $$

  可证 SLR 的解 [式 (6.16)](#eq-slr-solution) 正是 [式 (6.21)](#eq-slr-mkl) 的最小值点 [S, 2023]。广义 SLR 最小化的是同一判据、只把 $\mathbf{x}$ 的分布换成 $\pi$；**后验线性化就是取 $\pi=$ 后验**——它在"后验支撑集上，仿射近似的条件分布与真条件分布的 KL 最小"这个意义下最优，从而后验均值/协方差与真后验匹配（至沿途的高斯近似）。

- **IEKF 是后验线性化的泰勒版**。如果把 IPL 里那三个矩不用高斯积分、而用*当前猜测点处的一阶泰勒*去近似，迭代就退化为高斯牛顿法——而这正是 IEKF 的本体（IEKF $=$ 单时刻的高斯牛顿，其证明见 [定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)）。反过来说，IEKF 就是"在 MAP 估计处做泰勒展开"的后验线性化 [S, 2023]。

> [!TIP]
> **洞见**
>
> **本质收敛：三条数学血统不同的路径，指向同一件事。**到这里，三条看似无关的路线其实在做同一件事——*反复改进线性化点，直到它落在后验上*：
>
> - **矩匹配 / 统计线性回归**（本章）：迭代后验线性化 IPLF，在后验下做 SLR；
>
> - **变分推断**（[第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 的 GVI/ESGVI）：最小化对后验的 KL，即最小化 [式 (6.21)](#eq-slr-mkl) 的变分版；
>
> - **高斯牛顿 / 批量优化**（[第 12 章](12_批量非线性最小二乘与因子图优化.md) 与 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)）：在 MAP 点迭代重线性化，即 IEKF/IEKS。
>
> 当后验近高斯、且方差不大时，这三者收敛到*同一个解*——因为此时矩匹配的积分、变分的期望、与泰勒展开三者重合。它们的差别只在"用什么手段估那个线性化"（求积 / 变分 / 梯度），而追求的目标——把线性化点迭代到后验——是一个。本章在此*埋点*；三路径的逐项对照与统一证明，留到 [第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 收口。

<a id="sec-srukf-panorama"></a>
## 平方根与信息形式的 sigma 点版；Kalman 族全景
本节做两件事：(i) 把 [第 3.3 节](03_卡尔曼滤波与RTS平滑.md#sec-kf) 提过的*平方根滤波*思想（SRIF/UD）补到*sigma 点*族——**平方根 UKF**（SR-UKF），它是 UKF/CKF 长时间运行仍保持协方差正定的工程必备；(ii) 给出贯通本卷的**Kalman 族全景对比表**与"四正交坐标轴"总览，把线性 KF$\to$非线性$\to$流形$\to$迭代/平滑$\to$非高斯这一整族用一张图组织起来。本节是一份供选型与检索用的小结，不引入新方法，读者可按需查阅。

**平方根 UKF：传播 Cholesky 因子而非协方差本身。** UKF/CKF 每步要 $\mathbf{L}=\mathrm{chol}(\boldsymbol{\Sigma})$。$\boldsymbol{\Sigma}$ 理论上半正定，但因 (a) 浮点累积、(b) [式 (6.10)](#eq-sut-weights) 的 $W_0^c$ 可能为负、(c) 校正减法 $\hat{\boldsymbol{\Sigma}}=\check{\boldsymbol{\Sigma}}-\mathbf{K}\boldsymbol{\Sigma}_{yy}\mathbf{K}^\top$ 破坏正定，实际系统中 Cholesky 常在运行数分钟后失败（与 [第 3.3 节](03_卡尔曼滤波与RTS平滑.md#sec-kf) 数值陷阱同根）。救援手段由轻到重：Joseph 形式校正、改 $\mathbf{L}\mathbf{D}\mathbf{L}^\top$/特征分解容忍半正定、每步对称化 $\boldsymbol{\Sigma}\leftarrow\tfrac12(\boldsymbol{\Sigma}+\boldsymbol{\Sigma}^\top)$、加对角抖动 $\boldsymbol{\Sigma}\leftarrow\boldsymbol{\Sigma}+\varepsilon\mathbf{I}$；而*从根本上*解决的是 SR-UKF [van der Merwe, 2004]——**全程只存并传播平方根因子 $\mathbf{S}$（$\boldsymbol{\Sigma}=\mathbf{S}\mathbf{S}^\top$），不存 $\boldsymbol{\Sigma}$**。sigma 点直接用 $\mathbf{S}$ 生成；协方差更新改用两件数值线性代数原语：

- **QR 分解**把各 sigma 点偏差列拼成的矩阵正交三角化，得预测平方根因子的转置

  <a id="eq-srukf-qr"></a>

  $$
  \check{\mathbf{S}}_k=\mathrm{qr}\Big\{\big[\sqrt{W_1^c}\,(\check{\boldsymbol{\mathcal{X}}}_{k,1}-\check{\mathbf{x}}_k)\ \cdots\ \sqrt{W_{2n}^c}\,(\check{\boldsymbol{\mathcal{X}}}_{k,2n}-\check{\mathbf{x}}_k)\ \ \sqrt{\boldsymbol{\Sigma}_{\mathbf{w}}}\big]\Big\}, \tag{6.22}
  $$

  （记号 $\mathrm{qr}\{\cdot\}$ 取 QR 分解的上三角因子 $\mathbf{R}$ 的转置作下三角平方根因子）；

- **Cholesky 秩一更新/降秩**（数值线性代数里的标准原语，通称 `cholupdate`：已知 $\mathbf{S}\mathbf{S}^\top=\mathbf{A}$，要求 $\mathbf{A}\pm\mathbf{v}\mathbf{v}^\top$ 的 Cholesky 因子时，不必重新分解，用一串 Givens 旋转逐列修正 $\mathbf{S}$ 即可，代价 $O(n^2)$ 而非 $O(n^3)$；取加号称 update、取减号称 downdate，后者在 $\mathbf{A}-\mathbf{v}\mathbf{v}^\top$ 不再正定时会失败，这一点正好用作数值健康的报警）处理中心点贡献——$W_0^c>0$ 时作 update、$W_0^c<0$ 时作 downdate，从而即便中心权为负也*在因子层面*保持数值稳定（这正是 SR-UKF 优于普通 UKF 之处）。

SR-UKF 与普通 UKF 数学上等价、复杂度同为 $O(n^3)$，但条件数减半（对因子操作把 $\kappa(\boldsymbol{\Sigma})$ 开方回 $\kappa(\mathbf{S})$，理由同 [第 3.3 节](03_卡尔曼滤波与RTS平滑.md#sec-kf) 平方根滤波段与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 $\sqrt{}$SAM）。CKF 同理有平方根版（SR-CKF）。

**Kalman 族全景：四条正交坐标轴。** 把整族方法摆在一起，会发现它由**四条正交坐标轴**生成 [Barfoot, 2024]：

1.  **先验/后验高斯假设**——高斯（KF 族）还是非高斯（粒子滤波、直方图，[算法 7.2](07_样本表示：粒子滤波与粒子平滑.md#algo-pf)）；

2.  **线性化策略**——精确（线性 KF）、一阶泰勒（EKF）、sigma/容积/高斯–厄米点（UKF/CKF/GHKF，[表 6.1](#tab-gauss-quadrature)）、统计线性回归（SLR，[第 6.3 节](#sec-slr)）；

3.  **状态空间几何**——欧氏 $\mathbb{R}^n$（KF/EKF/UKF）还是流形/李群（ESKF 见 [第 9 章](09_误差状态卡尔曼滤波.md)；InEKF、IKFoM 与整个流形滤波族见 [第 10 章](10_不变卡尔曼滤波与流形滤波族.md)，其一段话概览是 [第 9 章](09_误差状态卡尔曼滤波.md) 的 [论文 9.1](09_误差状态卡尔曼滤波.md#paper-inekf)）；

4.  **迭代/平滑维度**——单步、迭代（IEKF/ISPKF/IPLF，[定理 5.1](05_线性化路线：从EKF到迭代与流形IEKF.md#thm-bell-cathey)、[第 6.4 节](#sec-plf)）、平滑（RTS/EKS/UKS/CKS，[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)）、窗口/全图（SWF/MHE/BA）。

任一具体滤波器就是这四轴上各取一个坐标的组合；沿"几何精致度"（欧氏$\to$流形$\to$不变/等变）与"计算策略"（单步$\to$迭代$\to$平滑$\to$联合 MAP）两个方向，*精度与一致性单调上升、实现复杂度与算力也单调上升*——工程选型即在此二维上找帕累托最优。

<a id="tab-kalman-panorama"></a>

*表 6.2：Kalman 族全景对比（按"线性$\to$非线性欧氏$\to$流形$\to$迭代/平滑$\to$非高斯"排列；本书右扰动为主，左扰动来源已注明转换）*

| 方法 | 误差/几何 | 系统假设 | 过非线性 | 精度阶 | 迭代/平滑 | 一致性 |
|:---|:---|:---|:---|:---|:---|:---|
| KF | 加性 $\mathbb{R}^n$ | 线性高斯 | 无 | 精确 | 单步 | 天然 |
| 信息滤波 IF | 加性（对偶） | 线性高斯 | 无 | 精确 | 单步 | 同 KF |
| SR-KF（Bierman/UD） | 加性 $\mathbb{R}^n$ | 线性高斯 | 无 | 精确 | 单步 | 天然（数值更稳） |
| EKF | 加性 $\mathbb{R}^n$ | 非线性高斯 | 一阶泰勒 | $1$ | 单步 | 伪观测，需 FEJ |
| 二阶 EKF | 加性 $\mathbb{R}^n$ | 非线性 | 二阶泰勒 | $2$ | 单步 | 同 EKF |
| IEKF | 加性 $\mathbb{R}^n$ | 非线性 | 一阶泰勒迭代 | $1$（GN） | 迭代 | 同 EKF |
| UKF / Scaled UT | 加性 $\mathbb{R}^n$ | 非线性高斯 | 无迹 $2n+1$ 点 | 均值 $3$/协方差 $2$ | 单步 | 无 |
| SR-UKF | 加性 $\mathbb{R}^n$ | 非线性 | 无迹 $+$ Cholesky 更新 | 同 UKF | 单步 | 数值稳定 |
| CKF | 加性 $\mathbb{R}^n$ | 非线性 | 三阶容积 $2n$ 点 | $3$ | 单步 | 无（权全正） |
| GHKF($m$) | 加性 $\mathbb{R}^n$（低维） | 非线性 | 高斯–厄米 $m^n$ | $2m-1$ | 单步 | 无（维度灾难） |
| ISPKF | 加性 $\mathbb{R}^n$ | 强非线性 | 无迹 $+$ GN | 收敛到*均值* | 迭代 | 无 |
| IPLF | 加性 $\mathbb{R}^n$ | 强非线性 | SLR $+$ 后验线性化 | 收敛到*后验* | 迭代 | 较 UKF 好 |
| MEKF | 乘性 $\mathrm{SO}(3)$ | 非线性 $+$ 姿态 | 一阶（切空间） | $1$ | 单步 | 较好 |
| ESKF | 误差态 $\mathrm{SE}(3)$ | 非线性 $+$ 流形 | 一阶 on $\delta\mathbf{x}$ | $1$ | 单步 $+$ 复位 | 一般，需复位雅可比 |
| InEKF | 不变误差，矩阵李群 | 群仿射 | 一阶 on $\boldsymbol{\eta}$ | $1$ | 单步 | **天然**（传播与状态无关） |
| IKFoM | $\boxminus$ $+$ 曲率 $\mathbf{J}$ | 非线性流形 | 一阶 $+$ 流形 GN | $1$（迭代） | 迭代 | 类 IEKF |
| EqF | 等变误差，齐次空间 | 可积对称群 | 一阶 | $1$ | 单步 | 最强几何一致性 |
| EKS/UKS/CKS | 加性/流形 | 非线性高斯 | 泰勒/无迹/容积 $+$ RTS | $1$/$2$/$3$ | 平滑 | 同对应滤波 |
| MHE | 加性/流形 | 非线性 $+$ 约束 | NLP $+$ 到达代价 | 可迭代 GN | 窗口 | FEJ $+$ 约束 |
| EnKF | 加性 $\mathbb{R}^n$（超高维） | 非线性高斯 | $N_e$ 集合隐式协方差 | 蒙特卡洛 | 单步 | 需局部化 $+$ 膨胀 |
| 粒子滤波 | 经验分布 | 任意非高斯 | $N_p$ 粒子 | 蒙特卡洛 | 单步 | 无 |

表中横跨四轴：上半部沿"几何"从加性欧氏（KF/EKF/UKF/CKF/GHKF）走到乘性/流形（MEKF/ESKF）、再到不变/等变（InEKF/EqF）；纵向沿"计算策略"从单步到迭代（IEKF/ISPKF/IPLF/IKFoM）、平滑（EKS/UKS/CKS）、窗口（MHE）；末几行（EnKF/粒子）是离主轴的样本/集合表示，分别在 [第 8 章](08_集合表示：EnKF族与四路线选型.md) 与 [第 7 章](07_样本表示：粒子滤波与粒子平滑.md) 展开。

> [!NOTE]
> **注**
>
> **跨库选型与约定雷区.**落地这些方法时，最大的坑不是公式而是*约定* [Sol`a, 2017]：**四元数** Hamilton（GTSAM/Sophus/manif/VINS-Mono/FAST-LIO2）vs JPL（OpenVINS/MSCKF_VIO），互转须同时核对存储顺序、虚部符号、主动/被动旋转，绝非一次转置或变号；**扰动方向**右扰动（Sophus/manif/GTSAM/VINS-Mono/IKFoM，本书主用）vs 左扰动（OpenVINS 全局误差），雅可比差一个伴随 $\mathrm{Ad}$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。一致性方案三条技术路线：**FEJ**、**不变滤波**（InEKF/UKF-on-Manifold）、**等变滤波**（EqF）。*先对齐约定，再抄公式*。

**平滑侧的镜像预告。** 本章讲的全是*滤波器*——只用到当前及之前的观测。它们各自都有一个*平滑*镜像：EKF/UKF/CKF 分别对应 EKS/UKS/CKS，做法是先前向滤波、再后向修正（非线性 RTS 平滑）；而把这个平滑*迭代*起来（在后验轨迹上反复重线性化），就得到迭代扩展 RTS 平滑 IEKS——它恰好等于对整条轨迹做一次批量 MAP。这一"滤波紧跟其平滑镜像"的组织，连同 IEKS$\equiv$批量 MAP 的等价，统一放在 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)，此处只作预告。至此，处理非线性的第二条路线（矩匹配/统计线性化）讲毕；它与第一条（线性化）已在"迭代到后验"处会师，下一步（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)）我们彻底放弃"后验近高斯"这一前提，转向样本表示。

## 常见误解汇总

| **常见误解** | **正确理解** |
|:---|:---|
| UKF/CKF 是 EKF 的"升级版" | 三者是同一 SLR 母问题的不同实例（解析梯度/求积点），无线性递进；UKF 免雅可比、轻非线性下与 EKF 恒等（[命题 6.1](#prop-ukf-ekf-limit)、[命题 6.3](#prop-slr-momentmatch)） |
| sigma 点法要抽随机样本 | sigma 点是*确定性*选点（$2n+1$/$2n$/$m^n$），非蒙特卡洛；样本换精度的是粒子滤波（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)） |
| 统计线性化 SL 与统计线性回归 SLR 一样 | $\mathbf{A},\mathbf{b}$ 相同，但 SL 无噪声项、低估协方差；SLR 补上误差协方差 $\boldsymbol{\Lambda}$，恰复现矩匹配（[定理 6.2](#thm-slr)） |
| 矩匹配与统计线性回归是两回事 | 先验 SLR $\equiv$ 矩匹配；UKF/CKF/GHKF 都隐式在做 SLR（[命题 6.3](#prop-slr-momentmatch)） |
| 在先验处线性化就够了 | 观测信息量大时后验远离先验，应迭代到*后验*线性化（IPLF），精度显著提升（[第 6.4 节](#sec-plf)） |
| IPLF 就是 UKF 多迭代几次 | 每次迭代改变*线性化分布*（移向后验），故不能像 UKF 那样化简；其第一次迭代才等于 UKF（[算法 6.4](#algo-iplf)） |
| UKF/IPLF 一定比 EKF/IEKF 好 | 都受"后验近高斯"前提约束；后验多峰/重尾时需样本表示（[第 7 章](07_样本表示：粒子滤波与粒子平滑.md)） |

## 本章小结

本章沿"第二条路线"把非线性滤波讲透，并把它与第一条路线接到一起：

1.  **sigma 点（主线）**：无迹变换用 $2n+1$ 个确定性点表示输入高斯、各精确过非线性再重组矩，免雅可比、比 EKF 多抓两阶精度（[第 6.1 节](#sec-ut-ukf)）；缩放 UT/CKF/GHKF 是同一广义高斯滤波的不同*求积规则*（[第 6.2 节](#sec-sigma-family)）。

2.  **SLR（母问题）**：一切高斯滤波器都是"把模型近似成带噪声仿射、再跑线性 KF"；SL 求最优仿射、SLR 再补上线性化误差协方差 $\boldsymbol{\Lambda}$。**先验 SLR $\equiv$ 矩匹配**，故 UKF/CKF/GHKF 全是 SLR 的特例，EKF 则是其在 $\boldsymbol{\Sigma}\to\mathbf{0}$ 极限下的退化——只是"如何估那三个矩"之别（[第 6.3 节](#sec-slr)）。

3.  **后验线性化（新自由度）**：既然线性化是"在某分布下求最优仿射"，就该在*后验*而非先验下求；迭代破"鸡生蛋"，得 IPL/IPLF。这正是现有"先验 vs 后验统计线性化"洞察的一般化（[第 6.4 节](#sec-plf)）。

4.  **本质收敛（埋点）**：矩匹配、变分、高斯牛顿三条路径都在"把线性化点迭代到后验"，近高斯低方差时收敛到同一解；IEKF 就是后验线性化的泰勒版（[第 6.5 节](#sec-linearization-optimality)）。

> [!WARNING]
> **练习**
>
> 1.  把 $(\alpha,\beta,\kappa)=(1,0,0)$ 代入 [式 (6.8)](#eq-sut-lambda)、[式 (6.10)](#eq-sut-weights)，独立复算 [命题 6.2](#prop-ckf-ukf)：验证 $W_0^m=W_0^c=0$、$W_i=1/(2n)$、$\gamma=\sqrt{n}$。
>
> 2.  （SL vs 泰勒）对一维 $g(x)=x^3$、$x\sim\mathcal{N}(1,P)$，用 [式 (6.14)](#eq-sl-taylor) 写出 SL 的斜率 $A=\mathbb{E}[3x^2]$ 与泰勒斜率 $3$，说明 $P\to0$ 时二者相等；并解释为何 $P$ 增大时 SL 的斜率偏离 $3$。
>
> 3.  （SLR$\equiv$矩匹配）证明把 [式 (6.16)](#eq-slr-solution) 的仿射模型代入线性 KF 校正，增益化为 $\mathbf{K}=\boldsymbol{\Sigma}_{xy}\boldsymbol{\Sigma}_{yy}^{-1}$（即复算 [命题 6.3](#prop-slr-momentmatch)），据此说清"UKF 隐式在做 SLR"。
>
> 4.  （先验 vs 后验）就贯穿例 $x\sim\mathcal{N}(1,0.1)$、$y=x^3+q$、$q\sim\mathcal{N}(0,0.1)$、$y=5$，用数值积分（黎曼和即可）复算先验 SLR 与后验 SLR 的 $A,b$ 与线性化误差 $\Omega=\Lambda-Q$，核对 $\sqrt{\Omega}$ 分别约 $0.43$ 与 $0.01$，并画出两者的后验密度与真后验对比。
>
> 5.  （四轴定位）用"四正交坐标轴"给下列方法各标四个坐标：EKF、CKF、IPLF、ISPKF、EKS（参照 [表 6.2](#tab-kalman-panorama)）。
>
> 6.  （概念）说出 SR-UKF 相对普通 UKF 的两点好处，并指出它靠哪两个数值原语（[式 (6.22)](#eq-srukf-qr) 与 `cholupdate`）实现"即便 $W_0^c<0$ 也保稳定"。
