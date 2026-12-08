<a id="ch-robust-hinf"></a>
# 第 18 章　系统辨识、鲁棒 $H_\infty$ 与滑模控制

> 所属卷：[《控制理论》](README.md) · 非线性与进阶控制

在第三部最优控制中，LQR 与 LQG 建立在两条理想假设之上：系统的状态空间矩阵 $(\mathbf{A},\mathbf{B},\mathbf{C},\mathbf{D})$ 精确已知，且外部扰动是统计特性已知的高斯白噪声。一旦走向真实物理设备，这套体系立刻暴露出三处缺口。第一，**模型不会凭空给定**：电机转矩常数、谐波减速器扭转刚度与连杆惯量参数与 CAD 图纸常有 $10\%$–$20\%$ 的偏差，必须从输入输出实验数据中辨识提取。第二，**LQG 最优输出反馈可能毫无鲁棒稳定裕度**：虽然全状态反馈 LQR 拥有至少 $60^\circ$ 相位裕度与无穷大上增益裕度 [Kalman, 1964]，但 Doyle 于 1978 年构造简洁反例证明 [Doyle, 1978]，一旦接入卡尔曼滤波器构成 LQG 输出反馈，闭环稳定裕度可以退化到任意小，极微小的模型摄动即可诱发失稳。第三，**单变量伯德图看不见多变量方向耦合**：一台在俯仰方向裕度充裕的多输入多输出系统，完全可能在横滚与偏航的组合方向上逼近奇异失稳。

本章将**系统辨识、鲁棒控制综合与多变量频域分析**贯通为一条完整的闭环工程链路：前半章回答如何从有限含噪数据中获取参数化模型（最小二乘、预测误差法、子空间辨识、多刚体线性惯性回归与柔性关节频响）或直接用数据表征轨迹空间（Willems 基本引理与 DeePC）；后半章在两套互补框架下解决不确定性综合——频域线性侧建立小增益定理、结构奇异值 $\mu$、积分二次约束（IQC）与输出反馈 $H_\infty$ 双 Riccati（DGKF）综合，时域非线性侧建立滑模变结构控制与超螺旋消抖，最后用多变量奇异值、相对增益阵列与 Bode/Poisson 水床积分标定反馈控制不可逾越的物理极限。

> [!NOTE]
> **注**
>
> **与本卷相关章节的分工及记号消歧。** 单变量系统的奈奎斯特幅角原理与稳定裕度已在 [第 6 章](06_频域稳定性判据与稳定裕度.md) 完整建立（[第 6.2.1 节](06_频域稳定性判据与稳定裕度.md#sec-cnyq-F)、[定理 6.1](06_频域稳定性判据与稳定裕度.md#thm-cnyq-argument)、[第 6.2.2 节](06_频域稳定性判据与稳定裕度.md#sec-cnyq-contour)、[第 6.5.4 节](06_频域稳定性判据与稳定裕度.md#sec-cnyq-margin-caveats)），状态反馈 $H_\infty$ 零和微分博弈概览见 [第 16 章](16_LQR、LQG与Riccati方程深度解析.md)，时域耗散性、无源性与 KYP 正实引理已在 [第 17.9 节](17_非线性李雅普诺夫稳定性、无源性与反步法.md#sec-lyap-passivity) 严格证明，本章直接调用这些结论做多变量与输出反馈推进。为避免跨领域记号冲突，本章统一约定：(1) 离散时间单位后移算子记作 $z^{-1}$（即 $z^{-1}u(t)=u(t-1)$），粗体 $\mathbf{q}$ 专指机器人关节位形；(2) 待辨识参数向量记作粗体 $\boldsymbol{\theta}$，细体 $\pi$ 专指圆周率；(3) 含加权函数的广义被控对象记作 $\mathbf{P}(s)$，物理被控对象传递矩阵记作 $\mathbf{G}(s)$，灵敏度与补灵敏度分别记作 $\mathbf{S}=(\mathbf{I}+\mathbf{L})^{-1}$ 与 $\mathbf{T}=\mathbf{L}(\mathbf{I}+\mathbf{L})^{-1}$（满足 $\mathbf{S}+\mathbf{T}=\mathbf{I}$，[式 (1.5)](01_控制导论.md#eq-ctrl-S-plus-T)，但多变量下矩阵乘法一般不对易）。

<a id="sec-sysid-ls"></a>
## 系统辨识框架与递推最小二乘
面对一台参数未知的装置，系统辨识遵循“实验激励设计 $\to$ 数据采集与滤波 $\to$ 模型结构选定 $\to$ 参数估计 $\to$ 独立数据集残差检验”的标准流程 [Ljung, 1999]。在进入具体算法前，先按参数化形式、工作域、开闭环数据来源与物理先验程度将辨识路线定位于四个正交维度（[表 18.1](#tab-sysid-taxonomy)）。需要明确的是，“好模型”取决于下游用途：用于一步状态预测的模型最小化一步预测方差即可，而用于长时域模型预测控制或鲁棒综合的模型，必须在中频穿越频段准确刻画相位与多步开环动态。

<a id="tab-sysid-taxonomy"></a>

*表 18.1：系统辨识方法的四维分类坐标*

| 分类维度 | 路线 A | 路线 B | 选型依据 |
|:---|:---|:---|:---|
| 模型表示 | 参数化模型族 $\mathcal{M}(\boldsymbol{\theta})$ | 非参数化脉冲/频率响应 | 是否具备明确的阶数或机理结构 |
| 分析域 | 时域序列拟合 | 频域复频响拟合 $\mathbf{G}(\mathrm{j}\omega)$ | 激励形式及各频段信噪比分布 |
| 实验回路 | 开环激励（$u$ 与观测噪声独立） | 闭环运行（$u$ 经反馈与噪声相关） | 被控对象开环是否稳定及安全限制 |
| 物理先验 | 黑箱输入输出模型 | 灰箱机理回归模型 | 拉格朗日/电路物理方程是否已知 |

### 批量最小二乘与正交投影几何

离散时间辨识的起点是自回归外生输入（ARX）差分方程：

<a id="eq-arx"></a>

$$
y(t)+a_1 y(t-1)+\cdots+a_n y(t-n)=b_1 u(t-1)+\cdots+b_m u(t-m)+e(t), \tag{18.1}
$$

其中 $e(t)$ 为方程误差项。我们将过去时刻已知的输入输出观测打包为回归向量 $\boldsymbol{\varphi}(t)=\bigl[-y(t-1),\dots,-y(t-n),\,u(t-1),\dots,u(t-m)\bigr]^\top\in\mathbb{R}^{n+m}$，待估系数打包为 $\boldsymbol{\theta}=[a_1,\dots,a_n,b_1,\dots,b_m]^\top$，动态差分方程 [式 (18.1)](#eq-arx) 当即转化为关于 $\boldsymbol{\theta}$ 的静态线性回归 $y(t)=\boldsymbol{\varphi}(t)^\top\boldsymbol{\theta}+e(t)$。采集 $N$ 拍数据堆叠为矩阵方程 $\mathbf{Y}=\boldsymbol{\Phi}\boldsymbol{\theta}+\mathbf{E}$，极小化平方残差和 $V_N(\boldsymbol{\theta})=\frac{1}{N}\|\mathbf{Y}-\boldsymbol{\Phi}\boldsymbol{\theta}\|_2^2$，当且仅当回归矩阵 $\boldsymbol{\Phi}$ 列满秩（即信息矩阵 $\boldsymbol{\Phi}^\top\boldsymbol{\Phi}\succ\mathbf{0}$）时，正规方程给出唯一全局闭式解：

<a id="eq-ls-normal"></a>

$$
\hat{\boldsymbol{\theta}}_N=(\boldsymbol{\Phi}^\top\boldsymbol{\Phi})^{-1}\boldsymbol{\Phi}^\top\mathbf{Y} \tag{18.2}
$$

（数值实现时通过 QR 正交分解或 SVD 求解，避免显式计算 $\boldsymbol{\Phi}^\top\boldsymbol{\Phi}$ 使条件数平方恶化，见 [《数学基础》第 2 章](../数学基础/02_线性代数与矩阵论.md)）。从欧氏几何看，$\boldsymbol{\Phi}\hat{\boldsymbol{\theta}}_N$ 是观测向量 $\mathbf{Y}$ 在 $\boldsymbol{\Phi}$ 列空间上的正交投影：若给系统施加常值输入，所有 $\boldsymbol{\varphi}(t)$ 在稳态后退化到同一方向，$\boldsymbol{\Phi}$ 严重秩亏，正规方程无唯一解——这直观预示了 [第 18.4 节](#sec-pe) 的持续激励条件。当 $e(t)$ 为零均值、方差 $\sigma_e^2$ 的独立同分布白噪声且与外生输入独立时，$\hat{\boldsymbol{\theta}}_N$ 无偏且协方差为 $\sigma_e^2(\boldsymbol{\Phi}^\top\boldsymbol{\Phi})^{-1}$。

### 递推最小二乘、卡尔曼对偶与量纲齐次变遗忘因子

在需要随在线数据流逐拍更新参数的场合，每拍重算 $(n+m)$ 阶矩阵求逆开销过大。记协方差比例阵 $\mathbf{P}(t):=\bigl[\sum_{\tau=1}^t\boldsymbol{\varphi}(\tau)\boldsymbol{\varphi}(\tau)^\top\bigr]^{-1}$，利用信息阵秩一累加关系 $\mathbf{P}(t)^{-1}=\mathbf{P}(t-1)^{-1}+\boldsymbol{\varphi}(t)\boldsymbol{\varphi}(t)^\top$ 及矩阵求逆引理（Sherman–Morrison 公式），立得每拍复杂度仅 $O((n+m)^2)$ 的**递推最小二乘**（RLS）更新律：

<a id="eq-rls-P"></a>
<a id="eq-rls-theta"></a>

$$
\begin{align*}
\mathbf{P}(t) &= \mathbf{P}(t-1) - \frac{\mathbf{P}(t-1)\boldsymbol{\varphi}(t)\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)}{1+\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)\boldsymbol{\varphi}(t)}, \tag{18.3} \\
\hat{\boldsymbol{\theta}}(t) &= \hat{\boldsymbol{\theta}}(t-1) + \mathbf{K}(t)\bigl[y(t)-\boldsymbol{\varphi}(t)^\top\hat{\boldsymbol{\theta}}(t-1)\bigr],\qquad
  \mathbf{K}(t) = \frac{\mathbf{P}(t-1)\boldsymbol{\varphi}(t)}{1+\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)\boldsymbol{\varphi}(t)}. \tag{18.4}
\end{align*}
$$

记先验一步预测残差为 $\varepsilon(t):=y(t)-\boldsymbol{\varphi}(t)^\top\hat{\boldsymbol{\theta}}(t-1)$。对比离散时间最优滤波结构可得如下精确对偶：

<a id="thm-rls-kalman"></a>

> [!WARNING]
> **定理 18.1：递推最小二乘与参数卡尔曼滤波的等价性**
>
> 构建虚拟参数状态空间模型：常参数状态转移 $\boldsymbol{\theta}(t+1)=\boldsymbol{\theta}(t)$（零过程噪声 $\mathbf{Q}_w=\mathbf{0}$），时变线性观测 $y(t)=\boldsymbol{\varphi}(t)^\top\boldsymbol{\theta}(t)+e(t)$（单位观测噪声方差 $R_v=1$，或将初始协方差按 $\sigma_e^{-2}$ 归一化）。对此系统执行标准离散卡尔曼滤波一步更新（见本卷 [第 16.6 节](16_LQR、LQG与Riccati方程深度解析.md#sec-lqr-separation) 的滤波方程），所得参数后验均值与协方差递推与 [式 (18.3)](#eq-rls-P)、[式 (18.4)](#eq-rls-theta) 逐项恒等。

标准 RLS 对历史所有数据等权记忆，随着 $t\to\infty$ 增益 $\mathbf{K}(t)\to\mathbf{0}$（称为“算法休眠”）。如果机器人在运行途中抓取重物导致真实参数 $\boldsymbol{\theta}$ 发生跳变，休眠的估计器将难以跟踪新参数。引入指数加权准则 $V_t(\boldsymbol{\theta})=\sum_{\tau=1}^t \lambda^{t-\tau}[y(\tau)-\boldsymbol{\varphi}(\tau)^\top\boldsymbol{\theta}]^2$（遗忘因子 $\lambda\in(0,1)$，等效滑动记忆窗长约为 $N_{\mathrm{eff}}\approx\frac{1}{1-\lambda}$ 拍），只需将 [式 (18.3)](#eq-rls-P)、[式 (18.4)](#eq-rls-theta) 分母中的常数 $1$ 替换为 $\lambda$，并在 $\mathbf{P}(t)$ 右端整体除以 $\lambda$：

$$
\mathbf{K}(t)=\frac{\mathbf{P}(t-1)\boldsymbol{\varphi}(t)}{\lambda+\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)\boldsymbol{\varphi}(t)},\qquad
  \mathbf{P}(t)=\frac{1}{\lambda}\Bigl[\mathbf{P}(t-1)-\mathbf{K}(t)\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)\Bigr].
$$

固定遗忘因子面临“$\lambda$ 取小则稳态噪声抖动大、$\lambda$ 取大则参数突变跟踪慢”的矛盾。Fortescue、Kershenbaum 与 Ydstie [Fortescue et al., 1981]基于保持渐近加权信息量 $\Sigma_0=\sigma_e^2 N_0>0$（其中 $\sigma_e^2$ 为标称观测噪声方差、$N_0$ 为标称记忆步数，故 $\Sigma_0$ 具有与输出平方 $y^2$ 相同的物理量纲）恒定的原则，提出了自适应**可变遗忘因子**（VFF-RLS）；工程实现时必须同时附加强制正定下界 $\lambda_{\min}\in(0,1)$（常取 $0.90\sim 0.98$）：

$$
\lambda(t) = \max\left\{\lambda_{\min},\; 1 - \frac{\varepsilon(t)^2}{\Sigma_0\bigl[1+\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)\boldsymbol{\varphi}(t)\bigr]}\right\}.
$$

这里有两处细节直接决定算法成败：第一，**量纲齐次性与缩放不变性**——二次型 $\boldsymbol{\varphi}(t)^\top\mathbf{P}(t-1)\boldsymbol{\varphi}(t)$ 无量纲，分子 $\varepsilon(t)^2$ 与分母 $\Sigma_0$ 同具 $[y]^2$ 量纲，分式严格无量纲，因此无论输出物理单位取米还是毫米，遗忘因子序列完全不变；第二，**正下界保护 $\lambda_{\min}>0$ 不可或缺**——在负载突变的瞬间，先验残差 $\varepsilon(t)^2$ 可能远超 $\Sigma_0$，若不设正下界截断而令 $\lambda(t)\le 0$，协方差更新式中的因子 $1/\lambda(t)$ 会一步除零或把 $\mathbf{P}(t)$ 翻转为含负特征值的不定矩阵，导致估计器瞬间崩溃发散。此外，若系统长期处于稳态闭环、仅部分方向受激励，标量遗忘 $\lambda<1$ 会令未激励零空间方向上的 $\mathbf{P}(t)$ 按 $\lambda^{-t}$ 指数膨胀（协方差风车爆破 covariance windup），此时应改用仅在当前回归向量方向 $\boldsymbol{\varphi}(t)$ 上遗忘的方向性遗忘算法 [Kulhav'y, 1984]。

<a id="sec-pem"></a>
## 预测误差法与多项式模型族
ARX 模型 [式 (18.1)](#eq-arx) 之所以能写成线性最小二乘，是因为它强行让确定性传递函数 $G(z)=B(z)/A(z)$ 与随机噪声通道 $H(z)=1/A(z)$ 共享同一个分母多项式 $A(z)$。一旦真实测量受到有色噪声（如编码器量化高频噪声或传感器漂移）干扰，ARX 的最小二乘解即使在数据量趋于无穷时也会产生系统性的**渐近有偏估计**。预测误差法（Prediction Error Method, PEM）将确定性对象模型与噪声滤波器解耦建模为 $y(t)=G(z,\boldsymbol{\theta})u(t)+H(z,\boldsymbol{\theta})e(t)$（要求单步噪声整形滤波器 $H(z,\boldsymbol{\theta})$ 首一、稳定且逆稳定），其最小方差一步最优预测器为

<a id="eq-pem-predictor"></a>

$$
\hat y(t\mid\boldsymbol{\theta}) = H^{-1}(z,\boldsymbol{\theta})G(z,\boldsymbol{\theta})u(t) + \bigl[1 - H^{-1}(z,\boldsymbol{\theta})\bigr]y(t). \tag{18.5}
$$

通过 Gauss–Newton 法极小化预测残差平方和 $V_N(\boldsymbol{\theta})=\frac{1}{2N}\sum_{t=1}^N[y(t)-\hat y(t\mid\boldsymbol{\theta})]^2$，即可在有色噪声下恢复无偏一致性：

<a id="thm-pem-crlb"></a>

> [!WARNING]
> **定理 18.2：预测误差法的渐近正态性与 Cramér–Rao 有效性 [Ljung, 1999]**
>
> 设真实系统包含于参数化模型族中（$\boldsymbol{\theta}_0$），输入数据持续激励且开环与零均值方差 $\sigma_e^2$ 的白噪声独立，则在正则条件下估计量一致收敛（$\hat{\boldsymbol{\theta}}_N\to\boldsymbol{\theta}_0$ w.p.1），且满足渐近正态分布 $\sqrt{N}(\hat{\boldsymbol{\theta}}_N-\boldsymbol{\theta}_0)\xrightarrow{d}\mathcal{N}(\mathbf{0},\mathbf{P}_\theta)$，其中渐近协方差 $\mathbf{P}_\theta=\sigma_e^2\bigl[\mathbb{E}(\boldsymbol{\psi}\boldsymbol{\psi}^\top)\bigr]^{-1}$，灵敏度梯度 $\boldsymbol{\psi}(t,\boldsymbol{\theta}_0)=\left.\frac{\partial\hat y(t\mid\boldsymbol{\theta})}{\partial\boldsymbol{\theta}}\right|_{\boldsymbol{\theta}_0}$。当创新噪声 $e(t)$ 服从高斯分布时，$\mathbf{P}_\theta$ 精确达到 Cramér–Rao 信息下界。

<a id="tab-model-family"></a>

*表 18.2：线性多项式辨识四大标准模型族（统一母式 $A(z)y(t)=\frac{B(z)}{F(z)}u(t)+\frac{C(z)}{D(z)}e(t)$）*

| 模型族 | 差分结构 | 对象通道 $G(z)$ | 噪声通道 $H(z)$ | 统计与优化特性 |
|:---|:---|:---|:---|:---|
| ARX | $A y = B u + e$ | $B/A$ | $1/A$ | 凸二次闭式解；有色噪声下渐近有偏 |
| ARMAX | $A y = B u + C e$ | $B/A$ | $C/A$ | 可刻画滑动平均有色过程噪声；非凸优化 |
| 输出误差（OE） | $y = \frac{B}{F}u + e$ | $B/F$ | $1$ | **开环下仅凭 $G$ 正确即一致无偏**，控制建模首选 |
| Box–Jenkins（BJ） | $y = \frac{B}{F}u + \frac{C}{D}e$ | $B/F$ | $C/D$ | 对象与噪声完全独立参数化；闭环辨识标准选择 |

开环实验下，由于 $u$ 与真实噪声不相关，输出误差（OE）模型即便完全不建模有色噪声结构（令 $H\equiv 1$），仍能无偏一致地辨识出对象传递函数 $G(z)$；然而在**闭环辨识**中，反馈控制器把输出端的噪声重新灌入输入 $u$，此时必须使用 Box–Jenkins 或具备准确噪声通道的 ARMAX 模型，否则输入与噪声的互相关会再次污染 $G(z)$ 的估计。

<a id="sec-subspace"></a>
## 子空间状态空间辨识
对于多输入多输出（MIMO）高阶系统，多项式传递矩阵的互质规范参数化极其复杂，且 PEM 非凸优化易陷入局部极小。子空间辨识方法（Subspace Identification）跳过了多项式参数化，直接利用线性代数中的斜投影与奇异值分解（SVD），从输入输出块 Hankel 数据矩阵中一步提取状态空间四元组 $(\mathbf{A},\mathbf{B},\mathbf{C},\mathbf{D})$（差一个相似变换基底）。

将 $m$ 维输入、$p$ 维输出序列排列为块 Hankel 矩阵，并沿时间中线切分为“过去”块 $(\mathbf{U}_p,\mathbf{Y}_p)$（合并记过去信息矩阵 $\mathbf{Z}_p=[\mathbf{U}_p;\mathbf{Y}_p]$）与“未来”块 $(\mathbf{U}_f,\mathbf{Y}_f)$。由线性状态响应叠加公式可知，$\mathbf{Y}_f = \boldsymbol{\Gamma}_i\mathbf{X}_f + \mathbf{H}_i\mathbf{U}_f + \text{噪声}$，其中 $\boldsymbol{\Gamma}_i=[\mathbf{C};\mathbf{C}\mathbf{A};\dots;\mathbf{C}\mathbf{A}^{i-1}]$ 为扩展能观矩阵，$\mathbf{H}_i$ 为下块三角脉冲响应 Toeplitz 阵。子空间辨识的核心分为三步：

1.  **斜投影剥离未来输入直通效应**：沿着未来输入行空间 $\mathbf{U}_f$ 的方向，将未来输出 $\mathbf{Y}_f$ 斜投影到过去数据 $\mathbf{Z}_p$ 的行空间上，得到 $\mathcal{O}_i = \mathbf{Y}_f /_{\mathbf{U}_f} \mathbf{Z}_p$。这一步在几何上消去了 $\mathbf{H}_i\mathbf{U}_f$ 项，仅保留由交界时刻状态序列驱动的自由演化空间 $\operatorname{colspan}(\boldsymbol{\Gamma}_i)$；

2.  **奇异值分解定阶与基底分解**：对加权投影矩阵做截断 SVD：$\mathbf{W}_1\mathcal{O}_i\mathbf{W}_2 \approx \mathbf{U}_n\boldsymbol{\Sigma}_n\mathbf{V}_n^\top$，由奇异值谱的显著断崖位置确定系统最小阶数 $n$，并恢复扩展能观阵 $\hat{\boldsymbol{\Gamma}}_i=\mathbf{W}_1^{-1}\mathbf{U}_n\boldsymbol{\Sigma}_n^{1/2}$；

3.  **移位不变性与线性回归求四元组**：取 $\hat{\boldsymbol{\Gamma}}_i$ 首块 $p$ 行得 $\hat{\mathbf{C}}$，利用上下截去一块的移位结构 $\underline{\hat{\boldsymbol{\Gamma}}}_i\mathbf{A}=\overline{\hat{\boldsymbol{\Gamma}}}_i$ 最小二乘解出 $\hat{\mathbf{A}}=\underline{\hat{\boldsymbol{\Gamma}}}_i^\dagger\overline{\hat{\boldsymbol{\Gamma}}}_i$，最后由已恢复的状态序列或线性输出误差回归解出 $(\hat{\mathbf{B}},\hat{\mathbf{D}})$。

<a id="tab-subspace"></a>

*表 18.3：三类主流子空间辨识算法（统一于加权矩阵 $\mathbf{W}_1\mathcal{O}_i\mathbf{W}_2$ 的选取）*

| 算法名称 | 代表文献 | 加权机制与工程特点 |
|:---|:---|:---|
| N4SID | Van Overschee & De Moor (1994) [Van Overschee et al., 1994] | 显式斜投影重构状态序列，通用性强、实现直接 |
| MOESP | Verhaegen & Dewilde (1992) [Verhaegen et al., 1992] | LQ 正交三角分解配合过去输入作工具变量，计算高效 |
| CVA | Larimore (1990) [Larimore, 1990] | 典型相关分析（Canonical Variate）白化加权，统计渐近效率高 |

<a id="sec-pe"></a>
## 持续激励条件
无论采用最小二乘、PEM 还是子空间法，数据能否唯一锁死待估参数，根本上取决于输入信号是否在足够多的独立频率或滞后方向上注入了能量。

<a id="def-pe"></a>

> [!TIP]
> **定义 18.1：持续激励（Persistency of Excitation, PE）的三种等价刻画**
>
> 平稳（或准平稳）标量输入序列 $u(t)$ 称为**$L$ 阶持续激励**的，当且仅当下列任一等价条件成立（多输入向量信号对应块矩阵正定）：
>
> 1.  **时域自相关 Toeplitz 正定**：$L\times L$ 自相关矩阵 $\mathbf{R}_u^{(L)}=[r_u(i-j)]_{i,j=1}^L\succ\mathbf{0}$，其中 $r_u(\tau)=\lim_{N\to\infty}\frac{1}{N}\sum_{t=1}^N u(t)u(t-\tau)$；
>
> 2.  **频域功率谱支撑点数**：功率谱测度 $\Phi_u(\omega)$ 在频率区间 $[-\pi,\pi)$ 内至少在 $L$ 个互异频率点处非零；
>
> 3.  **有限样本块 Hankel 满秩（Willems 行为刻画）**：长度为 $T$ 的有限序列 $u_{[0,T-1]}^d\in(\mathbb{R}^m)^T$ 称为 $L$ 阶持续激励，若块深度为 $L$ 的 Hankel 矩阵 $\mathcal{H}_L(u^d)\in\mathbb{R}^{mL\times(T-L+1)}$ 行满秩 $mL$（样本长度须满足 $T\ge(m+1)L-1$）。

由频域刻画立即读出常见测试信号的激励能力：常值阶跃仅含零频（PE 阶为 $1$）；单频正弦 $A\cos(\omega_0 t)$ 含 $\pm\omega_0$ 两个频点（PE 阶为 $2$，顶多辨识两个实参数）；由 $K$ 个互异非零频率叠加的多正弦信号具有 $2K$ 阶持续激励；伪随机二进制序列（PRBS）与线性扫频啁啾（chirp）信号在周期内近似覆盖全频带。要唯一辨识含 $n$ 个极点与 $n$ 个分子系数的 $n$ 阶单输入线性模型，输入信号的持续激励阶数必须至少达到 $2n$。

<a id="sec-robot-id"></a>
## 多刚体机器人惯性参数辨识
将通用最小二乘框架落到多刚体机器人动力学上，最核心的物理结构是 Atkeson、An 与 Hollerbach [Atkeson et al., 1986]确立的**惯性参数线性可分离性**：虽然拉格朗日动力学 $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}}+\mathbf{g}(\mathbf{q})=\boldsymbol{\tau}$ 关于关节位形 $\mathbf{q}$ 与速度 $\dot{\mathbf{q}}$ 包含强耦合的三角函数与二次乘积，但只要对每个连杆 $i$ 取关于**连杆坐标系原点**表达的 $10$ 维标准惯性参数向量

$$
\boldsymbol{\theta}_i = \bigl[m_i,\ m_i c_{x,i},\ m_i c_{y,i},\ m_i c_{z,i},\ I_{xx,i},\ I_{xy,i},\ I_{xz,i},\ I_{yy,i},\ I_{yz,i},\ I_{zz,i}\bigr]^\top \in \mathbb{R}^{10}
$$

（注意第二至四项必须取质量乘质心坐标的**一阶质量矩** $m_i\mathbf{c}_i$，并且后六项转动惯量必须相对于连杆系原点而非质心度量——若直接以质心坐标 $\mathbf{c}_i$ 和质心惯量 $\mathbf{I}_{\mathrm{com},i}$ 为未知量，平行轴定理 $\mathbf{I}_{\mathrm{origin},i}=\mathbf{I}_{\mathrm{com},i}+m_i(\|\mathbf{c}_i\|^2\mathbf{I}_3-\mathbf{c}_i\mathbf{c}_i^\top)$ 会引入三次非线性项 $m_i c_{x,i}^2$ 彻底破坏线性结构！），系统总动能与势能对全体参数 $\boldsymbol{\theta}=[\boldsymbol{\theta}_1^\top,\dots,\boldsymbol{\theta}_n^\top]^\top\in\mathbb{R}^{10n}$ 就是严格一次齐次的（[《数学基础》第 6 章](../数学基础/06_三维空间刚体运动.md)），经线性欧拉–拉格朗日微分算子作用后化为纯运动学回归矩阵乘以常参数向量：

<a id="eq-dyn-regressor"></a>

$$
\boldsymbol{\tau} = \mathbf{Y}(\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}})\,\boldsymbol{\theta},\qquad \mathbf{Y}(\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}})\in\mathbb{R}^{n\times 10n}. \tag{18.6}
$$

由于基座固连与相邻关节轴平行/正交的几何耦合，$10n$ 个标准参数并非全部独立可辨识（例如基座第一旋转连杆绕固定竖直轴转动时，其质量与沿转轴质心矩完全不进入关节力矩，而部分连杆惯量永远只以固定线性组合进入总动能）。堆叠大量采样点得到大回归阵 $\bar{\mathbf{Y}}$，其数值秩 $p=\operatorname{rank}(\bar{\mathbf{Y}})<10n$ 决定了最小可辨识的**基参数**（base inertial parameters）维数 $\boldsymbol{\theta}_b\in\mathbb{R}^p$：

<a id="alg-base-param"></a>

> [!NOTE]
> **算法 18.1：基于列主元 QR 分解的基参数提取 [Gautier et al., 1990]**
>
> 在工作空间内独立随机抽取多组位形、速度与加速度 $(\mathbf{q}_k,\dot{\mathbf{q}}_k,\ddot{\mathbf{q}}_k)$ 计算 $\mathbf{Y}_k$ 并纵向堆叠为 $\bar{\mathbf{Y}}$；对 $\bar{\mathbf{Y}}$ 执行带列主元置换的 QR 分解 $\bar{\mathbf{Y}}\boldsymbol{\Pi}=\mathbf{Q}\begin{bmatrix}\mathbf{R}_1&\mathbf{R}_2\\\mathbf{0}&\mathbf{0}\end{bmatrix}$，其中 $\mathbf{R}_1\in\mathbb{R}^{p\times p}$ 上三角非奇异。置换后前 $p$ 列 $\bar{\mathbf{Y}}_b$ 构成满秩基回归矩阵，而不可单独分辨的后 $10n-p$ 个参数按线性组合 $\boldsymbol{\theta}_b=\boldsymbol{\theta}_1+\mathbf{R}_1^{-1}\mathbf{R}_2\boldsymbol{\theta}_2$ 归并入物理意义清晰的基参数向量 $\boldsymbol{\theta}_b$（相比 SVD 正交基，QR 列主元保留了稀疏有理数组合关系，物理可读性更好）。

在基参数空间上，力矩回归方程 $\bar{\boldsymbol{\tau}}=\bar{\mathbf{Y}}_b\boldsymbol{\theta}_b+\bar{\boldsymbol{\epsilon}}$ 列满秩，统计最优性由 Gauss–Markov 定理保证：

<a id="thm-gauss-markov"></a>

> [!WARNING]
> **定理 18.3：Gauss–Markov 最优线性无偏估计定理**
>
> 在线性回归模型 $\bar{\boldsymbol{\tau}}=\bar{\mathbf{Y}}_b\boldsymbol{\theta}_b+\bar{\boldsymbol{\epsilon}}$（$\bar{\mathbf{Y}}_b$ 确定且列满秩）中，若噪声满足零均值 $\mathbb{E}[\bar{\boldsymbol{\epsilon}}]=\mathbf{0}$ 且协方差为 $\operatorname{Cov}(\bar{\boldsymbol{\epsilon}})=\sigma^2\mathbf{I}$，则普通最小二乘估计 $\hat{\boldsymbol{\theta}}_b=(\bar{\mathbf{Y}}_b^\top\bar{\mathbf{Y}}_b)^{-1}\bar{\mathbf{Y}}_b^\top\bar{\boldsymbol{\tau}}$ 在所有线性无偏估计量中具有半正定序下最小的协方差矩阵 $\sigma^2(\bar{\mathbf{Y}}_b^\top\bar{\mathbf{Y}}_b)^{-1}$（若各关节力矩噪声方差不等、协方差为正定阵 $\boldsymbol{\Sigma}$，则加权最小二乘 $(\bar{\mathbf{Y}}_b^\top\boldsymbol{\Sigma}^{-1}\bar{\mathbf{Y}}_b)^{-1}\bar{\mathbf{Y}}_b^\top\boldsymbol{\Sigma}^{-1}\bar{\boldsymbol{\tau}}$ 取得最小方差）。

为了在关节位置、速度、力矩限幅约束下压低 $(\bar{\mathbf{Y}}_b^\top\bar{\mathbf{Y}}_b)^{-1}$ 的不确定椭球，Swevers 等 [Swevers et al., 1997]将每根关节的辨识激励轨迹参数化为有限阶周期傅里叶级数：

<a id="eq-fourier-traj"></a>

$$
q_j(t)=q_{0,j}+\sum_{l=1}^{N_h}\left(\frac{a_{l,j}}{l\omega_f}\sin(l\omega_f t)-\frac{b_{l,j}}{l\omega_f}\cos(l\omega_f t)\right), \tag{18.7}
$$

通过离线非线性规划优化谐波系数 $(a_{l,j},b_{l,j})$ 以极小化信息阵的条件数或极大化对数行列式（[表 18.4](#tab-doptimal)）。周期傅里叶轨迹还有两项关键工程收益：关节速度与加速度可按频域解析求导或整周期零相移滤波获得，避免了直接对编码器差分放大高频量化噪声；多周期同步平均还能直接滤除随机测量白噪声。同一回归矩阵 $\mathbf{Y}(\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}}_r)$ 也是《机器人学基础》卷中自适应控制、操作空间控制与全身力控的核心积木。

<a id="tab-doptimal"></a>

*表 18.4：最优激励实验设计的三类信息矩阵标量准则*

| 准则名称 | 优化目标函数 | 协方差椭球几何含义 | 典型适用诉求 |
|:---|:---|:---|:---|
| D-最优 | $\max\log\det(\bar{\mathbf{Y}}_b^\top\bar{\mathbf{Y}}_b)$ | 极小化参数置信椭球总体积（对参数尺度变换不变） | 兼顾全体基参数辨识精度 |
| A-最优 | $\min\operatorname{tr}\bigl((\bar{\mathbf{Y}}_b^\top\bar{\mathbf{Y}}_b)^{-1}\bigr)$ | 极小化各参数估计方差算术和 | 已做参数量纲归一化后的均方误差最小 |
| E-最优 / 条件数 | $\max\lambda_{\min}(\bar{\mathbf{Y}}_b^\top\bar{\mathbf{Y}}_b)$ 或 $\min\kappa(\bar{\mathbf{Y}}_b)$ | 压缩置信椭球最长主轴、消除弱激励死角 | 防止个别耦合参数数值病态 |

<a id="sec-freq-id"></a>
## 频域辨识与柔性关节双惯量谐振特性
刚体回归模型隐含假设减速器与传动轴绝对刚性。当伺服带宽推高到数十赫兹时，谐波减速器柔轮、同步带或细长传动轴的扭转弹性便暴露出显著的结构谐振。频域辨识常采用 Schroeder 低波峰因子相位多正弦激励 $u(t)=\sum_{l=1}^{N_h}A_l\cos(2\pi f_l t+\phi_l)$（$\phi_l=\phi_1-\frac{l(l-1)\pi}{N_h}$，仅取奇数倍频还可直接从偶数次谐波输出检测非线性失真），经分段窗函数平均由经验传递函数估计获取非参数频响曲线 [Pintelon et al., 2012]。

### 同位与非同位双惯量模型的零极点本质差异

考虑谐波减速器连接的单关节双惯量弹性耦合模型（已将电机转子惯量与力矩折算至同一侧，弹簧扭转刚度为 $k_s>0$，暂略微弱结构阻尼与外负载扰动 $\tau_{\mathrm{ext}}=0$） [Spong, 1987]：

$$
J_m\ddot\theta_m + k_s(\theta_m-\theta_l) = \tau_m,\qquad J_l\ddot\theta_l - k_s(\theta_m-\theta_l) = 0.
$$

做拉普拉斯变换消元，必须严格区分**传感器与执行器同在电机侧（同位 collocated）**与**执行器在电机侧、编码器在连杆负载侧（非同位 non-collocated）**两路传递函数：

<a id="eq-flex-joint"></a>

$$
G_m(s)=\frac{\theta_m(s)}{\tau_m(s)}=\frac{J_l s^2+k_s}{s^2\bigl[J_m J_l s^2+k_s(J_m+J_l)\bigr]},\qquad
  G_l(s)=\frac{\theta_l(s)}{\tau_m(s)}=\frac{k_s}{s^2\bigl[J_m J_l s^2+k_s(J_m+J_l)\bigr]}, \tag{18.8}
$$

两者的公共极点与电机侧独有的虚轴零点特征频率分别为

$$
\omega_a = \sqrt{\frac{k_s}{J_l}},\qquad
  \omega_r = \sqrt{\frac{k_s(J_m+J_l)}{J_m J_l}} = \omega_a\sqrt{1+\frac{J_l}{J_m}} > \omega_a.
$$

对照 [式 (18.8)](#eq-flex-joint) 与[图 18.1](#fig-flex-bode)，两路传感器位置展现出截然相反的反馈镇定难度：

- **同位电机侧 $G_m(s)$（含反谐振零点 $\pm\mathrm{j}\omega_a$，易于镇定）**：分子 $J_l s^2+k_s$ 在虚轴 $\pm\mathrm{j}\omega_a$ 处有一对**反谐振零点**（物理上对应连杆质量块与弹性轴以固有频率 $\omega_a$ 形成动力吸振器，恰好抵消电机驱动力矩使电机轴振幅趋零）。幅频曲线在低频段按刚体总惯量 $1/[(J_m+J_l)s^2]$ 以 $-40\,\mathrm{dB/dec}$ 下降，先在 $\omega_a$ 处跌入反谐振深谷（相位抬升 $+180^\circ$），紧接着在公共谐振频率 $\omega_r$ 处冲起谐振峰（相位回落 $-180^\circ$），越过 $\omega_r$ 后弹簧来不及传递位移，电机等效只推动自身转子惯量 $1/(J_m s^2)$，高频段重回 $-40\,\mathrm{dB/dec}$，全程相移始终困在 $[-180^\circ,0^\circ]$ 内——这正是电机端口 $(\tau_m,\dot\theta_m)$ 物理无源性（[第 17.9 节](17_非线性李雅普诺夫稳定性、无源性与反步法.md#sec-lyap-passivity)）在频域的直接体现！

- **非同位负载侧 $G_l(s)$（无有限零点，极易失稳）**：分子仅剩常数 $k_s$，**没有任何有限零点，因而在 $\omega_a$ 处绝无反谐振深谷**！幅频曲线越过公共谐振峰 $\omega_r$ 后直接以 $-80\,\mathrm{dB/dec}$ 陡峭滚降，相位滞后从 $-180^\circ$ 一路跌至 $-360^\circ$。若只拿连杆端编码器做高带宽纯 PD 反馈，回路增益在谐振峰处极易穿越 $0\,\mathrm{dB}$ 并伴随超过 $180^\circ$ 的相移而剧烈自激振荡。

<a id="fig-flex-bode"></a>

![图 18.1](assets/fig_flex_bode.svg)

*图 18.1：柔性关节双惯量模型（$J_m=0.5,\ J_l=1.0,\ k_s=100$，含微弱结构阻尼）的对数幅频特性对比。实线为同位电机侧 $|G_m(\mathrm{j}\omega)|$，先经 $\omega_a$ 反谐振谷再达 $\omega_r$ 谐振峰，高频回到 $-40\,\mathrm{dB/dec}$；虚线为非同位负载侧 $|G_l(\mathrm{j}\omega)|$，无反谐振零点，过 $\omega_r$ 后以 $-80\,\mathrm{dB/dec}$ 陡降并伴随额外 $180^\circ$ 相位滞后。*

工程中抑制 $\omega_r$ 谐振峰的常规手段是在前向通道串联二阶陷波器 $N(s)=\frac{s^2+2\zeta_z\omega_r s+\omega_r^2}{s^2+2\zeta_p\omega_r s+\omega_r^2}$（$\zeta_z\ll\zeta_p$，数字实现须采用频率预畸变双线性变换 $\omega_d=\frac{2}{T_s}\tan\frac{\omega_r T_s}{2}$ 防止离散化中心频率漂移）。然而当机械臂位形大幅变化引起负载惯量 $J_l(\mathbf{q})$ 与谐振频率 $\omega_r(\mathbf{q})$ 实时漂移时，固定窄带陷波器容易失配漏出谐振峰，此时更系统的出路是在谐振频段覆盖乘性不确定权函数 $W_3(s)$，交由下文 $H_\infty$ 或 $\mu$ 综合统一整形。

<a id="sec-data-driven"></a>
## 直接数据驱动控制：Willems 引理、DeePC 与系统级综合
既然“先辨识状态空间模型、再综合控制器”需要两阶段串联且转换建模误差复杂，能否直接用一段离线实验轨迹来参数化系统的全体合法未来轨迹？Willems 等 [Willems et al., 2005]从行为系统理论出发给出了肯定回答：

<a id="thm-willems"></a>

> [!WARNING]
> **定理 18.4：Willems 基本引理 [Willems et al., 2005]**
>
> 设可控线性定常系统阶数为 $n$、输入维数为 $m$。若长度为 $T$ 的一条离线实测输入输出轨迹 $(u_{[0,T-1]}^d,y_{[0,T-1]}^d)$ 中，输入序列 $u^d$ 满足 $(L+n)$ 阶持续激励（即块 Hankel 矩阵 $\mathcal{H}_{L+n}(u^d)$ 行满秩），则该系统任意长度为 $L$ 的合法输入输出轨迹 $(u_{[0,L-1]},y_{[0,L-1]})\in\mathfrak{B}_L$ 当且仅当属于数据块 Hankel 矩阵的列张成空间：
>
>
> $$
> \operatorname{colspan}\begin{bmatrix}\mathcal{H}_L(u^d)\\\mathcal{H}_L(y^d)\end{bmatrix} = \mathfrak{B}_L.
> $$
>

将长度 $L=T_{\mathrm{ini}}+N$ 的数据 Hankel 矩阵上下切分为过去初始化窗 $(\mathbf{U}_p,\mathbf{Y}_p)$（窗长 $T_{\mathrm{ini}}$）与未来预测窗 $(\mathbf{U}_f,\mathbf{Y}_f)$（时域 $N$），Coulson、Lygeros 与 Dörfler [Coulson et al., 2019]提出了**数据使能预测控制**（DeePC）：

<a id="eq-deepc"></a>

$$
\min_{\mathbf{g},\,\mathbf{u},\,\mathbf{y}}\ \sum_{k=0}^{N-1}\bigl(\|\mathbf{y}_k-\mathbf{r}_k\|_{\mathbf{Q}}^2+\|\mathbf{u}_k\|_{\mathbf{R}}^2\bigr)
  \quad\text{s.t.}\quad
  \begin{bmatrix}\mathbf{U}_p\\\mathbf{Y}_p\\\mathbf{U}_f\\\mathbf{Y}_f\end{bmatrix}\mathbf{g}
  = \begin{bmatrix}\mathbf{u}_{\mathrm{ini}}\\\mathbf{y}_{\mathrm{ini}}\\\mathbf{u}\\\mathbf{y}\end{bmatrix},\quad
  \mathbf{u}\in\mathcal{U},\ \mathbf{y}\in\mathcal{Y}. \tag{18.9}
$$

<a id="thm-deepc-mpc"></a>

> [!WARNING]
> **定理 18.5：确定性 DeePC 与模型预测控制的等价性 [Coulson et al., 2019]**
>
> 对无噪可控可观的 $n$ 阶线性定常系统，若离线数据输入满足 $(T_{\mathrm{ini}}+N+n)$ 阶持续激励，且初始化窗长满足 $T_{\mathrm{ini}}\ge\nu$（$\nu\le n$ 为系统的能观指数），则过去轨迹匹配方程 $[\mathbf{U}_p;\mathbf{Y}_p]\mathbf{g}=[\mathbf{u}_{\mathrm{ini}};\mathbf{y}_{\mathrm{ini}}]$ 唯一隐式锁定当前内部状态 $\mathbf{x}_0$，优化问题 [式 (18.9)](#eq-deepc) 与已知精确状态空间模型的约束 MPC（第五部）具有完全相同的可行输出–输入轨迹集与最优控制解。

在含测量噪声或弱非线性的实际系统中，含噪数据矩阵满秩会使精确等式约束不可行或过拟合噪声，须在目标函数中加入系数正则与过去输出松弛罚项 $+\lambda_g\|\mathbf{g}\|_2^2+\lambda_y\|\boldsymbol{\sigma}_y\|_2^2$（并将第二行改为 $\mathbf{Y}_p\mathbf{g}=\mathbf{y}_{\mathrm{ini}}+\boldsymbol{\sigma}_y$） [Coulson et al., 2019]。另一条现代凸化路线是**系统级综合**（System Level Synthesis, SLS） [Anderson et al., 2019]：对离散状态空间 $\mathbf{x}_{k+1}=\mathbf{A}\mathbf{x}_k+\mathbf{B}\mathbf{u}_k+\mathbf{w}_k$，直接将过程扰动 $\mathbf{w}$ 到闭环状态与输入的脉冲响应算子 $\{\boldsymbol{\Phi}_x(z),\boldsymbol{\Phi}_u(z)\}$（满足 $[\mathbf{x};\mathbf{u}]=[\boldsymbol{\Phi}_x;\boldsymbol{\Phi}_u]\mathbf{w}$）作为优化变量，则全体内稳定动态状态反馈控制器 $\mathbf{u}=\mathbf{K}(z)\mathbf{x}$（由 $\mathbf{K}=\boldsymbol{\Phi}_u\boldsymbol{\Phi}_x^{-1}$ 恢复）被精确刻画为仿射子空间约束：

<a id="eq-sls-affine"></a>

$$
\begin{bmatrix}z\mathbf{I}-\mathbf{A} & -\mathbf{B}\end{bmatrix}
  \begin{bmatrix}\boldsymbol{\Phi}_x(z)\\\boldsymbol{\Phi}_u(z)\end{bmatrix} = \mathbf{I},\qquad \boldsymbol{\Phi}_x,\boldsymbol{\Phi}_u\in\frac{1}{z}\mathcal{RH}_\infty. \tag{18.10}
$$

由于约束 [式 (18.10)](#eq-sls-affine) 对 $(\boldsymbol{\Phi}_x,\boldsymbol{\Phi}_u)$ 完全仿射线性，我们既能直接施加局部通信稀疏约束实现大规模分布式控制，又能结合有限样本辨识误差界推导出端到端学习型 LQR 的样本复杂度次优保证 [Dean et al., 2020]。

<a id="sec-robust-mu"></a>
## 鲁棒稳定性分析：小增益、结构奇异值与 IQC
辨识得到的名义模型周围总围绕着一族参数摄动与高频未建模动态。鲁棒控制的标准建模手术是利用**线性分式变换**（Linear Fractional Transformation, LFT），把所有归一化的不确定算子块拼成块对角阵 $\boldsymbol{\Delta}$（满足 $\|\boldsymbol{\Delta}\|_\infty\le 1$）从对象上通道拉出，把待设计的控制器 $\mathbf{K}(s)$ 挂在下通道（与 Zhou–Doyle–Glover [Zhou et al., 1996]约定一致）。对分块算子 $\mathbf{M}=\begin{bsmallmatrix}\mathbf{M}_{11}&\mathbf{M}_{12}\\\mathbf{M}_{21}&\mathbf{M}_{22}\end{bsmallmatrix}$，下 LFT 与上 LFT 分别定义为

<a id="eq-lower-lft"></a>
<a id="eq-upper-lft"></a>

$$
\begin{align*}
\mathcal{F}_l(\mathbf{M},\mathbf{K}) &= \mathbf{M}_{11}+\mathbf{M}_{12}\mathbf{K}(\mathbf{I}-\mathbf{M}_{22}\mathbf{K})^{-1}\mathbf{M}_{21}, \tag{18.11} \\
\mathcal{F}_u(\mathbf{M},\boldsymbol{\Delta}) &= \mathbf{M}_{22}+\mathbf{M}_{21}\boldsymbol{\Delta}(\mathbf{I}-\mathbf{M}_{11}\boldsymbol{\Delta})^{-1}\mathbf{M}_{12}. \tag{18.12}
\end{align*}
$$

一旦控制器 $\mathbf{K}$ 闭合下通道得到标称稳定传递矩阵 $\mathbf{M}(s)=\mathcal{F}_l(\mathbf{P},\mathbf{K})\in\mathcal{RH}_\infty$（这里简记其面对不确定性的上块），闭环鲁棒稳定性就化归为判断标准正反馈回路 $(\mathbf{I}-\mathbf{M}\boldsymbol{\Delta})^{-1}$ 对不确定集内一切允许的 $\boldsymbol{\Delta}$ 是否保持良定且内稳定。

当不确定集是无任何内部结构的**非结构化满块复摄动**（$\|\boldsymbol{\Delta}\|_\infty=\sup_\omega\bar{\sigma}(\boldsymbol{\Delta}(\mathrm{j}\omega))\le 1/\gamma$）时，充要答案由频域小增益定理给出：

<a id="thm-small-gain"></a>

> [!WARNING]
> **定理 18.6：频域 $\mathcal{H}_\infty$ 小增益定理 [Zames, 1966; Zhou et al., 1996]**
>
> 设名义闭环传递矩阵 $\mathbf{M}(s)\in\mathcal{RH}_\infty$，给定 $\gamma>0$。反馈互联对一切满足 $\|\boldsymbol{\Delta}\|_\infty\le 1/\gamma$ 的满块稳定摄动 $\boldsymbol{\Delta}\in\mathcal{RH}_\infty$ 皆良定且内稳定，**当且仅当**
>
>
> $$
> \|\mathbf{M}\|_\infty := \sup_{\omega\in\mathbb{R}}\bar{\sigma}\bigl(\mathbf{M}(\mathrm{j}\omega)\bigr) < \gamma
> $$
>
>
> （归一化 $\|\boldsymbol{\Delta}\|_\infty\le 1$ 下即 $\|\mathbf{M}\|_\infty<1$）。

### 结构奇异值 $\mu$ 与上下界夹逼

在多变量物理系统中，各关节质量误差、各通道执行器不确定性彼此独立，不确定矩阵天然呈块对角结构

$$
\mathbf{B}_{\boldsymbol{\Delta}} := \bigl\{\boldsymbol{\Delta}=\operatorname{diag}(\delta_1\mathbf{I}_{r_1},\dots,\delta_S\mathbf{I}_{r_S},\boldsymbol{\Delta}_1,\dots,\boldsymbol{\Delta}_F) : \bar{\sigma}(\boldsymbol{\Delta})\le 1\bigr\}.
$$

若仍套用满块小增益条件 $\bar{\sigma}(\mathbf{M}(\mathrm{j}\omega))<1$，相当于把不可能同时出现的非对角跨通道串扰也算进了最坏情况，设计结果往往极端保守。Doyle [Doyle, 1982]引入**结构奇异值**（structured singular value）精确剥离了这一保守性：

<a id="def-mu"></a>

> [!TIP]
> **定义 18.2：结构奇异值 $\mu_{\boldsymbol{\Delta}}(\mathbf{M})$ [Doyle, 1982]**
>
> 给定复矩阵 $\mathbf{M}\in\mathbb{C}^{n\times n}$ 与不确定块结构集 $\boldsymbol{\Delta}\subseteq\mathbb{C}^{n\times n}$，定义
>
>
> $$
> \mu_{\boldsymbol{\Delta}}(\mathbf{M}) := \frac{1}{\min\bigl\{\bar{\sigma}(\boldsymbol{\Delta}) : \boldsymbol{\Delta}\in\boldsymbol{\Delta},\ \det(\mathbf{I}-\mathbf{M}\boldsymbol{\Delta})=0\bigr\}};
> $$
>
>
> 若不存在任何 $\boldsymbol{\Delta}\in\boldsymbol{\Delta}$ 使 $\mathbf{I}-\mathbf{M}\boldsymbol{\Delta}$ 奇异，则定义 $\mu_{\boldsymbol{\Delta}}(\mathbf{M})=0$。

物理上，$1/\mu_{\boldsymbol{\Delta}}(\mathbf{M}(\mathrm{j}\omega))$ 正是在频率 $\omega$ 处能把闭环推到奇异失稳边界的最小结构化摄动范数。由此立即得到结构化鲁棒稳定的充要判据：

<a id="thm-mu-rs"></a>

> [!WARNING]
> **定理 18.7：结构化鲁棒稳定与鲁棒性能的 $\mu$ 判据 [Packard et al., 1993; Zhou et al., 1996]**
>
> 设名义矩阵 $\mathbf{M}(s)\in\mathcal{RH}_\infty$。闭环对不确定球 $\mathbf{B}_{\boldsymbol{\Delta}}$ 内一切稳定结构化摄动鲁棒稳定，当且仅当 $\sup_{\omega\in\mathbb{R}}\mu_{\boldsymbol{\Delta}}\bigl(\mathbf{M}(\mathrm{j}\omega)\bigr)<1$（若把性能通道从 $\mathbf{w}$ 到 $\mathbf{z}$ 的范数要求 $\|\mathcal{F}_u(\mathbf{M},\boldsymbol{\Delta})\|_\infty<1$ 等价折算为一个虚拟满块 $\boldsymbol{\Delta}_P$ 并入扩充结构 $\tilde{\boldsymbol{\Delta}}=\operatorname{diag}(\boldsymbol{\Delta},\boldsymbol{\Delta}_P)$，则**鲁棒性能**充要地等价于 $\sup_\omega\mu_{\tilde{\boldsymbol{\Delta}}}(\mathbf{M}(\mathrm{j}\omega))<1$）。

在计算层面，一般混合块结构下精确求 $\mu$ 是 NP-难问题，核心分析与综合均建立在可计算的上下界夹逼之上。对于包含标量单位倍数块 $\{\delta\mathbf{I}_n:\delta\in\mathbb{C}\}$ 的**复块对角结构** $\boldsymbol{\Delta}\subseteq\mathbb{C}^{n\times n}$，成立标准夹逼链 [Packard et al., 1993]：

<a id="eq-d-scaling"></a>

$$
\rho(\mathbf{M}) \le \max_{\mathbf{U}\in\mathcal{U}}\rho(\mathbf{U}\mathbf{M}) = \mu_{\boldsymbol{\Delta}}(\mathbf{M}) \le \inf_{\mathbf{D}\in\mathcal{D}}\bar{\sigma}(\mathbf{D}\mathbf{M}\mathbf{D}^{-1}) \le \bar{\sigma}(\mathbf{M}), \tag{18.13}
$$

其中基本下界是矩阵 $\mathbf{M}$ 的**谱半径** $\rho(\mathbf{M})$（当结构退化为单一重复复标量块 $\boldsymbol{\Delta}=\{\delta\mathbf{I}_n:\delta\in\mathbb{C}\}$ 时左端取等号 $\mu_{\boldsymbol{\Delta}}(\mathbf{M})=\rho(\mathbf{M})$），基本上界是最大奇异值 $\bar{\sigma}(\mathbf{M})$（当结构退化为单一满复块 $\boldsymbol{\Delta}=\mathbb{C}^{n\times n}$ 时右端取等号 $\mu_{\boldsymbol{\Delta}}(\mathbf{M})=\bar{\sigma}(\mathbf{M})$）；$\mathcal{U}$ 为与 $\boldsymbol{\Delta}$ 同分块的块对角酉矩阵集合（实用下界通过功率迭代算法寻找 $\rho(\mathbf{U}\mathbf{M})$ 的局部极大值），$\mathcal{D}$ 为与一切 $\boldsymbol{\Delta}\in\boldsymbol{\Delta}$ 可交换（$\mathbf{D}\boldsymbol{\Delta}=\boldsymbol{\Delta}\mathbf{D}$）的可逆对称正定缩放矩阵集合（最小化 $\bar{\sigma}(\mathbf{D}\mathbf{M}\mathbf{D}^{-1})$ 可化为凸线性矩阵不等式求解；Packard 与 Doyle [Packard et al., 1993]证明当重复标量块数 $S$ 与满块数 $F$ 满足 $2S+F\le 3$ 时，该 D-缩放上界恒等于真值 $\mu_{\boldsymbol{\Delta}}(\mathbf{M})$）。[图 18.2](#fig-mu-vs-sigma) 用一个 $2\times 2$ 对角不确定系统展示了三条频域曲线的严格分层关系。

需要特别注意实参数不确定块与复动态不确定块的区别：式 式 [(18.13)](#eq-d-scaling) 左端的谱半径下界 $\rho(\mathbf{M})\le\mu_{\boldsymbol{\Delta}}(\mathbf{M})$ 依赖标量 $\delta$ 可取任意**复数**。如果摄动仅限于**实参数**（如纯实刚度摄动 $\boldsymbol{\Delta}=\{\delta\mathbf{I}_2:\delta\in\mathbb{R}\}$），取正交旋转阵 $\mathbf{M}=\begin{psmallmatrix}0&-1\\1&0\end{psmallmatrix}$ 检验可知，对一切实数 $\delta\in\mathbb{R}$ 都有 $\det(\mathbf{I}-\delta\mathbf{M})=1+\delta^2>0$ 恒不奇异，故实结构奇异值 $\mu_{\boldsymbol{\Delta}}(\mathbf{M})=0$，严格小于复谱半径 $\rho(\mathbf{M})=1$（也小于最小奇异值 $\underline{\sigma}(\mathbf{M})=1$）！实结构下的基本下界应换为实谱半径 $\rho_{\mathbb{R}}(\mathbf{M})=\max(\{0\}\cup\{|\lambda|:\lambda\in\lambda(\mathbf{M})\cap\mathbb{R}\})$。

<a id="fig-mu-vs-sigma"></a>

![图 18.2](assets/fig_mu_vs_sigma.svg)

*图 18.2：复对角不确定结构 $\boldsymbol{\Delta}=\operatorname{diag}(\delta_1,\delta_2)$ 下三条频域指标的分层对比（$\mathbf{M}(s)=\frac{1}{0.25s+1}\begin{psmallmatrix}0.9&1.2\\-0.3&-0.5\end{psmallmatrix}$）。零频处满块最大奇异值上界为 $\bar{\sigma}(\mathbf{M}(0))=1.6084$（保守要求将回路增益压低约 $37.8\%$），计入对角结构后的精确值收紧为 $\mu_{\boldsymbol{\Delta}}(\mathbf{M}(0))=0.7+\sqrt{0.4}\approx 1.3325$（仅需将回路增益压低约 $25\%$ 即可跨入鲁棒稳定阈值 $1$ 以下），基本下界为谱半径 $\rho(\mathbf{M}(0))=0.2+\sqrt{0.13}\approx 0.5606$。*

利用上界 [式 (18.13)](#eq-d-scaling) 设计鲁棒控制器的标准工程流程是交替固定一组变量的 **D–K 迭代**：

<a id="alg-dk"></a>

> [!NOTE]
> **算法 18.2：D–K 迭代 $\mu$ 综合**
>
> 初始化缩放传递矩阵 $\mathbf{D}(s)=\mathbf{I}$。重复以下三步直至峰值不再显著下降：(1) **K 步**：固定当前稳定最小相位有理矩阵 $\mathbf{D}(s)$，求解标准 $H_\infty$ 综合问题 $\min_{\mathbf{K}}\|\mathbf{D}\mathcal{F}_l(\mathbf{P},\mathbf{K})\mathbf{D}^{-1}\|_\infty$；(2) **D 步**：固定所得控制器 $\mathbf{K}(s)$，在离散频率网格 $\omega_k$ 上逐频求解凸半定规划 $\min_{\mathbf{D}_k\in\mathcal{D}}\bar{\sigma}(\mathbf{D}_k\mathbf{M}(\mathrm{j}\omega_k)\mathbf{D}_k^{-1})$；(3) **有理拟合步**：用低阶稳定且最小相位的实有理传递函数拟合各频点缩放幅值并吸收进广义对象（因 $(\mathbf{K},\mathbf{D})$ 联合非凸，迭代收敛于驻点而非必为全局极小）。

### 积分二次约束（IQC）统一判据

当反馈回路中的不确定块 $\boldsymbol{\Delta}$ 包含饱和、死区、时变延迟或 ReLU 神经网络激活层等非线性算子时，Megretski 与 Rantzer [Megretski et al., 1997]提出的**积分二次约束**（Integral Quadratic Constraints, IQC）将小增益、无源性与圆/Popov 判据全部收归于同一个频域乘子定理：

<a id="thm-iqc"></a>

> [!WARNING]
> **定理 18.8：IQC 鲁棒稳定性定理 [Megretski et al., 1997]**
>
> 称有界因果算子 $\boldsymbol{\Delta}:\mathcal{L}_2\to\mathcal{L}_2$ 满足由有界可测厄米自伴乘子 $\boldsymbol{\Pi}(\mathrm{j}\omega)=\boldsymbol{\Pi}(\mathrm{j}\omega)^*$ 定义的积分二次约束，若对一切平方可积信号 $v\in\mathcal{L}_2$ 及其输出 $w=\boldsymbol{\Delta}(v)$（傅里叶变换记为 $\hat v,\hat w$）有
>
>
> $$
> \int_{-\infty}^{\infty} \begin{bmatrix}\hat v(\mathrm{j}\omega)\\\hat w(\mathrm{j}\omega)\end{bmatrix}^* \boldsymbol{\Pi}(\mathrm{j}\omega) \begin{bmatrix}\hat v(\mathrm{j}\omega)\\\hat w(\mathrm{j}\omega)\end{bmatrix}\,\mathrm{d}\omega \ge 0.
> $$
>
>
> 对线性稳定对象 $\mathbf{G}\in\mathcal{RH}_\infty$ 与算子 $\boldsymbol{\Delta}$ 构成的正反馈互联 $v=\mathbf{G}w+e,\ w=\boldsymbol{\Delta}(v)$，若：(1) 对一切同伦参数 $\tau\in[0,1]$，回路 $(\mathbf{G},\tau\boldsymbol{\Delta})$ 良定；(2) 对一切 $\tau\in[0,1]$，$\tau\boldsymbol{\Delta}$ 皆满足 $\boldsymbol{\Pi}$ 定义的 IQC；(3) 存在 $\varepsilon>0$ 使对一切 $\omega\in\mathbb{R}\cup\{\infty\}$ 成立严格频域不等式
>
>
> $$
> \begin{bmatrix}\mathbf{G}(\mathrm{j}\omega)\\\mathbf{I}\end{bmatrix}^* \boldsymbol{\Pi}(\mathrm{j}\omega) \begin{bmatrix}\mathbf{G}(\mathrm{j}\omega)\\\mathbf{I}\end{bmatrix} \preceq -\varepsilon\mathbf{I},
> $$
>
>
> 则反馈互联 $\mathcal{L}_2$ 输入输出稳定。

借助 [定理 17.12](17_非线性李雅普诺夫稳定性、无源性与反步法.md#thm-lyap-kyp) 的 KYP 引理，无穷多个频率点上的不等式 (3) 可以等价转化为单一有限维线性矩阵不等式（LMI），从而直接用凸半定规划检验含饱和或神经网络控制器的闭环鲁棒稳定性 [Fazlyab et al., 2022]（[表 18.5](#tab-iqc)）。

<a id="tab-iqc"></a>

*表 18.5：IQC 乘子 $\boldsymbol{\Pi}(\mathrm{j}\omega)$ 对经典鲁棒与非线性稳定判据的统一涵盖*

| 不确定算子 $\boldsymbol{\Delta}$ 的性质 | 对应的厄米乘子 $\boldsymbol{\Pi}(\mathrm{j}\omega)$ | 还原出的经典判据 |
|:---|:---|:---|
| 范数有界 $\Vert \boldsymbol{\Delta}\Vert \le\gamma$ | $\operatorname{diag}(\gamma^2\mathbf{I},\,-\mathbf{I})$ | 小增益定理（[定理 18.6](#thm-small-gain)） |
| 无源算子 $\langle v,\boldsymbol{\Delta}v\rangle\ge 0$ | $\begin{bsmallmatrix}\mathbf{0}&\mathbf{I}\\\mathbf{I}&\mathbf{0}\end{bsmallmatrix}$（对负反馈加负号） | 无源互联定理（[定理 17.11](17_非线性李雅普诺夫稳定性、无源性与反步法.md#thm-lyap-passivity-interconnect)） |
| 静态扇形非线性 $\phi(v)\in[\alpha v,\beta v]$ | 扇形交叉对称常矩阵 | 绝对稳定性圆判据（Circle Criterion） |
| 斜率受限单调时不变非线性 | 频变 Zames–Falb 动态乘子 | Popov 判据及神经网络斜率紧验证 |

<a id="sec-hinf-synth"></a>
## 鲁棒 $H_\infty$ 输出反馈综合与回路成形
明确了“闭环传递函数范数小于 $\gamma$ 即可对抗有界摄动”，下一步就是综合：给定广义被控对象 $\mathbf{P}(s)$，如何求出一个能仅凭含噪测量输出 $\mathbf{y}$ 运行的动态控制器 $\mathbf{K}(s)$，使闭环内稳定且从外部最坏扰动 $\mathbf{w}$ 到受控评价输出 $\mathbf{z}$ 的诱导 $\mathcal{L}_2$ 增益满足 $\|\mathbf{T}_{zw}\|_\infty = \|\mathcal{F}_l(\mathbf{P},\mathbf{K})\|_\infty < \gamma$？

从零和微分博弈视角看 [Bacs, 1995]，$\|\mathbf{T}_{zw}\|_\infty<\gamma$ 等价于极小化控制方 $\mathbf{u}$ 能在最坏扰动对手 $\mathbf{w}$ 的对抗下保证 $\int_0^\infty(\|\mathbf{z}(t)\|^2-\gamma^2\|\mathbf{w}(t)\|^2)\,\mathrm{d}t\le 0$（$\mathbf{x}(0)=\mathbf{0}$）。在全状态可测时，[第 16 章](16_LQR、LQG与Riccati方程深度解析.md) 已给出其鞍点策略由单条博弈代数 Riccati 方程决定：

<a id="eq-game-riccati"></a>

$$
\mathbf{A}^\top\mathbf{P}_\infty + \mathbf{P}_\infty\mathbf{A} + \mathbf{P}_\infty\bigl(\gamma^{-2}\mathbf{B}_1\mathbf{B}_1^\top - \mathbf{B}_2\mathbf{R}^{-1}\mathbf{B}_2^\top\bigr)\mathbf{P}_\infty + \mathbf{C}_1^\top\mathbf{C}_1 = \mathbf{0}, \tag{18.14}
$$

二次项中正号项 $+\gamma^{-2}\mathbf{P}_\infty\mathbf{B}_1\mathbf{B}_1^\top\mathbf{P}_\infty$ 刻画最坏扰动顺着价值梯度破坏系统的推力。在实际设计中，最常用的广义对象构造是**混合灵敏度综合**：以低通权重 $W_1(s)$ 压低低频跟踪误差、以高通或常数权重 $W_2(s)$ 限制控制幅值、以覆盖高频乘性模型误差包络的高通权重 $W_3(s)$ 压低高频补灵敏度，求解

<a id="eq-mixed-sens"></a>

$$
\left\|\begin{bmatrix}W_1\mathbf{S}\\ W_2\mathbf{K}\mathbf{S}\\ W_3\mathbf{T}\end{bmatrix}\right\|_\infty < \gamma. \tag{18.15}
$$

### DGKF 输出反馈双 Riccati 定理

1989 年 Doyle、Glover、Khargonekar 与 Francis（简称 DGKF） [Doyle et al., 1989]发表了里程碑式的状态空间输出反馈 $H_\infty$ 解，将原本高度复杂的频域插值理论彻底化简为与 LQG 同阶的**两条对偶代数 Riccati 方程外加一条谱半径耦合条件**。考虑广义对象

$$
\dot{\mathbf{x}}=\mathbf{A}\mathbf{x}+\mathbf{B}_1\mathbf{w}+\mathbf{B}_2\mathbf{u},\qquad
  \mathbf{z}=\mathbf{C}_1\mathbf{x}+\mathbf{D}_{12}\mathbf{u},\qquad
  \mathbf{y}=\mathbf{C}_2\mathbf{x}+\mathbf{D}_{21}\mathbf{w},
$$

并满足标准正交简化假设：(A1) $(\mathbf{A},\mathbf{B}_2)$ 可镇定且 $(\mathbf{C}_2,\mathbf{A})$ 可检测；(A2) 控制权归一且与状态代价正交 $\mathbf{D}_{12}^\top[\mathbf{C}_1\ \ \mathbf{D}_{12}]=[\mathbf{0}\ \ \mathbf{I}]$，测量噪声权归一且与过程扰动正交 $\begin{bmatrix}\mathbf{B}_1\\\mathbf{D}_{21}\end{bmatrix}\mathbf{D}_{21}^\top=\begin{bmatrix}\mathbf{0}\\\mathbf{I}\end{bmatrix}$；(A3) 对一切 $\omega\in\mathbb{R}$，矩阵 $\begin{bsmallmatrix}\mathbf{A}-\mathrm{j}\omega\mathbf{I}&\mathbf{B}_2\\\mathbf{C}_1&\mathbf{D}_{12}\end{bsmallmatrix}$ 列满秩且 $\begin{bsmallmatrix}\mathbf{A}-\mathrm{j}\omega\mathbf{I}&\mathbf{B}_1\\\mathbf{C}_2&\mathbf{D}_{21}\end{bsmallmatrix}$ 行满秩（无虚轴不变零点）。

<a id="thm-dgkf"></a>

> [!WARNING]
> **定理 18.9：DGKF 输出反馈 $H_\infty$ 双 Riccati 充要定理 [Doyle et al., 1989; Zhou et al., 1996]**
>
> 在标准假设 (A1)–(A3) 下，存在真分式输出反馈控制器 $\mathbf{K}(s)$ 使闭环内稳定且 $\|\mathbf{T}_{zw}\|_\infty<\gamma$，**当且仅当**以下三条条件同时成立：
>
> 1.  **控制侧博弈 Riccati 可解**：存在对称半正定解 $\mathbf{X}_\infty\succeq\mathbf{0}$ 满足
>
>
> $$
> \mathbf{A}^\top\mathbf{X}_\infty + \mathbf{X}_\infty\mathbf{A} + \mathbf{X}_\infty\bigl(\gamma^{-2}\mathbf{B}_1\mathbf{B}_1^\top - \mathbf{B}_2\mathbf{B}_2^\top\bigr)\mathbf{X}_\infty + \mathbf{C}_1^\top\mathbf{C}_1 = \mathbf{0},
> $$
>
>
>     且哈密顿稳定子空间矩阵 $\mathbf{A} + \bigl(\gamma^{-2}\mathbf{B}_1\mathbf{B}_1^\top - \mathbf{B}_2\mathbf{B}_2^\top\bigr)\mathbf{X}_\infty$ 为 Hurwitz 矩阵；
>
> 2.  **滤波侧对偶博弈 Riccati 可解**：存在对称半正定解 $\mathbf{Y}_\infty\succeq\mathbf{0}$ 满足
>
>
> $$
> \mathbf{A}\mathbf{Y}_\infty + \mathbf{Y}_\infty\mathbf{A}^\top + \mathbf{Y}_\infty\bigl(\gamma^{-2}\mathbf{C}_1^\top\mathbf{C}_1 - \mathbf{C}_2^\top\mathbf{C}_2\bigr)\mathbf{Y}_\infty + \mathbf{B}_1\mathbf{B}_1^\top = \mathbf{0},
> $$
>
>
>     且对偶稳定子空间矩阵 $\mathbf{A} + \mathbf{Y}_\infty\bigl(\gamma^{-2}\mathbf{C}_1^\top\mathbf{C}_1 - \mathbf{C}_2^\top\mathbf{C}_2\bigr)$ 为 Hurwitz 矩阵；
>
> 3.  **控制–估计耦合谱半径条件**：$\rho(\mathbf{X}_\infty\mathbf{Y}_\infty) < \gamma^2$。
>
> 满足上述条件时，阶数等于对象状态维数 $n$ 的中心控制器由最坏扰动预估状态观测器与状态反馈拼成：
>
>
> $$
> \dot{\hat{\mathbf{x}}} = \mathbf{A}\hat{\mathbf{x}} + \bigl(\gamma^{-2}\mathbf{B}_1\mathbf{B}_1^\top - \mathbf{B}_2\mathbf{B}_2^\top\bigr)\mathbf{X}_\infty\hat{\mathbf{x}} + \mathbf{Z}_\infty\mathbf{L}_\infty(\mathbf{y}-\mathbf{C}_2\hat{\mathbf{x}}),\qquad
>   \mathbf{u} = -\mathbf{B}_2^\top\mathbf{X}_\infty\hat{\mathbf{x}},
> $$
>
>
> 其中 $\mathbf{L}_\infty=\mathbf{Y}_\infty\mathbf{C}_2^\top$，$\mathbf{Z}_\infty=(\mathbf{I}-\gamma^{-2}\mathbf{Y}_\infty\mathbf{X}_\infty)^{-1}$。

细读 [定理 18.9](#thm-dgkf) 条件 (2) 的矩阵结构，可以清晰看到它与条件 (1) 严格遵循 $(\mathbf{A},\mathbf{B}_1,\mathbf{B}_2,\mathbf{C}_1)\leftrightarrow(\mathbf{A}^\top,\mathbf{C}_1^\top,\mathbf{C}_2^\top,\mathbf{B}_1^\top)$ 的控制–估计对偶律：因此在滤波稳定性判据矩阵 $\mathbf{A}+\mathbf{Y}_\infty(\gamma^{-2}\mathbf{C}_1^\top\mathbf{C}_1-\mathbf{C}_2^\top\mathbf{C}_2)$ 中，括号内正项必须是评价输出矩阵 $\gamma^{-2}\mathbf{C}_1^\top\mathbf{C}_1$，且 $\mathbf{Y}_\infty$ 必须位于括号**左侧**！当令性能指标放宽至 $\gamma\to\infty$ 时，$\gamma^{-2}$ 项归零、耦合因子 $\mathbf{Z}_\infty\to\mathbf{I}$、条件 (3) 自动满足，两条 Riccati 方程分别精确退化为标准 LQR 控制方程与卡尔曼–布西滤波方程，滤波稳定矩阵退化为 $\mathbf{A}-\mathbf{Y}_2\mathbf{C}_2^\top\mathbf{C}_2=\mathbf{A}-\mathbf{L}_2\mathbf{C}_2$，中心控制器无缝还原为经典 LQG 分离结构（[第 16.6 节](16_LQR、LQG与Riccati方程深度解析.md#sec-lqr-separation)）。反过来，在有限 $\gamma$ 下分离原理之所以不再无条件成立（必须满足耦合上界 $\rho(\mathbf{X}_\infty\mathbf{Y}_\infty)<\gamma^2$），是因为观测器在估计状态时必须同时预判针对闭环性能输出 $\mathbf{z}$ 的最坏对手扰动 $\hat{\mathbf{w}}_{\mathrm{worst}}=\gamma^{-2}\mathbf{B}_1^\top\mathbf{X}_\infty\hat{\mathbf{x}}$。

### Glover–McFarlane 归一化互质因子回路成形

混合灵敏度 [式 (18.15)](#eq-mixed-sens) 需要人工指定权函数并做 $\gamma$ 二分搜索，且可能产生极点–零点相消隐患。Glover 与 McFarlane [Glover et al., 1989; McFarlane et al., 1990]提出的**归一化互质因子（NCF）$H_\infty$ 回路成形**将经典频域直觉与现代鲁棒保证结合在了一起：先用预/后置整形权函数把对象整形为期望开环奇异值曲线 $\mathbf{G}_s=W_2\mathbf{G}W_1$，对其做左归一化互质分解 $\mathbf{G}_s=\mathbf{M}_s^{-1}\mathbf{N}_s$（满足 $\mathbf{M}_s\mathbf{M}_s^\sim+\mathbf{N}_s\mathbf{N}_s^\sim=\mathbf{I}$），针对加性互质因子不确定性 $\tilde{\mathbf{G}}_s=(\mathbf{M}_s+\boldsymbol{\Delta}_M)^{-1}(\mathbf{N}_s+\boldsymbol{\Delta}_N)$（$\|[\boldsymbol{\Delta}_N,\boldsymbol{\Delta}_M]\|_\infty<\varepsilon$），无需任何迭代即可由 Hankel 范数直接算出最大可容忍鲁棒稳定裕度闭式解：

<a id="eq-ncf-eps"></a>

$$
\varepsilon_{\max} = \Bigl(1 - \bigl\|[\mathbf{N}_s\ \ \mathbf{M}_s]\bigr\|_H^2\Bigr)^{1/2} \in (0,1), \tag{18.16}
$$

一旦算得 $\varepsilon_{\max}\gtrsim 0.25$–$0.30$，即保证了全部奇异值通道同时拥有良好的增益与相位裕度，也与 Vinnicombe $\nu$-间隙度量 [Vinnicombe, 2001]定量挂钩（[表 18.6](#tab-ncf-vs-mixed)）。

<a id="tab-ncf-vs-mixed"></a>

*表 18.6：$H_\infty$ 混合灵敏度综合与 Glover–McFarlane 回路成形对比*

| 比较维度 | $H_\infty$ 混合灵敏度综合 | Glover–McFarlane NCF 回路成形 |
|:---|:---|:---|
| 设计调参对象 | 闭环传递矩阵包络权 $W_1,W_2,W_3$ | 开环奇异值形状整形器 $W_1,W_2$ |
| 最优裕度求解 | 需对 $\gamma$ 做二分迭代求解 | 由 Hankel 范数 [式 (18.16)](#eq-ncf-eps) 一步闭式给出 |
| 不稳定零极点相消风险 | 纯 $S/T$ 加权易诱发慢极点对消 | 同时约束 $(\mathbf{I},\mathbf{K})^\top(\mathbf{I}-\mathbf{G}_s\mathbf{K})^{-1}\mathbf{M}_s^{-1}$ 四块，杜绝相消 |
| 工程直观度 | 适合明确给定各频段误差/饱和界 | 直接继承经典控制开环回路整形经验 |

<a id="sec-robust-smc"></a>
## 滑模变结构控制
频域 $H_\infty$ 与 $\mu$ 综合通过线性动态高阶控制器把有界扰动的增益压低到 $\gamma$ 倍，但只要外部扰动持续非零，输出端总会留下与扰动成比例的稳态残差，且无法直接抵消大范围非线性未知动态。本节转向时域非线性鲁棒路线——**滑模变结构控制**（Sliding Mode Control, SMC） [Utkin, 1977; Slotine et al., 1991]：在状态空间中预先设计一张渐近稳定的低维切换超曲面 $s(\mathbf{x},t)=0$，通过高频切换控制把一切偏离该曲面的状态在**有限时间**内强行推上滑模面并锁死在其上；一旦进入滑动模态，与控制输入处于同一通道的匹配不确定性便被彻底屏蔽。

### 滑模面设计与有限时间到达条件

考虑单输入 $n$ 阶链式非线性系统

<a id="eq-smc-plant"></a>

$$
x^{(n)} = f(\mathbf{x}) + b(\mathbf{x})u + d(t),\qquad \mathbf{x}=[x,\dot x,\dots,x^{(n-1)}]^\top\in\mathbb{R}^n, \tag{18.17}
$$

其中漂移函数 $f(\mathbf{x})$ 与控制增益 $b(\mathbf{x})>0$ 仅已知标称估计 $\hat f(\mathbf{x}),\hat b(\mathbf{x})>0$，$d(t)$ 为有界未知外扰。给定光滑参考轨迹 $x_d(t)$，记跟踪误差为 $e(t)=x(t)-x_d(t)$，用微分算子多项式构造标量滑模变量：

<a id="eq-smc-surface"></a>

$$
s(\mathbf{x},t) = \left(\frac{\mathrm{d}}{\mathrm{d}t}+\lambda\right)^{n-1} e(t)
  = e^{(n-1)} + \binom{n-1}{1}\lambda e^{(n-2)} + \cdots + \lambda^{n-1}e,\qquad \lambda>0. \tag{18.18}
$$

如此构造的妙处在于降维解耦：方程 $s(\mathbf{x},t)\equiv 0$ 本身是一条以 $-\lambda<0$ 为 $(n-1)$ 重实根的齐次线性稳定微分方程——只要我们能把单个标量 $s(t)$ 驱动并维持在 $0$，全维跟踪误差 $(e,\dot e,\dots,e^{(n-1)})$ 就会自动沿滑模流形以时间常数 $1/\lambda$ 指数收敛到零！

<a id="def-smc-reaching"></a>

> [!TIP]
> **定义 18.3：滑模 $\eta$-到达条件**
>
> 若闭环控制律使滑模变量在一切 $s\neq 0$ 处满足李雅普诺夫不等式
>
>
> <a id="eq-smc-reaching"></a>
>
> $$
> s\,\dot s < 0\quad(\forall\,s\neq 0),\qquad\text{及强化的常速率到达条件}\quad \frac{1}{2}\frac{\mathrm{d}}{\mathrm{d}t}s^2 = s\,\dot s \le -\eta|s|\quad(\eta>0), \tag{18.19}
> $$
>
>
> 则称滑模面 $s=0$ 满足渐近（及有限时间 $\eta$-）到达条件。

<a id="thm-smc-finite-reach"></a>

> [!WARNING]
> **定理 18.10：有限时间到达与滑模面正向不变性**
>
> 若闭环对一切 $t\ge 0$ 满足 $\frac{1}{2}\frac{\mathrm{d}}{\mathrm{d}t}s^2 \le -\eta|s|$（$\eta>0$），则从任意初始偏离 $s(0)$ 出发，轨线必在有限时间
>
>
> <a id="eq-smc-treach"></a>
>
> $$
> t_r \le \frac{|s(0)|}{\eta} \tag{18.20}
> $$
>
>
> 内到达滑模面 $s=0$，且此后对一切 $t\ge t_r$ 恒有 $s(t)=0$。

证明只需观察 $|s|>0$ 时 $\frac{\mathrm{d}}{\mathrm{d}t}|s|=\operatorname{sign}(s)\dot s\le -\eta$，两边在 $[0,t]$ 上积分得 $|s(t)|\le|s(0)|-\eta t$，至迟在 $t_r=|s(0)|/\eta$ 触零，且在 $s=0$ 邻域两侧向量场相向指向面内，Filippov 微分包含解被永久锁在 $s\equiv 0$ 上。

### 等效控制、加性扰动与乘性控制增益不确定度下的切换律

以二阶系统 $n=2$（$s=\dot e+\lambda e$，一般 $n$ 阶只需将 $-\ddot x_d+\lambda\dot e$ 替换为 $-x_d^{(n)}+\sum_{k=1}^{n-1}\binom{n-1}{k}\lambda^k e^{(n-k)}$，推导完全相同）为例，对 $s$ 求一阶时间导数得 $\dot s = f(\mathbf{x})+b(\mathbf{x})u+d(t)-\ddot x_d+\lambda\dot e$。先在标称无扰假设（$f=\hat f,\ b=\hat b,\ d=0$）下令 $\dot s=0$，解出维持理想滑动所需的连续**等效控制**（Utkin 等效控制法）：

<a id="eq-smc-ueq"></a>

$$
u_{\mathrm{eq}}(\mathbf{x},t) = \hat b(\mathbf{x})^{-1}\hat u(\mathbf{x},t),\qquad
  \hat u(\mathbf{x},t) := -\hat f(\mathbf{x}) + \ddot x_d(t) - \lambda\dot e(t). \tag{18.21}
$$

为克服真实建模偏差与外扰把状态推向滑模面，在等效控制上叠加不连续切换项：

<a id="eq-smc-law"></a>

$$
u(\mathbf{x},t) = u_{\mathrm{eq}}(\mathbf{x},t) - \hat b(\mathbf{x})^{-1}K(\mathbf{x},t)\operatorname{sign}(s)
  = \hat b(\mathbf{x})^{-1}\bigl[\hat u(\mathbf{x},t) - K(\mathbf{x},t)\operatorname{sign}(s)\bigr]. \tag{18.22}
$$

将控制律 [式 (18.22)](#eq-smc-law) 代回真实一阶导数 $\dot s$，注意真实系统前乘的是未知真增益 $b(\mathbf{x})$ 而非标称 $\hat b(\mathbf{x})$，整理得到精确的闭环滑模动态：

$$
\dot s = \bigl(f(\mathbf{x})-\hat f(\mathbf{x})\bigr) + d(t) + \left(\frac{b(\mathbf{x})}{\hat b(\mathbf{x})} - 1\right)\hat u(\mathbf{x},t) - \frac{b(\mathbf{x})}{\hat b(\mathbf{x})}K(\mathbf{x},t)\operatorname{sign}(s).
$$

这一展开式揭示了一个极易疏忽的关键事实：当控制增益存在乘性不确定性（$b\neq\hat b$）时，不仅切换项的有效系数被缩放成了 $\frac{b}{\hat b}K$，名义补偿项 $\hat u$ 也会因未完全对消而额外泄露出一项随 $|\hat u|$ 变化的耦合扰动 $(\frac{b}{\hat b}-1)\hat u$！分两类情形给出严格的切换增益设计公式：

<a id="thm-smc-robust"></a>

> [!WARNING]
> **定理 18.11：匹配加性与乘性不确定性下的鲁棒滑模到达定理 [Slotine et al., 1991]**
>
> 对系统 [式 (18.17)](#eq-smc-plant) 施加滑模控制律 [式 (18.22)](#eq-smc-law)，记加性模型失配与外扰之和的已知上界为 $|f(\mathbf{x})-\hat f(\mathbf{x})|+|d(t)|\le F(\mathbf{x},t)$，给定 $\eta>0$：
>
> 1.  **控制增益精确已知**（$b(\mathbf{x})=\hat b(\mathbf{x})$）：闭环滑模一阶导数简化为 $\dot s = (f-\hat f+d)-K\operatorname{sign}(s)$，只需切换增益满足
>
>
> <a id="eq-smc-gain"></a>
>
> $$
> K(\mathbf{x},t) \ge F(\mathbf{x},t) + \eta, \tag{18.23}
> $$
>
>
>     即有 $\frac{1}{2}\frac{\mathrm{d}}{\mathrm{d}t}s^2 = s\dot s \le -(K-F)|s| \le -\eta|s|$；
>
> 2.  **控制增益存在有界乘性不确定性**：设真实增益正号确定且满足已知正上下界 $0<b_{\min}(\mathbf{x})\le b(\mathbf{x})\le b_{\max}(\mathbf{x})$。取标称增益为几何平均 $\hat b(\mathbf{x})=\sqrt{b_{\min}(\mathbf{x})b_{\max}(\mathbf{x})}$，定义增益不确定度比 $\beta(\mathbf{x}):=\sqrt{b_{\max}(\mathbf{x})/b_{\min}(\mathbf{x})}\ge 1$（从而 $\beta^{-1}\le b/\hat b\le\beta$）。若切换增益取为
>
>
> $$
> K(\mathbf{x},t) \ge \beta(\mathbf{x})\bigl(F(\mathbf{x},t)+\eta\bigr) + \bigl(\beta(\mathbf{x})-1\bigr)\bigl|\hat u(\mathbf{x},t)\bigr|
> $$
>
>
>     （或者若已知总集总扰动 $|f-\hat f+d+(b/\hat b-1)\hat u|\le D(\mathbf{x},t)$ 且 $b(\mathbf{x})/\hat b(\mathbf{x})\ge\beta_{\min}>0$，等价地取 $K\ge (D+\eta)/\beta_{\min}$），则对区间内一切允许的真实 $f,b,d$，闭环恒满足 $\frac{1}{2}\frac{\mathrm{d}}{\mathrm{d}t}s^2\le -\eta|s|$，有限时间到达滑模面并严格保持。

> [!NOTE]
> **证明**
>
> 情形 (1) 是情形 (2) 在 $\beta=1$ 时的直接退化。对情形 (2)，记比值 $\alpha := b(\mathbf{x})/\hat b(\mathbf{x})\in[\beta^{-1},\beta]$，则对任意 $s\neq 0$ 有
>
>
> $$
> s\dot s \le |s|\Bigl(F + |\alpha - 1|\cdot|\hat u| - \alpha K\Bigr) = \alpha|s|\left(\frac{F}{\alpha} + \left|1 - \frac{1}{\alpha}\right|\cdot|\hat u| - K\right).
> $$
>
>
> 要使右端不超过 $-\eta|s|$，只需对一切 $\alpha^{-1}\in[\beta^{-1},\beta]$ 保证 $K \ge \alpha^{-1}(F+\eta) + |\alpha^{-1}-1|\cdot|\hat u|$。右端关于 $\alpha^{-1}\in[\beta^{-1},\beta]$ 为凸分段线性函数，其最大值必在右端点 $\alpha^{-1}=\beta\ge 1$ 处取到，恰为 $\beta(F+\eta)+(\beta-1)|\hat u|$，证毕。

### 抖振抑制：边界层饱和与二阶超螺旋算法

不连续符号函数 $\operatorname{sign}(s)$ 在数字采样延迟与执行器有限带宽下会诱发轨线在 $s=0$ 两侧高频锯齿穿越——即**抖振**（chattering），不仅磨损齿轮传动，更可能直接激起 [第 18.6 节](#sec-freq-id) 的柔性关节谐振。工程上主要有三类消抖路线（[表 18.7](#tab-smc-chatter)）：

第一类是在滑模面两侧开辟厚度为 $\phi>0$ 的薄**边界层**，用连续饱和函数替换符号函数 [Slotine et al., 1991]：

<a id="eq-smc-sat"></a>

$$
\operatorname{sat}(s/\phi)=\begin{cases}s/\phi,&|s|\le\phi,\\\operatorname{sign}(s),&|s|>\phi,\end{cases}
  \qquad u = u_{\mathrm{eq}} - \hat b^{-1}K\operatorname{sat}(s/\phi). \tag{18.24}
$$

边界层外部保持有限时间到达 $|s|\le\phi$；层内退化为斜率 $K/\phi$ 的高增益连续反馈，彻底消除了切换抖振，代价是稳态跟踪误差放松到量级 $|e|\sim O(\phi/\lambda^{n-1})$ 的终极有界带内。

第二类与第三类是不牺牲零稳态精度的**高阶滑模**，其中应用最广的是 Levant [Levant et al., 1993]提出的二阶**超螺旋算法**（Super-Twisting Algorithm, STA）：它无需测量导数 $\dot s$，直接把不连续符号项藏进动态积分器 $v$ 内部，输出连续的控制信号 $u(t)$：

<a id="eq-sta-u"></a>
<a id="eq-sta-v"></a>

$$
\begin{align*}
u &= u_{\mathrm{eq}} - \hat b^{-1}\Bigl(k_1|s|^{1/2}\operatorname{sign}(s) - v\Bigr), \tag{18.25} \\
\dot v &= -k_2\operatorname{sign}(s). \tag{18.26}
\end{align*}
$$

当集总光滑扰动的变化率有界（$|\dot\Delta(t)|\le L$，注意此处不再允许瞬时阶跃跳变扰动）且增益满足 $k_2>L$ 及充分大的 $k_1$（工程常用充分参数 $k_1=1.5\sqrt{L},\ k_2=1.1L$）时，非光滑齐次李雅普诺夫函数可严格证明轨线在有限时间内同时实现 $s(t)=\dot s(t)=0$。

<a id="tab-smc-chatter"></a>

*表 18.7：三类滑模抖振治理技术对比*

| 治理方案 | 控制输入连续性 | 稳态收敛精度 | 额外前提或折中代价 |
|:---|:---|:---|:---|
| 边界层饱和 $\operatorname{sat}(s/\phi)$ | Lipschitz 连续 | 终极有界 $O(\phi/\lambda^{n-1})$ | 在消抖平滑度与稳态误差间折中 |
| 一般 $r$ 阶高阶滑模 | $(r-1)$ 阶导数不连续、$u$ 连续 | 有限时间精确归零 | 常需观测或微分器估计 $s,\dot s,\dots,s^{(r-1)}$ |
| 二阶超螺旋算法（STA） | 控制 $u(t)$ 绝对连续 | 有限时间 $s=\dot s=0$ | 仅需测 $s$，但要求扰动一阶导数有界 $\vert \dot\Delta\vert \le L$ |

### 多刚体机器人轨迹跟踪滑模控制与鲁棒路线对比

将滑模设计推广到 $n$ 自由度机械臂 $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}}+\mathbf{g}(\mathbf{q})=\boldsymbol{\tau}$ 的轨迹跟踪：给定光滑期望轨迹 $\mathbf{q}_d(t)$，记 $\mathbf{e}=\mathbf{q}-\mathbf{q}_d$，引入参考速度 $\dot{\mathbf{q}}_r:=\dot{\mathbf{q}}_d-\boldsymbol{\Lambda}\mathbf{e}$ 与向量滑模变量

<a id="eq-smc-robot-surface"></a>

$$
\mathbf{s} = \dot{\mathbf{q}} - \dot{\mathbf{q}}_r = \dot{\mathbf{e}} + \boldsymbol{\Lambda}\mathbf{e},\qquad \boldsymbol{\Lambda}=\boldsymbol{\Lambda}^\top\succ\mathbf{0}. \tag{18.27}
$$

避免对含不确定的惯量阵求逆（从而自然绕开乘性求逆耦合！），直接利用标称模型 $(\hat{\mathbf{M}},\hat{\mathbf{C}},\hat{\mathbf{g}})$ 构造力矩控制律：

<a id="eq-smc-robot-law"></a>

$$
\boldsymbol{\tau} = \hat{\mathbf{M}}(\mathbf{q})\ddot{\mathbf{q}}_r + \hat{\mathbf{C}}(\mathbf{q},\dot{\mathbf{q}})\dot{\mathbf{q}}_r + \hat{\mathbf{g}}(\mathbf{q}) - \mathbf{K}_d\mathbf{s} - \mathbf{K}_s\operatorname{sign}(\mathbf{s}), \tag{18.28}
$$

其中 $\mathbf{K}_d\succeq\mathbf{0}$，$\mathbf{K}_s=\operatorname{diag}(K_{s,1},\dots,K_{s,n})\succ\mathbf{0}$，$\operatorname{sign}(\mathbf{s})$ 按分量取符号。

<a id="thm-smc-robot"></a>

> [!WARNING]
> **定理 18.12：多刚体机械臂鲁棒滑模轨迹跟踪收敛性 [Slotine et al., 1991]**
>
> 取动能型候选函数 $V(\mathbf{s},\mathbf{q})=\frac{1}{2}\mathbf{s}^\top\mathbf{M}(\mathbf{q})\mathbf{s}$。利用 $\mathbf{M}\dot{\mathbf{s}}+\mathbf{C}\mathbf{s}=\boldsymbol{\tau}-\mathbf{M}\ddot{\mathbf{q}}_r-\mathbf{C}\dot{\mathbf{q}}_r-\mathbf{g}$ 及 $\dot{\mathbf{M}}-2\mathbf{C}$ 斜对称性质，沿闭环求导消去科氏二次项得
>
>
> <a id="eq-smc-robot-vdot"></a>
>
> $$
> \dot V = \mathbf{s}^\top\bigl(\tilde{\boldsymbol{\eta}}(\mathbf{q},\dot{\mathbf{q}},t) - \mathbf{K}_d\mathbf{s} - \mathbf{K}_s\operatorname{sign}(\mathbf{s})\bigr), \tag{18.29}
> $$
>
>
> 其中 $\tilde{\boldsymbol{\eta}}:=(\hat{\mathbf{M}}-\mathbf{M})\ddot{\mathbf{q}}_r+(\hat{\mathbf{C}}-\mathbf{C})\dot{\mathbf{q}}_r+(\hat{\mathbf{g}}-\mathbf{g})=\mathbf{Y}(\mathbf{q},\dot{\mathbf{q}},\dot{\mathbf{q}}_r,\ddot{\mathbf{q}}_r)(\hat{\boldsymbol{\theta}}-\boldsymbol{\theta})$ 为动力学参数失配集总力矩。若逐关节取切换增益 $K_{s,i}\ge|\tilde\eta_i|+\eta_0\ (\eta_0>0)$，则 $\dot V\le -\mathbf{s}^\top\mathbf{K}_d\mathbf{s}-\eta_0\|\mathbf{s}\|_1$，保证 $\mathbf{s}$ 在有限时间内到达零向量并维持滑动，进而 $\mathbf{e}(t)\to\mathbf{0}$ 指数收敛。

把 [定理 18.12](#thm-smc-robot) 与频域 $H_\infty/\mu$ 综合并排对照（[表 18.8](#tab-smc-vs-hinf)），两条鲁棒路线的互补边界十分清晰：滑模控制专攻与输入同通道的大幅值匹配不确定性，控制器阶数低但须严防高频抖振激励未建模柔性模态；$H_\infty/\mu$ 综合专攻跨通道耦合与非同位高频未建模动态（如柔性关节谐振），以高阶线性滤波主动整形各频段增益而不引入开关抖振。

<a id="tab-smc-vs-hinf"></a>

*表 18.8：滑模变结构控制与频域 $H_\infty/\mu$ 鲁棒综合的定位对照*

| 对比维度 | 滑模变结构控制（SMC） | 频域 $H_\infty / \mu$ 综合 |
|:---|:---|:---|
| 分析与设计域 | 时域非线性李雅普诺夫/Filippov 流形 | 频域复空间 LFT / 双 Riccati 方程 |
| 核心不确定对象 | 同通道**匹配**参数大摄动与有界外扰 | 结构化摄动块 $\boldsymbol{\Delta}$ 与高频非同位未建模动态 |
| 抑制性质 | 理想滑模面上完全不变抵消 | 最坏能量增益有界衰减 $\Vert \mathbf{z}\Vert _2<\gamma\Vert \mathbf{w}\Vert _2$ |
| 主要工程代价 | 开关抖振风险（需边界层或超螺旋平滑） | 控制器阶数等于广义对象阶数、需权函数调优 |

<a id="sec-mimo-freq"></a>
## 多变量频域分析与性能极限
完成了鲁棒综合之后，我们还需要在频域上检验多变量闭环的方向耦合病态程度，并认清任何线性反馈控制器都无法打破的水床积分守恒律。

### 奇异值方向性、相对增益阵列与广义奈奎斯特判据

对 $p\times m$ 传递矩阵 $\mathbf{G}(\mathrm{j}\omega)$ 在各频率做奇异值分解 $\mathbf{G}(\mathrm{j}\omega)=\mathbf{U}(\omega)\boldsymbol{\Sigma}(\omega)\mathbf{V}(\omega)^*$：最大奇异值 $\bar{\sigma}(\mathbf{G}(\mathrm{j}\omega))$ 与最小奇异值 $\underline{\sigma}(\mathbf{G}(\mathrm{j}\omega))$ 分别给出了该频率下正弦输入在最灵敏方向 $\mathbf{v}_1$ 与最迟钝方向 $\mathbf{v}_m$ 上的增益上下界，二者之比 $\kappa(\mathbf{G}(\mathrm{j}\omega))=\bar{\sigma}/\underline{\sigma}$ 为频域条件数。多变量开环传递矩阵 $\mathbf{L}=\mathbf{G}\mathbf{K}$ 的回路整形遵循双向包络准则：低频工作带要求**最小奇异值** $\underline{\sigma}(\mathbf{L}(\mathrm{j}\omega))\gg 1$（保证一切空间方向上灵敏度 $\bar{\sigma}(\mathbf{S})\approx 1/\underline{\sigma}(\mathbf{L})\ll 1$ 皆能抑制扰动），高频滚降带要求**最大奇异值** $\bar{\sigma}(\mathbf{L}(\mathrm{j}\omega))\ll 1$（保证最坏方向上补灵敏度 $\bar{\sigma}(\mathbf{T})\ll 1$ 不放大传感器噪声、不触碰未建模谐振，见[表 18.9](#tab-freq-spec)）。对于方阵对象在稳态零频处的分散单回路配对问题，Bristol [Bristol, 1966]提出的无量纲**相对增益阵列**（RGA）$\boldsymbol{\Lambda}=\mathbf{G}(0)\circ\bigl(\mathbf{G}(0)^{-1}\bigr)^\top$（$\circ$ 为逐元素乘积，每行每列元素之和恒为 $1$）度量其余回路闭合前后第 $j$ 输入到第 $i$ 输出稳态增益的变化比：配对时应选 $\lambda_{ij}$ 接近 $+1$ 的通道，坚决避开 $\lambda_{ij}<0$ 的通道（否则一旦其他回路因饱和断开，本回路静态增益反号会立即引发正反馈失稳）。

<a id="tab-freq-spec"></a>

*表 18.9：多变量反馈闭环的三项基本频域性能与鲁棒规格*

| 设计目标       | 奇异值/范数约束   | 频段要求与物理含义                     |
|:---------------|:------------------|:---------------------------------------|
| 跟踪与扰动抑制 | $\Vert W_1\mathbf{S}\Vert _\infty<1\iff\bar{\sigma}(\mathbf{S}(\mathrm{j}\omega))<\vert W_1(\mathrm{j}\omega)\vert ^{-1}$ | 低频段全方向压低误差残余               |
| 执行器饱和保护 | $\Vert W_2\mathbf{K}\mathbf{S}\Vert _\infty<1\iff\bar{\sigma}(\mathbf{K}\mathbf{S}(\mathrm{j}\omega))<\vert W_2(\mathrm{j}\omega)\vert ^{-1}$ | 限制测量噪声与阶跃指令引发的控制尖峰   |
| 乘性不确定鲁棒 | $\Vert W_3\mathbf{T}\Vert _\infty<1\iff\bar{\sigma}(\mathbf{T}(\mathrm{j}\omega))<\vert W_3(\mathrm{j}\omega)\vert ^{-1}$ | 高频段迅速滚降，避开结构谐振与延迟相移 |

在闭环内稳定性判定上，单变量奈奎斯特判据（[第 6 章](06_频域稳定性判据与稳定裕度.md)）经矩阵行列式恒等式 $\det(\mathbf{I}+\mathbf{L}(s))=\prod_{i=1}^m[1+\lambda_i(\mathbf{L}(s))]$ 直接推广为**广义奈奎斯特稳定判据**与 MacFarlane–Postlethwaite [MacFarlane et al., 1977]**特征轨迹判据**：设开环传递矩阵 $\mathbf{L}(s)$（无不可控不可观对消）含有 $P$ 个开右半平面极点，令复变量 $s$ 沿标准奈奎斯特 D-围道**顺时针**绕右半平面边界一周，则多变量负反馈闭环内稳定，当且仅当标量复映射 $\det(\mathbf{I}+\mathbf{L}(s))$ 的轨迹不穿过原点且**逆时针**包围原点的净圈数等于 $P$（等价于顺时针净圈数为 $-P$）；也当且仅当 $\mathbf{L}(s)$ 的 $m$ 条特征值轨迹 $\lambda_i(\mathbf{L}(s))$ 拼接成的闭曲线不穿过临界点 $(-1,\mathrm{j}0)$ 且**逆时针**包围 $(-1,\mathrm{j}0)$ 的总圈数等于 $P$。

### Bode 与 Poisson 灵敏度水床积分极限

为什么我们不能设计一个高增益反馈控制器，让灵敏度 $|S(\mathrm{j}\omega)|$ 在*所有*频率上都小于 $1$？恒等式 $S(s)+T(s)=1$ 已经限制了同一频率点上抑扰与滤噪不可兼得，而 Bode 灵敏度积分进一步揭示了跨频段的**面积守恒定律**（水床效应）：

<a id="thm-bode-integral"></a>

> [!WARNING]
> **定理 18.13：Bode 与 Poisson 灵敏度积分守恒定理 [Bode, 1945; Freudenberg et al., 1985]**
>
> 设单输入单输出线性负反馈闭环内稳定，开环传递函数 $L(s)$ 具有 $N_p$ 个开右半平面极点 $\{p_1,\dots,p_{N_p}\}$（$\operatorname{Re}p_i>0$，按重数计）：
>
> 1.  **无加权 Bode 水床积分**：若 $L(s)$ 的相对阶至少为 $2$，则
>
>
> <a id="eq-bode-integral"></a>
>
> $$
> \int_0^\infty \ln|S(\mathrm{j}\omega)|\,\mathrm{d}\omega = \pi\sum_{i=1}^{N_p}\operatorname{Re}(p_i); \tag{18.30}
> $$
>
>
> 2.  **右半平面零点加权 Poisson 积分**：若 $L(s)$ 还在实正半轴上含有一个非最小相位零点 $z>0$（使 $S(z)=1$），则无论相对阶是否为 $2$，必满足有限频带集中守恒式
>
>
> $$
> \int_0^\infty \ln|S(\mathrm{j}\omega)|\,\frac{2z}{z^2+\omega^2}\,\mathrm{d}\omega = \pi\sum_{i=1}^{N_p}\ln\left|\frac{z+\bar p_i}{z-p_i}\right|.
> $$
>

> [!NOTE]
> **证明：复变围道证明要旨**
>
> 闭环稳定意味着 $S(s)=1/(1+L(s))$ 在右半平面无极点，而开环右半平面极点 $p_i$ 恰为 $S(s)$ 的右半平面零点。用全通 Blaschke 乘积 $B_p(s)=\prod_{i=1}^{N_p}\frac{s-p_i}{s+\bar p_i}$（在虚轴上模恒等于 $1$）消去这些右半平面零点后，$\ln[S(s)B_p^{-1}(s)]$ 在整个右半平面解析。对其在奈奎斯特半圆围道上应用柯西积分定理：在无穷大半圆弧上，相对阶 $\ge 2$ 保证 $L(s)=O(s^{-2})$，仅 $\ln B_p^{-1}(s)\approx\sum_i\frac{2\operatorname{Re}p_i}{s}$ 在半圆积分贡献 $\pi\sum_i\operatorname{Re}p_i$，取实部即得 [式 (18.30)](#eq-bode-integral)；对实点 $z>0$ 应用右半平面解析函数的 Poisson 积分表示 $\ln|S(z)B_p^{-1}(z)|=\frac{1}{\pi}\int_{-\infty}^\infty\ln|S(\mathrm{j}\omega)|\,\frac{z}{z^2+\omega^2}\,\mathrm{d}\omega$，代入 $S(z)=1$ 与 $|B_p^{-1}(z)|=\prod_i|\frac{z+\bar p_i}{z-p_i}|$ 整理即得第二式 [Skogestad et al., 2005]。

这两条积分等式直接给出了硬件机构设计的物理硬约束：开环稳定（$N_p=0$）时对数灵敏度正负面积精确相抵，低频按下多少分贝，中高频就必须鼓起多少分贝；开环不稳定（如倒立摆或双足质心极点 $p=\sqrt{g/\ell}>0$）时，鼓起面积严格大于压低面积，闭环穿越带宽必须满足下限 $\omega_c\gtrsim 2p$ 才能把峰值 $|S|_\infty$ 控制在合理范围内；若同时存在非最小相位实零点 $z>0$，Poisson 核 $\frac{2z}{z^2+\omega^2}$ 将鼓起面积强行锁死在 $\omega\lesssim z$ 的有限频带内，迫使带宽服从上限 $\omega_c\lesssim z/2$——一旦硬件设计让 $z$ 与 $p$ 靠得太近（如 $z<4p$），由于 $\ln|\frac{z+p}{z-p}|\gg 1$，无论采用 $H_\infty$、MPC 还是强化学习控制器，闭环灵敏度峰值都将呈指数级恶化！

<a id="sec-robust-summary"></a>
## 本章小结
本章沿着“数据辨识与行为表示 $\to$ 鲁棒综合 $\to$ 多变量频域检验”的主线，补齐了名义最优控制走向真实物理部署所需的三大环节：

1.  **从实验数据到模型与轨迹集**：最小二乘、递推最小二乘（卡尔曼滤波参数特例）及量纲齐次带正下界保护的可变遗忘因子解决在线线性回归；预测误差法（OE/BJ）与子空间 SVD（N4SID/MOESP/CVA）解决有色噪声与多变量状态空间提取；持续激励（PE）与周期傅里叶 D-最优实验锁死多刚体基参数 $\boldsymbol{\theta}_b$ 的可辨识性，Willems 基本引理与 DeePC 则直接以数据 Hankel 列空间充当预测模型。

2.  **频域线性鲁棒与时域非线性滑模双轨综合**：频域侧以小增益定理处理非结构化摄动、以结构奇异值 $\mu_{\boldsymbol{\Delta}}$（$\rho(\mathbf{M})\le\mu_{\boldsymbol{\Delta}}(\mathbf{M})\le\bar{\sigma}(\mathbf{M})$）与 D–K 迭代剥离块对角保守性、以 IQC 结合 KYP 引理涵盖扇形非线性、以 DGKF 控制/滤波对偶双 Riccati 方程与 NCF 回路成形恢复输出反馈的鲁棒裕度；时域侧以滑模控制（计入乘性增益不确定度上界）与二阶超螺旋算法实现对同通道匹配扰动的有限时间消抖抑制。

3.  **多变量方向性与水床守恒硬边界**：柔性关节同位电机侧（含反谐振零点 $\omega_a$、$-40\,\mathrm{dB/dec}$）与非同位负载侧（无零点、$-80\,\mathrm{dB/dec}$）的对比如同放大镜，配合奇异值包络、广义奈奎斯特圈数判据以及 Bode/Poisson 灵敏度积分，划定了任何反馈律都必须敬畏的带宽上下限。

在强化学习域随机化（domain randomization）与鲁棒控制之间也存在着有益的定性对照：训练时扩大物理参数采样分布的宽度，启发式地类似于压低 $H_\infty$ 指标 $\gamma$（扩大可容忍摄动半径 $1/\gamma$）以换取跨环境部署裕度，但域随机化本质上是参数先验上的期望风险极小化，不同于 $\mu/H_\infty$ 的最坏情况硬上界保证。下一章（[第 19 章](19_控制屏障函数与安全关键控制.md)）将转向状态与输入硬安全约束的实时保证——利用控制屏障函数与在线二次规划为任意名义控制器或学习策略加装毫秒级安全护栏。

### 延伸阅读

- **系统辨识与机器人参数辨识**：Ljung《System Identification: Theory for the User》 [Ljung, 1999]、Söderström & Stoica [S, 1989]、频域辨识 Pintelon & Schoukens [Pintelon et al., 2012]；多刚体惯性辨识与激励优化见 Atkeson–An–Hollerbach [Atkeson et al., 1986]、Gautier & Khalil [Gautier et al., 1990] 与 Swevers 等 [Swevers et al., 1997]。

- **直接数据驱动与系统级综合**：Willems 等 [Willems et al., 2005]、DeePC [Coulson et al., 2019; Coulson et al., 2019]、数据信息性判据 [van Waarde et al., 2020]、数据驱动稳定反馈与鲁棒 MPC [De Persis et al., 2020; Berberich et al., 2021; Markovsky, 2019]，以及 SLS 与样本复杂度 [Anderson et al., 2019; Dean et al., 2020]。

- **鲁棒 $H_\infty/\mu$/IQC 与多变量频域分析**：Zhou, Doyle & Glover《Robust and Optimal Control》 [Zhou et al., 1996]、Skogestad & Postlethwaite《Multivariable Feedback Control》 [Skogestad et al., 2005]、Dullerud & Paganini [Dullerud et al., 2000]；原始奠基论文包括 Doyle (1978, 1982) [Doyle, 1978; Doyle, 1982]、DGKF (1989) [Doyle et al., 1989]、Packard & Doyle (1993) [Packard et al., 1993]、Glover & McFarlane (1989) [Glover et al., 1989; McFarlane et al., 1990]、Vinnicombe [Vinnicombe, 2001]、Megretski & Rantzer (1997) [Megretski et al., 1997]、QFT [Horowitz, 1963] 与 Doyle–Francis–Tannenbaum [Doyle et al., 1990]（鲁棒马尔可夫决策过程对照见  [Iyengar, 2005; Nilim et al., 2005]）。

- **滑模与高阶滑模控制**：Utkin [Utkin, 1977]、Slotine & Li [Slotine et al., 1991] 第 7 章，以及 Levant 超螺旋高阶滑模原文 [Levant et al., 1993]。
