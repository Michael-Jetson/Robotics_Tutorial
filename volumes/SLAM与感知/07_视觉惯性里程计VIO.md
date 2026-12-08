<a id="ch-vio"></a>
# 第 7 章　视觉惯性里程计 VIO

> 所属卷：[《SLAM与感知》](README.md) · 感知与 SLAM

上一章把一台相机变成了里程计:两帧图像之间,用对极几何或光流估出相机怎么动了。可是单目视觉里程计有一个抹不掉的先天缺陷——它*看不出尺度*。同一段视频,把整个场景连同轨迹放大一倍,投影到像素上分毫不差;于是它只能告诉你“机器人向前走了 $0.37$ 个单位”,这“单位”到底是几厘米还是几米,纯视觉无从知晓。更糟的是,这个未知尺度还会随时间*缓慢漂移*。

反过来看惯性测量单元(IMU)。它以两三百赫兹的高频直接测量加速度与角速度,尺度是真实的米和弧度,快速抖动也逃不过它——恰好补上相机的两块短板。但 IMU 单独用更不行:把加速度计读数减去重力、两次积分求位置,误差会以时间的*三次方*疯长,几秒到几十秒就完全不可用。

于是问题摆明了:一个丢尺度、一个会爆炸,两者的毛病恰好*互补*。把高频、带尺度的 IMU 和低频、无漂移(短期)的相机融到一起,能不能得到一个既有真实尺度、又不长期漂移、还足够低延迟的位姿估计器?这就是**视觉惯性里程计**(Visual-Inertial Odometry, VIO),本章要建立的能力。

要把这件事做成,得先解决三个环环相扣的难题,它们构成本章的主线。第一,IMU 高频得离谱——两图像帧之间有几百条测量,若逐条纳入优化会让问题大到无法求解;**预积分**([第 7.2 节](#sec-vio-preint))把这几百条压成一条与初值无关的相对运动约束,是融合的地基。第二,加了 IMU 到底能多估出什么、又有什么永远估不出?**可观性分析**([第 7.3 节](#sec-vio-obs))会证明 VIO 恰好只在 $4$ 个自由度上漂移,这是理解初始化与一致性的钥匙。第三,拿到预积分因子后,融合有两条并行的技术路线——基于优化的滑窗紧耦合(VINS-Mono,[第 7.4 节](#sec-vio-opt))与基于滤波的 MSCKF([第 7.5 节](#sec-vio-msckf)),本章把两条主线都完整推一遍,再证明它们*本质同源*([第 7.6 节](#sec-vio-compare))。最后,把这些零件装成一个能跌倒能爬起的完整产品,是 ORB-SLAM3 的系统工程([第 7.9 节](#sec-vio-orbslam3))。

> [!NOTE]
> **注**
>
> **本章记号约定.**旋转矩阵 $\mathbf{R}\in\mathrm{SO}(3)$、位姿 $\mathbf{T}\in\mathrm{SE}(3)$;下标 $\mathbf{R}^w_b$($=\mathbf{R}_{wb}$)把 body 系坐标映到 world 系,$\mathbf{R}^b_w=(\mathbf{R}^w_b)^\top$。四元数取 **Hamilton** 约定(与 Eigen、VINS-Mono 一致),$\otimes$ 为 Hamilton 乘法;引用 MSCKF 的 JPL 约定处显式转换。**扰动以右扰动为主**:$\mathbf{R}\,\mathrm{Exp}(\delta\boldsymbol{\phi})$,右雅可比 $\mathbf{J}_r$ 为主(李群工具见 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md))。IMU 偏置记 $\mathbf{b}^g$(陀螺)、$\mathbf{b}^a$(加速度计),上标 $g/a$ 指*传感器*而非坐标系。协方差 $\boldsymbol{\Sigma}$,信息矩阵 $\boldsymbol{\Lambda}=\boldsymbol{\Sigma}^{-1}$。

<a id="sec-vio-problem"></a>
## VIO 问题:两种残缺传感器如何互补
开篇那句“毛病互补”值得说得更实。相机和 IMU 之所以是机器人状态估计里最流行的组合,不只因为它们都廉价、轻、低功耗,更因为失效模式*正好错开*:相机提供丰富的环境观测,缓慢运动下几乎无漂移,但快速运动、运动模糊、光照突变、无纹理处会跟踪失败;IMU 以高频输出比力与角速度,能完美桥接相机的短暂“失明”,可它的测量一经两次积分就迅速发散。把两者融合得到 VIO;若再加回环检测与全局优化,就成了视觉惯性 SLAM。

**只有相机,或只有 IMU,分别缺什么。** *只有单目相机*:纯视觉 SfM/VO 在没有任何先验时无法确定场景的度量尺度——你看到的轨迹与地图只在“相差一个未知缩放因子”的意义下正确([第 5 章](05_视觉里程计.md) 的对极几何只给出上尺度平移)。*只有 IMU*:朴素地把加速度计读数减去重力再两次积分,位置误差以时间的*三次方*增长。这个 $t^3$ 的来历值得看清,因为它不是想当然的“加速度计不准”:常值加速度计偏置 $\mathbf{b}^a$ 经两次积分只给 $\tfrac12\mathbf{b}^a t^2$,是 $t^2$;真正的主犯是*陀螺*——陀螺偏置 $\mathbf{b}^g$ 使姿态误差以 $\delta\boldsymbol{\phi}\approx\mathbf{b}^g t$ 线性累积,姿态一歪,重力就补偿不干净,在水平方向留下约 $g\|\mathbf{b}^g\|t$ 的假比力,再经两次积分即得 $\|\delta\mathbf{p}\|\approx\tfrac16 g\|\mathbf{b}^g\|t^3$。数秒到数十秒即不可用。VIO 的价值正在于:相机压住 IMU 的积分漂移,IMU 又恢复相机缺失的度量尺度,并让重力方向(roll、pitch)变得可观([第 7.3 节](#sec-vio-obs) 严格证明)。

> [!TIP]
> **洞见**
>
> 单目 VIO 不是“相机为主、IMU 锦上添花”,也不是反过来。它是一个*两者缺一不可*的最小度量级 $6$ 自由度传感器套件:去掉 IMU 丢尺度与重力方向,去掉相机丢长期约束。这种互补到彼此都不可或缺的耦合,是 VIO 区别于松散传感器堆叠的本质。

**延迟约束:为什么不能简单地 full BA。** VIO 常作为闭环控制或 AR 显示的状态来源,必须产生极低延迟的估计(典型 $10$–$50\,$ms)。例如 Meta Quest 3 刷新率 $72$–$120\,$Hz,VIO 延迟直接影响 VR 体验、是缓解晕动症的关键;轨迹跟踪若延迟过大,控制器会不稳定甚至发散。这条硬约束正是 VIO 不能像离线 SfM 那样把所有历史状态一起 full BA、而必须用*有界滑窗 $+$ 边缘化*(优化主线)或*有界状态滤波*(滤波主线)的根本原因。

<a id="sec-vio-coupling"></a>
### 松耦合与紧耦合
在讲怎么融之前,先分清两种融法,因为后面所有方法都落在这两类里。

<a id="def-vio-coupling"></a>

> [!TIP]
> **定义 7.1：松耦合与紧耦合**
>
> 设视觉测量为 $\mathcal{Z}_C$、惯性测量为 $\mathcal{Z}_I$。
>
> - **松耦合**(loosely-coupled):先*分别*处理两类测量,从 $\mathcal{Z}_C$ 用纯视觉 SfM/VO 得到位姿约束、从 $\mathcal{Z}_I$ 得到惯性约束,再融合这两个*已加工*的约束(常用 EKF:IMU 传播、视觉位姿更新)。
>
> - **紧耦合**(tightly-coupled):在*单一*估计过程内直接融合*原始*视觉与惯性测量(如把重投影误差与预积分因子放进同一个 BA,或放进同一个 EKF 的测量更新)。

松耦合计算高效、模块清晰,但*解耦*视觉与惯性约束会损失信息:纯视觉那一步把图像压成了一个位姿(丢掉了单个特征的不确定度结构),IMU 那一步又无从修正视觉的尺度。紧耦合保留原始测量间的全部交叉信息,精度更高,代价是状态空间更大、求解更复杂。MSCKF、OKVIS、VINS-Mono 的主体都是紧耦合。融合还可以沿另外几个轴分类,列在 [表 7.1](#tab-vio-taxonomy)。

<a id="tab-vio-taxonomy"></a>

*表 7.1：视觉惯性融合的分类轴*

| 分类轴   | 取值      | 一句话                                                 |
|:---------|:----------|:-------------------------------------------------------|
| 耦合层级 | 松耦合    | 视觉先成位姿再融合,省但丢信息                          |
|          | 紧耦合    | 原始测量层联合,准但复杂                                |
| 求解范式 | 滤波(EKF) | 复杂度随特征数*线性*,测量一次性线性化                  |
|          | 优化(BA)  | 可*重线性化*,更准但更贵                                |
| 视觉残差 | 间接法    | 最小化几何重投影误差(VINS、MSCKF、OKVIS)               |
|          | 直接法    | 最小化光度误差(DSO-VI),吸引域小、需好初值              |
| 是否建图 | VIO       | 不把特征长期放入状态,里程计、误差可能无界              |
|          | VI-SLAM   | 特征入状态、可回环,重访已建图区域时误差可被拉回,但更贵 |

> [!CAUTION]
> **陷阱：概念误区:“紧耦合一定比松耦合好,所以松耦合没用”**
>
> **错误描述**:初学者读到“紧耦合精度更高”,就认为松耦合是过时方案、应一律弃用。 **现象/后果**:在初始化阶段强行紧耦合,因为没有好初值,高度非线性的联合优化常常陷入局部极小或直接发散。 **根本原因**:紧耦合的高精度建立在*良好初值*之上;冷启动时尺度、重力、速度都未知,紧耦合的代价函数地形极差。松耦合的纯视觉 SfM 恰恰有“相对运动法可自举”的好性质,能提供这个初值。 **正确做法**:分阶段——冷启动/失败恢复用松耦合自举([第 7.7 节](#sec-vio-init)),稳态用紧耦合精化。两者是流水线上的不同环节,不是二选一。VINS-Mono 正是这样组合的。

<a id="sec-vio-preint"></a>
## IMU 预积分:与 IMU 章对照,只看 VIO 侧的用法
融合的第一个技术难题是采样率的悬殊。IMU 以两三百赫兹输出,相机只有一二十赫兹。若把每个 IMU 采样时刻都当成因子图里的一个状态,一秒就是两三百个状态、数百条因子,因子图很快大到无法求解。一个自然的想法是:只在图像关键帧处设状态,把两关键帧间的所有 IMU 测量*积分*成一条相对运动约束。麻烦在于,朴素积分的初始条件依赖起始关键帧的位姿与速度,而优化器每次迭代都会修改这些状态——于是每次迭代都要把这几百条 IMU 测量*重新积分*一遍。**预积分**就是要消除这个浪费:把两关键帧 $i,j$ 间的测量整理成*相对运动增量* $\Delta\mathbf{R}_{ij},\Delta\mathbf{v}_{ij},\Delta\mathbf{p}_{ij}$,并刻意让它们*只依赖 IMU 测量与偏置、而与起始状态和重力无关*;这样优化器改动起始状态时,预积分量原封不动,不必重积分。

> [!NOTE]
> **注**
>
> **完整推导在 IMU 章,本节只做对照.**$\mathrm{SO}(3)$ 流形上的 Forster 预积分——从连续运动学到相对增量、噪声协方差的线性传播与增量递推、偏置一阶修正、以及进因子图的残差与解析雅可比——已在 [第 3 章](03_IMU模型与预积分.md)([第 3.4 节](03_IMU模型与预积分.md#sec-imu-preint))从传感器侧完整推导,那里是这套增量的唯一权威出处。本节不重复那条推导,只从*VIO 因子图侧*取用它的结果、点出把它装进滑窗 BA 需要的三件事(测量模型、协方差、偏置修正),再补两样 IMU 章未展开、而 VIO 特别关心的东西:VINS-Mono 贴近代码的*四元数*写法([第 7.2.1 节](#sec-vio-preint-vins)),以及三种坐标的合流([第 7.2.2 节](#subsec-vio-se23-unify))。两处记号一致(本节 $t_i,t_j$ / IMU 章 $\tau_{j-1},\tau_j$),可对照阅读。

**出发点:连续运动学。** 一切从 body 系 $\{b\}$ 相对 world 系 $\{w\}$ 的运动学写起——这条方程本章后面分析可观性时还要再用一次,故先摆在这里:

<a id="eq-vio-kinematics"></a>

$$
\dot{\mathbf{R}}^w_b=\mathbf{R}^w_b\,(\boldsymbol{\omega}^b_b)^\wedge,\qquad
  \dot{\mathbf{v}}^w=\mathbf{a}^w,\qquad
  \dot{\mathbf{p}}^w=\mathbf{v}^w. \tag{7.1}
$$

把 [第 3 章](03_IMU模型与预积分.md) 的 IMU 测量模型($\boldsymbol{\omega}^b_b=\tilde{\boldsymbol{\omega}}-\mathbf{b}^g-\boldsymbol{\eta}^{gd}$、$\mathbf{a}^w=\mathbf{R}(\tilde{\mathbf{a}}-\mathbf{b}^a-\boldsymbol{\eta}^{ad})+\mathbf{g}$)代入 [式 (7.1)](#eq-vio-kinematics),在采样周期上做 Euler 积分、再在两关键帧间迭代,即得用 IMU 测量表达的 $\mathbf{R}_j,\mathbf{v}_j,\mathbf{p}_j$。IMU 章逐步走完了这条积分链;这里只需记住它的*困境*:结果里出现了依赖 $\mathbf{R}_i,\mathbf{v}_i$ 的中间量,起始状态一变就得全部重算。预积分正是为解这个困境而生。

**VIO 要用的三件结果。** 把上述积分结果重排,定义与 $t_i$ 处位姿、速度及重力*无关*的相对运动增量:

<a id="def-vio-delta"></a>

> [!TIP]
> **定义 7.2：预积分相对运动增量**
>
>
> <a id="eq-vio-preint-def"></a>
>
> $$
> \Delta\mathbf{R}_{ij}\doteq\mathbf{R}_i^\top\mathbf{R}_j,\qquad
>   \Delta\mathbf{v}_{ij}\doteq\mathbf{R}_i^\top(\mathbf{v}_j-\mathbf{v}_i-\mathbf{g}\,\Delta t_{ij}),\qquad
>   \Delta\mathbf{p}_{ij}\doteq\mathbf{R}_i^\top\big(\mathbf{p}_j-\mathbf{p}_i-\mathbf{v}_i\,\Delta t_{ij}-\tfrac12\mathbf{g}\,\Delta t_{ij}^2\big), \tag{7.2}
> $$
>
>
> 其中 $\Delta t_{ij}\doteq\sum_{k=i}^{j-1}\Delta t$。右端可*纯由*两关键帧间的 IMU 测量与偏置算出(IMU 章 [第 3.4 节](03_IMU模型与预积分.md#sec-imu-preint) 给出这个求和的显式形式与推导)。

> [!CAUTION]
> **陷阱：概念误区:把 $\Delta\mathbf{v}_{ij},\Delta\mathbf{p}_{ij}$ 当成真实的速度/位置变化**
>
> **错误描述**:望文生义,以为 $\Delta\mathbf{v}_{ij}$ 就是 $\mathbf{v}_j-\mathbf{v}_i$ 在某坐标系下的表示。 **现象/后果**:在残差或初始化里漏掉重力项或起始速度项,得到尺度/重力错误的结果。 **根本原因**:$\Delta\mathbf{R}_{ij}$ 确实是真实的相对旋转,但 $\Delta\mathbf{v}_{ij},\Delta\mathbf{p}_{ij}$ 是*人为定义*的量,刻意减去了 $\mathbf{v}_i,\mathbf{g}\Delta t_{ij}$ 等项,目的就是让右端只剩 IMU 测量、与起始状态和重力解耦。它们不对应任何物理的速度/位置变化。 **正确做法**:始终把 [式 (7.2)](#eq-vio-preint-def) 的左端(含 $\mathbf{R}_i,\mathbf{v}_i,\mathbf{g}$ 的组合)当成“状态侧”、右端(纯 IMU 求和)当成“测量侧”,残差是两者之差。

积分与真值之间隔着测量噪声。IMU 章的推导把噪声逐项从连乘中“移到末尾”,证明预积分测量 $\Delta\tilde{\mathbf{R}}_{ij},\Delta\tilde{\mathbf{v}}_{ij},\Delta\tilde{\mathbf{p}}_{ij}$ 与真实状态之间相差一个零均值高斯噪声 $\boldsymbol{\eta}^\Delta_{ij}=[\delta\boldsymbol{\phi}_{ij};\delta\mathbf{v}_{ij};\delta\mathbf{p}_{ij}]$。VIO 只需取用它的结论:

<a id="thm-vio-preint-model"></a>

> [!WARNING]
> **定理 7.1：预积分测量模型**
>
> 两关键帧 $i,j$ 间的预积分测量满足“状态侧 $=$ 测量侧 $+$ 噪声”:
>
>
> <a id="eq-vio-preint-meas"></a>
>
> $$
> \begin{aligned}
>   \Delta\tilde{\mathbf{R}}_{ij}&=\mathbf{R}_i^\top\mathbf{R}_j\,\mathrm{Exp}(\delta\boldsymbol{\phi}_{ij}),\\
>   \Delta\tilde{\mathbf{v}}_{ij}&=\mathbf{R}_i^\top(\mathbf{v}_j-\mathbf{v}_i-\mathbf{g}\,\Delta t_{ij})+\delta\mathbf{v}_{ij},\\
>   \Delta\tilde{\mathbf{p}}_{ij}&=\mathbf{R}_i^\top(\mathbf{p}_j-\mathbf{p}_i-\mathbf{v}_i\,\Delta t_{ij}-\tfrac12\mathbf{g}\,\Delta t_{ij}^2)+\delta\mathbf{p}_{ij},
> \end{aligned} \tag{7.3}
> $$
>
>
> 其中复合噪声 $\boldsymbol{\eta}^\Delta_{ij}\doteq[\delta\boldsymbol{\phi}_{ij}^\top,\delta\mathbf{v}_{ij}^\top,\delta\mathbf{p}_{ij}^\top]^\top\sim\mathcal{N}(\mathbf{0}_{9\times1},\boldsymbol{\Sigma}_{ij})$。

因为三个噪声分量都是 IMU 测量噪声 $\boldsymbol{\eta}^d_k\doteq[\boldsymbol{\eta}^{gd}_k;\boldsymbol{\eta}^{ad}_k]$ 的线性组合,协方差 $\boldsymbol{\Sigma}_{ij}$ 可由 IMU 规格给出的 $\mathrm{Cov}(\boldsymbol{\eta}^d_k)$ 经线性传播、并*增量*算出(每来一条新测量更新一次):

<a id="eq-vio-cov-prop"></a>

$$
\boldsymbol{\Sigma}_{ij}=\mathbf{A}_{j-1}\boldsymbol{\Sigma}_{i\,j-1}\mathbf{A}_{j-1}^\top+\mathbf{B}_{j-1}\boldsymbol{\Sigma}^d\mathbf{B}_{j-1}^\top,\qquad \boldsymbol{\Sigma}_{ii}=\mathbf{0}_{9}, \tag{7.4}
$$

$\mathbf{A},\mathbf{B}$ 的 $9\times9$、$9\times6$ 闭式在 $\mathrm{SO}(3)$ 上解析可写(IMU 章 [第 3.4 节](03_IMU模型与预积分.md#sec-imu-preint))。

> [!TIP]
> **洞见**
>
> [式 (7.4)](#eq-vio-cov-prop) 与 [《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md) 的 EKF 协方差预测形式完全一样($\boldsymbol{\Sigma}\leftarrow\mathbf{A}\boldsymbol{\Sigma}\mathbf{A}^\top+\mathbf{B}\mathbf{Q}\mathbf{B}^\top$)。区别在于:EKF 传播的是*绝对状态*的协方差,预积分传播的是*相对测量*的协方差——后者一旦算完就冻结,不随后续优化变化。预积分正是这样把“滤波式的协方差传播”嫁接到“优化式的因子”上。这个“算完即冻结”的性质,后面讲边缘化([第 7.4.2 节](#sec-vio-marg))与一致性([第 7.4.3 节](#sec-vio-fej))时还会回来。

**偏置一次改变,不必重积分。** 预积分是在某个固定偏置估计 $\bar{\mathbf{b}}_i$ 下算的。优化中偏置估计会变一个小量 $\delta\mathbf{b}$,若重算整段预积分代价太高。Forster 的关键贡献是用*一阶展开*修正:

<a id="eq-vio-bias-corr"></a>

$$
\begin{aligned}
  \Delta\tilde{\mathbf{R}}_{ij}(\mathbf{b}^g_i)&\approx\Delta\tilde{\mathbf{R}}_{ij}(\bar{\mathbf{b}}^g_i)\,\mathrm{Exp}\!\Big(\tfrac{\partial\Delta\bar{\mathbf{R}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g\Big),\\
  \Delta\tilde{\mathbf{v}}_{ij}&\approx\Delta\tilde{\mathbf{v}}_{ij}(\bar{\mathbf{b}}_i)+\tfrac{\partial\Delta\bar{\mathbf{v}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g+\tfrac{\partial\Delta\bar{\mathbf{v}}_{ij}}{\partial\mathbf{b}^a}\delta\mathbf{b}^a,\\
  \Delta\tilde{\mathbf{p}}_{ij}&\approx\Delta\tilde{\mathbf{p}}_{ij}(\bar{\mathbf{b}}_i)+\tfrac{\partial\Delta\bar{\mathbf{p}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g+\tfrac{\partial\Delta\bar{\mathbf{p}}_{ij}}{\partial\mathbf{b}^a}\delta\mathbf{b}^a,
\end{aligned} \tag{7.5}
$$

这些雅可比在积分时的偏置 $\bar{\mathbf{b}}_i$ 处求值、保持恒定、可在预积分时一并预计算。偏置本身仍是待估状态,由随机游走建模——$\mathbf{b}^g_j=\mathbf{b}^g_i+\boldsymbol{\eta}^{bgd}$、$\mathbf{b}^a_j=\mathbf{b}^a_i+\boldsymbol{\eta}^{bad}$,对应因子

<a id="eq-vio-bias-factor"></a>

$$
\|\mathbf{r}_{\mathbf{b}_{ij}}\|^2\doteq\|\mathbf{b}^g_j-\mathbf{b}^g_i\|^2_{\boldsymbol{\Sigma}^{bgd}}+\|\mathbf{b}^a_j-\mathbf{b}^a_i\|^2_{\boldsymbol{\Sigma}^{bad}}, \tag{7.6}
$$

离散协方差 $\boldsymbol{\Sigma}^{bgd}=\Delta t_{ij}\mathrm{Cov}(\boldsymbol{\eta}^{bg})$、$\boldsymbol{\Sigma}^{bad}=\Delta t_{ij}\mathrm{Cov}(\boldsymbol{\eta}^{ba})$。

**装进因子图的残差。** 把测量模型 [式 (7.3)](#eq-vio-preint-meas) 移项、连同偏置修正 [式 (7.5)](#eq-vio-bias-corr),得到 $9$ 维残差 $\mathbf{r}_{\mathcal{I}_{ij}}=[\mathbf{r}_{\Delta\mathbf{R}_{ij}}^\top,\mathbf{r}_{\Delta\mathbf{v}_{ij}}^\top,\mathbf{r}_{\Delta\mathbf{p}_{ij}}^\top]^\top$:

<a id="thm-vio-imu-residual"></a>

> [!WARNING]
> **定理 7.2：预积分 IMU 因子残差(Forster 形式)**
>
>
> <a id="eq-vio-imu-residual"></a>
>
> $$
> \begin{aligned}
>   \mathbf{r}_{\Delta\mathbf{R}_{ij}}&=\mathrm{Log}\!\Big(\big[\Delta\tilde{\mathbf{R}}_{ij}(\bar{\mathbf{b}}^g_i)\mathrm{Exp}(\tfrac{\partial\Delta\bar{\mathbf{R}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g)\big]^\top\mathbf{R}_i^\top\mathbf{R}_j\Big),\\
>   \mathbf{r}_{\Delta\mathbf{v}_{ij}}&=\mathbf{R}_i^\top(\mathbf{v}_j-\mathbf{v}_i-\mathbf{g}\,\Delta t_{ij})-\big[\Delta\tilde{\mathbf{v}}_{ij}(\bar{\mathbf{b}}_i)+\tfrac{\partial\Delta\bar{\mathbf{v}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g+\tfrac{\partial\Delta\bar{\mathbf{v}}_{ij}}{\partial\mathbf{b}^a}\delta\mathbf{b}^a\big],\\
>   \mathbf{r}_{\Delta\mathbf{p}_{ij}}&=\mathbf{R}_i^\top(\mathbf{p}_j-\mathbf{p}_i-\mathbf{v}_i\,\Delta t_{ij}-\tfrac12\mathbf{g}\,\Delta t_{ij}^2)-\big[\Delta\tilde{\mathbf{p}}_{ij}(\bar{\mathbf{b}}_i)+\tfrac{\partial\Delta\bar{\mathbf{p}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g+\tfrac{\partial\Delta\bar{\mathbf{p}}_{ij}}{\partial\mathbf{b}^a}\delta\mathbf{b}^a\big].
> \end{aligned} \tag{7.7}
> $$
>
>
> 把 $\|\mathbf{r}_{\mathcal{I}_{ij}}\|^2_{\boldsymbol{\Sigma}_{ij}}$ 加入最小化目标,即实例化了 $i$–$j$ 间的一条 IMU 因子。三行各有清晰物理意义:旋转残差是“预测的相对旋转”与“实测预积分旋转”之差(在 $\mathrm{SO}(3)$ 上用 $\mathrm{Log}$ 度量);速度/位置残差是“状态侧扣掉重力与起始速度后的相对运动”减“预积分测量”。

至此,IMU 那一侧的全部产物已经就绪:一条测量模型 [式 (7.3)](#eq-vio-preint-meas)、一个冻结的协方差 [式 (7.4)](#eq-vio-cov-prop)、一组可修正偏置的残差 [式 (7.7)](#eq-vio-imu-residual)。后面无论优化主线还是滤波主线,IMU 部分都只是调用这三样。

<a id="sec-vio-preint-vins"></a>
### VINS-Mono 的四元数形式
Forster 全程用旋转矩阵配右雅可比。VINS-Mono 给出一套等价的*四元数*写法,更贴近 Eigen 实现,也是绝大多数开源 VIO 代码的样子——所以值得单列出来对照。它定义三个预积分量 $\boldsymbol{\alpha}^{b_k}_{b_{k+1}}$(位置)、$\boldsymbol{\beta}^{b_k}_{b_{k+1}}$(速度)、$\boldsymbol{\gamma}^{b_k}_{b_{k+1}}$(旋转,四元数),把 world 系状态传播左乘 $\mathbf{R}^{b_k}_w$ 换到局部系 $b_k$:

<a id="eq-vio-vins-preint"></a>

$$
\begin{aligned}
  \boldsymbol{\alpha}^{b_k}_{b_{k+1}}&=\iint_{[t_k,t_{k+1}]}\mathbf{R}^{b_k}_t(\hat{\mathbf{a}}_t-\mathbf{b}_{a_t})\,dt^2,\\
  \boldsymbol{\beta}^{b_k}_{b_{k+1}}&=\int_{[t_k,t_{k+1}]}\mathbf{R}^{b_k}_t(\hat{\mathbf{a}}_t-\mathbf{b}_{a_t})\,dt,\\
  \boldsymbol{\gamma}^{b_k}_{b_{k+1}}&=\int_{[t_k,t_{k+1}]}\tfrac12\boldsymbol{\Omega}(\hat{\boldsymbol{\omega}}_t-\mathbf{b}_{w_t})\,\boldsymbol{\gamma}^{b_k}_t\,dt,
  \quad
  \boldsymbol{\Omega}(\boldsymbol{\omega})=\begin{bmatrix}0 & -\boldsymbol{\omega}^\top\\ \boldsymbol{\omega} & -\lfloor\boldsymbol{\omega}\rfloor_\times\end{bmatrix},
\end{aligned} \tag{7.8}
$$

分别对应 Forster 的 $\Delta\mathbf{p},\Delta\mathbf{v},\Delta\mathbf{R}$;$\boldsymbol{\Omega}$ 是四元数运动学 $\dot{\mathbf{q}}=\tfrac12\boldsymbol{\Omega}(\boldsymbol{\omega})\mathbf{q}$ 的右乘矩阵，即 $\boldsymbol{\Omega}(\boldsymbol{\omega})\mathbf{q}=\mathbf{q}\otimes[0;\boldsymbol{\omega}]$（按本书 Hamilton 实部在前排列；VINS 原文按虚部在前 $[x,y,z,w]$ 排列，写作 $\big[\begin{smallmatrix}-\lfloor\boldsymbol{\omega}\rfloor_\times&\boldsymbol{\omega}\\-\boldsymbol{\omega}^\top&0\end{smallmatrix}\big]$）。工程实现取中点或欧拉离散,起始 $\hat{\boldsymbol{\alpha}}=\mathbf{0},\hat{\boldsymbol{\beta}}=\mathbf{0},\hat{\boldsymbol{\gamma}}=$ 单位四元数、噪声置零,递推:

<a id="eq-vio-vins-discrete"></a>

$$
\begin{aligned}
  \hat{\boldsymbol{\alpha}}^{b_k}_{i+1}&=\hat{\boldsymbol{\alpha}}^{b_k}_{i}+\hat{\boldsymbol{\beta}}^{b_k}_{i}\delta t+\tfrac12\mathbf{R}(\hat{\boldsymbol{\gamma}}^{b_k}_{i})(\hat{\mathbf{a}}_i-\mathbf{b}_{a_i})\delta t^2,\\
  \hat{\boldsymbol{\beta}}^{b_k}_{i+1}&=\hat{\boldsymbol{\beta}}^{b_k}_{i}+\mathbf{R}(\hat{\boldsymbol{\gamma}}^{b_k}_{i})(\hat{\mathbf{a}}_i-\mathbf{b}_{a_i})\delta t,\\
  \hat{\boldsymbol{\gamma}}^{b_k}_{i+1}&=\hat{\boldsymbol{\gamma}}^{b_k}_{i}\otimes\begin{bmatrix}1\\ \tfrac12(\hat{\boldsymbol{\omega}}_i-\mathbf{b}_{w_i})\delta t\end{bmatrix}.
\end{aligned} \tag{7.9}
$$

四元数旋转误差取右乘小扰动 $\boldsymbol{\gamma}^{b_k}_t\approx\hat{\boldsymbol{\gamma}}^{b_k}_t\otimes[1,\tfrac12\delta\boldsymbol{\theta}^{b_k}_t]^\top$(*与本书右扰动一致*,$\delta\boldsymbol{\theta}\equiv\delta\boldsymbol{\phi}$)。$15$ 维误差态 $[\delta\boldsymbol{\alpha},\delta\boldsymbol{\beta},\delta\boldsymbol{\theta},\delta\mathbf{b}_a,\delta\mathbf{b}_w]$ 的连续时间线性化动力学 $\dot{\delta\mathbf{z}}_t=\mathbf{F}_t\,\delta\mathbf{z}_t+\mathbf{G}_t\,\mathbf{n}_t$,其中

<a id="eq-vio-vins-F"></a>

$$
\mathbf{F}_t=\begin{bmatrix}
  \mathbf{0}&\mathbf{I}&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&-\mathbf{R}^{b_k}_t\lfloor\hat{\mathbf{a}}_t-\mathbf{b}_{a_t}\rfloor_\times&-\mathbf{R}^{b_k}_t&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&-\lfloor\hat{\boldsymbol{\omega}}_t-\mathbf{b}_{w_t}\rfloor_\times&\mathbf{0}&-\mathbf{I}\\
  \mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}
  \end{bmatrix}, \tag{7.10}
$$

噪声雅可比 $\mathbf{G}_t$ 类似(把 $\mathbf{n}_a,\mathbf{n}_w,\mathbf{n}_{b_a},\mathbf{n}_{b_w}$ 注入对应行)。由此一阶离散递推协方差与偏置雅可比($\mathbf{P}^{b_k}_{b_k}=\mathbf{0}$、$\mathbf{J}_{b_k}=\mathbf{I}$):

<a id="eq-vio-vins-PJ"></a>

$$
\mathbf{P}^{b_k}_{t+\delta t}=(\mathbf{I}+\mathbf{F}_t\delta t)\mathbf{P}^{b_k}_t(\mathbf{I}+\mathbf{F}_t\delta t)^\top+(\mathbf{G}_t\delta t)\mathbf{Q}(\mathbf{G}_t\delta t)^\top,
  \quad
  \mathbf{J}_{t+\delta t}=(\mathbf{I}+\mathbf{F}_t\delta t)\mathbf{J}_t. \tag{7.11}
$$

偏置略变时用 $\mathbf{J}$ 的对应子块做一阶校正(即 [式 (7.5)](#eq-vio-bias-corr) 的数值递推版本)。VINS 的 $15$ 维 IMU 残差:

<a id="eq-vio-vins-residual"></a>

$$
\mathbf{r}_{\mathcal{B}}=\begin{bmatrix}
  \mathbf{R}^{b_k}_w(\mathbf{p}^w_{b_{k+1}}-\mathbf{p}^w_{b_k}-\tfrac12\mathbf{g}^w\Delta t_k^2-\mathbf{v}^w_{b_k}\Delta t_k)-\hat{\boldsymbol{\alpha}}^{b_k}_{b_{k+1}}\\
  \mathbf{R}^{b_k}_w(\mathbf{v}^w_{b_{k+1}}-\mathbf{g}^w\Delta t_k-\mathbf{v}^w_{b_k})-\hat{\boldsymbol{\beta}}^{b_k}_{b_{k+1}}\\
  2\big[(\mathbf{q}^w_{b_k})^{-1}\otimes\mathbf{q}^w_{b_{k+1}}\otimes(\hat{\boldsymbol{\gamma}}^{b_k}_{b_{k+1}})^{-1}\big]_{xyz}\\
  \mathbf{b}_{a_{b_{k+1}}}-\mathbf{b}_{a_{b_k}}\\
  \mathbf{b}_{w_{b_{k+1}}}-\mathbf{b}_{w_{b_k}}
  \end{bmatrix}, \tag{7.12}
$$

以 $\mathbf{P}^{b_k}_{b_{k+1}}$ 加权。对照 [式 (7.7)](#eq-vio-imu-residual):结构相同,只是旋转残差 VINS 用四元数虚部 $2[\cdot]_{xyz}$、Forster 用 $\mathrm{Log}$,二者在小残差下一阶相等。两套记号的对应关系汇总在 [表 7.2](#tab-vio-preint-compare)。

<a id="tab-vio-preint-compare"></a>

*表 7.2：预积分两套记号对照(Forster 矩阵 vs VINS 四元数)*

<table>
<thead>
<tr>
<th style="text-align: left;">量</th>
<th style="text-align: left;">Forster</th>
<th style="text-align: left;">VINS-Mono</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;">旋转增量</td>
<td style="text-align: left;">$\Delta\mathbf{R}_{ij}\in\mathrm{SO}(3)$</td>
<td style="text-align: left;">$\boldsymbol{\gamma}^{b_k}_{b_{k+1}}$(四元数)</td>
</tr>
<tr>
<td style="text-align: left;">速度增量</td>
<td style="text-align: left;">$\Delta\mathbf{v}_{ij}$</td>
<td style="text-align: left;">$\boldsymbol{\beta}^{b_k}_{b_{k+1}}$</td>
</tr>
<tr>
<td style="text-align: left;">位置增量</td>
<td style="text-align: left;">$\Delta\mathbf{p}_{ij}$</td>
<td style="text-align: left;">$\boldsymbol{\alpha}^{b_k}_{b_{k+1}}$</td>
</tr>
<tr>
<td style="text-align: left;">旋转误差</td>
<td style="text-align: left;">$\delta\boldsymbol{\phi}$(右雅可比 $\mathbf{J}_r$)</td>
<td style="text-align: left;">$\delta\boldsymbol{\theta}$(四元数右乘扰动)</td>
</tr>
<tr>
<td style="text-align: left;">偏置雅可比</td>
<td style="text-align: left;">解析闭式 $\partial\Delta\bar{\mathbf{R}}/\partial\mathbf{b}^g$ 等</td>
<td style="text-align: left;">数值递推 $\mathbf{J}^\alpha_{b_a}$ 等</td>
</tr>
<tr>
<td style="text-align: left;">旋转残差</td>
<td style="text-align: left;">$\mathrm{Log}(\cdots)$</td>
<td style="text-align: left;">$2[\cdots]_{xyz}$</td>
</tr>
<tr>
<td style="text-align: left;">重力约定</td>
<td colspan="2" style="text-align: left;">$\mathbf{g}^w=[0,0,-9.81]^\top$(ENU,<strong>本书全书统一</strong>);源码原取 $[0,0,+9.81]^\top$,搬来时须翻号</td>
</tr>
</tbody>
</table>

> [!NOTE]
> **注**
>
> **重力符号提醒(照抄源码前必读).**VINS-Mono 源码把重力矢量取作 $\mathbf{G}=[0,0,+9.81]^\top$,故其论文与代码里 [式 (7.12)](#eq-vio-vins-residual) 前两行写成 $+\tfrac12\mathbf{G}\Delta t_k^2$、$+\mathbf{G}\Delta t_k$;本书沿 IMU 章的 ENU 约定取 $\mathbf{g}^w=[0,0,-9.81]^\top$(重力指向 $-z$),故相应写成 $-\tfrac12\mathbf{g}^w\Delta t_k^2$、$-\mathbf{g}^w\Delta t_k$——*这是同一项*,差别只在重力矢量的符号约定。所谓两套残差“可互换”,前提是**连同 $\mathbf{g}$ 的符号约定一起换**:若只把源码的残差搬过来、却仍用本书的 $\mathbf{g}^w=[0,0,-9.81]^\top$,则设备*静止*放着都会凭空多出 $2\times\tfrac12 g\,\Delta t^2$ 的位置残差($\Delta t=0.1$ s 时每对关键帧约 $9.8$ cm、且随时间累积),正是 IMU 章“重力符号约定不一致导致状态发散”那条陷阱所指的现象。

**代码：预积分中点积分递推(教学简化,对应 \crefeq:vio-vins-discrete)**

```cpp
// 状态:delta_p (alpha), delta_v (beta), delta_q (gamma, Eigen::Quaterniond)
// 偏置 ba, bg 在本段视为常量;acc_0/gyr_0 为上一时刻测量,acc_1/gyr_1 为当前
void midPointIntegrate(double dt,
    const Eigen::Vector3d& acc_0, const Eigen::Vector3d& gyr_0,
    const Eigen::Vector3d& acc_1, const Eigen::Vector3d& gyr_1,
    Eigen::Vector3d& dp, Eigen::Vector3d& dv, Eigen::Quaterniond& dq,
    const Eigen::Vector3d& ba, const Eigen::Vector3d& bg) {
  // 中点角速度:两端去偏置后取平均,比欧拉法精度高
  Eigen::Vector3d w_mid = 0.5 * (gyr_0 + gyr_1) - bg;
  // 旋转增量:dq <- dq * Exp(w_mid * dt),用小角四元数右乘(右扰动一致)
  Eigen::Quaterniond dq_next = dq * deltaQ(w_mid * dt);   // deltaQ: [1, 0.5*theta]
  // 中点加速度:把两端测量分别旋到 b_k 系再平均(dq 旋转 b_t -> b_k)
  Eigen::Vector3d a0 = dq      * (acc_0 - ba);
  Eigen::Vector3d a1 = dq_next * (acc_1 - ba);
  Eigen::Vector3d a_mid = 0.5 * (a0 + a1);
  // 位置/速度按运动学积分(注意 dp 用到旧 dv,顺序不能乱)
  dp = dp + dv * dt + 0.5 * a_mid * dt * dt;   // alpha
  dv = dv + a_mid * dt;                         // beta
  dq = dq_next.normalized();                    // gamma,归一化防漂移
  // 协方差 P 与雅可比 J 的递推同 (eq:vio-vins-PJ),F/G 按上式逐块填入
}
```

> [!CAUTION]
> **陷阱：编程陷阱:预积分递推里 `dp` 与 `dv` 的更新顺序写反**
>
> **错误描述**:先更新 `dv` 再用新 `dv` 算 `dp`。 **现象/后果**:位置增量系统性偏大,VIO 轨迹尺度偏移,且低速段误差较小、高速段放大,极难定位。 **根本原因**:[式 (7.9)](#eq-vio-vins-discrete) 中 $\hat{\boldsymbol{\alpha}}_{i+1}$ 用的是*本步开始时*的 $\hat{\boldsymbol{\beta}}_i$(即 $\mathbf{v}_k\Delta t$ 项),不是更新后的速度。 **正确做法**:严格按 $\mathbf{p}\leftarrow\mathbf{p}+\mathbf{v}\Delta t+\tfrac12\mathbf{a}\Delta t^2$、*再* $\mathbf{v}\leftarrow\mathbf{v}+\mathbf{a}\Delta t$ 的顺序写(如上代码框),中点法尤其要用中点加速度而非端点加速度。

<a id="subsec-vio-se23-unify"></a>
### 三视角合流:$\mathrm{SE}_2(3)$ 整体视角
到这里,同一段预积分本章已经有两种写法:Forster 的*矩阵分量*写法($\Delta\mathbf{R}\in\mathrm{SO}(3)$ 配 $\Delta\mathbf{v},\Delta\mathbf{p}\in\mathbb{R}^3$)与 VINS 的*四元数*写法($\boldsymbol{\alpha},\boldsymbol{\beta},\boldsymbol{\gamma}$)。还有第三种——把姿态、速度、位置打包进*一个*扩展位姿群 $\mathrm{SE}_2(3)$ 的元素($5\times5$ 矩阵 $\boldsymbol{\Xi}$,[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 [《数学基础》定义 7.4](../数学基础/07_李群与李代数.md#def-se23) 给出权威定义),整段预积分写成群上的一次乘法。完整的 $\mathrm{SE}_2(3)$ 群上推导($\mathbf{N}$ 矩阵均值传播、时间机器、协方差、批量 MAP 因子)已在 IMU 章 [第 3.10.3 节](03_IMU模型与预积分.md#subsec-imu-se23-preint) 展开,本节只做*合流*:点明这三种写法携带同样的信息,差别只在“用什么坐标记录”。

$\mathrm{SE}_2(3)$ 把 [定义 7.2](#def-vio-delta) 的三个增量收进一个群元素 $\boldsymbol{\Xi}$([式 (3.66)](03_IMU模型与预积分.md#eq-imu-Xi)):左上是旋转增量,两并列列依次是速度、位置增量(速度列在位置列之前,与 [《数学基础》定义 7.4](../数学基础/07_李群与李代数.md#def-se23) 一致)。单步均值传播由群乘法一次推进三者;与 Forster 欧拉式相比,群版多出 $\mathrm{SO}(3)$ 左雅可比 $\mathbf{J}$ 与新矩阵 $\mathbf{N}$([式 (3.63)](03_IMU模型与预积分.md#eq-imu-Nmatrix))两个因子,*精确*补偿“积分区间内姿态也在转”——区间内不转时 $\mathbf{J},\mathbf{N}\to\mathbf{I}$,群版逐字退回 Forster 欧拉式。它的深意在:惯导运动学在 $\mathrm{SE}_2(3)$ 上是 Barrau–Bonnabel 的*群仿射*动力学,其不变误差动力学*自治*(系统矩阵不含状态)——这正是把预积分接到不变滤波 InEKF([《状态估计》论文 16.1](../状态估计/09_误差状态卡尔曼滤波.md#paper-inekf))、并解释 VIO 一致性([第 7.4.3 节](#sec-vio-fej) 的 FEJ)的群论根源。

<a id="ins-vio-se23-unify"></a>

> [!TIP]
> **洞见 7.3：分量是“拆开”,群是“打包”**
>
> 三视角为什么必然等价?因为它们都在离散化*同一条*连续运动学 [式 (7.1)](#eq-vio-kinematics)——流形是同一个,只是图卡(chart)不同。Forster 选 $\mathrm{SO}(3)\times\mathbb{R}^3\times\mathbb{R}^3$ 坐标、VINS 选四元数坐标、Brossard/Barfoot 选 $\mathrm{SE}_2(3)$ 群坐标。分量视角贴近手算与工程实现(雅可比逐块可查),群视角贴近一致性分析(群仿射 $\Rightarrow$ 误差自治,InEKF 的收敛保证与轨迹无关)。理解了 Forster 的 $\Delta\mathbf{R},\Delta\mathbf{v},\Delta\mathbf{p}$,$\mathrm{SE}_2(3)$ 只是把它们*打包*;理解了 $\mathrm{SE}_2(3)$,分量式只是把它*拆开*读分量。

<a id="tab-vio-three-views"></a>

*表 7.3：IMU 预积分的三种等价坐标(同一信息、同一流形、不同图卡)*

|  | Forster 矩阵分量 | VINS-Mono 四元数 | $\mathrm{SE}_2(3)$ 群 |
|:---|:---|:---|:---|
| 旋转载体 | $\Delta\mathbf{R}\in\mathrm{SO}(3)$ | $\boldsymbol{\gamma}$(单位四元数) | $\boldsymbol{\Xi}$ 左上块 |
| 速度/位置 | $\Delta\mathbf{v},\Delta\mathbf{p}\in\mathbb{R}^3$ | $\boldsymbol{\beta},\boldsymbol{\alpha}\in\mathbb{R}^3$ | $\boldsymbol{\Xi}$ 两并列列 |
| 本章出处 | [式 (7.3)](#eq-vio-preint-meas) | [式 (7.8)](#eq-vio-vins-preint) | [式 (3.66)](03_IMU模型与预积分.md#eq-imu-Xi)(IMU 章) |
| 最擅长 | 手算/解析雅可比 | Eigen/工程实现 | 一致性/InEKF/地球自转 |

> [!WARNING]
> **练习**
>
> 1.  (分层推导)设纯 IMU 递推。(a) 证明常值加速度计偏置 $\mathbf{b}^a$ 造成的位置误差只有 $\tfrac12\mathbf{b}^a t^2$;(b) 设常值陀螺偏置 $\mathbf{b}^g$,证明姿态误差 $\delta\boldsymbol{\phi}\approx\mathbf{b}^g t$、并由此得位置误差 $\|\delta\mathbf{p}\|\approx\tfrac16 g\|\mathbf{b}^g\|t^3$;(c) 说明为什么“纯 IMU 位置误差 $\propto t^3$”的主犯是陀螺而非加计。
>
> 2.  (静止自检)设备静止时 $\boldsymbol{\omega}=\mathbf{0}$、加计读到比力 $\tilde{\mathbf{a}}=-\mathbf{g}^w$(ENU 下即 $[0,0,+9.81]^\top$)。验证预积分位置增量 $\boldsymbol{\alpha}$ *不为零*(等于 $-\tfrac12\mathbf{g}^w\Delta t^2$),而 IMU 残差却为零——说明状态侧的重力项恰好抵掉这个增量。这正是“$\Delta\mathbf{p}$ 不是真实位移”那条陷阱的自检。
>
> 3.  (对照)写出 Forster 旋转残差 $\mathrm{Log}(\cdots)$ 与 VINS 残差 $2[\cdots]_{xyz}$,证明在小残差下两者一阶相等。

<a id="sec-vio-obs"></a>
## VIO 的可观性:为什么只漂移 4 个自由度
引入 IMU 会增大待估状态——偏置、速度,乃至相机-IMU 外参。这就带出一个绕不开的问题:相机加 IMU 的测量,是否*足以无歧义地*估出所有这些状态?这是**可观性**要回答的。它的产出有三大实际用途:改善估计器一致性([第 7.6 节](#sec-vio-compare))、确定初始化所需的最小测量([第 7.7 节](#sec-vio-init))、识别应避免的退化运动。反过来说,若不知道哪些方向不可观,你就会让估计器去“估计”那些根本估不出来的量,结果是协方差报告虚假的确定性、误差悄悄累积、滤波最终发散。本节的目标是把这件事算清楚,得到一个反复要用的结论:一般运动下 VIO 恰好有 $4$ 个自由度不可观。

<a id="sec-vio-obs-model"></a>
### 线性化测量模型
可观性分析的标准做法,是把非线性系统在当前估计点线性化,再看线性系统的可观性矩阵有没有零空间。先写出待分析的对象。辅助惯性导航系统(aided inertial navigation system, AINS)每时刻的状态含机器人状态与外部特征:

<a id="eq-vio-ains-state"></a>

$$
\boldsymbol{x}=\{\mathbf{R}^w_b,\ \mathbf{b}^g,\ \mathbf{v}^w,\ \mathbf{b}^a,\ \mathbf{p}^w,\ \boldsymbol{x}^w_f\}, \tag{7.13}
$$

其中特征 $\boldsymbol{x}^w_f$ 可为点、线(Plücker 坐标 $\mathbf{l}^w=[\mathbf{n}_\ell^w;\mathbf{v}_\ell^w]$)、面($\boldsymbol{\pi}^w=[\mathbf{n}_\pi^w;d_\pi^w]$)或其组合,均在 world 系表达。误差态记 $\tilde{\boldsymbol{x}}=\{\tilde{\boldsymbol{\theta}},\tilde{\mathbf{b}}^g,\tilde{\mathbf{v}}^w,\tilde{\mathbf{b}}^a,\tilde{\mathbf{p}}^w,\tilde{\boldsymbol{x}}^w_f\}$,旋转分量用线性化点处的右扰动 $\mathbf{R}^w_b=\hat{\mathbf{R}}^w_b\,\mathrm{Exp}(\tilde{\boldsymbol{\theta}})\simeq\hat{\mathbf{R}}^w_b(\mathbf{I}+\tilde{\boldsymbol{\theta}}^\wedge)$。

对连续运动学 [式 (7.1)](#eq-vio-kinematics) 与偏置随机游走线性化,得连续时间误差态系统 $\dot{\tilde{\boldsymbol{x}}}=\mathbf{F}(t)\tilde{\boldsymbol{x}}+\mathbf{G}(t)\boldsymbol{\eta}$,其系统矩阵按状态序 $[\boldsymbol{\theta},\mathbf{b}^g,\mathbf{v},\mathbf{b}^a,\mathbf{p},\boldsymbol{x}_f]$ 分块,特征块为零(特征在 world 系静止):

<a id="eq-vio-err-dyn"></a>

$$
\mathbf{F}(t)=\begin{bmatrix}\mathbf{F}_c(t)&\mathbf{0}_{15\times n_f}\\ \mathbf{0}_{n_f\times15}&\mathbf{0}_{n_f}\end{bmatrix}. \tag{7.14}
$$

离散状态转移矩阵 $\boldsymbol{\Phi}_{(k+1,k)}$ 由 $\dot{\boldsymbol{\Phi}}=\mathbf{F}(t_k)\boldsymbol{\Phi}$(初值单位阵)积分得到,呈下三角耦合结构:

<a id="eq-vio-Phi"></a>

$$
\boldsymbol{\Phi}_{(k+1,k)}=\begin{bmatrix}
  \boldsymbol{\Phi}_{11}&\boldsymbol{\Phi}_{12}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  \mathbf{0}&\mathbf{I}_3&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  \boldsymbol{\Phi}_{31}&\boldsymbol{\Phi}_{32}&\mathbf{I}_3&\boldsymbol{\Phi}_{34}&\mathbf{0}&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{I}_3&\mathbf{0}&\mathbf{0}\\
  \boldsymbol{\Phi}_{51}&\boldsymbol{\Phi}_{52}&\boldsymbol{\Phi}_{53}&\boldsymbol{\Phi}_{54}&\mathbf{I}_3&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{I}_{n_f}
  \end{bmatrix}. \tag{7.15}
$$

两个偏置行只有自身 $\mathbf{I}_3$(随机游走);特征行只有 $\mathbf{I}_{n_f}$(静止);旋转、速度、位置行含非平凡耦合块(旋转受陀螺偏置影响,速度受旋转与两偏置影响,位置受全部影响)。外感受测量(以点特征为例)是特征在传感器系位置 $\mathbf{p}_f^c=\mathbf{R}^c_w(\mathbf{p}_f^w-\mathbf{p}_c^w)$ 的 range/bearing 函数,线性化得

<a id="eq-vio-Hx"></a>

$$
\tilde{\mathbf{z}}_p\simeq\mathbf{H}_x\,\tilde{\boldsymbol{x}}+\boldsymbol{\eta}^p,
  \qquad
  \mathbf{H}_x=\boldsymbol{\Lambda}\begin{bmatrix}\mathbf{H}_r\\ \mathbf{H}_b\end{bmatrix}\mathbf{H}_f, \tag{7.16}
$$

$\boldsymbol{\Lambda}$ 为测量选择矩阵(决定含 range、bearing 还是两者),$\mathbf{H}_f=\partial\mathbf{p}_f^c/\partial\boldsymbol{x}$。对单目相机 $\boldsymbol{\Lambda}$ 只选 bearing——*尺度不可观的根源正在这里*:没有 range 信息。

<a id="sec-vio-obs-null"></a>
### 4 维不可观零空间

> [!NOTE]
> **注**
>
> $4$ 维不可观这一*一般*结论及其证明思路已在 [第 3 章](03_IMU模型与预积分.md)([定理 3.1](03_IMU模型与预积分.md#thm-imu-obs))给出(IMU $+$ 未知地标的任意运动,零空间 $=$ 全局 $3$D 平移 $+$ 绕重力 yaw)。那里特意把含点/线/面的*显式*零空间留给本节,因其与视觉前端的特征参数化关系最紧。本节即承其显式收尾,并给出 Huang 综述的单目点特征形式与之互证。

把各时刻的测量雅可比经状态转移搬到初始时刻堆叠,得可观性矩阵

<a id="eq-vio-obs-matrix"></a>

$$
\mathbf{M}(\hat{\boldsymbol{x}})=\begin{bmatrix}
  \mathbf{H}_{x_1}\boldsymbol{\Phi}_{(1,1)};\ \mathbf{H}_{x_2}\boldsymbol{\Phi}_{(2,1)};\ \cdots;\ \mathbf{H}_{x_k}\boldsymbol{\Phi}_{(k,1)}
  \end{bmatrix}, \tag{7.17}
$$

其零空间 $\mathbf{U}=\{\mathbf{u}:\mathbf{M}\mathbf{u}=\mathbf{0}\}$ 即**不可观子空间**——落在这里的状态方向,测量对它*一无所知*;$\mathbf{U}=\{\mathbf{0}\}$ 时系统完全可观。注意 $\mathbf{M}$ 依赖线性化点 $\hat{\boldsymbol{x}}$,这个依赖后面讨论一致性([第 7.4.3 节](#sec-vio-fej))时会成为麻烦的来源。

<a id="thm-vio-4dof"></a>

> [!WARNING]
> **定理 7.3：AINS 的 4 维不可观零空间**
>
> 对一般运动下的视觉惯性(或更一般的 AINS)系统,可观性矩阵 [式 (7.17)](#eq-vio-obs-matrix) 有**恰好 $4$ 个**独立的零空间方向:$3$ 个对应*全局 $3$D 平移*、$1$ 个对应*绕重力轴的全局偏航*(yaw)。以含点、线、面各一的状态为例(行块按 $[\boldsymbol{\theta};\mathbf{b}^g;\mathbf{v};\mathbf{b}^a;\mathbf{p};\boldsymbol{x}_f]$),零空间显式为
>
>
> <a id="eq-vio-nullspace"></a>
>
> $$
> \mathrm{null}(\mathbf{M})=\mathrm{span}[\mathbf{u}_1\ \mathbf{u}_{2:4}]=\mathrm{span}\begin{bmatrix}
>   \mathbf{u}_g & \mathbf{0}_{12\times3}\\
>   -\mathbf{p}_1^w\times\mathbf{g}^w & \mathbf{I}_3\\
>   -\mathbf{p}_f^w\times\mathbf{g}^w & \mathbf{I}_3\\
>   -\mathbf{g}^w & \tfrac{\mathbf{v}_\ell^w}{d_\ell^w\|\mathbf{v}_\ell^w\|}(\mathbf{R}_\ell^w\mathbf{e}_1)^\top\\
>   0 & -(\mathbf{R}_\ell^w\mathbf{e}_3)^\top\\
>   -d_\pi^w\mathbf{n}_\pi^w\times\mathbf{g}^w & \mathbf{n}_\pi^w(\mathbf{R}_\pi^w\mathbf{e}_3)^\top
>   \end{bmatrix}, \tag{7.18}
> $$
>
>
> 其中 $\mathbf{u}_g=[(\mathbf{R}_w^{c_1}\mathbf{g}^w)^\top,\ \mathbf{0}_{1\times3},\ -(\mathbf{v}_1^w\times\mathbf{g}^w)^\top,\ \mathbf{0}_{1\times3}]^\top$,$\mathbf{R}_\pi^w,\mathbf{R}_\ell^w$ 分别由面法向、线法向/方向经 Gram–Schmidt 构造。第一列 $\mathbf{u}_1$ 对应绕重力的旋转(yaw),后三列 $\mathbf{u}_{2:4}$ 对应平移。

> [!TIP]
> **洞见**
>
> [定理 7.3](#thm-vio-4dof) 是本章最重要的结论之一,它一次性解释了三件事:(1) VIO 作为里程计长期*只漂移 $4$ 自由度*($3$D 位置 $+$ yaw);(2) VINS-Mono 的全局位姿图为何只做 $4$-DOF 优化([第 7.4.4 节](#sec-vio-opt-loop));(3) 为什么 roll/pitch *不*漂移——加速度计能测到重力方向,把这两个自由度*固定*住。直观上:没有任何测量携带全局帧信息(IMU、未知路标观测都只给*相对*量),唯一的例外是重力方向——它定住了 roll、pitch,但绕重力的 yaw 与坐标原点仍可任意设。

这个结论最好和纯视觉对照着看。不用 IMU 时,纯 landmark-based SLAM 的零空间*至少 $6$ 维*——除全局位置外,整个 $3$D 旋转都不可观。IMU 把不可观维数从 $6$ 降到 $4$(定住 roll、pitch),并通过加速度激励让*尺度*可观。这个“$6\to4$”正是 IMU 对可观性的核心贡献。要强调的是,这 $4$ 维不可观*并非病态*:它只意味着可以任意选世界帧的 yaw 与 $3$D 原点(这些变量本来就只有相对测量),加一个绝对传感器(如 GPS)即可消除。Huang 综述给出仅含点特征的单目 VINS 零空间,形式更简洁、更便于看出“平移 $+$ yaw”:

<a id="eq-vio-null-huang"></a>

$$
\mathbf{N}=\begin{bmatrix}
  \mathbf{0}_3 & \mathbf{C}(\hat{\mathbf{q}}_k)\,{}^G\mathbf{g}\\
  \mathbf{0}_3 & \mathbf{0}_3\\
  \mathbf{0}_3 & -\lfloor{}^G\mathbf{v}_k\rfloor_\times\,{}^G\mathbf{g}\\
  \mathbf{0}_3 & \mathbf{0}_3\\
  \mathbf{I}_3 & -\lfloor{}^G\mathbf{p}_k\rfloor_\times\,{}^G\mathbf{g}\\
  \mathbf{I}_3 & -\lfloor{}^G\mathbf{p}_f\rfloor_\times\,{}^G\mathbf{g}
  \end{bmatrix}, \tag{7.19}
$$

行块按 $[\delta\boldsymbol{\theta};\tilde{\mathbf{b}}_g;{}^G\tilde{\mathbf{v}};\tilde{\mathbf{b}}_a;{}^G\tilde{\mathbf{p}}_I;{}^G\tilde{\mathbf{p}}_f]$:第一列是全局平移($3$ 维),第二列是绕重力的全局旋转(yaw,$1$ 维),合计 $4$ 维——与 [定理 7.3](#thm-vio-4dof) 一致,只是状态参数化不同。两个形式结论相同、互为印证:[式 (7.18)](#eq-vio-nullspace) 把点/线/面统一处理、覆盖面广,[式 (7.19)](#eq-vio-null-huang) 专注单目点特征、直观。Martinelli 进一步用连续对称性给出 VINS 闭式解,证明 IMU 偏置、$3$D 速度、全局 roll/pitch 可观。

<a id="sec-vio-degenerate"></a>
### 退化运动
$4$ 维是*一般*运动下的结论。某些特殊运动会在这 $4$ 维之外引入*额外*不可观方向,称**退化运动**。它们实践上很危险:会让状态某些方向出现大误差乃至导航失败,而且常发生在最脆弱的初始化阶段。基本类别(纯平移、常加速度、纯旋转、朝点特征运动)已列于 IMU 章 [表 3.6](03_IMU模型与预积分.md#tab-imu-degenerate);[表 7.4](#tab-vio-degenerate) 在其上补入单目 VIO 关心的工程细分(匀速直线、静止)。

<a id="tab-vio-degenerate"></a>

*表 7.4：AINS/VIO 退化运动*

| 退化运动 | 额外不可观量 | 直觉 |
|:---|:---|:---|
| 纯平移(无旋转) | 全局朝向(roll/pitch/yaw) | 无旋转激励,重力测量与加计偏置混淆 |
| 常加速度(含匀速、零加速度) | 系统尺度(位置/速度/加计偏置/特征) | 尺度可观依赖加速度的*变化*激励 |
| 匀速直线($\mathbf{a}=\mathbf{0}$) | 尺度(常加速度特例) | 无加速度激励,度量尺度无法恢复 |
| 纯旋转 | 特征尺度(单目) | 无平移基线,特征不能三角化 |
| 朝点特征方向运动 | 特征尺度(单目) | 视线方向无横向视差 |
| 静止 | 尺度 $+$ 全局位置 $+$(视情)部分姿态 | 零激励,单目 VINS 退化最严重 |

除纯平移外的几种单目退化,仅在“传感器到特征距离 $\gg$ 传感器与机体间外参平移”($\|\mathbf{p}_f^c\|\gg\|\mathbf{p}_b^c\|$,实践中通常成立)时成立。这张表直接给出一条工程铁律:**单目 VIO 不能静止启动,必须在含旋转与加速度变化的运动中初始化**——尺度可观需要加速度的*变化*激励,静止或匀速都不行。这也是 [第 7.7 节](#sec-vio-init) 初始化要专门做“激励充分性检查”的原因。

> [!CAUTION]
> **陷阱：思维陷阱:协方差小就以为估计准**
>
> **错误描述**:看到滤波器输出的协方差很小,就认为状态估计很准、可以信任。 **现象/后果**:在退化运动(如长时间匀速直线)下,尺度其实不可观,但标准 EKF 仍报告很小的尺度协方差——“自信地错着”,下游控制据此做激进动作导致失败。 **根本原因**:标准 EKF 在当前估计点线性化,其线性化系统的不可观维数可能*少于*真实的 $4$ 维([第 7.6 节](#sec-vio-compare) 的一致性问题),于是从不存在信息的方向“获取”了虚假信息,协方差被错误地压小。 **正确做法**:用 FEJ/OC 等一致性方法([第 7.6 节](#sec-vio-compare))保证线性化系统的零空间维数正确;同时监控运动激励,退化时主动报告“尺度不可观”而非给出虚假的小协方差。

> [!WARNING]
> **练习**
>
> 1.  (手推)验证 [式 (7.19)](#eq-vio-null-huang) 的第一列(全局平移)确实落在零空间:说明位置行与特征位置行的 $\mathbf{I}_3$ 为何对应“整体平移世界帧不改变任何相对测量”。
>
> 2.  (概念)解释为什么纯旋转下单目特征不能三角化(提示:三角化需要基线,画两条从不同位置出发但平行的视线)。
>
> 3.  (跨章综合)结合 [第 5 章](05_视觉里程计.md) 的对极几何:单目 VO 的尺度不可观与本节 VIO 的尺度可观(非退化时),差别在于 IMU 提供了什么?用一句话说清。

<a id="sec-vio-opt"></a>
## 优化主线:VINS-Mono 滑窗紧耦合
预积分因子备好之后,优化主线的思路就清晰了:在一个*滑动窗口*内,把若干关键帧的状态当变量,用预积分 IMU 因子约束相邻帧、用重投影视觉因子约束帧与特征,联合做最大后验(MAP)估计。窗口有界保证计算量恒定(满足 [第 7.1 节](#sec-vio-problem) 的延迟约束),落出窗口的状态用*边缘化*转成先验、不丢信息。整个结构画成因子图就是 [图 7.1](#fig-vio-factor-graph):关键帧位姿被 IMU 因子串成一条链,又被视觉因子挂上共同观测的特征,最旧一帧被边缘化成一个先验。

<a id="fig-vio-factor-graph"></a>

![图 7.1](assets/fig_vio_factor_graph.svg)

*图 7.1：滑窗紧耦合 VIO 的因子图:关键帧状态 $\mathbf{x}_k$(圆)由预积分 IMU 因子(相邻帧间)与重投影视觉因子(帧–特征 $\lambda$)约束,最旧帧被边缘化为先验。*

<a id="sec-vio-opt-problem"></a>
### 问题表述

<a id="def-vio-state"></a>

> [!TIP]
> **定义 7.3：滑窗全状态向量**
>
> VINS-Mono 的滑窗状态:
>
>
> <a id="eq-vio-vins-state"></a>
>
> $$
> \begin{aligned}
>   \mathcal{X}&=[\mathbf{x}_0,\mathbf{x}_1,\dots,\mathbf{x}_n,\ \mathbf{x}^b_c,\ \lambda_0,\lambda_1,\dots,\lambda_m],\\
>   \mathbf{x}_k&=[\mathbf{p}^w_{b_k},\mathbf{v}^w_{b_k},\mathbf{q}^w_{b_k},\mathbf{b}_a,\mathbf{b}_g],\quad k\in[0,n],\qquad
>   \mathbf{x}^b_c=[\mathbf{p}^b_c,\mathbf{q}^b_c],
> \end{aligned} \tag{7.20}
> $$
>
>
> $\mathbf{x}_k$ 是第 $k$ 关键帧的 IMU 状态(world 系位置/速度/姿态 $+$ body 系两偏置);$n$ 为关键帧数、$m$ 为窗内特征数;$\lambda_l$ 是第 $l$ 个特征*从其首次观测帧起的逆深度*(避免远特征数值病态);$\mathbf{x}^b_c$ 是相机-IMU 外参,*在线*标定(外参标定详见 [第 7.8 节](#sec-vio-calib))。

状态定好,MAP 估计就是最小化三类残差的马氏范数之和:

<a id="thm-vio-ba"></a>

> [!WARNING]
> **定理 7.4：视觉惯性 BA(MAP 估计)**
>
>
> <a id="eq-vio-ba"></a>
>
> $$
> \min_{\mathcal{X}}\Big\{\|\mathbf{r}_p-\mathbf{H}_p\mathcal{X}\|^2
>   +\sum_{k\in\mathcal{B}}\|\mathbf{r}_{\mathcal{B}}(\hat{\mathbf{z}}^{b_k}_{b_{k+1}},\mathcal{X})\|^2_{\mathbf{P}^{b_k}_{b_{k+1}}}
>   +\sum_{(l,j)\in\mathcal{C}}\rho\big(\|\mathbf{r}_{\mathcal{C}}(\hat{\mathbf{z}}^{c_j}_l,\mathcal{X})\|^2_{\mathbf{P}^{c_j}_l}\big)\Big\}, \tag{7.21}
> $$
>
>
> 其中 $\{\mathbf{r}_p,\mathbf{H}_p\}$ 是边缘化产生的先验([第 7.4.2 节](#sec-vio-marg));$\mathcal{B}$ 为 IMU 测量集、$\mathcal{C}$ 为窗内被观测 $\ge2$ 次的特征集;$\rho$ 是 Huber 鲁棒核(自变量 $s$ 是*平方*马氏残差):$\rho(s)=s$($s\le1$)、$2\sqrt{s}-1$($s>1$)。用 Ceres 等求解。

三项残差里,先验来自边缘化(下一小节),IMU 残差 $\mathbf{r}_{\mathcal{B}}$ 就是 [式 (7.12)](#eq-vio-vins-residual)。视觉残差 $\mathbf{r}_{\mathcal{C}}$ 值得单看,因为 VINS 把它定义在*单位球切平面*上(而非普通像平面),以适配广角/鱼眼镜头:第 $l$ 特征首次在第 $i$ 帧观测、又在第 $j$ 帧观测,

<a id="eq-vio-vis-residual"></a>

$$
\mathbf{r}_{\mathcal{C}}=\begin{bmatrix}\mathbf{b}_1&\mathbf{b}_2\end{bmatrix}^\top\Big(\hat{\bar{\mathcal{P}}}^{c_j}_l-\frac{\mathcal{P}^{c_j}_l}{\|\mathcal{P}^{c_j}_l\|}\Big), \tag{7.22}
$$

$\hat{\bar{\mathcal{P}}}^{c_j}_l=\pi_c^{-1}([\hat u^{c_j}_l,\hat v^{c_j}_l]^\top)$ 是观测的单位射线,$\mathcal{P}^{c_j}_l$ 是把第 $i$ 帧逆深度 $\lambda_l$ 的特征经“$i$ 相机 $\to$ $i$ body $\to$ world $\to$ $j$ body $\to$ $j$ 相机”链变到第 $j$ 帧的预测射线,$\mathbf{b}_1,\mathbf{b}_2$ 张成切平面(故视觉残差仅 $2$ 自由度)。它对位姿的雅可比由 [第 5 章](05_视觉里程计.md) 的重投影雅可比按右扰动链式求得(位姿块含 $-\mathbf{R}(\cdot)^\wedge$ 项、再乘投影到切平面的 $2\times3$ 矩阵)。[^1]

<a id="sec-vio-marg"></a>
### 边缘化:用 Schur 补丢帧不丢信息
为保持窗口大小恒定,每来一新关键帧就要移除一旧状态。直接删除会丢掉该状态携带的全部约束;**边缘化**把被移除状态对应的测量*转成一个作用在保留状态上的先验*,做到“移出窗口、信息不丢”。它的数学工具是 Schur 补——这是一个通用的消元操作,[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 已在正规方程的框架里完整推导过。本节不重复那条推导,只就地重述它落在滑窗上的*结果*,重点讲 VIO 特有的两件事:边缘化*策略*(边缘化哪一帧)与*平方根先验*(边缘化的结果怎么存回最小二乘)。

<a id="thm-vio-schur"></a>

> [!WARNING]
> **定理 7.5：Schur 补边缘化(重述自 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md))**
>
> 设当前一次高斯–牛顿迭代的信息形式正规方程为 $\boldsymbol{\Lambda}\,\delta\mathbf{x}=\mathbf{g}$,把状态分为待边缘化 $\delta\mathbf{x}_m$(最旧帧及仅其可见的特征)与保留 $\delta\mathbf{x}_r$:
>
>
> <a id="eq-vio-marg-block"></a>
>
> $$
> \begin{bmatrix}\boldsymbol{\Lambda}_{mm}&\boldsymbol{\Lambda}_{mr}\\ \boldsymbol{\Lambda}_{rm}&\boldsymbol{\Lambda}_{rr}\end{bmatrix}
>   \begin{bmatrix}\delta\mathbf{x}_m\\ \delta\mathbf{x}_r\end{bmatrix}
>   =\begin{bmatrix}\mathbf{g}_m\\ \mathbf{g}_r\end{bmatrix}. \tag{7.23}
> $$
>
>
> 消去 $\delta\mathbf{x}_m$(由第一块行解出代入第二块行)得只含保留状态的先验方程 $\boldsymbol{\Lambda}_p\,\delta\mathbf{x}_r=\mathbf{g}_p$,其中
>
>
> <a id="eq-vio-schur"></a>
>
> $$
> \boldsymbol{\Lambda}_p=\boldsymbol{\Lambda}_{rr}-\boldsymbol{\Lambda}_{rm}\boldsymbol{\Lambda}_{mm}^{-1}\boldsymbol{\Lambda}_{mr},
>   \qquad
>   \mathbf{g}_p=\mathbf{g}_r-\boldsymbol{\Lambda}_{rm}\boldsymbol{\Lambda}_{mm}^{-1}\mathbf{g}_m, \tag{7.24}
> $$
>
>
> $\boldsymbol{\Lambda}_p$ 就是 $\boldsymbol{\Lambda}_{rr}$ 关于 $\boldsymbol{\Lambda}_{mm}$ 的*Schur 补*——把被边缘化状态的信息压进保留状态之间的先验。

**平方根先验:把信息先验存回残差形式。** [定理 7.4](#thm-vio-ba) 把先验写成残差项 $\|\mathbf{r}_p-\mathbf{H}_p\mathcal{X}\|^2$,而 Schur 补给出的是信息矩阵 $\boldsymbol{\Lambda}_p$ 与梯度 $\mathbf{g}_p$。两者之间差一步“平方根化”:对 $\boldsymbol{\Lambda}_p$ 做特征分解 $\boldsymbol{\Lambda}_p=\mathbf{U}\boldsymbol{\Sigma}\mathbf{U}^\top$,取 $\mathbf{H}_p=\boldsymbol{\Sigma}^{1/2}\mathbf{U}^\top$、$\mathbf{r}_p=\boldsymbol{\Sigma}^{-1/2}\mathbf{U}^\top\mathbf{g}_p$,则 $\mathbf{H}_p^\top\mathbf{H}_p=\boldsymbol{\Lambda}_p$、$\mathbf{H}_p^\top\mathbf{r}_p=\mathbf{g}_p$,残差项 $\|\mathbf{r}_p-\mathbf{H}_p\delta\mathbf{x}_r\|^2$ 展开后正好复现 Schur 补的二次代价。

这一步有个绕不过去的细节:$\boldsymbol{\Sigma}^{-1/2}$ *一般不存在*。[定理 7.3](#thm-vio-4dof) 说整个系统有 $4$ 维不可观方向,信息矩阵沿这些方向恒为零;Schur 补会把这个零方向原样继承下来。用一个最小例子就能看清:三个节点只有两条相对测量,$\boldsymbol{\Lambda}=\mathbf{A}^\top\mathbf{A}$($\mathbf{A}$ 的两行为 $[1,-1,0]$、$[0,1,-1]$)的特征值是 $0,1,3$;消去第一个节点后,剩下的 $\boldsymbol{\Lambda}_p=\begin{bsmallmatrix}1&-1\\-1&1\end{bsmallmatrix}$ 特征值仍是 $0,2$——零方向没有被消掉。于是 $\boldsymbol{\Sigma}$ 里有零特征值,$\boldsymbol{\Sigma}^{-1/2}$ 的对应分量是 $1/0$。实现上的标准做法是**按阈值取伪逆**:设一个小阈值 $\epsilon$(VINS-Mono 取 $10^{-8}$),特征值大于 $\epsilon$ 的取 $\sigma^{1/2}$ 与 $\sigma^{-1/2}$,不大于 $\epsilon$ 的两处一律置 $0$。置零的含义是明确的——先验在那个方向上不提供任何信息,也不该提供;强行求逆等于给不可观方向编造出无穷大的置信度。OKVIS、VINS-Mono 即如此存储边缘化先验。

**VINS-Mono 的边缘化策略。** 不是一律边缘化最旧帧,而是看次新帧是否为关键帧:

- 若*次新帧是关键帧*:保留它,*边缘化最旧帧*及其视觉/惯性测量,新先验叠加到已有先验;

- 若*次新帧不是关键帧*:直接*丢弃*该帧及其全部视觉测量,但*保留*连到它的预积分惯性测量(预积分继续向下一帧推进),以维持系统稀疏性。

策略的目标是让窗内关键帧*空间分散*,既保证足够视差三角化特征,又最大化保留大加速度激励的概率(利于尺度可观,回应 [第 7.3.3 节](#sec-vio-degenerate))。

<a id="sec-vio-fej"></a>
### FEJ 一致性:边缘化埋下的隐患
边缘化在带来有界计算量的同时,也埋下一个隐患。先验的雅可比是在*边缘化时刻的线性化点*算得并*冻结*的;而后续优化中,保留状态会更新到新的线性化点,于是先验雅可比与新因子雅可比的线性化点*对不齐*了。这个不一致会沿不可观方向([定理 7.3](#thm-vio-4dof) 的 $4$ 维)*注入虚假信息*——人为地“观测”到本不可观的 yaw 与全局位置,后果是协方差被错误压小、误差反而增大乃至发散。

<a id="thm-vio-fej"></a>

> [!WARNING]
> **定理 7.6：First-Estimate Jacobian, FEJ**
>
> 为保持线性化系统的不可观子空间维数正确(仍为 $4$),*所有*涉及某变量的因子,其对该变量的雅可比一律在该变量的**首次估计**(first estimate)处求值,而非在每次迭代的当前估计处。这样不同因子共享同一线性化点,零空间结构得以保持。

> [!NOTE]
> **注：严格 FEJ 与滑窗实现里的 FEJ**
>
> 上面是 FEJ 的严格陈述,一个变量从进入状态起,涉及它的每一个因子都冻结在同一个线性化点。滑窗 VIO 的实现通常只做*一半*:被边缘化过的变量(即出现在先验项 $\|\mathbf{r}_p-\mathbf{H}_p\mathcal{X}\|^2$ 里的那些)冻结在边缘化时刻的线性化点,而仍在窗内、尚未被边缘化的变量,其视觉与 IMU 因子每次迭代照常重线性化。这么做的理由是:零空间对不齐的源头是“冻结的先验”与“重线性化的新因子”之间的落差,只要凡是与先验共享变量的因子都在同一点求值,就堵住了虚假信息的入口;而窗内其余因子重线性化能换回精度。本书后文提到 FEJ 时指的都是这个滑窗变体([表 7.5](#tab-vio-filter-vs-opt) 记作“活动窗内仍重线性化”,章末故障排查手册的判据也只针对涉及被边缘化变量的因子)。把严格版本无差别地套到全部因子上并不会更安全,只会白白损失线性化精度。

> [!TIP]
> **洞见**
>
> FEJ 的本质是“为了正确性,牺牲一点点线性化精度”:在当前点线性化更准,但会让不同因子的零空间对不齐、凭空造出可观性。FEJ 强制对齐线性化点,宁可稍欠精确,也不让估计器沿不可观方向凭空获得信息。这与 [《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md) 里 EKF 的一致性讨论是同一主题;后面会看到滤波主线([第 7.6 节](#sec-vio-compare))也用 FEJ/OC 解决同一个问题——两条主线在这里再次相遇。

<a id="sec-vio-opt-loop"></a>
### 多速率输出、失败恢复与回环
完整紧耦合优化在嵌入式平台上可能超过 $50\,$ms,达不到相机率。VINS 用两层加速兼顾精度与延迟:*仅运动视觉惯性 BA*——只优化最新若干 IMU 状态的位姿与速度,固定特征深度/外参/偏置/旧状态,约 $5\,$ms,提供相机率($\approx30\,$Hz)估计;*IMU 前向传播*——用最近 IMU 测量直接把最新估计传播到 IMU 率,作闭环控制的状态反馈。系统另有独立模块监控跟踪特征数、位姿跳变、偏置/外参突变,一旦异常即切回初始化([第 7.7 节](#sec-vio-init))、重初始化成功后新建独立的位姿图段。

**回环与 4-DOF 位姿图。** 滑窗加边缘化界定了计算量,却也引入累积漂移——恰是 [定理 7.3](#thm-vio-4dof) 的 $3$D 位置加 yaw。VINS 用 DBoW2 词袋([第 6 章](06_回环检测.md))检测回环:额外提 $500$ 角点作 BRIEF 描述,经时间/几何一致性检查(基础矩阵与 PnP 两步 RANSAC 剔外点)后,把回环帧的特征对应*紧耦合*进当前滑窗优化(回环帧位姿当常量、待解状态维数不变)。因 roll/pitch 可观,累积漂移仅 $4$-DOF $(x,y,z,\text{yaw})$,故全局位姿图只优化这 $4$ 个自由度、固定 roll/pitch。关键帧从滑窗边缘化时进入位姿图,由*序列边*(相邻关键帧相对位姿,取自 VIO)与*回环边*(取自重定位)连接,边残差

<a id="eq-vio-posegraph"></a>

$$
\mathbf{r}_{i,j}=\begin{bmatrix}\mathbf{R}(\hat\phi_i,\hat\theta_i,\psi_i)^{-1}(\mathbf{p}^w_j-\mathbf{p}^w_i)-\hat{\mathbf{p}}^i_{ij}\\ \psi_j-\psi_i-\hat\psi_{ij}\end{bmatrix}, \tag{7.25}
$$

$\hat\phi_i,\hat\theta_i$(roll/pitch)取自 VIO 固定不优化。整图最小化 $\sum_{(i,j)\in\mathcal{S}}\|\mathbf{r}_{i,j}\|^2+\sum_{(i,j)\in\mathcal{L}}\rho(\|\mathbf{r}_{i,j}\|^2)$:序列边不用鲁棒核(已含外点剔除),回环边用 Huber 核(再防错误回环)。

> [!WARNING]
> **练习**
>
> 1.  (手推)由 [式 (7.23)](#eq-vio-marg-block) 推 [式 (7.24)](#eq-vio-schur):逐步写出消去 $\delta\mathbf{x}_m$ 的代数,指出哪一步要求 $\boldsymbol{\Lambda}_{mm}$ 可逆,并说明为什么“被边缘化的特征只被最旧帧观测”能让 $\boldsymbol{\Lambda}_{mm}$ 块对角、求逆便宜。
>
> 2.  (调试)一个滑窗 VIO 边缘化后协方差越来越小、轨迹却越来越偏,给出至少两条排查路径(提示:FEJ、线性化点一致性)。
>
> 3.  (设计)VINS 的视觉残差定义在单位球切平面上。说明若改成普通针孔像平面残差,会在什么相机类型上出问题、为什么。

<a id="sec-vio-msckf"></a>
## 滤波主线:MSCKF
优化主线让状态在滑窗里反复重线性化,精度高但每次迭代都要解一个非线性系统。有没有更省的路?最朴素的想法是用 EKF——可 EKF-SLAM 把所有特征位置放进状态向量,协方差矩阵随特征数*平方*增长,上千特征立刻不可行。Mourikis 与 Roumeliotis 的多状态约束卡尔曼滤波(MSCKF)绕开了这个瓶颈:它用同一静止特征被*多个相机位姿*观测所产生的几何约束来更新,却**不把特征位置放进状态向量**——于是复杂度只与特征数*线性*。这一节就把这条滤波主线完整走一遍,它与优化主线的深层联系留到 [第 7.6 节](#sec-vio-compare) 点破。

> [!NOTE]
> **注**
>
> **记号转换(JPL $\to$ 本书).**MSCKF 用 JPL 四元数(虚部在前、左手复合、被动),其旋转矩阵 $\mathbf{C}(\bar{\mathbf{q}})$ 是 Hamilton 的转置、$\otimes$ 顺序相反;${}^I_G\bar{\mathbf{q}}$ 表 global$\to$IMU 旋转(与 VINS 的 body$\to$world 相反)。其姿态误差 $\delta\bar{\mathbf{q}}\approx[\tfrac12\delta\boldsymbol{\theta}^\top,1]^\top$ 因 JPL 是*左乘/global* 误差,方向与本书右扰动相反,按“左扰动并列”处理。下文保留 MSCKF 原记号 $\mathbf{C}(\cdot)$ 以便对照原文,读者转写到本书时按上述规则即可。

<a id="sec-vio-msckf-state"></a>
### 状态向量与传播
MSCKF 跟踪 IMU 系 $\{I\}$ 相对 global 系 $\{G\}$ 的位姿。$16$ 维 IMU 状态(含单位四元数)

<a id="eq-vio-msckf-imu"></a>

$$
\mathbf{X}_{IMU}=[{}^I_G\bar{\mathbf{q}}^\top,\ \mathbf{b}_g^\top,\ {}^G\mathbf{v}_I^\top,\ \mathbf{b}_a^\top,\ {}^G\mathbf{p}_I^\top]^\top, \tag{7.26}
$$

对应 $15$ 维误差态 $\tilde{\mathbf{X}}_{IMU}=[\delta\boldsymbol{\theta}_I^\top,\tilde{\mathbf{b}}_g^\top,{}^G\tilde{\mathbf{v}}_I^\top,\tilde{\mathbf{b}}_a^\top,{}^G\tilde{\mathbf{p}}_I^\top]^\top$。关键在于状态里还挂着 $N$ 个*历史相机位姿*,完整误差态

<a id="eq-vio-msckf-full"></a>

$$
\tilde{\mathbf{X}}_k=[\tilde{\mathbf{X}}_{IMU}^\top,\ \delta\boldsymbol{\theta}_{C_1}^\top,{}^G\tilde{\mathbf{p}}_{C_1}^\top,\dots,\delta\boldsymbol{\theta}_{C_N}^\top,{}^G\tilde{\mathbf{p}}_{C_N}^\top]^\top,
  \quad
  \dim\tilde{\mathbf{X}}_k=15+6N. \tag{7.27}
$$

传播阶段用 IMU 测量积分 IMU 状态,误差态按连续时间模型 $\dot{\tilde{\mathbf{X}}}_{IMU}=\mathbf{F}\tilde{\mathbf{X}}_{IMU}+\mathbf{G}\mathbf{n}_{IMU}$ 演化,系统矩阵(误差态序 $[\delta\boldsymbol{\theta},\tilde{\mathbf{b}}_g,{}^G\tilde{\mathbf{v}},\tilde{\mathbf{b}}_a,{}^G\tilde{\mathbf{p}}]$,含地球自转 $\boldsymbol{\omega}_G$、多数机器人应用可忽略):

<a id="eq-vio-msckf-F"></a>

$$
\mathbf{F}=\begin{bmatrix}
  -\lfloor\hat{\boldsymbol{\omega}}\rfloor_\times&-\mathbf{I}_3&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  -\mathbf{C}_{\hat q}^\top\lfloor\hat{\mathbf{a}}\rfloor_\times&\mathbf{0}&-2\lfloor\boldsymbol{\omega}_G\rfloor_\times&-\mathbf{C}_{\hat q}^\top&-\lfloor\boldsymbol{\omega}_G\rfloor_\times^2\\
  \mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}&\mathbf{0}\\
  \mathbf{0}&\mathbf{0}&\mathbf{I}_3&\mathbf{0}&\mathbf{0}
  \end{bmatrix}. \tag{7.28}
$$

协方差分块 $\mathbf{P}_{k|k}=\big[\begin{smallmatrix}\mathbf{P}_{II}&\mathbf{P}_{IC}\\ \mathbf{P}_{IC}^\top&\mathbf{P}_{CC}\end{smallmatrix}\big]$($\mathbf{P}_{II}$ 为 $15\times15$、$\mathbf{P}_{CC}$ 为 $6N\times6N$):IMU 块由 Lyapunov 方程 $\dot{\mathbf{P}}_{II}=\mathbf{F}\mathbf{P}_{II}+\mathbf{P}_{II}\mathbf{F}^\top+\mathbf{G}\mathbf{Q}_{IMU}\mathbf{G}^\top$ 数值积分,交叉块由状态转移阵 $\boldsymbol{\Phi}$ 搬运,相机块不变(历史位姿不随 IMU 动力学演化)。

<a id="sec-vio-msckf-clone"></a>
### 状态增广:stochastic cloning
每录一张新图,就由当前 IMU 位姿估计算出相机位姿估计 ${}^C_G\hat{\bar{\mathbf{q}}}={}^C_I\bar{\mathbf{q}}\otimes{}^I_G\hat{\bar{\mathbf{q}}}$、${}^G\hat{\mathbf{p}}_C={}^G\hat{\mathbf{p}}_I+\mathbf{C}_{\hat q}^\top{}^I\mathbf{p}_C$(外参已知),把它*追加*到状态,协方差相应增广:

<a id="eq-vio-msckf-clone"></a>

$$
\mathbf{P}_{k|k}\leftarrow\begin{bmatrix}\mathbf{I}_{6N+15}\\ \mathbf{J}\end{bmatrix}\mathbf{P}_{k|k}\begin{bmatrix}\mathbf{I}_{6N+15}\\ \mathbf{J}\end{bmatrix}^\top,
  \quad
  \mathbf{J}=\begin{bmatrix}\mathbf{C}({}^C_I\bar{\mathbf{q}})&\mathbf{0}_{3\times9}&\mathbf{0}_{3\times3}&\mathbf{0}_{3\times6N}\\ \lfloor\mathbf{C}_{\hat q}^\top{}^I\mathbf{p}_C\rfloor_\times&\mathbf{0}_{3\times9}&\mathbf{I}_3&\mathbf{0}_{3\times6N}\end{bmatrix}. \tag{7.29}
$$

这就是“stochastic cloning”:把当前相机位姿克隆进状态,并*正确传递*它与已有状态的相关性($\mathbf{J}$ 编码了相机位姿对 IMU 状态的依赖)。

> [!TIP]
> **洞见**
>
> MSCKF 把“多视图约束”转化为“被克隆的相机位姿之间的约束”。它不存特征,却存*一串历史相机位姿*;一个特征被这串位姿观测,就给出关于它们的约束。这与优化主线“窗内多关键帧”异曲同工——只是 MSCKF 把这些位姿放在 EKF 状态里、用一次更新消化约束,而不是反复迭代优化。

<a id="sec-vio-msckf-meas"></a>
### 多状态约束与零空间投影
现在到了 MSCKF 名字里那个“多状态约束”的核心。考虑单特征 $f_j$ 被 $M_j$ 个相机位姿($i\in\mathcal{S}_j$)观测,归一化像素观测 $\mathbf{z}_i^{(j)}=\tfrac{1}{{}^{C_i}Z_j}[{}^{C_i}X_j,{}^{C_i}Y_j]^\top+\mathbf{n}_i^{(j)}$。先用最小二乘三角化(逆深度参数化,[第 7.5.5 节](#sec-vio-msckf-tri))得特征全局位置估计 ${}^G\hat{\mathbf{p}}_{f_j}$,再算残差并对相机位姿与特征位置线性化,堆叠该特征全部 $M_j$ 观测:

<a id="eq-vio-msckf-stack"></a>

$$
\mathbf{r}^{(j)}\simeq\mathbf{H}_X^{(j)}\tilde{\mathbf{X}}+\mathbf{H}_f^{(j)}\,{}^G\tilde{\mathbf{p}}_{f_j}+\mathbf{n}^{(j)},
  \quad \mathbf{R}^{(j)}=\sigma_{im}^2\mathbf{I}_{2M_j}. \tag{7.30}
$$

麻烦在于 ${}^G\tilde{\mathbf{p}}_{f_j}$ 与状态误差 $\tilde{\mathbf{X}}$ *相关*(特征位置本就由状态估计算得),这不符合 EKF 标准形 $\mathbf{r}=\mathbf{H}\tilde{\mathbf{X}}+\text{noise}$,不能直接更新。MSCKF 的一招是把残差投到特征雅可比的左零空间,一举消去特征:

<a id="thm-vio-nullproj"></a>

> [!WARNING]
> **定理 7.7：零空间投影(MSCKF 的核心)**
>
> 设 $\mathbf{A}$ 的列张成 $\mathbf{H}_f^{(j)}$ 的*左零空间*($\mathbf{A}^\top\mathbf{H}_f^{(j)}=\mathbf{0}$,$\mathbf{A}$ 酉),把残差投到该零空间:
>
>
> <a id="eq-vio-nullproj"></a>
>
> $$
> \mathbf{r}_o^{(j)}=\mathbf{A}^\top(\mathbf{z}^{(j)}-\hat{\mathbf{z}}^{(j)})\simeq\mathbf{A}^\top\mathbf{H}_X^{(j)}\tilde{\mathbf{X}}+\mathbf{A}^\top\mathbf{n}^{(j)}=\mathbf{H}_o^{(j)}\tilde{\mathbf{X}}+\mathbf{n}_o^{(j)}. \tag{7.31}
> $$
>
>
> 因 $\mathbf{H}_f^{(j)}$($2M_j\times3$)满列秩,其左零空间维数为 $2M_j-3$,故 $\mathbf{r}_o^{(j)}$ 是 $(2M_j-3)$ 维、*与特征坐标误差无关*,可直接做 EKF 更新。$\mathbf{A}$ 无需显式构造,投影可用 Givens 旋转在 $O(M_j^2)$ 算得;因 $\mathbf{A}$ 酉,$\mathbf{n}_o^{(j)}$ 协方差仍 $\sigma_{im}^2\mathbf{I}_{2M_j-3}$。

> [!CAUTION]
> **陷阱：概念误区:以为 MSCKF “不用三角化特征”**
>
> **错误描述**:既然 MSCKF 不把特征放进状态,就以为它完全不需要特征的 $3$D 位置。 **现象/后果**:实现时跳过三角化、直接用观测构造残差,残差无意义、更新发散。 **根本原因**:MSCKF 不*长期维护*特征于状态,但每次更新前仍要*临时*三角化出 ${}^G\hat{\mathbf{p}}_{f_j}$ 来算预测观测与雅可比 $\mathbf{H}_f$;零空间投影正是把这个临时特征位置*消去*掉。 **正确做法**:先三角化([第 7.5.5 节](#sec-vio-msckf-tri))得 ${}^G\hat{\mathbf{p}}_{f_j}$,再算 $\mathbf{H}_X,\mathbf{H}_f$,再零空间投影消去特征。三角化是必需的中间步,不是可省的。

<a id="sec-vio-msckf-update"></a>
### QR 压缩与 EKF 更新
更新在两种时机触发:一个跟踪多帧的特征移出视野(最常见);或克隆位姿达上限 $N_{\max}$ 必须删旧位姿——删前用其全部特征约束做一次更新(删 $N_{\max}/3$ 个时间均匀分布的位姿,*总保留最旧位姿*因其基线大、信息多)。堆叠 $L$ 个特征的 $\mathbf{r}_o^{(j)},\mathbf{H}_o^{(j)}$ 得 $\mathbf{r}_o,\mathbf{H}_X$,维数 $d=\sum_j(2M_j-3)$ 可能很大($10$ 特征各 $10$ 位姿即 $d=170$)。对 $\mathbf{H}_X$ 做 QR 分解 $\mathbf{H}_X=[\mathbf{Q}_1\ \mathbf{Q}_2]\big[\begin{smallmatrix}\mathbf{T}_H\\ \mathbf{0}\end{smallmatrix}\big]$,$\mathbf{Q}_2^\top\mathbf{r}_o$ 全是噪声可弃,得压缩残差

<a id="eq-vio-msckf-qr"></a>

$$
\mathbf{r}_n=\mathbf{Q}_1^\top\mathbf{r}_o=\mathbf{T}_H\tilde{\mathbf{X}}+\mathbf{n}_n,
  \quad \mathbf{R}_n=\sigma_{im}^2\mathbf{I}_r. \tag{7.32}
$$

卡尔曼增益、状态校正、Joseph 形式协方差更新($\xi=6N+15$):

<a id="eq-vio-msckf-ekf"></a>

$$
\mathbf{K}=\mathbf{P}\mathbf{T}_H^\top(\mathbf{T}_H\mathbf{P}\mathbf{T}_H^\top+\mathbf{R}_n)^{-1},
  \quad \Delta\mathbf{X}=\mathbf{K}\mathbf{r}_n,
  \quad \mathbf{P}_{k+1|k+1}=(\mathbf{I}_\xi-\mathbf{K}\mathbf{T}_H)\mathbf{P}_{k+1|k}(\mathbf{I}_\xi-\mathbf{K}\mathbf{T}_H)^\top+\mathbf{K}\mathbf{R}_n\mathbf{K}^\top. \tag{7.33}
$$

<a id="sec-vio-msckf-tri"></a>
### 特征三角化
前面反复用到的“临时三角化”,做法是:以首次观测帧 $C_n$ 为参考,设特征在 $C_n$ 系坐标的逆深度参数化 $(\alpha,\beta,\rho)=(X/Z,Y/Z,1/Z)$,对每观测帧写重投影、组成非线性最小二乘 $\min_{\alpha,\beta,\rho}\sum_i\|\mathbf{z}_i^{(j)}-\hat{\mathbf{z}}_i^{(j)}(\alpha,\beta,\rho)\|^2$,高斯–牛顿求解,再恢复 ${}^G\hat{\mathbf{p}}_{f_j}={}^{C_n}_G\hat{\mathbf{C}}^\top\tfrac{1}{\rho}[\alpha,\beta,1]^\top+{}^G\hat{\mathbf{p}}_{C_n}$。逆深度参数化避免远特征的数值病态。至此可以把 MSCKF 的一个完整周期串起来:

<a id="alg-vio-msckf"></a>

> [!NOTE]
> **算法 7.1：MSCKF 一个周期**
>
> 1.  **传播**:用 IMU 测量积分 [式 (7.26)](#eq-vio-msckf-imu) 的状态、按 Lyapunov 方程传播 $\mathbf{P}_{II}$、用 $\boldsymbol{\Phi}$ 搬运交叉块。
>
> 2.  **增广**:录新图,按 [式 (7.29)](#eq-vio-msckf-clone) 克隆当前相机位姿进状态与协方差。
>
> 3.  **特征处理**:对“移出视野”或“因删位姿而需处理”的特征,三角化([第 7.5.5 节](#sec-vio-msckf-tri))得 ${}^G\hat{\mathbf{p}}_{f_j}$。
>
> 4.  **零空间投影**:对每特征算 [式 (7.31)](#eq-vio-nullproj) 的 $\mathbf{r}_o^{(j)},\mathbf{H}_o^{(j)}$,堆叠。
>
> 5.  **QR 压缩 $+$ 更新**:[式 (7.32)](#eq-vio-msckf-qr)、[式 (7.33)](#eq-vio-msckf-ekf) 算增益、校正状态、Joseph 更新协方差。
>
> 6.  **管理**:删除已处理特征对应的旧克隆位姿,保持 $N\le N_{\max}$。

> [!WARNING]
> **练习**
>
> 1.  (手推)证明 [式 (7.30)](#eq-vio-msckf-stack) 中 $\mathbf{H}_f^{(j)}$ 满列秩时其左零空间维数为 $2M_j-3$,并解释为什么这等于“$M_j$ 个观测对位姿提供的独立约束数”。
>
> 2.  (对比)MSCKF 用 Joseph 形式更新协方差([式 (7.33)](#eq-vio-msckf-ekf))而非简单的 $(\mathbf{I}-\mathbf{K}\mathbf{T}_H)\mathbf{P}$。结合 [《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md),说明 Joseph 形式在数值上的优势。

<a id="sec-vio-compare"></a>
## 两条主线对比
两条主线各推完了。现在把它们放回同一张桌子上比较——会发现一件出人意料的事:它们在最关键的一步上用的是*同一个*线性代数操作。

**零空间投影同源——两线的数学桥。** 优化主线里,Forster 的 structureless 视觉因子在每次高斯–牛顿迭代把视觉残差投到路标雅可比 $\mathbf{E}_l$ 的零空间:

<a id="eq-vio-structureless"></a>

$$
\sum_{l=1}^L\|\mathbf{Q}(\mathbf{F}_l\delta\mathbf{T}_{\mathcal{X}(l)}-\mathbf{b}_l)\|^2,
  \quad
  \mathbf{Q}\doteq\mathbf{I}-\mathbf{E}_l(\mathbf{E}_l^\top\mathbf{E}_l)^{-1}\mathbf{E}_l^\top. \tag{7.34}
$$

$\mathbf{Q}$ 是 $\mathbf{E}_l$ 的正交投影补——与 MSCKF 的 $\mathbf{A}^\top$($\mathbf{A}^\top\mathbf{H}_f=\mathbf{0}$)作用*完全相同*:都把“含位姿 $+$ 路标的大因子”化成“只含位姿的小因子”。这里写成 $(\mathbf{E}_l^\top\mathbf{E}_l)^{-1}$ 用到了与 MSCKF 侧 [定理 7.7](#thm-vio-nullproj) 同一个前提:$\mathbf{E}_l$ 必须*列满秩*。该路标只被两帧以下观测到、或所有观测视线几乎共线(视差极小)时,这个前提不成立,矩阵求逆会放大噪声甚至溢出。实现上不显式求这个逆,而是对 $\mathbf{E}_l$ 做 QR 或 SVD,直接取其左零空间的正交基作投影(与 MSCKF 用 Givens 旋转是同一手法),同时把秩亏的路标整条丢弃、不进因子图。

> [!TIP]
> **洞见**
>
> 这就是本章对比的本质:MSCKF 与 structureless BA 用同一步骤消去特征。差别只在*何时线性化*——MSCKF 一次性线性化后投影、*不再*重线性化特征的非线性测量(近似随时间变差);Forster/VINS *每次迭代都重做消元与重线性化*,故仍得 MAP 最优。“滤波 vs 优化”的根本权衡,就浓缩在“能否重线性化”这一点上。[表 7.5](#tab-vio-filter-vs-opt) 把这条权衡展开成一张对照表。

<a id="tab-vio-filter-vs-opt"></a>

*表 7.5：滤波(MSCKF)vs 优化(VINS/OKVIS)*

| 维度 | 滤波(MSCKF) | 优化(VINS/OKVIS) |
|:---|:---|:---|
| 原理 | EKF:IMU 传播、视觉更新;特征零空间边缘化 | 非线性最小二乘 BA;滑窗 $+$ 边缘化 |
| 再线性化 | 测量*一次性*线性化(处理前) | 窗内可*反复*重线性化 |
| 精度 | 大线性化误差风险、退化性能 | 误差更小 |
| 复杂度 | 与特征数*线性*(核心优势) | 高(迭代解非线性系统) |
| 一致性 | 标准 EKF 零空间维数错($3$ 而非 $4$) | 边缘化致线性化点固定 |
| 一致性修法 | FEJ / OC / 不变滤波 / SR-ISWF | FEJ(活动窗内仍重线性化) |
| 代表系统 | MSCKF、OpenVINS、SR-ISWF、R-VIO | VINS-Mono、OKVIS、Kimera、DM-VIO |

**一致性:两线共同的难题。** 一致性问题两条主线都逃不掉,根子是同一个([第 7.4.3 节](#sec-vio-fej) 已在优化侧见过一次):标准 EKF 在当前估计点线性化,其线性化系统的不可观子空间*只有 $3$ 维*(而非真实的 $4$ 维,[定理 7.3](#thm-vio-4dof)),于是从测量里获取*不存在*的信息,导致不一致——协方差过小、误差变大、发散。修法自成一个谱系:**FEJ**(所有涉及某变量的雅可比在其首次估计处求,保持零空间维数,两线通用);**OC**(observability-constrained,显式约束线性化系统具正确可观性);**R-VIO**(机器人中心化表述,*不依赖*线性化点即保持正确可观性);**(右)不变卡尔曼滤波**(用群结构改善一致性,正是 [第 7.2.2 节](#subsec-vio-se23-unify) 群仿射的应用)。

**VIO 与 VI-SLAM。** 最后区分两个易混的名字。VIO(MSCKF、VINS 局部)*不*把特征长期放入状态,是里程计(dead reckoning),误差可能*无界*增长,除非用全局信息(GPS/先验地图)或回环;VI-SLAM 把特征与位姿一起放入状态联合估计、易纳回环,但“误差有界”不是它的无条件性质:只有当机器人*确实重访*已建图区域、回环*被检出*、数据关联*正确*、并且激励足以维持尺度与偏置可观时,回环约束才会把累积误差拉回;一直走直线不回头的轨迹,VI-SLAM 的误差同样无界增长,而一次错误关联的回环还会把整条轨迹拽歪。代价是复杂度高。多数系统折中用两线程:局部窗优化少量关键帧(限短期漂移)$+$ 后台长期稀疏位姿图含回环(长期一致),VINS-Mono 即如此([第 7.4.4 节](#sec-vio-opt-loop))。[表 7.6](#tab-vio-performance) 汇总几个常被引用的性能锚点,帮助建立数量级的直觉。

<a id="tab-vio-performance"></a>

*表 7.6：VIO 系统性能锚点*

| 指标 | 数值 | 出处/场景 |
|:---|:---|:---|
| 好 VIO 漂移 | $<1\%$ 行进距离(可低至 $0.1\%$) | 一般 |
| FEJ-WBA-VINS | ATE $\approx2.05^\circ/21.2\,$m($0.18\%$) | KAIST seq38,$11.42\,$km 无回环 |
| VINS-Mono 无人机 | $61.97\,$m 后漂移 $0.18\,$m | 室内八字回环 |
| 连续局部加速度模型 | VIO 精度 $+5\%$ | EuRoC |
| 连续旋转预积分 | 精度 $\ge1$ 个数量级 | 对比标准离散预积分 |
| VR 延迟要求 | $10$–$50\,$ms(Quest 3 刷新 $72$–$120\,$Hz) | AR/VR |

> [!WARNING]
> **练习**
>
> 1.  (手推)证明 [式 (7.34)](#eq-vio-structureless) 的 $\mathbf{Q}=\mathbf{I}-\mathbf{E}(\mathbf{E}^\top\mathbf{E})^{-1}\mathbf{E}^\top$ 满足 $\mathbf{Q}\mathbf{E}=\mathbf{0}$ 且 $\mathbf{Q}^2=\mathbf{Q}=\mathbf{Q}^\top$(正交投影),并说明它与 MSCKF 的 $\mathbf{A}^\top$ 投影到同一子空间。
>
> 2.  (对比)给一个具体场景,说明“一次性线性化”(MSCKF)相对“可重线性化”(优化)在大初值误差下会怎样退化。

<a id="sec-vio-init"></a>
## 初始化
两条主线都默认手里已经有一个像样的初值——尺度、重力方向、速度、偏置。可 VIO 冷启动时这些全是未知的。[第 7.1.1 节](#sec-vio-coupling) 的 pitfall 已经点明:紧耦合的高精度建立在良好初值之上,冷启动直接紧耦合会陷局部极小或发散;[第 7.3.3 节](#sec-vio-degenerate) 又证明单目尺度不直接可观。所以初始化是单目 VIO 最脆弱的环节,得单独设计一个鲁棒过程。核心思路正是那条 pitfall 给的药方——**松耦合自举**:先用纯视觉 SfM(它有“相对运动法可自举”的好性质)拿到一条*上尺度*的轨迹与地图,再把度量的 IMU 预积分与它对齐,粗恢复尺度、重力、速度乃至偏置,足以点燃紧耦合估计器。

<a id="alg-vio-init"></a>

> [!NOTE]
> **算法 7.2：VINS-Mono 初始化流程**
>
> 1.  **滑窗纯视觉 SfM**:五点法恢复两帧相对位姿、任意设尺度三角化、PnP 估其余帧、全局 BA,得 $c_0$ 参考系下所有帧位姿与特征。
>
> 2.  **陀螺偏置标定**:用视觉相对旋转与预积分旋转的一致性,线性最小二乘解 $\delta\mathbf{b}_w$,重传播预积分。
>
> 3.  **速度/重力/尺度初始化**:线性最小二乘解每帧速度、$c_0$ 系重力、尺度 $s$。
>
> 4.  **重力精化**:约束重力幅值,在切平面迭代精化到 $2$-DOF。
>
> 5.  **完成**:把重力旋到 $z$ 轴得 world 系,所有量旋到 world、平移按 $s$ 缩放到度量,送入紧耦合 VIO。

<a id="sec-vio-init-sfm"></a>
### 纯视觉 SfM 与陀螺偏置标定
维护一个有界滑窗:若最新帧与先前帧稳定跟踪($>30$ 特征)且视差足够($>20$ 旋转补偿像素),用五点法恢复两帧相对旋转与上尺度平移、任意设尺度三角化、PnP 估窗内其余帧、全局 BA 收尾。设第一相机系 $c_0$ 为 SfM 参考系。给一个粗略外参 $(\mathbf{p}^b_c,\mathbf{q}^b_c)$,把位姿从相机系转到 body 系:

<a id="eq-vio-init-cam2body"></a>

$$
\mathbf{q}^{c_0}_{b_k}=\mathbf{q}^{c_0}_{c_k}\otimes(\mathbf{q}^b_c)^{-1},
  \qquad
  s\,\bar{\mathbf{p}}^{c_0}_{b_k}=s\,\bar{\mathbf{p}}^{c_0}_{c_k}-\mathbf{R}^{c_0}_{b_k}\mathbf{p}^b_c, \tag{7.35}
$$

$s$ 是把视觉结构对齐到度量的尺度——求出它是初始化成功的关键。陀螺偏置怎么标?窗内两连续帧的视觉相对旋转 $(\mathbf{q}^{c_0}_{b_{k+1}})^{-1}\otimes\mathbf{q}^{c_0}_{b_k}$ 应与预积分旋转 $\boldsymbol{\gamma}^{b_k}_{b_{k+1}}$ 抵消为单位四元数。把预积分对陀螺偏置线性化,最小化

<a id="eq-vio-init-gyro"></a>

$$
\min_{\delta\mathbf{b}_w}\sum_{k\in\mathcal{B}}\big\|(\mathbf{q}^{c_0}_{b_{k+1}})^{-1}\otimes\mathbf{q}^{c_0}_{b_k}\otimes\boldsymbol{\gamma}^{b_k}_{b_{k+1}}\big\|^2,
  \quad
  \boldsymbol{\gamma}^{b_k}_{b_{k+1}}\approx\hat{\boldsymbol{\gamma}}^{b_k}_{b_{k+1}}\otimes\begin{bmatrix}1\\ \tfrac12\mathbf{J}^\gamma_{b_w}\delta\mathbf{b}_w\end{bmatrix}. \tag{7.36}
$$

取四元数虚部的二倍为残差,在 $\delta\mathbf{b}_w=\mathbf{0}$ 处线性化得 $\mathbf{r}+\mathbf{J}^\gamma_{b_w}\delta\mathbf{b}_w$(其中 $\mathbf{r}=2[(\mathbf{q}^{c_0}_{b_{k+1}})^{-1}\otimes\mathbf{q}^{c_0}_{b_k}\otimes\hat{\boldsymbol{\gamma}}^{b_k}_{b_{k+1}}]_{xyz}$,小残差时 $\mathbf{q}\otimes[1;\mathbf{u}]$ 的虚部约为原虚部加 $\mathbf{u}$),最小化其平方和即得正规方程 $\sum_k\mathbf{J}^\gamma_{b_w}{}^\top\mathbf{J}^\gamma_{b_w}\,\delta\mathbf{b}_w=-\sum_k\mathbf{J}^\gamma_{b_w}{}^\top\mathbf{r}$。[^2]解出 $\delta\mathbf{b}_w$ 后用新陀螺偏置*重传播*所有预积分量。

<a id="sec-vio-init-vgs"></a>
### 速度、重力、尺度与重力精化
陀螺偏置定后,待估状态 $\mathcal{X}_I=[\mathbf{v}^{b_0}_{b_0},\dots,\mathbf{v}^{b_n}_{b_n},\mathbf{g}^{c_0},s]$。由 [式 (7.8)](#eq-vio-vins-preint) 写两连续帧关系、联立 [式 (7.35)](#eq-vio-init-cam2body),得一个*线性*测量模型 $\hat{\mathbf{z}}^{b_k}_{b_{k+1}}=\mathbf{H}^{b_k}_{b_{k+1}}\mathcal{X}_I+\mathbf{n}^{b_k}_{b_{k+1}}$,其中

<a id="eq-vio-init-z"></a>

$$
\hat{\mathbf{z}}^{b_k}_{b_{k+1}}=\begin{bmatrix}\hat{\boldsymbol{\alpha}}^{b_k}_{b_{k+1}}-\mathbf{p}^b_c+\mathbf{R}^{b_k}_{c_0}\mathbf{R}^{c_0}_{b_{k+1}}\mathbf{p}^b_c\\ \hat{\boldsymbol{\beta}}^{b_k}_{b_{k+1}}\end{bmatrix}, \tag{7.37}
$$

<a id="eq-vio-init-H"></a>

$$
\mathbf{H}^{b_k}_{b_{k+1}}=\begin{bmatrix}
  -\mathbf{I}\Delta t_k&\mathbf{0}&-\tfrac12\mathbf{R}^{b_k}_{c_0}\Delta t_k^2&\mathbf{R}^{b_k}_{c_0}(\bar{\mathbf{p}}^{c_0}_{c_{k+1}}-\bar{\mathbf{p}}^{c_0}_{c_k})\\
  -\mathbf{I}&\mathbf{R}^{b_k}_{c_0}\mathbf{R}^{c_0}_{b_{k+1}}&-\mathbf{R}^{b_k}_{c_0}\Delta t_k&\mathbf{0}
  \end{bmatrix}, \tag{7.38}
$$

四列块对应 $[\mathbf{v}^{b_k}_{b_k},\mathbf{v}^{b_{k+1}}_{b_{k+1}},\mathbf{g}^{c_0},s]$。重力列的负号来自本书 $\mathbf{g}^w=[0,0,-9.81]^\top$ 的约定,与 [式 (7.12)](#eq-vio-vins-residual) 前两行重力项的符号一致;VINS 源码取 $\mathbf{G}=[0,0,+9.81]^\top$,所以源码里这两块是正号。求解线性最小二乘 $\min_{\mathcal{X}_I}\sum_k\|\hat{\mathbf{z}}^{b_k}_{b_{k+1}}-\mathbf{H}^{b_k}_{b_{k+1}}\mathcal{X}_I\|^2$ 即得每帧速度、$c_0$ 系重力与尺度 $s$。此步*初始忽略加速度计偏置*——因加计偏置与重力耦合、重力幅值远大于平台动力学、初始化窗又短,加计偏置难观测(这与 [表 7.4](#tab-vio-degenerate) 一致),留给在线阶段再标。

重力幅值已知,重力只剩 $2$-DOF。在切平面用两变量重参数化 $\mathbf{g}=g\cdot\hat{\bar{\mathbf{g}}}+w_1\mathbf{b}_1+w_2\mathbf{b}_2$($g\approx9.81$,$\hat{\bar{\mathbf{g}}}$ 为重力方向单位向量),把 [式 (7.37)](#eq-vio-init-z) 里的 $\mathbf{g}$ 替换后连同其他状态一起解 $w_1,w_2$,迭代到收敛。切平面基由叉积构造:

<a id="eq-vio-init-tangent"></a>

$$
\mathbf{b}_1=\mathrm{normalize}\big(\hat{\bar{\mathbf{g}}}\times\mathbf{e}\big),
  \quad
  \mathbf{b}_2=\hat{\bar{\mathbf{g}}}\times\mathbf{b}_1,
  \quad
  \mathbf{e}=\begin{cases}[1,0,0]^\top,&\hat{\bar{\mathbf{g}}}\neq[1,0,0]^\top\\ [0,0,1]^\top,&\text{否则}\end{cases} \tag{7.39}
$$

精化后把重力旋到 $z$ 轴得 $\mathbf{q}^w_{c_0}$,所有量旋到 world、平移按 $s$ 缩放到度量,初始化完成。

> [!CAUTION]
> **陷阱：思维陷阱:在静止或匀速下尝试初始化**
>
> **错误描述**:为求“稳定”,在机器人静止或匀速直线时启动 VIO 初始化。 **现象/后果**:[式 (7.38)](#eq-vio-init-H) 的尺度列与重力列退化、$\mathbf{H}^\top\mathbf{H}$ 接近奇异,解出的尺度 $s$ 极不可靠,初始化频繁失败或给出错误尺度。 **根本原因**:[表 7.4](#tab-vio-degenerate) 表明常加速度(含静止、匀速)下尺度不可观;尺度的可观性依赖加速度的*变化*激励。 **正确做法**:等待含旋转与加速度变化的运动再初始化;实现“激励充分性检查”(如预积分速度增量方差、视差是否足够),不足则继续等待而非强行求解。

> [!WARNING]
> **练习**
>
> 1.  (手推)由 [式 (7.8)](#eq-vio-vins-preint) 的 $\boldsymbol{\alpha},\boldsymbol{\beta}$ 定义与 [式 (7.35)](#eq-vio-init-cam2body),推导 [式 (7.38)](#eq-vio-init-H) 的速度/重力/尺度块(逐列对应)。
>
> 2.  (跨章综合)结合 [第 5 章](05_视觉里程计.md) 的五点法与本节:写出从“两帧图像”到“度量尺度 VIO 初值”的完整数据流,标出每步用了哪类测量(纯视觉/IMU)。

<a id="sec-vio-calib"></a>
## 外参标定与时间同步
初始化解决了“状态从哪起步”,还有两样系统落地绕不开的标定问题,一并在这里交代——它们不属于任何一条主线,却是两条主线都默默依赖的前提。第一样是**外参**:相机相对 IMU 的固定位姿。[定义 7.3](#def-vio-state) 的状态向量里那个 $\mathbf{x}^b_c$ 就是它。两类标定法:*离线*标定(部署前用标定靶、已知运动或环境先验,更准但繁琐、需专门设备);*在线*标定(把外参作为状态的一部分一起估计,如 VINS 那样,能适应系统变化、无需重标,但可能不如离线准、甚至使问题病态)。

第二样是**时间同步**。相机与 IMU 的时间戳若没对齐,会给轨迹带来显著误差。可选:*硬件*触发(公共时钟信号,最准但不总可行);*传感器内置*同步(如 PTP 经以太网);*时间戳后处理对齐*(较弱);*把时间偏移 $t_d$ 作为状态在线估计*(无法硬件同步时的后备手段)。

> [!CAUTION]
> **陷阱：编程陷阱:忽略相机与 IMU 的时间偏移**
>
> **错误描述**:直接用各传感器自带时间戳,假设相机曝光时刻与 IMU 采样时刻精确对齐。 **现象/后果**:在快速运动段轨迹系统性弯曲、ATE 偏大,benchmark 指标被时间偏移污染,且“越快越偏”难以归因。 **根本原因**:相机时间戳常对应“图像传输完成”而非“曝光中点”,与 IMU 存在毫秒级固定偏移 $t_d$;运动越快,同一 $t_d$ 引起的空间错位($\approx v\cdot t_d$)越大。 **正确做法**:标定或在线估计 $t_d$,把视觉残差的相机位姿用 $t_d$ 处的 IMU 插值位姿表示;或用硬件触发同步。

<a id="sec-vio-orbslam3"></a>
## ORB-SLAM3:把零件装成系统(选读)
前面几节给的是 VIO 的*算法零件*:预积分因子、可观性、优化主线、滤波主线、初始化理论。本节换一个视角,看一个把这些零件装成*完整产品*的代表——ORB-SLAM3。它在 ORB-SLAM2 的三线程视觉 SLAM([第 17.9 节](17_设计一个视觉SLAM系统.md#sec-sys-orbslam))之上,新增了三件本书别处未覆盖的*系统级*能力:把通用三段式初始化改造成放在局部建图子线程、不阻塞跟踪、用因子图分阶段递进的 MAP 初始化;IMU 模式下的*跟踪状态机*(短/长丢失二态、IMU 预测找回);以及 **Atlas 多地图**与**地图融合**——把“跟丢就新建子图、再相遇就缝合”做成一等公民。本节只讲这三件系统级差异,凡涉及前文已给出的残差/雅可比/线性解,一律直接取用其结论。这一节属*系统工程*性质,想先掌握算法主干的读者可跳过,不影响后续。

> [!TIP]
> **洞见**
>
> ORB-SLAM3 三大系统级创新各自回答一个“为什么”:MAP 初始化把 [第 7.7 节](#sec-vio-init) 的“一次性松耦合自举”升级为*随时间递进精化*(先快后准、且不卡住实时跟踪);跟踪状态机回答“跟丢的几秒里该信谁”(短丢信 IMU、长丢认输);Atlas $+$ 融合回答“认输之后怎么办”(不报错退出,而是另起一张图、待回到旧区域再缝合)。三者合力,把 VIO 从“一条会断的里程计”变成“一个跌倒能爬起来的系统”。

<a id="sec-vio-orbslam3-init"></a>
### MAP 三阶段初始化:局部建图线程内的工程编排
[第 7.7 节](#sec-vio-init) 的 VINS-Mono 式初始化与本节互为印证:二者都先用纯视觉拿到*上尺度*结构、再与 IMU 对齐恢复尺度/重力/速度。差异*不在理论本体*、而在*系统编排*——ORB-SLAM3 把整个初始化放进局部建图子线程,用一组因子图([图 7.2](#fig-vio-orbslam3-init))拆成四个*随时间递进*的阶段,全程不阻塞跟踪线程的实时性。冷启动时尺度、重力方向、偏置都未知,强行一次性联合优化既慢又易陷局部极小;它的思路是先用最便宜的视觉自举、再逐步把惯性参数估准:跟踪线程始终以高帧率跑,初始化在后台推进,每完成一个阶段就把更准的尺度/重力/偏置*反馈*给系统。这样既保证实时位姿输出不中断,又让惯性参数随时间收敛到高精度。

<a id="fig-vio-orbslam3-init"></a>

![图 7.2](assets/fig_vio_orbslam3_init.svg)

*图 7.2：ORB-SLAM3 的 MAP 式 IMU 初始化四阶段。从纯视觉到纯惯性到联合再到精化,惯性参数随时间递进收敛;阶段标志位标在上方。整个过程在局部建图子线程完成,不阻塞跟踪。*

**阶段 (a):纯视觉 MAP。** 纯视觉单目 SLAM 用运动恢复结构完成地图初始化,以较高频率($4$–$10\,$Hz)插关键帧;因帧间时间短、预积分不确定度小,约 $2\,$s 内即得一张由 $10$ 个关键帧与数百地图点构成的地图。*此时尺度仍未知*,因子图 [图 7.2](#fig-vio-orbslam3-init)(a) 只有重投影项。其位姿精度高(视觉不确定度远小于纯惯性),故下一步可*把视觉轨迹当常量*、只解惯性量。

**阶段 (b):纯惯性 MAP(固定轨迹,显式解尺度)。** 这是初始化最关键的一步:*不*直接做视觉惯性联合优化(无良好尺度初值时易陷局部极小),而是*固定阶段 (a) 的视觉轨迹*、只优化惯性变量

<a id="eq-vio-orbslam3-inertial-state"></a>

$$
\mathcal{X}_k=\{s,\ \mathbf{R}_{wg},\ \mathbf{b},\ \bar{\mathbf{v}}_{0:k}\}, \tag{7.40}
$$

其中 $s$ 是纯视觉地图的*尺度因子*、$\mathbf{b}=(\mathbf{b}^a,\mathbf{b}^g)$ 是两偏置、$\mathbf{R}_{wg}\in\mathrm{SO}(3)$ 是*重力方向*(世界系重力 $\mathbf{g}=\mathbf{R}_{wg}\mathbf{g}_I$,$\mathbf{g}_I=(0,0,G)^\top$、$G$ 为重力幅值)、$\bar{\mathbf{v}}_{0:k}$ 是各关键帧*不含尺度*的速度(真实速度 $\mathbf{v}=s\bar{\mathbf{v}}$、真实位置 $\mathbf{p}=s\bar{\mathbf{p}}$)。把尺度与偏置写成*显式独立变量*(而非藏在别的量里间接优化),收敛远快。优化中重力方向与尺度保号更新:

<a id="eq-vio-orbslam3-grav-update"></a>

$$
\mathbf{R}_{wg}^{\text{new}}=\mathbf{R}_{wg}^{\text{old}}\,\mathrm{Exp}(\delta\alpha_g,\delta\beta_g,0),
  \qquad
  s^{\text{new}}=s^{\text{old}}\exp(\delta s), \tag{7.41}
$$

$\mathrm{Exp}$ 的第三分量恒为 $0$——重力只有 $2$-DOF(绕重力轴的 yaw 不可观,正是 [定理 7.3](#thm-vio-4dof)),$\exp(\delta s)$ 则保尺度恒正。此步只优化*惯性残差*,直接复用预积分推导(带尺度信息):

<a id="eq-vio-orbslam3-inertial-res"></a>

$$
\begin{aligned}
  \mathbf{r}_{\Delta\mathbf{R}_{ij}}&=\mathrm{Log}\big[(\Delta\tilde{\mathbf{R}}_{ij}\,\mathrm{Exp}(\tfrac{\partial\Delta\tilde{\mathbf{R}}_{ij}}{\partial\mathbf{b}^g}\delta\mathbf{b}^g_i))^\top\mathbf{R}_{wi}^\top\mathbf{R}_{wj}\big],\\
  \mathbf{r}_{\Delta\mathbf{v}_{ij}}&=\mathbf{R}_{wi}^\top(s\bar{\mathbf{v}}_{wj}-s\bar{\mathbf{v}}_{wi}-\mathbf{R}_{wg}\mathbf{g}_I\Delta t_{ij})-\Delta\hat{\mathbf{v}}_{ij},\\
  \mathbf{r}_{\Delta\mathbf{p}_{ij}}&=\mathbf{R}_{wi}^\top(s\bar{\mathbf{p}}_{wj}-s\bar{\mathbf{p}}_{wi}-s\bar{\mathbf{v}}_{wi}\Delta t_{ij}-\tfrac12\mathbf{R}_{wg}\mathbf{g}_I\Delta t_{ij}^2)-\Delta\hat{\mathbf{p}}_{ij},
\end{aligned} \tag{7.42}
$$

$\Delta\hat{\mathbf{v}}_{ij},\Delta\hat{\mathbf{p}}_{ij}$ 是偏置一阶修正([式 (7.5)](#eq-vio-bias-corr))后的预积分测量。对应因子图 [图 7.2](#fig-vio-orbslam3-init)(b):惯性残差 $+$ 偏置随机游走 $+$ 先验,轨迹固定不优化。*初始化阶段须注入传感器先验*(信息矩阵系数 $\text{priorG},\text{priorA}$),否则惯性量约束不足会给出不可预测的错误——与 [第 7.7 节](#sec-vio-init)“短窗低激励下加计偏置难观测”同源。解完用 $s$ 把视觉地图缩放到真实尺度、把世界系 $z$ 轴转到与重力对齐,并用最新惯性参数*重传播*预积分。

**阶段 (c) 与 (d):联合调优与尺度精化。** 有了 (b) 的良好初值,再做*视觉惯性联合优化*(因子图 [图 7.2](#fig-vio-orbslam3-init)(c),重投影 $+$ 惯性 $+$ 偏置游走全开):EuRoC 上 $2\,$s 内轨迹误差即 $\le 5\%$,初始化后 $5$–$15\,$s 再跑一次全 BA、误差收敛到约 $1\%$。此外,某些低激励运动下惯性参数收敛慢,故加一道*尺度精化*(阶段 (d),仅单目):只优化尺度与重力方向两参数、其余固定,每 $10\,$s 跑一次,直到地图超 $100$ 关键帧或超 $75\,$s。四阶段的标志位与产物汇总在 [表 7.7](#tab-vio-orbslam3-init)。

<a id="tab-vio-orbslam3-init"></a>

*表 7.7：ORB-SLAM3 IMU 初始化的阶段标志与产物*

| 阶段 | 标志位 | 优化什么 | 触发/收尾 |
|:---|:---|:---|:---|
| \(a\) 纯视觉 MAP | — | 重投影(尺度固定) | $\ge 10$ KF 且时间跨度 $\ge 2\,$s |
| \(b\) 纯惯性 MAP | `mbImuInitialized` | $s,\mathbf{R}_{wg},\mathbf{b},\bar{\mathbf{v}}$(轨迹固定) | 快速初始化、尽快用 IMU 跟踪 |
| \(c\) 联合 MAP | `mbIMU_BA1` | 重投影 $+$ 惯性 $+$ 偏置 | 累计 $>5\,$s:短时修正 IMU |
| (c$'$) 联合全 BA | `mbIMU_BA2` | 同上(再精化) | 累计 $>15\,$s:保证高精度 |
| \(d\) 尺度精化 | — | 仅 $s,\mathbf{R}_{wg}$ | 每 $10\,$s,至 $100$ KF / $75\,$s 收尾 |

> [!TIP]
> **洞见**
>
> 对比 [第 7.7 节](#sec-vio-init):VINS-Mono 把初始化当成“一次性、做完即用”的开关;ORB-SLAM3 把它当成“随系统运行持续精化”的*过程*——(b) 提供能用的粗解(几秒)、(c)/(c$'$) 提供准解(十几秒)、(d) 应对低激励(一分多钟)。代价是更复杂的状态机(三个标志位 $+$ 计时),换来的是“边跑边校准”而非“校准好才敢跑”。双目惯性模式则*固定尺度* $s\!=\!1$、把 $s$ 从优化变量删去(双目本身有度量基线),加速收敛——这也回应了 [第 7.3.3 节](#sec-vio-degenerate):双目天然不受单目尺度退化之苦。

<a id="sec-vio-orbslam3-track"></a>
### IMU 模式的跟踪状态机:短/长丢失
ORB-SLAM3 的跟踪线程主体仍是 ORB-SLAM2 的两阶段结构(先由参考关键帧/恒速模型/重定位之一拿到粗位姿,再用局部地图精化,[第 17.9 节](17_设计一个视觉SLAM系统.md#sec-sys-orbslam))。引入 IMU 后最重要的变化,是把“跟踪丢失”从一个状态*细分为两个*:

`RECENTLY_LOST`(短期丢失)  
IMU 模式下,当前地图关键帧数 $>10$ 且丢失时间 $<5\,$s。此时*先用 IMU 预积分预测一个粗位姿*,再在更大的图像窗口里投影匹配、视觉惯性联合优化找回。这是 IMU“桥接相机短暂失明”能力([第 7.1 节](#sec-vio-problem) 的互补性)的直接兑现。

`LOST`(长期丢失)  
短期丢失超 $5\,$s 仍未找回,或纯视觉模式重定位失败。进入此态即*认输*——触发 Atlas *新建地图*([第 7.9.3 节](#sec-vio-atlas))。

这两个状态在“参考关键帧跟踪与恒速模型跟踪*都*失败”时设置:若距上次重定位不到 $1\,$s 且为 IMU 模式,标 `LOST`(积累的 IMU 太少,预测不可靠);否则若地图关键帧 $>10$ 标 `RECENTLY_LOST`,记下丢失时刻待 IMU 挽救。有了 IMU,成功跟踪的门槛也被系统性放宽:用 `PredictStateIMU()` 给当前帧初值代替纯恒速外推;局部地图跟踪从只优化位姿改为联合优化位姿/速度/偏置;内点判定阈值从纯视觉的 $>30$ 放宽到 IMU 模式下 $\ge 15$、`RECENTLY_LOST` 态 $\ge 10$;重定位求位姿的 EPnP(至少 $4$ 对点、只为标定针孔模型推导)换成 **MLPnP**(至少 $6$ 对点,把相机投影模型解耦、对针孔/鱼眼任意标定模型都适用)——这正是 ORB-SLAM3 能同时支持针孔与鱼眼镜头的一块基石。[表 7.8](#tab-vio-track-states) 对照两代的跟踪状态。

<a id="tab-vio-track-states"></a>

*表 7.8：跟踪状态:ORB-SLAM2 vs ORB-SLAM3*

| 状态 | ORB-SLAM2 | ORB-SLAM3 |
|:---|:---|:---|
| `OK` | 正常跟踪 | 正常跟踪(IMU 模式判定门槛更松) |
| `RECENTLY_LOST` | ——(无) | IMU 模式:KF$>10$ 且丢失 $<5\,$s,用 IMU 预测找回 |
| `LOST` | 重定位失败即丢 | IMU 模式丢 $>5\,$s / 纯视觉重定位失败 $\to$ 新建地图 |

> [!CAUTION]
> **陷阱：概念误区:把 `RECENTLY_LOST` 当成“快要丢了”的预警**
>
> **错误描述**:望文生义,以为 `RECENTLY_LOST` 是“即将丢失”的中间预警态,跟踪其实还在正常进行。 **现象/后果**:误以为此态下视觉仍在工作,调试时忽略 IMU 预测路径,找不到“轨迹在丢失段是怎么续上的”。 **根本原因**:`RECENTLY_LOST` 是*已经丢了*(参考关键帧与恒速模型跟踪都失败)、但*还在抢救*的状态——视觉已经接不上,靠 IMU 预积分预测位姿、在大窗口里再试图重新匹配。能救回则回 `OK`,超 $5\,$s 救不回才真正 `LOST`。 **正确做法**:把它理解为“IMU 接管的抢救窗口”:纯视觉模式根本没有这个态(无 IMU 可抢救),只有 IMU 模式且地图够成熟(KF$>10$)才启用。

<a id="sec-vio-atlas"></a>
### 多地图系统 Atlas
传统单地图 VIO 一旦跟踪丢失且重定位失败,要么报错退出、要么把错误位姿强行加入优化(污染整条轨迹)。ORB-SLAM3 的 **Atlas(地图集)**换了个思路:*跟丢就把当前地图冻结为“非活跃”、另建一张“活跃”地图继续跑*,待日后回到旧区域、检测到共同区域时再把两图*融合*。宁可暂时分成多张子图,也不让一次坏闭环毁掉整条全局轨迹。

<a id="def-vio-atlas"></a>

> [!TIP]
> **定义 7.4：Atlas 多地图**
>
> Atlas 是一组*不连续*子地图的集合,外加一个*所有子图共享*的 DBoW2 关键帧数据库(视觉字典 $+$ 识别数据库),以保证跨子图的位置识别效率。每张子图各有自己的关键帧、地图点、共视图与生成树([第 17.9 节](17_设计一个视觉SLAM系统.md#sec-sys-orbslam)),参考帧固定为其第一帧。按状态分两类:*活跃地图*——当前视频流正在更新、跟踪线程用于定位的地图,系统中*始终恰有一张*;*非活跃地图*——其余子图,数目随运行动态增减。跟丢时活跃地图被冻结为非活跃、新建一张活跃地图;融合时非活跃地图并入活跃地图。

<a id="fig-vio-atlas"></a>

![图 7.3](assets/fig_vio_atlas.svg)

*图 7.3：Atlas 地图集结构:所有子图共享一个 DBoW2 关键帧数据库;活跃地图恒为一张,非活跃地图数目动态变化。*

Atlas 对精度与鲁棒性的提升很显著:EuRoC 上 ORB-SLAM3 的单目惯性精度约为 VINS-Mono 的 $2.6$ 倍(单段运行),多段运行更达 $3.2$ 倍。[表 7.9](#tab-vio-multimap) 给出量化对比——覆盖率(成功定位帧数占比)从单地图基线的 $10\%$–$15\%$ 提到 $70\%$–$90\%$。新建地图的时机要拿捏(太频繁伤效率、太保守伤鲁棒),三种情形触发:系统启动(地图集为空);跟踪线程时间戳异常(颠倒或跳变 $>1\,$s,数据流出错);跟踪丢失(`LOST`)时,若当前地图关键帧 $<10$ 直接重置丢弃,否则冻结为非活跃、另建新图。

<a id="tab-vio-multimap"></a>

*表 7.9：多地图量化收益:EuRoC 上多地图 vs 单地图(数据自 ORBSLAM-Atlas,纯视觉单目,$5$ 次中位数;该机制即 ORB-SLAM3 之 Atlas 前身)*

<table>
<thead>
<tr>
<th style="text-align: left;"></th>
<th colspan="3" style="text-align: center;">ORBSLAM-Atlas 多地图</th>
<th colspan="3" style="text-align: center;">ORB-SLAM 单地图</th>
</tr>
</thead>
<tbody>
<tr>
<td style="text-align: left;"><span>2-4</span>(lr)<span>5-7</span> EuRoC 序列</td>
<td style="text-align: center;">ATE/m</td>
<td style="text-align: center;">覆盖率/%</td>
<td style="text-align: center;">地图数</td>
<td style="text-align: center;">ATE/m</td>
<td style="text-align: center;">覆盖率/%</td>
<td style="text-align: center;">地图数</td>
</tr>
<tr>
<td style="text-align: left;">V1_03</td>
<td style="text-align: center;">0.106</td>
<td style="text-align: center;">90.74</td>
<td style="text-align: center;">2</td>
<td style="text-align: center;">0.132</td>
<td style="text-align: center;">10.32</td>
<td style="text-align: center;">1</td>
</tr>
<tr>
<td style="text-align: left;">V2_03</td>
<td style="text-align: center;">0.093</td>
<td style="text-align: center;">70.74</td>
<td style="text-align: center;">2</td>
<td style="text-align: center;">0.146</td>
<td style="text-align: center;">15.71</td>
<td style="text-align: center;">1</td>
</tr>
</tbody>
</table>

> [!TIP]
> **洞见**
>
> Atlas 的关键不是“能存多张图”,而是把*失败局部化*:单地图系统里一次跟丢/坏闭环会污染*整条*轨迹,多地图系统把它*隔离*在一张子图里,其余子图毫发无损,等条件好了再融合。这与 [第 7.4 节](#sec-vio-opt) 滑窗边缘化“有界计算量”的思路互补——边缘化管*时间*维度的有界,Atlas 管*失败*维度的隔离。代价是引入了“多图管理 $+$ 融合”这套额外机制。

<a id="sec-vio-merge-detect"></a>
### 检测共同区域与地图融合
ORB-SLAM2 的闭环([第 6 章](06_回环检测.md))只在*单一*地图内找回环帧。ORB-SLAM3 把这一步推广为**检测共同区域**:在闭环及地图融合线程里,先找当前活跃地图关键帧 $K_a$ 的候选帧 $K_m$,再按 $K_m$ 所属地图分流——来自当前活跃地图则做**闭环**(同 [第 6 章](06_回环检测.md) 的回环矫正),来自非活跃子图则做**地图融合**,同时检到二者则优先融合。验证方式也变了:ORB-SLAM2 要求时序上连续 $3$ 次成功(须等 $3$ 个新关键帧),牺牲召回率换精度;ORB-SLAM3 改用“先共视几何、后时序几何”的两步校验,理想情况下不必等新关键帧,召回率与精度都升([表 7.10](#tab-vio-commonregion))。

<a id="tab-vio-commonregion"></a>

*表 7.10：检测共同区域(ORB-SLAM3)vs 检测回环候选(ORB-SLAM2)*

| 对比项 | ORB-SLAM2 | ORB-SLAM3 |
|:---|:---|:---|
| 候选范围 | 仅当前地图 | 当前地图 $+$ 所有非活跃子图(同时检闭环/融合候选) |
| 验证方式 | 时序连续性校验(须等 $3$ 新 KF) | 先共视几何、后时序几何(多数无须等待) |
| 召回率 | 较低 | 较高 |
| 精度 | 较低 | 较高 |

拿到候选 $K_m$ 后,求 $K_m$ 到 $K_a$ 的相对变换 $\mathbf{T}_{am}$:尺度这一维是否要解,取决于两张图有没有度量尺度:*纯单目*模式下没有,两图各自的尺度可以相差任意倍,故用相似变换 $\mathrm{Sim}(3)$($7$-DOF、含尺度)吸收这个差;*双目/RGB-D*模式下两图都有度量尺度,尺度固定为 $1$、退化为普通 $\mathrm{SE}(3)$。*单目惯性*要分两段看:IMU 完成初始化之前,尺度还没被加速度激励定住,仍按 $\mathrm{Sim}(3)$ 求解;初始化完成之后地图已具度量尺度([定理 7.3](#thm-vio-4dof) 说 VI 系统的不可观方向只有 $4$ 维、尺度不在其中),此后与双目同样固定 $s=1$,这正是下面 `MergeLocal2` 的做法。求解流程:词袋得初始匹配 $\to$ RANSAC 解初值 $\to$ 用 $\mathbf{T}_{am},\mathbf{T}_{am}^{-1}$ 双向引导匹配 $\to$ 非线性优化重投影误差精化。

**地图融合十步(纯视觉 `MergeLocal`)。** 检到跨地图共同区域、求得 $\mathbf{T}_{am}$ 后,把活跃地图与非活跃子图缝成一张。骨架与 ORB-SLAM2 单目闭环矫正非常类似,差别在“当前帧与融合帧位于*不同世界系*”:

1.  融合前*停止全局 BA 与局部建图线程*(生成树将被改写);

2.  构造当前关键帧与融合关键帧的*局部窗口*(一/二级共视关键帧 $+$ 其地图点);

3.  用 $\mathbf{T}_{am}$ 做 $\mathrm{Sim}(3)$ *位姿传播与矫正*(把当前地图关键帧/地图点变到融合帧所在世界系);

4.  用当前帧侧关键帧位姿/地图点*替换*融合帧侧的,在 Atlas 里冻结当前图、激活旧图;

5.  **融合生成树**:两图生成树不能粗暴相连(否则某节点会有两个父节点、违反树结构),须*父子换向*——沿当前图反向逐对“删旧父子边 $+$ 换向”,直到全图父子关系调换完毕([图 7.4](#fig-vio-spanning-tree));

6.  把融合关键帧共视窗口的地图点投影到当前关键帧共视窗口,检测并融合重复点;

7.  因点变化,更新关键帧连接关系;

8.  **熔接 BA**(Welding BA,[图 7.5](#fig-vio-welding)):优化*活跃图*熔接窗口 $W_a$ 内的关键帧位姿以及 $W_a,W_m$ 观测到的地图点,*固定* $W_m$ 关键帧位姿;纯视觉故只有重投影项;

9.  用熔接 BA 结果做*校正传播* $+$ *本质图优化*(固定 $W_a,W_m$、只优化窗外关键帧),把矫正从熔接窗口传到整图;

10. 如需要,再做全局 BA。

<a id="fig-vio-spanning-tree"></a>

![图 7.4](assets/fig_vio_spanning_tree.svg)

*图 7.4：生成树父子换向:当前关键帧接到融合关键帧后,沿当前图反向把父子关系逐对调换,避免出现“一子两父”的非法树结构。*

<a id="fig-vio-welding"></a>

![图 7.5](assets/fig_vio_welding.svg)

*图 7.5：纯视觉熔接 BA 因子图:只优化活跃窗口 $W_a$ 的关键帧位姿与 $W_a,W_m$ 观测到的地图点,固定 $W_m$ 关键帧位姿。视觉惯性熔接 BA 在此基础上加入 IMU 预积分项与偏置随机游走项。*

*视觉惯性融合*(`MergeLocal2`)与纯视觉基本一致但更简略(省略本质图优化):用 $\mathbf{T}_{am}$ 变换时*固定尺度* $s\!=\!1$(视觉惯性已恢复度量尺度);若当前地图 IMU 未完全初始化,先做一次 IMU 快速优化;熔接窗口内做*视觉惯性熔接 BA*(重投影 $+$ IMU 预积分 $+$ 偏置游走三类残差),惯性因子直接复用 [定理 7.2](#thm-vio-imu-residual) 的预积分残差。[表 7.11](#tab-vio-merge-stages) 对照两代 $\mathrm{Sim}(3)$ 求解的数据关联规模。整个融合在独立线程进行:融合前停局部建图(避免新关键帧混入)、若全局 BA 在跑也停;融合中跟踪线程*继续在原活跃地图上跑*以保实时;融合后恢复各线程。

<a id="tab-vio-merge-stages"></a>

*表 7.11：$\mathrm{Sim}(3)$ 求解的数据关联:ORB-SLAM2 闭环 vs ORB-SLAM3 融合*

| 阶段 | ORB-SLAM2 | ORB-SLAM3 |
|:---|:---|:---|
| $\mathrm{Sim}(3)$ 初值计算 | $1$-$1$ | $1$-$N$ |
| 基于初值的 $\mathrm{Sim}(3)$ 优化 | $1$-$1$ | $1$-$N$ |
| $\mathrm{Sim}(3)$ 验证 | $1$-$N$ | $1$-$N$ |
| 熔接 BA | 无 | $N$-$N$ 熔接 BA |

> [!CAUTION]
> **陷阱：概念误区:地图融合 $=$ 把两张图“拼”在一起**
>
> **错误描述**:以为融合就是把两组关键帧/地图点放进同一容器、首尾相连即可。 **现象/后果**:直接相连生成树会让某关键帧有两个父节点(非法树结构);不矫正世界系会让两图位姿/尺度对不齐,融合处轨迹错位。 **根本原因**:两张子图建立在*不同世界坐标系*(各自第一帧为参考)、单目下还*尺度不一致*。融合须先用 $\mathbf{T}_{am}$ 把一图整体变到另一图世界系、再*父子换向*融合生成树([图 7.4](#fig-vio-spanning-tree))、最后熔接 BA $+$ 本质图把矫正传播到全图。 **正确做法**:按上面十步走,核心是“先对齐世界系($\mathbf{T}_{am}$)、再缝合结构(生成树换向)、最后联合优化(熔接 BA $+$ 本质图 $+$ 全局 BA)”。

<a id="sec-vio-frontier"></a>
## 前沿与延伸
本章的算法主干都建立在几个基础选择上——标准 Euler 预积分、分量式状态、迭代式初始化。近年的研究大多是在这些选择上各推进一步,这里按问题脉络简述,细节指向对应出处。

**更准的预积分与扩展位姿。** 本章 [第 7.2 节](#sec-vio-preint) 用的是标准 Euler 预积分。把它换成连续时间/GP 预积分——梯形或常 jerk 模型、平方指数核 GP、旋转向量 GP 虚拟观测——常局部加速度模型在 EuRoC 上提升 VIO 精度约 $5\%$、连续旋转预积分较离散精度高一个数量级;它与 STEAM 连续时间估计同源([《状态估计》第 28.5 节](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam)),需要异步查询预积分(如与事件相机融合,[第 14 章](14_事件相机SLAM.md))时尤为关键,完整展开在 IMU 章 [第 3.10 节](03_IMU模型与预积分.md#sec-imu-advanced)。[第 7.2.2 节](#subsec-vio-se23-unify) 点明的 $\mathrm{SE}_2(3)$ 整体视角在工程上另有两点价值:用高阶噪声传播改进不确定度建模,并干净纳入标准预积分忽略的地球自转 Coriolis 与离心力(配合不变滤波即得与轨迹无关的误差动力学,[《状态估计》论文 16.1](../状态估计/09_误差状态卡尔曼滤波.md#paper-inekf)、[《状态估计》第 17 章](../状态估计/10_不变卡尔曼滤波与流形滤波族.md))——一个海上导航实例可量化其威力:导航级 IMU 配线速度传感器、在 $\mathrm{SE}_2(3)$ 上做扩展位姿预积分,行驶 $1.8\,$km、历时一小时后平移误差仅约 $5\,$m。

**学习增强的惯性里程计。** 当视觉辅助暂时缺位——手部跟踪时手快速移出视野、或无纹理场景使 VIO 退化到仅靠 IMU——无约束的捷联积分会迅速发散。近期工作用神经网络压低*仅惯性*里程计的漂移(对照 [第 3.10.4 节](03_IMU模型与预积分.md#subsec-advanced-misc)):不推翻 MAP 母方程,只把方程里手工设计的零件换成可学习的。落到惯性里程计有三类:数据驱动偏置/去噪 $+$ 可微积分模块(TLIO [Liu et al., 2020] 用网络回归位移与不确定度、再以 EKF 融合);直接回归相对运动(IONet [Chen et al., 2018] 开路、RoNIN [Herath et al., 2020] 给出行人惯性里程计强基线);概率式偏置(用条件扩散模型把偏置建成分布而非点估计)。这些方法在训练覆盖的运动模式下显著降漂,但泛化有限(换 IMU、换运动分布易退化),这正是纯回归模块易受训练分布制约的共性边界。本体感受里程计(足式接触、轮装 IMU 的单平面约束)则不依赖外感受即可把死推漂移压到亚百分比——足式接触辅助惯导见 [第 15 章](15_腿式里程计.md)。

**边缘端的超高效 VIO。** 把 VIO 装进手环、微型无人机等低 SWaP(尺寸/重量/功耗)平台时,瓶颈往往*不在算力而在数据搬运*:在 Meta XR 可穿戴设备里,最大能耗来自 RAM 的数据访问而非浮点运算。由此催生几条工程前沿:量化 VIO(QVIO,状态与中间量用低位宽表示、配就近计算架构削减内存带宽);平方根滤波(在只支持单精度的单元上,直接传播协方差易因舍入失去正定性,改传播平方根因子如 SR-ISWF 可兼顾稳定与速度,对照 [《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md));专用硬件(ASIC,把预积分、特征跟踪、滤波更新固化进硅片)。这条线提醒我们:[第 7.1 节](#sec-vio-problem) 的延迟约束在边缘平台上会收紧为*能耗*约束,算法选型(滤波 vs 优化、状态维数、数值精度)必须连同硬件一起考量。

**解析式初始化。** 本章 [第 7.7 节](#sec-vio-init) 的初始化走“松耦合自举”,是*迭代式*流程。另一类思路是*解析式*——把视觉惯性 SfM 写成可*闭式*求解的形式,一次性解出速度、重力、尺度乃至偏置,无需良好初值。其理论根在 Martinelli 的连续对称性分析(证明 IMU 偏置、$3$D 速度、全局 roll/pitch 可观并给出闭式解)。解析式对冷启动鲁棒性更友好:闭式快、对初值不敏感,但对噪声与退化运动([表 7.4](#tab-vio-degenerate))更敏感;二者在工程上常互补使用。

**主流框架与数据集。** 视觉(惯性)SLAM 的发展可粗分三阶段:早期缓慢期($1960$ Kalman $\to$ $2007$ MonoSLAM,首个单目 EKF-SLAM);快速发展期($2007$ PTAM 开“前端跟踪 $+$ 后端优化”范式、$2014$ LSD-SLAM/SVO 直接法、$2017$ DSO/ORB-SLAM2);成熟期(视觉惯性紧耦合主导,MSCKF/OKVIS/ROVIO/Kimera/BASALT/VINS-Fusion/ORB-SLAM3)。[表 7.12](#tab-vio-vislam-frameworks) 横向对比主流框架,[表 7.13](#tab-vio-datasets) 汇总常用数据集,便于选型。

<a id="tab-vio-vislam-frameworks"></a>

*表 7.12：主流视觉惯性 SLAM 框架横向对比($\checkmark$ 具备 / – 不具备)*

ORB-SLAM3 是表中唯一各项全勾的系统(多地图、全部传感器组合含 RGB-D$+$IMU、鱼眼都支持),代价是工程复杂度最高;鱼眼在现代 VIO 中已相当普及(BASALT 用双球模型,VINS-Fusion、OKVIS、ROVIO 也都支持鱼眼模型,参见 [第 1 章](01_相机模型.md) 的鱼眼一节);MSCKF/ROVIO 走滤波路线、最轻量但无闭环(对照 [第 7.6 节](#sec-vio-compare) 的取舍)。

<a id="tab-vio-datasets"></a>

*表 7.13：视觉惯性 SLAM 常用数据集*

|  | EuRoC | TUM-VI | Zurich <br> Urban MAV | Canoe | PennCOSYVIO |
|:---|:---|:---|:---|:---|:---|
| 载体 | MAV | 手持 | MAV | 独木舟 | 手持 |
| 相机 | 双目灰度 <br> $20\,$Hz | 双目灰度 <br> $20\,$Hz | 单目 RGB <br> $30\,$Hz | 双目 RGB <br> $20\,$Hz | $4$ RGB$+$ <br> 鱼眼 |
| 真值 | Vicon/Leica <br> $\approx1\,$mm | OptiTrack <br> $120\,$Hz | Pix4D/GPS | GPS/INS | AprilTag <br> $15\,$cm |
| 环境 | 室内 | 室内外 | 室外 | 室外 | 室内外 |
| 规模 | $11$ 序列 <br> $0.9\,$km | $28$ 序列 <br> $20\,$km | $1$ 序列 <br> $2\,$km | $28$ 序列 <br> $2.7\,$km | $4$ 序列 <br> $150\,$m |

EuRoC(MAV、室内、毫米级 Vicon 真值,含慢飞/运动模糊/弱光序列)是 VIO 评测的事实标准——本章 ORB-SLAM3 的 $5\%$/$1\%$ 初始化误差、[表 7.9](#tab-vio-multimap) 的多地图收益均在其上测得;PennCOSYVIO 专测大型玻璃面/重复结构/快速旋转等退化条件([表 7.4](#tab-vio-degenerate)),是压力测试首选。

## 本章小结

本章把一台会漂尺度的单目相机与一支会积分爆炸的 IMU 融成了一个既有度量尺度、又只在 $4$ 个自由度上缓慢漂移的低延迟位姿估计器。这条融合之路上,你新增的能力是:把两关键帧间高频含噪的 IMU 流,用*预积分*压成一条与初值和重力解耦、协方差可冻结、偏置可一阶修正的相对运动因子([式 (7.3)](#eq-vio-preint-meas)、[式 (7.7)](#eq-vio-imu-residual));用*可观性分析*证明 VIO 恰好只漂 $3$D 位置 $+$ yaw、并据此判断何时不能起步([定理 7.3](#thm-vio-4dof));沿*优化*与*滤波*两条主线各推出一个完整估计器(VINS 滑窗紧耦合 $+$ Schur 边缘化 $+$ FEJ;MSCKF 克隆 $+$ 零空间投影 $+$ QR 压缩),并看清两者在“消去特征”这一步上本质同源、只差“能否重线性化”;用*松耦合自举*给紧耦合估计器一个可靠冷启动;最后透过 ORB-SLAM3,看清怎样把这些零件装成一个跌倒能爬起的完整系统。这条“把高频弱观测与低频强观测融进一张因子图”的思路,正是后续雷达([第 13 章](13_雷达SLAM.md))、事件相机([第 14 章](14_事件相机SLAM.md))、腿式([第 15 章](15_腿式里程计.md))里程计“三问入图”范式的源头。

本章知识与主要公式来源于 SLAM Handbook 第 $11$ 章、VINS-Mono、MSCKF、Forster 预积分、Huang 可观性综述、ORB-SLAM3 与 Atlas 等文献。

<a id="tab-vio-symbols"></a>

*表 7.14：本章关键符号*

| 符号              | 含义                              | 首次出现         |
|:------------------|:----------------------------------|:-----------------|
| $\Delta\mathbf{R}_{ij},\Delta\mathbf{v}_{ij},\Delta\mathbf{p}_{ij}$ | 预积分相对运动增量                | [定义 7.2](#def-vio-delta) |
| $\boldsymbol{\Sigma}_{ij},\boldsymbol{\Lambda}=\boldsymbol{\Sigma}^{-1}$ | 预积分协方差 / 信息矩阵           | [式 (7.4)](#eq-vio-cov-prop) |
| $\boldsymbol{\alpha},\boldsymbol{\beta},\boldsymbol{\gamma}$ | VINS 预积分(位置/速度/旋转四元数) | [式 (7.8)](#eq-vio-vins-preint) |
| $\mathbf{b}^g,\mathbf{b}^a$ | 陀螺 / 加速度计偏置               | [式 (7.6)](#eq-vio-bias-factor) |
| $\mathbf{M}(\hat{\boldsymbol{x}}),\mathbf{U}$ | 可观性矩阵 / 不可观子空间         | [式 (7.17)](#eq-vio-obs-matrix) |
| $\mathcal{X},\lambda_l,\mathbf{x}^b_c$ | 滑窗状态 / 逆深度 / 相机-IMU 外参 | [定义 7.3](#def-vio-state) |
| $\boldsymbol{\Lambda}_p,\{\mathbf{r}_p,\mathbf{H}_p\}$ | Schur 补先验信息 / 残差           | [定理 7.5](#thm-vio-schur) |
| $\mathbf{A},\mathbf{H}_f,\mathbf{H}_X$ | MSCKF 零空间基 / 特征、状态雅可比 | [定理 7.7](#thm-vio-nullproj) |
| ${}^I_G\bar{\mathbf{q}},\mathbf{C}(\cdot)$ | MSCKF JPL 四元数 / 旋转矩阵       | [式 (7.26)](#eq-vio-msckf-imu) |
| $\mathbf{R}_{wg},s$ | ORB-SLAM3 重力方向 / 地图尺度     | [式 (7.40)](#eq-vio-orbslam3-inertial-state) |

<a id="tab-vio-theorems"></a>

*表 7.15：本章主要结论速查*

| 结论 | 一句话 | 对应 |
|:---|:---|:---|
| 预积分测量模型 | 状态侧 $=$ 测量侧 $+$ 噪声 | [定理 7.1](#thm-vio-preint-model) |
| IMU 因子残差 | 进因子图的 $9$ 维残差 | [定理 7.2](#thm-vio-imu-residual) |
| $4$ 维零空间 | 全局位置 $+$ yaw 不可观 | [定理 7.3](#thm-vio-4dof) |
| 视觉惯性 BA | 先验 $+$ IMU $+$ 视觉 MAP | [定理 7.4](#thm-vio-ba) |
| Schur 补边缘化 | 旧帧信息转先验 | [定理 7.5](#thm-vio-schur) |
| FEJ 一致性 | 首次估计处线性化保零空间维数 | [定理 7.6](#thm-vio-fej) |
| 零空间投影 | MSCKF 消去特征 | [定理 7.7](#thm-vio-nullproj) |
| 两线同源 | 优化与滤波同一手法消特征 | [式 (7.34)](#eq-vio-structureless) |

## 延伸阅读

- **预积分理论**:Forster 等《On-Manifold Preintegration for Real-Time Visual-Inertial Odometry》——$\mathrm{SO}(3)$ 上预积分的完整协方差与偏置雅可比闭式,本章 [第 7.2 节](#sec-vio-preint) 严谨主线的出处。

- **优化主线系统**:Qin 等《VINS-Mono》——单目滑窗紧耦合、在线外参、初始化、$4$-DOF 位姿图,本章优化主线与初始化的主源;代码 `HKUST-Aerial-Robotics/VINS-Mono`。

- **滤波主线**:Mourikis & Roumeliotis《A Multi-State Constraint Kalman Filter》——MSCKF 零空间投影与 QR 压缩;现代实现见 OpenVINS。

- **可观性与综述**:Huang《Visual-Inertial Navigation: A Concise Review》——$4$ 维不可观、退化运动、FEJ/OC、滤波 vs 优化全面对比。

- **广度与前沿**:SLAM Handbook 第 $11$ 章——惯性里程计、AINS 可观性、先进预积分、学习增强的 IO。

- **系统整合**:Campos 等《ORB-SLAM3》与 Elvira 等《ORBSLAM-Atlas》——MAP 初始化、Atlas 多地图与地图融合。

## 故障排查手册

1.  **症状**:VIO 初始化频繁失败或给出错误尺度。**可能原因**:运动激励不足(静止/匀速,尺度不可观)。**排查**:检查 [式 (7.38)](#eq-vio-init-H) 尺度列条件数、预积分速度增量方差、视差;不足则等待充分激励再初始化。

2.  **症状**:边缘化后协方差越来越小、轨迹却越来越偏。**可能原因**:FEJ 缺失,沿不可观方向注入虚假信息。**排查**:确认所有涉及被边缘化变量的因子雅可比在*首次估计*处求([定理 7.6](#thm-vio-fej)),核对线性化系统零空间是否仍为 $4$ 维。

3.  **症状**:轨迹尺度系统性偏大/偏小。**可能原因**:预积分递推 `dp`/`dv` 顺序写反,或加计偏置未优化。**排查**:按 [式 (7.9)](#eq-vio-vins-discrete) 顺序自检;确认 $\mathbf{b}^a$ 在状态向量内被优化。

4.  **症状**:快速运动段轨迹弯曲、ATE 偏大。**可能原因**:相机-IMU 时间偏移未处理。**排查**:标定或在线估 $t_d$,用 $t_d$ 处 IMU 插值位姿([第 7.8 节](#sec-vio-calib))。

5.  **症状**:MSCKF 更新发散或残差异常大。**可能原因**:跳过特征三角化,或零空间投影维数错。**排查**:确认更新前已三角化、$\mathbf{r}_o^{(j)}$ 维数为 $2M_j-3$([第 7.5.3 节](#sec-vio-msckf-meas))。

[^1]: VINS-Mono 原文未给出此处雅可比的闭式;这里的右扰动雅可比是本书按全章统一的右扰动主线补全的一步。

[^2]: 从最小化目标到正规方程的这一步 VINS-Mono 原文略去,此处按标准高斯–牛顿做法补全。
