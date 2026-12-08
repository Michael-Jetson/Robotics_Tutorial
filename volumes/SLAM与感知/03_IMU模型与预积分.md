<a id="ch-imu"></a>
# 第 3 章　IMU 模型与预积分

> 所属卷：[《SLAM与感知》](README.md) · 感知与 SLAM

一台机器人常同时带两种节奏迥异的传感器：相机以几十赫兹给出稀疏而丰富的环境观测，惯性测量单元（Inertial Measurement Unit，IMU）以 $200$–$1000\,\mathrm{Hz}$ 输出自身的加速度与角速度。把二者融合成*视觉惯性里程计*（Visual-Inertial Odometry，VIO），是移动机器人估计自身运动最主流的方案之一。本章要解决其中最基础、也最不平凡的一步：**两个相机关键帧 $t_i,t_j$ 之间夹着成百上千个 IMU 采样，如何把这段高频、含噪的惯性数据流，压成一条能与视觉观测并列、直接放进因子图的相对运动测量？**

有两个看似自然的做法，都会撞墙——正是这两堵墙定义了本章的主线。第一个做法：把每个 IMU 采样时刻都当成一个待估状态加进因子图，用测量模型把相邻时刻连起来。可 IMU 太快，一段几秒的轨迹就有上千个状态，因子图迅速膨胀到无法实时求解。第二个做法：不加那么多状态，只把 $t_i$ 到 $t_j$ 的整段惯性数据*积分一次*，得到一条 $i\to j$ 的相对运动，作为单条测量进图。这条路对了一半，却漏了一个致命细节：这样积出来的相对运动*依赖起点 $t_i$ 的状态*——尤其是姿态 $\mathbf R_i$，而 $\mathbf R_i$ 本身正是待优化的量。优化器每做一次 Gauss–Newton 迭代、把 $\mathbf R_i$ 挪动一点，整段积分就得从头重做；上千个采样重积分乘以几十次迭代，代价同样吃不消。

*IMU 预积分*（IMU preintegration）就是拆掉第二堵墙的办法。它的要点不是“积分得更快”，而是一次**变量重组**：把“从 $t_i$ 到 $t_j$ 的运动”改写成“一个只由测量决定的相对增量”与“一个关键帧状态和重力的函数”之和。前者与初态、与重力无关，一次算好、优化时永不重做；后者随优化变量变化，但代价只是几次矩阵乘加。难的部分——双重积分、$\mathrm{SO}(3)$ 上不可交换的旋转累乘——被一次性吸收进一条“伪测量”冻结下来。本章就沿这条主线，在 $\mathrm{SO}(3)$ 流形上把这条伪测量、它的协方差、它对偏置的依赖一步步建完整，使它成为一个标准、可微的因子图因子。用到的李群工具（右扰动 $\mathbf R\,\mathrm{Exp}(\delta\boldsymbol\phi)$、右雅可比 $\mathbf J_r$、伴随恒等式）来自 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md)，因子图 MAP 的框架来自 [《状态估计》第 8 章](../状态估计/01_状态估计作为概率推断.md)，都在用到处就地重述。

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。若已能流畅作答，可只速读本章表格与速查卡；若卡住，正是本章要为你解决的。
>
> 1.  加速度计在静止时为什么读数不是 $\mathbf 0$，而是大小约 $9.81\,\mathrm{m/s^2}$、方向指天？它测的到底是什么量？
>
> 2.  一段 $200\,\mathrm{Hz}$ 的 IMU 数据有上千个采样。若把每个采样时刻都加进因子图，会发生什么？为什么不可行？
>
> 3.  你在 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 学过右扰动 $\mathbf R\,\mathrm{Exp}(\delta\boldsymbol\phi)$ 与右雅可比 $\mathbf J_r$。在 SO(3) 上把一个小旋转噪声从矩阵乘积内部“移到末尾”，应当用哪一条恒等式？
>
> 4.  厂商手册给的陀螺噪声单位是 $\,^\circ/\sqrt{\mathrm h}$，而你代码里的协方差需要 $\mathrm{rad}^2/\mathrm s$。它们之间差了哪些换算？为什么白噪声离散化要除以 $\Delta t$、而 bias 随机游走要乘以 $\Delta t$？
>
> 5.  优化过程中 IMU 偏置（bias）的估计会被不断修正。每次修正后，是否必须把这段 IMU 数据重新积分一遍？有没有办法只做一次积分、之后用线性修正？
>
> **答错 $\ge2$ 题**：第 1–2 题指向 [第 3.1 节](#sec-imu-why)、[第 3.2 节](#sec-imu-meas)；第 3 题回看 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md)；第 4 题指向 [第 3.3.3 节](#subsec-cont-disc-noise)；第 5 题指向 [第 3.5.3 节](#subsec-bias-correction)。

> [!NOTE]
> **注**
>
> **本章记号与约定.** 体（IMU）系记 $b$，世界系记 $w$（近地小尺度近似为惯性系）。旋转 $\mathbf R_{wb}\in\mathrm{SO}(3)$ 把点从 $b$ 系映到 $w$ 系（即 body-to-world），$\mathbf R_{bw}=\mathbf R_{wb}^\top$。位置、速度 $\mathbf p^w,\mathbf v^w\in\mathbb R^3$。 原始测量带波浪号：陀螺 $\tilde{\boldsymbol\omega}$、加速度计 $\tilde{\mathbf a}$；标称/线性化点带横杠：$\bar{\mathbf b}_i$；预积分测量带波浪号：$\Delta\tilde{\mathbf R}_{ij}$ 等。 偏置上标指**传感器类型**（陀螺 $g$、加速度计 $a$），*不是坐标系*：$\mathbf b^g,\mathbf b^a$。 **扰动方向：全书右扰动 $\mathbf R\,\mathrm{Exp}(\delta\boldsymbol\phi)$ 为主，右雅可比 $\mathbf J_r$ 为主**（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。 过程噪声协方差记 $\boldsymbol\Sigma$（避免与旋转 $\mathbf R$ 冲突）；预积分 $9\times9$ 协方差 $\boldsymbol\Sigma_{ij}$，原始 IMU $6\times6$ 噪声协方差 $\boldsymbol\Sigma_\eta$。重力向量 $\mathbf g$（世界系）。

<a id="sec-imu-why"></a>
## 为什么需要 IMU 模型与预积分
开篇的问题设定里藏着两个前提：IMU 必须和相机融合，融合时又必须用预积分。这一节把它们讲清楚，先说为什么在通用运动下 IMU 难以单打独斗。IMU 的形态与成本跨度极大：从飞机上又大又准的光学陀螺，到手机里又小又噪的 MEMS（微机电系统）。MEMS 廉价、体积功耗低，是机器人传感器的优良候选，已在 SLAM 中被研究二十余年——但在既无外部观测又无运动模式先验的条件下，它不能仅靠纯牛顿捷联积分独立完成长时间定位。

原因是在无外部观测与运动先验约束时，纯惯性捷联积分的位置误差会随时间高阶发散。只把 IMU 测量按牛顿运动学直接积分（航位推算），噪声、偏置、数值积分误差会迅速累积：基于消费级 Xsens Mtx 的简单捷联惯导，仅 $60\,\mathrm s$ 后位置误差就超过 $150\,\mathrm m$ [Woodman, 2007]。其中陀螺误差经姿态投影传到位置，是几乎所有惯导的关键误差路径。这就是通用 SLAM 中 IMU 必须与相机（或激光、GNSS、接触运动学）融合的根本原因，也是本章反复回到的一条主线。

融合时，回到开篇那两难：因子图不能按 IMU 频率加状态（状态爆炸），朴素地把整段积成一条测量又与初态耦合、每次迭代都要重积分。这里补一个容易漏掉的出路检查——连续时间惯导表述能否绕过？不能：它仍要为每个测量加一个因子，同样把因子图撑得笨重。预积分正是同时破这两难的做法。

<a id="ins-imu-essence"></a>

> [!TIP]
> **洞见 3.1：预积分的本质**
>
> 预积分不是“一种更快的积分算法”，而是一次**变量重组**：把“从 $t_i$ 到 $t_j$ 的运动”写成“一个只由测量决定的相对增量” $\oplus$ “关键帧状态与重力的函数”。前者一次算好、永不重做；后者随优化变量变化，但代价只是矩阵乘加。难的部分（双重积分、SO(3) 上的非交换旋转累乘）被一次性吸收进“伪测量”。

**预积分的来历。** 预积分的原始思想来自 Lupton 与 Sukkarieh（2012），他们用*欧拉角*参数化旋转做相对增量 [Forster et al., 2017]。Forster、Carlone、Dellaert、Scaramuzza（2015 RSS / 2017 TRO，arXiv:1512.02363）——*On-Manifold Preintegration for Real-Time Visual-Inertial Odometry*，给出 SO(3) 流形上完整、解析、可在线增量的预积分理论，避免了欧拉角的万向锁 [Forster et al., 2017]。VINS-Mono（Qin 等，2018，arXiv:1708.03852）给出等价的*四元数*离散实现 [Qin et al., 2018]。本章以 Forster 的流形版本为理论主线（右雅可比、严谨、与本书右扰动一致），以 VINS-Mono 为工程对照。

<a id="sec-imu-meas"></a>
## IMU 测量模型与误差模型
六轴 IMU $=$ 三轴加速度计 $+$ 三轴陀螺仪。陀螺仪测量传感器相对惯性系的角速度，但“陀螺仪”是一类功能相同、物理机理不同的器件的统称：经典的转子陀螺靠转子的*角动量守恒*——转子的角动量方向在惯性系中保持不变，机体转动时框架相对转子的偏角就给出角速度；光纤陀螺与激光陀螺靠*Sagnac 效应*，用两束反向传播的光在旋转闭合光路中的相位差测角速度；而机器人上最常见的 MEMS 陀螺既没有高速转子也没有光路，它靠*科里奥利效应*——让一个检验质量在芯片内持续振动，机体绕垂直于振动方向的轴转动时，质量块受到与角速度成正比的科氏力，测出这个横向位移即得角速度。本章后面的噪声模型与偏置模型针对的是 MEMS 器件，所以不要把“角动量守恒”当成陀螺仪的统一原理。加速度计加速度计用一个检验质量块的惯性，测量“相对惯性系的运动学加速度”与“重力加速度”之差——这个差称**比力**（specific force）。这就解释了前置自测第 1 题：静止时运动学加速度为零，加速度计读到的是 $-\mathbf g$（在体系中），大小 $g\approx9.81\,\mathrm{m/s^2}$、方向指天。

> [!NOTE]
> **注**
>
> **关于罗盘.**IMU 通常还含磁罗盘（测磁北方向），但 SLAM 中较少用——许多机器人场景（含室内、城市）有大金属结构、电子设备造成的局部磁干扰，使罗盘有大偏置。本章不涉及磁力计。

<a id="subsec-imu-std-model"></a>
### 标准测量模型
简化假设：传感器系与体系 $b$ 重合，世界系 $w$ 为惯性系。时刻 $t$ 的 IMU 测量被假设受**加性零均值高斯白噪声** $\boldsymbol\eta$ 和**缓变偏置** $\mathbf b$ 污染。陀螺测量模型：

<a id="eq-imu-gyro"></a>

$$
\tilde{\boldsymbol\omega}(t)=\boldsymbol\omega_b^b(t)+\mathbf b^g(t)+\boldsymbol\eta^g(t), \tag{3.1}
$$

加速度计测量模型：

<a id="eq-imu-accel"></a>

$$
\tilde{\mathbf a}(t)=\mathbf R_{wb}^\top(t)\big(\mathbf a^w(t)-\mathbf g^w\big)+\mathbf b^a(t)+\boldsymbol\eta^a(t). \tag{3.2}
$$

逐项说明：$\boldsymbol\omega_b^b(t)\in\mathbb R^3$ 是体系 $b$ 相对世界系 $w$ 的瞬时角速度，在 $b$ 系表达；$\mathbf a^w(t)\in\mathbb R^3$ 是传感器在世界系下的运动学加速度；$\mathbf g^w$ 是世界系重力向量。[式 (3.2)](#eq-imu-accel) 中 $\mathbf R_{wb}^\top(t)(\mathbf a^w(t)-\mathbf g^w)$ 正是 IMU 在体系中实际感受到的*比力*。$\boldsymbol\eta^g,\boldsymbol\eta^a$ 零均值高斯；偏置 $\mathbf b^g,\mathbf b^a$ 服从随机游走（[第 3.5.4 节](#subsec-bias-model)）。

<a id="ins-specific-force"></a>

> [!TIP]
> **洞见 3.2：比力与重力的关系决定了运动学里 $+\mathbf g$ 的出现**
>
> 从 [式 (3.2)](#eq-imu-accel) 解出运动学加速度 $\mathbf a^w=\mathbf R_{wb}(\tilde{\mathbf a}-\mathbf b^a-\boldsymbol\eta^a)+\mathbf g^w$。重力项 $+\mathbf g^w$ 之所以总出现在速度/位置更新中（[第 3.3 节](#sec-imu-kinematics)），根源就在这里：加速度计读的是“减掉重力之后”的量，要恢复真加速度就得把重力*加回去*。

> [!CAUTION]
> **陷阱：概念误区：偏置上标 $a$/$g$ 指坐标系**
>
> 新手看到 $\mathbf b^a,\mathbf b^g$ 容易以为上标是“在 $a$ 系/$g$ 系表达”。**错**。这里 $a=$ accelerometer（加速度计）、$g=$ gyroscope（陀螺），上标指*哪个传感器*的偏置，与坐标系无关。现象：若误读成坐标系，会在写残差时给偏置乱加旋转。正确做法：偏置定义在体系、是传感器固有量，三个分量分别对应三个敏感轴。

> [!CAUTION]
> **陷阱：编程陷阱：重力符号约定不一致导致状态发散**
>
> 错误做法：直接照抄某库代码的 $\mathbf g=[0,0,+9.81]$ 而自己的世界系是 ENU（z 轴朝天）。现象：速度/位置在第一帧就朝错误方向积分，几秒内发散。根本原因：[式 (3.2)](#eq-imu-accel) 用的是 $\mathbf a^w-\mathbf g^w$，在 ENU 下 $\mathbf g^w=[0,0,-9.81]$（重力指向 $-z$），而 NED 下 $\mathbf g^w=[0,0,+9.81]$。正确做法：先明确世界系（ENU 还是 NED），再让 $\mathbf g^w$ 与之一致；自检：让设备静止，确认估计的 $\mathbf a^w\approx\mathbf 0$（而非 $\approx2\mathbf g$）。

<a id="subsec-imu-leverarm"></a>
### 传感器不在体心：杆臂效应
**把“传感器系 $\equiv$ 体系”这条简化显式化。** [第 3.2.1 节](#subsec-imu-std-model) 默认*传感器系与体系 $b$ 重合*，于是加速度计读到的就是体原点的比力。但真实平台几乎从不如此：IMU 焊在电路板某处、相机光心在镜组里、足式/旋翼机器人的体系常取在质心或几何中心——加速度计敏感点 $\mathbf s$ 与我们用来记录位姿的体原点 $\mathbf b$ 之间，总隔着一段固定的**杆臂**（lever arm）。本节把这段偏移显式建进加速度计模型：当体系*旋转*时，偏离旋转中心的传感器会额外感受到*离心*与*切向*加速度，混进读数。这正是把 [《数学基础》第 6 章](../数学基础/06_三维空间刚体运动.md) 的哥氏加速度母式落到具体传感器的一步。记体原点指向传感器点的位移在体系中的常向量为

<a id="eq-imu-leverarm-def"></a>

$$
\mathbf r_b^{sb}\in\mathbb R^3\quad(\text{杆臂，固连于体、}\ \dot{\mathbf r}_b^{sb}=\mathbf 0), \tag{3.3}
$$

它与传感器到体的旋转外参 $\mathbf R_{sb}$（把体系向量转到传感器系，$\mathbf R_{bs}=\mathbf R_{sb}^\top$）一道，构成 IMU 相对体的固定外参 $\{\mathbf r_b^{sb},\mathbf R_{sb}\}$，通常由标定确定（[第 3.9.3 节](#subsec-vio-practical)）。

**传感器点的位置、速度、加速度。** 设体原点在世界系的位置为 $\mathbf p^w$（即 [式 (3.16)](#eq-imu-kin-cont) 中的位置），传感器点在世界系的位置 $\mathbf p_s^w$ 由刚体关系给出（把体系杆臂转到世界系再平移）：

<a id="eq-imu-leverarm-pos"></a>

$$
\mathbf p_s^w=\mathbf p^w+\mathbf R_{wb}\,\mathbf r_b^{sb}. \tag{3.4}
$$

对时间求导，用姿态运动学 $\dot{\mathbf R}_{wb}=\mathbf R_{wb}(\boldsymbol\omega_b^b)^\wedge$（[式 (3.16)](#eq-imu-kin-cont) 第一式）与 $\dot{\mathbf r}_b^{sb}=\mathbf 0$：

<a id="eq-imu-leverarm-vel"></a>

$$
\dot{\mathbf p}_s^w=\dot{\mathbf p}^w+\mathbf R_{wb}(\boldsymbol\omega_b^b)^\wedge\mathbf r_b^{sb}
  =\mathbf v^w+\mathbf R_{wb}\big(\boldsymbol\omega_b^b\times\mathbf r_b^{sb}\big), \tag{3.5}
$$

即传感器点速度比体原点多出杆臂的牵连速度 $\boldsymbol\omega_b^b\times\mathbf r_b^{sb}$。再求导一次（对 $\mathbf R_{wb}(\boldsymbol\omega_b^b)^\wedge\mathbf r_b^{sb}$ 用乘积法则，$\dot{\boldsymbol\omega}_b^b$ 记角加速度）：

<a id="eq-imu-leverarm-acc"></a>

$$
\begin{align*}
\ddot{\mathbf p}_s^w
  &=\ddot{\mathbf p}^w
   +\underbrace{\mathbf R_{wb}(\boldsymbol\omega_b^b)^\wedge}_{=\dot{\mathbf R}_{wb}}(\boldsymbol\omega_b^b)^\wedge\mathbf r_b^{sb}
   +\mathbf R_{wb}(\dot{\boldsymbol\omega}_b^b)^\wedge\mathbf r_b^{sb} \\
&=\mathbf a^w
   +\mathbf R_{wb}\Big[(\dot{\boldsymbol\omega}_b^b)^\wedge\mathbf r_b^{sb}
   +(\boldsymbol\omega_b^b)^\wedge(\boldsymbol\omega_b^b)^\wedge\mathbf r_b^{sb}\Big], \tag{3.6}
\end{align*}
$$

其中 $\mathbf a^w\doteq\ddot{\mathbf p}^w$ 是体原点的世界系运动学加速度。方括号内两项即**杆臂引入的附加加速度**（在体系中表达）：

- $(\dot{\boldsymbol\omega}_b^b)^\wedge\mathbf r_b^{sb}=\dot{\boldsymbol\omega}_b^b\times\mathbf r_b^{sb}$——*切向*（角加速度）项，仅在角速度*变化*时出现；

- $(\boldsymbol\omega_b^b)^\wedge(\boldsymbol\omega_b^b)^\wedge\mathbf r_b^{sb}=\boldsymbol\omega_b^b\times(\boldsymbol\omega_b^b\times\mathbf r_b^{sb})$——*向心/离心*项，只要在转、就把传感器往转轴方向拉，大小 $\propto\|\boldsymbol\omega_b^b\|^2\|\mathbf r_b^{sb}\|$。

这与 [《数学基础》第 6 章](../数学基础/06_三维空间刚体运动.md) 的哥氏四项分解 [《数学基础》式 (6.47)](../数学基础/06_三维空间刚体运动.md#eq-rb-coriolis-acc) 同源：那里把惯性加速度拆成“相对 + 哥氏 + 角加速度 + 向心”四项，此处因杆臂*固连于体*（相对体系静止，故相对加速度与哥氏项为零），只余角加速度与向心两项。无须重推，可视为该母式在 $\dot{\mathbf r}_b^{sb}=\ddot{\mathbf r}_b^{sb}=\mathbf 0$ 下的特例。

**含杆臂的加速度计模型。** 加速度计测的是*自己所在点* $\mathbf s$ 的比力、且在*传感器系*中表达。把 [第 3.2.1 节](#subsec-imu-std-model) 的比力定义中的“体原点加速度 $\mathbf a^w$、体系 $\mathbf R_{wb}^\top$”换成传感器点的量（$\ddot{\mathbf p}_s^w$、旋转 $\mathbf R_{ws}^\top=\mathbf R_{sb}\mathbf R_{wb}^\top$），即

<a id="eq-imu-accel-leverarm-raw"></a>

$$
\tilde{\mathbf a}=\mathbf R_{ws}^\top\big(\ddot{\mathbf p}_s^w-\mathbf g^w\big)+\mathbf b^a+\boldsymbol\eta^a,
  \qquad \mathbf R_{ws}^\top=\mathbf R_{sb}\,\mathbf R_{wb}^\top. \tag{3.7}
$$

代入 [式 (3.6)](#eq-imu-leverarm-acc)（并用 $\mathbf R_{ws}^\top\mathbf R_{wb}=\mathbf R_{sb}\mathbf R_{wb}^\top\mathbf R_{wb}=\mathbf R_{sb}$ 把体系附加项的旋转化简）得最终模型：

<a id="eq-imu-accel-leverarm"></a>

$$
\tilde{\mathbf a}=\mathbf R_{sb}\Big[\mathbf R_{wb}^\top(\mathbf a^w-\mathbf g^w)
  +\dot{\boldsymbol\omega}_b^b\times\mathbf r_b^{sb}
  +\boldsymbol\omega_b^b\times(\boldsymbol\omega_b^b\times\mathbf r_b^{sb})\Big]+\mathbf b^a+\boldsymbol\eta^a. \tag{3.8}
$$

方括号第一项正是 [式 (3.2)](#eq-imu-accel) 的体原点比力，后两项是杆臂的切向与向心修正；外层左乘 $\mathbf R_{sb}$ 把整体转入传感器系。当 $\mathbf r_b^{sb}=\mathbf 0$（传感器在体原点）且 $\mathbf R_{sb}=\mathbf I$（传感器系对齐体系）时，[式 (3.8)](#eq-imu-accel-leverarm) 精确退回标准模型 [式 (3.2)](#eq-imu-accel)。陀螺一侧无杆臂效应：角速度是*整刚体*的属性，与测量点位置无关，刚体上任意点的角速度都相同，故 $\tilde{\boldsymbol\omega}=\mathbf R_{sb}\boldsymbol\omega_b^b+\mathbf b^g+\boldsymbol\eta^g$，仅多一个外参旋转 $\mathbf R_{sb}$（对照 [式 (3.1)](#eq-imu-gyro)）。把二者叠成 $6$ 维测量 $[\tilde{\mathbf a};\tilde{\boldsymbol\omega}]$，即得含外参与杆臂的完整六轴 IMU 观测模型。

<a id="ins-imu-leverarm"></a>

> [!TIP]
> **洞见 3.3：杆臂项是“角速度的二次激励”，标定与状态都要小心**
>
> 向心项 $\boldsymbol\omega\times(\boldsymbol\omega\times\mathbf r)$ 随角速度*平方*增长：手持设备甩动（$\|\boldsymbol\omega\|\sim3\,\mathrm{rad/s}$）、足式机器人摆腿、旋翼快速偏航时，即便杆臂只有几厘米，向心加速度也可达 $0.1$–$1\,\mathrm{m/s^2}$ 量级，与真实运动加速度同阶，不能当噪声忽略。两个后果：(1) **标定**时若忽略杆臂，会把这部分系统性地吸收进加速度计偏置 $\mathbf b^a$ 的估计里，造成偏置随运动“漂移”的假象；(2) 若角加速度 $\dot{\boldsymbol\omega}_b^b$ 不在状态里，可用相邻两次陀螺读数差分近似，或（小杆臂时）直接略去后两项退回标准模型。这与 Barfoot 把 $\dot{\boldsymbol\omega}$ 列为可选状态量的做法一致 [Barfoot, 2024]。

> [!CAUTION]
> **陷阱：编程陷阱：把杆臂当成纯平移外参，漏掉旋转引入的加速度**
>
> 错误做法：以为“传感器不在体心”只需在位置上加个常偏移 $\mathbf r_b^{sb}$，把加速度计读数当作体原点比力直接用。现象：静止或匀速直线时一切正常，一旦设备*旋转*就出现与角速度相关的残差，VIO/INS 在转弯、甩动段精度骤降、偏置估计乱跳。根本原因：杆臂在旋转下产生 [式 (3.8)](#eq-imu-accel-leverarm) 的切向 $+$ 向心项，这是*加速度*层面的效应，平移偏移补不掉。正确做法：要么把 $\{\mathbf r_b^{sb},\mathbf R_{sb}\}$ 标定准确、按 [式 (3.8)](#eq-imu-accel-leverarm) 补偿（需要 $\boldsymbol\omega_b^b$ 甚至 $\dot{\boldsymbol\omega}_b^b$），要么确认杆臂足够小（$\|\mathbf r_b^{sb}\|\cdot\|\boldsymbol\omega\|^2\ll$ 加计噪声）后*有意*略去并在文档里写明该近似。

> [!NOTE]
> **注**
>
> **杆臂与预积分.**后续 [第 3.4 节](#sec-imu-preint) 的预积分推导沿用 [第 3.2.1 节](#subsec-imu-std-model) 的标准模型（传感器系 $\equiv$ 体系、$\mathbf r_b^{sb}=\mathbf 0$、$\mathbf R_{sb}=\mathbf I$），把杆臂视为已在原始读数上补偿掉、或小到可忽略。这样做的理由是：杆臂修正只依赖瞬时 $\boldsymbol\omega_b^b,\dot{\boldsymbol\omega}_b^b$ 与已知外参，可在*预积分之前*逐采样地从 $\tilde{\mathbf a}$ 中减去，不改变预积分“分离初态与重力”的代数结构。需要在线估计杆臂/外参的情形（如自标定）属标定专题，与 [第 3.2.3 节](#subsec-imu-ext-model) 的内参模型并列为“更精细的测量模型”。

<a id="subsec-imu-ext-model"></a>
### 扩展测量模型：尺度、失准与 g-敏感
[式 (3.1)](#eq-imu-gyro)、[式 (3.2)](#eq-imu-accel) 在机器人中常已够用，但（重）标定传感器平台时需更精细的模型，把制造缺陷显式建模。

**加速度计失准 $+$ 尺度误差**：引入形状矩阵 $\mathbf T_a$，

<a id="eq-imu-accel-ext"></a>

$$
\tilde{\mathbf a}(t)=\mathbf T_a\,\mathbf R_{wb}^\top(t)\big(\mathbf a^w(t)-\mathbf g^w\big)+\mathbf b^a(t)+\boldsymbol\eta^a(t), \tag{3.9}
$$

$\mathbf T_a$（$3\times3$）建模三轴的尺度误差（对角）与轴间失准（非对角），可由内参标定确定；尺度误差还可含温度相关分量 [carlone2026handbook, 2026]。**陀螺失准 $+$ 尺度误差**：

<a id="eq-imu-gyro-ext"></a>

$$
\tilde{\boldsymbol\omega}(t)=\mathbf T_g\,\boldsymbol\omega_b^b(t)+\mathbf b^g(t)+\boldsymbol\eta^g(t). \tag{3.10}
$$

**g-敏感**（陀螺受加速度影响）：若该影响在白噪声 $\boldsymbol\eta^g$ 量级内可忽略；某些 MEMS 中更显著，建模为

<a id="eq-imu-gsens"></a>

$$
\tilde{\boldsymbol\omega}(t)=\mathbf T_g\,\boldsymbol\omega_b^b(t)+\mathbf T_s\,\mathbf R_{wb}^\top(t)(\mathbf a^w(t)-\mathbf g^w)+\mathbf b^g(t)+\boldsymbol\eta^g(t), \tag{3.11}
$$

其中 $\mathbf T_s$ 是 g-敏感矩阵，可在标定中估计 [carlone2026handbook, 2026]。

**完整内参模型（OpenVINS 谱系）。** 更系统的处理把陀螺系 $\{w\}$ 与加速度计系 $\{a\}$ 区分开，并允许它们相对一个基惯性系 $\{I\}$ 有各自的旋转 [Yang et al., 2023]。原始读数：

<a id="eq-imu-intr-gyro"></a>
<a id="eq-imu-intr-accel"></a>

$$
\begin{align*}
{}^w\boldsymbol\omega_m&=\mathbf T_w\,{}^w_I\mathbf R\,{}^I\boldsymbol\omega+\mathbf T_g\,{}^I\mathbf a+\mathbf b_g+\mathbf n_g, \tag{3.12} \\
{}^a\mathbf a_m&=\mathbf T_a\,{}^a_I\mathbf R\,{}^I\mathbf a+\mathbf b_a+\mathbf n_a, \tag{3.13}
\end{align*}
$$

其中 $\mathbf T_w,\mathbf T_a$ 是可逆的尺度-失准阵，$\mathbf T_g$ 是 g-敏感阵。求真值（校正后量）时用其逆 $\mathbf D_w=\mathbf T_w^{-1},\mathbf D_a=\mathbf T_a^{-1}$：

<a id="eq-imu-intr-gyro-inv"></a>
<a id="eq-imu-intr-accel-inv"></a>

$$
\begin{align*}
{}^I\boldsymbol\omega&={}^I_w\mathbf R\,\mathbf D_w\big({}^w\boldsymbol\omega_m-\mathbf T_g\,{}^I\mathbf a-\mathbf b_g-\mathbf n_g\big), \tag{3.14} \\
{}^I\mathbf a&={}^I_a\mathbf R\,\mathbf D_a\big({}^a\mathbf a_m-\mathbf b_a-\mathbf n_a\big). \tag{3.15}
\end{align*}
$$

实践中标定 $\mathbf D_a,\mathbf D_w$、$\mathbf T_g$ 以及 ${}^I_w\mathbf R$ 与 ${}^I_a\mathbf R$ 之**一**（基惯性系与其一重合）——同时标二者会因过参数化使 IMU–相机旋转不可观 [Yang et al., 2023]。尺度-失准阵的形态有上三角、下三角（Kalibr/Rehder 模型）与全阵（把旋转并入）等变体，参数个数从 6 到 9 不等。

<a id="tab-imu-intrinsics"></a>

*表 3.1：IMU 完整内参模型的几种代表变体（OpenVINS 谱系 [Yang et al., 2023]）*

| 模型 | 维数 | $\mathbf D_w$ | $\mathbf D_a$ | ${}^I_w\mathbf R$ | ${}^I_a\mathbf R$ | $\mathbf T_g$ |
|:---|:---|:---|:---|:---|:---|:---|
| imu0（理想，本章预积分默认） | 0 | $\mathbf I$ | $\mathbf I$ | $\mathbf I$ | $\mathbf I$ | $\mathbf 0$ |
| imu1 | 15 | 上三角 6 | 上三角 6 | 标 | – | – |
| imu2 | 15 | 上三角 6 | 上三角 6 | – | 标 | – |
| imu6（$=$ Kalibr/Rehder） | 24 | 下三角 6 | 下三角 6 | 标 | – | 全阵 9 |
| imu11 | 21 | 上三角 6 | 上三角 6 | 标 | – | 上三角 6 |

> [!NOTE]
> **注**
>
> **本章预积分的内参前提.**后续 [第 3.4 节](#sec-imu-preint) 起的预积分推导采用理想模型（imu0）：$\mathbf T_a=\mathbf T_g=\mathbf I$、$\mathbf T_s=\mathbf 0$、$\{I\}=\{w\}=\{a\}$，只保留偏置与白噪声。[式 (3.9)](#eq-imu-accel-ext) 到 [式 (3.15)](#eq-imu-intr-accel-inv) 的完整内参作为*更精细的测量模型*留给标定与高精度标定专题；其数值结论是：g-敏感 $\mathbf T_g$ 项通常比其他内参小 1–2 个数量级，系统性能对它不敏感 [Yang et al., 2023]。

> [!CAUTION]
> **陷阱：思维陷阱：以为“尺度误差”和“偏置”是一回事**
>
> 新手想法：“反正都是误差，拿一个标量乘上去/加上去差不多。”实际上：偏置 $\mathbf b$ 是*加性*的、即使静止（真值为零）也存在，且*缓变*（随机游走）；尺度/失准 $\mathbf T$ 是*乘性*的、*确定性*的，**只在被测真值非零时显现**。对陀螺，静止时真值近似为零（地球自转可忽略时），尺度/失准只在转动时显现；对加速度计，静止时真值是比力 $-\mathbf R^\top\mathbf g$，模长就是 $g$，重力本身就是激励，尺度/失准照样作用在它上面。正确思维：偏置进状态向量、在线估计（随机游走因子）；尺度/失准是内参、离线标定或当作慢变状态。自检：让设备静止——陀螺偏置可观（直接读平均），陀螺尺度误差不可观（没有激励）；加速度计则不同，单一静止姿态下偏置与重力投影、尺度误差混在一起，读平均分不开，要摆多个静止姿态（翻转）才能把偏置与尺度/失准分开。

> [!WARNING]
> **练习**
>
> 1.  把一台理想（无噪、无偏）IMU 静置于水平桌面，世界系取 ENU。写出陀螺与加速度计的理论读数。
>
> 2.  由 [式 (3.2)](#eq-imu-accel) 解出 $\mathbf a^w$，并验证 [洞见 3.2](#ins-specific-force) 中“静止读 $-\mathbf R_{wb}^\top\mathbf g^w$”。
>
> 3.  设某 MEMS 的 g-敏感使 $1\,g$ 的横向加速度引入 $0.1\,^\circ/\mathrm s$ 的陀螺误差。若该 IMU 陀螺白噪声标准差为 $0.05\,^\circ/\mathrm s$，论证为何在剧烈运动下 g-敏感不可忽略。

<a id="sec-imu-kinematics"></a>
## 连续与离散运动学
有了测量模型，下一步是写出运动如何随测量演化。捷联惯导（strapdown，IMU 刚固连载体）的连续时间运动学模型：

<a id="eq-imu-kin-cont"></a>

$$
\dot{\mathbf R}_{wb}=\mathbf R_{wb}\,(\boldsymbol\omega_b^b)^\wedge,\qquad
  \dot{\mathbf v}^w=\mathbf a^w,\qquad
  \dot{\mathbf p}^w=\mathbf v^w. \tag{3.16}
$$

第一式刻画体系相对世界系的旋转演化（与 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 $\dot{\mathbf R}=\mathbf R\boldsymbol\omega^\wedge$ 一致），后两式是平凡的“加速度积分得速度、速度积分得位置”。

> [!NOTE]
> **推导：姿态微分方程的捷联推导**
>
> 为巩固 [式 (3.16)](#eq-imu-kin-cont) 第一式，给出 Woodman 式的直接推导 [Woodman, 2007]。用方向余弦阵 $\mathbf R(t)$（每列是体轴在世界系的单位向量），有 $\mathbf R(t+\delta t)=\mathbf R(t)\mathbf A(t)$，$\mathbf A(t)$ 是体系从 $t$ 到 $t+\delta t$ 的微转动。小角近似 $\mathbf A(t)=\mathbf I+\delta\boldsymbol\Psi$，其中
>
>
> $$
> \delta\boldsymbol\Psi=\begin{bmatrix}0&-\delta\psi&\delta\theta\\\delta\psi&0&-\delta\phi\\-\delta\theta&\delta\phi&0\end{bmatrix}
> $$
>
>
> 是绕体轴 $x,y,z$ 三个小转角的反对称阵。代入差商定义：
>
>
> $$
> \dot{\mathbf R}(t)=\lim_{\delta t\to0}\frac{\mathbf R(t)(\mathbf I+\delta\boldsymbol\Psi)-\mathbf R(t)}{\delta t}
>   =\mathbf R(t)\lim_{\delta t\to0}\frac{\delta\boldsymbol\Psi}{\delta t}=\mathbf R(t)\,\boldsymbol\Omega(t),
> $$
>
>
> 而 $\lim_{\delta t\to0}\delta\boldsymbol\Psi/\delta t=\boldsymbol\Omega(t)=(\boldsymbol\omega_b^b)^\wedge$ 正是角速度的反对称形式。这与 [式 (3.16)](#eq-imu-kin-cont) 第一式逐字相同（$\mathbf R\equiv\mathbf R_{wb}$，$\boldsymbol\Omega\equiv(\boldsymbol\omega_b^b)^\wedge$）。离散单步把 $\int_t^{t+\delta t}\boldsymbol\Omega\,dt=\mathbf B$ 代入指数 $\mathbf C(t{+}\delta t)=\mathbf C(t)\exp(\mathbf B)$，记 $\sigma=\|\boldsymbol\omega_b\delta t\|$ 并用反对称阵幂性质 $\mathbf B^3=-\sigma^2\mathbf B$ 整理 Taylor 级数，恰得罗德里格斯形式 $\mathbf C(t{+}\delta t)=\mathbf C(t)\big(\mathbf I+\tfrac{\sin\sigma}{\sigma}\mathbf B+\tfrac{1-\cos\sigma}{\sigma^2}\mathbf B^2\big)$——即 [式 (3.18)](#eq-imu-euler) 第一式的展开。

<a id="subsec-imu-euler"></a>
### 积分与欧拉离散化
把 [式 (3.16)](#eq-imu-kin-cont) 在 $[t,t+\Delta t]$ 上积分（$\Delta t$ 为 IMU 采样周期）：

<a id="eq-imu-int-exact"></a>

$$
\begin{align*}
\mathbf R_{wb}(t+\Delta t)&=\mathbf R_{wb}(t)\,\mathrm{Exp}\!\Big(\!\int_t^{t+\Delta t}\!\boldsymbol\omega_b^b(\tau)\,d\tau\Big), \\
\mathbf v^w(t+\Delta t)&=\mathbf v^w(t)+\int_t^{t+\Delta t}\!\mathbf a^w(\tau)\,d\tau, \tag{3.17} \\
\mathbf p^w(t+\Delta t)&=\mathbf p^w(t)+\mathbf v^w(t)\,\Delta t+\iint_t^{t+\Delta t}\!\mathbf a^w(\tau)\,d\tau^2.
\end{align*}
$$

第一式假设角速度的*方向*在区间内不变。进一步假设 $\mathbf a^w,\boldsymbol\omega_b^b$ 在 $[t,t+\Delta t]$ 内**保持常值**（零阶保持/欧拉积分）：

<a id="eq-imu-euler"></a>

$$
\mathbf R_{wb}(t{+}\Delta t)=\mathbf R_{wb}(t)\mathrm{Exp}\!\big(\boldsymbol\omega_b^b(t)\Delta t\big),\quad
  \mathbf v^w(t{+}\Delta t)=\mathbf v^w(t)+\mathbf a^w(t)\Delta t,\quad
  \mathbf p^w(t{+}\Delta t)=\mathbf p^w(t)+\mathbf v^w(t)\Delta t+\tfrac12\mathbf a^w(t)\Delta t^2. \tag{3.18}
$$

用测量模型 [式 (3.1)](#eq-imu-gyro)、[式 (3.2)](#eq-imu-accel) 把 $\mathbf a^w,\boldsymbol\omega_b^b$ 写成测量的函数——从 [式 (3.1)](#eq-imu-gyro) 得 $\boldsymbol\omega_b^b=\tilde{\boldsymbol\omega}-\mathbf b^g-\boldsymbol\eta^{gd}$，从 [式 (3.2)](#eq-imu-accel) 得 $\mathbf a^w=\mathbf R(\tilde{\mathbf a}-\mathbf b^a-\boldsymbol\eta^{ad})+\mathbf g$——代入 [式 (3.18)](#eq-imu-euler)（下文起省略坐标系下标，记号无歧义）：

<a id="eq-imu-euler-meas"></a>

$$
\begin{align*}
\mathbf R(t{+}\Delta t)&=\mathbf R(t)\,\mathrm{Exp}\!\big((\tilde{\boldsymbol\omega}(t)-\mathbf b^g(t)-\boldsymbol\eta^{gd}(t))\Delta t\big), \\
\mathbf v(t{+}\Delta t)&=\mathbf v(t)+\mathbf g\Delta t+\mathbf R(t)\big(\tilde{\mathbf a}(t)-\mathbf b^a(t)-\boldsymbol\eta^{ad}(t)\big)\Delta t, \tag{3.19} \\
\mathbf p(t{+}\Delta t)&=\mathbf p(t)+\mathbf v(t)\Delta t+\tfrac12\mathbf g\Delta t^2+\tfrac12\mathbf R(t)\big(\tilde{\mathbf a}(t)-\mathbf b^a(t)-\boldsymbol\eta^{ad}(t)\big)\Delta t^2.
\end{align*}
$$

这里 $\boldsymbol\eta^{gd},\boldsymbol\eta^{ad}$ 是*离散时间*噪声（见 [第 3.3.3 节](#subsec-cont-disc-noise)）。

> [!NOTE]
> **注**
>
> **近似的有效域.**[式 (3.19)](#eq-imu-euler-meas) 的速度、位置更新假设区间内姿态 $\mathbf R(t)$ 恒定，对非零旋转速率*并非* [式 (3.16)](#eq-imu-kin-cont) 的精确解；高频 IMU（$\Delta t$ 小）缓解此误差。采用此一阶欧拉是因其简单、便于建模与不确定度传播；慢率 IMU 可用更高阶数值积分或连续时间预积分（[第 3.10 节](#sec-imu-advanced)）。

<a id="subsec-strapdown-error"></a>
### 捷联机理：误差如何随积分放大
为体会 [第 3.1 节](#sec-imu-why) 的“$60\,\mathrm s$ 漂 $150\,\mathrm m$”，看 Woodman 对误差经积分放大的定量分析 [Woodman, 2007]。

**常值偏置.**陀螺常值偏置 $\epsilon$ 经一次积分使姿态误差*线性*增长 $\theta(t)=\epsilon\cdot t$；加速度计常值偏置 $\epsilon$ 经*二次*积分使位置误差*二次*增长 $s(t)=\tfrac12\epsilon t^2$。

**白噪声.**设白噪声序列 $\{N_i\}$，$E(N_i)=0$、$\mathrm{Var}(N_i)=\sigma^2$、互不相关。矩形法积分 $\int_0^t\epsilon\,d\tau=\delta t\sum_{i=1}^nN_i$（$t=n\delta t$），其期望为零，方差

$$
\mathrm{Var}\Big[\int_0^t\epsilon\,d\tau\Big]=\delta t^2\cdot n\cdot\sigma^2=\delta t\cdot t\cdot\sigma^2
  \;\Rightarrow\; \sigma_\theta(t)=\sigma\sqrt{\delta t\cdot t}\propto\sqrt t,
$$

即陀螺白噪声引入姿态的**角度随机游走**（$\propto\sqrt t$）。加速度计白噪声经二次积分则使位置误差 $\propto t^{3/2}$：

$$
\mathrm{Var}\Big[\iint\epsilon\Big]=\delta t^4\sum_{i=1}^n(n-i+1)^2\sigma^2\approx\tfrac13\delta t\cdot t^3\cdot\sigma^2
  \;\Rightarrow\;\sigma_s(t)\approx\sigma\,t^{3/2}\sqrt{\tfrac{\delta t}{3}}.
$$

<a id="ins-gravity-tilt"></a>

> [!TIP]
> **洞见 3.4：重力-倾斜耦合：姿态误差为何主导位置的三次方发散**
>
> 捷联惯导从竖直加速度里减掉 $1g$ 才得运动加速度。若陀螺存在常值零偏 $\epsilon_g$，一次积分产生线性增长的倾斜误差 $\epsilon(t)=\epsilon_g t$，会把幅度 $g\sin(\epsilon_g t)\approx g\epsilon_g t$ 的重力分量错误投到水平轴，再经速度、位置二次积分导致水平位置误差按时间的**三次方** $\tfrac{1}{6}g\epsilon_g t^3$ 发散；竖直轴残余仅 $g(1-\cos\epsilon)$（小倾角时为二阶小量） [Woodman, 2007]。因此小倾斜误差造成的位置漂移主要集中在水平面，且**陀螺误差经重力投影是无辅助捷联惯导发散的主导路径**。更严谨地说，纯惯性发散是有明确前提的：*在既无外部观测又无运动模式先验的纯牛顿捷联积分下，位置误差随时间三次方发散*；一旦引入运动学约束（如足端零速更新 ZUPT、腿式接触约束 [第 15 章](15_腿式里程计.md)）或针对特定运动分布的学习运动先验（如行人步态下的 RoNIN [Herath et al., 2020]、TLIO [Liu et al., 2020]，见 [第 3.10.4 节](#subsec-advanced-misc)），速度漂移即可在相应工况下得到有效约束。

<a id="tab-imu-error-sources"></a>

*表 3.2：IMU 误差源及其经积分的增长律（捷联惯导 [Woodman, 2007]）*

| 误差类型 | 描述 | 积分结果 |
|:---|:---|:---|
| 常值偏置（陀螺） | $\epsilon$ | 姿态线性增长 $\theta=\epsilon t$ |
| 常值偏置（加计） | $\epsilon$ | 位置二次增长 $s=\tfrac12\epsilon t^2$ |
| 白噪声（陀螺） | 标准差 $\sigma$ | 角度随机游走 $\propto\sqrt t$ |
| 白噪声（加计） | 标准差 $\sigma$ | 位置二阶随机游走 $\propto t^{3/2}$ |
| 偏置不稳定 | 随机游走建模 | 角度二阶、位置三阶随机游走 |
| 温度 | 温度相关残余偏置 | 同常值偏置（线性/二次） |
| 标定（尺度/失准） | 确定性 | 陀螺：转动时显现，漂移正比转速与时长 <br> 加计：重力即激励，多姿态静态可标定 |

<a id="subsec-cont-disc-noise"></a>
### 连续$\leftrightarrow$离散噪声协方差
**手册给连续谱密度，代码要离散方差。** IMU 数据手册给的噪声参数是*连续时间*量（功率谱密度的平方根），而离散积分要用*离散*时间方差。两者由采样周期 $\Delta t$ 联系。对白噪声 [Forster et al., 2017; Rehder et al., 2016]：

<a id="eq-noise-white-disc"></a>

$$
\mathrm{Cov}(\boldsymbol\eta^{gd}(t))=\frac{1}{\Delta t}\,\mathrm{Cov}(\boldsymbol\eta^{g}(t)),\qquad
  \mathrm{Cov}(\boldsymbol\eta^{ad}(t))=\frac{1}{\Delta t}\,\mathrm{Cov}(\boldsymbol\eta^{a}(t)). \tag{3.20}
$$

对偏置随机游走（[第 3.5.4 节](#subsec-bias-model)）则*相反*——乘以 $\Delta t_{ij}$：

<a id="eq-noise-rw-disc"></a>

$$
\boldsymbol\Sigma^{bgd}=\Delta t_{ij}\,\mathrm{Cov}(\boldsymbol\eta^{bg}),\qquad
  \boldsymbol\Sigma^{bad}=\Delta t_{ij}\,\mathrm{Cov}(\boldsymbol\eta^{ba}). \tag{3.21}
$$

用 Kalibr 的写法（逐轴标准差） [Rehder et al., 2016]，等价地：

<a id="eq-kalibr-conv"></a>

$$
\sigma_{g,d}=\frac{\sigma_g}{\sqrt{\Delta t}}\quad(\text{白噪声}),\qquad
  \sigma_{bg,d}=\sigma_{bg}\sqrt{\Delta t}\quad(\text{随机游走}). \tag{3.22}
$$

两套写法完全一致：$\sigma_{g,d}^2=\sigma_g^2/\Delta t$ 即 [式 (3.20)](#eq-noise-white-disc)，$\sigma_{bg,d}^2=\sigma_{bg}^2\Delta t$ 即 [式 (3.21)](#eq-noise-rw-disc)。

<a id="ins-dt-direction"></a>

> [!TIP]
> **洞见 3.5：方向相反的两个 $\Delta t$**
>
> *离散*白噪声方差随采样*越快越大*（$\propto1/\Delta t$）。这不矛盾：每步方差虽是 $\sigma_c^2/\Delta t$，但每步只作用 $\Delta t$，对积分的贡献方差是 $\sigma_c^2\Delta t$；积一段固定时长 $T$（共 $T/\Delta t$ 步）得 $\sigma_c^2 T$——*与采样率无关*（这正是手册用 $^\circ/\sqrt{\mathrm h}$ 这种与采样率无关的量报 ARW 的原因）。随机游走方差随时长*越长越大*（$\propto\Delta t$）：偏置是缓慢漂移，时间越长漂得越远。把这两个方向记反，是预积分协方差出错的高频原因。

> [!CAUTION]
> **陷阱：编程陷阱：把手册的 ARW 单位直接当 $\sigma_g$**
>
> 错误做法：手册给陀螺角度随机游走 $\mathrm{ARW}=0.2\,^\circ/\sqrt{\mathrm h}$，直接填进 $\sigma_g$。现象：协方差量级错几个数量级，预积分因子权重严重失衡，IMU 约束几乎不起作用或主导一切。根本原因：Kalibr 的 $\sigma_g$ 单位是 $\mathrm{rad}/\mathrm s/\sqrt{\mathrm{Hz}}=\mathrm{rad}/\sqrt{\mathrm s}$（连续谱密度的平方根），与手册 $\,^\circ/\sqrt{\mathrm h}$ 相差角度$\to$弧度（$\times\pi/180$）与 $\sqrt{\mathrm h}\to\sqrt{\mathrm s}$（$\times1/\sqrt{3600}=1/60$）两重换算。正确做法：$\sigma_g[\mathrm{rad}/\sqrt s]=\mathrm{ARW}[\,^\circ/\sqrt h]\cdot\frac{\pi}{180}\cdot\frac{1}{60}$。自检：用 Allan 方差（[第 3.7.2 节](#subsec-allan)）从实采数据反推一遍，与手册对齐。

> [!WARNING]
> **练习**
>
> 1.  设陀螺连续白噪声 $\sigma_g=1.7\times10^{-4}\,\mathrm{rad}/\sqrt s$，IMU 率 $200\,\mathrm{Hz}$。算离散标准差 $\sigma_{g,d}$。
>
> 2.  推导 [式 (3.19)](#eq-imu-euler-meas) 中速度更新的 $+\mathbf g\Delta t$：从 [式 (3.2)](#eq-imu-accel) 解出 $\mathbf a^w$ 代入 [式 (3.18)](#eq-imu-euler)。
>
> 3.  解释为什么 [式 (3.20)](#eq-noise-white-disc) 与 [式 (3.21)](#eq-noise-rw-disc) 中 $\Delta t$ 的指数符号相反（用 [洞见 3.5](#ins-dt-direction)）。

<a id="subsec-imu-deadreckon"></a>
### 纯惯性递推作为里程计模块（及其漂移定量）
**把单步递推封装成一个能跑的里程计。** [第 3.3.1 节](#subsec-imu-euler) 已把连续运动学离散成单步递推 [式 (3.19)](#eq-imu-euler-meas)。把它*反复*调用、每来一帧 IMU 就推进一步状态，就得到一个最朴素的里程计——**纯惯性航位推算**（inertial dead-reckoning / strapdown integration）：不需要任何外部观测，仅凭 IMU 自身读数对位姿做二次积分，输出连续、高频、平滑的轨迹。前面 [第 3.1 节](#sec-imu-why) 与 [第 3.3.2 节](#subsec-strapdown-error) 已从*反面*说清它在无外部观测与运动先验时必然高阶发散；本小节换一个角度，把它当作一个真正**可实现、可复用的工程模块**来对待——这一视角是后续两件大事的共同地基：它既是误差状态滤波 ESKF（[《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md)）每个高频步的*预测*（propagation），又是 IMU 预积分（[第 3.4 节](#sec-imu-preint)）剥离噪声前的*裸积分*内核。换言之，预积分与组合导航并非凭空而来，它们都长在这条最简单的递推之上。

**递推（dead-reckoning）的累加形式。** 给定某时刻 $i$ 的已知状态 $(\mathbf R_i,\mathbf v_i,\mathbf p_i)$ 与该段内*常值*的偏置 $(\mathbf b_i^g,\mathbf b_i^a)$，把 [式 (3.19)](#eq-imu-euler-meas) 的去偏置、*暂略噪声*版本沿区间 $k=i,\dots,j-1$ 逐步累加，即得 $j$ 时刻状态 [Gao, 2023]：

<a id="eq-imu-deadreckon-accum"></a>

$$
\boxed{\;
\begin{aligned}
  \mathbf R_j&=\mathbf R_i\prod_{k=i}^{j-1}\mathrm{Exp}\!\big((\tilde{\boldsymbol\omega}_k-\mathbf b_i^g)\Delta t\big),\\
  \mathbf v_j&=\mathbf v_i+\sum_{k=i}^{j-1}\Big[\mathbf R_k(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t+\mathbf g\Delta t\Big],\\
  \mathbf p_j&=\mathbf p_i+\sum_{k=i}^{j-1}\Big[\mathbf v_k\Delta t+\tfrac12\mathbf g\Delta t^2+\tfrac12\mathbf R_k(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t^2\Big].
\end{aligned}
\;} \tag{3.23}
$$

读法：*用上一时刻状态加上当前 IMU 读数，推断下一时刻状态，再循环到所有时刻*。这正是“递推”二字的含义；累加里的每一项都来自单步 [式 (3.19)](#eq-imu-euler-meas)，无新物理。[式 (3.23)](#eq-imu-deadreckon-accum) 与 [第 3.4.1 节](#subsec-cross-kf) 的跨关键帧式 [式 (3.24)](#eq-imu-cross-kf) *几乎*逐字相同——唯一区别是后者**保留了噪声项** $\boldsymbol\eta_k^{gd},\boldsymbol\eta_k^{ad}$ 以便做不确定度分析。这并非巧合：预积分的出发点就是这条裸递推，区别只在“是否显式追踪噪声、是否把初态与重力剥离”（[洞见 3.1](#ins-imu-essence)）。

<a id="ins-imu-deadreckon-module"></a>

> [!TIP]
> **洞见 3.6：一条递推，三种身份**
>
> 同一组累加式 [式 (3.23)](#eq-imu-deadreckon-accum) 在本书出现三次，承担三种身份：(1) 作**无辅助里程计**——直接输出轨迹（本小节，无外部观测与运动先验时位置误差随时间三次方发散）；(2) 作 ESKF 的**预测**——[《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md) 把它当名义状态的传播、再叠误差状态协方差，靠外部观测（RTK/激光）周期性拉回；(3) 作预积分的**裸内核**——[第 3.4 节](#sec-imu-preint) 在它之上剥离噪声、解耦初态与重力，压成一条相对测量进因子图。看清“同一递推、不同封装”，是把惯性导航各章串成一条线的关键。

**数值积分的几种分法。** [式 (3.23)](#eq-imu-deadreckon-accum) 把区间内 $\boldsymbol\omega,\mathbf a$ 取为*区间起点*的读数（[第 3.3.1 节](#subsec-imu-euler) 的零阶保持/欧拉积分），是最简单的一种**起点积分**。它只是若干常见数值积分分法之一：把曲线下面积近似为矩形（起点或中点取值）或梯形，各有不同精度——见 [表 3.3](#tab-imu-integ-schemes)。物理本身的旋转与平移是连续的，而离散积分必然带来近似误差；采样越密（$\Delta t$ 越小）、积分阶次越高，误差越小。高频 IMU（$200$–$1000\,\mathrm{Hz}$）下起点积分已足够，故本书与多数实现取最简的欧拉分法；慢率 IMU 或对精度敏感时，可换中值/梯形积分，或用连续时间预积分（[第 3.10 节](#sec-imu-advanced)）。

<a id="tab-imu-integ-schemes"></a>

*表 3.3：IMU 递推中区间读数的几种数值积分分法（[式 (3.23)](#eq-imu-deadreckon-accum) 取“起点”一列）*

| 分法 | 区间内取值 | 说明 |
|:---|:---|:---|
| 起点积分（欧拉/零阶保持） | 用区间*起点* $(\tilde{\boldsymbol\omega}_k,\tilde{\mathbf a}_k)$ | 最简，本书与多数实现默认；高频下够用 |
| 中值积分 | 用区间*中点*（前后两读数平均） | 二阶精度，VINS-Mono 离散预积分用此 |
| 梯形积分 | 起点与终点读数的*梯形*面积 | 二阶精度，对线性变化的量更准 |
| 真实积分 | 连续积分的解析/高阶数值解 | 理想基准，仅作误差对照 |

**封装成模块：一个 IMU 积分器。** 工程上把上述递推封装成一个持续读取 IMU、维护自身状态的小类即可。下面给出一个教学用的简化实现（对照高翔开源工程 `slam_in_autonomous_driving` [Gao, 2023]）：它持有 $(\mathbf R,\mathbf v,\mathbf p)$、已知偏置 $(\mathbf b^g,\mathbf b^a)$ 与重力 $\mathbf g$，每来一帧 IMU 推进一步。

**代码：纯惯性递推积分器**

```cpp
// 状态: SO3 R_; Vec3 v_, p_; Vec3 bg_, ba_;        // 偏置取已知常值
// Vec3 gravity_ = Vec3(0, 0, -9.8);                // 世界系重力 (ENU, -z)
// double timestamp_;                               // 上一帧时间戳
void AddIMU(const IMU& imu) {
  double dt = imu.timestamp_ - timestamp_;
  if (dt > 0 && dt < 0.1) {                         // 仅当 dt 合理才递推 (防丢帧/跳变)
    // 注意 p, v, R 的更新顺序: p 用旧 v_/R_, v 用旧 R_, R 最后更新
    p_ = p_ + v_ * dt + 0.5 * gravity_ * dt * dt
            + 0.5 * (R_ * (imu.acce_ - ba_)) * dt * dt;   // eq:imu-deadreckon-accum 第三式
    v_ = v_ + R_ * (imu.acce_ - ba_) * dt + gravity_ * dt;// 第二式: 别忘 +g*dt
    R_ = R_ * Sophus::SO3d::exp((imu.gyro_ - bg_) * dt);  // 第一式: 右乘 Exp
  }
  timestamp_ = imu.timestamp_;                      // 更新时间戳
}
```

> [!CAUTION]
> **陷阱：编程陷阱：递推里漏掉 $+\mathbf g\Delta t$ / 更新顺序写反**
>
> 错误做法之一：照搬“速度 $=$ 速度 $+$ 加速度 $\times$ 时间”，忘了 [式 (3.23)](#eq-imu-deadreckon-accum) 第二式里的 $+\mathbf g\Delta t$。现象：静止时加速度计读数是 $\mathbf R^\top(\mathbf 0-\mathbf g)=[0,0,+9.8]^\top$（ENU、$\mathbf g=[0,0,-9.8]^\top$，与上面代码一致），漏掉重力后速度沿 $+z$（朝天）以 $9.8\,\mathrm{m/s}$ 每秒疯涨，一两秒内位置就飞离地面。根本原因：加速度计读的是*比力*（已减重力，见 [洞见 3.2](#ins-specific-force)），递推时必须把重力*加回去*。错误做法之二：先更新 $\mathbf R$ 或 $\mathbf v$ 再算 $\mathbf p$。现象：每步引入与 $\Delta t$ 同阶的系统偏移，轨迹整体偏。根本原因：$\mathbf p$ 的更新应当用*本步开始时*的 $\mathbf v,\mathbf R$。正确做法：严格按 $\mathbf p\to\mathbf v\to\mathbf R$ 的顺序更新（如上代码），或先把旧值存好——这与预积分量的更新顺序同理（[第 3.5.2 节](#subsec-iter-cov) 的同名陷阱）。

**漂移定量：跑一段真实数据会怎样。** 把车载 IMU 的一段数据送入上面的积分器（终端 `run_imu_integration`），观察现象：**姿态**（四元数）整体仍能保持稳定——倾斜/航向在短时间内只缓慢漂移；但**位置与速度很快发散**，车辆在可视化窗口里几秒内就冲出屏幕边缘。这与 [第 3.3.2 节](#subsec-strapdown-error) 的增长律完全一致：陀螺白噪声让姿态以 $\propto\sqrt t$ 慢漂（故四元数还“稳”），而加速度计偏置/噪声经*二次*积分让位置以 $\propto t^2$（常偏置）乃至 $\propto t^{3/2}$（白噪声）迅速增长；更严重的是姿态的微小倾斜误差经重力投影变成水平比力偏置，再二次积分放大（[洞见 3.4](#ins-gravity-tilt)）。[第 3.1 节](#sec-imu-why) 给的“消费级 MEMS 静置 $60\,\mathrm s$ 漂 $150\,\mathrm m$”正是这条曲线上的一个点。

<a id="ins-imu-deadreckon-drift"></a>

> [!TIP]
> **洞见 3.7：“姿态稳、位置飞”不是巧合**
>
> 纯惯性里程计的典型征兆——*方向还大致可信、位置已严重发散*——根源在积分次数不同：角速度积*一*次得姿态，加速度积*两*次得位置；同一量级的误差，二次积分的累积远快于一次。由此有一条工程直觉：IMU 适合在短时、高频地平滑插值，不宜*长时间*独立航位推算；它必须与一个能约束*绝对位置*的传感器（GNSS/RTK、激光-地图匹配、视觉）融合，由后者周期性地把漂移拉回。这正是组合导航（[《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md) 的 ESKF 应用、以及预积分进因子图）的全部出发点。

> [!WARNING]
> **练习**
>
> 1.  （手算）设 IMU 静置水平桌面、$\mathbf R=\mathbf I$、真值无运动，但加速度计有常值偏置 $\mathbf b^a=[0,0,0.1]^\top\,\mathrm{m/s^2}$（未被补偿）。用 [式 (3.23)](#eq-imu-deadreckon-accum) 推 $10\,\mathrm s$，估计 $z$ 向位置误差量级，并与 [表 3.2](#tab-imu-error-sources) 的“常值偏置（加计）$\propto t^2$”对照。
>
> 2.  （实现）把上面的 `AddIMU` 改成中值积分（区间内 $\boldsymbol\omega,\mathbf a$ 取前后两帧平均），对同一段数据比较末端位置漂移是否减小。
>
> 3.  （概念）为什么 [式 (3.23)](#eq-imu-deadreckon-accum) 把偏置取为该段*常值* $\mathbf b_i$ 是合理的近似？（提示：相邻两帧间偏置随机游走幅度 $\propto\sqrt{\Delta t}$，[第 3.5.4 节](#subsec-bias-model)。）这一假设将在 [第 3.4.2 节](#subsec-rel-increment) 的预积分里再次用到。
>
> 4.  （承上启下）对照 [式 (3.23)](#eq-imu-deadreckon-accum) 与 [式 (3.24)](#eq-imu-cross-kf)，指出二者唯一的形式差别，并说明这一差别为什么是“里程计”与“可放进优化的预积分”的分水岭。

<a id="sec-imu-preint"></a>
## SO(3) 流形上的 IMU 预积分
本节是全章核心。我们把 [式 (3.19)](#eq-imu-euler-meas) 的单步递推，沿两关键帧间所有区间累乘/累加，再做变量重组得到与初态、重力无关的相对增量，最后分离噪声得到可放进优化的*预积分测量模型*。

<a id="subsec-cross-kf"></a>
### 跨关键帧迭代积分
设因子图已建模了其它传感器测量（如 [第 5 章](05_视觉里程计.md) 的视觉测量），状态实例化在*关键帧*时刻 $t_i,t_j$（可以是每个相机帧、每个 LiDAR 扫描、或每 $n$ 个 IMU 测量）。对 $t_i,t_j$ 间所有 $\Delta t$ 区间迭代 [式 (3.19)](#eq-imu-euler-meas)（引入简写 $\Delta t_{ij}\doteq\sum_{k=i}^{j-1}\Delta t$，$(\cdot)_i\doteq(\cdot)(t_i)$）：

<a id="eq-imu-cross-kf"></a>

$$
\begin{align*}
\mathbf R_j&=\mathbf R_i\prod_{k=i}^{j-1}\mathrm{Exp}\!\big((\tilde{\boldsymbol\omega}_k-\mathbf b_k^g-\boldsymbol\eta_k^{gd})\Delta t\big), \\
\mathbf v_j&=\mathbf v_i+\mathbf g\Delta t_{ij}+\sum_{k=i}^{j-1}\mathbf R_k(\tilde{\mathbf a}_k-\mathbf b_k^a-\boldsymbol\eta_k^{ad})\Delta t, \tag{3.24} \\
\mathbf p_j&=\mathbf p_i+\sum_{k=i}^{j-1}\Big[\mathbf v_k\Delta t+\tfrac12\mathbf g\Delta t^2+\tfrac12\mathbf R_k(\tilde{\mathbf a}_k-\mathbf b_k^a-\boldsymbol\eta_k^{ad})\Delta t^2\Big].
\end{align*}
$$

[式 (3.24)](#eq-imu-cross-kf) 已给出 $t_i,t_j$ 间运动估计，但缺点是：当 $t_i$ 处线性化点改变（如 Gauss–Newton 每次迭代调整 $\mathbf R_i$）时，整段积分必须重做——$\mathbf R_i$ 一变，所有未来旋转 $\mathbf R_k$ 都变，求和与连乘都要重算。这正是 [第 3.1 节](#sec-imu-why) 提到的难题。

<a id="fig-imu-preint-timeline"></a>

![图 3.1](assets/fig_imu_preint_timeline.svg)

*图 3.1：预积分把两关键帧 $t_i,t_j$ 之间的全部高频 IMU 测量压缩成一条相对运动测量，再进因子图。*

<a id="subsec-rel-increment"></a>
### 相对运动增量定义
**核心做法：把依赖初态、重力的项剥出去。** 为避免重算，定义如下**与 $t_i$ 处位姿、速度无关**的相对增量：

<a id="eq-imu-rel-increment"></a>

$$
\begin{align*}
\Delta\mathbf R_{ij}&\doteq\mathbf R_i^\top\mathbf R_j=\prod_{k=i}^{j-1}\mathrm{Exp}\!\big((\tilde{\boldsymbol\omega}_k-\mathbf b_k^g-\boldsymbol\eta_k^{gd})\Delta t\big), \\
\Delta\mathbf v_{ij}&\doteq\mathbf R_i^\top(\mathbf v_j-\mathbf v_i-\mathbf g\Delta t_{ij})=\sum_{k=i}^{j-1}\Delta\mathbf R_{ik}(\tilde{\mathbf a}_k-\mathbf b_k^a-\boldsymbol\eta_k^{ad})\Delta t, \tag{3.25} \\
\Delta\mathbf p_{ij}&\doteq\mathbf R_i^\top\Big(\mathbf p_j-\mathbf p_i-\mathbf v_i\Delta t_{ij}-\tfrac12\mathbf g\Delta t_{ij}^2\Big)=\sum_{k=i}^{j-1}\Big[\Delta\mathbf v_{ik}\Delta t+\tfrac12\Delta\mathbf R_{ik}(\tilde{\mathbf a}_k-\mathbf b_k^a-\boldsymbol\eta_k^{ad})\Delta t^2\Big],
\end{align*}
$$

其中 $\Delta\mathbf R_{ik}\doteq\mathbf R_i^\top\mathbf R_k$，$\Delta\mathbf v_{ik}\doteq\mathbf R_i^\top(\mathbf v_k-\mathbf v_i-\mathbf g\Delta t_{ik})$。每个等式左端是“状态的函数”，右端是“纯测量累加”——右端可直接由两关键帧间的惯性测量算出，与 $\mathbf R_i,\mathbf v_i,\mathbf p_i,\mathbf g$ 无关。

> [!CAUTION]
> **陷阱：概念误区：把 $\Delta\mathbf v_{ij},\Delta\mathbf p_{ij}$ 当成真实的速度/位置变化**
>
> 新手想法：“$\Delta\mathbf v_{ij}$ 当然就是 $\mathbf v_j-\mathbf v_i$ 嘛。”**不是**。与“delta 旋转” $\Delta\mathbf R_{ij}=\mathbf R_i^\top\mathbf R_j$（确是相对旋转）不同，$\Delta\mathbf v_{ij},\Delta\mathbf p_{ij}$ *并非*物理上的速度/位置变化，而是被*刻意*定义成使 [式 (3.25)](#eq-imu-rel-increment) 右端独立于 $i$ 时刻状态与重力的量 [Forster et al., 2017]。它们扣掉了 $\mathbf g\Delta t_{ij}$、$\mathbf v_i\Delta t_{ij}$ 等项，又左乘 $\mathbf R_i^\top$ 转进体系。理解这一点，才不会在写残差时把重力项漏掉或加错。

遗留问题：[式 (3.25)](#eq-imu-rel-increment) 右端仍是*偏置*的函数（每项含 $\mathbf b_k^g,\mathbf b_k^a$）。分两步处理：先假设两关键帧间偏置**常值**

<a id="eq-bias-const"></a>

$$
\mathbf b_i^g=\mathbf b_{i+1}^g=\dots=\mathbf b_{j-1}^g,\qquad \mathbf b_i^a=\mathbf b_{i+1}^a=\dots=\mathbf b_{j-1}^a, \tag{3.26}
$$

并设 $\mathbf b_i$ 已知（本节）；[第 3.5.3 节](#subsec-bias-correction) 再处理偏置估计变化时如何免重积分。

<a id="subsec-noise-separation"></a>
### 分离噪声：预积分测量模型
目标：把 [式 (3.25)](#eq-imu-rel-increment) 变形，使噪声从“嵌在测量内部”变为“附加在末尾的小扰动”，从而能定义清楚的测量似然。全程反复调用 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的两条恒等式：

<a id="eq-lie-firstorder"></a>
<a id="eq-lie-adjoint"></a>

$$
\begin{align*}
\mathrm{Exp}(\boldsymbol\phi+\delta\boldsymbol\phi)&\approx\mathrm{Exp}(\boldsymbol\phi)\,\mathrm{Exp}\!\big(\mathbf J_r(\boldsymbol\phi)\,\delta\boldsymbol\phi\big), \tag{3.27} \\
\mathrm{Exp}(\boldsymbol\phi)\,\mathbf R&=\mathbf R\,\mathrm{Exp}(\mathbf R^\top\boldsymbol\phi), \tag{3.28}
\end{align*}
$$

以及一阶近似 $\exp(\boldsymbol\phi^\wedge)\approx\mathbf I+\boldsymbol\phi^\wedge$ 和反对称交换 $\mathbf a^\wedge\mathbf b=-\mathbf b^\wedge\mathbf a$。

> [!NOTE]
> **推导：旋转增量的噪声分离**
>
> 对 [式 (3.25)](#eq-imu-rel-increment) 中 $\Delta\mathbf R_{ij}$ 的连乘，逐因子用 [式 (3.27)](#eq-lie-firstorder) 把小噪声 $-\boldsymbol\eta_k^{gd}\Delta t$ 当作 $\delta\boldsymbol\phi$ 分裂出来（并依 [式 (3.26)](#eq-bias-const) 把随 $k$ 变的 $\mathbf b_k^g$ 替为常值 $\mathbf b_i^g$）：
>
>
> $$
> \Delta\mathbf R_{ij}\overset{\eqref{eq:lie-firstorder}}{\simeq}\prod_{k=i}^{j-1}\Big[\mathrm{Exp}\big((\tilde{\boldsymbol\omega}_k-\mathbf b_i^g)\Delta t\big)\,\mathrm{Exp}\big(-\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t\big)\Big],
>   \quad \mathbf J_r^k\doteq\mathbf J_r\!\big((\tilde{\boldsymbol\omega}_k-\mathbf b_i^g)\Delta t\big).
> $$
>
>
> 再用伴随恒等式 [式 (3.28)](#eq-lie-adjoint)，把每个噪声项 $\mathrm{Exp}(-\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t)$ 依次“穿过”其右侧的无噪旋转，移到整个连乘末尾。每穿过一次，扰动被左乘一次相应的 $\Delta\tilde{\mathbf R}_{k+1\,j}^\top$：
>
>
> $$
> \Delta\mathbf R_{ij}\overset{\eqref{eq:lie-adjoint}}{=}\Delta\tilde{\mathbf R}_{ij}\prod_{k=i}^{j-1}\mathrm{Exp}\!\big(-\Delta\tilde{\mathbf R}_{k+1\,j}^\top\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t\big)\doteq\Delta\tilde{\mathbf R}_{ij}\,\mathrm{Exp}(-\delta\boldsymbol\phi_{ij}),
> $$
>
>
> 其中定义**预积分旋转测量**与其噪声
>
>
> $$
> \Delta\tilde{\mathbf R}_{ij}\doteq\prod_{k=i}^{j-1}\mathrm{Exp}\!\big((\tilde{\boldsymbol\omega}_k-\mathbf b_i^g)\Delta t\big),\qquad
>   \mathrm{Exp}(-\delta\boldsymbol\phi_{ij})\doteq\prod_{k=i}^{j-1}\mathrm{Exp}\!\big(-\Delta\tilde{\mathbf R}_{k+1\,j}^\top\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t\big).
> $$
>

> [!NOTE]
> **推导：速度与位置增量的噪声分离**
>
> 把上式 $\Delta\mathbf R_{ik}=\Delta\tilde{\mathbf R}_{ik}\mathrm{Exp}(-\delta\boldsymbol\phi_{ik})$ 代回 [式 (3.25)](#eq-imu-rel-increment) 的 $\Delta\mathbf v_{ij}$，对 $\mathrm{Exp}(-\delta\boldsymbol\phi_{ik})$ 用一阶近似 $\mathbf I-\delta\boldsymbol\phi_{ik}^\wedge$，丢弃高阶噪声项：
>
>
> $$
> \Delta\mathbf v_{ij}\simeq\sum_{k=i}^{j-1}\Delta\tilde{\mathbf R}_{ik}(\mathbf I-\delta\boldsymbol\phi_{ik}^\wedge)(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t-\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t.
> $$
>
>
> 用反对称交换 $-\delta\boldsymbol\phi_{ik}^\wedge(\tilde{\mathbf a}_k-\mathbf b_i^a)=+(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}$ 把对 $\delta\boldsymbol\phi$ 线性的项提出：
>
>
> $$
> \Delta\mathbf v_{ij}=\Delta\tilde{\mathbf v}_{ij}+\sum_{k=i}^{j-1}\Big[\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}\Delta t-\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t\Big]\doteq\Delta\tilde{\mathbf v}_{ij}-\delta\mathbf v_{ij},
> $$
>
>
> 其中 $\Delta\tilde{\mathbf v}_{ij}\doteq\sum_{k=i}^{j-1}\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t$。同法对 $\Delta\mathbf p_{ij}$（代入 $\Delta\tilde{\mathbf R}$ 与 $\Delta\tilde{\mathbf v}$ 的噪声分解、用一阶近似）：
>
>
> $$
> \Delta\mathbf p_{ij}=\Delta\tilde{\mathbf p}_{ij}+\sum_{k=i}^{j-1}\Big[-\delta\mathbf v_{ik}\Delta t+\tfrac12\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}\Delta t^2-\tfrac12\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t^2\Big]\doteq\Delta\tilde{\mathbf p}_{ij}-\delta\mathbf p_{ij},
> $$
>
>
> 其中 $\Delta\tilde{\mathbf p}_{ij}\doteq\sum_{k=i}^{j-1}\big[\Delta\tilde{\mathbf v}_{ik}\Delta t+\tfrac12\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t^2\big]$。

把三式代回相对增量定义 [式 (3.25)](#eq-imu-rel-increment)（注意 $\mathrm{Exp}(-\delta\boldsymbol\phi_{ij})^\top=\mathrm{Exp}(\delta\boldsymbol\phi_{ij})$），得到**预积分测量模型**：

<a id="eq-imu-preint-model"></a>

$$
\boxed{\;
\begin{aligned}
  \Delta\tilde{\mathbf R}_{ij}&=\mathbf R_i^\top\mathbf R_j\,\mathrm{Exp}(\delta\boldsymbol\phi_{ij}),\\
  \Delta\tilde{\mathbf v}_{ij}&=\mathbf R_i^\top(\mathbf v_j-\mathbf v_i-\mathbf g\Delta t_{ij})+\delta\mathbf v_{ij},\\
  \Delta\tilde{\mathbf p}_{ij}&=\mathbf R_i^\top\Big(\mathbf p_j-\mathbf p_i-\mathbf v_i\Delta t_{ij}-\tfrac12\mathbf g\Delta t_{ij}^2\Big)+\delta\mathbf p_{ij}.
\end{aligned}
\;} \tag{3.29}
$$

读法：复合测量 $=$（待估）状态的函数 $\oplus$ 随机噪声 $[\delta\boldsymbol\phi_{ij}^\top,\delta\mathbf v_{ij}^\top,\delta\mathbf p_{ij}^\top]^\top$。这正是我们要的——左端 $\Delta\tilde{\mathbf R}_{ij},\Delta\tilde{\mathbf v}_{ij},\Delta\tilde{\mathbf p}_{ij}$ 由测量一次算出且不含初态/重力，右端是关键帧状态。

<a id="ins-why-factor"></a>

> [!TIP]
> **洞见 3.8：为什么能放进因子图**
>
> [式 (3.29)](#eq-imu-preint-model) 的关键在于：后两行是加性高斯噪声，负对数似然就是二次型；第一行 $\delta\boldsymbol\phi_{ij}$ 若零均值高斯，则 $\Delta\tilde{\mathbf R}_{ij}$ 服从 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 SO(3) 高斯（切空间高斯经指数映射推前），其负对数似然是测地距离的马氏平方。于是整条预积分测量就是一个标准的、可微的因子，权重为协方差逆 $\boldsymbol\Sigma_{ij}^{-1}$（下节求）。

> [!WARNING]
> **练习**
>
> 1.  用 [式 (3.28)](#eq-lie-adjoint) 自己推一遍“两个噪声项穿过两个旋转移到末尾”的两步过程，确认每穿过一次产生一个 $\Delta\tilde{\mathbf R}^\top$。
>
> 2.  验证 $\mathrm{Exp}(-\delta\boldsymbol\phi)^\top=\mathrm{Exp}(\delta\boldsymbol\phi)$（提示：$\mathrm{Exp}(\boldsymbol\phi)^\top=\mathrm{Exp}(-\boldsymbol\phi)$）。
>
> 3.  把 [式 (3.29)](#eq-imu-preint-model) 第二行的 $\mathbf R_i^\top$ 与重力项 $-\mathbf g\Delta t_{ij}$ 解释为“扣掉重力造成的速度变化、再转进 $i$ 时刻体系”。

<a id="sec-imu-cov"></a>
## 协方差传播与偏置一阶修正
<a id="subsec-noise-prop"></a>
### 噪声的一阶传播
预积分噪声向量

<a id="eq-imu-noise-vec"></a>

$$
\boldsymbol\eta_{ij}^\Delta\doteq[\delta\boldsymbol\phi_{ij}^\top,\ \delta\mathbf v_{ij}^\top,\ \delta\mathbf p_{ij}^\top]^\top\sim\mathcal N(\mathbf 0_{9\times1},\ \boldsymbol\Sigma_{ij}). \tag{3.30}
$$

协方差 $\boldsymbol\Sigma_{ij}$ 至关重要——其逆在 MAP 中作因子权重。先把噪声写成原始 IMU 噪声的线性组合。**旋转噪声**：由噪声分离结果 $\mathrm{Exp}(-\delta\boldsymbol\phi_{ij})=\prod_k\mathrm{Exp}(-\Delta\tilde{\mathbf R}_{k+1\,j}^\top\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t)$，两边取 $\mathrm{Log}$、变号，反复用对数一阶近似 $\mathrm{Log}(\mathrm{Exp}(\boldsymbol\phi)\mathrm{Exp}(\delta\boldsymbol\phi))\approx\boldsymbol\phi+\mathbf J_r^{-1}(\boldsymbol\phi)\delta\boldsymbol\phi$（$\boldsymbol\eta_k^{gd}$ 小，$\mathbf J_r^{-1}\approx\mathbf I$）：

<a id="eq-dphi-prop"></a>

$$
\delta\boldsymbol\phi_{ij}\simeq\sum_{k=i}^{j-1}\Delta\tilde{\mathbf R}_{k+1\,j}^\top\,\mathbf J_r^k\,\boldsymbol\eta_k^{gd}\,\Delta t. \tag{3.31}
$$

至一阶，$\delta\boldsymbol\phi_{ij}$ 零均值高斯（零均值噪声的线性组合）。**速度/位置噪声**（$\boldsymbol\eta_k^{ad}$ 与 $\delta\boldsymbol\phi_{ik}$ 的线性组合，故亦零均值高斯）：

<a id="eq-dv-prop"></a>
<a id="eq-dp-prop"></a>

$$
\begin{align*}
\delta\mathbf v_{ij}&\simeq\sum_{k=i}^{j-1}\Big[-\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}\Delta t+\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t\Big], \tag{3.32} \\
\delta\mathbf p_{ij}&\simeq\sum_{k=i}^{j-1}\Big[\delta\mathbf v_{ik}\Delta t-\tfrac12\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}\Delta t^2+\tfrac12\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t^2\Big]. \tag{3.33}
\end{align*}
$$

[式 (3.31)](#eq-dphi-prop)、[式 (3.32)](#eq-dv-prop)、[式 (3.33)](#eq-dp-prop) 把 $\boldsymbol\eta_{ij}^\Delta$ 表为 IMU 测量噪声 $\boldsymbol\eta_k^d\doteq[\boldsymbol\eta_k^{gd},\boldsymbol\eta_k^{ad}]$ 的线性函数，于是由 $\boldsymbol\eta_k^d$ 的协方差（IMU 规格给出）经线性传播即得 $\boldsymbol\Sigma_{ij}$。

<a id="subsec-iter-cov"></a>
### 迭代式协方差递推
直接对整段求和再传播很繁，且每来一个新测量都要重算。改写为*逐测量递推*——新测量到来只更新一次 [Forster et al., 2017]。

> [!NOTE]
> **推导：从求和到递推**
>
> 对 [式 (3.31)](#eq-dphi-prop) 取出末项（$k=j-1$）重排，利用 $\Delta\tilde{\mathbf R}_{jj}=\mathbf I$ 与 $\Delta\tilde{\mathbf R}_{k+1\,j}=\Delta\tilde{\mathbf R}_{k+1\,j-1}\Delta\tilde{\mathbf R}_{j-1\,j}$：
>
>
> $$
> \delta\boldsymbol\phi_{ij}=\Delta\tilde{\mathbf R}_{j-1\,j}^\top\underbrace{\sum_{k=i}^{j-2}\Delta\tilde{\mathbf R}_{k+1\,j-1}^\top\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t}_{=\,\delta\boldsymbol\phi_{i\,j-1}}+\mathbf J_r^{j-1}\boldsymbol\eta_{j-1}^{gd}\Delta t.
> $$
>
>
> 同理对 [式 (3.32)](#eq-dv-prop)、[式 (3.33)](#eq-dp-prop) 拆末项，得迭代形式（$k=i,\dots,j-1$，初值 $\delta\boldsymbol\phi_{ii}=\delta\mathbf v_{ii}=\delta\mathbf p_{ii}=\mathbf 0$）：
>
>
> $$
> \begin{aligned}
> \delta\boldsymbol\phi_{i\,k+1}&=\Delta\tilde{\mathbf R}_{k\,k+1}^\top\delta\boldsymbol\phi_{ik}+\mathbf J_r^k\boldsymbol\eta_k^{gd}\Delta t, \\
> \delta\mathbf v_{i\,k+1}&=\delta\mathbf v_{ik}-\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}\Delta t+\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t, \\
> \delta\mathbf p_{i\,k+1}&=\delta\mathbf p_{ik}+\delta\mathbf v_{ik}\Delta t-\tfrac12\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\delta\boldsymbol\phi_{ik}\Delta t^2+\tfrac12\Delta\tilde{\mathbf R}_{ik}\boldsymbol\eta_k^{ad}\Delta t^2.
> \end{aligned}
> $$
>

把上式写成矩阵形式 $\boldsymbol\eta_{i\,k+1}^\Delta=\mathbf A_k\,\boldsymbol\eta_{ik}^\Delta+\mathbf B_k\,\boldsymbol\eta_k^d$，其中

<a id="eq-AB-matrices"></a>

$$
\mathbf A_k=\begin{bmatrix}
    \Delta\tilde{\mathbf R}_{k\,k+1}^\top & \mathbf 0 & \mathbf 0\\
    -\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\Delta t & \mathbf I & \mathbf 0\\
    -\tfrac12\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)^\wedge\Delta t^2 & \mathbf I\Delta t & \mathbf I
  \end{bmatrix},\quad
  \mathbf B_k=\begin{bmatrix}
    \mathbf J_r^k\Delta t & \mathbf 0\\
    \mathbf 0 & \Delta\tilde{\mathbf R}_{ik}\Delta t\\
    \mathbf 0 & \tfrac12\Delta\tilde{\mathbf R}_{ik}\Delta t^2
  \end{bmatrix}, \tag{3.34}
$$

（行块顺序 $[\delta\boldsymbol\phi;\delta\mathbf v;\delta\mathbf p]$，输入顺序 $[\boldsymbol\eta^{gd};\boldsymbol\eta^{ad}]$）。由原始 IMU 噪声协方差 $\boldsymbol\Sigma_\eta\in\mathbb R^{6\times6}$，**协方差迭代传播**（初值 $\boldsymbol\Sigma_{ii}=\mathbf 0_{9\times9}$）：

<a id="eq-cov-recursion"></a>

$$
\boxed{\;\boldsymbol\Sigma_{i\,k+1}=\mathbf A_k\,\boldsymbol\Sigma_{ik}\,\mathbf A_k^\top+\mathbf B_k\,\boldsymbol\Sigma_\eta\,\mathbf B_k^\top\;}. \tag{3.35}
$$

> [!NOTE]
> **注**
>
> **与 ESKF 协方差传播同源.**[式 (3.35)](#eq-cov-recursion) 与 [《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md) 的误差状态协方差传播 $\mathbf P\leftarrow\mathbf F\mathbf P\mathbf F^\top+\mathbf G\mathbf Q\mathbf G^\top$ 完全同型：$\mathbf A$ 是状态转移、$\mathbf B$ 是噪声雅可比。区别只在“状态”是 9 维预积分增量误差而非滤波误差状态，且这里是为*优化因子*而非滤波递推。VINS-Mono 用一个 $15$ 维误差态（含偏置）的连续动力学 $\dot{\delta\mathbf z}=\mathbf F_t\delta\mathbf z+\mathbf G_t\mathbf n$，离散为 $\mathbf P_{t+\delta t}=(\mathbf I+\mathbf F_t\delta t)\mathbf P_t(\mathbf I+\mathbf F_t\delta t)^\top+(\mathbf G_t\delta t)\mathbf Q(\mathbf G_t\delta t)^\top$ [Qin et al., 2018]，与 [式 (3.35)](#eq-cov-recursion) 数学等价（[第 3.9.2 节](#subsec-vins-quat)）。

预积分测量本身也同样在线累加（由 [式 (3.19)](#eq-imu-euler-meas) 的去偏置版直接得）：

<a id="eq-preint-recursion"></a>

$$
\begin{align*}
\Delta\tilde{\mathbf R}_{i\,k+1}&=\Delta\tilde{\mathbf R}_{ik}\,\mathrm{Exp}\!\big((\tilde{\boldsymbol\omega}_k-\mathbf b_i^g)\Delta t\big), \\
\Delta\tilde{\mathbf v}_{i\,k+1}&=\Delta\tilde{\mathbf v}_{ik}+\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t, \tag{3.36} \\
\Delta\tilde{\mathbf p}_{i\,k+1}&=\Delta\tilde{\mathbf p}_{ik}+\Delta\tilde{\mathbf v}_{ik}\Delta t+\tfrac12\Delta\tilde{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\mathbf b_i^a)\Delta t^2.
\end{align*}
$$

> [!CAUTION]
> **陷阱：编程陷阱：位置/速度更新顺序写反**
>
> 错误做法：在 [式 (3.36)](#eq-preint-recursion) 中先更新 $\Delta\tilde{\mathbf v}$ 再用它更新 $\Delta\tilde{\mathbf p}$。现象：位置预积分系统性偏移、预积分与重积分对不上。根本原因：位置更新用的是*更新前*的 $\Delta\tilde{\mathbf v}_{ik}$ 与 $\Delta\tilde{\mathbf R}_{ik}$；旋转更新会改变 $\Delta\tilde{\mathbf R}$，速度更新会改变 $\Delta\tilde{\mathbf v}$。正确做法：按 $\Delta\tilde{\mathbf p}\to\Delta\tilde{\mathbf v}\to\Delta\tilde{\mathbf R}$ 的顺序更新，或先把旧值存好。自检：与一段数据的逐步重积分对比，误差应在浮点精度内。

<a id="subsec-bias-correction"></a>
### 偏置一阶修正
上面假设预积分所用偏置 $\{\bar{\mathbf b}_i^a,\bar{\mathbf b}_i^g\}$ 正确且不变。但优化中偏置估计会变一个小量 $\delta\mathbf b$——难道每变一次就把整段 IMU 重积分一遍？重算 delta 测量代价高；改用**一阶展开**：给定 $\mathbf b\leftarrow\bar{\mathbf b}+\delta\mathbf b$，

<a id="eq-bias-correction"></a>

$$
\boxed{\;
\begin{aligned}
  \Delta\tilde{\mathbf R}_{ij}(\mathbf b_i^g)&\simeq\Delta\bar{\mathbf R}_{ij}\,\mathrm{Exp}\!\Big(\tfrac{\partial\Delta\bar{\mathbf R}_{ij}}{\partial\mathbf b^g}\delta\mathbf b_i^g\Big),\\
  \Delta\tilde{\mathbf v}_{ij}(\mathbf b_i^g,\mathbf b_i^a)&\simeq\Delta\bar{\mathbf v}_{ij}+\tfrac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^g}\delta\mathbf b_i^g+\tfrac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^a}\delta\mathbf b_i^a,\\
  \Delta\tilde{\mathbf p}_{ij}(\mathbf b_i^g,\mathbf b_i^a)&\simeq\Delta\bar{\mathbf p}_{ij}+\tfrac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^g}\delta\mathbf b_i^g+\tfrac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^a}\delta\mathbf b_i^a,
\end{aligned}
\;} \tag{3.37}
$$

其中 $\Delta\bar{(\cdot)}$ 是在线性化点 $\bar{\mathbf b}_i$ 处算出的预积分量。旋转用右乘 $\mathrm{Exp}$ 修正（**直接在 SO(3) 上**，区别于 Lupton–Sukkarieh 的欧拉角），速度/位置用加法修正。

> [!NOTE]
> **推导：旋转偏置雅可比**
>
> 新估计 $\hat{\mathbf b}_i\leftarrow\bar{\mathbf b}_i+\delta\mathbf b_i$。从 $\Delta\tilde{\mathbf R}_{ij}(\hat{\mathbf b}_i)=\prod_k\mathrm{Exp}((\tilde{\boldsymbol\omega}_k-\bar{\mathbf b}_i^g-\delta\mathbf b_i^g)\Delta t)$，对每因子用 [式 (3.27)](#eq-lie-firstorder)（$\mathbf J_r^k\doteq\mathbf J_r((\tilde{\boldsymbol\omega}_k-\bar{\mathbf b}_i^g)\Delta t)$）：
>
>
> $$
> \Delta\tilde{\mathbf R}_{ij}(\hat{\mathbf b}_i)\simeq\prod_{k=i}^{j-1}\mathrm{Exp}\big((\tilde{\boldsymbol\omega}_k-\bar{\mathbf b}_i^g)\Delta t\big)\mathrm{Exp}\big(-\mathbf J_r^k\delta\mathbf b_i^g\Delta t\big).
> $$
>
>
> 用伴随恒等式 [式 (3.28)](#eq-lie-adjoint) 把含 $\delta\mathbf b$ 项移到末尾（与旋转噪声分离同套路），再反复用 [式 (3.27)](#eq-lie-firstorder) 合并：
>
>
> $$
> \Delta\tilde{\mathbf R}_{ij}(\hat{\mathbf b}_i)\simeq\Delta\bar{\mathbf R}_{ij}\,\mathrm{Exp}\Big(\underbrace{-\sum_{k=i}^{j-1}\Delta\tilde{\mathbf R}_{k+1\,j}(\bar{\mathbf b}_i)^\top\mathbf J_r^k\Delta t}_{=\,\partial\Delta\bar{\mathbf R}_{ij}/\partial\mathbf b^g}\,\delta\mathbf b_i^g\Big).
> $$
>

> [!NOTE]
> **推导：速度偏置雅可比**
>
> 把上式代回 $\Delta\tilde{\mathbf v}_{ij}(\hat{\mathbf b}_i)=\sum_k\Delta\tilde{\mathbf R}_{ik}(\hat{\mathbf b}_i)(\tilde{\mathbf a}_k-\bar{\mathbf b}_i^a-\delta\mathbf b_i^a)\Delta t$，用一阶近似 $\mathrm{Exp}(\cdot)\approx\mathbf I+(\cdot)^\wedge$，展开并弃二阶 $\delta\mathbf b$ 项，再用反对称交换：
>
>
> $$
> \Delta\tilde{\mathbf v}_{ij}(\hat{\mathbf b}_i)=\Delta\bar{\mathbf v}_{ij}-\sum_{k}\Delta\bar{\mathbf R}_{ik}\Delta t\,\delta\mathbf b_i^a-\sum_{k}\Delta\bar{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\bar{\mathbf b}_i^a)^\wedge\frac{\partial\Delta\bar{\mathbf R}_{ik}}{\partial\mathbf b^g}\Delta t\,\delta\mathbf b_i^g,
> $$
>
>
> 读出 $\partial\Delta\bar{\mathbf v}_{ij}/\partial\mathbf b^a$ 与 $\partial\Delta\bar{\mathbf v}_{ij}/\partial\mathbf b^g$。位置同法。

汇总五个偏置雅可比（在 $\bar{\mathbf b}_i$ 处求值、恒定、可随测量**增量预计算**） [Forster et al., 2017]：

<a id="eq-bias-jacobians"></a>

$$
\boxed{\begin{aligned}
    \frac{\partial\Delta\bar{\mathbf R}_{ij}}{\partial\mathbf b^g}&=-\sum_{k=i}^{j-1}\Delta\tilde{\mathbf R}_{k+1\,j}(\bar{\mathbf b}_i)^\top\,\mathbf J_r^k\,\Delta t,\\
    \frac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^a}&=-\sum_{k=i}^{j-1}\Delta\bar{\mathbf R}_{ik}\,\Delta t,\qquad
    \frac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^g}=-\sum_{k=i}^{j-1}\Delta\bar{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\bar{\mathbf b}_i^a)^\wedge\frac{\partial\Delta\bar{\mathbf R}_{ik}}{\partial\mathbf b^g}\Delta t,\\
    \frac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^a}&=\sum_{k=i}^{j-1}\Big[\frac{\partial\Delta\bar{\mathbf v}_{ik}}{\partial\mathbf b^a}\Delta t-\tfrac12\Delta\bar{\mathbf R}_{ik}\Delta t^2\Big],\quad
    \frac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^g}=\sum_{k=i}^{j-1}\Big[\frac{\partial\Delta\bar{\mathbf v}_{ik}}{\partial\mathbf b^g}\Delta t-\tfrac12\Delta\bar{\mathbf R}_{ik}(\tilde{\mathbf a}_k-\bar{\mathbf b}_i^a)^\wedge\frac{\partial\Delta\bar{\mathbf R}_{ik}}{\partial\mathbf b^g}\Delta t^2\Big].
  \end{aligned}} \tag{3.38}
$$

旋转不依赖 $\mathbf b^a$（[式 (3.25)](#eq-imu-rel-increment) 旋转项只含陀螺），故只有五个独立雅可比。Forster 等的实验证实：在合理偏置漂移幅度内，一阶修正 [式 (3.37)](#eq-bias-correction) 与精确重积分的误差可忽略 [Forster et al., 2017]。

<a id="ins-bias-firstorder"></a>

> [!TIP]
> **洞见 3.9：一阶修正为什么够用**
>
> 偏置在两关键帧（典型 $0.1$–$1\,\mathrm s$）间漂移极小（随机游走 $\propto\sqrt{\Delta t_{ij}}$），优化迭代对偏置的修正 $\delta\mathbf b$ 也是小量。预积分量对偏置在该小邻域内近似线性，一阶 Taylor 足够。这把“偏置一变就 $O(N)$ 重积分”降为“一次 $O(N)$ 预计算雅可比 $+$ 之后 $O(1)$ 线性修正”，是预积分能实时的另一关键。
>
> “小邻域”不是一个可以照搬的固定数字：它取决于本段的时长 $\Delta t_{ij}$、陀螺偏置改变量 $\delta\mathbf b^g$ 的大小，以及这段里的角速度幅值——旋转增量对 $\delta\mathbf b^g$ 的敏感度按 $\|\mathbf J_{\Delta\mathbf R}^{b^g}\delta\mathbf b^g\|$ 增长，该量一旦不再远小于 $1$，一阶展开就开始失真。所以这个边界应当在本台设备上量出来，而不是取一个通用阈值：固定一段真实数据，让 $\|\delta\mathbf b\|$ 从零逐步增大，每一档都把一阶修正的结果与从头重积分的结果相减，记录旋转、速度、位置三项残差；残差开始明显超过该段预积分自身的标准差 $\sqrt{\operatorname{diag}\boldsymbol\Sigma_{ij}}$ 的那一档，就是本段可用的 $\delta\mathbf b$ 上限。工程上的处理是：一旦优化中的偏置更新累计超过这个上限，或某段的 $\Delta t_{ij}$ 明显长于常规关键帧间隔，就对该段重积分一次并重置线性化点。

<a id="subsec-bias-model"></a>
### 偏置模型：随机游走
偏置缓变，用**布朗运动**（积分白噪声）建模 [Forster et al., 2017]：

<a id="eq-bias-brownian"></a>

$$
\dot{\mathbf b}^g(t)=\boldsymbol\eta^{bg},\qquad \dot{\mathbf b}^a(t)=\boldsymbol\eta^{ba}. \tag{3.39}
$$

在相邻关键帧 $[t_i,t_j]$ 上积分：

<a id="eq-bias-rw"></a>

$$
\mathbf b_j^g=\mathbf b_i^g+\boldsymbol\eta^{bgd},\qquad \mathbf b_j^a=\mathbf b_i^a+\boldsymbol\eta^{bad}, \tag{3.40}
$$

离散噪声 $\boldsymbol\eta^{bgd},\boldsymbol\eta^{bad}$ 零均值，协方差由 [式 (3.21)](#eq-noise-rw-disc) 给出（正比 $\Delta t_{ij}$）。[式 (3.40)](#eq-bias-rw) 作为额外加性因子进因子图：

<a id="eq-bias-factor"></a>

$$
\|\mathbf r_{\mathbf b_{ij}}\|^2\doteq\|\mathbf b_j^g-\mathbf b_i^g\|^2_{\boldsymbol\Sigma^{bgd}}+\|\mathbf b_j^a-\mathbf b_i^a\|^2_{\boldsymbol\Sigma^{bad}}. \tag{3.41}
$$

> [!WARNING]
> **练习**
>
> 1.  由 [式 (3.38)](#eq-bias-jacobians) 论证位置雅可比依赖速度雅可比，因此实现时按 $k$ 递推须一并维护 $\partial\Delta\bar{\mathbf v}/\partial\mathbf b$。
>
> 2.  给定 $\bar{\mathbf b}_i^g$ 处算好的 $\Delta\bar{\mathbf R}_{ij}$ 与 $\partial\Delta\bar{\mathbf R}_{ij}/\partial\mathbf b^g$，写出偏置更新 $\delta\mathbf b^g$ 后修正旋转测量的表达式（用 [式 (3.37)](#eq-bias-correction)）。
>
> 3.  （调试挑战）某实现把 [式 (3.38)](#eq-bias-jacobians) 第一式漏了转置 $(\cdot)^\top$，只对快速旋转段发散。解释为什么。

<a id="sec-imu-factor"></a>
## 预积分 IMU 因子：残差与解析雅可比
<a id="subsec-imu-residual"></a>
### MAP 框架与 IMU 残差
**宿主：因子图 MAP。** 系统时刻 $i$ 状态 $\mathbf x_i\doteq[\mathbf R_i,\mathbf p_i,\mathbf v_i,\mathbf b_i]$，位姿 $(\mathbf R_i,\mathbf p_i)\in\mathrm{SE}(3)$、速度 $\mathbf v_i\in\mathbb R^3$、偏置 $\mathbf b_i=[\mathbf b_i^g,\mathbf b_i^a]\in\mathbb R^6$。记 $\mathcal I_{ij}$ 为两关键帧间 IMU 测量集、$\mathcal C_i$ 为图像测量。后验分解为先验、IMU、视觉三类因子之积，零均值高斯下负对数后验即残差平方和：

<a id="eq-imu-map"></a>

$$
\mathcal X_k^\star=\arg\min_{\mathcal X_k}\ \|\mathbf r_0\|^2_{\boldsymbol\Sigma_0}+\sum_{(i,j)}\|\mathbf r_{\mathcal I_{ij}}\|^2_{\boldsymbol\Sigma_{ij}}+\sum_{i}\sum_{l\in\mathcal C_i}\|\mathbf r_{\mathcal C_{il}}\|^2_{\boldsymbol\Sigma_C}. \tag{3.42}
$$

由预积分测量模型 [式 (3.29)](#eq-imu-preint-model) 与协方差 $\boldsymbol\Sigma_{ij}$，并纳入偏置一阶修正 [式 (3.37)](#eq-bias-correction)，得 $9$ 维 IMU 残差 $\mathbf r_{\mathcal I_{ij}}=[\mathbf r_{\Delta\mathbf R_{ij}}^\top,\mathbf r_{\Delta\mathbf v_{ij}}^\top,\mathbf r_{\Delta\mathbf p_{ij}}^\top]^\top$：

<a id="eq-imu-residual"></a>

$$
\boxed{\;
\begin{aligned}
  \mathbf r_{\Delta\mathbf R_{ij}}&=\mathrm{Log}\!\Big(\big(\Delta\tilde{\mathbf R}_{ij}(\bar{\mathbf b}_i^g)\,\mathrm{Exp}(\tfrac{\partial\Delta\bar{\mathbf R}_{ij}}{\partial\mathbf b^g}\delta\mathbf b^g)\big)^\top\mathbf R_i^\top\mathbf R_j\Big),\\
  \mathbf r_{\Delta\mathbf v_{ij}}&=\mathbf R_i^\top(\mathbf v_j-\mathbf v_i-\mathbf g\Delta t_{ij})-\Big[\Delta\bar{\mathbf v}_{ij}+\tfrac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^g}\delta\mathbf b^g+\tfrac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^a}\delta\mathbf b^a\Big],\\
  \mathbf r_{\Delta\mathbf p_{ij}}&=\mathbf R_i^\top\Big(\mathbf p_j-\mathbf p_i-\mathbf v_i\Delta t_{ij}-\tfrac12\mathbf g\Delta t_{ij}^2\Big)-\Big[\Delta\bar{\mathbf p}_{ij}+\tfrac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^g}\delta\mathbf b^g+\tfrac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^a}\delta\mathbf b^a\Big].
\end{aligned}
\;} \tag{3.43}
$$

旋转残差的几何意义：测量预测的相对旋转 $\Delta\tilde{\mathbf R}_{ij}$（含偏置修正）与状态给出的 $\mathbf R_i^\top\mathbf R_j$ 之差，经 $\mathrm{Log}$ 映到 $\mathbb R^3$ 夹角向量。加上偏置随机游走因子 [式 (3.41)](#eq-bias-factor)，即得完整 IMU 部分。

<a id="subsec-imu-jacobians"></a>
### 解析雅可比（lift–solve–retract）
Gauss–Newton 每次迭代用 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的 retraction 重参数化（lifting）：$\mathbf R\leftarrow\mathbf R\,\mathrm{Exp}(\delta\boldsymbol\phi)$、$\mathbf p\leftarrow\mathbf p+\mathbf R\delta\mathbf p$、$\mathbf v\leftarrow\mathbf v+\delta\mathbf v$、$\delta\mathbf b\leftarrow\delta\mathbf b+\tilde\delta\mathbf b$，再对切空间变量求雅可比。下面给出全部非零块。

**位置残差雅可比**（$\mathbf R_j,\mathbf v_j$ 不出现 $\Rightarrow$ 对 $\delta\boldsymbol\phi_j,\delta\mathbf v_j$ 为零）：

<a id="eq-jac-p"></a>

$$
\begin{align*}
\frac{\partial\mathbf r_{\Delta\mathbf p_{ij}}}{\partial\delta\boldsymbol\phi_i}&=\Big(\mathbf R_i^\top(\mathbf p_j-\mathbf p_i-\mathbf v_i\Delta t_{ij}-\tfrac12\mathbf g\Delta t_{ij}^2)\Big)^\wedge,\quad
  \frac{\partial\mathbf r_{\Delta\mathbf p_{ij}}}{\partial\delta\mathbf p_i}=-\mathbf I,\quad
  \frac{\partial\mathbf r_{\Delta\mathbf p_{ij}}}{\partial\delta\mathbf p_j}=\mathbf R_i^\top\mathbf R_j, \\
\frac{\partial\mathbf r_{\Delta\mathbf p_{ij}}}{\partial\delta\mathbf v_i}&=-\mathbf R_i^\top\Delta t_{ij},\quad
  \frac{\partial\mathbf r_{\Delta\mathbf p_{ij}}}{\partial\tilde\delta\mathbf b_i^a}=-\frac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^a},\quad
  \frac{\partial\mathbf r_{\Delta\mathbf p_{ij}}}{\partial\tilde\delta\mathbf b_i^g}=-\frac{\partial\Delta\bar{\mathbf p}_{ij}}{\partial\mathbf b^g}. \tag{3.44}
\end{align*}
$$

**速度残差雅可比**（$\mathbf R_j,\mathbf p_i,\mathbf p_j$ 不出现 $\Rightarrow$ 对 $\delta\boldsymbol\phi_j,\delta\mathbf p_i,\delta\mathbf p_j$ 为零）：

<a id="eq-jac-v"></a>

$$
\begin{align*}
\frac{\partial\mathbf r_{\Delta\mathbf v_{ij}}}{\partial\delta\boldsymbol\phi_i}&=\big(\mathbf R_i^\top(\mathbf v_j-\mathbf v_i-\mathbf g\Delta t_{ij})\big)^\wedge,\quad
  \frac{\partial\mathbf r_{\Delta\mathbf v_{ij}}}{\partial\delta\mathbf v_i}=-\mathbf R_i^\top,\quad
  \frac{\partial\mathbf r_{\Delta\mathbf v_{ij}}}{\partial\delta\mathbf v_j}=\mathbf R_i^\top, \\
\frac{\partial\mathbf r_{\Delta\mathbf v_{ij}}}{\partial\tilde\delta\mathbf b_i^a}&=-\frac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^a},\quad
  \frac{\partial\mathbf r_{\Delta\mathbf v_{ij}}}{\partial\tilde\delta\mathbf b_i^g}=-\frac{\partial\Delta\bar{\mathbf v}_{ij}}{\partial\mathbf b^g}. \tag{3.45}
\end{align*}
$$

**旋转残差雅可比**（$\mathbf p,\mathbf v,\delta\mathbf b^a$ 不出现 $\Rightarrow$ 对应为零；最繁，需 [式 (3.28)](#eq-lie-adjoint) 与对数一阶近似）：

<a id="eq-jac-R"></a>

$$
\frac{\partial\mathbf r_{\Delta\mathbf R_{ij}}}{\partial\delta\boldsymbol\phi_i}=-\mathbf J_r^{-1}(\mathbf r_{\Delta\mathbf R_{ij}})\,\mathbf R_j^\top\mathbf R_i,\quad
  \frac{\partial\mathbf r_{\Delta\mathbf R_{ij}}}{\partial\delta\boldsymbol\phi_j}=\mathbf J_r^{-1}(\mathbf r_{\Delta\mathbf R_{ij}}),\quad
  \frac{\partial\mathbf r_{\Delta\mathbf R_{ij}}}{\partial\tilde\delta\mathbf b_i^g}=\boldsymbol\alpha, \tag{3.46}
$$

其中（记 $\hat{\mathbf J}_r^b\doteq\mathbf J_r(\tfrac{\partial\Delta\bar{\mathbf R}_{ij}}{\partial\mathbf b^g}\delta\mathbf b_i^g)$）

$$
\boldsymbol\alpha=-\mathbf J_r^{-1}\big(\mathbf r_{\Delta\mathbf R_{ij}}\big)\,\mathrm{Exp}\big(\mathbf r_{\Delta\mathbf R_{ij}}\big)^\top\,\hat{\mathbf J}_r^b\,\frac{\partial\Delta\bar{\mathbf R}_{ij}}{\partial\mathbf b^g}.
$$

> [!NOTE]
> **推导：旋转残差对 $\delta\boldsymbol\phi_i$ 的雅可比**
>
> 代入 lifting $\mathbf R_i\leftarrow\mathbf R_i\mathrm{Exp}(\delta\boldsymbol\phi_i)$，记 $\mathbf E=\mathrm{Exp}(\tfrac{\partial\Delta\bar{\mathbf R}_{ij}}{\partial\mathbf b^g}\delta\mathbf b^g)$：
>
>
> $$
> \mathbf r_{\Delta\mathbf R_{ij}}=\mathrm{Log}\big((\Delta\tilde{\mathbf R}_{ij}\mathbf E)^\top\mathrm{Exp}(-\delta\boldsymbol\phi_i)\mathbf R_i^\top\mathbf R_j\big)
>   \overset{\eqref{eq:lie-adjoint}}{=}\mathrm{Log}\big((\Delta\tilde{\mathbf R}_{ij}\mathbf E)^\top\mathbf R_i^\top\mathbf R_j\,\mathrm{Exp}(-\mathbf R_j^\top\mathbf R_i\delta\boldsymbol\phi_i)\big),
> $$
>
>
> 用对数一阶近似 $\mathrm{Log}(\mathrm{Exp}(\boldsymbol\phi)\mathrm{Exp}(\delta\boldsymbol\phi))\approx\boldsymbol\phi+\mathbf J_r^{-1}(\boldsymbol\phi)\delta\boldsymbol\phi$，读出 $-\mathbf J_r^{-1}(\mathbf r_{\Delta\mathbf R_{ij}})\mathbf R_j^\top\mathbf R_i$。对 $\delta\boldsymbol\phi_j$ 同法但无负号、无 $\mathbf R_j^\top\mathbf R_i$（$\mathbf R_j$ 在末端右乘），得 $+\mathbf J_r^{-1}(\mathbf r_{\Delta\mathbf R_{ij}})$。

> [!NOTE]
> **注**
>
> **实现一致性.**噪声传播（[第 3.5.1 节](#subsec-noise-prop)）用 $\Delta\tilde{\mathbf R}_{ik}$、偏置雅可比（[式 (3.38)](#eq-bias-jacobians)）用 $\Delta\bar{\mathbf R}_{ik}$。实际实现（如 GTSAM）统一在当前线性化点 $\bar{\mathbf b}_i$ 处计算，二者一致。VINS-Mono 则把这些雅可比作为大 $15\times15$ 状态转移矩阵 $\mathbf J$ 的子块统一维护，与解析式数值等价 [Qin et al., 2018]。

<a id="subsec-imu-algo"></a>
### 在线预积分算法

<a id="alg-imu-preint"></a>

> [!NOTE]
> **算法 3.1：在线 IMU 预积分（关键帧 $i\to j$）**
>
> **输入**：当前偏置估计 $\bar{\mathbf b}_i=[\bar{\mathbf b}_i^g,\bar{\mathbf b}_i^a]$，IMU 噪声协方差 $\boldsymbol\Sigma_\eta$，测量流 $\{(\tilde{\boldsymbol\omega}_k,\tilde{\mathbf a}_k)\}$。\
> **初始化**：$\Delta\tilde{\mathbf R}\leftarrow\mathbf I,\ \Delta\tilde{\mathbf v}\leftarrow\mathbf 0,\ \Delta\tilde{\mathbf p}\leftarrow\mathbf 0,\ \Delta t_{ij}\leftarrow0,\ \boldsymbol\Sigma\leftarrow\mathbf 0_{9\times9}$，五个偏置雅可比 $\leftarrow\mathbf 0$。\
> **对每个测量**（间隔 $\Delta t$）：
>
> 1.  去偏置：$\hat{\boldsymbol\omega}\leftarrow\tilde{\boldsymbol\omega}_k-\bar{\mathbf b}_i^g$，$\hat{\mathbf a}\leftarrow\tilde{\mathbf a}_k-\bar{\mathbf b}_i^a$；
>
> 2.  算 $\mathbf J_r^k=\mathbf J_r(\hat{\boldsymbol\omega}\Delta t)$；
>
> 3.  更新协方差 [式 (3.35)](#eq-cov-recursion)（用当前 $\Delta\tilde{\mathbf R}$ 与 $\mathrm{Exp}(\hat{\boldsymbol\omega}\Delta t)$ 构造 $\mathbf A_k,\mathbf B_k$）；
>
> 4.  更新偏置雅可比 [式 (3.38)](#eq-bias-jacobians)（须用*旧* $\Delta\tilde{\mathbf R}$）；
>
> 5.  更新预积分量 [式 (3.36)](#eq-preint-recursion)：先 $\Delta\tilde{\mathbf p}$，再 $\Delta\tilde{\mathbf v}$，最后 $\Delta\tilde{\mathbf R}$；$\Delta t_{ij}\,{+}{=}\,\Delta t$。
>
> **到达 $j$**：以 $\{\Delta\tilde{\mathbf R}_{ij},\Delta\tilde{\mathbf v}_{ij},\Delta\tilde{\mathbf p}_{ij},\boldsymbol\Sigma_{ij},\Delta t_{ij}\}$ 与五个雅可比构造因子；残差按 [式 (3.43)](#eq-imu-residual)、雅可比按 [式 (3.44)](#eq-jac-p)、[式 (3.45)](#eq-jac-v)、[式 (3.46)](#eq-jac-R)。偏置变化时用 [式 (3.37)](#eq-bias-correction) 一阶修正免重积分。

**代码：GTSAM 风格:预积分单步累加（教学简化）**

```cpp
// 教学简化版:体现 alg:imu-preint 的步骤 3-5
// dR, dv, dp: 当前预积分量; Sigma: 9x9 协方差; Jr: 右雅可比
void integrate(const Vec3& w_raw, const Vec3& a_raw, double dt) {
  Vec3 w = w_raw - bg_bar;          // 去陀螺偏置 (tilde_w - bar_bg)
  Vec3 a = a_raw - ba_bar;          // 去加速度计偏置
  Mat3 Jr  = rightJacobianSO3(w*dt);// J_r(w*dt), 见 ch:lie
  Mat3 dRk = Exp(w*dt);             // Exp((w_tilde - bg)*dt)

  // ---- 协方差迭代: Sigma <- A Sigma A^T + B Sigma_eta B^T (eq:cov-recursion)
  Mat9 A = Mat9::Identity();
  A.block<3,3>(0,0) = dRk.transpose();
  A.block<3,3>(3,0) = -dR * skew(a) * dt;          // skew = (.)^wedge
  A.block<3,3>(6,0) = -0.5 * dR * skew(a) * dt*dt;
  A.block<3,3>(6,3) = Mat3::Identity() * dt;
  Mat96 B = Mat96::Zero();
  B.block<3,3>(0,0) = Jr * dt;
  B.block<3,3>(3,3) = dR * dt;
  B.block<3,3>(6,3) = 0.5 * dR * dt*dt;
  Sigma = A * Sigma * A.transpose() + B * Sigma_eta * B.transpose();

  // ---- 更新预积分量 (eq:preint-recursion): 注意 p, v, R 顺序!
  dp += dv * dt + 0.5 * dR * a * dt*dt;            // 用旧 dv, 旧 dR
  dv += dR * a * dt;                               // 用旧 dR
  dR  = dR * dRk;                                  // 最后更新 dR
  dt_ij += dt;
}
```

> [!CAUTION]
> **陷阱：编程陷阱：协方差更新放在预积分量更新之后**
>
> 错误做法：先更新 `dR/dv/dp`，再用更新后的 `dR` 构造 $\mathbf A,\mathbf B$。现象：协方差与测量量不一致，因子权重略偏、在长窗口下一致性变差。根本原因：[式 (3.34)](#eq-AB-matrices) 里 $\mathbf A_k,\mathbf B_k$ 用的是*本步开始时*的 $\Delta\tilde{\mathbf R}_{ik}$（旧值），而 $\Delta\tilde{\mathbf R}_{k\,k+1}=\mathrm{Exp}(\hat{\boldsymbol\omega}\Delta t)$ 是本步增量。正确做法：协方差（步骤 3）与偏置雅可比（步骤 4）都*先于*预积分量更新（步骤 5）执行。自检：单步打印 $\mathbf A,\mathbf B$ 与手算对齐。

> [!WARNING]
> **练习**
>
> 1.  （实现题）补全上面代码中偏置雅可比的递推（[式 (3.38)](#eq-bias-jacobians)），注意须在更新 `dR` 之前用旧值。
>
> 2.  （设计扩展）把上述以旋转矩阵为载体的实现，改为以 Hamilton 四元数存储姿态、用 $\hat{\boldsymbol\gamma}\otimes[1,\tfrac12\hat{\boldsymbol\omega}\Delta t]^\top$ 更新（对照 [第 3.9.2 节](#subsec-vins-quat)）。
>
> 3.  给定残差 [式 (3.43)](#eq-imu-residual)，写出 IMU 因子对状态块 $(\mathbf x_i,\mathbf x_j)$ 的 $9\times(15{+}15)$ 雅可比的稀疏结构（哪些块为零）。

<a id="sec-imu-noise"></a>
## IMU 噪声标定：连续/离散参数与 Allan 方差
<a id="subsec-kalibr"></a>
### Kalibr 噪声模型
预积分要 $\boldsymbol\Sigma_\eta$，它由四个连续噪声参数构成（逐轴独立同构） [Rehder et al., 2016]：陀螺白噪声 $\sigma_g$（角度随机游走 ARW）、加速度计白噪声 $\sigma_a$（速度随机游走 VRW）、陀螺偏置随机游走 $\sigma_{bg}$、加速度计偏置随机游走 $\sigma_{ba}$。连续白噪声满足 $E[n(t)]=0$、$E[n(t_1)n(t_2)]=\sigma_g^2\,\delta(t_1-t_2)$（功率谱密度常数 $\sigma_g^2$）。它们的离散化由 [式 (3.22)](#eq-kalibr-conv) 给出。

<a id="tab-kalibr-params"></a>

*表 3.4：Kalibr IMU 噪声参数与单位 [Rehder et al., 2016]*

| 参数              | 符号              | 连续单位          | 含义         |
|:------------------|:------------------|:------------------|:-------------|
| 陀螺白噪声（ARW） | $\sigma_g$ | $\mathrm{rad}\,\mathrm s^{-1}\,\mathrm{Hz}^{-1/2}$ | 加性噪声强度 |
| 加计白噪声（VRW） | $\sigma_a$ | $\mathrm{m}\,\mathrm s^{-2}\,\mathrm{Hz}^{-1/2}$ | 加性噪声强度 |
| 陀螺偏置游走      | $\sigma_{bg}$ | $\mathrm{rad}\,\mathrm s^{-2}\,\mathrm{Hz}^{-1/2}$ | 偏置变化强度 |
| 加计偏置游走      | $\sigma_{ba}$ | $\mathrm{m}\,\mathrm s^{-3}\,\mathrm{Hz}^{-1/2}$ | 偏置变化强度 |

<a id="subsec-allan"></a>
### Allan 方差五项辨识
手册值往往保守，最可靠的是用一段长时间静置数据，做 **Allan 方差**（两样本方差）辨识 [Woodman, 2007]。取平均时长 $T$，把序列分成长 $T$ 的 bin（$\ge9$ 个）、各 bin 内取平均率 $\bar\Omega_k(T)$，则

<a id="eq-allan-def"></a>

$$
\sigma^2(T)=\frac{1}{2(N-2n)}\sum_{k=1}^{N-2n}\big(\bar\Omega_{k+n}-\bar\Omega_k\big)^2, \tag{3.47}
$$

$\mathrm{AD}(T)=\sqrt{\sigma^2(T)}$ 称 Allan 偏差，在 $\log$-$\log$ 图上对 $T$ 作图。Allan 方差与功率谱密度 $S_\Omega(f)$ 的主公式（IEEE Std 952）：

<a id="eq-allan-psd"></a>

$$
\sigma^2(T)=4\int_0^\infty S_\Omega(f)\,\frac{\sin^4(\pi fT)}{(\pi fT)^2}\,df. \tag{3.48}
$$

不同噪声有不同 PSD，代入 [式 (3.48)](#eq-allan-psd) 得不同的 $T$ 依赖（幂律斜率），在 $\log$-$\log$ 图上分居不同区域，便于分离辨识。

> [!NOTE]
> **推导：角度随机游走项：从 PSD 到 $\sigma(T)=Q/\sqrt T$**
>
> 高频白噪声率 PSD 为常数 $S_\Omega(f)=Q^2$（$Q=$ 随机游走系数）。代入 [式 (3.48)](#eq-allan-psd)，换元 $u=\pi fT$，于是 $df=du/(\pi T)$：
>
>
> $$
> \sigma^2(T)=4Q^2\int_0^\infty\frac{\sin^4 u}{u^2}\,\frac{du}{\pi T}
>   =\frac{4Q^2}{\pi T}\int_0^\infty\frac{\sin^4 u}{u^2}\,du=\frac{4Q^2}{\pi T}\cdot\frac{\pi}{4}=\frac{Q^2}{T}
>   \;\Rightarrow\;\sigma(T)=\frac{Q}{\sqrt T},
> $$
>
>
> （用 $\int_0^\infty\sin^4u/u^2\,du=\pi/4$）。$\log$-$\log$ 斜率 $-1/2$；读数：斜率线在 $T=1$ 处的值即 $Q$（陀螺为 ARW、加计为 VRW）。

<a id="tab-allan-five"></a>

*表 3.5：Allan 方差五项噪声（PSD、$\sigma(T)$ 斜率与读数法 [Woodman, 2007]）*

| 噪声项 | 率 PSD $S_\Omega(f)$ | $\sigma(T)$ | $\log$-$\log$ 斜率 | 读数 |
|:---|:---|:---|:---|:---|
| 量化 | $\propto(2\pi f)^2$ | $\sqrt3\,Q_z/T$ | $-1$ | 斜率线 @ $T=\sqrt3$ |
| ARW/VRW（白噪声） | $Q^2$ | $Q/\sqrt T$ | $-1/2$ | 斜率线 @ $T=1$ |
| 偏置不稳定 | $B^2/(2\pi f),\ f\le f_0$ | $\to0.664\,B$ | $0$（平台） | 平台高度 $/\,0.664$ |
| 率随机游走 | $(K/2\pi)^2/f^2$ | $K\sqrt{T/3}$ | $+1/2$ | 斜率线 @ $T=3$ |
| 率斜坡 | $R^2/(2\pi f)^3$ | $RT/\sqrt2$ | $+1$ | 斜率线 @ $T=\sqrt2$ |

多噪声并存时总 Allan 方差近似为各项之和：

<a id="eq-allan-combined"></a>

$$
\sigma^2(T)\approx\frac{3Q_z^2}{T^2}+\frac{Q^2}{T}+\frac{2\ln2}{\pi}B^2+\frac{K^2T}{3}+\frac{R^2T^2}{2}, \tag{3.49}
$$

可对实采曲线做最小二乘拟合提系数（$\sqrt{2\ln2/\pi}\approx0.664$）。需提醒：各项系数的具体常数随定义与文献约定略有出入（例如偏置不稳定的 $0.664$ 因子取决于 $1/f$ 谱的截止频率约定），实用前应以本台 IMU 的实测 Allan 曲线复核，而非照搬规格书数值。

> [!CAUTION]
> **陷阱：概念误区：把“偏置不稳定 $B$”当成随机游走系数 $K$ 填进卡尔曼/预积分**
>
> 新手想法：“偏置不稳定就是偏置漂移，直接当随机游走方差用。”**错**。偏置不稳定 $B$ 来自闪烁噪声（$1/f$ 谱、Allan 图上的*平台*），而预积分/KF 里建模偏置漂移用的随机游走对应 $1/f^2$ 谱的率随机游走系数 $K$（Allan 图上斜率 $+1/2$）。二者不是一回事。后果：偏置过程噪声设错，长期一致性变差。正确做法：随机游走 $\sigma_{bg}\leftrightarrow K$；偏置不稳定 $B$ 若要用，须近似为一阶 Gauss–Markov 过程（时间常数与驱动方差）而非直接当 $K$。

> [!NOTE]
> **注**
>
> **数值参照（设备级别）.**Honeywell GG5300 陀螺 $\mathrm{ARW}=0.2\,^\circ/\sqrt h$（$1\,\mathrm h$ 后姿态误差标准差 $0.2^\circ$，$2\,\mathrm h$ 后 $0.28^\circ$） [Woodman, 2007]；导航级 CIMU 陀螺偏置不稳定 $\approx0.002\,^\circ/h$，消费级 Xsens Mtx 陀螺 $\mathrm{ARW}\approx4.8\,^\circ/\sqrt h$、偏置不稳定 $\approx30$–$40\,^\circ/h$。三档（导航级/战术级/消费 MEMS）噪声相差约两到三个数量级——这直接决定了纯惯性可漂多久。

<a id="subsec-gravity"></a>
### 重力模型与坐标系
预积分把重力当已知（如 ENU 下 $\mathbf g=[0,0,-9.81]^\top$）或待估状态。重力大小并非常数：WGS84 椭球面正常重力（Somigliana 公式，纬度 $\phi$）

<a id="eq-gravity-somigliana"></a>

$$
\gamma(\phi)=\gamma_e\,\frac{1+k\sin^2\phi}{\sqrt{1-e^2\sin^2\phi}}, \tag{3.50}
$$

$\gamma_e=9.7803253359\,\mathrm{m/s^2}$（赤道）、极地 $9.8321849378\,\mathrm{m/s^2}$、$k\approx1.9319\times10^{-3}$、$e^2\approx6.6944\times10^{-3}$。赤道到极地差约 $0.5\%$，高度每升 $1\,\mathrm{km}$ 重力降约 $3.086\times10^{-3}\,\mathrm{m/s^2}$。

坐标系上：ECI（地心惯性）是理想惯性系，ECEF 随地球转，局部导航用 NED（北-东-地）或 ENU（东-北-天，机器人/SLAM 常用），体系 $b$ 固连载体。

预积分取世界系为惯性系（忽略地球自转 $\omega_E\approx7.29\times10^{-5}\,\mathrm{rad/s}$）。

短时局部 VIO 可取重力常值，惯导/大范围须用 [式 (3.50)](#eq-gravity-somigliana) 并补离心/科氏/输运项。

> [!WARNING]
> **练习**
>
> 1.  由 [式 (3.47)](#eq-allan-def) 与 [式 (3.48)](#eq-allan-psd) 论证“白噪声在 Allan 图上斜率 $-1/2$、率随机游走斜率 $+1/2$”。
>
> 2.  把 Honeywell GG5300 的 $\mathrm{ARW}=0.2\,^\circ/\sqrt h$ 换算成 $\sigma_g$（$\mathrm{rad}/\sqrt s$），再算 $200\,\mathrm{Hz}$ 下的离散 $\sigma_{g,d}$。
>
> 3.  一台设备从赤道运到北纬 $60^\circ$，用 [式 (3.50)](#eq-gravity-somigliana) 估重力变化的百分比；论证短时 VIO 取常值重力的合理性。

<a id="sec-imu-obs"></a>
## 初始对准与可观测性
<a id="subsec-init-align"></a>
### 初始对准
SLAM 习惯把全局系设为轨迹起始位姿（单位位姿）。但 IMU 测量涉及重力（[式 (3.2)](#eq-imu-accel)），通常选*重力对齐*的世界系，故需把初始位姿与重力方向对齐。**静态初始化**：设部署之初机器人静止、无比力作用，低成本 MEMS 只测得重力 $\mathbf g^b$。仅给定 $\mathbf g^b$，**无法恢复绕重力的旋转（偏航 yaw）**，yaw 可任选；但 roll/pitch 可由 Gram–Schmidt 正交归一化确定：

<a id="eq-static-align"></a>

$$
\mathbf z_w^b=\frac{\mathbf g^b}{\|\mathbf g^b\|},\quad
  \mathbf x_w^b=\frac{\mathbf e_1-\mathbf z_w^b\,\mathbf e_1^\top\mathbf z_w^b}{\|\mathbf e_1-\mathbf z_w^b\,\mathbf e_1^\top\mathbf z_w^b\|},\quad
  \mathbf y_w^b=\mathbf z_w^b\times\mathbf x_w^b
  \;\Rightarrow\;\mathbf R_w^b=[\mathbf x_w^b\ \mathbf y_w^b\ \mathbf z_w^b]. \tag{3.51}
$$

直观：$\mathbf R_w^b$ 最后一列是世界 z 轴在体系的方向，世界 z 轴与重力对齐，故从 $\mathbf g^b$ 测量算出 $\mathbf z_w^b$、正交补全其余两列。

**高端 IMU 的解析对准：用地球自转补回偏航。** 静态对准只给 roll/pitch，偏航因“重力一个向量定不出绕自身的旋转”而悬空。但*高端* IMU 的陀螺灵敏到能测出地球自转率 $\boldsymbol\omega_{ie}$（$\approx7.29\times10^{-5}\,\mathrm{rad/s}$，对消费级 MEMS 早被噪声淹没）。此时世界系取惯性系（如 ECI），$\mathbf g^w,\boldsymbol\omega_{ie}^w$ 在世界系*已知*，而陀螺与加速度计给出它们在体系的分量 $\boldsymbol\omega_{ie}^b,\mathbf g^b$——同一旋转 $\mathbf R_w^b$ 同时关联这两对向量，再补一个叉积 $\mathbf g\times\boldsymbol\omega_{ie}$（与前两者线性无关，凑满三维），即可*解析*求出全 $3$ 自由度朝向 [carlone2026handbook, 2026]：

<a id="eq-analytic-align"></a>

$$
\mathbf R_b^w=
  \begin{bmatrix}\mathbf g^{w\top}\\ \boldsymbol\omega_{ie}^{w\top}\\ (\mathbf g^w\times\boldsymbol\omega_{ie}^w)^\top\end{bmatrix}^{-1}
  \begin{bmatrix}\mathbf g^{b\top}\\ \boldsymbol\omega_{ie}^{b\top}\\ (\mathbf g^b\times\boldsymbol\omega_{ie}^b)^\top\end{bmatrix}, \tag{3.52}
$$

所得 $\mathbf R_b^w$ 一般因测量噪声不严格正交，须*投影回* SO(3)（如对 $\mathbf R$ 做 SVD 取最近正交阵，见 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的正交投影）。这把偏航从静态对准的“任选”变为“可观”——代价是需要一颗能感知地球自转的高品质陀螺，故主要见于导航级惯导，机器人常用的 MEMS 仍退回 [式 (3.51)](#eq-static-align) 的重力对准。

<a id="subsec-aided-obs"></a>
### 辅助惯性导航的可观测性
纯惯性会漂，故配外感受传感器（相机、LiDAR）得辅助惯性导航系统（AINS）。引入外部地标会扩大状态，自然要问：测量是否足以无歧义估计状态？这是*可观测性分析*。AINS 状态（每时间步）含机器人状态与外部特征：

<a id="eq-ains-state"></a>

$$
\boldsymbol x=\{\mathbf R_b^w,\ \mathbf b^g,\ \mathbf v^w,\ \mathbf b^a,\ \mathbf p^w,\ \boldsymbol x_f^w\}. \tag{3.53}
$$

线性化运动学与测量模型，构造*可观测性矩阵* $\mathbf M(\hat{\boldsymbol x})=[\,(\mathbf H_{x_1}\boldsymbol\Phi_{(1,1)})^\top\ \cdots\ (\mathbf H_{x_k}\boldsymbol\Phi_{(k,1)})^\top]^\top$（$\mathbf H_{x_k}$ 堆叠时刻 $k$ 各测量雅可比、$\boldsymbol\Phi_{(k,1)}$ 状态转移），其零空间 $\mathcal U=\{\,\boldsymbol u:\mathbf M\boldsymbol u=\mathbf 0\,\}$ 描述不可观子空间。可观测性矩阵与状态估计的 Fisher 信息（协方差逆）密切相关；零空间为空 $\iff$ 完全可观。

<a id="thm-imu-obs"></a>

> [!WARNING]
> **定理 3.1：AINS 的四维不可观子空间**
>
> 对一般 AINS（IMU $+$ 对先验未知地标的局部点/线/面观测），可观测性矩阵有**四维零空间**：*全局 3D 位置*（三维）与*绕重力的全局偏航 yaw*（一维）不可观。其结构为
>
>
> $$
> \mathrm{null}(\mathbf M)=\mathrm{span}[\boldsymbol u_1\ \ \boldsymbol u_{2:4}],
> $$
>
>
> 其中 $\boldsymbol u_1$ 关联绕重力旋转（yaw），$\boldsymbol u_{2:4}$ 关联机器人平移运动 [carlone2026handbook, 2026]。

> [!NOTE]
> **证明：证明思路**
>
> 对含单点、单线、单面的状态计算各测量雅可比 $\mathbf H_{x_i}$ 与转移 $\boldsymbol\Phi_{(i,1)}$，代入 $\mathbf M$ 并求 $\mathrm{null}(\mathbf M)$，得四个零向量。直观：任何测量（IMU 数据、未知地标的局部观测）都不携带全局系信息，唯一例外是 roll/pitch——它们可从加速度计对重力方向的测量观测到（[式 (3.51)](#eq-static-align)）。这种不可观在 SLAM 中常见、非病态：只意味着可任设世界系的 yaw 与 3D 原点（对这些变量只有相对测量）。若加提供绝对测量的传感器（如 GPS），此不可观消失。无 IMU 时基于地标的 SLAM 零空间至少 6 维（整个 3D 旋转 $+$ 3D 位置都不可观），IMU 的加入把 roll/pitch 变可观，零空间从 6 维降到 4 维。 [carlone2026handbook, 2026]

> [!NOTE]
> **注**
>
> **点之外：线与面如何进入可观测性.**[定理 3.1](#thm-imu-obs) 对“点/线/面”一并成立，但上面只显式写了点特征。实际中相机/激光也常提供*线*与*面*：线用 Plücker 坐标 $\mathbf l^w=[\mathbf n_\ell^w;\mathbf v_\ell^w]$（矩向量 $+$ 方向，投影到图像时只有矩向量 $\mathbf n_\ell^c$ 参与，故线的距离与朝向不可单独测），面用法向 $+$ 原点距离 $\boldsymbol\pi^w=[\mathbf n_\pi^w;d_\pi^w]$。把它们加进状态后，那*四维*全局零空间的**维数不变**（仍是全局 3D 位置 $+$ yaw），但零向量在“线行/面行”上多出对应分量——[式 (3.51)](#eq-static-align) 式的 Gram–Schmidt 也用于由线法向/面法向构造局部标架。完整的点/线/面统一零空间显式形式（含 Plücker 坐标变换与图像投影模型）与视觉前端关系最密，放在视觉惯性一章一并给出（[第 7 章](07_视觉惯性里程计VIO.md) 的 [式 (7.18)](07_视觉惯性里程计VIO.md#eq-vio-nullspace)）；此处已给出就地的直觉——线/面观测同样不携带全局系信息，故加它们不改变那四维全局不可观（3D 位置 $+$ yaw）的维数。

**退化运动。** 某些运动会引入*额外*不可观方向，致导航失败。汇总于 [表 3.6](#tab-imu-degenerate)：纯平移使整个全局朝向不可观（不旋转则混淆重力测量与加计偏置，roll/pitch 不再可观）；对单目相机（仅方位测量），常加速度使整个系统尺度不可观、纯旋转与朝特征运动使特征尺度不可观。

<a id="tab-imu-degenerate"></a>

*表 3.6：AINS 退化运动 [carlone2026handbook, 2026]*

| 运动               | 传感器   | 不可观量 |
|:-------------------|:---------|:---------|
| 纯平移             | 通用     | 全局朝向 |
| 常加速度（含匀速） | 单目相机 | 系统尺度 |
| 纯旋转             | 单目相机 | 特征尺度 |
| 朝点特征运动       | 单目相机 | 特征尺度 |

<a id="ins-imu-scale"></a>

> [!TIP]
> **洞见 3.10：IMU 为何让单目尺度可观**
>
> 单目相机靠视差三角化，本质只给*方向*与*相对深度*，缺绝对尺度。IMU 的加速度计给出*有量纲*（$\mathrm{m/s^2}$）的比力，对它二次积分得有量纲的位移——只要运动非退化（有足够的加速度激励，见 [表 3.6](#tab-imu-degenerate)），尺度就被 IMU 固定下来。这正是 VIO 相比纯视觉 VO 的根本增益。

> [!WARNING]
> **练习**
>
> 1.  用 [式 (3.51)](#eq-static-align) 写出当 $\mathbf g^b=[0,0,-9.81]^\top$（设备水平）时的 $\mathbf R_w^b$，并说明此时 yaw 任意。
>
> 2.  解释 [定理 3.1](#thm-imu-obs) 中“加 GPS 后 4 维不可观消失”：GPS 提供哪类绝对测量？
>
> 3.  （综合题，跨 [第 5 章](05_视觉里程计.md)）论证为何单目 VO 无法估计尺度（[表 3.6](#tab-imu-degenerate) 常加速度行），而加 IMU 后非退化运动下尺度可观。

<a id="sec-imu-interface"></a>
## 接口：预积分因子进因子图与 VIO
<a id="subsec-factor-graph"></a>
### 因子图与滑动窗口
预积分 IMU 因子（[式 (3.43)](#eq-imu-residual)）约束相邻关键帧的位姿、速度、偏置；偏置随机游走因子（[式 (3.41)](#eq-bias-factor)）约束偏置随时间演化；视觉因子（[第 5 章](05_视觉里程计.md) 的重投影 $\mathbf r_{\mathcal C_{il}}=\mathbf z_{il}-\pi(\mathbf R_i,\mathbf p_i,\boldsymbol\rho_l)$）关联相机位姿与地标。三类因子在 MAP [式 (3.42)](#eq-imu-map) 中并列，由非线性优化求解。

<a id="fig-imu-vio-graph"></a>

![图 3.2](assets/fig_imu_vio_graph.svg)

*图 3.2：VIO 因子图：状态 $\mathbf x=(\mathbf R,\mathbf p,\mathbf v,\mathbf b)$（绿圆）、地标 $\boldsymbol\rho$（蓝圆）；预积分 IMU 因子（橙方）约束相邻状态，偏置因子（蓝方）约束偏置演化，视觉因子（橙方，连地标）。仿  [Forster et al., 2017] 重绘。*

实际 VIO 系统通常实现**固定滞后平滑器**（fixed-lag smoother，又称滑动窗口优化），只估计后退视界（如最近 $5$–$10\,\mathrm s$）内的状态：视界越长精度越高但状态空间越大。落出视界的因子与变量逐步*边缘化*（marginalize）；许多实现还用 Schur 补从优化中消去视觉地标，进一步减小状态空间。替代方案是增量求解器（如 iSAM2），复用先前计算、实践很准，但不提供延迟保证、可能有运行时尖峰。

> [!NOTE]
> **注**
>
> **无结构视觉因子.**Forster 等用*无结构*（structureless）视觉因子：在每次 Gauss–Newton 迭代用 Schur 补线性地消去 3D 地标 $\boldsymbol\rho_l$（仍得最优 MAP），把含位姿 $+$ 地标的因子降为只含位姿的因子，地标 $l$ 的因子只连接看到它的关键帧子集 $\mathcal X(l)$。消元用正交投影 $\mathbf I-\mathbf E_l(\mathbf E_l^\top\mathbf E_l)^{-1}\mathbf E_l^\top$（$\mathbf E_l$ 为地标雅可比），可等价用其零空间基 $\mathbf E_l^\perp$ 实现以省去求逆 [Forster et al., 2017]。视觉因子细节属 [第 5 章](05_视觉里程计.md)，此处仅作接口。

<a id="subsec-vins-quat"></a>
### VINS-Mono 四元数预积分（工程对照）
**另一条主流实现路线：四元数离散递推。** VINS-Mono 用 Hamilton 四元数与离散递推实现同一理论 [Qin et al., 2018]。它定义预积分量 $\boldsymbol\alpha,\boldsymbol\beta,\boldsymbol\gamma$（对应本章 $\Delta\tilde{\mathbf p},\Delta\tilde{\mathbf v},\Delta\tilde{\mathbf R}$），以 $b_k$ 为参考系：

<a id="eq-vins-prop"></a>

$$
\begin{align*}
\hat{\boldsymbol\alpha}^{b_k}_{i+1}&=\hat{\boldsymbol\alpha}^{b_k}_i+\hat{\boldsymbol\beta}^{b_k}_i\delta t+\tfrac12\mathbf R(\hat{\boldsymbol\gamma}^{b_k}_i)(\hat{\mathbf a}_i-\mathbf b_{a_i})\delta t^2, \\
\hat{\boldsymbol\beta}^{b_k}_{i+1}&=\hat{\boldsymbol\beta}^{b_k}_i+\mathbf R(\hat{\boldsymbol\gamma}^{b_k}_i)(\hat{\mathbf a}_i-\mathbf b_{a_i})\delta t, \tag{3.54} \\
\hat{\boldsymbol\gamma}^{b_k}_{i+1}&=\hat{\boldsymbol\gamma}^{b_k}_i\otimes\begin{bmatrix}1 \\
\tfrac12(\hat{\boldsymbol\omega}_i-\mathbf b_{w_i})\delta t\end{bmatrix}.
\end{align*}
$$

四元数误差用*右乘*小扰动 $\boldsymbol\gamma\approx\hat{\boldsymbol\gamma}\otimes[1,\tfrac12\delta\boldsymbol\theta]^\top$（与本书右扰动一致）。$15$ 维误差态 $\delta\mathbf z=[\delta\boldsymbol\alpha,\delta\boldsymbol\beta,\delta\boldsymbol\theta,\delta\mathbf b_a,\delta\mathbf b_w]^\top$ 满足连续动态 $\dot{\delta\mathbf z}=\mathbf F_t\delta\mathbf z+\mathbf G_t\mathbf n$，离散协方差与雅可比递推

<a id="eq-vins-cov"></a>

$$
\mathbf P_{t+\delta t}=(\mathbf I+\mathbf F_t\delta t)\mathbf P_t(\mathbf I+\mathbf F_t\delta t)^\top+(\mathbf G_t\delta t)\mathbf Q(\mathbf G_t\delta t)^\top,\qquad
  \mathbf J_{t+\delta t}=(\mathbf I+\mathbf F_t\delta t)\mathbf J_t, \tag{3.55}
$$

偏置一阶修正用 $\mathbf J_{b_{k+1}}$ 的子块（如 $\boldsymbol\alpha\approx\hat{\boldsymbol\alpha}+\mathbf J^\alpha_{b_a}\delta\mathbf b_a+\mathbf J^\alpha_{b_w}\delta\mathbf b_w$）。

<a id="ins-two-routes"></a>

> [!TIP]
> **洞见 3.11：Forster 与 VINS-Mono 是同一理论的两种实现**
>
> Forster（旋转矩阵 $+$ 解析 $\mathbf A,\mathbf B$ $+$ 闭式偏置雅可比，GTSAM）与 VINS-Mono（四元数 $+$ 统一 $\mathbf F_t,\mathbf G_t$ $+$ 大 $\mathbf J$ 子块，Ceres）数学等价。差别在工程风格：前者把每个量的雅可比解析写死、流形严谨；后者用一个统一的 $15$ 维误差态转移矩阵，代码更紧凑但需小心四元数右乘约定。理解了本章的流形推导，再看任一实现，就能读出它的取舍，而不只是照搬代码。

<a id="subsec-vio-practical"></a>
### VIO 性能、外参标定与时间同步
好的 VIO 系统漂移低于行进距离的 $1\%$（行 $100\,\mathrm m$ 误差 $<1\,\mathrm m$），某些情形低至 $0.1\%$ [carlone2026handbook, 2026]。数值例：FEJ-WBA-VINS 在 KAIST 城市数据集 sequence 38（$11.42\,\mathrm{km}$、$36\,\mathrm{min}$，相机 $10\,\mathrm{Hz}$、IMU $100\,\mathrm{Hz}$）上，纯在线 VIO（无闭环）最终绝对轨迹误差约 $2.05^\circ$ 与 $21.2\,\mathrm m$（轨迹的 $0.18\%$）。VR 应用（如 Meta Quest 3，刷新率 $72$–$120\,\mathrm{Hz}$）要求 VIO 延迟典型 $10$–$50\,\mathrm{ms}$，否则影响体验、加剧晕动症 [carlone2026handbook, 2026]。

**外参标定与时间同步.** 准确融合需估传感器间相对位姿（如相机相对 IMU 的 $\mathbf T_{bc}$）：离线标定（用标定靶、已知运动）一般更准但繁琐；在线标定把外参作为状态估计、能适应系统变化但可能更复杂甚至病态。时间同步同样关键：未处理的错误同步会显著误差化轨迹——硬件层用公共时钟触发、软件层用 PTP（精确时间协议）或后处理时间戳对齐；若无法同步，某些算法把*时间偏移*作为状态变量估计。

<a id="sec-imu-advanced"></a>
## 进阶：连续时间与高阶预积分

> [!NOTE]
> **注**
>
> **本节是进阶/选读，可先跳过。**到上一节为止，$\mathrm{SO}(3)$ 上的 Forster 预积分因子——测量模型、协方差、偏置修正、残差与雅可比——已经完整，足以实现一个可用的 VIO。本节做两件与骨干*正交*的深化：把“怎么把测量积成增量”这一步做得更精（连续时间/高斯过程，[第 3.10.1 节](#subsec-numint-accuracy)、[第 3.10.2 节](#subsec-cont-rot-preint)），以及换一个流形把三个增量打包成一个群元素（$\mathrm{SE}_2(3)$，[第 3.10.3 节](#subsec-imu-se23-preint)）。两者都不推翻前文，只在采样率低、旋转剧烈、导航级 IMU 或需严谨一致性时才显出价值（判据见 [洞见 3.17](#ins-imu-se23-when)、[洞见 3.18](#ins-beyond-euler)）。首次学习可只读下面的 [洞见 3.12](#ins-advanced-orthogonal)，其余按需回看。

**欧拉积分把信号当成了台阶。** [第 3.4 节](#sec-imu-preint) 的标准预积分用欧拉法（矩形法则）把惯性信号近似为*分段常值*——每个采样时刻一段水平台阶（[图 3.3](#fig-imu-int-accuracy) 左）。双重积分会迅速放大这种阶梯化误差，采样频率越低、台阶越宽，漂移越严重。一个直接的对策是提高 IMU 采样率，但采样率受硬件上限约束、不能任意拔高。于是问题变成：在采样率*固定*时，如何更忠实地还原台阶之间的信号？这正是本节几种方法的共同出发点。

<a id="ins-advanced-orthogonal"></a>

> [!TIP]
> **洞见 3.12：一次重组之后，剩下的全是“怎么积分”**
>
> 要把骨干与进阶的关系想清楚：[第 3.4 节](#sec-imu-preint) 的**变量重组**（剥离初态与重力，得相对增量）与**怎么数值积分**是*两件正交的事*。重组让积分结果可冻结、进因子图；本节换的只是“把测量积成增量”这一步的数值方法——从矩形法升级到梯形法、连续函数乃至高斯过程。预积分的代数骨架（[式 (3.29)](#eq-imu-preint-model) 的测量模型、[式 (3.35)](#eq-cov-recursion) 的协方差递推）原封不动，只是 $\Delta\tilde{\mathbf R}_{ij},\Delta\tilde{\mathbf v}_{ij},\Delta\tilde{\mathbf p}_{ij}$ 的*算法*更精。本节的进阶因此不推翻前文，只提高它的积分精度。

<a id="subsec-numint-accuracy"></a>
### 数值积分精度：从矩形到梯形再到高斯过程
**先把旋转解耦出去。** 预积分难就难在旋转：SO(3) 非欧、群运算不交换，许多经典黎曼积分工具用不上。一条务实的路线是*分而治之*——先把旋转积分当作“已解决”，专注平移/速度这一支用连续时间表示提精度，再回头处理旋转（[第 3.10.2 节](#subsec-cont-rot-preint)）。具体地，把**旋转修正后的加速度计测量**记为

<a id="eq-rot-corrected-acc"></a>

$$
\hat{\mathbf a}_k\doteq\Delta\tilde{\mathbf R}_{ik}\,(\tilde{\mathbf a}_k-\mathbf b_i^a), \tag{3.56}
$$

它已经把姿态的影响吸收进去，剩下的就是一个*向量值*信号的单/双重积分（对照 [式 (3.36)](#eq-preint-recursion) 的速度、位置递推）。关键问题是：给定离散采样 $\{\hat{\mathbf a}_k\}$，用什么函数去插值它们之间的连续段。

**欧拉（矩形法，零阶保持）.**把 $\hat{\mathbf a}$ 在 $[t_k,t_{k+1}]$ 视作常值，即 [式 (3.36)](#eq-preint-recursion)。最简单，但把信号当台阶，低采样率下误差大。

**分段线性（梯形法，常 jerk 模型）.**把 $\hat{\mathbf a}$ 在相邻采样间*线性*插值 [Le Gentil, 2021]。对线性段做第一重积分，恰是数值积分的*梯形法则*；其隐含的运动假设是*加加速度（jerk）在段内常值*——比“加速度常值”更贴合真实平台的平滑运动，已能显著降低积分漂移（[图 3.3](#fig-imu-int-accuracy) 上排）。

**高斯过程（无模型）.**更彻底的做法是*不预设*任何分段运动模型，把 $\hat{\mathbf a}$ 建成一个零均值高斯过程

<a id="eq-gp-acc"></a>

$$
\hat{\mathbf a}(t)\sim\mathcal{GP}\big(\mathbf 0,\ k_a(t,t')\,\mathbf I\big), \tag{3.57}
$$

取*平方指数核* $k_a(t,t')=\sigma^2\exp(-\|t-t'\|^2/2\ell^2)$。平方指数核无穷可微，故 $\hat{\mathbf a}(t)$ 的样本无穷光滑；其超参数（幅值 $\sigma$、长度尺度 $\ell$）控制信号平滑度，可由数据学得或经验设定 [Rasmussen et al., 2006]。关键在于：*积分是线性算子*，而“GP 经线性算子仍是 GP”——于是 $\hat{\mathbf a}$ 的一重积分（速度增量）与二重积分（位置增量）的后验均值与协方差都有*解析*表达，无需任何显式运动模型 [Le Gentil, 2020]。这把“积分误差”从“运动模型与现实的失配”转化为“GP 对数据的拟合优度”，后者随采样自适应（[图 3.3](#fig-imu-int-accuracy) 下排）。

<a id="fig-imu-int-accuracy"></a>

![图 3.3](assets/fig_imu_int_accuracy.svg)

*图 3.3：固定采样率下三种把离散加速度（黑点）还原为连续信号的方式：欧拉法（绿）把信号当台阶、梯形/常 jerk（绿）用直线连点、GP（橙）用无穷光滑函数拟合并解析积分。从左到右积分误差递减。仿  [carlone2026handbook, 2026] 图 11.2–11.3 重绘。*

<a id="subsec-cont-rot-preint"></a>
### 连续加速度与连续旋转预积分
**连续加速度预积分。** 沿 [第 3.10.1 节](#subsec-numint-accuracy) 的思路，把速度、位置增量写成连续模型的解析积分而非欧拉累加。一种取法直接对原始加速度计读数解一个线性时变（LTV）微分方程，分别在“加速度计测量常值”与“*局部*加速度常值”两种假设下给出闭式 [Le Gentil, 2021]。一个值得记住的实验结论：相比标准预积分隐含的*全局*加速度常值假设，**局部加速度常值**更贴近真实场景，在 EuRoC 数据集上把 VIO 精度提升约 $5\%$ [carlone2026handbook, 2026]。连续时间表示还带来一个标准预积分没有的能力——*异步查询*：可在*任意*时刻（而非仅采样时刻）取出预积分增量及其协方差。这对与非硬件同步、甚至完全异步采样的传感器（如事件相机）融合尤其有用，本书在事件相机一章（[第 14 章](14_事件相机SLAM.md)）正是借此把 IMU 接进事件流的连续时间轨迹。

**连续旋转预积分。** 把同一思想推广到旋转会立刻撞上 SO(3) 的非交换性：求解姿态运动学 [式 (3.16)](#eq-imu-kin-cont) 的*乘积积分*

<a id="eq-product-integral"></a>

$$
\mathbf R_{wb}(t{+}\Delta t)=\mathbf R_{wb}(t)\prod_{\tau=t}^{t+\Delta t}\mathrm{Exp}\big(\boldsymbol\omega_b^b(\tau)\big)^{d\tau} \tag{3.58}
$$

*没有*对一般 $\boldsymbol\omega_b^b(\tau)$ 的闭式解 [carlone2026handbook, 2026]。绕开之道是回到*李代数*：用旋转向量 $\mathbf r(t)$（$\mathbf R=\mathrm{Exp}(\mathbf r)$）把旋转参数化为一个*向量空间*里的函数，那里线性工具重新可用。由 [《数学基础》定理 7.5](../数学基础/07_李群与李代数.md#thm-so3-kinematics)，旋转向量的动力学是

<a id="eq-rotvec-dynamics"></a>

$$
\dot{\mathbf r}=\mathbf J_r(\mathbf r)^{-1}\,\boldsymbol\omega_b^b, \tag{3.59}
$$

其中 $\mathbf J_r$ 是 SO(3) 右雅可比。难点在于 $\mathbf r$ 与 $\dot{\mathbf r}$ 都*不*被 IMU 直接观测——陀螺给的是 $\boldsymbol\omega_b^b$。

> [!NOTE]
> **推导：GP 虚拟观测：把陀螺读数变成旋转向量的连续轨迹**
>
> 关键做法是把 $\dot{\mathbf r}$ 建成一个 GP，并引入一组*虚拟观测*（也叫诱导点 / 控制点）$\{\dot{\mathbf r}_{t_\bullet}\}$ 作为该连续函数的代表 [Le Gentil, 2023]。直观上，这些控制点是“连续旋转动力学的骨架”：一旦定下它们，整条 $\mathbf r(t)$（及其在任意时刻的查询）就由 GP 的线性算子推断出来。控制点本身怎么定？把陀螺测量当作对 $\boldsymbol\omega_b^b$ 的观测，按 [式 (3.59)](#eq-rotvec-dynamics) 写残差
>
>
> $$
> \mathbf e_k=\tilde{\boldsymbol\omega}_k-\mathbf J_r\big(\mathbf r(t_k)\big)\,\dot{\mathbf r}(t_k),
> $$
>
>
> 其中 $\mathbf r(t_k),\dot{\mathbf r}(t_k)$ 都是控制点 $\{\dot{\mathbf r}_{t_\bullet}\}$ 经 GP 推断的函数。在所有陀螺采样上最小化 $\sum_k\|\mathbf e_k\|^2$（一个小规模非线性最小二乘），即可定出控制点，进而得到*无模型*的连续旋转轨迹。其精度比标准离散预积分至少改善*一个数量级* [carlone2026handbook, 2026]。

<a id="ins-preint-steam"></a>

> [!TIP]
> **洞见 3.13：连续旋转预积分与本书 STEAM 主线的同与异**
>
> 这条连续旋转预积分与 [《状态估计》第 28.5 节](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam) 的 STEAM 连续时间状态估计**同出一源**：两者都*在李代数里*用 GP 做插值，把“测量时刻 / 估计时刻 / 查询时刻”解耦（[《状态估计》第 28.5.4 节](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam-query) 的核心威力）。可以把本节的连续预积分理解为 STEAM 那套连续时间机器，被裁剪到“一段关键帧间的 IMU”这一短窗上、并把结果*冻结*成一条预积分伪测量。
>
> 两者的实质差别只有一点，值得点明：STEAM 用一个由*线性 SDE*（白噪声加速度先验，[《状态估计》式 (28.20)](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#eq-steam-lti)）导出的 GP，其精度矩阵因*马尔可夫性*而**块三对角、稀疏**（[《状态估计》命题 28.1](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#prop-steam-sparse)）；而这里为追求“无模型”用了*平方指数核*，它*无穷可微但非马尔可夫*，导出的线性系统是**稠密**的。稠密本是 STEAM 极力回避的——但预积分的积分窗口通常很短（一段关键帧间），解一个小稠密系统无伤大雅。**归纳**：同一套连续时间 GP 工具，STEAM 为了*全局稀疏*选马尔可夫核，连续预积分为了*局部无模型*选光滑核；选择由“窗口多长”决定。理解了 STEAM，连续预积分就只是它的一个短窗特例。

<a id="subsec-imu-se23-preint"></a>
### 扩展位姿 $\mathrm{SE}_2(3)$ 上的预积分
**换一个流形，而不是换一种积分（选读）。** 本小节是全章最深的一节，只在需要严谨一致性或导航级精度时才用得上，初次学习可跳过、把 Forster 分量预积分（[第 3.4 节](#sec-imu-preint)）当作骨干即可。[第 3.10.1 节](#subsec-numint-accuracy)、[第 3.10.2 节](#subsec-cont-rot-preint) 的进阶都在“怎么把测量积成增量”上做文章。这里换一条*正交*的路线，不动积分方法，而动**在什么流形上携带状态与不确定度**：把姿态 $\mathbf R$、位置 $\mathbf p$、速度 $\mathbf v$ 三者打包进*一个*李群元素——扩展位姿群 $\mathrm{SE}_2(3)$（[《数学基础》第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23) 给出权威定义：群结构、指数映射、伴随），整段预积分都在这个群上做。本小节沿 Brossard 等 [Brossard et al., 2022] 与 Barfoot [Barfoot, 2024] 的处理，给出 $\mathrm{SE}_2(3)$ 上的预积分：群仿射运动模型、$\mathbf N$ 矩阵均值传播、时间机器、协方差传播、批量 MAP 因子；并三次点明它与 Forster 分量预积分（[第 3.4 节](#sec-imu-preint)）如何统一——后者正是前者“区间内不转”的退化特例。收益有三：不确定度建模更一致（群仿射使误差动力学自治，直接对接不变卡尔曼滤波 InEKF——概览见 [《状态估计》论文 16.1](../状态估计/09_误差状态卡尔曼滤波.md#paper-inekf)，群仿射三等价、log-linear 精确性与完整滤波/预积分理论见 [《状态估计》第 17 章](../状态估计/10_不变卡尔曼滤波与流形滤波族.md) 及其 [《状态估计》第 17.10 节](../状态估计/10_不变卡尔曼滤波与流形滤波族.md#sec-preint-se23)）；干净纳入标准预积分忽略的地球自转；把分开的三个分量收束成一个群元素的统一视角。

> [!NOTE]
> **注**
>
> **记号桥接.**Barfoot 在惯导一章以 $\mathbf C$ 记旋转、$\mathbf T_{iv}\in\mathrm{SE}_2(3)$ 记群元素，并*唯独*在此处采用**右扰动**——这与本书全局右扰动主线恰好一致（[《数学基础》第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23) 的记号对照）。本小节统一用 $\mathbf R$ 记旋转、$\mathbf T\,\mathrm{Exp}(\delta\boldsymbol\xi)$ 右扰动、李代数坐标 $\boldsymbol\xi=[\boldsymbol\phi;\boldsymbol\nu;\boldsymbol\rho]$（旋转、速度、位置，与群矩阵“速度列在位置列之前”的列序一致，见 [《数学基础》定义 7.4](../数学基础/07_李群与李代数.md#def-se23)）。Barfoot 与 Brossard 等把切向量排成 $[\boldsymbol\rho;\boldsymbol\nu;\boldsymbol\phi]$，与本书差首尾两块对调的置换 $\boldsymbol\Pi_9$（[《数学基础》第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23)）；本小节的式子一律按本书的群矩阵列序与切向量顺序写出——时间机器 $\boldsymbol\Delta$ 的非零元位置、增量 $\boldsymbol\Xi_j$ 指数参数的分量顺序、扰动系统矩阵 $\mathbf A$ 与偏置雅可比 $\mathbf B_j$ 的块位置都由此确定；对照原文时须先核对其列序与切向量顺序，切向量相关的 $9$ 维块按 $\boldsymbol\Pi_9(\cdot)\boldsymbol\Pi_9$ 换序。本小节出现的 $\mathbf J=\mathbf J_l(\boldsymbol\phi)$ 是 $\mathrm{SO}(3)$ 的*左*雅可比（[《数学基础》式 (7.31)](../数学基础/07_李群与李代数.md#eq-Jl)），与 Forster 分量式所用右雅可比 $\mathbf J_r$ 互为转置关系（$\mathbf J_l(\boldsymbol\phi)=\mathbf J_r(-\boldsymbol\phi)=\mathbf J_r(\boldsymbol\phi)^\top$）——这是“左/右两套机器”的接口，下文 [洞见 3.14](#ins-imu-se23-fusion1) 详述。

**扩展位姿状态与群仿射运动学。** 把待估状态写成 $\mathrm{SE}_2(3)$ 元素加偏置（速度存于世界系，惯导惯例；此处位置向量记作 $\mathbf p$，与《数学基础》卷 [第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23) 及误差状态卡尔曼滤波章中的 $\mathbf r$ 为同一物理量，三处矩阵列序均为“旋转、速度、位置”，即速度列在位置列之前）：

<a id="eq-imu-se23-state"></a>

$$
\mathbf T=\begin{bmatrix}\mathbf R&\mathbf v&\mathbf p\\\mathbf 0^\top&1&0\\\mathbf 0^\top&0&1\end{bmatrix}\in\mathrm{SE}_2(3),
  \qquad \mathbf b=\begin{bmatrix}\mathbf b^g\\\mathbf b^a\end{bmatrix}\in\mathbb R^6. \tag{3.60}
$$

把测量模型 [式 (3.1)](#eq-imu-gyro)、[式 (3.2)](#eq-imu-accel) 的真值代入连续运动学 [式 (3.16)](#eq-imu-kin-cont)，并把偏置建成随机游走（[式 (3.39)](#eq-bias-brownian)），得 [Barfoot, 2024]

<a id="eq-imu-se23-groupaffine"></a>

$$
\dot{\mathbf R}=\mathbf R(\tilde{\boldsymbol\omega}-\mathbf b^g-\boldsymbol\eta^g)^\wedge,\quad
  \dot{\mathbf p}=\mathbf v,\quad
  \dot{\mathbf v}=\mathbf R(\tilde{\mathbf a}-\mathbf b^a-\boldsymbol\eta^a)+\mathbf g,\quad
  \dot{\mathbf b}^g=\boldsymbol\eta^{bg},\quad \dot{\mathbf b}^a=\boldsymbol\eta^{ba}. \tag{3.61}
$$

关键观察：除去重力项 $\mathbf g$ 与偏置，[式 (3.61)](#eq-imu-se23-groupaffine) 的扩展位姿部分在 $\mathrm{SE}_2(3)$ 上恰是 Barrau–Bonnabel 所称的**群仿射（group-affine）**动力学（[《数学基础》第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23) 的核心论断）。重力是一个*无法塞进* $\mathrm{SE}_2(3)$ 同态部分的仿射驱动项——正是它逼出了下文的“时间机器”技巧。把扰动按右扰动 $\mathbf T=\bar{\mathbf T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$、$\mathbf b=\bar{\mathbf b}+\delta\mathbf b$ 分离，可把 [式 (3.61)](#eq-imu-se23-groupaffine) 拆成*标称*模型（传播均值，[式 (3.62)](#eq-imu-se23-meanprop)）与*扰动*模型（传播协方差，[式 (3.67)](#eq-imu-se23-Amat)），与全书“标称走均值、扰动走不确定度”的套路一致。

**$\mathbf N$ 矩阵与均值传播。** 沿用 IMU 的两条假设：在小区间 $(\tau_{j-1},\tau_j)$ 内 (i) IMU 读数分段常值、(ii) 偏置常值。于是 $\bar{\boldsymbol\omega}_j=\tilde{\boldsymbol\omega}_j-\bar{\mathbf b}^g$、$\bar{\mathbf a}_j=\tilde{\mathbf a}_j-\bar{\mathbf b}^a$ 在区间内为常量，标称扩展位姿动力学成为*线性定常*（LTI）系统，可*精确*积分。其离散更新为 [Barfoot, 2024]

<a id="eq-imu-se23-meanprop"></a>

$$
\begin{aligned}
  \bar{\mathbf R}(\tau_j)&=\bar{\mathbf R}(\tau_{j-1})\,\mathrm{Exp}\!\big(\Delta\tau_j\,\bar{\boldsymbol\omega}_j\big),\\
  \bar{\mathbf v}(\tau_j)&=\bar{\mathbf v}(\tau_{j-1})+\Delta\tau_j\Big(\bar{\mathbf R}(\tau_{j-1})\,\mathbf J(\Delta\tau_j\bar{\boldsymbol\omega}_j)\,\bar{\mathbf a}_j+\mathbf g\Big),\\
  \bar{\mathbf p}(\tau_j)&=\bar{\mathbf p}(\tau_{j-1})+\Delta\tau_j\,\bar{\mathbf v}(\tau_{j-1})+\tfrac12\Delta\tau_j^2\Big(\bar{\mathbf R}(\tau_{j-1})\,\mathbf N(\Delta\tau_j\bar{\boldsymbol\omega}_j)\,\bar{\mathbf a}_j+\mathbf g\Big),
\end{aligned} \tag{3.62}
$$

其中 $\mathbf J(\cdot)=\mathbf J_l(\cdot)$ 是 $\mathrm{SO}(3)$ 左雅可比，而 $\mathbf N(\cdot)$ 是一个**新矩阵函数**——它对速度更新的 $\mathbf J$ 再积一次分，专门刻画“积分区间内旋转也在变”这件事：

<a id="eq-imu-Nmatrix"></a>

$$
\mathbf N(\phi\mathbf a)=2\!\int_0^1\!\alpha\,\mathbf J(\alpha\phi\mathbf a)\,d\alpha
  =2\sum_{n=0}^\infty\frac{1}{(n+2)!}(\phi\mathbf a^\wedge)^n
  =2\frac{1-\cos\phi}{\phi^2}\mathbf I+\Big(1-2\frac{1-\cos\phi}{\phi^2}\Big)\mathbf a\mathbf a^\top+2\frac{\phi-\sin\phi}{\phi^2}\mathbf a^\wedge, \tag{3.63}
$$

$\phi=\|\phi\mathbf a\|$ 为转角、$\mathbf a$ 为单位转轴。

> [!NOTE]
> **推导：$\mathbf N$ 矩阵的闭式来由**
>
> $\mathbf N$ 的积分定义 $\mathbf N=2\int_0^1\alpha\,\mathbf J(\alpha\phi\mathbf a)\,d\alpha$ 直接来自把 LTI 系统的位置分量解析积分：位置是速度的积分，而速度里已含一个 $\mathbf J$，再积一次便对 $\mathbf J$ 加权积分。把 $\mathrm{SO}(3)$ 左雅可比的级数 $\mathbf J(\boldsymbol\psi)=\sum_{n\ge0}\frac{1}{(n+1)!}(\boldsymbol\psi^\wedge)^n$ 代入、令 $\boldsymbol\psi=\alpha\phi\mathbf a$ 并逐项积 $\int_0^1\alpha\cdot\alpha^n\,d\alpha=\frac{1}{n+2}$：
>
>
> $$
> \mathbf N=2\sum_{n\ge0}\frac{1}{(n+1)!}\frac{1}{n+2}(\phi\mathbf a^\wedge)^n=2\sum_{n\ge0}\frac{1}{(n+2)!}(\phi\mathbf a^\wedge)^n,
> $$
>
>
> 即 [式 (3.63)](#eq-imu-Nmatrix) 中间式。再用 $\mathbf a^{\wedge2}=\mathbf a\mathbf a^\top-\mathbf I$（单位轴）把级数按 $\mathbf I,\mathbf a\mathbf a^\top,\mathbf a^\wedge$ 三组分别求和（与 Rodrigues、$\mathbf J$ 闭式同一套技巧，[《数学基础》定理 7.5](../数学基础/07_李群与李代数.md#thm-so3-kinematics) 邻域），即得闭式。两个极限值得记住：$\phi\to0$ 时 $\mathbf N\to\mathbf I$、$\mathbf J\to\mathbf I$，[式 (3.62)](#eq-imu-se23-meanprop) 退回欧拉更新 [式 (3.19)](#eq-imu-euler-meas)。

<a id="ins-imu-se23-fusion1"></a>

> [!TIP]
> **洞见 3.14：$\mathbf N=\mathbf J=\mathbf I$ 时退回 Forster 分量预积分**
>
> 把 [式 (3.62)](#eq-imu-se23-meanprop) 与 [第 3.4 节](#sec-imu-preint) 的 Forster 欧拉递推 [式 (3.19)](#eq-imu-euler-meas) 并排：Forster 用*区间起点*的姿态 $\bar{\mathbf R}(\tau_{j-1})\bar{\mathbf a}_j$ 来更新速度/位置（即把区间内姿态*冻结*在起点）；$\mathrm{SE}_2(3)$ 精确版则插入 $\mathbf J(\Delta\tau_j\bar{\boldsymbol\omega}_j)$（速度）与 $\mathbf N(\Delta\tau_j\bar{\boldsymbol\omega}_j)$（位置）两个修正因子，把“区间内姿态也在随 $\bar{\boldsymbol\omega}_j$ 转动”这件事*精确*积进去。当区间内不转（$\bar{\boldsymbol\omega}_j\to\mathbf 0$）时 $\mathbf J,\mathbf N\to\mathbf I$，两式逐字相同。换言之，[式 (3.19)](#eq-imu-euler-meas) 那条“速度/位置更新假设区间内姿态恒定”的近似（[第 3.3 节](#sec-imu-kinematics) 的有效域讨论），其*精确*补偿恰是 $\mathbf J$ 与 $\mathbf N$。这正是慢率 IMU、剧烈旋转时 $\mathrm{SE}_2(3)$ 预积分更准的根源：它不靠提高采样率，而靠对区间内旋转作*闭式*积分。

**时间机器与精确乘积形式。** 重力项使 [式 (3.62)](#eq-imu-se23-meanprop) 不是纯 $\mathrm{SE}_2(3)$ 乘法。Brossard 的处理是引入一族**时间机器**（time machines）辅助矩阵：$5\times5$ 的

<a id="eq-imu-timemachine"></a>

$$
\boldsymbol\Delta(\tau)=\begin{bmatrix}\mathbf I&\mathbf 0&\mathbf 0\\\mathbf 0^\top&1&\tau\\\mathbf 0^\top&0&1\end{bmatrix}\in\mathbb T,
  \qquad
  \boldsymbol\Delta(\tau)^{-1}=\boldsymbol\Delta(-\tau),
  \qquad
  \boldsymbol\Delta(\tau_1)\boldsymbol\Delta(\tau_2)=\boldsymbol\Delta(\tau_1+\tau_2), \tag{3.64}
$$

它们关于矩阵乘法构成一个一维交换群 $\mathbb T$；右乘 $\boldsymbol\Delta(\tau)$ 把速度列的 $\tau$ 倍加到位置列上（第 $4$ 列是速度、第 $5$ 列是位置），即 $\boldsymbol\Delta^{-1}\mathbf T\boldsymbol\Delta$ 把位置换成 $\mathbf p+\tau\mathbf v$、其余不变。其 $9\times9$ 伴随版记 $\mathcal D(\boldsymbol\Delta)$，按 $[\boldsymbol\phi;\boldsymbol\nu;\boldsymbol\rho]$ 排序为 $\mathcal D(\boldsymbol\Delta(\tau))=\big[\begin{smallmatrix}\mathbf I&\mathbf 0&\mathbf 0\\\mathbf 0&\mathbf I&\mathbf 0\\\mathbf 0&\tau\mathbf I&\mathbf I\end{smallmatrix}\big]$。$\mathbb T$ 与 $\mathrm{SE}_2(3)$ 之间有一条关键搬移恒等式 $\mathrm{Exp}\!\big((\mathcal D(\boldsymbol\Delta)\boldsymbol\xi)^\wedge\big)=\boldsymbol\Delta^{-1}\mathrm{Exp}(\boldsymbol\xi^\wedge)\boldsymbol\Delta$。借它，单步均值传播 [式 (3.62)](#eq-imu-se23-meanprop) 可*精确*写成三个 $\mathrm{SE}_2(3)$ 元素的乘积 [Brossard et al., 2022; Barfoot, 2024]：

<a id="eq-imu-se23-product"></a>

$$
\mathbf T_j=\mathbf T_{g,j}\,\boldsymbol\Delta_j^{-1}\mathbf T_{j-1}\boldsymbol\Delta_j\,\boldsymbol\Xi_j,
  \qquad
  \boldsymbol\Xi_j=\mathrm{Exp}\!\left(\begin{bmatrix}\Delta\tau_j\,\bar{\boldsymbol\omega}_j\\[1pt]\Delta\tau_j\,\bar{\mathbf a}_j\\[1pt]\tfrac12\Delta\tau_j^2\,\mathbf J_j^{-1}\mathbf N_j\,\bar{\mathbf a}_j\end{bmatrix}^{\!\wedge}\right), \tag{3.65}
$$

其中 $\mathbf T_{g,j}$ 是只含重力的 $\mathrm{SE}_2(3)$ 元素、$\boldsymbol\Delta_j=\boldsymbol\Delta(\Delta\tau_j)$、$\mathbf J_j=\mathbf J(\Delta\tau_j\bar{\boldsymbol\omega}_j)$、$\mathbf N_j=\mathbf N(\Delta\tau_j\bar{\boldsymbol\omega}_j)$。**增量 $\boldsymbol\Xi_j$ 只依赖 IMU 读数与偏置**，不含起点位姿/速度/重力——这就是 $\mathrm{SE}_2(3)$ 版的“预积分量”。把 [式 (3.65)](#eq-imu-se23-product) 沿多步连乘，再用搬移恒等式把所有 $\mathbf T_{g}$ 与 $\boldsymbol\Delta$ 滑到一起，可把整段窗口内的全部重力元素*合并成一个*，大幅减少矩阵乘法数——这正是“time machines”名字的来历：把不同时刻的项搬到同一时刻。

<a id="eq-imu-Xi"></a>

$$
\boldsymbol\Xi_j=\begin{bmatrix}\mathrm{Exp}(\Delta\tau_j\bar{\boldsymbol\omega}_j)&\Delta\tau_j\,\mathbf J_j\bar{\mathbf a}_j&\tfrac12\Delta\tau_j^2\,\mathbf N_j\bar{\mathbf a}_j\\\mathbf 0^\top&1&0\\\mathbf 0^\top&0&1\end{bmatrix}\in\mathrm{SE}_2(3). \tag{3.66}
$$

<a id="ins-imu-se23-fusion2"></a>

> [!TIP]
> **洞见 3.15：$\boldsymbol\Xi_j$ 的三行 $=$ Forster 的 $\Delta\mathbf R,\Delta\mathbf v,\Delta\mathbf p$ 装进一个群元素**
>
> 逐行读 [式 (3.66)](#eq-imu-Xi)：左上角 $\mathrm{Exp}(\Delta\tau_j\bar{\boldsymbol\omega}_j)$ 就是单步旋转增量（Forster 的 $\Delta\tilde{\mathbf R}$ 因子）；速度列 $\Delta\tau_j\mathbf J_j\bar{\mathbf a}_j$、位置列 $\tfrac12\Delta\tau_j^2\mathbf N_j\bar{\mathbf a}_j$ 就是单步的速度、位置增量（Forster 的 $\Delta\tilde{\mathbf v},\Delta\tilde{\mathbf p}$ 贡献，只是多了 $\mathbf J_j,\mathbf N_j$ 的区间内旋转修正，见 [洞见 3.14](#ins-imu-se23-fusion1)）。**Forster 把这三件事当成三个分开的对象**——$\Delta\mathbf R$ 活在 $\mathrm{SO}(3)$、$\Delta\mathbf v,\Delta\mathbf p$ 活在 $\mathbb R^3$，各自递推、各自传协方差；**$\mathrm{SE}_2(3)$ 把它们当成一个群元素 $\boldsymbol\Xi_j$**，一次群乘法同时推进三者。这就是整体视角的含义：分量视角与整体视角携带*同样*的信息，区别只是“三个零件”还是“一台机器”。VINS-Mono 的四元数三元组 $(\boldsymbol\alpha,\boldsymbol\beta,\boldsymbol\gamma)$（[第 3.9.2 节](#subsec-vins-quat)）是同一三元组的又一种坐标写法。

**协方差传播。** 扰动模型（右扰动误差 $\delta\mathbf x=[\delta\boldsymbol\phi;\delta\boldsymbol\nu;\delta\boldsymbol\rho;\delta\mathbf b^g;\delta\mathbf b^a]\in\mathbb R^{15}$，前 $9$ 维按本书 $\mathrm{SE}_2(3)$ 切向量排序）是一个 LTV 系统 $\dot{\delta\mathbf x}=\mathbf A\,\delta\mathbf x+\mathbf L\,\mathbf w$，其中（区间内 IMU/偏置常值时为 LTI）

<a id="eq-imu-se23-Amat"></a>

$$
\mathbf A=\begin{bmatrix}
  -\bar{\boldsymbol\omega}^\wedge&\mathbf 0&\mathbf 0&-\mathbf I&\mathbf 0\\
  -\bar{\mathbf a}^\wedge&-\bar{\boldsymbol\omega}^\wedge&\mathbf 0&\mathbf 0&-\mathbf I\\
  \mathbf 0&\mathbf I&-\bar{\boldsymbol\omega}^\wedge&\mathbf 0&\mathbf 0\\
  \mathbf 0&\mathbf 0&\mathbf 0&\mathbf 0&\mathbf 0\\
  \mathbf 0&\mathbf 0&\mathbf 0&\mathbf 0&\mathbf 0\end{bmatrix}, \tag{3.67}
$$

$\mathbf L$ 把白噪声 $\mathbf w=[\boldsymbol\eta^g;\boldsymbol\eta^a;\boldsymbol\eta^{bg};\boldsymbol\eta^{ba}]$ 注入对应行（旋转行 $-\boldsymbol\eta^g$、速度行 $-\boldsymbol\eta^a$、两偏置行各 $+\mathbf I$）。状态转移 $\boldsymbol\Phi_j=\exp(\mathbf A_j\Delta\tau_j)$，离散协方差递推

<a id="eq-imu-se23-cov"></a>

$$
\boldsymbol\Sigma_j=\boldsymbol\Phi_j\,\boldsymbol\Sigma_{j-1}\,\boldsymbol\Phi_j^\top+\boldsymbol\Sigma_{w,j},
  \qquad
  \boldsymbol\Sigma_{w,j}=\int_{\tau_{j-1}}^{\tau_j}\boldsymbol\Phi(\tau_j,t)\,\mathbf L\mathbf Q_C\mathbf L^\top\boldsymbol\Phi(\tau_j,t)^\top dt, \tag{3.68}
$$

$\mathbf Q_C$ 为白噪声功率谱密度阵。把 $\boldsymbol\Phi(\tau_j,t)\approx\mathbf I+\mathbf A_j(\tau_j-t)+\cdots$ 代入逐项积分，得 $\boldsymbol\Sigma_{w,j}$ 到 $O(\Delta\tau_j^3)$ 的级数（保留到三阶以保正定）：

$$
\boldsymbol\Sigma_{w,j}\approx\Delta\tau_j\,\mathbf L\mathbf Q_C\mathbf L^\top
  +\tfrac12\Delta\tau_j^2\big(\mathbf A_j\mathbf L\mathbf Q_C\mathbf L^\top+\mathbf L\mathbf Q_C\mathbf L^\top\mathbf A_j^\top\big)
  +\tfrac16\Delta\tau_j^3\big(2\mathbf A_j\mathbf L\mathbf Q_C\mathbf L^\top\mathbf A_j^\top+\mathbf A_j^2\mathbf L\mathbf Q_C\mathbf L^\top+\mathbf L\mathbf Q_C\mathbf L^\top(\mathbf A_j^\top)^2\big).
$$

窗口内多步 IMU 把 [式 (3.68)](#eq-imu-se23-cov) 逐步复合，得整段 $15\times15$ 协方差 $\boldsymbol\Sigma_J$。形式上这与 Forster 分量版的协方差递推 [式 (3.35)](#eq-cov-recursion)（$\boldsymbol\Sigma\!\leftarrow\!\mathbf A\boldsymbol\Sigma\mathbf A^\top\!+\!\mathbf B\boldsymbol\Sigma_\eta\mathbf B^\top$）完全同构——区别仅在于 $\mathrm{SE}_2(3)$ 版把旋转/速度/位置/偏置的全部互相关装进*一个* $15$ 维高斯，其 $\mathbf A$ 的耦合（如 $-\bar{\mathbf a}^\wedge$ 把姿态误差传入速度误差）由群结构自动给出，不必手工拼接。

**批量 MAP 预积分因子。** 批量估计只在窗口两端 $\tau_0,\tau_J$ 保留状态。定义 $\mathrm{SE}_2(3)$ 上的预积分误差（旋转/速度/位置合成 $9$ 维 $\mathbf e_T$，偏置 $6$ 维 $\mathbf e_b$） [Barfoot, 2024]：

<a id="eq-imu-se23-error"></a>

$$
\mathbf e_T=\mathrm{Log}\!\Big(\mathbf T_J^{-1}\,\mathbf T_{g,J:0}\,\boldsymbol\Delta_{J:0}^{-1}\,\mathbf T_0\textstyle\prod_{j=1}^J\boldsymbol\Delta_j\boldsymbol\Xi_j\Big)^\vee,
  \qquad
  \mathbf e_b=\begin{bmatrix}\mathbf b^g_0-\mathbf b^g_J\\\mathbf b^a_0-\mathbf b^a_J\end{bmatrix}, \tag{3.69}
$$

其中所有重力元素已用时间机器合并成 $\mathbf T_{g,J:0}$、所有 $\boldsymbol\Delta$ 合并成 $\boldsymbol\Delta_{J:0}$，$\mathrm{Log}(\cdot)^\vee$ 是 $\mathrm{SE}_2(3)$ 的对数。直观说，$\mathbf e_T$ 就是“窗口末端真实状态”与“由起点经 IMU 预积分推出的预测状态”之差，在李群意义下度量。对两端做右扰动 $\mathbf T_k=\mathbf T_{\mathrm{op},k}\mathrm{Exp}(\boldsymbol\epsilon_k^\wedge)$，并对起点偏置做 $\mathbf b_0=\mathbf b_{\mathrm{op},0}+\boldsymbol\beta_0$，线性化得

<a id="eq-imu-se23-linerr"></a>

$$
\mathbf e\approx\mathbf e_{\mathrm{op}}+\mathbf F_0\,\boldsymbol\varepsilon_0-\mathbf E_J\,\boldsymbol\varepsilon_J,
  \quad
  \mathbf F_0=\begin{bmatrix}\boldsymbol{\mathcal J}(\mathbf e_{\mathrm{op},T})^{-1}\mathbf V_0&\boldsymbol{\mathcal J}(\mathbf e_{\mathrm{op},T})^{-1}\mathbf V_0\mathbf B_0\\\mathbf 0&\mathbf I\end{bmatrix},
  \quad
  \mathbf E_J=\begin{bmatrix}\boldsymbol{\mathcal J}(\mathbf e_{\mathrm{op},T})^{-1}&\mathbf 0\\\mathbf 0&\mathbf I\end{bmatrix}, \tag{3.70}
$$

$\boldsymbol\varepsilon_k=[\boldsymbol\epsilon_k;\boldsymbol\beta_k]$，$\boldsymbol{\mathcal J}(\cdot)$ 是 $\mathrm{SE}_2(3)$ 的（左）雅可比（[《数学基础》第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23)），$\mathbf V_0$ 是起点扰动经一串伴随搬到误差处的常量。偏置只通过 $\boldsymbol\Xi_j$ 进入，其敏感度由

<a id="eq-imu-se23-biasjac"></a>

$$
\boldsymbol\Xi_j\approx\boldsymbol\Xi_{\mathrm{op},j}\,\mathrm{Exp}\!\big((\boldsymbol{\mathcal J}(-\boldsymbol\xi_{\mathrm{op},j})\mathbf B_j\boldsymbol\beta_0)^\wedge\big),
  \qquad
  \mathbf B_0=\sum_{j=1}^J\Big(\textstyle\prod_{\ell=1}^j\mathcal D_\ell^{-1}\mathrm{Ad}(\boldsymbol\Xi_{\mathrm{op},\ell})\Big)\boldsymbol{\mathcal J}(-\boldsymbol\xi_{\mathrm{op},j})\mathbf B_j \tag{3.71}
$$

累加得到（$\mathbf B_j=\partial\boldsymbol\xi_j/\partial\mathbf b$ 是 [式 (3.65)](#eq-imu-se23-product) 指数参数 $\boldsymbol\xi_j$ 对偏置 $\mathbf b=[\mathbf b^g;\mathbf b^a]$ 的雅可比，行块按 $[\boldsymbol\phi;\boldsymbol\nu;\boldsymbol\rho]$ 排为 $\mathbf B_j=\big[\begin{smallmatrix}-\Delta\tau_j\mathbf I&\mathbf 0\\\mathbf 0&-\Delta\tau_j\mathbf I\\\frac12\Delta\tau_j^2\,\partial(\mathbf J_j^{-1}\mathbf N_j\bar{\mathbf a}_j)/\partial\mathbf b^g&-\frac12\Delta\tau_j^2\,\mathbf J_j^{-1}\mathbf N_j\end{smallmatrix}\big]$；其中对 $\mathbf J_j^{-1}\mathbf N_j\bar{\mathbf a}_j$ 关于偏置的展开可用 $\mathbf J(\phi)^{-1}\mathbf N(\phi)=\mathbf I-\tfrac16\phi^\wedge+\tfrac1{360}\phi^{\wedge3}-\cdots$ 截断，首项 $\partial(\mathbf J_j^{-1}\mathbf N_j\bar{\mathbf a}_j)/\partial\mathbf b^g\approx-\tfrac16\Delta\tau_j\bar{\mathbf a}_j^\wedge$）。把 $\tfrac12(\mathbf e_{\mathrm{op}}-\mathbf F^{-1}\delta\mathbf x)^\top\boldsymbol\Sigma_J^{-1}(\cdot)$ 作为运动先验项加入批量 MAP [式 (3.42)](#eq-imu-map)，即得 $\mathrm{SE}_2(3)$ 预积分因子。

<a id="ins-imu-se23-fusion3"></a>

> [!TIP]
> **洞见 3.16：一个 $\mathrm{SE}_2(3)$ 群残差 $=$ Forster 的三分量残差**
>
> Forster 的 $9$ 维残差 [式 (3.43)](#eq-imu-residual) 把旋转残差用 $\mathrm{Log}$ 度量、速度/位置残差用向量减法度量——分别活在 $\mathrm{SO}(3)$ 与 $\mathbb R^3\times\mathbb R^3$。$\mathrm{SE}_2(3)$ 的 $\mathbf e_T$（[式 (3.69)](#eq-imu-se23-error)）把三者合成*一个*群对数残差，用单一 $\mathrm{Log}_{\mathrm{SE}_2(3)}$ 度量整体差异。二者携带同样信息，但 $\mathrm{SE}_2(3)$ 残差的协方差权重 $\boldsymbol\Sigma_J$ 天然含旋转-速度-位置的全部互相关（Forster 版同样有，只是写成 $9\times9$ 分块）。偏置雅可比 $\mathbf B_0$（[式 (3.71)](#eq-imu-se23-biasjac)）正对应 Forster 的 $\partial\Delta\bar{\mathbf R}/\partial\mathbf b^g,\partial\Delta\bar{\mathbf v}/\partial\mathbf b,\ldots$（[式 (3.38)](#eq-bias-jacobians)）：两者都是“一次预计算、偏置小变时 $O(1)$ 线性修正”（[式 (3.37)](#eq-bias-correction) 与 [洞见 3.9](#ins-bias-firstorder) 的同一思想）。**结论**：Forster 分量预积分与 $\mathrm{SE}_2(3)$ 整体预积分不是两套理论，而是*同一套预积分在两种坐标下的写法*——分量式贴近手算与 GTSAM/VINS 实现，群式贴近一致性分析与 InEKF。理解了一个，另一个只是“拆开”或“打包”。

<a id="tab-imu-se23-vs-forster"></a>

*表 3.7：Forster 分量预积分 vs. $\mathrm{SE}_2(3)$ 整体预积分（同一信息的两种坐标）*

| 方面 | Forster 分量视角（[第 3.4 节](#sec-imu-preint)） | $\mathrm{SE}_2(3)$ 整体视角（本小节） |
|:---|:---|:---|
| 状态载体 | $\Delta\mathbf R\in\mathrm{SO}(3)$，$\Delta\mathbf v,\Delta\mathbf p\in\mathbb R^3$ | 一个 $\boldsymbol\Xi_j\in\mathrm{SE}_2(3)$ |
| 区间内旋转 | 冻结在起点（$\mathbf N=\mathbf J=\mathbf I$） | 闭式补偿 $\mathbf J_j,\mathbf N_j$（[式 (3.63)](#eq-imu-Nmatrix)） |
| 增量定义 | 三式 [式 (3.25)](#eq-imu-rel-increment) | 一群元素 [式 (3.66)](#eq-imu-Xi) |
| 残差 | $[\mathbf r_{\Delta\mathbf R};\mathbf r_{\Delta\mathbf v};\mathbf r_{\Delta\mathbf p}]$ [式 (3.43)](#eq-imu-residual) | 单一 $\mathbf e_T=\mathrm{Log}(\cdots)^\vee$ [式 (3.69)](#eq-imu-se23-error) |
| 协方差 | $9\times9$ 分块递推 [式 (3.35)](#eq-cov-recursion) | $15\times15$ 群上递推 [式 (3.68)](#eq-imu-se23-cov) |
| 偏置修正 | $\partial\Delta/\partial\mathbf b$ 一阶 [式 (3.38)](#eq-bias-jacobians) | $\mathbf B_0$ 累加 [式 (3.71)](#eq-imu-se23-biasjac) |
| 最擅长 | 手算、GTSAM/VINS 实现 | 一致性分析、InEKF、地球自转 |

**左右扰动只差一个符号。** 本小节用右扰动 $\mathbf T_{iv}=\mathbf T_{\mathrm{op},iv}\mathrm{Exp}(\boldsymbol\epsilon_r^\wedge)$，而少数章节沿 Barfoot 原推导用左扰动（如 [第 4 章](04_点云处理.md) 的点云跟踪，[第 4.7.2 节](04_点云处理.md#sec-pc-track-gn)），写作 $\mathbf T_{vi}=\mathrm{Exp}(\boldsymbol\epsilon_\ell^\wedge)\mathbf T_{\mathrm{op},vi}$。因 $(\mathbf T_{\mathrm{op},iv}\mathrm{Exp}(\boldsymbol\epsilon^\wedge))^{-1}=\mathrm{Exp}(-\boldsymbol\epsilon^\wedge)\mathbf T_{\mathrm{op},vi}$，两种扰动都落在“车体一侧”，故 $\boldsymbol\epsilon_r=-\boldsymbol\epsilon_\ell$、对应观测雅可比 $\mathbf G_r=-\mathbf G_\ell$ [Barfoot, 2024]。**推论**：换边只是统一改个符号——之所以在惯导/$\mathrm{SE}_2(3)$ 处选右扰动，正因 IMU 运动模型作用在 $\mathbf T_{iv}$（车到世界）上，右扰动让群仿射结构与本书右扰动主线同时成立（[《数学基础》第 7.13 节](../数学基础/07_李群与李代数.md#sec-se23) 记号对照）。

**地球自转与导航级应用。** 群上传播不确定度的好处之一，是能干净纳入标准预积分忽略的*地球自转*项（科氏力、离心力，对照 [第 3.7.3 节](#subsec-gravity) 末的讨论）：把地球自转角速度并入 $\boldsymbol\Omega$ 的标称部分即可，$\mathrm{SE}_2(3)$ 的群结构使之与重力项一样被时间机器干净处理。一个海上导航数值实例显示，用导航级 IMU 配线速度传感器、在 $\mathrm{SE}_2(3)$ 上做扩展位姿预积分，行驶 $1.8\,\mathrm{km}$、历时一小时后平移误差仅约 $5\,\mathrm m$ [carlone2026handbook, 2026]。配合不变滤波（InEKF），群仿射动力学给出*与轨迹无关*的误差动力学，一致性优于标准 EKF——其概览见 [《状态估计》论文 16.1](../状态估计/09_误差状态卡尔曼滤波.md#paper-inekf)，完整滤波推导与“群仿射 $\Rightarrow$ 误差自治”的严格证明见 [《状态估计》第 17 章](../状态估计/10_不变卡尔曼滤波与流形滤波族.md)。

<a id="ins-imu-se23-when"></a>

> [!TIP]
> **洞见 3.17：何时该上 $\mathrm{SE}_2(3)$ 预积分**
>
> 对 $100$–$200\,\mathrm{Hz}$ 常规 MEMS、$0.1$–$1\,\mathrm s$ 关键帧间隔、近地小范围，Forster 分量预积分（[第 3.4 节](#sec-imu-preint)）足够，$\mathbf N,\mathbf J$ 修正被噪声淹没、不必上群。当 IMU 为*导航级*、窗口*长*、运动*剧烈*（区间内旋转大）、需*严谨一致性*（接 InEKF）或要纳入*地球自转*时，$\mathrm{SE}_2(3)$ 预积分的整体视角才显出价值。两者是同一预积分的两种写法（[表 3.7](#tab-imu-se23-vs-forster)），按需取用，而非彼此替代。

> [!WARNING]
> **练习**
>
> 1.  由 [式 (3.63)](#eq-imu-Nmatrix) 的级数证明 $\mathbf N(\mathbf 0)=\mathbf I$，并验证 $\bar{\boldsymbol\omega}_j\to\mathbf 0$ 时 [式 (3.62)](#eq-imu-se23-meanprop) 退回欧拉更新 [式 (3.19)](#eq-imu-euler-meas)（即 [洞见 3.14](#ins-imu-se23-fusion1)）。
>
> 2.  直接做 $5\times5$ 分块乘法验证 [式 (3.64)](#eq-imu-timemachine) 的三条群性质（封闭/逆/交换），并说明为何 $\mathbb T$ 是交换群而 $\mathrm{SE}_2(3)$ 不是。
>
> 3.  把 [式 (3.66)](#eq-imu-Xi) 的三行与 Forster 单步增量（[式 (3.25)](#eq-imu-rel-increment) 的被加项）逐项对应，指出多出来的 $\mathbf J_j,\mathbf N_j$ 各修正了什么。
>
> 4.  （综合）论证 $\mathrm{SE}_2(3)$ 残差 $\mathbf e_T$（[式 (3.69)](#eq-imu-se23-error)）与 Forster 残差 [式 (3.43)](#eq-imu-residual) 在小残差下一阶等价（提示：对群对数做一阶展开，分量读出）。

<a id="subsec-advanced-misc"></a>
### 学习增强的惯性里程计
当辅助源（视觉）暂时缺位——如 AR/VR 手部跟踪时手快速移出相机视野、或无纹理场景使 VIO 退化到仅靠 IMU——无约束的捷联积分会迅速发散。近年的对策是把神经网络嵌进惯性里程计来压低纯惯性漂移 [carlone2026handbook, 2026]，体现了几何建模与数据驱动融合的共同原则：**学习不推翻 [式 (3.42)](#eq-imu-map) 的 MAP 母方程，而是把方程里手工设计的某个零件换成可学习的**。落到惯性里程计，被替换的零件主要有三类：

- **数据驱动的偏置/去噪**：用网络把 [式 (3.1)](#eq-imu-gyro)、[式 (3.2)](#eq-imu-accel) 测量模型里的偏置 $\mathbf b$ 或残余噪声建成可学习项，再送入一个*可微积分模块*按运动学积分（TLIO [Liu et al., 2020] 用网络回归位移与其不确定度、再以 EKF 融合；亦有工作用真值偏置直接监督）；

- **直接回归相对运动**：跳过逐采样积分，用网络从一段含噪 IMU 序列直接预测位移（IONet [Chen et al., 2018] 开此路、RoNIN [Herath et al., 2020] 在行人惯性里程计上给出强基线）——这把“测量模型 $+$ 积分”整体换成一个学习式残差 $\mathbf e_\theta$；

- **概率式偏置建模**：用条件扩散模型把偏置建成一个*概率分布*而非点估计 [carlone2026handbook, 2026]，与把测量权重/残差分布视作可学习量的思路一致。

这些方法在*见过的*运动分布与传感器特性下能大幅降漂，但跨平台、跨运动模式的泛化仍有限（换一颗噪声特性不同的 IMU、换一类运动即可能退化）——纯回归模块天然易受训练分布制约。**本体感受**（proprioceptive）里程计是另一条不依赖外感受的路：足式机器人用足地接触约束、轮式平台用轮装 IMU 的单平面运动约束，都能把纯惯性的死推漂移压到*亚百分比*量级——足式接触辅助惯导正是不变滤波（[《状态估计》第 17 章](../状态估计/10_不变卡尔曼滤波与流形滤波族.md)）的标志性应用，本书在腿式里程计一章（[第 15 章](15_腿式里程计.md)）专门兑现，此处不展开。

<a id="ins-beyond-euler"></a>

> [!TIP]
> **洞见 3.18：什么时候需要超越欧拉预积分**
>
> 对 $100$–$200\,\mathrm{Hz}$ 的常规 MEMS IMU、$0.1$–$1\,\mathrm s$ 的关键帧间隔，标准欧拉预积分的积分误差通常被传感器噪声淹没，不必上连续/高阶法。只有当 IMU 率低、运动剧烈（高 jerk）、或与异步传感器（事件相机）融合时，连续/GP 预积分的精度增益才显著。先把骨干做对，再考虑这些进阶。

## 常见误解汇总

*表：本章常见误解与正确理解*

| 误解 | 正确理解 |
|:---|:---|
| 加速度计测的是运动学加速度 | 测的是*比力* $\mathbf R^\top(\mathbf a-\mathbf g)$；静止时读 $-\mathbf R^\top\mathbf g$（指天、大小 $g$） |
| 传感器在体心附近可忽略杆臂 | 旋转下杆臂产生与真加速度同阶的二次激励，会污染偏置估计（[洞见 3.3](#ins-imu-leverarm)） |
| 偏置上标 $a/g$ 指坐标系 | 指传感器类型（加计/陀螺），与坐标系无关 |
| $\Delta\mathbf v_{ij},\Delta\mathbf p_{ij}$ 是真实速度/位置变化 | 是刻意定义、扣掉重力与初态的伪测量，使右端只依赖测量 |
| 偏置变了就得重新积分整段 IMU | 一阶修正 [式 (3.37)](#eq-bias-correction)：一次预计算雅可比，之后 $O(1)$ 线性修正 |
| 白噪声与随机游走的 $\Delta t$ 缩放方向相同 | 相反：白噪声方差 $\propto1/\Delta t$，随机游走 $\propto\Delta t$ |
| Allan 图平台值（偏置不稳定 $B$）就是随机游走系数 | 不是：$B$ 来自 $1/f$、随机游走来自 $1/f^2$（斜率 $+1/2$）；二者不同 |
| 单目纯视觉也能估尺度 | 不能；IMU 的有量纲加速度在非退化运动下使尺度可观 |
| VIO 全局位置和 yaw 可观 | 一般不可观（4 维零空间）；只有 roll/pitch 经重力可观 |
| 预积分用更高阶积分总更好 | 常规 MEMS 下欧拉误差被噪声淹没；高阶仅在低率/高 jerk/异步时显著 |

## 本章小结

学完本章，你多了一项能力：把两关键帧间高频含噪的 IMU 流，压成一条与初态、重力解耦的相对运动伪测量（$\mathrm{SO}(3)$ 上的 Forster 预积分），并为它配上可在线递推的协方差、可一阶修正的偏置依赖、以及进因子图所需的残差与解析雅可比。围绕这条骨干，本章还建立了：IMU 的测量与误差模型（比力、偏置、杆臂、扩展内参）、连续/离散捷联运动学与纯惯性递推的漂移律、连续$\leftrightarrow$离散噪声换算与 Allan 方差标定、初始对准与视觉惯性可观测性，以及作为进阶的连续时间/$\mathrm{SE}_2(3)$ 预积分。这条预积分因子将在视觉惯性里程计（[第 7 章](07_视觉惯性里程计VIO.md)）、组合导航、激光与腿式里程计中反复作为“运动约束”被调用。

本章知识与主要公式来源于 Forster 等的流形预积分、SLAM Handbook、VINS-Mono（程小六《视觉惯性 SLAM》可作四元数对照）、Barfoot、Woodman、Kalibr 等，具体见延伸阅读。

**符号表。**

*表：本章符号表*

| 符号 | 含义 |
|:---|:---|
| $\mathbf R_{wb}\in\mathrm{SO}(3)$ | 体系到世界系旋转（body-to-world） |
| $\tilde{\boldsymbol\omega},\tilde{\mathbf a}$ | 陀螺/加速度计原始测量（比力） |
| $\mathbf b^g,\mathbf b^a$ | 陀螺/加速度计偏置（随机游走） |
| $\mathbf r_b^{sb},\mathbf R_{sb}$ | 杆臂（体原点$\to$传感器点位移）/ 传感器到体旋转外参 |
| $\mathbf T_a,\mathbf T_g,\mathbf T_s$ | 加计/陀螺尺度-失准阵 / 陀螺 g-敏感阵 |
| $\boldsymbol\eta^g,\boldsymbol\eta^a$ | 加性白噪声；离散 $\boldsymbol\eta^{gd},\boldsymbol\eta^{ad}$ |
| $\mathbf g$ | 世界系重力向量 |
| $\Delta\tilde{\mathbf R}_{ij},\Delta\tilde{\mathbf v}_{ij},\Delta\tilde{\mathbf p}_{ij}$ | 预积分（旋转/速度/位置）测量 |
| $\delta\boldsymbol\phi_{ij},\delta\mathbf v_{ij},\delta\mathbf p_{ij}$ | 预积分噪声；$\boldsymbol\eta_{ij}^\Delta=[\delta\boldsymbol\phi;\delta\mathbf v;\delta\mathbf p]$ |
| $\boldsymbol\Sigma_{ij}$ | 预积分 $9\times9$ 协方差；$\boldsymbol\Sigma_\eta$ 原始 IMU $6\times6$ |
| $\mathbf J_r,\mathbf J_r^{-1}$ | SO(3) 右雅可比及其逆 |
| $\partial\Delta\bar{(\cdot)}/\partial\mathbf b$ | 预积分量对偏置的雅可比（五个） |
| $\Delta t,\Delta t_{ij}$ | IMU 采样周期、关键帧间总时长 |
| $\mathbf r_{\mathcal I_{ij}}$ | $9$ 维预积分 IMU 残差 |
| $\sigma_g,\sigma_a,\sigma_{bg},\sigma_{ba}$ | 连续噪声参数（Kalibr） |

**公式速查表。**

*表：本章核心公式速查*

| 名称 | 公式 |
|:---|:---|
| 陀螺/加计模型 | [式 (3.1)](#eq-imu-gyro), [式 (3.2)](#eq-imu-accel) |
| 含杆臂加计模型 | [式 (3.8)](#eq-imu-accel-leverarm)（切向 $+$ 向心修正） |
| 扩展内参（尺度/失准/g-敏感） | [式 (3.9)](#eq-imu-accel-ext), [式 (3.10)](#eq-imu-gyro-ext), [式 (3.11)](#eq-imu-gsens) |
| 连续运动学 | [式 (3.16)](#eq-imu-kin-cont) |
| 相对增量定义 | [式 (3.25)](#eq-imu-rel-increment) |
| 预积分测量模型 | [式 (3.29)](#eq-imu-preint-model) |
| 协方差迭代 | [式 (3.35)](#eq-cov-recursion)（$\mathbf A,\mathbf B$ 见 [式 (3.34)](#eq-AB-matrices)） |
| 预积分量递推 | [式 (3.36)](#eq-preint-recursion) |
| 偏置一阶修正 | [式 (3.37)](#eq-bias-correction)（雅可比 [式 (3.38)](#eq-bias-jacobians)） |
| IMU 残差 | [式 (3.43)](#eq-imu-residual) |
| 残差雅可比 | [式 (3.44)](#eq-jac-p), [式 (3.45)](#eq-jac-v), [式 (3.46)](#eq-jac-R) |
| 连续$\leftrightarrow$离散噪声 | [式 (3.20)](#eq-noise-white-disc), [式 (3.21)](#eq-noise-rw-disc), [式 (3.22)](#eq-kalibr-conv) |
| 静态/解析对准 | [式 (3.51)](#eq-static-align)（重力，roll/pitch）, [式 (3.52)](#eq-analytic-align)（地球自转，全姿态） |
| 4 维不可观 | [定理 3.1](#thm-imu-obs) |
| 旋转修正加速度 | [式 (3.56)](#eq-rot-corrected-acc)（连续平移预积分的被积量） |
| 旋转向量动力学 | [式 (3.59)](#eq-rotvec-dynamics)（连续旋转预积分，GP 虚拟观测） |

**知识点总表。**

*表：本章知识点总表*

| \# | 知识点 | 核心要点 | 难度 | 在本章中的地位 |
|:---|:---|:---|:--:|:--:|
| 1 | IMU 测量/误差模型 | 比力、偏置、白噪声 | $\bigstar\bigstar$ | 骨干 |
| 2 | 杆臂效应与外参 | 切向 $+$ 向心修正；角速度二次激励、污染偏置 | $\bigstar\bigstar\bigstar$ | 次优 |
| 3 | 扩展内参 | 尺度/失准 $\mathbf T_a,\mathbf T_g$、g-敏感 $\mathbf T_s$；标定用 | $\bigstar\bigstar$ | 次优 |
| 4 | 连续/离散运动学 | $\dot{\mathbf R},\dot{\mathbf v},\dot{\mathbf p}$；欧拉离散；$+\mathbf g$ 来由 | $\bigstar\bigstar$ | 骨干 |
| 5 | 相对增量与预积分 | 与初态/重力解耦；分离噪声 | $\bigstar\bigstar\bigstar$ | 骨干 |
| 6 | 协方差迭代传播 | $\boldsymbol\Sigma\leftarrow\mathbf A\boldsymbol\Sigma\mathbf A^\top+\mathbf B\boldsymbol\Sigma_\eta\mathbf B^\top$ | $\bigstar\bigstar\bigstar$ | 骨干 |
| 7 | 偏置一阶修正 | 免重积分；五个雅可比 | $\bigstar\bigstar\bigstar$ | 骨干 |
| 8 | IMU 因子残差/雅可比 | $9$ 维残差；解析雅可比 | $\bigstar\bigstar\bigstar$ | 骨干 |
| 9 | 连续/离散噪声 + Allan | $1/\Delta t$ vs $\Delta t$；五项辨识 | $\bigstar\bigstar$ | 次优 |
| 10 | 初始对准/可观测性 | 重力对齐；4 维不可观；退化 | $\bigstar\bigstar\bigstar$ | 次优 |
| 11 | 因子图/VIO 接口 | 滑窗、边缘化、四元数对照 | $\bigstar\bigstar\bigstar$ | 次优 |
| 12 | 数值积分精度 | 矩形$\to$梯形(常 jerk)$\to$GP；旋转修正加速度 | $\bigstar\bigstar\bigstar$ | 前沿 |
| 13 | 连续/GP 预积分 | 旋转向量 GP 虚拟观测；与 STEAM 同源（稀疏 vs 稠密核） | $\bigstar\bigstar\bigstar\bigstar$ | 前沿 |
| 14 | 扩展位姿/解析对准/学习 IO | $\mathrm{SE}_2(3)$ 预积分$+$地球自转；解析对准；可学组件 | $\bigstar\bigstar\bigstar\bigstar$ | 前沿 |

## 延伸阅读

- **Forster 等，On-Manifold Preintegration**（arXiv:1512.02363，TRO 2017） [Forster et al., 2017]——SO(3) 流形预积分奠基论文，含完整噪声传播、偏置修正与残差雅可比；本章理论主线。

- **VINS-Mono**（arXiv:1708.03852，TRO 2018） [Qin et al., 2018]——四元数离散预积分 $+$ 滑窗紧耦合优化的代表实现；工程对照。

- **SLAM Handbook 第 11 章**（Inertial Odometry for SLAM） [carlone2026handbook, 2026]——惯性里程计的现代综述：可观测性、退化、连续时间与学习方法。

- **Kalibr / Rehder 等** [Rehder et al., 2016]——相机-IMU 时空标定与 IMU 噪声模型的事实标准工具；连续$\leftrightarrow$离散噪声换算。

- **Woodman, An Introduction to Inertial Navigation**（UCAM-CL-TR-696） [Woodman, 2007]——惯导误差源、捷联机理、Allan 方差入门，直觉清晰。

- **Yang 等，Online Self-Calibration for VINS**（arXiv:2201.09170） [Yang et al., 2023]——完整 IMU 内参模型（尺度/失准/g-敏感）与可观测性/退化分析。

## 与后续章节的关系

| 后续章节 | 与本章的关系 | 本章哪个知识点为其铺垫 |
|:---|:---|:---|
| [第 5 章](05_视觉里程计.md)（视觉里程计） | 视觉因子与 IMU 因子并列入因子图 | 预积分因子残差、因子图接口 |
| [第 7 章](07_视觉惯性里程计VIO.md)（VIO） | 紧耦合视觉惯性优化的核心 | 全章（预积分 + 协方差 + 残差 + 可观测性） |
| [《状态估计》第 16 章](../状态估计/09_误差状态卡尔曼滤波.md)（误差状态滤波） | 协方差传播的滤波对偶 | 迭代协方差递推、误差状态线性化 |
| [《状态估计》第 17 章](../状态估计/10_不变卡尔曼滤波与流形滤波族.md)（不变滤波） | $\mathrm{SE}_2(3)$ 群仿射与误差自治的滤波/因子对偶 | 扩展位姿预积分（[第 3.10.3 节](#subsec-imu-se23-preint) $\leftrightarrow$ [《状态估计》第 17.10 节](../状态估计/10_不变卡尔曼滤波与流形滤波族.md#sec-preint-se23)） |

## 故障排查手册

| 症状 | 可能原因 | 排查步骤 | 相关 |
|:---|:---|:---|:---|
| 状态几秒内发散 | 重力符号/世界系约定不一致 | 1.确认 ENU/NED；2.静止时查估计 $\mathbf a^w\approx\mathbf 0$；3.核对 $\mathbf g$ 方向 | [第 3.2.1 节](#subsec-imu-std-model) |
| 预积分与重积分对不上 | 递推顺序写反（先 $\mathbf v$ 后 $\mathbf p$） | 1.按 $\mathbf p\to\mathbf v\to\mathbf R$ 顺序；2.单步对比逐步重积分 | [第 3.5.2 节](#subsec-iter-cov) |
| IMU 约束权重失衡 | 噪声单位换算错（ARW 当 $\sigma_g$） | 1.用 [式 (3.22)](#eq-kalibr-conv) 换算；2.Allan 反推核对；3.检查 $1/\Delta t$ 缩放 | [第 3.3.3 节](#subsec-cont-disc-noise) |
| 偏置变化后协方差不一致 | 协方差更新放在预积分量更新之后 | 1.把协方差/雅可比更新提前到 [式 (3.36)](#eq-preint-recursion) 之前；2.用旧 $\Delta\tilde{\mathbf R}$ | [第 3.6.3 节](#subsec-imu-algo) |
| 尺度估计发散/漂移 | 退化运动（匀速/纯旋转） | 1.检查运动激励；2.查 [表 3.6](#tab-imu-degenerate)；3.加绝对测量或激发加速度 | [第 3.8.2 节](#subsec-aided-obs) |
| 快速旋转段旋转残差异常 | 偏置雅可比漏转置或 $\mathbf J_r$ 处理不当 | 1.核对 [式 (3.38)](#eq-bias-jacobians) 第一式的 $(\cdot)^\top$；2.大角度时查 $\mathbf J_r$ | [第 3.5.3 节](#subsec-bias-correction) |

## API 速查表

| 接口（GTSAM/manif 风格） | 一句话说明 |
|:---|:---|
| `PreintegratedImuMeasurements::integrateMeasurement(a,w,dt)` | 单步累加 IMU 测量（[算法 3.1](#alg-imu-preint) 步骤 1–5） |
| `...::deltaRij()/deltaVij()/deltaPij()` | 取 $\Delta\tilde{\mathbf R},\Delta\tilde{\mathbf v},\Delta\tilde{\mathbf p}$ |
| `...::preintMeasCov()` | 取 $9\times9$ 协方差 $\boldsymbol\Sigma_{ij}$（GTSAM 按 `NavState` 切空间排为 \[旋转; 位置; 速度\]，与本书 $[\delta\boldsymbol\phi;\delta\mathbf v;\delta\mathbf p]$ 差后两块对调） |
| `ImuFactor(xi,vi,xj,vj,bias,pim)` | 构造预积分 IMU 因子（残差 [式 (3.43)](#eq-imu-residual)；GTSAM 残差同按 \[旋转; 位置; 速度\] 排列） |
| `...::biasCorrectedDelta(bias)` | 偏置一阶修正（[式 (3.37)](#eq-bias-correction)） |
| `rightJacobianSO3(phi)` | SO(3) 右雅可比 $\mathbf J_r$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)） |
| `Rot3::Expmap/Logmap` | $\mathrm{Exp}/\mathrm{Log}$ |

**版本信息.**本章代码示例对照 GTSAM 4.x 的 `ImuFactor`/`PreintegratedImuMeasurements` 与 VINS-Mono 的 `IntegrationBase`; 符号约定见本章开头的记号说明。
