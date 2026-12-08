<a id="ch-found-leg-control"></a>
# 第 38 章　足式运动控制：MPC 与 WBC

> 所属卷：[《机器人学基础》](README.md) · 足式专属

读到这里,零件其实已经备齐了:降阶模型一章交付了单刚体模型,步态一章交付了接触时序与落脚点,部四交付了通用的 MPC 与 WBC。现在给一个具体任务——让一台四足机器人以 $1.5\,\mathrm{m/s}$ 小跑穿过走廊,途中被人从侧面推一把,不许摔。这些零件怎么拼成一个每两毫秒都在向十二个电机发力矩的控制器?哪一层算什么、以什么频率算、层与层之间交接什么?这正是本章要做的事:把通用框架*钉到四足这台具体机器上*。部四讲的是"方法是什么",本章讲"钉上去的一切具体化"——单刚体状态到底怎么装配、足端力约束长什么样、步态相位如何进优化、接触腿数跳变怎么处理、上下两层的口径差如何协调。凡通用理论,一律回引上游、就地重述两三行、不重推。

本章的主线是今天四足工业界实际在跑的栈:**单刚体凸 MPC(Cheetah 3 一脉)算足端力,全身控制 WBC 落成关节力矩**,二者级联 [Di Carlo et al., 2018; Kim et al., 2019]。更早的虚拟力与瞬时平衡控制器作为这条栈的前身,一节讲清"从哪来";非线性 MPC(NMPC)把凸化时做过的近似逐件还回去,是这条栈的现代延伸。全章顺着这条栈走三遍:先全景([第 38.1 节](#sec-leg-ctrl-stack)),再从简到全走通一条完整可跑的链([第 38.2 节](#sec-leg-precursor)、[第 38.3 节](#sec-leg-srbmpc)、[第 38.4 节](#sec-leg-wbc)、[第 38.5 节](#sec-leg-grf)),最后把每个近似还回去、把每个部件的替换件放进谱系([第 38.6 节](#sec-leg-nmpc)、[第 38.7 节](#sec-leg-frontier)、[第 38.8 节](#sec-leg-ctrl-practice))。

<a id="sec-leg-ctrl-stack"></a>
## 足式运动控制栈：为何 MPC + WBC 双层
**三层栈与频率分工。** 四足的运动控制在工程上分三层 [于宪元, 2021]:最上层是**步态规划层**,根据速度指令确定步态时序与落脚点(上一章的内容);中层是**身体控制层**,用 MPC 在降阶模型上优化未来一段的质心运动与足端支持力;底层是**关节控制层**,经逆运动学与全身控制,把中层给出的轨迹与足端力转换为各关节的力矩。三层的节拍不同:MPC 每周期要解一个优化问题,跑在约 $50\sim100\,\mathrm{Hz}$;WBC 只解瞬时问题,跑在约 $500\,\mathrm{Hz}$;关节伺服环更快。分工可以概括成一句:**MPC 回答"质心该受多大的力才能既跟上轨迹又不失稳",WBC 回答"各关节该出多大力矩才能实现那份力、同时办好其余任务"**。

**混合控制:同一条腿,两套控制律。** 这条栈有一个贯穿始终的结构事实:腿在支撑相和摆动相之间循环切换,两种相位用*完全不同*的控制律 [于宪元, 2021]——支撑相的腿要向地面施力,是*力控制*;摆动相的腿要沿规划轨迹把足端送到下一个落点,是*位置控制*。Cheetah 3 的状态机就是按这个事实组织的 [Di Carlo et al., 2018]:某足按计划处于空中时运行摆动腿控制器,否则运行地面力控制器。摆动腿的控制律是任务空间的 PD 加前馈,

$$
\boldsymbol{\tau}_i=\mathbf{J}_i^\top\big[\mathbf{K}_p({}^{\mathcal{B}}\mathbf{p}_{i,\mathrm{ref}}-{}^{\mathcal{B}}\mathbf{p}_i)+\mathbf{K}_d({}^{\mathcal{B}}\mathbf{v}_{i,\mathrm{ref}}-{}^{\mathcal{B}}\mathbf{v}_i)\big]+\boldsymbol{\tau}_{i,\mathrm{ff}},
$$

前馈项用单腿的操作空间惯量补偿参考加速度与重力科氏项;Cheetah 3 还按"闭环自然频率恒定"整定增益——腿的表观质量随位形变,取 $K_{p,i}=\omega_i^2\Lambda_{ii}$ 让各方向的自然频率 $\omega_i$ 不随位形漂移 [Di Carlo et al., 2018] (操作空间惯量见 [第 22 章](22_操作空间控制.md),此处只取用)。摆动侧至此没有新东西——真正的新问题全在支撑侧:*支撑腿的力从哪来?*这就是中层 MPC 的事,也是本章的重心。

<a id="subsec-leg-underact"></a>
### 为什么非预测不可:四足动态步态的间歇欠驱
支撑力这件事,为什么不能像机械臂那样"当下误差、当下反馈"地解决?答案藏在足式运动的一个内禀属性里。

<a id="def-leg-underactuated"></a>

> [!TIP]
> **定义 38.1：间歇欠驱系统**
>
> 把广义力写成 $\boldsymbol{\tau}=\mathbf{B}(\mathbf{q})\mathbf{u}$。若 $\operatorname{rank}\mathbf{B}$ 会*间歇性*地小于 $\dim\mathbf{q}$——即在某些时间区间内,$\mathbf{B}$ 的左零空间方向上的广义加速度不能由输入*直接*指定——则称之为*间歇欠驱系统*。要点在"直接"二字:这些方向仍可经惯量耦合被间接影响(腿式机器人正是靠这条路走起来的),不能指定的是它们的瞬时值。任何依靠间歇接触移动的腿式系统(人、马、四足机器人)都是其典型代表。

**腾空相:质心走一条无法再改变的抛物线。** 先看一个最朴素的例子 [Di Carlo et al., 2018; 于宪元, 2021]。一名运动员跃过障碍分三个阶段:起跳、腾空、落地。忽略空气阻力,腾空阶段系统只受重力,质心轨迹是一条抛物线——此刻无论肌肉如何发力,质心的运动都改变不了;跳得多高多远,*完全取决于起跳阶段*地面作用力的大小与方向。所以运动员必须**在起跳阶段就为腾空后的质心运动做好准备**——这正是预测。腾空阶段也并非无事可做:质心轨迹虽定,四肢姿态仍可调整,为落地做准备。机器人的控制器应当有同样的前瞻:在当前周期不仅算出当下的控制量,还要算出未来一段时间的控制量序列,让即将到来的欠驱窗口"有备而入"。

**不腾空也欠驱:对角步态的支撑线。** 四足最常用的对角步态(trot)不需要腾空就已经欠驱 [于宪元, 2021]。对角步态下,右前与左后腿摆动,左前与右后腿支撑。把两个支撑足端近似为点,其连线称*支撑线*。两个支撑足的反力作用点*都在这条线上*,对支撑线的力臂为零——于是无论足底反力多大,**都产生不了绕支撑线的力矩**:机器人绕支撑线转动的方向是欠驱的([图 38.1](#fig-leg-underact))。半个迈步周期后支撑与摆动互换,欠驱方向随之切换。结论自然浮现:要让欠驱方向不失稳,控制器必须在某方向*即将*欠驱之前就为它准备好角动量与姿态;在欠驱*即将*解除之前,也要为恢复可驱做准备。**对角步态的控制器必须具备预测能力。**Cheetah 3 的作者把这一点说得更一般:bound、gallop 这类动态步态里机身*始终*欠驱,预测控制正是靠"沿时域优化并顾及未来约束",才能为飞行相提前布置、在欠驱期间调节机身状态 [Di Carlo et al., 2018]。

<a id="fig-leg-underact"></a>

![图 38.1](assets/fig_leg_underact.svg)

*图 38.1：对角步态的欠驱性:两支撑足的反力 $\mathbf{f}_i,\mathbf{f}_j$ 作用点都在支撑线上、力臂为零,无法产生绕支撑线的力矩——绕支撑线转动的方向欠驱。半个周期后支撑/摆动互换,欠驱方向随之切换。控制器须在欠驱来临前预先准备,这是四足需要预测(MPC)的物理根源。*

<a id="ins-leg-why-mpc"></a>

> [!TIP]
> **洞见 38.1：WBC 无预测,故需 MPC(双层的第一条立论)**
>
> 为什么不能只用 WBC 这种考虑了完整机器人动力学的方法?因为 **WBC 只求解*瞬时*的关节力矩与力**——它把*当前*任务映射成*当前*关节指令,无法理解和考虑系统未来的状态,也就无法提前为未来做准备 [于宪元, 2021]。在动态步态里这一不足危害很大:支撑相后半段,纯 WBC(以及一切无预测的算法)不会为即将到来、没有地面反力的飞行相做准备;飞行相后半程,也不会为落地冲击做准备。相位切换处恰恰最需要前瞻,而这正是反应式控制做不到、MPC 的预测时域天然覆盖的。这与通用 MPC 一章"接触序列作为已知的未来"的立论([第 28 章](28_机器人模型预测控制.md),[洞见 28.10](28_机器人模型预测控制.md#ins-mpc-rti-premise))合在一起看:四足的相位序列由步态调度器*预先*给定,MPC 正好利用这份已知的未来,提前安排力的分配。

<a id="subsec-leg-why-wbc"></a>
### 为什么 MPC 之外还要 WBC:两层各司其职

<a id="ins-leg-mpc-wbc"></a>

> [!TIP]
> **洞见 38.2：预测层与瞬时层的互补(第二条立论)**
>
> 既然 MPC 能统筹未来,为何不让它一路直算到关节力矩?因为*看得远*与*看得全*是一对天平。MPC 要在毫秒预算内看到未来零点几秒,就只能用*简化*模型(单刚体,十三维)——它算出的是质心层的"该受多大力",看不到腿的完整动力学、关节限位、摆动足的精确轨迹。WBC 反过来:用*完整*的浮基多体模型,能精确协调各关节、各任务、各约束,但只看当下。二者互补:**MPC 用"简化模型 + 长时域"负责把力分配得能撑过未来那段欠驱窗口,WBC 用"完整模型 + 瞬时优化"负责把那份力落成各关节协调、且不越限的力矩** [Kim et al., 2019]。这里说"负责",不说"保证":两层各自解的都是有限时域、有限模型下的优化问题,闭环稳定性并没有在本书或其源文献里被证明,工程上靠的是滚动重解与高频反馈。[第 38.3 节](#sec-leg-srbmpc) 讲上层,[第 38.4 节](#sec-leg-wbc) 讲下层,[第 38.5 节](#sec-leg-grf) 讲两层如何咬合。

**控制栈全貌。** 把感知、规划、控制、执行连起来,四足运动控制栈如 [图 38.2](#fig-leg-ctrl-arch):步态/轨迹规划器给出接触相位 $s_i$ 与期望质心轨迹;单刚体 MPC 算出足端力 $\mathbf{f}^{\mathrm{MPC}}$;WBC 与逆动力学把力映射成关节力矩 $\boldsymbol{\tau}$;状态估计器为 MPC 提供当前状态 $\mathbf{x}(0)$、为 WBC 提供反馈。本章聚焦 MPC 与 WBC 两块;估计是下一章的正主([第 39 章](39_足式状态估计.md)),步态属上一章([第 37 章](37_步态生成与落脚点规划.md))。

<a id="fig-leg-ctrl-arch"></a>

![图 38.2](assets/fig_leg_ctrl_arch.svg)

*图 38.2：四足运动控制栈(虚线框为本章主体):规划给相位与期望轨迹,MPC(单刚体、$\sim$100 Hz)算足端力,WBC / 逆动力学($\sim$500 Hz)把力映射成关节力矩,估计器为两层供状态与反馈。[第 38.2 节](#sec-leg-precursor) 的瞬时平衡控制器相当于把 MPC 块换成 $N_p=1$ 的退化版。*

> [!WARNING]
> **练习**
>
> 1.  画出四足*同侧步态*(pace,同侧两腿同时摆动)的支撑线,说明它在哪个方向欠驱,并与对角步态([图 38.1](#fig-leg-underact))对比。
>
> 2.  用 [洞见 38.1](#ins-leg-why-mpc)、[洞见 38.2](#ins-leg-mpc-wbc) 的语言各写一句话,分别回答"为何非 MPC 不可""为何 MPC 之外还要 WBC"。
>
> 3.  (概念)一台只用 PD 跟踪机身高度的四足,从小跑切换到带腾空的步态时,为何容易在落地瞬间失稳?这与 [定义 38.1](#def-leg-underactuated) 的哪一句对应?

<a id="sec-leg-precursor"></a>
## 前身：从虚拟力到瞬时平衡 QP
在凸 MPC 成为主流之前,四足控制走过两级台阶:先用*虚拟构件*把"力怎么落到关节"讲清,再用*瞬时优化*把"多条腿怎么分力"讲清。这两级台阶不只是历史——它们与凸 MPC 之间是干净的数学包含关系,走过一遍,MPC 的每个部件都有了来处。

<a id="subsec-leg-vmc-recall"></a>
### 虚拟模型控制:力怎么落到关节
降阶模型一章已把虚拟模型控制(VMC)讲全([第 36.8 节](36_腿足降阶模型谱系-LIPM·ZMP·DCM·SLIP·SRBD与选型.md#sec-leg-vmc)),此处只就地重述两句:VMC 用虚拟的机械构件(弹簧、阻尼器等)连接机器人的作用点,由虚拟构件产生*虚拟力*来驱动机器人达成期望运动;虚拟力不是执行器的真实输出,须经雅可比转置 $\boldsymbol{\tau}=\mathbf{J}^\top\mathbf{f}$(部一静力对偶,[第 4.7 节](04_微分运动学与几何雅可比.md#sec-jac-statics))映射成关节力矩,让真实力矩产生与虚拟力相同的效果 [于宪元, 2021]。它直觉强、不需要逆动力学,把"工作空间的力 $\to$ 关节力矩"这半件事解决得干净利落。但它没有回答另一半:四条腿同时着地时,*每条腿该分担多大的力*?虚拟构件给出的是机身该受的*合*力,合力怎么拆给各足,VMC 只能靠手工设计。把"拆力"交给优化,就是下一小节。

<a id="subsec-leg-instant-qp"></a>
### 瞬时平衡控制器:力怎么在腿间分配
**单刚体力平衡。** 忽略腿部质量(四肢较轻、惯性远小于躯干,MIT Cheetah 一系的标准近似 [于宪元, 2021]),机身是一个受各支撑足端力驱动的单刚体。设第 $i$ 足端位置 $\mathbf{p}_i$、质心位置 $\mathbf{p}_c$、总质量 $m$、质心惯量 $\mathbf{I}_G$,期望的质心加速度与角加速度为 $\ddot{\mathbf{p}}_{c,d}$ 与 $\dot{\boldsymbol{\omega}}_{b,d}$,则"要产生这份期望运动,四足的合力与合力矩该是多少"可写成一个线性方程 [于宪元, 2021]:

$$
\underbrace{\begin{bmatrix}
    \mathbf{I}_3 & \cdots & \mathbf{I}_3\\
    [\mathbf{p}_1-\mathbf{p}_c]_\times & \cdots & [\mathbf{p}_4-\mathbf{p}_c]_\times
  \end{bmatrix}}_{\mathbf{A}}
  \underbrace{\begin{bmatrix}\mathbf{f}_1\\\vdots\\\mathbf{f}_4\end{bmatrix}}_{\mathbf{F}}
  =
  \underbrace{\begin{bmatrix} m(\ddot{\mathbf{p}}_{c,d}-\mathbf{g})\\ \mathbf{I}_G\,\dot{\boldsymbol{\omega}}_{b,d}\end{bmatrix}}_{\mathbf{b}_d}.
$$

上半是牛顿方程(合力),下半是欧拉方程(对质心的合力矩)。这里的 $\mathbf{g}$ 是重力*矢量*,竖直分量为负($\mathbf{g}={}^{\mathcal{W}}[0,0,-9.8]^\top$,全章统一,[式 (38.11)](#eq-lc-newton) 与 [式 (38.24)](#eq-lc-cont-13state) 同),所以 $-\mathbf{g}$ 一项是向上的:把 $\ddot{\mathbf{p}}_{c,d}=\mathbf{0}$、$m=10\,\mathrm{kg}$ 代进去,右端给 $\sum\mathbf{f}_i={}^{\mathcal{W}}[0,0,+98]^\top\,\mathrm{N}$——静止站立时四足合力向上托住体重,与 $f_{z,i}\ge0$ 相容。符号写反会让整个 QP 要求地面向下拉,可行域直接为空,是这一段最容易出的错。各量在同一坐标系下表达即可——笔记按机身系取足端与质心位置 [于宪元, 2021],力臂只依赖相对位置 $\mathbf{p}_i-\mathbf{p}_c$。数一数就发现问题:方程 $6$ 个,未知力分量 $3n_c$ 个——一般**欠定**(严格的判据是力臂映射的秩而非未知数个数,连对角支撑那种"$3n_c$ 恰好等于 $6$"的情形也仍然欠定,见 [洞见 38.19](#ins-leg-grf-alloc))。同一份期望运动可以由无穷多种"各腿分担方案"实现,该选哪一种?

**用 QP 挑最优分配。** 既然解不唯一,就按代价挑:让机身运动尽量跟上期望、力尽量小、力的变化尽量平缓。支撑状态下动力学对 $\mathbf{F}$ 线性,这恰是一个二次规划 [于宪元, 2021]:

$$
\mathbf{F}^{*}=\arg\min_{\mathbf{F}\in\mathbb{R}^{12}}
  (\mathbf{A}\mathbf{F}-\mathbf{b}_d)^\top\mathbf{S}\,(\mathbf{A}\mathbf{F}-\mathbf{b}_d)
  +\alpha\|\mathbf{F}\|^2+\beta\|\mathbf{F}-\mathbf{F}^{*}_{\mathrm{prev}}\|^2
  \qquad\text{s.t.}\quad \mathbf{C}\mathbf{F}\le\mathbf{d},
$$

三项代价各管一头:跟踪期望运动、限制力的幅值(省电机、防饱和)、抑制相邻两拍力的突变(避免力矩抖振);约束把力限制在摩擦锥(或其线性化)内保证物理可行,摆动腿则以接触布尔量 $s_i$ 把对应力直接置零。这个*平衡控制器*已经能让四足站立、蹲起、抗推——它就是许多开源四足栈里的"第零档"控制器。

<a id="ins-lc-control-stack"></a>

> [!TIP]
> **洞见 38.3：控制栈定位:优化算的是虚拟力,下游转关节力矩**
>
> 平衡 QP(以及后面的 MPC)在控制链中的位置很精确:四足是物理系统,*施加力才能改变运动状态*;优化层的产出是*足端(虚拟)力*,随后由逆运动学 / 雅可比 / 逆动力学把它转换为关节力矩去驱动 [于宪元, 2021]。最简的转换是单腿静力学前馈 $\boldsymbol{\tau}_i=-\mathbf{J}_i^\top\mathbf{f}_i$(负号因"地面给足端的力"与"足端给地面的力"互为反作用;$\mathbf{J}_i$ 为单腿雅可比,[第 4 章](04_微分运动学与几何雅可比.md)):触地腿速度变化小、腿又轻,静力学近似成立。高速时这条近似误差变大,升级路径就是引入完整浮基逆动力学——[第 38.4 节](#sec-leg-wbc) 的 WBC。即:优化层工作在*任务空间(足端力)*,下游负责映射到*执行器空间(关节力矩)*。这条链条本节先记下,[第 38.5 节](#sec-leg-grf) 把它完整闭合。

<a id="subsec-leg-pose-feedback"></a>
### 位姿反馈律:期望加速度从哪来
平衡 QP 的输入 $\mathbf{b}_d$ 里躺着一对还没交代的量:期望线加速度 $\ddot{\mathbf{p}}_{c,d}$ 与期望角加速度 $\dot{\boldsymbol{\omega}}_{b,d}$。它们从哪来?答案是一层*位姿反馈*:给定机身当前位姿与目标位姿,这一刻机身该产生多大的加速度,误差才会又快又稳地收敛。这层参考是瞬时 QP 与后面 MPC *共享*的——瞬时 QP 用它单步生成 $\mathbf{b}_d$,MPC 把同一个"跟踪期望位姿"写进沿时域的代价;它还是双足机身反馈任务的原型([第 38.4.3 节](#subsec-leg-body-feedforward))。所以值得在这里一次推透。

位置与姿态要分开处理:机身位置三轴解耦,逐轴标量 PD 即可;姿态在 $\mathrm{SO}(3)$ 上,不能解耦。两处地基不重推、只回引:连续域二阶系统的临界阻尼在关节控制一章已讲透([式 (20.5)](20_关节空间运动控制.md#eq-jc-critical-damp)),"姿态误差不能欧拉角相减"在逆运动学与阻抗两章已反复点破([第 5 章](05_解析逆运动学.md)、[第 23 章](23_阻抗与导纳控制.md))。此处只补两样四足平衡控制器*独有*的落地形:控制环是*离散*的($500\,\mathrm{Hz}$,周期 $\Delta t=0.002\,\mathrm{s}$),临界阻尼要重新配置;姿态误差要落成*世界系*的几何 PD,与 MPC 的世界系状态一致。推导承宇树《四足机器人控制算法》第 8 章 [卞泽坤等, 2023] (与于宪元 [于宪元, 2021]同脉)。

**位置:离散双积分 PD 的临界阻尼。** **第一步(离散运动学)。**控制环内以匀加速更新(前向欧拉),机身位置 $\mathbf{p}_s$、速度 $\dot{\mathbf{p}}_s$、加速度 $\ddot{\mathbf{p}}_s$ 满足

<a id="eq-lc-bal-disc-kin"></a>

$$
\mathbf{p}_{s,k+1}=\mathbf{p}_{s,k}+\Delta t\,\dot{\mathbf{p}}_{s,k}+\tfrac{(\Delta t)^2}{2}\ddot{\mathbf{p}}_{s,k},
  \qquad
  \dot{\mathbf{p}}_{s,k+1}=\dot{\mathbf{p}}_{s,k}+\Delta t\,\ddot{\mathbf{p}}_{s,k}. \tag{38.1}
$$

**第二步(误差状态)。**目标位置 $\mathbf{r}$ 匀速运动(目标加速度为零),定义误差 $\Delta\mathbf{p}_k=\mathbf{r}_k-\mathbf{p}_{s,k}$、$\Delta\dot{\mathbf{p}}_k=\dot{\mathbf{r}}_k-\dot{\mathbf{p}}_{s,k}$;把目标的离散运动学与 [式 (38.1)](#eq-lc-bal-disc-kin) 逐项相减,误差自身满足一个离散系统。三轴解耦,取 $x$ 轴、以 $\ddot x_k$ 为输入:

<a id="eq-lc-bal-ss-x"></a>

$$
\begin{bmatrix}\Delta x_{k+1}\\ \Delta\dot x_{k+1}\end{bmatrix}
  =\begin{bmatrix}1 & \Delta t\\ 0 & 1\end{bmatrix}
  \begin{bmatrix}\Delta x_k\\ \Delta\dot x_k\end{bmatrix}
  -\begin{bmatrix}\tfrac{(\Delta t)^2}{2}\\ \Delta t\end{bmatrix}\ddot x_k. \tag{38.2}
$$

**第三步(PD 律代入)。**取 $\ddot x_k=k_p\,\Delta x_k+k_d\,\Delta\dot x_k$($k_p,k_d>0$),代入 [式 (38.2)](#eq-lc-bal-ss-x) 消去输入,得自治闭环 $\mathbf{s}_{k+1}=\mathbf{A}\mathbf{s}_k$(状态 $\mathbf{s}_k=[\Delta x_k,\Delta\dot x_k]^\top$):

<a id="eq-lc-bal-closed"></a>

$$
\mathbf{A}=\begin{bmatrix}1-\tfrac{(\Delta t)^2}{2}k_p & \Delta t-\tfrac{(\Delta t)^2}{2}k_d\\[3pt] -\Delta t\,k_p & 1-\Delta t\,k_d\end{bmatrix}. \tag{38.3}
$$

**第四步(极点配置)。**误差演化由 $\mathbf{A}$ 的特征值支配:收敛要求两特征值模长小于 $1$。但四足平衡还*不容振荡*——机身来回晃动,足底力反复换向,既伤步态又伤硬件;复特征值的辐角随步数累积、分量正负交替,正是振荡的来源。故进一步要求两根为落在 $(0,1)$ 内的*实数*([图 38.3](#fig-lc-bal-convergence))。特征方程 $\lambda^2+b\lambda+c=0$ 的系数由 [式 (38.3)](#eq-lc-bal-closed) 直接算出:

<a id="eq-lc-bal-chareq"></a>

$$
b=-\operatorname{tr}\mathbf{A}=-2+\tfrac{(\Delta t)^2}{2}k_p+\Delta t\,k_d,\qquad
  c=\det\mathbf{A}=1+\tfrac{(\Delta t)^2}{2}k_p-\Delta t\,k_d. \tag{38.4}
$$

临界阻尼(两实根相等、实根中收敛最快)要求判别式为零。关键一步是把判别式*因式分解*:

<a id="eq-lc-bal-discr"></a>

$$
b^2-4c=\Big[\tfrac{(\Delta t)^2}{2}k_p+\Delta t\,k_d\Big]^2-4(\Delta t)^2k_p
  =\Big[\underbrace{\tfrac{(\Delta t)^2}{2}k_p+\Delta t\,k_d}_{>0}+2\Delta t\sqrt{k_p}\Big]\Big[\tfrac{(\Delta t)^2}{2}k_p+\Delta t\,k_d-2\Delta t\sqrt{k_p}\Big], \tag{38.5}
$$

(展开验证:两括号相乘为平方差,交叉项恰为 $4(\Delta t)^2 k_p$。)因 $k_p,k_d>0$,第一个方括号恒正,判别式为零只能是*第二个*方括号为零;除以 $\Delta t$ 解出临界阻尼增益,再代回重根 $\lambda=-b/2$:

<a id="eq-lc-bal-lambda"></a>

$$
k_d=2\sqrt{k_p}-\frac{\Delta t}{2}k_p,
  \qquad
  \lambda_1=\lambda_2=1-\tfrac{(\Delta t)^2}{4}k_p-\tfrac{\Delta t}{2}k_d
  \;\xrightarrow{\;\text{代入 }k_d\;}\;1-\Delta t\sqrt{k_p}. \tag{38.6}
$$

稳定还要 $\lambda>0$,即 $k_p<1/(\Delta t)^2$。汇成定理:

<a id="thm-lc-bal-critical-damp"></a>

> [!WARNING]
> **定理 38.1：离散双积分 PD 的临界阻尼整定**
>
> 对 [式 (38.3)](#eq-lc-bal-closed) 的离散闭环 $\mathbf{s}_{k+1}=\mathbf{A}\mathbf{s}_k$(增益 $k_p,k_d>0$、周期 $\Delta t>0$),其两特征值*相等、为实数且落在 $(0,1)$*(无振荡、最速收敛的临界阻尼)当且仅当
>
>
> <a id="eq-lc-bal-kd"></a>
>
> $$
> k_d=2\sqrt{k_p}-\frac{\Delta t}{2}k_p,
>   \qquad
>   0<k_p<\frac{1}{(\Delta t)^2}, \tag{38.7}
> $$
>
>
> 此时重根 $\lambda_1=\lambda_2=1-\Delta t\sqrt{k_p}$。[式 (38.5)](#eq-lc-bal-discr)、[式 (38.6)](#eq-lc-bal-lambda) 即其证明。

令 $\Delta t\to0$,[式 (38.7)](#eq-lc-bal-kd) 退化为 $k_d\to2\sqrt{k_p}$——离散结论多出的 $-\tfrac{\Delta t}{2}k_p$ 正是采样对连续律的一阶修正。

**与关节控制一章的公式对不上时,先看被控对象是什么。**[式 (20.5)](20_关节空间运动控制.md#eq-jc-critical-damp) 那条写的是 $K_D=2\sqrt{K_P J_{\rm eff}}-B_{\rm eff}$,带惯量、带自然阻尼;这里却是 $2\sqrt{k_p}$,两个都对,因为对象不是同一个:关节控制的被控对象是真实关节,输入是*力矩*,惯量 $J_{\rm eff}$ 与自然阻尼 $B_{\rm eff}$ 都在环内;而 [式 (38.2)](#eq-lc-bal-ss-x) 的被控对象是机身*位置*的双积分器,输入直接就是*加速度* $\ddot x_k$——相当于 $J_{\rm eff}=1$、$B_{\rm eff}=0$,代进去 $2\sqrt{K_P J_{\rm eff}}-B_{\rm eff}$ 就正好给出 $2\sqrt{k_p}$。$k_p$ 的量纲也随之不同($\mathrm{s^{-2}}$,不是 $\mathrm{N\cdot m/rad}$),整定时不能把两章的数值互相搬用。三轴合并即机身位置反馈律:

<a id="eq-lc-bal-pos-3axis"></a>

$$
\dot{\mathbf{v}}_s=\ddot{\mathbf{p}}_s=\mathbf{K}_p\,\Delta\mathbf{p}+\mathbf{K}_d\,\Delta\dot{\mathbf{p}},
  \qquad
  \mathbf{K}_p=\mathrm{diag}(k_{px},k_{py},k_{pz}),\;
  \mathbf{K}_d=\mathrm{diag}(k_{dx},k_{dy},k_{dz}), \tag{38.8}
$$

它正是平衡 QP 里 $m(\dot{\mathbf{v}}_s-\mathbf{g})$ 一行所需的期望线加速度。

<a id="fig-lc-bal-convergence"></a>

![图 38.3](assets/fig_lc_bal_convergence.svg)

*图 38.3：离散闭环 [式 (38.3)](#eq-lc-bal-closed) 的两种收敛形态。实线:两特征值为 $(0,1)$ 内实数(临界阻尼,[定理 38.1](#thm-lc-bal-critical-damp)),误差单调指数衰减——四足平衡所求;虚线:复特征值,误差振荡衰减(机身来回晃),虽稳定但对四足不可取。这正是要求"实特征值"而非仅"模长小于 1"的理由。*

<a id="ins-lc-bal-deadbeat"></a>

> [!TIP]
> **洞见 38.4：离散极点配置:$k_p$ 定速度、$k_d$ 由公式算,离散修正项不可丢**
>
> [定理 38.1](#thm-lc-bal-critical-damp) 用起来有三点。其一,**$k_p$ 是收敛速度旋钮**:重根 $\lambda=1-\Delta t\sqrt{k_p}$ 越小收敛越快,先按所需快慢选 $k_p$;$k_d$ 不独立整定,由 [式 (38.7)](#eq-lc-bal-kd) 算出。其二,**稳定上界 $k_p<1/(\Delta t)^2$ 几乎从不触发**:$500\,\mathrm{Hz}$ 下它是 $k_p<2.5\times10^5$,远超常用值;真正的上限来自力矩饱和与高频振荡,不是这条数学界。其三,**离散修正项 $-\tfrac{\Delta t}{2}k_p$ 不可丢**:照搬连续域 $k_d=2\sqrt{k_p}$ 会让判别式 [式 (38.5)](#eq-lc-bal-discr) 不再为零,而且偏的方向是*过阻尼*:连续公式给的 $k_d$ 比 [式 (38.7)](#eq-lc-bal-kd) 大出 $\tfrac{\Delta t}{2}k_p$,判别式取*正*值,重根裂成两个不等的实根,收敛比临界整定慢——不是振荡。以 $\Delta t=2\,\mathrm{ms}$、$k_p=100$ 为例:临界 $k_d=2\sqrt{100}-\tfrac{0.002}{2}\times100=19.90$,重根 $\lambda=1-0.002\times10=0.9800$;照搬的 $k_d=20$ 使 $b^2-4c=1.60\times10^{-5}>0$,两实根为 $0.9819$ 与 $0.9779$,较慢的那支($0.9819>0.9800$)把收敛拖了下来。反过来,要真出振荡得让 $k_d$ *小于*临界值:由 [式 (38.5)](#eq-lc-bal-discr),$k_d<2\sqrt{k_p}-\tfrac{\Delta t}{2}k_p$ 时第二个方括号转负、判别式为负、两根成共轭复数。所以"套连续公式"与"配出复极点"是相反方向的两种误整定,不可混为一谈。这是"离散控制器不能直接套连续公式"的一个具体例证。

**姿态:$\mathrm{SO}(3)$ 上的几何 PD。** 位置能三轴解耦,姿态不能:欧拉角三轴的转轴随姿态变、彼此不正交,机身姿态 $\mathbf{R}_{sb}\in\mathrm{SO}(3)$ 必须整体处理。所求是"从当前姿态 $\mathbf{R}_{sb}$ 转到目标 $\mathbf{R}_d$"的那个旋转 $\mathbf{R}_e$,即 $\mathbf{R}_e\mathbf{R}_{sb}=\mathbf{R}_d$;$\mathbf{R}_{sb}$ 可逆,故 $\mathbf{R}_e$ 存在唯一。解出它、取对数映射得轴角(指数坐标,承《数学基础》卷李群与李代数):

<a id="eq-lc-bal-att-error"></a>

$$
\mathbf{R}_e=\mathbf{R}_d\mathbf{R}_{sb}^{\top},
  \qquad
  \theta\,\hat{\boldsymbol{\omega}}=\log(\mathbf{R}_e)^{\vee}\in\mathbb{R}^3
  \quad(\hat{\boldsymbol{\omega}}\ \text{单位转轴},\ \theta\ \text{转角}). \tag{38.9}
$$

$\log(\cdot)^\vee$ 把 $\mathbf{R}_e$ 映成"绕单位轴 $\hat{\boldsymbol{\omega}}$ 转 $\theta$ 角一步到位"的转轴乘转角向量;因 $\mathbf{R}_e$ *左乘*当前姿态得目标,这根轴活在*世界系*,与本章的世界系角速度 $\boldsymbol{\omega}_s$ 自洽。让反馈角加速度沿误差轴、再叠一层角速度阻尼:

<a id="eq-lc-bal-att-pd"></a>

$$
\boxed{\;\dot{\boldsymbol{\omega}}_s=k_p^{R}\,\theta\hat{\boldsymbol{\omega}}+\mathbf{K}_d^{R}(\boldsymbol{\omega}_d-\boldsymbol{\omega}_s)\;},
  \qquad
  k_p^{R}\ \text{标量},\ \ \mathbf{K}_d^{R}=\mathrm{diag}(\cdot). \tag{38.10}
$$

P 项系数取标量即可——误差 $\theta\hat{\boldsymbol{\omega}}$ 已经是方向正确的三维向量,无须逐轴加权。只要机身产生该 $\dot{\boldsymbol{\omega}}_s$,且误差转角始终留在 $\theta<\pi$ 的范围内,姿态就收敛——$\theta$ 逼近 $\pi$ 时 $\log$ 不连续、转轴不唯一,这条结论要另作处理([洞见 38.5](#ins-lc-bal-geometric-pd));它正是平衡 QP 里 $\mathbf{I}_G\dot{\boldsymbol{\omega}}_{b,d}$ 一行所需的期望角加速度。至此参考层闭合:位置给 $\dot{\mathbf{v}}_s$、姿态给 $\dot{\boldsymbol{\omega}}_s$,二者皆经足底力实现——回到力分配。

<a id="ins-lc-bal-geometric-pd"></a>

> [!TIP]
> **洞见 38.5：几何 PD 与"欧拉角误差经映射变基":同一姿态误差的两种合法写法**
>
> [式 (38.9)](#eq-lc-bal-att-error) 的指数坐标误差,与 [第 38.4 节](#sec-leg-wbc) 机身转动任务所用的"欧拉角误差经 [式 (38.18)](#eq-lc-eulerrate-to-omega) 的映射变到角速度基"是同一件事的两种合法表述:轴角(指数坐标)直接活在 $\mathrm{SO}(3)$ 上,在转角小于 $\pi$ 的范围内无奇异,大姿态也成立——但"无奇异"要限定在这个范围内说:转角恰为 $\pi$ 时转轴不再唯一,$+\pi\hat{\boldsymbol{\omega}}$ 与 $-\pi\hat{\boldsymbol{\omega}}$ 代表同一个旋转,$\log$ 在这里不连续,须另作处理。欧拉角加变基实现简单,但俯仰 $\theta\to\pm90^\circ$ 处映射奇异(万向锁)。两者都是三参数局部坐标,奇异都躲不掉、只能挪走:$\mathrm{SO}(3)$ 无法被单独一张三维坐标卡全局无奇异地覆盖,欧拉角换一组旋转顺序、指数坐标换取对数的参考姿态,都只是把奇异挪到别处。差别在于奇异落在哪里:指数坐标的奇异离参考姿态最远(转角 $\pi$),误差控制里很少遇到;欧拉角的万向锁落在俯仰 $\pm90^\circ$,大机动时可能碰上。小角度下两者数值接近。还有一处与全书主线的接口要点破:[式 (38.9)](#eq-lc-bal-att-error) 取 $\mathbf{R}_e=\mathbf{R}_d\mathbf{R}_{sb}^\top$ 是*左(世界系)*误差,与本章世界系角速度、世界系 MPC 状态一致;本书右扰动主线(如 [第 23 章](23_阻抗与导纳控制.md) 的 $\log(\mathbf{R}_d^\top\mathbf{R})$)对应*机体系*误差。选左还是右,取决于把 $\boldsymbol{\omega}$ 放哪个系——四足平衡控制器把状态放世界系,故用左误差。

<a id="subsec-leg-precursor-bridge"></a>
### 收口:瞬时 QP 是凸 MPC 的 $N_p=1$ 特例
回头看这台瞬时平衡控制器缺什么。它只考虑*当下*:代价是单个时刻的跟踪与正则,约束是单个时刻的摩擦锥与零力。而 [洞见 38.1](#ins-leg-why-mpc) 已经说明,四足真正的难处在*未来*——飞行相之前要蓄力、欠驱窗口之前要备姿态,这些"为未来的目标状态做准备"的事,只看当下的优化做不到 [于宪元, 2021]。把瞬时力分配沿预测时域堆叠、加上单刚体的状态转移,就得到下一节的凸 MPC;反过来,**瞬时平衡 QP 恰是凸 MPC 在 $N_p=1$ 时的退化**——它的代价是 MPC 单个时间步的代价,它的约束是 MPC 单步的约束,它缺的只是"预测时域"这一维。前身与现代之间不是换代,是包含。

<a id="sec-leg-srbmpc"></a>
## 单刚体凸 MPC 的足式具体化
本节回答一个具体问题:**给定降阶一章的单刚体模型与部四的通用 MPC 框架,四足的凸 MPC 到底怎么一步步装配出来?**主角是 MIT Cheetah 3 的凸 MPC [Di Carlo et al., 2018]——它把答案定型为四步:把单刚体动力学凸化(三处线性近似)、写成 $13$ 维线性时变状态空间、沿时域堆叠成凸 QP、用选择矩阵把步态相位接进来。下面结合原始文献与工程化整理 [Di Carlo et al., 2018; 于宪元, 2021]逐式展开。

<a id="subsec-leg-srbd-recall"></a>
### 起点:SRBD 三方程(回引,不重推)
降阶一章已把单刚体模型(SRBD)讲透:整机视为一个位于质心 $\mathbf{r}_G$、总质量 $m$、惯量 $\mathbf{I}_G$ 的刚体,忽略腿的质量与惯性,是全阶质心动量在恒惯量假设下的特例([第 36 章](36_腿足降阶模型谱系-LIPM·ZMP·DCM·SLIP·SRBD与选型.md),[式 (36.6.1)](36_腿足降阶模型谱系-LIPM·ZMP·DCM·SLIP·SRBD与选型.md#der-leg-srbd))。其动力学是三条方程——平动(牛顿,精确)、转动(角动量定理)、姿态运动学(承《数学基础》卷李群微分),就地重述 [于宪元, 2021; Di Carlo et al., 2018]:

<a id="eq-lc-newton"></a>
<a id="eq-lc-euler"></a>
<a id="eq-lc-Rkin"></a>

$$
\begin{align*}
m\,\ddot{\mathbf{r}}_G &= \sum_{i=1}^{n_c}\mathbf{f}_i+m\mathbf{g}, \tag{38.11} \\
\frac{\mathrm{d}}{\mathrm{d}t}\big(\mathbf{I}_G\boldsymbol{\omega}\big)
  = \mathbf{I}_G\dot{\boldsymbol{\omega}}+\boldsymbol{\omega}\times(\mathbf{I}_G\boldsymbol{\omega})
  &= \sum_{i=1}^{n_c}\mathbf{r}_i\times\mathbf{f}_i,
  \qquad \mathbf{r}_i=\mathbf{p}_i-\mathbf{r}_G, \tag{38.12} \\
\dot{\mathbf{R}}&=\boldsymbol{\omega}^\wedge\mathbf{R}
  \qquad(\text{世界系空间角速度形式}). \tag{38.13}
\end{align*}
$$

重力过质心、对质心力臂为零,故转动方程右端只剩各足端力的力矩。[式 (38.11)](#eq-lc-newton)、[式 (38.12)](#eq-lc-euler)、[式 (38.13)](#eq-lc-Rkin) 已是完整的单刚体动力学,但它*不是*线性的,非线性的来源有三处:欧拉方程含陀螺项 $\boldsymbol{\omega}\times(\mathbf{I}_G\boldsymbol{\omega})$($\boldsymbol{\omega}$ 的二次项);姿态在 $\mathrm{SO}(3)$ 上演化;世界系惯量随姿态变。要把它交给一个每周期滚动求解的凸 QP,须做**三处线性化**——逐处推,每处显式给适用条件。

<a id="subsec-leg-drop-gyro"></a>
### 凸化近似一:忽略陀螺项,得线性欧拉方程
**先看世界系惯量。** 惯量在*本体系*下是常值(随体),但 MPC 的转动方程写在世界系,需要世界系下的惯量取值。推导只要两行:角动量作为几何向量在两系下是同一个,$\mathbf{I}_s\boldsymbol{\omega}_s=\mathbf{R}\,(\mathbf{I}_b\boldsymbol{\omega}_b)$;代入 $\boldsymbol{\omega}_b=\mathbf{R}^\top\boldsymbol{\omega}_s$,得 $\mathbf{I}_s\boldsymbol{\omega}_s=\mathbf{R}\mathbf{I}_b\mathbf{R}^\top\boldsymbol{\omega}_s$ 对一切 $\boldsymbol{\omega}_s$ 成立,故 [Di Carlo et al., 2018; 卞泽坤等, 2023]

<a id="eq-lc-inertia-transform"></a>

$$
\mathbf{I}_s=\mathbf{R}\,\mathbf{I}_b\,\mathbf{R}^\top,
  \qquad \mathbf{I}_b:={}^{\mathcal{B}}\mathbf{I}_G\ (\text{常值}),\ \mathbf{R}:={}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}. \tag{38.14}
$$

本体系惯量常值、世界系惯量随姿态变——这是后面离散化时每步要按当前偏航重算 $\mathbf{I}_s^k$ 的原因。

<a id="exam-lc-inertia"></a>

> [!TIP]
> **例 38.1：本体系惯量的工程取值**
>
> 三维建模软件里把装配体各零件密度设好,可直接导出本体系惯量,通常近似对角。工程上单刚体本就是简化模型,不需要高精度惯量:可把机器人等效为匀质长方体(边长 $l,w,h$),$\mathbf{I}_b=\tfrac{1}{12}\mathrm{diag}\big(m(w^2{+}h^2),\,m(l^2{+}h^2),\,m(l^2{+}w^2)\big)$;或由软件导出后把非对角元强制置零。例如小型四足(宇树 A1 量级)常见的一组取值是 $\mathbf{I}_b=\mathrm{diag}(0.1320,\,0.3475,\,0.3775)\,\mathrm{kg\cdot m^2}$ [卞泽坤等, 2023]。这组数请当作*量级示例*读,不是可直接搬用的标定值:换一台机器、甚至同一台机器换一块电池位置,都要重算。
>
> 不过它有一处可以当场自查的性质。对上面那个匀质长方体,把三个惯量两两相加再减去第三个: $I_{xx}+I_{yy}-I_{zz}=\tfrac{m}{6}h^2$、$I_{yy}+I_{zz}-I_{xx}=\tfrac{m}{6}l^2$、$I_{zz}+I_{xx}-I_{yy}=\tfrac{m}{6}w^2$——三个结果都必须为正,这是任何真实刚体的惯量都要满足的条件(不只对长方体成立)。代入上面这组数:$0.1320+0.3475-0.3775=0.1020$、$0.3475+0.3775-0.1320=0.5930$、$0.3775+0.1320-0.3475=0.1620$,三个都为正,而且比值 $l^2:w^2:h^2=0.5930:0.1620:0.1020$ 对应边长比约 $1:0.52:0.41$,是一台四足机身该有的长宽高比例。这个检查不能证明数字的出处,但能在你自己填惯量时立刻挡住手误——三个数里有一个抄错,和式往往就变负了。

**对惯量变换求导,陀螺项就出来了。** 把 [式 (38.13)](#eq-lc-Rkin) 与 $\mathbf{I}_b$ 常值代入 [式 (38.14)](#eq-lc-inertia-transform) 求导(乘积法则,末步用反对称性 $(\boldsymbol{\omega}^\wedge)^\top=-\boldsymbol{\omega}^\wedge$):

<a id="eq-lc-inertia-dot"></a>

$$
\begin{aligned}
  \dot{\mathbf{I}}_s
  &=\dot{\mathbf{R}}\mathbf{I}_b\mathbf{R}^\top+\mathbf{R}\mathbf{I}_b\dot{\mathbf{R}}^\top
  =(\boldsymbol{\omega}^\wedge\mathbf{R})\mathbf{I}_b\mathbf{R}^\top+\mathbf{R}\mathbf{I}_b(\boldsymbol{\omega}^\wedge\mathbf{R})^\top\\
  &=\boldsymbol{\omega}^\wedge\mathbf{I}_s+\mathbf{I}_s(\boldsymbol{\omega}^\wedge)^\top
  =\boldsymbol{\omega}^\wedge\mathbf{I}_s-\mathbf{I}_s\boldsymbol{\omega}^\wedge.
\end{aligned} \tag{38.15}
$$

于是世界系角动量的变化率为

<a id="eq-lc-angmom-dot"></a>

$$
\begin{aligned}
  \frac{\mathrm{d}}{\mathrm{d}t}(\mathbf{I}_s\boldsymbol{\omega})
  &=\mathbf{I}_s\dot{\boldsymbol{\omega}}+\dot{\mathbf{I}}_s\boldsymbol{\omega}
  =\mathbf{I}_s\dot{\boldsymbol{\omega}}+(\boldsymbol{\omega}^\wedge\mathbf{I}_s-\mathbf{I}_s\boldsymbol{\omega}^\wedge)\boldsymbol{\omega}\\
  &=\mathbf{I}_s\dot{\boldsymbol{\omega}}+\boldsymbol{\omega}^\wedge\mathbf{I}_s\boldsymbol{\omega}
  \;\approx\;\mathbf{I}_s\dot{\boldsymbol{\omega}},
\end{aligned} \tag{38.16}
$$

其中 $\mathbf{I}_s\boldsymbol{\omega}^\wedge\boldsymbol{\omega}=\mathbf{I}_s(\boldsymbol{\omega}\times\boldsymbol{\omega})=\mathbf{0}$;末步即**忽略陀螺项** $\boldsymbol{\omega}^\wedge\mathbf{I}_s\boldsymbol{\omega}$(它就是 [式 (38.12)](#eq-lc-euler) 里的 $\boldsymbol{\omega}\times(\mathbf{I}_s\boldsymbol{\omega})$)。代回 [式 (38.12)](#eq-lc-euler) 得**线性化欧拉方程** [Di Carlo et al., 2018; 于宪元, 2021]:

<a id="eq-lc-euler-linear"></a>

$$
\mathbf{I}_s\dot{\boldsymbol{\omega}}\approx\sum_{i=1}^{n_c}\mathbf{r}_i\times\mathbf{f}_i
  \quad\Longleftrightarrow\quad
  \dot{\boldsymbol{\omega}}\approx\mathbf{I}_s^{-1}\sum_{i=1}^{n_c}\mathbf{r}_i^{\wedge}\mathbf{f}_i. \tag{38.17}
$$

它对 $\mathbf{f}_i$ *线性*——转动方程凸化的关键一步。

<a id="ins-lc-drop-gyro"></a>

> [!TIP]
> **洞见 38.6：忽略陀螺项:为凸 QP 主动牺牲陀螺耦合**
>
> 完整欧拉方程是非线性耦合微分方程,难以滚动在线求解。丢弃陀螺项有四重理由 [于宪元, 2021]:其一,**线性化加解耦**——转动方程立刻对 $\mathbf{f}_i$ 线性;其二,**降低求解难度**——线性使每步 MPC 退化为 QP,可实时;其三,**小角速度条件**——陀螺项是 $\boldsymbol{\omega}$ 的二次项,机身角速度小时是高阶小量,四足正常运动确实如此;其四,**反馈兜底**——即便单步预测有模型误差,滚动重解加反馈可逐步校正。Cheetah 3 的原文说得直白:这一项丢掉的是刚体的进动与章动效应,对小角速度机身贡献甚微 [Di Carlo et al., 2018]。概括:为追求凸 QP 主动牺牲陀螺耦合,再用"小角速度加反馈"把代价压住。代价是大角速度、强自旋(剧烈翻滚)时模型失真——这是 [第 38.7 节](#sec-leg-frontier) 里旋转矩阵 MPC [Ding et al., 2021] 要修的边界。另一处别误会:忽略的只是陀螺项,*没有*丢惯量本身——[式 (38.17)](#eq-lc-euler-linear) 里 $\mathbf{I}_s$ 仍在、仍随偏航变([式 (38.14)](#eq-lc-inertia-transform));"各轴惯量不同、随姿态旋转"被保留,被丢的只是自旋引起的进动那一项。

<a id="subsec-leg-euler-map"></a>
### 凸化近似二:角速度到欧拉角率的小角映射
姿态运动学 [式 (38.13)](#eq-lc-Rkin) 在 $\mathrm{SO}(3)$ 上,但 MPC 状态要用最小参数——ZYX 欧拉角 $\boldsymbol{\Theta}=[\phi,\theta,\psi]^\top$(roll/pitch/yaw),故需欧拉角率与角速度的映射。取 ${}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}=\mathbf{R}_z(\psi)\mathbf{R}_y(\theta)\mathbf{R}_x(\phi)$(承《数学基础》卷),三次旋转的角速度沿各自瞬时轴叠加,合并得*欧拉角率 $\to$ 角速度* [Di Carlo et al., 2018; 于宪元, 2021]:

<a id="eq-lc-eulerrate-to-omega"></a>

$$
\boldsymbol{\omega}
  =\begin{bmatrix} c_\theta c_\psi & -s_\psi & 0 \\ c_\theta s_\psi & c_\psi & 0 \\ -s_\theta & 0 & 1 \end{bmatrix}\dot{\boldsymbol{\Theta}},
  \qquad c_\bullet=\cos\bullet,\ s_\bullet=\sin\bullet. \tag{38.18}
$$

只要机器人不指向竖直($c_\theta\neq0$),该矩阵可逆,逆映射给出*角速度 $\to$ 欧拉角率* [Di Carlo et al., 2018]:

<a id="eq-lc-omega-to-eulerrate"></a>

$$
\dot{\boldsymbol{\Theta}}
  =\begin{bmatrix} c_\psi/c_\theta & s_\psi/c_\theta & 0 \\ -s_\psi & c_\psi & 0 \\ c_\psi \tan\theta & s_\psi \tan\theta & 1 \end{bmatrix}\boldsymbol{\omega}. \tag{38.19}
$$

(可自行验证两矩阵相乘为单位阵。)当横滚与俯仰都小($c_\theta\to1,\ s_\theta\to0$)时,[式 (38.19)](#eq-lc-omega-to-eulerrate) 近似为只依赖偏航的旋转 [Di Carlo et al., 2018; 于宪元, 2021]:

<a id="eq-lc-euler-map-small"></a>

$$
\dot{\boldsymbol{\Theta}}
  \approx\begin{bmatrix} c_\psi & s_\psi & 0 \\ -s_\psi & c_\psi & 0 \\ 0 & 0 & 1 \end{bmatrix}\boldsymbol{\omega}
  =\mathbf{R}_z^\top(\psi)\,\boldsymbol{\omega}. \tag{38.20}
$$

<a id="ins-lc-euler-small"></a>

> [!TIP]
> **洞见 38.7：第二处近似:姿态运动学线性化为仅含偏航**
>
> [式 (38.20)](#eq-lc-euler-map-small) 把"欧拉角率—角速度"这个本依赖三个角、含 $\sec\theta$ 的非线性映射,近似成仅含偏航的旋转 $\mathbf{R}_z^\top(\psi)$。意义有二:让姿态运动学对状态 $\boldsymbol{\omega}$ *线性*;让系统矩阵只依赖当前偏航——每个 MPC 时刻按 $\psi$ 装配一次系数,得到线性*时变*(LTV)模型。适用条件与 [洞见 38.6](#ins-lc-drop-gyro) 同源:小横滚、小俯仰,四足平稳行走时机身近似水平,条件成立。两条边界要记住:其一,$\theta\to\pm90^\circ$ 时 [式 (38.19)](#eq-lc-omega-to-eulerrate) 的 $\sec\theta$ 发散——欧拉角的万向锁(承《数学基础》卷),近乎竖直的攀爬、空翻会踩到,那时欧拉角参数化本身失效,须换旋转矩阵直接演化的 MPC([第 38.7 节](#sec-leg-frontier)) [Ding et al., 2021];其二,Cheetah 3 原文专门提醒:*旋转序*是精心挑的——ZYX 序把偏航放最外层,才使得小横滚俯仰下的近似对"平走带转向"的常规姿态准确;换一个旋转序,同样的小角近似在正常姿态下就会失真 [Di Carlo et al., 2018]。

<a id="subsec-found-leg-friction"></a>
### 凸化近似三:摩擦锥线性化与足端力约束
足端力 $\mathbf{f}_i$ 作决策变量,须受物理约束,否则解出的力落不到真实地面与电机上。约束有三类 [于宪元, 2021]。

**其一,摆动腿零力。**摆动腿在空中、不与地面接触,足底反力为零;摆动腿自身运动对机身的作用也一并忽略(腿轻假设):

<a id="eq-lc-swing-zero"></a>

$$
\mathbf{f}_i=\mathbf{0}_{3\times1},\qquad \forall i:\ s_i=0, \tag{38.21}
$$

$s_i\in\{0,1\}$ 为第 $i$ 腿的接触布尔量($1$ 支撑、$0$ 摆动),由步态调度器给出。

**其二,法向幅值。**支撑腿法向力必须非负(地面只能推不能拉),上方也要封一个 $f_{\max}$:

<a id="eq-lc-normal-bound"></a>

$$
0\le f_i^{z}\le f_{\max}. \tag{38.22}
$$

(Cheetah 3 原文对下界取一个正的 $f_{\min}$——强迫支撑腿保持最小压力,防止支撑相内足底松脱 [Di Carlo et al., 2018];取零是最宽松的版本。)

$f_{\max}$ 的身份要说清,它常被读成"电机能力换算出来的法向力上限",其实是一个*保守代理*。真正的执行器约束是逐关节的力矩上下界,它经 $\boldsymbol{\tau}_i=-\mathbf{J}_i^\top\mathbf{f}_i$ 传到足端力上(负号的来历见 [第 36 章](36_腿足降阶模型谱系-LIPM·ZMP·DCM·SLIP·SRBD与选型.md) 的 [式 (36.8)](36_腿足降阶模型谱系-LIPM·ZMP·DCM·SLIP·SRBD与选型.md#pf-leg-vmc-sign)):$\mathbf{J}_i$ 随位形变化,同一个 $f_i^z$ 在腿伸直时和在腿蜷缩时要的关节力矩差好几倍;而且约束的是三个分量的*组合*——切向力也吃同一份关节力矩预算,不是只有法向分量在消耗它。所以把它写成一个与位形无关的常数上界,是拿一个盒子去套一个随位形旋转、拉伸的多面体:$f_{\max}$ 取得足够小才安全,取得大就可能给出关节根本发不出的力。工程上的做法是取一个偏小的常数进 QP(保住凸性与固定行数),再在 WBC 那一层用真实的 $\boldsymbol{\tau}=-\mathbf{J}^\top\mathbf{f}$ 与逐关节限位做一次实检([第 38.4 节](#sec-leg-wbc));要在 MPC 里就精确表达,得让上界随位形逐拍重算,代价是每拍重装约束矩阵。

**其三,摩擦锥线性化。**足底不打滑要求水平分量不超过竖直分量乘摩擦系数 $\mu$,即摩擦锥([第 16 章](16_接触与碰撞动力学.md),[式 (16.4)](16_接触与碰撞动力学.md#eq-contact-friction-cone))$\sqrt{(f_i^x)^2+(f_i^y)^2}\le\mu f_i^z$。它是二阶锥,QP 无法直接吃,须线性化为*金字塔*(下面取的是外切形,内接形要把 $\mu$ 换成 $\mu/\sqrt{2}$,即 [式 (16.5)](16_接触与碰撞动力学.md#eq-contact-cone-linear) 的内接棱锥;两者的取舍见 [洞见 38.8](#ins-lc-pyramid)):对 $x,y$ 分别限幅 $|f_i^x|\le\mu f_i^z$、$|f_i^y|\le\mu f_i^z$,与法向幅值合并成一个矩阵(四腿同形) [Di Carlo et al., 2018; 于宪元, 2021]:

<a id="eq-lc-friction-matrix"></a>

$$
\underbrace{\begin{bmatrix} 0\\0\\0\\0\\0 \end{bmatrix}}_{\underline{\mathbf{c}}_i}
  \le
  \underbrace{\begin{bmatrix} -1&0&\mu\\ 0&-1&\mu\\ 1&0&\mu\\ 0&1&\mu\\ 0&0&1 \end{bmatrix}}_{\mathbf{C}_i}
  \begin{bmatrix} f_i^{x}\\ f_i^{y}\\ f_i^{z} \end{bmatrix}
  \le
  \underbrace{\begin{bmatrix} +\infty\\+\infty\\+\infty\\+\infty\\ f_{\max} \end{bmatrix}}_{\overline{\mathbf{c}}_i},
  \qquad\text{紧凑:}\ \underline{\mathbf{c}}_i\le\mathbf{C}_i\,\mathbf{f}_i\le\overline{\mathbf{c}}_i. \tag{38.23}
$$

前四行成对给出 $\mu f_i^z\pm f_i^x\ge0$、$\mu f_i^z\pm f_i^y\ge0$(金字塔四面),第五行编码法向的上下界。

<a id="ins-lc-pyramid"></a>

> [!TIP]
> **洞见 38.8：金字塔在锥的哪一侧:外切省事,内接才严格不滑**
>
> 这四面金字塔与圆锥的几何关系值得看仔细。沿 $x$ 或 $y$ 轴方向,$|f^x|\le\mu f^z$ 恰好贴着圆锥;但在*对角*方向($|f^x|=|f^y|$ 同时取到上限),合水平力达 $\sqrt{2}\,\mu f^z$,越出了圆锥——按 [式 (38.23)](#eq-lc-friction-matrix) 原样取 $\mu$,得到的是**外切**金字塔:它包含整个圆锥,QP 的解可能落在"金字塔可行、圆锥不可行"的角上,有打滑风险。要让线性化后的任何可行解都*不越出*摩擦锥,应取**内接**金字塔——把矩阵里的 $\mu$ 换成 $\mu/\sqrt{2}$:此时对角方向的合水平力为 $\sqrt{2}\cdot(\mu/\sqrt{2})f^z=\mu f^z$,四个角点恰落在锥*面*上、其余处处在锥内。措辞要准:角点是*满足*摩擦锥,不是严格满足——它落在边界上,摩擦已被用尽,余量为零。真要留余量得再压一档 $\mu$(工程上本来就该按最差地面取保守的 $\mu$),内接只保证"不出锥",不保证"离锥面还有多远"。工程上两种都有人用:Cheetah 3 按 [式 (38.23)](#eq-lc-friction-matrix) 的形状直接取 $\mu$ [Di Carlo et al., 2018],靠把 $\mu$ 本身设得保守来兜底;要"解出即不滑"的保证,就取内接系数。更多面的逼近(八面、十六面)在锥与金字塔之间折中,见 [第 16 章](16_接触与碰撞动力学.md)。

<a id="subsec-leg-state-space"></a>
### 13 维状态空间与重力增广
三处近似就绪,把姿态运动学 [式 (38.20)](#eq-lc-euler-map-small)、线性欧拉 [式 (38.17)](#eq-lc-euler-linear)、牛顿 [式 (38.11)](#eq-lc-newton) 合并成一个矩阵方程。取状态 $[\boldsymbol{\Theta};\mathbf{p};\boldsymbol{\omega};\dot{\mathbf{p}}]$、控制 $\mathbf{u}=[\mathbf{f}_1;\dots;\mathbf{f}_4]$,得 $12$ 维系统 $\dot{\mathbf{x}}=\mathbf{A}_c\mathbf{x}+\mathbf{B}_c\mathbf{u}+[\mathbf{0};\mathbf{0};\mathbf{0};{}^{\mathcal{W}}\mathbf{g}]$——末尾挂着一个重力常数项,不是标准线性形。办法是**重力增广**:把重力竖直分量 $g$ 当作第 $13$ 个状态(其导数恒零),把常数项吸收进 $\mathbf{A}_c$ [Di Carlo et al., 2018; 于宪元, 2021]:

<a id="eq-lc-cont-13state"></a>

$$
\frac{\mathrm{d}}{\mathrm{d}t}
\underbrace{\begin{bmatrix} \boldsymbol{\Theta}\\ \mathbf{p}\\ \boldsymbol{\omega}\\ \dot{\mathbf{p}}\\ g \end{bmatrix}}_{\mathbf{x}}
=
\underbrace{\begin{bmatrix}
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{R}_z^\top(\psi) & \mathbf{0}_3 & \mathbf{0} \\
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{I}_3 & \mathbf{0} \\
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0} \\
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & [0,0,1]^\top \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & 0
\end{bmatrix}}_{\mathbf{A}_c(\psi)}
\mathbf{x}
+
\underbrace{\begin{bmatrix}
\mathbf{0}_3 & \cdots & \mathbf{0}_3 \\
\mathbf{0}_3 & \cdots & \mathbf{0}_3 \\
\mathbf{I}_s^{-1}\mathbf{r}_1^{\wedge} & \cdots & \mathbf{I}_s^{-1}\mathbf{r}_4^{\wedge} \\
\tfrac{1}{m}\mathbf{I}_3 & \cdots & \tfrac{1}{m}\mathbf{I}_3 \\
\mathbf{0} & \cdots & \mathbf{0}
\end{bmatrix}}_{\mathbf{B}_c(\mathbf{r}_i,\psi)}
\mathbf{u}. \tag{38.24}
$$

逐块对照来源:第一行块 $\mathbf{R}_z^\top(\psi)$ 即小角姿态运动学;第二行块 $\mathbf{I}_3$ 是"速度积分得位置";第三行块的输入 $\mathbf{I}_s^{-1}\mathbf{r}_i^{\wedge}$ 来自线性欧拉;第四行块 $\tfrac1m\mathbf{I}_3$ 来自牛顿;重力状态 $g=-9.8\,\mathrm{m/s^2}$ 经 $[0,0,1]^\top$ 列只注入竖直加速度,末行全零表 $\dot g=0$。紧凑记 $\dot{\mathbf{x}}=\mathbf{A}_c(\psi)\mathbf{x}+\mathbf{B}_c(\mathbf{r}_i,\psi)\mathbf{u}$——系统矩阵只依赖偏航与落足点。

<a id="ins-lc-gravity-aug"></a>

> [!TIP]
> **洞见 38.9：重力增广:用一个常状态换回标准线性形**
>
> 标准线性系统 $\dot{\mathbf{x}}=\mathbf{A}\mathbf{x}+\mathbf{B}\mathbf{u}$ 没有常数偏置,重力恰是这样一个常项。把 $g$ 当成一个导数恒零的状态,仿射项就被吸收进了 $\mathbf{A}_c$——代价只是状态从 $12$ 升到 $13$ 维,收益是整套标准 MPC/QP 机器直接可用。这与 [第 28 章](28_机器人模型预测控制.md) 里"仿射系统化标准线性形"的一般手法一脉相承,在四足这里有了具体载体。

**离散化。** 计算机按周期 $\Delta T$ 处理,单周期内近似认为系统矩阵不变。工程上最常用前向欧拉 [于宪元, 2021]:

<a id="eq-lc-disc-AB"></a>

$$
\mathbf{x}(k{+}1)=\mathbf{A}_k\mathbf{x}(k)+\mathbf{B}_k\mathbf{u}(k),\qquad
  \mathbf{A}_k=\mathbf{I}+\Delta T\,\mathbf{A}_c(\psi_d^k),\quad
  \mathbf{B}_k=\Delta T\,\mathbf{B}_c(\mathbf{r}_i^k,\psi_d^k), \tag{38.25}
$$

$\mathbf{A}_k\in\mathbb{R}^{13\times13}$、$\mathbf{B}_k\in\mathbb{R}^{13\times12}$。(Cheetah 3 原文用的是精确一步:对扩展系统 $[\mathbf{x};\mathbf{u}]$ 求状态转移矩阵的零阶保持离散化,并用参考轨迹上的*平均*偏航装配单个 $\hat{\mathbf{A}}_c$、逐步装配 $\hat{\mathbf{B}}_c[n]$ [Di Carlo et al., 2018];前向欧拉是它的一阶近似,周期短时两者差异很小。)其中 $\psi_d^k$ 是规划器给的第 $k$ 步期望偏航;$\mathbf{I}_s^k$ 用 ${}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}^k\approx\mathbf{R}_z(\psi_d^k)$ 代入 [式 (38.14)](#eq-lc-inertia-transform) 算得(忽略横滚俯仰,与近似二同源)。

**力臂从哪来:落足点与质心偏置。** $\mathbf{B}_k$ 需要第 $k$ 步各腿力臂 $\mathbf{r}_i^{k}$:支撑腿取当前足底坐标,摆动腿取落脚规划给出的未来落点([第 37 章](37_步态生成与落脚点规划.md))。两处工程细节要点破 [卞泽坤等, 2023]:其一,力臂必须从*质心*起(转动方程绕质心取矩),而真实质心未必在机身几何中心——电池、电路板会带来偏置;用机体系里"足端相对机身中心"减去"质心相对机身中心"、再旋到世界系,即 $\mathbf{r}_i={}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}({}^{\mathcal{B}}\mathbf{p}_i-{}^{\mathcal{B}}\mathbf{p}_{G})$。偏置不补,转动方程带系统性力矩误差,机器人会持续"低头"或"抬头"。其二,这两个机体系向量都是求解前的已知量(足端由正运动学、质心偏置由质量属性),$\mathbf{r}_i$ 不给优化添非线性。

<a id="ins-lc-Ak-known"></a>

> [!TIP]
> **洞见 38.10：$\mathbf{A}_k,\mathbf{B}_k$ 是已知量 $\Rightarrow$ 预测对 $\mathbf{u}$ 线性 $\Rightarrow$ 可化 QP**
>
> 一个看似平凡却关键的观察 [于宪元, 2021]:$\mathbf{A}_k,\mathbf{B}_k$ 只依赖期望偏航、落足点与当前状态——全是 MPC 求解*之前*就已知的量(偏航来自规划器、落点来自步态调度、状态来自估计器)。把 LTV 的"时变"都归入已知系数后,整个预测序列对控制量 $\mathbf{u}$ *线性*,唯一的优化变量就是力序列。这正是下面能把 MPC 写成关于 $\mathbf{u}$ 的凸 QP 的前提,也是 [第 28 章](28_机器人模型预测控制.md) "预测对输入线性即可化 QP"的一般结论在四足上的兑现。Cheetah 3 还补了一层保险:即便机器人被扰动、偏离参考使 $\hat{\mathbf{B}}[n]$ 失准,*首步*的 $\hat{\mathbf{B}}$ 总是按当前估计出的状态重新装配,不受参考轨迹失准的影响(它仍会继承状态估计本身的误差,以及冻结力臂那一步的线性化误差),且下一次重规划(至多几十毫秒后)会按被扰状态重算整条参考 [Di Carlo et al., 2018]。

<a id="pit-lc-horizon-bound"></a>

> [!CAUTION]
> **陷阱 38.3.5：陷阱:沿用"常落足点"时,时域不能超过半个迈步周期**
>
> [式 (38.25)](#eq-lc-disc-AB) 隐含一个假设:预测时域内,每条支撑腿的足底坐标不变。在这个假设下时域长度**不能超过半个迈步周期** [于宪元, 2021]——否则同一条腿会在时域内经历"支撑—摆动—再支撑",第二次支撑若沿用第一次的足底坐标,预测误差会显著增大。这是"常落足点"近似换 LTV 简洁性的代价(取 $\Delta T=0.01\,\mathrm{s}$、迈步周期 $0.3\,\mathrm{s}$,则 $N_p\lesssim15$)。
>
> **这个上界属于近似,不属于方法**,说清这一点才不会与后文打架:只要把未来落点的变化*逐步*编进 $\mathbf{B}_k$ 序列——即第 $k$ 步用第 $k$ 步该腿的落点而不是当前落点——上界就不存在了。Cheetah 3 正是这么做的(把参考轨迹与未来落点一起送进离散化 [Di Carlo et al., 2018]),所以它敢把时域取满一个完整步态周期($0.33\sim0.5\,\mathrm{s}$,见 [第 38.3.7 节](#subsec-leg-selection) 末的实测一段)。两种做法的分界很清楚:$\mathbf{B}_k$ 里的落点是否随 $k$ 更新。沿用常落点,守半迈步;逐步更新,时域由步态调度器能提供多远的落点计划决定。

> [!WARNING]
> **练习**
>
> 1.  由 [式 (38.14)](#eq-lc-inertia-transform) 与 [例 38.1](#exam-lc-inertia) 的对角惯量,取 $\psi=30^\circ$、$\phi=\theta=0$,算 $\mathbf{I}_s=\mathbf{R}_z(30^\circ)\mathbf{I}_b\mathbf{R}_z(30^\circ)^\top$,并说明为何非对角元不再为零。
>
> 2.  展开 [式 (38.23)](#eq-lc-friction-matrix) 前四行,确认它们等价于 $|f_i^x|\le\mu f_i^z$、$|f_i^y|\le\mu f_i^z$;再取 $f_i^x=f_i^y=\mu f_i^z$,验证该点越出圆锥([洞见 38.8](#ins-lc-pyramid)),并写出内接版本的系数。
>
> 3.  解释为何增广后 $\mathbf{B}_k$ 末行(重力状态的输入通道)全为零。
>
> 4.  (工程)沿用常落足点近似,取 $\Delta T=0.01\,\mathrm{s}$、迈步周期 $0.24\,\mathrm{s}$,由 [洞见 38.3.5](#pit-lc-horizon-bound) 估计 $N_p$ 上界;再说明若把未来落点逐步编进 $\mathbf{B}_k$,这个上界为何消失。

<a id="subsec-leg-qp"></a>
### 预测堆叠与凸 QP:把单步模型沿时域展开
**标准形与堆叠(机理回引)。** Cheetah 3 把 MPC 写成时域长 $N_p$ 的标准形 [Di Carlo et al., 2018]:代价为逐步的状态跟踪误差加权范数与力的加权范数之和,约束为离散动力学 [式 (38.25)](#eq-lc-disc-AB)、足端力不等式 [式 (38.23)](#eq-lc-friction-matrix) 与摆动零力等式 [式 (38.21)](#eq-lc-swing-zero):

<a id="eq-lc-mpc-problem"></a>

$$
\min_{\mathbf{x},\mathbf{u}}\ \sum_{i=0}^{N_p-1}\|\mathbf{x}_{i+1}-\mathbf{x}_{i+1,\mathrm{ref}}\|_{\mathbf{Q}_i}+\|\mathbf{u}_i-\mathbf{u}_{i,\mathrm{ref}}\|_{\mathbf{R}_i}
  \quad\text{s.t.}\quad
  \mathbf{x}_{i+1}=\mathbf{A}_i\mathbf{x}_i+\mathbf{B}_i\mathbf{u}_i,\ \
  \underline{\mathbf{c}}_i\le\mathbf{C}_i\mathbf{u}_i\le\overline{\mathbf{c}}_i,\ \
  \mathbf{D}_i\mathbf{u}_i=\mathbf{0}. \tag{38.26}
$$

输入这一项写成*带参考*的形式,不是可有可无的修饰:$\mathbf{u}_{i,\mathrm{ref}}$ 取各支撑足的**配平力**(竖直分量合计约 $mg$、按支撑腿数均分),取零会让正则项系统性地把支撑力往下拽(理由与代价见 [第 38.8 节](#sec-leg-ctrl-practice))。下面的堆叠与化 QP 一路带着它走。 "把离散状态方程沿时域堆叠成预测方程、再化 QP"的一般机理,[第 28 章](28_机器人模型预测控制.md) 已讲透,此处只把它落到 $13$ 维模型上、交代维数。把未来控制堆成 $\mathbf{U}=[\mathbf{u}(0)^\top,\dots,\mathbf{u}(N_p{-}1)^\top]^\top$、状态堆成 $\mathbf{X}=[\mathbf{x}(1)^\top,\dots,\mathbf{x}(N_p)^\top]^\top$,由 [式 (38.25)](#eq-lc-disc-AB) 逐步递推得**预测方程** [于宪元, 2021]:

<a id="eq-lc-prediction"></a>

$$
\mathbf{X}=\mathbf{A}_{qp}\,\mathbf{x}(0)+\mathbf{B}_{qp}\,\mathbf{U}, \tag{38.27}
$$

$\mathbf{A}_{qp}\in\mathbb{R}^{13N_p\times13}$ 是自由响应堆叠,$\mathbf{B}_{qp}\in\mathbb{R}^{13N_p\times12N_p}$ 是块下三角的强迫响应堆叠(下三角编码因果性:未来的控制影响不了过去的状态),其第 $r$ 块行第 $c$ 块列为 $(\prod_{j=r-1}^{c+1}\mathbf{A}_j)\mathbf{B}_c$($c<r$)、对角为 $\mathbf{B}_{r-1}$。此处取 $N_c=N_p$(每步控制都是优化变量);$\mathbf{x}(0)$ 由状态估计器给出([第 39 章](39_足式状态估计.md))。

**代入代价,得标准凸 QP。** 设规划器给出未来 $N_p$ 步期望状态 $\mathbf{D}$(每步 $13$ 维、末位为常数 $g$),各步输入参考堆成 $\mathbf{U}_{\mathrm{ref}}$。把 [式 (38.27)](#eq-lc-prediction) 代入代价、记 $\mathbf{E}=\mathbf{A}_{qp}\mathbf{x}(0)-\mathbf{D}$、弃常数项:

<a id="eq-lc-H-g"></a>

$$
\mathbf{H}=2\big(\mathbf{B}_{qp}^\top\mathbf{Q}\mathbf{B}_{qp}+\mathbf{R}_u\big),\qquad
  \mathbf{g}=2\mathbf{B}_{qp}^\top\mathbf{Q}\big(\mathbf{A}_{qp}\mathbf{x}(0)-\mathbf{D}\big)-2\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}, \tag{38.28}
$$

输入参考只进一次项、不进 $\mathbf{H}$——展开 $(\mathbf{U}-\mathbf{U}_{\mathrm{ref}})^\top\mathbf{R}_u(\mathbf{U}-\mathbf{U}_{\mathrm{ref}})$,二次项仍是 $\mathbf{U}^\top\mathbf{R}_u\mathbf{U}$,交叉项给出 $-2\mathbf{U}^\top\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}$,余下 $\mathbf{U}_{\mathrm{ref}}^\top\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}$ 是常数、可弃。一个当场可核的极限:令跟踪权重 $\mathbf{Q}=\mathbf{0}$、去掉不等式约束,则无约束最优 $\hat{\mathbf{U}}=-\mathbf{H}^{-1}\mathbf{g}=\mathbf{R}_u^{-1}\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}=\mathbf{U}_{\mathrm{ref}}$——正则项独处时把力拉回配平值,而不是拉到零。漏掉 $-2\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}$ 这一项,同样的极限会给出 $\hat{\mathbf{U}}=\mathbf{0}$,机器人就"蹲不住"了。 把每腿每步的足端力约束 [式 (38.23)](#eq-lc-friction-matrix) 块对角堆成 $\underline{\mathbf{c}}\le\mathbf{C}\mathbf{U}\le\overline{\mathbf{c}}$(行数 $5\times4\times N_p$)。

这里有一步不能默默跳过:[式 (38.26)](#eq-lc-mpc-problem) 里的摆动零力等式 $\mathbf{D}_i\mathbf{u}_i=\mathbf{0}$ 在下面的标准形里*看不见了*——它不是被丢掉,是被**消元**消掉的。既然这些分量被等式钉死为零,就干脆不把它们放进决策变量 $\mathbf{U}$:每一步只保留该步*着地*那几条腿的力,$\mathbf{B}_{qp}$ 与 $\mathbf{C}$ 的对应列一并删去。于是 $\mathbf{U}$ 的长度不再是 $12N_p$,而是"逐步着地足数之和乘 $3$",trot 下约减半。照下面的式子实现时务必记住这一点:如果你把全部 $12N_p$ 个力都留在 $\mathbf{U}$ 里,又只写了 $\underline{\mathbf{c}}\le\mathbf{C}\mathbf{U}\le\overline{\mathbf{c}}$ 这一组不等式,摆动腿的力就完全不受约束——除非边界恰好把它们上下都卡在零。得**二次规划标准形**(变量已按上述消元) [于宪元, 2021]:

<a id="eq-lc-qp-standard"></a>

$$
\boxed{\;\min_{\mathbf{U}}\ \tfrac12\mathbf{U}^\top\mathbf{H}\mathbf{U}+\mathbf{U}^\top\mathbf{g}
  \quad\text{s.t.}\quad \underline{\mathbf{c}}\le\mathbf{C}\mathbf{U}\le\overline{\mathbf{c}}\;}. \tag{38.29}
$$

$\mathbf{H}$ 对称正定($\mathbf{B}_{qp}^\top\mathbf{Q}\mathbf{B}_{qp}\succeq0$ 加 $\mathbf{R}_u\succ0$),故这是凸 QP、有唯一全局最优;工程上交给 `qpOASES`、`OSQP` 一类求解器。解出 $\mathbf{U}$ 后**只取第一组**作当前施加的力,下一周期用最新状态重解整段(滚动):

<a id="eq-lc-mpc-output"></a>

$$
\mathbf{f}^{\mathrm{MPC}}=\mathbf{u}(0). \tag{38.30}
$$

力正则 $\mathbf{R}_u$ 不可省:只有跟踪项约束不了力的幅值,解出的力可能顶到执行器极限甚至饱和([第 28 章](28_机器人模型预测控制.md) 已论一般性,此处是四足实例)。

<a id="ins-lc-qp-essence"></a>

> [!TIP]
> **洞见 38.11：两条要点收束:凸 QP 有唯一最优;足式 MPC $=$ 通用框架换模型**
>
> 其一,代价是凸二次型,找最优不难——无约束时导数为零处即唯一最优 $\hat{\mathbf{U}}=-\mathbf{H}^{-1}\mathbf{g}$,有约束时交给 QP 求解器,一阶条件即充分条件、无局部极小之虞。其二,上面整个流程就是**把带约束的最优控制问题化成一个 QP**——[第 28 章](28_机器人模型预测控制.md) 的主旨在四足单刚体上的落地:三处凸化换来"线性动力学 + 凸二次代价 + 线性约束",恰好是 QP 的形状。理解这一点,就知道足式凸 MPC 与通用 MPC 不是两回事,是同一框架配上不同的模型。Cheetah 3 还做了一步问题瘦身:把动力学等式代入代价消去状态变量(condensed 形),再剔除被 [式 (38.21)](#eq-lc-swing-zero) 钉死为零的摆动腿力变量,于是 $\mathbf{H}$ 的规模只随*着地足数与时域*增长、与状态维数无关——对不利用稀疏结构的稠密求解器,这一步是提速的关键 [Di Carlo et al., 2018]。

<a id="subsec-leg-selection"></a>
### 步态时序进 MPC:选择矩阵与凸性前提

<a id="ins-lc-selection"></a>

> [!TIP]
> **洞见 38.12：选择矩阵 $\mathbf{D}_i$:步态相位与 MPC 的接口**
>
> 标准形 [式 (38.26)](#eq-lc-mpc-problem) 里的等式约束 $\mathbf{D}_i\mathbf{u}_i=\mathbf{0}$ 就是摆动腿零力 [式 (38.21)](#eq-lc-swing-zero) 的矩阵写法:$\mathbf{D}_i$ 挑出"第 $i$ 步哪些足端力应为零",按该步接触状态动态装配 [Di Carlo et al., 2018; 于宪元, 2021]。它是**步态调度(相位)与 MPC(力优化)的接口**:调度器给出谁何时着地,MPC 据此装配每步的 $\mathbf{D}_i$——上一章的相位表就是从这里进入优化的。

> [!CAUTION]
> **陷阱：概念误区:把接触时序也交给 MPC 优化**
>
> 既然 MPC 能优化,何不让它顺带决定"哪条腿何时着地"?这一步会把凸 QP 变成含整数变量的混合整数问题(或接触隐式问题),非凸,QP 求解器直接用不了。所以**凡是要保住"凸 QP"这个形状的腿足 MPC,都必须把接触序列外置给步态调度器,自己只在给定序列下优化力**。这不是权宜,而是"凸"的结构性前提——[第 28 章](28_机器人模型预测控制.md) 的"未来已知性"([洞见 28.10](28_机器人模型预测控制.md#ins-mpc-rti-premise))正源于此:接触时序预先给定,相邻周期的问题才高度相似、RTI 才敢一周期一迭代。
>
> 限定语"要保住凸 QP"不能省。放弃凸性、直接解非凸 NLP 的路线也做到过实时:Neunert 等把接触动力学显式写进全身非线性最优控制问题、接触位置与时刻一并优化,仍跑到 $190\,\mathrm{Hz}$([第 38.6 节](#sec-leg-nmpc))。所以准确的说法是"实时*凸*腿足 MPC 必须外置接触序列",而不是"所有实时腿足 MPC 都外置"。代价换在别处:非凸问题对初值与正则化极敏感,数值与工程栈的复杂度远超一个 QP。这条线的系统处理见整机一章([第 30 章](30_整机统一动力学与多模态MPC.md))。

**实机上它跑成什么样。** Cheetah 3 的实测数字把这套装配的分量说得很清楚 [Di Carlo et al., 2018]:预测时域取一个步态周期($0.33\sim0.5\,\mathrm{s}$,按步态分 $10\sim16$ 步),QP 每次求解到最优用时*不到 $1\,\mathrm{ms}$*,以 $20\sim30\,\mathrm{Hz}$ 滚动重规划;**同一组权重与增益**跑通了站立、trot、飞 trot、pronk、bound、pace、三腿步态与全三维 gallop,前向最高 $3\,\mathrm{m/s}$、侧向 $1\,\mathrm{m/s}$、原地转速 $180^\circ/\mathrm{s}$。作者的复盘只有一句话却很有分量:*预测时域内模型的高保真度,不如瞬时动力学的准确来得重要*——只要每次重规划都用当前状态重新装配(首步系数永远正确)、更新足够频繁,预测段内的线性近似就够用了 [Di Carlo et al., 2018]。这也是"简化模型 + 高频滚动 + 反馈"这一整条设计哲学最直接的实验背书。

> [!WARNING]
> **练习**
>
> 1.  由 [式 (38.27)](#eq-lc-prediction)、[式 (38.26)](#eq-lc-mpc-problem) 补全 [式 (38.28)](#eq-lc-H-g):展开 $(\mathbf{E}+\mathbf{B}_{qp}\mathbf{U})^\top\mathbf{Q}(\mathbf{E}+\mathbf{B}_{qp}\mathbf{U})$ 为三项并合并。
>
> 2.  若 $N_p=10$,写出 $\mathbf{U},\mathbf{X},\mathbf{A}_{qp},\mathbf{B}_{qp}$ 的具体维度,并说明为何 $\mathbf{B}_{qp}$ 是块下三角。
>
> 3.  写出对角步态某一步的选择矩阵 $\mathbf{D}_i$:右前与左后为支撑、左前与右后零力。
>
> 4.  (概念)为什么"哪条腿何时着地"若作决策变量会破坏凸性?用"凸的结构性前提"一语回答。

<a id="sec-leg-wbc"></a>
## 四足 WBC 落地：接触任务栈与接触一致
MPC 交出了足端力 $\mathbf{f}^{\mathrm{MPC}}$,但那是质心层的"该受多大力"。要把它变成关节层的可执行指令、同时办好"支撑足不滑、机身平稳、摆动足准确落点"这一组任务,就轮到 WBC。[第 29 章](29_全身控制：WBC、TSID与HQP.md) 已把任意浮基多体的全身控制讲透(TSID 标准形 [式 (29.9)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-tsid-qp)、接触一致 [式 (29.11)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-contact)、零空间递推 [式 (29.3)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-recur));本节只把它*特化到四足*:四子任务栈、接触一致的四足实例、接触集维度跳变,以及一个四足特有的"机身任务可纯前馈"结论。共享理论全部回引,不重推。

**先立关节空间:浮动基座的 18 维。** 全身控制的第一步是把"躯干在世界里漂"这件事写进关节空间。四足可以看成四条三自由度机械臂装在一个躯干上,但躯干本身是世界系里的六自由度刚体——只用 $12$ 个关节角定不下全机位形。标准做法(承 [第 15 章](15_浮动基与约束动力学.md))是在世界与躯干之间加一个*虚拟六自由度关节*,位形写成

$$
\mathbf{q}=\begin{bmatrix}\mathbf{q}_b\\ \mathbf{q}_j\end{bmatrix},\qquad
  \mathbf{q}_b=[\boldsymbol{\Theta}^\top\ \ \mathbf{p}_b^\top]^\top,\quad
  \mathbf{q}_j\in\mathbb{R}^{12},
$$

$\boldsymbol{\Theta}$ 是机身 ZYX 欧拉角、$\mathbf{p}_b$ 是机身系原点在世界系的位置(单刚体近似下取在质心,与 [式 (38.24)](#eq-lc-cont-13state) 的 $\mathbf{p}$ 同一个量)。

**位形的导数不是广义速度——这条不说清,下面的雅可比就全错。** [第 15 章](15_浮动基与约束动力学.md) 已经把这条错位讲透([式 (15.1)](15_浮动基与约束动力学.md#rem-fb-nqnv)):浮基的位形住在 $\mathrm{SE}(3)\times\mathbb{R}^{12}$ 这个弯曲空间上,速度住在 $\mathbb{R}^{18}$ 里,两者*不是*同一组数的两种写法。本章沿用全书部二的约定,**广义速度取机身的体旋量加关节速度**(角在前):

<a id="eq-lc-genvel"></a>

$$
\mathbf{v}=\begin{bmatrix}{}^{\mathcal{B}}\boldsymbol{\omega}_b\\ {}^{\mathcal{B}}\mathbf{v}_b\\ \dot{\mathbf{q}}_j\end{bmatrix}\in\mathbb{R}^{18},
  \qquad \mathbf{v}\ne\dot{\mathbf{q}} . \tag{38.31}
$$

前三维是机身*体*角速度而非欧拉角率 $\dot{\boldsymbol{\Theta}}$(两者差一个 [式 (38.18)](#eq-lc-eulerrate-to-omega) 的映射),中间三维是机身线速度*在机身系*的坐标而非 $\dot{\mathbf{p}}_b$(两者差一次 ${}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}$ 旋转)。下面所有任务雅可比都是"广义速度 $\to$ 任务速度"的映射,列数因而都是 $18$;后文递推里写的 $\dot{\mathbf{q}}^{cmd}$、$\ddot{\mathbf{q}}^{cmd}$ 也一律指 [式 (38.31)](#eq-lc-genvel) 这个 $\mathbf{v}$ 及其导数 $\dot{\mathbf{v}}$,只有*关节*那 $12$ 维才真是 $\mathbf{q}_j$ 的导数。要把广义速度积分回位形,基座部分须走李群指数、不能欧氏相加([第 15 章](15_浮动基与约束动力学.md));要把欧拉角误差换算成体角速度基,用 [式 (38.18)](#eq-lc-eulerrate-to-omega) 的逆映射。

<a id="subsec-leg-taskstack"></a>
### 四子任务栈:优先级即物理因果链
[第 29 章](29_全身控制：WBC、TSID与HQP.md) 的分层框架允许把任务按严格优先级排队,高优先级任务在其零空间里让低优先级任务尽力。四足 WBC 通常划分四个子任务,优先级从高到低如 [表 38.1](#tab-leg-taskstack) [于宪元, 2021]。

<a id="tab-leg-taskstack"></a>

*表 38.1：四足 WBC 的四子任务与优先级(特化自 [第 29 章](29_全身控制：WBC、TSID与HQP.md) 的分层框架) [于宪元, 2021]*

| 优先级 | 子任务 | 内容 |
|:--:|:---|:---|
| 1(最高) | 支撑腿接触 | 已踩地的足底在世界系**绝对静止**($\dot{\mathbf{x}}_{\mathrm{sup}}=\mathbf{0}$);失败即打滑 / 摔倒 |
| 2 | 机身转动 | 控制浮基姿态(roll/pitch/yaw)保持水平或跟随期望 |
| 3 | 机身平动 | 控制浮基位置 $(x,y,z)$,最常见是控身高 |
| 4(最低) | 摆动腿轨迹 | 控制空中摆动足跟随规划轨迹(抬起 / 前伸 / 落下) |

<a id="ins-leg-priority-chain"></a>

> [!TIP]
> **洞见 38.13：优先级排序 $=$ 物理因果链(接触 $\to$ 机身 $\to$ 摆动)**
>
> 这一排序不是随手排的,背后有可说清的物理理由 [于宪元, 2021]:**四足靠支撑腿与地面的稳定接触实现一切运动**,支撑腿稍有滑动,机身控制、摆动腿控制都无从谈起——故支撑腿最高;机身平稳是行走质量的核心,转动比平动更影响稳定,故转动第 2、平动第 3;摆动腿最低,有两条工程理由——腿部质量在机械设计上已被尽量压小,摆动动作对躯干的扰动本就小;靠落足点调节水平运动的控制方式,对落点误差又有较大容忍度。归结成一句:**这个优先级顺着一条物理因果链——接触决定机身、机身决定摆动**。要说准的是,它仍是一个*架构选择*而非定理:换一类任务(例如要求摆动足精确落在垫脚石上、宁可牺牲一点机身平稳)就该换排法。物理因果链解释的是"为什么这个排法在常规行走下好用",不是"只能这么排"。

**各子任务的雅可比。** 任务 1(支撑腿)雅可比 $\mathbf{J}_1=\mathbf{J}_c$ 即当前支撑腿足端雅可比按行堆叠([第 16 章](16_接触与碰撞动力学.md)),期望速度与加速度取零;任务 2(机身转动)把广义速度的角速度块旋到世界系,$\mathbf{J}_2=[{}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}\ \ \mathbf{0}_{3\times15}]$;任务 3(机身平动)把线速度块旋到世界系,$\mathbf{J}_3=[\mathbf{0}_{3\times3}\ \ {}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}\ \ \mathbf{0}_{3\times12}]$;任务 4(摆动腿)$\mathbf{J}_4$ 即摆动腿足端雅可比 [于宪元, 2021]。

这两个 ${}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}$ 块正是 [式 (38.31)](#eq-lc-genvel) 那条约定的直接后果,值得当场验一遍:$\mathbf{J}_2\mathbf{v}={}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}\,{}^{\mathcal{B}}\boldsymbol{\omega}_b={}^{\mathcal{W}}\boldsymbol{\omega}_b$,$\mathbf{J}_3\mathbf{v}={}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}\,{}^{\mathcal{B}}\mathbf{v}_b=\dot{\mathbf{p}}_b$——两个任务量都落在世界系,与 MPC 的世界系状态口径一致。反过来,若误把广义速度前六维读成 $[\dot{\boldsymbol{\Theta}};\dot{\mathbf{p}}_b]$(位形的导数),这两式立刻都错:$\mathbf{J}_3$ 会把已经在世界系的 $\dot{\mathbf{p}}_b$ *再旋一次*,$\mathbf{J}_2$ 则少了从欧拉角率到角速度的那个映射 [式 (38.18)](#eq-lc-eulerrate-to-omega)。任务 2 的*误差*侧同理:期望姿态与实际姿态之差要先经该映射变到角速度基,不能拿欧拉角差直接当角速度误差(见 [洞见 38.5](#ins-lc-bal-geometric-pd))。

**加速度级递推(GT 算法,递推公式回引)。** 四个任务怎么合成一份关节指令?[第 29 章](29_全身控制：WBC、TSID与HQP.md) 的零空间递推([式 (29.3)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-recur))给了通用公式,四足的落地形是一个位置 / 速度 / 加速度三级并行的递推 [于宪元, 2021]:任务 1 初始化为"支撑足零加速"($\Delta\mathbf{q}_1^{cmd}=\mathbf{0}$、$\dot{\mathbf{q}}_1^{cmd}=\mathbf{0}$、$\ddot{\mathbf{q}}_1^{cmd}=\mathbf{J}_1^{+}(-\dot{\mathbf{J}}_1\dot{\mathbf{q}})$,漂移项的来历见下小节);随后对任务 $i=2,3,4$:先用 PD 生成任务空间指令加速度 $\ddot{\mathbf{x}}_i^{cmd}=\ddot{\mathbf{x}}_i^{d}+\mathbf{K}_p^i(\mathbf{x}_i^d-\mathbf{x}_i)+\mathbf{K}_d^i(\dot{\mathbf{x}}_i^d-\dot{\mathbf{x}}_i)$,再把前 $i-1$ 个任务的雅可比堆成增广阵 $\mathbf{J}_{i-1}^{A}$、取其零空间投影 $\mathbf{N}_{i-1}^{A}=\mathbf{I}-(\mathbf{J}_{i-1}^{A})^{+}\mathbf{J}_{i-1}^{A}$,三级同构地更新:

$$
\ddot{\mathbf{q}}_i^{cmd}=\ddot{\mathbf{q}}_{i-1}^{cmd}
  +\big(\mathbf{J}_i\mathbf{N}_{i-1}^{A}\big)^{+}\big(\ddot{\mathbf{x}}_i^{cmd}-\dot{\mathbf{J}}_i\dot{\mathbf{q}}-\mathbf{J}_i\ddot{\mathbf{q}}_{i-1}^{cmd}\big),
$$

位置与速度两级同形(把加速度与漂移项换成对应级的量)。递推到 $i=4$,输出 $\mathbf{q}^{cmd}=\mathbf{q}+\Delta\mathbf{q}_4^{cmd}$、$\dot{\mathbf{q}}^{cmd}=\dot{\mathbf{q}}_4^{cmd}$、$\ddot{\mathbf{q}}^{cmd}=\ddot{\mathbf{q}}_4^{cmd}$——低优先级任务只在高优先级任务的零空间里活动,[表 38.1](#tab-leg-taskstack) 的排序由投影矩阵强制执行。公式的推导(为何 $\mathbf{N}(\mathbf{J}\mathbf{N})^{+}=(\mathbf{J}\mathbf{N})^{+}$、增广雅可比为何这样堆)在 [第 29 章](29_全身控制：WBC、TSID与HQP.md),此处不重推。

<a id="subsec-leg-contact-consistency"></a>
### 接触一致 / 零加速约束(四足实例)
[第 29 章](29_全身控制：WBC、TSID与HQP.md)、[第 16 章](16_接触与碰撞动力学.md) 已给出通用的加速度级*接触一致约束*([式 (29.11)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-contact)、[式 (16.9)](16_接触与碰撞动力学.md#eq-contact-accel-constraint)):支撑接触"不滑、不离地"在保持相是 $\mathbf{J}_c\mathbf{v}=\mathbf{0}$,对时间求导得

<a id="eq-lc-contact-accel"></a>

$$
\mathbf{J}_c\dot{\mathbf{v}}=-\dot{\mathbf{J}}_c\mathbf{v}, \tag{38.32}
$$

右端 $\dot{\mathbf{J}}_c\mathbf{v}$ 是漂移项——漏掉它,仿真里支撑足会缓慢滑移。四足这里 $\mathbf{J}_c$ 由当前支撑腿足端雅可比按行堆叠:$n_c$ 条支撑腿则 $\mathbf{J}_c\in\mathbb{R}^{3n_c\times18}$。这条"支撑足零加速"正是 [表 38.1](#tab-leg-taskstack) 任务 1 的加速度级实现,作硬等式进 WBC 的优化问题([式 (29.10)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-tsid-cons))。

<a id="ins-leg-jc-jump"></a>

> [!TIP]
> **洞见 38.14：支撑 / 摆动切换:$\mathbf{J}_c$ 的维度跳变是四足 WBC 的独有工程麻烦**
>
> 四足区别于定基机械臂的核心工程点在此:**一个步态周期内接触腿数 $n_c$ 会跳变**——四足支撑 $n_c{=}4$、对角支撑 $n_c{=}2$、三足支撑 $n_c{=}3$、飞行相 $n_c{=}0$。每次相位切换,接触雅可比的行数、优化问题的约束维度、摩擦锥块数都要*重新装配*。工程后果有三:其一,QP 规模按相位时变,实现须支持维度可变、或按最大维预分配加掩码;其二,切换瞬间接触力应*渐入渐出*(新触地腿的力从零平滑升起、离地腿的力平滑归零),否则冲击直接打进机身;其三,飞行相 $n_c{=}0$ 时接触约束整个消失、机身*质心*只受重力([定义 38.1](#def-leg-underactuated) 的欠驱窗口),质心轨迹已被离地瞬间的动量定死,WBC 改不了;但机身*姿态*并没有一起被定死——总角动量守恒锁的是速度层的一条等式,不是位形([第 15 章](15_浮动基与约束动力学.md) 的飞行相守恒与猫翻身一节),四肢按合适的路径动一圈,仍能在零净角动量下换来机身姿态的净变化。所以飞行相里 WBC 能做的是两件而不是一件:把摆动腿摆到位、为落地布好接触几何;以及在角动量守恒的约束下调整机身姿态,让落地时的位形可用。把 $\mathbf{J}_c$ 当固定维矩阵,是移植四足 WBC 时最常见的错。

<a id="subsec-leg-body-feedforward"></a>
### 机身加速度任务:四足可纯前馈、双足必须反馈
把 [表 38.1](#tab-leg-taskstack) 的任务 2、3 合起来就是"控制浮基六维位姿"。在"MPC 在上、WBC 在下"的栈里,机身任务常写成一个**机身加速度等式任务**,其期望值直接由 MPC 的质心动量率给出。记质心动量矩阵 $\mathbf{A}(\mathbf{q})$(把广义速度映到质心动量 $\mathbf{h}_G=\mathbf{A}(\mathbf{q})\mathbf{v}$,承 [定义 15.1](15_浮动基与约束动力学.md#def-fb-cmm)),按基座 / 关节分块 $\mathbf{A}=[\mathbf{A}_b\ \mathbf{A}_j]$,对 $\mathbf{h}_G=\mathbf{A}_b\mathbf{v}_b+\mathbf{A}_j\mathbf{v}_j$ 求导并解出基座加速度:

<a id="eq-lc-base-accel"></a>

$$
\dot{\mathbf{v}}_b^{des}=\mathbf{A}_b^{-1}\big(\dot{\mathbf{h}}^{\mathrm{MPC}}-\dot{\mathbf{A}}\mathbf{v}-\mathbf{A}_j\ddot{\mathbf{q}}_j\big), \tag{38.33}
$$

其中 $\dot{\mathbf{h}}^{\mathrm{MPC}}$ 是 MPC 输出的动量变化率("机身该获得的合力与合力矩"),$\dot{\mathbf{A}}\mathbf{v}$ 是动量矩阵随位形变化的偏置,$\mathbf{A}_j\ddot{\mathbf{q}}_j$ 扣除关节加速度的贡献。注意这条式子里**没有任何 $\mathbf{K}_p(\mathbf{p}_b^d-\mathbf{p}_b)$ 式的机身位姿反馈——期望动量率纯来自 MPC,是纯前馈**。开源四足栈 `legged_control` 的机身任务正是这一形,连一格反馈增益都没有。

<a id="ins-leg-body-ff"></a>

> [!TIP]
> **洞见 38.15：四足机身任务可纯前馈、双足必须反馈:一条移植分水岭**
>
> 为什么同一段机身任务,四足能省掉反馈、双足不能?先把一个容易顺口说错的理由排除掉:**不能笼统说"四足支撑多边形有面积、机身开环稳定"**。这话只对三足及以上支撑成立——站立与 walk 期间 $n_c\ge3$,力臂映射 $\mathbf{G}$ 行满秩、机身六个方向全可驱,支撑域是有面积的多边形,质心投影在其中时确实近似开环稳。可 trot 只有对角两足着地,支撑域退化成一条*线段*、面积为零,绕这条线的方向恰恰是欠驱的($\operatorname{rank}\mathbf{G}=5$,[第 38.1.1 节](#subsec-leg-underact) 与 [洞见 38.19](#ins-leg-grf-alloc)),说它开环稳定与本章开篇的立论正面冲突。
>
> 真正的理由要分两句说。其一,**欠驱的那一个方向,WBC 补不了**:绕支撑线的力矩任何一组足端力都产生不出来,在机身任务里加一项横滚 PD,QP 只能把它当作无法满足的期望丢掉,加了等于没加。其二,**可驱的那五个方向,上游已经在闭环补了**:MPC 每 $\Delta T\approx10\,\mathrm{ms}$ 用估计器最新给出的 $\mathbf{x}(0)$ 重解一次,代价里就写着机身位姿的跟踪误差([式 (38.26)](#eq-lc-mpc-problem)),它本身就是一个跑在 $100\,\mathrm{Hz}$ 的机身位姿反馈环,带宽远高于绕支撑线的发散速率(量级 $\sqrt{mgh/I}$,常见四足在 $5\,\mathrm{rad/s}$ 上下)。WBC 这层只需*忠实复现* MPC 要的动量率;再叠一层位姿 PD,就是在同一个被控量上摆两个控制器,互相争抢([洞见 38.2](#ins-leg-mpc-wbc))。
>
> 点足双足则连"可驱的五个方向"都不剩:单支撑相只有一个点接触,足端力只有三个分量,力臂映射退化成 $6\times3$、$\operatorname{rank}\mathbf{G}=3$——六个方向里有三个一次性失去直接驱动,而且这个欠驱状态贯穿整个单支撑相,不像 trot 每半个迈步周期换一次对角、欠驱方向随之翻转。机身本质是倒立摆、开环不稳,若上游又没有一个在闭环里管机身位姿的预测层,纯前馈就给不出任何镇定作用。故双足分支必须把机身任务拆出反馈通道:机身高度 PD 加机身姿态 PD($XY$ 平动仍可前馈)——这两块反馈正是 [第 38.2.3 节](#subsec-leg-pose-feedback) 那对反馈律的机身任务落地形:高度用离散双积分 PD([式 (38.7)](#eq-lc-bal-kd) 的临界阻尼)、姿态用 $\mathrm{SO}(3)$ 几何 PD([式 (38.10)](#eq-lc-bal-att-pd))。这条分界有真实的反面案例:某点足双足项目直接照搬四足版纯前馈机身任务(增益为零),倒立摆无镇定项、必然发散倒下,而且因为其余一切"看起来都对"(维度对、约束对、MPC 也在出合理的力),这个错误极难定位。移植 WBC 时先问一句:这台机器的浮基,开环稳不稳?双足人形的反馈整形在双足一章展开([第 40 章](40_双足与人形平衡：横向落脚律、欠驱倒立摆与角动量全身控制.md))。

> [!CAUTION]
> **陷阱：误区:把 MPC 的足端力直接当关节力矩发出去**
>
> 既然 MPC 出了每条支撑腿的力,直接 $\boldsymbol{\tau}_i=-\mathbf{J}_i^\top\mathbf{f}_i^{\mathrm{MPC}}$([洞见 38.3](#ins-lc-control-stack))发出去,不就省了 WBC?低速准静态确实能走——但它丢了关节空间的完整动力学($\mathbf{M}\ddot{\mathbf{q}}+\mathbf{C}$ 项)、丢了摆动腿与机身的多任务协调、丢了力矩限与关节限位。高动态时误差累积、摆动腿落点不准、力矩越限。WBC 存在的理由,正是把这些"静力学近似丢掉的"一并补回([洞见 38.2](#ins-leg-mpc-wbc) 的代价一侧)。

> [!WARNING]
> **练习**
>
> 1.  验证任务雅可比维数:$\mathbf{J}_2=[{}^{\mathcal{W}}\mathbf{R}_{\mathcal{B}}\ \mathbf{0}_{3\times15}]$ 列数 $3+15=18$,$\mathbf{J}_3$ 列数 $3+3+12=18$,并说明为何列数恒为 $18$(提示:列数由广义速度 [式 (38.31)](#eq-lc-genvel) 的维数定,不是由位形 $\mathbf{q}$ 的维数定)。再把 [式 (38.31)](#eq-lc-genvel) 代进两式,确认 $\mathbf{J}_2\mathbf{v}$、$\mathbf{J}_3\mathbf{v}$ 分别给出世界系的机身角速度与线速度。
>
> 2.  写出对角支撑($n_c=2$)、四足支撑($n_c=4$)、飞行相($n_c=0$)三种相位下 $\mathbf{J}_c$ 的行数,用 [洞见 38.14](#ins-leg-jc-jump) 说明相位切换要重装配哪些块。
>
> 3.  (概念)用 [洞见 38.15](#ins-leg-body-ff) 解释:为什么四足机身任务再叠位姿 PD,反而可能与 MPC 争抢机身控制权?

<a id="sec-leg-grf"></a>
## 地面反力分配与 MPC$\leftrightarrow$WBC 级联闭环
至此,MPC 给了足端力 $\mathbf{f}^{\mathrm{MPC}}$,WBC 递推给了广义加速度 $\ddot{\mathbf{q}}^{cmd}$。最后一步是把它们协调一致、反解出关节力矩,闭合整条控制链。[第 29 章](29_全身控制：WBC、TSID与HQP.md) 给过松弛链的骨架([式 (29.12)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-slack)),此处落到四足的具体形状。

<a id="subsec-leg-inconsistency"></a>
### 问题:MPC 的力与 WBC 的加速度口径不一致
浮基运动方程([式 (15.2)](15_浮动基与约束动力学.md#eq-fb-eom),两行重述)$\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})=\mathbf{S}^\top\boldsymbol{\tau}+\mathbf{J}_c^\top\mathbf{f}_c$,其中 $\mathbf{C}$ 合并了重力、科氏与离心项(由 RNEA 令 $\ddot{\mathbf{q}}=\mathbf{0}$ 一遍算得,[第 14 章](14_牛顿-欧拉递推与空间向量算法.md))。取其*前六行*——浮动基座那六个自由度没有电机,$\mathbf{S}^\top$ 的前六行为零,关节力矩被自动滤掉——得**躯干动力学** [于宪元, 2021]:

<a id="eq-lc-trunk-dyn"></a>

$$
\mathbf{S}_f\mathbf{M}\ddot{\mathbf{q}}+\mathbf{S}_f\mathbf{C}=\mathbf{S}_f\mathbf{J}_c^\top\mathbf{f}_c,
  \qquad \mathbf{S}_f=\begin{bmatrix}\mathbf{I}_{6}&\mathbf{0}\end{bmatrix}\in\mathbb{R}^{6\times18}. \tag{38.34}
$$

$\mathbf{S}_f$ 这个记号在文献里有两种写法,含义不同,装进求解器前必须选定一种。一种是上面这个 $6\times18$ 的**行选择矩阵**:左乘之后得到的是*六*条方程,正好是浮基那六个自由度的平衡条件——这是要送进 QP 的形式。另一种是 $18\times18$ 的**零行投影器** $\left[\begin{smallmatrix}\mathbf{I}_6&\mathbf{0}\\\mathbf{0}&\mathbf{0}\end{smallmatrix}\right]$,它把后十二行整体置零、维数不变;写分析或推导时用它很方便(左右两边仍是 $18$ 维,可以和别的 $18$ 维式子直接相加),但若原样装进 QP 的等式约束,求解器会收到 $18$ 行,其中*十二行恒为 $0=0$*——冗余、且让约束矩阵行满秩的判断失效,有的求解器会因此报秩亏或数值告警。本书统一按行选择矩阵理解,凡看到 $18\times18$ 的写法,记住它给出的独立方程仍然只有六条。

<a id="ins-leg-inconsistency"></a>

> [!TIP]
> **洞见 38.16：口径不一致:松弛 QP 的动机**
>
> 把 MPC 的 $\mathbf{f}^{\mathrm{MPC}}$ 与 WBC 的 $\ddot{\mathbf{q}}^{cmd}$ 直接代入躯干动力学 [式 (38.34)](#eq-lc-trunk-dyn),左右一般*不*相等。
>
> 先排除一个听起来顺耳、其实站不住的解释:"一个看未来、一个看当下"。按 [式 (38.30)](#eq-lc-mpc-output),下发的 $\mathbf{f}^{\mathrm{MPC}}=\mathbf{u}(0)$ 就是*当前这一拍*要施加的力,和 $\ddot{\mathbf{q}}^{cmd}$ 说的是同一个时刻的事;两者的时间戳并不错开。检验也很直接:把预测时域退到 $N_p=1$,MPC 就变回 [第 38.2.4 节](#subsec-leg-precursor-bridge) 那个只看当下的瞬时平衡 QP——彻底没有"未来"了,它与 WBC 的加速度*照样*对不上。所以不一致的来源另有其处。
>
> 真正的来源是**两层用的模型和背负的任务不是同一套**。$\mathbf{f}^{\mathrm{MPC}}$ 是在*单刚体*模型上算出来的:腿被当成无质量、陀螺项被丢掉、姿态被小角线性化([第 38.3 节](#sec-leg-srbmpc) 的三处凸化),它只保证"在那个简化模型里"能产生期望的质心动量率。$\ddot{\mathbf{q}}^{cmd}$ 是在*完整浮基多体*模型上算出来的,而且还额外背着 WBC 自己的任务栈——支撑足零加速、摆动足跟踪落点([表 38.1](#tab-leg-taskstack)),这些约束 MPC 从头到尾没见过。同一条真实的躯干动力学 [式 (38.34)](#eq-lc-trunk-dyn) 有 $6$ 行,现在 $\ddot{\mathbf{q}}$ 被 WBC 递推定死、$\mathbf{f}_c$ 被 MPC 定死,一个自由量都不剩,$6$ 个等式当然一般满足不了——是*过约束*,不是"时间错位"。
>
> **松弛 QP 就是两层之间的粘合剂**:给两者各加一个尽量小的松弛量,把自由度还回来,让动力学等式能被满足,同时让对 MPC 力与 WBC 加速度的偏离都最小 [于宪元, 2021]。这也正是 [洞见 38.2](#ins-leg-mpc-wbc) "两层目标互补但不一致"的代数体现——互补的是*模型的粗细*与*任务的多少*,不是"看得远近"。

<a id="subsec-leg-slack-qp"></a>
### 松弛 QP:协调两层,反解关节力矩
**松弛变量与带约束优化。** 给 WBC 加速度与 MPC 足端力各配一个松弛量 [于宪元, 2021]:

<a id="eq-lc-slack"></a>

$$
\ddot{\mathbf{q}}=\ddot{\mathbf{q}}^{cmd}+\begin{bmatrix}\boldsymbol{\delta}_{\ddot{q}}\\\mathbf{0}_{12}\end{bmatrix},
  \qquad
  \mathbf{f}_c=\mathbf{f}^{\mathrm{MPC}}+\boldsymbol{\delta}_f, \tag{38.35}
$$

加速度松弛 $\boldsymbol{\delta}_{\ddot{q}}\in\mathbb{R}^6$ 只作用于浮基前六维——关节加速度由 WBC 递推定死,不松;$\boldsymbol{\delta}_f$ 是足端力松弛。松弛越小越好,构造带约束优化:

<a id="eq-lc-slack-opt"></a>

$$
\begin{aligned}
\min_{\boldsymbol{\delta}_{\ddot{q}},\boldsymbol{\delta}_f}\ & \boldsymbol{\delta}_{\ddot{q}}^\top\mathbf{Q}_1\boldsymbol{\delta}_{\ddot{q}}+\boldsymbol{\delta}_f^\top\mathbf{Q}_2\boldsymbol{\delta}_f\\
\text{s.t.}\ & \mathbf{S}_f\mathbf{M}\ddot{\mathbf{q}}+\mathbf{S}_f\mathbf{C}=\mathbf{S}_f\mathbf{J}_c^\top\mathbf{f}_c
\quad\big((\ddot{\mathbf{q}},\mathbf{f}_c)\text{ 由 \cref{eq:lc-slack} 代入}\big),\\
& \underline{\mathbf{c}}_i\le\mathbf{C}_i\,\mathbf{f}_c^i\le\overline{\mathbf{c}}_i\quad(\text{每支撑腿摩擦金字塔,复用 \cref{eq:lc-friction-matrix}}).
\end{aligned} \tag{38.36}
$$

整理成求解器的标准形(决策变量 $\boldsymbol{\mathcal{X}}=[\boldsymbol{\delta}_{\ddot{q}};\boldsymbol{\delta}_f]$):目标 $\tfrac12\boldsymbol{\mathcal{X}}^\top\mathbf{G}\boldsymbol{\mathcal{X}}$($\mathbf{G}=2\,\mathrm{blkdiag}(\mathbf{Q}_1,\mathbf{Q}_2)$);把 [式 (38.35)](#eq-lc-slack) 代入 [式 (38.34)](#eq-lc-trunk-dyn) 前六行得对 $\boldsymbol{\mathcal{X}}$ 的线性等式,摩擦锥经代入拆成对 $\boldsymbol{\delta}_f$ 的线性不等式:

<a id="eq-lc-slack-qp"></a>

$$
\boxed{\;\min_{\boldsymbol{\mathcal{X}}}\ \tfrac12\boldsymbol{\mathcal{X}}^\top\mathbf{G}\boldsymbol{\mathcal{X}}
  \quad\text{s.t.}\quad
  \mathbf{C}_E^\top\boldsymbol{\mathcal{X}}+\mathbf{c}_e=\mathbf{0},\quad
  \mathbf{C}_I^\top\boldsymbol{\mathcal{X}}+\mathbf{c}_i\ge\mathbf{0}\;}. \tag{38.37}
$$

这个 QP 很小($\boldsymbol{\delta}_{\ddot{q}}\in\mathbb{R}^6$、$\boldsymbol{\delta}_f\in\mathbb{R}^{3n_c}$,$n_c\le4$,至多约 $18$ 维),轻量求解库即可,与上层 MPC "大问题配热启动求解器"形成对照。

<a id="ins-leg-Q1Q2"></a>

> [!TIP]
> **洞见 38.17：$\mathbf{Q}_1,\mathbf{Q}_2$ 的含义:更信任 WBC 还是 MPC**
>
> 两个权重矩阵有清晰直觉:$\mathbf{Q}_1$ 惩罚加速度松弛(偏离 WBC 指令的代价),$\mathbf{Q}_2$ 惩罚力松弛(偏离 MPC 力的代价)。一组典型取值 $\mathbf{Q}_1=\mathbf{I}$、$\mathbf{Q}_2=0.005\,\mathbf{I}$ [于宪元, 2021]:$\mathbf{Q}_2$ 小两个数量级,意味着**力松弛更便宜:一旦冲突,先让足端力偏离 MPC,而把加速度守在 WBC 指令上**。这个方向极易记反,代入一维最小例当场可核:$\min\tfrac12q_1\delta_{\ddot q}^2+\tfrac12q_2\delta_f^2$ 受 $\delta_{\ddot q}-\delta_f=d$ 约束,解是 $\delta_{\ddot q}=dq_2/(q_1+q_2)$、$\delta_f=-dq_1/(q_1+q_2)$;取 $q_1=1$、$q_2=0.005$ 得 $\delta_{\ddot q}=0.005d$、$\delta_f=-0.995d$——不一致的九成九由*权重小*的那一项吸收。一般规律是:权重小的量被牺牲,权重大的量被保住。调这两个数,就是在"瞬时任务跟踪"与"长时域最优力"之间挪重心。

**反解关节力矩,闭合控制链。** QP 解出 $\boldsymbol{\delta}_{\ddot{q}},\boldsymbol{\delta}_f$ 后代回 [式 (38.35)](#eq-lc-slack) 得协调后的 $\ddot{\mathbf{q}},\mathbf{f}_c$,代入完整浮基动力学、取*后十二行*(前六行是无驱动的浮基、恒平衡)即得关节前馈力矩 [于宪元, 2021]:

<a id="eq-lc-inv-dyn"></a>

$$
\boldsymbol{\tau}_j=\mathbf{S}\big(\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{C}(\mathbf{q},\dot{\mathbf{q}})-\mathbf{J}_c^\top\mathbf{f}_c\big),
  \qquad \mathbf{S}=[\mathbf{0}_{12\times6}\ \mathbf{I}_{12}], \tag{38.38}
$$

$\mathbf{M}$ 由 CRBA、$\mathbf{C}$ 由 RNEA 算出([第 14 章](14_牛顿-欧拉递推与空间向量算法.md))——这正是 [第 29 章](29_全身控制：WBC、TSID与HQP.md) 的浮基逆动力学反解([式 (29.6)](29_全身控制：WBC、TSID与HQP.md#eq-wbc-tau-solve))在四足的落地。最终电机指令是前馈加关节级 PD:

<a id="eq-lc-tau-cmd"></a>

$$
\boxed{\;\boldsymbol{\tau}^{cmd}=\boldsymbol{\tau}_j+\mathbf{k}_p(\mathbf{q}_j^{cmd}-\mathbf{q}_j)+\mathbf{k}_d(\dot{\mathbf{q}}_j^{cmd}-\dot{\mathbf{q}}_j)\;}. \tag{38.39}
$$

这层 PD 的增益怎么取,有一条工程约定值得点破:**WBC 已经把全部动力学算进前馈力矩时,位置增益取小、甚至取零**——例如 `legged_control` 栈给关节伺服发的是 $k_p=0$、$k_d$ 很小的低阻尼命令,跟踪靠 WBC 前馈力矩本身;PD 只兜采样间的高频扰动,不承担轨迹跟踪。反过来,若前馈只有单腿静力学([洞见 38.3](#ins-lc-control-stack) 的最简版),PD 就必须承担主要跟踪任务,增益要取大。增益的角色随前馈的完整度滑动。

<a id="ins-leg-close-loop"></a>

> [!TIP]
> **洞见 38.18：松弛 QP 加逆动力学,闭合"MPC$\to$WBC$\to$力矩"全链**
>
> 这一步把全章串成一条链:
>
>
> $$
> \underbrace{\mathbf{f}^{\mathrm{MPC}}}_{\text{MPC(\cref{sec:leg-srbmpc})}}
>   \;\to\;
>   \underbrace{\ddot{\mathbf{q}}^{cmd},\mathbf{q}^{cmd}}_{\text{WBC 递推(\cref{sec:leg-wbc})}}
>   \;\to\;
>   \underbrace{\text{松弛 QP(\cref{eq:lc-slack-qp})}}_{\text{协调口径}}
>   \;\to\;
>   \underbrace{\boldsymbol{\tau}_j\ (\text{\cref{eq:lc-inv-dyn}})}_{\text{逆动力学反解}}
>   \;\to\;
>   \underbrace{\boldsymbol{\tau}^{cmd}\ (\text{\cref{eq:lc-tau-cmd}})}_{\text{前馈 + PD}}.
> $$
>
>
> MPC 在质心层算"该用多大力",WBC 在关节层算"各关节怎么动",松弛 QP 吸收两层口径差,逆动力学把协调后的力与加速度翻译成关节力矩,PD 兜住高频残差。[洞见 38.3](#ins-lc-control-stack) 那句"优化层算虚拟力、下游转关节力矩"的伏笔,到这里完整落地。从估计([第 39 章](39_足式状态估计.md))到控制到执行,整条四足运动控制栈闭合。

<a id="subsec-leg-grf-physics"></a>
### 地面反力分配的物理:为何是"分配"

<a id="ins-leg-grf-alloc"></a>

> [!TIP]
> **洞见 38.19："地面反力分配"是欠定问题**
>
> 把平衡 QP、MPC 与松弛 QP 看成同一件事在不同时间尺度上的三个解:**把质心所需的净力与净力矩,分配到各支撑足的地面反力上**。质心动力学只给出六个方程(合力三、合力矩三),支撑腿却有 $3n_c$ 个力分量。判"欠定"要数的是*秩*,不是未知数个数:把六个方程写成 $\mathbf{G}\mathbf{f}=\mathbf{w}$($\mathbf{G}$ 是 $6\times3n_c$ 的力臂映射),分配的自由度是 $\dim\ker\mathbf{G}=3n_c-\operatorname{rank}\mathbf{G}$。对角支撑 $n_c=2$ 正是个数上数不出来的临界情形:$3n_c=6$,方程与未知一样多,按计数应当"恰定";但两足端连线方向上的力矩恒为零,$\operatorname{rank}\mathbf{G}=5$,于是既留下一维零空间、又有一个方向的力矩根本给不出——后者正是 [定义 38.1](#def-leg-underactuated) 说的支撑线欠驱。三足及以上一般满秩,零空间 $3n_c-6$ 维。凡零空间非平凡,同一份净力 / 净力矩就可由无穷多种"各腿分担方案"实现。选哪一种,由代价(力正则、平滑)与约束(摩擦锥、法向界)挑:瞬时 QP 在单拍上分配,MPC 在长时域上分配(含未来相位),松弛 QP 在此刻微调以对齐 WBC。理解"分配 $=$ 欠定优化",就明白为何摩擦锥是*硬约束*(决定可行、决定滑不滑)、力正则是*软偏好*(在可行方案里挑省力平滑的那个)。

> [!WARNING]
> **练习**
>
> 1.  设 $n_c=2$(对角支撑),写出 [式 (38.37)](#eq-lc-slack-qp) 中 $\boldsymbol{\mathcal{X}}$ 的维数与 $\mathbf{G}$ 的尺寸。
>
> 2.  由完整浮基动力学与 $\mathbf{S}_f$([式 (38.34)](#eq-lc-trunk-dyn))推出 [式 (38.38)](#eq-lc-inv-dyn):说明为何前六行恒为零、后十二行即 $\boldsymbol{\tau}_j$。
>
> 3.  (概念)若把 $\mathbf{Q}_2$ 取得和 $\mathbf{Q}_1$ 一样大,据 [洞见 38.17](#ins-leg-Q1Q2) 预期机器人行为会怎样变?
>
> 4.  用 [洞见 38.19](#ins-leg-grf-alloc) 说明:三足支撑比对角支撑的分配自由度多几维?多出的自由度被代价用来做什么?

<a id="sec-leg-nmpc"></a>
## NMPC：把近似逐件去掉
[第 38.3 节](#sec-leg-srbmpc) 的凸 MPC 靠三张"借条"换来毫秒级求解:借走了陀螺项(小角速度)、借走了完整姿态运动学(小横滚俯仰)、借走了腿的质量与运动学(单刚体、常落足点)。中等动态的 trot 下,这些借条由下层 WBC 的反馈悄悄偿还;可一旦任务本身就活在借条的边界外——大姿态机动、强角动量、机身贴地形起伏、带机械臂——就得把近似正经还回去。还账的路线是**非线性 MPC(NMPC)**:模型每还真一层,求解就难一层,实时性靠数值功夫(多重打靶、实时迭代、结构化 QP 求解器,[第 28 章](28_机器人模型预测控制.md))扛住。本节按"还了什么"看三档,方法细节属部四与整机一章,此处只交代四足落地形。

**全身 NMPC:连接触时序一起纳入优化。** 最激进的一档直接拿*全身*刚体动力学做预测模型,并把接触动力学显式写进问题——于是接触位置、序列、时刻都不再预先指定,而是由求解器一并优化。Neunert 等在两台四足上把这条路跑通:半秒时域的非线性最优控制问题,滚动求解频率高至 $190\,\mathrm{Hz}$,靠的是彻底的数值与软件工程;实验覆盖周期与非周期任务,验证了方法的可迁移性 [Neunert et al., 2018]。**改了什么**:模型从单刚体升到全身、接触从外置时序升到显式动力学。**收益**:步态不再是输入而是输出,非周期动作(跨步调整、复合动作)自然涌现。**代价**:问题高度非凸,解的质量对初值、正则化与工程实现极为敏感,数值栈复杂度远超一个凸 QP。**边界**:接触隐式的系统化处理(以及它与切换时间优化的关系)是整机一章的正题([第 30 章](30_整机统一动力学与多模态MPC.md)),此处只立方向。

**质心 NMPC:恢复全身运动学,保留质心动力学。** 工程上最常用的中间档把模型停在*质心动力学 + 全身运动学*:精确的质心动量方程(不冻结惯量、不假设小角)配上逐关节的运动学,接触时序仍由调度器外置。开源栈 `legged_control`(OCS2 一系,其 NMPC 本体即 Grandia 等的公式 [Grandia et al., 2023],统一多肢 MPC 的框架源自 Sleiman 等 [Sleiman et al., 2021],概念正位整机一章)是这一档的标准形态,其问题装配值得逐项报一遍:状态 $24$ 维 $=$ 归一化质心动量 $6$ $+$ 基座位姿 $6$ $+$ 关节角 $12$;输入 $24$ 维 $=$ 四足接触力 $12$ $+$ 关节速度 $12$;代价为状态与输入的二次跟踪,力的参考取*配平重力*的支撑力(而非零);约束按腿的相位装配——支撑足上摩擦锥(平滑化的二阶锥)与足端零速等式,摆动足上零力等式与法向速度跟摆动曲线,再加连杆对的自碰撞软约束。求解走多重打靶、每周期一次 SQP 迭代(RTI)、子问题交给 Riccati 结构的 QP 求解器,时域 $1\,\mathrm{s}$、滚动 $100\,\mathrm{Hz}$;在近年的小型工控机上,这一档的实时频率上界约在 $200\,\mathrm{Hz}$ 量级。**改了什么**:姿态不再线性化、惯量不再冻结、腿的运动学进了问题。**收益**:大姿态与强动量耦合的动作(甩腿、跨越、上下坡身姿调整)可直接优化;同一套问题跨机器人只换模型文件。**代价**:每周期解的是非线性规划的一次迭代,约束满足是近似的(软化、收紧与回退策略,[第 28 章](28_机器人模型预测控制.md));调试复杂度上一个台阶。**边界**:接触时序仍外置——要放开时序,回到上一档或接触隐式路线。

**感知 NMPC:把地形写进约束(概述)。** 再往前一步,把*感知到的地形*写进 OCP:Grandia 等把高程图预处理成可踩性分类、平面分割与符号距离场(SDF),对每只脚沿时域提取一串*凸*的落脚可行域约束,连同 SDF 避碰一起嵌入滚动求解的 NMPC;多重打靶、实时迭代加滤波线搜索把单周期开销压到可在线求解的量级(这是工程实测结果,不是可解性的证明),在 ANYmal 上做出了跨缝、斜坡、垫脚石上的动态攀爬 [Grandia et al., 2023]。**改了什么**:约束从"平地摩擦锥"升到"感知地形的逐脚凸可行域 + 全身避碰"。**收益**:落脚选择与全身运动在同一个优化里协商,不再是"规划器选点、控制器硬跟"。**代价**:感知管线(建图、分割、SDF)成为控制回路的一部分,其延迟与错误直接进入优化。**边界**:感知栈的构造(高程图、可踩性、分割算法)正位部八,本章不展开。

三档合起来看,与凸 MPC 不是替代关系,而是同一坐标轴上的取点:*模型每还真一层,能做的动作多一类,数值与工程的账单厚一叠*。怎么在这根轴上选档,留到 [第 38.8 节](#sec-leg-ctrl-practice) 与选型洞见([洞见 38.20](#ins-leg-srbd-vs-nmpc))收口。

<a id="sec-leg-frontier"></a>
## 谱系与学习增强：每篇只看四样
栈立起来之后,近年的工作大多是在*替换或强化栈上的某个部件*。本节按部件归类,每篇只交代四样:改了什么、收益、代价、边界。

**换姿态表示:旋转矩阵 MPC(Ding 等)。** **改了什么**:把 [第 38.3.3 节](#subsec-leg-euler-map) 的欧拉角参数化整个换掉——直接用旋转矩阵表示姿态动力学,在参考轨迹附近做*变分*线性化,配合精心构造的代价把问题仍转录成标准 QP。**收益**:摆脱欧拉角奇异与四元数双覆盖的表示病,能稳定含奇异指向的三维机动——实验含周期步态与受控后空翻,控制律跑到 $250\,\mathrm{Hz}$ [Ding et al., 2021]。**代价**:变分线性化与代价构造比欧拉角版复杂,姿态误差的几何意义要在切空间里维护。**边界**:模型仍是单刚体;它修的是*表示*,不是*模型保真度*——大姿态且强腿动力学的任务仍要走 [第 38.6 节](#sec-leg-nmpc)。

**往代价里加避碰:松弛障碍 MPC(Gaertner 等)。** **改了什么**:在 MPC 代价上叠加一个*松弛障碍函数*,静态障碍用在线生成的欧氏 SDF 查询、动态障碍用运动圆柱建模并配卡尔曼预测,滚动时域内前瞻可能的碰撞。**收益**:无须手工启发式,腿式机器人在静态与动态障碍间自动发现无碰全身运动,且不增加问题的计算复杂度阶。**代价**:障碍以软约束进代价,避碰没有硬保证;SDF 与预测管线要维护。**边界**:室内静动态场景验证;供图的感知层正位部八 [Gaertner et al., 2021]。

**换 WBC 的稳定性框架:无源 WBC 与软地形(Fahmi 等)。** **改了什么**:Fahmi 等把四足 WBC 写成一个计入全刚体动力学、执行器限位、关节限位与接触交互的 QP,并按*无源性*组织控制结构(无源框架的一般理论见交互控制一章,[第 23 章](23_阻抗与导纳控制.md))。**收益**:动态步态下柔顺地平衡躯干;对摩擦系数估错、落脚不稳鲁棒;执行器饱和时负载自动在腿间重分配;在 $90\,\mathrm{kg}$ 液压四足 HyQ 的多地形实验中验证 [Fahmi et al., 2019]。**代价**:无源性约束收紧了控制律的设计空间。**边界**:刚性地形假设——软地形上它就不够了,这正是同组后续工作的切口。

**把地形柔顺写进 WBC:接触一致的 STANCE(Fahmi 等)。** **改了什么**:WBC 升级为*接触一致*版本——把地形柔顺写进优化,并配一个在线地形柔顺估计器,两者互相喂。**收益**:软硬地形之间在线自适应、免预调,且能分辨每只脚下各自的柔顺度。**代价**:多一环柔顺估计,依赖接触力学模型。**边界**:柔顺模型的保真度决定上限 [Fahmi et al., 2020]。

**学习增强:分工边界看得最清的四篇。** 把学习塞进这条栈,近年收敛出一条清晰的分工:**MPC 继续管动力学与约束(可行性、安全),学习管 MPC 不擅长的那部分——参考、残差、离散调度**。四篇按这条轴排开:

- **学习出参考(Li 等,零样本重定向)**:RL 在源机器人上学出的运动策略,经一个*混合动力学模型*(隐式优化落脚的 kinodynamic 模型)MPC 重新稳定化,即可零样本迁移到形状尺寸不同的目标机器人——A1 与 Laikago 的策略不经再训练直接跑上 Mini Cheetah [Li et al., 2022]。规划层 RL 给轨迹与接触调度(避开接触序列的组合优化),控制层 MPC 保动力学可行。

- **学习补残差·离线系统辨识形(Zeng 等)**:用自回归滑动平均向量(ARMAV)模型从真机数据构造*状态误差模型*,预测出的误差用来修正 MPC 的预测状态——降阶模型与真机之间的缝由数据填;大型四足负重实验里,模型参数失配与扰动下仍保持期望状态 [Zeng et al., 2024]。

- **学习补残差·在线自适应形(Zhou 等)**:残差动力学(建模误差加外扰)用随机傅里叶特征在再生核希尔伯特空间里在线逼近,MPC 按当前学到的残差模型滚动求解,自监督最小二乘在线更新;理论上给出次线性*动态遗憾*(与全知残差模型的最优控制器之间的累计差距随时间摊薄);仿真在高至 $12$ 倍重力量级的未知恒定外力下跟踪参考轨迹 [zhou2025onlinempc, 2025]。

- **学习出接触调度(Patrizi 等)**:分层架构里高层 RL 输出*步态与导航命令*(把接触时序的组合负担从 MPC 卸给试错学习),底层运动 MPC 连续执行;奖励极简、不用域随机化,跨 $50\sim120\,\mathrm{kg}$ 平台与不同 MPC 实现出现非周期步态与时序自适应,并在 $120\,\mathrm{kg}$ 轮腿人形 Centauro 上零样本从仿真上真机 [Patrizi et al., 2026]。

四篇的边界是同一条:学习件给出的是参考、残差或调度,*不*直接改动 MPC 的约束,所以学习件失准时,摩擦锥、力矩限、接触互补这些硬约束仍然生效——这正是这条分工的价值。要说清它兜不住什么:约束只保证解在物理可行集内,不保证机器人不摔;学习给出一个可行但糟糕的参考,MPC 会忠实地执行它。把控制律整个交给学习的路线是《强化学习运动控制》卷的正题,本章不展开。

<a id="sec-leg-ctrl-practice"></a>
## 实践：整定、求解器与凸 SRBD 对 NMPC 的取舍
收拢落地要点;更深的调参、开源框架与仿真到真机迁移属工程实战部,此处只留最小必要集。

**权重整定:读权重即读优先级。** 状态跟踪权重 $\mathbf{Q}$ 的对角元编码"哪个状态更要紧"。下面给一组开源四足栈量级的取值(状态序 $[\phi,\theta,\psi,p_x,p_y,p_z,\omega_x,\omega_y,\omega_z,v_x,v_y,v_z,g]$) [于宪元, 2021]——它是*整定示例*,要读的是各项之间的*相对*大小,不是这些数本身:权重带量纲(角度项按 $\mathrm{rad^{-2}}$、位置项按 $\mathrm{m^{-2}}$ 计),换机器、换单位、换 $\Delta T$ 与 $N_p$ 都要重新整定,照抄到另一台机器上没有意义。

<a id="eq-lc-weights"></a>

$$
\mathrm{diag}(\mathbf{Q})_{0:13}=[\,25,25,10,\ 1,1,100,\ 0,0,0.3,\ 0.2,0.2,20,\ 0\,]^\top,
  \qquad \mathbf{R}_u=5\times10^{-5}\,\mathbf{I}. \tag{38.40}
$$

读法:高度 $p_z$ 权重 $100$(跌落后果最重)、竖直速度 $v_z$ 权重 $20$、横滚俯仰角 $25$,而横滚俯仰*角速度*权重取零(不直接惩罚,由角度项间接约束);水平位置权重很小——位置漂一点无妨,速度跟上就行。力正则 $\mathbf{R}_u$ 极小但非零:太大机器人"发软"、太小力序列突变抖振。**输入参考取配平力**(各支撑足竖直分量合计约 $mg$、按支撑腿数均分)而不是零——参考取零时,正则项会系统性偏好小于 $mg$ 的支撑力,机器人整体"蹲不住"。这一项在代价里的落地形是 [式 (38.26)](#eq-lc-mpc-problem) 的 $\|\mathbf{u}_i-\mathbf{u}_{i,\mathrm{ref}}\|_{\mathbf{R}_i}$,化 QP 后表现为 [式 (38.28)](#eq-lc-H-g) 一次项里的 $-2\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}$;实现时最容易漏的正是这一项——二次项不变、维数不变、QP 照解不误,只是解出来的力整体偏小。质心 NMPC 栈同款(其输入代价的参考就是重力配平项)。

**周期、时域与求解器。** 典型配置:MPC 周期 $\Delta T\approx0.01\,\mathrm{s}$、WBC 与关节环 $\Delta t\approx0.002\,\mathrm{s}$;预测步数在常落足点近似下受半迈步周期约束([洞见 38.3.5](#pit-lc-horizon-bound)),常取 $\sim10$;逐步更新落点则可取满一个步态周期。凸 MPC 的 QP 用 `qpOASES`(在线活动集,MPC 专长)或 `OSQP`(一阶法、热启动),Cheetah 3 用前者 [Di Carlo et al., 2018];WBC 侧的松弛 QP 规模小,轻量库即可。重心偏置须实验整定([第 38.3.5 节](#subsec-leg-state-space):力臂从真实质心起),不补则机身稳态低头抬头。

<a id="ins-leg-srbd-vs-nmpc"></a>

> [!TIP]
> **洞见 38.20：凸 SRBD 与质心 NMPC:成本付在建模还是求解**
>
> 本章的凸 SRBD MPC 是简化模型谱([第 28 章](28_机器人模型预测控制.md),[第 28.5 节](28_机器人模型预测控制.md#sec-mpc-reduced))的最左端:十三维、三处近似,换来每周期一个凸 QP,极快,但大姿态、强角动量时失真。往右是质心 NMPC([第 38.6 节](#sec-leg-nmpc)):保留精确质心动量、不冻结惯量,能预测甩臂跳跃翻转的角动量,代价是非线性规划加实时迭代([第 28.7 节](28_机器人模型预测控制.md#sec-found-mpc-rti))才实时。二者**不是谁更好,而是把保真度的成本付在建模端还是求解端**:中等动态 trot 下,三处近似的失真能被下层 WBC 反馈吸收,凸 SRBD 足够且省算力;大姿态摆幅、含臂操作、强角动量耦合时,质心 NMPC 的保真度才物有所值。选档随工况移动,没有万能档。统一动力学视角与多模态切换见 [第 30 章](30_整机统一动力学与多模态MPC.md);工程级 NMPC 调试属工程实战部。

> [!CAUTION]
> **陷阱：思维陷阱:为"求得更准"盲目加迭代、拉时域**
>
> 两个高频误调。其一,非线性 MPC 里把每周期 SQP 迭代次数从一次调到多次"求收敛"——单周期开销随之线性放大、极易超时;超时的控制器给出滞后的策略,比"一次迭代但准时"更危险([第 28 章](28_机器人模型预测控制.md) 的 RTI 一课:实时靠*少算*,守住一周期一迭代)。其二,把预测时域盲目拉长——若 $\mathbf{B}_k$ 沿用常落足点,越过半迈步周期即因该假设失效而失真([洞见 38.3.5](#pit-lc-horizon-bound));即便逐步更新了落点,QP 也随时域变大变慢,且远端落点本身只是计划、并不更可信。实时求解的第一要求是准时,其次才是准。

> [!WARNING]
> **练习**
>
> 1.  读 [式 (38.40)](#eq-lc-weights):这台机器人"最在乎"与"最不在乎"的状态各是哪几个?为何 $\omega_x,\omega_y$ 权重取零?
>
> 2.  (概念)为什么输入参考取配平力而非零?取零会引入什么系统性偏置?
>
> 3.  (判断)一台四足要做"原地跳跃加空中转体",凸 SRBD 够用吗?据 [洞见 38.20](#ins-leg-srbd-vs-nmpc) 说明该升到哪一档、为什么。

## 本章常见误解汇总

| **常见误解** | **正确理解** |
|:---|:---|
| 足式控制章要重讲 MPC / WBC 一般理论 | 一般理论在 [第 28 章](28_机器人模型预测控制.md)、[第 29 章](29_全身控制：WBC、TSID与HQP.md);本章只讲四足特化(状态装配 / 力约束 / 相位接口 / 维度跳变 / 两层协调) |
| 欠驱 $=$ 控制器或硬件缺陷 | 是间歇接触运动的内禀属性;对策是承认它并提前规划([定义 38.1](#def-leg-underactuated)) |
| 只用 WBC(含全动力学)即可 | WBC 只解瞬时、无预测;相位切换前的欠驱窗口须前瞻([洞见 38.1](#ins-leg-why-mpc)) |
| 线性化欧拉方程丢了全部惯量耦合 | 只丢陀螺项;$\mathbf{I}_s$ 随姿态变仍保留([洞见 38.6](#ins-lc-drop-gyro)) |
| 小角欧拉映射对所有姿态成立 | 仅小横滚俯仰;$\theta\to\pm90^\circ$ 万向锁奇异,且旋转序不能换([洞见 38.7](#ins-lc-euler-small)) |
| $\pm\mu$ 金字塔"严格不打滑" | 该形状是外切近似,对角方向越锥;要*不越出*锥取内接系数 $\mu/\sqrt{2}$,但角点仍在锥面上、余量为零([洞见 38.8](#ins-lc-pyramid)) |
| $13$ 维就是机器人自由度数 | 是概括整体行为的宏观状态,与广义坐标 $\mathbf{q}$ 是两套变量 |
| 接触时序也该交给 MPC 优化 | 会变混合整数、非凸,凸 QP 就用不了了;外置调度是"凸"的前提。但"非凸即不可实时"是另一回事——全身 NMPC 把接触一并优化仍跑到 $190\,\mathrm{Hz}$([洞见 38.12](#ins-lc-selection) 后陷阱,[第 38.6 节](#sec-leg-nmpc)) |
| 把 MPC 的力直接当关节力矩发 | 丢完整动力学 / 多任务 / 限位;须经 WBC 加逆动力学([第 38.5 节](#sec-leg-grf)) |
| $\mathbf{J}_c$ 是固定维矩阵 | 接触腿数随相位跳变,行数与 QP 维度要重装配([洞见 38.14](#ins-leg-jc-jump)) |
| 四足能省的机身反馈双足也能省 | 四足能省不是因为"支撑多边形有面积"(trot 的支撑域就是零面积的线段),是因为欠驱方向补不了、可驱方向上游 MPC 已在闭环补;点足双足两条都不占([洞见 38.15](#ins-leg-body-ff)) |
| 姿态可像位置那样三轴解耦 PD | 欧拉角轴不正交、大角强耦合,须整体几何 PD;离散临界阻尼含修正项([洞见 38.5](#ins-lc-bal-geometric-pd)、[洞见 38.4](#ins-lc-bal-deadbeat)) |
| 凸 SRBD 比 NMPC "差" | 是把成本付在建模还是求解;随工况选档([洞见 38.20](#ins-leg-srbd-vs-nmpc)) |

## 本章小结

本章的能力增量可以用"接住与交出"来数。接住的:降阶一章的 SRBD、步态一章的相位与落点、部四的 MPC 与 WBC 数学。交出的:**一条从速度指令到电机力矩的完整四足控制栈**——瞬时平衡 QP(会站、会抗推,[第 38.2 节](#sec-leg-precursor));凸 MPC 的全套装配(三处凸化各自的所以然与边界、13 维状态、堆叠 QP、相位接口,[第 38.3 节](#sec-leg-srbmpc));四足 WBC(任务栈即因果链、接触一致、维度跳变、机身前馈分界,[第 38.4 节](#sec-leg-wbc));两层协调与力矩反解([第 38.5 节](#sec-leg-grf));以及往上走的三档 NMPC 与谱系地图([第 38.6 节](#sec-leg-nmpc)、[第 38.7 节](#sec-leg-frontier))。贯穿的对象只有一个:足端力 $\mathbf{f}_i$——虚拟力、分配变量、决策变量、跟踪任务、$-\mathbf{J}^\top\mathbf{f}$ 的执行量,五个身份,一路换表示不换对象。

*表：知识点总表(难度:$\bigstar$ 入门 $\bigstar\bigstar$ 进阶 $\bigstar\bigstar\bigstar$ 挑战)*

| \# | 知识点 | 核心要点 | 难度 |
|:--:|:---|:---|:--:|
| 1 | 双层架构与间歇欠驱 | 支撑线欠驱 $\to$ 须预测;MPC 定力 / WBC 定关节 | $\bigstar\bigstar$ |
| 2 | 前身两级 | VMC 落力;平衡 QP 分力;$N_p{=}1$ 特例桥 | $\bigstar\bigstar$ |
| 3 | 位姿反馈律 | 离散双积分 PD 临界阻尼(含修正项)$+$ $\mathrm{SO}(3)$ 几何 PD | $\bigstar\bigstar\bigstar$ |
| 4 | 凸化三近似 | 忽略陀螺 / 小角姿态 / 摩擦金字塔,各有适用条件 | $\bigstar\bigstar\bigstar$ |
| 5 | 13 维状态 $+$ 重力增广 | 常状态换标准线性形;LTV、系数已知 | $\bigstar\bigstar$ |
| 6 | 预测堆叠 $+$ 凸 QP | 下三角强迫响应;化标准形取首步;condensed 降维 | $\bigstar\bigstar\bigstar$ |
| 7 | 步态相位接口 | 选择矩阵 $\mathbf{D}_i$;接触序列外置是凸的前提 | $\bigstar\bigstar$ |
| 8 | 四足 WBC 任务栈 | 优先级 $=$ 物理因果链;三级递推 | $\bigstar\bigstar$ |
| 9 | 接触一致 $+$ 维度跳变 | 零加速约束含漂移项;$\mathbf{J}_c$ 随相位重装配 | $\bigstar\bigstar\bigstar$ |
| 10 | 机身纯前馈分界 | 欠驱方向补不了 $+$ 可驱方向 MPC 已闭环 $\Rightarrow$ 四足可前馈;点足双足 $\operatorname{rank}\mathbf{G}=3$,必反馈 | $\bigstar\bigstar\bigstar$ |
| 11 | 松弛 QP 级联闭环 | 协调两层口径 $+$ 逆动力学反解力矩 | $\bigstar\bigstar\bigstar$ |
| 12 | NMPC 的三档保真度 | 全身 / 质心 / 感知;保真度每提高一层,求解代价重一层 | $\bigstar\bigstar$ |
| 13 | 谱系四样纪律 | 改了什么 / 收益 / 代价 / 边界;学习管参考残差调度 | $\bigstar$ |
| 14 | 凸 SRBD vs NMPC 选型 | 成本付在建模还是求解;随工况选档 | $\bigstar\bigstar$ |

## 故障排查

*表：四足 MPC $+$ WBC 常见故障速查*

| 症状 | 可能原因 | 排查 / 相关处 |
|:---|:---|:---|
| 机身持续低头 / 抬头、姿态稳态偏差 | 力臂原点错用机身几何中心、质心偏置未补 | 检查 $\mathbf{r}_i$ 是否从真实质心起([第 38.3.5 节](#subsec-leg-state-space));实验整定重心([第 38.8 节](#sec-leg-ctrl-practice)) |
| 机器人"压不住 / 发软"、支撑力偏小 | 力正则参考误取零,或代价改了而一次项漏了 $-2\mathbf{R}_u\mathbf{U}_{\mathrm{ref}}$ | 改取配平力 $\approx mg$ 并核对 [式 (38.28)](#eq-lc-H-g) 的一次项([第 38.8 节](#sec-leg-ctrl-practice)) |
| 支撑足缓慢滑移(仿真尤明显) | 接触一致约束漏了漂移项 | 补全 $\mathbf{J}_c\dot{\mathbf{v}}=-\dot{\mathbf{J}}_c\mathbf{v}$([式 (38.32)](#eq-lc-contact-accel)) |
| 偶发打滑、QP 解在摩擦边界上 | 金字塔取了外切形状($\pm\mu$)且 $\mu$ 未打折 | 换内接系数 $\mu/\sqrt2$ 或保守调小 $\mu$([洞见 38.8](#ins-lc-pyramid)) |
| 相位切换瞬间机身抖 / 冲击 | 接触力未渐入渐出、$\mathbf{J}_c$ 突变未平滑 | 新触地力从零升、离地力平滑归零([洞见 38.14](#ins-leg-jc-jump)) |
| 高速 / 大姿态时失真、翻滚发散 | 三处凸化的小角前提破 | 升到质心 NMPC / 旋转矩阵 MPC([洞见 38.20](#ins-leg-srbd-vs-nmpc) [Ding et al., 2021]) |
| 点足双足照搬四足栈后倒下 | 机身任务纯前馈、倒立摆无镇定 | 机身任务加高度与姿态反馈([洞见 38.15](#ins-leg-body-ff)) |
| MPC 偶发超时、控制滞后漂移 | 时域过长 / NMPC 迭代过多 | 常落足点下守半迈步周期,并守一周期一迭代([洞见 38.3.5](#pit-lc-horizon-bound),[第 28 章](28_机器人模型预测控制.md)) |
| 机身来回晃、足底力反复换向 | $k_d$ 小于临界值,闭环配出复极点 | 按 [式 (38.7)](#eq-lc-bal-kd) 补足 $k_d$;注意套连续域公式 $k_d=2\sqrt{k_p}$ 偏的是*反*方向(过阻尼、收敛变慢),不会引起晃动([洞见 38.4](#ins-lc-bal-deadbeat)) |

**本章知识来源。** 本章的控制栈组织、单刚体凸 MPC 的动机与逐式装配、四足 WBC 任务栈与松弛级联,主要取自 Di Carlo 等的 Cheetah 3 凸 MPC 原文 [Di Carlo et al., 2018] (系统集成另见 Bledt 等 [Bledt et al., 2018]);离散临界阻尼、松弛 QP 与权重的工程化推导线承于宪元 [于宪元, 2021]与宇树四足教程 [卞泽坤等, 2023];MPC 之下的高频全身控制一脉见 Kim 等 [Kim et al., 2019],分层 WBC 理论另见 Bellicoso 等 [Bellicoso et al., 2016];质心 NMPC 全栈的装配对照开源栈 `legged_control`(OCS2 一系),其 NMPC 本体见 Grandia 等 [Grandia et al., 2023]、统一多肢框架见 Sleiman 等 [Sleiman et al., 2021];全身 NMPC 见 Neunert 等 [Neunert et al., 2018];谱系与学习增强各篇为 Ding 等 [Ding et al., 2021]、Gaertner 等 [Gaertner et al., 2021]、Fahmi 等 [Fahmi et al., 2019; Fahmi et al., 2020]、Li 等 [Li et al., 2022]、Zeng 等 [Zeng et al., 2024]、Zhou 等 [zhou2025onlinempc, 2025]、Patrizi 等 [Patrizi et al., 2026];腿足优化控制全景综述见 Wensing 等 [Wensing et al., 2024]。
