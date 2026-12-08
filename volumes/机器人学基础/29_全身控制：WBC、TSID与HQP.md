<a id="ch-found-wbc"></a>
# 第 29 章　全身控制:WBC、TSID 与 HQP

> 所属卷：[《机器人学基础》](README.md) · 全身控制

上一章的模型预测控制回答了“未来一段时间怎么走”:它在降阶模型上滚动求解,给出质心轨迹与接触力计划。但这份计划不是可以直接下发给电机的东西——每个控制周期(足式机器人上通常每一两毫秒一拍),控制器还要回答一个此时此刻的问题:*这台机器人的十八个自由度、脚下几条接触腿的力,现在各分多少,才能同时把身体稳住、把摆动腿放到位、把该干的活干了,还不让任何一只脚打滑?*这是一个瞬时的问题:不看未来,只看当下;但它要协调*全部*自由度、照顾*多个*轻重不同的任务、守住*每一条*物理约束。把这件事写成一个带优先级的约束优化,逐拍求解,就是**全身控制**(Whole-Body Control,WBC)。本章讲它的通用数学层——从零空间的几何,到任务空间逆动力学的二次规划,到严格优先级的编码方式,再到它作为控制器的能量性质。全章形态无关:四足、人形、移动操作用的是同一套数学,各形态的落地细节留给后面的形态专属各章。

<a id="sec-wbc-overview"></a>
## 一副身体、多个任务
先看一个具体场景。用机械臂托着一台望远镜观察远处的星:位置差上几十米,星还在视野里,观测不受影响;姿态差上不到一度,视野就整个换了一片天。所以在这个任务里,*姿态*的优先级天然高于*位置*——不是谁规定的,是任务的物理决定的。机器人身上的事大多如此:保持平衡、跟住摆动腿轨迹、够取一个物体、维持接触力不越界,这些子任务同时抢同一副身体的自由度,轻重却各不相同。一个综合的控制任务,可以按意义分解成一组子任务;子任务既可以在同一优先级内加权折衷,也可以按重要程度分层——低优先级的任务不应当影响高优先级任务的执行。这种带优先级、协调全身所有自由度的控制框架,就是全身控制。

**浮动基座:躯干上没有电机。** 定基机械臂上,操作空间控制([第 22 章](22_操作空间控制.md))已经把“单个任务”解得很好:末端要什么加速度,逆动力学折算成关节力矩就是。可一旦机器人整个架在一具会走动的躯干上——四足的机身、人形的躯干、移动操作的底盘——有一件事从根上变了:*躯干上没有电机*。想象站在冰面上推墙:被螺栓固定在地上的臂,手上要多大力就直接给关节多大力矩;站在冰面上的人推同一堵墙,却不能凭空对自己的身体施力,只能靠脚下有限的摩擦*间接*生出这个推力,稍不留神先把自己推倒。浮基机器人的每一个任务都是这样办的:躯干只能经接触力被间接驱动,而接触力又受摩擦锥的天花板压着。把浮基多接触带来的困难摊开,恰好三块:

<a id="tab-wbc-difficulties"></a>

*表 29.1：浮基多接触带来的三重困难,与 WBC 的对应解法(本章主线)*

| 困难 | 是什么 | WBC 的解 |
|:---|:---|:---|
| 欠驱动的浮基 | 浮基 $6$ 维无电机([洞见 15.2](15_浮动基与约束动力学.md#ins-fb-underactuation)),躯干只能经接触力间接控制 | 把动力学整条写进优化作*等式约束*,接触力进决策变量([第 29.3 节](#sec-wbc-tsid)) |
| 多任务冲突 | 平衡、迈步、够取……轻重不同又互相争自由度 | 优先级:严格分层(零空间投影 / HQP)或软加权(WQP)([第 29.2 节](#sec-wbc-nullspace)、[第 29.5 节](#sec-wbc-hqp)) |
| 接触力须守约束 | 脚一打滑(出摩擦锥)或离地(法向力为负)即失稳 | 摩擦锥、力矩限作*不等式约束*进优化([第 29.4 节](#sec-wbc-constraints)) |

三块困难指向同一个答案:把力控从“算一条控制律”变成“解一个带约束的多任务优化”。这是 WBC 的定义性一步。

**WBC 之前的两种手段:VMC 与 ZMP 判据。** 在 WBC 成形之前,足式控制普遍用两类更朴素的工具,看清它们缺什么,WBC 要补什么就清楚了。**虚拟模型控制**(Virtual Model Control,VMC)在机器人的作用点之间挂上想象的弹簧与阻尼,算出虚拟力,再用静力对偶 $\boldsymbol{\tau}=\mathbf{J}^\top\mathbf{F}$([式 (4.32)](04_微分运动学与几何雅可比.md#eq-jac-statics))落成关节力矩。它直观、好整定,但多个虚拟力只能简单叠加,互相冲突时无人仲裁,也管不住“脚别打滑”这类不等式。**零力矩点**(ZMP)判据回答“会不会绕支撑边翻过去”——由运动状态算出的“合力矩水平分量为零”的那个点,必须落在支撑多边形内。要说准它的强度:这是*必要*条件,不是充分条件——它只管翻转这一种失效,脚打滑、关节力矩饱和照样能让机器人摔倒(完整陈述与证明见足式降阶模型章的 [定理 36.2](36_腿足降阶模型谱系-LIPM·ZMP·DCM·SLIP·SRBD与选型.md#thm-leg-zmp-stable))。而且它终究只是一个判据,不给出任何一个关节该发多大力矩。VMC 缺优先级与约束,ZMP 缺力矩分配:两处缺口合起来,正是 WBC 用“带约束的优先级优化”系统补上的东西。今天的实机控制器里,VMC 的虚拟弹簧化成了 WBC 任务清单里的一条阻抗任务,ZMP 化成了接触力约束的一部分——它们没有被丢弃,而是被吸收成了这套框架里的部件。

<a id="ins-wbc-generalization"></a>

> [!TIP]
> **洞见 29.1：WBC 是操作空间控制的浮基、多接触、多任务推广**
>
> 把本章放回 [第 22 章](22_操作空间控制.md) 的延长线上看。那里的完整控制律 $\boldsymbol{\tau}=\mathbf{J}^\top\mathbf{F}+\mathbf{N}^\top\boldsymbol{\tau}_0$([式 (22.23)](22_操作空间控制.md#eq-osc-full-law))是定基、单任务加一个零空间次任务;层叠成 $\boldsymbol{\tau}=\mathbf{J}_1^\top\mathbf{F}_1+\mathbf{N}_1^\top\mathbf{J}_2^\top\mathbf{F}_2+\cdots$([式 (22.24)](22_操作空间控制.md#eq-osc-multipriority))已是多任务的雏形。WBC 沿三个方向把它推到头:(1) 定基到浮基——动力学右端多出欠驱动选择阵与接触力项;(2) 单任务到多任务——引入权重或严格优先级;(3) 无约束到有约束——引入二次规划与摩擦锥。关系是包含而非取代:定基单任务那一角,闭式的操作空间控制更简单更快;WBC 是它在“浮基、多接触、多任务、带不等式”这片更大版图上的统一形式,而每一个 WBC 任务本身可以就是一条阻抗任务。这条包含关系在 [第 29.6 节](#sec-wbc-passivity) 会用一个 KKT 计算严格兑现。

> [!WARNING]
> **练习**
>
> 1.  定基臂与浮基机器人在“生成末端力”这件事上的本质差别是什么?它对应动力学方程里的哪一项?
>
> 2.  VMC 的力叠加与 WBC 的优先级分层,最本质的差别在哪里?
>
> 3.  列出把定基操作空间控制推广到 WBC 的三个方向,并各举一处方程上的具体变化。

<a id="sec-wbc-nullspace"></a>
## 零空间与递归任务分层
优先级要落成数学,得先有一个“容得下第二个任务”的空间。这个空间读者在部一已经见过——冗余机器人的零空间。本节先把它就地重述、并补上当时按下未表的“为什么伪逆是最优的”,再把它长成任意多任务的递归分层。这一节全程在*速度级*(以及形式完全相同的加速度级)展开:不涉及力,也不涉及浮基——这正是它的局限所在,也是下一节升级的理由。

### 特解、齐次解与最小范数

**冗余与零空间。** 一阶微分运动学 $\dot{\mathbf{x}}=\mathbf{J}\dot{\mathbf{q}}$ 把关节速度线性映到任务空间速度。当关节数 $N$ 大于任务维数 $M$(冗余,如七轴臂做六维任务),这是一个欠定方程组:同一个 $\dot{\mathbf{x}}$ 对应无穷多个 $\dot{\mathbf{q}}$。线性代数告诉我们解集的结构:只要找到一个特解 $\dot{\mathbf{q}}_p$,全部解就是

<a id="eq-wbc-general-sol"></a>

$$
\dot{\mathbf{q}} \;=\; \dot{\mathbf{q}}_p + \dot{\mathbf{q}}_0,
  \qquad \dot{\mathbf{q}}_0\in\mathcal{N}(\mathbf{J})=\{\mathbf{w}\in\mathbb{R}^N \mid \mathbf{J}\mathbf{w}=\mathbf{0}\}, \tag{29.1}
$$

其中 $\mathcal{N}(\mathbf{J})$ 是 $\mathbf{J}$ 的零空间。零空间解 $\dot{\mathbf{q}}_0$ 的物理意义是*内部运动*:关节在动,任务坐标纹丝不动。由秩—零度定理,非奇异位形下冗余机器人的零空间维数 $N-M>0$——内部运动一定存在。把次要任务安放进这份内部运动,高优先级任务分毫无损:这就是多任务分层的全部几何。

**右逆不唯一,伪逆是其中一种选取。** 特解可以写成 $\dot{\mathbf{q}}_p=\mathbf{G}\dot{\mathbf{x}}$,其中 $\mathbf{G}$ 是满足 $\mathbf{J}\mathbf{G}=\mathbf{I}$ 的 $N\times M$ 矩阵——称为 $\mathbf{J}$ 的一个*右逆*。麻烦在于右逆有无穷多个:任取零空间里的列加进 $\mathbf{G}$,仍是右逆。工程上最常用的选取标准是*关节速度的欧氏模长最小*:在所有完成任务的关节速度里,挑 $\|\dot{\mathbf{q}}\|$ 最小的那个,不做多余的剧烈运动。这个选择有唯一解,它就是 Moore–Penrose 伪逆。

这个标准的身份要一次说清,免得后面对不上号。它*不是*“最省能量”:动能是 $\tfrac12\dot{\mathbf{q}}^\top\mathbf{M}(\mathbf{q})\dot{\mathbf{q}}$,以它为目标挑出的是*动力学一致*的那个逆 $\bar{\mathbf{J}}=\mathbf{M}^{-1}\mathbf{J}^\top\boldsymbol{\Lambda}$,与 $\mathbf{J}^{+}$ 一般并不相同——只有 $\mathbf{M}=\mathbf{I}$(或代价以 $\mathbf{M}$ 加权)时二者才重合,这一点 [洞见 29.2](#ins-wbc-osc-special) 与 [式 (29.16)](#eq-wbc-kkt-imp) 后的提醒会各讲一次。还有一层更基本的:转动关节的 $\dot q$ 单位是 $\mathrm{rad/s}$、移动关节是 $\mathrm{m/s}$,$\|\dot{\mathbf{q}}\|^2$ 把两者直接相加,量纲并不齐;真机上通常先按各关节的速度上限做一次无量纲化(即改用加权范数 $\dot{\mathbf{q}}^\top\mathbf{W}\dot{\mathbf{q}}$)再取最小。所以准确的说法是:$\mathbf{J}^{+}$ 给的是*某一种*度量下的最小解,那种度量简单、与位形无关、算得快——这才是它流行的真正理由。

<a id="der-wbc-minnorm"></a>

> [!NOTE]
> **推导 29.2.1：伪逆是最小范数解,其解落在行空间**
>
> 求解带约束的最小化问题
>
>
> $$
> \min_{\dot{\mathbf{q}}}\ \tfrac12\dot{\mathbf{q}}^\top\dot{\mathbf{q}}
>   \qquad\text{s.t.}\qquad \mathbf{J}\dot{\mathbf{q}}=\dot{\mathbf{x}}.
> $$
>
>
> 这是等式约束二次优化的标准形,用拉格朗日乘子法(乘子 $\boldsymbol{\lambda}\in\mathbb{R}^M$,每条等式约束一个分量):
>
>
> $$
> \mathcal{L}(\dot{\mathbf{q}},\boldsymbol{\lambda})
>   =\tfrac12\dot{\mathbf{q}}^\top\dot{\mathbf{q}}-\boldsymbol{\lambda}^\top(\mathbf{J}\dot{\mathbf{q}}-\dot{\mathbf{x}}).
> $$
>
>
> 最优点处 $\mathcal{L}$ 对两组变量的梯度同时为零。对 $\dot{\mathbf{q}}$ 求梯度(二次项给 $\dot{\mathbf{q}}$、线性项给 $-\mathbf{J}^\top\boldsymbol{\lambda}$):
>
>
> $$
> \nabla_{\dot{\mathbf{q}}}\mathcal{L}=\dot{\mathbf{q}}-\mathbf{J}^\top\boldsymbol{\lambda}=\mathbf{0}
>   \quad\Longrightarrow\quad \dot{\mathbf{q}}=\mathbf{J}^\top\boldsymbol{\lambda};
> $$
>
>
> 对 $\boldsymbol{\lambda}$ 求梯度就是把约束还回来:$\mathbf{J}\dot{\mathbf{q}}=\dot{\mathbf{x}}$。把第一式代入第二式:
>
>
> $$
> \mathbf{J}\mathbf{J}^\top\boldsymbol{\lambda}=\dot{\mathbf{x}}.
> $$
>
>
> 非奇异位形下 $\mathbf{J}$ 行满秩,$M\times M$ 矩阵 $\mathbf{J}\mathbf{J}^\top$ 可逆,解出 $\boldsymbol{\lambda}=(\mathbf{J}\mathbf{J}^\top)^{-1}\dot{\mathbf{x}}$,回代得
>
>
> $$
> \dot{\mathbf{q}}=\mathbf{J}^\top(\mathbf{J}\mathbf{J}^\top)^{-1}\dot{\mathbf{x}}
>   \;=:\;\mathbf{J}^{+}\dot{\mathbf{x}},
>   \qquad
>   \mathbf{J}^{+}=\mathbf{J}^\top(\mathbf{J}\mathbf{J}^\top)^{-1}.
> $$
>
>
> 两点值得停一停。其一,最优解的形状 $\dot{\mathbf{q}}=\mathbf{J}^\top\boldsymbol{\lambda}$ 在第一步就定了:它是 $\mathbf{J}^\top$ 的列的线性组合,即落在 $\mathbf{J}$ 的*行空间*里——而行空间与零空间正交。所以最小范数解不含任何内部运动成分;这条正交性是后面一切多任务推导的基石。其二,工程上 $\mathbf{J}$ 接近奇异时 $\mathbf{J}\mathbf{J}^\top$ 病态,常用阻尼最小二乘 $\mathbf{J}^\top(\mathbf{J}\mathbf{J}^\top+\lambda^2\mathbf{I})^{-1}$ 保证数值稳定([式 (9.31)](09_奇异性、可操作度与冗余消解.md#eq-sing-dls);阻尼 $\lambda$ 怎么取、代价是逐通道多少精度,在 [第 9.4.4 节](09_奇异性、可操作度与冗余消解.md#subsec-sing-dls) 用 SVD 逐通道读法完整讲过,微分运动学章只给了式样),本章推导按精确伪逆走。 $\square$

**零空间投影矩阵 $\mathbf{N}$。** 现在引入次要任务。次要任务的意图是某个任意关节速度 $\dot{\mathbf{q}}_{\forall}$(比如“朝远离关节限位的方向动”),直接执行它会干扰主任务,需要一个过滤器把它投影到零空间里。要求投影结果 $\mathbf{N}\dot{\mathbf{q}}_{\forall}$ 对*任意*输入都落在 $\mathcal{N}(\mathbf{J})$ 中,即 $\mathbf{J}\mathbf{N}=\mathbf{0}$;由伪逆立刻可以验证

$$
\mathbf{N}=\mathbf{I}-\mathbf{J}^{+}\mathbf{J}
$$

满足要求($\mathbf{J}(\mathbf{I}-\mathbf{J}^{+}\mathbf{J})=\mathbf{J}-\mathbf{J}\mathbf{J}^{+}\mathbf{J}=\mathbf{J}-\mathbf{J}=\mathbf{0}$),且它是*正交*投影:投影结果是零空间里离原始意图欧氏距离最近的那个向量。于是通解 [式 (29.1)](#eq-wbc-general-sol) 有了可操作的形式 $\dot{\mathbf{q}}=\mathbf{J}^{+}\dot{\mathbf{x}}+\mathbf{N}\dot{\mathbf{q}}_{\forall}$。投影这一步的含义要说透:

**本质**:投影后的向量通常无法完成次要任务的“原始意图”,它完成的是“在不干扰主任务的前提下,最接近原始意图的那个运动”。零空间投影的意义不是完美地执行次要任务,而是在完美地执行主任务的前提下(主任务雅可比满秩、模型准确的理想情形下),尽最大努力去近似次要任务。主任务是硬约束,次任务是软目标——搞反了,就会为了次任务牺牲主任务。

括号里的前提不是套话:“低优先级绝不影响高优先级”这句话,只在主任务雅可比满秩、模型准确时严格成立;接近奇异或模型失配时,这份保证会打折扣。

### 两个任务,到 $n$ 个任务

**两任务:副作用与补偿。** 设两个任务 $\dot{\mathbf{x}}_1$(高优先级)与 $\dot{\mathbf{x}}_2$(低优先级),雅可比分别为 $\mathbf{J}_1,\mathbf{J}_2$,$\mathbf{N}_1=\mathbf{I}-\mathbf{J}_1^{+}\mathbf{J}_1$。为保证任务一,解取通解形 $\dot{\mathbf{q}}=\mathbf{J}_1^{+}\dot{\mathbf{x}}_1+\mathbf{N}_1\dot{\mathbf{q}}_{\forall}$,其中 $\dot{\mathbf{q}}_{\forall}$ 是尚未用掉的自由度。现在调它,让 $\dot{\mathbf{q}}$ 尽可能兼顾任务二。把解代入任务二的运动学:

$$
\dot{\mathbf{x}}_2=\mathbf{J}_2\dot{\mathbf{q}}
  =\underbrace{\mathbf{J}_2\mathbf{J}_1^{+}\dot{\mathbf{x}}_1}_{\text{任务一带来的副作用}}
  +\underbrace{\mathbf{J}_2\mathbf{N}_1\dot{\mathbf{q}}_{\forall}}_{\text{可以支配的部分}}.
$$

执行任务一的动作顺带在任务二的坐标上造成了一份运动(副作用项);能支配的只有第二项。让第二项补偿副作用、凑足 $\dot{\mathbf{x}}_2$,按最小范数取 $\dot{\mathbf{q}}_{\forall}=(\mathbf{J}_2\mathbf{N}_1)^{+}(\dot{\mathbf{x}}_2-\mathbf{J}_2\mathbf{J}_1^{+}\dot{\mathbf{x}}_1)$,代回得两任务解

<a id="eq-wbc-two-task"></a>

$$
\dot{\mathbf{q}}
  =\mathbf{J}_1^{+}\dot{\mathbf{x}}_1
  +\mathbf{N}_1\big(\mathbf{J}_2\mathbf{N}_1\big)^{+}\big(\dot{\mathbf{x}}_2-\mathbf{J}_2\mathbf{J}_1^{+}\dot{\mathbf{x}}_1\big). \tag{29.2}
$$

式中 $\mathbf{N}_1(\mathbf{J}_2\mathbf{N}_1)^{+}$ 还能再化简一步——前面的投影其实是多余的:

<a id="der-wbc-maciejewski"></a>

> [!NOTE]
> **推导 29.2.2：Maciejewski–Klein 恒等式 $\mathbf{N}_1(\mathbf{J}_2\mathbf{N}_1)^{+}=(\mathbf{J}_2\mathbf{N}_1)^{+}$**
>
> 正交投影 $\mathbf{N}_1$ 对称($\mathbf{N}_1^\top=\mathbf{N}_1$)且幂等($\mathbf{N}_1^2=\mathbf{N}_1$)。设 $\mathbf{J}_2\mathbf{N}_1$ 行满秩(任务二在任务一的零空间里可实现的情形),则其伪逆有显式 $(\mathbf{J}_2\mathbf{N}_1)^{+}=(\mathbf{J}_2\mathbf{N}_1)^\top\big[(\mathbf{J}_2\mathbf{N}_1)(\mathbf{J}_2\mathbf{N}_1)^\top\big]^{-1}=\mathbf{N}_1\mathbf{J}_2^\top[\cdots]^{-1}$(用对称性把转置摊开)。于是
>
>
> $$
> \mathbf{N}_1(\mathbf{J}_2\mathbf{N}_1)^{+}
>   =\mathbf{N}_1\,\mathbf{N}_1\mathbf{J}_2^\top[\cdots]^{-1}
>   =\mathbf{N}_1\mathbf{J}_2^\top[\cdots]^{-1}
>   =(\mathbf{J}_2\mathbf{N}_1)^{+},
> $$
>
>
> 第二步用幂等性 $\mathbf{N}_1\mathbf{N}_1=\mathbf{N}_1$。直观地说:$(\mathbf{J}_2\mathbf{N}_1)^{+}$ 的输出本来就落在 $\mathbf{N}_1$ 的像里(零空间里),再投一次不会有任何改变。一般(可能降秩)情形的证明见 Maciejewski–Klein 1985 原文。 $\square$

于是 [式 (29.2)](#eq-wbc-two-task) 简化为 $\dot{\mathbf{q}}=\mathbf{J}_1^{+}\dot{\mathbf{x}}_1+(\mathbf{J}_2\mathbf{N}_1)^{+}(\dot{\mathbf{x}}_2-\mathbf{J}_2\mathbf{J}_1^{+}\dot{\mathbf{x}}_1)$。

**$n$ 任务:递推。** 任务多于两个时,把“前面全部任务”打包成一个大任务即可复用同一结构。设 $n$ 个任务按优先级排序(编号越小越高),考虑第 $i$ 个任务时,把前 $i-1$ 个的雅可比堆叠成增广雅可比及其零空间投影

$$
\mathbf{J}^{A}_{i-1}=\begin{bmatrix}\mathbf{J}_1\\ \vdots\\ \mathbf{J}_{i-1}\end{bmatrix},
  \qquad
  \mathbf{N}^{A}_{i-1}=\mathbf{I}-\big(\mathbf{J}^{A}_{i-1}\big)^{+}\mathbf{J}^{A}_{i-1},
$$

$\mathbf{N}^{A}_{i-1}$ 投影出的运动同时不扰动前 $i-1$ 个任务。设 $\dot{\mathbf{q}}_{i-1}$ 已按优先级实现了前 $i-1$ 个任务,则加入第 $i$ 个任务的解沿用“副作用—补偿”结构:

<a id="eq-wbc-recur"></a>

$$
\dot{\mathbf{q}}_i=\dot{\mathbf{q}}_{i-1}
  +\big(\mathbf{J}_i\mathbf{N}^{A}_{i-1}\big)^{+}\big(\dot{\mathbf{x}}_i-\mathbf{J}_i\dot{\mathbf{q}}_{i-1}\big),
  \qquad
  \dot{\mathbf{q}}_1=\mathbf{J}_1^{+}\dot{\mathbf{x}}_1. \tag{29.3}
$$

从 $i=2$ 递推到 $n$,输出 $\dot{\mathbf{q}}_n$ 就是同时按优先级照顾了全部任务的关节速度指令。这套方法叫**零空间投影**(Null-Space Projection,NSP)分层:每一层只在上面所有层留下的零空间里活动,优先级是*严格*的——在雅可比满秩与模型准确的前提下,低层对高层零干扰。

<a id="der-wbc-acc-recur"></a>

> [!NOTE]
> **推导 29.2.2：加速度级递归:同一结构原样上移一阶**
>
> 控制真机最终要的是加速度乃至力矩,把递推上移到加速度级。任务加速度由 $\dot{\mathbf{x}}_i=\mathbf{J}_i\dot{\mathbf{q}}$ 求导:$\ddot{\mathbf{x}}_i=\mathbf{J}_i\ddot{\mathbf{q}}+\dot{\mathbf{J}}_i\dot{\mathbf{q}}$。给定期望任务加速度 $\ddot{\mathbf{x}}_i^{\mathrm{cmd}}$(下节给它的 PD 构造),设 $\ddot{\mathbf{q}}_{i-1}$ 已实现前 $i-1$ 层,试探解 $\ddot{\mathbf{q}}_i=\ddot{\mathbf{q}}_{i-1}+\mathbf{N}^{A}_{i-1}\ddot{\mathbf{q}}_{\forall}$(零空间修正不扰动上层)。代入第 $i$ 层任务:
>
>
> $$
> \ddot{\mathbf{x}}_i^{\mathrm{cmd}}
>   =\mathbf{J}_i\big(\ddot{\mathbf{q}}_{i-1}+\mathbf{N}^{A}_{i-1}\ddot{\mathbf{q}}_{\forall}\big)+\dot{\mathbf{J}}_i\dot{\mathbf{q}}
>   \quad\Longrightarrow\quad
>   \mathbf{J}_i\mathbf{N}^{A}_{i-1}\,\ddot{\mathbf{q}}_{\forall}
>   =\ddot{\mathbf{x}}_i^{\mathrm{cmd}}-\dot{\mathbf{J}}_i\dot{\mathbf{q}}-\mathbf{J}_i\ddot{\mathbf{q}}_{i-1},
> $$
>
>
> 按最小范数解出 $\ddot{\mathbf{q}}_{\forall}$ 并用 Maciejewski–Klein 恒等式吸收前置投影,得
>
>
> <a id="eq-wbc-recur-acc"></a>
>
> $$
> \ddot{\mathbf{q}}_i=\ddot{\mathbf{q}}_{i-1}
>   +\big(\mathbf{J}_i\mathbf{N}^{A}_{i-1}\big)^{+}\big(\ddot{\mathbf{x}}_i^{\mathrm{cmd}}-\dot{\mathbf{J}}_i\dot{\mathbf{q}}-\mathbf{J}_i\ddot{\mathbf{q}}_{i-1}\big). \tag{29.4}
> $$
>
>
> 与速度级 [式 (29.3)](#eq-wbc-recur) 相比只多一处:漂移项 $\dot{\mathbf{J}}_i\dot{\mathbf{q}}$——雅可比自身随位形在变,当前运动即使关节加速度为零也会在任务坐标上产生这份加速度,补偿时必须把它一并扣除。 $\square$

<a id="ins-wbc-osc-special"></a>

> [!TIP]
> **洞见 29.2：[第 22 章](22_操作空间控制.md) 的两级零空间是本节的特例**
>
> 部三操作空间控制末尾的力矩级分层 $\boldsymbol{\tau}=\mathbf{J}_1^\top\mathbf{F}_1+\mathbf{N}_1^\top\boldsymbol{\tau}_0$ 是本节递推在“两级、定基、力矩级”的特例——那里的 $\mathbf{N}$ 是动力学一致投影(以 $\mathbf{M}$ 为度量),本节的 $\mathbf{N}=\mathbf{I}-\mathbf{J}^{+}\mathbf{J}$ 是运动学正交投影(以欧氏范数为度量)。同名不同物:度量不同,投影方向不同,产生的次任务解也不同。哪个度量“对”取决于你在哪一级分配——速度/加速度分配用运动学投影,力矩直接分配用动力学一致投影;下一节的 TSID 把分配统一放在加速度级,用的正是本节这套。

> [!WARNING]
> **练习**
>
> 1.  从 $\min\tfrac12\|\dot{\mathbf{q}}\|^2$ 出发完整走一遍 [29.2.1](#der-wbc-minnorm),并指出哪一步用了行满秩假设。
>
> 2.  两任务解 [式 (29.2)](#eq-wbc-two-task) 中,若任务二与任务一完全冲突($\mathbf{J}_2\mathbf{N}_1=\mathbf{0}$),解退化成什么?这说明 NSP 在冲突时如何处置低优先级任务?
>
> 3.  加速度级递推 [式 (29.4)](#eq-wbc-recur-acc) 比速度级多出的 $\dot{\mathbf{J}}_i\dot{\mathbf{q}}$ 一项,物理上是什么?漏掉它会发生什么?

<a id="sec-wbc-tsid"></a>
## 升到动力学级:全身逆动力学与 TSID
**速度级的三处不够。** 上一节的递推干净利落,但拿它去控一台真实的四足或人形,会在三处碰壁。其一,它输出的是关节速度或加速度,*不出力矩、更不出接触力*——真机的电机吃力矩,脚下的地面反力更是平衡的命脉,纯运动学分配对它们只字未提。其二,它*不吃不等式*——摩擦锥、力矩上限、关节限位都是不等式约束,零空间投影的解析框架没有位置安放它们。其三,也是最根本的:*浮基欠驱动不在这套纯运动学的世界里*——躯干那六个自由度没有电机,能不能动、怎么动,是由动力学(接触力经过质量矩阵)决定的,速度级分配根本看不见这层物理。三处合起来,指向同一个升级:把分配从运动学搬进*动力学*,在完整动力学方程上做优化。

**浮动基座的关节空间。** 第一步是把浮基机器人纳入关节空间的语言。以四足为例:它可以看成四条三自由度的腿装在一具躯干上,但躯干本身是世界系下的六自由度刚体——只用 $12$ 个关节角描述不了整机位形。标准做法是在世界系与躯干之间虚设一个*六自由度虚拟关节*(无实体、无电机),于是广义坐标成为

$$
\mathbf{q}=\begin{bmatrix}\mathbf{q}_b\\ \mathbf{q}_j\end{bmatrix},
$$

$\mathbf{q}_b$ 是浮基位姿(位置与姿态)、$\mathbf{q}_j$ 是 $n$ 个实体关节;四足 $n=12$,广义速度共 $6+12=18$ 维。记号上本章沿部二约定:广义速度写 $\mathbf{v}\in\mathbb{R}^{n_v}$、广义加速度写 $\dot{\mathbf{v}}$,不写 $\ddot{\mathbf{q}}$——浮基的位形维数与速度维数不同(姿态在流形上,[式 (15.1)](15_浮动基与约束动力学.md#eq-fb-nqnv)),定基是 $\mathbf{v}=\dot{\mathbf{q}}$ 的特例。

**完整动力学作硬等式。** 浮基多体的运动方程由部二交付([式 (15.2)](15_浮动基与约束动力学.md#eq-fb-eom),就地重述):

<a id="eq-wbc-eom"></a>

$$
\mathbf{M}(\mathbf{q})\dot{\mathbf{v}}+\mathbf{h}(\mathbf{q},\mathbf{v})
  =\mathbf{S}^\top\boldsymbol{\tau}+\mathbf{J}_c^\top\boldsymbol{\lambda},
  \qquad
  \mathbf{S}=[\,\mathbf{0}_{n\times6}\ \ \mathbf{I}_n\,], \tag{29.5}
$$

$\mathbf{M}\succ0$ 是质量阵,$\mathbf{h}$ 是科氏、离心与重力的合并偏置项(重力已在内,勿再另加),$\mathbf{J}_c$ 是全部支撑接触点堆叠的接触雅可比,$\boldsymbol{\lambda}$ 是堆叠的接触力。选择阵 $\mathbf{S}$ 前六列为零:没有任何电机能直接对浮基施力([洞见 15.2](15_浮动基与约束动力学.md#ins-fb-underactuation))。这六个零就是上一节第三处“不够”的数学面孔,也决定了一件事——**接触力 $\boldsymbol{\lambda}$ 不是外部扰动,而是与 $\boldsymbol{\tau}$ 平起平坐的决策变量**:躯干的一切运动都要靠它经 $\mathbf{J}_c^\top$ 生出来。反过来读 [式 (29.5)](#eq-wbc-eom):一旦 $(\dot{\mathbf{v}},\boldsymbol{\lambda})$ 协调妥当,关节力矩由后 $n$ 行唯一反解,

<a id="eq-wbc-tau-solve"></a>

$$
\boldsymbol{\tau}=\mathbf{S}\big(\mathbf{M}\dot{\mathbf{v}}+\mathbf{h}-\mathbf{J}_c^\top\boldsymbol{\lambda}\big), \tag{29.6}
$$

而前六行退化为对 $(\dot{\mathbf{v}},\boldsymbol{\lambda})$ 的一条等式约束——浮基那六行必须靠接触力与惯性自洽。

**任务写成决策变量的仿射式。** 每个任务(末端位姿、躯干姿态、摆动脚、质心……)都活在某个任务坐标 $\mathbf{x}_i$ 上,雅可比 $\dot{\mathbf{x}}_i=\mathbf{J}_i\mathbf{v}$。求导得任务加速度

<a id="eq-wbc-taskacc"></a>

$$
\ddot{\mathbf{x}}_i=\mathbf{J}_i\dot{\mathbf{v}}+\dot{\mathbf{J}}_i\mathbf{v}, \tag{29.7}
$$

它对决策变量 $\dot{\mathbf{v}}$ 是仿射的——这就是全身控制能落成二次规划的根本原因:一切任务都是 $\dot{\mathbf{v}}$ 的线性等式或二次代价。期望任务加速度用前馈加 PD 反馈构造:

<a id="eq-wbc-taskref"></a>

$$
\ddot{\mathbf{x}}_i^{*}
  =\ddot{\mathbf{x}}_i^{\mathrm{ref}}
  +\mathbf{K}_p\,\mathbf{e}_i
  +\mathbf{K}_d\,\dot{\mathbf{e}}_i, \tag{29.8}
$$

其中误差 $\mathbf{e}_i$ 必须按任务空间的几何构造:位置分量用普通差,姿态分量在 $\mathrm{SO}(3)$ 上用对数映射(本卷右扰动约定 $\mathbf{e}_R=\mathrm{Log}(\mathbf{R}^\top\mathbf{R}_d)$,承《数学基础》卷)——两组欧拉角逐元素相减不是姿态误差,大姿态角下会系统性偏、近万向锁处发散。同一根刺还扎在积分侧:优化解出的 $\dot{\mathbf{v}}$ 积回位形时,浮基姿态必须按李群积分(四元数或 $\mathrm{SO}(3)$ 指数映射),不能逐元素累加。位姿住在流形上、速度住在切空间里,误差与积分都得在流形上做。

**组装:任务空间逆动力学。** 把动力学、接触与任务装进同一个优化,就得到**任务空间逆动力学**(Task-Space Inverse Dynamics,TSID) [Del Prete et al., 2016]的标准形。决策变量取

$$
\mathbf{z}=\begin{bmatrix}\dot{\mathbf{v}}\\ \boldsymbol{\lambda}\\ \boldsymbol{\tau}\end{bmatrix},
$$

问题写成

<a id="eq-wbc-tsid-qp"></a>

$$
\boxed{\;
  \min_{\dot{\mathbf{v}},\,\boldsymbol{\lambda},\,\boldsymbol{\tau}}\ \
  \sum_i w_i\big\|\mathbf{J}_i\dot{\mathbf{v}}+\dot{\mathbf{J}}_i\mathbf{v}-\ddot{\mathbf{x}}_i^{*}\big\|^2
  +w_\lambda\big\|\boldsymbol{\lambda}-\boldsymbol{\lambda}_{\mathrm{ref}}\big\|^2
  +w_\tau\|\boldsymbol{\tau}\|^2
  \;} \tag{29.9}
$$

<a id="eq-wbc-tsid-cons"></a>

$$
\begin{align*}
\text{s.t.}\quad
  & \mathbf{M}\dot{\mathbf{v}}+\mathbf{h}=\mathbf{S}^\top\boldsymbol{\tau}+\mathbf{J}_c^\top\boldsymbol{\lambda}
    && (\text{动力学,等式}) \\
& \mathbf{J}_c\dot{\mathbf{v}}=-\dot{\mathbf{J}}_c\mathbf{v}
    && (\text{接触一致,等式}) \\
& \mathbf{U}\boldsymbol{\lambda}\le\mathbf{0},\qquad
    \boldsymbol{\tau}_{\min}\le\boldsymbol{\tau}\le\boldsymbol{\tau}_{\max}
    && (\text{摩擦锥、力矩限,不等式}) \tag{29.10}
\end{align*}
$$

代价是各任务的加权最小二乘,外加两个正则项:$\boldsymbol{\lambda}_{\mathrm{ref}}$ 常来自上游 MPC 的接触力计划(或静态均分),$w_\tau$ 取小值在等价解里挑最省力矩的一个。等式约束是物理规律,必须精确成立;不等式约束是安全边界,不得越过(下一节逐条展开)。[图 29.1](#fig-wbc-qp) 把这个结构一图摊开。

<a id="fig-wbc-qp"></a>

![图 29.1](assets/fig_wbc_qp.svg)

*图 29.1：TSID 二次规划的结构([式 (29.9)](#eq-wbc-tsid-qp)、[式 (29.10)](#eq-wbc-tsid-cons)):任务进代价(软),动力学与接触一致进等式约束(物理必须精确成立),摩擦锥与力矩限进不等式约束(安全边界不得越过)。消去 $\boldsymbol{\tau}$([式 (29.6)](#eq-wbc-tau-solve))即得只含 $[\dot{\mathbf{v}};\boldsymbol{\lambda}]$ 的紧凑形。*

**消元:把 $\boldsymbol{\tau}$ 从决策变量里去掉。** 决策变量留不留 $\boldsymbol{\tau}$,是一处看似等价、实则影响实时成败的建模选择。$(\dot{\mathbf{v}},\boldsymbol{\lambda})$ 一定,$\boldsymbol{\tau}$ 已由 [式 (29.6)](#eq-wbc-tau-solve) 唯一确定,可以从优化里消去:只留 $[\dot{\mathbf{v}};\boldsymbol{\lambda}]$,把浮基前六行作等式约束、力矩限写成 $(\dot{\mathbf{v}},\boldsymbol{\lambda})$ 的线性不等式 $\boldsymbol{\tau}_{\min}\le\mathbf{S}(\mathbf{M}\dot{\mathbf{v}}+\mathbf{h}-\mathbf{J}_c^\top\boldsymbol{\lambda})\le\boldsymbol{\tau}_{\max}$。对一台四足,完整形约 $42$ 维($18+12+12$)、消元后约 $30$ 维;QP 求解时间随维数超线性增长,这一差距在千赫兹的控制拍里常常就是“跑得动”与“跑不动”的分界。工程经验,非定理,但反复出现:好的数学建模直接换来实时性能。

<a id="ins-wbc-kkt-dynamics"></a>

> [!TIP]
> **洞见 29.3：只留等式时,TSID 的 KKT 系统就是约束动力学的鞍点系统**
>
> 把 [式 (29.9)](#eq-wbc-tsid-qp) 剥到只剩等式(去掉不等式、任务作等式),它的 KKT 一阶条件恰好复现部二的约束前向动力学鞍点系统([式 (15.15)](15_浮动基与约束动力学.md#eq-fb-kkt)):接触约束的拉格朗日乘子正是接触力 $\boldsymbol{\lambda}$,消去 $\boldsymbol{\lambda}$ 时出现的 $\mathbf{J}_c\mathbf{M}^{-1}\mathbf{J}_c^\top$ 正是那里的 Delassus 算子([定理 15.3](15_浮动基与约束动力学.md#thm-fb-schur)),其逆又与操作空间惯量 $\boldsymbol{\Lambda}$([式 (22.12)](22_操作空间控制.md#eq-osc-Lambda))同构。“在约束流形上解动力学”“把加速度投影到接触零空间”“最小化任务残差的等式 QP”是同一件事的三种写法。全身控制真正超出经典约束动力学的,只是那排不等式——摩擦锥与力矩限——它们没有闭式解,这就是 WBC 非用数值优化不可的根由。

> [!WARNING]
> **练习**
>
> 1.  速度级 NSP 的三处不够各是什么?TSID 的哪个结构元素分别回应了它们?
>
> 2.  为什么接触力在浮基 WBC 里必须当决策变量、而不能当已知外力?从 [式 (29.5)](#eq-wbc-eom) 的前六行说明。
>
> 3.  完成消元推导:把 $\boldsymbol{\tau}$ 从 [式 (29.9)](#eq-wbc-tsid-qp) 消去后,等式约束与力矩限各变成什么形式?

<a id="sec-wbc-constraints"></a>
## 约束:哪些必须硬,哪些留软
TSID 的骨架立住了,本节把约束逐条落实:每一条从哪里来、写成什么形式、为什么有的必须硬、有的必须软。

**接触一致:不滑、不离、不穿。** 支撑脚“钉在地上”在保持相是双边约束 $\mathbf{J}_c\mathbf{v}=\mathbf{0}$,对时间求导得加速度级的**接触一致约束**([式 (16.9)](16_接触与碰撞动力学.md#eq-contact-accel-constraint),重述):

<a id="eq-wbc-contact"></a>

$$
\mathbf{J}_c\dot{\mathbf{v}}+\dot{\mathbf{J}}_c\mathbf{v}=\mathbf{0}
  \quad\Longleftrightarrow\quad
  \mathbf{J}_c\dot{\mathbf{v}}=-\dot{\mathbf{J}}_c\mathbf{v}. \tag{29.11}
$$

漂移项 $\dot{\mathbf{J}}_c\mathbf{v}$ 与 [式 (29.4)](#eq-wbc-recur-acc) 里的同源,漏掉它,仿真里支撑脚会缓慢滑移。“不打滑”则是接触力侧的摩擦锥([式 (16.4)](16_接触与碰撞动力学.md#eq-contact-friction-cone))$\|\mathbf{f}_t\|\le\mu f_n$、$f_n\ge0$;二阶锥进不了 QP,用线性化棱锥([式 (16.5)](16_接触与碰撞动力学.md#eq-contact-cone-linear))近似成一组线性不等式 $\mathbf{U}\boldsymbol{\lambda}\le\mathbf{0}$。

**执行器限位:经动力学写成线性式。** 力矩限 $\boldsymbol{\tau}_{\min}\le\boldsymbol{\tau}\le\boldsymbol{\tau}_{\max}$ 若 $\boldsymbol{\tau}$ 在决策变量里就是简单的箱形约束;消元后经 [式 (29.6)](#eq-wbc-tau-solve) 化成 $(\dot{\mathbf{v}},\boldsymbol{\lambda})$ 的线性不等式。工程上两处细节值得记下(HyQ 液压四足的实机做法):其一,若关节经连杆机构传动,力矩上限随关节位置非线性变化,界须每个控制拍重算;其二,关节位置限位可以折算成加速度界——按“在 $\Delta t$ 内以零速抵达限位”的减速需求给 $\ddot{\mathbf{q}}_{j}$ 开界,同样逐拍更新。位置界直接写就是 $\mathbf{q}_{\min}\le\mathbf{q}+\Delta t\,\mathbf{v}+\tfrac12\Delta t^2\dot{\mathbf{v}}\le\mathbf{q}_{\max}$ 的一步前瞻式。

**硬与软的分界,以及松弛。** 把全部约束一律设成硬等式看似最严谨,实际上留下了一处会在最坏时刻发作的隐患:接触切换的瞬间、模型失配的时刻,几条硬约束可能互相冲突,QP 直接*不可行*——控制器在最需要输出的时刻输出无解。分界的原则是:**物理等式与安全边界必须硬**(动力学方程、力矩限——它们被违反的解是物理上不存在或危险的);**运动任务应当软**(写进代价,或配松弛变量)。松弛的标准做法是给允许暂时违反的等式约束配一个松弛量 $\boldsymbol{\epsilon}$:把 $\mathbf{A}_{\mathrm{sw}}\mathbf{z}=\mathbf{b}_{\mathrm{sw}}$(如摆动脚跟踪)替换为

<a id="eq-wbc-slack"></a>

$$
-\boldsymbol{\epsilon}\;\le\;\mathbf{A}_{\mathrm{sw}}\mathbf{z}-\mathbf{b}_{\mathrm{sw}}\;\le\;\boldsymbol{\epsilon},
  \qquad \boldsymbol{\epsilon}\ge\mathbf{0}, \tag{29.12}
$$

$\boldsymbol{\epsilon}$ 进决策变量并在代价里重罚——平时约束近乎精确成立,冲突时刻让出一条生路。哪些配松弛、哪些绝不配,实机上的取舍很有代表性:摆动脚任务配(运动学限位逼近时允许暂时偏离),动力学与力矩限绝不配(物理一致性与执行器安全从不许违反),摩擦锥配不配收益不大——它本已是不等式,天然有裕度。

<a id="subsec-wbc-contact6d"></a>
### 面接触与 $12$ 维顶点力
以上默认点接触:每个接触点三维力。人形的脚掌、装平足的四足是*面*接触,能传完整的六维力旋量,还多出一条新约束——**压力中心**(Center of Pressure,CoP;平地上即 ZMP)必须落在脚掌范围内,否则脚沿边线翻转。直接拿六维力旋量 $\mathbf{w}=[\mathbf{m};\mathbf{f}]$ 当决策变量会碰到几处麻烦,但*不*在 CoP 这一条上——这一点要先澄清,否则容易记成一个假的理由。CoP 约束写出来确实带除法,$-l_x\le -m_y/f_z\le l_x$;可支撑期 $f_z>0$,两边同乘 $f_z$ 不改变不等号方向,当场化成对 $(m_y,f_z)$ 的一对线性不等式 $-l_x f_z\le -m_y\le l_x f_z$(另一轴同理)。*含除法不等于非线性*:分母定号时,清分母就是一次等价改写。真正难办的是另外两条。其一,库仑摩擦 $\sqrt{f_x^2+f_y^2}\le\mu f_z$ 是二阶锥,清不掉根号。其二,脚不绕法向打转,还要一条*绕轴*力矩界;它同时取决于 $f_z$、脚掌尺寸与压力在脚掌上的分布,写不成 $\mathbf{w}$ 六个分量的一组简单线性不等式。于是走六维旋量这条路,三类约束要各做各的处理。巧解是换参数化:矩形脚掌四个顶点 $\mathbf{p}_1,\dots,\mathbf{p}_4$ 各配一个三维力 $\mathbf{f}_i$,堆叠成 $\mathbf{f}_{12}\in\mathbb{R}^{12}$,经*力生成矩阵*线性合成力旋量:

<a id="eq-wbc-G"></a>

$$
\mathbf{w}=\mathbf{G}\,\mathbf{f}_{12},
  \qquad
  \mathbf{G}=\begin{bmatrix}
  [\mathbf{p}_1]_\times & [\mathbf{p}_2]_\times & [\mathbf{p}_3]_\times & [\mathbf{p}_4]_\times\\[2pt]
  \mathbf{I}_3 & \mathbf{I}_3 & \mathbf{I}_3 & \mathbf{I}_3
  \end{bmatrix}\in\mathbb{R}^{6\times12}. \tag{29.13}
$$

每个顶点力各守自己的线性化摩擦锥与法向非负,全部约束线性——而 CoP 约束消失了,因为它被下面的事实自动保证:

<a id="thm-wbc-zmp-cvx"></a>

> [!WARNING]
> **定理 29.1：顶点法向非负 $\Rightarrow$ CoP 落在脚掌凸包内**
>
> 设四个顶点力的法向分量 $f_{i,z}\ge0$ 且 $\sum_i f_{i,z}>0$,则合成力旋量的压力中心
>
>
> $$
> \mathbf{p}_{\mathrm{CoP}}=\frac{\sum_i f_{i,z}\,\mathbf{p}_i}{\sum_i f_{i,z}}
> $$
>
>
> 是四个顶点的凸组合,故落在脚掌(顶点凸包)内。

> [!NOTE]
> **证明**
>
> 权重 $w_i=f_{i,z}/\sum_j f_{j,z}$ 非负且和为一,$\mathbf{p}_{\mathrm{CoP}}=\sum_i w_i\mathbf{p}_i$ 按定义是凸组合;凸组合落在顶点凸包内。(CoP 的水平坐标由法向力对脚掌平面的矩定义,与此式一致。)

<a id="ins-wbc-12d"></a>

> [!TIP]
> **洞见 29.4：$12$ 维顶点力不是更精的力模型,而是把非线性约束线性化的参数化**
>
> 物理上脚掌传的还是那一个六维力旋量,顶点分解甚至不唯一($12$ 维参数化一个 $6$ 维对象,有 $6$ 维内部冗余)。这一步的价值全在约束的形状:上面那三类形状各异的约束(二阶锥的摩擦、写不成简单线性式的绕轴力矩界、CoP 落在脚掌内),换参数化后由*同一组*逐顶点约束一并管住——每个顶点各配一副线性化摩擦棱锥加 $f_{i,z}\ge0$,全是线性不等式,QP 直接可解,CoP 那一条则由 [定理 29.1](#thm-wbc-zmp-cvx) 自动成立。
>
> 这里的“不丢约束”要说到位,因为它有两层、强度不同。第一层是精确的:刚性平面接触在库仑摩擦下能传出的全部力旋量,恰好等于各顶点力在各自*圆*锥内所生成力旋量的凸包——顶点分解这一步本身不引入任何保守性。第二层才是近似:把每个顶点的圆锥换成棱锥([式 (16.5)](16_接触与碰撞动力学.md#eq-contact-cone-linear))会内缩一点点可行集,这是线性化的老账,与顶点参数化无关,点接触那一节已经付过一次。它与消元瘦形是同一课的两面——建模选择决定问题类别,问题类别决定实时性。

### 刚性支撑的边界:软接触一致

接触一致约束 [式 (29.11)](#eq-wbc-contact) 有一个静默前提:地面无穷刚,支撑脚一旦踩下就绝对不动。硬地上这近似很好;踩上草地、沙地、泡沫垫,脚在持续下陷与回弹,$\mathbf{J}_c\dot{\mathbf{v}}=-\dot{\mathbf{J}}_c\mathbf{v}$ 就成了一条对物理撒谎的约束——控制器坚持“脚不动”,真实的脚却在动,接触力估计与任务分配一起失真,实机表现为软地上步态发飘、接触瞬间力尖峰。修法是把地形柔性写进模型:用 Kelvin–Voigt 模型(法向与切向的线性弹簧加阻尼)描述软接触,

$$
\boldsymbol{\lambda}
  =\mathbf{K}_{\mathrm{st}}\big(\mathbf{x}_{\mathrm{td}}-\mathbf{x}_{\mathrm{st}}\big)-\mathbf{D}_{\mathrm{st}}\mathbf{v}_{\mathrm{st}},
$$

$\mathbf{x}_{\mathrm{td}}$ 是触地点位置、$\mathbf{x}_{\mathrm{st}},\mathbf{v}_{\mathrm{st}}$ 是支撑脚当前位置与速度,括号即穿透量。把这条接触动力学当作一条*支撑任务*写进 QP(代替刚性等式),并引入期望穿透量 $\boldsymbol{\epsilon}$ 作附加决策变量、以一致性等式 $\ddot{\boldsymbol{\epsilon}}=-\dot{\mathbf{v}}_{\mathrm{st}}$ 与非负约束把它和接触加速度绑定,就得到*软接触一致*的 WBC:地形刚度 $\mathbf{K}_{\mathrm{st}},\mathbf{D}_{\mathrm{st}}$ 在线估计,同一控制器硬地软地都对。细节属足式落地章;这里要带走的是方法论——*约束描述的是对环境的假设,环境变了,约束要跟着改*,硬编码的刚性假设正是这类控制器在软地上失效的根子。

> [!WARNING]
> **练习**
>
> 1.  哪些约束绝不能配松弛变量?说出物理理由。
>
> 2.  证明 [式 (29.13)](#eq-wbc-G) 的 $\mathbf{G}$ 行满秩(提示:四顶点不共线),并解释 $12$ 维参数化的 $6$ 维内部冗余对应什么物理自由度。
>
> 3.  刚性接触一致约束在软地上错在哪一步?软接触一致把它替换成了什么?

<a id="sec-wbc-hqp"></a>
## 三种任务组织:加权、分层、投影
任务与约束都齐了,还剩一个结构性问题:多个任务之间的优先关系用什么机制编码。三条路线,各有代价。

[第 29.2 节](#sec-wbc-nullspace) 的零空间投影在数学上干净、存在解析解、算得快,但它有两处天生的硬伤。其一,优先级是*死*的:不同优先级的任务绝不妥协,高优先级任务把自由度用尽时,低优先级任务就完全失败——哪怕高层松一毫米就能让低层好一大截,NSP 也不许。其二,它*无法处理不等式约束*:摩擦锥、力矩限没有位置可放。于是现代控制器转向优化形——把整个问题交给约束优化求解器,让它一次性找到各方妥协的解。

**加权 QP:软优先级。** 最直接的优化形把全部 $n$ 个任务的残差合成一个加权最小二乘(即 [式 (29.9)](#eq-wbc-tsid-qp) 的代价结构):

<a id="eq-wbc-wqp"></a>

$$
\min_{\mathbf{z}}\ \sum_{i=1}^{n} w_i\,\big\|\mathbf{A}_i\mathbf{z}-\mathbf{b}_i\big\|^2
  \qquad\text{s.t.}\quad \text{等式与不等式约束}, \tag{29.14}
$$

权重 $w_i$ 表达轻重,这就是**加权二次规划**(Weighted QP,WQP)。它实现简单、只解一次 QP,且任务之间*会*妥协——高优先级让出一点点换低优先级大幅改善,求解器做得到。代价是优先级不再严格:一个低权重任务,若它的雅可比范数大或瞬时误差大,仍可能在合成代价里占据可观份额、污染高权重任务的执行;权重与量纲还需仔细整定。

**分层 QP:严格优先级加不等式。** 想同时要 NSP 的严格性与优化形的不等式处理能力,就把 QP 级联起来:按优先级顺序逐层求解,第 $k$ 层在“保持前面各层已达最优”的约束下优化自己。记第 $k$ 层的任务为 $\mathbf{A}_k\mathbf{z}=\mathbf{b}_k$、前面各层的最优残差为 $\mathbf{r}_1^*,\dots,\mathbf{r}_{k-1}^*$,则第 $k$ 层问题是

<a id="eq-wbc-hqp-level"></a>

$$
\min_{\mathbf{z},\,\mathbf{r}_k}\ \|\mathbf{r}_k\|^2
  \qquad\text{s.t.}\quad
  \mathbf{A}_k\mathbf{z}-\mathbf{b}_k=\mathbf{r}_k,
  \qquad
  \mathbf{A}_j\mathbf{z}-\mathbf{b}_j=\mathbf{r}_j^{*}\ (j<k),
  \qquad
  \text{不等式约束}, \tag{29.15}
$$

这就是**分层二次规划**(Hierarchical QP,HQP) [Escande et al., 2014; Bellicoso et al., 2016]。低层只能在高层解集的内部活动——严格词典序优先级;每一层都是 QP,不等式约束全程在场。实现上可以逐层显式构造上层解集的零空间基底并在其中参数化下一层(零空间级联:$\mathbf{Z}_{k}=\mathbf{Z}_{k-1}\cdot\mathrm{kernel}(\mathbf{A}_k\mathbf{Z}_{k-1})$ 递归收窄可行子空间),也可以把各层松弛变量拼进单个 QP 分批求解。代价是要连续解多个 QP,实现与耗时都更重。

<a id="fig-wbc-hqp"></a>

![图 29.2](assets/fig_wbc_hqp.svg)

*图 29.2：HQP 级联求解的结构([式 (29.15)](#eq-wbc-hqp-level)):按优先级逐层求解,低层在高层最优解集内部活动,严格词典序;不等式约束每层都在场。一个典型人形任务栈自上而下。*

三种组织方式的优先级强度、能否处理不等式、求解代价与适用场合汇总如下。

<a id="tab-wbc-spectrum"></a>

*表 29.2：三种任务组织方式的对照*

| 方法           | 优先级     | 不等式   | 求解          | 典型场合                    |
|:---------------|:-----------|:---------|:--------------|:----------------------------|
| NSP 零空间投影 | 严格       | 难以处理 | 解析递推,最快 | 任务少、约束简单;分析与教学 |
| WQP 加权 QP    | 软(可妥协) | 原生支持 | 单个 QP       | 实时四足的主流选择          |
| HQP 分层 QP    | 严格       | 原生支持 | 级联多个 QP   | 人形、多接触、任务冲突显著  |

<a id="ins-wbc-equivalence"></a>

> [!TIP]
> **洞见 29.5：任务不冲突时三法殊途同归,冲突时才见分野**
>
> 若所有任务同时可实现(可行集非空、互不争抢),NSP、WQP、HQP 在*任务输出*上一致——所有任务残差都归零,机器人做出的动作在任务坐标里看不出区别。要注意这句话管到哪一层:一致的是任务输出,不是决策变量本身。任务全部满足之后,零空间里仍有 $n_v-\sum_i M_i$ 维自由度没被任何任务用掉,这部分由各方法自己的余项定——NSP 由逐层最小范数定,WQP 由 $w_\tau\|\boldsymbol{\tau}\|^2$ 一类正则项定,HQP 由最低那一层的最小范数定;三者选出的 $\dot{\mathbf{v}}$ 与 $\boldsymbol{\lambda}$ 可以逐分量不同,只是差别全落在任务看不见的方向上。三者的差别只在*冲突*发生时才显在任务输出上:NSP 与 HQP 严格保高层、牺牲低层(HQP 还能在不等式内寻找余地),WQP 按权重摊派损失、谁都让一点。所以选型问题其实是:这台机器人这组任务,冲突时你要“铁律”还是要“商量”?平衡凌驾一切的场合(人形抗扰)要铁律;任务量纲相近、都能让一让的场合(四足常态行走)要商量,还省求解时间。今天的实机主力是优化形(WQP 与 HQP),NSP 是它们的解析地基与“任务不冲突时”的退化特例——但它教会我们的零空间几何,正是理解 HQP 每一层在干什么的语言。

> [!WARNING]
> **练习**
>
> 1.  WQP 的“低权任务污染高权任务”具体机制是什么?从合成代价的梯度说明为什么大雅可比范数会放大低权任务的影响。
>
> 2.  写出三层 HQP 的求解流程,指出第三层求解时哪些量被冻结、以什么形式冻结。
>
> 3.  一台四足常态 trot 与一台人形被侧向猛推,各选哪种组织方式?用 [洞见 29.5](#ins-wbc-equivalence) 的判据说明。

<a id="sec-wbc-passivity"></a>
## WBC 作为控制器:阻抗退化与无源性
到此为止,WBC 是一台“每拍解一次优化”的机器。但逐拍最优不等于闭环稳定:每一拍都给出当下最好的力矩,连起来的闭环轨迹会不会振荡、会不会发散?这一节从两个方向回答:向下看,WBC 退化到最简情形时就是我们已知稳定的老朋友;向上看,只要任务按能量的方式设计,整个 WBC 控制器继承力控一族的无源安全性。

<a id="der-wbc-impedance-kkt"></a>

> [!NOTE]
> **推导 29.6：定基、无接触、单任务时,TSID 退化成操作空间逆动力学控制律**
>
> 取 TSID [式 (29.9)](#eq-wbc-tsid-qp) 的四个退化条件:定基($\mathbf{S}=\mathbf{I}$)、无接触($\boldsymbol{\lambda}$ 项消失)、单任务、力矩正则趋零($w_\tau\to0$)。问题化为
>
>
> $$
> \min_{\dot{\mathbf{v}},\boldsymbol{\tau}}\ \big\|\mathbf{J}\dot{\mathbf{v}}+\dot{\mathbf{J}}\mathbf{v}-\ddot{\mathbf{x}}^{*}\big\|^2
>   \qquad\text{s.t.}\qquad
>   \mathbf{M}\dot{\mathbf{v}}+\mathbf{h}=\boldsymbol{\tau}.
> $$
>
>
> 拉格朗日函数 $L=\|\mathbf{J}\dot{\mathbf{v}}+\dot{\mathbf{J}}\mathbf{v}-\ddot{\mathbf{x}}^{*}\|^2+\boldsymbol{\ell}^\top(\mathbf{M}\dot{\mathbf{v}}+\mathbf{h}-\boldsymbol{\tau})$。对 $\boldsymbol{\tau}$ 求稳态:$\nabla_{\boldsymbol{\tau}}L=-\boldsymbol{\ell}=\mathbf{0}$,乘子为零——力矩不受限时动力学约束“不出力”,因为任何 $\dot{\mathbf{v}}$ 都能由某个 $\boldsymbol{\tau}$ 实现。对 $\dot{\mathbf{v}}$ 求稳态并代入 $\boldsymbol{\ell}=\mathbf{0}$:$\mathbf{J}^\top(\mathbf{J}\dot{\mathbf{v}}+\dot{\mathbf{J}}\mathbf{v}-\ddot{\mathbf{x}}^{*})=\mathbf{0}$,即任务残差落在 $\mathbf{J}^\top$ 的零空间。行满秩时残差可以精确归零,解集为 $\{\dot{\mathbf{v}}:\mathbf{J}\dot{\mathbf{v}}=\ddot{\mathbf{x}}^{*}-\dot{\mathbf{J}}\mathbf{v}\}$;在解集内代价已为零、无进一步偏好,按惯例取最小范数元(等价于给 $\dot{\mathbf{v}}$ 加一个趋零的正则再取极限),$\dot{\mathbf{v}}=\mathbf{J}^{+}(\ddot{\mathbf{x}}^{*}-\dot{\mathbf{J}}\mathbf{v})$。代回动力学约束:
>
>
> <a id="eq-wbc-kkt-imp"></a>
>
> $$
> \boldsymbol{\tau}
>   =\mathbf{M}\,\mathbf{J}^{+}\big(\ddot{\mathbf{x}}^{*}-\dot{\mathbf{J}}\mathbf{v}\big)+\mathbf{h}. \tag{29.16}
> $$
>
>
> 这正是操作空间的逆动力学控制律:PD 整形的期望任务加速度 [式 (29.8)](#eq-wbc-taskref),经逆动力学落成力矩。 $\square$

这条退化式与*阻抗*控制的关系,要比“同一件事”说得更准一点。阻抗控制规定的是运动与*外力*之间的一条动态关系,形如 $\mathbf{M}_d\ddot{\mathbf{e}}+\mathbf{D}_d\dot{\mathbf{e}}+\mathbf{K}_d\mathbf{e}=-\mathbf{F}_{\mathrm{ext}}$——它必须有一个外力通道。而 [式 (29.16)](#eq-wbc-kkt-imp) 是在“无接触”这个退化条件下得到的,方程里根本没有 $\mathbf{F}_{\mathrm{ext}}$,所以它复现的是*加速度跟踪*那一半。补上最后一步才成为阻抗:把 [式 (29.8)](#eq-wbc-taskref) 的 $\mathbf{K}_p,\mathbf{K}_d$ 读作任务空间的虚拟刚度与阻尼,并让环境力经接触项 $\mathbf{J}_c^\top\boldsymbol{\lambda}$ 重新进入动力学——本节后半把任务按阻抗形式设计、再用能量的语言分析,正是在补这一步。

> [!CAUTION]
> **陷阱：结构同构不等于恒等价:差在度量**
>
> [式 (29.16)](#eq-wbc-kkt-imp) 用的是运动学伪逆 $\mathbf{J}^{+}=\mathbf{J}^\top(\mathbf{J}\mathbf{J}^\top)^{-1}$(最小关节加速度范数),而操作空间控制律用动力学一致逆 $\bar{\mathbf{J}}=\mathbf{M}^{-1}\mathbf{J}^\top\boldsymbol{\Lambda}$([式 (22.21)](22_操作空间控制.md#eq-osc-jbar),最小动能度量)——只有当 QP 代价以 $\mathbf{M}$ 加权时二者才重合([洞见 22.6](22_操作空间控制.md#ins-osc-consistent-vs-mp) 的老对手在优化语言里的重现)。加上真实 WBC 有力矩正则、不等式有效集、接触力变量,故只能有节制地说:二者*结构同构、在特定度量下重合*,不能说“WBC 就是阻抗控制”。代价用什么度量,决定你复现的是哪条控制律。

**无源性:把任务设计成阻抗形。** 更进一步的问题是与*环境*的交互安全:机器人推到未知的墙、被人拽住,闭环还稳吗?力控一章给过答案:无源性:若控制器到机器人的映射存在有下界的储能函数 $V$,且 $\dot{V}$ 不超过供给率(输入输出内积),则控制器无源;无源的机器人、无源的环境与无源的控制器互联,整体无源,交互不产生能量、不失稳。全身控制可以继承这份性质,条件是把任务按*阻抗*的方式设计。以四足的实机方案为例:躯干任务不直接指定加速度,而是指定一个期望的质心力旋量

$$
\mathbf{W}_{\mathrm{com,d}}
  =\underbrace{\mathbf{K}_{\mathrm{com}}\Delta\mathbf{x}_{\mathrm{com}}+\mathbf{D}_{\mathrm{com}}\Delta\mathbf{v}_{\mathrm{com}}}_{\text{笛卡尔阻抗(弹簧加阻尼)}}
  +\underbrace{m\mathbf{g}}_{\text{重力补偿}}
  +\ \text{(前馈项)},
$$

摆动脚任务同样由虚拟弹簧阻尼生成期望力。此时控制器内储的能量有了明确的构成:$V=V_{\mathrm{com}}+V_{\mathrm{sw}}$,即质心虚拟阻抗与重力补偿的势能,加摆动脚虚拟阻抗的势能。沿闭环对时间求导、用速度误差的运动学分解与“期望力落成力矩”的映射逐项整理(假设 QP 可行且运动任务达成、暂不计前馈项、支撑脚不滑),非阻尼各项恰好合成关节侧的一项,得到

$$
\dot{V}
  =\Delta\dot{\mathbf{q}}_j^\top\boldsymbol{\tau}
  -\Delta\mathbf{v}_{\mathrm{com}}^\top\mathbf{D}_{\mathrm{com}}\Delta\mathbf{v}_{\mathrm{com}}
  -\Delta\mathbf{v}_{\mathrm{sw}}^\top\mathbf{D}_{\mathrm{sw}}\Delta\mathbf{v}_{\mathrm{sw}}
  \;\le\;\Delta\dot{\mathbf{q}}_j^\top\boldsymbol{\tau},
$$

右端是一个内积,形状像供给率;阻尼项只耗能不产能;储能函数有下界(正定的虚拟刚度势能加有下界的重力势能)。到此为止都对。但要从这里推出“与环境互联仍稳”,还差一个必须当场说破的条件,否则结论会被放得太大。

**无源互联要求两侧接在同一个物理功率端口上。** 无源系统互联仍无源,这条定理有一个前提常被跳过:两侧要在*同一个*端口上对接,而端口的两个变量必须是功率共轭的一对——它们的内积就是真实流过的功率。机器人与控制器之间的物理端口是 $(\dot{\mathbf{q}}_j,\boldsymbol{\tau})$,功率是 $\dot{\mathbf{q}}_j^\top\boldsymbol{\tau}$。上式右端却是 $\Delta\dot{\mathbf{q}}_j^\top\boldsymbol{\tau}$,用的是速度*误差* $\Delta\dot{\mathbf{q}}_j=\dot{\mathbf{q}}_j^{d}-\dot{\mathbf{q}}_j$。两者相差 $\dot{\mathbf{q}}_j^{d\top}\boldsymbol{\tau}$,即*参考自己送进来的那份功率*。于是分两种情形:

- **参考静止**($\dot{\mathbf{q}}_j^{d}=\mathbf{0}$,如站立平衡、原地抗推)。此时 $\Delta\dot{\mathbf{q}}_j=-\dot{\mathbf{q}}_j$,上式右端就是物理端口的功率(差一个符号约定),无源性论证成立,互联结论可以照用。

- **参考在动**(行走时的摆动脚轨迹、质心参考轨迹)。此时 $V$ 里的虚拟弹簧势能显含时间,求导多出 $\Delta\mathbf{x}_{\mathrm{com}}^\top\mathbf{K}_{\mathrm{com}}\dot{\mathbf{x}}_{\mathrm{com}}^{d}$ 一类的项——它的符号不定,可正可负。参考的运动本身就是一个能量源:把弹簧的一端拽着走,当然可以往系统里注能。此时能断言的不是“绝不被交互激励发散”,而是较弱的一条:*控制器自身不产能*,闭环得到的能量至多是环境与参考两处输入之和。

一个一行的验算能把这件事钉死:取单自由度、无重力、无阻尼($D=0$),弹簧刚度 $k$,参考以恒速走 $q^d=vt$。储能 $V=\tfrac12k(q^d-q)^2$,若机器人被外界锁死不动($\dot q\equiv0$),则 $\dot V=k(q^d-q)v=kv^2t$,随时间无界增长——储能被参考单方面充进来,而“环境”(锁死的墙)完全无源。可见移动参考确实能破坏那句强结论;而令 $v=0$,$\dot V\equiv0$,弱结论仍成立。

所以本节的正确读法是:**把任务写成阻抗形,买到的是“控制器不自己造能量”**;遇上未知环境不失稳这件事,只有在参考静止(调节)时才由无源互联直接担保,跟踪一条运动参考时要另计参考端口的注能。其余假设也要如实记着:QP 必须可行且运动任务达成、前馈项未计入、支撑脚不滑——工程里接触打滑或 QP 不可行的瞬间,连弱结论也暂时失效,靠松弛与回退策略兜底。

> [!WARNING]
> **练习**
>
> 1.  在 [第 29.6 节](#der-wbc-impedance-kkt) 中,动力学约束的乘子为什么是零?若给 $\boldsymbol{\tau}$ 加上箱形限位,这个结论还成立吗?
>
> 2.  无源性证明里阻尼矩阵 $\mathbf{D}$ 扮演什么角色?把 $\mathbf{D}$ 设为零,$\dot{V}$ 变成什么、还能下结论吗?
>
> 3.  为什么“QP 可行且任务达成”是无源性论证的前提?找出推导里用到它的那一步。
>
> 4.  把上面那个单自由度验算改成参考以恒加速度移动($q^d=\tfrac12at^2$、机器人仍被锁死),$\dot V$ 随时间怎么长?据此说明:为什么“环境无源”这一条并不足以担保跟踪运动参考时的闭环不发散。

<a id="sec-wbc-momentum"></a>
## 动量任务:从质心动量矩阵到角动量调节
任务清单里有一类特殊成员:它不属于任何一个身体部位,却直接支配欠驱动那六行。浮基唯一的着力点是接触力,而接触力的*总*效果恰好由质心处的六维动量率刻画([式 (15.10)](15_浮动基与约束动力学.md#eq-fb-momentum-rate),重述;角在前承本卷约定):

<a id="eq-wbc-momrate"></a>

$$
\dot{\mathbf{h}}_G=\begin{bmatrix}\dot{\mathbf{k}}_G\\ \dot{\mathbf{l}}_G\end{bmatrix},
  \qquad
  \dot{\mathbf{k}}_G=\sum_{c}\big[(\mathbf{p}_c-\mathbf{p}_G)\times\mathbf{f}_c+\boldsymbol{\tau}_c\big],
  \qquad
  \dot{\mathbf{l}}_G=m\mathbf{g}+\sum_{c}\mathbf{f}_c, \tag{29.17}
$$

$\mathbf{k}_G$ 是绕质心角动量、$\mathbf{l}_G$ 是线动量;第 $c$ 个接触传出的是一个完整的六维力旋量,$\mathbf{f}_c$ 是它的力、$\boldsymbol{\tau}_c$ 是它绕自身参考点 $\mathbf{p}_c$ 的*自由力矩*([第 29.4.1 节](#subsec-wbc-contact6d) 的 $\mathbf{m}$)。角动量行没有重力项,因为绕质心重力不产生力矩。

$\boldsymbol{\tau}_c$ 这一项不能省,但它在两种接触下强弱不同,值得当场分清:**点接触**(四足足端)传不了力矩,$\boldsymbol{\tau}_c=\mathbf{0}$,角动量行只剩力臂叉乘那一项;**面接触**(人形脚掌、平足)传得了,$\boldsymbol{\tau}_c\neq\mathbf{0}$,而它恰恰是脚掌能把 CoP 在自身范围内挪动的那份能力。用顶点力参数化时两种写法是一回事,可以当场验:把顶点位置写成 $\mathbf{p}_i=\mathbf{p}_c+\mathbf{r}_i$($\mathbf{r}_i$ 是顶点相对脚掌参考点的偏置),则

$$
\sum_i(\mathbf{p}_i-\mathbf{p}_G)\times\mathbf{f}_i
  =(\mathbf{p}_c-\mathbf{p}_G)\times\underbrace{\textstyle\sum_i\mathbf{f}_i}_{=\,\mathbf{f}_c}
  +\underbrace{\textstyle\sum_i\mathbf{r}_i\times\mathbf{f}_i}_{=\,\boldsymbol{\tau}_c},
$$

即“逐顶点算力矩”与“先合成再补自由力矩”给出同一个 $\dot{\mathbf{k}}_G$;点接触时全部 $\mathbf{r}_i=\mathbf{0}$,$\boldsymbol{\tau}_c$ 自动为零。给动量率下指令,等价于给全部接触力旋量的净合成下指令——一个只有六维、却正对着欠驱动六行的杠杆。

**质心动量矩阵。** 关节运动与质心动量之间的精确桥是部二交付的质心动量矩阵(CMM [Orin et al., 2008],[式 (15.7)](15_浮动基与约束动力学.md#eq-fb-cmm),重述):

<a id="eq-wbc-cmm"></a>

$$
\mathbf{h}_G=\mathbf{A}(\mathbf{q})\,\mathbf{v},
  \qquad \mathbf{A}(\mathbf{q})\in\mathbb{R}^{6\times n_v}, \tag{29.18}
$$

$\mathbf{A}$ 只依赖位形。要进 QP,得写成决策变量 $\dot{\mathbf{v}}$ 的仿射式,求导:

<a id="eq-wbc-hGdot"></a>

$$
\dot{\mathbf{h}}_G=\mathbf{A}(\mathbf{q})\,\dot{\mathbf{v}}+\dot{\mathbf{A}}(\mathbf{q},\mathbf{v})\,\mathbf{v}. \tag{29.19}
$$

形状与任务加速度 [式 (29.7)](#eq-wbc-taskacc) 完全相同:$\mathbf{A}$ 就是“动量任务的雅可比”,$\dot{\mathbf{A}}\mathbf{v}$ 是它的漂移项。

**动量任务与角动量调节。** 给定期望动量率 $\dot{\mathbf{h}}_G^{d}$,动量任务就是一条标准任务:$\mathbf{A}\dot{\mathbf{v}}=\dot{\mathbf{h}}_G^{d}-\dot{\mathbf{A}}\mathbf{v}$。它天然按角、线拆成两个可分别赋优先级的子任务。线动量三行就是质心任务——因 $\mathbf{l}_G=m\dot{\mathbf{p}}_G$,期望线动量率取质心 PD 跟踪,“质心走到哪”这件平衡的头等大事直接进任务栈。角动量三行是**角动量任务**:

<a id="eq-wbc-angmom-task"></a>

$$
\boxed{\;
  \mathbf{A}_{\omega}\,\dot{\mathbf{v}}
  =\dot{\mathbf{k}}_G^{\,d}-\dot{\mathbf{A}}_{\omega}\,\mathbf{v}
  \;} \tag{29.20}
$$

($\mathbf{A}_\omega$ 为 CMM 的角动量块。)漂移项不得丢:它是当前运动自身引起的角动量变化率。期望角动量率按平衡意图选取:站立慢走取“泄流”式 $\dot{\mathbf{k}}_G^{d}=-\mathbf{K}_k\mathbf{k}_G$,主动把累积角动量压回零;高动态任务可跟踪一条规划的角动量曲线。

<a id="ins-wbc-angmom"></a>

> [!TIP]
> **洞见 29.6：角动量任务是“甩臂稳身”的控制版;平衡凌驾操作,须靠硬优先级**
>
> 被人从侧面推一把的人形,甩一下手臂就能站稳——甩臂改变了上身的角动量分配,让接触力腾出手来纠正躯干。角动量任务把这个本能写进 QP:期望的 $\dot{\mathbf{k}}_G$ 一下达,求解器自动协调全身关节加速度去产生它。两件事要记牢。其一,它该放*高*优先级:动量率经 [式 (29.17)](#eq-wbc-momrate) 直接等于全部接触力旋量(力与自由力矩)对质心的净效果,控它就是控“摔不摔”。其二,它该用*硬*分层而非软加权:若与“双臂够取重物”同权,臂任务的大雅可比会把加权残差拉向自己、悄悄牺牲角动量精度,躯干无声倾倒直到压力中心越界——这正是 [洞见 29.5](#ins-wbc-equivalence) 里优先级泄漏在人形上最危险的显形。同一套理论在形态间的取舍也在此分野:人形臂长躯干高、扰动下角动量积累极快,动量任务不可省;四足质量紧凑、躯干惯量大,姿态任务常已够用。人形动量控制的完整展开(IHMC 动量 QP、动量与落脚的联合调度)在双足平衡一章兑现,本章只交付这条任务形。

> [!WARNING]
> **练习**
>
> 1.  由 CMM 出发推出角动量任务 [式 (29.20)](#eq-wbc-angmom-task),指出任务雅可比、期望任务加速度与漂移项各是什么。
>
> 2.  “泄流”策略 $\dot{\mathbf{k}}_G^{d}=-\mathbf{K}_k\mathbf{k}_G$ 代入任务式后得到什么?增益 $\mathbf{K}_k$ 大小的代价各是什么?
>
> 3.  为什么人形常需要角动量任务而四足常可省?各说一条结构性理由。

<a id="sec-wbc-interface"></a>
## 接口:与 MPC 的级联
**频率分工。** WBC 不是孤立运行的,它是控制栈里的瞬时层。典型的实机分频:状态估计 $500$–$2000\,\mathrm{Hz}$,MPC $20$–$200\,\mathrm{Hz}$(优化未来的接触模式、参考轨迹与地面反力),WBC $500$–$2000\,\mathrm{Hz}$(在完整动力学与瞬时约束下解当拍力矩)。MPC 管未来、WBC 管当下:MPC 用降阶模型看得远,WBC 用完整模型看得准,两层各干各的擅长。

**软跟踪,不硬绑定。** 上游 MPC 的接触力计划怎么进 WBC?写成硬等式($\boldsymbol{\lambda}=\boldsymbol{\lambda}^{\mathrm{MPC}}$)看似忠实,实则危险:MPC 的降阶模型与 WBC 的完整模型口径不同,MPC 认为可行的力在完整动力学与摩擦锥下未必可行,硬绑定会把上游的模型误差原封不动灌进当拍、甚至直接不可行。标准做法是软跟踪——把 $\|\boldsymbol{\lambda}-\boldsymbol{\lambda}^{\mathrm{MPC}}\|^2$ 写进代价([式 (29.9)](#eq-wbc-tsid-qp) 的 $\boldsymbol{\lambda}_{\mathrm{ref}}$ 项):平时贴着计划走,冲突时刻允许 WBC 按更真实的模型重新分配。最终下发电机的指令通常取

$$
\boldsymbol{\tau}_{\mathrm{cmd}}
  =\boldsymbol{\tau}_{\mathrm{ff}}
  +\mathbf{K}_p(\mathbf{q}_{\mathrm{des}}-\mathbf{q})
  +\mathbf{K}_d(\mathbf{v}_{\mathrm{des}}-\mathbf{v}),
$$

前馈力矩来自 WBC 解,叠加低增益的关节级 PD 兜底。

**一个完整实例:$42$ 维加权 QP。** 把本章的通用形对齐到一套公开的四足全栈实现(legged_control / OCS2 [Farshidian et al.]),各块的着落一目了然。决策变量 $\mathbf{z}=[\dot{\mathbf{v}}(18);\,\boldsymbol{\lambda}(12);\,\boldsymbol{\tau}(12)]$ 共 $42$ 维;硬约束四条——浮基动力学 $[\mathbf{M}\ \ -\mathbf{J}_c^\top\ \ -\mathbf{S}^\top]\mathbf{z}=-\mathbf{h}$($18\times42$)、支撑脚零加速度、力矩限、摩擦棱锥(每支撑足五行不等式);软任务三条——摆动脚跟踪(权重 $100$)、浮基加速度跟踪(权重 $1$)、MPC 接触力跟踪(权重 $0.01$)——堆成单个加权 QP 逐拍求解;可选切换到分层实现(HoQp 零空间级联,[式 (29.15)](#eq-wbc-hqp-level) 的工程形)。两处细节最见分工之实:其一,MPC 侧用平滑摩擦锥($\mu F_z-\sqrt{F_x^2+F_y^2+\varepsilon^2}\ge0$,可微,便于梯度法),WBC 侧用线性化棱锥(QP 原生)——同一物理约束在两层用两种表示,各自迁就求解器;其二,下发关节的位置增益设零、速度增益取小阻尼,跟踪几乎全靠 WBC 前馈力矩——PD 只是安全网,不是主力。

<a id="tab-wbc-interfaces"></a>

*表 29.3：本章交付给下游各章的工具*

| \# | 工具 | 下游用处 |
|:--:|:---|:---|
| 1 | TSID QP 与松弛链([式 (29.9)](#eq-wbc-tsid-qp)、[式 (29.12)](#eq-wbc-slack)) | 整机多模态 MPC([第 30 章](30_整机统一动力学与多模态MPC.md))之下的瞬时跟踪层 |
| 2 | 优先级组织三法([式 (29.3)](#eq-wbc-recur)、[式 (29.14)](#eq-wbc-wqp)、[式 (29.15)](#eq-wbc-hqp-level)) | 足式落地章的任务栈选型与实现 |
| 3 | 动量任务([式 (29.20)](#eq-wbc-angmom-task))与硬优先级判据 | 双足与人形平衡章的角动量调节 |
| 4 | 浮基加附肢统一 QP([式 (29.5)](#eq-wbc-eom)) | 移动操作:底盘与臂当一台浮基多体协调 |

**小结。** 本章把“多个任务抢一副欠驱动的身体”写成了带约束的优化:零空间给了优先级的几何(特解加齐次解,投影即让路),TSID 给了动力学级的标准形(加速度、接触力、力矩同为决策变量,物理作等式、安全作不等式),WQP 与 HQP 给了优先级的两种现代编码,阻抗退化与无源性给了闭环的能量保证,动量任务给了直控欠驱动六行的杠杆。读完本章,你手里多了一台形态无关的全身控制内核;它的上游——那份每拍都在更新的未来计划——从哪里来、怎么把定臂、四足、人形统一在同一个方程下,是下一章的事。

*本章知识与主要公式来源*:递归任务零空间投影与化简参 Siciliano 等 [Siciliano et al., 2009] 与 Maciejewski–Klein 恒等式 [Maciejewski et al., 1985] (四足工程落地参于宪元 [于宪元, 2021]);TSID 标准形与约束集参照 Del Prete 等 [Del Prete et al., 2016];无源性分析与执行器限位实践取自 Fahmi 等的被动性全身控制工作(HyQ) [Fahmi et al., 2019],软接触一致取自其 STANCE 工作 [Fahmi et al., 2020];$42$ 维 QP 实例与两层可行集取自 legged_control 开源栈(OCS2) [Farshidian et al.];分层 QP 理论另见 Bellicoso 等 [Bellicoso et al., 2016]与 Escande 等 [Escande et al., 2014],动量任务另见 Orin–Goswami 的质心动量矩阵 [Orin et al., 2008; Orin et al., 2013]与 IHMC 的动量控制框架 [Koolen et al., 2016]。
