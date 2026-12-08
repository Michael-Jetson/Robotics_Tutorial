<a id="ch-adjoint"></a>
# 第 13 章　变分与伴随视角：4D-Var

> 所属卷：[《状态估计》](README.md) · 批量优化与变分

> [!WARNING]
> **练习：前置自测**
>
> 开始之前，先试答下列问题。若已能流畅作答，可只速读本章的对照表与小结；若卡住，正是本章要为你解决的。答错某题，可按括号指引回看对应处。
>
> 1.  **梯度怎么算**：一条长为 $K$ 步的轨迹，其批量代价只以初值 $\mathbf{x}_0$ 为自由变量（其余状态由动力学决定）。要算这个代价对 $\mathbf{x}_0$ 的梯度，你必须先把"每个观测对 $\mathbf{x}_0$ 的雅可比"这张大矩阵整个拼出来吗？有没有办法*绕过*它？（[第 13.3 节](#sec-adjoint-gn)）
>
> 2.  **同一个还是两个**：气象/海洋界的 4D-Var 与机器人后端的因子图批量优化（[第 12 章](12_批量非线性最小二乘与因子图优化.md)），是两个不同的最优化问题，还是同一个问题的两种写法？（[第 13.2 节](#sec-sc4dvar)、[第 13.5 节](#sec-wc4dvar)）
>
> 3.  **强 vs 弱约束**：把动力学模型当"强约束"和当"弱约束"，落到代价函数上差在哪一项？强约束是弱约束的什么极限？（[第 13.5 节](#sec-wc4dvar)）
>
> 4.  **伴随变量是什么**：4D-Var 里那个"从末端往初端反向积分"的变量 $\boldsymbol{\lambda}_k$，在优化语言里到底是什么？它和高斯牛顿正规方程的右端有什么关系？（[第 13.2 节](#sec-sc4dvar)、[第 13.3 节](#sec-adjoint-gn)）
>
> 5.  **为什么在观测空间解**：当状态维远大于观测维时，表示子方法把一个 $n$ 维的求逆换成 $m$ 维的求逆。这与卡尔曼增益的"测量空间"写法是同一招吗？（[第 13.6 节](#sec-representer)）
>
> *答案线索*：(1) 不必——伴随法一次前向 $+$ 一次反向积分就给出精确梯度，从不拼雅可比（[定理 13.1](#thm-adjoint-grad)）；(2) 同一个——4D-Var 就是 [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP，弱约束版逐项等于它（[定理 13.2](#thm-wc-is-batch)）；(3) 差在*动力学残差*那一项：弱约束把它以 $\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}$ 加权计入代价，强约束令 $\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$（把动力学钉成硬等式）；(4) $\boldsymbol{\lambda}_k$ 是代价对 $\mathbf{x}_k$ 的敏感度（梯度信息），反向积分即把它沿时间往回搬——它沿时间累积出 $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{e}$（$\mathbf{J}=\partial\mathbf{h}/\partial\mathbf{x}_0$），即梯度观测部分的相反数，也就是 GN 正规方程的右端（[定理 13.1](#thm-adjoint-grad)）；(5) 是——都是 Woodbury 恒等式的"状态空间$\leftrightarrow$观测空间"对偶（[第 13.6 节](#sec-representer)）。

## 本章目标

学完本章，你应当能够：

1.  **写出**强约束 4D-Var 问题：把无误差动力学当*等式硬约束*、只以初值（及参数）为控制变量，认出它*就是* [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP 在"动力学残差块被钉为零"下的特例；

2.  **推导**其 Lagrangian 与 Euler–Lagrange 方程，得到一个*前向模型 $+$ 后向伴随模型*的两点边值问题，说清后向传播的伴随变量 $\boldsymbol{\lambda}_k$ 携带的是什么信息；

3.  **掌握伴随法**算梯度：一次前向积分 $+$ 一次伴随反向积分给出整轨迹代价的*精确*梯度，*全程不形成雅可比矩阵*；

4.  **说清显式串联**：伴随法与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 高斯牛顿的*雅可比-向量积*算的是*同一个梯度*，只是不显式成矩阵——它就是反向模式自动微分 / 反传 / 最优控制的协态方程；对"状态维 $\gg$ 观测维"的长窗口，这是数量级的效率差异；

5.  **把**增量式 4D-Var 读成 [第 12 章](12_批量非线性最小二乘与因子图优化.md)/[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的*增量高斯牛顿*（内外循环），并理解控制变量变换即*预条件*；

6.  **推出弱约束 4D-Var**：松开硬约束、许模型误差，动力学残差块以 $\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}$ 重新入代价——它*逐项等于* [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP；强约束是它 $\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$ 的极限；辨析强迫/状态空间/观测空间三种建构；

7.  **点出**表示子方法的观测空间降维思想（$n$ 维求逆 $\to$ $m$ 维求逆，Woodbury 对偶），及 3DVar/OI 作为单时刻 MAP 的地位；

8.  **看清本质收敛**：本章一切方法都在最小化同一条负对数后验，伴随/高斯牛顿/变分只是它的三个名字。

### 本章知识导航

本章给同一个"整轨迹 MAP"添上第三种视角——*变分*。前两部已把它写成因子图上的批量最小二乘（[第 2 章](02_批量最小二乘、递归与因子图.md)）、用高斯牛顿在因子图上求解（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）、并证明了它与递归平滑的会师（[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)）。本章换一个社区（数值天气/海洋预报）发展出的语言——**4D-Var**——重讲同一件事：把动力学当*约束*的变分问题，用*伴随法*算梯度。主线是——**强约束 4D-Var 就是把动力学钉成硬等式的批量 MAP；伴随法是"不形成雅可比"地算出它的梯度；弱约束 4D-Var 松开这条硬约束，就一字不差地回到了 [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP**。

![示意图](assets/fig_4dvar_break_wall.svg)

**推荐路径**：[第 13.1 节](#sec-adjoint-motivation) 立动机——一堵"状态维 $\gg$ 观测维时雅可比拼不起"的墙；[第 13.2 节](#sec-sc4dvar) 是强约束 4D-Var 本体（Lagrangian $\to$ 伴随）；[第 13.3 节](#sec-adjoint-gn) 是全章焊点——伴随 $=$ GN 梯度，配一个可复算的贯穿例；[第 13.4 节](#sec-incremental-4dvar) 把增量式与预条件读成增量 GN；[第 13.5 节](#sec-wc4dvar) 松开硬约束，回到批量 MAP；[第 13.6 节](#sec-representer)、[第 13.7 节](#sec-3dvar) 点到表示子与 3DVar；[第 13.8 节](#sec-essence) 收束为"一架近似的阶梯"。

### 前置知识桥接

本章不另起炉灶，全部搭在本部已建的机器上，读者应先备：[第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP——高斯下"求后验众数 $=$ 最小化加权平方残差"（[定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map)）、其堆叠二次型与正规方程（[式 (2.4)](02_批量最小二乘、递归与因子图.md#eq-batch-quadratic)、[定理 2.1](02_批量最小二乘、递归与因子图.md#thm-normal-eq)）、因子图（[定义 2.1](02_批量最小二乘、递归与因子图.md#def-factor-graph)）与变量消元 $=$ 稀疏分解（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）；[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的高斯牛顿——线性化、正规方程 $(\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J})\delta=-\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{e}$（[定理 12.2](12_批量非线性最小二乘与因子图优化.md#thm-gn)、[式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)）、增量式内外循环（[式 (12.10)](12_批量非线性最小二乘与因子图优化.md#eq-nls)）；[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的整轨迹负对数联合后验代价（[式 (11.2)](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md#eq-ieks-cost)）及滤波$\to$优化谱系（[式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge)）。记号沿用全卷统一约定：状态 $\mathbf{x}_k$、观测 $\mathbf{z}_k$、非线性运动 $\mathbf{f}$ 与观测 $\mathbf{h}$、其雅可比 $\mathbf{F}_k=\partial\mathbf{f}/\partial\mathbf{x}|_{\mathbf{x}_k}$ 与 $\mathbf{H}_k=\partial\mathbf{h}/\partial\mathbf{x}|_{\mathbf{x}_k}$、过程/观测噪声 $\boldsymbol{\Sigma}_{\mathbf{w},k},\boldsymbol{\Sigma}_{\mathbf{v},k}$、先验 $\check{(\cdot)}$ 与后验 $\hat{(\cdot)}$。本章主源为 Evensen 的《数据同化基础》(Data Assimilation Fundamentals，下称 DAF) 第 3–6 章，其"控制向量 $\mathbf{z}$、观测 $\mathbf{d}$、模型 $\mathbf{m}$"等记号已逐一翻译到本卷约定。

<a id="sec-adjoint-motivation"></a>
## 一堵扩展性的墙：状态维 $\gg$ 观测维时，梯度怎么算
到本部为止，我们求整条轨迹的 MAP，靠的都是同一套引擎：把负对数联合后验写成加权最小二乘（[定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map)），线性化，解高斯牛顿正规方程（[式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)）。这套引擎的心脏是*雅可比* $\mathbf{J}$——它一行对应一条残差、一列对应状态向量的一个分量。在因子图 SLAM 里这样做天经地义：状态是几百个位姿加几千个路标，观测是几万条重投影，$\mathbf{J}$ 虽大却*稀疏*，稀疏 Cholesky/Schur 补（[第 12.4 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-gn)，[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）就能拿下。

但换一类问题，这套引擎会撞上一堵墙。设想估计的不是一堆离散路标，而是一条被*动力学*绑住的长轨迹：初值 $\mathbf{x}_0$ 一旦给定，其后 $\mathbf{x}_1,\dots,\mathbf{x}_K$ 就由 $\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})$ 逐步推出。这类问题的"自由变量"只有初值 $\mathbf{x}_0$（维度 $n$），而观测 $\mathbf{z}_{1:K}$ 散布在整个时窗上（总维度 $m$）。数值天气预报就是极端一例：$\mathbf{x}_0$ 是全球大气的初始场，$n$ 高达 $10^8\!\sim\!10^9$；而每个观测 $\mathbf{z}_k$ 对 $\mathbf{x}_0$ 的敏感度，要经由 $k$ 步动力学的*链式*雅可比 $\mathbf{H}_k\mathbf{F}_{k-1}\cdots\mathbf{F}_0$ 才能算出。

> [!CAUTION]
> **陷阱：墙在哪里：显式雅可比的两笔账**
>
> 要对这条轨迹跑高斯牛顿，形式上需要雅可比 $\mathbf{J}$，它第 $k$ 个块行是"观测 $k$ 对初值 $\mathbf{x}_0$ 的敏感度" $\mathbf{J}_k=\mathbf{H}_k\mathbf{F}_{k-1}\cdots\mathbf{F}_0$。这有两笔付不起的账：
>
> - **算不出**：每个 $\mathbf{J}_k$ 都要把一串 $n\times n$ 的切线性算子 $\mathbf{F}_j$ 连乘起来。把整个 $\mathbf{J}$（$m\times n$）拼出来，等价于沿状态空间的*每一个*方向各推一遍动力学——$O(n)$ 次前向积分。$n\!\sim\!10^9$ 时这是天文数字。
>
> - **存不下**：正规方程的近似海森 $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}$ 是 $n\times n$ 稠密阵（动力学把初值的扰动搅遍全场，稀疏性荡然无存）。$n\!\sim\!10^9$ 时，"连世界上最大的超级计算机都存不下"（DAF 语）。

这堵墙逼出一个精确的问题：**能不能不拼出 $\mathbf{J}$、也不存 $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{J}$，就把代价对 $\mathbf{x}_0$ 的*梯度*算出来？** 只要有梯度，共轭梯度、拟牛顿（BFGS）这类*只需梯度、无须海森*的极小化方法（[第 12 章](12_批量非线性最小二乘与因子图优化.md) 已备）就能推进。[第 12 章](12_批量非线性最小二乘与因子图优化.md) 其实已埋下这半句话：正规方程"往往不这样解——因为协方差矩阵太大存不下；取而代之，我们用只返回*矩阵-向量积*的算子"。本章要把这半句补全：**有一个算子，一次前向积分加一次反向积分，就交出整轨迹代价的精确梯度，全程不碰雅可比矩阵**——它叫*伴随法*，而围绕它建起的整套方法，数值天气/海洋预报界叫作 **4D-Var**（四维变分同化：三维空间 $+$ 时间这第四维）。

> [!NOTE]
> **注：同化窗口 $=$ 估计时窗；本章与机器人的接口**
>
> DAF 说的"同化窗口"（assimilation window）就是本卷的*估计时窗*：一段时间内、待用全部观测联合估计的那条轨迹。4D-Var 生于地球科学，但它的骨——*把动力学当约束的整轨迹变分*——正是机器人学里反复出现的结构：轨迹优化与最优控制的*协态/伴随*方程（Pontryagin）、可微仿真里*穿越动力学的反传*、长时窗平滑与连续时间估计。本章只取这副骨，海洋/大气的具体建模（地转平衡、静力平衡等）一律略去；读者可把"大气初始场"替换成"机器人长轨迹的初始状态"，全部推导原样成立。

<a id="sec-sc4dvar"></a>
## 强约束 4D-Var：把动力学当硬约束
先取最干净的设定：动力学*无误差*。这在 DA 里叫"强约束"或"完美模型"约束——由 Sasaki (1970) 引入——意思是：一旦给定初值，整条轨迹就被模型*完全*确定，模型本身不容置疑。于是待估的只有初值（及可能的参数），一切不确定性都归于初值先验与观测噪声。

<a id="sec-sc4dvar-problem"></a>
### 问题：把动力学块作硬约束的批量 MAP
**模型与代价。** 强约束 4D-Var 的系统写作

<a id="eq-sc-model"></a>

$$
\mathbf{x}_0\sim\mathcal{N}(\check{\mathbf{x}}_0,\check{\boldsymbol{\Sigma}}_0),\qquad
  \mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})\ (k=1,\dots,K),\qquad
  \mathbf{z}_k=\mathbf{h}(\mathbf{x}_k)+\mathbf{v}_k,\ \ \mathbf{v}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{v},k}), \tag{13.1}
$$

其中动力学 $\mathbf{f}$ 上*没有*过程噪声项——这正是"强约束"。因每个 $\mathbf{x}_k$ 都由 $\mathbf{x}_0$ 经复合 $\mathbf{f}$ 唯一决定，唯一的控制变量是 $\mathbf{x}_0$。仿 [定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map)，对 [式 (13.1)](#eq-sc-model) 的联合后验取负对数，得只含两项的代价

<a id="eq-sc-cost"></a>

$$
\boxed{\;J(\mathbf{x}_0)=\tfrac12\big\|\mathbf{x}_0-\check{\mathbf{x}}_0\big\|_{\check{\boldsymbol{\Sigma}}_0^{-1}}^2
  +\tfrac12\sum_{k=1}^{K}\big\|\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\big\|_{\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}}^2\;}
  \qquad\text{s.t. }\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1}), \tag{13.2}
$$

其中 $\|\mathbf{a}\|_{\boldsymbol{\Lambda}}^2\triangleq\mathbf{a}^\top\boldsymbol{\Lambda}\mathbf{a}$。这就是数值天气预报里逐日运行的那个代价：第一项是"分析场别离背景场太远"（背景 $\check{\mathbf{x}}_0$ 即先验、$\check{\boldsymbol{\Sigma}}_0$ 即背景误差协方差），第二项是"预报别离观测太远"。

> [!TIP]
> **洞见：强约束 4D-Var $=$ 动力学残差块被钉为零的批量 MAP**
>
> 把 [式 (13.2)](#eq-sc-cost) 与 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的整轨迹代价 [式 (11.2)](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md#eq-ieks-cost)（初始先验 $+$ 观测残差 $+$ 动力学残差三块）并排看：**它们是同一个代价，只差动力学那一块的处置**。[式 (11.2)](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md#eq-ieks-cost) 把动力学残差 $\|\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})\|_{\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}}^2$ 当*软*项计入代价；强约束把它当作*硬等式约束* $\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})$（等价于令 $\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$、权 $\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\!\to\!\infty$，逼动力学残差恒为零）。于是自由变量从整条轨迹 $\mathbf{x}_{0:K}$ 缩成单个初值 $\mathbf{x}_0$。**所以 4D-Var 不是新问题——它就是 [第 2 章](02_批量最小二乘、递归与因子图.md) 那个批量 MAP，只是把动力学从"因子图上的软因子"提升为"硬约束"。**[第 13.5 节](#sec-wc4dvar) 会把这条硬约束再松回去，届时二者一字不差地重合。

**两条路处理约束。** 带等式约束的极小化，有两条标准路。其一是*直接代入*：把 $\mathbf{x}_k=\mathbf{f}(\dots\mathbf{f}(\mathbf{x}_0))$ 代进 [式 (13.2)](#eq-sc-cost)，得只含 $\mathbf{x}_0$ 的无约束代价，再求梯度——但一求梯度就撞上 [第 13.1 节](#sec-adjoint-motivation) 那堵墙：链式法则要连乘 $K$ 个 $\mathbf{F}_j$，正是那张拼不起的雅可比。其二是*拉格朗日乘子*：为每条约束 $\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})$ 配一个乘子 $\boldsymbol{\lambda}_k$，把约束"抬"进目标。表面上这*增加*了未知量（多出 $\boldsymbol{\lambda}_{1:K}$），但正是这条路给出了绕开雅可比的高效解法——下面就走它。

<a id="sec-sc4dvar-lagrangian"></a>
### Lagrangian 与 Euler–Lagrange：前向模型 $+$ 后向伴随模型
把 $\mathbf{x}_0,\dots,\mathbf{x}_K$ 暂时都当作*独立*变量（不再由 $\mathbf{x}_0$ 决定），再用乘子 $\boldsymbol{\lambda}_k$ 强制动力学约束回来，得 Lagrangian

<a id="eq-sc-lagrangian"></a>

$$
\mathcal{L}(\mathbf{x}_{0:K},\boldsymbol{\lambda}_{1:K})
  =\underbrace{\tfrac12\big\|\mathbf{x}_0-\check{\mathbf{x}}_0\big\|_{\check{\boldsymbol{\Sigma}}_0^{-1}}^2
  +\tfrac12\sum_{k=1}^{K}\big\|\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\big\|_{\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}}^2}_{\text{原代价 }J}
  +\sum_{k=1}^{K}\boldsymbol{\lambda}_k^\top\big(\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})\big). \tag{13.3}
$$

最优解处，$\mathcal{L}$ 对每个变量的偏导都为零。逐一算（记观测雅可比 $\mathbf{H}_k=\partial\mathbf{h}/\partial\mathbf{x}|_{\mathbf{x}_k}$、切线性动力学 $\mathbf{F}_k=\partial\mathbf{f}/\partial\mathbf{x}|_{\mathbf{x}_k}$，$\mathbf{F}_k$ 把 $t_k$ 处的扰动映到 $t_{k+1}$）：

*对乘子 $\boldsymbol{\lambda}_k$ 求导* $\Rightarrow$ 还原约束，即**前向模型**

<a id="eq-sc-forward"></a>

$$
\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1}),\qquad k=1,\dots,K. \tag{13.4}
$$

*对中间状态 $\mathbf{x}_k$（$1\le k\le K$）求导* $\Rightarrow$ 一条*反向*递推。观测项贡献 $-\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k))$，第 $k$ 条约束贡献 $\boldsymbol{\lambda}_k$，第 $k{+}1$ 条约束里的 $-\boldsymbol{\lambda}_{k+1}^\top\mathbf{f}(\mathbf{x}_k)$ 贡献 $-\mathbf{F}_k^\top\boldsymbol{\lambda}_{k+1}$。令和为零并移项：

<a id="eq-sc-adjoint"></a>

$$
\boxed{\;\boldsymbol{\lambda}_k=\mathbf{F}_k^\top\boldsymbol{\lambda}_{k+1}
  +\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}\big(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\big)\;},\qquad
  \boldsymbol{\lambda}_{K+1}=\mathbf{0},\quad k=K,\dots,1. \tag{13.5}
$$

这就是**后向伴随模型**。它值得驻足：切线性动力学 $\mathbf{F}_k$ 把扰动从 $t_k$ 送到 $t_{k+1}$（向前）；它的转置 $\mathbf{F}_k^\top$——即*伴随*——做*反向*的事，把向量从 $t_{k+1}$ 送回 $t_k$。所以 [式 (13.5)](#eq-sc-adjoint) 是一趟*从末端 $K$ 往初端 $1$* 的反向积分：每到一个观测时刻 $t_k$，就把"该处的观测残差"作为源项 $\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k))$ 注入（DA 里称"加权观测强迫"，由 Talagrand 与 Courtier 命名），再连同已累积的 $\boldsymbol{\lambda}_{k+1}$ 一起经 $\mathbf{F}_k^\top$ 往回搬。

*对初值 $\mathbf{x}_0$ 求导* $\Rightarrow$ 代价对控制变量的**梯度**。先验项贡献 $\check{\boldsymbol{\Sigma}}_0^{-1}(\mathbf{x}_0-\check{\mathbf{x}}_0)$，第 $1$ 条约束贡献 $-\mathbf{F}_0^\top\boldsymbol{\lambda}_1$。定义一个"伪伴随变量" $\boldsymbol{\lambda}_0\triangleq\mathbf{F}_0^\top\boldsymbol{\lambda}_1$（DAF 的记法），则

<a id="eq-sc-grad"></a>

$$
\nabla_{\mathbf{x}_0}J=\check{\boldsymbol{\Sigma}}_0^{-1}\big(\mathbf{x}_0-\check{\mathbf{x}}_0\big)-\boldsymbol{\lambda}_0
  =\check{\boldsymbol{\Sigma}}_0^{-1}\big(\mathbf{x}_0-\check{\mathbf{x}}_0\big)-\mathbf{F}_0^\top\boldsymbol{\lambda}_1. \tag{13.6}
$$

在*最优解*处这个梯度为零；在*非*最优点处，它*就是*我们要的下降方向所需的梯度。

[式 (13.4)](#eq-sc-forward)、[式 (13.5)](#eq-sc-adjoint)、[式 (13.6)](#eq-sc-grad) 合起来是一个*时间上的两点边值问题*：前向模型带初值条件（在 $t_0$）、伴随模型带末值条件 $\boldsymbol{\lambda}_{K+1}=\mathbf{0}$（在 $t_{K+1}$）。这正是伴随法的全部机理——一趟前向定出轨迹与线性化点，一趟反向把观测信息沿时间搬回初端、凝成梯度。

<a id="algo-sc4dvar"></a>

> [!NOTE]
> **算法 13.1：标准强约束 4D-Var（伴随法梯度 $+$ 外层极小化）**
>
> 输入背景 $\check{\mathbf{x}}_0,\check{\boldsymbol{\Sigma}}_0$、观测 $\mathbf{z}_{1:K}$ 与 $\boldsymbol{\Sigma}_{\mathbf{v},k}$。置 $\mathbf{x}_0\leftarrow\check{\mathbf{x}}_0$。重复：
>
> 1.  **前向积分**：由当前 $\mathbf{x}_0$ 跑 [式 (13.4)](#eq-sc-forward) 得整条轨迹 $\mathbf{x}_{1:K}$，并沿途存下线性化点（供 $\mathbf{F}_k,\mathbf{H}_k$ 用）；顺带算出各观测残差 $\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)$。
>
> 2.  **反向积分**：由 $\boldsymbol{\lambda}_{K+1}=\mathbf{0}$ 起，按 [式 (13.5)](#eq-sc-adjoint) 反向跑伴随模型到 $k=1$，途中在每个观测时刻注入加权观测强迫。
>
> 3.  **取梯度并下降**：由 [式 (13.6)](#eq-sc-grad) 得 $\nabla_{\mathbf{x}_0}J$；用共轭梯度或拟牛顿（BFGS）走一步 $\mathbf{x}_0\leftarrow\mathbf{x}_0-\gamma\,\mathbf{B}\,\nabla_{\mathbf{x}_0}J$。
>
> 直到收敛。（估计参数 $\boldsymbol{\theta}$ 时，只需在 Lagrangian 里对 $\boldsymbol{\theta}$ 再求一次导，多出一条对 $\boldsymbol{\theta}$ 的梯度，与 [式 (13.6)](#eq-sc-grad) 并列，一并交给极小化器。）

> [!NOTE]
> **注：诚实的代价：伴随模型要码、且只降到局部极小**
>
> 伴随法不是免费的。DAF 明确点出两处限制，如实转述：其一，[算法 13.1](#algo-sc4dvar) 需要*切线性模型 $\mathbf{F}_k$ 与伴随模型 $\mathbf{F}_k^\top$* 的代码。对复杂的动力学，手工推导并维护这套代码可能是"相当乃至压倒性的工作量"；实践中借助*伴随编译器*（自动微分工具，见 [第 13.3 节](#sec-adjoint-gn)）能缓解，但*必须拿到模型源码*——对商业"黑箱"模型，伴随法用不上。其二，它是*梯度*下降法，只保证收敛到*局部*极小；强非线性时易陷局部陷阱（与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 高斯牛顿只保证局部最优同源）。此外，标准 4D-Var 不像卡尔曼滤波那样顺带给出分析误差的协方差，也不自动把更新后的误差统计传到下一个同化窗口——工程上常以一个*定常*背景协方差 $\check{\boldsymbol{\Sigma}}_0$ 应对，这也是它与线性高斯部滤波器的一处实质差别。

<a id="sec-adjoint-gn"></a>
## 伴随法与高斯牛顿：算的是同一个梯度
上一节从变分（Lagrangian）出发，得到"前向 $+$ 反向"两趟积分算梯度。本节是全章焊点：证明**这个伴随梯度，与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 高斯牛顿正规方程右端的雅可比-向量积，是同一个量**（正规方程右端写的是它的相反数）——伴随法只是"不显式形成雅可比"地把它算了出来。

<a id="sec-adjoint-jvp"></a>
### 链式法则视角：伴随就是 $\mathbf{J}^\top$ 作用在一个向量上
把强约束代价 [式 (13.2)](#eq-sc-cost) 的动力学约束直接代入，$\mathbf{x}_k$ 是 $\mathbf{x}_0$ 的复合函数，其对初值的敏感度由链式法则给出

<a id="eq-adjoint-Jk"></a>

$$
\frac{\partial\mathbf{x}_k}{\partial\mathbf{x}_0}=\mathbf{F}_{k-1}\mathbf{F}_{k-2}\cdots\mathbf{F}_0,\qquad
  \mathbf{J}_k\triangleq\frac{\partial\,\mathbf{h}(\mathbf{x}_k)}{\partial\mathbf{x}_0}=\mathbf{H}_k\mathbf{F}_{k-1}\cdots\mathbf{F}_0, \tag{13.7}
$$

$\mathbf{J}_k$ 正是"观测 $k$ 对初值 $\mathbf{x}_0$"的那个块行——把它们竖着摞起来就是整条轨迹问题的雅可比 $\mathbf{J}=[\,\mathbf{J}_1^\top\ \cdots\ \mathbf{J}_K^\top\,]^\top$。注意这里的 $\mathbf{J}$ 是*观测模型* $\mathbf{h}$ 对初值的雅可比，而 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 $\mathbf{J}$ 是*残差* $\mathbf{e}=\mathbf{z}-\mathbf{h}$ 的雅可比，两者差一个负号；下面把后者记作 $\mathbf{J}_e=-\mathbf{J}$。于是 [式 (13.2)](#eq-sc-cost) 对 $\mathbf{x}_0$ 的梯度按链式法则为

<a id="eq-adjoint-grad-chain"></a>

$$
\nabla_{\mathbf{x}_0}J=\check{\boldsymbol{\Sigma}}_0^{-1}\big(\mathbf{x}_0-\check{\mathbf{x}}_0\big)
  -\sum_{k=1}^{K}\mathbf{J}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}\big(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\big)
  =\check{\boldsymbol{\Sigma}}_0^{-1}\big(\mathbf{x}_0-\check{\mathbf{x}}_0\big)-\mathbf{J}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{e}, \tag{13.8}
$$

其中 $\mathbf{e}$ 是堆叠的观测残差、$\boldsymbol{\Sigma}_{\mathbf{v}}$ 是块对角观测协方差。**对照 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的高斯牛顿正规方程 [式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)**：其右端 $-\mathbf{J}_e^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{e}$ 也就是 $\mathbf{J}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{e}$，恰是 [式 (13.8)](#eq-adjoint-grad-chain) 观测部分的相反数，也就是那里标注的“梯度的相反数”（先验项同理）。*所以伴随法算的梯度与高斯牛顿右端用到的梯度是同一个量*——它们本就是同一个代价的同一个梯度，只是正规方程习惯把它的相反数写在右端。

分歧只在*怎么算这个 $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{e}$*：

<a id="thm-adjoint-grad"></a>

> [!WARNING]
> **定理 13.1：伴随梯度 $=$ 高斯牛顿的雅可比-向量积，免显式雅可比**
>
> 强约束 4D-Var 的伴随递推 [式 (13.5)](#eq-sc-adjoint) 与梯度式 [式 (13.6)](#eq-sc-grad)，计算的结果*精确等于*链式法则梯度 [式 (13.8)](#eq-adjoint-grad-chain) 的 $-\mathbf{J}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{e}$ 部分——即 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 高斯牛顿正规方程 [式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal) 右端的相反数。二者唯一的差别是*实现*：
>
> - **显式雅可比（GN 的朴素实现）**：先按 [式 (13.7)](#eq-adjoint-Jk) 逐个连乘算出各 $\mathbf{J}_k$、拼成 $\mathbf{J}$，再做 $\mathbf{J}^\top(\cdot)$。拼 $\mathbf{J}$ 需沿状态空间每个方向各推一遍切线性模型，约 $O(n)$ 次前向积分。
>
> - **伴随（4D-Var 的实现）**：一次前向积分定线性化点，一次反向积分 [式 (13.5)](#eq-sc-adjoint) 直接给出 $\mathbf{J}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{e}$，*从不形成 $\mathbf{J}$*。反向那趟把转置链 $\mathbf{F}_0^\top\mathbf{F}_1^\top\cdots$ 作用在*一个*向量上，代价与一次前向积分同阶，*与 $n$ 无关*。

> [!NOTE]
> **证明：提要**
>
> 把伴随递推 [式 (13.5)](#eq-sc-adjoint) 展开：$\boldsymbol{\lambda}_1=\sum_{k\ge1}\big(\mathbf{F}_1^\top\cdots\mathbf{F}_{k-1}^\top\big)\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k))$，其中系数 $\mathbf{F}_1^\top\cdots\mathbf{F}_{k-1}^\top=(\partial\mathbf{x}_k/\partial\mathbf{x}_1)^\top$。故 $\mathbf{F}_0^\top\boldsymbol{\lambda}_1=\sum_{k\ge1}(\partial\mathbf{x}_k/\partial\mathbf{x}_0)^\top\mathbf{H}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k))=\sum_k\mathbf{J}_k^\top\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}(\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k))=\mathbf{J}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{e}$。代回 [式 (13.6)](#eq-sc-grad) 即得 [式 (13.8)](#eq-adjoint-grad-chain)。全过程只用到 $\mathbf{F}_k^\top$ *乘向量*，从未把任何 $\mathbf{F}_k$ 连乘成矩阵。0200END

> [!TIP]
> **洞见：这就是反向模式自动微分 / 反传 / 协态**
>
> [定理 13.1](#thm-adjoint-grad) 的转置链"从末端往初端、逐步把梯度乘 $\mathbf{F}_k^\top$ 往回搬"，读者若学过深度学习会立刻认出：**这正是反向模式自动微分（reverse-mode AD）、也就是通过时间的反向传播（BPTT）**。前向那趟存下中间状态（激活值），反向那趟用转置雅可比把损失梯度逐层回传——4D-Var 的"前向模型 $+$ 伴随模型"与神经网络的"前向 $+$ 反向"是*同一套机理*，只是名字不同、生于不同年代不同社区。同一副骨还出现在最优控制里：[式 (13.5)](#eq-sc-adjoint) 的 $\boldsymbol{\lambda}_k$ 就是 Pontryagin 极大值原理的*协态*（costate），iLQR/DDP 的后向扫描算的正是它。所谓"伴随编译器"（[第 13.2 节](#sec-sc4dvar) 那条诚实注记里提到的），今天多半就是自动微分工具——[第 15.3 节](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md#sec-nlopt-diffopt) 的可微优化让梯度*穿过*几何后端，用的也是这条 $\mathbf{J}^\top(\cdot)$ 的反传。一处贯通，四处照亮。

> [!TIP]
> **洞见：消解"变分派 vs 因子图派"的二分**
>
> 于是又一个工程上常见的二分法误解被消解了。数值天气/海洋界讲"变分同化（4D-Var）"，机器人 SLAM 界讲"因子图批量优化"，两套教科书、两套记号、两拨人，仿佛是竞争的技术路线。[定理 13.1](#thm-adjoint-grad) 说清：**4D-Var 就是 [第 2 章](02_批量最小二乘、递归与因子图.md) 那个因子图批量 MAP，用一个"免雅可比的梯度算子"来解**。选伴随还是选显式雅可比，不是选"哪一派"，而是看问题形状——状态维 $\gg$ 观测维、动力学把稀疏性搅没了（如天气），就用伴随只算梯度；状态天然稀疏、雅可比块结构好（如带路标的 SLAM），就显式拼 $\mathbf{J}$、走稀疏 Cholesky/Schur（[定理 2.5](02_批量最小二乘、递归与因子图.md#thm-elimination)）。同一个 MAP，两种算法，各就各的问题形状。这与 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 把“滤波 vs 优化”焊为一体是同一种会师，只是这次接合的是“变分 vs 因子图”。

<a id="sec-adjoint-example"></a>
### 贯穿例：单摆的伴随梯度对上有限差分

<a id="ex-adjoint-pendulum"></a>

> [!TIP]
> **例 13.1：强约束 4D-Var 的伴随梯度 vs 有限差分梯度**
>
> 取一个机器人味十足的小系统：单摆，状态 $\mathbf{x}=(\theta,\omega)$（摆角、角速度），显式欧拉离散（步长 $\Delta t=0.1$、$c=g/\ell=9.8$）
>
>
> $$
> \mathbf{f}(\mathbf{x})=\begin{pmatrix}\theta+\Delta t\,\omega\\[2pt]\omega-\Delta t\,c\sin\theta\end{pmatrix},\qquad
>   \mathbf{F}(\mathbf{x})=\frac{\partial\mathbf{f}}{\partial\mathbf{x}}=\begin{pmatrix}1&\Delta t\\[2pt]-\Delta t\,c\cos\theta&1\end{pmatrix},
> $$
>
>
> 只测摆角 $\mathbf{h}(\mathbf{x})=\theta$（$\mathbf{H}=[1\ 0]$），窗口 $K=20$ 步，观测噪声 $\boldsymbol{\Sigma}_{\mathbf{v}}=0.01$。给定背景初值 $\check{\mathbf{x}}_0$ 与一组含噪观测，用两种办法算代价 [式 (13.2)](#eq-sc-cost) 对 $\mathbf{x}_0$ 的梯度：(a) 伴随法（[算法 13.1](#algo-sc4dvar) 第 1–2 步，一次前向 $+$ 一次反向）；(b) 中心有限差分（对 $\mathbf{x}_0$ 的每个分量各扰动一次，需 $2n$ 次前向积分）。下面的代码框实现并对照二者，结果最大差约 $10^{-7}$——**伴随梯度与"数值真值"一致，且它只跑了 $1$ 前向 $+1$ 反向，而有限差分跑了 $2n=4$ 次前向**。当 $n$ 从 $2$ 涨到 $10^9$（如全球大气），有限差分的 $2n$ 变成天文数字，伴随法却始终是 $1$ 前向 $+1$ 反向——这就是 [定理 13.1](#thm-adjoint-grad) 里"与 $n$ 无关"的实测含义。

**代码：强约束 4D-Var：伴随梯度对上有限差分（验证 ex:adjoint-pendulum）**

```python
import numpy as np
dt, c, K = 0.1, 9.8, 20                         # 步长；c=g/l；窗口步数
def f(x):                                       # 前向一步 x=(theta,omega)
    th, om = x
    return np.array([th + dt*om, om - dt*c*np.sin(th)])
def F(x):                                       # 切线性模型 F=df/dx|_x
    th, om = x
    return np.array([[1.0, dt], [-dt*c*np.cos(th), 1.0]])
H  = np.array([[1.0, 0.0]])                      # 只测摆角
Sv = np.array([[0.01]])                         # 观测噪声协方差
x0_check = np.array([0.5, 0.0])                 # 背景（先验）初值
S0 = np.diag([1.0, 1.0])                        # 背景误差协方差
rng = np.random.default_rng(0)                  # 造含噪观测
xt = np.array([0.6, 0.2]); tt = [xt]
for k in range(K): tt.append(f(tt[-1]))
z = [None] + [H @ tt[k] + rng.normal(0, 0.1, 1) for k in range(1, K+1)]

def forward(x0):                                # 前向积分，存整条轨迹
    tr = [x0.copy()]
    for k in range(K): tr.append(f(tr[-1]))
    return tr
def cost(x0):
    tr = forward(x0)
    J = 0.5 * (x0 - x0_check) @ np.linalg.solve(S0, x0 - x0_check)
    for k in range(1, K+1):
        r = z[k] - H @ tr[k]; J += 0.5 * r @ np.linalg.solve(Sv, r)
    return float(J)
def grad_adjoint(x0):                           # 伴随法：1 前向 + 1 反向
    tr = forward(x0); lam = np.zeros(2)         # lambda_{K+1}=0
    for k in range(K, 0, -1):                   # 反向积分伴随 (5.?)/(eq:sc-adjoint)
        forcing = H.T @ np.linalg.solve(Sv, z[k] - H @ tr[k])
        lam = F(tr[k]).T @ lam + forcing        # k=K 时 F 项作用于 0，自动消失
    return np.linalg.solve(S0, x0 - x0_check) - F(tr[0]).T @ lam
def grad_fd(x0, eps=1e-6):                       # 有限差分：2n 次前向积分
    g = np.zeros(2)
    for i in range(2):
        e = np.zeros(2); e[i] = eps
        g[i] = (cost(x0 + e) - cost(x0 - e)) / (2*eps)
    return g

x0 = x0_check.copy()
ga, gf = grad_adjoint(x0), grad_fd(x0)
print("伴随梯度    :", ga)
print("有限差分梯度:", gf)
print("最大差      : 
print("前向积分次数：伴随 = 1，有限差分 = 
```

> [!WARNING]
> **练习**
>
> 1.  跑上面的代码框，核对伴随梯度与有限差分梯度一致（最大差 $\sim10^{-7}$）；把 $K$ 从 $20$ 改到 $80$，观察两者仍一致，而有限差分的*总积分步数*随 $K$ 线性涨、伴随法只多跑一趟更长的反向。
>
> 2.  （概念）把状态维从 $2$ 想象到 $n=10^6$：写出伴随法与有限差分各需多少次"前向积分量级"的计算，说明为何 [定理 13.1](#thm-adjoint-grad) 说伴随"与 $n$ 无关"。
>
> 3.  （推导）在 [式 (13.3)](#eq-sc-lagrangian) 里再加一个待估参数 $\boldsymbol{\theta}$（令 $\mathbf{f}=\mathbf{f}(\mathbf{x}_{k-1},\boldsymbol{\theta})$、并给 $\boldsymbol{\theta}$ 一个高斯先验），对 $\boldsymbol{\theta}$ 求导，写出与 [式 (13.6)](#eq-sc-grad) 并列的参数梯度（提示：它是 $\sum_k\mathbf{M}_{\boldsymbol{\theta},k}^\top\boldsymbol{\lambda}_{k+1}$ 型的项）。

<a id="sec-incremental-4dvar"></a>
## 增量式 4D-Var 与预条件
[式 (13.2)](#eq-sc-cost) 的代价一般*非二次*（$\mathbf{f},\mathbf{h}$ 都非线性），而共轭梯度这类最高效的极小化器偏爱二次代价。补救办法读者已在 [第 12 章](12_批量非线性最小二乘与因子图优化.md)/[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 见过：**增量高斯牛顿**——外层反复重新线性化、内层解一个二次子问题。DA 界把它落到 4D-Var 上，就叫*增量 4D-Var*（Courtier 等引入，是所有业务化 4D-Var 系统的实际形态）。

**内外循环 $=$ 增量高斯牛顿。** 在第 $i$ 次*外*循环，把 $\mathbf{f},\mathbf{h}$ 在当前轨迹 $\mathbf{x}^i$ 处线性化（切线性算子 $\mathbf{F}_k^i,\mathbf{H}_k^i$），对增量 $\delta\mathbf{x}_0$ 得一个*二次*内代价

<a id="eq-inc-cost"></a>

$$
J(\delta\mathbf{x}_0)=\tfrac12\big\|\delta\mathbf{x}_0-\boldsymbol{\xi}^i\big\|_{\check{\boldsymbol{\Sigma}}_0^{-1}}^2
  +\tfrac12\sum_{k=1}^{K}\big\|\mathbf{H}_k^i\,\delta\mathbf{x}_k-\boldsymbol{\eta}_k^i\big\|_{\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}}^2,
  \qquad \delta\mathbf{x}_k=\mathbf{F}_{k-1}^i\,\delta\mathbf{x}_{k-1}, \tag{13.9}
$$

其中 $\boldsymbol{\xi}^i=\check{\mathbf{x}}_0-\mathbf{x}_0^i$ 是当前对背景的偏离、$\boldsymbol{\eta}_k^i=\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k^i)$ 是新息。这*正是* [第 12 章](12_批量非线性最小二乘与因子图优化.md) 增量最小二乘 [式 (12.10)](12_批量非线性最小二乘与因子图优化.md#eq-nls) 的形式（对读者：把 [式 (13.9)](#eq-inc-cost) 与 [式 (12.14)](12_批量非线性最小二乘与因子图优化.md#eq-gn-linearize) 并读，只是这里的雅可比经由切线性动力学串起来）。内循环用*线性*的切线性 $+$ 伴随模型跑共轭梯度求 $\delta\mathbf{x}_0$；外循环用 $\mathbf{x}_0^{i+1}=\mathbf{x}_0^i+\delta\mathbf{x}_0$ 重新线性化、再解一个新的二次子问题。于是"两层迭代"——外层高斯牛顿、内层解二次——与 [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的 IEKS 内外结构、[第 12 章](12_批量非线性最小二乘与因子图优化.md) 的增量 GN*是同一套*。DAF 一句话点破了它的教学地位：*高斯牛顿把一个非二次极小化，化成一串二次极小化*。

**控制变量变换 $=$ 预条件。** 内循环的二次代价 [式 (13.9)](#eq-inc-cost) 收敛快不快，取决于其海森的条件数。DA 里最常用的加速手段叫*控制变量变换*：把背景协方差分解 $\check{\boldsymbol{\Sigma}}_0=\mathbf{V}\mathbf{V}^\top$，换元 $\delta\mathbf{x}_0-\boldsymbol{\xi}^i=\mathbf{V}\mathbf{w}$，则内代价变成

<a id="eq-cvt"></a>

$$
J(\mathbf{w})=\tfrac12\,\mathbf{w}^\top\mathbf{w}
  +\tfrac12\big\|\mathbf{H}^i\delta\mathbf{x}-\boldsymbol{\eta}^i\big\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2,
  \qquad
  \nabla_{\mathbf{w}}\nabla_{\mathbf{w}}J=\mathbf{I}+\mathbf{V}^\top\big(\mathbf{H}^{i\top}\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H}^i\big)\mathbf{V}, \tag{13.10}
$$

先验项的海森被"白化"成单位阵 $\mathbf{I}$，整个海森 $=\mathbf{V}^\top(\text{原海森})\mathbf{V}$——这就是*预条件*：把病态的原海森左右各乘 $\mathbf{V}$，条件数改善，共轭梯度迭代数骤减。读者应认出这与 [第 12.4 节](12_批量非线性最小二乘与因子图优化.md#sec-nlopt-gn) 里"白化残差、$\boldsymbol{\Sigma}^{-1/2}$ 左乘"的预处理是*同一招*——把每条残差按其不确定度归一，让优化面各向同性。（$\mathbf{V}$ 在 DA 里还兼职编码物理平衡关系，如地转/静力平衡；这是地学特有的建模内容，本章不深究。）

<a id="sec-wc4dvar"></a>
## 弱约束 4D-Var：把动力学松成软约束
强约束假设模型*完美*——一旦定了初值，轨迹就无可置疑。这在现实里往往太强：模型有离散误差、有未建模的物理、有参数偏差。弱约束 4D-Var（同样源自 Sasaki 1970，Bennett 与 McIntosh 1982 首次求解）*松开*这条硬约束，许模型带误差

<a id="eq-wc-model"></a>

$$
\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})+\mathbf{w}_k,\qquad \mathbf{w}_k\sim\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma}_{\mathbf{w},k}), \tag{13.11}
$$

其中 $\mathbf{w}_k$ 是过程/模型误差。我们要找一条"既贴观测、又*几乎*满足动力学"的轨迹。

<a id="sec-wc-is-batch"></a>
### 松开硬约束，就回到了批量 MAP
对 [式 (13.11)](#eq-wc-model) 的联合后验取负对数，动力学残差 $\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})$ 不再被钉成零，而是以 $\boldsymbol{\Sigma}_{\mathbf{w},k}^{-1}$ 加权*重新入代价*：

<a id="eq-wc-cost"></a>

$$
J(\mathbf{x}_{0:K})=\tfrac12\big\|\mathbf{x}_0-\check{\mathbf{x}}_0\big\|_{\check{\boldsymbol{\Sigma}}_0^{-1}}^2
  +\tfrac12\sum_{k=1}^{K}\big\|\mathbf{z}_k-\mathbf{h}(\mathbf{x}_k)\big\|_{\boldsymbol{\Sigma}_{\mathbf{v},k}^{-1}}^2
  +\tfrac12\sum_{k=1}^{K}\big\|\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})\big\|_{\boldsymbol{\Sigma}_{\mathbf{w},k}^{-1}}^2. \tag{13.12}
$$

<a id="thm-wc-is-batch"></a>

> [!WARNING]
> **定理 13.2：弱约束 4D-Var $=$ [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP；强约束是其 $\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$ 极限**
>
> 代价 [式 (13.12)](#eq-wc-cost) *逐项等于* [第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的整轨迹负对数联合后验 [式 (11.2)](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md#eq-ieks-cost)，亦即 [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP（[定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map)）在"纯轨迹（链式因子图）"下的实例——三块残差（初始先验、观测、动力学）一一对应。于是：
>
> - **弱约束 4D-Var 与因子图批量优化是同一个问题**：自由变量都是整条轨迹 $\mathbf{x}_{0:K}$，代价都是 [式 (13.12)](#eq-wc-cost)，都用增量高斯牛顿求解。
>
> - **强约束是弱约束的极限**：令 $\boldsymbol{\Sigma}_{\mathbf{w},k}\!\to\!\mathbf{0}$（权 $\boldsymbol{\Sigma}_{\mathbf{w},k}^{-1}\!\to\!\infty$），动力学残差项对任何非零偏离施加无穷惩罚，逼 $\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})$ 恒成立，[式 (13.12)](#eq-wc-cost) 退化为强约束代价 [式 (13.2)](#eq-sc-cost)、自由变量缩回 $\mathbf{x}_0$。

> [!NOTE]
> **证明：提要**
>
> 逐项比对 [式 (13.12)](#eq-wc-cost) 与 [式 (11.2)](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md#eq-ieks-cost)：初始先验项 $\tfrac12\|\mathbf{x}_0-\check{\mathbf{x}}_0\|_{\check{\boldsymbol{\Sigma}}_0^{-1}}^2$、观测残差项、动力学残差项分别相同（记号 $\check{\mathbf{x}}_0\!\leftrightarrow\!\mathbf{m}_0$、$\check{\boldsymbol{\Sigma}}_0\!\leftrightarrow\!\mathbf{P}_0$）。[第 2 章](02_批量最小二乘、递归与因子图.md) 已证纯轨迹情形是一条链式因子图、其信息阵块三对角（[定理 2.1](02_批量最小二乘、递归与因子图.md#thm-normal-eq) 后的稀疏性讨论）。极限 $\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$：动力学残差项写成 $\tfrac12\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\|\mathbf{x}_k-\mathbf{f}(\mathbf{x}_{k-1})\|^2$，$\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}\!\to\!\infty$ 时唯一有限代价的可行域是 $\mathbf{x}_k=\mathbf{f}(\mathbf{x}_{k-1})$，即硬约束；这正是 DAF"令 $\mathbf{C}_{qq}=0$ 使前向模型与伴随解耦、回到强约束"那句话的代价函数版本。0282END

> [!TIP]
> **洞见：一个圈闭合了**
>
> 至此本章绕了一整圈，回到起点：[第 13.2 节](#sec-sc4dvar) 说强约束 4D-Var 是"动力学块被钉零的批量 MAP"，本节说弱约束 4D-Var*就是*那个批量 MAP。所以**4D-Var 这个来自气象界的宏大名字，剥开只是 [第 2 章](02_批量最小二乘、递归与因子图.md) 那三块残差的加权最小二乘**；"强/弱约束"之别，不过是动力学残差块的权 $\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}$ 是取无穷（硬）还是有限（软）。机器人因子图里给里程计因子设一个协方差、天气 4D-Var 里给模型误差设一个 $\boldsymbol{\Sigma}_{\mathbf{w}}$，是同一个旋钮。理解了这一点，读者面对任何一篇讲 4D-Var 的气象文献，都能把它*翻译*成自己熟悉的因子图语言。

<a id="sec-wc-formulations"></a>
### 同一个弱约束问题的三种建构
弱约束代价 [式 (13.12)](#eq-wc-cost) 有三种等价建构，差别只在"把什么选作待优化的未知量"——这决定了求解空间的维度，进而决定用哪种算法。

1.  **强迫建构**（forcing formulation，Derber 1989）：未知量选*初值 $+$ 全部模型误差* $\mathbf{z}=(\mathbf{x}_0,\mathbf{q}_1,\dots,\mathbf{q}_K)$，把模型误差当作驱动确定性模型的"强迫"。好处是形式直接；坏处是未知量维度 $=$ 状态维 $\times$ 时窗步数，巨大，且迭代天然串行、难并行——DAF 说它"成败全系于高效预条件"。

2.  **状态空间建构**（state-space formulation）：未知量选*整条轨迹* $\mathbf{x}_{0:K}$，用 [式 (13.11)](#eq-wc-model) 消去显式的 $\mathbf{q}_k$，得含*时间相关模型误差*双重求和的代价（当 $\boldsymbol{\Sigma}_{\mathbf{w}}$ 跨时刻相关时）。**这一版就是 [定理 13.2](#thm-wc-is-batch) 的批量 MAP、就是因子图上的整轨迹优化**——机器人后端最熟悉的形态。其 Euler–Lagrange 方程仍是"前向模型 $+$ 后向伴随模型"的两点边值问题，只是伴随递推里多了 $\boldsymbol{\Sigma}_{\mathbf{w}}^{-1}$ 的时间耦合项（令该耦合为零即退回强约束的解耦形式）。

3.  **观测空间建构**（observation-space formulation）：未知量选*观测空间*里的一组系数——这就是下一节的表示子方法。

三种建构解的是同一条轨迹 MAP，选哪种全看维度经济性：状态维小就状态空间（因子图），观测维远小于状态维就观测空间（表示子）。

<a id="sec-representer"></a>
## 观测空间与表示子方法
前一节的状态空间建构，要在 $n$ 维（状态 $\times$ 时窗）里解正规方程；弱约束下这个 $n$ 更是大得离谱。但*观测*空间通常小得多——观测数 $m$ 往往远少于状态自由度。Bennett (1992) 由此提出*表示子方法*（representer method）：把解搬到 $m$ 维观测空间里去求。这里只点出其思想（观测空间降维），海洋/大气特有的表示子构造与高效变体（Egbert 等 1994）不深究。

**解 $=$ 背景 $+$ 每个观测的影响函数之线性组合。** 表示子方法断言：弱约束线性反问题的最小化解，等于*背景轨迹*加上 $m$ 个*影响函数*（representer）$\mathbf{r}_p$ 的线性组合，一个观测配一个：

<a id="eq-representer"></a>

$$
\delta\mathbf{x}=\delta\mathbf{x}^{\mathrm{f}}+\sum_{p=1}^{m}b_p\,\mathbf{r}_p=\delta\mathbf{x}^{\mathrm{f}}+\mathbf{R}\mathbf{b}. \tag{13.13}
$$

每个表示子 $\mathbf{r}_p$ 就是"第 $p$ 个观测的影响如何经动力学铺满整个时空"：一次反向（伴随）积分把该观测在其时刻的强迫传回，一次前向积分再把它铺开。求系数 $\mathbf{b}\in\mathbb{R}^m$ 只需解一个 $m\times m$ 的线性系统

<a id="eq-representer-system"></a>

$$
\big(\mathbf{H}\mathbf{R}+\boldsymbol{\Sigma}_{\mathbf{v}}\big)\mathbf{b}=\boldsymbol{\eta}-\mathbf{H}\,\delta\mathbf{x}^{\mathrm{f}}, \tag{13.14}
$$

其中 $\mathbf{H}\mathbf{R}$ 是 $m\times m$ 的"表示子矩阵"。**关键收获：把一个 $n$ 维求逆换成了 $m$ 维求逆**——当 $m\ll n$，这是数量级的节省。

> [!TIP]
> **洞见：表示子 $=$ 状态空间$\leftrightarrow$观测空间对偶 $=$ 卡尔曼增益的测量空间形式**
>
> [式 (13.14)](#eq-representer-system) 读者应觉眼熟。[第 3 章](03_卡尔曼滤波与RTS平滑.md) 的卡尔曼更新有两种等价写法：状态空间形式要在 $n$ 维里对 $(\check{\boldsymbol{\Sigma}}_0^{-1}+\mathbf{H}^\top\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}\mathbf{H})$ 求逆，而"卡尔曼增益"形式 $\mathbf{K}=\check{\boldsymbol{\Sigma}}_0\mathbf{H}^\top(\mathbf{H}\check{\boldsymbol{\Sigma}}_0\mathbf{H}^\top+\boldsymbol{\Sigma}_{\mathbf{v}})^{-1}$ 只在 $m$ 维里求逆——两者由 Woodbury（矩阵求逆）恒等式互换。**表示子方法就是这条"状态空间 $\leftrightarrow$ 测量空间"对偶推广到整条轨迹**：$b_p$ 是测量空间里的坐标，$\mathbf{r}_p$ 是把它映回状态空间的基（Bennett 本人就把 [式 (13.13)](#eq-representer) 与卡尔曼增益的表示子写法并列）。这也与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 的 Schur 补对偶（消路标 vs 消位姿，谁少消谁）同源——本质都是"在维度小的那一侧求逆"。所以"该在状态空间还是观测空间解"，与"该消路标还是消位姿"是同一个经济性判断。

<a id="sec-3dvar"></a>
## 单时刻特例：3D-Var 与最优插值
把 4D-Var 的"第四维"——时间——抽掉，就得到它的单时刻退化版，这也把本章接回了线性高斯部的滤波器。

**3D-Var $=$ 单时刻 MAP。** 若所有观测都在同化窗口的*同一时刻*（初始时刻）、且不涉及模型的时间演化，则复合算子 $\mathbf{g}=\mathbf{h}\circ\mathbf{f}\circ\cdots$ 塌缩为纯观测算子 $\mathbf{h}$，代价 [式 (13.2)](#eq-sc-cost) 只剩两项、无动力学约束：

<a id="eq-3dvar"></a>

$$
J(\mathbf{x})=\tfrac12\big\|\mathbf{x}-\check{\mathbf{x}}\big\|_{\check{\boldsymbol{\Sigma}}^{-1}}^2
  +\tfrac12\big\|\mathbf{z}-\mathbf{h}(\mathbf{x})\big\|_{\boldsymbol{\Sigma}_{\mathbf{v}}^{-1}}^2. \tag{13.15}
$$

这*正是*单时刻 MAP——[第 2 章](02_批量最小二乘、递归与因子图.md) 那三块代价里只留"先验 $+$ 观测"两块（[定理 2.4](02_批量最小二乘、递归与因子图.md#thm-fg-map) 的单节点特例）。3D-Var 用一个*定常*背景协方差 $\check{\boldsymbol{\Sigma}}$、不在时间上传播误差统计，靠高斯牛顿（[式 (12.15)](12_批量非线性最小二乘与因子图优化.md#eq-gn-normal)）迭代求解——因此高效但近似。名字里的"3D"指三维空间、"4D"多的那一维正是时间：**4D-Var 与 3D-Var 之别，就是代价里*有没有*动力学/时间那一块**——一整条链 vs 一个切片。

**最优插值 $=$ 单步卡尔曼更新。** 再把观测算子取线性、误差统计取定常，3D-Var 就退化为*最优插值*（OI）：一步到位的 $\mathbf{x}^{\mathrm{a}}=\check{\mathbf{x}}+\mathbf{K}(\mathbf{z}-\mathbf{H}\check{\mathbf{x}})$，$\mathbf{K}$ 即卡尔曼增益。这就是 [第 3 章](03_卡尔曼滤波与RTS平滑.md) 的单次更新步。于是本章与线性高斯部接上：*OI/3D-Var 是"只更新、不在时间上演化统计"的单时刻退化，卡尔曼滤波是"逐时刻更新 $+$ 演化统计"的递归，4D-Var 是"整窗口联合、以动力学为约束"的批量*——同一条 MAP 判据下，按"用多长时窗、如何处理时间"排成一列。

> [!NOTE]
> **注：放进滤波$\to$优化谱系**
>
> 把本章接回 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的谱系：单步更新（OI/EKF）、递归（KF/RTS）、整窗口批量（4D-Var $=$ 因子图 BA）——[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 已证"滤波极限 $=$ 批量"，本章从*变分*一侧给出同一批量的第三条推导路径。3D-Var 是谱系最左端“单切片”，弱约束 4D-Var 是最右端“全轨迹”，强约束 4D-Var 则是“全轨迹但把动力学钉成硬约束、只优化入口”的一个特殊落点。

<a id="sec-essence"></a>
## 本质收敛：一架近似的阶梯
回望全章，值得偷学 DAF 一处教学手法（只借方法、不搬地学内容）：它把*所有*数据同化方法，组织成从*精确贝叶斯后验*出发、*每次显式添加一条编号近似*的一架阶梯。精确后验 $p(\mathbf{x}_{0:K}\mid\mathbf{z}_{1:K})$ 无法直接算，于是：加"高斯先验与似然"这条近似，后验就塌成一个可极小化的二次型（就是本章的批量 MAP 代价）；再加"线性化"这条近似，非二次代价就化成可迭代求解的一串二次子问题（增量高斯牛顿）；至于把动力学当强约束还是弱约束，不过是给动力学残差块选一个权。每一步都是*显式的、有名有姓的*一条近似，读者始终看得清"当前方法离精确后验差了哪几步"。

这架阶梯落到本章，就是一句本质收敛：

> [!TIP]
> **洞见：伴随、高斯牛顿、变分：同一条负对数后验的三个名字**
>
> 本章出现的每一种方法——强约束 4D-Var、弱约束 4D-Var、增量 4D-Var、3D-Var、表示子——**都在极小化同一条负对数后验**，即 [第 2 章](02_批量最小二乘、递归与因子图.md)/[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的批量 MAP 代价。它们的差别只落在两个正交的轴上：
>
> - **用了哪几条近似**：高斯化（把后验塌成二次型）、线性化（把非二次化成二次串）、强约束（动力学权取无穷）——决定*解的是哪个（近似）MAP*；
>
> - **在什么空间、用什么算子求解**：伴随法（免雅可比的梯度）/ 显式雅可比高斯牛顿、状态空间 / 观测空间（表示子）——决定*怎么解那个 MAP*。
>
> "变分"（4D-Var）、"高斯牛顿"（[第 12 章](12_批量非线性最小二乘与因子图优化.md)）、"递归平滑"（[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md)）三个名字，指的是同一个整轨迹 MAP 的三条推导路径；伴随法则是其中"变分"路径上算梯度的那个具体算子，且与"高斯牛顿"路径的雅可比-向量积逐字相同（[定理 13.1](#thm-adjoint-grad)）。这条会师，[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 从递归一侧焊过一次，本章从变分一侧再焊一次；到 [第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 会有全卷最深的一层收口——变分推断、统计线性回归、高斯牛顿三条血统不同的路径，共用同一套"迭代改进线性化点"的机制；它们在线性高斯下给出同一个精确解，非线性下则各自抓住后验的不同侧面。

<a id="sec-adjoint-summary"></a>
## 小结与桥接
本章给"整轨迹 MAP"添了*变分*这第三种视角。核心只有一句话：**4D-Var 就是 [第 2 章](02_批量最小二乘、递归与因子图.md) 的批量 MAP——强约束把动力学钉成硬等式、只优化初值，弱约束把它松成软因子、就一字不差地回到批量 MAP；而伴随法用"一次前向 $+$ 一次反向积分"算出这个 MAP 的精确梯度，与 [第 12 章](12_批量非线性最小二乘与因子图优化.md) 高斯牛顿的雅可比-向量积算的是同一个梯度，只是从不形成雅可比矩阵。**

*表：本章要点速查*

| 要点 | 一句话 | 出处 |
|:---|:---|:---|
| 强约束 4D-Var | 动力学当硬等式的批量 MAP，只优化初值 | [式 (13.2)](#eq-sc-cost) |
| Lagrangian $\to$ 伴随 | Euler–Lagrange $=$ 前向模型 $+$ 后向伴随模型（两点边值） | [式 (13.5)](#eq-sc-adjoint)、[式 (13.6)](#eq-sc-grad) |
| 伴随 $=$ GN 梯度 | 一次前向$+$一次反向 $=$ $\mathbf{J}^\top\boldsymbol{\Sigma}^{-1}\mathbf{e}$，免雅可比，与 $n$ 无关 | [定理 13.1](#thm-adjoint-grad) |
| $=$ 反传 / 协态 | 反向模式自动微分、BPTT、Pontryagin 协态是同一副骨 | [第 13.3 节](#sec-adjoint-gn) |
| 增量式 $+$ 预条件 | 内外循环 $=$ 增量 GN；控制变量变换 $=$ 白化预条件 | [式 (13.9)](#eq-inc-cost)、[式 (13.10)](#eq-cvt) |
| 弱约束 4D-Var | 松开硬约束 $=$ [第 2 章](02_批量最小二乘、递归与因子图.md) 批量 MAP；强约束 $=\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$ | [定理 13.2](#thm-wc-is-batch) |
| 表示子 / 观测空间 | $n$ 维求逆 $\to$ $m$ 维求逆，Woodbury 对偶（$=$ 卡尔曼增益形） | [式 (13.14)](#eq-representer-system) |
| 3D-Var / OI | 单时刻 MAP / 单步卡尔曼更新（无动力学那一块） | [式 (13.15)](#eq-3dvar) |
| 本质收敛 | 一切方法 $=$ 同一条负对数后验，伴随/GN/变分是三个名字 | [第 13.8 节](#sec-essence) |

**桥接下一章。** 本章的"同化窗口"是一个*固定*的时窗。工程上更常见的是让这个窗口*滑动*——每来一批新观测，窗口前移、把滑出的旧状态边缘化成先验——这就是移动时域估计（MHE）与固定延迟平滑，正是 [第 14 章](14_增量平滑与Bayes树（iSAM与iSAM2）.md) 与控制卷 MHE 专章要讲的：把 4D-Var 的"整窗口批量"改造成"滑动窗口 $+$ 增量重线性化 $+$ 边缘化"的在线形态。而本章埋下的"伴随/变分是整轨迹 MAP 的又一条推导路径"，将在 [第 15 章](15_变分推断与可证最优前沿：GVI与ESGVI、SE-Sync与可微优化.md) 与统计线性回归、高斯变分推断汇成全卷最深的一层三路径等价。

> [!WARNING]
> **练习**
>
> 1.  **（推导）**从 Lagrangian [式 (13.3)](#eq-sc-lagrangian) 出发，对 $\mathbf{x}_k$（$1\le k\le K$）与 $\mathbf{x}_0$ 求偏导，独立重推出后向伴随递推 [式 (13.5)](#eq-sc-adjoint) 与梯度 [式 (13.6)](#eq-sc-grad)，说清每一步用到的是哪一条约束贡献的项。
>
> 2.  **（概念）**用一句话说清伴随法为什么"与状态维 $n$ 无关"，而显式拼雅可比或有限差分为什么是 $O(n)$；据此解释为何全球天气预报（$n\sim10^9$）只能用伴随、不能用有限差分。
>
> 3.  **（对照）**把 [式 (13.12)](#eq-wc-cost)（弱约束 4D-Var）与 [式 (11.2)](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md#eq-ieks-cost)（[第 11 章](11_递归平滑与批量优化的会师：非线性RTS与IEKSequiv批量MAP.md) 的整轨迹代价）逐项对上，并说明令 $\boldsymbol{\Sigma}_{\mathbf{w}}\!\to\!\mathbf{0}$ 时它如何退化为强约束代价 [式 (13.2)](#eq-sc-cost)、自由变量为何从 $\mathbf{x}_{0:K}$ 缩回 $\mathbf{x}_0$。
>
> 4.  **（实现）**扩展 [例 13.1](#ex-adjoint-pendulum) 的代码：在伴随梯度之上加一层共轭梯度（或直接用 `scipy.optimize.minimize` 的 `’CG’`，把 `grad_adjoint` 作为 `jac`）跑完整的强约束 4D-Var，比较收敛后的初值估计与真值；再把观测噪声 $\boldsymbol{\Sigma}_{\mathbf{v}}$ 调大，观察分析场如何在"贴观测"与"贴背景"间平衡。
>
> 5.  **（概念）**把 3D-Var（[式 (13.15)](#eq-3dvar)）、强约束 4D-Var（[式 (13.2)](#eq-sc-cost)）、弱约束 4D-Var（[式 (13.12)](#eq-wc-cost)）放到 [式 (5.15)](05_线性化路线：从EKF到迭代与流形IEKF.md#eq-iekf-bridge) 的滤波$\to$优化谱系上定位，说明各自"用多长时窗、如何处理时间与模型误差"，并指出哪一个与因子图 BA 完全等同。
