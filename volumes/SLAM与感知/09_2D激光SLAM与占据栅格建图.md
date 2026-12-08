<a id="ch-slam2d"></a>
# 第 9 章　2D 激光 SLAM 与占据栅格建图

> 所属卷：[《SLAM与感知》](README.md) · 感知与 SLAM

一台扫地机器人在办公楼的走廊里工作。它贴着地面跑，身上只有一圈二维激光雷达——每转一周，得到几百束激光的测距读数，勾勒出四周墙壁、门框、桌椅腿在这个水平切面上的轮廓。我们要它一边走、一边把走过的地方画成一张平面地图，好规划清扫路径；还要它转了一大圈回到门口时，能认出「这是我出发的地方」，把地图对齐、不留重影。

这台机器人要的，是一套二维的同时定位与建图（2D SLAM）。它比前几章的三维系统朴素得多：机器人只在水平面上运动，需要估计的位姿只有平面位置 $[x,y]$ 加一个朝向 $\theta$，共三个自由度。但麻雀虽小五脏俱全——它同样要做扫描匹配（定位）、把扫描刷成地图（建图）、绕圈回来时闭环（回环）。本章的主线，就是把前几章为三维搭起来的工具——点云配准（[第 4 章](04_点云处理.md)）、占据建图、位姿图回环（[第 6 章](06_回环检测.md)）——*降到二维*，并在降维的过程里补上三块三维章节没有展开、二维却天天要用的空白：把「每轮重找最近邻」换成查一张似然场图、把一条激光线*整数栅格化*成占据栅格、以及用子地图作单元的多分辨率回环。学完本章，你应当能推导 $\mathrm{SE}(2)$ 上点到点/点到线扫描匹配的雅可比并说清它与三维 ICP 的降维对应，能实现似然场匹配与占据栅格两种栅格化，能设计基于子地图的回环并把它和 Cartographer 的分支定界对照起来，还能诊断长走廊、玻璃幕墙这类会让二维方案退化的场景。

全章主线是「扫描匹配 $\to$ 似然场 $\to$ 占据栅格 $\to$ 子地图 $\to$ 多分辨率回环」五步（[第 9.1 节](#sec-slam2d-overview)–[第 9.5 节](#sec-slam2d-submap)）；末尾[第 9.6 节](#sec-slam2d-discuss)讲退化与工程坑，面向落地、可选读。二维位姿统一写成 $\mathbf{x}=[x,y,\theta]^\top$，对应变换 $\mathbf{T}_{WB}\in\mathrm{SE}(2)$（体坐标系 $B\to$ 世界系 $W$）；**本章不用全书通行的右扰动 $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol{\xi})$，而是直接把 $x,y,\theta$ 当三个标量参数、增量按普通加法回代**（$x\!\leftarrow\!x+\delta x$、$y\!\leftarrow\!y+\delta y$、$\theta\!\leftarrow\!\theta+\delta\theta$，平移增量在*世界系*下相加）。[第 9.2.1 节](#sec-slam2d-p2p) 会说明二维为什么可以这样做、它与右扰动差在哪里。其余记号在首次用到处就地说明。

<a id="sec-slam2d-overview"></a>
## 2D SLAM 总览：为什么二维值得单独一章
所有现实传感器都工作在三维空间，这与维度无关。但*大量*轮式机器人只在某个固定平面上运动，并不像飞行器那样随意改变姿态：扫地机器人、AGV、酒店送餐机器人在水平地面上跑，爬墙机器人在垂直面上跑。对它们而言，作为「运动主体」要估计的位姿就是二维的——平面位置 $[x,y]$ 加一个朝向 $\theta$，共三自由度。

把问题压到二维，许多在三维里代价很高的环节会显著简化。最关键的一点是：俯视视角下，激光扫描数据和地图都可以*图像化*——一帧扫描是平面上的一圈点，一张地图是一张位图。于是大量成熟的图像处理工具（梯度、距离变换、金字塔）可以直接搬过来用。这正是本章两个核心方法——似然场匹配（[第 9.3 节](#sec-slam2d-lf)）与多分辨率回环（[第 9.5.2 节](#sec-slam2d-mrlc)）——的方法论来源：它们本质上是把「配准」当成「在一张图像上做梯度下降」。

**二维假设在哪里失效。** 把三维世界压成二维，本质上是假设障碍物与激光雷达处在同一高度、且世界沿竖直方向「不变」。这个假设在两类情形下崩塌：其一，场景中存在随高度变化的物体——桌子（桌面和桌腿在不同高度）、矮台阶、悬挂物，二维地图根本无法表达，机器人可能一头撞上去；其二，机器人行驶在倾斜坡面上，激光不再水平，测距读数与真实平面距离产生几何偏差。这些都是二维假设的*系统固有*问题，很难在 2D 框架内解决，要靠升到[第 8 章](08_激光SLAM.md)的 3D SLAM。理解这条边界，才能判断一个任务该用 2D 还是 3D，而不是遇到问题才发现选错了地图维度。

**典型架构：与三维刻意平行的四块。** 一个现代 2D SLAM 系统（[图 9.1](#fig-slam2d-arch)）由四个模块组成，恰好与[第 8 章](08_激光SLAM.md)的三维激光 SLAM 一一对应——这个对应不是巧合，而是本章有意为之，好让你把三维那套经验整体迁移过来：

1.  **扫描匹配（scan matching）**：把一圈扫描（一次 scan）配准到参考上，估计机器人位姿。既可 Scan-to-Scan（配到上一帧），也可 Scan-to-Map（配到地图/子地图），二者原理相同、实际混用（[第 9.2 节](#sec-slam2d-match)、[第 9.3 节](#sec-slam2d-lf)）。

2.  **占据栅格地图（occupancy grid）**：把配准好的扫描刷进栅格，区分「障碍物」与「可通行区域」，并借栅格的概率更新机制*过滤*动态物体（[第 9.4 节](#sec-slam2d-grid)）。

3.  **子地图（submap）**：把若干相邻帧归并成一个有独立位姿的局部地图，作为回环与全局调整的*基本单元*（[第 9.5 节](#sec-slam2d-submap)）。

4.  **回环检测与闭环（loop closure）**：机器人回到旧地时，用多分辨率匹配重新配准，并在 $\mathrm{SE}(2)$ 位姿图上闭环，消除累积漂移（[第 9.5 节](#sec-slam2d-submap)）。

早期的 2D SLAM 常把地图当作单张二维图像整体处理，简单粗暴、不易处理回环；本章采用更现代、与三维同构的视角组织全章。

<a id="fig-slam2d-arch"></a>

![图 9.1](assets/fig_slam2d_arch.svg)

*图 9.1：一个典型的 2D SLAM 框架（对照高翔图 6-2 重绘）。上排是「传感器 $\to$ 扫描 $\to$ 位姿 $\to$ 定位」的前端定位流，下排是「子地图 $\to$ 栅格更新 $\to$ 地图」的建图流，二者通过扫描匹配耦合，历史子地图经回环检测反馈校正整张地图。*

<a id="sec-slam2d-match"></a>
## 二维扫描匹配：三维 ICP 的降维
先看四块里的第一块——定位。二维激光雷达的一圈扫描可视为一次观测 $\mathbf{z}$：机器人在位姿 $\mathbf{x}$ 上对地图 $\mathbf{m}$ 观测得到的数据，观测模型记 $\mathbf{z}=\mathbf{h}(\mathbf{x},\mathbf{m})+\mathbf{w}$，$\mathbf{w}$ 为噪声。完整的激光扫描噪声模型（Beam Model）参数多、也不够平滑，用作状态估计并不方便；实践中通常把 $\mathbf{w}$ 直接取成二维高斯 $\mathcal{N}(\mathbf{0},\boldsymbol{\Sigma})$，本章即取此设。我们要由 $\mathbf{z}$ 和 $\mathbf{m}$ 反估 $\mathbf{x}$，这是一个最大后验（MAP）或最大似然（MLE）问题。若只做 Scan-to-Scan，$\mathbf{m}$ 就退化为上一帧扫描，问题的关键便落到「如何定义残差」。

到这里，读者应当已经手握三维 ICP 的全套工具了。为了把降维讲清楚，先请把它取出来放在手边：

> [!WARNING]
> **练习：开始前，先回忆三维 ICP（只考前置）**
>
> 在[第 4 章](04_点云处理.md)里，三维点到点 ICP 每轮做两步——先给当前点找最近邻做*数据关联*，再用配上的点对估位姿。对旋转取右扰动 $\mathbf{R}\,\mathrm{Exp}(\delta\boldsymbol{\phi})$、平移直接加增量 $\delta\mathbf{t}$ 时（[式 (4.45)](04_点云处理.md#eq-pc-icp-jac)），某个世界点 $\mathbf{p}^W=\mathbf{R}\mathbf{p}^B+\mathbf{t}$ 的残差 $\mathbf{e}=\mathbf{p}^W-\mathbf{q}^W$ 对位姿的雅可比是 $\big[\,-\mathbf{R}(\mathbf{p}^B)^\wedge\;\;\mathbf{I}_3\,\big]\in\mathbb{R}^{3\times 6}$（转动在前；若改用世界系转角，即左扰动，旋转块写成 $-(\mathbf{R}\mathbf{p}^B)^\wedge$），其中反对称矩阵 $(\cdot)^\wedge$ 编码了「绕三个轴各转一点」对该点位置的影响。请先确认你能写出这个 $3\times 6$ 形式——本节要做的，正是看它在二维塌成什么样子。

> [!NOTE]
> **注**
>
> **本节与[第 4 章](04_点云处理.md)的分工.** 点到点/点到线 ICP 的*通用*原理——数据关联与位姿估计两步交替、为何必须迭代、闭式 SVD 解与高斯-牛顿解、点到点/点到线/点到面在结构化环境中的鲁棒性差异——已在[第 4 章](04_点云处理.md)完整推导，这里不再重讲。本节*只*做一件三维章节没做的事：把这套配准*降到* $\mathrm{SE}(2)$，看清哪些项化简、哪些项消失，并给出二维特有的雅可比。二维不存在「面」元素，故只有点到点与点到线两种残差。

<a id="sec-slam2d-p2p"></a>
### 点到点二维 ICP 与雅可比降维
设机器人坐标系 $B$ 到世界系 $W$ 的变换为 $\mathbf{x}=[x,y,\theta]^\top$。某束激光的测距与方位角为 $(\rho_i,\alpha_i)$——$\rho_i$ 是这束激光测到的距离，$\alpha_i$ 是它在传感器系下的角度。这个点在传感器系里的坐标就是 $(\rho_i\cos\alpha_i,\;\rho_i\sin\alpha_i)$；把它经 $\mathbf{T}_{WB}$ 转到世界系，得到该末端点（激光打到的障碍物点）的世界坐标

<a id="eq-slam2d-pw"></a>

$$
\mathbf{p}_i^W=\big[\,x+\rho_i\cos(\alpha_i+\theta),\;\; y+\rho_i\sin(\alpha_i+\theta)\,\big]^\top. \tag{9.1}
$$

这正是 $\mathbf{p}_i^W=\mathbf{T}_{WB}\,\mathbf{p}_i^B$ 在二维下展开的样子：旋转 $\theta$ 把方位角从 $\alpha_i$ 加到 $\alpha_i+\theta$，平移 $[x,y]$ 再把整点搬过去。假设在目标点云中为 $\mathbf{p}_i^W$ 找到最近邻 $\mathbf{q}_i^W$，残差就是它们的欧氏距离

<a id="eq-slam2d-p2p-e"></a>

$$
\mathbf{e}_i=\mathbf{p}_i^W-\mathbf{q}_i^W\;\in\;\mathbb{R}^2, \tag{9.2}
$$

于是位姿估计是最小二乘 $(x,y,\theta)^*=\arg\min_{\mathbf{x}}\sum_{i=1}^n\|\mathbf{e}_i\|_2^2$，交给高斯-牛顿求解。

**二维为什么可以直接对 $[x,y,\theta]$ 求偏导。** 三维里我们对 $\mathrm{SE}(3)$ 取右扰动，雅可比是 $\mathbf{e}$ 对 $\delta\boldsymbol{\xi}\in\mathbb{R}^6$ 的导数，旋转部分要带反对称矩阵 $(\cdot)^\wedge$ 与右雅可比 $\mathbf{J}_r$（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）——之所以麻烦，是因为三维旋转的三个轴互不对易，「先绕 $x$ 再绕 $y$」不等于「先绕 $y$ 再绕 $x$」，微小转动的合成不是简单相加。二维恰好绕开了这层麻烦：平面旋转只有*一个*轴（绕 $z$），$\mathrm{SO}(2)$ 是*交换*群，其右雅可比恒为 $1$，朝向更新就是标量加法 $\theta\leftarrow\theta+\delta\theta$。所以在二维里，我们可以直接把 $x,y,\theta$ 当三个普通标量、逐个求偏导。

要说清楚的是，这*不*等于对 $\mathrm{SE}(2)$ 取右扰动，而是换了一张局部坐标图。右扰动 $\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol{\xi})$ 的平移增量是在*体坐标系*下给出、再由 $\mathbf{R}(\theta)$ 搬到世界系的，一阶下平移更新为 $\mathbf{t}\leftarrow\mathbf{t}+\mathbf{R}(\theta)\,\delta\boldsymbol{\rho}$；而直接参数化的更新是 $\mathbf{t}\leftarrow\mathbf{t}+[\delta x,\delta y]^\top$，增量直接给在世界系下。两者相差一个 $\mathbf{R}(\theta)$，$\theta\ne0$ 时同一组数值增量搬出的位移*不同*。这两张图都合法，代价也相当（旋转那一维两者一致），但**必须整套配齐**：雅可比按哪张图求，回代就得按哪张图做。本章一律用直接参数化，下面的雅可比、代码里的 `translation() += dx.head<2>()`、以及 g2o 顶点的 `oplusImpl` 都按世界系相加写，与 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 三维部分的右扰动写法*不*通用，跨章搬运时要先换图。对 [式 (9.1)](#eq-slam2d-pw) 逐项求导：

<a id="eq-slam2d-p2p-jcol"></a>

$$
\frac{\partial\mathbf{e}_i}{\partial x}=\begin{bmatrix}1\\0\end{bmatrix},\qquad
\frac{\partial\mathbf{e}_i}{\partial y}=\begin{bmatrix}0\\1\end{bmatrix},\qquad
\frac{\partial\mathbf{e}_i}{\partial\theta}=\begin{bmatrix}-\rho_i\sin(\alpha_i+\theta)\\ \rho_i\cos(\alpha_i+\theta)\end{bmatrix}. \tag{9.3}
$$

拼成一个 $2\times 3$ 矩阵：

<a id="eq-slam2d-p2p-J"></a>

$$
\frac{\partial\mathbf{e}_i}{\partial\mathbf{x}}=
\begin{bmatrix}
1 & 0 & -\rho_i\sin(\alpha_i+\theta)\\
0 & 1 & \rho_i\cos(\alpha_i+\theta)
\end{bmatrix}\;\in\;\mathbb{R}^{2\times 3}. \tag{9.4}
$$

**降维对照：$3\times 6$ 是怎么塌成 $2\times 3$ 的。** 把它和三维点到点 ICP 的 $3\times 6$ 雅可比 $\big[\,-\mathbf{R}(\mathbf{p}^B)^\wedge\;\;\mathbf{I}_3\,\big]$（[第 4 章](04_点云处理.md)；按本书 $\mathfrak{se}(3)$ 转动在前排列，前 $3$ 列是旋转块，而本章二维状态沿用 $[x,y,\theta]$、平移在前，两边列序正好相反，对照时按块名而不按列位置）逐块对照，二维的化简一目了然：

- **残差从 $3$ 维降到 $2$ 维**：$z$ 分量整行消失——平面运动没有 $z$。

- **平移块从 $\mathbf{I}_3$ 降到 $\mathbf{I}_2$**：$\partial\mathbf{e}/\partial x,\ \partial\mathbf{e}/\partial y$ 恰是单位阵的前两列。

- **旋转块从 $3$ 列退化为 $1$ 列**：三维 $-\mathbf{R}(\mathbf{p}^B)^\wedge$ 是 $3\times 3$（绕 $x,y,z$ 三个轴），二维只剩绕 $z$ 一个转角（此时绕 $z$ 的旋转与 $\mathbf{e}_z^\wedge$ 可交换，左右扰动给出同一结果），反对称矩阵塌成了一次平面内的 $90^\circ$ 旋转——$\partial\mathbf{e}/\partial\theta$ 恰是把世界系相对位移 $\rho_i[\cos(\alpha_i+\theta),\sin(\alpha_i+\theta)]^\top$ 逆时针转 $90^\circ$ 得到的 $\rho_i[-\sin,\cos]^\top$。

这条对照不是数字游戏。它说明二维 ICP *就是*三维 ICP 把第三维和两个转轴钉死为零的特例——你在点云配准章对收敛性、初值敏感性、退化的全部直觉，原样搬到二维都成立，一点不用重学。有了 [式 (9.4)](#eq-slam2d-p2p-J)，高斯-牛顿每轮就是老套路：重找最近邻 $\to$ 累加 $\mathbf{H}=\sum\mathbf{J}^\top\mathbf{J}$、$\mathbf{b}=-\sum\mathbf{J}^\top\mathbf{e}$ $\to$ 解 $\delta\mathbf{x}=\mathbf{H}^{-1}\mathbf{b}$ $\to$ 更新 $[x,y]\mathrel{+}=\delta\mathbf{x}_{1:2}$、朝向的 $\mathrm{SO}(2)$ 部分右乘 $\mathrm{Exp}(\delta\mathbf{x}_3)$（也就是 $\theta\mathrel{+}=\delta\mathbf{x}_3$）。代码骨架如下。

**代码：二维点到点 ICP 的高斯-牛顿核心（对照高翔 icp_2d.cc）**

```cpp
// source_scan_ 配准到 target_scan_（已对 target 建 K-d 树 kdtree_）
bool Icp2d::AlignGaussNewton(SE2& init_pose) {
  SE2 current_pose = init_pose;
  const float max_dis2 = 0.01;     // 最近邻最大平方距离（剔野点）
  const int   min_effect_pts = 20; // 最小有效点数
  for (int iter = 0; iter < 10; ++iter) {
    Mat3d H = Mat3d::Zero(); Vec3d b = Vec3d::Zero();
    double cost = 0; int effective_num = 0;
    float theta = current_pose.so2().log();          // 当前朝向
    for (size_t i = 0; i < source_scan_->ranges.size(); ++i) {
      float r = source_scan_->ranges[i];
      if (r < range_min || r > range_max) continue;
      float angle = angle_min + i * angle_increment;  // 束方位角 alpha_i
      Vec2d pw = current_pose * Vec2d(r*std::cos(angle), r*std::sin(angle)); // p_i^W
      // 最近邻
      std::vector<int> nn_idx; std::vector<float> dis;
      kdtree_.nearestKSearch(Point2d(pw.x(), pw.y()), 1, nn_idx, dis);
      if (nn_idx.empty() || dis[0] >= max_dis2) continue;
      ++effective_num;
      Mat32d J;                                       // 2x3 雅可比，式 (slam2d-p2p-J)
      J << 1, 0, -r*std::sin(angle+theta),
           0, 1,  r*std::cos(angle+theta);
      Vec2d e(pw.x()-target_cloud_->points[nn_idx[0]].x,
              pw.y()-target_cloud_->points[nn_idx[0]].y);
      H += J.transpose()*J;  b += -J.transpose()*e;   cost += e.dot(e);
    }
    if (effective_num < min_effect_pts) return false;
    Vec3d dx = H.ldlt().solve(b);                     // 解 H dx = b
    if (std::isnan(dx[0])) break;
    current_pose.translation() += dx.head<2>();       // 平移直接加
    current_pose.so2() = current_pose.so2() * SO2::exp(dx[2]); // 朝向右乘
    if (iter > 0 && cost/effective_num >= last_cost) break;
    last_cost = cost/effective_num;
  }
  init_pose = current_pose;  return true;
}
```

<a id="sec-slam2d-p2l"></a>
### 点到线二维 ICP（PL-ICP 的二维形式）
点到点残差只看「点离最近点多远」，可现实里激光大多打在*墙面、家具的直边*上——一束激光的落点和它相邻束的落点，本就该落在同一条直线上。既然如此，与其把当前点拉向某个孤立的最近点，不如把它拉向那条*直线*。这就是点到线残差（point-to-line，PL-ICP [Censi, 2008]）：整体流程和点到点一致，差别只在最近邻——不再取*一个*最近邻，而是取 $k$ 个（如 $k=5$）、用它们拟合一条直线，再算目标点到这条线的*垂直*距离。它更贴合激光打在平面上的物理，在结构化环境里更稳；这一点的三维版（点到面）已在[第 4 章](04_点云处理.md)论证，此处直接取用。

**二维直线的简化表示与 SVD 拟合。** 三维直线要用方向向量加一个基点描述（[第 4 章](04_点云处理.md)），二维则可化为更简洁的*隐式*形式 $ax+by+c=0$。给定 $k$ 个近邻点 $(x_j,y_j)$，直线拟合是参数最小二乘 $(a,b,c)^*=\arg\min\sum_j\|a x_j+b y_j+c\|_2^2$。把各点坐标排成

<a id="eq-slam2d-line-A"></a>

$$
\mathbf{A}=\begin{bmatrix} x_1 & y_1 & 1\\ x_2 & y_2 & 1\\ \vdots & \vdots & \vdots\\ x_k & y_k & 1\end{bmatrix}, \tag{9.5}
$$

取 $\mathbf{A}$ 的*最小奇异值*对应的右奇异向量即为 $(a,b,c)$（齐次最小二乘，$\|(a,b,c)\|=1$ 的约束由 SVD 自然给出；作垂距时再对 $(a,b)$ 归一化）。这与点云配准章用 SVD/主成分拟合平面、直线是同一道线性代数题，只是维度低了一维。

**残差与雅可比。** 点 $(x,y)$ 到直线的垂直距离 $d=(a x+b y+c)/\sqrt{a^2+b^2}$；分母 $\sqrt{a^2+b^2}$ 是*固定常数*，可并入信息矩阵而略去，于是直接取标量残差 $e_i=a_i x_i^W+b_i y_i^W+c_i$。它对世界点坐标的导数恰是直线系数 $\partial e/\partial\mathbf{p}^W=[a_i,\,b_i]$。再用链式法则乘上 [式 (9.4)](#eq-slam2d-p2p-J) 的 $\partial\mathbf{p}^W/\partial\mathbf{x}$：

<a id="eq-slam2d-p2l-J"></a>

$$
\frac{\partial e_i}{\partial\mathbf{x}}
=\frac{\partial e_i}{\partial\mathbf{p}_i^W}\frac{\partial\mathbf{p}_i^W}{\partial\mathbf{x}}
=\Big[\,a_i,\;\; b_i,\;\; -a_i\rho_i\sin(\alpha_i+\theta)+b_i\rho_i\cos(\alpha_i+\theta)\,\Big]\;\in\;\mathbb{R}^{1\times 3}. \tag{9.6}
$$

注意残差从二维（点到点）降成了*标量*：点到线只惩罚法向偏离、不约束沿线滑动。这不是缺陷而是特点——它在「沿墙滑动」的方向上给出*零梯度*，等于对切向天然「放手」。这个代数事实在长走廊场景里会带来一个具体后果（走廊方向估不准），[第 9.6.3 节](#sec-slam2d-degeneracy) 会回到这里。其余步骤（最近邻、$\mathbf{H}/\mathbf{b}$ 累加、更新）与点到点完全相同。

<a id="sec-slam2d-lf"></a>
## 似然场扫描匹配
点到点 ICP 有一处费时：每轮迭代都要*重找*一遍最近邻。可以把它想成给每个当前点和它的最近邻之间接一根弹簧，位姿一动、弹簧就得全部拆掉重接——每次迭代都要重建一次近邻关系，代价不小。

似然场（likelihood field，也叫高斯似然场）换一种思路来省掉这次重建。它不再逐点接弹簧，而是把目标点云一次性摊成一片*场*——不妨把这片场想成一圈磁场：每个目标点像一小块磁铁，当前帧的点落进来就被吸向最近的结构。具体说，每个目标点周围场值随距离升高（离结构越远、值越大），整张地图叠起来，得到一张对每个位置都标了「到最近障碍物有多远」的图；当前帧的点读到的场值就是它「偏离最近结构的程度」，沿场的负梯度下滑，就滑向了最近的结构（这一步「吸引」正是负梯度下降）。关键在于：场可以预先算好、反复查，不必每轮重建近邻关系——查一次表就是 $O(1)$。这是本章相对标准 ICP 最重要的加速思想，也是 Hector SLAM [Kohlbrecher et al., 2011] 一类系统的数学内核。

**从最近邻到距离变换图。** 「每个目标点周围场值随距离升高、整张地图叠起来」这件事，在图像处理里有个现成的名字：**距离变换图**（distance transform / distance map）——它对每个像素赋上「到最近前景点的距离」。把目标点云当前景，算一次距离变换，就得到似然场。有了它，查询任意点的「误差」只需读它所在像素的场值，无需 K-d 树。[图 9.2](#fig-slam2d-lf) 画出一帧二维扫描及其似然场：每个扫描点周围晕开一团亮斑，离扫描点越远越暗（场值越大）。

<a id="fig-slam2d-lf"></a>

![图 9.2](assets/fig_slam2d_lf.svg)

*图 9.2：二维扫描数据（a）与其对应的似然场（b，对照高翔图 6-5 示意）。每个扫描点周围晕开一片随距离升高的场，整体叠成距离变换图；当前帧落入场后沿负梯度被引向最近结构。场有*有效范围*与*分辨率*，实现中可用预生成模板「贴」出。*

**目标函数与雅可比（链式法则 + 图像梯度）。** 考虑当前帧某点 $\mathbf{p}_i^B$ 经位姿 $\mathbf{x}$ 变到世界点 $\mathbf{p}_i^W$。设世界系下有似然场 $\pi(\cdot)$，该点落入读到场值 $\pi(\mathbf{p}_i^W)$（定义为「偏离最近结构的程度」，越小越好）。位姿估计就是最小化所有点的场值：

<a id="eq-slam2d-lf-obj"></a>

$$
\mathbf{x}^*=\arg\min_{\mathbf{x}}\sum_{i=1}^n\big\|\pi(\mathbf{p}_i^W)\big\|_2^2. \tag{9.7}
$$

$\pi$ 对位姿的雅可比由链式法则拆成「场对世界点」乘「世界点对位姿」：

<a id="eq-slam2d-lf-chain"></a>

$$
\frac{\partial\pi}{\partial\mathbf{x}}=\frac{\partial\pi}{\partial\mathbf{p}_i^W}\cdot\frac{\partial\mathbf{p}_i^W}{\partial\mathbf{x}}. \tag{9.8}
$$

后一项已是 [式 (9.4)](#eq-slam2d-p2p-J)——又一次用上了那个 $2\times 3$。前一项需要把世界点按分辨率 $s$（像素/米）采到图像坐标 $\mathbf{p}_i^f=s\,\mathbf{p}_i^W+\mathbf{c}$（$\mathbf{c}$ 为图像中心偏移，因为图像原点在左上角、而世界零点常取在中心），于是「场对世界点」的导数 = 图像缩放 $s$ 乘*图像梯度*：

<a id="eq-slam2d-lf-grad"></a>

$$
\frac{\partial\pi}{\partial\mathbf{p}_i^W}=\frac{\partial\pi}{\partial\mathbf{p}_i^f}\frac{\partial\mathbf{p}_i^f}{\partial\mathbf{p}_i^W}=s\,[\Delta\pi_x,\;\Delta\pi_y], \tag{9.9}
$$

其中 $[\Delta\pi_x,\Delta\pi_y]$ 是似然场图像上的梯度——因为场被定义成*光滑*函数，可用相邻像素差分可靠地估出来。两式相乘，得到每个残差对位姿的 $1\times 3$ 雅可比：

<a id="eq-slam2d-lf-J"></a>

$$
\frac{\partial\pi}{\partial\mathbf{x}}=\big[\,s\,\Delta\pi_x,\;\; s\,\Delta\pi_y,\;\; -s\,\Delta\pi_x\,\rho_i\sin(\alpha_i+\theta)+s\,\Delta\pi_y\,\rho_i\cos(\alpha_i+\theta)\,\big]. \tag{9.10}
$$

有了它便可用高斯-牛顿迭代配准。和点到点 ICP 相比，似然场把「每轮重找最近邻」换成了「每轮查表 + 读图像梯度」，且场可*预生成*并与子地图绑定，非常适合 Scan-to-Map（[第 9.5 节](#sec-slam2d-submap)）。下面给两种实现，数学完全一致、区别只在「谁来管迭代」。

**实现一：高斯-牛顿 + 预生成模板。** 生成似然场最朴素的办法：对目标点云的每个点，「贴」一个预先算好的*固定大小模板*（如 $20$ 像素半径，每个模板像素存它到中心的距离）。遍历所有目标点、把模板盖上去、每个像素取各次覆盖的*最小*距离，就得到一张距离变换图（实现里常用 $1000\times 1000$、分辨率 $20$ 像素/米的 `cv::Mat`，对应世界系约 $\pm 25$ m 的覆盖范围）。[^1]配准时把 ICP 的「残差 + 雅可比」换成似然场的「场值 + 图像梯度」即可。

**代码：似然场生成与高斯-牛顿配准要点（对照高翔 likelihood_field.cc）**

```cpp
// 预生成模板:每个模板像素存其到中心的距离（场值）
void LikelihoodField::BuildModel() {
  const int range = 20;                  // 模板半径（像素）
  for (int x = -range; x <= range; ++x)
    for (int y = -range; y <= range; ++y)
      model_.emplace_back(x, y, std::sqrt(x*x + y*y)); // (dx, dy, residual)
}
// 把模板"贴"到每个目标点 -> 距离变换图 field_
void LikelihoodField::SetTargetScan(Scan2d::Ptr scan) {
  field_ = cv::Mat(1000, 1000, CV_32F, 30.0);          // 初值=大距离
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    float r = scan->ranges[i]; if (r < range_min || r > range_max) continue;
    double a = angle_min + i * angle_increment;
    double x = r*std::cos(a)*resolution_ + 500;        // 世界点 -> 图像坐标（resolution_ 即 s）
    double y = r*std::sin(a)*resolution_ + 500;
    for (auto& m : model_) {                            // 贴模板，取最小场值
      int xx = int(x + m.dx_), yy = int(y + m.dy_);
      if (xx>=0 && xx<field_.cols && yy>=0 && yy<field_.rows
          && field_.at<float>(yy, xx) > m.residual_)
        field_.at<float>(yy, xx) = m.residual_;
    }
  }
}
// 配准时（每点）:读场值作残差，读图像梯度构雅可比
// e        = field_.at<float>(pf.y, pf.x);              // 式 (slam2d-lf-obj)
// dx_img   = 0.5*(field_(y, x+1) - field_(y, x-1));     // 图像 x 梯度
// dy_img   = 0.5*(field_(y+1, x) - field_(y-1, x));     // 图像 y 梯度
// J << res*dx_img, res*dy_img,
//      -res*dx_img*r*sin(a+th) + res*dy_img*r*cos(a+th); // 式 (slam2d-lf-J)，res 即 s
```

**实现二：图优化（g2o 一元边）。** 若用图优化器（g2o/Ceres），可以更方便地切换迭代策略、加鲁棒核。把 $\mathrm{SE}(2)$ 位姿设为顶点 `VertexSE2`，每个扫描点对应一条*一元边* `EdgeSE2LikelihoodField`：其 `computeError` 读场值作残差、`linearizeOplus` 读图像梯度构 [式 (9.10)](#eq-slam2d-lf-J)。

**代码：似然场的 g2o 一元边（顶点 + 边，对照高翔 g2o_types.h）**

```cpp
class VertexSE2 : public g2o::BaseVertex<3, SE2> {
public:
  void setToOriginImpl() override { _estimate = SE2(); }
  void oplusImpl(const double* update) override {       // 平移在世界系相加, 朝向右乘
    _estimate.translation()[0] += update[0];
    _estimate.translation()[1] += update[1];
    _estimate.so2() = _estimate.so2() * SO2::exp(update[2]);
  }
};
class EdgeSE2LikelihoodField : public g2o::BaseUnaryEdge<1, double, VertexSE2> {
public:
  void computeError() override {                          // 残差 = 场值
    auto* v = static_cast<VertexSE2*>(_vertices[0]);
    Vec2d pw = v->estimate() * Vec2d(range_*std::cos(angle_), range_*std::sin(angle_));
    Vec2i pf = (pw*resolution_ + center_).cast<int>();
    if (IsInside(pf)) _error[0] = field_image_.at<float>(pf[1], pf[0]);
    else { _error[0] = 0; setLevel(1); }                  // 出界点降权
  }
  void linearizeOplus() override { /* 读图像梯度构 1x3 雅可比，式 (slam2d-lf-J) */ }
};
```

> [!WARNING]
> **练习：想一想：似然场为什么快、局限又在哪里**
>
> 似然场把「近邻搜索」降为 $O(1)$ 查表，代价是有效范围与分辨率有限：离任何障碍物都很远的点读到的是「饱和」的大场值、梯度近零，给不出有效约束。这意味着似然场对*初值*仍敏感——初值偏太远，点就落到场外去了。[第 9.5.2 节](#sec-slam2d-mrlc) 的多分辨率金字塔正是为缓解这一点：在低分辨率（场覆盖更宽、有效范围更大）下先粗配、再逐级精化。请先预判：若把模板半径从 $20$ 像素调到 $5$ 像素，收敛域会变大还是变小？精度呢？

<a id="sec-slam2d-grid"></a>
## 占据栅格地图：log-odds 与 Bresenham
扫描匹配解决了「定位」，接下来是「建图」：把配准好的扫描刷成一张可供导航的二维地图。最广泛使用的形式是**占据栅格地图**（occupancy grid）——把平面划成许多小格，每格存一个「被障碍物占据」的概率。栅格与图像天然一一对应，可用 OpenCV 存取与可视化。对多数轮式机器人，我们只关心每格的*可通行性*（有没有物体占据），并不在意复杂语义。

这里立刻撞上前置自测里那个问题：多次观测互相矛盾时（这一帧说这格有障碍、下一帧说没有）怎么融合？答案是一套很干净的概率滤波——**log-odds 二值贝叶斯滤波**。它是占据栅格建图绕不开的前置，本节就地把它推透（三维八叉树 OctoMap 用的是同一套内核，只是把平面栅格换成八叉树，见 [第 16 章](16_稠密建图.md)）。

<a id="sec-slam2d-logodds"></a>
### 占据概率与 log-odds 二值贝叶斯滤波
**两类物理含义：末端占据、连线空闲。** 一束激光其实一次给出两条信息。其一，末端点表示「这里有障碍物」；其二，从传感器中心到末端点的*连线*表示「这一路是空的、可通行」。注意第二条要先*算出*这条连线经过哪些栅格，这就是**光线投射**（ray casting）与**栅格化**（rasterization），下一小节专讲。占据栅格更新的直觉逻辑：某格反复被观测为障碍 $\Rightarrow$ 占据概率升向 $1$；反复被观测为空 $\Rightarrow$ 降向 $0$；从未被观测 $\Rightarrow$ 停在 $0.5$（未知）。下面把这套「升/降」推成一个精确的递推。

**把「反复观测」推成一条加法递推。** 把一块栅格 $m$ 看成一个二值变量：占据（记 $m$）或空闲（记 $\neg m$）。我们要的是给定历次观测 $z_{1:t}$（每次观测都连着当时的机器人位姿）后，这格的占据后验 $p(m\mid z_{1:t})$。关键要求是*可递推*：第 $t$ 次观测来了，如何用上一次的结果 $p(m\mid z_{1:t-1})$ 直接更新，而不必回头重算所有历史？对最新观测用贝叶斯公式，并借静态世界与马尔可夫假设（当前观测只依赖该格状态、与历史独立）：

<a id="eq-slam2d-bayes"></a>

$$
p(m\mid z_{1:t})=\frac{p(z_t\mid m)\,p(m\mid z_{1:t-1})}{p(z_t\mid z_{1:t-1})}. \tag{9.11}
$$

这里 $p(z_t\mid m)$ 是「已知占据、看到这次读数的概率」，也就是正向测量模型——激光读数是连续高维的，直接建它并不方便。工程上好建的是它的反面：给定一次观测，这格占据的概率 $p(m\mid z_t)$，即**逆传感器模型**（inverse sensor model）。对它再用一次贝叶斯把 $p(z_t\mid m)$ 换掉：$p(z_t\mid m)=p(m\mid z_t)\,p(z_t)/p(m)$。代回 [式 (9.11)](#eq-slam2d-bayes)，并对空闲 $\neg m$ 写出完全对称的一式，两式*相除*（占据与空闲的*几率比* odds）——$p(z_t)$、$p(z_t\mid z_{1:t-1})$ 这两个与格状态无关的量在相除时全部约掉：

<a id="eq-slam2d-odds"></a>

$$
\frac{p(m\mid z_{1:t})}{p(\neg m\mid z_{1:t})}
=\underbrace{\frac{p(m\mid z_t)}{p(\neg m\mid z_t)}}_{\text{本次观测}}\cdot
\underbrace{\frac{p(m\mid z_{1:t-1})}{p(\neg m\mid z_{1:t-1})}}_{\text{历史}}\cdot
\underbrace{\frac{p(\neg m)}{p(m)}}_{\text{扣掉先验}}. \tag{9.12}
$$

几率比连乘还是不好累加。定义**对数几率**（log-odds）$\ell(m)=\log\dfrac{p(m)}{1-p(m)}$，对 [式 (9.12)](#eq-slam2d-odds) 取对数——*乘法就变成了加法*：

<a id="eq-slam2d-logodds-update"></a>

$$
\ell_t=\ell_{t-1}+\underbrace{\ell_{\mathrm{inv}}(z_t)}_{\text{逆传感器模型}}-\;\ell_0, \tag{9.13}
$$

其中 $\ell_t$ 是 $t$ 时刻该格的对数几率，$\ell_{\mathrm{inv}}(z_t)=\log\frac{p(m\mid z_t)}{1-p(m\mid z_t)}$ 是本次观测的逆传感器模型对数几率，$\ell_0=\log\frac{p(m)}{1-p(m)}$ 是先验对数几率（若先验 $p(m)=0.5$，则 $\ell_0=0$、这一项消失）。这就是二值贝叶斯滤波的对数几率形式：*每来一次观测，只把逆传感器模型的对数几率增量加上去*（并减掉先验以免每次重复计入）。

逆传感器模型给出这个增量：末端点*命中*的格 $\Rightarrow$ 加一个正量 $\ell_{\mathrm{occ}}>0$（如取 $p=0.7$，$\ell_{\mathrm{occ}}\approx+0.85$）；连线*穿过*的格 $\Rightarrow$ 加一个负量 $\ell_{\mathrm{free}}<0$（如取 $p=0.4$，$\ell_{\mathrm{free}}\approx-0.41$）；这束激光*没扫到*的格 $\Rightarrow$ 加 $0$、不更新。要拿回概率，把 [式 (9.13)](#eq-slam2d-logodds-update) 反解即可：

<a id="eq-slam2d-logodds-recover"></a>

$$
p(m\mid z_{1:t})=1-\frac{1}{1+\exp(\ell_t)}=\operatorname{sigmoid}(\ell_t). \tag{9.14}
$$

**为什么绕到对数域。** 比起直接乘概率，绕到对数域有三处好。其一是乘变加：贝叶斯递推本是连乘，取对数后成累加，每次观测只做一次 $O(1)$ 加法，天然增量、易并行。其二是数值稳：反复乘小于 $1$ 的概率会下溢到零，对数域全程加减、不会溢出。其三是对称、好钳位：$\ell=0$ 恰对应 $p=0.5$（未知），$\ell$ 越正越占据、越负越空闲，关于 $0$ 对称，而且给 $\ell$ 设上下限一钳位，就能防某格被少数几次观测「焊死」（$\ell$ 冲得太大后，一次相反观测扳不回来）。这套机制还顺带过滤动态物体：一个人先站进某格（几帧 $+\ell_{\mathrm{occ}}$、$\ell$ 升），再走开（几帧 $+\ell_{\mathrm{free}}$、$\ell$ 降回），一升一降之后该格判空——占据栅格因此能滤掉暂时经过的动态障碍。

<a id="fig-slam2d-raycast"></a>

![图 9.3](assets/fig_slam2d_raycast.svg)

*图 9.3：二维激光的占据栅格与投射过程（对照高翔图 6-7 重绘）。激光从传感器中心射向末端点，沿途穿过的栅格被判「空闲」（蓝、$+\ell_{\mathrm{free}}$），末端点所在栅格被判「占据」（红、$+\ell_{\mathrm{occ}}$）。把连续激光线转成栅格是一个*栅格化*过程，下一小节用 Bresenham 整数画线实现。*

**工程化：用灰度计数代替 $\exp/\log$。** 严格的 log-odds 更新要在 [式 (9.14)](#eq-slam2d-logodds-recover) 里做 $\exp$、可视化时再取 $\log$，逐格算偏重。工程里有一个常用近似：直接拿 $8$ 位图像灰度（$0\!\sim\!255$）当对数几率的*整数代理*。约定 $127$ 为未知（对应 $\ell=0$）；每次观测为障碍就把该格灰度计数减一（变黑、趋占据），观测为空就加一（变白、趋通行），并钳位上下限（如 $[117,137]$ 附近）。这等价于把逆传感器模型的增量取成定步长 $\pm 1$（灰度与 $\ell$ 方向相反只是「黑=占据」的显示约定），既保住了「多次观测才确信」的滤波效果与钳位行为，又省去了 $\exp/\log$，实现极简、并发友好。最后把灰度二值化（离 $127$ 足够远即显黑/白）即得占据栅格图。

<a id="sec-slam2d-bresenham"></a>
### Bresenham 整数画线
上面反复用到「连线穿过的栅格」，但一条从 $\mathbf{p}_1$（传感器）到 $\mathbf{p}_2$（末端）的连线经过哪些格，本身要算。最经典的算法是 **Bresenham**——只用整数加减就把一条直线*栅格化*。它完全避开浮点与除法，因而极快、并发友好，这对动辄数十万格的栅格刷新至关重要。

**从浮点斜率到纯整数判据。** 先看朴素想法：记 $[\mathrm{d}x,\mathrm{d}y]=\mathbf{p}_2-\mathbf{p}_1$，取增量较大的轴作主轴（设为 $x$）；从 $\mathbf{p}_1$ 出发，每当 $x$ 自增 $1$，与真实直线的纵向误差就累加斜率 $\mathrm{d}y/\mathrm{d}x$，误差超过 $0.5$ 就让 $y$ 自增 $1$、误差减 $1$。问题在斜率 $\mathrm{d}y/\mathrm{d}x$ 和阈值 $0.5$——都是浮点。Bresenham 的关键技巧是把这套判断*同乘 $2\mathrm{d}x$*：令初始误差 $e=-\mathrm{d}x$，每当 $x$ 自增 $1$ 就 $e\mathrel{+}=2\mathrm{d}y$；若 $e\ge 0$ 则 $y$ 自增 $1$、$e\mathrel{-}=2\mathrm{d}x$。同乘一个正数不改变任何判断的符号，却把除法和 $0.5$ 全消掉了，*只剩整数加法与乘 $2$*。若 $y$ 是主轴，交换 $x,y$ 的角色即可。[^2]

**代码：Bresenham 画线刷占据栅格（对照高翔 occupancy_map.cc）**

```cpp
void OccupancyMap::BresenhamFilling(const Vec2i& p1, const Vec2i& p2) {
  int dx = p2.x()-p1.x(), dy = p2.y()-p1.y();
  int ux = dx > 0 ? 1 : -1,  uy = dy > 0 ? 1 : -1;     // 步进方向
  dx = std::abs(dx); dy = std::abs(dy);
  int x = p1.x(), y = p1.y();
  if (dx > dy) {                                        // x 为主轴
    int e = -dx;
    for (int i = 0; i < dx; ++i) {
      x += ux;  e += 2*dy;
      if (e >= 0) { y += uy; e -= 2*dx; }
      if (Vec2i(x, y) != p2) SetPoint(Vec2i(x, y), false); // 沿途=空闲
    }
  } else {                                              // y 为主轴:x/y 互换
    int e = -dy;
    for (int i = 0; i < dy; ++i) {
      y += uy;  e += 2*dx;
      if (e >= 0) { x += ux; e -= 2*dy; }
      if (Vec2i(x, y) != p2) SetPoint(Vec2i(x, y), false);
    }
  }
}
// SetPoint:occupy=true 则计数趋黑（占据），false 则趋白（空闲），钳位上下限
```

<a id="sec-slam2d-template"></a>
### 模板法：用空间换计算稳定性
Bresenham 对每条激光线逐格栅格化，当激光角分辨率很高、或测距很远（如量程 $100\!\sim\!200$ 米）时会很费时。**模板法**（template）反过来做：预先算好一个固定大小的模板区域，模板内每个格存它相对传感器的「距离 + 夹角」；刷地图时遍历模板格，把模板格在某角度上的距离与该角度激光实际测到的距离比较——模板距离*小于*激光测距 $\Rightarrow$ 该格在障碍物之前，空闲；*约等于* $\Rightarrow$ 占据；*大于* $\Rightarrow$ 在障碍物之后，不更新。这样总计算量只与模板点数线性相关（固定），不随激光线数/量程膨胀，且天然并行。

实测对比：模板法刷一帧约需 $10\!\sim\!20$ ms，Bresenham 直线法不到 $1$ ms，差异显著——因为模板法的更新点数（几十万）远多于直线法（几百点）。但当激光角分辨率很高或测距很远时，模板法可限制计算范围（只更新模板覆盖区），反而省时。两法各有适用边界：近距高线数用直线法，远量程稀疏用模板法（[表 9.1](#tab-slam2d-raster)）。这也呼应一条工程通则——用空间（预生成结构）换时间，与似然场「预生成模板贴场」是同一个做法。

<a id="tab-slam2d-raster"></a>

*表 9.1：两种栅格化方法对照（高翔图 6-7、6-8 实测）*

| 方法 | 原理 | 适用 | 单帧耗时 |
|:---|:---|:---|:---|
| Bresenham 直线法 | 对每条激光线整数画线，沿途空闲、末端占据 | 近距、激光线数有限 | $<1$ ms |
| 模板法 | 预生成「距离+夹角」模板，比较模板距离与实测距离 | 远量程、高角分辨率（可限范围） | $10\!\sim\!20$ ms |

<a id="sec-slam2d-submap"></a>
## 子地图与多分辨率回环
定位和建图都有了，剩下第四块：绕圈回来时的回环。把扫描匹配与占据栅格拼起来，再引入**子地图**（submap）这一中间层，回环与全局调整就能处理得很干净。子地图是介于「单帧」与「全局地图」之间的组织方式：把若干相邻帧归并成一个有*独立位姿*的局部地图。早期 SLAM 用单张全局地图，处理回环时牵一发动全身；子地图把地图*分块*，回环时只需调整块与块之间的相对关系，灵活得多。

<a id="sec-slam2d-submap-se2"></a>
### $\mathrm{SE}(2)$ 子地图：分离 $\mathbf{T}_{WS}$ 与 $\mathbf{T}_{SC}$
每个子地图带一个可随时调整的位姿 $\mathbf{T}_{WS}\in\mathrm{SE}(2)$（$W$ 世界系、$S$ 子地图系）。Scan-to-Map 配准时，实际算的是当前扫描相对*当前子地图*的位姿 $\mathbf{T}_{SC}$（$C$ 当前扫描系）。于是每帧的世界位姿是两段复合：

<a id="eq-slam2d-twc"></a>

$$
\mathbf{T}_{WC}=\mathbf{T}_{WS}\,\mathbf{T}_{SC}. \tag{9.15}
$$

这种分离的要害是把**子地图位姿** $\mathbf{T}_{WS}$ 拎成独立变量。日常每帧配准只解*帧相对子地图*的 $\mathbf{T}_{SC}$（算完即固定）；而当回环要调整整张地图形状时，*只需*改各子地图的 $\mathbf{T}_{WS}$，无须再动子地图*内部*的每帧 $\mathbf{T}_{SC}$。这正是回环能把子地图当作*基本单元*的原因——子地图数远少于关键帧数，位姿图规模小得多、优化更快（代价是子地图级回环修不了单个子地图*内部*的畸变，故有些系统仍以关键帧为单元，见 [第 9.6 节](#sec-slam2d-discuss)）。

**基于子地图的 2D SLAM 主循环。** 每个子地图*同时*持有一个占据栅格和一个似然场——似然场供配准、栅格供建图与可视化。主循环按下面逻辑走：

1.  当前扫描与*当前*子地图做似然场配准，得 $\mathbf{T}_{SC}$，再由 [式 (9.15)](#eq-slam2d-twc) 得世界位姿；

2.  把该帧刷进当前子地图的占据栅格，并据新栅格更新似然场图像；

3.  若机器人移动/转动超阈值，取为*关键帧*并加入当前子地图；

4.  若机器人移出当前子地图范围（出现「界外点」），或当前子地图关键帧数超上限（如 $>50$），就以当前帧为中心*新建*子地图（并把旧子地图最近的几个关键帧复制进新子地图，方便后续配准的初始衔接），把旧子地图存入历史；

5.  合并所有子地图的栅格即得全局地图。

**代码：子地图配准 + 建图（对照高翔 submap.cc / mapping_2d.cc）**

```cpp
bool Submap::MatchScan(std::shared_ptr<Frame> frame) {
  field_.SetSourceScan(frame->scan_);
  field_.AlignG2O(frame->pose_submap_);                 // 配到本子地图，得 T_SC
  frame->pose_ = pose_ * frame->pose_submap_;            // T_WC = T_WS * T_SC，式(slam2d-twc)
  return true;
}
void Submap::AddScanInOccupancyMap(std::shared_ptr<Frame> frame) {
  occu_map_.AddLidarFrame(frame, OccupancyMap::GridMethod::MODEL_POINTS); // 刷栅格
  field_.SetFieldImageFromOccuMap(occu_map_.GetOccupancyGrid());          // 据栅格更新似然场
}
// 外层主循环 Mapping2D::ProcessScan:用上一帧位姿作初值 -> MatchScan -> 刷栅格
//   -> IsKeyFrame() 取关键帧 -> 若 HasOutsidePoints() 或关键帧>50 则 ExpandSubmap()
```

<a id="sec-slam2d-mrlc"></a>
### 多分辨率回环检测：金字塔与 BnB 同源
**回环配准为什么不同于里程计配准。** 里程计配准基于连续运动，初值（上一帧位姿）离最优解很近；而回环的位姿初值由*累积漂移*决定，可能离最优解很远。直接拿 ICP/似然场去配回环，极易陷进错误的局部极小。还有一层限制在候选检测本身：「哪些历史子地图与当前帧空间相近」是按当前估计轨迹判断的，若累积误差已大到把估计位置带偏了实际回环区域，候选就会漏检——用这种邻近检测，须对累积误差的量级心里有数。所以回环配准都要在原配准之上增强对大偏差初值的处理：网格搜索、粒子滤波、**分支定界**（Branch-and-Bound, BnB）、**金字塔（多分辨率）**。其中金字塔与分支定界最实用，且二者原理*同源*——本小节先讲金字塔，再把它和 BnB 并排对照。

**多分辨率（由粗至精）：用宽场换大收敛域。** 金字塔回环（也叫由粗至精 coarse-to-fine、多分辨率 multi-resolution）的思路：在原似然场之外，再造几张不同分辨率的似然场。低分辨率下，每个障碍物形成的似然场物理尺寸更大（场覆盖更宽、有效范围更广），能容忍更差的初值，代价是形状细节变模糊。于是先在低分辨率粗配，把结果投影到高分辨率精配，逐级收敛（[图 9.4](#fig-slam2d-pyramid)）。典型用四层场、每上一层图像缩小一半。这正回答了 [第 9.3 节](#sec-slam2d-lf) 末尾那个问题——多分辨率是缓解似然场「初值敏感」的标准做法。

<a id="fig-slam2d-pyramid"></a>

![图 9.4](assets/fig_slam2d_pyramid.svg)

*图 9.4：多分辨率似然场金字塔（对照高翔图 6-12 示意）。越上层图像越小、似然场覆盖越宽、有效范围越大、可容忍越差的初值；先在低分辨率粗配、结果逐级投影回高分辨率精化。这与分支定界（BnB）「先在粗分辨率定界、再细化搜索」是同一思路的两种实现。*

**匹配阈值与单线激光的视场限制。** 回环匹配是否成功，判据是「内点（inlier）比例超过阈值」。这个阈值是回环检测的关键超参，体现敏感度的取舍：阈值高则更准更严，但可能漏检（要机器人完全回到原点、同朝向才认）；阈值低则更灵敏，但可能误检（认下错误回环）。一个常被忽视的工程约束：单线激光雷达视场往往不是 $360^\circ$（如某些只有 $270^\circ$），机器人回到旧地时朝向可能不同，导致当前扫描与历史子地图虽在同一位置却只*部分重叠*。为容忍部分匹配，阈值不能设太高——高翔实测在 $270^\circ$ 视场下取约 $40\%$ 的内点比例阈值。

**对照 Cartographer 的分支定界（BnB）。** 高翔用金字塔做*近似*的由粗至精搜索；Cartographer [Hess et al., 2016] 则用**分支定界**做*精确*（保证全局最优）的窗口搜索——这也顺便补上了[第 6 章](06_回环检测.md)没展开的一处空白。BnB 把「在一个位姿窗口内找最高匹配分」建模成一棵搜索树：每个节点代表一个位姿子区间，先在粗分辨率上为该子区间算一个匹配分的上界（这是 bound 一步）；若这个上界都低于当前已知最优解，就把整个子区间剪掉、不再细化（branch 一步的反面），否则继续二分细化、下探更精的分辨率。

金字塔与 BnB 的*共性*是：都用多分辨率栅格、都先粗后精。*区别*是：金字塔在每层各做一次配准（局部、近似、快），BnB 在每层对若干子区间算定界并剪枝（全局最优、有理论保证、稍慢）。看清这层对应，就能在「要快」与「要全局最优」之间按需选型——同一个「用粗分辨率换大收敛域」的思想，金字塔把它用成一个快速启发式，BnB 把它用成一个带最优性保证的精确搜索。这个对照的价值不止于本章：[第 8 章](08_激光SLAM.md) 的三维离线回环用多分辨率 NDT 级联，走的也是金字塔这一路。

<a id="sec-slam2d-pgo"></a>
### 基于子地图的回环修正：$\mathrm{SE}(2)$ 位姿图
一旦多分辨率匹配成功，拿到当前帧与某历史子地图的配准关系，就启动一次回环修正——一个 $\mathrm{SE}(2)$ 上的**位姿图**（pose graph）问题，以*子地图位姿*为优化变量。

**把匹配结果换算成子地图间相对位姿。** 设历史子地图 $S_1$ 位姿 $\mathbf{T}_{WS_1}$、当前帧位姿 $\mathbf{T}_{WC}$、当前所在子地图 $S_2$ 位姿 $\mathbf{T}_{WS_2}$。多分辨率匹配实际算的是当前帧在 $S_1$ 中的相对位姿 $\mathbf{T}_{S_1 C}$，于是 $S_1$ 与 $S_2$ 的相对位姿是

<a id="eq-slam2d-Ts1s2"></a>

$$
\mathbf{T}_{S_1 S_2}=\mathbf{T}_{S_1 C}\,\mathbf{T}_{WC}^{-1}\,\mathbf{T}_{WS_2}. \tag{9.16}
$$

（代入 $\mathbf{T}_{S_1 C}=\mathbf{T}_{WS_1}^{-1}\mathbf{T}_{WC}$ 即见中间的 $\mathbf{T}_{WC}\mathbf{T}_{WC}^{-1}$ 相消、化回 $\mathbf{T}_{WS_1}^{-1}\mathbf{T}_{WS_2}$，验证了这条换算。）

**位姿图残差与鲁棒验证。** 位姿图的观测有两类：*相邻*子地图之间的相对位姿，以及*回环*检测算出的两子地图相对位姿。设回环测得 $S_1,S_2$ 的相对位姿为 $\mathbf{T}_{S_1 S_2}$，残差就是「当前估计的相对位姿」与「回环测得的相对位姿」之差，在 $\mathrm{SE}(2)$ 上用 $\mathrm{Log}$ 取出：

<a id="eq-slam2d-pg-e"></a>

$$
\mathbf{e}=\mathrm{Log}\!\left(\mathbf{T}_{WS_1}^{-1}\,\mathbf{T}_{WS_2}\,\mathbf{T}_{S_1 S_2}^{-1}\right)\;\in\;\mathbb{R}^3. \tag{9.17}
$$

其雅可比交给优化器自动求导（g2o/Ceres）。这里的乘法次序值得留意：把 $\mathbf{T}_{S_1S_2}^{-1}$ 放在右边与放在左边（$\mathrm{Log}(\mathbf{T}_{S_1S_2}^{-1}\mathbf{T}_{WS_1}^{-1}\mathbf{T}_{WS_2})$，g2o 的常见写法）都在真值处为零，是同样合法的残差，两者相差一个伴随 $\mathrm{Ad}(\mathbf{T}_{S_1S_2})$。但它们配的信息矩阵不同：回环测量的不确定度通常给在*测量自身的坐标系*下，那对应的是左乘写法；用本式而仍套同一个常数信息矩阵，等于给这条边加了一个随 $\mathbf{T}_{S_1S_2}$ 变化的加权。本章的回环协方差本就按经验设成各向同性、并靠下面的几何验证兜底，这个差别可以忽略；若要按标定出的各向异性协方差加权，就得把信息矩阵一并作伴随变换，或者改用左乘写法。为防*假回环*污染全局，加一道几何验证：回环修正引入的累积误差不应过大，否则把该回环当异常值剔除。这与[第 6 章](06_回环检测.md)的鲁棒 PGO 抗假回环、[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)的鲁棒核一脉相承，本章只补出 $\mathrm{SE}(2)$ 的具体残差形式 [式 (9.17)](#eq-slam2d-pg-e)，通用鲁棒后端直接取用那两章的结论。把「开/关回环」的全局地图并排一看，就能直观看到中间区段的重影被回环修正抹平。

**代码：$\mathrm{SE}(2)$ 回环约束与位姿图优化要点（对照高翔 loop_closing.cc）**

```cpp
struct LoopConstraints {                 // 一个回环约束:两子地图 id + 相对位姿
  size_t id_submap1_, id_submap2_;  SE2 T12_;  bool valid_ = true;
};
// 1) 候选检测:当前帧与历史子地图空间近、时间远（跳过最近 submap_gap_ 个）
//    且距离 < candidate_distance_th_（如 15 m）
// 2) 多分辨率匹配验证:mr_field->AlignG2O(init_guess) 成功 -> 算 T_S1S2 (式 slam2d-Ts1s2)
// 3) Optimize():以各子地图位姿为顶点，相邻边 + 回环边构 g2o 位姿图，
//    回环边挂 RobustKernelHuber(delta) 抗假回环;优化结果直接更新各 T_WS
//    （注意:本实现把回环串在主循环里;工程上常独立线程，加锁/解锁）
```

<a id="sec-slam2d-discuss"></a>
## 讨论：退化、畸变与工程陷阱
至此我们拼出了一个相对完整的、基于子地图的 2D SLAM。本节讲几类*实践中明显多于理论*的问题——它们决定一个 2D SLAM 系统能否真正落地。

<a id="sec-slam2d-distortion"></a>
### 运动畸变
激光雷达是周期旋转的传感器，转一周约需 $100$ ms。它设计时并不考虑机器人底盘本身也在动：底盘静止时，传感器转 $360^\circ$ 对应物理世界的 $360^\circ$；底盘运动时，激光转满一圈对应的物理朝向就略大于或略小于 $360^\circ$，且底盘平移也会改变各激光点的实际测距——这就是**运动畸变**（motion distortion）。去畸变的基本思路：拿到激光周期起始与终止时刻的位姿，对每个激光点按其采集时刻内插补偿。难点在「刚拿到激光数据时还没估出位姿，而去畸变又依赖位姿」这个鸡生蛋问题——有 IMU 时可用它在 $100$ ms 内的短时积分预测这段运动（去畸变四法及三维细节见 [第 8 章](08_激光SLAM.md) 的去畸变一节）。

<a id="sec-slam2d-glass"></a>
### 玻璃、镜面、反光与震动
激光测的是发射与反射之间的飞行时间，被测物的表面性质会显著影响读数：

- **玻璃**：表面可能引起激光*部分*反射、也可能*穿透*，导致玻璃墙在地图上被刷成断断续续的障碍物（图上「透视」）。

- **镜面**：打到镜面的激光被*镜像*反射到另一区域，表现为该方向测距异常变长，镜面物体本身在地图上*测不出*。

- **反光/低反射率**：黑色吸光面回波弱、远处稀疏面回波丢失，造成空洞。

除表面性质外，机器人*震动*也会破坏二维模型：震动使传感器不再水平，测距一致性变差；激光打到地面或斜坡上时，读数不再符合「同一高度水平切片」的栅格假设，会刷出本不存在的障碍物。这些都是单线纯激光在*物理*上的不足，工程上常靠地图层手工标注（如标出斜坡区域）、或融合其他模态缓解；有 IMU 时，还可用它的姿态估计确定机器人自身的三维旋转状态。

<a id="sec-slam2d-degeneracy"></a>
### 几何退化与规范自由度
单线激光观测单一、视场窄，纯激光方案易受场景*结构*影响而**退化**（degeneracy）：扫描匹配在某些方向上无法确定位姿，结果留下一个或多个*额外自由度*。两类经典退化：

- **长走廊**：似然场沿走廊两壁分布；机器人沿走廊前进时，新扫描仍能正常匹配到旧走廊上，算法*误判机器人没动*。位姿估计沿走廊方向产生一个额外自由度、垂直方向不会——故走廊的额外自由度为 $1$。这正是 [第 9.2.2 节](#sec-slam2d-p2l) 点到线残差在切向给零梯度的几何后果：沿墙方向本就没有约束。

- **空旷广场**：既定不了平移、也定不了旋转，额外自由度为 $3$（整个 $\mathrm{SE}(2)$ 不可观）。

这种「优化问题对某方向不敏感、解不唯一」的现象，数学上称为**规范自由度**（gauge freedom）——它与[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)、[第 8 章](08_激光SLAM.md)在 SLAM 后端可观测性里讨论的 gauge freedom 是同一概念在二维扫描匹配上的体现。正圆、单边墙、多面同向墙等规则/对称场景也会有额外自由度。退化的治法：引入其他传感器（IMU/轮速/GPS）融合，即可在退化方向补上约束——无论松耦合还是紧耦合，都能在退化场景下为激光建图/定位提供补偿（融合机制见 [第 8 章](08_激光SLAM.md)）。

> [!WARNING]
> **练习：退化检测：从 Hessian 看可观测性**
>
> 扫描匹配的高斯-牛顿每轮都构造 $\mathbf{H}=\sum\mathbf{J}^\top\mathbf{J}\in\mathbb{R}^{3\times 3}$。退化方向恰对应 $\mathbf{H}$ 的*小特征值*方向（该方向上代价对位姿变化不敏感）。据此设计一个*退化检测器*：对 $\mathbf{H}$ 做特征分解，若最小特征值低于阈值，就判定沿对应特征向量方向退化，并在该方向*降权*或交给其他传感器。提示：这与本章习题「用直线拟合做退化检测」殊途同归，也是工业级 LIO 处理长走廊的标准手段（[第 8 章](08_激光SLAM.md)）。

## 本章小结

本章把[第 4 章](04_点云处理.md)的配准、占据建图、[第 6 章](06_回环检测.md)的回环-位姿图「降到二维」，拼成一个完整的 2D 激光 SLAM。它给读者添的能力增量有三块：一是把三维扫描配准*代数化简*到 $\mathrm{SE}(2)$——看清 $3\times 6$ 雅可比如何塌成 $2\times 3$、点到线残差如何降为标量，从而把三维那套直觉整体迁移到二维平台；二是两块三维章节没展开、二维天天用的方法——似然场匹配（把每轮重找最近邻换成查一张距离变换图）和占据栅格的两种整数栅格化（Bresenham 画线、模板法），并*就地*建立了它们背后的 log-odds 二值贝叶斯滤波；三是以子地图为单元的多分辨率回环，以及它与 Cartographer 分支定界「近似 vs 精确」的对照。整条主线是：扫描匹配 $\to$ 似然场 $\to$ 占据栅格 $\to$ $\mathrm{SE}(2)$ 子地图 $\to$ 多分辨率回环，可作为各类单线激光雷达（扫地机、AGV、服务机器人）定位与建图的算法雏形。

**核心记号与公式速查.**

| 对象 | 含义 / 公式 |
|:---|:---|
| 二维位姿 | $\mathbf{x}=[x,y,\theta]^\top\leftrightarrow\mathbf{T}_{WB}\in\mathrm{SE}(2)$；更新 $\theta\!\leftarrow\!\theta+\delta\theta$（$\mathrm{SO}(2)$ 交换） |
| 点到点 ICP 雅可比 | [式 (9.4)](#eq-slam2d-p2p-J)：$2\times 3$，由三维 $3\times 6$ 化简（$z$ 消失、旋转块 $3\!\to\!1$ 列） |
| 点到线 ICP 雅可比 | [式 (9.6)](#eq-slam2d-p2l-J)：$1\times 3$，残差降为标量（只罚法向、放切向） |
| 似然场目标/雅可比 | [式 (9.7)](#eq-slam2d-lf-obj)、[式 (9.10)](#eq-slam2d-lf-J)：场值作残差，链式 = 图像梯度 $\times$ 缩放 $s\times\,\partial\mathbf{p}^W/\partial\mathbf{x}$ |
| 占据栅格更新 | log-odds 二值贝叶斯 [式 (9.13)](#eq-slam2d-logodds-update)；工程用灰度计数：占据趋黑、空闲趋白、钳位 |
| Bresenham | 整数画线：$e\!=\!-\mathrm{d}x$，$e\!+\!=\!2\mathrm{d}y$；$e\!\ge\!0$ 则进位、$e\!-\!=\!2\mathrm{d}x$ |
| 子地图复合 | [式 (9.15)](#eq-slam2d-twc)：$\mathbf{T}_{WC}=\mathbf{T}_{WS}\mathbf{T}_{SC}$；回环只调 $\mathbf{T}_{WS}$ |
| $\mathrm{SE}(2)$ 回环残差 | [式 (9.17)](#eq-slam2d-pg-e)：$\mathbf{e}=\mathrm{Log}(\mathbf{T}_{WS_1}^{-1}\mathbf{T}_{WS_2}\mathbf{T}_{S_1S_2}^{-1})\in\mathbb{R}^3$ |

**知识点总表.**

| \# | 知识点 | 一句话 | 难度 |
|:--:|:---|:---|:---|
| 1 | 2D SLAM 架构 | 扫描匹配 + 占据栅格 + 子地图 + 回环，与 3D 平行 | $\bigstar$ |
| 2 | 点到点二维 ICP | $\mathrm{SE}(2)$ 雅可比 $2\times 3$，三维 $3\times 6$ 的降维特例 | $\bigstar\bigstar$ |
| 3 | 点到线二维 ICP | $k$ 近邻 SVD 拟合直线，残差标量、只罚法向 | $\bigstar\bigstar$ |
| 4 | 似然场扫描匹配 | 距离变换场 + 图像梯度雅可比，查表 $O(1)$ | $\bigstar\bigstar\bigstar$ |
| 5 | 占据栅格 log-odds | 二值贝叶斯滤波，灰度计数代理，过滤动态物体 | $\bigstar\bigstar$ |
| 6 | Bresenham / 模板 | 整数画线 vs 预生成模板，时空权衡 | $\bigstar\bigstar$ |
| 7 | $\mathrm{SE}(2)$ 子地图 | $\mathbf{T}_{WS}\!\cdot\!\mathbf{T}_{SC}$ 分离，回环基本单元 | $\bigstar\bigstar$ |
| 8 | 多分辨率回环 | 似然场金字塔扩收敛域，由粗至精 | $\bigstar\bigstar\bigstar$ |
| 9 | BnB 对照 | 分支定界 = 精确版「由粗至精」，全局最优有保证 | $\bigstar\bigstar\bigstar$ |
| 10 | 退化与 gauge | 走廊额外自由度 $1$、广场 $3$；Hessian 小特征值检测 | $\bigstar\bigstar\bigstar$ |

<a id="tab-slam2d-reading"></a>

*表 9.2：本章读法*

| 读法 | 时间 | 适合谁 |
|:---|:---|:---|
| 精读（似然场雅可比 + log-odds 推导 + 多分辨率回环全流程） | 3–4 小时 | 首次系统学 2D SLAM、要做扫地机/服务机器人 |
| 速查（回来查速查表 + 知识点总表 + 故障排查手册） | 15 分钟 | 写代码、调参时回查公式 |

**本章与相关章节的关系.**

| 章节 | 关系 | 本章如何用它 / 它如何用本章 |
|:---|:---|:---|
| [第 4 章](04_点云处理.md) 点云处理 | 提供点点/点线 ICP、SVD 拟合、KD-tree | 本章二维扫描匹配是其 $\mathrm{SE}(2)$ 降维特例 |
| [第 16 章](16_稠密建图.md) 稠密建图 | 三维 OctoMap 八叉树占据建图 | 与本章占据栅格共用 log-odds 内核（平面 vs 八叉树） |
| [第 6 章](06_回环检测.md) 回环检测 | 回环-PGO 通论、鲁棒抗假回环 | 本章补 $\mathrm{SE}(2)$ 残差 + Cartographer BnB |
| [第 8 章](08_激光SLAM.md) 激光 SLAM | 三维去畸变、退化/可观测性、IMU 融合 | 本章与之刻意平行，退化/畸变细节回引三维 |
| [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 李群 | $\mathrm{SO}(2)/\mathrm{SE}(2)$、扰动与更新 | 二维位姿更新（本章用直接参数化：平移世界系相加、朝向标量相加） |

**故障排查手册.**

| 症状 | 可能原因 | 排查步骤 |
|:---|:---|:---|
| 似然场配准陷错误极小 | 初值偏太远、落在场外（梯度饱和） | 1.开多分辨率金字塔（低分辨率先粗配）；2.增大模板半径扩收敛域；3.用里程计/IMU 给更好初值（[第 9.5.2 节](#sec-slam2d-mrlc)） |
| 长走廊里位姿「不动」 | 几何退化、切向额外自由度 | 1.对 $\mathbf{H}$ 做特征分解查小特征值方向；2.该方向降权或融合 IMU/轮速；3.不要指望换残差类型解决（走廊沿向本无几何约束，点到点只会把估计吸到采样点上、掩盖退化）（[第 9.6.3 节](#sec-slam2d-degeneracy)） |
| 栅格图玻璃墙断续/有空洞 | 玻璃透视、镜面镜像、黑面吸光 | 1.地图层手工标注玻璃/镜面；2.融合其他模态；3.确认非动态物体残留（[第 9.6.2 节](#sec-slam2d-glass)） |
| 地图绕圈后「重影」 | 回环未检出或假回环未滤 | 1.降低内点比例阈值（单线 $270^\circ$ 取约 $40\%$）；2.回环边加 Huber 鲁棒核 + 几何验证；3.检查子地图间隔 submap_gap（[第 9.5.3 节](#sec-slam2d-pgo)） |
| 高速/转弯处地图拖尾 | 未做运动畸变补偿 | 1.确认开启去畸变；2.用 IMU 短时积分插值起止位姿；3.估 $v\cdot T_{\text{scan}}$ 是否超栅格分辨率（[第 9.6.1 节](#sec-slam2d-distortion)） |
| 栅格刷新太慢 | 模板法在高线数/近距下过载 | 1.近距高线数改 Bresenham 直线法；2.限制模板覆盖范围；3.按量程调子地图与模板尺寸（[第 9.4.3 节](#sec-slam2d-template)） |

本章的扫描匹配、似然场、占据栅格、子地图与多分辨率回环，内容与主要公式来源于高翔《自动驾驶与机器人中的 SLAM 技术：从理论到实践》 [Gao, 2023]第 6 章（代码仓 `gaoxiang12/slam_in_autonomous_driving`），并对照了占据栅格 SLAM 的 GMapping [Grisetti et al., 2007]、似然场配准的 Hector SLAM [Kohlbrecher et al., 2011]、子地图 + 分支定界回环的 Cartographer [Hess et al., 2016]、以及点到线的 PL-ICP [Censi, 2008]；log-odds 二值贝叶斯滤波的三维版随 OctoMap 见 [第 16 章](16_稠密建图.md)。

## 习题

1.  **（降维对照）** 从[第 4 章](04_点云处理.md)三维点到点 ICP 的 $3\times 6$ 雅可比 $\big[-\mathbf{R}(\mathbf{p}^B)^\wedge\;\;\mathbf{I}_3\big]$ 出发，约束 $z\equiv 0$、绕 $x/y$ 轴转角恒为零，逐步推出本章 [式 (9.4)](#eq-slam2d-p2p-J) 的 $2\times 3$ 形式。说明旋转块为何恰好是把世界系位移旋转 $90^\circ$。

2.  **（点到线实现）** 基于优化器（g2o 或 Ceres）实现二维点到线 ICP：$k=5$ 近邻、SVD 拟合直线 [式 (9.5)](#eq-slam2d-line-A)、残差 + 雅可比 [式 (9.6)](#eq-slam2d-p2l-J)。在一段走廊数据上对比它与点到点 ICP 沿走廊方向的协方差，验证点到线在切向的「放手」。

3.  **（似然场插值）** 当前实现把似然场离散成像素查表。请用*双线性插值*读取场值与梯度，得到更精确、更光滑的残差与雅可比 [式 (9.10)](#eq-slam2d-lf-J)，并验证收敛是否更稳。

4.  **（log-odds 严格版）** 把 [第 9.4.1 节](#sec-slam2d-logodds) 的「灰度计数」替换为严格 log-odds 递推 [式 (9.13)](#eq-slam2d-logodds-update)：给定逆传感器模型的占据/空闲对数几率增量 $\ell_{\mathrm{occ}},\ell_{\mathrm{free}}$，写出每格更新式与概率恢复 [式 (9.14)](#eq-slam2d-logodds-recover)，并讨论它与灰度计数在「钳位」行为上的异同。

5.  **（退化检测）** 利用直线拟合或对扫描匹配 Hessian $\mathbf{H}=\sum\mathbf{J}^\top\mathbf{J}$ 做特征分解，实现 2D SLAM 的退化检测：当最小特征值低于阈值时，标记退化方向并降权。在走廊与空旷场景上验证检出的额外自由度数（应分别为 $1$ 与 $3$，[第 9.6.3 节](#sec-slam2d-degeneracy)）。

6.  **（BnB 实现，进阶）** 实现 Cartographer 式的分支定界（BnB）回环窗口搜索：在多分辨率栅格上为每个位姿子区间计算匹配分上界、剪枝、细化。与本章金字塔法在「召回率/最优性/耗时」上对比，验证 BnB 的全局最优性（[第 9.5.2 节](#sec-slam2d-mrlc)）。

[^1]: 此处「分辨率 $20$ 像素/米」与下方代码 `cv::Mat(1000,1000,CV_32F,30.0)` 里的 $30.0$ 不是同一量：后者是*场的初始值*（即「离任何障碍物都很远」的大距离填充值），前者才是像素/米的空间尺度 $s$。

[^2]: 边界处 $e=0$（恰好穿过格点）是一个平局，取 $\ge$ 或 $>$ 都给出合法的栅格直线，二者仅在严格对角穿越的格点上差一格；下文代码与多数实现取 $\ge 0$。
