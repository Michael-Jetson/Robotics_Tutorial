<a id="ch-slam_system"></a>
# 第 17 章　设计一个视觉 SLAM 系统

> 所属卷：[《SLAM与感知》](README.md) · 感知与 SLAM

到这里，SLAM 的“零件”读者已经造齐了：相机模型、特征匹配、三角化、位姿估计、BA、回环。可要把它们拼成一个能在数据集上实时跑、跑完还能优雅退出、遇到退化情形也不失控的程序，是另一门手艺——**会砌砖，不等于会盖房**。本章带读者把这些零件砌成一个能在 KITTI 双目上运行的精简视觉里程计（代码骨架对应官方仓库 `slambook2/ch13`），再拿它与工业级的 ORB-SLAM2 逐维对照，看清“教学最小系统”与“完整 SLAM”之间究竟差哪几块。本章几乎不引入新的数学，真正要教的是**把已有算法集成为可运行系统的工程判断力**——线程安全的数据结构、有界规模的滑窗后端、生产者—消费者双线程该怎么组织。

> [!NOTE]
> **注**
>
> **读法与前置.**[第 17.2 节](#sec-sys-arch)（架构）与 [第 17.3 节](#sec-sys-data)（数据结构）是骨架、必读；[第 17.4 节](#sec-sys-frontend)（前端）与 [第 17.6 节](#sec-sys-backend)（后端）含本章全部可运行代码；[第 17.7 节](#sec-sys-thread)（多线程）把前后端接通；[第 17.9 节](#sec-sys-orbslam)（ORB-SLAM2 对照）是望向工业级的窗口。两节标“进阶”的小节——欠约束 BA（[第 17.6.2 节](#sec-sys-interp-ba)）、位姿图初始化（[第 17.9.1 节](#sec-sys-pgo-init)）——可跳过、不影响主线。本章每一块都直接复用前面几章，请当作一次总复习加集成：[第 5 章](05_视觉里程计.md)（前端各算法）、[第 1 章](01_相机模型.md)（针孔投影 $\pi$、内参 $K$、双目基线与三角化）、[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)（$\mathrm{SE}(3)$ 扰动求导与右扰动约定）、[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)（BA 的最小二乘、Schur 边缘化、滑窗、鲁棒核），回环线程还会用到 [第 6 章](06_回环检测.md)（词袋与位姿图）。

> [!NOTE]
> **注**
>
> **本章记号与约定.** 位姿 $\mathbf{T}\in\mathrm{SE}(3)$，代码类型 `SE3`（`Sophus::SE3d`）；**本章约定帧位姿存的是** $\mathbf{T}_{cw}$（world $\to$ camera，把世界点变到相机系），相机到世界为 $\mathbf{T}_{wc}=\mathbf{T}_{cw}^{-1}$。旋转 $\mathbf{R}\in\mathrm{SO}(3)$；三维点 $\mathbf{p}_w\in\mathbb{R}^3$（世界系，代码 `Vec3 pos_`）；像素观测 $\mathbf{z}\in\mathbb{R}^2$；内参 $K$（分量 $f_x,f_y,c_x,c_y$）；左右目外参 $\mathbf{T}_{\mathrm{ext}}$（`left_ext`/`right_ext`）；投影函数 $\pi(\cdot)$。重投影误差 $\mathbf{e}=\mathbf{z}-\pi(\cdot)$（观测减预测）；信息矩阵 $\boldsymbol\Omega=\boldsymbol\Sigma_v^{-1}=\mathbf{I}_{2\times2}$（各向同性单位权）。 **扰动方向：全书以右扰动为主** $\mathbf{T}\leftarrow\mathbf{T}\,\mathrm{Exp}(\delta\boldsymbol\xi)$，$\boldsymbol\xi=[\boldsymbol\phi;\boldsymbol\rho]$（转动在前、平移在后）；本章复用的十四讲原始代码用左扰动，且沿用 Sophus 的平移在前 $[\boldsymbol\upsilon;\boldsymbol\omega]$（代码里的 $6$ 维增量是本书顺序左乘块交换置换 $\boldsymbol\Pi$、$n\times6$ 雅可比是本书式右乘 $\boldsymbol\Pi$，[《数学基础》表 7.1](../数学基础/07_李群与李代数.md#tab-lie-order-bridge)），会在出现处显式标出转换关系（[第 17.5 节](#sec-sys-jacobian)）。 本章源代码骨架取自《视觉SLAM十四讲》 [高翔等, 2019] 第 13 讲及其配套仓库 `slambook2/ch13`；架构对照取自 ORB-SLAM2 [Mur-Artal, 2017]、ORB-SLAM [Mur-Artal, 2015] 与 SLAM Handbook [carlone2026handbook, 2026]。代码注释一律 ASCII。

<a id="sec-sys-why"></a>
## 为什么要单独讲“搭系统”
**为什么工程实现值得单独讲。** “会砌砖不等于会盖房”不是一句漂亮话。不妨借《我的世界》（Minecraft）打个比方 [高翔等, 2019]：玩家手里只有性质极其简单的方块，理解一个方块毫不费力；可初学者往往只能搭出“火柴盒房屋”，而有经验、有创造力的玩家能用同样的方块盖出民居、园林、楼台亭榭乃至整座城市。差别不在于砖块，而在于*怎么组织它们*。SLAM 也是如此——**工程实现与理解算法原理至少同等重要**，甚至更应强调如何写出真正可用的程序。

**只懂原理会卡在哪。** 如果只停留在“每个算法都会推”，你一旦动手就会被一连串*原理书里不讲*的问题挡住：怎么管理地图点（谁创建、谁持有、什么时候删）？怎么处理误匹配（一条错边能把整段轨迹带偏）？如何选关键帧（每帧都建图会爆炸，太少又会丢）？怎么让 BA 一直跑而规模不增长？这些问题没有唯一“最优解”，但几乎每个人实现 SLAM 时都会撞上。本章的目标，是让你对这些问题先建立起*直观的感觉*——作者认为这种感觉非常重要。

**由简到繁：先建最小可运行系统，再逐项加功能。** 所以本章采用增量式的写法：先用最简单的数据结构搭一个能跑的视觉里程计，确认它端到端跑通，再一项一项把额外功能加进来，每加一项都能单独验证。这样做的好处是任何时刻手里都有一个可运行、可对比的系统，出了问题只需回看最近加的那一项；反过来，一上来就面对一个庞大的工业级代码库，读到哪一行都不知道它为什么在那里。开头那个精简双目 VO——一个光流追踪的前端加一个局部 BA 的后端——就是这个最小系统。

> [!TIP]
> **洞见**
>
> **为什么第一个能跑的系统选双目，而不是单目？** 两条理由。其一，双目*只需单帧即可完成初始化*：左右目同时看到同一场景，一对图像就能三角化出带**真实尺度**的初始地图，彻底回避了单目“需要足够视差的两帧 + 单应/本质矩阵分解 + 尺度归一”这套脆弱的初始化流程。其二，双目天然存在 **3D 观测**（左右目三角化即得深度），约束更强，效果也比单目好。RGB-D 在这两点上与双目同理（深度图直接给 3D），所以本章的数据结构与流程对 RGB-D 几乎可以原样复用，差别仅在“右目光流匹配 + 三角化”换成“读一张深度图”。

这条“选双目以换取单帧初始化”的折中，是理解后面所有设计的关键：因为有了可靠的单帧 3D 观测，前端才能用“2D–3D 对应”做 pose-only BA，后端才能用双目重投影边把基线信息送入 BA。下面我们从最顶层的架构开始。

<a id="sec-sys-arch"></a>
## 系统架构与模块划分
**先回答“程序 = 数据结构 + 算法”。** 动手写代码之前，要先想清楚写什么。借用一句老观点——*程序 = 数据结构 + 算法*——针对视觉里程计就该问三件事：它处理**怎样的数据**？涉及哪些关键**算法**？它们之间是怎样的**关系**？把这三问答清楚，架构就出来了。

**基本数据单元：从图像推到路标。** 我们一步步推。处理的最基本单元是图像；在双目里那是一对图像，称为一**帧（Frame）**。我们会对帧提取**特征（Feature）**，这些特征是很多 2D 的点。然后在图像之间寻找特征的关联：如果某个特征能被多次看到，就能用三角化算出它的 3D 位置，即一个**路标（也叫路标点、地图点，MapPoint）**。于是帧、特征、路标就是系统中最基本的三种结构。本章中“路标 / 路标点 / 地图点”三个词语义完全相同，都指三维空间中的一个点。

<a id="fig-sys-data-relation"></a>

![图 17.1](assets/fig_sys_data_relation.svg)

*图 17.1：三种基本数据结构及其关系：一个 Frame 持有若干 Feature（2D 像素观测），每个 Feature 关联到一个 MapPoint（3D 路标），而一个 MapPoint 被多个 Feature（来自不同帧或左右目）观测。*

**算法划分：前端快、后端准。** SLAM 在算法上分为**前端**与**后端**。前端负责计算相邻图像的特征匹配，要快，以保证实时性；后端负责优化整个问题，要准，对关键帧做精细优化以保证好结果。这种“跟踪与建图并行”的设计由 PTAM（2007）首创：它第一次把二者拆开，让优化在后台慢慢进行、必要时线程同步，并引入关键帧机制、率先用非线性优化取代滤波器作后端——此后的视觉 SLAM 系统大多沿用这套前后端划分 [高翔等, 2019]。在典型实现中，二者应有各自的线程：前端在主线程飞快地处理每一帧，后端在另一个线程慢慢地优化关键帧。两个模块的职责可以这样概括：

- **前端**：往里插入一帧图像 $\to$ 提取特征 $\to$ 与上一帧做光流追踪 $\to$ 由光流结果计算该帧定位 $\to$ 必要时补充新特征并三角化。*前端的处理结果，作为后端优化的初始值*。

- **后端**：一个较慢的线程，拿到处理好的关键帧和路标点 $\to$ 对它们做优化 $\to$ 返回结果。*后端必须把优化问题的规模控制在一定范围内，不能随时间一直增长*。

**中枢：在前后端之间放一个“地图”。** 前端在自己的线程里产出数据，后端在自己的线程里消费数据，二者并不直接对话——中间隔着一个**地图（Map）**模块作为共享中枢。预想的数据流是：前端提取了关键帧后，往地图里添加新数据；后端检测到地图更新时，运行一次优化，然后把地图里“旧的”关键帧和地图点移出优化窗口，保持优化规模有界。[图 17.2](#fig-sys-pipeline) 把这条流水线画了出来。

<a id="fig-sys-pipeline"></a>

![图 17.2](assets/fig_sys_pipeline.svg)

*图 17.2：系统流水线。前端在 Tracking 线程拉帧、追踪、向地图插入关键帧和地图点，并用条件变量 `UpdateMap` 唤醒后端；后端在优化线程取出地图的“激活窗口”做局部 BA，再把优化后的位姿与路标写回地图；可视化线程独立显示。*

**周边小模块：不算核心但不可或缺。** 除前端 / 后端 / 地图三大核心外，还有四个周边模块：**相机类（Camera）**管理相机内外参与投影函数；**配置类（Config）**从配置文件读取可调参数；**数据集类（Dataset）**按 KITTI 的存储格式读图像；**可视化模块（Viewer）**显示系统运行状态，否则“你就只能对着一串串数值挠头”。这些模块不含核心算法，本章把它们当“工程脚手架”，在 [第 17.7 节](#sec-sys-thread) 末与附录处给出接口与关键实现。

**目录约定：按模块分文件夹。** 大多数小型算法库都按模块分类存放文件，本工程沿用这一惯例（[表 17.1](#tab-sys-dirs)）。其中把头文件放进 `include/myslam/` 是一个值得说明的小技巧：包含目录设到 `include` 后，引用自己的头文件要写成 `#include "myslam/xxx.h"`，这样*不容易和别的库的同名头文件混淆*。

<a id="tab-sys-dirs"></a>

*表 17.1：工程目录约定*

| 目录 | 存放内容 |
|:---|:---|
| `bin/` | 编译好的二进制（可执行程序输出） |
| `include/myslam/` | SLAM 模块头文件（`.h`），引用写 `myslam/xxx.h` 避免混淆 |
| `src/` | 源代码文件（`.cpp`） |
| `test/` | 测试文件（`.cpp`） |
| `config/` | 配置文件（如 `config/default.yaml`） |
| `cmake_modules/` | 第三方库的 cmake 模块（如使用 g2o 时的 `FindG2O.cmake`） |

**从模块到可运行系统：依赖注入装配。** 模块划分清楚之后，把它们“接成”一个能跑的系统靠的是一个总成类 `VisualOdometry`。它的 `Init()` 完成*依赖注入*：建好前端、后端、地图、可视化、左右相机，然后互相 `Set` 指针；`Run()` 则是主循环——从数据集取下一帧，送入前端，循环到没有帧为止。注意：真正的并行发生在后端构造时启动的优化线程和可视化线程里，主循环本身是单线程拉帧。

**代码：系统总成:VisualOdometry 的装配与主循环（slambook2/ch13）**

```cpp
bool VisualOdometry::Init() {
    // read from config file
    if (Config::SetParameterFile(config_file_path_) == false) return false;

    dataset_ = Dataset::Ptr(new Dataset(Config::Get<std::string>("dataset_dir")));
    CHECK_EQ(dataset_->Init(), true);

    // create components and links (dependency injection)
    frontend_ = Frontend::Ptr(new Frontend);
    backend_  = Backend::Ptr(new Backend);     // ctor starts the backend thread
    map_      = Map::Ptr(new Map);
    viewer_   = Viewer::Ptr(new Viewer);

    frontend_->SetBackend(backend_);
    frontend_->SetMap(map_);
    frontend_->SetViewer(viewer_);
    frontend_->SetCameras(dataset_->GetCamera(0), dataset_->GetCamera(1)); // left,right

    backend_->SetMap(map_);
    backend_->SetCameras(dataset_->GetCamera(0), dataset_->GetCamera(1));

    viewer_->SetMap(map_);                      // Map is the shared hub
    return true;
}

void VisualOdometry::Run() {
    while (1) { if (Step() == false) break; }   // pull-and-process main loop
    backend_->Stop();                           // graceful shutdown
    viewer_->Close();
}

bool VisualOdometry::Step() {
    Frame::Ptr new_frame = dataset_->NextFrame();
    if (new_frame == nullptr) return false;     // no more images -> end
    auto t1 = std::chrono::steady_clock::now();
    bool success = frontend_->AddFrame(new_frame);  // hand the frame to frontend
    auto t2 = std::chrono::steady_clock::now();
    auto time_used =
        std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);
    LOG(INFO) << "VO cost time: " << time_used.count() << " seconds.";
    return success;
}
```

这段装配代码里藏着两个之后会反复出现的设计要点：其一，`Backend` 的构造函数*就启动了后端线程*（线程随即挂起等待唤醒，不空转 CPU），这是 [第 17.7 节](#sec-sys-thread) 多线程模型的入口；其二，`Map` 被注入到前端、后端、可视化三方，是唯一的共享中枢——这也意味着对它的访问*必须加锁*。带着这两点，我们先把三种基本数据结构造出来。

> [!CAUTION]
> **陷阱：概念误区：以为“前后端分线程只是为了快”**
>
> 分线程不只是为了并行加速，更是为了**解耦实时性与精度**两个互相冲突的目标。前端必须在每帧的时间预算内（KITTI 图像 $10$ Hz，约 $100$ ms/帧；本实现前端实测约 $16$ ms/帧，见 [第 17.8 节](#sec-sys-experiment)）给出一个*够用*的位姿，哪怕不是最优；后端可以慢悠悠地花几十毫秒把最近几个关键帧优化到*最优*，再把结果悄悄写回地图供前端下次参考。若挤在一个线程里，后端的 BA 会卡住前端拉帧，实时性立刻崩掉。

> [!WARNING]
> **练习：练习**
>
> 1.  画出本系统的数据流向图，标出哪些箭头是“前端 $\to$ 地图”，哪些是“地图 $\to$ 后端”，哪些是“后端 $\to$ 地图”。对照 [图 17.2](#fig-sys-pipeline) 检查。
>
> 2.  `VisualOdometry::Step()` 为什么要给 `AddFrame` 计时？这个时间反映的是前端还是后端的耗时？（提示：后端在另一个线程。）
>
> 3.  如果把 `Map` 的指针只注入给前端、不给后端，会发生什么？后端还能取到关键帧吗？

<a id="sec-sys-data"></a>
## 基本数据结构
**先把“名词”定义清楚。** [第 17.2 节](#sec-sys-arch) 已经从概念上确定了帧、特征、地图点、地图四个名词。本节把它们落成 C++ 类。一条贯穿始终的设计原则是：基本数据结构通常建议设成 `struct`，无须复杂的私有变量和接口——它们主要是“装数据的盒子”。但有一个例外必须警惕：*这些数据会被前后端两个线程同时访问和修改*，所以在关键成员（位姿、路标位置、地图容器）上必须加**线程锁**。

<a id="sec-sys-frame"></a>
### Frame：一帧的容器
帧含有 id、位姿、左右图像，以及左右图像中提取到的特征。其中*位姿会被前后端同时设置或访问*（前端写入预测位姿、后端写入优化后位姿、前端读取做光流初值），所以位姿不直接暴露成员，而是包装成加锁的 `Pose()` / `SetPose()`。另外，帧由一个*静态工厂函数* `CreateFrame()` 构建，在其中自动分配自增 id——这样 id 的分配集中在一处、不会重复。

**代码：Frame:帧结构（include/myslam/frame.h）**

```cpp
struct Frame {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;            // 16-byte aligned new for Eigen members
    typedef std::shared_ptr<Frame> Ptr;

    unsigned long id_ = 0;            // global frame id
    unsigned long keyframe_id_ = 0;  // keyframe id (used as g2o vertex id in backend)
    bool is_keyframe_ = false;
    double time_stamp_;              // timestamp, unused for now
    SE3 pose_;                       // Tcw : world -> camera
    std::mutex pose_mutex_;          // lock guarding pose_
    cv::Mat left_img_, right_img_;   // stereo images

    std::vector<std::shared_ptr<Feature>> features_left_;   // features in left image
    std::vector<std::shared_ptr<Feature>> features_right_;  // right; nullptr if no match

    Frame() {}
    Frame(long id, double time_stamp, const SE3 &pose, const Mat &left, const Mat &right);

    SE3 Pose() {                                 // thread-safe get
        std::unique_lock<std::mutex> lck(pose_mutex_);
        return pose_;
    }
    void SetPose(const SE3 &pose) {              // thread-safe set
        std::unique_lock<std::mutex> lck(pose_mutex_);
        pose_ = pose;
    }
    void SetKeyFrame();                          // mark as keyframe and assign keyframe_id_
    static std::shared_ptr<Frame> CreateFrame(); // factory: assign id_
};
```

几个值得记住的细节：（1）`id_`（全局帧 id）与 `keyframe_id_`（关键帧 id）*分开*——后端的 g2o 位姿顶点用 `keyframe_id_` 编号（见 [第 17.6 节](#sec-sys-backend)）。（2）`pose_` 是 $\mathbf{T}_{cw}$，注释写明 “Tcw”。（3）左目特征与右目特征分开存，右目无对应时该位置置 `nullptr`（保持左右下标一一对应）。（4）`EIGEN_MAKE_ALIGNED_OPERATOR_NEW` 是因为结构含 Eigen 定长矩阵成员（`SE3` 内部），需要 16 字节对齐的 `new`——这是用 Eigen 时一个经典的“不写就偶发崩溃”的坑。

<a id="sec-sys-feature"></a>
### Feature：一个 2D 观测，与 weak_ptr 的妙用
特征最主要的信息是它自身的 2D 像素位置；此外有两个标志位：`is_outlier_`（是否被判为异常点）、`is_on_left_image_`（提自左图还是右图）。一个特征还要能*回指*持有它的帧、以及它对应的路标。问题来了：帧持有特征（`shared_ptr`），特征又回指帧——如果回指也用 `shared_ptr`，二者的引用计数会互相加一、永远归不了零，对象永远不析构，这就是**循环引用**导致的内存泄漏。

**代码：Feature:特征（include/myslam/feature.h）**

```cpp
struct Feature {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Feature> Ptr;

    std::weak_ptr<Frame> frame_;          // the holding frame (weak: break cycle)
    cv::KeyPoint position_;               // 2D pixel position
    std::weak_ptr<MapPoint> map_point_;   // associated landmark (weak: break cycle)

    bool is_outlier_ = false;
    bool is_on_left_image_ = true;        // false means right image

    Feature() {}
    Feature(std::shared_ptr<Frame> frame, const cv::KeyPoint &kp)
        : frame_(frame), position_(kp) {}
};
```

> [!TIP]
> **洞见**
>
> **为什么这里非用 `weak_ptr` 不可？** 对象的*实际持有权*归地图：地图持有帧（`shared_ptr`），帧持有特征（`shared_ptr`），地图持有路标（`shared_ptr`），路标持有它的观测列表。而“反向”的链接——特征指回帧、特征指向路标——只是为了*方便访问*，不该影响生命周期，所以一律用 `weak_ptr`（不增加引用计数）。用的时候调 `.lock()` 临时提升为 `shared_ptr`：若对象还活着就拿到它，若已被地图清理就得到 `nullptr`——*这个 `nullptr` 正好用来判活*。这个模式在前端 `TrackLastFrame`（`kp->map_point_.lock()`）和后端 `Optimize`（`obs.lock()`、`feat->frame_.lock()`）中反复出现，是本章最重要的 C++ 工程技巧。

<a id="sec-sys-mappoint"></a>
### MapPoint：一个 3D 路标
地图点最主要的信息是它的 3D 世界坐标 `pos_`，同样要加锁（前端三角化写入、后端 BA 写入、前端光流读取并发访问）。它还用一个链表 `observations_` 记录“自己被哪些特征观察到”——因为特征可能被判为外点而摘除观测，所以这个链表的改动也要加锁。`observed_times_` 计被观测次数，用于地图清理（观测数归零的点会被删）。

**代码：MapPoint:路标点（include/myslam/mappoint.h）**

```cpp
struct MapPoint {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<MapPoint> Ptr;
    unsigned long id_ = 0;
    bool is_outlier_ = false;
    Vec3 pos_ = Vec3::Zero();          // position in world frame
    std::mutex data_mutex_;
    int observed_times_ = 0;           // number of times observed
    std::list<std::weak_ptr<Feature>> observations_;  // who observes me

    MapPoint() {}
    MapPoint(long id, Vec3 position);

    Vec3 Pos() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return pos_;
    }
    void SetPos(const Vec3 &pos) {
        std::unique_lock<std::mutex> lck(data_mutex_);
        pos_ = pos;
    }
    void AddObservation(std::shared_ptr<Feature> feature) {
        std::unique_lock<std::mutex> lck(data_mutex_);
        observations_.push_back(feature);
        observed_times_++;
    }
    void RemoveObservation(std::shared_ptr<Feature> feat);  // erase + observed_times_--
    std::list<std::weak_ptr<Feature>> GetObs() {
        std::unique_lock<std::mutex> lck(data_mutex_);
        return observations_;
    }
    static MapPoint::Ptr CreateNewMappoint();   // factory: assign id_
};
```

`observations_` 选用 `std::list` 而非 `std::vector`，是因为后端剔外点、删旧帧时要在链表*中间*删元素，链表的中间删除是 $O(1)$。`RemoveObservation` 的实现要做三件事：从链表里 erase 掉指定特征、`observed_times_--`、并把那条特征的 `map_point_` 重置——后端剔外点（[第 17.6 节](#sec-sys-backend)）与地图删旧帧（[第 17.6.1 节](#sec-sys-slidewindow)）都会调它。

<a id="sec-sys-map"></a>
### Map：真正的持有者与“激活窗口”
谁来*实际持有*这些帧和地图点？答案是地图类 `Map`。它用**散列表**（`std::unordered_map`，键为 id）记录所有的关键帧和所有的路标点——散列表的按 id 增 / 删 / 查平均都是 $O(1)$，这正是地图点频繁增删时选它而非 `vector` 的原因。但更关键的设计是：地图*同时*维护一套“被激活”的关键帧和地图点。

**代码：Map:地图（include/myslam/map.h）**

```cpp
class Map {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    typedef std::shared_ptr<Map> Ptr;
    typedef std::unordered_map<unsigned long, MapPoint::Ptr> LandmarksType;
    typedef std::unordered_map<unsigned long, Frame::Ptr> KeyframesType;

    Map() {}
    void InsertKeyFrame(Frame::Ptr frame);
    void InsertMapPoint(MapPoint::Ptr map_point);

    LandmarksType GetAllMapPoints()    { std::unique_lock<std::mutex> l(data_mutex_); return landmarks_; }
    KeyframesType GetAllKeyFrames()    { std::unique_lock<std::mutex> l(data_mutex_); return keyframes_; }
    LandmarksType GetActiveMapPoints() { std::unique_lock<std::mutex> l(data_mutex_); return active_landmarks_; }
    KeyframesType GetActiveKeyFrames() { std::unique_lock<std::mutex> l(data_mutex_); return active_keyframes_; }

    void CleanMap();                    // remove active landmarks with 0 observations

   private:
    void RemoveOldKeyframe_NoLock();    // slide the active window forward（调用者已持锁）
    void CleanMap_NoLock();             // 同上
    std::mutex data_mutex_;             // 保护下面全部容器:读写两侧都要持有
    LandmarksType landmarks_;           // all landmarks (full history)
    LandmarksType active_landmarks_;    // active landmarks (the window)
    KeyframesType keyframes_;           // all key-frames (full history)
    KeyframesType active_keyframes_;    // active key-frames (the window)
    Frame::Ptr current_frame_ = nullptr;
    int num_active_keyframes_ = 7;      // window size
};
```

**“激活”就是“窗口”。** 地图里有两套容器：`landmarks_`/`keyframes_` 是全部历史，`active_landmarks_`/`active_keyframes_` 是被激活的子集。这里“激活”的概念，就是我们在 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 谈滑动窗口时所说的**窗口**——它随着时间往前推动。后端只从地图取出激活的关键帧、路标点来优化、忽略其余部分，于是优化规模恒定（$\le 7$ 个关键帧 + 它们看到的路标），这就是“控制 BA 规模”落到实处的机制。激活策略由我们自己定义，最简单的就是保留时间上最新的若干个关键帧、移出最旧的。本实现保留最新的 7 个（`num_active_keyframes_ = 7`）。

> [!TIP]
> **洞见**
>
> 把 [图 17.2](#fig-sys-pipeline) 里那个抽象的“Map 中枢”想象成一条传送带：前端不停地往传送带这头放新的关键帧；传送带只能容下 7 个；每放进一个新的，最旧的就从那头掉下去（移出激活集，但仍留在全量历史里）。后端永远只盯着传送带上的这 7 个做 BA。这就是“激活窗口”最朴素的图像，它的滑动逻辑（到底掉哪一个）我们留到 [第 17.6.1 节](#sec-sys-slidewindow) 细讲。

> [!CAUTION]
> **陷阱：编程陷阱：getter 返回的是拷贝还是引用？**
>
> 注意上面四个 getter 都*按值返回*容器的拷贝（在锁的保护下拷一份再返回），而不是返回引用。这是有意为之：后端在另一个线程里遍历这份拷贝时，前端可能正在往原容器里插新帧；若返回引用，后端遍历途中容器被改写（rehash、迭代器失效）就会崩。按值返回 + 加锁拷贝，用一点拷贝开销换来了一个不会失效的快照。代价是：后端拿到的是“快照”，可能略微滞后于最新地图——对滑窗 BA 而言完全可以接受。要强调的是，这只做对了一半：读侧加锁只有在*写侧持同一把锁*时才有意义，写路径（`InsertKeyFrame`、`InsertMapPoint` 等）漏掉锁的话，这里的拷贝照样会在半途撞上 rehash。完整的锁约定见后文滑窗一节的写路径代码与紧随其后的说明。

> [!WARNING]
> **练习：练习**
>
> 1.  Frame 的 `pose_` 和 MapPoint 的 `pos_` 都加了锁，但 Frame 的 `features_left_` 没加锁。想一想为什么前者必须加、后者在本实现里可以不加？（提示：谁会并发写 `features_left_`？）
>
> 2.  如果把 Feature 的 `map_point_` 从 `weak_ptr` 改成 `shared_ptr`，写一个最小例子说明会泄漏哪些对象。
>
> 3.  `Map` 用 `unordered_map` 而不用 `map`（红黑树）。在“按 id 频繁增删查、不关心遍历有序”的场景下，这个选择带来的复杂度差异是什么？

<a id="sec-sys-frontend"></a>
## 双目前端
**把“估计这一帧的位姿”做成一台状态机。** 前端要解决的核心问题是：给定一帧双目图像，估计它的位姿，并在必要时往地图里补充新结构。[第 5 章](05_视觉里程计.md) 已经讲过它需要的每一种算法（提特征、光流、三角化、PnP/BA）；本节是把它们组织成一个*有状态、能连续运行*的流水线。

**前端的实现自由度很大，先把选择固定下来。** 前端其实有很多种合理实现，常见的开放问题有：右目图像怎么用——每帧都和左右目各比一遍，还是只比其一？三角化用左右目（空间基线），还是用时间上的前后帧？事实上任意两张图像都能三角化（甚至前一帧左图配下一帧右图），所以每个人写出来都不一样。为简单起见，本实现把选择固定为下面这套确定的逻辑。

<a id="alg-sys-frontend"></a>

> [!NOTE]
> **算法 17.1：前端处理逻辑**
>
> 前端有三种状态：*初始化（INITING）*、*正常追踪（TRACKING_GOOD / TRACKING_BAD）*、*追踪丢失（LOST）*。
>
> 1.  **初始化**：用左右目之间的光流匹配，找可三角化的点，成功则建立带尺度的初始地图。
>
> 2.  **追踪**：计算上一帧特征到当前帧的光流，据此算当前帧位姿。*此步只用左目，不用右目*。
>
> 3.  若追踪到的内点*较少*，判定当前帧为**关键帧**，对它做：提新特征 $\to$ 右图光流匹配 $\to$ 三角化建新路标 $\to$ 加入地图 $\to$ 触发一次后端优化。
>
> 4.  若追踪**丢失**，重置前端，重新初始化。

<a id="fig-sys-statemachine"></a>

![图 17.3](assets/fig_sys_statemachine.svg)

*图 17.3：前端状态机。初始化成功后进入追踪；追踪内点数把状态分为 GOOD（$>50$）、BAD（$20\sim50$）、LOST（$\le 20$）三档；丢失后重置回初始化。阈值见 [表 17.2](#tab-sys-frontend-params)。*

**前端类的成员与参数。** 前端持有当前帧 / 上一帧、左右相机、地图 / 后端 / 可视化的指针，以及一组阈值参数。这些参数（[表 17.2](#tab-sys-frontend-params)）决定了“多少内点算追踪好、追踪到多少点以下要插关键帧”，是前端行为的旋钮。

**代码：前端类声明（include/myslam/frontend.h，节选）**

```cpp
enum class FrontendStatus { INITING, TRACKING_GOOD, TRACKING_BAD, LOST };

class Frontend {
   public:
    typedef std::shared_ptr<Frontend> Ptr;
    Frontend();
    bool AddFrame(Frame::Ptr frame);            // external entry: add one frame
    void SetMap(Map::Ptr map) { map_ = map; }
    void SetBackend(std::shared_ptr<Backend> b) { backend_ = b; }
    void SetViewer(std::shared_ptr<Viewer> v) { viewer_ = v; }
    void SetCameras(Camera::Ptr left, Camera::Ptr right) {
        camera_left_ = left; camera_right_ = right;
    }
   private:
    bool Track();           bool Reset();
    int  TrackLastFrame();  int  EstimateCurrentPose();
    bool InsertKeyframe();  bool StereoInit();
    int  DetectFeatures();  int  FindFeaturesInRight();
    bool BuildInitMap();    int  TriangulateNewPoints();
    void SetObservationsForKeyFrame();

    FrontendStatus status_ = FrontendStatus::INITING;
    Frame::Ptr current_frame_ = nullptr, last_frame_ = nullptr;
    Camera::Ptr camera_left_ = nullptr, camera_right_ = nullptr;
    Map::Ptr map_ = nullptr;
    std::shared_ptr<Backend> backend_ = nullptr;
    std::shared_ptr<Viewer>  viewer_  = nullptr;
    SE3 relative_motion_;       // T between last and current frame (motion model)
    int tracking_inliers_ = 0;  // inliers, used for keyframe decision

    int num_features_ = 200;                    // GFTT max corners per frame
    int num_features_init_ = 100;               // min stereo matches to initialize
    int num_features_tracking_ = 50;            // > this -> TRACKING_GOOD
    int num_features_tracking_bad_ = 20;        // > this -> TRACKING_BAD else LOST
    int num_features_needed_for_keyframe_ = 80; // < this -> insert keyframe
    cv::Ptr<cv::GFTTDetector> gftt_;            // feature detector
};
```

<a id="tab-sys-frontend-params"></a>

*表 17.2：前端关键参数（默认值）*

| 参数 | 默认 | 含义 |
|:---|:---|:---|
| `num_features_` | 200 | 每帧 GFTT 提取的角点数上限 |
| `num_features_init_` | 100 | 初始化时左右目最少匹配数（不足则初始化失败） |
| `num_features_tracking_` | 50 | 内点 $>$ 此 $\to$ TRACKING_GOOD |
| `num_features_tracking_bad_` | 20 | 内点 $>$ 此（且 $\le50$）$\to$ BAD；$\le20\to$ LOST |
| `num_features_needed_for_keyframe_` | 80 | 内点 $<$ 此 $\to$ 当前帧设为关键帧 |

<a id="sec-sys-track"></a>
### 入口与追踪主流程
前端的对外入口 `AddFrame` 是一个*状态分发器*：按当前状态调初始化、追踪或重置，处理完把当前帧存为上一帧供下次参考。构造函数从配置文件读取特征数并建好 GFTT 检测器。

**代码：前端构造与入口（src/frontend.cpp）**

```cpp
Frontend::Frontend() {
    gftt_ = cv::GFTTDetector::create(Config::Get<int>("num_features"), 0.01, 20);
    num_features_init_ = Config::Get<int>("num_features_init");
    num_features_      = Config::Get<int>("num_features");
}

bool Frontend::AddFrame(myslam::Frame::Ptr frame) {
    current_frame_ = frame;
    switch (status_) {
        case FrontendStatus::INITING:        StereoInit(); break;
        case FrontendStatus::TRACKING_GOOD:
        case FrontendStatus::TRACKING_BAD:   Track();      break;
        case FrontendStatus::LOST:           Reset();      break;
    }
    last_frame_ = current_frame_;            // remember for next-frame optical flow
    return true;
}
```

追踪主流程 `Track` 串起“预测初值 $\to$ 光流追踪 $\to$ 优化位姿 $\to$ 判状态 $\to$ 看要不要插关键帧 $\to$ 更新运动模型”这一整套。它体现了两个关键思想：用*恒速运动模型*给位姿一个好初值，以及把“前端结果作为后端初值”的思路一路贯穿。

**代码：追踪主流程 Track（src/frontend.cpp）**

```cpp
bool Frontend::Track() {
    if (last_frame_) {
        // constant-velocity motion model: predict pose as init guess
        current_frame_->SetPose(relative_motion_ * last_frame_->Pose());
    }
    int num_track_last = TrackLastFrame();        // LK flow: last->current (left)
    tracking_inliers_  = EstimateCurrentPose();   // pose-only BA, returns inliers

    if (tracking_inliers_ > num_features_tracking_)          status_ = FrontendStatus::TRACKING_GOOD;
    else if (tracking_inliers_ > num_features_tracking_bad_) status_ = FrontendStatus::TRACKING_BAD;
    else                                                     status_ = FrontendStatus::LOST;

    InsertKeyframe();                              // insert keyframe if inliers too few
    relative_motion_ = current_frame_->Pose() * last_frame_->Pose().inverse(); // update model
    if (viewer_) viewer_->AddCurrentFrame(current_frame_);
    return true;
}
```

> [!TIP]
> **洞见**
>
> **恒速运动模型为什么左乘？** 帧位姿存的是 $\mathbf{T}_{cw}$。相邻帧的相对运动定义为 $\Delta\mathbf{T}=\mathbf{T}_{cw}^{(k)}\big(\mathbf{T}_{cw}^{(k-1)}\big)^{-1}$（这正是 `Track` 末尾对 `relative_motion_` 的更新式）。假设“这一帧相对上一帧的运动 $\approx$ 上一帧相对上上帧的运动”，就能用 $\Delta\mathbf{T}$ 把上一帧位姿外推为本帧初值：$\mathbf{T}_{cw}^{(k)}\approx\Delta\mathbf{T}\cdot\mathbf{T}_{cw}^{(k-1)}$——对应代码里的 `relative_motion_ * last_frame_->Pose()`（左乘）。一个好初值能让后面的光流和 pose-only BA 收敛得又快又稳，这就是“运动先验”的价值。

<a id="sec-sys-trackflow"></a>
### 时序光流：把上一帧追到当前帧
`TrackLastFrame` 用金字塔 LK 光流把上一帧的左目特征追踪到当前帧左目。这里有一个把“运动先验注入像素级”的关键技巧：如果某个特征已经关联了地图点，就先把这个 3D 点按*当前帧的预测位姿*投影到像素，作为光流的初始猜测；配合 `OPTFLOW_USE_INITIAL_FLOW` 标志，光流就从这个更接近真值的位置出发，大位移下也能稳稳收敛。

**代码：时序光流 TrackLastFrame（src/frontend.cpp）**

```cpp
int Frontend::TrackLastFrame() {
    std::vector<cv::Point2f> kps_last, kps_current;
    for (auto &kp : last_frame_->features_left_) {
        if (kp->map_point_.lock()) {              // has a 3D landmark -> project as guess
            auto mp = kp->map_point_.lock();
            auto px = camera_left_->world2pixel(mp->pos_, current_frame_->Pose());
            kps_last.push_back(kp->position_.pt);
            kps_current.push_back(cv::Point2f(px[0], px[1]));
        } else {                                  // no landmark -> start from same pixel
            kps_last.push_back(kp->position_.pt);
            kps_current.push_back(kp->position_.pt);
        }
    }
    std::vector<uchar> status;
    Mat error;
    cv::calcOpticalFlowPyrLK(
        last_frame_->left_img_, current_frame_->left_img_, kps_last, kps_current,
        status, error, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);            // use the projected guess

    int num_good_pts = 0;
    for (size_t i = 0; i < status.size(); ++i) {
        if (status[i]) {
            cv::KeyPoint kp(kps_current[i], 7);
            Feature::Ptr feature(new Feature(current_frame_, kp));
            feature->map_point_ = last_frame_->features_left_[i]->map_point_; // inherit
            current_frame_->features_left_.push_back(feature);
            num_good_pts++;
        }
    }
    LOG(INFO) << "Find " << num_good_pts << " in the last image.";
    return num_good_pts;
}
```

追踪成功的点（`status[i]` 为真）会在当前帧建一个新 `Feature`，并*继承*上一帧对应特征的地图点关联——这样“2D–3D 对应”就随光流自动传递到了新帧，紧接着的 `EstimateCurrentPose` 就能用它们优化位姿。LK 光流本身的灰度不变假设、最小二乘解、金字塔由粗到精等推导见 [第 5 章](05_视觉里程计.md)，此处只用其接口。

<a id="sec-sys-poseonly"></a>
### 仅优化位姿的 BA（pose-only BA）
**固定地图点，只调这一帧的位姿。** 有了一批“当前帧 2D 像素 $\leftrightarrow$ 已知 3D 地图点”的对应，估计当前帧位姿就是一个 PnP 问题；这里用它的非线性优化形式——只有一个位姿顶点、若干条重投影边的 g2o 问题，地图点固定不动。这就是 motion-only BA / pose-only BA。

**代码：pose-only BA:EstimateCurrentPose（src/frontend.cpp）**

```cpp
int Frontend::EstimateCurrentPose() {
    typedef g2o::BlockSolver_6_3 BlockSolverType;
    typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType> LinearSolverType;
    auto solver = new g2o::OptimizationAlgorithmLevenberg(
        g2o::make_unique<BlockSolverType>(g2o::make_unique<LinearSolverType>()));
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);

    VertexPose *vertex_pose = new VertexPose();   // the only vertex: current pose
    vertex_pose->setId(0);
    vertex_pose->setEstimate(current_frame_->Pose());
    optimizer.addVertex(vertex_pose);

    Mat33 K = camera_left_->K();
    int index = 1;
    std::vector<EdgeProjectionPoseOnly *> edges;
    std::vector<Feature::Ptr> features;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        auto mp = current_frame_->features_left_[i]->map_point_.lock();
        if (mp) {
            features.push_back(current_frame_->features_left_[i]);
            EdgeProjectionPoseOnly *edge = new EdgeProjectionPoseOnly(mp->pos_, K);
            edge->setId(index);
            edge->setVertex(0, vertex_pose);
            edge->setMeasurement(toVec2(current_frame_->features_left_[i]->position_.pt));
            edge->setInformation(Eigen::Matrix2d::Identity());
            edge->setRobustKernel(new g2o::RobustKernelHuber);
            edges.push_back(edge);
            optimizer.addEdge(edge);
            index++;
        }
    }

    const double chi2_th = 5.991;                 // chi-square, dof=2, alpha=0.05
    int cnt_outlier = 0;
    for (int iteration = 0; iteration < 4; ++iteration) {
        vertex_pose->setEstimate(current_frame_->Pose());  // reset to same init each round
        optimizer.initializeOptimization();
        optimizer.optimize(10);
        cnt_outlier = 0;
        for (size_t i = 0; i < edges.size(); ++i) {        // count and flag outliers
            auto e = edges[i];
            if (features[i]->is_outlier_) e->computeError();
            if (e->chi2() > chi2_th) {
                features[i]->is_outlier_ = true;  e->setLevel(1); cnt_outlier++;
            } else {
                features[i]->is_outlier_ = false; e->setLevel(0);
            }
            if (iteration == 2) e->setRobustKernel(nullptr); // drop kernel for final refine
        }
    }
    current_frame_->SetPose(vertex_pose->estimate());
    for (auto &feat : features) {                  // detach outlier landmark links
        if (feat->is_outlier_) {
            feat->map_point_.reset();
            feat->is_outlier_ = false;             // maybe usable again later
        }
    }
    return features.size() - cnt_outlier;          // = tracking_inliers_
}
```

**数学：这条边在算什么。** 对单个观测，重投影误差与目标函数为

<a id="eq-sys-reproj"></a>
<a id="eq-sys-poseonly"></a>

$$
\begin{align*}
\mathbf{e}_i &= \mathbf{z}_i-\pi\!\big(K\,(\mathbf{T}\,\mathbf{p}_i)\big),\qquad
  \pi([X,Y,Z]^\top)=\Big[\tfrac{X}{Z},\ \tfrac{Y}{Z}\Big]^\top, \tag{17.1} \\
\mathbf{T}^\star &= \arg\min_{\mathbf{T}}\ \tfrac12\sum_i \rho\!\Big(\big\|\mathbf{e}_i\big\|^2_{\boldsymbol\Sigma_v^{-1}}\Big),
  \qquad \boldsymbol\Sigma_v=\mathbf{I}_{2\times2},\ \rho=\text{Huber}, \tag{17.2}
\end{align*}
$$

其中 $\pi$ 只做去齐次（除以第三分量），内参由外层 $K$ 乘入，合起来 $\pi(K\mathbf{p}_c)=\big[f_x\tfrac{X}{Z}+c_x,\ f_y\tfrac{Y}{Z}+c_y\big]^\top$，与代码 `K*(T*p)` 再除以第三分量一致；$\mathbf{T}=\mathbf{T}_{cw}$ 是待优化位姿、$\mathbf{p}_i$ 是固定的地图点世界坐标。雅可比 $\partial\mathbf{e}/\partial\delta\boldsymbol\xi$ 的解析式见 [第 17.5 节](#sec-sys-jacobian)。

> [!TIP]
> **洞见**
>
> **“先用 Huber 抗外点、后期去核精修”的两段式。** 这段代码迭代 4 轮，每轮先 `optimize(10)` 再按 $\chi^2>5.991$ 标外点（`setLevel(1)` 使其下轮不参与）。前三轮（`iteration`$=0,1,2$）的优化都挂着 Huber 鲁棒核压制误匹配；第三轮优化结束、标记外点时（`iteration==2`）*摘掉鲁棒核*，第四轮用纯二次代价做精确优化——因为这时大部分外点已被踢出，剩下的内点用纯二次代价收敛得更准。另外每轮都把顶点估计*重置回*同一个初值再优化，让外点判定基于一致的起点、更稳定。这套“先稳后准”的外点处理范式，在工业级 SLAM 里随处可见。

> [!CAUTION]
> **陷阱：思维陷阱：把“外点”当成永久判决**
>
> 注意结尾：被判外点的特征只是 `map_point_.reset()` 断开它当前的错误地图点关联，却把 `is_outlier_` 复位为 `false`——理由是“将来也许还能用”。这提醒我们：在 SLAM 里外点判定往往是*这一次优化*的局部结论，不必立即永久废弃。一个点这帧匹配错了，下几帧视角变了可能又对了。轻易永久删点，会让地图越跑越空。

<a id="sec-sys-init"></a>
### 初始化：单帧双目建图
**开局时没有任何地图点，怎么起步？** 追踪需要“2D–3D 对应”，可系统刚启动时一张地图点都没有。双目可以直接起步：第一帧的左右目就能三角化出一批带尺度的地图点，从而*单帧完成初始化*。`StereoInit` 把这一过程串起来：左目提特征 $\to$ 右目光流匹配 $\to$ 匹配数够多则三角化建初始地图。

**代码：初始化总流程（src/frontend.cpp）**

```cpp
bool Frontend::StereoInit() {
    int num_features_left = DetectFeatures();        // detect in left image
    int num_coor_features = FindFeaturesInRight();   // match to right image
    if (num_coor_features < num_features_init_) return false;   // not enough -> retry
    bool build_map_success = BuildInitMap();
    if (build_map_success) {
        status_ = FrontendStatus::TRACKING_GOOD;
        if (viewer_) { viewer_->AddCurrentFrame(current_frame_); viewer_->UpdateMap(); }
        return true;
    }
    return false;
}
```

**带掩膜的特征提取：别让角点扎堆。** `DetectFeatures` 用 GFTT 提角点，但先建一张掩膜：把*已有特征*周围 $10\times10$ 的区域涂黑，GFTT 只在空白处提新点。这避免了特征全挤在纹理丰富的一小块、其它区域却没有约束的问题。注意：初始化提特征与关键帧补提特征*复用同一个函数*，这正是“把功能拆成短小可复用函数”的好处。

**代码：带掩膜的特征提取 DetectFeatures（src/frontend.cpp）**

```cpp
int Frontend::DetectFeatures() {
    cv::Mat mask(current_frame_->left_img_.size(), CV_8UC1, 255);
    for (auto &feat : current_frame_->features_left_) {      // mask out existing features
        cv::rectangle(mask, feat->position_.pt - cv::Point2f(10, 10),
                      feat->position_.pt + cv::Point2f(10, 10), 0, CV_FILLED);
    }
    std::vector<cv::KeyPoint> keypoints;
    gftt_->detect(current_frame_->left_img_, keypoints, mask);  // only in blank regions
    int cnt_detected = 0;
    for (auto &kp : keypoints) {
        current_frame_->features_left_.push_back(
            Feature::Ptr(new Feature(current_frame_, kp)));
        cnt_detected++;
    }
    LOG(INFO) << "Detect " << cnt_detected << " new features";
    return cnt_detected;
}
```

**左右目光流匹配：用光流代替极线搜索。** 传统双目用“沿极线一维搜索”找左右对应，本实现从简，直接用 LK 光流把左目特征追到右图（有地图点的用右目投影作初值，否则用左目同像素）。匹配成功的在右图建 `Feature` 并标 `is_on_left_image_=false`；*失败的在 `features_right_` 对应位置填 `nullptr`*，以保持左右下标严格一一对应——这是后面三角化能直接用 `[i]` 配对的前提。

**代码：左右目光流匹配 FindFeaturesInRight（src/frontend.cpp）**

```cpp
int Frontend::FindFeaturesInRight() {
    std::vector<cv::Point2f> kps_left, kps_right;
    for (auto &kp : current_frame_->features_left_) {
        kps_left.push_back(kp->position_.pt);
        auto mp = kp->map_point_.lock();
        if (mp) {                                  // project to right as init guess
            auto px = camera_right_->world2pixel(mp->pos_, current_frame_->Pose());
            kps_right.push_back(cv::Point2f(px[0], px[1]));
        } else {
            kps_right.push_back(kp->position_.pt); // same pixel as in left
        }
    }
    std::vector<uchar> status; Mat error;
    cv::calcOpticalFlowPyrLK(
        current_frame_->left_img_, current_frame_->right_img_, kps_left, kps_right,
        status, error, cv::Size(11, 11), 3,
        cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01),
        cv::OPTFLOW_USE_INITIAL_FLOW);

    int num_good_pts = 0;
    for (size_t i = 0; i < status.size(); ++i) {
        if (status[i]) {
            cv::KeyPoint kp(kps_right[i], 7);
            Feature::Ptr feat(new Feature(current_frame_, kp));
            feat->is_on_left_image_ = false;
            current_frame_->features_right_.push_back(feat);
            num_good_pts++;
        } else {
            current_frame_->features_right_.push_back(nullptr); // keep index alignment
        }
    }
    LOG(INFO) << "Find " << num_good_pts << " in the right image.";
    return num_good_pts;
}
```

**三角化建初始地图。** `BuildInitMap` 用左右目相机外参作两个视角，把每对左右匹配像素反投影到归一化平面后做三角化（要求深度为正才接受），为每个有效点建一个 `MapPoint`、加上左右两个观测、关联回左右 `Feature`、插入地图；最后把当前帧设为*第一个关键帧*、插入地图并触发后端。

**代码：三角化建初始地图 BuildInitMap（src/frontend.cpp）**

```cpp
bool Frontend::BuildInitMap() {
    std::vector<SE3> poses{camera_left_->pose(), camera_right_->pose()};  // two views
    size_t cnt_init_landmarks = 0;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        if (current_frame_->features_right_[i] == nullptr) continue;      // no right match
        std::vector<Vec3> points{
            camera_left_->pixel2camera(
                Vec2(current_frame_->features_left_[i]->position_.pt.x,
                     current_frame_->features_left_[i]->position_.pt.y)),
            camera_right_->pixel2camera(
                Vec2(current_frame_->features_right_[i]->position_.pt.x,
                     current_frame_->features_right_[i]->position_.pt.y))};
        Vec3 pworld = Vec3::Zero();
        if (triangulation(poses, points, pworld) && pworld[2] > 0) {      // accept if depth>0
            auto new_map_point = MapPoint::CreateNewMappoint();
            new_map_point->SetPos(pworld);
            new_map_point->AddObservation(current_frame_->features_left_[i]);
            new_map_point->AddObservation(current_frame_->features_right_[i]);
            current_frame_->features_left_[i]->map_point_  = new_map_point;
            current_frame_->features_right_[i]->map_point_ = new_map_point;
            cnt_init_landmarks++;
            map_->InsertMapPoint(new_map_point);
        }
    }
    if (cnt_init_landmarks < num_features_init_) {  // 有效点太少:初始化不算成功
        LOG(WARNING) << "init failed: only " << cnt_init_landmarks << " landmarks";
        return false;                               // 不建关键帧、不唤醒后端
    }
    current_frame_->SetKeyFrame();
    map_->InsertKeyFrame(current_frame_);
    backend_->UpdateMap();                          // wake up backend
    LOG(INFO) << "Initial map created with " << cnt_init_landmarks << " map points";
    return true;
}
```

那道 `cnt_init_landmarks` 判断不能省。原实现里这个计数只用来打日志，函数末尾无条件 `return true`——于是即使一个点都没三角化成功（左右目全无匹配、或全部深度为负），也会照样建出一个*空地图*的关键帧、唤醒后端，并向调用方报告初始化成功。调用方（[第 17.4 节](#sec-sys-frontend) 的 `StereoInit`）完全信任这个返回值，直接把状态切到 <span class="sans-serif">TRACKING_GOOD</span>，随后第一帧跟踪就会因为没有地图点而全部失败，系统进入一段“状态显示正常、实际什么也没在跟”的假运行。这与后文 <span class="sans-serif">LOST</span> 状态那处“函数说自己成功了、实际什么也没做”的缺陷同源：**返回值必须反映它声称的那件事是否真的成立**。判据用现成的 `num_features_init_`（配置里已有的初始化最少特征数）即可；更严格的实现还会同时检查双目视差是否足够、以及三角化点的重投影误差分布，避免“点数够但全是坏点”。

**三角化的实现：线性 DLT + SVD。** `triangulation` 用经典的线性三角化（DLT）。设第 $i$ 个视角投影矩阵 $P_i=[\mathbf{T}_i]_{3\times4}$、归一化平面观测 $\mathbf{x}_i=[x_i,y_i,1]^\top$，投影关系 $s_i\mathbf{x}_i=P_i\mathbf{X}$（$\mathbf{X}$ 为齐次 3D 点）。两边叉乘 $\mathbf{x}_i$ 消去尺度 $s_i$，每个视角给出两条线性方程

<a id="eq-sys-triang"></a>

$$
x_i\,(\mathbf{p}_i^{(3)})^\top\mathbf{X}-(\mathbf{p}_i^{(1)})^\top\mathbf{X}=0,\qquad
  y_i\,(\mathbf{p}_i^{(3)})^\top\mathbf{X}-(\mathbf{p}_i^{(2)})^\top\mathbf{X}=0, \tag{17.3}
$$

其中 $\mathbf{p}_i^{(k)}$ 是 $P_i$ 的第 $k$ 行。堆叠所有视角得 $A\mathbf{X}=\mathbf{0}$，对 $A$ 做 SVD，解取 $V$ 的最后一列再齐次归一化。

**代码：线性三角化 triangulation（include/myslam/algorithm.h）**

```cpp
inline bool triangulation(const std::vector<SE3> &poses,
                          const std::vector<Vec3> points, Vec3 &pt_world) {
    MatXX A(2 * poses.size(), 4);
    VecX b(2 * poses.size());  b.setZero();
    for (size_t i = 0; i < poses.size(); ++i) {
        Mat34 m = poses[i].matrix3x4();
        A.block<1, 4>(2 * i, 0)     = points[i][0] * m.row(2) - m.row(0);
        A.block<1, 4>(2 * i + 1, 0) = points[i][1] * m.row(2) - m.row(1);
    }
    auto svd = A.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV);
    pt_world = (svd.matrixV().col(3) / svd.matrixV()(3, 3)).head<3>();
    // quality check: smallest vs second-smallest singular value
    if (svd.singularValues()[3] / svd.singularValues()[2] < 1e-2)
        return true;        // small ratio => clean 1-D null space => well-conditioned, accept
    return false;
}
```

> [!CAUTION]
> **陷阱：编程陷阱：把“小奇异值比”误读成“解不好”**
>
> 上面 `triangulation` 末尾那道 `singularValues()[3] / singularValues()[2] < 1e-2` 常被误读。对齐次系统 $\mathbf{A}\mathbf{X}=\mathbf{0}$，解取*最小*奇异向量；它稳不稳，由 $\sigma_3$ 与 $\sigma_4$ 的*间隙*决定：$\sigma_4/\sigma_3\ll1$ 说明存在一个*干净、良分离的一维零空间*，解**良态**；$\sigma_4/\sigma_3\to1$ 才是零方向不唯一的**退化**。视差不足时两视角的方程近乎重复、$\mathbf{A}$ 逼近秩 $2$，$\sigma_3$ 会*跟着塌下去*，比值*反而*升到 $O(1)$——判据正是这样抓住“视差不足”的。所以*比值 $<10^{-2}$ 时 `return true`（接受）是**对的***。
>
> 真正与代码矛盾的，是 `slambook2` 里那句中文注释（“解质量不好，放弃”）：**注释写反了，代码没写反。**照注释去“把两个 `return` 对调”，会*拒掉几乎全部好点、同时收下几乎全部退化解*——初始地图直接建不起来，垃圾却全进了地图。
>
> **正确做法**：保留返回逻辑，另加真正的质量门（视差角、正深度 $Z>0$、重投影误差）。这个奇异值比查的是“零空间干不干净”，*不是*“深度准不准”——$Z=1000$ m、视差不到 $0.4$ 像素的远点，同样能拿到很小的比值而被接受。此函数仅见于配套源码、教材正文未印——这恰恰说明：*读懂一个系统，光看书里印出的片段不够，必须去读完整源码、亲自跑一遍，并且对自己读出的“bug”也保持怀疑*。

<a id="sec-sys-keyframe"></a>
### 关键帧选取与关键帧的专属工作
**准则：追踪内点掉到阈值以下，就插关键帧。** 本章的关键帧准则极简：`tracking_inliers_ < 80` 就把当前帧设为关键帧。直觉是——*当追踪到的内点数掉下来，说明视野变化大、现有地图点不够用了，该补结构了*。一旦判为关键帧，就做四件*只对关键帧做*的事：登记观测、提新特征、右目匹配、三角化新点，最后触发后端。

**代码：关键帧插入与三角化新点（src/frontend.cpp）**

```cpp
bool Frontend::InsertKeyframe() {
    if (tracking_inliers_ >= num_features_needed_for_keyframe_)
        return false;                              // still enough -> not a keyframe
    current_frame_->SetKeyFrame();
    map_->InsertKeyFrame(current_frame_);
    SetObservationsForKeyFrame();                  // register obs for tracked landmarks
    DetectFeatures();                              // detect new features (masked)
    FindFeaturesInRight();                         // match new ones to right image
    TriangulateNewPoints();                        // triangulate new landmarks
    backend_->UpdateMap();                         // trigger backend
    if (viewer_) viewer_->UpdateMap();
    return true;
}

void Frontend::SetObservationsForKeyFrame() {
    for (auto &feat : current_frame_->features_left_) {
        auto mp = feat->map_point_.lock();
        if (mp) mp->AddObservation(feat);          // only keyframes add observations
    }
}

int Frontend::TriangulateNewPoints() {
    std::vector<SE3> poses{camera_left_->pose(), camera_right_->pose()};
    SE3 current_pose_Twc = current_frame_->Pose().inverse();   // camera -> world
    int cnt_triangulated_pts = 0;
    for (size_t i = 0; i < current_frame_->features_left_.size(); ++i) {
        if (current_frame_->features_left_[i]->map_point_.expired() &&
            current_frame_->features_right_[i] != nullptr) {   // no landmark yet & has right
            std::vector<Vec3> points{
                camera_left_->pixel2camera(
                    Vec2(current_frame_->features_left_[i]->position_.pt.x,
                         current_frame_->features_left_[i]->position_.pt.y)),
                camera_right_->pixel2camera(
                    Vec2(current_frame_->features_right_[i]->position_.pt.x,
                         current_frame_->features_right_[i]->position_.pt.y))};
            Vec3 pworld = Vec3::Zero();
            if (triangulation(poses, points, pworld) && pworld[2] > 0) {
                auto new_map_point = MapPoint::CreateNewMappoint();
                pworld = current_pose_Twc * pworld;            // camera frame -> world
                new_map_point->SetPos(pworld);
                new_map_point->AddObservation(current_frame_->features_left_[i]);
                new_map_point->AddObservation(current_frame_->features_right_[i]);
                current_frame_->features_left_[i]->map_point_  = new_map_point;
                current_frame_->features_right_[i]->map_point_ = new_map_point;
                map_->InsertMapPoint(new_map_point);
                cnt_triangulated_pts++;
            }
        }
    }
    LOG(INFO) << "new landmarks: " << cnt_triangulated_pts;
    return cnt_triangulated_pts;
}
```

> [!CAUTION]
> **陷阱：概念误区：以为 `TriangulateNewPoints` 和 `BuildInitMap` 是重复代码**
>
> 两者看着像，关键差别在*坐标系*：初始化时当前帧位姿是单位阵（世界系即首帧相机系），三角化结果*直接*就是世界坐标；而追踪阶段当前帧位姿 $\mathbf{T}_{cw}\ne\mathbf{I}$，三角化得到的是*相机系*坐标，必须 `pworld = current_pose_Twc * pworld` 左乘 $\mathbf{T}_{wc}$ 转到世界系。漏掉这一步，新建的地图点会全错位。另一个细节：`SetObservationsForKeyFrame` 只在关键帧时给地图点*登记观测*——这意味着 `observed_times_` 的语义是“被*关键帧*观测的次数”，普通追踪帧不计入，这让地图清理的判据更稳定。

**追踪丢失：本实现只是重置。** 按 [算法 17.1](#alg-sys-frontend)，追踪丢失应重置前端并重新初始化。但官方仓库的 `Reset` 其实是*空实现*（只打日志）：

**代码：Reset（src/frontend.cpp）**

```cpp
bool Frontend::Reset() {
    LOG(INFO) << "Reset is not implemented. ";     // a known simplification
    return true;
}
```

这是精简 VO 的一处未完成。工业系统在 LOST 时不会简单重置，而是触发**重定位**（relocalization）——在全局关键帧库里用词袋找候选、再用 PnP + RANSAC 恢复位姿（见 [第 17.9 节](#sec-sys-orbslam)）。这也提示：一个“能跑通顺利场景”的 demo 和一个“能从失败中恢复”的系统之间，还隔着重定位、回环这些难关。

> [!WARNING]
> **练习：练习**
>
> 1.  把关键帧准则从“内点 $<80$”改成“距上次关键帧已过 $N$ 帧”，会有什么利弊？（提示：相机静止时会怎样？）
>
> 2.  实现 [第 5 章](05_视觉里程计.md) 习题里的“一维极线搜索”替代 `FindFeaturesInRight` 的二维光流。KITTI 已做立体校正、视差只沿水平方向，这能省多少计算？
>
> 3.  构造一个*基线塌缩*（两帧几乎重合）的算例，算出 `triangulation` 里的 $\sigma_4/\sigma_3$，说明它为什么*反而*升到 $O(1)$；再给该函数补一个真正的质量门（视差角或重投影误差），并对比补门前后初始地图点数的变化。
>
> 4.  给 `Reset` 写一个最朴素的实现：清空当前帧特征、状态置回 INITING。它和真正的重定位差在哪？

<a id="sec-sys-jacobian"></a>
## g2o 顶点与边：误差和雅可比的落地
**前后端都靠这几个 g2o 类型。** 前端的 pose-only BA 用了 `VertexPose` 与 `EdgeProjectionPoseOnly`，后端的局部 BA 还要用 `VertexXYZ` 与二元边 `EdgeProjection`。它们定义了“位姿怎么更新、误差怎么算、雅可比是什么”——是把 [式 (17.1)](#eq-sys-reproj) 的数学落成代码的地方。本节先把它们摆出来，后端就能直接调用。

**位姿顶点：估计量是 $\mathrm{SE}(3)$，增量是 6 维李代数。** 位姿顶点的更新 `oplusImpl` 把 6 维增量 $\delta\boldsymbol\xi$ 经指数映射作用到当前估计。本章复用的配套代码用*左乘*（左扰动）$\mathbf{T}\leftarrow\exp(\delta\boldsymbol\xi^\wedge)\mathbf{T}$ [高翔等, 2019]；按本书右扰动主约定则写成*右乘* $\mathbf{T}\leftarrow\mathbf{T}\exp(\delta\boldsymbol\xi^\wedge)$，两者雅可比相差一个伴随（$\mathbf{J}_{\text{右}}=\mathbf{J}_{\text{左}}\,\mathrm{Ad}(\mathbf{T})$，全套换算在 [第 5 章](05_视觉里程计.md)）。这里点一个换约定时的易错处：**平移与旋转两组列都会变，不是只差“旋转 3 列”**——以点变换的雅可比为例（按本书转动在前排列），左扰动是 $[\,-(\mathbf{R}\mathbf{p}+\mathbf{t})^\wedge,\ \mathbf{I}\,]$，右扰动是 $[\,-\mathbf{R}\mathbf{p}^\wedge,\ \mathbf{R}\,]$，连平移块都从 $\mathbf{I}$ 变成了 $\mathbf{R}$（因 $\mathrm{SE}(3)$ 伴随里平移对平移的右下块是 $\mathbf{R}$、非单位阵）；“左右只差一个旋转块”只对 $\mathrm{SO}(3)$ 成立。所以**本章配套代码统一走左扰动**，雅可比的扰动侧必须与 `oplusImpl` 的乘法侧同侧。路标顶点 `VertexXYZ` 则是普通三维向量加法（路标在 $\mathbb{R}^3$，无流形约束）。

**代码：g2o 顶点（include/myslam/g2o_types.h）**

```cpp
class VertexPose : public g2o::BaseVertex<6, SE3> {
   public:
    virtual void setToOriginImpl() override { _estimate = SE3(); }
    virtual void oplusImpl(const double *update) override {
        Vec6 dx;
        dx << update[0], update[1], update[2], update[3], update[4], update[5];
        _estimate = SE3::exp(dx) * _estimate;     // left perturbation (slambook2 original)
        // book convention (right perturbation): _estimate = _estimate * SE3::exp(dx);
    }
    virtual bool read(std::istream &in) override  { return true; }
    virtual bool write(std::ostream &out) const override { return true; }
};

class VertexXYZ : public g2o::BaseVertex<3, Vec3> {
   public:
    virtual void setToOriginImpl() override { _estimate = Vec3::Zero(); }
    virtual void oplusImpl(const double *update) override {
        _estimate[0] += update[0]; _estimate[1] += update[1]; _estimate[2] += update[2];
    }
    virtual bool read(std::istream &in) override  { return true; }
    virtual bool write(std::ostream &out) const override { return true; }
};
```

**两类重投影边。** 一元边 `EdgeProjectionPoseOnly` 只连位姿顶点（地图点固定，用于前端 pose-only BA）；二元边 `EdgeProjection` 连位姿与路标两个顶点（用于后端局部 BA），并在构造时传入该目的外参 `cam_ext`——这样同一个位姿顶点经左目外参、右目外参分别投影，双目基线信息就自然进了 BA。

**代码：g2o 边与雅可比（include/myslam/g2o_types.h）**

```cpp
class EdgeProjectionPoseOnly : public g2o::BaseUnaryEdge<2, Vec2, VertexPose> {
   public:
    EdgeProjectionPoseOnly(const Vec3 &pos, const Mat33 &K) : _pos3d(pos), _K(K) {}
    virtual void computeError() override {
        const VertexPose *v = static_cast<VertexPose *>(_vertices[0]);
        SE3 T = v->estimate();
        Vec3 pos_pixel = _K * (T * _pos3d);
        pos_pixel /= pos_pixel[2];
        _error = _measurement - pos_pixel.head<2>();    // e = z - pi(...)
    }
    virtual void linearizeOplus() override {
        const VertexPose *v = static_cast<VertexPose *>(_vertices[0]);
        SE3 T = v->estimate();
        Vec3 pos_cam = T * _pos3d;
        double fx = _K(0, 0), fy = _K(1, 1);
        double X = pos_cam[0], Y = pos_cam[1], Z = pos_cam[2];
        double Zinv = 1.0 / (Z + 1e-18), Zinv2 = Zinv * Zinv;
        _jacobianOplusXi << -fx * Zinv, 0, fx * X * Zinv2, fx * X * Y * Zinv2,
            -fx - fx * X * X * Zinv2, fx * Y * Zinv, 0, -fy * Zinv,
            fy * Y * Zinv2, fy + fy * Y * Y * Zinv2, -fy * X * Y * Zinv2, -fy * X * Zinv;
    }
    virtual bool read(std::istream &in) override  { return true; }
    virtual bool write(std::ostream &out) const override { return true; }
   private:
    Vec3 _pos3d; Mat33 _K;
};

class EdgeProjection : public g2o::BaseBinaryEdge<2, Vec2, VertexPose, VertexXYZ> {
   public:
    EdgeProjection(const Mat33 &K, const SE3 &cam_ext) : _K(K) { _cam_ext = cam_ext; }
    virtual void computeError() override {
        const VertexPose *v0 = static_cast<VertexPose *>(_vertices[0]);
        const VertexXYZ  *v1 = static_cast<VertexXYZ  *>(_vertices[1]);
        SE3 T = v0->estimate();
        Vec3 pos_pixel = _K * (_cam_ext * (T * v1->estimate()));   // ext then K
        pos_pixel /= pos_pixel[2];
        _error = _measurement - pos_pixel.head<2>();
    }
    virtual void linearizeOplus() override {
        const VertexPose *v0 = static_cast<VertexPose *>(_vertices[0]);
        const VertexXYZ  *v1 = static_cast<VertexXYZ  *>(_vertices[1]);
        SE3 T = v0->estimate(); Vec3 pw = v1->estimate();
        Vec3 pos_ref = T * pw;               // 双目参考系下的点 q（位姿顶点作用到此为止）
        Vec3 pos_cam = _cam_ext * pos_ref;   // 该目相机系下的点 p_c（再经外参）
        double fx = _K(0, 0), fy = _K(1, 1);
        double X = pos_cam[0], Y = pos_cam[1], Z = pos_cam[2];
        double Zinv = 1.0 / (Z + 1e-18), Zinv2 = Zinv * Zinv;
        Eigen::Matrix<double, 2, 3> Jp;      // d(-pi)/d(p_c)，e = z - pi 的负号已并入
        Jp << -fx * Zinv, 0, fx * X * Zinv2,
              0, -fy * Zinv, fy * Y * Zinv2;
        Eigen::Matrix<double, 2, 3> JpR = Jp * _cam_ext.rotationMatrix();
        _jacobianOplusXi.block<2, 3>(0, 0) = JpR;                              // 平移块
        _jacobianOplusXi.block<2, 3>(0, 3) =
            -JpR * Sophus::SO3d::hat(pos_ref);   // 旋转块：叉乘用 q，不是 p_c
        _jacobianOplusXj = JpR * T.rotationMatrix();
    }
    virtual bool read(std::istream &in) override  { return true; }
    virtual bool write(std::ostream &out) const override { return true; }
   private:
    Mat33 _K; SE3 _cam_ext;
};

inline Vec2 toVec2(const cv::Point2f &p) { return Vec2(p.x, p.y); }
```

**雅可比不必在这里重推——它就是 [第 5 章](05_视觉里程计.md) 的重投影雅可比。** 误差 $\mathbf{e}=\mathbf{z}-\pi(K\mathbf{p}_c)$（相机系点 $\mathbf{p}_c=[X,Y,Z]^\top$）对位姿增量的 $2\times6$ 雅可比，与 [第 5 章](05_视觉里程计.md) 里 PnP/BA 用的那个只差列序——本章代码沿用 Sophus 的平移在前 $[\boldsymbol\upsilon;\boldsymbol\omega]$，代码里的雅可比等于 [第 5 章](05_视觉里程计.md) 的本书式右乘 $\boldsymbol\Pi$（前后 $3$ 列对调），其余逐元素相同：左扰动闭式见 [式 (5.45)](05_视觉里程计.md#eq-vo-jac-left)，右扰动版及二者相差一个伴随 $\mathrm{Ad}(\mathbf{T})$ 的关系也一并给在那里（全书统一的全套推导都在 [第 5 章](05_视觉里程计.md)）；对路标的 $2\times3$ 雅可比见 [式 (5.46)](05_视觉里程计.md#eq-vo-de-dPworld)。所以这里不重抄公式，只交代它*落进 g2o 的哪一行*，以及双目比单目多出来的那一步该加在哪。

`EdgeProjectionPoseOnly`（前端，只用左目特征、左目外参是单位阵）里那个 `_jacobianOplusXi` 就是 [第 5 章](05_视觉里程计.md) 的 $2\times6$ 闭式 [式 (5.45)](05_视觉里程计.md#eq-vo-jac-left) 右乘 $\boldsymbol\Pi$——前后 $3$ 列对调成 Sophus 的平移在前列序（外层负号已并入数值），不必改动。二元边 `EdgeProjection` 不一样，它的投影链多了一段外参：$\mathbf p_c=\mathbf T_{\mathrm{ext}}\mathbf T\mathbf p_w$。**位姿顶点作用到的只是链条的中间那一段**——它把世界点搬到*双目参考系*，得到 $\mathbf q=\mathbf T\mathbf p_w$，之后才由固定的 $\mathbf T_{\mathrm{ext}}$ 搬到该目相机系。所以对位姿的左扰动求导要分两截写：

<a id="eq-sys-stereo-jac"></a>

$$
\frac{\partial\mathbf e}{\partial\boldsymbol\delta}
  =\underbrace{\Big(-\frac{\partial\pi}{\partial\mathbf p_c}\Big)}_{2\times3}
   \,\mathbf R_{\mathrm{ext}}\,
   \underbrace{\big[\;-\mathbf q^\wedge\quad \mathbf I\;\big]}_{3\times6},
  \qquad \mathbf q=\mathbf T\mathbf p_w , \tag{17.4}
$$

对路标则是 $\partial\mathbf e/\partial\mathbf p_w=(-\partial\pi/\partial\mathbf p_c)\,\mathbf R_{\mathrm{ext}}\mathbf R$。两处都带 $\mathbf R_{\mathrm{ext}}$，这是意料之中的；**真正容易漏的是 $\mathbf q$**——旋转块里的反对称矩阵取的是*双目参考系*下的 $\mathbf q$，不是相机系下的 $\mathbf p_c$。把闭式照单目原样写、只在 $X,Y,Z$ 处代入 $\mathbf p_c$，等于把 $\mathbf q^\wedge$ 写成了 $\mathbf p_c^\wedge$，而 $\mathbf p_c=\mathbf R_{\mathrm{ext}}\mathbf q+\mathbf t_{\mathrm{ext}}$，两者相差一整项 $\mathbf t_{\mathrm{ext}}^\wedge$。

这个区别在 KITTI 上不能忽略，而且恰恰是*只补外参旋转救不了的那一种*：KITTI 的双目已作立体校正，$\mathbf R_{\mathrm{ext}}=\mathbf I$、$\mathbf t_{\mathrm{ext}}$ 是一段基线平移（约 $0.54$ m）。此时补不补 $\mathbf R_{\mathrm{ext}}$ 毫无区别，漏掉的全部误差都来自 $\mathbf t_{\mathrm{ext}}^\wedge$ 那一项。拿本章的内参（$f_x=f_y=718.856$）与若干随机位姿、深度 $6$–$14$ m 的路标作数值核对：左目边（$\mathbf T_{\mathrm{ext}}=\mathbf I$）照单目写法与中心差分*逐元素相符*，残差 $10^{-7}$ 量级（差分噪声）；右目边照单目写法与差分相差 $27$–$62$，而雅可比自身量级约 $7\times10^2$–$10^3$，即数个百分点的系统性偏差，且[式 (17.4)](#eq-sys-stereo-jac)的写法把残差压回 $10^{-7}$。偏差不大到让 BA 发散，正因如此它最难被发现：收敛照旧，只是右目那一半观测的下降方向一直是歪的。代码按[式 (17.4)](#eq-sys-stereo-jac)右乘 $\boldsymbol\Pi$ 后的 Sophus 列序分块填写（平移块 `JpR` 在前 $3$ 列、旋转块 $-\texttt{JpR}\,\mathbf q^\wedge$ 在后 $3$ 列），并注意 `_jacobianOplusXj` 复用的是已经右乘过 $\mathbf R_{\mathrm{ext}}$ 的 `JpR`，不要再乘一次。

**只强调一处极易翻车的对齐**：本章配套代码走*左扰动*（`oplusImpl` 里 `SE3::exp(dx) * _estimate`），所以 `linearizeOplus` 填的也必须是*左扰动*版雅可比（[式 (5.45)](05_视觉里程计.md#eq-vo-jac-left)，按 Sophus 列序即该式右乘 $\boldsymbol\Pi$）；换成本书右扰动主约定就得两处一起换。**雅可比的扰动侧必须与顶点更新的乘法侧一致**（都左或都右），否则 BA 不收敛——这是把 [第 5 章](05_视觉里程计.md) 的公式搬进 g2o 时最常撞的坑。

<a id="sec-sys-backend"></a>
## 后端：局部 BA 与滑窗优化
**在另一个线程里，把激活窗口优化到最好。** 后端的任务清晰：每当地图更新，就取出*激活窗口*内的关键帧与路标，做一次联合 BA，再把结果写回地图。它比前端逻辑更简单（不到 200 行），但藏着多线程同步、Schur 边缘化、自适应外点剔除三个值得细讲的点。

**后端类：互斥锁、条件变量与原子布尔。** 后端独占一个线程，靠互斥锁 + 条件变量 + 原子布尔协调。条件变量 `map_update_` 让后端在没有更新时*挂起不空转*；原子布尔 `backend_running_` 控制循环的运行/停止。

**代码：后端类声明（include/myslam/backend.h，节选）**

```cpp
class Backend {
   public:
    typedef std::shared_ptr<Backend> Ptr;
    Backend();                                   // ctor: start thread, then suspend
    void SetCameras(Camera::Ptr left, Camera::Ptr right) { cam_left_ = left; cam_right_ = right; }
    void SetMap(std::shared_ptr<Map> map) { map_ = map; }
    void UpdateMap();                            // notify backend to optimize
    void Stop();                                 // stop the backend thread
   private:
    void BackendLoop();                          // the backend thread function
    void Optimize(Map::KeyframesType &keyframes, Map::LandmarksType &landmarks);
    std::shared_ptr<Map> map_;
    std::thread backend_thread_;
    std::mutex data_mutex_;
    std::condition_variable map_update_;         // frontend wakes backend through this
    std::atomic<bool> backend_running_;          // run/stop flag
    Camera::Ptr cam_left_ = nullptr, cam_right_ = nullptr;
};
```

**后端线程：生产者—消费者。** 构造函数启动线程并随即在条件变量上挂起；前端每插一个关键帧就 `UpdateMap()` 唤醒它；醒来后只取激活集做一次 BA。`Stop()` 则置标志为假再唤醒，*意图*是让循环条件失败、线程退出后被 `join` 回收。

**但这条“优雅退出”的路走不通——它会挂死。**`BackendLoop` 在*锁外*检查 `backend_running_`，随后才拿锁、在*无谓词*的 `wait` 上等待，两步之间有一个窗口：若后端刚读到标志为真、尚未拿锁，主线程就把整个 `Stop()` 跑完（置假 $\to$ 通知，而此刻*没有任何线程在等*，这次通知直接**丢失** $\to$ 进入 `join` 阻塞），后端接着进入 `wait` 便**永久阻塞**，`join()` 永不返回，**整个进程挂死**。根因是 `wait` *没有谓词*：谓词的作用正是“进入等待之前先复查条件”，能把这个“检查—等待”窗口关上（`Stop()` 不持锁就通知，只是把窗口开得更大）。同一段代码还有两处连带问题：其一，被唤醒后循环*不复查*停机标志就直奔 `Optimize`，于是停机请求发出后还会多跑一次完整 BA；其二，`Optimize` 是*持着* `data_mutex_` 跑的，整个 BA 时长里前端的 `UpdateMap()` 都被堵在锁上——这与本章反复强调的“快前端 / 准后端*解耦*”正好相反。正确写法是：给 `wait` 加谓词（“地图有新数据”*或*“已请求停机”）、`Stop()` *持锁*改标志、醒来后先判停再干活、并在*解锁之后*才做 BA。

**代码：后端线程:构造/触发/停止/主循环（src/backend.cpp）**

```cpp
Backend::Backend() {
    backend_running_.store(true);
    backend_thread_ = std::thread(std::bind(&Backend::BackendLoop, this));
}
void Backend::UpdateMap() {                      // producer side
    std::unique_lock<std::mutex> lock(data_mutex_);
    map_update_.notify_one();
}
void Backend::Stop() {                           // graceful shutdown
    backend_running_.store(false);
    map_update_.notify_one();
    backend_thread_.join();
}
void Backend::BackendLoop() {                    // consumer side
    while (backend_running_.load()) {
        std::unique_lock<std::mutex> lock(data_mutex_);
        map_update_.wait(lock);                  // sleep until notified
        Map::KeyframesType active_kfs       = map_->GetActiveKeyFrames();
        Map::LandmarksType active_landmarks = map_->GetActiveMapPoints();
        Optimize(active_kfs, active_landmarks); // only optimize the active window
    }
}
```

**局部 BA：本章后端的核心。** `Optimize` 对激活窗口内*所有关键帧位姿 + 它们观测到的路标*做联合重投影优化。要点：每个关键帧建一个 `VertexPose`（id = `keyframe_id_`）；每个被观测的路标*惰性*建一个 `VertexXYZ`（id 偏移 `landmark_id + max_kf_id + 1` 以免和位姿 id 撞），并 `setMarginalized(true)` 让 g2o 用 Schur 补先消路标；按 `is_on_left_image_` 选左/右目外参建边；最后做两段式自适应外点剔除并写回。

**gauge 提醒：这个局部 BA 没有锚。**窗口内的位姿与路标*全部自由*——没有任何一个顶点被 `setFixed(true)`，也没有先验边。而重投影在 $\mathbf{T}_k\to\mathbf{T}_kG^{-1}$、$\mathbf{p}_j\to G\mathbf{p}_j$（任意 $G\in\mathrm{SE}(3)$）下*完全不变*，故 $\mathbf{H}$ 恰有 $6$ 维零空间（尺度*不*自由：双目基线焊死在外参里，所以是 $6$ 不是 $7$）。**但这不会让代码崩**——g2o 这里用的是 LM，解的是 $(\mathbf{H}+\lambda\mathbf{D})\boldsymbol\delta=\mathbf{b}$，阻尼把最小特征值抬到 $\lambda$，方程照样可解、优化照常收敛，只是增量落在阻尼挑出的最小范数方向上；所以*不能*说“法方程奇异、解不出来”。真正的危害在别处：*窗口外的旧关键帧从不被重优化*，窗口内的位姿却可以沿这 $6$ 维 gauge 轨道整体漂移，于是**轨迹在窗口边界处会跳**。工业做法是固定一帧（或一组帧）作锚——本章后文与 ORB-SLAM2 对照时会看到它用 $\mathsf{K}_2$ 固定帧锚定局部 BA，本章后端则坦承没有这一手。

**代码：局部 BA:Optimize（src/backend.cpp）**

```cpp
void Backend::Optimize(Map::KeyframesType &keyframes, Map::LandmarksType &landmarks) {
    typedef g2o::BlockSolver_6_3 BlockSolverType;
    typedef g2o::LinearSolverCSparse<BlockSolverType::PoseMatrixType> LinearSolverType;
    auto solver = new g2o::OptimizationAlgorithmLevenberg(
        g2o::make_unique<BlockSolverType>(g2o::make_unique<LinearSolverType>()));
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(solver);

    std::map<unsigned long, VertexPose *> vertices;       // pose vertices by keyframe_id
    unsigned long max_kf_id = 0;
    for (auto &keyframe : keyframes) {
        auto kf = keyframe.second;
        VertexPose *vertex_pose = new VertexPose();
        vertex_pose->setId(kf->keyframe_id_);
        vertex_pose->setEstimate(kf->Pose());
        optimizer.addVertex(vertex_pose);
        if (kf->keyframe_id_ > max_kf_id) max_kf_id = kf->keyframe_id_;
        vertices.insert({kf->keyframe_id_, vertex_pose});
    }

    std::map<unsigned long, VertexXYZ *> vertices_landmarks;  // lazily created
    Mat33 K = cam_left_->K();
    SE3 left_ext = cam_left_->pose();
    SE3 right_ext = cam_right_->pose();

    int index = 1;
    double chi2_th = 5.991;                        // robust kernel / outlier threshold
    std::map<EdgeProjection *, Feature::Ptr> edges_and_features;

    for (auto &landmark : landmarks) {
        if (landmark.second->is_outlier_) continue;
        unsigned long landmark_id = landmark.second->id_;
        auto observations = landmark.second->GetObs();
        for (auto &obs : observations) {
            if (obs.lock() == nullptr) continue;            // feature destroyed
            auto feat = obs.lock();
            if (feat->is_outlier_ || feat->frame_.lock() == nullptr) continue;
            auto frame = feat->frame_.lock();
            EdgeProjection *edge = feat->is_on_left_image_
                ? new EdgeProjection(K, left_ext)
                : new EdgeProjection(K, right_ext);
            if (vertices_landmarks.find(landmark_id) == vertices_landmarks.end()) {
                VertexXYZ *v = new VertexXYZ;
                v->setEstimate(landmark.second->Pos());
                v->setId(landmark_id + max_kf_id + 1);      // offset to avoid id clash
                v->setMarginalized(true);                   // Schur-marginalize this block
                vertices_landmarks.insert({landmark_id, v});
                optimizer.addVertex(v);
            }
            if (vertices.find(frame->keyframe_id_) != vertices.end() &&
                vertices_landmarks.find(landmark_id) != vertices_landmarks.end()) {
                edge->setId(index);
                edge->setVertex(0, vertices.at(frame->keyframe_id_));      // pose
                edge->setVertex(1, vertices_landmarks.at(landmark_id));    // landmark
                edge->setMeasurement(toVec2(feat->position_.pt));
                edge->setInformation(Mat22::Identity());
                auto rk = new g2o::RobustKernelHuber();
                rk->setDelta(chi2_th);
                edge->setRobustKernel(rk);
                edges_and_features.insert({edge, feat});
                optimizer.addEdge(edge);
                index++;
            } else {
                delete edge;                                // dangling edge guard
            }
        }
    }

    optimizer.initializeOptimization();
    optimizer.optimize(10);

    // adaptive outlier threshold: relax chi2_th until inlier ratio > 0.5
    int cnt_outlier = 0, cnt_inlier = 0, iteration = 0;
    while (iteration < 5) {
        cnt_outlier = 0; cnt_inlier = 0;
        for (auto &ef : edges_and_features) {
            if (ef.first->chi2() > chi2_th) cnt_outlier++; else cnt_inlier++;
        }
        double inlier_ratio = cnt_inlier / double(cnt_inlier + cnt_outlier);
        if (inlier_ratio > 0.5) break;
        else { chi2_th *= 2; iteration++; }
    }

    for (auto &ef : edges_and_features) {          // flag outliers, detach observations
        if (ef.first->chi2() > chi2_th) {
            ef.second->is_outlier_ = true;
            ef.second->map_point_.lock()->RemoveObservation(ef.second);
        } else {
            ef.second->is_outlier_ = false;
        }
    }
    LOG(INFO) << "Outlier/Inlier in optimization: " << cnt_outlier << "/" << cnt_inlier;

    for (auto &v : vertices)            keyframes.at(v.first)->SetPose(v.second->estimate());
    for (auto &v : vertices_landmarks)  landmarks.at(v.first)->SetPos(v.second->estimate());
}
```

**数学：局部 BA 的目标函数。** 后端解的是激活窗口内的联合重投影最小二乘：

<a id="eq-sys-localba"></a>

$$
\{\mathbf{T}_k^\star,\mathbf{p}_j^\star\}=\arg\min_{\mathbf{T}_k,\mathbf{p}_j}\ \frac12\sum_{(k,j)\in\mathcal{O}}\rho\Big(\big\|\mathbf{z}_{kj}-\pi(K\,\mathbf{T}_{\mathrm{ext}}\,\mathbf{T}_k\,\mathbf{p}_j)\big\|_{\boldsymbol\Sigma_v^{-1}}^2\Big), \tag{17.5}
$$

$\mathcal{O}$ 是激活窗口内所有 (关键帧, 路标) 的观测对，$\mathbf{T}_{\mathrm{ext}}\in\{\texttt{left\_ext},\texttt{right\_ext}\}$，$\boldsymbol\Sigma_v=\mathbf{I}$，$\rho$ 为 Huber 核。同一路标在左右目各贡献一条边，于是*双目基线约束自然进入 BA*。

> [!TIP]
> **洞见**
>
> **`setMarginalized(true)` 背后是 Schur 补。** 局部 BA 每次迭代解的正规方程可按相机（位姿）块 $c$ 与路标块 $p$ 分块。因 $\mathbf{H}_{pp}$ 块对角（不同路标互不直接耦合、求逆便宜），先消路标得只含相机的约化系统
>
>
> <a id="eq-sys-schur"></a>
>
> $$
> \mathbf{H}_{cc}^{\text{red}}=\mathbf{H}_{cc}-\mathbf{H}_{cp}\mathbf{H}_{pp}^{-1}\mathbf{H}_{cp}^\top,\qquad
> \mathbf{H}_{cc}^{\text{red}}\,\mathbf{d}_c=\mathbf{b}_c-\mathbf{H}_{cp}\mathbf{H}_{pp}^{-1}\mathbf{b}_p, \tag{17.6}
> $$
>
>
> 再回代 $\mathbf{H}_{pp}\mathbf{d}_p=\mathbf{b}_p-\mathbf{H}_{cp}^\top\mathbf{d}_c$ 解出路标。这正是 [第 5 章](05_视觉里程计.md) 局部 BA 里的 Schur 消元（[式 (5.70)](05_视觉里程计.md#eq-vo-schur-a)、[式 (5.71)](05_视觉里程计.md#eq-vo-schur-b)、[式 (5.72)](05_视觉里程计.md#eq-vo-schur-c) 给了完整三式，以及“约化相机系统 $\mathbf{H}_{cc}^{\text{red}}$ 更稠密”的稀疏性分析），此处不再重推。`setMarginalized(true)` 就是告诉 g2o 把这些路标块按此先消元；g2o 要求你*手动*标记，不标会报错。

**鲁棒核与阈值 5.991 的来历。** Huber 核

<a id="eq-sys-huber"></a>

$$
\rho_{\text{Huber}}(s)=\begin{cases}\tfrac12 s^2,& |s|\le\delta,\\[0.4ex] \delta\big(|s|-\tfrac12\delta\big),& |s|>\delta,\end{cases} \tag{17.7}
$$

让残差超过 $\delta$ 后由二次增长变为一次增长，从而限制单条大残差（误匹配）对总目标的支配，且处处光滑可导。代码里的 `chi2_th` $=5.991$ 并非随手取的——单个像素重投影误差在高斯噪声 $\boldsymbol\Sigma_v$ 下，其马氏距离平方 $\mathbf{e}^\top\boldsymbol\Sigma_v^{-1}\mathbf{e}$ 服从*自由度 2*（像素误差是 2 维）的卡方分布 $\chi^2_2$。取显著性水平 $\alpha=0.05$，临界值 $\chi^2_{2,0.05}=5.991$——意思是“一个真正的内点其 $\chi^2$ 超过 5.991 的概率只有 5%”。**但务必注意：这个数是“马氏距离的*平方*”。**它可以直接当*外点门限*（g2o 的 `chi2()` 返回的正是平方量），却**不能直接当 Huber 的** $\delta$——按上式，$\delta$ 与残差*范数* $|s|$ 同量纲，而 g2o 的 `RobustKernelHuber` 内部判的是 `chi2 <= delta*delta`。故 Huber 的拐点须取 $\delta=\sqrt{5.991}\approx 2.448$（ORB-SLAM2 即如此写）。若把 $5.991$ 原样塞进 `setDelta`，拐点被推到 $\chi^2=5.991^2\approx35.9$，其尾概率只有 $1.6\times10^{-8}$——**鲁棒核对一切现实残差都不再起作用，形同虚设**，整个目标退化为纯二次损失。slambook2 原码此处即有此误。**一句话**：$5.991$ 当门限，$\sqrt{5.991}$ 当 $\delta$，二者不是同一个量。

> [!TIP]
> **洞见**
>
> **自适应外点阈值：外点过多时不宜固定阈值。** `Optimize` 末尾先 `optimize(10)`，再在一个最多 5 次的循环里统计当前阈值下的内点率：若内点率 $>0.5$ 就停，否则把 `chi2_th` *翻倍*放宽再统计。为什么要放宽？因为某次优化若初值偏差大，会让大量*本是内点*的边的 $\chi^2$ 也暂时偏高；这时若死守 5.991，会把过半观测误杀成外点、地图被掏空。翻倍放宽是一种“软”判定：先保住足够内点撑住优化，下一轮地图收敛后再收紧。

> [!CAUTION]
> **陷阱：编程陷阱：weak_ptr 不 lock 判空就用，等着段错误**
>
> `Optimize` 的*建边*循环层层判空：`obs.lock()==nullptr` 跳过（特征已析构）、`feat->is_outlier_` 跳过、`feat->frame_.lock()==nullptr` 跳过（帧已析构）。这些不是冗余——后端在另一个线程跑，地图随时可能因删旧帧（[第 17.6.1 节](#sec-sys-slidewindow)）清理掉某些对象。仓库后来还给“加边”包了一层“pose 顶点和 landmark 顶点都在图中才加边、否则 `delete edge`”的健壮性补丁，防止悬挂边。
>
> **但判空只判到了“建边”这一半——同一个 `Optimize` 的末尾就漏了一处。**标记外点的那个循环写的是 `ef.second->map_point_.lock()->RemoveObservation(ef.second);`，`lock()` 完*直接解引用*，没有判空。对照本章“激活窗口怎么滑”一节删旧关键帧的代码：同样是调 `RemoveObservation`，那里就老实写成 `auto mp = feat->map_point_.lock(); if (mp) mp->RemoveObservation(feat);`。而按上一段自己给出的理由，删旧帧恰恰跑在*另一个线程*上，且 `RemoveObservation` 的职责之一就是把被删特征的 `map_point_` *重置*；它只要赶在这一行之前发生，`lock()` 就返回 `nullptr`，紧接着的解引用就是段错误。也别指望“调用方按值拷了一份激活路标、`shared_ptr` 已把对象钉活”来兜底：钉活只保证*对象没被析构*，拦不住 `weak_ptr` 自身被清空——这是两码事。
>
> **正确**：*任何 `weak_ptr` 必须 `lock()` 后判空再用*，否则就是访问悬空对象；这一行照删旧关键帧那里的写法补上判空即可。**这条陷阱最值得记的地方是**：*本节把规矩立成了“任何”，却在同一个函数里破了自己的例*——读教学代码要带批判眼光，*读它对自己代码的表扬时，尤其要带*。

<a id="sec-sys-slidewindow"></a>
### 激活窗口怎么滑：删最近还是删最远
**传送带满了，该让谁下车？** [第 17.3.4 节](#sec-sys-map) 说过激活集满 7 个就要移出一个，但*移哪一个*是有讲究的。`RemoveOldKeyframe` 按李代数距离衡量各激活帧离当前帧多远，然后用一条启发式决定删谁。

**代码：滑窗:InsertKeyFrame / RemoveOldKeyframe / CleanMap（src/map.cpp）**

```cpp
// 约定:公开接口进门即持 data_mutex_; 带 _NoLock 后缀的私有函数假定调用者已持锁
void Map::InsertKeyFrame(Frame::Ptr frame) {
    std::unique_lock<std::mutex> lck(data_mutex_);
    current_frame_ = frame;
    keyframes_[frame->keyframe_id_] = frame;
    active_keyframes_[frame->keyframe_id_] = frame;
    if (active_keyframes_.size() > num_active_keyframes_) RemoveOldKeyframe_NoLock();
}
void Map::InsertMapPoint(MapPoint::Ptr map_point) {
    std::unique_lock<std::mutex> lck(data_mutex_);
    landmarks_[map_point->id_] = map_point;
    active_landmarks_[map_point->id_] = map_point;
}
void Map::RemoveOldKeyframe_NoLock() {              // 由 InsertKeyFrame 在持锁下调用
    if (current_frame_ == nullptr) return;
    double max_dis = 0, min_dis = 9999, max_kf_id = 0, min_kf_id = 0;
    auto Twc = current_frame_->Pose().inverse();
    for (auto &kf : active_keyframes_) {            // find nearest & farthest to current
        if (kf.second == current_frame_) continue;
        auto dis = (kf.second->Pose() * Twc).log().norm();  // se(3) distance
        if (dis > max_dis) { max_dis = dis; max_kf_id = kf.first; }
        if (dis < min_dis) { min_dis = dis; min_kf_id = kf.first; }
    }
    const double min_dis_th = 0.2;                  // nearest threshold
    Frame::Ptr frame_to_remove = (min_dis < min_dis_th)
        ? keyframes_.at(min_kf_id)   // a very close (redundant) frame -> remove it
        : keyframes_.at(max_kf_id);  // otherwise remove the farthest
    active_keyframes_.erase(frame_to_remove->keyframe_id_);
    for (auto feat : frame_to_remove->features_left_) {
        auto mp = feat->map_point_.lock();  if (mp) mp->RemoveObservation(feat);
    }
    for (auto feat : frame_to_remove->features_right_) {
        if (feat == nullptr) continue;
        auto mp = feat->map_point_.lock();  if (mp) mp->RemoveObservation(feat);
    }
    CleanMap_NoLock();
}
void Map::CleanMap_NoLock() {                       // 同上:调用者已持锁
    int cnt = 0;
    for (auto iter = active_landmarks_.begin(); iter != active_landmarks_.end();) {
        if (iter->second->observed_times_ == 0) { iter = active_landmarks_.erase(iter); cnt++; }
        else ++iter;
    }
    LOG(INFO) << "Removed " << cnt << " active landmarks";
}
```

> [!CAUTION]
> **陷阱：读侧加锁、写侧不加锁，等于没加锁**
>
> 上面几个函数第一行的 `unique_lock` 不是装饰。[第 17.3.4 节](#sec-sys-map) 的四个 getter（`GetAllMapPoints` 等）都按值返回并在拷贝时持 `data_mutex_`，那一半做对了；但只要*写入*这些容器时不持同一把锁，读侧的锁就形同虚设——前端主线程正在往 `landmarks_` 里插元素、后端线程同时在遍历拷贝它，是标准的数据竞争：`std::unordered_map` 插入可能触发 rehash、把迭代器全部失效，读侧拷到一半就会读到已释放的内存。这类竞争不会稳定复现，通常表现为长时间运行后偶发崩溃或地图点凭空消失，而且换台机器、开个优化选项就换一副面孔。
>
> **一把锁保护一组数据，读写两侧都必须持有它**，这是最低要求。此外还有两处容易出事：一是*锁的粒度*——`InsertKeyFrame` 内部会调用 `RemoveOldKeyframe`、后者又调 `CleanMap`，若这两个函数各自再去锁一次同一把非递归互斥量，程序会当场死锁；所以上面把它们改成带 `_NoLock` 后缀的私有函数，并把“调用者已持锁”这条前提写进函数名，让调用关系一眼可查。二是*锁的范围*——持锁期间不要做耗时的事（三角化、优化、日志刷盘），否则前后端会互相阻塞、实时性丢失；这也是 getter 选择“持锁拷贝、出锁再用”而不是返回引用的原因。

启发式的逻辑是：先找出激活帧中离当前帧*最近*和*最远*的两个（距离用相对位姿的 $\mathfrak{se}(3)$ 模长 $\|\ln(\mathbf{T}_{kf,w}\mathbf{T}_{wc})^\vee\|$ 衡量）。若最近距离 $<0.2$，说明有一帧和当前帧几乎重合（相机近乎静止/慢动），就*优先删这个冗余的最近帧*，避免窗口缩成一团而退化；否则删最远的，让窗口聚焦在当前位置附近。删帧时把它左右目特征对应地图点的观测都断开，再 `CleanMap` 删掉观测归零的孤儿点。

> [!CAUTION]
> **陷阱：思维陷阱：把“激活窗口”当成严格的滑窗边缘化**
>
> 这里有一个常被忽视的近似。*严格*的滑动窗口（VIO 章 [第 7.4.2 节](07_视觉惯性里程计VIO.md#sec-vio-marg) 给了完整推导）在删一个旧状态时会把它携带的信息**边缘化**成剩余变量之间的先验——一个稠密的 $\boldsymbol\Lambda$ 信息块，从而“记住”被删帧的约束。而本章的 `RemoveOldKeyframe` 是*直接丢弃*——把帧移出激活集、断开观测，被删帧的约束信息连同先验一起*扔掉*了。这换来了实现简单，代价是精度不如严格滑窗。

**为什么严格边缘化更麻烦：fill-in。** 顺着上一个陷阱再深一层（严格滑窗边缘化的 $\boldsymbol\Lambda$ 块机理见 [第 7.4.2 节](07_视觉惯性里程计VIO.md#sec-vio-marg)）。边缘化*路标*时，Schur 消元（[式 (17.6)](#eq-sys-schur)）产生的 fill-in 落在位姿块上（BA 不要求位姿块对角，稀疏求解照样进行）；但边缘化一个*关键帧*会破坏*路标块*的对角结构——设旧帧看到路标 $y_1\sim y_4$，消去它会把这些路标两两耦合起来，右下角不再块对角，稀疏 BA 就做不下去了。早期 EKF 后端正因维持稠密信息矩阵而无法处理大滑窗。严格滑窗的补救是：边缘化旧关键帧时*连同它观测的路标一起*边缘化（把信息转成剩余关键帧之间的共视约束），以保持稀疏；OKVIS 等系统还会判断这些路标是否在最新帧仍可见，不可见就边缘化、可见就干脆丢弃该旧帧对它的观测。本章不做这些，是有意为之的简化。

> [!TIP]
> **洞见**
>
> **边缘化的概率直观。** 把一个变量边缘化，就是把它*积分掉*：$p(\text{其余})=\int p(\text{其余},x)\,\mathrm{d}x$，得到其余变量的**边缘分布**。这与“固定它的当前估计、求条件分布”*不是*一回事，两者给出的信息矩阵不同：条件化把该变量当作已知，等于假装它没有不确定度；边缘化则把它的不确定度*摊*到其余变量上，信息矩阵要减去一个 Schur 补项 $\boldsymbol\Lambda_{rm}\boldsymbol\Lambda_{mm}^{-1}\boldsymbol\Lambda_{mr}$，因而总是*不大于*条件化的结果。用一个二维高斯就能看清：取信息矩阵 $\begin{bsmallmatrix}2&1\\1&2\end{bsmallmatrix}$，消去第二维后条件化给出的信息是 $2$，边缘化给出的是 $2-1\cdot\tfrac12\cdot1=\tfrac32$，差的正是那个 Schur 补项。把两者混同的后果很实在：按条件化去实现，滑窗会系统性地高估自己的置信度，协方差越滑越小、轨迹却越漂越远。高斯情形下边缘化恰好由 Schur 消元实现，这也正是 [式 (17.6)](#eq-sys-schur) 在做的事。
>
> 被边缘化的关键帧会给它看到的路标留下“这些点该在哪”的先验；再边缘化这些路标，又给观测它们的其它关键帧留下先验。整个窗口的联合分布
>
>
> <a id="eq-sys-marg"></a>
>
> $$
> p(x_1,\dots,x_N,\text{landmarks})=p(x_1\mid\cdots)\,p(\text{其余}\mid\cdots) \tag{17.8}
> $$
>
>
> 就被拆成“被边缘化部分”乘“其余部分”，丢掉前者、保留后者携带的先验。**变量一旦被边缘化，工程中就不该再改它**——这正是滑窗法适合 VO（只关心局部、可遗忘历史）、不适合大规模一致建图的原因。当年 g2o/Ceres 尚未直接支持滑窗边缘化操作，所以这类系统多用本章这种“激活窗口 + 直接丢弃”的工程近似。

> [!WARNING]
> **练习：练习**
>
> 1.  把 `num_active_keyframes_` 从 7 改成 3 和 15，观察轨迹精度与单次后端耗时的变化，解释这个权衡。
>
> 2.  `RemoveOldKeyframe` 的 `min_dis_th=0.2` 是相对位姿的 $\mathfrak{se}(3)$ 模长阈值。相机静止不动时，这条“优先删最近帧”的分支起了什么保护作用？
>
> 3.  推导：若一个旧关键帧观测了 5 个路标，严格边缘化它会在路标块产生多少个非零耦合块（fill-in）？
>
> 4.  阅读 [式 (17.6)](#eq-sys-schur)，说明为什么“局部 BA 的约化相机系统几乎稠密、全局 BA 的却稀疏”。（提示：共视关系的密度。）

<a id="sec-sys-interp-ba"></a>
### 进阶：欠约束局部 BA 与位姿插值降维
**窗口“约束不够”时，局部 BA 会直接解不出来。** [第 17.6 节](#sec-sys-backend) 默认激活窗口里的观测足以唯一确定窗口内所有位姿与路标。但有几种常见情形会打破这一前提：相机近乎静止（视差不足）、**卷帘快门**（rolling-shutter，一帧内不同像素行的曝光时刻不同，等于一帧对应一小段连续运动）、**边扫边动**的激光/雷达（scanning-while-moving）。此时“两帧之间”其实藏着*一整段*中间位姿而观测又太少，法方程 $\mathbf{A}\,\delta\mathbf{x}=\mathbf{b}$ 的 $\mathbf{A}$ 会**奇异不可逆**，[式 (17.6)](#eq-sys-schur) 的 Schur 求解当场失效。本节借 Barfoot [Barfoot, 2024] §10.1.5 的一个小例子讲清这个困境与一种简洁的解法：**用运动假设把多余的位姿“插值”掉**——既降自由度、又恰好*保住箭头稀疏*。它也是连续时间估计（[《状态估计》第 28.5 节](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam)）落到 BA 上的最小入口。

**一个解不出来的玩具 BA。** 看 [图 17.4](#fig-sys-interp-ba)：三个*不共线*路标 $\mathbf{p}_1,\mathbf{p}_2,\mathbf{p}_3$，两个*自由*位姿 $\mathbf{T}_1,\mathbf{T}_2$，再把 $\mathbf{T}_0$ 固定以锚定问题。测量是*三维*的（立体相机或距离-方位-俯仰传感器各给一个 3D 观测）：$\mathbf{p}_1$ 被 $\mathbf{T}_0,\mathbf{T}_1$ 看到、$\mathbf{p}_2$ 被 $\mathbf{T}_1,\mathbf{T}_2$ 看到、$\mathbf{p}_3$ 被 $\mathbf{T}_0,\mathbf{T}_2$ 看到——共 $6$ 个 3D 观测（图中 $6$ 个黑点因子）。

<a id="fig-sys-interp-ba"></a>

![图 17.4](assets/fig_sys_interp_ba.svg)

*图 17.4：欠约束 BA 的因子图（仿 Barfoot 图 10.3）。两个自由位姿 $\mathbf{T}_1,\mathbf{T}_2$、三个不共线路标 $\mathbf{p}_1,\mathbf{p}_2,\mathbf{p}_3$，$\mathbf{T}_0$ 固定。$6$ 个黑点是因子（3D 观测）：$\mathbf{p}_1$ 被 $\mathbf{T}_0,\mathbf{T}_1$ 看到、$\mathbf{p}_2$ 被 $\mathbf{T}_1,\mathbf{T}_2$、$\mathbf{p}_3$ 被 $\mathbf{T}_0,\mathbf{T}_2$。$6\times3=18$ 个标量约束不足以定 $21$ 个自由未知量，故法方程奇异。*

待估状态及其扰动堆叠为（沿用 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的扰动求导，$\boldsymbol\epsilon_k\in\mathbb{R}^6$ 是位姿 $\mathbf{T}_k$ 的扰动、$\boldsymbol\zeta_j\in\mathbb{R}^3$ 是路标 $\mathbf{p}_j$ 的扰动）

<a id="eq-sys-interp-state"></a>

$$
\mathbf{x}=\{\mathbf{T}_1,\mathbf{T}_2,\mathbf{p}_1,\mathbf{p}_2,\mathbf{p}_3\},\qquad
\delta\mathbf{x}=[\,\boldsymbol\epsilon_1;\ \boldsymbol\epsilon_2;\ \boldsymbol\zeta_1;\ \boldsymbol\zeta_2;\ \boldsymbol\zeta_3\,]. \tag{17.9}
$$

每次迭代解 $\mathbf{A}\,\delta\mathbf{x}^\star=\mathbf{b}$。按 $[\boldsymbol\epsilon_1,\boldsymbol\epsilon_2\mid\boldsymbol\zeta_1,\boldsymbol\zeta_2,\boldsymbol\zeta_3]$ 分块，$\mathbf{A}$ 是一个**箭头矩阵**（左上是位姿块、右下是*块对角*的路标块、跨块项来自“某位姿看到某路标”的观测）：

<a id="eq-sys-interp-A"></a>

$$
\mathbf{A}=
\begin{bmatrix}
\mathbf{A}_{11} & & \mathbf{A}_{13} & \mathbf{A}_{14} & \\
 & \mathbf{A}_{22} & & \mathbf{A}_{24} & \mathbf{A}_{25}\\
\mathbf{A}_{13}^\top & & \mathbf{A}_{33} & & \\
\mathbf{A}_{14}^\top & \mathbf{A}_{24}^\top & & \mathbf{A}_{44} & \\
 & \mathbf{A}_{25}^\top & & & \mathbf{A}_{55}
\end{bmatrix}. \tag{17.10}
$$

**为什么它必然奇异：数一数自由度。** 测量给出 $6\times3=18$ 个标量约束，而自由未知量有 $2\times6+3\times3=21$ 个。由于 $\mathbf{A}=\mathbf{J}^\top\boldsymbol\Sigma^{-1}\mathbf{J}$，其秩 $\le\mathrm{rank}\,\mathbf{J}\le 18<21$，$\mathbf{A}$（$21\times21$）**必然奇异**——至少 $3$ 个自由度无法被这 $6$ 个观测约束。直观说：三个路标太少，撑不住两个自由位姿。这正是卷帘快门、边扫边动里反复出现的欠约束。

**两条出路：惩罚项 vs. 约束。** 没有更多路标可用，唯一办法是对轨迹*额外假设*些什么。Barfoot 指出两条路：

1.  **惩罚项（MAP）**：给轨迹加一个先验密度，往代价函数里加入一个鼓励“合理轨迹”的惩罚项。这等价于引入*运动先验*，正是 SLAM 与连续时间估计（[《状态估计》第 28.5 节](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam) 的 WNOA/GP 先验）的做法。

2.  **约束（ML）**：仍走最大似然，但把轨迹*约束*成某种形式。这里假设车体在位姿 $0$ 与 $2$ 之间*匀速*（常六维速度），于是 $\mathbf{T}_1$ 可由 $\mathbf{T}_2$ 插值得到，自由位姿从 $2$ 个降到 $1$ 个，问题唯一可解。

下面走第二条（约束/插值）路。

**位姿插值：把 $\mathbf{T}_1$ 表示成 $\mathbf{T}_2$ 的幂。** 记三个位姿的时刻为 $t_0,t_1,t_2$，定义插值比并写出匀速插值（以固定的 $\mathbf{T}_0$ 为基准）

<a id="eq-sys-interp-alpha"></a>

$$
\alpha=\frac{t_1-t_0}{t_2-t_0}\in(0,1),\qquad
\mathbf{T}_1=\mathbf{T}^{\alpha}=\exp\!\big(\alpha\ln\mathbf{T}\big),\quad \mathbf{T}\equiv\mathbf{T}_2, \tag{17.11}
$$

其中 $\mathbf{T}^\alpha$ 是 $\mathrm{SE}(3)$ 上的匀速位姿插值（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的矩阵指数/对数）。对插值位姿做扰动会引出一个**插值雅可比** $\boldsymbol{\mathcal{A}}(\alpha,\boldsymbol\xi_{\mathrm{op}})$（$\boldsymbol\xi_{\mathrm{op}}=\ln(\mathbf{T}_{\mathrm{op}})^\vee$）：$\mathbf{T}_1$ 的扰动满足 $\boldsymbol\epsilon_1=\boldsymbol{\mathcal{A}}(\alpha,\boldsymbol\xi_{\mathrm{op}})\,\boldsymbol\epsilon$，而 $\boldsymbol\epsilon_2=\boldsymbol\epsilon$（因 $\mathbf{T}=\mathbf{T}_2$）。

> [!NOTE]
> **注**
>
> Barfoot 原文用左扰动 $\mathbf{T}=\exp(\boldsymbol\epsilon^\wedge)\mathbf{T}_{\mathrm{op}}$ 导出 $\boldsymbol{\mathcal{A}}$；本书右扰动下 $\boldsymbol{\mathcal{A}}$ 的具体表达式不同，但下面“插值矩阵折进法方程”的*降维机理与稀疏保持*对两种约定完全一致——因为它本质只是把旧扰动通过一个线性映射 $\delta\mathbf{x}=\boldsymbol{\mathcal{I}}\,\delta\mathbf{x}'$ 换成新扰动的链式法则，与扰动方向无关。

**插值矩阵：把旧扰动写成新扰动的线性映射。** 新的待估状态去掉了 $\mathbf{T}_1$：$\mathbf{x}'=\{\mathbf{T},\mathbf{p}_1,\mathbf{p}_2,\mathbf{p}_3\}$，扰动 $\delta\mathbf{x}'=[\,\boldsymbol\epsilon;\ \boldsymbol\zeta_1;\ \boldsymbol\zeta_2;\ \boldsymbol\zeta_3\,]\in\mathbb{R}^{15}$。旧扰动 $\delta\mathbf{x}\in\mathbb{R}^{21}$ 与之的关系由**插值矩阵** $\boldsymbol{\mathcal{I}}$ 给出：

<a id="eq-sys-interp-Imat"></a>

$$
\underbrace{\begin{bmatrix}\boldsymbol\epsilon_1\\ \boldsymbol\epsilon_2\\ \boldsymbol\zeta_1\\ \boldsymbol\zeta_2\\ \boldsymbol\zeta_3\end{bmatrix}}_{\delta\mathbf{x}}
=\underbrace{\begin{bmatrix}
\boldsymbol{\mathcal{A}}(\alpha,\boldsymbol\xi_{\mathrm{op}}) & & & \\
\mathbf{I}_6 & & & \\
 & \mathbf{I}_3 & & \\
 & & \mathbf{I}_3 & \\
 & & & \mathbf{I}_3
\end{bmatrix}}_{\boldsymbol{\mathcal{I}}\ (21\times15)}
\underbrace{\begin{bmatrix}\boldsymbol\epsilon\\ \boldsymbol\zeta_1\\ \boldsymbol\zeta_2\\ \boldsymbol\zeta_3\end{bmatrix}}_{\delta\mathbf{x}'}. \tag{17.12}
$$

注意 $\boldsymbol{\mathcal{I}}$ 的*下面三行是单位阵*（路标扰动原样保留），只有上面两行（两个位姿）共同从单一的 $\boldsymbol\epsilon$ 映射而来——这个结构是下面稀疏得以保持的关键。

**折进法方程：$\mathbf{A}'=\boldsymbol{\mathcal{I}}^\top\mathbf{A}\,\boldsymbol{\mathcal{I}}$。** 把 [式 (17.12)](#eq-sys-interp-Imat) 的 $\delta\mathbf{x}=\boldsymbol{\mathcal{I}}\,\delta\mathbf{x}'$ 代入二次型 $J\approx J_{\mathrm{op}}-\mathbf{b}^\top\delta\mathbf{x}+\tfrac12\delta\mathbf{x}^\top\mathbf{A}\,\delta\mathbf{x}$，立得降维后的法方程

<a id="eq-sys-interp-reduced"></a>

$$
\mathbf{A}'\,\delta\mathbf{x}'^\star=\mathbf{b}',\qquad
\mathbf{A}'=\boldsymbol{\mathcal{I}}^\top\mathbf{A}\,\boldsymbol{\mathcal{I}},\quad
\mathbf{b}'=\boldsymbol{\mathcal{I}}^\top\mathbf{b}. \tag{17.13}
$$

解出 $\delta\mathbf{x}'^\star$ 后照 [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 的右扰动更新 $\mathbf{T}_{\mathrm{op}}\leftarrow\mathbf{T}_{\mathrm{op}}\,\mathrm{Exp}(\boldsymbol\epsilon^\star)$、$\mathbf{p}_{\mathrm{op},j}\leftarrow\mathbf{p}_{\mathrm{op},j}+\boldsymbol\zeta_j^\star$，迭代至收敛。

**关键：稀疏没被破坏，$\mathbf{A}'$ 仍是箭头矩阵。** 会不会 $\boldsymbol{\mathcal{I}}^\top\mathbf{A}\,\boldsymbol{\mathcal{I}}$ 把路标块搅成稠密、毁掉 Schur？不会。逐块算 [式 (17.13)](#eq-sys-interp-reduced)：因 $\boldsymbol{\mathcal{I}}$ 在路标行是单位阵，*路标-路标块原样不动*，仍是块对角 $\mathrm{diag}(\mathbf{A}_{33},\mathbf{A}_{44},\mathbf{A}_{55})$；只有两个位姿列被 $\boldsymbol{\mathcal{A}}$ 合并成一个位姿列：

<a id="eq-sys-interp-Aprime"></a>

$$
\mathbf{A}'=
\begin{bmatrix}
\boldsymbol{\mathcal{A}}^\top\mathbf{A}_{11}\boldsymbol{\mathcal{A}}+\mathbf{A}_{22}
 & \boldsymbol{\mathcal{A}}^\top\mathbf{A}_{13} & \boldsymbol{\mathcal{A}}^\top\mathbf{A}_{14}+\mathbf{A}_{24} & \mathbf{A}_{25}\\
\ast & \mathbf{A}_{33} & & \\
\ast & & \mathbf{A}_{44} & \\
\ast & & & \mathbf{A}_{55}
\end{bmatrix}. \tag{17.14}
$$

右下仍块对角 $\Rightarrow$ $\mathbf{A}'$ 仍是**箭头矩阵**，[式 (17.6)](#eq-sys-schur) 的 Schur 边缘化照样能用——“插值降维”与“稀疏 BA”可以兼得。

**回到玩具数值：插值后唯一可解。** 插值把自由未知量从 $21$ 降到 $1\times6+3\times3=15$，而约束仍是 $18$ 个。$21>18$ 时未知量多于约束，$\mathbf{A}$ 的秩至多 $18<21$，必定欠定——这个方向的推理是可靠的。反方向则*不*成立：$15<18$ 只是说*有可能*满秩，不保证一定满秩。约束若彼此重复（比如三个视角看同一批共线的点、或者某几行本就是别的行的线性组合），$18$ 行也可能只贡献两三个独立方程，$\mathbf{A}'$ 照样降秩、解照样不唯一。所以判据是**秩**而不是**个数**：要断言 $\delta\mathbf{x}'^\star$ 唯一，得核 $\operatorname{rank}\mathbf{A}'=15$（等价地 $\mathbf{A}'^\top\mathbf{A}'$ 正定），而不是数一数 $15<18$。本例中这批约束确实独立，故 $\mathbf{A}'$ 满秩 $15$、$\delta\mathbf{x}'^\star$ 唯一确定——**原本必定欠约束（$21>18$）的 BA，经一次匀速插值就有了唯一可解的可能，并经核秩确认确实唯一**。这就是“位姿插值降维”的要点。Barfoot 进一步指出：更复杂的 BA 也能照此办理——决定哪些位姿留在状态里、哪些用插值表示，再相应堆出插值矩阵 $\boldsymbol{\mathcal{I}}$ 即可。

> [!TIP]
> **洞见**
>
> **约束式插值与惩罚式先验，是解决同一问题的两条路。** 本节“匀速约束 + 插值”把中间位姿*硬绑*在两端之间（一个等式约束）；[《状态估计》第 28.5 节](../状态估计/21_高斯过程回归、线性SDE与STEAM三线合一.md#sec-est-steam) 的连续时间 SLAM 则给轨迹一个 GP/WNOA *先验惩罚*，软性鼓励平滑。前者把自由度直接*消掉*（降维、$\mathbf{A}'$ 变小），后者把自由度*留着*但加惩罚块（$\mathbf{A}$ 变大但更满秩）。卷帘快门去畸变、激光运动补偿、IMU 预积分之间的稠密插值，本质都在这两条路之间权衡：要省自由度就约束，要更灵活就惩罚。

> [!WARNING]
> **练习：练习**
>
> 1.  在 [图 17.4](#fig-sys-interp-ba) 里若再加一个被 $\mathbf{T}_1,\mathbf{T}_2$ 共同观测的路标 $\mathbf{p}_4$，自由度账目变成多少？$\mathbf{A}$ 还奇异吗？据此说明“插值”与“多加观测”是解欠约束的两种互补手段。
>
> 2.  验证 [式 (17.14)](#eq-sys-interp-Aprime)：手算 $\boldsymbol{\mathcal{I}}^\top\mathbf{A}\,\boldsymbol{\mathcal{I}}$ 的路标-路标块，确认它等于原 $\mathrm{diag}(\mathbf{A}_{33},\mathbf{A}_{44},\mathbf{A}_{55})$，即插值不产生路标间 fill-in。
>
> 3.  若改用三个位姿 $\mathbf{T}_1,\mathbf{T}_2,\mathbf{T}_3$ 且只保留 $\mathbf{T}_3$、其余两个都插值，写出此时 $\boldsymbol{\mathcal{I}}$ 的分块形状（提示：两个位姿行各放一个插值雅可比）。

<a id="sec-sys-thread"></a>
## 多线程并发与周边模块
**把前后端真正“接通”。** 前面前端在主线程跑、后端在自己的线程跑，二者通过共享地图交互。本节把这套并发模型集中讲清，再补齐相机、数据集等周边脚手架——它们不含核心算法，但少了就跑不起来。

**并发模型：三件同步原语，各司其职。** 本系统的并发用到 C++ 标准库的三件套：互斥锁 `std::mutex` 保护共享数据（Frame 的 `pose_`、MapPoint 的 `pos_`、Map 的容器三处）；条件变量 `std::condition_variable` 实现“前端通知、后端等待”的生产者—消费者；原子布尔 `std::atomic<bool>` 作后端运行标志。线程生命周期是“构造即启动并挂起、`Stop()` 优雅退出 `join`”。[表 17.3](#tab-sys-concurrency) 汇总了这些原语的落点。

<a id="tab-sys-concurrency"></a>

*表 17.3：并发原语与落点*

| 原语 | 落点 | 作用 |
|:---|:---|:---|
| `std::mutex` | `Frame::pose_mutex_`、`MapPoint::data_mutex_`、`Map::data_mutex_` | 保护并发读写 |
| `std::condition_variable` | `Backend::map_update_` | 前端 `UpdateMap` 唤醒后端 |
| `std::atomic<bool>` | `Backend::backend_running_` | 控制后端循环运行/停止 |
| `std::thread` | `Backend::backend_thread_`、Viewer 线程 | 后端优化、可视化各自独立 |
| `std::weak_ptr` | Feature$\to$Frame/MapPoint、MapPoint 的观测 | 断循环引用、判活 |

> [!CAUTION]
> **陷阱：编程陷阱：条件变量的“虚假唤醒”与丢失唤醒**
>
> 本实现 `map_update_.wait(lock)` 是*无谓词*等待。严格地说，条件变量可能*虚假唤醒*（spurious wakeup），生产规范里应配一个谓词 `wait(lock, [&]{return updated || !running;})` 来防。
>
> 对*优化循环*本身，无谓词等待的代价确实不大：多醒几次顶多多做一次 BA，没醒到顶多下次再优化。**但这条“无伤大雅”的辩护，在*退出路径*上不成立**——`Stop()` 把 `backend_running_` 置 `false` 后只 `notify_one()` 一次；若这一次唤醒落在后端*尚未进入* `wait` 的窗口里，它就被*丢掉*了，后端随即挂在 `wait` 上*再也等不到第二次通知*，而主线程正卡在 `join()` 上——**整个程序永久阻塞**。这恰恰就是上面说的“漏一次唤醒就死锁”的场景，而它*就在本系统里*。
>
> **正确**：等待必须带谓词（谓词里同时查 `updated` 与 `!running`），退出时用 `notify_all()`。**这条陷阱最值得记的地方是**：*本节把警告写对了，却没把它用到自己身上*——读教学代码要带批判眼光，*读它给出的“无伤大雅”的辩护时，同样要带*。

**相机类：双目外参的处理是关键。** `Camera` 管内参 $K$、外参 `pose_`（“从双目参考系到该单目”的变换 $\mathbf{T}_{\mathrm{ext}}$）、基线，并提供针孔投影/反投影族。左目的 `pose_` 通常是单位阵（参考系即左目），右目的含一段沿基线的平移。

**代码：相机类与坐标变换（include/myslam/camera.h + camera.cpp）**

```cpp
class Camera {
   public:
    typedef std::shared_ptr<Camera> Ptr;
    double fx_=0, fy_=0, cx_=0, cy_=0, baseline_=0;   // intrinsics
    SE3 pose_;        // extrinsic: stereo-reference -> this single camera (T_ext)
    SE3 pose_inv_;    // inverse of pose_
    Camera(double fx,double fy,double cx,double cy,double baseline,const SE3&pose)
        : fx_(fx),fy_(fy),cx_(cx),cy_(cy),baseline_(baseline),pose_(pose) { pose_inv_=pose_.inverse(); }
    SE3 pose() const { return pose_; }
    Mat33 K() const { Mat33 k; k << fx_,0,cx_, 0,fy_,cy_, 0,0,1; return k; }
    // world->camera: first frame pose Tcw, then this camera's extrinsic
    Vec3 world2camera(const Vec3 &p_w, const SE3 &T_c_w) { return pose_ * T_c_w * p_w; }
    Vec3 camera2world(const Vec3 &p_c, const SE3 &T_c_w) { return T_c_w.inverse()*pose_inv_*p_c; }
    Vec2 camera2pixel(const Vec3 &p_c) {
        return Vec2(fx_*p_c(0,0)/p_c(2,0)+cx_, fy_*p_c(1,0)/p_c(2,0)+cy_);
    }
    Vec3 pixel2camera(const Vec2 &p_p, double depth=1) {
        return Vec3((p_p(0,0)-cx_)*depth/fx_, (p_p(1,0)-cy_)*depth/fy_, depth);
    }
    Vec2 world2pixel(const Vec3 &p_w, const SE3 &T_c_w) { return camera2pixel(world2camera(p_w,T_c_w)); }
};
```

关键在 `world2camera = pose_ * T_c_w * p_w`：先用帧位姿 $\mathbf{T}_{cw}$ 把世界点变到“双目参考系”，再用 `pose_`（$\mathbf{T}_{\mathrm{ext}}$）变到具体单目系。这就是为什么后端 `EdgeProjection` 要传 `left_ext`/`right_ext`——同一个位姿顶点经不同外参分别投到左右图，双目两个视角约束同一 3D 点。

**数据集类：KITTI 标定与外参恢复。** KITTI 的 `calib.txt` 每行是 $3\times4$ 投影矩阵 $P=K[\,\mathbf{I}\,|\,\mathbf{t}'\,]$（已立体校正，$\mathbf{t}'=K\mathbf{t}$）。代码读 12 个数填 $K$ 与 $\mathbf{t}'$，再用 `t = K.inverse()*t` 还原真实外参平移，基线取 `t.norm()`。还有一个易错点：图像 `resize` 0.5 提速时，内参必须*同步*乘 0.5。

**代码：KITTI 数据集读取（src/dataset.cpp，节选）**

```cpp
bool Dataset::Init() {
    ifstream fin(dataset_path_ + "/calib.txt");
    for (int i = 0; i < 4; ++i) {                  // KITTI has 4 cameras
        char camera_name[3];
        for (int k = 0; k < 3; ++k) fin >> camera_name[k];
        double projection_data[12];
        for (int k = 0; k < 12; ++k) fin >> projection_data[k];
        Mat33 K;
        K << projection_data[0], projection_data[1], projection_data[2],
             projection_data[4], projection_data[5], projection_data[6],
             projection_data[8], projection_data[9], projection_data[10];
        Vec3 t;
        t << projection_data[3], projection_data[7], projection_data[11];
        t = K.inverse() * t;                       // recover real extrinsic translation
        K = K * 0.5;                               // images are resized by 0.5
        Camera::Ptr new_camera(new Camera(K(0,0),K(1,1),K(0,2),K(1,2),
                                          t.norm(), SE3(SO3(), t)));
        cameras_.push_back(new_camera);
    }
    current_image_index_ = 0;
    return true;
}
Frame::Ptr Dataset::NextFrame() {
    boost::format fmt("
    cv::Mat image_left  = cv::imread((fmt 
                                     cv::IMREAD_GRAYSCALE);
    cv::Mat image_right = cv::imread((fmt 
                                     cv::IMREAD_GRAYSCALE);
    if (image_left.data == nullptr || image_right.data == nullptr) return nullptr;
    cv::Mat l, r;
    cv::resize(image_left,  l, cv::Size(), 0.5, 0.5, cv::INTER_NEAREST);
    cv::resize(image_right, r, cv::Size(), 0.5, 0.5, cv::INTER_NEAREST);
    auto new_frame = Frame::CreateFrame();
    new_frame->left_img_ = l; new_frame->right_img_ = r;
    current_image_index_++;
    return new_frame;
}
```

**配置类与可视化类：工程脚手架，只给接口。** `Config` 用*单例模式*（全局唯一配置对象）封装 `cv::FileStorage`，`Config::Get<T>("key")` 从 `default.yaml` 读参数（如 `num_features`、`dataset_dir`）。`Viewer` 在独立线程用 Pangolin 画当前帧位姿、激活关键帧轨迹、激活地图点云；`AddCurrentFrame`/`UpdateMap` 由前端调用，`Close()` 在退出时调用。这两个模块不含核心算法，理解其职责即可。

> [!WARNING]
> **练习：练习**
>
> 1.  给 `map_update_.wait` 加上谓词，使后端不受虚假唤醒影响、且 `Stop` 时能立刻退出。
>
> 2.  若忘了在 `Dataset::Init` 里把 $K$ 乘 0.5，但图像照样 resize 0.5，重投影会偏多少？（用 $f_x$ 估算。）
>
> 3.  把 `Config` 改成 RGB-D 输入：哪些读取逻辑要改？哪些前端函数要换（提示：`FindFeaturesInRight` 与三角化）？

<a id="sec-sys-experiment"></a>
## 实验：在 KITTI 上跑起来
**运行步骤。** 下载 KITTI odometry 数据集（`http://www.cvlibs.net/datasets/kitti/eval_odometry.php`，约 22 GB），解压得到若干视频段，以第 0 段为例。编译后在 `config/default.yaml` 填上数据路径，如 `dataset_dir: .../dataset/sequences/00`，终端运行 `bin/run_kitti_stereo` 即可看到定位输出。运行期间程序会显示*激活的关键帧和地图*，它们随镜头运动**不断增长和消失**——这正是激活窗口滑动的直观可视化。

**性能观察。**

- 处理*非关键帧*时，单帧耗时约 16 ms（约 60+ FPS 的前端实时性）。

- 处理*关键帧*时，因新增了提特征、右图匹配、三角化、触发后端等步骤，耗时*适当增多*。

- **内存增长问题**：地图目前会存储*所有*关键帧和地图点（全量 `keyframes_`/`landmarks_`），跑久了内存会线性增长。若不需要全部地图，可只保留激活的部分。

> [!CAUTION]
> **陷阱：思维陷阱：把 16 ms 当成“系统总耗时”**
>
> 16 ms 只是*前端处理一个非关键帧*的耗时，量自 `VisualOdometry::Step` 里对 `AddFrame` 的计时。后端 BA 在*另一个线程*异步进行，不计入这 16 ms；关键帧因要触发后端等也更慢。所以“前端实时”不等于“整个系统的每个动作都在 16 ms 内完成”——这正是分线程的意义：把慢的后端从前端的关键路径上摘出去。

## 与 ORB-SLAM2 架构对照

<a id="sec-sys-orbslam"></a> <a id="sec-sys-loop"></a>

**望向工业级，看精简 VO 缺了什么。** 我们的精简 VO 是 ORB-SLAM2 的“骨架简化版”——前端追踪 + 局部 BA 后端 + 滑窗地图三要素齐备，但砍掉了回环、重定位、共视图/本质图、冗余剔除。本节把这些缺失的工业级要素逐条补上，让你既会“能跑的最小系统”，又知道“完整系统该长什么样”。其中最关键的缺失项就是*回环*。

**三（+一）线程架构。** ORB-SLAM2 [Mur-Artal, 2017] 由三个并行线程加一个可选线程组成：

1.  **Tracking（跟踪，帧率 10–50 Hz）**：把双目/RGB-D 输入抽象成统一关键点；与上一帧/局部地图做 ORB 描述子匹配；用 motion-only BA 定位（*不更新地图点*）；决定是否生成关键帧。其 motion-only BA 目标与本章 pose-only BA（[式 (17.2)](#eq-sys-poseonly)）同形：

    <a id="eq-sys-orb-motiononly"></a>

    $$
    \mathbf{T}_w^{i\star}=\arg\min_{\mathbf{T}_w^i}\sum_{j\in\mathsf{P}}\rho\Big(\big\|\mathbf{z}_{ij}-\pi(\mathbf{R}_w^i\mathbf{x}_j^w+\mathbf{t}_w^i)\big\|_{\boldsymbol\Sigma_{ij}}\Big). \tag{17.15}
    $$

2.  **Local Mapping（局部建图，关键帧率 0.5–5 Hz）**：维护并优化局部地图，做 local BA；插新关键帧、剔冗余关键帧、剔/建地图点。

3.  **Loop Closing（回环，每个关键帧尝试一次）**：用 DBoW2 词袋检测回环候选；算 Sim(3)（单目）/SE(3)（双目-RGBD）相对变换；回环融合 + 本质图位姿图优化纠正累积漂移。

4.  **Full BA（可选第四线程）**：回环后对全部关键帧与地图点做全局 BA，可被新回环中断。

我们的精简 VO 只对应其中的 Tracking（前端）+ Local Mapping（后端局部 BA），没有 Loop Closing、Full BA、重定位。

<a id="fig-sys-orb-arch"></a>

![图 17.5](assets/fig_sys_orb_arch.svg)

*图 17.5：ORB-SLAM2 三（+一）线程架构。Tracking 定位并产出关键帧，Local Mapping 维护局部地图并做 local BA，Loop Closing 检测并纠正回环，Full BA 在回环后全局精修；共视图/本质图/生成树是支撑这些线程的地图结构。*

**双目/RGB-D 关键点：三坐标统一表示。** ORB-SLAM2 把双目关键点表示成三坐标 $\mathbf{x}_s=(u_L,v_L,u_R)$：左图坐标 $(u_L,v_L)$ 加右图横坐标 $u_R$（已行对齐，右图只差横坐标）。RGB-D 则把深度 $d$ 合成一个*虚拟右坐标*

<a id="eq-sys-rgbd-ur"></a>

$$
u_R=u_L-\frac{f_x\,b}{d}, \tag{17.16}
$$

于是 RGB-D 与双目在后端用*同一套*三坐标关键点处理——这是统一两种传感器的关键设计。它还区分**近点**（深度 $<40b$，可单帧立体三角化、深度可靠）与**远点**（深度 $\ge40b$，视差太小、需多视角三角化后才升级），近点提供完整双目约束，远点先只当方向约束。

**地图结构：共视图 / 生成树 / 本质图。**

- **共视图（Covisibility Graph）** [Mur-Artal, 2015]：节点是关键帧，两帧共同观测 $\ge\theta$ 个地图点就连边（权重 = 共视点数）。local BA 的局部窗口就由它选取（例 $\theta=15$）。

- **生成树（Spanning Tree）**：共视图的连通生成树，每帧只连一条到“共视最强父帧”的边，保证全图连通、边数最少。

- **本质图（Essential Graph）**：更稀疏 = 生成树 + 强共视边（$\theta=100$）+ 回环边，用于回环时的位姿图优化。

对照之下，本章的“窗口”是*纯时序最近 7 帧 + 删最近/最远启发式*，没有共视图这种按“谁和谁真正看到同一批点”动态组织的结构。

**关键帧选取与剔除：宽进严出。** ORB-SLAM2 插关键帧需*同时*满足四条件（与本章“内点 $<80$”单条件形成对比）：距上次全局重定位 $>20$ 帧；局部建图空闲或距上次插帧 $>20$ 帧；当前帧跟踪到的地图点 $\ge50$；当前帧与参考关键帧的共视点比例 $<90\%$（含足够新信息）。双目/RGB-D 还有“近点不足且能新建足够近点”的额外条件。这是“宽进”——尽量快插以提升鲁棒性；再由局部建图线程做**关键帧剔除**（“严出”）：若某关键帧 $\ge90\%$ 的地图点能被其它至少 3 个关键帧在相同或更精细尺度观测到，就删掉它。我们的系统只按时序删最旧/最近，不按信息冗余删。

**局部 BA：K1 优化 / K2 固定。** ORB-SLAM2 的 local BA 区分两组关键帧：$\mathsf{K}_1$（当前帧及其共视邻居，*被优化*）与 $\mathsf{K}_2$（也观测到 $\mathsf{P}_1$ 中某些点、但*位姿固定*的帧，提供“锚”防漂移），目标为

<a id="eq-sys-orb-localba"></a>

$$
\big\{\mathbf{T}_w^{k\star},\mathbf{x}_j^{w\star}\mid k\in\mathsf{K}_1, j\in\mathsf{P}_1\big\}
=\arg\min\frac12\!\!\sum_{\substack{i\in\mathsf{K}_1\cup\mathsf{K}_2\\ j\in\mathsf{P}_1}}\!\!
\rho\Big(\big\|\mathbf{z}_{ij}-\pi(\mathbf{R}_w^i\mathbf{x}_j^w+\mathbf{t}_w^i)\big\|_{\boldsymbol\Sigma_{ij}}\Big). \tag{17.17}
$$

**这是与本章精简 VO 后端的核心差异**：本章后端激活窗口内的 7 帧*全部被优化、无固定帧*，窗口边缘缺少锚定，更易整体漂移；ORB-SLAM2 有 $\mathsf{K}_2$ 固定帧锚定、且按共视而非纯时序选窗口。

**回环线程：完整系统的最后一环。** ORB-SLAM2 的回环分四步：（1）*候选检测*——DBoW2 词袋在数据库检索相似且不在当前共视图内的关键帧，要求连续 3 个共视帧一致（时间一致性）；（2）*算 Sim(3)/SE(3)*——ORB 匹配 + RANSAC 求相似变换（单目，含尺度以纠正尺度漂移）或刚体变换（双目-RGBD）；（3）*回环融合*——用算出的变换对齐当前侧位姿与地图点、融合重复点、在共视图插回环边；（4）*本质图位姿图优化*——在本质图上做 PGO，把回环误差沿全图分摊。其位姿图优化的数学（本书右扰动版可参 [第 6 章](06_回环检测.md)）以相对位姿观测为边，误差

<a id="eq-sys-pgo"></a>

$$
\mathbf{e}_{ij}=\ln\!\big(\mathbf{T}_{ij}^{-1}\mathbf{T}_i^{-1}\mathbf{T}_j\big)^\vee,\qquad
\min\ \frac12\sum_{(i,j)\in\mathcal{E}}\mathbf{e}_{ij}^\top\boldsymbol\Sigma_{ij}^{-1}\mathbf{e}_{ij}, \tag{17.18}
$$

完整推导（伴随、雅可比、右雅可比逆近似）见回环检测章 [第 6 章](06_回环检测.md)。把这一线程加到我们的系统上，就是从“会漂的 VO”走向“全局一致的 SLAM”的最后一步。

<a id="sec-sys-pgo-init"></a>
### 位姿图怎么初始化、为何能线性时间：生成树与链式稀疏
**[式 (17.18)](#eq-sys-pgo) 是非凸的，初值从哪来？** 位姿图优化（PGO，[式 (17.18)](#eq-sys-pgo)）是*非凸*最小二乘，强烈依赖初值（同 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 对非线性优化的告诫）。回环检测章关心“边从哪来”（哪些帧该连相对位姿约束），这里补齐另一半工程：拿到一张位姿图后，**怎么给各顶点一个好初值**，以及它**为什么常能在线性时间内解出**。这两件事 ORB-SLAM2 的本质图（[第 17.9 节](#sec-sys-orbslam) 上文的生成树）用得正多，但其数学骨架值得单列 [Barfoot, 2024]。

**生成树初始化（spanning-tree initialization）。** 位姿图有绝对*规范自由度*（gauge）：整体平移/旋转不改变任何*相对*位姿测量，故须固定一个参考顶点（记 $0$ 号，令 $\mathbf{T}_0=\mathbf{I}$）。固定它之后，初值的标准做法是：

1.  从位姿图的边里抽取一棵**生成树**（spanning tree，连通所有顶点、无环的最少边集）；

2.  从根 $0$ 出发，沿树枝*复合*相对位姿测量得每个顶点初值——若 $j$ 的父节点是 $i$、边测量为 $\bar{\mathbf{T}}_{ij}$，则

    <a id="eq-sys-pgo-spantree"></a>

    $$
    \mathbf{T}_j^{(0)}=\mathbf{T}_i^{(0)}\,\bar{\mathbf{T}}_{ij}
        \qquad(\text{沿树自根向叶递推})\text{。} \tag{17.19}
    $$

乘法次序由本章自己的边误差定义决定，写反了初值就是错的。[式 (17.18)](#eq-sys-pgo) 取 $\mathbf{e}_{ij}=\ln(\bar{\mathbf{T}}_{ij}^{-1}\mathbf{T}_i^{-1}\mathbf{T}_j)^\vee$，残差为零意味着 $\bar{\mathbf{T}}_{ij}=\mathbf{T}_i^{-1}\mathbf{T}_j$，两边左乘 $\mathbf{T}_i$ 即得 $\mathbf{T}_j=\mathbf{T}_i\bar{\mathbf{T}}_{ij}$——**父位姿在左**。写成 $\bar{\mathbf{T}}_{ij}\mathbf{T}_i$ 相当于把相对变换当成在*世界系*下作用，而它其实定义在 $i$ 的*体坐标系*下；$\mathrm{SE}(3)$ 不可交换，两种次序只在 $\mathbf{T}_i=\mathbf{I}$（根节点）时碰巧一致，往下走一层就分道扬镳，树越深偏得越远。核对办法很省事：把某条边的测量取成真值代进去，看递推出的 $\mathbf{T}_j^{(0)}$ 是否精确等于真值——次序对时误差是机器精度，次序反时是有限的大数。

**关键原则：浅树优于深树**。叶顶点的初值是沿树路径*复合若干条带噪测量*得到的，复合次数 $=$ 它在树中的*深度*；不确定度随深度累积（每复合一条边，协方差按伴随传播叠加一次，[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。所以应选*尽量浅*的生成树（如广度优先树，或按测量信息量加权的最小生成树），让大多数顶点离根近、初值漂移小。这正是 [第 6 章](06_回环检测.md) 里“里程计链越长、累积漂移越大”那个*问题*的*解侧*对应：里程计本身就是一棵*退化成单链*的生成树（深度 $=$ 帧序号），所以漂得最狠；回环边一旦闭合，就能改用更浅的树重切初值。

> [!TIP]
> **洞见**
>
> 生成树初始化和后续的 PGO 是“先粗后精”的两步：生成树用*一部分*边（树枝）快速给一个无环、可复合的初值，剩下的边（*弦*，chord，含全部回环边）此刻还没被满足——它们正是把误差“摊开”的约束。PGO 再用*全部*边迭代，把弦边的闭合误差沿全图分摊。没有生成树初值，PGO 很可能从一个糟糕的起点陷入局部极小（[式 (17.18)](#eq-sys-pgo) 非凸）；有了它，第一次迭代就已接近真解。

**链式稀疏：为什么 PGO 在“链/树”上是线性时间。** PGO 的高斯–牛顿正规方程 $\mathbf{A}\,\delta\mathbf{x}=\mathbf{b}$（$\mathbf{A}=\mathbf{H}^\top\mathbf{W}^{-1}\mathbf{H}$）的稀疏结构*完全由图拓扑决定*：相对位姿残差 $\mathbf{e}_{ij}$（[式 (17.18)](#eq-sys-pgo)）只耦合顶点 $i,j$，故 $\mathbf{A}$ 在 $(i,j)$ 处才有非零块。把顶点按边数分两类：**枢纽点**（junction，$\ge3$ 条边，多在回环交汇处）与**链点**（chain，仅 $1$–$2$ 条边，构成枢纽之间的“走廊段”）。链又分两种：

- **约束链**（constrained chain）：两端都接枢纽，链上测量会影响全图；

- **悬臂链**（cantilevered chain）：仅一端接枢纽（另一端悬空），链上测量*不影响*图其余部分。

对一条 $n$ 个顶点的约束链，把链内顶点连续编号，$\mathbf{A}$ 是**块三对角**的：

<a id="eq-sys-pgo-tridiag"></a>

$$
\mathbf{A}=\begin{bmatrix}
  \mathbf{A}_{11} & \mathbf{A}_{12} & & \\
  \mathbf{A}_{12}^\top & \mathbf{A}_{22} & \mathbf{A}_{23} & \\
  & \mathbf{A}_{23}^\top & \mathbf{A}_{33} & \ddots\\
  & & \ddots & \ddots
  \end{bmatrix},\quad
  \begin{aligned}
  \mathbf{A}_{kk}&=\boldsymbol{\Lambda}_{(k-1)k}'+\boldsymbol{\mathcal{T}}_{(k+1)k}^\top\boldsymbol{\Lambda}_{(k+1)k}'\boldsymbol{\mathcal{T}}_{(k+1)k},\\
  \mathbf{A}_{k(k+1)}&=-\boldsymbol{\mathcal{T}}_{(k+1)k}^\top\boldsymbol{\Lambda}_{(k+1)k}',
  \end{aligned} \tag{17.20}
$$

其中 $\boldsymbol{\Lambda}_{k\ell}'=\boldsymbol{\mathcal{J}}_r^{-\top}(\mathbf{e}_{k\ell})\boldsymbol{\Sigma}_{k\ell}^{-1}\boldsymbol{\mathcal{J}}_r^{-1}(\mathbf{e}_{k\ell})$ 是把边测量信息经右雅可比之逆搬到切空间后的信息块（$\boldsymbol{\Lambda}'$ 的下标只标明边连接的两个顶点，误差一律按 [式 (17.18)](#eq-sys-pgo) 取编号小的顶点在前，即 $\mathbf{e}_{k(k+1)}$），$\boldsymbol{\mathcal{T}}_{k\ell}=\mathrm{Ad}(\mathbf{T}_k^{-1}\mathbf{T}_\ell)$ 为伴随传播（[《数学基础》第 7 章](../数学基础/07_李群与李代数.md)）。这些块按本节的约定（体到世界的位姿、右扰动 $\mathbf{T}_k\mathrm{Exp}(\boldsymbol{\epsilon}_k)$、误差 [式 (17.18)](#eq-sys-pgo)）推出：对边 $(k,k{+}1)$ 有 $\mathbf{e}\approx\mathbf{e}_0+\boldsymbol{\mathcal{J}}_r^{-1}(\mathbf{e}_0)\big(\boldsymbol{\epsilon}_{k+1}-\boldsymbol{\mathcal{T}}_{(k+1)k}\boldsymbol{\epsilon}_k\big)$。Barfoot 用世界到体的位姿、左扰动与 $\ln(\bar{\mathbf{T}}_{k\ell}\mathbf{T}_\ell\mathbf{T}_k^{-1})$ 型误差，同一结构里的伴随写作 $\mathrm{Ad}(\mathbf{T}_k)\mathrm{Ad}(\mathbf{T}_\ell)^{-1}$、雅可比写作 $\boldsymbol{\mathcal{J}}(-\mathbf{e})$，照抄到本节约定下会算错耦合块。块三对角的 Cholesky $\mathbf{A}=\mathbf{U}\mathbf{U}^\top$ 只有*主对角块 $\mathbf{U}_{kk}$ 与上对角块 $\mathbf{U}_{k(k+1)}$ 非零*，用一遍后向消元（解各 $\mathbf{U}$ 块）+ 前向/后向回代解 $\delta\mathbf{x}$，代价随链长**线性** $O(n)$（每个 $6\times6$ 块常数代价），而非朴素稠密求解的 $O(n^3)$。

**先压缩、再回填的求解流程。**于是大位姿图的高效解法是：

1.  把每条约束链*压缩*成一条等效相对测量（连接它两端枢纽），悬臂链直接搁置；

2.  在*仅枢纽点*的缩小位姿图上跑 PGO（图小得多）；

3.  枢纽解出后固定两端，对每条约束链解 [式 (17.20)](#eq-sys-pgo-tridiag) 的块三对角系统*回填*链内顶点（线性时间）；悬臂链则从其唯一枢纽端*前向复合*（[式 (17.19)](#eq-sys-pgo-spantree)，无须迭代）。

> [!NOTE]
> **注**
>
> **与通用稀疏求解器的关系.**现代 PGO 库（g2o/GTSAM/Ceres）用通用稀疏 Cholesky（带变量重排序，如 AMD/COLAMD）会*自动*吃掉这种链/树稀疏，无须手工分类链与枢纽——Barfoot [Barfoot, 2024] 本人也这么说。本节给出[式 (17.20)](#eq-sys-pgo-tridiag) 这个*显式*的链式分解，价值在*解释*：它让“位姿图为什么能近线性时间”不再是黑箱，并与 [第 4.7.3 节](04_点云处理.md#sec-pc-track-ekf) 的批量块三对角、[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的 BA 箭头稀疏共享同一条主线——*稀疏来自拓扑（谁和谁有边），求解成本由稀疏决定*。

> [!WARNING]
> **练习：练习**
>
> 1.  给一个 $6$ 顶点（$0$–$5$）的单链位姿图（边 $\bar{\mathbf{T}}_{01},\dots,\bar{\mathbf{T}}_{45}$），固定 $0$ 与 $5$，写出 [式 (17.20)](#eq-sys-pgo-tridiag) 的 $4\times4$ 块三对角 $\mathbf{A}$，并说明块 Cholesky 为何每个 $\mathbf{U}$ 块只需常数次 $6\times6$ 运算。
>
> 2.  同一张图分别用“深生成树”（沿 $0\!\to\!1\!\to\!\cdots\!\to\!5$ 单链）与“浅生成树”（从中间顶点向两侧）给初值，定性比较两端顶点初值的累积不确定度。
>
> 3.  解释为什么悬臂链可以“不迭代、直接前向复合”给解，而约束链必须解块三对角系统。（提示：悬臂链的链内测量不进入其余顶点的法方程。）

<a id="sec-sys-graph"></a>
### 图结构精读：共视图、本质图与生成树
**把“谁和谁看到同一批点”做成一张可计算的图。** [第 17.9 节](#sec-sys-orbslam) 上文那段“地图结构”只给了三种图的*定义*；本节回答更要紧的*工程问题*：这三种图的边**怎么算、怎么随地图更新动态维护、各自送入哪个优化**。它们是 ORB-SLAM2 区别于本章“纯时序 7 帧窗口”的核心——把地图从一串时间序列升级成一张**按共视关系组织的图**，于是“局部窗口怎么选、回环误差怎么摊、删一帧后谁来接管它的连接”都有了统一的依据。三种图层层加码：共视图最稠密、本质图取其骨干、生成树最稀疏（[图 17.6](#fig-sys-graph-three)）。

<a id="fig-sys-graph-three"></a>

![图 17.6](assets/fig_sys_graph_three.svg)

*图 17.6：ORB-SLAM2 的三层地图图结构（同一组 $6$ 个关键帧、不同边子集）。共视图（a）按“共视地图点数 $\ge\theta$”稠密连边；本质图（b）= 生成树枝 + 强共视边（$\theta=100$）+ 回环边，去掉弱边以加速位姿图优化；生成树（c）每个关键帧只保留一条指向“共视最强父帧”的有向边，连通且边数最少。三者边数依次递减：稠密供局部 BA 选窗，稀疏供回环 PGO，最稀疏供初值复合（[第 17.9.1 节](#sec-sys-pgo-init)）。绘制依据程小六《视觉惯性 SLAM》图 9-8/9-9/9-10。*

**共视图：边权怎么算、怎么维护。** 共视图 [Mur-Artal, 2015] 的节点是关键帧，两帧的边权 $w_{ij}=\#\{$被 $i,j$ 同时观测到的地图点$\}$；只有 $w_{ij}\ge\theta$ 才连边（局部建图取 $\theta=15$）。关键不在定义而在*增量维护*：每插入一个关键帧或新建/融合一批地图点，都要为受影响的关键帧重算共视计数——遍历本帧每个地图点的观测列表 `observations_`（[第 17.3.3 节](#sec-sys-mappoint) 里那个 `std::list`），给每个共同观测者的计数加一，再把 $\ge\theta$ 的连成边、并*按权降序*缓存一份邻居表（供“取共视最强的前 $N$ 帧”这种高频查询 $O(1)$ 命中）。

**代码：共视图增量维护（示意伪码，对应 UpdateConnections）**

```text
for mp in this_keyframe.map_points:          # walk my landmarks
    for (kf, _) in mp.observations:          # who else sees mp
        counter[kf] += 1                     # accumulate covisibility
for kf, w in counter:
    if w >= theta: add_edge(this_kf, kf, w)  # connect if strong enough
sort_neighbors_by_weight_desc()              # cache for top-N queries
```

> [!TIP]
> **洞见**
>
> **为什么本章的“7 帧窗口”是共视图的退化特例。** 把共视图的边权阈值想成一个旋钮：本章后端（[第 17.6 节](#sec-sys-backend)）相当于*不看共视、只看时间*，把“最近 7 个关键帧”无条件两两当作一组优化——等价于一张“按时序全连接的小完全图”。共视图则按*真实几何关联*动态连边：转弯、回头、原地旋转时，时序相邻的两帧未必共视，而几十帧前的老帧反而可能重新看到同一片区域。于是共视图能把“真正约束彼此的帧”聚到一起优化，这正是 ORB-SLAM2 局部 BA 比本章纯时序窗口更抗漂移的根因（呼应 [式 (17.17)](#eq-sys-orb-localba) 的 $\mathsf{K}_1/\mathsf{K}_2$ 取法）。

**本质图：为“位姿图优化提速”而生的稀疏骨架。** 共视图太稠密——回环后若在*全部*共视边上跑位姿图优化（PGO），边数随地图规模爆炸、迭代奇慢。本质图（Essential Graph）的设计目标，就是*在保精度的前提下砍掉大量弱边*：它保留**全部顶点（关键帧）**，但只留三类边——*生成树枝*、*回环边*（及闭环后地图点变动新增的连接）、*强共视边*（共视点 $\ge 100$）。砍掉弱边后图变稀疏，PGO 的法方程 $\mathbf{A}\,\delta\mathbf{x}=\mathbf{b}$ 跟着稀疏（[第 17.9.1 节](#sec-sys-pgo-init) 已说明“稀疏来自拓扑”），求解从近 $O(n^3)$ 降到近线性。代价是丢掉弱约束——但弱共视边本就只贡献微弱信息，舍之精度损失可忽略。这与 [第 6 章](06_回环检测.md) 的位姿图后端是同一件事：回环误差*沿本质图*分摊，而非沿稠密共视图。

**生成树：连通性的“最小骨架”，兼作删帧时的接管结构。** 生成树（Spanning Tree）是共视图的一棵连通生成树：每个新关键帧只连*一条*边到它的“共视最强父帧”，于是全图连通而边数最少（$n$ 帧仅 $n-1$ 条边）。它有两个不可替代的用途：其一，给 PGO 提供**深度浅的初值复合路径**（[式 (17.19)](#eq-sys-pgo-spantree)，浅树优于深树已在 [第 17.9.1 节](#sec-sys-pgo-init) 论证）；其二，*关键帧被剔除时*（下一节），它的孩子会沿生成树**改认新父帧**（re-parent），使删帧不破坏全图连通。这就是为什么 ORB-SLAM2 删一个冗余关键帧不会“撕裂地图”，而本章按时序删帧时*根本没有这层结构去接管连接*——好在本章删的总是窗口端点、且不维护图，故不需要。

> [!CAUTION]
> **陷阱：概念误区：以为三种图是三份独立数据**
>
> 三种图*共享同一批关键帧顶点*，区别只在“保留哪些边”：本质图 $\subset$ 共视图（取强边 + 树枝 + 回环边），生成树 $\subset$ 本质图（每帧仅一条父边）。实现上也不存三份邻接表，而是在关键帧对象上挂*一份*带权共视邻居表，按需用阈值（$15$ / $100$）或“父指针”过滤出对应的图。把它们当三份拷贝去同步，既浪费内存又会埋下不一致的 bug。

<a id="sec-sys-mappoint-derived"></a>
### 地图点的三个派生量：代表描述子、观测尺度区间与平均观测方向
**地图点不只是一个坐标，还带三件“随身档案”。** 本章的 `MapPoint`（[第 17.3.3 节](#sec-sys-mappoint)）只存了 3D 坐标 `pos_` 与观测列表。ORB-SLAM2 的地图点则在每次观测更新时（源码的 `UpdateNormalAndDepth` / `ComputeDistinctiveDescriptors`）额外维护**三个派生量**，它们正是 [第 17.9.4 节](#sec-sys-culling) 的剔除判据里“可见性 / 被找到率”得以计算、以及 [第 17.9.5 节](#sec-sys-tracking-orb) 前端*投影引导匹配*得以聚焦的前提（程小六《视觉惯性 SLAM》§9.1）。三者都从“同一个点被哪些关键帧、在什么尺度、从什么方向看到”这批观测里*统计*而来。

**其一，代表描述子：观测描述子的“中位代表”。** 一个地图点被 $m$ 个关键帧观测，每次给出一枚 $256$ 位 ORB 描述子；但投影匹配时只能用*一枚*描述子去比对。ORB-SLAM2 取与其余描述子**汉明距离中位数最小**的那一枚作代表：

<a id="eq-sys-mp-descriptor"></a>

$$
\mathbf{d}^\star=\arg\min_{\mathbf{d}_i}\ \operatorname*{median}_{\,j\ne i}\ d_H(\mathbf{d}_i,\mathbf{d}_j),\qquad i,j\in\{1,\dots,m\}, \tag{17.21}
$$

其中 $d_H$ 是两描述子的汉明距离。*为什么取中位数而非均值或随便某一帧*：中位数对少数离群观测（误匹配、遮挡边缘）鲁棒——代表描述子应落在“描述子云”的中心，离群者拉不动它。这枚 $\mathbf{d}^\star$ 此后*独自*代表该点参与一切匹配，省去“逐帧描述子都比一遍”的开销。

**其二，观测尺度区间与金字塔尺度预测。** ORB 在图像金字塔多层上提特征，*同一个点近看落在精细层、远看落在粗糙层*。地图点以其**参考关键帧**（首次创建它的帧）的观测距离 $d_{\mathrm{ref}}$ 与该观测所在金字塔层级 $l_{\mathrm{ref}}$，定出一段*可观测距离区间*（层间尺度因子 $s\approx1.2$、共 $L$ 层，默认 $L{=}8$）：

<a id="eq-sys-mp-scale-range"></a>

$$
d_{\max}=d_{\mathrm{ref}}\,s^{\,l_{\mathrm{ref}}},\qquad
d_{\min}=\frac{d_{\max}}{s^{\,L-1}} . \tag{17.22}
$$

投影到新帧时，由当前观测距离 $d=\lVert\mathbf{p}_w-\mathbf{O}\rVert$（$\mathbf{O}$ 为光心）*预测*该到哪一层去找它：令 $d_{\max}/d=s^{\,l}$ 两边取对数，

<a id="eq-sys-mp-scale"></a>

$$
l=\Big\lceil\,\log_s\frac{d_{\max}}{d}\,\Big\rceil=\Big\lceil\,\frac{\ln(d_{\max}/d)}{\ln s}\,\Big\rceil , \tag{17.23}
$$

再截断到 $[0,L-1]$。*动机*：只在预测层（及相邻层）做描述子搜索，既省时又保证**尺度一致**——拿粗糙层特征去比精细层描述子注定匹配不上。

**其三，平均观测方向：可见性的“朝向档案”。** 地图点被多个关键帧从不同角度看到，每帧给一条*观测射线*（光心 $\mathbf{O}_i$ 指向点 $\mathbf{p}_w$）。取各射线单位向量的均值作**平均观测方向**：

<a id="eq-sys-mp-normal"></a>

$$
\bar{\mathbf{n}}=\frac{1}{m}\sum_{i=1}^{m}\frac{\mathbf{p}_w-\mathbf{O}_i}{\lVert\mathbf{p}_w-\mathbf{O}_i\rVert}. \tag{17.24}
$$

*动机*：投影一个点到新帧时，若新观测射线与 $\bar{\mathbf{n}}$ 的夹角过大（ORB-SLAM2 取 $>60^\circ$，即余弦 $<0.5$），说明此刻是从*侧后方*掠看，描述子多半已失配、该点判“不可见”。这正是 [第 17.9.4 节](#sec-sys-culling) 那个“被找到率”的分母——*预测可见帧数*——能算得有意义的依据：只有尺度落在 $[d_{\min},d_{\max}]$、且视角与 $\bar{\mathbf{n}}$ 相符的帧，才计入“本该看见”。

> [!TIP]
> **洞见**
>
> **为什么本章精简 VO 能省掉这三件档案。** 本章前端用 LK 光流*直接*在像素上追踪（[第 17.4.2 节](#sec-sys-trackflow)），不靠描述子投影匹配，故无须代表描述子；窗口恒为 $7$ 帧、不做“先预测可见再投影搜索”，故无须尺度区间与平均观测方向。一旦换成 ORB-SLAM2 那种“描述子 + 投影引导匹配 + 长期地图复用”，这三件档案就从“可省”变“必备”：它们把一个裸坐标升级成一个*可被高效且正确地重新找到*的地图点。

<a id="sec-sys-culling"></a>
### 关键帧与地图点的剔除准则：宽进严出的“严出”一侧
**补上本章“启发式删点”缺的判据。** [第 17.9 节](#sec-sys-orbslam) 上文用一句“宽进严出”概括了 ORB-SLAM2 的关键帧策略，[第 17.6.1 节](#sec-sys-slidewindow) 则坦承本章只会“按时序删最旧 / 最近”。本节给出“严出”一侧的**量化判据**——它回答“一帧 / 一个点*冗余到什么程度*才该删”，正是本章 [第 17.4.5 节](#sec-sys-keyframe)（关键帧专属工作）与 [第 17.3.4 节](#sec-sys-map)（零观测删点）所缺的那把尺子。剔除是为了*把地图规模控制住而又不丢信息*：删掉的必须是“别人已经替它把活干了”的冗余对象。

**关键帧剔除：90%-冗余判据。** 局部建图线程对每个新进来的关键帧做冗余检查：**若该关键帧观测到的地图点中，有 $\ge 90\%$ 能被其它至少 $3$ 个关键帧在*相同或更精细的尺度*上观测到，就判它冗余、删除**。三层含义缺一不可——“$\ge 3$ 个其它帧”保证删后这些点仍被充分约束（不至于变成零观测点）；“相同或更精细尺度”保证替代观测的*分辨率不更差*（金字塔层级 $\le$ 本帧，避免用远处粗糙观测顶替近处精细观测）；“$\ge 90\%$”是冗余比例阈值。删除时沿生成树给孩子*改认新父帧*（[第 17.9.2 节](#sec-sys-graph)），并从共视图、本质图摘除其边。

**代码：关键帧冗余判据（示意伪码，对应 KeyFrameCulling）**

```text
redundant = 0
for mp in kf.map_points:                      # mp seen by this keyframe
    n = count_obs_at_finer_or_equal_scale(mp, exclude=kf)
    if n >= 3: redundant += 1                  # 3 others cover it well enough
if redundant >= 0.90 * kf.num_map_points:      # 90
    kf.set_bad(); reparent_children_in_tree()  # delete + re-link spanning tree
```

**地图点剔除：创建后“试用期”三关。** 新三角化出的地图点未必可靠（可能是误匹配的产物），ORB-SLAM2 让它先过一段**试用期**，满足下列任一条即删（程小六《视觉惯性 SLAM》§12.2）：

1.  **被找到率过低**：实际匹配上它的帧数与*预测可见它的帧数*之比 $<0.25$——即“本该看见却没匹配上”，多半是虚假点；

2.  **观测帧数不达标**：自创建起已过 $\ge 2$ 个关键帧，但观测到它的相机数仍 $<$ 阈值（双目 / RGB-D 为 $3$、单目为 $2$）——立不住脚；

3.  **毕业**：若创建后熬过 $3$ 个关键帧仍未被剔除，则移出待检列表、此后*永久保留*（视为可靠点）。

这里的“可见 / 可观测帧数”依赖 [第 17.9.3 节](#sec-sys-mappoint-derived) 那三个派生量：投影时只有*距离落在 $[d_{\min},d_{\max}]$（尺度匹配）、且视角与平均观测方向 $\bar{\mathbf{n}}$ 相符*才算“可见”——这让“被找到率”这个比值有意义，而非把所有掠过视野的帧都算成“本该看见”。

> [!TIP]
> **洞见**
>
> **为什么剔除比“留着不管”更好。** 直觉上多留点 / 多留帧似乎更稳，实则相反。多余的关键帧让局部 BA 的 $\mathsf{K}_1$ 集变大、每次优化更慢却不增信息（它看到的点别人也看到）；虚假地图点则像*往最小二乘里掺错边*——一条系统性误匹配能把整段轨迹带偏（呼应 [第 17.4.3 节](#sec-sys-poseonly) 的外点剔除）。所以工业系统宁可“宽进”多插关键帧保鲁棒，再用本节的严判据“严出”，把规模和质量*同时*守住。本章因为只跑短程 VO、窗口恒为 $7$，才能省掉这套机制；一旦要长时间运行，剔除准则就是*必需而非可选*。

<a id="sec-sys-tracking-orb"></a>
### 三段式跟踪与重定位（含 EPnP）
**把“跟得上”和“跟得准”分成两段、三级。** [式 (17.15)](#eq-sys-orb-motiononly) 处只说 ORB-SLAM2 前端有“恒速 / 参考帧 / 重定位三级”。本节展开这**三级的触发条件与回退链**，以及丢失后*重定位*赖以恢复位姿的 **EPnP**——后者是本章 [第 17.4.1 节](#sec-sys-track)（恒速模型 + pose-only BA）所没有、却是“从失败中找回”不可或缺的一块。ORB-SLAM2 的跟踪分*两段*：第一段先用三级之一求一个粗位姿（保证“跟得上”），第二段再*跟踪局部地图*把更多地图点投影进来做一次优化（保证“跟得准”）。

**第一段：三级回退链。** 三级按“初值由强到弱”排序，前一级失败就退到后一级（[图 17.7](#fig-sys-track-fallback)）：

1.  **恒速模型跟踪**（首选）：与本章 [第 17.4.1 节](#sec-sys-track) 同思路——用上一帧的运动外推本帧位姿初值（[第 5 章](05_视觉里程计.md) 的运动先验），把上一帧地图点按此初值投影、在小窗口内做描述子匹配，再 pose-only BA。运动连续时最快。

2.  **参考关键帧跟踪**（恒速失败时）：当运动模型失效（如刚启动、急停、抖动），改与*参考关键帧*用**词袋（BoW）**加速匹配——同一词袋节点下的描述子才两两比对，避免暴力匹配，再 pose-only BA。

3.  **重定位跟踪**（前两级都失败时）：彻底跟丢，进入*全局重定位*——在所有关键帧里用词袋检索候选，对每个候选用 **EPnP + RANSAC** 求位姿、内点足够即成功（详见下文）。

注意这是*前端内部*的回退，与 [第 17.9 节](#sec-sys-orbslam) 那个“GOOD/BAD/LOST”系统级状态机不同层次：三级回退说的是“这一帧用哪种方式定位”，状态机说的是“整个跟踪健康到什么程度”。

<a id="fig-sys-track-fallback"></a>

![图 17.7](assets/fig_sys_track_fallback.svg)

*图 17.7：ORB-SLAM2 第一段跟踪的三级回退链：恒速模型（最快、需运动连续）$\to$ 参考关键帧（词袋匹配、抗运动突变）$\to$ 重定位（全局检索 + EPnP/RANSAC、从丢失中恢复）。任一级求得粗位姿后，第二段统一“跟踪局部地图”投影更多地图点再优化，把位姿做准。*

**词袋为何能加速候选检索：倒排索引。** 词袋（DBoW2 [G'a, 2012]，[第 6 章](06_回环检测.md) 已详述）除了把图像编码成向量，还维护一张**倒排索引**（inverted index）：记录*每个视觉单词出现在哪些关键帧里*。重定位时不必和全库逐帧比，只需取出当前帧含有的单词、经倒排索引*直接命中*与之共享足够单词的少数关键帧作候选——把“全库扫描”降成“按单词取桶”。这正是参考关键帧跟踪和重定位都能快速找匹配 / 候选的底层机制。

> [!TIP]
> **洞见**
>
> **EPnP：用 $4$ 个控制点把 $n$ 个点的 PnP 线性化。** 重定位拿到“当前帧 2D 点 — 候选关键帧地图点 3D”的一批对应后，要解 PnP 求位姿。迭代 PnP（如 [第 17.4.3 节](#sec-sys-poseonly) 的 pose-only BA）需要初值、可能陷局部极小；而**EPnP**[^1]给出一个*无须初值、复杂度随点数线性*的闭式解，恰好适合“刚丢失、手里没有任何位姿先验”的重定位场景。它的核心是一个坐标技巧（下文）。

**EPnP 原理：控制点 + 重心坐标的不变性。** EPnP（Efficient PnP）的关键洞察是：把每个 3D 参考点 $\mathbf{p}_i$ 写成 **$4$ 个虚拟控制点** $\{\mathbf{c}_j\}_{j=1}^4$ 的*重心坐标*组合，权重 $\alpha_{ij}$ 满足归一化约束

<a id="eq-sys-epnp-bary"></a>

$$
\mathbf{p}_i^{w}=\sum_{j=1}^{4}\alpha_{ij}\,\mathbf{c}_j^{w},\qquad
\sum_{j=1}^{4}\alpha_{ij}=1 . \tag{17.25}
$$

**重心坐标在刚体变换下不变**：同一个点在相机系下，相对*相机系的控制点*用的是*同一组* $\alpha_{ij}$。证明只需对 [式 (17.25)](#eq-sys-epnp-bary) 两边左乘 $\mathbf{T}=[\mathbf{R}\ \mathbf{t}]$ 并用 $\sum_j\alpha_{ij}=1$ 吸收平移项：

<a id="eq-sys-epnp-invariant"></a>

$$
\mathbf{p}_i^{c}=\mathbf{R}\,\mathbf{p}_i^{w}+\mathbf{t}
=\sum_{j=1}^{4}\alpha_{ij}\big(\mathbf{R}\,\mathbf{c}_j^{w}+\mathbf{t}\big)
=\sum_{j=1}^{4}\alpha_{ij}\,\mathbf{c}_j^{c}
\quad(\text{用到 }\textstyle\sum_j\alpha_{ij}=1). \tag{17.26}
$$

于是**未知量从“每个点的深度 / 整个位姿”收缩为“$4$ 个控制点在相机系下的坐标”——总共只有 $12$ 个未知数，与点数 $n$ 无关**。再把 [式 (17.26)](#eq-sys-epnp-invariant) 代入针孔投影（设投影尺度 $w_i$、内参 $f_u,f_v,u_c,v_c$，控制点相机系坐标 $\mathbf{c}_j^c=[x_j^c,y_j^c,z_j^c]^\top$）：

<a id="eq-sys-epnp-proj"></a>

$$
w_i\begin{bmatrix}u_i\\ v_i\\ 1\end{bmatrix}
=\mathbf{K}\sum_{j=1}^{4}\alpha_{ij}\,\mathbf{c}_j^{c}
=\begin{bmatrix}f_u&0&u_c\\ 0&f_v&v_c\\ 0&0&1\end{bmatrix}
\sum_{j=1}^{4}\alpha_{ij}\begin{bmatrix}x_j^c\\ y_j^c\\ z_j^c\end{bmatrix}. \tag{17.27}
$$

取第三行得尺度 $w_i=\sum_{j}\alpha_{ij}z_j^c$，回代消掉 $w_i$，每个点对给出*两条关于控制点坐标的线性方程*：

<a id="eq-sys-epnp-linear"></a>

$$
\sum_{j=1}^{4}\!\big[\alpha_{ij}f_u\,x_j^c+\alpha_{ij}(u_c-u_i)z_j^c\big]=0,\qquad
\sum_{j=1}^{4}\!\big[\alpha_{ij}f_v\,y_j^c+\alpha_{ij}(v_c-v_i)z_j^c\big]=0 . \tag{17.28}
$$

把 $n\ge 4$ 个点对的两条方程（[式 (17.28)](#eq-sys-epnp-linear)）按行堆叠，得齐次线性系统

<a id="eq-sys-epnp-Mx"></a>

$$
\mathbf{M}\,\mathbf{x}=\mathbf{0},\qquad
\mathbf{x}=\big[\,\mathbf{c}_1^{c\top},\,\mathbf{c}_2^{c\top},\,\mathbf{c}_3^{c\top},\,\mathbf{c}_4^{c\top}\,\big]^\top\in\mathbb{R}^{12},\quad \mathbf{M}\in\mathbb{R}^{2n\times12}, \tag{17.29}
$$

未知量是*$4$ 个控制点的相机系坐标*（$12$ 维，与点数 $n$ 无关）。下面两步——*零空间求解*与 *$\beta$ 恢复*——是 EPnP 的核心，也是本章 [第 17.4.3 节](#sec-sys-poseonly) 的迭代 BA 所没有的“无初值”能力，下面逐步推导（中文的逐式展开另见程小六《视觉惯性 SLAM》§11.3.4）。

**第一步：解出零空间，但解只定到一组待定尺度。** $\mathbf{M}\mathbf{x}=\mathbf{0}$ 的解集是 $\mathbf{M}$ 的**零空间**。设其维数为 $N$，则

<a id="eq-sys-epnp-null"></a>

$$
\mathbf{x}=\sum_{k=1}^{N}\beta_k\,\mathbf{v}_k, \tag{17.30}
$$

其中 $\mathbf{v}_k\in\mathbb{R}^{12}$ 是 $\mathbf{M}^\top\mathbf{M}$ 零特征值对应的特征向量（$\mathbf{M}^\top\mathbf{M}$ 恒为 $12\times12$，故*特征分解代价与点数无关*，$O(n)$ 只来自累加 $\mathbf{M}^\top\mathbf{M}$），$\beta_k$ 是*待定*系数。零空间维数 $N$ 取决于相机构型：每个点对给 $2$ 个方程，$6$ 个点对即可定 $12$ 个未知，故*一般 $N=1$*；但当焦距增大、相机趋近*正交（仿射）投影*时，$\mathbf{M}^\top\mathbf{M}$ 的近零特征值增多，$N$ 升到 $2,3,4$（程小六图 11-7：$f{=}100$ 时仅末 $1$ 个特征值近零，$f{=}10^4$ 时末 $4$ 个都近零）。ORB-SLAM2 的做法是 $N=1,2,3,4$ *各解一遍，取重投影误差最小的那组解*。

**第二步：用刚体结构不变性钉死 $\beta_k$。** [式 (17.30)](#eq-sys-epnp-null) 只给了控制点的*方向*，尺度系数 $\beta_k$ 要靠一个已知量钉死：**控制点两两之间的距离在世界系与相机系下相等**（欧氏刚体变换保距），而世界系控制点 $\mathbf{c}_j^w$ 在 [式 (17.25)](#eq-sys-epnp-bary) 那步已知，

<a id="eq-sys-epnp-rigid"></a>

$$
\big\lVert \mathbf{c}_i^{c}-\mathbf{c}_j^{c}\big\rVert^2=\big\lVert \mathbf{c}_i^{w}-\mathbf{c}_j^{w}\big\rVert^2,\qquad \{i,j\}\subset\{1,2,3,4\}\ \big(\text{共 }\tbinom{4}{2}=6\text{ 对}\big). \tag{17.31}
$$

*$N=1$（闭式解，最常用）.* 此时 $\mathbf{x}=\beta\mathbf{v}$，记 $\mathbf{v}^{[j]}\in\mathbb{R}^3$ 为 $\mathbf{v}$ 中对应第 $j$ 个控制点的子向量，则 $\mathbf{c}_j^c=\beta\mathbf{v}^{[j]}$，代入 [式 (17.31)](#eq-sys-epnp-rigid) 得 $\beta\lVert\mathbf{v}^{[i]}-\mathbf{v}^{[j]}\rVert=\lVert\mathbf{c}_i^w-\mathbf{c}_j^w\rVert$；对 $6$ 对距离取最小二乘，得**闭式解**

<a id="eq-sys-epnp-beta1"></a>

$$
\beta=\frac{\displaystyle\sum_{\{i,j\}}\big\lVert\mathbf{v}^{[i]}-\mathbf{v}^{[j]}\big\rVert\cdot\big\lVert\mathbf{c}_i^{w}-\mathbf{c}_j^{w}\big\rVert}
{\displaystyle\sum_{\{i,j\}}\big\lVert\mathbf{v}^{[i]}-\mathbf{v}^{[j]}\big\rVert^2}. \tag{17.32}
$$

*$N\ge2$（线性化为 $\mathbf{L}\boldsymbol\beta=\boldsymbol\rho$）.* 距离约束 [式 (17.31)](#eq-sys-epnp-rigid) 对 $\beta_k$ 是*二次*的，但对“二次单项” $\beta_{kl}\equiv\beta_k\beta_l$ 是*线性*的。以 $N=2$ 为例，令 $\boldsymbol\beta=[\beta_{11},\beta_{12},\beta_{22}]^\top$（$\beta_{11}=\beta_1^2,\ \beta_{22}=\beta_2^2,\ \beta_{12}=\beta_1\beta_2$），$6$ 对距离约束堆成

<a id="eq-sys-epnp-Lbeta"></a>

$$
\mathbf{L}\,\boldsymbol\beta=\boldsymbol\rho,\qquad \mathbf{L}\in\mathbb{R}^{6\times3},\quad \boldsymbol\rho\in\mathbb{R}^{6}\ (\text{$6$ 个已知的世界系距离平方}), \tag{17.33}
$$

线性解出 $\boldsymbol\beta$ 再开方得 $\beta_1,\beta_2$，并用“控制点须在相机前方（$z_j^c>0$）”消去符号歧义（$N=3$ 时 $\boldsymbol\beta$ 为 $6$ 维、$\mathbf{L}$ 为 $6\times6$，同理）。

**第三步：高斯-牛顿精化，再由控制点恢复位姿。** 以上 $\beta_k$ 作初值，对距离残差 $\lVert\mathbf{c}_i^c-\mathbf{c}_j^c\rVert^2-\lVert\mathbf{c}_i^w-\mathbf{c}_j^w\rVert^2$ 跑几步**高斯-牛顿**精化 $\{\beta_k\}$；得相机系控制点 $\mathbf{c}_j^c$ 后，由 $\mathbf{p}_i^c=\sum_j\alpha_{ij}\mathbf{c}_j^c$ 算出全部参考点的相机系坐标，最后把世界系点集 $\{\mathbf{p}_i^w\}$ 与相机系点集 $\{\mathbf{p}_i^c\}$ 做一次 **3D–3D 配准**（ICP/Horn 闭式，[第 5.5 节](05_视觉里程计.md#sec-vo-icp)）即得 $\mathbf{R},\mathbf{t}$。**全程线性 + 一次小规模 GN、无须位姿初值、代价 $O(n)$**——这就是它适合“刚丢失、零先验”重定位的根由。

> [!CAUTION]
> **陷阱：陷阱：EPnP 不是“更准”，而是“更省 + 不要初值”**
>
> EPnP 给的是一个*快速、无初值*的**初解**，精度未必高于带好初值的迭代 BA。ORB-SLAM2 的用法是：EPnP（包在 RANSAC 里抗误匹配）先求出粗位姿、定出内点集，*再*用 pose-only BA（[式 (17.2)](#eq-sys-poseonly)）精修。把 EPnP 当终解、跳过后续优化，会损失精度；反过来在已有好初值时仍用 EPnP，则白费它“线性化 $n$ 个点”的力气。两者分工：EPnP 负责“从无到有”，BA 负责“从有到精”。

<a id="sec-sys-localmapping-orb"></a>
### 局部建图流水线与四线程优化全景
**把后端从“一次局部 BA”升级成“一条维护流水线”。** 本章后端（[第 17.6 节](#sec-sys-backend)）拿到激活窗口就做一次局部 BA、删旧帧了事。ORB-SLAM2 的局部建图线程则是一条**五步流水线**，BA 只是其中一步，其余四步都在*维护地图的质量与规模*——这正是“工业系统为什么不漂、规模又不失控”的工程答案。最后用一张表把*四个线程各自跑哪种优化*收口，让你一眼看清“跟踪 / 局部建图 / 闭环 / 全局”的分工（这是本章前面分散讲过、但从未汇总的全景）。

**局部建图五步。** 每当跟踪线程送来一个新关键帧，局部建图线程依次做（程小六《视觉惯性 SLAM》Ch12）：

1.  **处理新关键帧**：计算其词袋向量、更新它在共视图 / 生成树中的连接（[第 17.9.2 节](#sec-sys-graph) 的 `UpdateConnections`），把它看到的地图点登记观测；

2.  **剔除近期地图点**：对最近新建的地图点跑 [第 17.9.4 节](#sec-sys-culling) 的“试用期三关”，删掉立不住的虚假点；

3.  **三角化生成新点**：与共视图里的相邻关键帧两两三角化，补充新地图点——*基线越长、场景越近，三角化越可靠*（[图 17.8](#fig-sys-localmap-tri)），故优先选基线足够、视差合适的邻居；

4.  **相邻融合**：把当前帧及其共视邻居的地图点相互投影，*重复观测同一空间点的多个地图点合并为一个*（减少冗余、增强约束）；

5.  **剔除冗余关键帧**：对共视邻居跑 [第 17.9.4 节](#sec-sys-culling) 的 $90\%$-冗余判据，删掉信息重复的关键帧。

第 $1,3,4,5$ 步都在和*共视图*打交道，第 $2,5$ 步落实*剔除准则*——可见前两节的图结构与剔除判据，正是这条流水线的两块基石。其间穿插*局部 BA*（[式 (17.17)](#eq-sys-orb-localba) 的 $\mathsf{K}_1$ 优化 / $\mathsf{K}_2$ 固定），在第 $4$ 步之后、第 $5$ 步之前对局部地图精修。

<a id="fig-sys-localmap-tri"></a>

![图 17.8](assets/fig_sys_localmap_tri.svg)

*图 17.8：局部建图第 $3$ 步“三角化生成新点”的几何（依程小六图 12-2/12-3）：当前关键帧与共视邻居观测同一像素，由两条视线交会出新地图点 $\mathbf{p}$。基线（两关键帧光心间距）相对场景深度越大、视差越好，三角化越稳；故优先挑基线足够的共视邻居，太小则视差不足、深度不可靠（与 [第 17.4.4 节](#sec-sys-init) 单帧双目“天然有基线”互参）。*

**四线程优化全景。** 把全书散落各处的“谁优化什么”汇成一表（[表 17.4](#tab-sys-four-opt)）：四个线程跑*四种不同*的优化，变量范围与目的各异，但都建立在本书已完整推导的最小二乘 / 位姿图框架（[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)、[第 6 章](06_回环检测.md)）之上。一句话记忆：**跟踪只动位姿、局部建图动局部、闭环动全局位姿、全局 BA 动一切**——变量范围逐级放大，频率逐级降低。

<a id="tab-sys-four-opt"></a>

*表 17.4：ORB-SLAM2 四线程优化全景（“谁优化什么、目的为何”）*

| 线程 | 优化类型 | 优化变量 | 目的 / 本书对应 |
|:---|:---|:---|:---|
| 跟踪 | motion-only BA（仅位姿 BA） | 当前帧位姿 | 每帧快速定位，地图点固定不动；同本章 pose-only BA（[式 (17.2)](#eq-sys-poseonly)） |
| 局部建图 | local BA（局部 BA） | $\mathsf{K}_1$ 关键帧位姿 + 局部地图点（$\mathsf{K}_2$ 固定） | 局部一致；同本章后端但有 $\mathsf{K}_2$ 锚（[式 (17.17)](#eq-sys-orb-localba)） |
| 闭环 | Sim(3) 位姿优化 + 本质图 PGO | 闭环两侧相对 Sim(3)；本质图全部关键帧位姿 | 求闭环变换、把回环误差沿本质图分摊（[第 6.9.1 节](06_回环检测.md#sec-loop-sim3)、[式 (17.18)](#eq-sys-pgo)） |
| 全局 | full BA（全局 BA） | 全部关键帧位姿 + 全部地图点 | 闭环后全局精修，可被新闭环中断（[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的大规模稀疏 BA） |

> [!TIP]
> **洞见**
>
> **为什么不“一个全局 BA 包打天下”。** 理论上全局 BA 精度最高，但它*慢且不实时*——把它放进跟踪线程会立刻拖垮帧率（呼应 [第 17.2 节](#sec-sys-arch) 那个“前后端分线程是为解耦实时性与精度”的陷阱）。所以 ORB-SLAM2 按*时间尺度*把优化**分层**：跟踪在毫秒级只动位姿、局部建图在关键帧级动局部、全局 BA 只在*回环这种稀有事件*后才全量跑一次，且可被打断。这种“高频小范围、低频大范围”的分层，正是把*实时性*与*全局一致性*这对矛盾拆解到不同线程 / 不同频率上的总策略——也是本章精简 VO（只有前两层）与完整 SLAM 的根本分界。

> [!WARNING]
> **练习：练习**
>
> 1.  共视图边权 $w_{ij}$ 与本质图阈值（$15$ vs $100$）：解释为什么*选局部窗口*用低阈值（$15$）、*做位姿图优化*用高阈值（$100$）。（提示：一个要“多拉约束”，一个要“砍边提速”。）
>
> 2.  用 [式 (17.26)](#eq-sys-epnp-invariant) 说明：若去掉归一化约束 $\sum_j\alpha_{ij}=1$，重心坐标在含平移的刚体变换下还成立吗？这会怎样破坏 EPnP？
>
> 3.  局部建图第 $5$ 步“剔除冗余关键帧”用 $90\%$ 判据。若把阈值降到 $50\%$，地图会更稀还是更密？对回环时的本质图规模有何影响？
>
> 4.  对照 [表 17.4](#tab-sys-four-opt)：本章精简 VO 实现了其中哪两行？缺的两行（闭环 Sim(3)/本质图 PGO、全局 BA）分别对应 [第 17.9 节](#sec-sys-loop) 的哪些缺失项？

<a id="tab-sys-orb-compare"></a>

*表 17.5：本章精简 VO 与 ORB-SLAM2 对照*

| 维度 | 本章精简双目 VO | ORB-SLAM2 |
|:---|:---|:---|
| 线程数 | 2（前端 + 后端）+ Viewer | 3 + 1（Track / LocalMap / Loop + Full BA） |
| 前端特征 | GFTT 角点 + LK 光流 | ORB 描述子匹配（可词袋加速） |
| 前端定位 | pose-only BA（恒速初值） | motion-only BA（恒速/参考帧/重定位三级） |
| 初始化 | 单帧双目三角化（带尺度） | 双目/RGBD 单帧；单目两帧自动 |
| 地图窗口 | 纯时序最近 7 帧 + 启发式 | 共视图窗口（$\mathsf{K}_1$ 优化 / $\mathsf{K}_2$ 固定） |
| 关键帧准则 | 内点 $<80$ 单条件 | 显式四条件 + 近点条件 |
| 后端 | 激活窗口局部 BA（全帧优化） | 局部 BA（K1/K2）+ 全局 BA |
| 关键帧管理 | 删最旧/最近（控 7 帧） | 90% 冗余剔除 |
| 外点处理 | 自适应 $\chi^2$ + RemoveObservation | $\chi^2$ 剔除 + 关键帧/点剔除 |
| 回环 | 无（本章未实现） | DBoW2 + Sim3/SE3 + 本质图 PGO + Full BA |
| 重定位 | 无（Reset 空实现） | 词袋全局重定位 + PnP RANSAC |
| 适用 | 教学 / 局部 VO（会漂） | 工业级完整 SLAM（全局一致） |

> [!TIP]
> **洞见**
>
> 看懂这张表，你就抓住了“VO 与完整 SLAM 的分界”：精简 VO 的三件套（前端追踪、局部 BA、滑窗地图）解决的是*局部一致*——短时间内轨迹平滑准确；而回环 + 重定位 + 本质图解决的是*全局一致*——绕一大圈回到起点时能闭合、丢失后能找回。前者“没有就跑不动”，后者“没有就一定漂”。先把前者做扎实、跑通了再加后者，正是本章开头说的那条增量顺序。

> [!WARNING]
> **练习：练习**
>
> 1.  用 [式 (17.16)](#eq-sys-rgbd-ur) 把一张 RGB-D 深度图转成虚拟右坐标，说明为什么这样后端就能复用双目重投影边。
>
> 2.  给本章系统设计一个最小回环线程：在哪一步插入词袋检测？检测到回环后调哪个优化（局部 BA 还是位姿图）？为什么。
>
> 3.  ORB-SLAM2 的 local BA 为什么需要 $\mathsf{K}_2$ 固定帧？把本章后端改成“固定窗口里最旧那一帧的位姿”，预期会带来什么改善？

## 常见误解汇总

1.  **“前后端分线程只是为了并行加速。”** 更本质的目的是解耦实时性（前端必须每帧出结果）与精度（后端可慢慢优化到最优），见 [第 17.2 节](#sec-sys-arch) 陷阱。

2.  **“激活窗口就是严格的滑动窗口边缘化。”** 本章是*直接丢弃*旧帧（连先验一起扔），不是边缘化；精度因此不如严格滑窗，见 [第 17.6.1 节](#sec-sys-slidewindow)。

3.  **“地图点判成外点就该永久删除。”** 外点往往是*这次*优化的局部结论；本实现只断开错误关联、复位 `is_outlier_`，留待将来，见 [第 17.4.3 节](#sec-sys-poseonly) 陷阱。

4.  **“`TriangulateNewPoints` 和 `BuildInitMap` 是重复代码。”** 差别在坐标系：初始化结果直接是世界系，追踪阶段要左乘 $\mathbf{T}_{wc}$ 转世界系，见 [第 17.4.5 节](#sec-sys-keyframe) 陷阱。

5.  **“16 ms 是系统每个动作的耗时。”** 它只是前端处理非关键帧的耗时；后端 BA 在另一个线程异步进行，见 [第 17.8 节](#sec-sys-experiment) 陷阱。

6.  **“能跑的教学代码就是生产安全的。”** 例如无谓词的条件变量等待容忍虚假唤醒、`Reset` 是空实现、LK 光流复用陈旧的单像素 Jacobian——读源码要带批判眼光，见各处 pitfall。**但批判必须双向**：`triangulation` 那句“小奇异值比就接受”看上去像写反了，其实*是对的*（见初始化一节的陷阱）——*你自己读出的“bug”，同样要先证伪再动手*。

7.  **“雅可比的扰动方向无所谓。”** 雅可比的扰动侧必须与顶点更新的乘法侧一致（都左或都右），否则 BA 不收敛，见 [第 17.5 节](#sec-sys-jacobian)。

## 本章小结

本章把前面各章的模块整合成一个能在 KITTI 上运行的精简双目 VO：用前端 / 后端 / 地图三大模块分工，四种基本数据结构（Frame/Feature/MapPoint/Map）承载数据，前端做光流追踪 + pose-only BA + 单帧三角化初始化 + 关键帧选取，后端做激活窗口局部 BA + Schur 边缘化路标 + 自适应外点剔除，并通过条件变量在两个线程间安全协作；最后对照 ORB-SLAM2，看清了回环、重定位、共视图等工业级要素的位置。本章的代码骨架与贯穿全章的 KITTI 双目实例来源于《视觉 SLAM 十四讲》第 13 讲及其配套仓库 `slambook2/ch13`，工业级架构对照取自 ORB-SLAM/ORB-SLAM2 与 SLAM Handbook 第 7 章，进阶两节的图与推导参考 Barfoot《State Estimation for Robotics》§10.1.5、EPnP 原论文与程小六《视觉惯性 SLAM》；重投影雅可比、Schur 消元等公式统一沿用 [第 5 章](05_视觉里程计.md)、[《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 的推导。

*表：符号与关键类型表*

| 符号 / 类型 | 含义 | 首次出现 |
|:---|:---|:---|
| $\mathbf{T}_{cw},\mathbf{T}_{wc}$ | 帧位姿（world$\to$camera）及其逆 | [第 17.3 节](#sec-sys-data) |
| $\mathbf{p}_w$ / `MapPoint::pos_` | 路标世界坐标 | [第 17.3.3 节](#sec-sys-mappoint) |
| $\mathbf{z}$ / `Feature::position_` | 像素观测（2D） | [第 17.3.2 节](#sec-sys-feature) |
| $K,\mathbf{T}_{\mathrm{ext}}$ | 内参 / 左右目外参 | [第 17.5 节](#sec-sys-jacobian) |
| $\boldsymbol\Omega=\boldsymbol\Sigma_v^{-1}=\mathbf{I}$ | 重投影边信息矩阵 | [式 (17.5)](#eq-sys-localba) |
| $\chi^2_{2,0.05}=5.991$ | 外点门限（$\chi^2$，即马氏距离*平方*）；Huber 拐点须取 $\delta=\sqrt{5.991}\approx2.448$ | [式 (17.7)](#eq-sys-huber) |
| `shared_ptr /weak_ptr` | 持有权 / 弱引用（断循环引用） | [第 17.3.2 节](#sec-sys-feature) |
| `active_keyframes_` | 激活窗口（最新 7 关键帧） | [第 17.3.4 节](#sec-sys-map) |
| `relative_motion_` | 恒速运动模型相对位姿 | [第 17.4.1 节](#sec-sys-track) |

*表：关键流程速查表*

| 模块 / 函数 | 一句话说明 | 对应 |
|:---|:---|:---|
| `AddFrame` | 前端状态机分发（init/track/reset） | [第 17.4.1 节](#sec-sys-track) |
| `TrackLastFrame` | LK 光流 + 重投影初值追上一帧 | [第 17.4.2 节](#sec-sys-trackflow) |
| `EstimateCurrentPose` | pose-only BA + 两段式外点剔除 | [式 (17.2)](#eq-sys-poseonly) |
| `StereoInit/BuildInitMap` | 单帧左右目三角化建初始地图 | [第 17.4.4 节](#sec-sys-init) |
| `InsertKeyframe` | 内点 $<80$ 设关键帧 + 提点 + 三角化 | [第 17.4.5 节](#sec-sys-keyframe) |
| `Optimize` | 激活窗口局部 BA（[式 (17.5)](#eq-sys-localba)）+ Schur | [第 17.6 节](#sec-sys-backend) |
| `RemoveOldKeyframe` | 滑窗：删最近（冗余）或最远帧 | [第 17.6.1 节](#sec-sys-slidewindow) |
| `BackendLoop` | 条件变量唤醒的生产者—消费者 | [第 17.7 节](#sec-sys-thread) |

*表：知识点总表*

| \# | 知识点 | 核心要点 | 难度 |
|:--:|:---|:---|:---|
| 1 | 系统架构 | 前端快 / 后端准 / 地图中枢，分线程解耦 | $\bigstar\bigstar$ |
| 2 | 数据结构 | 四类 + 线程锁 + weak_ptr 断循环引用 | $\bigstar\bigstar\bigstar$ |
| 3 | 双目前端 | 光流 + 单帧三角化 + pose-only BA + 关键帧 | $\bigstar\bigstar\bigstar$ |
| 4 | 重投影雅可比 | $2\times6$/$2\times3$，扰动侧须与更新侧一致 | $\bigstar\bigstar\bigstar\bigstar$ |
| 5 | 滑窗局部 BA | 激活窗口 + Schur 边缘化 + Huber + 自适应外点 | $\bigstar\bigstar\bigstar\bigstar$ |
| 6 | 激活窗口 vs 严格滑窗 | 直接丢弃 vs 边缘化；fill-in | $\bigstar\bigstar\bigstar\bigstar$ |
| 7 | 多线程并发 | mutex / cv / atomic；生产者—消费者 | $\bigstar\bigstar\bigstar$ |
| 8 | ORB-SLAM2 对照 | 三+一线程 / 共视图本质图 / 回环 PGO | $\bigstar\bigstar\bigstar\bigstar$ |

## 延伸阅读

- **直觉与代码原型**：视觉 SLAM 十四讲 [高翔等, 2019] 第 13 讲及配套仓库 `slambook2/ch13`——本章前后端代码骨架的直接来源。

- **工业级完整系统**：Mur-Artal & Tardós, ORB-SLAM2 [Mur-Artal, 2017]（三线程、双目/RGB-D 关键点、回环）；Mur-Artal 等, ORB-SLAM [Mur-Artal, 2015]（共视图 / 本质图 / 关键帧与地图点剔除的原始定义）。

- **现代视角与公式**：SLAM Handbook [carlone2026handbook, 2026] 第 7 章 Visual SLAM——并行 tracking+mapping、局部 BA、Schur、共视-本质图的统一叙述。

- **后端理论**：本书 [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md)（BA 稀疏性、Schur 边缘化、滑窗、鲁棒核）、[第 6 章](06_回环检测.md)（词袋、位姿图优化）——本章后端与回环的理论根基。

## 本章与相关章节的关系

| 相关章节 | 关系 | 本章承接 |
|:---|:---|:---|
| [第 5 章](05_视觉里程计.md) 视觉里程计 | 提供前端各算法 | 本章是其工程化集成 |
| [《状态估计》第 19 章](../状态估计/12_批量非线性最小二乘与因子图优化.md) 非线性优化 | 提供 BA / Schur / 滑窗 / 鲁棒核 | 本章后端的理论根基 |
| [第 1 章](01_相机模型.md) 相机模型 | 提供投影 / 内外参 / 三角化 | 本章 Camera 类与重投影边 |
| [《数学基础》第 7 章](../数学基础/07_李群与李代数.md) 李群李代数 | 提供 $\mathrm{SE}(3)$ 扰动求导 | 本章 g2o 顶点更新与雅可比 |
| [第 6 章](06_回环检测.md) 回环检测 | 提供词袋 / 位姿图 | 本章可选回环线程（[式 (17.18)](#eq-sys-pgo)） |
| [第 16 章](16_稠密建图.md) 稠密建图 | 从位姿 + 深度重建稠密地图 | 与本章稀疏路标地图互补 |

## 故障排查手册

1.  **症状**：BA / pose-only BA 不收敛或发散。**排查**：检查重投影雅可比的扰动侧是否与 `VertexPose::oplusImpl` 的乘法侧一致（都左或都右，[第 17.5 节](#sec-sys-jacobian)）；信息矩阵是否设了（`setInformation`）。

2.  **症状**：g2o 报“marginalized vertex”相关错误。**原因**：路标顶点忘了 `setMarginalized(true)`，Schur 求解器无法工作（[第 17.6 节](#sec-sys-backend)）。

3.  **症状**：偶发段错误，回溯指向 `frame_` 或 `map_point_`。**原因**：`weak_ptr` 未 `lock()` 判空就用，访问了被另一线程清理的对象（[第 17.6 节](#sec-sys-backend) 陷阱）。

4.  **症状**：新建地图点位置全错、轨迹乱飞。**原因**：追踪阶段三角化后漏了 `pworld = current_pose_Twc * pworld`（相机系未转世界系，[第 17.4.5 节](#sec-sys-keyframe)）。

5.  **症状**：初始化总失败（匹配数不足）。**排查**：视差不足——基线相对深度太小，两视角方程近乎重复，`triangulation` 里的 $\sigma_4/\sigma_3$ 升到 $O(1)$ 而拒解；**这是质量判据在*正确*工作，别去“修”它**（[第 17.4.4 节](#sec-sys-init) 陷阱）。或 `num_features_init_` 设得过高、左右目曝光/校正不一致。

6.  **症状**：重投影误差整体偏大、像差一个固定比例。**原因**：图像 resize 0.5 而内参没同步乘 0.5（[第 17.7 节](#sec-sys-thread)）。

7.  **症状**：跑久了内存持续增长。**原因**：全量 `keyframes_`/`landmarks_` 不释放（[第 17.8 节](#sec-sys-experiment)）；只需局部地图时可改为只留激活集。

8.  **症状**：相机静止时窗口退化、轨迹抖动。**排查**：`RemoveOldKeyframe` 的 `min_dis_th` 优先删冗余近帧的分支是否生效（[第 17.6.1 节](#sec-sys-slidewindow)）；考虑关键帧准则加“最小运动量”。

[^1]: EPnP（Efficient PnP）由 Lepetit、Moreno-Noguer、Fua 提出（*Int. J. Comput. Vis.* 81(2):155–166, 2009），是 ORB-SLAM 系统重定位时*所采用*的求解器而非其首创；ORB-SLAM2 [Mur-Artal, 2017] 在 RANSAC 内调用它作位姿候选求解。
