# Simple-VIO

一个轻量、易读的双目视觉 SLAM 实现（基于 LK-VIO 整理），使用 C++17 编写。

> **项目现状**：当前主线为**双目视觉里程计（Stereo VO）+ 局部 BA + 回环检测 + ROS 可视化**，可在 KITTI 里程计数据集（灰度双目序列）上直接运行。真正的 VIO（IMU 预积分）部分尚未接入，仅保留了 `include/lk_vio/imu_preintegration.hpp` 骨架与 EuRoC 参数，属于后续扩展方向。

##  主要特性

- **前端（Frontend）**：ORB 特征（网格 FAST 检测 + 四叉树均匀化）、LK 金字塔光流（帧间跟踪 + 左右目匹配）、常速度模型位姿预测、PnP + g2o 位姿精估计、Huber 鲁棒核 + 卡方门限外点剔除
- **地图（Map）**：关键帧 / 地图点 / 特征三级数据模型，活跃地图滑动窗口管理（限制参与优化的关键帧数量）
- **后端（Backend）**：独立线程运行的局部 Bundle Adjustment（g2o、Levenberg-Marquardt、地图点 Schur 边缘化、CSparse 稀疏求解）
- **回环（Loop Closing）**：DBoW2 词袋检索候选、ORB 描述子多尺度匹配、PnP RANSAC 几何验证、全局位姿图优化、重复地图点融合
- **可视化（ROS）**：轨迹 / 关键帧路径 / 稀疏点云 / 左右目 LK 匹配图像的 RViz 实时显示
- **评测**：支持导出 KITTI 格式轨迹，配合 [evo](https://github.com/MichaelGrupp/evo) 进行 APE/RPE 评估

##  系统架构

```text
  KITTI 双目图像序列
          │
          ▼
┌─────────────────────────────────────────────────────────┐
│ 前端线程（每帧）                                          │
│  ORB 检测 → 双目 LK 匹配 → 三角化 → 帧间 LK 跟踪          │
│  → 常速度模型 → PnP + g2o 位姿估计 → 关键帧插入            │
└──────────────────────────┬──────────────────────────────┘
                           │ 关键帧 / 地图点
                           ▼
┌─────────────────────────────────────────────────────────┐
│ 地图（活跃窗口）                                          │
└───────┬──────────────────────────┬──────────────────────┘
        │                          │
        ▼                          ▼
┌──────────────────┐   ┌──────────────────────────────────┐
│ 后端线程          │   │ 回环线程                          │
│ 局部 BA（g2o）    │   │ DBoW2 检索 → 匹配 → PnP 验证       │
│ 外点剔除          │   │ → 位姿图优化 → 地图点融合          │
└──────────────────┘   └──────────────────────────────────┘
        │                          │
        └──────────┬───────────────┘
                   ▼
        ROS / RViz 可视化与轨迹导出
```

三个线程通过 `Map` 上的互斥锁（`mmutex_map_update_`）同步，回环纠正时会请求后端暂停，避免优化过程中数据被并发修改。

##  目录结构

```text
simple_vio/
├── CMakeLists.txt               # 顶层构建脚本
├── cmake/packages.cmake         # 第三方库查找
├── config/
│   ├── config.json              # KITTI 运行参数
│   └── euroc_config.json        # EuRoC 参数（含 IMU 字段，暂未接入）
├── include/
│   ├── common/                  # 配置解析、KITTI 数据读取、计时等
│   ├── logger/                  # spdlog 日志封装
│   └── lk_vio/                  # 各模块头文件（camera/frame/feature/orbextractor/
│                                #   keyframe/mappoint/map/frontend/backend/
│                                #   loopclosing/g2otypes/ros_utilities/...）
├── src/
│   ├── common/                  # configuration.cpp
│   ├── logger/                  # logger.cpp
│   └── lk_vio/                  # 各模块实现
├── node/
│   ├── offline_kitti_node.cpp       # 无 ROS 运行入口
│   └── offline_kitti_ros_node.cpp   # ROS 运行入口
├── launch/offline_kitti.launch  # ROS 一键启动（节点 + RViz）
├── scripts/                     # 轨迹格式转换 / 评测脚本
├── vocabulary/ORBvoc.bin        # DBoW2 词袋文件
├── thirdparty/                  # eigen / sophus / g2o / DBoW2 / spdlog
├── doc/                         # 运行结果图
└── handler.md                   # 手敲复现的逐步实现文档
```

##  依赖环境

- 编译器：支持 C++17（GCC 9+ / Clang）
- CMake ≥ 3.10
- [Eigen 3.4](https://gitlab.com/libeigen/eigen) —— **必须保证所有库（g2o、Sophus、本项目）使用同一版本**，否则 g2o 运行时会报 `data not aligned`
- [Sophus](https://github.com/strasdat/Sophus)（含在 `thirdparty/`）
- [g2o](https://github.com/RainerKuemmerle/g2o)（含在 `thirdparty/`，依赖 SuiteSparse / CSparse / CHOLMOD）
- [DBoW2](https://github.com/dorian3d/DBoW2)（含在 `thirdparty/`）
- OpenCV 4.2+（imgproc / features2d / calib3d / video）
- spdlog（含在 `thirdparty/`，纯头文件）
- ROS（可选，仅 ROS 可视化需要；建议 Noetic + `image_transport` / `cv_bridge`）
- Python 3 + [evo](https://github.com/MichaelGrupp/evo)（可选，仅轨迹评估需要）

##  编译

### 1. 编译第三方库

**g2o**（需要先安装 SuiteSparse 与 CHOLMOD）：

```bash
sudo apt-get install libsuitesparse-dev libcholmod3
cd thirdparty/g2o
mkdir build && cd build
cmake ..
make -j
```

**DBoW2**（修改其 `CMakeLists.txt` 中的 `OpenCV_DIR` 为本地 OpenCV 路径）：

```bash
cd thirdparty/DBoW2
mkdir build && cd build
cmake ..
make -j
```

### 2. 编译主工程

```bash
cd simple_vio
mkdir build && cd build
cmake ..
make -j8
```

编译产物：`bin/offline_kitti_node`、`bin/offline_kitti_ros_node`，库文件在 `lib/`。

### 3.（可选）catkin 工作空间方式

```bash
cd catkin_ws/src
cp -r simple_vio ./
cd ..
catkin_make
```

> 若使用 catkin 方式或将包名改为 `simple_vio`，请同步修改 `package.xml` 的 `<name>` 与 `launch/offline_kitti.launch` 中的 `pkg` 属性。

##  数据集准备

本项目使用 **KITTI 里程计灰度双目序列**（`data_odometry_gray`），目录结构如下：

```text
data_odometry_gray/00/
├── times.txt          # 每行一个时间戳
├── image_0/           # 左目灰度图 000000.png ... 004540.png
├── image_1/           # 右目灰度图 000000.png ... 004540.png
└── poses/00.txt       # （可选）真值轨迹，用于评估
```

下载地址：<https://www.cvlibs.net/datasets/kitti/eval_odometry.php>

##  运行

### 无 ROS 版本

先修改 `config/config.json` 中的路径（`data_set_path`、`dbow2_voc_path`、`log_data_path`、`trajectory_path`）为本地绝对路径，然后：

```bash
cd simple_vio
./bin/offline_kitti_node config/config.json
```

### ROS + RViz 版本

```bash
source /opt/ros/<your-distro>/setup.bash
source <catkin_ws>/devel/setup.bash
roslaunch lk_vio offline_kitti.launch
```

主要 Topic：

| Topic | 类型 | 内容 |
| --- | --- | --- |
| `/lk_vio/pose` | `geometry_msgs/PoseStamped` | 当前帧位姿（T_wc） |
| `/lk_vio/path` | `nav_msgs/Path` | 完整轨迹 |
| `/lk_vio/key_frame_path` | `nav_msgs/Path` | 关键帧轨迹 |
| `/lk_vio/key_frame_points` | `sensor_msgs/PointCloud` | 全局稀疏地图点云 |
| `/lk_vio/current_points` | `sensor_msgs/PointCloud` | 新三角化点云 |
| `/lk_vio/image` | `sensor_msgs/Image` | 左右目拼接 + 特征 / LK 匹配可视化 |

##  实验结果

在 KITTI-00 序列（4541 帧）上的运行耗时（作者机器，见 `doc/` 与日志）：

| 配置 | 平均耗时/帧 | 说明 |
| --- | --- | --- |
| 纯前端 VO | ≈ 15 ms | 无后端 / 回环 |
| 前端 + 后端 + 回环 | ≈ 18 ms | 全链路 |

```text
[2024-03-16 23:51:54.863] Has processed 4500 frames.
[2024-03-16 23:51:54.863] Time Comsumed: 18.191437 ms, Average Time Consumed: 14.930 ms   # 纯 VO
[2024-03-17 00:02:50.250] Has processed 4500 frames.
[2024-03-17 00:02:50.250] Time Comsumed: 24.216882 ms, Average Time Consumed: 18.164 ms   # 全链路
```

<div align="center">
    <img src="doc/kitti-00-VO.png" width="640" alt="KITTI-00 轨迹">
    <br/>
    <img src="doc/kitti-00-VO.gif" width="640" alt="KITTI-00 运行演示">
</div>

> 图片位于仓库 `doc/` 目录；发布前请确认该目录随仓库一并提交。

### 轨迹导出与评估

当前代码未默认开启轨迹落盘。可在入口程序主循环中收集每帧 `T_wc`，结束后按 KITTI 格式（3×4 位姿矩阵逐行输出）写入 `result/kitti_00.txt`，然后：

```bash
python3 scripts/kitti_poses_and_timestamps_to_trajectory.py \
    result/kitti_00.txt <dataset>/times.txt result/kitti_tum_00.txt

evo_traj tum result/kitti_tum_00.txt -p
evo_ape kitti result/kitti_00.txt <dataset>/poses/00.txt -a
```

##  参数配置

所有阈值集中在 `config/config.json`，修改后无需重新编译：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map.active_map_size` | 12 | 参与优化的活跃关键帧上限 |
| `map.init_landmark_size` | 200 | 初始化所需最少地图点数 |
| `tracking_status.init_good` | 100 | 初始化所需最小匹配数 |
| `tracking_status.track_good` | 50 | 判定 TRACKING_GOOD 的内点数 |
| `tracking_status.track_bad` | 10 | 判定 TRACKING_BAD 的内点数 |
| `extractor.init_features_num` | 300 | 初始化 ORB 特征数 |
| `extractor.track_features_num` | 2000 | 跟踪补充特征数 |
| `extractor.scale_factor` | 1.2 | 图像金字塔缩放因子 |
| `extractor.pyramid_level` | 8 | 金字塔层数 |
| `extractor.init_fast_threshold` | 20 | FAST 高阈值 |
| `extractor.min_fast_threshold` | 7 | FAST 低阈值 |
| `back_end.activate` | true | 是否启用后端 BA |
| `loop_closure.max_threshold` | 0.027 | 词袋相似度阈值 |
| `loop_closure.min_database_size` | 50 | 回环数据库最小规模 |

##  已知限制与更新计划

- [ ] **IMU 预积分**：`include/lk_vio/imu_preintegration.hpp` 仅为骨架，`config/euroc_config.json` 的 IMU 字段尚未接入代码链路
- [ ] **丢失恢复**：前端 `LOST` 后目前无重定位 / 自动重新初始化
- [ ] **轨迹落盘**：导出轨迹的代码被注释，需在入口自行收集
- [ ] **回环匹配**：使用暴力匹配（BruteForce-Hamming），可替换为 FLANN / 深度学习描述子提升效率
- [ ] **PnP 求解**：当前使用 OpenCV `solvePnPRansac`，可升级为 MLPnP（ORB-SLAM3 方案）
- [ ] **光流误匹配**：可视化中发现 `calcOpticalFlowPyrLK` 存在少量误匹配，可尝试基于深度学习的光流方法

##  参考

- [Visual SLAM14 Lecture（高翔）](https://github.com/gaoxiang12/slambook2)
- [A Simple Stereo SLAM System with Deep Loop Closing](https://github.com/Mingrui-Yu/A-Simple-Stereo-SLAM-System-with-Deep-Loop-Closing)
- [ORB-SLAM3](https://github.com/raulmur/ORB_SLAM3)
- [SSVIO](https://github.com/weihaoysgs/ssvio)
- [Slam in Autonomous Driving（高翔）](https://github.com/gaoxiang12/slam_in_autonomous_driving)

##  License

本项目遵循 **GPL** 许可（与 `package.xml` 一致）。第三方库（g2o、DBoW2、Sophus、spdlog、Eigen、OpenCV 等）遵循其各自的许可证。
