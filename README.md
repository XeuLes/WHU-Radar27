<div align="center">

# T-DT 2026 Radar

> 2026年东北大学T-DT实验室 RoboMaster超级对抗赛 雷达代码

<a href="./LICENSE"><img alt="License" src="https://img.shields.io/badge/License-MIT-yellow"></a>
<a href="https://neutdt.cn"><img alt="Home Page" src="https://img.shields.io/badge/Home%20Page-T--DT-green"></a>

<p align="center">
  <img src=".github/NEU.webp" width="300"/>
  <img src=".github/T-DT.jpg" width="300"/>
</p>

</div>

<br>

--------

<br>

<div align="left">

# 版本和发布记录

### 当前版本

**v0.0.1beta**
- 初始化仓库，加入基础内容，初版README

**v1.0**
- 加入开源技术报告链接

**v2.0**
- 进入2025赛季，更新README

**v3.0**
- 进入2026赛季，增加反制无人机功能，引入无线电坐标消息

# 项目介绍


本项目通过激光雷达和单目相机的目标检测，进行传感器后融合，实现了传感器之间的完全解耦合，避免了联合标定带来的误差，同时开发难度不随传感器数量增加而增加，同时加入了无线电的坐标信息，可以自动切换。  

配套的无线电解析程序也开源了，见['https://github.com/T-DT-Algorithm-2026/RM_sdr'](https://github.com/T-DT-Algorithm-2026/RM_sdr)

东北大学RM2024雷达技术报告 [https://bbs.robomaster.com/wiki/260375/27115](https://bbs.robomaster.com/wiki/260375/27115)
东北大学RM2025雷达技术报告[https://bbs.robomaster.com/article/803954?source=8](https://bbs.robomaster.com/article/803954?source=8)

**如果你没有无线电信息，也可以直接使用本项目的雷达相机后融合方案（在2025，2024两次进入全明星）**
**如果你没有激光雷达，也可以直接使用本项目的单目相机方案 (在RM2023的0.6m误差规则下取得了最高91%的准确率，荣获2023年雷达MVP)**

<p align="center">
  <img src=".github/icp.png" alt="配准效果">
  <br>
  <em>图1：配准效果</em>
</p>

本项目作为2026全明星雷达，取得了场均易伤时间，局均解析次数，局均反制时间第一的好成绩
<p align="center">
  <img src=".github/first.png" alt="成绩">
  <br>
  <em>图2：成绩</em>
</p>

## 项目优势
- 1.即插即用，不依赖联合标定，脱离空间(机械结构)上的限制
- 2.不依赖相机和雷达之间的帧间匹配，脱离时间上的限制
- 3.直接使用直角坐标系的信息，更加直观
- 4.三层神经网络实现了更好的鲁棒性和可修复性，极大地降低了模型训练和数据集整理的难度和时间。
- 5.低耦合，易于维护和扩展
- 6.雷达全自动配准，节约3分钟部署时间
- 7.可以自动切换雷达信息或者无线电信息，不依赖与无线电
## 硬件条件

- 激光雷达 Livox Avia
- 单目相机 Hikvision CH-120-10UC
- CPU i7-12700KF
- GPU RTX A4000 * 2
- 微相 ANTSDR SDR 软件无线电

## 项目结构说明

**本项目包含海康 ROS 2 相机驱动。串口和模型训练需要单独准备。**

![项目结构](.github/processon.png)

### 单目相机

- 五点标定(键盘微调)
- 透视变换方案

### 识别

- 三层神经网络结构

| 名称 | 大小 | 用途 |
| --- | --- | --- |
| yolov5s | 1280x1280 | 识别机器人 |
| yolov5s | 192x192 | 识别装甲板 |
| resnet18 | 224x224 | 数字分类 |

建议根据相机分辨率调整模型大小，以提高推理速度。
- RTX A4000 实测50Hz
- RTX 3050M (35W极致阉割版) 实测16Hz

由于使用了时间同步，只要推理速度>10Hz 也能正常使用。

**模型存储在 model/ONNX 文件夹下**
- 提供了onnx自动转换trt，如果没有检测到TensorRT编译的模型，会自动编译对应模型。

### 激光雷达

- GICP配准 **RM2026场地地图(有墙版)存储在config/RM2026.pcd**
- KdTree离群点检测
- 欧几里得聚类
- 飞镖检测

### 传感器融合

- 使用卡尔曼滤波器对激光雷达识别到的目标进行跟踪，同时将相机识别结果向卡尔曼轨迹进行匹配，最后融合卡尔曼滤波器结果和相机识别结果，输出最终结果。

### 工具包
- 进程内播放rosbag (ros2 jazzy已支持)

### 无线电
- 无线电模块参考开源

## 模块介绍

| 模块 | 说明 |
| --- | --- |
| [`lidar`](./src/lidar/) | 激光雷达模块 |
| [`hik_camera_ros2_driver`](./src/hik_camera_ros2_driver/) | 海康相机采图与去畸变 |
| [`tdt_vision`](./src/tdt_vision/) | 地面视觉识别和定位 |
| [`interface`](./src/interface/) | 自定义消息接口 |
| [`livox_driver`](./src/livox_driver/) | Livox驱动 |
| [`fusion`](./src/fusion/) | 传感器后融合模块 |
| [`utils`](./src/utils/) | 工具包 |

## 依赖

```bash
Ubuntu 26.04
ROS 2 Lyrical
CUDA 13.3
TensorRT 11.1.0
OpenCV 4.10.0
PCL 1.15.1
Livox SDK (1)
```

## 进程间通信消息名称及用途

### 1. ROS2 通信 （注意QoS）

#### 激光雷达

| 名称 | 类型 | 用途 |
| --- | --- | --- |
| livox/lidar | topic< sensor_msgs::msg::PointCloud2 > | Livox驱动接口 |
| livox/map | topic< sensor_msgs::msg::PointCloud2 > | 3D地图可视化 |
| livox/lidar_dynamic | topic< sensor_msgs::msg::PointCloud2 > | 动态点云 |
| livox/cluster | topic< sensor_msgs::msg::PointCloud2 > | 聚类结果 |
| livox/lidar_detect | topic< vision_interface::msg::RadarWarn > | 激光雷达预警 |



#### 相机

| 名称 | 类型 | 用途 |
| --- | --- | --- |
| /camera0/image | topic< sensor_msgs::msg::Image > | 海康原始图像 |
| /camera0/camera_info | topic< sensor_msgs::msg::CameraInfo > | 海康原图对应的内参 |
| /camera0_rect/image | topic< sensor_msgs::msg::Image > | 海康 camera0 的校正图像 |
| /camera0_rect/camera_info | topic< sensor_msgs::msg::CameraInfo > | 校正图像对应的内参 |
| detect_result | topic< vision_interface::msg::DetectResult > | 识别结果 |
| resolve_result | topic< vision_interface::msg::DetectResult > | 解算结果 |

每方沿用 6 格坐标数组。原英雄槽位 [0] 对应 1 号重装，[2] 和 [3] 对应 3、4 号步兵，[5] 对应 7 号哨兵。工程 [1] 和无人机预留槽 [4] 在解算结果中保持为 0。

#### 无线电
| 名称 | 类型 | 用途 |
| --- | --- | --- |
| robot_position | topic< radio_interface::msg::Position > | 无线电坐标 |


#### 传感器融合

| 名称 | 类型 | 用途 |
| --- | --- | --- |
| kalman_detect | topic<vision_interface::msg::DetectResult> | 卡尔曼节点输出 |
| match_info | topic<vision_interface::msg::MatchInfo > | 当前比赛的实时信息 |
| Radar2Sentry | topic<vision_interface::msg::Radar2Sentry> | 发送给串口的最终结果 |
## 工具

```bash
colcon build --packages-select 功能包名称
```

## 海康采图

单独采图时默认开启一台相机，并自动选择首台检测到的海康设备。

```bash
ros2 launch hik_camera_ros2_driver hik_camera_launch.py
ros2 launch hik_camera_ros2_driver image_saver_launch.py topic:=/camera0_rect/image image_format:=png
```

复制 `src/hik_camera_ros2_driver/config/camera_params.yaml` 可选择指定序列号和标定文件，分别填写 `camera_serials` 和 `cam0.camera_info_url`。独立采图用 `params_file:=<参数文件>` 指定，`tdt_vision` 的实时启动入口用 `camera_params_file:=<参数文件>` 指定。独立采图和地面视觉使用同一台海康 `camera0` 的接口。检测和外参标定订阅 `/camera0_rect/image`，校正内参由 `/camera0_rect/camera_info` 发布。

## 测试
    
```bash
ros2 launch tdt_vision run_rosbag.launch.py #通过rosbag启动相机
ros2 launch dynamic_cloud lidar.launch.py #启动激光雷达识别
ros2 run debug_map debug_map #启动地图可视化
ros2 launch livox_ros2_driver livox_lidar_launch.py #启动Livox驱动
```
测试ros2bag下载
[百度网盘](https://pan.baidu.com/s/1ogRvs3v1OMCVUbAlUsOGQA?pwd=52rm)

修改tdt_vision/launch对应的launch文件中的rosbag路径即可进程内播放对应的rosbag
### 相机外参标定
```bash
ros2 run tdt_vision calib_rosbag.launch.py
```
按Enter键开始标定,依次点击堡垒最下放，己方前哨站血条最下端，敌方前哨战引导灯，敌方方斜坡围挡，敌方高地角点。

每次点击后可使用wasd调节上下左右，按n键保存当前点，保存5个点后自动计算外参并保存在config/out_matrix.yaml
## 可视化
Launch文件已集成foxglove-bridge,启动后直接打开foxglove-studio即可查看
## TODO
- 多相机/雷达从当前逻辑(结构)上可以实现，但是并没有进行对应ros2接口的适配
- 改进聚类算法
- 使用ros参数，实时调参
# 联系方式

| Email | QQ |
| --- | --- |
| [liuhansen026@gmail.com](mailto:liuhansen026@gmail.com) | 3978818034 |
| [zhujunheng2005@gmail.com](mailto:zhujunheng2005@gmail.com) | 820288431 |
| [shenxuewen0127@gmail.com](mailto:shenxuewen0127@gmail.com) | 2738226430 |

</div>
