# 视觉组校内赛 · ChArUco 板识别与位姿解算

基于 ROS2 Humble + C++17 + OpenCV 的 ChArUco 板识别节点：订阅相机图像与内参，检测板上的 ArUco 标记，解算板中心相对于相机光学坐标系的位姿，并发布位姿、调试图与识别状态。

（这个里边有很多需要画图的地方，然后那些地方我都是问的ai写的（心虚））

（然后关于cpp里开头那个namespace，我一开始写了识图部分之后想跑一遍，然后编译报错了，我扔给ai修了一下，ai就给我塞了个这个，然后我也不敢动，就留下来了（））

（然后就是我还问ai写了一个存调试图的部分，把调试图存到一个文件夹里，然后后期可以关掉，这个后边有写应该是（4.3“参数”部分））

![正常识别](docs/debug_ok.png)

---

## 1. 运行环境

| 项目 | 版本 |
| --- | --- |
| 系统 | Ubuntu 22.04（WSL2） |
| ROS2 | Humble |
| 编译器 | GCC 11，C++17 |
| 构建 | colcon + ament_cmake |
| 视觉库 | OpenCV 4.5.4（含 `aruco` 模块） |

依赖包：`rclcpp`、`sensor_msgs`、`geometry_msgs`、`builtin_interfaces`、`cv_bridge`、`interfaces`、`libopencv-dev`。

---

## 2. 仓库结构

```
HEU-apriltag/
├── config/
│   ├── board.yaml              # 板子参数（字典、方格数、边长、码长）
│   └── DA3113952.yaml          # 海康 DA3113952 相机标定（1440x1080）
├── src/
│   ├── camera_frame/           # 提供的视频回放节点
│   ├── interfaces/             # 提供的识别状态消息 BoardObservation
│   └── charuco_pose/           # 本次作业实现
│       ├── launch/source.launch.py
│       └── src/charuco_pose_node.cpp
└── media/                      # 测试视频与图片（不入库）
```

识别功能全部在 `charuco_pose` 包内，未修改 `camera_frame`、`interfaces` 与 `config/` 中的任何文件。

---

## 3. 实现思路

### 3.1 总体流程

```
/camera/front/capture ──┐
   (bgr8 Image)         │
                        ▼
              ┌─────────────────────┐
              │ 1. detectMarkers    │  DICT_4X4_50，输出码的 4 个角点 + ID
              └──────────┬──────────┘
                         ▼
              ┌─────────────────────┐
              │ 2. interpolate      │  用已检出的码反推棋盘格内角点
              │    CornersCharuco   │  输出 25 个内角点的像素坐标 + ID
              └──────────┬──────────┘
                         ▼
              ┌─────────────────────┐
              │ 3. solvePnP         │  3D 模型点（减去板中心）↔ 2D 角点
              └──────────┬──────────┘
                         ▼
       ┌─────────────────┴─────────────────┐
       ▼                                   ▼
/recognition/board_pose           /recognition/debug_image
 (PoseStamped, 仅成功帧)            (每帧, 标注结果)
```

### 3.2 板子模型

参数来自 `config/board.yaml`：

| 项 | 值 |
| --- | --- |
| 字典 | `DICT_4X4_50` |
| 方格数 | 6 × 6 |
| 格长 | 0.150 m |
| 码边长 | 0.120 m |
| 标记 ID | 0–17（OpenCV 默认连续 ID） |

6×6 方格对应 **5×5 = 25 个内角点**。`cv::aruco::CharucoBoard::create()` 会同时生成：

- `chessboardCorners`：25 个内角点的 3D 坐标（单位米）
- `nearestMarkerCorners`：每个内角点被哪几个码包围，供插值使用

> OpenCV 4.5.4 的 `charuco.hpp` 只提供 `create(int squaresX, int squaresY, float squareLength, float markerLength, Ptr<Dictionary>)` 这一重载，没有 `cv::Size` 版本。

### 3.3 板坐标系与板中心

`chessboardCorners` 的原点在**左上角第一个内角点**，坐标范围 `[0, 0.6] × [0, 0.6]`（4 个间隔 × 0.15 m），不是板中心。

内角点网格在板内**对称内缩**，其几何中心恰好等于板中心：

```
board_center = ( chessboardCorners.front() + chessboardCorners.back() ) / 2
             = (0.300, 0.300, 0)
```

解算前把每个 3D 点减去 `board_center`，于是 `solvePnP` 直接输出**板中心**的位姿，无需再做 R·t 的复合变换。

**板坐标轴方向（右手系）**：

| 轴 | 方向 | 说明 |
| --- | --- | --- |
| X | 板面向右 | 沿标记 ID 增大的方向 |
| Y | 板面向上 | 沿标记 ID 减小的方向 |
| Z | 垂直板面向外 | 指向板的正前方（观察者一侧） |

该结论可由输出的旋转矩阵验证。某一帧的实测 R（列向量即三个轴在相机系下的方向）：

```
        X_board  Y_board  Z_board
R = [   0.888    0.268   -0.374 ]   ← 相机 X（向右）
     [   0.038   -0.853   -0.521 ]   ← 相机 Y（向下）
     [  -0.459    0.449   -0.767 ]   ← 相机 Z（向前）
```

`Y_board` 的相机 Y 分量为负（向上），`Z_board` 的相机 Z 分量为负（朝向相机），与上表一致。

### 3.4 位姿解算

```cpp
cv::solvePnP(object_points, charuco_corners, K, D, rvec, tvec,
             false, cv::SOLVEPNP_ITERATIVE);
```

- `object_points[i] = board_->chessboardCorners[charuco_ids[i]] - board_center_`
- 输出 `rvec`（旋转向量）与 `tvec`（板中心在相机系下的位置，单位米）
- 用 `cv::Rodrigues` 转旋转矩阵，再转四元数（未引入 tf2，见 `quaternion_from_rvec`），并做归一化

位姿消息的 `header` 直接沿用输入图像的时间戳与 `frame_id`（`camera_frame`）。

### 3.5 状态消息与 STALE 机制

`/recognition/board_observation` 每帧发布一次，两条发布路径：

| 触发 | header.stamp | tag_ids | pose_valid | input_stale |
| --- | --- | --- | --- | --- |
| 收到图像 | 图像时间戳 | 本帧检出的 ID | 本帧是否解算成功 | false |
| 图像超时 | 当前 ROS 时间 | 空 | false | true |

超时检测由独立的 200 ms 定时器完成（图像回调断掉后，只有定时器能发现）。阈值由参数 `input_timeout` 控制，默认 1.0 s。

**`last_pose` / `last_pose_stamp` 只在解算成功时更新**，失败帧不刷新，因此 `pose_age_sec` 能真实反映「距离上次成功过了多久」。实测一例：

```
last_pose_stamp = 1796701589.958
header.stamp    = 1796701603.929
pose_age_sec    = 13.971        （= 1603.929 - 1589.958）
```

解算失败的帧会在调试图上用橙色标出 `STALE x.x s`，并用橙色四边形画出板子最后一次被看到的位置。
下图为故障注入测试（画面中无板）的结果：

![STALE 兜底](docs/debug_stale.jpg)

（讲真我不知道这个图是怎么来的，当时搞完那个识别失败写stale那部分之后我跑了一遍想着找一找，然后跑了200张图没有符合条件的（识别失败的）
，然后我就把这个扔给ai问怎么办，然后ai给我扔了一个不知道从哪来的视频让我跑，然后跑完就这样了）

qwq

### 3.6 QoS 选择

| 话题 | QoS | 原因 |
| --- | --- | --- |
| `/camera/front/capture` | SensorData（BEST_EFFORT） | 必须与回放端匹配，否则一条都收不到 |
| `/camera/front/camera_info` | SensorData（BEST_EFFORT） | 同上 |
| `/recognition/debug_image` | SensorData（BEST_EFFORT） | 图像类话题，允许丢帧 |
| `/recognition/board_pose` | 默认（RELIABLE） | 低频状态量；BEST_EFFORT 发布端与默认订阅端不兼容 |
| `/recognition/board_observation` | 默认（RELIABLE） | 同上 |

---

## 4. 编译与启动

```bash
cd ~/HEU-apriltag
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build
source install/setup.bash
```

### 4.1 回放模式（日常调试）

```bash
ros2 launch charuco_pose source.launch.py source:=video \
  video_path:="$PWD/media/Video_20261122192405053.avi" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml"
```

该命令会同时启动回放节点与识别节点。

### 4.2 现场模式（现场验收）

```bash
ros2 launch charuco_pose source.launch.py source:=live
```

只启动识别节点，直接订阅相机发布的 `/camera/front/capture` 与
`/camera/front/camera_info`。**两种模式共用同一份识别代码。**

### 4.3 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `board_config` | 包内 `share/charuco_pose/config/board.yaml` | 板子参数路径 |
| `input_timeout` | `1.0` | 输入超时阈值（秒） |
| `dump_every_n` | `0` | 每 N 帧保存一张调试图，0 为关闭 |
| `dump_dir` | `/tmp/charuco_debug` | 调试图保存目录 |

---

## 5. 话题

| 方向 | 话题 | 类型 | 说明 |
| --- | --- | --- | --- |
| 订阅 | `/camera/front/capture` | `sensor_msgs/msg/Image` | bgr8 图像 |
| 订阅 | `/camera/front/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参 |
| 发布 | `/recognition/board_pose` | `geometry_msgs/msg/PoseStamped` | 板中心位姿，仅成功帧 |
| 发布 | `/recognition/debug_image` | `sensor_msgs/msg/Image` | 调试图，每帧 |
| 发布 | `/recognition/board_observation` | `interfaces/msg/BoardObservation` | 识别状态，每帧 |

> `board_observation` 的话题名由实现方确定，题目未指定。

调试图内容：绿色边框 + 蓝色 ID（标记）、蓝色小方块（内角点）、红/绿/蓝箭头（板 X/Y/Z 轴）、左上角检出数与板中心坐标（米）。

---

## 6. 测试结果

测试素材：`Video_20261122192405053.avi`（1440×1080，1944 帧，98.95 fps），标定文件 `config/DA3113952.yaml`。

| 指标 | 结果 |
| --- | --- |
| 标记检出 | 正面 18/18；倾斜或局部遮挡时 16–18 个 |
| 内角点插值 | 25/25 |
| 板中心距离 | 3.0–3.7 m（随相机与板的相对位置变化） |
| 平移分量 | \|x\|、\|y\| 均小于 0.2 m，与画面中板的位置一致 |
| 位姿发布频率 | 约 79 Hz（图像输入约 90 Hz，追不上时丢帧） |
| 状态消息 | 每帧一条；断流 1 s 后 `input_stale=true`，恢复后自动置回 `false` |
| 故障注入（无板画面） | `tag_ids=[]`、`pose_valid=false`；调试图显示 `STALE` 与上次位姿的板框；恢复后自动恢复 |

位姿数值的自洽性验证：以 `z = 3.428 m` 反算板中心的像素坐标，

```
u = cx + fx·x/z ≈ 662,  v = cy + fy·y/z ≈ 515
```

与调试图中板中心的实际位置吻合，说明内参、板尺寸、中心偏移三者一致。

---

## 7. 参考

- OpenCV `aruco` / `charuco` 模块文档（4.5.4）
- ROS2 Humble `cv_bridge`、`image_transport` 文档
