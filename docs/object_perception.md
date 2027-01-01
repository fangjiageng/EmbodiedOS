# Task 14 · 从一帧 RGB-D 找到红色方块和两个 TCP

![混合场景的实测结果。编号 0 为贴片，编号 1 为红色方块](../data/examples/task14/mixed/overlay.png)

先看图右下角。红色贴片也有完整轮廓，直接按颜色选会得到两个答案。程序在编号 0 的深度里找不到高出桌面 60 mm 的顶面，所以保留编号 1。后方的蓝块没有通过红色筛选。白色十字是二维质心，黄色圆圈是三维中心投影，浅蓝线框来自估计的立方体。

## 1. 从已保存的实测帧开始

从仓库根目录运行。使用 Ubuntu 24.04 系统 Python，首次构建见第 5 节。离线检查不建立 ROS 节点。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
ex=data/examples/task14
root=data/runs/task14
mkdir -p "$root"
ros2 run embodied_perception objects inspect "$ex"/mixed/*.npz --out "$root/demo" > "$root/demo.jsonl"
ros2 run embodied_perception objects inspect "$ex"/pair/*.npz
ros2 run embodied_perception objects inspect "$ex"/*/*.npz > "$root/offline.jsonl"
```

`inspect` 和 `watch` 每行输出一份 JSON，正常拒绝也属于完成了一次检测。批量输入时逐文件处理，文件名只用来校验快照身份。第一条结果的 `observation_id` 等于 `frame_key`，例如 `3506c472f839-165800000000`。可按下面的方法查看结果。

```bash
python3 -m json.tool "$root/demo.jsonl"
find "$root/demo" -name overlay.png
ros2 run embodied_perception camera query "$ex"/mixed/*.npz 264 204 --radius 0
```

### 输入与输出的边界

```mermaid
flowchart LR
  A["场景夹具<br/>实验布局和物理模型"] --> G["Gazebo 前桌"]
  G --> S["RGB / 深度 / CameraInfo<br/>时钟与腕部 TF"]
  S --> F["Reader → Frame"]
  P["静态先验<br/>桌面、尺寸、观察范围、工具几何"] --> D["detect"]
  F --> D
  D --> R["结构化结果、叠加图和短时标记"]
  G --> T["评测端<br/>真实物体和基座位姿"]
  T --> E["独立匹配与评分"]
  R --> E
```

- [布局](../ros2_ws/src/embodied_simulation/config/vision.yaml)供[夹具](../scripts/object_bench.py)和评分使用。专用 `vision_lab:=true` 仅修改启动前的世界副本，在原前桌移除默认橙色方块和圆柱，保留托盘。工作台命名为 `vision_workbench` 以核对场景。每次换位先检查空闲、撤权、停车、关节和健康状态。方块使用原质量、惯量和碰撞盒，从台面上方 5 mm 释放。红色材质和测试干扰物由夹具生成。
- 感知模块使用 [Task 13](camera_geometry.md) 的 `Reader`。RGB、轴深及 CameraInfo 时间戳必须相同，队列最多 8 组。同一帧保存 `wrist_optical_frame` 到 `arm_base_link` 的同刻 TF。相机标定标识为 `da5e910ca20dcdd9`。仅支持已验证的同光心、原生 640×480、无畸变、腕部观察位。入参为 rgb8，编码不符由 [Task 08](sensors.md) 的 inspect 拒绝。实际深度为 32FC1 米制轴深，非视线斜距。
- 感知不读 Gazebo 位姿、目标 TF、规划场景、脚本布局、真值文件或 Task 12 的 start。每个正式场景都由新进程执行相同的 watch 命令。评测端只在采集后落盘参考。另在完全关闭评测器时运行持续订阅。实测节点图见本机 `data/runs/task14/graph`，只有六个观测订阅，业务发布只有 `/camera/red_cube`。没有服务客户端和 Action 客户端。`disabled` 和 `disabled_after` 记录了前后 IDLE、已停车、许可关闭。
- [评测脚本](../scripts/object_evaluate.py)核对每帧身份，使用独立物理中心与投影框。未把误差传回算法。与感知共享采集时刻、仿真世界和相机投影参数，二维投影不构成独立的相机标定。

## 2. 同一帧经过了什么

以混合场景的 165.800 s 帧为例。全部像素沿用原图列 u、行 v，数组按 [v,u] 访问。每张图都能通过第 1 节的命令重建。

| RGB 原图 | 红色并集 | 开闭运算后 |
|---|---|---|
| ![RGB](../data/examples/task14/mixed/rgb.png) | ![原掩膜](../data/examples/task14/mixed/raw.png) | ![处理后](../data/examples/task14/mixed/clean.png) |
| 内缩区域 | 深度有效区域 | 通过高度检查的顶面 |
| ![内缩](../data/examples/task14/mixed/inner.png) | ![有效](../data/examples/task14/mixed/valid.png) | ![顶面](../data/examples/task14/mixed/top.png) |

**颜色。** 先用 `COLOR_RGB2HSV`。H 表示色相，S 表示饱和度，V 表示明度。OpenCV 标准 8 位色相值绕回零点。四个开发场景包括中心、边缘、暗红、设有镜面反射材质的方块和非目标红色物体。实际前侧常见 HSV=(1,233,92)，明亮顶面约 (2,217,208)，暗红区域为 (177,224,66)，另见 (175,242,96)。桌面主色约 (15,112,184)。因此取 H 在 [0,9] 或 [171,179]，S≥150、V≥45。此帧[低端掩膜](../data/examples/task14/mixed/low.png)有 18915 个像素，[高端掩膜](../data/examples/task14/mixed/high.png)为空。高端分支在暗红开发图和单测中有实际命中。原理见 [OpenCV 颜色转换](https://docs.opencv.org/4.x/df/d9d/tutorial_py_colorspaces.html)。

**连通域。** 3×3 开运算先去孤立噪声，闭运算填小孔，剩下 18913 像素。闭运算可能连接相邻物体，所以实际深度采样与原始掩膜取交集，再侵蚀一圈。只将 180 px² 作为降噪下限，所有外轮廓都记录编号和原因。更近的物体会占更多像素，投影尺度约为 f/Z，平行面面积随它的平方变化。倾斜视角下还会看见侧面。真实 P02 包围框为 158×153，P01 为 102×124，二者边长都为 60 mm。参见 [OpenCV 形态学](https://docs.opencv.org/4.x/d9/d61/tutorial_py_morphological_ops.html)。

**从深度筛顶面。** 两个红色区域共 18097 个有效内部像素。编号 1 有 12488 个内部点，全部有效。排除非有限、量程 [0.05,8] m 外的数据。有效率低于 96% 直接拒绝，过多样本低于桌面或高于方块也拒绝。对每个像素用自己的 Z 反投影，复用同一份变换。批量结果已对照单点 `locate_pixel(..., radius=0)`。桌面局部点 p₀ 的基座高度是 165 mm，单位法向 n=(0,0,1)。基座点 p 的有符号高度为 `h = n · (p − p₀)`。只有 |h−60 mm|≤1.3 mm 的样本进入顶面集合。侧面与顶面不共用一次深度中位数。

**恢复边界。** 本帧 4474 个可靠顶面样本，实测高度中位数 60.246 mm，MAD 0.009 mm，拟合倾角 0.181°。使用原始掩膜内符合高度条件的点，沿桌轴取 0.5% 和 99.5% 分位边界，跨度 59.192×59.502 mm。内缩区负责检查覆盖，直接用它量尺寸会缩小物体。10×10 网格占用率为 100%，外侧 8 px 环形区域有 84.46% 深度落在桌面高度 ±2 mm 内。投影八角得到的轮廓 IoU 为 0.979。实际开口方向来自桌轴先验，最小外接矩形只检验相对最近 90° 对称方向是否偏出 2°。被遮挡、倾斜、粘连或形状不符时拒绝。

阈值集中在 [Settings](../ros2_ws/src/embodied_perception/embodied_perception/cube.py)。这组值来自无传感器噪声的固定观察位。仅改变灯光材质无法覆盖强反光、复杂纹理或真机噪声。

## 3. 物体中心到 TCP 的实数计算

下面各行来自上面同一帧，三维值均为 B=`arm_base_link` 下的 mm。K 是相机光学系，O 是方块中心系，G 是 `grasp_frame`。`T_A_B` 把 B 系的点变换到 A 系。矩阵乘法右侧先作用。

| 量 | 数值 | 来源 |
|---|---|---|
| 二维质心 | (266.199,203.982) px | 轮廓矩，仅用于显示 |
| 框中心取深度 | (624.166,32.435,212.358) | (264,204) 实际看到的前侧表面 |
| 顶面代表样本 | (653.302,32.275,225.249) | 靠近顶面中心的真实深度点 |
| 顶面中心 | (653.758,32.190,225.246) | 平面内稳健边界中点和实测顶面高度 |
| 物体中心 | (653.758,32.190,195.246) | 沿法向减去半边长 30 mm |
| 抓取 TCP | (653.758,32.190,209.246) | 物体中心上方 14 mm |
| 预抓 TCP | (653.758,32.190,269.246) | 从抓取 TCP 再沿法向升高 60 mm |
| 物体物理参考 | (654.000,32.000,195.000) | 由独立评测端读取 |

图像观测提供顶面位置。使用已知边长 a 和桌面法向 n，得到 `p_obj = p_top − (a/2)n`。框中心的表面点若直接作物体中心，误差 34.519 mm。顶面估计与真实顶面中心相差 0.394 mm，物体中心与对应物理参考也相差 0.394 mm。保留了 0.246 mm 的高度残差。

`T_B_G = T_B_O @ T_O_G`。[共用工具函数](../ros2_ws/src/embodied_tools/embodied_tools/kinematics.py)与 [Task 12 Recipe](../ros2_ws/src/embodied_tools/embodied_tools/pick_path.py) 使用同一 `grasp_offset`，T_O_G 的平移为 (0,0,14) mm，旋转为 Rz(−π/2) Ry(π/2)。俯抓四元数 xyzw=(0.5,0.5,−0.5,0.5)，工具 +X 朝下，工具 +Y 沿基座 +X。预抓旋转不变，接近方向 −n。两指各移动净开口的一半，TCP 定义在两指垫之间，开合不改变中心。法兰至 TCP 的 77.5 mm 已由 [Task 09](arm_kinematics.md) 的链定义，不能再扣一次。

### 几何预算

- 净开口 W=76 mm，轴对齐的单侧余量 (76−60)/2=8 mm。允许最多 2° 偏角时，最坏投影宽度为 60(cos 2°+sin 2°)=62.057 mm，可用单侧余量 6.971 mm。
- 闭合单位方向 g=(1,0,0)。四个独立开发场景中最大 |g·误差| 为 0.591 mm，加上 [Task 13](camera_geometry.md) 的标称外参和像素尺度不确定性，取保守视觉预算 2.5 mm。沿用 Task 12 规划 FK 容差 0.5 mm，分配底盘漂移 1 mm 和额外间隙 2 mm。共 6 mm，小于 6.971 mm。当前样本实测闭合方向误差 0.242 mm，只用于离线核对。
- [Task 12](pick_and_place.md) 已保存的五轮 CLOSE 阶段共 205 组关节样本，用 Model.pose 重算的静止 TCP 对设计中心的差均小于 0.001 mm，见本机 `tracking`。该数据属于侧桌接触位，0.5 mm 是预算。前桌的动态跟踪、实际停靠漂移和可达性尚无证明。
- 指垫长 75 mm，宽 26 mm，单指厚 12 mm。理想指尖净空 30+14−37.5=6.5 mm。本帧预测 6.746 mm，要求大于竖直预算 2+0.5+1=3.5 mm。与方块的竖向重叠 53.5 mm，指垫宽度方向每侧还余 17 mm。张开外半宽 50 mm。按前桌 x∈[440,980]、|y|≤550 mm 和托盘靠近中央的保守界 y≥200 mm，张开指垫与固定边界最小余量为 136.78 mm。预抓点更高，垂直接近段平面投影相同。
- 前桌远于原侧桌抓放区域。`geometry_ok` 仅表示视觉和末端静态几何条件满足。**前桌实际抓取余量未验证**。没有检查其他物体、机械臂各连杆或运动扫掠碰撞，所有结果均为 `executable=false`。

![RViz 实际窗口。透明方块、几何轮廓、白色表面样本、黄色中心、青色预抓与接近箭头、TCP 三轴](../data/examples/task14/rviz.png)

RViz 实测图为 P01。白点是顶面样本，黄点为中心，青色从预抓指向 TCP，红绿蓝三轴交点为抓取 TCP。线框来自三维模型。离线只发布历史标记，无 TF 节点时会有 Global Status Warn。固定帧与标记同为 arm_base_link。在线与历史使用不同命名空间，拒绝和退出只删除本模块的 9 个 ID。历史图例不参与控制。

## 4. 冻结评测

[机器可读结果](../data/examples/task14/results.json)记录每个场景的五个观测 ID、独立参考、候选、误差和拒绝原因。每个同名目录保留首帧 NPZ。开发集 dev、dev_edge、dev_far、dev_dark 与 23 个正式布局分开。固定 front-v1、front-cube-v1、观察姿态 observe、250 ms 有效期和 IoU≥0.5 匹配，现场冻结清单为 `data/runs/task14/frozen.sha256`。正式评测使用的检测源码备份见 `frozen_source`。后续修改限于格式、退出信号处理和复核工具。归档测试重新运行全部首帧，检查结果、位置和两处 TCP。

每次创建物体后至少等待 1 s，再检查四次机器人状态。等待新进程的首个完整观测最多 12 s，首帧用于主试验，后四帧用于状态一致性和相对首帧抖动。未成组的开机消息另记。所有正常位置的五帧间隔为 66 或 67 ms。未从五帧中挑选误差小的结果。

**物理参考。** 子进程只接收 ROS 观测。父进程订阅 Gazebo `/world/manipulation_lab/pose/info`。脚本从最终 SDF 解析合并后的基座固定边、各碰撞盒及局部中心。用模型世界位姿乘链接相对位姿再乘局部中心。时间戳必须有前后两帧夹住，间隔≤40 ms，两帧矩阵各元素变化≤10⁻⁵，再取更近的一帧。设 W 为世界，则 `T_B_O_ref = inverse(T_W_B) @ T_W_O`。生成命令中的释放高度比落稳高度高 5 mm，直接把命令当参考会造成错误。

**检测口径。** 对无遮挡且可分离的轴对齐红色方块，把物理盒 8 个角独立投影并取完整可见框，按 IoU 做一对一最大总重叠匹配。二维预测取已通过方块几何验证的轮廓框，包括工作区外的完整方块。10 个正常布局加 empty、blue、bar、patch、mixed、pair、outside、gone 共 18 个场景，参考目标 14 个。双块贡献 2 个 TP，任务仍须拒绝。离开画面的 gone 按 0 个可见目标计。遮挡、截断、粘连及不支持姿态单列为拒绝试验，未用不可见的整框计算 IoU。TP=14、FP=0、FN=0，Precision=14/14，Recall=14/14。这里评的是已知规则物体，在此口径之外不推断通用检测能力。

**位置分布。** 从机器人向前看，列从左向右为基座 +Y 至 −Y，远端在上。图示按行分组，精确坐标见下表。

```text
            左          中          右
远端        P07         P09         P08
                                P10
中排        P05         P01         P06
近端        P02         P04         P03
                     腕部相机
```

**十位置主试验。** 估计中心和误差均用 mm。Δ=测量−物理参考。闭合方向误差为 |dx|，法向误差为 |dz|。三项通过表示独立检测、定位、几何候选。最坏单侧空间均为 6.971 mm，扣预算后剩 0.971 mm。

| 位置 | 估计 X/Y/Z | dx | dy | dz | 平面 | 三维 | 框中心直接取深度的三维误差 | 三项通过 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| P01 | 669.715 / 0.316 / 195.255 | -0.285 | 0.316 | 0.255 | 0.425 | 0.496 | 33.900 | 是 |
| P02 | 592.796 / 96.094 / 195.209 | -0.204 | 0.094 | 0.209 | 0.224 | 0.306 | 37.377 | 是 |
| P03 | 592.796 / -95.589 / 195.209 | -0.204 | 0.411 | 0.209 | 0.458 | 0.504 | 37.377 | 是 |
| P04 | 584.881 / 0.250 / 195.204 | -0.119 | 0.250 | 0.204 | 0.277 | 0.344 | 37.281 | 是 |
| P05 | 671.542 / 127.130 / 195.256 | -0.458 | 0.130 | 0.256 | 0.476 | 0.540 | 34.696 | 是 |
| P06 | 671.542 / -126.499 / 195.256 | -0.458 | 0.501 | 0.256 | 0.679 | 0.725 | 34.820 | 是 |
| P07 | 769.973 / 128.203 / 195.315 | -0.026 | 0.203 | 0.315 | 0.205 | 0.376 | 32.898 | 是 |
| P08 | 769.973 / -127.417 / 195.315 | -0.026 | 0.583 | 0.315 | 0.584 | 0.663 | 33.019 | 是 |
| P09 | 792.958 / 0.397 / 195.330 | -0.041 | 0.397 | 0.330 | 0.400 | 0.518 | 32.223 | 是 |
| P10 | 734.149 / -62.478 / 195.295 | -0.851 | 0.522 | 0.294 | 0.999 | 1.041 | 32.704 | 是 |

正确检测、有效定位、通过几何检查各为 10/10。三维距离均值 0.551 mm，RMSE 0.589 mm，最大 1.041 mm，最差 P10，低于冻结上限 3 mm。XYZ 平均带符号误差 (−0.267,+0.341,+0.264) mm。闭合方向最大 0.851 mm，法向最大 0.330 mm。五帧相对首帧抖动最大 <10⁻⁹ mm，来自停稳后的确定性仿真，不能外推到真实传感器。

**换位时对照哪两个像素？** 为了量化轮廓位置，在各布局的正式首帧上分别取检测框和物理投影框的中心。框左上角为 (u,v)，宽高为 (w,h)，中心为 (u+w/2,v+h/2)，均用 px。两中心的欧氏距离只用于评分。这里保留半像素，和第 3 节查询整数像素深度的操作分开。

| 布局 | 检测框中心 / px | 框中心误差 / px | 物体中心误差 / mm | 持续换位时首次新判定的估计帧龄 / ms |
|---|---|---:|---:|---:|
| P01 | (320,192) | 0.207 | 0.496 | 86.45 |
| P02 | (135,262.5) | 0.296 | 0.306 | 34.82 |
| pair | 两个目标 | 不选取 | 不适用 | 214.54 |
| P10 | (407.5,149) | 0.202 | 1.041 | 21.64 |
| gone | 无目标 | 不适用 | 不适用 | 57.00 |

前三个数值列可用 results.json 的 bbox、boxes 和 distance_mm 复算。最右列来自关闭评测器后的另一轮持续观测，计时从新图像采集开始，不包括夹具换位时间。

| 对照场景 | 应选 | 实测判定 | 误接受 / 误拒绝 |
|---|---|---|---|
| empty、blue、gone | 无 | NO_RED，3/3 | 0 / 0 |
| patch | 无 | HEIGHT_OR_OCCLUSION | 0 / 0 |
| bar | 无 | SIZE_MERGED_OR_OCCLUDED | 0 / 0 |
| mixed | 唯一红色方块 | GEOMETRY_ONLY，排除贴片和蓝块 | 0 / 0 |
| pair | 拒绝二选一 | AMBIGUOUS，2 个合格目标 | 0 / 0 |
| touching | 拒绝粘连 | SIZE_MERGED_OR_OCCLUDED | 0 / 0 |
| partial、severe | 拒绝遮挡 | 分别为 SIZE_MERGED_OR_OCCLUDED、HEIGHT_OR_OCCLUSION | 0 / 0 |
| rotated | 拒绝 25° 航向 | UNSUPPORTED_ORIENTATION | 0 / 0 |
| outside | 拒绝工作区外点 | OUTSIDE_WORKSPACE | 0 / 0 |
| clipped | 拒绝出画 | TRUNCATED | 0 / 0 |

共 12/12 正确拒绝，额外 1/1 正确选取，未误选。拒绝状态描述证据不足的类型，不声称从不完整像素唯一辨认遮挡物的真实类别。

| 双目标，均定位但不选取 | 遮挡，不补全剩余方块 |
|---|---|
| ![双目标](../data/examples/task14/pair/overlay.png) | ![遮挡](../data/examples/task14/partial/overlay.png) |

### 运行代价与失效

Ubuntu 24.04.4 WSL2，i9-13980HX，Jazzy，Harmonic 8.15.0，ros_gz_bridge 1.0.25，OpenCV 4.6.0，cv_bridge 4.1.0，tf2 0.36.23，rosbag2 0.26.11。系统 Python 3.12，OpenBLAS 单线程。沿用 Task 13 的步幅及字节序转换，未再经过 cv_bridge 重采样。

- 23 个五帧短窗口共 115 帧，仿真时间观测频率 15.003 Hz，窗口内无缺帧间隔。首末输出的墙钟差算得 15.78 Hz，短窗口受队列释放影响。算法耗时中位数/P95/最大为 6.45/12.48/17.89 ms。接收端估计帧龄为 37.33/63.47/94.14 ms，用最近一次仿真时间减采集时间再加算法墙钟耗时，未包括保存 PNG、磁盘、后续规划延迟。`finished_wall_ns` 和 `stamp_ns` 属不同时间源。23 次冷启动累计 `dropped=150`，包含没有时钟时的单通道消息及丢弃的配对组，不能当作 150 张丢失图像。启动中记录的 TF 和来源拒绝见 events。无主试验超时。
- 另做 78.75 s 墙钟的持续换位和录制，1011 帧有时间戳，实测 12.83 Hz，耗时中位数/P95 为 6.92/12.87 ms，帧龄 54.54/239.67 ms。最后一帧 dropped=31。记录到 201 次 EXPIRED 撤销、98 次 STALE_FRAME 和 1 次换位期间 DEPTH_CONFLICT。事件数包含先撤销再收到新帧，和物理位置的拒绝率分开统计。完整输出在 `continuous.jsonl`。P01→P02→pair→P10→gone→P01 首次观察对应状态的估计帧龄分别为 86.45、34.82、214.54、21.64、57.00、104.13 ms。没有跨帧平均，创建和移除之间曾返回 NO_RED。
- 另在确认已撤权并停车后实际暂停 Gazebo。最后输出到 EXPIRED 间隔约 191 ms，随后返回 STALE_FRAME 与 CLOCK_PAUSED。250 ms 从观测时间计，并用墙钟限制暂停后的残留。未重启真机或向运动系统注入故障。暂停关闭整机时已有 robot_api 经 Launch 等待 17 s 后收到 SIGTERM 才结束。持续检测器另一次收到 SIGTERM 曾先关闭上下文，现已改为先清标记再退出，独立终止测试通过。
- 故障注入使用 [test_cube.py](../ros2_ws/src/embodied_perception/test/test_cube.py) 的真实 P02 副本。缺深度及量程异常 5/5、前后景混合 1/1、时间错配、内参变化、标定模式变化、缺 TF、分辨率变化各 1/1 均拒绝。另测旧 ID、超时、时间回跳、会话重启和回放消费隔离。重置为测试注入，实际暂停与正常回放另计。

## 5. 在本机复现

### 终端 A · 构建和启动

全量测试自建独立仿真。手动实验应在它结束后启动，避免抢占渲染与调度资源。

```bash
scripts/setup_env.sh
scripts/build.sh
scripts/test.sh
```

现场 A、B、C 各从仓库根目录加载以下命令。开发使用域 116，正式实验使用 222，回放使用 223，离线 RViz 使用 224。只用自己确认空闲的域和对应分区。

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID=222
export GZ_PARTITION=eos14_$ROS_DOMAIN_ID
root=data/runs/task14
ex=data/examples/task14
mkdir -p "$root"
```

A 中确认下面两条检查均为空，再启动。保持终端运行。该模式与 pick_layout、calibration、MoveIt 和 replay 互斥。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
ros2 launch embodied_bringup bringup.launch.py world:=manipulation_lab vision_lab:=true
```

### 终端 B · 单独进入观察位

**只有这个小节涉及运动许可和机械臂运动。** 确认独占的空前桌、默认出生点、零位、控制器就绪、健康正常、base_stopped=true、enabled=false、IDLE。Task 09 的已命名关节路径使用原实验室净空检查，前桌原有活动物此时已移去。布置方块后不再请求任何运动。

```bash
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
```

[受管操作命令](camera_geometry.md#路径二--重新采集)与 Task 13 相同。以下等价 CLI 中每段都要检查 success 和 stop_confirmed。首次尝试许可返回 BASE_MOVING，未执行动作。正式运行在独立 rclpy 客户端中等到连续 10 条健康停稳且禁用的状态，复用同样的 SetBool 与 MoveToPreset，先 stowed 再 observe，确认两次成功停止，最后撤权。保留 `observe.log`。拒绝、感知断流或提前终止后先核查状态，不要盲目重发。

```bash
(
  set -e -o pipefail
  trap "ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: false}'" EXIT
  ros2 service call /robot/set_enabled std_srvs/srv/SetBool '{data: true}' | grep 'success=True'
  ros2 run embodied_tools preset_client stowed | grep 'success=True.*stop_confirmed=True'
  ros2 run embodied_tools preset_client observe | grep 'success=True.*stop_confirmed=True'
)
ros2 topic echo /robot/state embodied_interfaces/msg/RobotState --once
```

### B 布置实验，C 只读观察

B 先放 P01，等输出 ready。夹具不用 MoveIt，也不改变许可。C 在整个换位过程中保留同一个检测进程。

```bash
# B
python3 scripts/object_bench.py P01
```

```bash
# C
ros2 run embodied_perception objects watch --timeout 8
```

```bash
# B，每次等待状态变化后再执行下一条
ros2 node info --no-daemon --spin-time 3 --include-hidden /red_cube_reader
python3 scripts/object_bench.py P02
python3 scripts/object_bench.py mixed
python3 scripts/object_bench.py pair
python3 scripts/object_bench.py partial
python3 scripts/object_bench.py gone
```

C 用 Ctrl+C 退出。需要保存完整快照和中间图时使用有限帧数。`--count` 限制送入检测的观测次数，过期拒绝没有可复用快照。批量评测使用新目录，脚本会为每个布局独立启动检测器。开发和正式目录分开。

```bash
# B
python3 scripts/object_bench.py P01
ros2 run embodied_perception objects watch --count 5 --out "$root/single"
run=$(mktemp -d "$root/run-XXXXXXXX")
python3 scripts/object_bench.py development --out "$run/train"
python3 scripts/object_bench.py validation --out "$run/v1"
python3 scripts/object_evaluate.py "$run/v1"
```

本机原始结果根目录为 `data/runs/task14/v1`。`<布局>/stream.jsonl` 保留每次输出，包括发现期间的拒绝。`reference.json` 按观测 ID 保存独立参考和夹住采集时刻的两个时间戳。`frames/<ID>/` 保存快照、原图、掩膜、叠加图和结果。若某次运行中断，保留已有目录，在新目录重跑同一清单。

### RViz

现场可单独运行下述 RViz 命令。离线演示在两个终端同时使用域 224、GZ_PARTITION=eos14_224 和第 5 节的其他环境，先运行 RViz，另一终端再显示历史帧。关闭窗口或 Ctrl+C 退出。

```bash
rviz2 -d ros2_ws/src/embodied_bringup/config/objects.rviz
```

```bash
ros2 run embodied_perception objects inspect "$ex"/P01/*.npz --markers 10
```

### 录制和独立回放

B 在相机仿真运行且确认停稳、禁用时依次布置、录制。每个位置各用一个目录。录制与正式评分分开，避免把换位中的帧当成落稳样本。

```bash
bags=$(mktemp -d "$root/bags-XXXXXXXX")
for name in P01 P02 pair; do
  python3 scripts/object_bench.py "$name" || break
  ros2 run embodied_bringup observation_bag record "$bags/$name" --seconds 9 || break
done
echo "$bags"
```

停掉 C 的检测器，A 用 Ctrl+C 关闭本次 Gazebo，等待控制器和服务端完全退出。B 保留刚才的 bags 变量，或用 `bags="$root/bags"` 指向本机已有记录。确认现场两个检查均为空再换域。只运行下面的监听器和播放器，禁用额外 /clock、robot_state_publisher 和所有运动服务端。

```bash
ros2 node list --no-daemon --spin-time 2
gz topic -l
(
  set -e
  export ROS_DOMAIN_ID=223 GZ_PARTITION=eos14_223
  replay=$(mktemp -d "$root/replay-XXXXXXXX")
  for name in P01 P02 pair; do
    test -z "$(ros2 node list --no-daemon --spin-time 2)$(gz topic -l)"
    ros2 run embodied_perception objects watch --timeout 32 --count 5 \
      --out "$replay/$name" > "$replay/$name.jsonl" &
    reader=$!
    ros2 run embodied_bringup observation_bag play --rate .5 "$bags/$name"/embodied_*
    wait "$reader"
  done
)
```

本机三包实测均通过 Task 08 的 11 话题白名单、唯一时钟、落盘计数和晚加入静态 TF 检查。P02 和 pair 录制端各报告 1 条传输丢失。回放对账只覆盖实际写入的消息。存储的 RGB/深度数量依次为 91/91、118/119、78/78。bag 中没有旧检测结果。新进程重算头五次观测，P01 有 5 份几何结果，P02 有 3 份，另 2 次超时拒绝，pair 有 5 份歧义。共 13 个有效计算，其中能与连续检测的在线同戳输出匹配 12 个，组件、判定和候选全部相同。另一个双块时刻缺同戳在线记录，未记作复现通过。回放标识为 replay，不能通过 current 获取现场候选。MCAP 放在忽略目录。

## 6. 现象和排障

下面使用第 1 节的 ex、root 变量。`out` 指向本次生成的调试目录。

```bash
out="$root/demo/3506c472f839-165800000000"
```

| 现象 | 第一条命令 | 关键证据 | 可能原因 | 复验 |
|---|---|---|---|---|
| 红色漏检 | `ls "$out"` | low、high、raw | 暗面 V 过低或遗漏高端 H | 用暗红开发场景检查两段 H，调参另建批次 |
| 红蓝颠倒 | `ros2 topic echo /camera/image_raw --once --no-arr` | encoding 与 rgb.png | 将 rgb8 当 bgr8 转 HSV | 重跑 test_hue_and_morphology |
| 两个目标粘连 | `ros2 run embodied_perception objects inspect "$ex"/touching/*.npz` | span、原掩膜和清理后轮廓 | 接触或闭运算连通 | 确认拒绝，再查 pair 应有两个匹配 |
| 深度跳到背景 | `python3 -m json.tool "$out/result.json"` | fraction、top_samples、max_height | 空洞或边缘跨面 | 对照 inner、valid 和 top，跑故障测试 |
| 边缘定位偏移 | `ros2 run embodied_perception objects inspect "$ex"/P02/*.npz` | projected、coverage、silhouette_iou | 裁剪、配准或顶面缺失 | 对照 P02 与 clipped，后者必须拒绝 |
| 物体中心悬空 | `ros2 run embodied_perception objects inspect "$ex"/patch/*.npz` | height_residual、support | 沿光轴减半高或桌面高度错误 | 核对基座 Z 和实际桌面环带 |
| TCP 偏移重复 | `python3 -m json.tool "$out/result.json"` | object、grasp、pre | 再次叠加法兰至 TCP 的 77.5 mm | 验证两段高度增量为 +14、+60 mm |
| 目标消失仍有标记 | `ros2 topic info /camera/red_cube -v` | 发布端、命名空间、DELETE | 另有历史显示进程或旧帧超期 | 关闭历史显示，现场切至 gone，检查 EXPIRED |
| 回放仍见旧结果 | `ros2 topic info /clock -v` | 唯一时钟、source、frame_key | 混入实时发布端或复用了旧快照 | 退出原节点，换空域按上节从头回放 |

## 7. 复查证据

```bash
python3 -m pytest -q ros2_ws/src/embodied_perception/test ros2_ws/src/embodied_bringup/test/test_pick.py
python3 scripts/object_evaluate.py "$root/v1"
```

第二条依赖本机完整试验目录。其他机器可用仓库随附的 23 个首帧和 `test_frozen_first_decisions` 核验首帧判定与定位，不会把它们当成新采集的五帧序列。以下日志均相对本机的 `data/runs/task14/`。未运行远端 CI。

| 实验 | 状态 | 命令和证据 |
|---|---|---|
| E1 | PASS | `objects inspect`，第 2 节 mixed 原图、掩膜和编号 |
| E2 | PASS | `camera query`、`objects inspect`，第 3 节和 results.json 的 box_error_mm、top_error_mm |
| E3 | PASS | `objects watch` 加夹具换位，continuous.jsonl 和 stream_compare.log |
| E4 | PASS | `object_bench.py validation`，第 4 节 controls |
| E5 | PASS | pytest 注入、现场 timeout.jsonl、三个 play_*.log 和 replay_*.jsonl，回放限前述有效样本 |
| E6 | PASS | `object_evaluate.py`，positions 与 summary，全 10 个位置 |

| 验收 | 状态 | 命令和证据 |
|---|---|---|
| A01 | PASS | 第 1 节 camera query，第 3 节工具链，base.log、sample13、tracking |
| A02 | PASS | 独立 watch 的 graph 和 continuous.jsonl，独立子进程首次判定 |
| A03 | PASS | inspect、mixed/*.png、test_hue_and_morphology |
| A04 | PASS | inspect、pair 和 mixed 同一算法，controls |
| A05 | PASS | pytest 的 test_invalid_depth_and_occlusion 和 Task 13 帧测试 |
| A06 | PASS | object_evaluate.py、v1/*/reference.json 与第 4 节逐点表 |
| A07 | PASS | test_center_and_gripper、checks 与第 3 节静态预算，运动未检查 |
| A08 | PASS | inspect、demo.log 和第 8 节消费接口 |
| A09 | PASS | 持续 watch、暂停、test_frame_identity_and_freshness、test_timeout_and_reset |
| A10 | PASS | inspect 批处理 23 帧、rviz2、rviz.png、clear.png 和 offline.jsonl |
| A11 | PASS | validation 和 object_evaluate.py，10 个位置、50 帧 |
| A12 | PASS | 第 4 节的 12 个拒绝布局、1 个混合正例和 pytest 注入 |
| A13 | PASS | observation_bag play、playback.log、stream_compare.log |
| A14 | PASS | ros2 node info --include-hidden，graph、disabled、disabled_after |
| A15 | PASS | 传感器场景、相机查询和已知坐标预览兼容，见下方回归记录 |
| A16 | PASS | 本文命令、六组实验、附带实测样本及下游示例 |

### 回归记录

- **PASS**　依赖检查、9 包构建、感知与抓放测试合计 41 项通过，见 `setup_final.log`、`build_final.log`、`verify.log`。第 1 节单点查询返回 `ok=true`，见 `final_query.log`。批量重算输出 23 行，见 `final_batch.jsonl`。
- **FAIL**　首次 `scripts/test.sh` 中，传感器场景、抓放和跨语言通信测试通过，但 `planning_scene[recovery]` 在重启 move_group 后请求同步时被拒绝，返回 `DATA_STALE`。同一次失败分别计入 pytest 和 CTest，见 `regression.log`。仅凭这次日志无法确定数据变旧的根因。
- **PASS**　原配置单独复测规划场景，comparison 和 recovery 均通过，见 `planning_scene_recheck.log`。未改同步逻辑、测试或时限。单独运行 CTest 后，`colcon test-result` 仍读到首轮 CTest 汇总中的 1 条失败，见 `summary.log`。未重新跑完整套件，不能据此认定偶发问题已经消除。
- **PASS**　独立运行 Task 12 预览，见 `preview.log`。结果为 `PREVIEW`、`moving=False`、`stopped=True`。物理抓放为 **NOT RUN**。

下列两次复查在加载第 5 节环境后依次运行，各自启动隔离仿真。先确认测试使用的域 101、102 和预览域 221 空闲。第一条包含原有规划场景测试的受管仿真动作。

```bash
(cd ros2_ws/build/embodied_bringup && ctest -V -R '^planning_scene$')
python3 scripts/pick_bench.py preview
```

## 8. Task 15 如何读取

[Observations](../ros2_ws/src/embodied_perception/embodied_perception/objects.py) 是进程内接口，一个 Reader 对应一份状态。每个新帧整体覆盖旧帧，连通域序号只在帧内有效。`target_id` 包含本次观测 ID，不提供跨帧追踪。`color`、`localized`、`geometry_ok`、`executable` 是四个独立阶段。后者在本任务始终为 false。`watch` 发布的标记和存盘结果只用于查看。

以下函数由单线程 ROS 执行器中的定时器调用。先建立 `reader = Reader(node)` 和 `state = Observations()`。外部请求只允许 red_cube。需要在同一进程处理最新结果，不接受过期或其他会话的 ID。

```python
import time
from embodied_perception.frames import Reader
from embodied_perception.objects import Observations


def observe(reader: Reader, state: Observations, target: str = 'red_cube'):
    try:
        frame = reader.read()
    except ValueError as exc:
        state.clear(str(exc))
        return None
    if frame is None:
        reason = state.expire(reader.pairs.now, time.monotonic(), reader.pairs.session)
        if reason:
            state.clear(reason)
        return None
    row, _ = state.update(frame, reader.replay, reader.pairs.now, time.monotonic())
    if row['status'] == 'AMBIGUOUS':
        return None
    if not row['geometry_ok'] or row['count'] != 1 or row['frame_id'] != 'arm_base_link':
        return None
    return state.current(target, row['observation_id'], reader.pairs.now, reader.pairs.session)
```

任何跨回调使用都要带原 ID 再次调用 `current`。目标换位、消失、时钟重置或过期后旧 ID 不再有效。消费者仍须自己检查仿真时钟推进和机器人状态。Task 15 需要先确认前桌可达性或设计新观察布局，实测停车漂移、TCP 跟踪和夹爪净空，同步正式场景，核对物体身份、遮挡、有效期、IK、全轨迹及张开闭合碰撞，走受管许可、停止和接触反馈。这里没有接入抓放 Action。
