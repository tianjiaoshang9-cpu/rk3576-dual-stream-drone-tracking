# 🚀 RK3576 Dual-Stream Zero-Copy Drone Detection & Tracking

![Platform](https://img.shields.io/badge/Platform-RK3576-0078D4)
![Language](https://img.shields.io/badge/Language-C%2B%2B17-00599C)
![Architecture](https://img.shields.io/badge/Architecture-ARM64-555555)
![Model](https://img.shields.io/badge/Model-YOLOv8s%20INT8-6F42C1)
![Inference](https://img.shields.io/badge/Inference-Dual%20NPU%20Zero--Copy-0078D4)
![Streaming](https://img.shields.io/badge/Streaming-epoll%20TCP%20Backpressure-2EA44F)

基于 **Rockchip RK3576**（8核 CPU + 双核 NPU）与 **YOLOv8s（INT8 RKNN）** 开发的端侧双路实时无人机检测、多目标轨迹跟踪与低延迟非阻塞 TCP 推流系统。

系统采用纯 C++17 实现，打通了从 V4L2 `DMA-BUF` 采集、RGA 硬件预处理到双核 NPU 共享内存池的驱动级零拷贝链路，并结合 `epoll` 发送队列水位背压机制，在双路并发工况下实现约 **89.4 FPS** 聚合推理吞吐与 **~31.0 ms** 板端端到端延迟。

---

## ✨ 核心特性与模块状态

| 功能模块 | 底层实现方式 | 当前状态 |
| :--- | :--- | :--- |
| **双路异构视频采集** | `Cam0` V4L2 `DMA-BUF` (`NV12`) + `Vid1` FFmpeg（支持 RKMPP 硬解）并发输入 | ✅ 板端实测 |
| **驱动级共享 DMA 内存池** | `rknn_create_mem` + `rknn_create_mem_from_fd` 双核零拷贝内存映射（14 槽位） | ✅ 板端实测 |
| **RGA 硬件预处理** | 硬件 `imfill` 灰边填充与 Letterbox 缩放直写目标 DMA 缓冲区 | ✅ 板端实测 |
| **双核 NPU 负载均衡** | `GlobalNpuScheduler` 绑定 NPU Core 0/1，单槽位最新帧覆盖防积压 | ✅ 板端实测 |
| **INT8 零拷贝推理与解码** | `rknn_set_io_mem` 原生 `NC1HWC2`/`NCHW` 输出直读，量化域阈值剪枝与 DFL 解码 | ✅ 板端实测 |
| **轻量级多目标跟踪** | IoU 关联 + 历史速度指数平滑外推 + 命中确认/丢失容忍状态机 | ✅ 板端实测 |
| **非阻塞 TCP 背压推流** | RGA 双路拼屏（`960×480`）+ `epoll` + `TIOCOUTQ`（`32KB/16KB`）迟滞流控 | ✅ 板端实测 |

---

## 🧰 硬件与软件环境

本系统基于以下软硬件配置完成开发与板端基准验证（其他搭载 RK3576 的 Linux 设备核对驱动与库版本后亦可通用部署）：

| 项目 | 配置 |
| :--- | :--- |
| **SoC** | Rockchip RK3576（4×Cortex-A72 + 4×Cortex-A53） |
| **NPU** | 双核 NPU（标称算力最高 6 TOPS，支持 INT8 量化加速） |
| **摄像头** | MIPI CSI / USB 摄像头（支持 V4L2 `NV12` / `DMA-BUF` 导出，实测 `1920×1080 @ 60fps`） |
| **操作系统** | Debian 12（bookworm） / 嵌入式 Linux |
| **CPU 架构** | ARM64 / `aarch64` |
| **编程语言与编译器** | C++17（GCC `>= 9.0`，CMake `>= 3.10`） |
| **模型转换工具** | RKNN-Toolkit2（x86_64 端用于 ONNX 转 INT8 `.rknn`） |
| **板端推理运行时** | RKNN Runtime（`librknnrt.so >= 2.1.0`，C API Zero-Copy 模式） |
| **检测模型** | YOLOv8s（`640×640` 输入，解耦 DFL 9 输出头，INT8 量化） |
| **硬件图像加速** | Rockchip RGA `im2d`（`librga.so`，负责预处理缩放与双路拼屏） |
| **视频编解码与拉流** | V4L2、FFmpeg / FFprobe（支持 RKMPP 硬解与 H.264 编码）、Linux `epoll` TCP 网关 |

---

## 📊 实测性能与运行验证

### 1. 不同工况下的板端实测对比

在双路并发输入（`Cam0` `1920×1080 @ 60fps` 物理摄像头 + `Vid1` `1280×720 @ 30fps` 仓库内置无人机测试视频流）下，系统在不同推流负载时的实测表现如下：

| 观察指标 | 无人拉流（编码器自动休眠） | 客户端实时拉流（TCP 推流开启） |
| :--- | ---: | ---: |
| **`Cam0` 有效处理帧率** | 60.0 FPS | 59.9 ~ 60.0 FPS |
| **`Vid1` 有效处理帧率** | 29.4 FPS | 28.9 ~ 29.4 FPS |
| **双路聚合吞吐量** | **89.4 FPS** | **~89.0 FPS** |
| **双核 NPU 单帧均耗时 (`NPU_2Core_avg`)** | 16.9 ~ 17.0 ms | 16.8 ~ 17.0 ms |
| **板端端到端延迟 (`E2E`)** | 31.0 ms | 30.8 ~ 31.0 ms |
| **DMA 缓冲池空闲水位 (`PoolFree`)** | 9/14 ~ 10/14 | 6/14 ~ 9/14 |

> **统计口径说明：** `NPU_2Core_avg` 统计从 `rknn_mem_sync(TO_DEVICE)` 到 `rknn_run()` 返回的硬件前向推理耗时；`E2E` 统计单帧进入共享 DMA 缓冲池起，历经 NPU 推理、后处理、目标跟踪至 OSD 矢量渲染完成的板内全流程耗时。

### 2. 终端遥测输出示例

```text
[RKNN-ZeroCopy] Loaded ../model/drone_int8.rknn | input=640x640x3 | outputs=9 | out_fmt=NCHW
[V4L2] Negotiated: 1920x1080 stride=1920 planes=1 sizeimage=3110400
[Stream] Non-blocking TCP Server ready on 0.0.0.0:12345 (libx264 SW, 960x480@20fps)
[TCP-Gateway] Viewer connected: 192.168.137.1:52803 (NODELAY=1, SNDBUF=64KB, Watermark=32KB)
[Stats] Cam0=60.0fps | Vid1=29.1fps | NPU_2Core_avg=16.9ms | E2E=31.0ms | PoolFree=8/14 | Tracks(Cam0=1, Vid1=1)
   [Cam0] #6 quadcopter (0.50)
   [Vid1] #1 quadcopter (0.78)
```

### 3. 画面标注与视图说明

推流画面采用 `960×480` 左右分屏布局（左侧 `CAM0 LIVE` 实时采集视场，右侧 `VID1 SIM` 无人机目标视场）：
* **目标检测框与角标**：实时标出检测边界框、全局跟踪 ID（如 `#1`）、类别标签（`quadcopter`）与置信度。
* **历史运动尾迹**：基于多帧中心点队列绘制渐变飞行轨迹，直观呈现目标运动方向与速度趋势。
* **左上角状态栏**：实时显示当前路名称、跟踪目标数以及单路瞬时 FPS。

---

## 🧠 系统架构与核心原理

### 1. 全链路零拷贝数据流

```mermaid
flowchart TD
    A["Cam0: V4L2 摄像头 (NV12 DMA-BUF)"] --> B["RGA 硬件预处理 (imfill + Letterbox 缩放)"]
    C["Vid1: 本地 MP4 流 (FFmpeg 解码)"] --> D["虚拟地址直写 + Cache 刷出同步"]
    B --> E["DmaRingPool (14 槽位驱动级双核共享 DMA 内存池)"]
    D --> E
    E --> F["GlobalNpuScheduler (双路隔离单槽位最新帧覆盖)"]
    F --> G["Worker 0 · NPU Core 0"]
    F --> H["Worker 1 · NPU Core 1"]
    G --> I["rknn_set_io_mem 零拷贝直读 INT8 输出"]
    H --> I
    I --> J["量化域置信度剪枝 + DFL 解码 + 类别 NMS"]
    J --> K["DroneTracker (IoU 关联 + 速度外推 + 状态机)"]
    K --> L["OSD 矢量框 / 标签 / 轨迹渲染"]
    L --> M["RGA 双路拼屏 (960×480) & H.264 编码"]
    M --> N["StreamPublisher (epoll 非阻塞 TCP + 水位背压)"]
```

### 2. 关键工程实现细节

#### （1）双核共享 DMA 内存池与零拷贝 I/O（`ring_pool.hpp` / `yolov8_rknn.cpp`）
* **跨核心物理内存共享**：初始化时通过 `rknn_create_mem` 在 NPU Core 0 上下文分配 14 个 DMA 缓冲区，再通过 `rknn_create_mem_from_fd` 将同一物理内存的文件描述符（`fd`）零拷贝映射至 NPU Core 1 上下文，借助 `std::shared_ptr` 自定义删除器自动管理引用计数与释放。
* **输入格式硬件自动转换（`pass_through = 0`）**：缓冲池存放 `UINT8 (0~255)` 像素，而 INT8 量化模型需要零点（Zero-Point）偏移映射至 `INT8 (-128~127)`。设置 `pass_through = 0` 并声明 `RKNN_TENSOR_UINT8` 与 `RKNN_TENSOR_NHWC`，使 NPU 输入单元在直读 DMA 内存的同时由硬件自动完成零点转换，兼顾零拷贝与数值精度。
* **原生布局输出直读**：输出端通过 `rknn_set_io_mem` 绑定预分配 DMA 内存，`readInt8Elem` 兼容 `RKNN_TENSOR_NC1HWC2` 与 `NCHW` 跨距寻址，并在量化域提前完成 `score_sum` 阈值过滤，减少不必要的反量化与指数运算。

#### （2）非阻塞 TCP 迟滞水位背压状态机（`stream_publisher.cpp`）
为防止弱网环境下内核 TCP 发送缓冲区膨胀（Bufferbloat）导致数秒延迟积压，推流网关将 `SO_SNDBUF` 收缩至 `64 KB` 并开启 `TCP_NODELAY`，通过 `ioctl(fd, TIOCOUTQ, &unsent)` 实时监控未确认字节数：

```mermaid
stateDiagram-v2
    [*] --> IDLE: 无客户端连接 (编码器休眠)
    IDLE --> STREAMING: epoll 接入新客户端 (重置缓冲与关键帧)
    STREAMING --> PAUSED_BACKPRESSURE: TIOCOUTQ >= 32KB (高水位触发背压, 上游自动跳帧)
    PAUSED_BACKPRESSURE --> STREAMING: TIOCOUTQ <= 16KB (低水位恢复读取与发送)
    STREAMING --> IDLE: 客户端断开 / EPOLLERR (清理 fd 并休眠编码器)
```

---

## 📂 仓库结构

> 仓库已内置量化模型权重与示例无人机测试视频，克隆后无需额外下载外部素材即可直接编译运行。

```text
rk3576-dual-stream-drone-tracking/
├── CMakeLists.txt               # CMake 构建脚本（自动链接 rknnrt、rga 与 pthread）
├── README.md                    # 项目说明、技术原理与复现指南
├── .gitignore                   # Git 忽略规则（过滤编译产物与临时文件）
├── model/
│   ├── drone_int8.rknn          # YOLOv8s INT8 量化权重（9 输出头结构）
│   └── labels.txt               # 类别标签表（默认：quadcopter）
├── drone_test.mp4               # 内置无人机仿真测试视频流（用于 Vid1 路开箱复现）
├── main.cpp                     # 主程序入口：流水线编排与遥测打印
├── v4l2_camera.hpp / .cpp       # V4L2 摄像头采集与 DMA-BUF 缓冲区管理
├── ring_pool.hpp                # 基于 RKNN 驱动内存的双核共享 DMA 环形缓冲池
├── npu_scheduler.hpp            # 双核 NPU 负载均衡与最新帧防积压调度器
├── yolov8_rknn.hpp / .cpp       # RKNN IO-Mem 零拷贝推理与 INT8 DFL 后处理
├── drone_tracker.hpp / .cpp     # 多目标 IoU + 速度预测跟踪器与状态机
├── osd_drawer.hpp / .cpp        # 检测框、角标、字体与运动尾迹渲染
└── stream_publisher.hpp / .cpp  # RGA 硬件拼屏与 epoll 非阻塞 TCP 推流网关
```

---

## 🚀 快速开始与复现指南

### 1. 硬件与系统依赖检查

编译前请确认 RK3576 设备已安装 `librknnrt.so`（`>= 2.1.0`）、`librga.so`（`im2d` 开发库）、`CMake >= 3.10`、`GCC >= 9` 及 `ffmpeg`：

```bash
uname -m
ls /usr/lib/librknnrt.so /usr/lib/librga.so
cmake --version && g++ --version
v4l2-ctl --list-devices
```

### 2. 克隆并编译项目

```bash
git clone [https://github.com/tianjiaoshang9-cpu/rk3576-dual-stream-drone-tracking.git](https://github.com/tianjiaoshang9-cpu/rk3576-dual-stream-drone-tracking.git)
cd rk3576-dual-stream-drone-tracking
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

### 3. 启动主程序与拉流观看

仓库根目录已附带测试视频（若你的视频文件存放在 `model/` 或其他子目录下，请对应调整第三个参数路径）：

1. **在 RK3576 设备上启动双路检测推流引擎：**
   ```bash
   ./v4l2_dmabuf_demo ../model/drone_int8.rknn /dev/video11 ../drone_test.mp4
   ```

2. **在同局域网 PC 端使用 FFplay 低延迟拉流：**
   ```bash
   ffplay -f mpegts -fflags nobuffer -flags low_delay -probesize 32 -analyzeduration 0 -i tcp://<设备IP>:12345
   ```

### 4. 命令行参数说明

| 参数位置 | 示例值 | 说明 |
| :--- | :--- | :--- |
| `argv[1]` | `../model/drone_int8.rknn` | RK3576 INT8 量化模型路径（需为 9 输出头结构） |
| `argv[2]` | `/dev/video11` | 支持 `NV12` 输出的 V4L2 摄像头设备节点 |
| `argv[3]` | `../drone_test.mp4` | 仓库内置的本地仿真测试视频路径（循环读取解码） |

---

## 🔄 模型来源与自定义训练转换（可选）

仓库内已附带可直接运行的 `model/drone_int8.rknn`。如需基于自有数据集重新训练并导出模型，请确保导出 **解耦 DFL 的 9 输出张量结构**（`80×80`、`40×40`、`20×20` 三个尺度各输出 `box`、`cls`、`score_sum`）：

1. **导出 RKNN 专用 ONNX**：使用瑞芯微适配仓库 [airockchip/ultralytics_yolov8](https://github.com/airockchip/ultralytics_yolov8) 导出：
   ```bash
   python3 ultralytics/engine/exporter.py --weights best.pt --imgsz 640 --format rknn
   ```
2. **INT8 量化转换**：在 x86_64 PC 上使用 `rknn-toolkit2`（`>= 2.1.0`）执行量化：
   ```python
   from rknn.api import RKNN

   rknn = RKNN(verbose=False)
   rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform='rk3576')
   assert rknn.load_onnx(model='drone_yolov8s.onnx') == 0
   assert rknn.build(do_quantization=True, dataset='dataset.txt') == 0
   assert rknn.export_rknn('drone_int8.rknn') == 0
   rknn.release()
   ```

---

## 🔧 常见问题排查

| 现象 | 排查方向 |
| :--- | :--- |
| `V4L2` 打开或格式协商失败 | 运行 `v4l2-ctl --list-devices` 与 `--list-formats-ext` 确认支持 `NV12` 的正确节点号 |
| 编译提示缺少 `im2d.h` 或 `rknn_api.h` | 检查 `/usr/include` 下 `rga` 与 `rknn` 头文件路径，并在 `CMakeLists.txt` 中补充对应包含目录 |
| PC 端 `ffplay` 连接超时或无画面 | 确认设备与 PC 在同一可互通网段，且未拦截 TCP `12345` 端口；支持随时重启 `ffplay` 重连 |
| 自定义模型推理无输出或框偏移 | 确认 ONNX 由 `airockchip/ultralytics_yolov8` 导出（9 输出头），且 `model/labels.txt` 类别行数与模型一致 |

---

## 📚 参考项目与致谢

* [Rockchip RKNN-Toolkit2](https://github.com/airockchip/rknn-toolkit2)
* [Rockchip RKNN Model Zoo](https://github.com/airockchip/rknn_model_zoo)
* [airockchip/ultralytics_yolov8](https://github.com/airockchip/ultralytics_yolov8)

感谢 Rockchip 及开源社区提供的 NPU 运行时、RGA 硬件加速库与模型量化工具链。

## 🤝 交流与反馈

欢迎通过 [Issues](https://github.com/tianjiaoshang9-cpu/rk3576-dual-stream-drone-tracking/issues) 或 Pull Request 交流嵌入式 Linux、RK3576 双核 NPU 零拷贝部署与低延迟视频推流相关问题。
