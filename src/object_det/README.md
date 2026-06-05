# object_det 目标检测包说明

本功能包基于 YOLOE 模型，提供针对目标（如无人机方形框、红色气球）的实时视觉检测节点，并输出物体的坐标与中心点。

## 目录结构

```text
object_det/
├── CMakeLists.txt
├── package.xml
├── setup.py
│
├── launch/
│   └── detection.launch          # 启动检测节点的 launch 文件
│
├── config/
│   └── detection_params.yaml     # 模型路径、阈值、目标类别等相关配置
│
├── models/
│   └── best.pt                   # YOLOE 预训练模型权重
│
├── scripts/
│   ├── det.py                    # 核心检测 ROS 节点脚本
│   └── collect_dataset.py        # 数据集采集工具脚本
│
├── dataset/                      # 存放通过 collect_dataset.py 采集的图像数据
│
├── src/object_det/               # Python 基础模块声明
│   └── __init__.py
│
└── third_party/                  # 离线打包的核心算法库源码
    ├── ultralytics/              # 适配的 YOLOE 推理引擎核心库
    ├── CLIP/                     # （预留依赖）
    ├── sam2/                     # （预留依赖）
    └── ...
```

## 安装依赖

需要安装基础引擎所需的 Python 库：

```bash
pip3 install ultralytics
```

## ROS 节点使用方法

启动前请确保模型文件 `best.pt` 已放置在 `models/` 目录下。相关配置（如检测类别、置信度阈值）可通过编辑 `config/detection_params.yaml` 修改。

### 1. 运行检测节点
在工作空间下执行：
```bash
catkin_make
source devel/setup.bash
roslaunch object_det detection.launch
```
或直接运行 Python 脚本：
```bash
rosrun object_det det.py
```

### 2. 查看检测结果
节点会对外实时发布 `/objects` 话题，包含检测到的目标类别、边框（Bounding Box）以及目标的图像中心点坐标。
```bash
rostopic echo /objects
```

### 3. (可选) 采集数据集
在新场地测试环境不佳时，可运行采集脚本来收集数据，用于微调模型：
```bash
rosrun object_det collect_dataset.py
```

## 核心文件说明

### `scripts/det.py`
包内的主力 ROS 检测节点：
- **订阅**：`/camera/color/image_raw` (RGB 图像输入)
- **发布**：`/objects` (目标的详细位置数据)
- **逻辑**：实时调用 YOLOE 对预设类别（例如 `square_frame`, `red_balloon`）进行检测。当检测到例如气球时，节点内部会利用 HSV/红色通道阈值自动提取其实际物理轮廓中心点。
