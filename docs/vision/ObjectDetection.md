# VisionNode 与 OBJECT_DETECTION

本阶段只建立目标识别的数据入口、可替换推理边界和原生 DDS 传输，不改变现有无人机避障、编队、沙盘道路巡检或实机指令链路。下一阶段才会把识别结果结合相机标定、机体位姿和地图坐标，转换为可供避障使用的环境障碍物。

## 模块边界

- `VisionFrame` 描述一帧图像的编号、采集时间、尺寸、通道数和像素缓冲区。
- `IObjectDetector` 是推理适配接口。YOLO、分割模型或其他后端只需实现 `detect()`，不用改 DDS 或 `VisionNode`。
- `VisionNode` 负责输入与输出校验、帧顺序、有效期和发布。
- `ObjectDetectionInbox` 按来源和帧号重组 DDS 平面样本；一帧没有全部到齐时不会交给业务层。
- `vision_node --synthetic` 是确定性通信验收源，不声称连接摄像头或真实模型。

因此接入实机时无需重写通信层。需要新增的是一个相机采集适配器和一个 `IObjectDetector` 实现；模型文件、类别表和推理运行库由部署配置显式提供。

## DDS 契约

Topic 名称为 `OBJECT_DETECTION`，复合 Key 为：

| 字段 | 含义 |
| --- | --- |
| `source_id` | 相机或搭载无人机标识；发布者只能使用自己的本地节点 ID |
| `detection_index` | 当前帧中的有界槽位，同时是复合 Key 的第二部分 |
| `frame_id` | 来源内严格递增的帧号，必须非零 |
| `detection_count` | 当前帧检测总数，最大 128 |
| `capture_timestamp_ms` | 图像采集时刻，不用接收或推理完成时刻代替 |
| `valid_until_ms` | 结果失效边界；`now == valid_until_ms` 时已经失效 |
| `class_id` / `confidence` | 模型类别编号与 `[0,1]` 置信度 |
| `center_x_norm` / `center_y_norm` | 图像框中心的归一化坐标 |
| `width_norm` / `height_norm` | 图像框归一化尺寸，完整框必须位于图像内 |
| `range_m` | 可选量测距离；`-1` 表示当前后端没有测距 |

一帧没有检测结果时仍发布一个标记样本：`detection_count=0`、`detection_index=0`，其他检测负载为默认值。这样接收端可以区分“已处理且无目标”和“相机或模型没有数据”。

归一化图像坐标不会被伪装成 ENU 障碍物坐标。二维框要进入避障，必须在后续融合阶段具备相机内外参、对应时刻的无人机位姿以及深度或可靠的地面投影假设。

## QoS 与生命周期

- Reader / Writer：`RELIABLE`
- Durability：`VOLATILE`，新加入节点不回放旧视觉帧
- History：`KEEP_LAST(4)`
- Writer Lifespan：5000 ms；业务消息自身允许的有效期不超过 5000 ms
- Deadline / Liveliness 事件：不伪造，诊断中标记为不支持

停止通信时先禁止并摘除 `OBJECT_DETECTION` Listener，再按创建顺序的反序显式删除 Reader，最后释放 Participant，沿用项目对 ZRDDS 2.5.0 的安全清理约束。

## Windows 验收

以下命令只验证可执行程序契约，不启动 DDS：

```powershell
& "$BuildDir\Debug\vision_node.exe" --describe
```

在独立测试域发布 20 帧确定性结果：

```powershell
& "$BuildDir\Debug\vision_node.exe" `
    --synthetic `
    --domain-id 96 `
    --source-id 7301 `
    --frames 20 `
    --interval-ms 100
```

本 PR 的自动测试分别覆盖 `VisionNode` 校验与空帧、Mock 原子重组、原生 ZRDDS 字段往返、QoS、诊断和 Domain 隔离。
