# 沙盘数字地图 PR1：ENVIRONMENT_MAP

本 PR 建立人工数字沙盘的传输、聚合和展示基线。它不修改现有编队、碰撞检测、避障规划或实机控制输出；沿道路巡检将在下一 PR 接入。

## 地图与坐标

默认地图使用固定 ENU 米制坐标，包含 12 个要素：5 条道路、4 个低矮障碍物、3 个巡检区域。当前尺寸是可重复的人工模型，不代表真实沙盘测量值。后续取得俯拍照片和至少一个已知长度后，可以保持 Topic 契约不变，仅升级地图 revision 和几何数据。

每个要素是一个有朝向的矩形：中心点、航向、长、宽和高。道路和巡检区域是场景叠加层；只有 `OBSTACLE` 表示有实体高度的障碍物。

## DDS 契约

Topic 名称为 `ENVIRONMENT_MAP`，复合 Key 为：

- `source_id`
- `map_id`
- `feature_id`

同一 `source_id + map_id` 的完整更新必须增加 `revision`，并重新发布该 revision 的全部要素。接收端只接受最新 revision，并按 `feature_id` 去重；`feature_count` 用于判断前端是否收齐。发布者只能使用自身 DDS 身份作为 `source_id`。

QoS 为 `RELIABLE + VOLATILE + KEEP_LAST(1)`，无限 Lifespan，不注册 Deadline/Liveliness 业务回调。由于是 VOLATILE，`environment_map_publisher` 默认每 2 秒重发一次完整 revision，使晚加入 Reader 能收齐地图，同时避免依赖当前 ZRDDS 2.5.0 的持久化生命周期行为。

## 数据路径

`environment_map_publisher` 发布人工地图；`visualization_dds_feed` 聚合同一 revision 的要素，输出 `environment_maps`；网关只读透传；前端将道路、障碍物和巡检区域作为独立可关闭的 3D 图层显示。旧快照可不包含 `environment_maps`，旧五类/六类 DDS 诊断录制仍可读取。

## 边界

- 地图不会自动进入避障器，本 PR 不声称实现地面障碍感知避障。
- 地图不会生成航点或速度，本 PR 不声称实现道路约束巡检。
- 当前不需要无人机扫描建图，也不需要摄像头或 YOLO。
- 实际沙盘标定前，不能把默认尺寸、ENU 原点和朝向作为真实测量结果。

## 后续标定所需材料

优先提供垂直俯拍、尽量无遮挡且画面中包含一把尺或一个已知长度；再提供沙盘总长宽、道路宽度、最高障碍物高度以及希望使用的 ENU 原点和东向。无人机扫描仅在沙盘过大、俯拍无法覆盖或需要三维表面重建时再考虑。
