# DDS 通信观测（优化 PR2）

本页配合前端“DDS 通信观测”视图，解释实际 DDS 数据与无实机演示方法。
源码入口：`CommunicationDiagnostics.hpp`、`ZrddsCommunication.cpp`、
`visualization_dds_feed.cpp`、`ddsDiagnostics.ts`、`DdsPanel.tsx`。

## 观测口径

| 展示项 | 来源与含义 | 不应据此推断 |
| --- | --- | --- |
| 八类 Topic 有效样本累计 | 本地 Reader 的 `valid_data=true` 样本，在目标过滤和业务有效性校验之前计数 | 网络收发包数、业务接受数、丢包率 |
| 接收速率 | 样本累计差 / 观测进程单调运行时间差，约 2 秒窗口 | WebSocket 帧率、发送速率、网络吞吐上限 |
| 距上次接收 | 本地 Reader 最近接收的单调时钟年龄，附加网关缓存和浏览器等待时间 | 单向网络延迟；不要求无人机与监控机时钟同步 |
| Reader / Writer QoS | 创建本地 DDS 实体时使用的实际参数 | 远端 Writer 配置、QoS 协商结果、端点匹配成功 |
| Deadline 累计 | `on_requested_deadline_missed` 的正增量累计 | 精确丢包数；未首次收到样本前，不由面板臆造 Deadline 事件 |
| Liveliness 状态 / 变化 | DDS 回调与现有健康源相同的失联 / 恢复判定 | 只看 alive_count > 0 就认为所有发布者健康 |
| 存活 / 非存活 Writer 数 | DDS 回调的聚合计数，可能包含监控进程实体 | 在线 / 离线无人机数量 |

- 观测全部八类 Topic：`UAV_STATE`、`COLLISION_ALERT`、`AVOIDANCE_COMMAND`、`MISSION_COMMAND`、`SYSTEM_STATUS`、`FORMATION_COMMAND`、`ENVIRONMENT_MAP`、`OBJECT_DETECTION`。
- 本项目目前仅在 `UAV_STATE`、`SYSTEM_STATUS` 上注册 Deadline / Liveliness 回调。其余五类显示“未采集”，协议用 `null` 表示，不以 `0` 冒充已观测。
- `MISSION_COMMAND` 即使发给其他 UAV，也计入 Reader 样本数；原有目标过滤和命令消费逻辑保持有效。
- Liveliness 回调只有在 `alive_count_change` 或 `not_alive_count_change` 表示真实失联/恢复时才形成事件；零变化回调以及旧 `not_alive` 发现记录被清理不形成状态转换。
- 诊断接口 `ICommunicationDiagnosticsSource::getCommunicationDiagnostics()` 返回副本，不消耗原有 `ICommunicationHealthSource` 的增量和业务接收队列。
- 事件最多保留最近 64 条，有递增 ID；样本 / 事件累计直到通信实例重新启动才重置。超过 JavaScript 精确整数范围的累计显示“≈”，速率停止估计。
- 无样本显示“未收到”；无限 Deadline 的按需 Topic 显示“按需发布”。零速率本身不是故障。
- 网关缓存不会刷新 DDS 观测时钟与样本数；断线 / 上游过期时保留旧记录、隐藏当前速率并标记存活未知。暂停看的是历史帧，继续接收的数据不会改写暂停窗口。
- 本地浏览器演示和当前 CSV 回放没有 DDS 诊断数据，只展示主题职责和“未采集”；不会生成伪造回调。

观测进程复用现有 `ZrddsCommunication`，它同时创建 Reader 和 Writer，但 feed 不发布任何业务消息。面板与网关均没有下发命令的 API。

## 协议增量

`schema_version` 保持 `1.0`，新增可选根字段 `dds`。旧数据不含此字段仍可显示轨迹。
`available=true` 时当前 feed 提供八类不同名称的 Topic；前端也接受历史五、六、七类录制。事件按 ID 升序，最多 64 条。

```text
dds
  available, domain_id, observer_id
  observed_at_ms                 本地观测墙上时钟，仅用于显示时间
  observer_uptime_ms             单调运行时长，接收频率使用此字段
  topics[]
    name, samples_total
    last_received_ms, last_source_timestamp_ms, last_receive_age_ms
    reader_qos, writer_qos        未配置为 null
      reliability, durability, history, history_depth
      deadline_ms, liveliness, lease_ms
      lifespan_ms                仅 Writer；无限期限为 null
    qos_events_supported
    deadline_missed_total, liveliness_changes_total
    liveliness_alive, alive_writers, not_alive_writers
  events[]
    id, topic, kind, observed_at_ms, count, alive
```

`kind` 为 `DEADLINE_MISSED` 或 `LIVELINESS_CHANGED`；Deadline 事件的 `alive=null`。
未收到样本时三种最近接收字段为 `null`。没有 Liveliness 回调时状态和 Writer 数为 `null`。
网关透传诊断字段，前端严格校验；缺项、重复 Topic、非法域或伪造不支持的事件计数会拒绝该帧。

## DDS 域

| Domain | 本项目用途 |
| --- | --- |
| 80 | 现有业务默认域；原有无参 `ZrddsCommunication()` 继续使用 80 |
| 81 | 本 PR 原生 DDS 通信样例，固定域，独立于默认业务域 |
| 82 / 83 | 新增集成测试的同域通信 / 跨域隔离验证 |

feed 和网关 `live` 支持 `--domain-id 0..230`，默认 80。浏览器的数据源选择不更改 DDS 域，需让 feed 与发布者处于相同域；`--source-kind` 仍是人工来源声明。
域隔离不是鉴权机制。通信样例固定域 81，样例 ID 65001 / 65002；不要把真实平台桥接到此演示域。

## 无实机、使用真实 ZRDDS 的演示

先在 Windows 开启 `ENABLE_ZRDDS=ON` / `BUILD_TESTING=ON`，构建：

- `communication_diagnostics_tests`
- `visualization_snapshot_tests`
- `visualization_dds_feed`
- `visualization_dds_demo`
- `visualization_dds_diagnostics_integration_tests`

仍需本机 ZRDDS SDK、有效 licence 和正常的本机 DDS 发现。演示不要求飞机。
在 CMake 构建目录执行：

```powershell
& $ctest -C Debug -R '^(communication_diagnostics_tests|visualization_snapshot_tests|visualization_dds_diagnostics_integration_tests|visualization_dds_demo_help|visualization_dds_demo_rejects_domain_80|visualization_dds_feed_help|visualization_dds_feed_rejects_invalid_domain)$' --output-on-failure
```

三个终端分别保留运行（下例使用现有 `out\build\x64-Debug-v140-ZRDDS\Debug`）：

终端 B，前端：

```powershell
Set-Location D:\DDS_Project\multi-uav-dds-avoidance\visualization\dashboard
& .\node_modules\.bin\vite.cmd --host 127.0.0.1 --port 4173 --strictPort
```

终端 C，DDS feed 网关，先启动：

```powershell
Set-Location D:\DDS_Project\multi-uav-dds-avoidance
python .\visualization\gateway.py live --source-kind simulation --domain-id 81 --feed-executable .\out\build\x64-Debug-v140-ZRDDS\Debug\visualization_dds_feed.exe
```

终端 D，真实 DDS 通信样例：

```powershell
Set-Location D:\DDS_Project\multi-uav-dds-avoidance\out\build\x64-Debug-v140-ZRDDS\Debug
.\visualization_dds_demo.exe --duration-ms 60000
```

打开 `http://127.0.0.1:4173`，选择“DDS 仿真”及“DDS 通信观测”。约等待一次发现过程后：

1. Domain 81 / Observer 9001；已启动发布端的 Topic 样本累计增长；按需 Topic 没有发布端时保持 0 是正常现象。
2. 每 16 秒循环：发布 6 秒、停发 4 秒、恢复发布 6 秒。终端显示 `PUBLISH / SILENCE / RECOVER`。
3. 停发时，样本累计停止、接收年龄增长，UAV_STATE / SYSTEM_STATUS 出现 Deadline 未满足事件；样例进程仍存活，因此 AUTOMATIC Liveliness 不应报失联。若出现失联/恢复交替，应保留截图并按异常处理。
4. 恢复后样本累计继续、近期接收恢复，历史 Deadline 累计保留。
5. 切回空域视图，UAV-65001 是圆形通信样例轨迹，停发后过期，恢复后继续。这里没有运行避障算法，SystemStatus 健康等级特意为 UNKNOWN，不能用它证明算法或实机健康。
6. 点选 MISSION_COMMAND：有 Reader 接收样本；Deadline / Liveliness 回调为“未采集”。无限 Deadline 显示“按需发布”。
7. 暂停后等待 25 秒，所选帧、累计和事件保持固定；恢复最新后更新。
8. 停止网关，确认面板显示观测过期 / 断线，当前速率与存活未知，也不生成替代 UAV；重启网关会开始新观测会话。

### 发布进程突然退出与恢复

普通 Ctrl+C 是正常清理退出，不能代替“进程突然失联”的租期验证。
先结束之前的样例进程，在终端 D 使用返回的准确 PID：

```powershell
Set-Location D:\DDS_Project\multi-uav-dds-avoidance\out\build\x64-Debug-v140-ZRDDS\Debug
$ddsDemo = Start-Process -FilePath (Join-Path (Get-Location) 'visualization_dds_demo.exe') -ArgumentList '--duration-ms', '60000' -WorkingDirectory (Get-Location).Path -PassThru
$ddsDemo.Id
```

在页面确认已收到数据后，回到同一终端 D：

```powershell
Stop-Process -Id $ddsDemo.Id -Force
```

等待超过各 Topic 显示的 Lease（UAV_STATE 约 1.5 秒，SYSTEM_STATUS 约 5 秒，另允许发现 / 调度余量），记录 Liveliness 失联回调。观测节点可能仍在 Writer 计数中，不能以总 alive_count 为零作为通过条件。
重新运行样例，观察恢复事件与重新增长的样本累计。若缺少预期回调，保留终端输出、时间与截图，单独修复；不要用前端定时器模拟该事件。

## 回归与暂缓验收

SDK 无关单元测试覆盖并发计数、非消费读取、保留上限、重置、时钟回退及序列化。
Windows 原生集成测试现覆盖八类样本、目标过滤保持、原有消息与健康增量不被消费、实际本地 QoS、Domain 82 / 83 隔离及真实 Deadline 回调；已有 ZRDDS 集成测试继续负责进程失联场景回归。

本次无实机时可完成上述软件验收。实机阶段另记录：Domain 80 真机状态经现有桥接到达、不同飞机身份与轨迹正确、停发 / 断链 / 恢复时的新鲜度和 DDS 事件正确、只读观测未影响原有控制链路。出现问题后另提 PR，不把尚未执行的步骤标成通过。
