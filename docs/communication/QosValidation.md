# ZRDDS QoS 与异常通信验证

## 1. 目的与边界

本文档用于验证 Windows + ZRDDS 2.5.0 环境下的 DDS QoS 行为、异常通信事件和长时间稳定性。

本阶段只使用独立实验程序：

```text
examples/zrdds_qos_probe.cpp
```

本 PR 使用独立 `zrdds_qos_probe` 在 Windows + ZRDDS 2.5.0
真实环境中验证 UAV_STATE 的 QoS 行为，并将本轮确定的 UAV_STATE
QoS 参数接入正式 `ZrddsCommunication`。

实验程序本身不修改公共通信接口、IDL、根 CMake 或主程序。

默认实验 Topic 为：

```text
UAV_STATE_QOS_PROBE
```

这样不会与项目正式 `UAV_STATE` Topic 混用。若需要和其他测试程序互通，可通过 `--topic` 显式指定同一 Topic 名称。

> 本文档已经根据 Windows + ZRDDS 2.5.0 的实际运行结果更新。
> 各实验项只记录真实执行得到的配置、事件和统计结果；
> 未经实测的数据不作为验证结论。

### 正式通信层的异常事件感知边界

本 PR 已将 UAV_STATE 的 Reliability、History、Deadline、Lifespan
和 Liveliness QoS 参数接入正式 `ZrddsCommunication`，并通过独立
`zrdds_qos_probe` 在 Windows + ZRDDS 2.5.0 环境中验证对应 DDS
QoS 行为和状态事件。

当前正式 `ZrddsCommunication` 的 DataReader Listener 仅注册
`DDS::DATA_AVAILABLE_STATUS`，用于接收 UAV_STATE 数据；
DataWriter 当前未注册 Deadline、Liveliness、Incompatible QoS
等状态 Listener。

因此，本阶段已经完成：

- UAV_STATE QoS 参数配置；
- 独立 `zrdds_qos_probe` 下的 DDS QoS 行为实机验证；
- Deadline、Liveliness、Reliability incompatible 等 DDS 状态事件验证。

当前正式业务通信层尚未完成：

- 将 Deadline miss 转换为业务层通信事件；
- 将 Liveliness changed/lost 转换为业务层通信事件；
- 将 Incompatible QoS 等状态转换为业务层通信事件；
- 将上述状态统一接入 `CommunicationStatus` / `CommunicationEvent`。

因此，本 PR 中的异常事件验证由独立 `zrdds_qos_probe` 完成；
正式 `ZrddsCommunication` 当前负责应用 QoS 配置和 UAV_STATE
数据收发，不声称业务层已经能够直接感知全部 QoS 异常事件。

### DDS Lifespan 与业务状态新鲜度的职责边界

本 PR 中 UAV_STATE DataWriter 配置：

```text
DDS Lifespan = 500 ms
```

Lifespan 属于 DDS 中间件 QoS，用于限制样本在 DDS 数据路径中的
有效存活时间。超过 Lifespan 的样本不应继续作为有效 DDS 数据
交付给应用层。

项目业务层同时保留基于 `UavState.timestamp_ms` 的独立状态
新鲜度判断。当前 `UavStateCacheConfig` 默认配置为：

```text
max_state_age_ms = 1000
```

`UavStateCache` 在读取状态时使用当前时间 `now_ms` 与
`UavState.timestamp_ms` 判断状态新鲜度：

```text
state_age_ms = now_ms - timestamp_ms
```

当：

```text
state_age_ms > max_state_age_ms
```

时，该状态被分类为 `Stale`。

`readFresh()` 只有在状态被分类为 `Fresh` 时，才会将该状态复制给
调用方；若状态为 `Stale`，则直接返回对应状态，不作为 Fresh 状态
继续提供给业务逻辑。

`readSnapshot()` 同样调用相同的新鲜度分类逻辑，对缓存中的各 UAV
状态进行状态标记。

另外，当：

```text
timestamp_ms > now_ms
```

时，该状态被分类为 `FutureTimestamp`。

需要说明的是，`UavStateCache::update()` 主要负责缓存状态更新、
Duplicate 和 OutOfOrder 等判断；基于当前时间的业务新鲜度判断
主要发生在 `readFresh()` 和 `readSnapshot()` 的读取阶段。

因此，DDS Lifespan 与 `UavStateCache` 的时间戳检查职责不同：

* `Lifespan = 500 ms` 是 DDS 传输/缓存层的样本生命周期限制；
* `UavState.timestamp_ms + max_state_age_ms = 1000 ms` 是业务层独立的新鲜度判断；
* DDS Lifespan 不能替代业务层的 `timestamp_ms` 校验；
* 即使状态已经进入应用层缓存，业务代码在实际使用状态时仍通过
  `readFresh()` / `readSnapshot()` 判断其是否仍然有效。

当前数值上，DDS Lifespan 500 ms 比业务层默认
`max_state_age_ms = 1000 ms` 更严格，但二者不构成相互替代关系：
前者约束 DDS 样本在中间件中的生命周期，后者依据 UAV_STATE 自身的
源时间戳提供独立的业务级新鲜度保护。

---

## 2. 实验程序能力

`zrdds_qos_probe` 支持两个角色：

```text
zrdds_qos_probe.exe pub ...
zrdds_qos_probe.exe sub ...
```

支持以下实验参数：

| 参数 | 作用 |
| --- | --- |
| `--domain <id>` | DDS Domain，默认 80 |
| `--topic <name>` | 实验 Topic，默认 `UAV_STATE_QOS_PROBE` |
| `--reliability best_effort\|reliable` | 设置 DataWriter/DataReader Reliability |
| `--history-depth <n>` | 设置 `KEEP_LAST(n)` |
| `--deadline-ms <ms>` | 设置 Deadline；0 表示保留 SDK 默认值 |
| `--liveliness-lease-ms <ms>` | 设置 `AUTOMATIC` Liveliness Lease；0 表示保留 SDK 默认值 |
| `--duration-ms <ms>` | 正常运行时长；0 表示不自动停止 |
| `--lifespan-ms <ms>` | Publisher 的 Lifespan |
| `--interval-ms <ms>` | Publisher 发布周期 |
| `--count <n>` | Publisher 发布次数；0 表示持续发布 |
| `--linger-ms <ms>` | Publisher 发完后继续存活但不再写数据 |
| `--take-mode listener\|poll` | Subscriber 取数模式 |
| `--poll-ms <ms>` | `poll` 模式下的取数周期 |
| `--initial-wait-ms <ms>` | `poll` 模式下首次 `take()` 前等待时间 |

实验程序把递增序号暂时写入：

```text
position.east_m
```

仅用于观察 `KEEP_LAST` 淘汰结果，不修改 IDL，也不代表正式业务语义。

### 2.1 为什么需要两种取数模式

`listener` 模式在 `DATA_AVAILABLE` 事件到达时立即 `take()`，适合观察：

- Deadline；
- Liveliness；
- Reader/Writer 匹配；
- QoS 不兼容；
- 普通连续收发。

`poll` 模式不会注册 `DATA_AVAILABLE` 回调，而是由主线程按周期调用 `take()`，适合观察：

- `KEEP_LAST(1)` 在 Reader 队列中的淘汰行为；
- Lifespan 到期后样本是否还能被读取。

如果用“每条到达就立即 take”的方式验证 `KEEP_LAST(1)`，历史样本可能在被淘汰前就已经被应用层取走，实验结果没有区分度。

---

## 3. Windows + ZRDDS 2.5.0 编译

### 3.1 环境

建议使用：

```text
Windows x64
Visual Studio 2017
Platform Toolset v140
ZRDDS 2.5.0
```

先设置：

```bat
set ZRDDS_HOME=C:\path\to\ZRDDS-2.5.0
```

以下命令在 **VS2017 x64 Native Tools Command Prompt** 中执行。

### 3.2 Debug

在仓库根目录执行：

```bat
if not exist build\qos_probe_debug mkdir build\qos_probe_debug

cl /nologo /EHsc /MDd ^
  /D_ZRDDSCPPINTERFACE /D_ZRDDSDLLIMPORT ^
  /I"dds\generated" ^
  /I"%ZRDDS_HOME%\include\ZRDDSCoreInterface" ^
  /I"%ZRDDS_HOME%\include\CPlusPlusInterface" ^
  examples\zrdds_qos_probe.cpp ^
  dds\generated\UavState.cpp ^
  dds\generated\UavStateTypeSupport.cpp ^
  /Fe:build\qos_probe_debug\zrdds_qos_probe.exe ^
  /link /LIBPATH:"%ZRDDS_HOME%\lib" ZRDDSCppd_VS2015.lib
```

复制运行库：

```bat
copy /Y "%ZRDDS_HOME%\lib\ZRDDSCppd_VS2015.dll" build\qos_probe_debug\
copy /Y "%ZRDDS_HOME%\lib\ZRDDScd_VS2015.dll" build\qos_probe_debug\
```

### 3.3 Release

```bat
if not exist build\qos_probe_release mkdir build\qos_probe_release

cl /nologo /EHsc /MD /O2 ^
  /D_ZRDDSCPPINTERFACE /D_ZRDDSDLLIMPORT ^
  /I"dds\generated" ^
  /I"%ZRDDS_HOME%\include\ZRDDSCoreInterface" ^
  /I"%ZRDDS_HOME%\include\CPlusPlusInterface" ^
  examples\zrdds_qos_probe.cpp ^
  dds\generated\UavState.cpp ^
  dds\generated\UavStateTypeSupport.cpp ^
  /Fe:build\qos_probe_release\zrdds_qos_probe.exe ^
  /link /LIBPATH:"%ZRDDS_HOME%\lib" ZRDDSCpp_VS2015.lib
```

复制运行库：

```bat
copy /Y "%ZRDDS_HOME%\lib\ZRDDSCpp_VS2015.dll" build\qos_probe_release\
copy /Y "%ZRDDS_HOME%\lib\ZRDDSC_VS2015.dll" build\qos_probe_release\
```

如果当前 ZRDDS 安装包的库名或头文件布局与仓库已有 `CMakeLists.txt` 中记录的不一致，以本机 SDK 实际文件名为准，并在问题记录中写明差异。

---

## 4. 输出说明

典型输出分为四类：

```text
[CONFIG] ...
[EVENT] ...
[WRITE] ...
[DATA] ...
[SUMMARY] ...
```

重点事件包括：

```text
requested_deadline_missed
offered_deadline_missed
liveliness_changed
liveliness_lost
subscription_matched
publication_matched
requested_incompatible_qos
offered_incompatible_qos
sample_lost
sample_rejected
```

`[SUMMARY]` 中保留累计计数，便于长时间测试结束后记录。

---

## 5. QoS 实验

### QOS-01 KEEP_LAST(1) 只保留最新样本

**目的**

验证同一个 `uav_id` 实例在 Reader 端使用 `KEEP_LAST(1)` 时，
当应用层延迟取数，Reader 是否只保留最新的未读样本。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 1 \
  --take-mode poll \
  --initial-wait-ms 8000 \
  --poll-ms 500 \
  --duration-ms 12000
```

**终端 B：Publisher**

Subscriber 启动后执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 1 \
  --count 20 \
  --interval-ms 100 \
  --linger-ms 10000
```

**实际输出**

Subscriber 延迟取数后实际取得：

```text
[DATA] total=1 uav_id=9001 seq=20 timestamp_ms=1787817569910
```

最终统计：

```text
[SUMMARY] samples_received=1 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=1 reader_sample_lost=1 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787817574867
```

**结果分析**

本轮 Publisher 共发送 20 个样本。Subscriber 配置
`initial_wait_ms=8000`，在延迟取数后实际只取得 1 个样本，
该样本序号为：

```text
seq=20
```

因此，本轮实际结果符合 `KEEP_LAST(1)` 在延迟读取条件下只保留
最新未读样本的预期行为。

本轮同时实际记录到：

```text
reader_sample_lost=1
reader_sample_rejected=0
reader_incompatible_qos=0
```

其中 `reader_sample_lost=1` 作为本轮实际观察结果保留，
本文不对其产生原因作进一步推断。

**当前状态**：实机验证 PASS。

---

### QOS-02 KEEP_LAST 深度对照

**目的**

在与 QOS-01 相同的延迟取数条件下，仅将 History depth 从 1
增加到 5，验证 Reader 可保留的未读历史样本数量是否随 depth 增加。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 5 \
  --take-mode poll \
  --initial-wait-ms 8000 \
  --poll-ms 500 \
  --duration-ms 12000
```

**终端 B：Publisher**

Subscriber 启动后执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 5 \
  --count 20 \
  --interval-ms 100 \
  --linger-ms 10000
```

**实际输出**

本轮 Subscriber 最终统计：

```text
[SUMMARY] samples_received=5 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=1 reader_sample_lost=1 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787817685807
```

已保存的部分 DATA 输出为：

```text
[DATA] total=3 uav_id=9001 seq=18 timestamp_ms=1787817681500
[DATA] total=4 uav_id=9001 seq=19 timestamp_ms=1787817681606
[DATA] total=5 uav_id=9001 seq=20 timestamp_ms=1787817681719
```

**结果分析**

QOS-01 与本轮 QOS-02 使用相同的 Reliability、Publisher 发送数量、
发送周期和 Subscriber 延迟取数参数，仅修改 History depth：

```text
QOS-01: KEEP_LAST(1) -> samples_received=1
QOS-02: KEEP_LAST(5) -> samples_received=5
```

在相同延迟读取条件下，将 History depth 从 1 增加到 5 后，
Subscriber 实际取得的未读样本数量从 1 增加到 5。

本轮同时实际记录到：

```text
reader_sample_lost=1
reader_sample_rejected=0
reader_incompatible_qos=0
```

其中 `reader_sample_lost=1` 作为本轮实际观察结果保留，
本文不对其产生原因作进一步推断。

**当前状态**：实机验证 PASS。


---

### QOS-03 BEST_EFFORT / RELIABLE 正常匹配

**目的**

验证 Writer 和 Reader 使用相同 Reliability 配置时，
BEST_EFFORT 和 RELIABLE 均能够正常发现、匹配并传输 UAV_STATE 数据。

本项结论使用本轮已经实际执行并保存的实机实验结果，
不另外将未执行的示例命令作为实测结果。

#### BEST_EFFORT

已实际执行的 BEST_EFFORT 实验配置包括：

```text
reliability=BEST_EFFORT
history=KEEP_LAST(1)
deadline_ms=300
liveliness=AUTOMATIC
lease_ms=1500
```

Subscriber 实际观察到：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=1
```

最终统计：

```text
[SUMMARY] samples_received=72 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=1 reader_sample_lost=0 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787749841906
```

该结果表明本轮 BEST_EFFORT Writer/Reader 成功匹配，
Subscriber 实际接收到 72 个样本，且未记录到 incompatible QoS。

#### RELIABLE

RELIABLE 的正常匹配行为已经在 QOS-01/QOS-02 的实机实验中实际观察到。
例如 QOS-02 双方均配置：

```text
reliability=RELIABLE
history=KEEP_LAST(5)
```

Subscriber 最终统计为：

```text
[SUMMARY] samples_received=5 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=1 reader_sample_lost=1 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787817685807
```

该结果表明本轮 RELIABLE Writer/Reader 同样成功匹配并实际接收到数据，
且 `reader_incompatible_qos=0`。

**结果分析**

当前实机结果可以确认：

```text
BEST_EFFORT / BEST_EFFORT -> 成功匹配并接收数据
RELIABLE / RELIABLE       -> 成功匹配并接收数据
```

本项只验证相同 Reliability 配置下的发现、匹配和正常数据传输，
不根据同机双进程实验推断 BEST_EFFORT 与 RELIABLE 的网络丢包恢复能力。

“BEST_EFFORT 一定丢包、RELIABLE 一定不丢包”并不是本地双进程环境下
必须出现的现象。若需要比较网络损伤条件下的可靠传输能力，
应另外使用可控网络损伤或跨机环境进行测试。

**当前状态**：实机验证 PASS。

---
### QOS-04 Reliability 不兼容

**目的**

验证 DDS Requested/Offered Reliability 语义下，
RELIABLE Reader 与 BEST_EFFORT Writer 是否无法正常匹配，
以及 ZRDDS 2.5.0 是否能够触发对应的 incompatible QoS 状态事件。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 1 \
  --duration-ms 20000
```

Subscriber 配置为：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
```

**终端 B：Publisher**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability best_effort \
  --history-depth 1 \
  --count 20 \
  --interval-ms 500 \
  --linger-ms 5000
```

Publisher 配置为：

```text
reliability=BEST_EFFORT
history=KEEP_LAST(1)
```

**实际输出**

Subscriber 实际触发：

```text
[EVENT] requested_incompatible_qos total=1 change=1 last_policy_id=11
```

Subscriber 最终统计：

```text
[SUMMARY] samples_received=0 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=0 reader_sample_lost=0 reader_sample_rejected=0 reader_incompatible_qos=1 reader_matches=0 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=0
```

Publisher 实际触发：

```text
[EVENT] offered_incompatible_qos total=1 change=1 last_policy_id=11
```

Publisher 最终统计中记录：

```text
writer_incompatible_qos=1
writer_matches=0
```

同时，ZRDDS 运行日志明确报告：

```text
Reliability incompatible
```

**结果分析**

本轮实际配置为：

```text
Reader = RELIABLE
Writer = BEST_EFFORT
```

实际运行结果为：

```text
Reader:
reader_incompatible_qos=1
reader_matches=0
samples_received=0

Writer:
writer_incompatible_qos=1
writer_matches=0
```

Reader 和 Writer 两端分别触发了
`requested_incompatible_qos` 和 `offered_incompatible_qos`，
两端记录的 `last_policy_id` 均为 `11`。

Subscriber 最终没有与 Publisher 建立匹配，
并且实际接收样本数为 0。

因此，本轮实机结果确认：
RELIABLE Reader 与 BEST_EFFORT Writer 在当前 ZRDDS 2.5.0
环境下发生 Reliability QoS 不兼容，无法建立正常的数据通信匹配。

**当前状态**：实机验证 PASS。

---

### QOS-05 Deadline miss

**目的**

验证实际发布周期无法满足 Deadline 要求时，
Reader 是否触发 RequestedDeadlineMissed，
Writer 是否触发 OfferedDeadlineMissed。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --deadline-ms 500 \
  --duration-ms 12000
```

Subscriber 实际配置包括：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=500
duration_ms=12000
```

**终端 B：Publisher**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --deadline-ms 500 \
  --count 5 \
  --interval-ms 1500 \
  --linger-ms 3000
```

Publisher 实际配置包括：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=500
count=5
interval_ms=1500
linger_ms=3000
```

**测试条件**

本轮设置：

```text
Deadline = 500 ms
Publisher interval = 1500 ms
```

Publisher 的实际发送间隔大于 Deadline，因此本轮用于主动制造
Deadline miss。

**实际输出**

Subscriber 成功发现并匹配 Publisher：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=1
```

运行过程中，Subscriber 连续触发
`requested_deadline_missed`，最终累计到：

```text
[EVENT] requested_deadline_missed total=13 change=1
```

Subscriber 最终统计：

```text
[SUMMARY] samples_received=4 invalid_samples=0 reader_deadline_missed=13 reader_liveliness_changed=1 reader_sample_lost=1 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787741480370
```

Publisher 运行过程中连续触发
`offered_deadline_missed`，最终累计到：

```text
[EVENT] offered_deadline_missed total=17 change=1
```

Publisher 最终统计中记录：

```text
writer_deadline_missed=17
writer_liveliness_lost=0
writer_incompatible_qos=0
writer_matches=0
```

**结果分析**

本轮实际测试条件为：

```text
Deadline = 500 ms
Publish interval = 1500 ms
```

在 Publisher 的发送周期明显超过 Deadline 后，两端均实际检测到了
Deadline miss：

```text
Reader:
reader_deadline_missed=13

Writer:
writer_deadline_missed=17
```

因此，本轮实机结果确认 ZRDDS 2.5.0 在当前配置下能够分别通过
Reader 的 RequestedDeadlineMissed 和 Writer 的
OfferedDeadlineMissed 状态报告 Deadline 违约。

Subscriber 在测试过程中仍实际接收到 4 个样本，并最终正常输出
`[SUMMARY]`。本轮还实际记录到：

```text
reader_sample_lost=1
reader_incompatible_qos=0
```

其中 `reader_sample_lost=1` 作为本轮实际观察结果保留，
本文不对其产生原因作进一步推断。

#### 正式 Deadline 参数补充验证：300 ms

为进一步确认正式 `ZrddsCommunication` 当前采用的
`Deadline = 300 ms` 参数，本轮补充执行与正式 Deadline 数值一致的
违约实验。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --deadline-ms 300 \
  --duration-ms 10000
```

Subscriber 实际配置：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=300
duration_ms=10000
```

**终端 B：Publisher**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --deadline-ms 300 \
  --count 5 \
  --interval-ms 1000 \
  --linger-ms 2000
```

Publisher 实际配置：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=300
interval_ms=1000
count=5
linger_ms=2000
```

**测试条件**

本轮实际条件为：

```text
Deadline = 300 ms
Publisher interval = 1000 ms
```

Publisher 的发送周期明显超过正式配置的 300 ms Deadline，
因此本轮用于直接验证正式 Deadline 参数发生违约时的 DDS 状态行为。

**实际输出**

Subscriber 成功发现并匹配 Publisher：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=1
```

Subscriber 实际接收到：

```text
[DATA] total=1 uav_id=9001 seq=2 timestamp_ms=1787831087684
[DATA] total=2 uav_id=9001 seq=3 timestamp_ms=1787831088697
[DATA] total=3 uav_id=9001 seq=4 timestamp_ms=1787831089701
[DATA] total=4 uav_id=9001 seq=5 timestamp_ms=1787831090714
```

运行过程中，Subscriber 连续触发
`requested_deadline_missed`，最终累计到：

```text
[EVENT] requested_deadline_missed total=16 change=1
```

Subscriber 最终统计：

```text
[SUMMARY] samples_received=4 invalid_samples=0 reader_deadline_missed=16 reader_liveliness_changed=1 reader_sample_lost=1 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787831090715
```

Publisher 运行过程中连续触发
`offered_deadline_missed`，最终累计到：

```text
[EVENT] offered_deadline_missed total=22 change=1
```

Publisher 最终统计：

```text
writer_deadline_missed=22
writer_liveliness_lost=0
writer_incompatible_qos=0
writer_matches=0
```

**结果分析**

本轮补充实验直接使用正式 `ZrddsCommunication` 当前采用的
`Deadline = 300 ms` 参数。

在 Publisher 实际发送周期为 1000 ms、明显超过 300 ms Deadline
的情况下，两端均实际检测到 Deadline 违约：

```text
Reader:
reader_deadline_missed=16

Writer:
writer_deadline_missed=22
```

因此，本轮实机结果进一步确认：在当前 Windows + ZRDDS 2.5.0
环境下，正式采用的 300 ms Deadline 在发布周期无法满足要求时，
Reader 和 Writer 均能够通过对应 DDS Deadline 状态报告违约。

本轮同时实际记录到：

```text
samples_received=4
reader_sample_lost=1
reader_incompatible_qos=0
```

其中 `reader_sample_lost=1` 作为本轮实际观察结果保留，
本文不对其产生原因作进一步推断。

**当前状态**：实机验证 PASS。

---
### QOS-06 长时间不发数据：Deadline 与 Liveliness 区分

**目的**

验证 Writer DDS 实体仍然存在、但一段时间不再发送业务数据时，
Deadline 与 Liveliness 是否表现为不同的状态语义。

Deadline 用于检测数据是否按照约定周期更新；
Liveliness 用于反映 DDS Writer 是否仍然存活。
因此，“没有新的业务数据”与“Writer 已失活”不应被视为同一事件。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 1 \
  --deadline-ms 500 \
  --liveliness-lease-ms 2000 \
  --duration-ms 15000
```

Subscriber 实际配置：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=500
liveliness=AUTOMATIC
lease_ms=2000
duration_ms=15000
```

**终端 B：Publisher**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 1 \
  --deadline-ms 500 \
  --liveliness-lease-ms 2000 \
  --count 5 \
  --interval-ms 200 \
  --linger-ms 7000
```

Publisher 实际配置：

```text
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=500
liveliness=AUTOMATIC
lease_ms=2000
interval_ms=200
count=5
linger_ms=7000
```

**实际输出**

Subscriber 首先成功发现 Publisher：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=1
```

Subscriber 实际收到：

```text
[DATA] total=1 uav_id=9001 seq=2 timestamp_ms=1787822603698
[DATA] total=2 uav_id=9001 seq=3 timestamp_ms=1787822603899
[DATA] total=3 uav_id=9001 seq=4 timestamp_ms=1787822604104
[DATA] total=4 uav_id=9001 seq=5 timestamp_ms=1787822604307
```

Publisher 发完最后一个样本后明确进入保持 Writer 存活阶段：

```text
[INFO] final write complete; keeping writer alive for 7000 ms
```

在不再发送新业务数据期间，Subscriber 连续触发
`requested_deadline_missed`，最终累计：

```text
[EVENT] requested_deadline_missed total=14 change=1
```

Subscriber 最终统计：

```text
[SUMMARY] samples_received=4 invalid_samples=0 reader_deadline_missed=14 reader_liveliness_changed=1 reader_sample_lost=1 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787822604307
```

Publisher 在保持 Writer 存活但停止发送业务数据期间连续触发
`offered_deadline_missed`，最终统计：

```text
[SUMMARY] samples_received=0 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=0 reader_sample_lost=0 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=0 writer_deadline_missed=15 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=0
```

**结果分析**

Publisher 完成 5 次 write 后继续保持 DDS Writer 存活 7000 ms，
但不再发送新的 UAV_STATE。

在此期间实际观察到：

```text
Reader Deadline miss = 14
Writer Deadline miss = 15
Writer Liveliness lost = 0
```

Subscriber 最终仍记录：

```text
reader_liveliness_changed=1
reader_matches=1
```

其中 `reader_liveliness_changed=1` 对应 Publisher 最初被发现并进入
`alive=1` 状态；本轮 Subscriber 日志中没有观察到由于“停止发送业务数据”
而产生的 `alive=0` 事件。

因此，本轮实际结果表明：

- Writer 保持存活但停止更新 UAV_STATE 时，Deadline miss 会持续触发；
- AUTOMATIC Liveliness 没有因为停止发送业务数据而同步失效；
- Deadline 与 Liveliness 在当前 ZRDDS 2.5.0 实测环境中体现了不同的状态语义。

本轮同时实际记录到：

```text
reader_sample_lost=1
reader_sample_rejected=0
reader_incompatible_qos=0
```

其中 `reader_sample_lost=1` 作为实际观察结果保留，
本文不对其产生原因作进一步推断。

**当前状态**：实机验证 PASS。

---
### QOS-07 Lifespan 到期样本不再被接收

**目的**

通过 A/B 对照实验验证 Publisher 配置 Lifespan 后，
超过 Lifespan 的 DDS 样本是否仍会在 Subscriber 延迟取数时交付给应用层。

两组实验保持 Reliability、History、Publisher 发送数量、发送周期以及
Subscriber 延迟取数时间一致，仅修改 Publisher 的 Lifespan。

#### A 组：不设置有限 Lifespan

**Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 10 \
  --take-mode poll \
  --initial-wait-ms 8000 \
  --poll-ms 500 \
  --duration-ms 12000
```

**Publisher**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 10 \
  --count 10 \
  --interval-ms 100 \
  --linger-ms 10000
```

Publisher 实际配置中：

```text
reliability=RELIABLE
history=KEEP_LAST(10)
count=10
lifespan_ms=0
linger_ms=10000
```

Publisher 实际执行了 10 次写入。

Subscriber 配置：

```text
take_mode=poll
poll_ms=500
initial_wait_ms=8000
duration_ms=12000
```

首次取数前等待 8000 ms。

Subscriber 实际取得 9 个样本，收到的序号为 `seq=2` 至 `seq=10`：

```text
[DATA] total=1 uav_id=9001 seq=2 timestamp_ms=1787743356173
[DATA] total=2 uav_id=9001 seq=3 timestamp_ms=1787743356281
[DATA] total=3 uav_id=9001 seq=4 timestamp_ms=1787743356390
[DATA] total=4 uav_id=9001 seq=5 timestamp_ms=1787743356499
[DATA] total=5 uav_id=9001 seq=6 timestamp_ms=1787743356608
[DATA] total=6 uav_id=9001 seq=7 timestamp_ms=1787743356716
[DATA] total=7 uav_id=9001 seq=8 timestamp_ms=1787743356826
[DATA] total=8 uav_id=9001 seq=9 timestamp_ms=1787743356934
[DATA] total=9 uav_id=9001 seq=10 timestamp_ms=1787743357044
```

Subscriber 最终统计中实际记录到：

```text
samples_received=9
invalid_samples=0
reader_deadline_missed=0
reader_liveliness_changed=1
reader_sample_lost=1
reader_sample_rejected=0
reader_incompatible_qos=0
reader_matches=1
```

本轮 Publisher 输出中，`seq=1` 的 WRITE 出现在
`publication_matched` 事件之前：

```text
[WRITE] seq=1 timestamp_ms=1787743356066 result=0
[EVENT] publication_matched current=1 current_change=1 total=1
[WRITE] seq=2 timestamp_ms=1787743356173 result=0
```

因此本文只记录实际现象：Subscriber 最终取得 `seq=2` 至
`seq=10` 共 9 个样本，不将未收到的 `seq=1` 归因于 Lifespan。

#### B 组：Lifespan = 500 ms

Subscriber 使用与 A 组相同的配置：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 10 \
  --take-mode poll \
  --initial-wait-ms 8000 \
  --poll-ms 500 \
  --duration-ms 12000
```

Publisher 在其他主要实验参数保持一致的情况下增加：

```text
--lifespan-ms 500
```

实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 10 \
  --lifespan-ms 500 \
  --count 10 \
  --interval-ms 100 \
  --linger-ms 10000
```

Publisher 实际配置中：

```text
reliability=RELIABLE
history=KEEP_LAST(10)
count=10
lifespan_ms=500
linger_ms=10000
```

Publisher 实际成功执行 10 次写入：

```text
[WRITE] seq=1 timestamp_ms=1787743454190 result=0
[WRITE] seq=2 timestamp_ms=1787743454296 result=0
[WRITE] seq=3 timestamp_ms=1787743454405 result=0
[WRITE] seq=4 timestamp_ms=1787743454515 result=0
[WRITE] seq=5 timestamp_ms=1787743454624 result=0
[WRITE] seq=6 timestamp_ms=1787743454734 result=0
[WRITE] seq=7 timestamp_ms=1787743454842 result=0
[WRITE] seq=8 timestamp_ms=1787743454952 result=0
[WRITE] seq=9 timestamp_ms=1787743455061 result=0
[WRITE] seq=10 timestamp_ms=1787743455170 result=0
```

Subscriber 同样延迟 8000 ms 后开始取数，但本轮没有取得有效数据。

Subscriber 最终统计中实际记录到：

```text
samples_received=0
invalid_samples=0
reader_deadline_missed=0
reader_liveliness_changed=1
reader_sample_lost=1
reader_sample_rejected=0
reader_incompatible_qos=0
reader_matches=1
```

**结果分析**

两组实验的主要条件和实际结果如下：

| 条件 | A 组 | B 组 |
|---|---:|---:|
| Reliability | RELIABLE | RELIABLE |
| History | KEEP_LAST(10) | KEEP_LAST(10) |
| Publisher count | 10 | 10 |
| Publisher interval | 100 ms | 100 ms |
| Subscriber initial wait | 8000 ms | 8000 ms |
| Lifespan | 0 | 500 ms |
| samples_received | 9 | 0 |

A 组未设置有限 Lifespan 时，Subscriber 延迟 8000 ms 后再取数，
仍实际取得了 9 个历史样本。

B 组将 Publisher Lifespan 设置为 500 ms 后，在相同的 8000 ms
延迟取数条件下，Publisher 虽然成功执行了 10 次写入，
但 Subscriber 最终 `samples_received=0`。

因此，本轮 A/B 实机结果表明，在当前 Windows + ZRDDS 2.5.0
实验环境下，配置 `Lifespan=500 ms` 后，超过 Lifespan 的样本没有在
Subscriber 延迟取数时作为有效数据交付给应用层。

两组实验均实际记录到：

```text
reader_sample_lost=1
```

本文仅保留该实际观察结果，不将 `reader_sample_lost` 的计数解释为
Lifespan 淘汰样本的数量。

本项仅验证 DDS Lifespan 的中间件行为。Lifespan 不替代业务层基于
`UavState.timestamp_ms` 的新鲜度判断；两者职责关系见本文
“DDS Lifespan 与业务状态新鲜度的职责边界”。

**当前状态**：实机验证 PASS。

---
### QOS-08 Publisher 强制退出后的 Liveliness

**目的**

验证 Publisher 在正常通信过程中被强制终止后，
Subscriber 是否能够通过 DDS Liveliness 状态变化检测 Writer 失活。

本轮使用 `AUTOMATIC` Liveliness，并设置 Lease Duration 为 1500 ms。

**终端 A：Subscriber**

本轮实际运行的 Subscriber 配置为：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 1 \
  --liveliness-lease-ms 1500 \
  --duration-ms 60000
```

关键 QoS：

```text
Reliability      = RELIABLE
History          = KEEP_LAST(1)
Liveliness       = AUTOMATIC
Lease Duration   = 1500 ms
```

**终端 B：Publisher**

本轮实际运行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 1 \
  --liveliness-lease-ms 1500 \
  --count 0 \
  --interval-ms 100
```

其中：

```text
count             = 0
interval_ms       = 100
```

Publisher 持续发送 UAV_STATE，直到被外部强制终止。

**查询 Publisher PID**

实验过程中使用 PowerShell 查询正在运行的
`zrdds_qos_probe.exe`：

```bash
powershell.exe -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"Name='zrdds_qos_probe.exe'\" | Select-Object ProcessId,CommandLine | Format-List"
```

实际查询结果中：

```text
Subscriber PID = 23944
Publisher PID  = 34036
```

Publisher 对应的命令行包含：

```text
zrdds_qos_probe.exe pub
--reliability reliable
--history-depth 1
--liveliness-lease-ms 1500
--count 0
--interval-ms 100
```

因此本轮强制终止的目标进程确认为 Publisher。

**强制终止 Publisher**

强杀前记录时间：

```text
KILL_TIME: 2026-08-26 20:08:00
```

随后实际执行：

```bash
powershell.exe -NoProfile -Command "Stop-Process -Id 34036 -Force"
```

**强杀前实际状态**

Publisher / Subscriber 已经建立正常通信。

Subscriber 持续接收 UAV_STATE，强杀前最后保存的接收输出为：

```text
[DATA] total=251 uav_id=9001 seq=252 timestamp_ms=1787746096302
```

**强杀后实际输出**

Publisher 被强制终止后，Subscriber 实际触发：

```text
[EVENT] liveliness_changed alive=0 alive_change=-1 not_alive=1 not_alive_change=1
```

Subscriber 最终统计中记录：

```text
samples_received=251
invalid_samples=1
reader_deadline_missed=0
reader_liveliness_changed=2
reader_sample_lost=1
reader_sample_rejected=0
reader_incompatible_qos=0
reader_matches=1
```

**结果分析**

强制终止前，Publisher 与 Subscriber 已完成匹配并持续进行
UAV_STATE 数据通信。

Publisher PID `34036` 在运行过程中通过：

```text
Stop-Process -Force
```

被非正常终止。

强杀后 Subscriber 明确观察到：

```text
alive=0
alive_change=-1
not_alive=1
not_alive_change=1
```

说明 Reader 观察到对应 Writer 从 alive 状态转为 not_alive 状态。

本轮最终：

```text
reader_liveliness_changed=2
reader_incompatible_qos=0
```

其中两次 Liveliness 状态变化分别包含 Writer 被发现后的 alive 状态变化，
以及 Publisher 强制退出后的 not_alive 状态变化。

本轮 `reader_sample_lost=1` 作为实际观察结果保留，
本文不对其产生原因作进一步推断。

本实验重点验证 Publisher 强制退出后的 Liveliness 状态检测。
虽然本轮最终统计中 `reader_matches=1`，但不以匹配计数下降作为
本项通过条件；本项的核心证据是强杀后实际触发的
`liveliness_changed` 以及 `not_alive=1`。

因此，本轮实机结果确认，在当前 Windows + ZRDDS 2.5.0 环境下，
`AUTOMATIC` Liveliness、Lease Duration 为 1500 ms 时，
Subscriber 能够检测 Publisher 的非正常退出并观察到 Writer
由 alive 转为 not_alive。

**当前状态**：实机验证 PASS。

---

### QOS-09 Publisher 退出后重新启动

**目的**

验证 Publisher 结束后使用相同通信参数重新启动时，
Subscriber 是否能够在自身不重启的情况下重新发现 Publisher、
恢复 Writer/Reader 匹配并继续接收 UAV_STATE 数据。

Publisher 强制退出后的 Liveliness 行为已经由 QOS-08 单独验证。
本项重点验证 Publisher 结束并重新启动后的通信恢复能力。

**终端 A：Subscriber**

本轮在 Git Bash 中实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability best_effort \
  --history-depth 1 \
  --deadline-ms 300 \
  --liveliness-lease-ms 1500 \
  --duration-ms 30000
```

Subscriber 实际配置为：

```text
role=subscriber
domain=80
topic=UAV_STATE_QOS_PROBE
reliability=BEST_EFFORT
history=KEEP_LAST(1)
deadline_ms=300
liveliness=AUTOMATIC
lease_ms=1500
take_mode=listener
poll_ms=100
initial_wait_ms=0
duration_ms=30000
```

实验过程中 Subscriber 保持运行，不进行重启。

**终端 B：第一次启动 Publisher**

本轮实际执行：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability best_effort \
  --history-depth 1 \
  --deadline-ms 300 \
  --lifespan-ms 500 \
  --liveliness-lease-ms 1500 \
  --interval-ms 100 \
  --count 30
```

Publisher 完成本轮发送并结束后，保持 Subscriber 继续运行。

随后使用完全相同的命令重新启动 Publisher：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability best_effort \
  --history-depth 1 \
  --deadline-ms 300 \
  --lifespan-ms 500 \
  --liveliness-lease-ms 1500 \
  --interval-ms 100 \
  --count 30
```

**第一次 Publisher 启动后的实际输出**

Subscriber 实际观察到：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=1
```

随后开始接收 UAV_STATE 数据。

第一次 Publisher 结束前保存的最后一条数据为：

```text
[DATA] total=29 uav_id=9001 seq=30 timestamp_ms=1787797270788
```

**第一次 Publisher 结束后的实际输出**

Publisher 结束后，Subscriber 实际观察到：

```text
[EVENT] liveliness_changed alive=0 alive_change=-1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=0 current_change=-1 total=1
```

此时 Subscriber 继续运行，没有重新启动。

**Publisher 重新启动后的实际输出**

使用相同参数重新启动 Publisher 后，Subscriber 实际观察到：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=2
```

随后 UAV_STATE 数据恢复接收：

```text
[DATA] total=30 uav_id=9001 seq=2 timestamp_ms=1787797281453
[DATA] total=31 uav_id=9001 seq=3 timestamp_ms=1787797281563
[DATA] total=32 uav_id=9001 seq=4 timestamp_ms=1787797281674
```

第二次 Publisher 运行期间数据继续接收，保存的最后一条数据为：

```text
[DATA] total=58 uav_id=9001 seq=30 timestamp_ms=1787797284482
```

**第二次 Publisher 结束后的实际输出**

第二次 Publisher 结束后，Subscriber 再次观察到：

```text
[EVENT] liveliness_changed alive=0 alive_change=-1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=0 current_change=-1 total=2
```

**最终统计**

Subscriber 最终实际输出：

```text
[SUMMARY] samples_received=58 invalid_samples=2 reader_deadline_missed=0 reader_liveliness_changed=4 reader_sample_lost=0 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=0 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787797284482
```

**结果分析**

本轮实验中 Subscriber 始终保持运行。

第一次 Publisher 建立通信后：

```text
subscription_matched current=1 total=1
```

第一次 Publisher 结束后：

```text
liveliness_changed alive=0 alive_change=-1
subscription_matched current=0 current_change=-1 total=1
```

随后使用相同参数重新启动 Publisher，Subscriber 无需重启即观察到：

```text
liveliness_changed alive=1 alive_change=1
subscription_matched current=1 current_change=1 total=2
```

并重新开始接收 UAV_STATE 数据。

第二轮数据接收从：

```text
total=30, seq=2
```

持续到：

```text
total=58, seq=30
```

最终实际统计为：

```text
samples_received=58
invalid_samples=2
reader_liveliness_changed=4
reader_sample_lost=0
reader_sample_rejected=0
reader_incompatible_qos=0
reader_matches=0
```

其中最终 `reader_matches=0` 与第二次 Publisher 已结束后的状态一致。

本轮 `invalid_samples=2` 作为实际观察结果保留，
本文不对其产生原因作进一步推断。

因此，本轮实机结果确认：Publisher 结束后重新启动，
Subscriber 无需重启即可重新发现并匹配新的 Writer，
随后恢复 UAV_STATE 数据接收，未观察到永久卡死或无法重新匹配的问题。

**当前状态**：实机验证 PASS。

---

### QOS-10 Subscriber 后启动

**目的**

验证 Publisher 已经启动并持续发送数据后，
Subscriber 再启动时是否仍能够完成 DDS 发现和匹配，
并开始接收之后持续发布的新 UAV_STATE 数据。

默认未配置 Durability 时，本项不要求 Subscriber 接收到其启动之前
已经发布的历史样本。

**终端 A：Publisher**

本轮在 Git Bash 中先启动 Publisher：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe pub \
  --reliability reliable \
  --history-depth 1 \
  --interval-ms 100 \
  --count 0
```

Publisher 实际配置为：

```text
role=publisher
domain=80
topic=UAV_STATE_QOS_PROBE
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=0
liveliness=AUTOMATIC
lease_ms=0
interval_ms=100
count=0
lifespan_ms=0
linger_ms=0
duration_ms=0
```

Publisher 启动后持续发送 UAV_STATE。

在 Subscriber 建立匹配之前，Publisher 已经实际执行到：

```text
[WRITE] seq=37 timestamp_ms=1787826116278 result=0
```

随后 Publisher 实际观察到：

```text
[EVENT] publication_matched current=1 current_change=1 total=1
```

建立匹配后的下一次写入为：

```text
[WRITE] seq=38 timestamp_ms=1787826116385 result=0
```

**终端 B：Subscriber**

Publisher 已经运行一段时间后，再启动 Subscriber：

```bash
./build-qos-probe/Debug/zrdds_qos_probe.exe sub \
  --reliability reliable \
  --history-depth 1 \
  --duration-ms 8000
```

Subscriber 实际配置为：

```text
role=subscriber
domain=80
topic=UAV_STATE_QOS_PROBE
reliability=RELIABLE
history=KEEP_LAST(1)
deadline_ms=0
liveliness=AUTOMATIC
lease_ms=0
take_mode=listener
poll_ms=100
initial_wait_ms=0
duration_ms=8000
```

**实际输出**

Subscriber 后启动后实际观察到：

```text
[EVENT] liveliness_changed alive=1 alive_change=1 not_alive=0 not_alive_change=0
[EVENT] subscription_matched current=1 current_change=1 total=1
```

说明后启动的 Subscriber 成功发现并匹配已经运行的 Publisher。

Subscriber 匹配后的第一条实际数据为：

```text
[DATA] total=1 uav_id=9001 seq=38 timestamp_ms=1787826116385
```

随后 Subscriber 持续接收数据，保存的最后一条数据为：

```text
[DATA] total=74 uav_id=9001 seq=111 timestamp_ms=1787826124309
```

Subscriber 最终统计为：

```text
[SUMMARY] samples_received=74 invalid_samples=0 reader_deadline_missed=0 reader_liveliness_changed=1 reader_sample_lost=37 reader_sample_rejected=0 reader_incompatible_qos=0 reader_matches=1 writer_deadline_missed=0 writer_liveliness_lost=0 writer_incompatible_qos=0 writer_matches=0 last_receive_wallclock_ms=1787826124309
```

**结果分析**

本轮 Publisher 先启动并持续发送 UAV_STATE。

在 Subscriber 建立通信匹配之前，Publisher 已经发送到：

```text
seq=37
```

随后 Publisher 观察到：

```text
publication_matched current=1
```

后启动的 Subscriber 实际观察到：

```text
liveliness_changed alive=1
subscription_matched current=1
```

Subscriber 建立匹配后的第一条有效数据为：

```text
seq=38
```

随后持续接收数据，保存的最后一条数据为：

```text
seq=111
```

最终实际统计为：

```text
samples_received=74
invalid_samples=0
reader_matches=1
reader_incompatible_qos=0
```

因此，本轮实机结果确认：Publisher 已经运行并持续发送数据后，
再启动 Subscriber，Subscriber 仍能够完成 DDS 发现和匹配，
并开始持续接收之后发布的新 UAV_STATE 数据。

本项未将“必须取得 Subscriber 启动之前已经发布的旧样本”
作为通过条件。

本轮同时实际记录到：

```text
reader_sample_lost=37
reader_sample_rejected=0
```

上述计数作为本轮实际观察结果保留。
本文不对 `reader_sample_lost=37` 的产生原因作进一步推断，
也不将其作为本项通过条件。

**当前状态**：实机验证 PASS。

---

## 6. 正式通信层异常回归

`zrdds_communication_integration_tests` 现在直接通过正式
`ZrddsCommunication` 和 `ICommunicationHealthSource` 执行下列自动回归，
不再以原始 DDS probe 的 Listener 结果代替正式适配器结果：

| ID | 场景 | 自动检查 |
| --- | --- | --- |
| ABN-01 | 停止发布但进程仍存活 | `UAV_STATE`、`SYSTEM_STATUS` 的 Deadline 增量均可通过 `takeCommunicationHealth()` 取得 |
| ABN-02 | Publisher 进程强制终止 | 测试先确认两个 Topic 的真实样本到达，再强制终止子进程；Liveliness Lease 到期后两个 Topic 均报告 `alive=false` 的状态变更 |
| ABN-03 | Publisher 崩溃后重启 | Subscriber 和健康源保持运行，重启同一 Publisher 后重新收到两个 Topic 的样本，且两个 Topic 均报告 `alive=true` 的恢复变更 |
| ABN-04 | 增量和生命周期清理 | `take` 清除事件增量但保留 Liveliness 当前状态；`stop` 清除完整健康快照 |

Liveliness loss 采用事件锁存语义：`not_alive_count_change > 0` 进入
异常状态；只有 `alive_count_change > 0` 所表示的 Writer 恢复或新 Writer
会话才能恢复。ZRDDS 可能暂时保留旧 Writer 的 `not_alive_count`，因此
该聚合计数不阻止已确认的新会话恢复；仅清理旧 `not_alive` 记录也不会
被误判为恢复。

测试可执行文件使用自身的 `--health-publisher` 内部角色创建独立 Publisher
进程。该角色仅由父测试进程启动；父进程通过 Windows
`TerminateProcess` 模拟非正常退出，并负责回收进程句柄。测试设置
`TIMEOUT 120`，且继续与其他共享固定 Domain/Topic 的 ZRDDS 测试串行运行。

单独执行：

```bat
ctest --test-dir build-zrdds -C Debug ^
  -R "^zrdds_communication_integration_tests$" ^
  --output-on-failure
```

QOS-01～QOS-10 仍记录原始 DDS QoS 的专项实机结果；ABN-01～ABN-04
覆盖正式业务通信适配器，两组结果的验证层级不同，不互相替代。

---

## 7. 长时间稳定性测试

### 7.1 基础稳定性

Subscriber：

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --history-depth 1 ^
  --deadline-ms 500 ^
  --liveliness-lease-ms 2000
```

Publisher：

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --history-depth 1 ^
  --deadline-ms 500 ^
  --liveliness-lease-ms 2000 ^
  --interval-ms 100
```

建议至少记录：

```text
开始时间
结束时间
运行时长
Publisher PID
Subscriber PID
samples_received
reader_deadline_missed
reader_liveliness_changed
sample_lost
sample_rejected
是否卡死
是否崩溃
退出是否正常
```

实际连续运行时长由项目验收要求确定；如果负责人没有指定，先完成 30 分钟基线，再做更长时间测试。

### 7.2 运行期间重启 Publisher

稳定运行一段时间后：

1. 强制结束 Publisher；
2. 等待 Subscriber 记录异常；
3. 重新启动 Publisher；
4. 确认恢复匹配和收数；
5. 重复数次；
6. 最后正常关闭两端。

重点观察是否出现：

```text
无法重新匹配
Reader 永久不再收数
CPU 异常占用
退出卡死
崩溃
sample_lost / sample_rejected 持续异常增长
```

---

## 8. 正常关闭与资源释放

`zrdds_qos_probe` 正常退出时使用：

```text
participant->delete_contained_entities()
factory->delete_participant(participant)
```

测试方法：

1. 正常运行 Publisher / Subscriber；
2. 使用 `Ctrl+C` 正常结束；
3. 立即用相同 Domain/Topic 参数重新启动；
4. 重复 10 次；
5. 观察是否出现端口/资源无法释放、进程退出卡死、再次启动失败等问题。

强制 `taskkill /F` 用于模拟崩溃，不用于判断“正常资源释放是否正确”。

---

## 9. 每项实验记录模板

每次实机运行都追加以下记录，不只写 PASS/FAIL：

```text
测试 ID：
日期：
机器/网络环境：
ZRDDS 版本：2.5.0
VS 配置：Debug/Release, x64, v140

测试目的：

Subscriber 命令：

Publisher 命令：

QoS：
- Reliability:
- History:
- Deadline:
- Lifespan:
- Liveliness:

启动顺序：

关键控制台输出：

最终 SUMMARY：

结果：PASS / FAIL / BLOCKED

问题与复现步骤：

初步判断：
```

如果失败，至少保存：

- 两个终端完整输出；
- 失败发生前最后 20~50 行日志；
- 两端完整命令行；
- Debug/Release；
- 是否同机/跨机；
- 网络接口情况；
- 是否可稳定复现；
- 重现概率。

---

## 10. 实验结果汇总表

| ID | 实验 | 关键参数 | 预期 | 实测 | 状态 |
| --- | --- | --- | --- | --- | --- |
| QOS-01 | KEEP_LAST(1) | depth=1, delayed take | 仅保留最新未读状态 | Publisher 发送 20 个样本，Subscriber 延迟取数后仅取得 seq=20，samples_received=1 | PASS |
| QOS-02 | History 对照 | depth=5, delayed take | depth 增大后可保留更多未读样本 | 与 QOS-01 相同主要条件下，depth=5 时 samples_received=5 | PASS |
| QOS-03 | BE/RE 正常匹配 | 双方使用相同 Reliability | BEST_EFFORT 和 RELIABLE 均可正常匹配收发 | BEST_EFFORT 实测 samples_received=72；RELIABLE 实验同样成功匹配并接收数据 | PASS |
| QOS-04 | Reliability 不兼容 | Reader=RELIABLE, Writer=BEST_EFFORT | 无法正常匹配并触发 incompatible QoS | Reader/Writer 均触发 incompatible QoS，reader_matches=0，samples_received=0 | PASS |
| QOS-05 | Deadline | deadline=500ms / 300ms 违约验证 | 发布周期超过 Deadline 后产生 Deadline miss | 500ms 组：Reader=13、Writer=17；正式 300ms 组：Reader=16、Writer=22 | PASS |
| QOS-06 | 不发业务数据 | deadline=500ms, lease=2000ms | Deadline 与 Writer 在线状态可以区分 | Writer 保持存活但停止发送数据时 Reader deadline miss=14、Writer deadline miss=15、writer_liveliness_lost=0 | PASS |
| QOS-07 | Lifespan | lifespan=500ms, delayed take=8000ms | 超过 Lifespan 的样本不再作为有效数据交付 | Lifespan=0 时 samples_received=9；Lifespan=500ms 时相同延迟条件下 samples_received=0 | PASS |
| QOS-08 | Publisher 强制退出 | lease=1500ms | Reader 检测 Writer 从 alive 转为 not_alive | 强杀 Publisher 后触发 liveliness_changed，alive=0、not_alive=1 | PASS |
| QOS-09 | Publisher 退出后重启 | 相同参数重新启动 Publisher | Subscriber 无需重启即可重新发现并恢复收数 | Subscriber 保持运行时重新匹配新 Writer，累计 samples_received=58 | PASS |
| QOS-10 | Subscriber 后启动 | Publisher 先运行，RELIABLE + KEEP_LAST(1) | 后启动仍可发现、匹配并接收之后的新数据 | Publisher 已发送到 seq=37 后建立匹配；Subscriber 从 seq=38 开始收数，最终 samples_received=74 | PASS |
---

## 11. 提交给负责人的结果

完成实机测试后，建议给负责人提供四类信息：

1. **结论表**：每项 QoS 是否按预期工作；
2. **参数建议依据**：例如 `UAV_STATE` 在 500 ms Deadline 以及正式 300 ms Deadline 参数下的实际表现；
3. **异常现象**：ZRDDS 2.5.0 的事件触发时间、QoS 不兼容表现、进程强退后的恢复行为；
4. **可复现证据**：命令、完整日志、Debug/Release、机器与网络环境。

本 PR 已根据上述实测结果将确定的 UAV_STATE QoS 参数接入正式
`ZrddsCommunication`。独立 `zrdds_qos_probe` 仅作为 QoS 行为和
DDS 状态事件的验证工具，不作为正式业务通信实现。
