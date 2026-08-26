# ZRDDS QoS 与异常通信验证

## 1. 目的与边界

本文档用于验证 Windows + ZRDDS 2.5.0 环境下的 DDS QoS 行为、异常通信事件和长时间稳定性。

本阶段只使用独立实验程序：

```text
examples/zrdds_qos_probe.cpp
```

实验程序直接使用现有 `UavState` 生成代码，不修改公共通信接口、正式 `ZrddsCommunication`、IDL、正式 QoS、根 CMake 或主程序。正式通信层的 QoS 参数仍由负责人根据实验结果统一确定。

默认实验 Topic 为：

```text
UAV_STATE_QOS_PROBE
```

这样不会与项目正式 `UAV_STATE` Topic 混用。若需要和其他测试程序互通，可通过 `--topic` 显式指定同一 Topic 名称。

> 当前仓库检查环境不是 Windows + ZRDDS 2.5.0，因此本文档中的“预期现象”不是伪造的实测结果。所有标记为“待实机验证”的项目必须在真实环境运行后填写实际输出和结论。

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

验证同一个 `uav_id` 实例在 Reader 端 `KEEP_LAST(1)` 下，当应用层暂时不取数时是否只留下最新状态。

**终端 A：Subscriber**

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --history-depth 1 ^
  --take-mode poll ^
  --initial-wait-ms 3000 ^
  --poll-ms 1000 ^
  --duration-ms 7000
```

**终端 B：Publisher**

在 Subscriber 启动后执行：

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --history-depth 1 ^
  --uav-id 9001 ^
  --count 20 ^
  --interval-ms 20
```

**观察重点**

首次 `take()` 前 Publisher 已快速发送多条同 Key 样本。重点查看 `[DATA] seq=...` 是否只出现末尾最新序号，或明显只保留 depth 允许的最后样本。

**通过标准**

- Reader/Writer 成功匹配；
- 不出现崩溃；
- 延迟取数后，同 Key 的历史样本数量符合 `KEEP_LAST(1)` 行为；
- 记录实际收到的序号。

**当前状态**：待实机验证。

---

### QOS-02 KEEP_LAST 深度对照

把双方改成：

```text
--history-depth 5
```

其他参数同 QOS-01。

**通过标准**

延迟 `take()` 后可观察到最多约 5 条该实例的最新未读样本，结果应与 depth=1 有明显差异。

**当前状态**：待实机验证。

---

### QOS-03 BEST_EFFORT / RELIABLE 正常匹配

先验证双方都为 BEST_EFFORT：

```bat
zrdds_qos_probe.exe sub --reliability best_effort --duration-ms 10000
zrdds_qos_probe.exe pub --reliability best_effort --count 50 --interval-ms 50
```

再验证双方都为 RELIABLE：

```bat
zrdds_qos_probe.exe sub --reliability reliable --duration-ms 10000
zrdds_qos_probe.exe pub --reliability reliable --count 50 --interval-ms 50
```

**通过标准**

- 两组都应能匹配并接收数据；
- 保存 `[SUMMARY] samples_received`、`sample_lost` 等结果；
- 不要求在同机无丢包环境下强行观察到 BEST_EFFORT 丢包。

**说明**

“BEST_EFFORT 一定丢包、RELIABLE 一定不丢包”不是本地双进程环境下可保证出现的现象。真正比较丢包恢复能力时，需要可控网络损伤、跨机网络或足够压力；否则应重点验证匹配关系和统计事件。

**当前状态**：待实机验证。

---

### QOS-04 Reliability 不兼容

DDS Requested/Offered 语义下，RELIABLE Reader 对 BEST_EFFORT Writer 通常不兼容。使用下列组合验证 ZRDDS 2.5.0 的实际行为。

**Subscriber**

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --duration-ms 10000
```

**Publisher**

```bat
zrdds_qos_probe.exe pub ^
  --reliability best_effort ^
  --count 50 ^
  --interval-ms 100 ^
  --linger-ms 3000
```

**观察重点**

```text
requested_incompatible_qos
offered_incompatible_qos
subscription_matched
publication_matched
samples_received
```

**通过标准**

记录是否不匹配、是否触发 incompatible QoS 事件以及 ZRDDS 输出的 `last_policy_id`。

**当前状态**：待实机验证。

---

### QOS-05 Deadline miss

**目的**

发布周期明显低于（慢于）Deadline 要求时，验证 Reader 的 RequestedDeadlineMissed 和 Writer 的 OfferedDeadlineMissed。

**Subscriber**

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --deadline-ms 500 ^
  --duration-ms 8000
```

**Publisher**

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --deadline-ms 500 ^
  --count 4 ^
  --interval-ms 1500 ^
  --linger-ms 2000
```

**预期观察**

至少出现一类 Deadline miss 事件，通常 Reader 会看到：

```text
[EVENT] requested_deadline_missed ...
```

Publisher 侧也可能看到：

```text
[EVENT] offered_deadline_missed ...
```

**通过标准**

- Deadline 事件累计计数大于 0；
- 事件发生时程序仍可继续收发/退出；
- 记录事件首次出现时间和最终累计次数。

**当前状态**：待实机验证。

---

### QOS-06 长时间不发数据：Deadline 与 Liveliness 区分

**目的**

验证“Writer 进程仍在线，但长时间不写数据”时，Deadline 与 Liveliness 是否表现不同。

**Subscriber**

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --deadline-ms 500 ^
  --liveliness-lease-ms 2000 ^
  --duration-ms 10000
```

**Publisher**

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --deadline-ms 500 ^
  --liveliness-lease-ms 2000 ^
  --count 1 ^
  --linger-ms 7000
```

**观察重点**

Writer 发 1 条后仍保留 DDS 实体，但不再写数据。

如果 ZRDDS 的 AUTOMATIC Liveliness 按预期由中间件自动维持，则应主要出现 Deadline miss，而不应仅因为“没发业务数据”就立即判断节点失活。

**当前状态**：待实机验证。

---

### QOS-07 Lifespan 到期样本不再被接收

**目的**

Publisher 给样本设置短 Lifespan；Subscriber 故意延迟 `take()`，验证过期样本是否被淘汰。

**Subscriber**

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --history-depth 10 ^
  --take-mode poll ^
  --initial-wait-ms 2500 ^
  --poll-ms 500 ^
  --duration-ms 6000
```

**Publisher**

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --history-depth 10 ^
  --lifespan-ms 500 ^
  --count 3 ^
  --interval-ms 100
```

**通过标准**

首次取数发生在 2.5 秒之后，远大于 500 ms Lifespan。过期样本不应再作为有效数据交付给应用层。

记录：

```text
samples_received
invalid_samples
sample_lost
sample_rejected
```

**当前状态**：待实机验证。

---

### QOS-08 Publisher 强制退出后的 Liveliness

**目的**

验证 Publisher 非正常退出后 Subscriber 是否观察到 Liveliness 变化。

**Subscriber**

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --liveliness-lease-ms 1500
```

**Publisher**

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --liveliness-lease-ms 1500 ^
  --interval-ms 100
```

等待两端出现匹配和数据后，在另一个终端找到进程：

```bat
tasklist | findstr zrdds_qos_probe.exe
```

然后强制结束 Publisher：

```bat
taskkill /F /PID <publisher_pid>
```

**观察重点**

Subscriber 是否在 Lease 到期后输出：

```text
[EVENT] liveliness_changed alive=... not_alive=...
```

**通过标准**

- 强制退出前 Writer/Reader 已匹配；
- 强制退出后，在合理时间内出现 Liveliness 变化或匹配数下降；
- Subscriber 不崩溃；
- 记录从强制退出到事件出现的大致时间。

**当前状态**：待实机验证。

---

### QOS-09 Publisher 退出后重新启动

沿用 QOS-08 的 Subscriber。

1. 启动 Publisher；
2. 确认匹配并收到数据；
3. `taskkill /F` 强制结束 Publisher；
4. 等待 Liveliness/匹配事件；
5. 使用完全相同参数重新启动 Publisher。

**通过标准**

- Subscriber 无需重启；
- 新 Publisher 能重新发现并匹配；
- 数据恢复接收；
- 事件计数变化合理；
- 无永久卡死或重复启动导致的异常状态。

**当前状态**：待实机验证。

---

### QOS-10 Subscriber 后启动

**Publisher 先启动**

```bat
zrdds_qos_probe.exe pub ^
  --reliability reliable ^
  --interval-ms 100
```

等待 3 秒后启动 Subscriber：

```bat
zrdds_qos_probe.exe sub ^
  --reliability reliable ^
  --duration-ms 8000
```

**通过标准**

- Subscriber 后启动后能完成发现和匹配；
- 能接收之后持续发布的新数据；
- 默认未配置 Durability 时，不把“必须收到 Subscriber 启动前的旧样本”作为通过条件。

**当前状态**：待实机验证。

---

## 6. 异常通信与稳定性回归

以下测试在独立 probe 完成后先执行一轮；负责人提供项目正式双进程 Demo 后，再对项目代码重复执行。

| ID | 场景 | 独立 Probe | 正式 Demo | 结果 |
| --- | --- | --- | --- | --- |
| ABN-01 | Subscriber 先启动 | 待测 | 待测 | 待填写 |
| ABN-02 | Publisher 先启动 | 待测 | 待测 | 待填写 |
| ABN-03 | Publisher 运行中退出 | 待测 | 待测 | 待填写 |
| ABN-04 | Publisher 退出后重启 | 待测 | 待测 | 待填写 |
| ABN-05 | 发布频率慢于 Deadline | 待测 | 待测 | 待填写 |
| ABN-06 | 节点长时间不发送业务数据 | 待测 | 待测 | 待填写 |
| ABN-07 | Writer/Reader 使用不兼容 QoS | 待测 | 待测 | 待填写 |
| ABN-08 | 连续长时间运行 | 待测 | 待测 | 待填写 |
| ABN-09 | 正常关闭资源释放 | 待测 | 待测 | 待填写 |
| ABN-10 | Debug / Release 均可运行 | 待测 | 待测 | 待填写 |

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
| QOS-01 | KEEP_LAST(1) | depth=1, delayed take | 仅保留最新未读状态 | 待填写 | 待实机验证 |
| QOS-02 | History 对照 | depth=5 | 与 depth=1 明显不同 | 待填写 | 待实机验证 |
| QOS-03 | BE/RE 正常匹配 | 双方相同 Reliability | 均能匹配收发 | 待填写 | 待实机验证 |
| QOS-04 | Reliability 不兼容 | Reader=RE, Writer=BE | 不匹配/触发不兼容事件 | 待填写 | 待实机验证 |
| QOS-05 | Deadline | deadline=500ms, publish=1500ms | Deadline miss > 0 | 待填写 | 待实机验证 |
| QOS-06 | 不发业务数据 | finite Deadline + Liveliness | Deadline 与在线状态可区分 | 待填写 | 待实机验证 |
| QOS-07 | Lifespan | lifespan=500ms, delayed take=2500ms | 过期样本不交付 | 待填写 | 待实机验证 |
| QOS-08 | 强制退出 | lease=1500ms | Liveliness/匹配变化 | 待填写 | 待实机验证 |
| QOS-09 | 退出后重启 | 同参数重启 | 自动重新发现并恢复数据 | 待填写 | 待实机验证 |
| QOS-10 | Subscriber 后启动 | Publisher 先运行 | 后启动仍可发现并收新数据 | 待填写 | 待实机验证 |

---

## 11. 提交给负责人的结果

完成实机测试后，建议给负责人提供四类信息：

1. **结论表**：每项 QoS 是否按预期工作；
2. **参数建议依据**：例如 10 Hz `UAV_STATE` 在 500 ms / 300 ms / 200 ms Deadline 下的实际表现；
3. **异常现象**：ZRDDS 2.5.0 的事件触发时间、QoS 不兼容表现、进程强退后的恢复行为；
4. **可复现证据**：命令、完整日志、Debug/Release、机器与网络环境。

正式 QoS 数值不在本实验程序中固化，由负责人依据这些实测结果写入 `dds/qos/` 并接入正式通信实现。
