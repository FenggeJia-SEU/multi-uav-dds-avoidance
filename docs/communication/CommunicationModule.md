# DDS Communication Module


* 更新时间：2026-08-25

* 模块负责人：田晶

* 工作分支：`feature/communication`

* 模块职责：DDS 公共通信底座、ZRDDS 验证与适配、Topic/IDL/QoS 契约维护

* 当前状态：已完成 ZRDDS 2.5.0 官方 C++ Pub/Sub 验证，下一阶段进入项目通信接口与 IDL/QoS 设计


## 1. 模块目标


本模块负责项目统一 DDS 公共通信基础设施。


主要职责：


* 维护 `ICommunication` 公共通信接口。

* 保留 `MockCommunication` 作为无 SDK 条件下的基础实现。

* 实现 `ZrddsCommunication`，使上层能够在 Mock 与 ZRDDS 之间切换。

* 统一维护项目 Topic、IDL、QoS 契约。

* 验证 ZRDDS 发布/订阅、可靠性及异常状态处理能力。

* 为其他模块提供统一的通信能力，但不代替其他成员实现业务 Publisher/Subscriber。


按照项目分工，ZRDDS SDK 类型只允许出现在通信实现层，不进入业务模块和公共抽象接口。


## 2. 通信架构


当前项目计划采用如下结构：


```text

                  Detection

                     │

                  Avoidance

                     │

                  Simulation

                     │

                 Monitoring

                     │

                     ▼

              ICommunication

                /         \

               /           \

              ▼             ▼

 MockCommunication     ZrddsCommunication

       │                      │

       │                      ▼

       │                 ZRDDS 2.5.0

       │

       └──── 无 SDK 基线

```


上层模块只通过 `ICommunication` 获取和发布数据，不直接创建 ZRDDS `DataReader`、`DataWriter`。


项目整体通信闭环规划为：


```text

UAV_STATE

   ↓

冲突检测

   ↓

COLLISION_ALERT

   ↓

避障决策

   ↓

AVOIDANCE_COMMAND

   ↓

仿真/平台执行

   ↓

继续发布 UAV_STATE

```


项目技术路线将 DDS 作为多无人机共享状态和协同控制的通信基础，并进一步利用延迟、丢包、StateAge 等通信信息研究通信感知避障。


## 3. 开发环境


### 3.1 Git


* Git：`2.55.0.windows.2`

* GitHub 连接方式：SSH

* 仓库：


```text

git@github.com:FenggeJia-SEU/multi-uav-dds-avoidance.git

```


* 当前工作分支：


```text

feature/communication

```


### 3.2 ZRDDS


* ZRDDS 版本：`2.5.0`

* 安装目录统一记为：

```text
<ZRDDS_ROOT>
```

本机验证示例：

```text
<ZRDDS_ROOT> = C:\Users\晶晶\ZRDDS\ZRDDS-2.5.0
```


* IDL 代码生成工具：


```text

bin/ZRDDSGen/zrddsgen.exe

```


* ZRDDS 动态库：


```text

lib/ZRDDSCpp_VS2015.dll

lib/ZRDDSCppd_VS2015.dll

lib/ZRDDSC_VS2015.dll

lib/ZRDDScd_VS2015.dll

```


### 3.3 Visual Studio

* Visual Studio：Visual Studio 2017

* Platform Toolset：v140

* 平台：x64

* 配置：Debug DLL

> 说明：ZRDDS 2.5.0 提供的 Windows C++ 库文件名带有 `VS2015`，对应 v140 工具集；本项目实际使用 Visual Studio 2017，并选择 v140 Platform Toolset 进行兼容编译。


## 4. ZRDDS 官方 Pub/Sub 验证


### 4.1 ZRDDSGen 工具验证


首先确认 `zrddsgen.exe` 可正常运行。


执行：


```text

zrddsgen.exe -help

```


输出确认：


```text

zrddsgen version 2.5.0

```


工具支持：


* C / C++ / C# / Java 代码生成。

* IDL 输入及输出目录指定。

* 发布/订阅示例代码生成。

* VS2015 x64 工程生成。

* `normal`、`xml-ex`、`xml-sim` 三种示例生成方式。


### 4.2 ShapeType IDL → C++ 代码生成


使用 ZRDDS 自带的：


```text

examples/cpp/src/Common/ShapeType/ShapeType.idl

```


进行代码生成测试。


执行（PowerShell / CMD）：

```powershell
.\zrddsgen.exe -d <output_dir> -i <ShapeType.idl完整路径> -l C++
```

如果当前目录不在 `ZRDDSGen` 下，也可以写成：

```powershell
"<ZRDDS_ROOT>\bin\ZRDDSGen\zrddsgen.exe" -d <output_dir> -i <ShapeType.idl完整路径> -l C++
```


生成成功。


生成文件：


```text

ShapeType.cpp

ShapeType.h

ShapeTypeDataReader.h

ShapeTypeDataWriter.h

ShapeTypeTypeSupport.cpp

ShapeTypeTypeSupport.h

```


结果：


```text

PASS

```


该步骤证明当前电脑上的 ZRDDS 2.5.0 可以正常完成 IDL 到 C++ DDS 类型代码的生成。


### 4.3 自动生成 VS2015 Pub/Sub 工程


使用：


```text

-e normal

-p Win64VS2015

-l C++

```


生成官方发布/订阅示例工程。

> 注：ZRDDSGen 生成的工程模板名称包含 `VS2015`，其工具集对应 v140；本项目使用 Visual Studio 2017 打开该工程，并以 v140 Platform Toolset 编译。

生成结果：


```text

ShapeType-VS2015.sln

ShapeType_publication.vcxproj

ShapeType_publication.cpp

ShapeType_subscription.vcxproj

ShapeType_subscription.cpp

```


结果：


```text

PASS

```


### 4.4 编译验证

采用：

```text
Visual Studio 2017
Platform Toolset: v140
Configuration: Debug
Platform: x64
```

配置进行编译。


`ShapeType_subscription` 编译成功。


`ShapeType_publication` 初次编译时出现：


```text

fatal error C1041:

无法打开程序数据库 vc140.pdb

```


同时存在：


```text

MSB8028:

The intermediate directory contains files shared from another project

```


原因分析：


* Publisher 和 Subscriber 使用了共享的中间目录。

* 官方工程直接生成在 Windows Temp 目录下。

* 两个项目同时使用同一个 `vc140.pdb`。


处理方式：


将官方生成的整个 Pub/Sub 工程复制到普通工作目录，例如：

```text
<TEST_WORKSPACE>\zrdds_shape_pubsub
```

本机验证时使用的目录为：

```text
C:\Users\晶晶\Documents\zrdds_shape_pubsub
```


随后单独编译 `ShapeType_publication`。


最终：


```text

ShapeType_publication.exe

```


成功生成。


结果：


```text

PASS

```


### 4.5 运行时 DLL 问题


首次启动 Subscriber 时出现：


```text

由于找不到 ZRDDScppd_VS2015.dll，无法继续执行代码。

```


检查 ZRDDS SDK 后确认对应 DLL 位于：

```text
<ZRDDS_ROOT>\lib\ZRDDSCppd_VS2015.dll
```


同时确认同目录存在：


```text

ZRDDSCpp_VS2015.dll

ZRDDSCppd_VS2015.dll

ZRDDSC_VS2015.dll

ZRDDScd_VS2015.dll

```


处理方式：


将运行所需的 ZRDDS DLL 复制到示例程序输出目录，例如：

```text
<TEST_WORKSPACE>\zrdds_shape_pubsub\x64\Debug DLL\
```


处理后再次启动 Subscriber，能够正常加载 ZRDDS 运行库，并打印：


```text

Current ZRDDS version (2.5.0 ...)

```


结果：


```text

PASS

```


### 4.6 Publisher / Subscriber 实际通信验证


启动顺序：


```text

1. ShapeType_subscription.exe

2. ShapeType_publication.exe

```


Publisher 持续输出：


```text

send a data

```


Subscriber 能够持续输出：


```text

received data

```


并打印实际接收到的 `ShapeType` 数据内容。


最终通信链路：


```text

ShapeType Publisher

        ↓

     ZRDDS 2.5.0

        ↓

ShapeType Subscriber

```


实际验证结果：


```text

Publisher → Subscriber

数据发现、发送、接收均成功

```


结果：


```text

PASS

```


这一步完成了成员 A 第一阶段的官方 DDS 发布/订阅验证。项目分工要求成员 A 先运行 ZRDDS 官方 C/C++ Pub/Sub 示例，并记录 SDK 版本、开发环境、运行命令和实际结果；当前验证已经完成。


## 5. 当前已验证的 ZRDDS 基础 API


通过官方 Publisher / Subscriber 示例，已经确认当前 ZRDDS 2.5.0 C++ API 的基本使用链路：


### Publisher


```text

DomainParticipantFactory

        ↓

DomainParticipant

        ↓

TypeSupport::register_type()

        ↓

Topic

        ↓

Publisher

        ↓

DataWriter

        ↓

write()

```


### Subscriber


```text

DomainParticipantFactory

        ↓

DomainParticipant

        ↓

TypeSupport::register_type()

        ↓

Topic

        ↓

Subscriber

        ↓

DataReader

        ↓

DataReaderListener

        ↓

take()

```


后续 `ZrddsCommunication` 将在这一官方 API 基础上进行封装。


## 6. 项目 Topic / IDL / QoS 设计


### 6.1 当前统一 Topic


项目当前规定的核心 Topic：


| Topic               | 主要 Publisher     | 主要 Subscriber      | 当前职责    |

| ------------------- | ---------------- | ------------------ | ------- |

| `UAV_STATE`         | 成员 B / 每个仿真或平台节点 | 队长 / 成员 C / 成员 D   | 无人机状态共享 |

| `COLLISION_ALERT`   | 队长 / 检测服务        | 成员 C / 成员 D        | 冲突告警    |

| `AVOIDANCE_COMMAND` | 成员 C             | 成员 B / 成员 D        | 避障控制命令  |

| `SYSTEM_STATUS`     | 成员 D             | 队长 / 成员 C / 成员 D   | 通信与实验状态 |

| `MISSION_COMMAND`   | 队长               | 成员 B / 成员 C / 成员 D | 任务指令    |


Topic 名称、字段、键字段和版本说明由成员 A 维护，业务语义由队长审核。


### 6.2 UAV_STATE 初始 QoS 方向


当前分工文档建议：


```text

History:

KEEP_LAST(1)


更新频率：

10 Hz


重点：

优先最新状态


附加：

Deadline

Lifespan


Reliability：

后续进行实测和对比

```


原因是 UAV 状态信息主要关心当前最新状态，而不是大量历史数据。收到的状态还需要结合 `timestamp_ms` 计算 StateAge，并拒绝超期或明显乱序状态。


### 6.3 其他 Topic 的 QoS 方向


`COLLISION_ALERT`：


```text

RELIABLE

KEEP_LAST

短 Lifespan

```


`AVOIDANCE_COMMAND`：


```text

RELIABLE

KEEP_LAST(1)

严格 Lifespan

```


项目后续需要继续验证：


* Reliability

* History / KEEP_LAST

* Deadline

* Lifespan

* Liveliness


而不是机械地将所有 Topic 全部配置成 `RELIABLE + KEEP_ALL`。


## 7. 与上层模块的接口边界


成员 A 负责：


```text

DDS 底层对象

Topic

IDL

QoS

ZRDDS Adapter

通信事件

公共通信接口

```


其他模块负责自己的业务节点：


```text

成员 B：

SimulationUavNode


成员 C：

AvoidanceService


成员 D：

Monitoring Node


队长：

Detection Service / 最终集成

```


其他模块不得绕过公共通信接口，直接创建 ZRDDS `DataReader` / `DataWriter`。


ZRDDS SDK 头文件和类型只允许出现在通信实现层或 PImpl 中。


## 8. 当前项目状态


### 已完成


* [x] Git SSH 环境配置

* [x] 创建 `feature/communication`

* [x] 确认 ZRDDS 2.5.0 安装环境

* [x] 找到 `zrddsgen.exe`

* [x] 完成 ShapeType IDL → C++ 代码生成

* [x] 自动生成 VS2015 x64 Pub/Sub 工程

* [x] Publisher 编译成功

* [x] Subscriber 编译成功

* [x] 解决 PDB 中间目录冲突

* [x] 解决 ZRDDS DLL 运行时缺失问题

* [x] Publisher / Subscriber 双进程实际通信成功


### 当前进行中


* [ ] 检查 `include/multi_uav/core/Types.hpp`

* [ ] 根据公共类型确定 `UAV_STATE` IDL 字段

* [ ] 建立项目 `dds/idl` 文件

* [ ] 建立项目 `dds/qos` 配置

* [ ] 实现 `ZrddsCommunication.hpp/.cpp`

* [ ] 实现两个不同 `uav_id` 的 UAV_STATE 双进程 Demo


## 9. 后续计划


按照项目规定的合并顺序，下一阶段工作为：


1. 阅读 `Types.hpp`、`ICommunication.hpp` 和现有 `MockCommunication`。

2. 确定 `UAV_STATE` 的字段、类型、单位、时间戳和键字段。

3. 建立 `dds/idl/UavState.idl`。

4. 使用 `zrddsgen.exe` 生成对应 C++ 类型。

5. 实现 `ZrddsCommunication`，同时保持 `MockCommunication` 可独立编译。

6. 实现两个独立进程、不同 `uav_id` 的通信 Demo。

7. 验证 `KEEP_LAST`、Reliability、Deadline、Lifespan、Liveliness。

8. 向成员 B/C/D 交接 Topic、IDL、QoS 和通信接口。

9. 最终与检测、避障、仿真和监控模块进行集成。


项目要求的推荐路线为：成员 A 先提交 Topic/IDL/QoS 草案和最小通信封装，再逐步与仿真、检测、避障和监控模块完成闭环集成。


