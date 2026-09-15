# Read-only 3D visualization dashboard

PR5 adds a DDS formation view with scripted triangle/line/column transitions, crossing-traffic avoidance, slot errors and recovery metrics: [DdsFormationSimulation.md](DdsFormationSimulation.md).

DDS Topic / QoS / event observability and the isolated-domain demonstration: [DdsObservability.md](DdsObservability.md).

The **预测与预警** view now prefers the C++ motion-history world model for live
ZRDDS input and retains constant-velocity analysis for validated DDS/telemetry
JSON recordings without that optional model.
It displays forecasts, CPA,
age-dependent uncertainty bounds and subsequent-trajectory evidence. See
[TrajectoryPrediction.md](TrajectoryPrediction.md) for the DDS freshness rules,
measurement definitions and pending hardware checks. These observer forecasts
do not publish commands or replace the existing DDS collision alerts.

This dashboard includes optimization PR1 (explicit data sources and reliable history). It consumes the frozen `schema_version: "1.0"` contract
from the visualization gateway and renders operational state in a browser. The
dashboard has no DDS writer, command endpoint, or flight-control action.

## Capabilities

- Three-dimensional ENU airspace view with orbit, zoom and camera reset.
- UAV position, velocity direction, target marker and recent trajectory.
- Expiring `OBJECT_DETECTION` ground footprints and source-UAV sightlines when
  the native feed can match a detection source to a fresh UAV pose.
- Active pair-conflict links with TCPA/DCPA alert cards.
- Fleet freshness, system health, communication state and recent timing trends.
- A bounded browser history with pause, seek and return-to-live: 900 frames for
  DDS algorithm experiments and the surveyed sand-table patrol, 180 frames for
  other live sources.
- Explicit DDS simulation and real-telemetry source selection. Offline replay
  is a separate playback state and preserves the recording's exact provenance.
- One-click **回放本轮** for the snapshots actually received in the current DDS
  session. It starts at the first buffered frame and follows recorded timestamps.
- The dashboard starts in real-telemetry mode and never generates fallback UAVs.
- Remote gateway reconnection is retried every three seconds. A connected socket
  alone is not considered valid telemetry or healthy DDS.
- ZRDDS-backed algorithm and patrol experiments for interactive scenarios.
- Explicit right-handed ENU mapping (`X = East`, `-Z = North`, `Y = Up`),
  colour-coded ENU axes, and camera fitting to current positions and targets.

The display does not hard-code horizontal or vertical safety distances. A
safety cylinder is rendered only when the gateway marks `safety_envelope` as
configured; otherwise the UI shows `等待实机参数`.

## Prerequisites

- Node.js with npm (Node.js 18 or newer).
- Python 3 for the gateway.
- The normal Visual Studio/ZRDDS build only when using live DDS data.

## Run on Windows

From the repository root, install the locked frontend dependencies:

```powershell
Push-Location .\visualization\dashboard
npm ci
Pop-Location
```

The dashboard has no local synthetic or CSV trajectory source. Start a
ZRDDS-backed gateway for simulation/real telemetry, then use **回放本轮**, or
open a previously exported dashboard JSON recording.

Start the dashboard in a second terminal:

```powershell
Push-Location .\visualization\dashboard
npm run dev
Pop-Location
```

Open `http://127.0.0.1:4173`. The default WebSocket endpoint is
`ws://127.0.0.1:8765/ws`. To use another loopback gateway, copy `.env.example`
to `.env.local`, change `VITE_GATEWAY_WS_URL`, then restart Vite.

Select the desired DDS source on the page. Gateway commands are documented in
[`VisualizationGateway.md`](VisualizationGateway.md).
The gateway address is editable on the page; submit **连接 / 重连** to apply it.
Changing the selection or endpoint clears the prior history.

## Operator interactions

- Drag to orbit the 3D camera, use the wheel to zoom, and right-drag to pan.
- Select a fleet card to highlight one UAV and its recent trajectory.
- After a DDS patrol has produced at least two frames, click **回放本轮** to
  replay the buffered patrol immediately. Export/open the JSON only when the
  same recording must be kept or moved to another machine.
- Use `暂停` and the bottom timeline for local review. `回到最新` resumes the
  newest incoming frame; it does not send anything to the gateway.
- Real/simulation views show an empty airspace until matching telemetry arrives.
- Disconnects and upstream stalls preserve the last position and mark it stale.
  Reconnection and gateway session changes start a new trajectory. Missing, stale
  or discontinuous position samples split trajectory lines.
- Pause keeps a fixed bounded history copy, while incoming data continues into a
  separate bounded live buffer. Return-to-latest displays that buffer.
- Other sources hold 180 frames; the scene uses the latest 120 displayed frames.
  PR3 algorithm experiments and the surveyed patrol retain and display up to
  900 frames.
  This is recent trajectory review, not full-flight recording.
- Repeated gateway heartbeats update freshness without consuming history slots.
- Camera auto-fit waits for the first nonempty snapshot.
- `监控汇总` conservatively summarizes all displayed SYSTEM_STATUS reporters.
  Missing, future, UNKNOWN or older-than-5000-ms reports display unknown. This is
  a read-only display summary, not the detection pipeline's authoritative-reporter
  decision. WebSocket connectivity does not prove DDS health.
- `状态年龄` is observation time minus source time, not measured network latency.

Live observation and offline JSON replay display the recorded planner labels,
positions, commands, monitoring values, maps, detections and alerts.

## Frontend validation

Run the dashboard tests and production build independently from the C++ suite:

```powershell
Push-Location .\visualization\dashboard
npm test
& .\node_modules\.bin\tsc.cmd --noEmit -p tsconfig.app.json
& .\node_modules\.bin\tsc.cmd --noEmit -p tsconfig.node.json
& .\node_modules\.bin\vite.cmd build
Pop-Location
```

Then run the gateway-focused and complete CTest suites exactly as documented in
[`VisualizationGateway.md`](VisualizationGateway.md). The dashboard adds no
CMake target and does not alter the existing C++/ZRDDS build graph.


## Real telemetry without flight control

The selected view expects `data_mode: LIVE` and `source.kind: REAL` from the
updated gateway, started with `live --source-kind real`. The existing route is:

ROS 2 Odometry → `tools/ros2_udp_state_bridge.py` →
`real_uav_udp_zrdds_bridge` → ZRDDS `UAV_STATE` →
`visualization_dds_feed` → gateway → dashboard.

The dashboard displays measured ENU positions and recent trajectories. It does
not infer hardware provenance, convert vendor axes again, start upstream
processes, or send flight commands. Origin is declared by the gateway operator;
see the existing [ROS 2 uplink instructions](../real_uav/Ros2UdpStateUplink.md)
and [Windows state bridge](../real_uav/RealUavUdpStateBridge.md) for the source
path. Use the actual aircraft's verified topic and axes.

Do not run simulated and real publishers with overlapping identities in the
same DDS domain: PR1's source label is not DDS domain isolation or per-UAV
provenance verification. With no aircraft connected, the real view correctly
stays empty.

## No-aircraft acceptance

1. Open the dashboard without a gateway: the default real view stays empty.
2. Select DDS simulation without a gateway: wait/disconnect message; no UAVs.
3. Run a Domain 93 patrol, wait for the three trajectories, then click
   **回放本轮**. It must start from the first retained DDS frame and preserve the
   surveyed map, UAV 7201–7203, detections and task state.
4. Pause, wait for incoming frames, and verify the selected timestamp stays fixed;
   return to latest to resume. Stop the gateway: preserve the last record.
5. Native ZRDDS and actual ROS 2 telemetry acceptance must be completed on Windows
   and the aircraft respectively. This PR's Linux tests do not substitute for them.

PR3 的 C++ 原生 DDS 算法实验、无避障对照与完整轨迹回看见 [DdsAlgorithmSimulation.md](DdsAlgorithmSimulation.md)。

PR6：[DDS 故障对照与离线记录](DefenseExperiments.md) · [答辩流程与实机待验收汇总](DefenseRunbook.md)。

成员成果吸收：[场景图层与参考平面投影](MemberFrontendAdoption.md)。
