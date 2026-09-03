# Read-only 3D visualization dashboard

This is frontend PR2. It consumes the frozen `schema_version: "1.0"` contract
from the visualization gateway and renders operational state in a browser. The
dashboard has no DDS writer, command endpoint, or flight-control action.

## Capabilities

- Three-dimensional ENU airspace view with orbit, zoom and camera reset.
- UAV position, velocity direction, target marker and recent trajectory.
- Active pair-conflict links with TCPA/DCPA alert cards.
- Fleet freshness, system health, communication state and recent timing trends.
- A bounded 180-frame browser history with pause, seek and return-to-live.
- Explicit `LIVE`, `REPLAY` and `DEMO` source labels.
- Automatic, clearly labelled demo fallback while the loopback gateway is
  unavailable. Gateway reconnection is retried every three seconds.
- A deterministic local scenario laboratory covering head-on, crossing,
  overtaking, three-UAV convergence, and mission recovery presentations.
- APF, VO, RVO, ORCA, and Delay-aware ORCA presentation switches. These
  produce bounded, representative paths for UI demonstrations; they are not
  benchmark results and do not execute the C++ planners in the browser.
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

Start a gateway source in one PowerShell terminal. Demo mode requires no DDS
process:

```powershell
python .\visualization\gateway.py demo
```

Start the dashboard in a second terminal:

```powershell
Push-Location .\visualization\dashboard
npm run dev
Pop-Location
```

Open `http://127.0.0.1:4173`. The default WebSocket endpoint is
`ws://127.0.0.1:8765/ws`. To use another loopback gateway, copy `.env.example`
to `.env.local`, change `VITE_GATEWAY_WS_URL`, then restart Vite.

CSV replay and live ZRDDS use the gateway commands documented in
[`VisualizationGateway.md`](VisualizationGateway.md); the dashboard command is
unchanged.

## Operator interactions

- Drag to orbit the 3D camera, use the wheel to zoom, and right-drag to pan.
- Select a fleet card to highlight one UAV and its recent trajectory.
- In `DEMO`, choose one of the five standard scenarios and five planner
  presentations. Each run moves for 18 seconds, holds at the goals for three
  seconds, then clears its trajectory and restarts within the same bounded
  airspace. `重新开始` resets the selected run immediately.
- Use `暂停` and the bottom timeline for local review. `回到最新` resumes the
  newest incoming frame; it does not send anything to the gateway.
- Treat `网关未连接 · 演示模式` as synthetic data, not vehicle telemetry.

`LIVE` and `REPLAY` continue to display gateway-provided planner labels,
positions, commands, monitoring values, and alerts. The scenario laboratory is
shown only for `DEMO`, and it adds no write path to DDS, the gateway, or flight
control.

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
