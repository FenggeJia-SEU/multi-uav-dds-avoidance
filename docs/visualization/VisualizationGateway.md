# Read-only visualization data gateway

DDS Topic / QoS / event observability and the isolated-domain demonstration: [DdsObservability.md](DdsObservability.md).

This gateway includes optimization PR1 source metadata. It freezes one browser-facing JSON contract and provides
the data path required by the separate 3D dashboard PR. The gateway is a
side-channel: it cannot publish `MISSION_COMMAND`, `AVOIDANCE_COMMAND`, or any
flight-control output.

## Components

- `visualization_dds_feed` observes state, alert, command, status, formation,
  `ENVIRONMENT_MAP` and `OBJECT_DETECTION` diagnostics through the existing
  communication and monitoring interfaces. It writes one NDJSON snapshot per
  interval. Detection boxes remain outside the browser snapshot until the
  perception-fusion PR defines their map/aircraft association.
- `visualization/gateway.py` uses only the Python standard library. It serves
  HTTP and WebSocket clients and provides `live`, `csv`, and `demo` sources.
- `multi_uav_visualization` is a DDS-independent keyed snapshot store and JSON
  serializer. It is unit tested without ZRDDS.

The HTTP server accepts only `127.0.0.1` or `localhost`. This PR intentionally
does not provide a LAN listener option.

Gateway `demo` positions follow a bounded continuous 20-second cycle, so a
generic client cannot lose the vehicles to unbounded synthetic motion. The
dashboard local demo runs independently. Its real and DDS simulation views
reject `DEMO` frames; `LIVE` and `REPLAY` retain source positions.

## Browser contract

All snapshots contain these top-level fields:

| Field | Meaning |
| --- | --- |
| `schema_version` | Contract version, currently `1.0` |
| `timestamp_ms` | Snapshot time in milliseconds |
| `data_mode` | `LIVE`, `REPLAY`, or `DEMO` |
| `uavs` | Latest keyed UAV states and latest observed commands |
| `alerts` | Current active pair alerts; never reconstructed without `peer_id` |
| `system_status` | Latest status for each `reporter_id` |
| `safety_envelope` | Runtime configuration or explicit unconfigured values |
| `environment_maps` | Optional versioned roads, obstacles and inspection regions |
| `source` | Additive gateway metadata: declared origin, session, source generation/health, age policy |

ENU values are objects with `east`, `north`, and `up` fields. A live UAV is
marked `STALE` when its source timestamp is in the future or its age is greater
than `--stale-after-ms`.

Safety distances are not compiled into this component. Unless both values are
provided, the gateway emits:

```json
{
  "configured": false,
  "horizontal_m": null,
  "vertical_m": null,
  "source": "NOT_CONFIGURED"
}
```

The 20-column monitoring CSV does not contain an alert `peer_id`. CSV replay
therefore preserves per-UAV conflict metrics under `uavs[].monitoring` and
leaves `alerts` empty instead of inventing a pair.

## Endpoints

| Method and path | Result |
| --- | --- |
| `GET /api/v1/snapshot` | Latest normalized snapshot |
| `GET /api/v1/healthz` | Source and schema health |
| `GET /ws` | WebSocket text frames using the same snapshot JSON |
| `GET /` | Service discovery document |

`POST`, `PUT`, and `DELETE` return `405 read_only_gateway`.

## Run on Windows

From the repository root, deterministic demo mode requires no DDS process and
no third-party Python package:

```powershell
& python .\visualization\gateway.py demo
```

Replay an existing 20-column monitoring log:

```powershell
& python .\visualization\gateway.py csv .\system_monitoring_run.csv --speed 1.0
```

For live DDS data, first build the normal `x64-Debug-v140-ZRDDS`
configuration, then run:

```powershell
$feed = ".\out\build\x64-Debug-v140-ZRDDS\Debug\visualization_dds_feed.exe"
& python .\visualization\gateway.py live --feed-executable $feed --monitor-id 9001 --source-kind real
```

Use `--source-kind simulation` for DDS simulation publishers and select **DDS 仿真**
in the dashboard; use `--source-kind real` for the actual state bridge and select
**实机遥测**. The default `unspecified` preserves legacy CLI compatibility but is
rejected by those two dashboard views. These options label the existing stream;
they do not start simulators or connect aircraft themselves.

Do not pass safety values until the running algorithm/vehicle configuration is
confirmed. When that configuration
is available, `--horizontal-safety-m` and `--vertical-safety-m` must be supplied
together; the gateway will otherwise keep the envelope explicitly unconfigured.

Open `http://127.0.0.1:8765/api/v1/snapshot` for an HTTP smoke check. The dashboard consumes `ws://127.0.0.1:8765/ws` directly.

## Validation

Run only the gateway tests:

```powershell
Push-Location $build
& $ctest -C Debug `
  -R "visualization_snapshot_tests|visualization_gateway_tests|visualization_gateway_demo_smoke|visualization_dds_feed_help" `
  --output-on-failure
Pop-Location
```

Then run the complete suite:

```powershell
Push-Location $build
& $ctest -C Debug --output-on-failure
Pop-Location
```


## Additive source contract (schema 1.0)

`SnapshotHub` attaches `source` to HTTP/WebSocket snapshots and `--once` output.
It overwrites any upstream field of the same name; provenance comes from the
operator's gateway configuration, not source JSON claims.

| Field | Values / semantics |
| --- | --- |
| `kind` | `DEMO`, `SIMULATION`, `REAL`, `REPLAY`, `UNSPECIFIED` |
| `session_id` | Random identifier for each gateway process; not a device ID |
| `generation` | Increases for each upstream publish, unchanged on gateway heartbeat |
| `state` | `STARTING`, `HEALTHY`, `STALE`, `FAILED`, `STOPPED` |
| `last_update_age_ms` | Monotonic elapsed time since last upstream publish; null before first publish |
| `stale_after_ms` | Configured per-UAV freshness threshold |

An upstream gap exceeding `max(3000, 3 * interval_ms)` makes source health stale,
even if the WebSocket continues sending cached snapshots. `healthz` returns 503
when the source is not healthy. Feed failure/stop remains visible in cached
snapshots; CSV completion is `STOPPED` and keeps recorded timestamps. Gateway
source health is distinct from `SYSTEM_STATUS` and DDS QoS events.

Old snapshot consumers may ignore this field. Old CSV snapshots without `source`
are accepted by the replay view; unlabelled LIVE is intentionally insufficient
for real/simulation selection. Metadata is declarative, not authenticated
hardware detection. It neither isolates DDS domains nor filters mixed publishers.

All mutation endpoints remain disabled. Source selection only chooses which
incoming data the browser displays; restarting the gateway with the desired
source is an explicit terminal operation.

PR3 新增显式 `algorithm` 模式管理本机软件仿真进程；仅该模式提供 `/api/v1/simulation`，现有 `live/csv/demo` 保持只读。运行与证据边界见 [DdsAlgorithmSimulation.md](DdsAlgorithmSimulation.md)。

PR6：[DDS 故障对照与离线记录](DefenseExperiments.md) · [答辩流程与实机待验收汇总](DefenseRunbook.md)。

成员成果吸收：[场景图层、参考平面投影与 CSV 校验](MemberFrontendAdoption.md)。
