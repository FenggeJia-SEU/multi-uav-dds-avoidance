# Read-only visualization data gateway

This is frontend PR1. It freezes one browser-facing JSON contract and provides
the data path required by the separate 3D dashboard PR. The gateway is a
side-channel: it cannot publish `MISSION_COMMAND`, `AVOIDANCE_COMMAND`, or any
flight-control output.

## Components

- `visualization_dds_feed` observes `UAV_STATE`, `COLLISION_ALERT`,
  `AVOIDANCE_COMMAND`, and `SYSTEM_STATUS` through the existing communication
  and global monitoring interfaces. It writes one NDJSON snapshot per interval.
- `visualization/gateway.py` uses only the Python standard library. It serves
  HTTP and WebSocket clients and provides `live`, `csv`, and `demo` sources.
- `multi_uav_visualization` is a DDS-independent keyed snapshot store and JSON
  serializer. It is unit tested without ZRDDS.

The HTTP server accepts only `127.0.0.1` or `localhost`. This PR intentionally
does not provide a LAN listener option.

Gateway `demo` positions follow a bounded continuous 20-second cycle, so a
generic client cannot lose the vehicles to unbounded synthetic motion. The PR2
dashboard treats incoming `DEMO` as permission to run its richer local scenario
laboratory; `LIVE` and `REPLAY` snapshots are always rendered as received.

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
& python .\visualization\gateway.py live --feed-executable $feed --monitor-id 9001
```

Do not pass safety values until the running algorithm/vehicle configuration is
confirmed during the later real-UAV integration work. When that configuration
is available, `--horizontal-safety-m` and `--vertical-safety-m` must be supplied
together; the gateway will otherwise keep the envelope explicitly unconfigured.

Open `http://127.0.0.1:8765/api/v1/snapshot` for an HTTP smoke check. The next
frontend PR can consume `ws://127.0.0.1:8765/ws` directly.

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
