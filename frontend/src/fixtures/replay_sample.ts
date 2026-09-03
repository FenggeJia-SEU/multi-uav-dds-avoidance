export const replaySampleData = [
  {
    schema_version: "0.1-draft",
    timestamp_ms: 1750000000000,
    data_mode: "REPLAY",
    safety_envelope: { min_horizontal_m: 1.0, warning_horizontal_m: 1.5, vertical_m: 2.0 },
    uavs: [
      {
        uav_id: "UAV_01",
        position_enu_m: { east: -10.0, north: 0.0, up: 3.0 },
        velocity_enu_mps: { east: 1.0, north: 0.0, up: 0.0 },
        mission_mode: "MISSION",
        planner: "ORCA",
        avoidance_active: false,
        communication_health: "HEALTHY"
      }
    ],
    alerts: []
  },
  {
    schema_version: "0.1-draft",
    timestamp_ms: 1750000100000,
    data_mode: "REPLAY",
    safety_envelope: { min_horizontal_m: 1.0, warning_horizontal_m: 1.5, vertical_m: 2.0 },
    uavs: [
      {
        uav_id: "UAV_01",
        position_enu_m: { east: 0.0, north: 0.0, up: 3.0 },
        velocity_enu_mps: { east: 1.0, north: 0.0, up: 0.0 },
        mission_mode: "MISSION",
        planner: "ORCA",
        avoidance_active: true,
        communication_health: "DEGRADED"
      }
    ],
    alerts: [
      {
        alert_id: "ALT_002",
        uav1_id: "UAV_01",
        uav2_id: "UAV_02",
        severity: "CRITICAL"
      }
    ]
  }
];