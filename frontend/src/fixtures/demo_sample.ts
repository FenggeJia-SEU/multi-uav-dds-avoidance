export const demoSampleData = {
  schema_version: "0.1-draft",
  timestamp_ms: 1750000000000,
  data_mode: "DEMO",
  safety_envelope: {
    min_horizontal_m: 1.0,
    warning_horizontal_m: 2.0,
    vertical_m: 3.0
  },
  uavs: [
    {
      uav_id: "UAV_01",
      position_enu_m: { east: 5.0, north: 10.0, up: 5.0 },
      velocity_enu_mps: { east: 0.5, north: 1.0, up: 0.0 },
      mission_mode: "NAVIGATING",
      planner: "ORCA",
      avoidance_active: false,
      communication_health: "HEALTHY"
    },
    {
      uav_id: "UAV_02",
      position_enu_m: { east: -5.0, north: 8.0, up: 5.2 },
      velocity_enu_mps: { east: -0.5, north: 0.8, up: 0.0 },
      mission_mode: "NAVIGATING",
      planner: "APF",
      avoidance_active: true,
      communication_health: "HEALTHY"
    }
  ],
  alerts: [
    {
      alert_id: "ALT_001",
      uav1_id: "UAV_01",
      uav2_id: "UAV_02",
      severity: "WARNING"
    }
  ]
};