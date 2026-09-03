# Real-UAV safety envelope (PR7)

## Purpose

Initial real-aircraft tests use an explicit safety profile instead of changing
the defaults used by simulation and algorithm-comparison experiments. This
keeps historical results reproducible and gives every real-aircraft detector
and planner one reviewed source of distance parameters.

## Initial-flight values

| Value | Setting | Meaning |
| --- | ---: | --- |
| Minimum centre separation | 1.0 m | Hard combined self-plus-peer planning floor |
| Horizontal alert threshold | 1.5 m | CPA warning boundary before the planning floor |
| Vertical alert threshold | 1.0 m | CPA cylindrical-envelope vertical boundary |

All values are distances between UAV reference-point centres. The `1.0 m`
minimum is already the combined two-aircraft distance and must not be doubled
as though it were a per-aircraft radius.

The profile maps the planning floor to VO, RVO and ORCA safety radii. For
Delay-aware ORCA it maps to both the base radius and minimum effective radius,
so communication-aware inflation may increase the distance but cannot reduce
it below `1.0 m`. Alert thresholds map to the CPA detector.

The three initial-flight values are enforced lower bounds. A wider profile is
allowed only when both alert thresholds still cover its planning separation.
NaN and infinite values are rejected.

## Integration rule

Real-aircraft composition must construct configurations with
`makeRealUavDetectionConfig`, `makeRealUavOrcaConfig`,
`makeRealUavDelayAwareOrcaConfig`, or
`makeRealUavVelocityObstacleConfig`. The Windows PR8 node follows this rule and
then applies its independently validated timing and speed limits.

Default-constructed algorithm configurations remain baseline experiment
settings. This profile does not authorize flight: propellers-off command-path
testing, speed limits, geofencing, manual takeover and staged low-speed tests
remain separate controls.
