# Issue #6 — Final LiDAR Geometry Investigation Assessment

**Issue:** [#6 — Check Lidar and mapping geometry](https://github.com/AlexisWiasmitinow/HorseShitBot/issues/6)

**Implemented by:** [PR #29 — October 1 LiDAR geometry validation workflow](https://github.com/AlexisWiasmitinow/HorseShitBot/pull/29)

**Full technical report:** [October 1, 2026 LiDAR Geometry, TF, Odometry & Mapping Validation Report](lidar_geometry_validation_oct1_2026.md)

## Objective

Issue #6 requested a program and repeatable process for determining whether the
robot's LiDAR and mapping geometry are correct. Its original scope was to:

- check LiDAR distance scale and angular orientation;
- determine the LiDAR's alignment relative to the robot and a suitable
  orientation for recording and mapping;
- detect rotated, mirrored, shifted, or cropped scans;
- verify `base_link -> laser`, `/scan`, `/tf`, `/tf_static`, and `/odom`;
- compare generated maps with physical dimensions; and
- separate errors caused by the LiDAR, TF, odometry, bag recording, and mapper
  configuration.

## Completed work

PR #29 merged a hardware-independent validation workflow based on the October 1,
2026 recordings. The completed work includes:

- read-only MCAP inventory, integrity checks, timestamp-based deduplication, and
  isolated replay tooling;
- offline correction and comparison of raw versus REP-103-compatible scan
  handedness;
- scan-to-scan registration, stationary-interval qualification, wall fitting,
  uncertainty reporting, and physical-reference comparison;
- physical room measurements stored in
  `src/horseshitbot/config/room_measurements_oct1.yaml`, with uncertain values
  and the `0.278 m` longitudinal discrepancy preserved rather than adjusted;
- occupancy-map rendering, RViz support, and a browser viewer for raw/corrected
  scans, map geometry, physical references, and exported measurements; and
- regression tests for scan reflection, geometry, map coordinates, room
  measurements, replay metadata, and the browser backend.

The workflow and operating instructions are documented in
[October 1, 2026 LiDAR Mapping](oct1_lidar_mapping.md). Source rosbags remain
external and were not committed or modified.

## Measurement results

The accepted comparison uses step-trimmed planar wall fits across **nine
qualified stationary intervals** (`462` stationary scans total). Each interval,
not each temporally correlated scan, is treated as an independent pose unit.

| Reference | Physical | LiDAR | Error |
|---|---:|---:|---:|
| Upper width W1 | 3.117 m | 3.1688 m | +5.18 cm |
| Middle width W2 | 3.272 m | 3.3145 m | +4.25 cm |
| Lower width W3 | 3.137 m | 3.1302 m | -0.68 cm |
| Wall step | 15.50 cm | 14.57 cm | -0.93 cm |

An earlier apparent mean error of approximately `1 mm` was rejected. It came
from selecting Scan #103 after ranking all `802` scans by closeness to the known
room dimensions. That post-hoc selection was biased toward the desired answer.
The selected scan was also recorded while the robot was translating and
rotating, and its left-wall fit was contaminated by a recess. The final method
instead uses target-free geometric quality gates and the nine stationary
intervals. Consequently, the `1 mm` result is not evidence of sensor accuracy.

## Technical findings

### Completed investigation

- **Historical scan handedness:** The historical driver placed native
  clockwise-increasing angles into a `LaserScan` with a positive angular
  increment. This reflects the scan relative to REP-103. Offline tooling
  verifies and applies the lossless index reflection without changing ranges.
- **Historical static TF capture:** The October 1 bags declare `/tf_static` but
  contain no messages on that topic. The configured transform can be injected
  for diagnostic replay, but the physical mounting pose cannot be recovered
  from those recordings.
- **Historical duplicate messages:** Every unique `/scan`, `/odom`, and `/tf`
  message in the primary bag appears twice. The analysis detects and
  deterministically deduplicates identical messages and rejects conflicting
  duplicate payloads.
- **Wheel odometry:** Recorded open-loop wheel odometry overstates heading
  changes relative to IMU and scan registration, causing severe rotational
  smearing.
- **SLAM geometry:** ICP-assisted diagnostic odometry produces a recognizable
  map, but drift and duplicated wall layers remain. The full-room occupancy map
  is therefore not a metric calibration reference.

These findings answer the diagnostic questions in Issue #6 and identify which
subsystems produced the observed distortion.

### Unresolved fixes and certification

- The current production scan angular convention has not been physically
  certified against the robot's forward direction. The production driver still
  requires a dedicated correction and supervised orientation test.
- The exact `base_link -> laser` translation, yaw, and physical index direction
  remain unverified on the chassis.
- Absolute one-way range calibration remains inconclusive. The `W1`/`W2`
  offsets may be affected by measurement height and baseboards or by a range
  bias; the evidence does not justify applying a calibration constant.
- Full-room SLAM accuracy remains limited by wheel-odometry error and
  accumulated registration drift.
- Current recorder code includes `/tf_static` handling and avoids the historical
  duplicate-subscription pattern, but a new physical recording is still needed
  to certify that production bags contain one valid stream and the required
  static transform.

The investigation is complete; these hardware/software corrections and
production validation steps are not.

## Validation

PR #29 reported the following validation at the time it was prepared:

- **18 focused LiDAR tests passed**
- **126 unit tests passed**
- **ROS 2 build succeeded**

Those are historical PR #29 results. They were reviewed for this assessment but
were **not rerun** while preparing this documentation-only proposal.

## Final recommendation

Close Issue #6 **as a completed investigation and validation workflow**, subject
to supervisor approval and merge of the documentation PR containing this
assessment. The issue's requested diagnostic program now exists, the historical
dataset has been analyzed against physical references, and the principal error
sources have been identified.

Closure must not be interpreted as certification that:

- the robot's LiDAR has fully calibrated absolute range accuracy;
- the production `/scan` orientation is correct on the physical robot; or
- full-room production SLAM has validated metric accuracy.

Recommended follow-up tracking:

1. Use existing [Issue #23 — Verify sensor fusion for navigation](https://github.com/AlexisWiasmitinow/HorseShitBot/issues/23)
   for wheel-odometry, IMU/LiDAR fusion, and navigation-drift validation.
2. Open a focused issue for production scan-handedness correction and supervised
   forward/left/right orientation verification.
3. Open a focused calibration issue for beam-height room measurements,
   one-way `1.000 m` and `2.500 m` range checks, and physical mounting-pose
   measurement.
4. Track a new production-bag acceptance recording that verifies `/scan`,
   `/odom`, `/tf`, and `/tf_static` counts and QoS behavior after the recorder
   changes.

These follow-ups should be reviewed before creating new issues so they do not
duplicate existing work.
