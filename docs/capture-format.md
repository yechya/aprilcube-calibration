# Capture contract: `aprilcube.capture.v1`

The public CLI is device-agnostic on input. An operator supplies the URDF, image observations and measured encoders. The current solver expects a Nero-style kinematic tree: root `world`, links `left_gripper_base` and `right_gripper_base`, and seven actuated joints per side, named `left_joint1` through `left_joint7` and `right_joint1` through `right_joint7`. Other robot models are not supported out of the box. Generate and inspect a complete working example with `aprilcube-calibration demo --output demo-output`.

```text
fit-a/                             # separate directory for verify-b
  config.json
  kinematics.urdf                   # verified capture-time snapshot; no meshes required
  session-result.json
  samples/
    001/sample.json
    002/sample.json
    ...
```

## Batch metadata

`config.json` is an object with:

| Key | Meaning |
| --- | --- |
| `format` | `aprilcube.capture.v1` |
| `capture_id` | UUID v4 generated once per actual capture; preserve it if moving the directory |
| `embodiment` | Human-readable identifier for the kinematics revision |
| `kinematics_urdf_sha256` | SHA-256 of the actual bytes of `kinematics.urdf` |
| `cube` | Exact JSON object from the bundled [88 mm model](../src/aprilcube_calibration/aprilcube_88mm.json) |
| `cube_bounds` | `{ "center": [x,y,z], "size": [sx,sy,sz] }`, measured world-frame AABB; size is full extent, values in metres |
| `cameras` | Role-to-serial map for `left_wrist`, `right_wrist`, `fixed` |
| `heldout_every` | Hold out every Nth chronological pose per wrist (integer ≥ 2; set 4 to match the example) |
| `pose_separation_rad` | Per-joint separation based on the measured stationary encoder range; smaller differences do not count as a new pose |
| `max_frame_age_s`, `max_encoder_skew_s` | Positive, measured/approved timing bounds in seconds |

After all planned samples have been archived, record `session-result.json` with `state: "capture_complete"`, the same `capture_id`, and `sample_ids`, the exact list of completed sample directory names. Use sortable IDs in capture order. Retain failed detections; deleting samples can bias the result. If acquisition stopped early, do not mark the batch complete.

## One sample

Each `sample.json` contains `arm` (`left` or `right`) and `frames`, an object with the moving wrist role and `fixed`. Each frame contains:

| Key | Meaning |
| --- | --- |
| `camera` | Profile with `serial`, 3×3 `K`, OpenCV `distortion`, and 4×4 `color_from_left_ir` (IR optical → RGB optical, metres). Profiles must be constant per role across both batches. Use identity only for a camera with no distinct IR frame; ignore the derived IR output in that case. |
| `requested_at_s`, `timestamp_s`, `received_at_s` | Request, exposure, and receive times, in seconds in the same verified clock domain |
| `timestamp_domain` | `global_time` (the RealSense spelling `timestamp_domain.global_time` is also accepted) |
| `encoders` | The exposure-aligned observation described below |
| `detection` | Full JSON from `detect`, including invalid detections and their reason |

For `detect --camera`, use the same `camera` profile. The detector uses `K` and `distortion`; it does not estimate or change either. Archive raw RGB and overlays alongside the numeric records for diagnosis. The offline solver does not open the raw RGB paths.

`encoders` contains `source: "source_timestamped_encoders"`, `oracle: false`, a `timestamp_s` equal to the exposure, `source_times_by_arm` mapping each arm to `[before_s, after_s]` that actually bracketed that exposure, and `positions_rad` mapping `left`/`right` to 7 measured joint positions interpolated at exposure time, in joint-name order. Both wrist and fixed frames require this evidence. Preserve source logs to audit the interpolation. Older Nero captures may use `source: "interpolated_official_ros2_source_stamps"` with the same semantics. Do not invent time brackets or stamp commands as observations.

## Output and boundaries

- `solve` writes `aprilcube.extrinsics.v1`: `left_gripper_from_left_camera`, `right_gripper_from_right_camera`, `world_from_third_camera`, the capture-time URDF hash, and training/held-out diagnostics. This is a candidate.
- `verify` writes `aprilcube.verification.v1`: both capture IDs, frozen solution hash, bounds and per-pair errors. It checks consistency on a separate placement; it cannot prove absolute world accuracy independent of the robot kinematics.
- Paths, UUIDs, hashes and completion lists preserve identity and help detect incomplete transfers. They are not a substitute for keeping the original data and do not authenticate hand-edited measurements.
