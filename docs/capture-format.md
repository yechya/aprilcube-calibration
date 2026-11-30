# Capture contract: `aprilcube.capture.v2`

An operator supplies the capture-time URDF, image observations and measured encoders. The URDF has one common root for both fixed bases; this root is the calibration world. The base-to-base transform must already be known. The solver follows each configured wrist mount link to the root, permits fixed and independently actuated revolute/continuous joints, and requires the named encoder joints to match that chain exactly. The two wrist chains may not share actuated joints. The fixed camera is stationary in the root frame.

Generate a complete example with `aprilcube-calibration demo --output demo-output` (seven axes) or add `--fixture six-axis` for a UR-style example. Neither fixture is a real robot geometry or an approved motion program.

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
| `format` | `aprilcube.capture.v2` |
| `capture_id` | UUID v4 generated once per actual capture; preserve it if moving the directory |
| `embodiment` | Human-readable identifier for the kinematics revision |
| `robot_arms` | `left` and `right` bindings. Each has the URDF `mount_link` rigidly attached to the wrist camera and an ordered list `joint_names` matching recorded encoder values. |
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
| `camera` | Profile with `serial`, 3×3 `K`, OpenCV `distortion`, and optionally 4×4 `color_from_left_ir` (IR optical → RGB optical, metres). Profiles must be constant per role across both batches. Omit IR if absent or unmeasured. |
| `requested_at_s`, `timestamp_s`, `received_at_s` | Request, exposure, and receive times, in seconds in the same verified clock domain |
| `timestamp_domain` | `global_time` (the RealSense spelling `timestamp_domain.global_time` is also accepted) |
| `encoders` | The exposure-aligned observation described below |
| `attachments` | Optional map of evidence files (`rgb`, `overlay`) to filenames inside the same sample directory. Referenced files must accompany the capture. |
| `detection` | Full JSON from `detect`, including invalid detections and their reason |

For `detect --camera`, use the same `camera` profile. The detector uses `K` and `distortion`; it does not estimate or change either. Archive raw RGB and overlays alongside the numeric records for diagnosis. The offline solver does not open the raw RGB paths.

`encoders` contains `source: "source_timestamped_encoders"`, `oracle: false`, a `timestamp_s` equal to the exposure, `source_times_by_arm` mapping each arm to `[before_s, after_s]` that actually bracketed that exposure, and `positions_rad` mapping `left`/`right` to measured joint positions interpolated at exposure time, in the exact order of `robot_arms[arm].joint_names`. Names must not repeat and both vectors must match their declared lengths. Both wrist and fixed frames require this evidence. Preserve source logs to audit the interpolation. The Python writer also archives the original bracket positions as `source_positions_rad_by_arm`. Older Nero captures may use `source: "interpolated_official_ros2_source_stamps"` with the same semantics. Do not invent time brackets or stamp commands as observations.

## Output and boundaries

- `solve` writes `aprilcube.extrinsics.v2`: `mount_from_color` holds all three matrices by camera role; `kinematics.mount_frames` names their parent links, with `fixed` mapped to the URDF root. The report also records encoder ordering, the URDF hash and training/held-out diagnostics. This is a candidate.
- `verify` writes `aprilcube.verification.v2`: both capture IDs, frozen solution hash, bounds and per-pair errors. It checks consistency on a separate placement; it cannot prove absolute world accuracy independent of the robot kinematics.
- Paths, UUIDs, hashes and completion lists preserve identity and help detect incomplete transfers. They are not a substitute for keeping the original data and do not authenticate hand-edited measurements.

## Preparing UR or Nero bindings

For UR arms, qualify the left/right links and joints in the combined URDF (e.g. `left_tool0`, `right_tool0`; `left_shoulder_pan_joint` through `left_wrist_3_joint`). Use the names and order **from your capture**; position vector index 0 always denotes index 0 of `joint_names`, not the first joint in the URDF. `demo --fixture six-axis` deliberately writes vectors in reverse chain order to illustrate this. A rigid wrist bracket may be referenced to a flange or tool link, but a mount affected by unrecorded gripper motion is not valid.

For an existing **v1** capture, work on copies of both batches. Add `robot_arms` from the original URDF and measured encoder order (the old Nero adapter wrote `left_joint1`…`left_joint7` and `right_joint1`…`right_joint7` and used each side's `*_gripper_base`); change `config.json.format` to `aprilcube.capture.v2`. Do not change UUIDs, measurements, timestamps, the URDF or the completion receipt. Run `solve` again to produce v2 extrinsics, then `verify`. The v2 CLI does not silently assume Nero bindings or reinterpret v1 extrinsics.
