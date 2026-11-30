"""Public CLI for offline calibration; never connects to devices."""

import argparse
import json
import sys
from importlib.metadata import version
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description="Calibrate two wrist cameras and a fixed camera with an AprilCube")
    parser.add_argument("--version", action="version", version=version("aprilcube-calibration"))
    commands = parser.add_subparsers(dest="command", required=True)
    demo_cmd = commands.add_parser("demo", help="run the full offline pipeline on synthetic data")
    demo_cmd.add_argument("--output", required=True, type=Path, help="new output directory")
    demo_cmd.add_argument("--fixture", choices=("seven-axis", "six-axis"), default="seven-axis")
    detect = commands.add_parser("detect", help="detect AprilCube corners in a saved RGB image")
    for key in ("image", "camera", "output"):
        detect.add_argument("--" + key, required=True, type=Path)
    bindings = commands.add_parser("bindings", help="inspect the wrist URDF chains and their shared world frame")
    bindings.add_argument("--urdf", required=True, type=Path)
    for arm in ("left", "right"):
        bindings.add_argument(f"--{arm}-mount", required=True)
    check = commands.add_parser("check", help="report readiness of a complete capture without fitting")
    check.add_argument("--run", required=True, type=Path)
    check.add_argument("--purpose", choices=("fit", "verify"), default="fit")
    pipeline = commands.add_parser("pipeline", help="check, solve and verify two complete captures in one command")
    pipeline.add_argument("--config", required=True, type=Path)
    pipeline.add_argument("--output", required=True, type=Path, help="new output directory")
    solve_cmd = commands.add_parser("solve", help="solve three camera extrinsics from a complete capture")
    verify_cmd = commands.add_parser("verify", help="validate frozen extrinsics on a second capture")
    for cmd in (solve_cmd, verify_cmd):
        cmd.add_argument("--run", required=True, type=Path)
        cmd.add_argument("--output", required=True, type=Path, help="new report JSON")
    verify_cmd.add_argument("--solution", required=True, type=Path)
    for metric in ("translation-mm", "rotation-deg", "reprojection-px"):
        verify_cmd.add_argument("--max-" + metric, required=True, type=float)
    args = parser.parse_args()
    try:
        if args.command == "bindings":
            from .api import describe_urdf

            print(json.dumps(describe_urdf(args.urdf, {"left": args.left_mount, "right": args.right_mount})))
            return 0
        if args.command == "check":
            from .api import check_capture

            result = check_capture(args.run, args.purpose)
            print(json.dumps(result))
            return int(not result["ready"])
        if args.command == "pipeline":
            from .api import run_pipeline

            result = run_pipeline(args.config, args.output)
            print(json.dumps(result))
            return int(result["status"] != "cross_view_passed_requires_physical_check")
        if args.command == "detect":
            import cv2

            from .contract import write_json
            from .geometry import Cube

            image = cv2.imread(str(args.image))
            if image is None:
                raise ValueError("could not read the RGB image")
            result, overlay = Cube().detect(image, json.loads(args.camera.read_text()))
            args.output.mkdir(parents=True, exist_ok=False)
            write_json(args.output / "detection.json", result)
            if not cv2.imwrite(str(args.output / "detected.png"), overlay):
                raise OSError("could not write detection overlay")
            print(json.dumps({key: value for key, value in result.items() if key in (
                "valid", "marker_ids", "faces", "corner_count", "reprojection_rms_px", "reason",
            )}))
            return int(not result["valid"])
        if args.command == "demo":
            from .demo import demo

            result = demo(args.output, args.fixture)
        else:
            from .geometry import solve, verify

            if args.command == "solve":
                result = solve(args.run, args.output)
            else:
                result = verify(args.run, args.solution, args.output, {
                    "translation_mm": args.max_translation_mm, "rotation_deg": args.max_rotation_deg,
                    "reprojection_px": args.max_reprojection_px,
                })
        summary = {"output": str(args.output), "status": result["status"], "capture_id": result["capture_id"]}
        if args.command == "demo":
            summary["synthetic"] = True
        if "observed_max" in result:
            summary["observed_max"] = result["observed_max"]
        print(json.dumps(summary))
        return int(result["status"] == "cross_view_failed")
    except (KeyError, TypeError, ValueError, RuntimeError, OSError, ImportError) as error:
        print(f"{type(error).__name__}: {error}", file=sys.stderr)
        return 1
