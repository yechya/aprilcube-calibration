"""One-command offline pipeline built from the same public stages."""

import json
from pathlib import Path
from uuid import UUID

import cv2

from .contract import write_json
from .geometry import check_capture, solve, validate_limits, verify


def run_pipeline(config, output):
    """Run the offline SOP from two completed capture.v2 batches and explicit limits."""
    config, output = Path(config).resolve(), Path(output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = {"status": "pipeline_failed", "stage": "configure", "outputs": {}}
    try:
        session = json.loads(config.read_text())
        limits = session["limits"]
        validate_limits(limits)
        fit_run, verify_run = (config.parent / session[name] for name in ("fit_run", "verify_run"))
        summaries = {}
        for purpose, run in (("fit", fit_run), ("verify", verify_run)):
            report["stage"] = "check_" + purpose
            summary = check_capture(run, purpose)
            name = purpose + "-check.json"
            write_json(output / name, summary)
            report["outputs"][purpose + "_check"] = name
            if not summary["ready"]:
                raise ValueError(";".join(summary["issues"]))
            summaries[purpose] = summary
        if UUID(summaries["fit"]["capture_id"]) == UUID(summaries["verify"]["capture_id"]):
            raise ValueError("verification_requires_separate_capture")
        report["stage"] = "solve"
        solve(fit_run, output / "extrinsics.json")
        report["outputs"]["extrinsics"] = "extrinsics.json"
        report["stage"] = "verify"
        result = verify(verify_run, output / "extrinsics.json", output / "verification.json", limits)
        report.update(status=result["status"], observed_max=result["observed_max"], limits=limits)
        report["outputs"]["verification"] = "verification.json"
    except (KeyError, TypeError, ValueError, RuntimeError, OSError, cv2.error) as error:
        report["error"] = str(error)
    write_json(output / "pipeline.json", report)
    return report
