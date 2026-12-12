#!/usr/bin/env python3
"""Run the original HITL demo_loop + SatEX + camera gates without a browser.

Real-time integration check, normally 4–6 minutes. No alternative robot model,
pose teleportation, pre-recorded replay, TCP client, or physical robot I/O.
"""

import argparse
import json
from pathlib import Path
import shutil
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import hitl_sim as server
from hitl_vision import VisionMission


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=149)
    parser.add_argument(
        "--satex-bin", default=shutil.which("satex") or server.DEFAULT_SATEX_BIN
    )
    parser.add_argument(
        "--output", type=Path, default=Path("work/hitl-vision/results.json")
    )
    args = parser.parse_args()
    server.DEMO_MODE = True
    server.SATEX_BIN = args.satex_bin
    mission = VisionMission(
        server, args.seed, map_path=args.output.with_name("remembered-map.json")
    )
    server.VISION_MISSION = mission
    server.TASK_DATA = mission.task()
    server.REACH_STOP_EVENT.clear()
    threading.Thread(target=server.demo_loop, daemon=True).start()
    started = time.monotonic()
    error = None
    try:
        mission.run()
    except Exception as exc:
        error = str(exc)
    finally:
        server.REACH_STOP_EVENT.set()
        server.send_robot_cmd("S", publish_status=False)
    result = mission.snapshot()
    result.update(
        elapsed_s=time.monotonic() - started,
        error=error,
        arm=server.get_arm_state_snapshot(),
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    passed = (
        error is None
        and result["arm"]["mission_complete"]
        and len(result["results"]) == 4
        and result["map_at_start"] == []
        and len(result["discovery_errors"]) == 16
        and max(x["error_mm"] for x in result["discovery_errors"]) < 20
        and result["stock"] == {"red": 3, "green": 3, "blue": 2}
        and len({p["cube_id"] for p in result["pickups"]}) == 4
        and len({p["truth_id"] for p in result["pickups"]}) == 4
        and all(p["source"] and p["success"] for p in result["pickups"])
    )
    print(
        json.dumps(
            {
                "success": passed,
                "remembered": result["remembered"],
                "remaining_stock": result["stock"],
                "pickups": result["pickups"],
                "deliveries": result["results"],
                "error": error,
                "elapsed_s": result["elapsed_s"],
            },
            indent=2,
        ),
        flush=True,
    )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
