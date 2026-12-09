"""Exercise the real AirSim controller with a spawned static or approaching cube."""
import argparse
import csv
import json
from pathlib import Path
from time import sleep

from .drive import CRUISE_MPS, drive, run_folder
from .route import Route
from .sim import Car


def vector(x, y, z):
    return dict(x_val=x, y_val=y, z_val=z)


def scenario(kind, out):
    moving = kind == "approach"
    route = Route()
    actor_x = 43.0 if moving else 32.0
    road_y = -0.55
    velocity = 8.0 if moving else 0.0
    samples = []
    move_start = None
    stop_frames = 0
    done = False
    captured = False
    pose = {
        "position": vector(actor_x, road_y, -0.72),
        "orientation": {**vector(0.0, 0.0, 0.0), "w_val": 1.0},
    }

    def update(car, state, elapsed):
        nonlocal move_start, stop_frames, done, captured
        if moving and move_start is None and state.x >= 18.0:
            move_start = state.time_ns
        if move_start is not None:
            t = (state.time_ns - move_start) / 1e9
            pose["position"]["x_val"] = max(29.0, actor_x - velocity * t)
            if not car.call("simSetObjectPose", actor, pose, True):
                raise RuntimeError("The scenario object could not be moved")
        x = pose["position"]["x_val"]
        samples.append((round(elapsed, 4), state.time_ns, x, state.x, state.y, state.speed))
        if not captured and x - state.x < 14.0:
            (out / "obstacle.png").write_bytes(car.camera())
            captured = True
        stopped = moving and x == 29.0 and state.speed < 0.15
        stop_frames = stop_frames + 1 if stopped else 0
        done = stop_frames >= 6 if moving else state.x > x + 7 and abs(state.y - road_y) < 0.4

    with Car() as car:
        car.reset()
        actor = car.call("simSpawnObject", "CarLabScenario", "Cube", pose,
                         vector(1.0 if moving else 0.7, 5.4 if moving else 0.7, 1.2), False)
        if not actor:
            raise RuntimeError("AirSim did not create the Cube asset")
        try:
            sleep(0.25)
            actual = car.call("simGetObjectPose", actor)["position"]
            if abs(actual["x_val"] - actor_x) > 0.05:
                raise RuntimeError("Scenario object did not reach its start pose")
            report, _ = drive(car, route, 0, CRUISE_MPS, out, timeout=36.0,
                              check_key=lambda: "scenario_done" if done else "",
                              before_plan=update)
        finally:
            if not car.call("simDestroyObject", actor):
                raise RuntimeError(f"Could not remove scenario object {actor}")

    with (out / "actor.csv").open("w", encoding="utf-8", newline="") as stream:
        log = csv.writer(stream)
        log.writerow(("elapsed_s", "sim_time_ns", "actor_x_m", "car_x_m", "car_y_m", "car_speed_mps"))
        log.writerows(samples)
    decisions = report["decisions"]
    intended_action = (decisions.get("emergency_brake", 0) if moving else
                       decisions.get("avoid_left", 0) + decisions.get("avoid_right", 0))
    success = done and report["status"] == "operator" and not report["error"] and bool(intended_action)
    result = {
        "scenario": kind, "passed": success, "object_speed_mps": velocity,
        "object_start_x_m": actor_x, "min_longitudinal_gap_m": min(
            (x - ego_x for _, _, x, ego_x, _, _ in samples if x >= ego_x), default=None),
        "final_car_speed_mps": report["stop_speed_mps"],
    }
    (out / "scenario.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result), flush=True)
    return 0 if success else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("static", "approach"))
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    raise SystemExit(scenario(args.kind, args.out or run_folder()))
