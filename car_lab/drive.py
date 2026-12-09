"""Run a real AirSim car on the surveyed cyclic route and record each control cycle."""
from datetime import datetime
from collections import Counter
from math import hypot, inf, isfinite
from pathlib import Path
from time import monotonic, perf_counter, sleep
import csv
import json
import sys

from .sim import Car
from .predict import Predictor

PERIOD_S = 0.10
CORRIDOR_M = 2.6
CRUISE_MPS = 8.2


def run_folder():
    return Path("runs") / datetime.now().strftime("%Y%m%d-%H%M%S-%f")


def drive(car, route, laps, cruise, out, timeout=0.0, check_key=None, before_plan=None):
    out.mkdir(parents=True, exist_ok=False)
    car.enable()
    started = monotonic()
    reason = "interrupted"
    collision = None
    previous = None
    total = progress = worst = max_speed = 0.0
    shortest_ttc = inf
    completed = count = 0
    decisions = Counter()
    predictor = Predictor()
    key = ""
    stop_speed = None
    print(f"{route.name} · {route.length:.1f} m/바퀴 · "
          f"{str(laps)+'바퀴' if laps else '연속 순환'} · {out}", flush=True)
    path = out / "telemetry.csv"
    fields = ("elapsed_s", "sim_time_ns", "x_ned_m", "y_ned_m", "speed_mps", "route_progress_m",
              "path_error_m", "center_ttc_s", "offset_m", "moving_clusters", "target_speed_mps",
              "steering", "throttle", "brake", "decision", "planning_ms", "laps")
    error = None
    try:
        car.park()
        with path.open("w", newline="", encoding="utf-8") as stream:
            log = csv.DictWriter(stream, fieldnames=fields)
            log.writeheader()
            last_time_bucket = -1
            last_mode = ""
            speed_integral = 0.0
            unchanged = 0
            while True:
                tick = monotonic()
                elapsed = tick - started
                if check_key is not None:
                    key = check_key()
                if key:
                    reason = "operator"
                    break
                if timeout and elapsed >= timeout:
                    reason = "timeout"
                    break
                state = car.state()
                collision = car.collision()
                if collision:
                    reason = "collision"
                    break
                s, lateral = route.locate(state, previous)
                if previous is None:
                    origin = s
                    prior_state = state
                if lateral > CORRIDOR_M:
                    reason = "off_route"
                    worst = max(worst, lateral)
                    break
                if state.time_ns < prior_state.time_ns:
                    reason = "sim_reset"
                    break
                unchanged = unchanged + 1 if state.time_ns == prior_state.time_ns else 0
                if unchanged > 4:
                    reason = "stale_telemetry"
                    break
                total += hypot(state.x - prior_state.x, state.y - prior_state.y)
                max_speed = max(max_speed, state.speed)
                worst = max(worst, lateral)
                progress = max(progress, s - origin)
                lap = int(progress / route.length)
                if lap > completed:
                    completed = lap
                    print(f"\n{lap}바퀴 완료 · {total:.0f} m · {elapsed:.1f} s", flush=True)
                if laps and completed >= laps:
                    reason = "completed"
                    break
                if before_plan is not None:
                    before_plan(car, state, elapsed)
                # The legacy Car pawn reports its road-level reference in NED.
                points, stamp = car.obstacles(state.z)
                if abs(stamp - state.time_ns) > 600_000_000:
                    reason = "stale_depth"
                    break
                plan_started = perf_counter()
                predictor.observe(points, stamp, state)
                plan = predictor.choose(route, state, s, route.target_speed(s, cruise), cruise)
                planning_ms = (perf_counter() - plan_started) * 1000
                steering, _ = route.steer(state, s, plan.offset)
                mode, target = plan.mode, plan.speed
                shortest_ttc = min(shortest_ttc, plan.ttc)
                delta = target - state.speed
                dt = min(0.25, max(0.02, (state.time_ns - prior_state.time_ns) / 1e9))
                speed_integral = min(1.9, max(0.0, speed_integral + delta * dt))
                throttle = min(0.78, max(0.0, 0.09 + 0.29 * delta + 0.22 * speed_integral))
                brake = min(1.0, max(0.14, -0.55 * delta)) if delta < -0.22 else 0.0
                if mode == "emergency_brake" or (target == 0 and state.speed < 0.25):
                    brake = 1.0
                if brake or target <= 0:
                    throttle = 0.0
                    speed_integral = 0.0
                if check_key is not None:
                    key = check_key()
                    if key:
                        reason = "operator"
                        break
                car.control(steering, throttle, brake)
                log.writerow(dict(zip(fields, (
                    round(elapsed, 4), state.time_ns, round(state.x, 4), round(state.y, 4),
                    round(state.speed, 4), round(progress, 4), round(lateral, 4),
                    round(plan.ttc, 2) if isfinite(plan.ttc) else "", plan.offset, plan.moving,
                    round(target, 3), round(steering, 4), round(throttle, 4), round(brake, 4),
                    mode, round(planning_ms, 2), completed,
                ), strict=True)))
                count += 1
                decisions[mode] += 1
                bucket = int(elapsed / (0.20 if sys.stdout.isatty() else 3.0))
                if bucket != last_time_bucket or mode != last_mode:
                    ttc = f"{plan.ttc:.1f}s" if isfinite(plan.ttc) else "clear"
                    line = (f"{elapsed:5.1f}s | {mode:16} | {state.speed*3.6:4.1f}/{target*3.6:4.1f} km/h | "
                            f"steer {steering:+.2f} gas {throttle:.2f} brake {brake:.2f} | "
                            f"TTC {ttc:5} offset {plan.offset:+.2f}m moving {plan.moving:2} | "
                            f"err {lateral:.2f}m {planning_ms:.0f}ms | {completed} lap")
                    print(line, flush=True)
                    stream.flush()
                    last_time_bucket = bucket
                    last_mode = mode
                prior_state, previous = state, s
                sleep(max(0.0, PERIOD_S - (monotonic() - tick)))
    except KeyboardInterrupt:
        reason = "operator"
    except (OSError, RuntimeError, ValueError) as exc:
        error = str(exc)
        reason = "sim_error"
    finally:
        try:
            car.park()
            for _ in range(40):
                stop_speed = car.state().speed
                if stop_speed < 0.15:
                    break
                sleep(0.10)
            collision = collision or car.collision()
        except (OSError, RuntimeError) as exc:
            error = error or str(exc)
            # A new TCP stream avoids a stale RPC reply after a read timeout.
            try:
                with Car(car.port) as recovery:
                    recovery.park()
            except (OSError, RuntimeError) as recovery_error:
                error = f"{error}; recovery brake: {recovery_error}"
        if collision:
            reason = "collision"
        report = {
            "status": reason, "route": route.name, "loop_length_m": round(route.length, 3),
            "requested_laps": laps, "completed_laps": completed, "collision": collision,
            "controlled_samples": count, "driven_m": round(total, 3),
            "route_progress_m": round(progress, 3), "elapsed_s": round(monotonic() - started, 3),
            "max_path_error_m": round(worst, 3), "max_speed_mps": round(max_speed, 3),
            "min_center_ttc_s": round(shortest_ttc, 2) if isfinite(shortest_ttc) else None,
            "decisions": dict(decisions),
            "stop_speed_mps": stop_speed, "error": error,
        }
        (out / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
        print(json.dumps(report, ensure_ascii=False), flush=True)
    return report, key
