"""Drive, inspect, or control a simulated AirSim car."""
import argparse
from dataclasses import asdict
from pathlib import Path
import json
import sys

from .drive import CRUISE_MPS, drive, run_folder
from .route import DEFAULT_ROUTE, Route
from .sim import Car, PORT


def console(car, route, cruise):
    if sys.platform != "win32" or not sys.stdin.isatty():
        raise SystemExit("Windows 대화형 터미널에서 실행하세요.")
    import msvcrt

    def read():
        key = msvcrt.getwch()
        if key in ("\x00", "\xe0"):
            msvcrt.getwch()
            return ""
        return key

    def check():
        while msvcrt.kbhit():
            key = read()
            if key in ("0", "1", "9"):
                return key
        return ""

    print("차량 모드 연결 · 0 정지 / 1 초기화 / 2 연속 순환 / 3 세 바퀴 / 4 상태 / 9 종료", flush=True)
    car.enable()
    car.park()
    try:
        while True:
            key = read()
            if key in ("2", "3"):
                report, key = drive(car, route, 0 if key == "2" else 3, cruise, run_folder(), check_key=check)
                if report["error"]:
                    return 1
            if key == "0":
                car.park()
                print("정지 요청 · 브레이크 유지", flush=True)
            elif key == "1":
                car.call("reset")
                car.enable()
                car.park()
                print("차량 초기화 완료", flush=True)
            elif key == "4":
                s = car.state()
                print(f"X {s.x:.1f} m · Y {s.y:.1f} m · 속도 {s.speed:.1f} m/s", flush=True)
            elif key == "9":
                return 0
    except KeyboardInterrupt:
        return 0
    finally:
        car.park()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("probe", "drive", "console"):
        p = sub.add_parser(name)
        p.add_argument("--port", type=int, default=PORT)
        if name != "probe":
            p.add_argument("--route", type=Path, default=DEFAULT_ROUTE)
            p.add_argument("--speed", type=float, default=CRUISE_MPS, help="Cruise cap in m/s")
        if name == "drive":
            p.add_argument("--laps", type=int, default=0, help="0 means continuous")
            p.add_argument("--timeout", type=float, default=0.0)
            p.add_argument("--out", type=Path)
            p.add_argument("--reset", action="store_true", help="Reset to the map start before the drive")
        if name == "probe":
            p.add_argument("--image", type=Path)
    args = parser.parse_args()
    try:
        with Car(args.port) as car:
            if args.command == "probe":
                print(json.dumps(asdict(car.state())), flush=True)
                if args.image:
                    args.image.parent.mkdir(parents=True, exist_ok=True)
                    args.image.write_bytes(car.camera())
                return 0
            if not 1.0 <= args.speed <= 9.0:
                parser.error("--speed must be between 1 and 9 m/s")
            route = Route(args.route)
            if args.command == "console":
                return console(car, route, args.speed)
            if args.laps < 0 or not 0.0 <= args.timeout < float("inf"):
                parser.error("--laps and --timeout must be nonnegative")
            if args.reset:
                car.state()
                car.call("reset")
            report, _ = drive(car, route, args.laps, args.speed, args.out or run_folder(), args.timeout)
            return 0 if report["status"] in ("completed", "operator") and not report["error"] else 1
    except (OSError, ValueError, RuntimeError) as error:
        print(f"AirSim 차량 세션 확인 · {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
