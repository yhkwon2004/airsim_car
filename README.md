# AirSim Car Lab

AirSimNH의 Neighborhood 지도에서 차량을 시계 방향으로 순환시킨다. 차량의 현재 자세를 읽어 도로 경로를 추종하고, 코너에서 감속하며, 가까운 전방 장애물이 나타나면 제동한다.

## VS Code에서 실행

1. **터미널 → 작업 실행 → 차량 0 · AirSim 열기**를 실행한다. 차량 선택 창에서 **예(Y)**를 누른다.
2. **터미널 → 새 터미널**로 숫자 조작 메뉴를 연다.

| 키 | 동작 |
| --- | --- |
| `0` | 브레이크를 걸고 대기 |
| `1` | AirSim 차량을 출발 위치로 초기화 |
| `2` | 도로 경로를 계속 순환 |
| `3` | 세 바퀴 주행 후 정지 |
| `4` | 현재 위치와 속도 표시 |
| `9` | 정지 후 콘솔 종료 |

일반 셸은 새 터미널의 프로필 목록에서 **PowerShell**을 선택한다. 다른 컴퓨터에서는 Python 3.12로 아래 명령을 실행하고 AirSim 설치 위치가 다르면 `start-sim.ps1`의 `-AirSimExe`에 경로를 지정한다.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m car_lab drive --laps 3 --reset
```

## 주행 방식

차량의 NED 위치·방향과 `neighborhood.json`의 폐곡선을 사용한다. Pure Pursuit가 도로를 따라갈 조향량을 계산하고, 경로 곡률과 전방 깊이에 따라 가속·제동량을 줄인다. 차량은 AirSim의 조향·가속·제동 API로 이동한다. 경로를 이탈하거나 차량 충돌이 감지되면 정지한다. 순환 거리는 경로상의 누적 진행 거리로 센다. [AirSim 차량 API](https://microsoft.github.io/AirSim/apis/#apis-for-car)

매 실행을 별도 `runs/` 폴더에 저장한다. `telemetry.csv`에는 시뮬레이터 타임스탬프, 차량 위치, 속도, 경로 오차, 전방 깊이, 조작량이 들어 있다. `report.json`에는 완주 횟수, 실제 주행 거리, 충돌 여부, 종료 사유가 들어 있다.
