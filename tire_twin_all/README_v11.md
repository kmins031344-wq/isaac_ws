# tire_cell_v11 — v10 + ISO 안전 규정 + 타이어 교체 1초 + 비전은 PC2만

작성일: 2026-11-30
기준 버전: `isaac_ws_cmp.zip`의 `tire_cell_v10` (RANSAC 비전 비교본)

## 무엇이 바뀌었나

1. **이름을 전부 v11로 바꿈.** 폴더, 파일, 모듈, 함수, 환경 변수, 씬 파일 이름이 모두 v11입니다.
2. **ISO 안전 규정 반영** (`build_v11.py`)
3. **타이어 교체 1초** (`v11_layout.py`)
4. **비전 좌표는 PC2만 계산** (`cell_v11.py`, `vision_node.py`)

### 4. 비전 좌표는 PC2만 계산

Isaac(PC1)은 카메라 그림을 ROS 2로 보내기만 하고, 휠·허브 좌표, 차량 스캔, 장착 확인은 **모두 PC2 비전 노드가 계산해서 돌려준 값**으로 움직입니다. Isaac 안에서 대신 계산하는 경로(v10의 "노드 없으면 Isaac 계산", "2.5초 안에 답 없으면 Isaac 계산")는 꺼져 있습니다.

| 상황 | v10 | v11 |
| --- | --- | --- |
| PC2 노드가 없음 | Isaac이 계산하고 계속 진행 | **로봇이 제자리에서 기다림** (계획 시계 멈춤). 노드가 켜지면 그때 보내고 진행 |
| PC2 답이 늦음 | 2.5초 뒤 Isaac이 계산 | **답이 올 때까지 기다림** |
| 차량 스캔 (61장) | Isaac이 장마다 검출 | 장마다 PC2로 보내고, 스캔이 끝나면 답이 다 올 때까지 기다렸다가 결과를 씀 (한 장 답이 10초 넘게 없으면 그 장만 버림) |
| 장착 확인 (look_seat) | 항상 Isaac 계산 | PC2 계산. PC2가 확인값을 안 보내면 실패로 보고 셀 정지 (안전) |
| PC2가 휠을 못 찾음 | 계획 위치로 진행 | 같음 (계획 위치로 진행) |

- 기다리는 동안 10초마다 `vision_wait` 기록이 남습니다 ("no PC2 vision node listening..." 또는 "waiting for PC2 vision reply...").
- 기다린 시간 합계는 `summary.json`의 `vision_hold_s`에 남습니다. 계획 시각(`t_sim`)에는 들어가지 않습니다.
- **PC2는 반드시 v11의 `vision_node.py`를 써야 합니다.** v10 노드는 토픽은 같아서 연결은 되지만, 장착 확인 값을 보내지 않아 셀이 look_seat에서 멈춥니다.
- 예전 방식으로 돌리려면: `install(..., vision_remote_only=False)` 또는 `ctl.vision_remote_only = False`
- TF만 쓰는 실행(`vision=False`)은 보정용 촬영을 기다리지 않습니다. 장착 확인만 PC2를 기다립니다.

### 1. 이름 바꾸기

| v10 | v11 |
| --- | --- |
| `tire_cell_v10/` | `tire_cell_v11/` |
| `cell_v10.py`, `plan_v10.py`, `build_v10.py`, `run_v10.py`, `demo_v10.py`, `vision_v10.py`, `ros_bridge_v10.py` | `cell_v11.py`, `plan_v11.py`, `build_v11.py`, `run_v11.py`, `demo_v11.py`, `vision_v11.py`, `ros_bridge_v11.py` |
| `v10_layout.py`, `v10_gripper.py`, `wheel_gripper_4jaw_v10.usda` | `v11_layout.py`, `v11_gripper.py`, `wheel_gripper_4jaw_v11.usda` |
| `tire_cell_v10.usdc`, `tire_cell_v10_demo*.usda` | `tire_cell_v11.usdc`, `tire_cell_v11_demo*.usda` (빌드·재생 때 새로 만들어짐) |
| `reload_v10(...)`, `sys._demo_v10_state`, `TIRE_V10_DIR`, `D10` | `reload_v11(...)`, `sys._demo_v11_state`, `TIRE_V11_DIR`, `D11` |
| `run_pc1.sh`, `start_isaac_gui_pc1.sh` | `run_pc1_v11.sh`, `start_isaac_gui_pc1_v11.sh` |
| 출력 `v10_log.csv`, `v10_events.csv` 등 | `v11_log.csv`, `v11_events.csv` 등 |

**바꾸지 않은 것: ROS 2 토픽 이름 `/v10/...`.** PC2의 비전 노드와 연결이 끊기지 않게 그대로 두었습니다. PC2는 예전 v10 비전 노드를 그대로 써도 됩니다.

묶음에서 뺀 것:
- `tire_cell_v11.usdc`: `build_v11.py`로 새로 만들어야 합니다.
- 시연 씬 `*.usda`: 처음 재생할 때 만들어집니다.
- `runs/`: v10 실행 기록 170 MB라 비워 두었습니다. 원래 PC의 v10 폴더에 그대로 있습니다.
- v10 출력 표(`v10_*.csv`, `v10_summary.json`)

`demos/`, `logs/`, `plans/`, `results/`는 v10 기록을 그대로 담았습니다. `plans/`는 교체 시간 변경 때문에 다시 만들어야 합니다.

### 2. ISO 안전 규정 (`build_v11.py`)

| 항목 | v10 | v11 | 근거 |
| --- | --- | --- | --- |
| 철망 눈 크기 | 75 mm 간격 (위험원까지 850 mm 필요, 실제 0.70 m) | 20 mm 간격, 구멍 15 mm (필요 거리 120 mm, 실제 0.70 m) | ISO 13857 |
| 밸런서 쪽 개구부 라이트 커튼 | 0.95~1.83 m 5줄 (숙이면 통과) | 0.30 / 0.60 / 0.90 / 1.20 m 4줄 | ISO 13855 |
| 로봇이 작업자 구역까지 팔을 뻗음 | 감지 장치 없음, 작업자가 탈착기 바로 옆에 서 있음 | 작업자 구역 바닥 전체를 영역 스캐너 감시 구역으로 지정 (스캐너 2대, 노랑·검정 테두리). 작업자는 구역 밖 대기 자리에 섬 | ISO 10218-2:2025 |
| 비상정지 | 없음 | 대기 자리마다 비상정지·리셋 스탠드 1개, 차량 진입부 양쪽에 1개씩 | ISO 10218-2:2025 |

펜스 높이 2.0 m(산업안전보건기준 제223조 1.8 m 이상)와 차량 진입부 라이트 커튼(0.25~1.75 m 6줄)은 이미 맞아서 그대로입니다.

새 프림 (모두 외형만, 충돌 없음): `/World/Safety/zone_0`, `zone_1` (테두리, 스캐너 2대, 대기 자리, 비상정지 스탠드), `/World/Safety/estop_front_0`, `estop_front_1`, `/World` customData `v11:safety` (규정, 수치, 인터록 규칙). 작업자 마네킹은 탈착기 옆(x −2.35 m)에서 대기 자리(x −4.10 m, 오른쪽 9.36 m)로 옮겼습니다.

인터록 규칙 (customData에 기록만 함, 컨트롤러는 검사하지 않음):
1. 로봇이 개구부를 넘기 전에 감시 구역이 비어 있는지 확인하고, 사람이 있으면 개구부 앞에서 멈춘다.
2. 로봇이 구역 안에 있을 때 사람이 감지되면 보호 정지한다.
3. 작업자는 로봇이 개구부 안쪽으로 물러나 안전 정지 상태일 때만 들어간다.
4. 재시작은 구역 밖 대기 자리의 리셋 버튼으로만 한다.

### 3. 타이어 교체 1초 (`v11_layout.py`)

탈착기의 타이어 교체는 실제 시간을 반영하지 않습니다. 로봇이 휠을 탈착기에 올리고 **1초 뒤 바로 새 타이어로 바뀝니다** (`"tire_change_s"` 24.0 → 0.0, 1초는 `plan_v11.py`의 `tire_change(tR + 1.0, …)` 대기). 바퀴 1개당 사이클이 약 23초 짧아질 것으로 예상합니다.

## 파일 확인값 (md5)

| 파일 | md5 |
| --- | --- |
| `tire_cell_v11/build_v11.py` | 67eea34b7802d500b3365f2cefcb8787 |
| `tire_cell_v11/v11_layout.py` | a97db5d37b30008d07cc0c5baa45741e |
| `tire_cell_v11/cell_v11.py` | 2a4a48a5a10d22f112599ec114929c46 |
| `tire_cell_v11/vision_node.py` | 91a1f4b4a97234c274f403f8d899aafb |

## 문서

| 문서 | 누구에게 |
| --- | --- |
| `README_v11.md` | 사람용 변경 설명 (이 문서) |
| `인계_v11_PC1_Claude용.md` | Isaac Sim PC(PC1)의 Claude |
| `인계_v11_PC2_Claude용.md` | 비전 PC(PC2)의 Claude |

## 실행 (PC2 먼저)

PC2에도 `tire_cell_v11` 폴더를 두고 **v11 노드**를 켭니다 (`vision_node.py`와 `vision_v11.py`가 같은 폴더에 있어야 함).
```bash
cd <tire_twin_all> && bash run_pc2_v11.sh --show
```

## 실행 (Isaac Sim PC)

```bash
# tire_twin_all 안에 tire_cell_v11/ 과 run_pc1_v11.sh 등을 둔 뒤 (tire_cell_v7_integrated, tire_cell_v8_dummy 가 같은 곳에 있어야 함)
cd ~/isaac_ws2/tire_twin_all/tire_cell_v11
python3 make_plans.py        # 계획 다시 만들기 (usd-core)
python3 build_v11.py         # 씬 -> tire_cell_v11.usdc
cd .. && bash run_pc1_v11.sh --car grandeur_gn7 --exit
```

Script Editor에서:
```python
g=globals(); exec(open("<tire_twin_all>/tire_cell_v11/mcp_reload.py").read(), g)
ctl = g["reload_v11"](car="grandeur_gn7", wheels=2)
exec(open("<tire_twin_all>/tire_cell_v11/demo_v11.py").read()); demo = play_demo("TF시연", ros=False)
```

## 확인하지 못한 것

- 묶음을 만든 노트북에는 Isaac Sim과 usd-core가 없어 **계획 생성, 씬 빌드, 물리 실행을 하지 못했습니다.** 확인한 것은 세 가지입니다.
  - 모든 `.py` 문법 검사
  - 이름을 바꾼 모듈끼리의 참조가 모두 실제 파일과 맞는지
  - 새 안전 장치 좌표가 기존 장비와 겹치지 않는지
- 철망 메시가 커져 렌더 속도와, 카메라 배경에 펜스가 비치는 장면의 비전 결과가 달라질 수 있습니다.
- 교체 시간이 0이 되며 휠 로봇과 너트 로봇의 동선이 이전과 다르게 겹칠 수 있습니다. `make_plans.py` 충돌 검사를 통과해야 합니다.
- PC2 전용 비전은 가짜 ROS로 대기·답 처리 흐름만 시험했습니다 (노드 없음 → 대기, 노드 켜짐 → 전송, 답 → 보정, 스캔 답 → 후보). 실제 두 PC 연결과 Isaac 물리에서는 아직 돌려 보지 않았습니다.
- 기다리는 동안 계획 시계만 멈추고 물리는 계속 돕니다. 로봇은 같은 목표 자세를 유지하지만, 휠을 든 채 오래 기다리면 그리퍼에서 미끄러지는지 화면으로 확인해야 합니다.
- 계획 시계를 멈추면 재생 기록(`replay.npz`)에도 기다린 구간이 빠집니다. 시연 영상에는 대기 시간이 나오지 않습니다.
- `demos/`의 시연 기록은 v10 실행이라 24초 교체가 그대로 나옵니다.
- 라이트 커튼 이격 거리 계산(로봇 정지 시간 필요)과 자동 펜스 인터록(ISO 14119)은 모델에 없습니다.
