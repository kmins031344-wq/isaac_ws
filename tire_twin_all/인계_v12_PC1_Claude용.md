# 인계: tire_cell_v12 PC1(Isaac Sim PC) 설치·확인 (PC1의 Claude가 읽는 문서)

작성일: 2026-11-30
목표: 이 묶음의 `tire_cell_v12` 폴더를 Isaac Sim PC의 `tire_twin_all`에 넣고, 계획·씬을 다시 만든 뒤 물리 1회로 확인한다.

## 0. 사용자가 붙여 넣을 말

```
타이어 교체 셀 v12 적용해 줘. 묶음 안의 "인계_v12_PC1_Claude용.md" 를 먼저 읽고 그 순서대로 해.
묶음은 <묶음을 푼 경로> 에 있어. 바꾼 결과와 확인 못 한 것은 따로 정리해서 알려 줘.
```

## 1. v12이 무엇인가

**v12 = v11 + 컨베이어 방식.** 로봇은 펜스 안 컨베이어 끝에만 휠을 놓고 집고, 탈착기·공기주입기·밸런서는 펜스 밖 작업자 쪽 U자에 있다 (로봇 팔이 작업자 구역에 안 들어감). 자세한 내용은 `README_v12.md`에 있다. v11에서 이어진 것:
1. **이름을 전부 v10 → v12로 바꿈**: `cell_v12.py`, `plan_v12.py`, `build_v12.py`, `run_v12.py`, `demo_v12.py`, `vision_v12.py`, `ros_bridge_v12.py`, `v12_layout.py`, `v12_gripper.py`, `tire_cell_v12.usdc`, `reload_v12()`, `TIRE_V12_DIR`. **ROS 2 토픽 이름만 `/v10/...` 그대로**다 (PC2 비전 노드 호환).
2. **ISO 안전 규정** (`build_v12.py`): 철망 20 mm, 개구부 빔 0.3~1.2 m 4줄, 비상정지 스탠드 (v12에서는 로봇이 작업자 구역에 안 들어가므로 영역 스캐너·대기 자리는 없앰)
3. **타이어 교체 1초** (`v12_layout.py`의 `"tire_change_s"` 24.0 → 0.0)
4. **비전 좌표는 PC2만 계산** (`cell_v12.py`, `vision_node.py`): Isaac은 그림만 보내고, 휠·허브 좌표, 차량 스캔, 장착 확인을 모두 PC2 노드 답으로 쓴다. PC2 노드가 없거나 답이 늦으면 **로봇이 제자리에서 기다린다** (Isaac 안 대체 계산 없음). PC2 연결은 `/v10/vision/heartbeat` 살아 있음 신호(0.5초마다)로 판단하며, 신호가 5초 끊기면 셀 전체가 멈추고 시작도 하지 않는다. PC2는 반드시 v12의 `vision_node.py`를 써야 한다 (v10 노드는 장착 확인 값을 안 보내서 look_seat에서 셀이 멈춤).

## 2. 묶음 구조

```
v12/
  README_v12.md
  인계_v12_PC1_Claude용.md      ← 이 문서 (Isaac Sim PC)
  인계_v12_PC2_Claude용.md      ← 비전 PC용 (PC2 의 Claude 에게 따로 줌)
  tire_twin_all/
    run_pc1_v12.sh
    start_isaac_gui_pc1_v12.sh
    run_pc2_v12.sh                 ← PC2 비전 노드 실행
    tire_cell_v12/                 ← 코드, plans/, demos/, logs/, results/, textures/  (runs/ 는 비어 있음, .usdc 없음)
```

## 3. 지킬 것

- **기존 `tire_cell_v10` 폴더는 건드리지 않는다.** v12은 옆에 새 폴더로 둔다.
- 묶음 안의 코드는 고치지 않는다. 오류가 나면 오류 문장을 그대로 사용자에게 보여 주고 어떻게 할지 묻는다.
- **파일을 옮긴 뒤 md5로 확인한다.** 전에 "보냈다"고 나와도 옛 파일이 남은 일이 여러 번 있었다.
- 실행해 보지 않은 것은 사용자에게 "미검증"이라고 말한다. 사용자는 결과를 발표에 그대로 쓴다.
- git 커밋은 사용자가 직접 한다.
- 폴더 목록(`logs/vision`, `runs/*/photos`)을 통째로 출력하지 않는다 (매우 김).
- 패키지 설치(usd-core 등)가 필요하면 먼저 사용자에게 묻는다.

## 4. 순서

### 4-1. 넣을 곳 찾기
v10이 있는 `tire_twin_all`을 찾는다 (보통 `~/isaac_ws2/tire_twin_all`). 같은 폴더에 `tire_cell_v7_integrated/`, `tire_cell_v8_dummy/`가 있어야 한다 (v12도 이 두 폴더를 참조함). 이미 `tire_cell_v12`이 있으면 덮어쓰지 말고 사용자에게 묻는다.

### 4-2. 복사와 확인
```bash
cp -a <묶음>/tire_twin_all/tire_cell_v12 <tire_twin_all>/
cp <묶음>/tire_twin_all/run_pc1_v12.sh <묶음>/tire_twin_all/start_isaac_gui_pc1_v12.sh <tire_twin_all>/
cd <tire_twin_all> && md5sum tire_cell_v12/build_v12.py tire_cell_v12/v12_layout.py
```

| 파일 | md5 |
| --- | --- |
| `tire_cell_v12/build_v12.py` | 9f41ad821d792f608a73fffac731ac8c |
| `tire_cell_v12/v12_layout.py` | 3d9c8b0b86825462c9ca2cdbd619fcdd |
| `tire_cell_v12/plan_v12.py` | 57b29a0edceb51344c31895b6b807d9d |
| `tire_cell_v12/cell_v12.py` | 0fd4c1e9dce1f8d0048ef8c777b8fc51 |
| `tire_cell_v12/vision_node.py` | c2dc61ab6c60403c067cadb372ec59b4 |
| `tire_cell_v12/ros_bridge_v12.py` | a8535bc7384f5e8b38ebac6155364666 |

### 4-2b. PC2(비전 PC)에도 v12 넣기
PC2 설정은 `인계_v12_PC2_Claude용.md`에 따로 있다. PC2에 Claude가 있으면 그 문서를 주고, 없으면 사용자에게 PC2에서 아래를 해 달라고 정확히 전한다 (`tire_cell_v12` 폴더를 두고 `vision_node.py` md5 확인 후 실행).
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && python3 <tire_twin_all>/tire_cell_v12/vision_node.py --show
```
PC2 노드를 먼저 켜야 한다. 안 켜면 PC1 셀은 시각 0에서 시작하지 않고 기다린다 (`events.csv`/터미널에 `PC2 vision node not running (no heartbeat ...)`).

### 4-3. 계획과 씬 만들기
```bash
cd <tire_twin_all>/tire_cell_v12
python3 make_plans.py        # plans/ 를 새로 씀 (병렬)
python3 build_v12.py         # -> tire_cell_v12.usdc
```
- `make_plans.py`에서 충돌 검사 오류가 나면, 교체 시간이 0이 되며 휠 로봇과 너트 로봇 동선이 겹친 것일 수 있다. 오류 문장을 그대로 보고하고 경로 코드를 임의로 고치지 않는다.
- `build_v12.py`가 `wheel_gripper_4jaw_v12.usda`를 못 찾으면 `python3 v12_gripper.py`로 먼저 만든다.

### 4-4. 물리 1회
```bash
cd <tire_twin_all> && bash run_pc1_v12.sh --car grandeur_gn7 --exit
```
- 실제 시간 약 17~21분. 기다릴 때는 300초 이하로 나눠 확인한다.
- 결과는 `tire_cell_v12/runs/<날짜_시각>_grandeur_gn7/`에 생긴다.
- Script Editor로 할 때: `g=globals(); exec(open("<tire_twin_all>/tire_cell_v12/mcp_reload.py").read(), g); ctl = g["reload_v12"](car="grandeur_gn7", wheels=2)`
- `execute_script`는 호출마다 전역 변수가 사라진다. 컨트롤러는 `sys.modules["cell_v12"]._state["ctl"]`, 시연은 `sys._demo_v12_state["demo"]`에서 꺼낸다.

### 4-5. 확인할 것

| 항목 | 기대값 | 보는 곳 |
| --- | --- | --- |
| 실패 수 | 0 | `summary.json`의 `fails` |
| 예정 밖 접촉 | 0 | `summary.json`의 `unexpected` |
| 반출 컨베이어에 놓기 | `wheel FL released on outgoing conveyor` | `events.csv`의 `rest` |
| 타이어 교체 | 놓은 뒤 약 1초에 `change_end`, `moved to the incoming conveyor end` | `events.csv`의 `change_end` |
| 반입 촬영 | `look_in` 비전 결과와 `vision_ik ... (look_in ...)` (자리·구멍 각도 보정) | `events.csv`, `vision.csv` |
| 밸런서 단계 | 없음 (`bal_on`, `bal_spin_*` 이벤트가 없어야 함) | `events.csv` |
| 사이클 시간 | v10보다 바퀴당 약 23초 짧음 (v10 그랜저 약 466 s) | `summary.json`의 `t_sim`, `plan_end` |
| 비전 오차 | v10과 비슷함 (대부분 1 mm 이하) | `vision.csv` |
| PC2 연결 | `shot published on /v10/... (1 vision node listening; computed only on the node)` | PC1 터미널 |
| Isaac 안 비전 계산 | 0회 | `summary.json` perf의 `vision_local_n`, `vision_fallback_n` |
| PC2 계산 | 스캔 장수 + 촬영 수 | perf의 `vision_remote_n` |
| PC2 대기 시간 | 기록만 (짧을수록 좋음) | perf의 `vision_hold_s`, `events.csv`의 `vision_wait` |
| 장착 확인 | `vision seat check ... -> seated` | `events.csv`의 `seat_check` |
| 화면 | 컨베이어 2개가 펜스 개구부를 지나감, 작업자 쪽 U자(탈착기·작업자·공기주입기·밸런서), 로봇 팔이 펜스 밖으로 나가지 않음, 촘촘한 철망, 개구부 빔 4줄, 비상정지 스탠드 | 화면 캡처 (뷰포트 카메라가 `/OmniverseKit_Persp`인지 확인) |

수치만 맞다고 화면이 맞는 것은 아니다. 새 프림이 제자리에 보이는지, 다른 장비와 겹치지 않는지 화면 캡처로 꼭 본다.

## 5. 사용자에게 보고할 형식
1. 설치 위치와 md5
2. `make_plans.py`, `build_v12.py` 결과 (오류가 있으면 그대로)
3. 물리 실행 결과 표 (4-5 항목)
4. 화면 캡처 경로
5. 확인하지 못한 것

## 6. 묶음을 만들 때 확인하지 못한 것 (참고)
- 묶음을 만든 노트북에는 Isaac Sim과 usd-core가 없어 계획 생성, 씬 빌드, 물리 실행을 하지 못했다. 확인한 것은 세 가지다: 모든 `.py` 문법 검사, 이름을 바꾼 모듈 참조가 실제 파일과 맞는지, 새 안전 장치 좌표의 겹침.
- `demos/` 시연 기록은 v10 실행이라 24초 교체가 그대로 나온다. 새 시연이 필요하면 물리 실행 뒤 기록해야 한다.
- PC2 전용 비전은 가짜 ROS로 대기·답 처리 흐름만 시험했다. 실제 두 PC 연결에서는 돌려 보지 않았다. 문제가 생기면 `install(..., vision_remote_only=False)`로 v10 방식(Isaac 대체 계산)으로 되돌릴 수 있다. 되돌리기 전에 사용자에게 묻는다.
- v12 공정(컨베이어 놓기·집기, `look_in`, 휠 옮기기)은 이 노트북에서 계획 생성·물리 실행을 못 해 **전부 미검증**이다. `make_plans.py`가 실패하면 오류 문장을 그대로 보고한다.
- 기다리는 동안 물리는 계속 돈다. 휠을 든 채 오래 기다릴 때 그리퍼에서 미끄러지지 않는지 화면으로 본다.
- 라이트 커튼 이격 거리 계산(로봇 정지 시간 필요)과 자동 펜스 인터록(ISO 14119)은 모델에 없다.
