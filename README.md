# 타이어 교체 로봇 셀 디지털 트윈 (Isaac Sim + ROS 2, PC 2대)

자동차 바퀴의 **너트 풀기 → 휠 탈거 → 타이어 교체·밸런싱 → 휠 재장착 → 너트 조이기**를 로봇 2대가 하는 정비 셀을 NVIDIA Isaac Sim 5.1 에서 물리 시뮬레이션으로 돌립니다.

- **휠 로봇**: Kawasaki RS080N + 4조 휠 그리퍼 + 손목 카메라(Intel RealSense D455). 레일 위를 움직이며 휠을 빼고 끼움
- **너트 로봇**: Kawasaki RS013N + 너트러너 + 손목 카메라(D455). 레일 위를 움직이며 너트 5개를 풀고 조임
- **컨베이어 2개 + 작업자 구역**: 로봇은 펜스 안 컨베이어 끝에서만 휠을 놓고 집습니다. 타이어 교체와 밸런싱은 펜스 밖 작업자 쪽에서 하고, 로봇 팔은 작업자 구역에 들어가지 않습니다.
- **비전 보정**: 손목 카메라의 컬러·깊이 영상으로 휠·허브·너트 위치를 재서(OpenCV + RANSAC) 로봇 경로를 고칩니다. 이 계산은 **두 번째 PC(PC2)의 ROS 2 노드**가 합니다.
- 차종 4가지: 현대 아반떼 CN7, 기아 K5 DL3, 현대 그랜저 GN7, 기아 K9 RJ

---

## 1. 두 PC 의 역할

```mermaid
sequenceDiagram
    participant PC1 as PC1 (Isaac Sim)
    participant PC2 as PC2 (비전 노드)
    PC2-->>PC1: 살아 있음 신호 (0.5 초마다)
    Note over PC1: 로봇이 촬영 위치에 도착
    PC1->>PC2: 컬러·깊이 영상, 카메라 정보·자세, 촬영 요청
    Note over PC2: 휠·허브·너트 검출 (OpenCV + RANSAC)
    PC2->>PC1: 위치·축·너트 5개 좌표 (JSON)
    Note over PC1: 받은 좌표로 로봇 경로를 다시 풀고 진행
```

| | PC1 (시뮬레이션) | PC2 (비전) |
|---|---|---|
| 하는 일 | 셀 물리 시뮬레이션, 로봇 2대 제어, 손목 카메라 촬영 → ROS 2 로 보냄, 받은 비전 결과로 경로 보정, 실행 기록 저장 | 받은 영상에서 휠·허브·너트 검출, 차량 스캔, 장착 확인 → 결과를 PC1 로 보냄 |
| 필요한 것 | Ubuntu, NVIDIA GPU, **Isaac Sim 5.1** (ROS 2 Jazzy 는 Isaac 내장) | Ubuntu, **ROS 2 Jazzy**, `python3-opencv`, `python3-numpy` (Isaac Sim 필요 없음) |
| 실행 | `bash run_pc1_v12.sh` | `bash run_pc2_v12.sh` |

PC1 은 비전을 직접 계산하지 않습니다. **PC2 노드가 꺼져 있으면 PC1 셀은 시작하지 않고 기다립니다.** 그래서 PC2 를 먼저 켭니다.

---

## 2. 받기 (두 PC 모두)

```bash
git clone https://github.com/kmins031344-wq/isaac_ws.git ~/isaac_ws
```

```
~/isaac_ws/tire_twin_all/
├─ run_pc1_v12.sh               PC1: 시뮬레이션 실행
├─ run_pc2_v12.sh               PC2: 비전 노드 실행
├─ start_isaac_gui_pc1_v12.sh   PC1: Isaac 창만 띄우기 (Script Editor 로 직접 다룰 때)
├─ tire_cell_v12/
│   ├─ run_v12.py               PC1 실행 진입점 (Isaac 시작 → 씬 열기 → 셀 설치 → 재생)
│   ├─ cell_v12.py              셀 컨트롤러 (계획 재생, 사건 처리, 비전 보정, 접촉 감시, 기록)
│   ├─ plan_v12.py              로봇 2대의 동작 계획 (역기구학, 충돌 검사)
│   ├─ v12_layout.py            셀 배치 치수와 공정 시간
│   ├─ build_v12.py             씬 만들기 → tire_cell_v12.usdc
│   ├─ make_plans.py            차종 4 × 바퀴 수 2 가지 계획 만들기 → plans/
│   ├─ ros_bridge_v12.py        PC1 쪽 ROS 2 송수신
│   ├─ vision_node.py           PC2 비전 노드 (ROS 2)
│   ├─ vision_v12.py            PC2 검출 알고리즘
│   ├─ compare_runs.py          실행 기록 2개 이상 비교 (11절)
│   ├─ compare_fit.py           저장된 촬영 사진으로 맞춤 방식 비교 (11절, synth_scenes.py 사용)
│   ├─ tire_cell_v12.usdc       셀 씬 (만들어 둔 것)
│   ├─ plans/                   동작 계획 (만들어 둔 것)
│   ├─ assets/                  차량 4종, 로봇 2종, D455 카메라 USD 와 공용 모듈
│   ├─ runs/                    실행 기록 (실행하면 생김, 저장소에는 없음)
│   ├─ logs/vision/             촬영 원본 (실행하면 생김, 저장소에는 없음)
│   └─ results/                 비교 결과 (비교 도구가 만듦, 저장소에는 없음)
```

씬(`tire_cell_v12.usdc`)과 계획(`plans/`)이 들어 있으므로 받은 그대로 실행할 수 있습니다. PC2 는 `vision_node.py` 와 `vision_v12.py` 두 파일만 씁니다.

---

## 3. 두 PC 연결 조건 (처음 한 번)

1. **같은 네트워크** (같은 공유기·스위치, 가능하면 유선)
2. **같은 `ROS_DOMAIN_ID`**: 스크립트 기본값은 두 쪽 모두 `136`
3. **같은 RMW**: `rmw_fastrtps_cpp` (스크립트가 맞춰 줌)
4. 방화벽(ufw)이 ROS 2(DDS)의 UDP 를 막지 않을 것
5. 비전 노드는 **한 대에서만** 켭니다. 같은 도메인에 노드가 둘이면 답이 두 번 갑니다.

도메인 번호를 바꾸려면 두 PC 모두 같은 번호로 실행합니다: `ROS_DOMAIN_ID=번호 bash run_pc2_v12.sh` / `ROS_DOMAIN_ID=번호 bash run_pc1_v12.sh ...`

---

## 4. 실행

### ① PC2 — 비전 노드 켜기 (먼저)

```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc2_v12.sh --show
```

`v12_vision ready (OpenCV ...). Waiting for shots from Isaac Sim ...` 가 나오면 준비된 것입니다. `--show` 는 검출 결과를 OpenCV 창으로 보여 줍니다 (없어도 동작). 이 터미널은 실행 내내 켜 둡니다.

### ② PC1 — 연결 확인

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 topic hz /v10/vision/heartbeat
```

약 2 Hz 가 나오면 PC2 노드가 보이는 것입니다 (Ctrl+C 로 끔). PC1 에 시스템 ROS 2 가 없으면 이 확인은 건너뛰고 ③의 터미널 메시지로 판단합니다.

### ③ PC1 — 시뮬레이션 실행

```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc1_v12.sh --car grandeur_gn7
```

- Isaac Sim 창이 뜨고 씬을 연 뒤 자동으로 재생합니다. 처음 실행은 셰이더 준비로 창이 1분쯤 검게 보일 수 있습니다.
- 그랜저 앞바퀴 1개 기준 시뮬레이션 약 407 초, 실제 약 16 분 걸립니다 (GPU 에 따라 다름).
- 끝나면 터미널에 `DONE t=... : ... 0 unexpected, 0 protective-stop events` 와 `failures: 0 []` 가 나옵니다.
- 끝나고 Isaac 을 자동으로 닫으려면 `--exit` 를 붙입니다.

PC2 터미널에는 촬영마다 `gripper grandeur_gn7 FL: centre (...) m, rim 18.0 in, nuts 5 (약 500 ms)` 같은 줄이 나옵니다.

### ④ (선택) 카메라 영상 보기 — PC2 에서

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 run rqt_image_view rqt_image_view
```

토픽 `/v10/gripper/stream/annotated` (휠 로봇 카메라) 또는 `/v10/nutrunner/stream/annotated` (너트 로봇 카메라). 기본 설정에서는 촬영 앞뒤 몇 초만 영상이 갱신됩니다 (계속 보려면 PC1 에 `--stream always`). 이 창을 보려면 `ros-jazzy-rqt-image-view` 가 필요합니다.

---

## 5. 실행 스크립트가 하는 일

### `run_pc1_v12.sh` (PC1)

1. Isaac Sim 설치 위치를 찾음: `$ISAACSIM_PATH` → `~/isaacsim` → `~/isaac-sim` → `~/IsaacSim` → `/isaac-sim` → `/opt/isaacsim` 순서로 `python.sh` 가 있는 곳
2. 시스템 ROS 2 환경 변수(`AMENT_PREFIX_PATH`, `PYTHONPATH` 등)를 지움. 터미널에 `/opt/ros/jazzy` 가 source 돼 있으면 Isaac 내장 ROS 2 와 섞여 브리지가 깨지기 때문
3. Isaac 내장 ROS 2 설정: `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=136`(기본), `LD_LIBRARY_PATH` 에 Isaac 의 ROS 2 브리지 라이브러리 추가
4. `TIRE_V12_DIR` 에 `tire_cell_v12` 폴더 위치를 넣고, Isaac 의 파이썬으로 `tire_cell_v12/run_v12.py` 를 실행 (뒤에 붙인 옵션을 그대로 넘김)

`run_v12.py` 는 Isaac Sim 을 띄우고 ROS 2 브리지를 켠 뒤, `tire_cell_v12.usdc` 씬을 열고 셀 컨트롤러(`cell_v12.py`)를 설치한 다음 재생을 시작합니다.

### `run_pc2_v12.sh` (PC2)

1. `/opt/ros/jazzy/setup.bash` 가 있는지 확인하고 source
2. `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=136`(기본)
3. 시스템 파이썬으로 `tire_cell_v12/vision_node.py` 실행 (`--show` 등 옵션을 그대로 넘김)

### `start_isaac_gui_pc1_v12.sh` (PC1, 선택)

`run_pc1_v12.sh` 와 같은 환경을 맞춘 뒤 Isaac Sim 창만 띄웁니다 (ROS 2 브리지 켬). 창의 Window > Script Editor 에서 직접 셀을 설치할 때 씁니다.

```python
import os
D = os.environ["TIRE_V12_DIR"]
g = globals(); exec(open(D + "/mcp_reload.py").read(), g)
ctl = g["reload_v12"](car="grandeur_gn7", wheels=2)
```

---

## 6. 전체 시나리오 (그랜저 GN7, 왼쪽 앞바퀴)

시각은 시뮬레이션 시간[s]입니다. 실제 실행 기록의 값이며, 차종과 비전 결과에 따라 조금씩 다릅니다.

| 시각 | 누가 | 무엇을 | PC2 촬영 |
|---|---|---|---|
| 0 | 셀 | PC2 살아 있음 신호를 확인하고 시작 | |
| 7 ~ 26 | 너트 로봇 | 레일을 따라 움직이며 차 옆면을 약 60장 촬영 → 바퀴 위치, 휠베이스, 림 크기로 차종 확인 | 차량 스캔 |
| 31 | 너트 로봇 | 휠 너트 5개 촬영 → 너트 위치로 경로 보정 | `look_nuts` |
| 37 ~ 96 | 너트 로봇 | 너트 5개를 별 모양 순서로 풀어 너트판에 꽂음 | |
| 108 | 휠 로봇 | 휠 촬영 → 휠 중심·축, 그리퍼 조가 들어갈 여유 확인 | `look_wheel` |
| 120 ~ 176 | 휠 로봇 | 휠을 잡아 스터드에서 빼고, 눕혀 들고 반출 컨베이어로 가서 롤러 위에 놓음 | |
| 183 ~ 186 | 반출 컨베이어 | 휠을 작업자 쪽 끝으로 (3 s) | |
| 186 ~ 188 | 작업자 | 휠을 탈착기로 옮겨 타이어 교체 (1 s) | |
| 188 | 너트 로봇 | 휠을 뺀 허브의 스터드 5개 촬영 → 재장착·체결 목표 보정 | `look_hub` |
| 188 ~ 194 | 작업자 | 휠을 밸런서로 옮겨 밸런싱 (5 s) | |
| 194 ~ 198 | 작업자·반입 컨베이어 | 휠을 반입 컨베이어에 올려 펜스 안쪽 끝으로 (3 s) | |
| 199 | 휠 로봇 | 반입 컨베이어 위 휠을 위에서 촬영 → 놓인 자리와 볼트 구멍 각도 | `look_in` |
| 209 ~ 267 | 휠 로봇 | 휠을 다시 잡아 허브로 가져가 구멍을 스터드 각도에 맞춰 끼움 | |
| 277 | 휠 로봇 | 볼트 구멍 속 스터드 끝 깊이 촬영 → 장착 확인 (안 되면 셀 정지) | `look_seat` |
| 297 | 너트 로봇 | 조이기 전 촬영 → 너트 자리 보정 | `look_tighten` |
| 297 ~ 378 | 너트 로봇 | 너트 5개를 별 모양 순서로 조임 (목표 117 N·m) | |
| 378 ~ 407 | 두 로봇 | 레일 끝으로 대피, 종료 | |

실행 내내 셀 컨트롤러는 모든 접촉을 감시해 "예정된 접촉"(조가 타이어를 잡음, 휠이 롤러에 얹힘 등)과 "예정 밖 접촉"을 나눠 기록합니다. 성공한 실행은 예정 밖 접촉 0, 실패 0 입니다.

---

## 7. PC1 실행 옵션 (`run_pc1_v12.sh` 뒤에 붙임)

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--car` | random | `avante_cn7` / `k5_dl3` / `grandeur_gn7` / `k9_rj` / `random` |
| `--wheels` | 2 | 2 = 앞바퀴만 (왼쪽 앞바퀴 1개를 작업), 4 = 앞+뒤 (왼쪽 2개). 오른쪽 로봇은 세워 둔 모습 |
| `--exit` | - | 끝나면 Isaac 종료. `--runs N` 과 같이 쓰면 차를 바꿔 가며 N 번 |
| `--headless` | - | 창 없이 실행 |
| `--fast` | - | 실시간 제한 없이 최대 속도 |
| `--fit` | ransac | 비전 맞춤 방식: `ransac` / `ls` (최소제곱). PC2 노드도 따라감 |
| `--no-vision` | - | 비전 보정 없이 계획 좌표 그대로 (촬영·기록만) |
| `--depth-noise` | 0 | 깊이 영상에 실제 D455 수준의 잡음 (1 = 1 m 에서 2 mm) |
| `--car-offset` | - | 차를 계획 위치에서 옮겨 놓고 시작: `dx,dy,yaw` (m, m, 도) 또는 `random` |
| `--stream` | events | 실시간 카메라 송출: `events`(촬영 앞뒤만) / `always` / `off` |
| `--stream-res`, `--stream-hz` | 320x200, 5 | 실시간 송출 해상도·주기 |
| `--photos` | viewport | 사건마다 화면 저장: `viewport` / `all` / `off` |
| `--rec-dt` | 0.1 | 재생 기록 간격 [s]. 0 = 기록 안 함 |

PC2 노드 옵션은 `--show` (검출 결과 창) 하나입니다.

---

## 8. 결과 (PC1)

`~/isaac_ws/tire_twin_all/tire_cell_v12/runs/<날짜_시각>_<차종>/`

| 파일 | 내용 |
|---|---|
| `summary.json` | 요약. `fails`, `unexpected` 가 비어 있으면 성공. `t_sim` 시뮬레이션 시간, `wall_s` 실제 걸린 시간 |
| `events.csv` | 시간순 사건 (`look_*` 촬영, `vision_ik` 비전 보정, `cv_out`/`cv_in` 컨베이어, `seat_check` 장착 확인 …) |
| `vision.csv` | 촬영별 비전 결과와 시뮬레이션 정답의 차이 [mm] |
| `contacts.csv` | 접촉 쌍과 최대 힘 |
| `critical_path.txt` | 단계별 소요 시간 |
| `photos/` | 주요 순간 화면 |
| `replay.npz` | 물리 없이 다시 재생할 때 쓰는 기록 |
| `console.txt` | 터미널 출력 |

PC2 는 파일을 남기지 않습니다 (터미널 로그만).

---

## 9. 배치나 공정을 바꿨을 때 (PC1)

`v12_layout.py`(치수·시간), `plan_v12.py`(동작), `build_v12.py`(씬)를 고치면 계획과 씬을 다시 만듭니다. 두 스크립트는 USD 파이썬 모듈(`pxr`)이 필요하므로 Isaac Sim 에 들어 있는 것을 씁니다.

```bash
cd ~/isaac_ws/tire_twin_all/tire_cell_v12 && U=$(ls -d ~/isaacsim/extscache/omni.usd.libs-*) && PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh make_plans.py
```

```bash
cd ~/isaac_ws/tire_twin_all/tire_cell_v12 && U=$(ls -d ~/isaacsim/extscache/omni.usd.libs-*) && PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh build_v12.py
```

`make_plans.py` 는 끝에 차종·바퀴 수마다 검사값을 보여 줍니다. 펜스 넘김 횟수는 0, `self`(그리퍼 ↔ 로봇 자기 몸체)와 `conveyor`(로봇 ↔ 컨베이어) 간격은 양수여야 합니다.

---

## 10. 문제가 생기면

| 증상 | 확인할 것 |
|---|---|
| PC1 에 `PC2 vision node not running (no heartbeat ...)` 가 계속 나옴 | PC2 노드가 켜져 있는지, 같은 네트워크·`ROS_DOMAIN_ID` 인지, 방화벽. 시작 직후 한 번 나오고 곧 진행되는 것은 정상 |
| PC1 이 `waiting for PC2 vision reply` 에서 멈춤 | PC2 터미널에 오류가 있는지 |
| PC1 이 장착 확인에서 `PC2 node sent no seat check` 로 정지 | PC2 에서 이 저장소의 `vision_node.py` 가 아닌 예전 노드를 켰음 → `run_pc2_v12.sh` 로 |
| `Isaac Sim 의 python.sh 를 찾지 못했습니다` | `ISAACSIM_PATH=/Isaac/설치/경로 bash run_pc1_v12.sh ...` |
| `ROS 2 Jazzy 를 찾지 못했습니다` (PC2) | `/opt/ros/jazzy` 에 ROS 2 Jazzy 설치 |
| PC2 에서 `cv2` / `numpy` 없음 | `sudo apt install python3-opencv python3-numpy` |

ROS 2 토픽 이름이 `/v10/...` 으로 시작하는 것은 정상입니다 (이전 버전 노드와 호환하려고 그대로 둠).

---

## 11. 비전 맞춤 방식 비교 (최소제곱 / RANSAC)

비전 노드는 카메라 깊이 영상에서 고른 후보 점들에 평면(휠 면·허브 면)과 원(림·스터드 배치원)을 맞춥니다. 맞추는 방식은 두 가지입니다.

| 방식 | 옵션 | 하는 일 |
|---|---|---|
| 최소제곱 | `--fit ls` | 후보 점 **전부**에 한 번 맞춤. 반사광·경계의 튀는 점·다른 물체 같은 이상치가 섞이면 결과가 끌려감 |
| RANSAC (기본) | `--fit ransac` | 점 몇 개로 후보 모양을 여러 번 만들어, 가장 많은 점이 들어맞는 것을 고른 뒤 그 점들로만 다시 맞춤. 이상치를 걸러 냄 |

### ① Isaac 실행으로 비교 (로봇이 실제로 움직인 결과)

같은 차로 맞춤 방식만 바꿔 두 번 실행합니다 (PC2 노드는 PC1 이 보낸 방식을 그대로 따름).

```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc1_v12.sh --car grandeur_gn7 --fit ls
```
```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc1_v12.sh --car grandeur_gn7 --fit ransac --exit
```

- `--car` 는 꼭 같은 차로 (기본값 `random` 이면 실행마다 차가 바뀜).
- 최소제곱 실행은 허브 촬영이 크게 틀려 휠을 제대로 끼우지 못하고, **장착 확인에서 셀이 멈출 수 있습니다** (`stopped for the operator`). 이때 Isaac 창의 Stop(■)을 누르면 그때까지의 기록이 `runs/` 에 저장됩니다. 그래서 최소제곱 실행에는 `--headless --exit` 를 붙이지 않습니다 (셀이 멈춘 채 끝나지 않음).
- 실제 D455 처럼 깊이 잡음을 넣으려면 두 실행 모두에 `--depth-noise 1`.
- 기준선이 필요하면 세 번째로 `--no-vision` (비전 보정 없이 계획 좌표 그대로).

비교 표와 그래프 만들기 (Isaac 필요 없음, `python3-numpy python3-matplotlib` 필요):

```bash
cd ~/isaac_ws/tire_twin_all/tire_cell_v12 && python3 compare_runs.py --latest 2
```

실행 폴더를 직접 지정하려면 `python3 compare_runs.py runs/<최소제곱 실행> runs/<RANSAC 실행>`. 결과는 `results/run_compare_<시각>/`:

| 파일 | 내용 |
|---|---|
| `summary.md`, `align.csv` | 실행 조건, 실패·보호 정지 수, 촬영별 비전 오차, 단계별 정렬 결과 표 |
| `figA_촬영별_비전오차.png` | 촬영마다 정답 대비 비전 오차 |
| `figB_정렬결과_mm.png`, `figB2_정렬결과_기울기.png` | 물리 시뮬레이션이 잰 단계별 실제 어긋남 (작업 순서대로) |
| `figC_비전보정량.png` | 촬영마다 로봇 목표를 얼마나 옮겼나 |
| `figD_휠움직임_xyz.png` | 시간에 따른 휠 위치와 실행 간 차이 |
| `figE_추종오차.png` | 로봇 관절 추종 오차 분포 |

예 (그랜저 GN7, 깊이 잡음 없음):

| 항목 | 최소제곱 | RANSAC |
|---|---|---|
| 허브 촬영 오차 (중심 / 기울기) | 149 mm / 52.7° | 0.38 mm / 0.00° |
| 휠 끼우기 시작 · 허브 축 어긋남 | 423 mm (장착 실패, 셀 정지) | 2.2 mm |
| 실패 / 보호 정지 / 예정 밖 접촉 | 2 / 200 / 5 | 0 / 0 / 0 |

### ② 촬영 사진만으로 비교 (Isaac 필요 없음)

```bash
cd ~/isaac_ws/tire_twin_all/tire_cell_v12 && python3 compare_fit.py
```

- `logs/vision/*.npz` (PC1 에서 실행할 때 촬영마다 저장되는 원본 + 정답)와, 이상치를 단계별로 넣은 합성 장면에 두 방식을 똑같이 적용해 비교합니다. 촬영 원본이 없으면 합성 장면만 씁니다 (`--synthetic-only`, `--no-synthetic` 으로 고를 수 있음).
- 결과: `results/fit_compare_<시각>/` 에 `summary.md`(표), `fig1`~`fig6`(정렬 과정, 잔차 분포, 로봇 목표 x/y/z 산포, 성공률·기울기 오차, 처리 시간)
- 필요: `python3-numpy python3-opencv python3-matplotlib`
