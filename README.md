# isaac_ws — 타이어 교체 셀 디지털트윈 v10 (PC 2대)

Isaac Sim 5.1 에서 휠 로봇(Kawasaki RS080N + 4조 그리퍼)과 너트 로봇(RS013N + 너트러너 + RealSense D455)이 차량 앞바퀴의 너트 풀기 → 휠 탈거 → 탈착기·밸런서 → 재장착 → 너트 조임을 수행하는 셀입니다. 손목 카메라 비전(깊이 영상 + OpenCV + RANSAC)으로 휠·허브·너트 위치를 재서 로봇 경로를 보정합니다.

| PC | 하는 일 | 실행 |
|---|---|---|
| **PC1 (Isaac)** | 물리 시뮬레이션, 로봇 제어, 카메라 촬영 → ROS 2 로 송신, 실행 기록 저장 | `bash run_pc1.sh ...` |
| **PC2 (비전)** | 비전 노드(휠·허브·너트 검출) → 결과를 PC1 로 회신, rqt 로 카메라 보기 | `bash run_pc2.sh` |

두 PC 모두 이 저장소 하나를 받아서 씁니다. PC2 가 없거나 비전 노드가 꺼져 있어도 PC1 은 혼자 돌아갑니다 (그때는 Isaac 안에서 비전 계산).

이전 내용(v3 · v7 등)은 태그 `backup-before-v10-2026-11-30` 에 남아 있습니다.

---

## 1. 받기 (두 PC 모두)

```bash
git clone https://github.com/kmins031344-wq/isaac_ws.git ~/isaac_ws
```

```
~/isaac_ws/tire_twin_all/
├─ run_pc1.sh               PC1: 물리 실행
├─ start_isaac_gui_pc1.sh   PC1: Isaac 창 + Script Editor
├─ run_pc2.sh               PC2: 비전 노드
├─ tire_cell_v10/           코드·씬·계획·시연 기록 (PC2 는 vision_node.py · vision_v10.py 만 사용)
├─ tire_cell_v7_integrated/ v10 이 읽는 차량 4종 · RS080N 에셋
└─ tire_cell_v8_dummy/      v10 이 읽는 RS013N · D455 에셋
```

- 다른 위치에 받아도 실행 스크립트가 자기 위치를 알아서 씁니다.
- `tire_cell_v7_integrated/`, `tire_cell_v8_dummy/` 는 지우면 v10 이 열리지 않습니다.
- 실행 기록(`runs/`), 촬영 원본(`logs/`), 비교 결과(`results/`)는 실행할 때 생기며 저장소에는 올리지 않습니다 (`.gitignore`).

## 2. 두 PC 를 잇는 조건 (처음 한 번)

1. **같은 네트워크(같은 공유기/스위치), 가능하면 유선.**
2. **같은 ROS_DOMAIN_ID.** 스크립트 기본값은 두 쪽 모두 `136`. 바꾸려면 두 PC 모두 같은 번호로:
   `ROS_DOMAIN_ID=번호 bash run_pc1.sh ...` / `ROS_DOMAIN_ID=번호 bash run_pc2.sh`
3. **같은 RMW** (기본 `rmw_fastrtps_cpp`, 스크립트가 맞춰 줌).
4. 방화벽이 켜져 있으면 ROS 2(DDS) 의 UDP 가 막힐 수 있음 → 연결이 안 되면 두 PC 에서 `sudo ufw status` 확인.

연결 확인 (PC1 에서 시뮬레이션이 돌고 있을 때 PC2 에서):
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 topic list | grep v10
```
`/v10/gripper/...`, `/v10/vision/request` 등이 보이면 연결된 것입니다.

---

## 3. 실행 순서

**① PC2 — 비전 노드 먼저 켜기**
```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc2.sh
```
(검출 그림을 창으로 보려면 `bash run_pc2.sh --show`)

**② PC1 — 물리 실행** (창 띄움, 한 번 실행 후 종료. 실제 시간 약 17~21분)
```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc1.sh --car grandeur_gn7 --exit
```

PC1 터미널에 `shot published on /v10/... (1 vision node listening; computed only on the node)` 가 나오면 비전 계산이 PC2 로 넘어간 것입니다.
`0 vision node listening` 이면 PC2 와 연결이 안 된 것 (→ 2절 확인). 이때도 실행은 계속되고 비전은 PC1 안에서 계산됩니다.

**③ (선택) PC2 — 카메라 보기**
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 run rqt_image_view rqt_image_view
```
토픽 `/v10/gripper/stream/annotated` 또는 `/v10/nutrunner/stream/annotated` 선택.
실시간 그림은 기본 설정에서 **촬영 앞뒤 3 초씩만** 나옵니다 (나머지 시간은 마지막 그림에서 멈춰 있는 게 정상). 계속 보려면 PC1 에 `--stream always`.

---

## 4. PC1 실행 옵션 (`run_pc1.sh` 뒤에 붙임)

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--car` | random | `avante_cn7` / `k5_dl3` / `grandeur_gn7` / `k9_rj` / `random` |
| `--wheels` | 2 | 2 = 앞바퀴, 4 = 4바퀴 |
| `--exit` | - | 끝나면 Isaac 종료. `--runs N` 과 같이 쓰면 차를 바꿔 가며 N 번 |
| `--headless` | - | 창 없이 (더 빠름) |
| `--fast` | - | 실시간 제한 없이 최대 속도 (점검용) |
| `--stream` | events | 실시간 카메라 송출: `events`(촬영 앞뒤만) / `always`(계속) / `off` |
| `--stream-res` | 320x200 | 실시간 송출 해상도 (로봇 보정용 촬영 1280x800 과는 별개) |
| `--stream-hz` | 5 | 실시간 송출 주기 |
| `--photos` | viewport | 이벤트 사진: `viewport` / `all`(전체 화면 + 로봇 카메라까지) / `off` |
| `--rec-dt` | 0.1 | 재생 기록 간격 [s]. 0 = 재생 기록 안 함 |
| `--vision-local-too` | - | PC2 가 있어도 PC1 에서도 비전 계산 (예전 방식, 비교용) |

**속도 비교** — 같은 차로 두 번 돌려 `tire_cell_v10/runs/<실행>/summary.json` 의 `wall_s`(실제 걸린 초)와 `load` 를 비교:
```bash
bash run_pc1.sh --car grandeur_gn7 --exit
```
```bash
bash run_pc1.sh --car grandeur_gn7 --exit --stream always --stream-res 640x400 --stream-hz 10 --photos all --rec-dt 0.05 --vision-local-too
```
(두 번째가 예전 설정)

---

## 5. PC1 에서 Isaac 창을 띄워 직접 다루기 (Script Editor)

```bash
cd ~/isaac_ws/tire_twin_all && bash start_isaac_gui_pc1.sh
```
Isaac 창이 뜨면 **Window > Script Editor** 에 붙여 넣고 실행:

시연 재생 (물리 없음, 앞바퀴 양쪽, 저장된 기록):
```python
import os; D = os.environ.get("TIRE_V10_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v10")
exec(open(D + "/demo_v10.py").read())
demo = play_demo("TF시연", ros=False)        # 또는 "비전시연". 빠르게: speed=4.0 / demo.pause = True / demo.stop()
```

물리 실행:
```python
import os; D = os.environ.get("TIRE_V10_DIR") or os.path.expanduser("~/isaac_ws/tire_twin_all/tire_cell_v10")
g = globals(); exec(open(D + "/mcp_reload.py").read(), g)
ctl = g["reload_v10"](car="grandeur_gn7", wheels=2, car_offset=(0, 0.035, 0))     # 차를 3.5 cm 옮겨 놓고 비전 보정
# ctl = g["reload_v10"](car="grandeur_gn7", wheels=2, vision=False)               # 비전 보정 없이 TF 좌표만
# 부하 설정도 같이 줄 수 있음: stream="off", photos=False, rec_dt=0.1, vision_local_too=True ...
```

---

## 6. 결과 위치 (PC1)

`~/isaac_ws/tire_twin_all/tire_cell_v10/runs/<날짜_시각>_<차종>/`
- `summary.json` : 결과 요약 (`fails` 가 비어 있으면 성공, `load` = 부하 설정과 비전 처리 위치·횟수, `wall_s` = 실제 걸린 시간)
- `events.csv` : 시간순 사건 (`vision_ik` = 비전 보정, `ros_vision` = PC2 답)
- `vision.csv` : 비전 오차 (정답 대비 mm)
- `photos/`, `replay.npz`(시연 재생용), `contacts.csv`, `critical_path.*`, `console.txt`

PC2 는 결과를 저장하지 않습니다 (터미널 로그만).

---

## 7. 필요한 것

- **PC1**: Isaac Sim 5.1 (기본 위치 `~/isaacsim`, 다르면 `ISAACSIM_PATH=/경로/isaacsim bash run_pc1.sh ...`). ROS 2 는 Isaac 내장 Jazzy 를 씀 (따로 설치 불필요).
- **PC2**: Ubuntu + ROS 2 Jazzy (`/opt/ros/jazzy`), `python3-opencv`, `python3-numpy`, (보기용) `ros-jazzy-rqt-image-view`. Isaac Sim 은 필요 없음.

---

## 8. RANSAC 적용 전/후 비교

비전의 맞춤 방식을 바꿔 가며 비교한다. **적용 전 = `ls`** (후보 점 전부에 최소제곱 한 번), **적용 후 = `ransac`** (기본, 지금 방식).

**① 사진만으로 비교 (Isaac 필요 없음, PC1 또는 아무 PC)** — 정렬 과정·오차·로봇 목표점 x/y/z 분산을 표와 그래프로
```bash
cd ~/isaac_ws/tire_twin_all/tire_cell_v10 && python3 compare_fit.py
```
- PC1 에서 v10 을 한 번이라도 돌렸으면 `logs/vision/*.npz`(촬영 원본 + 정답)를 같이 씀. 없으면 합성 장면(이상치 0~3단계)만 씀
- 결과: `results/fit_compare_<시각>/` → `summary.md`(표), `fig1`~`fig6` PNG, `trials.csv`·`targets.csv`(원자료)
- 그래프만 다시: `python3 compare_fit.py --replot results/fit_compare_<시각>`
- 필요: `python3-numpy python3-opencv python3-matplotlib`

**② Isaac 실행으로 비교 (로봇이 실제로 움직인 결과)** — 차는 기존처럼 계획 위치에 정렬한 채(오프셋 없음), 맞춤 방식만 바꿔 같은 차로 한 번씩
```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc1.sh --car grandeur_gn7 --fit ls --exit
```
```bash
cd ~/isaac_ws/tire_twin_all && bash run_pc1.sh --car grandeur_gn7 --fit ransac --exit
```
그다음 그래프 (Isaac 필요 없음):
```bash
cd ~/isaac_ws/tire_twin_all/tire_cell_v10 && python3 compare_runs.py --latest 2
```
- `--car` 는 꼭 같은 차로 (기본값 random 이면 실행마다 차가 바뀜)
- Isaac 깊이 영상에는 잡음이 없어서 두 방식 결과가 거의 같게 나올 수 있음. 실제 D455 처럼 보려면 두 실행 모두에 `--depth-noise 1` (같은 촬영에는 언제나 같은 잡음이 들어가 공정함)
- 기준선이 필요하면 세 번째로 `--no-vision` (비전 보정 없이 TF 좌표 그대로) 를 돌리고 `--latest 3`
- PC2 비전 노드는 PC1 이 보낸 방식을 그대로 따름 (PC2 에도 새 `vision_node.py`·`vision_v10.py` 필요)
- 결과: `results/run_compare_<시각>/` → `summary.md`, figA 촬영별 비전 오차, figB 정렬 결과(물리가 잰 어긋남), figC 비전 보정량, figD 휠 움직임 x/y/z 와 실행 간 차이, figE 로봇 추종 오차
- 장착 확인 실패처럼 셀이 스스로 멈춘 뒤 Isaac 창에서 재생(▶)을 눌러 계속하면, 그 뒤 값은 표·그래프에 **정지 후 재개분**(빗금 막대·속 빈 점·점선 오른쪽)으로 따로 표시됨. Stop(■)은 누르지 말 것 (기록이 저장되지 않음)
