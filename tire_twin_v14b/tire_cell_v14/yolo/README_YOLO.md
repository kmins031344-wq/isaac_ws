# OpenCV vs YOLO 비교 (V14 비전)

현재 V14 비전(OpenCV 형상 + 깊이 RANSAC)과 YOLO 방식을 **같은 촬영, 같은 정답**으로 비교하기 위한 도구입니다.

| 방식 | 내용 |
|---|---|
| **OpenCV (V14)** | 현재 방식. 허프 원 → 림 평면·원 RANSAC → 깊이로 너트 포켓 → PCD 맞춤 |
| **YOLO (A안)** | YOLO 박스 + 최소 기하. 너트 박스 중심 광선 ∩ 깊이로 맞춘 면 → PCD 맞춤. 허프·RANSAC·밝기 임계값 없음 |
| **YOLO+기하 (B안)** | YOLO 가 찾은 휠/허브 영역만 잘라서 기존 OpenCV 기하를 돌림 |

YOLO 클래스: `wheel`(림 플랜지 원), `lug`(너트 포켓), `hub`(휠 뺀 허브), `stud`(스터드 끝).
너트 5개는 회전 대칭이라 키포인트 순서를 정할 수 없어서, 각각 박스로 검출하고 순서는 PCD 맞춤이 정합니다.

## 순서

```bash
cd ~/isaac_ws/tire_twin_v14/tire_cell_v14/yolo
```

### 1. 데이터 모으기 (PC1, Isaac Sim) — `collect_yolo_data.py`
차종마다 셀을 띄우고 공정은 멈춘 채, D455 와 같은 카메라를 휠 앞 무작위 자세(거리 0.45~1.1 m, 0~25° 비스듬히)에 놓고 찍습니다.
조명 세기와 너트 앞 가림 물체(25 %)도 무작위로 바꿉니다. `hub` 는 휠·타이어를 숨기고 허브만 찍습니다. PC2 노드는 없어도 됩니다.

```bash
# 창 없이 (권장: 4차종 x 4바퀴 x (휠+허브) x 40 = 1280장)
TIRE_V14_DIR=$PWD/.. ~/isaacsim/python.sh collect_yolo_data.py --headless --per-corner 40
```
창(GUI)에서 할 때는 Script Editor 에:
```python
import os; D = os.environ["TIRE_V14_DIR"]
exec(open(D + "/mcp_reload.py").read()); exec(open(D + "/yolo/collect_yolo_data.py").read())
start_collect(cars="all", per_corner=40)
```
저장: `../logs/yolo_collect/*.npz`. 공정 실행 때 찍힌 `../logs/vision/run_*.npz` 도 같은 형식이라 함께 쓰입니다.

### 2. 데이터셋 만들기 (라벨 자동) — `make_yolo_dataset.py`
```bash
python3 make_yolo_dataset.py --clean                 # 기본: K9(k9_rj) 은 시험용으로만 = 처음 보는 차종 일반화 확인
```
`dataset/preview/*.jpg` 를 **꼭 눈으로 확인**하세요 (박스가 림·포켓·스터드에 맞는지).

### 3. 학습 (RTX 5080)
설치는 한 번만. Ubuntu 기본 파이썬에는 바로 설치가 막히므로 가상환경에 설치합니다 (시스템의 ROS 2·OpenCV 도 같이 보이게 `--system-site-packages`).
```bash
python3 -m venv ~/yolo_env --system-site-packages
~/yolo_env/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128   # RTX 50 시리즈 = CUDA 12.8
~/yolo_env/bin/pip install ultralytics
~/yolo_env/bin/pip install --upgrade matplotlib scipy      # numpy 2 와 맞는 버전 (시스템 matplotlib 은 numpy 1 용)
source ~/yolo_env/bin/activate
yolo detect train data=dataset/data.yaml model=yolo11s.pt imgsz=1280 epochs=150 batch=8 project=runs name=wheel
```
너트·스터드가 작아서(10~40 화소) `imgsz=1280` 을 권장합니다.

### 4. 비교 평가 — `eval_compare.py`
```bash
python3 eval_compare.py --weights runs/wheel/weights/best.pt --conditions clean,noise1,noise3,dark,bright,occlude
python3 eval_compare.py --oracle      # (선택) YOLO 대신 정답 박스 = YOLO 가 완벽할 때의 상한선
```
결과: `results/<이름>/`
- `summary.md`, `summary.csv`: 방식 × 조건별 성공률, 정확 성공률(너트 최대 오차 < 3 mm, 기울기 < 2°), 오차 중앙값·95 %, 처리 시간
- `success_rate.png`, `nut_error.png`, `center_error.png`, `tilt_error.png`, `latency.png`
- `examples/*.jpg`: 같은 장면을 세 방식으로 나란히 (초록 = 정확, 주황 = 부정확, 빨간 점 = 정답)
- `per_shot.csv`: 촬영별 상세

| 조건 | 내용 |
|---|---|
| clean | 원본 |
| noise1 / noise3 | D455 깊이 잡음 1배 / 3배 (1 m 에서 2 mm / 6 mm) |
| dark / bright | 컬러 ×0.45 / ×1.6 |
| occlude | 너트 하나 앞에 공구 같은 물체 (깊이 8 cm 앞) |

## 셀에서 돌리기 (PC2, 기본이 YOLO)
```bash
bash ~/isaac_ws/tire_twin_v14/run_pc2_v14.sh --show          # 기본 = YOLO
bash ~/isaac_ws/tire_twin_v14/run_pc2_v14.sh --opencv --show # 예전 OpenCV 인식
```
- 인식만 YOLO 로 바뀌고 3D 계산은 기존 그대로: 휠 촬영 = A안, 허브 촬영 = B안. 차량 스캔은 학습에 없던 장면이라 OpenCV 그대로.
- 모델 위치: `tire_cell_v14/yolo/runs/wheel_v2/weights/best.pt` (`--weights` 로 바꿈). `*.pt` 는 git 에 안 올라가므로 GitHub Release 에서 받아 이 자리에 둡니다.
- YOLO 가 못 찾으면 실패로 보고하고 PC1 은 계획 위치로 계속합니다. `--fallback` 을 주면 그 촬영만 OpenCV 로 다시 계산합니다 (시험에서 살린 경우는 0번이라 기본 끔).
- 결과 JSON 의 `detector` = 실제로 쓴 방식 (`yolo` | `hybrid` | `opencv`), PC2 로그 줄 앞의 `[yolo]` 도 같은 뜻.

## 현재 모델의 한계
- 그랜저 GN7 왼쪽 앞바퀴(18인치 휠 한 종류) 800장으로만 학습. 다른 휠 디자인은 다시 수집·학습 필요.
- 시뮬레이션 사진만 사용. 실제 D455 사진에서는 확인 안 됨.

## 파일
| 파일 | 역할 |
|---|---|
| `collect_yolo_data.py` | [Isaac] 무작위 자세 촬영 수집 |
| `make_yolo_dataset.py` | npz → YOLO 데이터셋 (정답 투영으로 자동 라벨) |
| `vision_yolo.py` | YOLO A안·B안 검출 (출력 형식은 `vision_v14.detect_wheel` 과 같음) |
| `eval_compare.py` | 세 방식 일괄 비교 → 표·그래프·예시 그림 |
| `yolo_common.py` | 공통 (npz 읽기, 정답 투영, 박스) |
