# 타이어 교체 로봇 셀 디지털 트윈 (V14)

NVIDIA Isaac Sim 위에서 **로봇 2대가 자동차 타이어(휠)를 떼어 내고, 새 타이어로 바꿔 다시 장착하는 정비 셀**을 물리 시뮬레이션으로 재현한 프로젝트입니다.
카메라(RealSense D455)로 휠과 너트 위치를 인식해 로봇 동작을 보정하며, 인식은 ROS 2로 연결된 별도 PC에서 수행합니다.

- 시뮬레이터: NVIDIA Isaac Sim 5.1 (PhysX 물리, 내장 ROS 2 Jazzy 브리지)
- 로봇: 휠 로봇 Kawasaki RS080N + 4조 휠 그리퍼, 너트 로봇 Kawasaki RS013N + 5축 너트 헤드
- 대상 차량: 현대 아반떼 CN7, 기아 K5 DL3, 현대 그랜저 GN7, 기아 K9 RJ (모두 5홀, PCD 114.3 mm, M12×1.5 너트)
- 비전: **YOLO 인식** + 깊이 영상 기하 계산 (RANSAC 평면·원 맞춤). 휠·너트·허브의 위치는 YOLO가 찾고, 3D 위치는 기존 기하 계산으로 구합니다 ([OpenCV 대비 비교 결과](tire_twin_v14/docs/OpenCV_vs_YOLO_실측비교표.pdf)). 예전 OpenCV 인식은 `run_pc2_v14.sh --opencv`

> 차량, 휠, 그리퍼, 너트 헤드는 공개 제원을 바탕으로 만든 **치수 기반 모델**이며 제조사 원본 CAD가 아닙니다.

---

## 목차

1. [무엇을 하는가](#1-무엇을-하는가)
2. [시스템 구성 (PC1 / PC2)](#2-시스템-구성-pc1--pc2)
3. [준비물](#3-준비물)
4. [빠른 시작](#4-빠른-시작)
5. [PC1과 PC2가 각각 하는 일](#5-pc1과-pc2가-각각-하는-일)
6. [작업 순서 (공정)](#6-작업-순서-공정)
7. [폴더 구조와 파일별 역할](#7-폴더-구조와-파일별-역할)
8. [실행 옵션](#8-실행-옵션)
9. [실행 결과물](#9-실행-결과물)
10. [계획·씬 다시 만들기](#10-계획씬-다시-만들기)
11. [검증 결과](#11-검증-결과)
12. [한계와 알려진 점](#12-한계와-알려진-점)
13. [문제 해결](#13-문제-해결)
14. [에셋 출처와 라이선스](#14-에셋-출처와-라이선스)

---

## 1. 무엇을 하는가

리프트에 올라간 차량 한쪽 옆에 레일이 깔려 있고, 레일 위를 로봇 2대가 오가며 작업합니다.

| 로봇 | 장비 | 하는 일 |
| --- | --- | --- |
| **너트 로봇** | Kawasaki RS013N + 5축 너트 헤드(소켓 5개) + D455 카메라 | 차 옆을 지나가며 휠 위치 스캔, 너트 5개를 **한 번에** 풀고 조임 |
| **휠 로봇** | Kawasaki RS080N + 4조 휠 그리퍼 + D455 카메라 | 휠을 잡아 스터드에서 빼고, 반출 컨베이어에 놓고, 새 타이어 휠을 가져와 다시 장착 |

헌 타이어를 새 타이어로 바꾸는 작업(탈착기, 밸런서)은 펜스 밖 작업자 구역에서 일어나는 것으로 단순화되어 있습니다. 반출 컨베이어에 놓은 휠은 정해진 시간 뒤 새 타이어를 끼운 상태로 반입 컨베이어에 나타납니다.

**핵심 구조:** 로봇 경로는 차량 모델의 명목 좌표로 **미리 계산**해 두고(`plans/`), 실행 중에는 카메라로 실제 위치를 재서 **그 차이만큼 관절 각도를 보정**합니다. 차가 조금 비뚤게 서 있거나 허브가 돌아가 있어도 로봇이 맞춰 움직입니다.

---

## 2. 시스템 구성 (PC1 / PC2)

```mermaid
flowchart LR
    subgraph PC1["PC1 · Isaac Sim 5.1"]
        S[셀 씬<br/>tire_cell_v14.usdc]
        C[셀 컨트롤러<br/>cell_v14.py]
        P[(미리 계산된 계획<br/>plans/*.npz)]
        P --> C --> S
    end
    subgraph PC2["PC2 · ROS 2 Jazzy"]
        V[비전 노드<br/>vision_node.py<br/>+ vision_v14.py]
    end
    C -- "컬러·깊이 영상, 카메라 자세,<br/>촬영 요청" --> V
    V -- "휠 중심·축·너트 위치 (JSON),<br/>살아 있음 신호" --> C
```

- **PC1**: Isaac Sim에서 셀 전체를 물리로 돌립니다. 정해진 시점에 로봇 손목 카메라로 촬영해 PC2로 보내고, 답을 받아 로봇 동작을 보정합니다.
- **PC2**: 영상을 받아 휠과 너트를 인식하고 결과를 돌려줍니다.
- 두 PC는 같은 네트워크에서 **같은 `ROS_DOMAIN_ID`**(기본 `136`)로 통신합니다.
- **PC2 비전 노드가 꺼져 있으면 PC1의 셀은 시작하지 않고 기다립니다.** 반드시 PC2를 먼저 켜세요.

> 이 문서는 PC 2대 구성을 기준으로 합니다. 한 PC에 Isaac Sim과 ROS 2 Jazzy를 모두 설치해 터미널 두 개로 돌리는 구성은 원리상 가능하지만 검증하지 않았습니다.

---

## 3. 준비물

### PC1 (시뮬레이션)
- Linux (Isaac Sim 5.1이 지원하는 Ubuntu 버전)
- NVIDIA RTX GPU와 드라이버 ([Isaac Sim 5.1 시스템 요구사항](https://docs.isaacsim.omniverse.nvidia.com/) 참고)
- **Isaac Sim 5.1** (기본 경로 `~/isaacsim`. 다른 곳이면 `ISAACSIM_PATH` 환경 변수로 지정)
- 별도 ROS 2 설치는 필요 없습니다. Isaac Sim 내장 ROS 2(Jazzy) 라이브러리를 씁니다.

### PC2 (비전)
- Ubuntu 24.04 + **ROS 2 Jazzy** (`/opt/ros/jazzy/setup.bash`가 있어야 함)
- Python 패키지: `numpy`, `opencv-python` (또는 `python3-opencv`)
  ```bash
  sudo apt install python3-numpy python3-opencv
  ```
- **YOLO 환경 (기본 실행에 필요)**: `~/yolo_env` 가상환경에 torch·ultralytics 설치 (방법: [`yolo/README_YOLO.md`](tire_twin_v14/tire_cell_v14/yolo/README_YOLO.md)의 '3. 학습' 설치 부분)
- **학습된 모델 `best.pt`**: git에 들어 있지 않습니다. GitHub Release에서 받아 `tire_twin_v14/tire_cell_v14/yolo/runs/wheel_v2/weights/best.pt`에 둡니다.
- GPU 권장 (YOLO 추론이 한 장 약 20 ms. GPU가 없으면 CPU로 돌아 느려집니다). `--opencv`로 돌릴 때는 GPU가 필요 없습니다.

### 네트워크
- 두 PC가 같은 네트워크에 있고, ROS 2(DDS)의 멀티캐스트 탐색이 막혀 있지 않아야 합니다.
- 방화벽이 켜져 있다면 DDS가 쓰는 UDP 포트를 허용하세요.

---

## 4. 빠른 시작

### 4-1. 내려받기
두 PC 모두에 이 저장소를 받습니다. 아래 예시는 `~/isaac_ws`에 받는 기준이며, 실행에 필요한 파일은 모두 `~/isaac_ws/tire_twin_v14/` 안에 있습니다. 다른 위치에 받아도 됩니다(스크립트가 자기 위치 기준으로 동작).

```bash
git clone https://github.com/kmins031344-wq/isaac_ws.git ~/isaac_ws
```

### 4-2. PC2: 비전 노드 먼저 실행
```bash
bash ~/isaac_ws/tire_twin_v14/run_pc2_v14.sh --show
```
- `--show`: 창 하나(2×2)에 실시간 카메라 영상과 마지막 인식 결과를 보여 줍니다. 빼면 창 없이 동작합니다.
- 창 크기는 `--scale 0.6`처럼 조절합니다(기본 0.75).
- 기본은 **YOLO 인식**입니다. 휠·허브의 위치를 YOLO가 찾고, 3D 위치 계산은 기존 방식 그대로 씁니다. PC2에 `~/yolo_env`(torch, ultralytics)와 학습된 모델 `best.pt`가 있어야 합니다(없으면 설치 안내를 보여 주고 멈춤).
- 예전 OpenCV 인식으로 돌리려면 `--opencv`를 붙입니다. 설치·학습·비교 방법은 [`tire_twin_v14/tire_cell_v14/yolo/README_YOLO.md`](tire_twin_v14/tire_cell_v14/yolo/README_YOLO.md)를 보세요.

### 4-3. PC1: 셀 실행 (둘 중 하나)

**방법 A. 명령 한 줄로 실행**
```bash
bash ~/isaac_ws/tire_twin_v14/run_pc1_v14.sh --car grandeur_gn7
```
- 창이 뜨고 바로 시뮬레이션이 시작됩니다. 한 사이클은 실제 시간으로 약 5분(바퀴 2개 기준)입니다.
- 창 없이 돌리고 끝나면 종료하려면 `--headless --exit`를 붙입니다.

**방법 B. Isaac Sim 창을 띄우고 Script Editor에서 실행**
```bash
bash ~/isaac_ws/tire_twin_v14/start_isaac_gui_pc1_v14.sh
```
창이 뜨면 메뉴 **Window → Script Editor**를 열고 아래를 붙여 넣어 실행합니다.
```python
import os; D = os.environ["TIRE_V14_DIR"]
exec(open(D + "/mcp_reload.py").read())
reload_v14(car="grandeur_gn7", wheels=2, play=True)
```
- 이후 타임라인에서 **Stop → Play**를 누를 때마다 차종이 무작위로 바뀌어 다시 실행됩니다.

### 4-4. 결과 확인
실행이 끝나면 `tire_twin_v14/tire_cell_v14/runs/<날짜_시각>_<차종>/` 폴더에 기록이 남습니다([9장](#9-실행-결과물) 참고).

---

## 5. PC1과 PC2가 각각 하는 일

### PC1 (Isaac Sim)

| 단계 | 내용 | 관련 파일 |
| --- | --- | --- |
| 1. 씬 열기 | 셀 씬을 열고 차종 하나를 고름(지정하거나 무작위) | `run_v14.py`, `tire_cell_v14.usdc` |
| 2. 계획 불러오기 | 해당 차종·바퀴 수의 미리 계산된 관절 궤적과 이벤트 목록을 읽음 | `plans/<차종>_<2\|4>w.npz` |
| 3. 물리 구동 | 매 물리 스텝마다 로봇 4대(왼쪽 2대 동작, 오른쪽 2대는 정지)의 관절 목표 위치·속도와 중력 보상 토크를 넣음. 그리퍼 조, 너트 헤드 스핀들, 휠·너트의 붙임·뗌도 처리 | `cell_v14.py` |
| 4. 촬영 | 계획에 정해진 시점(예: 너트 확인, 휠 확인, 허브 확인)에 손목 D455 카메라로 컬러·깊이 영상을 찍음 | `vision_capture.py` |
| 5. 전송 | 영상, 카메라 내부 파라미터, 카메라 자세, 촬영 요청을 ROS 2 토픽으로 PC2에 보냄 | `ros_bridge_v14.py` |
| 6. 대기 | PC2 답이 올 때까지 계획 시계를 멈추고 로봇은 현재 자세를 유지. 10초 안에 답이 없으면 다시 보냄 | `cell_v14.py` |
| 7. 보정 | 인식 결과와 명목 위치의 차이(위치·기울기·회전)를 구해, 이후 작업 구간의 관절 목표를 역기구학(IK)으로 다시 풀어 보정. 레일 방향 차이는 레일 이동으로 흡수 | `cell_v14.py` (`apply_vision`, `build_corr`) |
| 8. 기록 | 이벤트, 접촉, 추종 오차, 사진, 재생용 자세 기록 저장 | `run_record.py` |

### PC2 (비전 노드)

| 단계 | 내용 | 관련 파일 |
| --- | --- | --- |
| 1. 살아 있음 신호 | `/v10/vision/heartbeat`를 계속 보냄. PC1은 이 신호가 없으면 셀을 멈춤 | `vision_node.py` |
| 2. 수신 | 촬영 요청과 같은 시각의 컬러·깊이·카메라 정보·카메라 자세를 모음 | `vision_node.py` |
| 3. 인식 | 깊이를 3D 점으로 바꾸고 휠 앞면(평면), 림(원), 너트 포켓 또는 스터드 5개(PCD 114.3 원)를 찾아 휠 중심, 휠 축 방향, 허브 회전각, 너트 위치를 계산 | `vision_v14.py` |
| 4. 응답 | 결과를 JSON으로 `/v10/vision/result`에 보냄. 시각화용으로 휠 자세, 너트 위치, 디버그 영상도 냄 | `vision_node.py` |

### ROS 2 토픽

`<cam>`은 `gripper`(휠 로봇 카메라) 또는 `nutrunner`(너트 로봇 카메라)입니다. 토픽 이름의 `/v10/` 접두사는 이전 버전부터 써 온 이름입니다.

| 방향 | 토픽 | 형식 | 내용 |
| --- | --- | --- | --- |
| PC1 → PC2 | `/v10/<cam>/color/image_raw` | `sensor_msgs/Image` (rgb8) | 컬러 영상 |
| PC1 → PC2 | `/v10/<cam>/depth/image_rect_raw` | `sensor_msgs/Image` (32FC1, m) | 깊이 영상 |
| PC1 → PC2 | `/v10/<cam>/color/camera_info` | `sensor_msgs/CameraInfo` | 카메라 내부 파라미터 |
| PC1 → PC2 | `/v10/<cam>/camera_pose` | `geometry_msgs/PoseStamped` | 월드 기준 카메라 자세 |
| PC1 → PC2 | `/v10/vision/request` | `std_msgs/String` (JSON) | 촬영 요청 (id, 카메라, 종류, 차종, 바퀴) |
| PC1 → PC2 | `/v10/<cam>/stream/image_raw`, `/stream/depth` | `sensor_msgs/Image` | 실시간 보기용 저해상도 영상 (보정에는 안 씀) |
| PC2 → PC1 | `/v10/vision/result` | `std_msgs/String` (JSON) | 인식 결과 |
| PC2 → PC1 | `/v10/vision/heartbeat` | `std_msgs/String` | 노드 살아 있음 신호 |
| PC2 → (보기) | `/v10/<cam>/wheel_pose` | `geometry_msgs/PoseStamped` | 휠 중심과 축 (z축 = 휠 바깥 방향) |
| PC2 → (보기) | `/v10/<cam>/nuts` | `geometry_msgs/PoseArray` | 너트 5개 위치 |
| PC2 → (보기) | `/v10/<cam>/debug_image`, `/stream/annotated` | `sensor_msgs/Image` | 인식 결과를 그린 영상 (`rqt_image_view`로 볼 수 있음) |

---

## 6. 작업 순서 (공정)

그랜저 GN7, 앞바퀴 1개(왼쪽) 교체 기준 계획입니다. 전체 약 296초. 시각은 시작부터의 초입니다. 일부 단계는 두 로봇이 동시에 진행합니다.

| 시각(s) | 로봇 | 단계 |
| --- | --- | --- |
| 0 – 7 | 펜스 | 안전 펜스 펼치기 |
| 7 – 26 | 너트 로봇 | 레일을 따라 차 옆을 지나가며 카메라로 휠 위치 스캔 |
| 27 – 40 | 너트 로봇 | 카메라로 너트 5개 확인 → 헤드 소켓 간격(PCD)을 114.3 mm로 맞춤 → **너트 5개 동시 풀기** (너트는 소켓에 문 채로 보관) |
| 46 – 75 | 휠 로봇 | 휠 쪽으로 이동 → 카메라로 휠 확인 → 조 4개로 휠 파지 → 스터드에서 빼기 |
| 75 – 131 | 휠 로봇 | 휠을 눕혀 들고 반출 컨베이어로 이동해 내려놓기 |
| 111 – 122 | 너트 로봇 | 휠을 뺀 허브 앞으로 가서 카메라로 스터드 5개 위치·각도 확인 |
| 133 – 152 | 작업자 구역 | (단순화) 탈착기에서 타이어 교체 → 밸런싱 → 반입 컨베이어로 돌아옴 |
| 152 – 175 | 휠 로봇 | 카메라로 반입된 휠의 위치와 볼트 구멍 각도 확인 → 파지 → 들어 올리기 |
| 175 – 222 | 휠 로봇 | 차로 이동 → 허브에 정렬(스터드 각도에 맞춤) → 스터드에 끼우기 → 놓기 |
| 222 – 232 | 휠 로봇 | 물러나서 카메라로 장착 상태 확인 (실패하면 정지) |
| 247 – 264 | 너트 로봇 | 카메라로 끼운 휠 확인 → **너트 5개 동시 조임** |
| 246 – 288 | 두 로봇 | 레일 끝 대기 위치로 이동 |
| 288 – 295 | 펜스 | 펜스 걷기 |

바퀴 4개 시나리오(`--wheels 4`)는 같은 쪽 앞·뒤 바퀴를 순서대로 처리하며 약 514~519초 걸립니다. 단계별 전체 시간표는 `tire_twin_v14/tire_cell_v14/plans/<차종>_<2|4>w_steps_L.csv`에 있습니다.

---

## 7. 폴더 구조와 파일별 역할

```
isaac_ws/                               (저장소 루트)
├── README.md                           이 문서
└── tire_twin_v14/
    ├── README_V14.md                   개발 기록 (V14 변경점, 게인 값, 12/02 시험 결과)
    ├── run_pc1_v14.sh                  PC1: 셀 실행 (명령 한 줄)
    ├── start_isaac_gui_pc1_v14.sh      PC1: Isaac Sim 창만 띄움 (Script Editor로 실행할 때)
    ├── run_pc2_v14.sh                  PC2: 비전 노드 실행
    ├── assets/                         로봇·카메라·차량 USD 에셋
    ├── docs/                           게인 튜닝·충돌 구 문서와 기록
    └── tire_cell_v14/                  셀 코드, 씬, 계획
```

이 장의 경로는 모두 `tire_twin_v14/` 기준입니다. 이전 버전(v12까지)은 git 태그 `backup-before-v14-2026-12-02`에 있습니다.

### 실행 스크립트 (루트)

| 파일 | 역할 |
| --- | --- |
| `run_pc1_v14.sh` | Isaac Sim 설치 위치를 찾고, ROS 2 환경 변수(Jazzy, `ROS_DOMAIN_ID`)를 설정한 뒤 `run_v14.py`를 Isaac Sim 파이썬으로 실행. 뒤에 붙인 옵션은 `run_v14.py`로 그대로 전달 |
| `start_isaac_gui_pc1_v14.sh` | 같은 환경 설정으로 Isaac Sim GUI를 ROS 2 브리지를 켠 상태로 띄움. `TIRE_V14_DIR` 환경 변수를 설정해 Script Editor에서 경로를 쓸 수 있게 함 |
| `run_pc2_v14.sh` | ROS 2 Jazzy를 source하고 `vision_node.py` 실행 (기본 YOLO 인식, `--opencv`면 예전 방식) |

> 시스템에 다른 ROS 2 환경이 source되어 있으면 Isaac Sim 내장 ROS 2와 섞여 브리지가 깨지므로, PC1 스크립트는 관련 환경 변수를 비우고 시작합니다.

### `tire_cell_v14/` — 실행에 쓰는 파일

| 파일 | 역할 |
| --- | --- |
| `run_v14.py` | 실행 진입점. Isaac Sim 앱을 띄우고 씬을 연 뒤 컨트롤러를 등록하고 Play. 명령줄 옵션 처리 |
| `mcp_reload.py` | Script Editor용. 코드를 다시 읽고 씬을 새로 열어 실행하는 `reload_v14()` 함수 제공 |
| `cell_v14.py` | **셀 컨트롤러(핵심).** 계획 재생, 매 스텝 관절 구동, 휠·너트 붙임/뗌, 촬영·PC2 통신·대기, 비전 보정(IK 재계산), 접촉 감시(예정 밖 접촉 300 N 초과 시 보호 정지 경고), 기록 |
| `tire_cell_v14.usdc` | **셀 씬.** 리프트, 차량 4종(variant), 로봇 4대와 레일, 펜스, 컨베이어, 카메라 등 |
| `plans/` | 차종 4개 × 바퀴 2·4개 계획. `.npz`(60 Hz 관절 궤적·레일 위치·이벤트), `_steps_L.csv`(단계별 시간표), `summary.json`(사이클 시간과 간섭 검사 결과) |
| `v14_layout.py` | 셀 배치 좌표, 속도 설정, 차량 기하(허브·스터드 위치를 차량 USD에서 읽음), 너트 헤드 치수 |
| `ros_bridge_v14.py` | PC1 쪽 ROS 2 연결. 촬영 결과 발행, PC2 결과·살아 있음 신호 수신 |
| `vision_capture.py` | Isaac Sim 카메라에서 컬러·깊이·내부 파라미터·카메라 자세를 꺼냄 |
| `run_record.py` | 실행마다 `runs/` 폴더에 결과 저장 (요약, 이벤트, 접촉, 사진, 전체 시간을 결정한 단계 분석) |
| `arm_kin.py` | 너트 로봇용 기구학 (순기구학, 감쇠 최소제곱 IK, 공구 끝 위치·방향) |
| `cell_kinematics.py` | 휠 로봇용 기구학 (USD 관절 정보로 FK·IK, 공구 끝(TCP) 직선 경로 생성, 경로 보간) |

### `tire_cell_v14/` — PC2 비전

| 파일 | 역할 |
| --- | --- |
| `vision_node.py` | ROS 2 노드. 영상 수신 → 인식 → 결과 발행, 살아 있음 신호, `--show` 화면 |
| `vision_v14.py` | 인식 알고리즘. 허프 원으로 림 후보 찾기 → RANSAC 평면으로 휠 축 → 너트 포켓·스터드 검출 → RANSAC 원 맞춤(PCD 114.3)으로 휠 중심과 회전각. Isaac Sim 없이 `numpy` + `cv2`만으로 동작 |

### `tire_cell_v14/` — 계획·씬을 만드는 파일 (코드를 고쳤을 때만 사용)

| 파일 | 역할 |
| --- | --- |
| `plan_v14.py` | 작업 계획 생성. 차량 USD 좌표로 두 로봇의 목표 자세를 정하고, IK와 TCP 직선 보간으로 관절 경로를 만든 뒤 관절 속도 한계로 시간을 배분. 로봇끼리, 로봇과 차체·펜스·벽 사이 간격을 검사 |
| `make_plans.py` | 모든 차종 × 시나리오 계획을 병렬로 만들어 `plans/`에 저장 |
| `build_v14.py` | 셀 씬 `tire_cell_v14.usdc` 생성 (차량, 로봇, 너트 헤드, 물리 설정, 관절 게인 `ARM_DRIVE`) |
| `build_scene_v2.py` | 4조 그리퍼 기본 형상 생성 함수 (`v14_gripper.py`가 사용) |
| `v14_gripper.py` | 4개 차종 타이어 크기에 맞춘 4조 그리퍼 → `wheel_gripper_4jaw_v14.usda` |
| `wheel_detail.py` | 휠·타이어의 보이는 외형(스포크, 트레드 등)을 차종별로 정밀하게 추가 (충돌체는 바꾸지 않음) |
| `make_textures.py` | 벽에 붙이는 소품 그림(`textures/*.png`) 생성 |
| `make_gaintune_nut5.py` | 셀 씬에서 너트 로봇만 남긴 게인 튜닝용 씬 `gaintune_nutrunner_v14.usd` 생성 |
| `gaintune_nutrunner_v14.usd` | 너트 로봇 단독 씬 (중력 켬, 최종 게인). Isaac Sim Gain Tuner 작업용 |
| `wheel_gripper_4jaw_v14.usda` | 4조 휠 그리퍼 에셋 |
| `textures/` | 벽 소품 그림 |

### `tire_cell_v14/` — 검사·충돌 구

| 파일 | 역할 |
| --- | --- |
| `sphere_check_v14.py` | 실행 기록(`runs/<폴더>/replay.npz`)에 충돌 구를 대어 자기충돌, 로봇끼리, 바닥 간격 검사 |
| `robot_desc/` | 로봇 설명 파일 (URDF, XRDF, 충돌 구 YAML). `rs013n_nut5head.*` = 너트 로봇 + 5축 헤드, `rs080n_wheelgripper*` = 휠 로봇 (`_tire`는 휠을 든 상태) |

### `assets/`

| 파일 | 내용 |
| --- | --- |
| `rs080n_pzv160_flat.usda` | 휠 로봇 Kawasaki RS080N |
| `rs013n_flat.usdc` | 너트 로봇 Kawasaki RS013N |
| `rsd455_flat.usdc` | Intel RealSense D455 카메라 |
| `cars/*.usda` | 차량 4종 물리 모델 (차체, 서스펜션, 허브, 스터드, 휠, 너트 체결 관절) |
| `cars/cars_summary.json`, `car_specs.json` | 차량 제원 (휠·타이어 규격, 너트 규격, 체결 토크와 출처 표기) |

### `docs/`

| 파일 | 내용 |
| --- | --- |
| `게인튜닝_중력적용_단계별.pdf`, `최종게인표_중력적용.png` | 로봇 관절 게인 튜닝 과정과 최종 값 |
| `충돌구_설정_휠로봇·너트러너.pdf` | 충돌 구 설정 설명 |
| `gaintune_records/*.npz` | Gain Tuner 계단 응답 기록 |
| `gaintune_records/analyze_steps.py` | 기록에서 관절별 오버슈트·정지 오차 계산 (`python3 analyze_steps.py a.npz`) |
| `gaintune_records/sat_damping.py` | 토크 포화 기준 감쇠값 계산 |

---

## 8. 실행 옵션

`run_pc1_v14.sh` 뒤에 붙입니다 (`run_v14.py`의 옵션).

| 옵션 | 기본값 | 설명 |
| --- | --- | --- |
| `--car` | `random` | `avante_cn7`, `k5_dl3`, `grandeur_gn7`, `k9_rj`, `random` |
| `--wheels` | `2` | `2` = 한쪽 앞바퀴 1개, `4` = 한쪽 앞·뒤 바퀴 2개 (현재 왼쪽만 동작) |
| `--headless` | 꺼짐 | 창 없이 실행 |
| `--exit` | 꺼짐 | 끝나면 종료 |
| `--runs N` | `1` | `--exit`와 함께 쓰면 차를 바꿔 가며 N번 실행 |
| `--fast` | 꺼짐 | 실시간 제한 없이 최대 속도로 (점검용) |
| `--no-vision` | 꺼짐 | 비전 보정 끔. 촬영·기록만 하고 로봇은 명목 좌표대로 움직임 (비교 실험용) |
| `--fit` | `ransac` | 비전 맞춤 방식. `ls`는 RANSAC 없이 최소제곱만 (비교용). PC2도 따라감 |
| `--car-offset` | 없음 | 차를 옮겨 놓고 시작: `dx,dy,yaw` (m, m, 도) 또는 `random` (좌우 ±30 mm, 앞뒤 ±50 mm, ±1.5°). 보정 시험용 |
| `--depth-noise` | `0` | 깊이 영상에 D455 잡음 모형 추가 (1 = 1 m에서 2 mm) |
| `--stream` | `events` | 실시간 영상 송출: `events`(촬영 앞뒤만), `always`, `off` |
| `--stream-res`, `--stream-hz` | `320x200`, `5` | 실시간 송출 해상도와 주기 |
| `--photos` | `viewport` | 이벤트 사진: `viewport`, `all`, `off` |
| `--rec-dt` | `0.1` | 재생 기록 간격 [s] (0 = 기록 안 함) |
| `--vision-local-too` | 꺼짐 | PC2가 있어도 Isaac Sim 안에서도 비전 계산 (예전 방식) |

예시:
```bash
cd ~/isaac_ws/tire_twin_v14

# 무작위 차종으로 3번, 차 위치를 흔들어 놓고, 창 없이
bash run_pc1_v14.sh --headless --exit --runs 3 --car-offset random

# 비전 보정 없이 (비교용)
bash run_pc1_v14.sh --car k5_dl3 --no-vision
```

Script Editor에서 쓰는 `reload_v14()`도 같은 설정을 인자로 받습니다. 예: `reload_v14(car="random", wheels=4, car_offset="random", hub_spin="random")` (`hub_spin`: 허브를 돌려 놓고 시작, `"random"`이면 ±30°).

환경 변수:

| 변수 | 기본값 | 설명 |
| --- | --- | --- |
| `ISAACSIM_PATH` | `~/isaacsim` 등 자동 탐색 | Isaac Sim 설치 경로 |
| `ROS_DOMAIN_ID` | `136` | PC1과 PC2가 같아야 함 |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | ROS 2 미들웨어 |

---

## 9. 실행 결과물

실행할 때마다 `tire_twin_v14/tire_cell_v14/runs/<날짜_시각>_<차종>/`이 만들어집니다.

| 파일 | 내용 |
| --- | --- |
| `summary.json` | 사이클 시간, 실패, 보호 정지, 비전 오차 요약 |
| `events.csv` | 시각별 이벤트 (촬영, 보정, 붙임/뗌, 경고) |
| `vision.csv` | 촬영마다 인식 결과와 정답(시뮬레이션 좌표) 비교 (중심 오차 mm, 기울기 °, 너트 오차) |
| `contacts.csv` | 접촉 기록 (예정된 접촉 / 예정 밖 접촉) |
| `critical_path.csv`, `.txt` | 전체 시간을 결정한 단계 분석 |
| `photos/` | 주요 순간 화면, 카메라 영상 + 인식 결과(초록 = 비전, 빨강 점 = 정답) |
| `replay.npz` | 움직이는 부품 자세 기록 (충돌 구 검사에 사용) |

충돌 구 검사:
```bash
cd ~/isaac_ws/tire_twin_v14
python3 tire_cell_v14/sphere_check_v14.py tire_cell_v14/runs/<실행폴더>
```

---

## 10. 계획·씬 다시 만들기

`plans/`와 `tire_cell_v14.usdc`는 이미 들어 있으므로 **그냥 실행할 때는 필요 없습니다.** 코드(배치, 속도, 게인, 공정 순서 등)를 고쳤을 때만 다시 만듭니다.

`pxr`(USD 파이썬 라이브러리)가 필요합니다. Isaac Sim에 들어 있는 것을 쓰면 Isaac Sim 창을 띄우지 않고 실행할 수 있습니다.

```bash
U=$(ls -d ~/isaacsim/extscache/omni.usd.libs-*)
cd ~/isaac_ws/tire_twin_v14/tire_cell_v14
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh make_plans.py           # 계획 (약 3분)
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh build_v14.py            # 씬
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh make_gaintune_nut5.py   # 게인 튜닝용 씬
```

- 관절 게인: `build_v14.py`의 `ARM_DRIVE`
- 너트 헤드 치수: `v14_layout.py`의 `HEAD`
- 로봇 속도 비율: `v14_layout.py`의 `SPEED`

---

## 11. 검증 결과

### 계획 단계 (`plans/summary.json`)

| 시나리오 | 사이클 시간 | 로봇끼리 최소 간격 | 휠 로봇–차체 최소 간격 | 너트 로봇–차체 최소 간격 | 펜스 침범 |
| --- | --- | --- | --- | --- | --- |
| 바퀴 2개, 4차종 | 296.1 – 297.0 s | 0.216 m | 0.034 – 0.043 m | 0.273 – 0.293 m | 0 |
| 바퀴 4개, 4차종 | 513.8 – 518.8 s | 0.110 – 0.195 m | 0.034 m | 0.117 – 0.209 m | 0 |

### 물리 실행 (2026-12-02, 그랜저 GN7, 바퀴 2개)
- 완주 약 297 s (계획 296.3 s). 예상 밖 접촉 0, 보호 정지 0, 실패 0
- 소켓 5개 모두 너트 축 어긋남 0.1 mm로 물림. 비전 PCD 측정 113.8~113.9 mm (규격 114.3 mm)
- 너트 로봇 관절 추종 오차 최대: J1 3.3°, J4 2.8°

---

## 12. 한계와 알려진 점

- **현재는 차량 왼쪽만 동작합니다.** 오른쪽 로봇 2대는 세워 둔 상태입니다.
- **타이어 교체(탈착기·밸런서)는 단순화**되어 있습니다. 일정 시간 뒤 새 타이어 휠이 반입 컨베이어에 나타납니다.
- **경로는 미리 계산한 고정 경로**입니다. 충돌 회피 경로 탐색(RRT 등)은 쓰지 않으며, 간섭 검사는 계획 단계의 명목 경로에 대해 수행합니다. 비전 보정으로 바뀐 경로는 다시 검사하지 않습니다(실행 중 예정 밖 접촉은 감시·기록).
- **비전 보정 범위:** 시험 옵션으로 확인한 범위는 차 위치 좌우 ±30 mm, 앞뒤 ±50 mm, 방향 ±1.5°, 허브 회전 ±30°입니다. 휠 장착 판정 허용 오차는 허브 축에서 5 mm, 기울기 2°, 허브 면에서 15 mm입니다.
- **비전은 시뮬레이션 영상 기준**으로 맞춰져 있습니다. 실제 카메라 영상(반사, 조명, 잡음)에서는 파라미터 조정이 필요할 수 있습니다.
- 임팩트 타격, 토크 제한, 조임 반력은 모델에 없습니다 (체결 토크 117 N·m는 기록용 값).
- 너트 보관판은 모양만 있고 공정에서는 쓰지 않습니다 (소켓이 너트를 문 채로 기다렸다 다시 조임).
- 로봇 정지 시간 T를 측정하지 않았습니다 (ISO 13855 안전 거리 판정은 T ≤ 0.75 s 가정).
- 차량 제원 중 일부는 제조사 공식 자료가 아닌 2차 자료입니다. 출처는 `tire_twin_v14/assets/car_specs.json`의 `source` 표기를 참고하세요.

---

## 13. 문제 해결

| 증상 | 원인과 해결 |
| --- | --- |
| PC1 로그에 `PC2 vision node not running ... the whole cell is stopped` | PC2 비전 노드가 꺼져 있거나 통신이 안 됨. PC2에서 `run_pc2_v14.sh`가 돌고 있는지, 두 PC의 `ROS_DOMAIN_ID`가 같은지, 방화벽·멀티캐스트를 확인 |
| `no PC2 reply ... sent again` | PC2가 응답하지 않음. PC2 터미널에 오류가 있는지 확인 |
| `Isaac Sim 의 python.sh 를 찾지 못했습니다` | `ISAACSIM_PATH=/설치/경로 bash run_pc1_v14.sh ...` |
| `ROS 2 Jazzy 를 찾지 못했습니다` (PC2) | ROS 2 Jazzy 설치 확인 (`/opt/ros/jazzy/setup.bash`) |
| PC1에서 ROS 2 브리지 오류 | 셸에 다른 ROS 2 환경이 source되어 있으면 충돌할 수 있음. 새 터미널에서 스크립트로 실행 |
| PC2에서 토픽이 보이는지 확인 | `source /opt/ros/jazzy/setup.bash && ROS_DOMAIN_ID=136 ros2 topic list` |
| 카메라 영상 보기 | PC2에서 `--show`, 또는 `ros2 run rqt_image_view rqt_image_view`로 `/v10/<cam>/debug_image` |

---

## 14. 에셋 출처와 라이선스

| 에셋 | 출처 |
| --- | --- |
| Kawasaki RS080N, RS013N 로봇 모델 | NVIDIA Isaac Sim 5.1 기본 에셋에서 가져와 평탄화(flatten)한 파일 |
| Intel RealSense D455 카메라 모델 | NVIDIA Isaac Sim 기본 에셋에서 가져와 평탄화한 파일 |
| 차량 4종, 휠, 4조 그리퍼, 5축 너트 헤드, 셀 설비 | 이 프로젝트에서 공개 제원을 바탕으로 만든 치수 기반 모델 |

Isaac Sim 에셋의 사용·재배포 조건은 NVIDIA 라이선스를 따릅니다.

<!-- TODO: 이 저장소 자체의 라이선스를 정해 적어 주세요 (예: MIT, Apache-2.0). -->
