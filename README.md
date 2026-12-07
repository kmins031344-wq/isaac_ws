# 🚗 타이어 교체 로봇 셀 디지털 트윈 (Isaac Sim 5.1 + ROS 2 Jazzy + YOLO)

https://github.com/user-attachments/assets/08704068-e1ea-4ad4-b1e3-c1218b62de08

정비소의 타이어 교체 작업을 **NVIDIA Isaac Sim 5.1** 디지털 트윈으로 재현한 프로젝트입니다.
로봇 2대가 **너트 풀기 → 휠 탈거 → (작업자: 타이어 교체·밸런싱) → 휠 재장착 → 너트 조이기**를 자동으로 수행하고,
**YOLO + 깊이 영상** 비전이 휠·너트·허브 위치를 재서 로봇 경로를 보정합니다.
시뮬레이션(PC1)과 비전(PC2)은 **ROS 2 Jazzy 토픽**으로만 주고받습니다.

- 팀: PitArm (D그룹 2조) · 협동-3 디지털 트윈 기반 로봇 자동화 시뮬레이션 시스템 구현 프로젝트
- 차량·그리퍼·너트 헤드·설비는 공개 제원으로 만든 모델이며 제조사 CAD가 아닙니다.

---

## 목차

1. [문제 정의](#1-문제-정의)
2. [주요 기능](#2-주요-기능)
3. [시스템 구조](#3-시스템-구조)
4. [실행 환경](#4-실행-환경)
5. [저장소 완결성](#5-저장소-완결성)
6. [설치](#6-설치)
7. [실행 순서](#7-실행-순서)
8. [환경 변수](#8-환경-변수)
9. [동적 조건 시험 (랜덤 스폰)](#9-동적-조건-시험-랜덤-스폰)
10. [실행 기록과 검증 결과](#10-실행-기록과-검증-결과)
11. [폴더 구조](#11-폴더-구조)
12. [문제가 생기면](#12-문제가-생기면)
13. [한계](#13-한계)

---

## 1. 문제 정의

| 현실 문제 | 내용 |
|---|---|
| 안전·신체 부담 | 20 kg 안팎의 휠을 사람이 들고 끼우며 요통·끼임 위험이 있음 |
| 숙련 인력 의존 | 작업 시간과 품질이 작업자 숙련도에 달려 있음 |
| 체결 품질 편차 | 너트 토크가 맞지 않으면 로터 변형 등 품질 문제로 이어짐 |

**디지털 트윈으로 검증하는 이유**: 80 kg급 로봇과 실제 차량으로 처음부터 시험하면 위험하고 비용이 큽니다.
설치 전에 시뮬레이션에서 차종별 로봇 경로, 로봇 간 간섭, 비전 인식 정밀도, 안전 장치 동작을 먼저 확인합니다.

**검증 목표**

| 항목 | 목표 |
|---|---|
| 전 공정 완주 | 너트 풀기부터 너트 조이기까지 정지 없이 완료 |
| 비전 보정 | 소켓 5개가 너트에 모두 들어가 풀기·조이기 완료 |
| 예정 밖 접촉 | 300 N을 넘는 예정 밖 접촉(보호 정지) 0건 |
| 장착 품질 | 휠 장착이 확인되지 않으면 너트를 조이지 않고 정지 |

---

## 2. 주요 기능

### 휠·너트 인식과 경로 보정 (Vision → IK)
- **검출**: YOLO11s가 컬러 영상에서 휠·너트·허브·스터드 4종을 찾습니다.
- **3D 계산**: 깊이 영상에 RANSAC 평면·원 맞춤(PCD 114.3 mm)을 적용해 휠 중심·축·너트 5개 좌표를 구합니다.
- **보정**: 비전 결과로 목표 자세를 고쳐 역기구학(IK)을 다시 풀고 관절 목표를 수정합니다.

### 로봇 2대 협업
- **너트 로봇** (Kawasaki RS013N + 5축 너트 헤드): 레일로 이동하며 차량을 스캔하고 너트 5개를 동시에 풀고 조입니다 (목표 117 N·m).
- **휠 로봇** (Kawasaki RS080N + 4조 그리퍼): 휠을 잡아 탈거 → 반출 컨베이어 → 반입 컨베이어 → 재장착합니다.
- 두 로봇의 경로와 시간은 차종별로 미리 계산하고(`cell/plans/`), 로봇끼리·차체·펜스와의 간섭을 사전에 검사합니다.
- **대상 차량 4종**: 현대 아반떼 CN7 · 기아 K5 DL3 · 현대 그랜저 GN7 · 기아 K9 RJ (자동 실행 기본값: 그랜저)

### 안전·품질 확인
- **조 여유 공간**: 그리퍼 조가 들어갈 공간(필요 79 mm)을 깊이 영상으로 재고, 모자라면 그리퍼를 ±40° 안에서 돌려 맞춥니다.
- **장착 확인**: 너트를 조이기 전 스터드 끝 깊이로 휠이 허브에 끝까지 들어갔는지 확인합니다. 실패하면 조이지 않고 정지합니다.
- **정지 조건**: 비전 노드 생존 신호가 5 s 끊기면 대기, 장착 확인 실패면 체결 전 정지, 300 N을 넘는 예정 밖 접촉은 경고로 기록합니다.

### 웹 모니터
- 작업 진행 상황, CCTV, 로봇 카메라 영상과 측정 결과, 라이트 커튼 상태를 브라우저(`:8014`)에서 봅니다.
- 비상정지와 재개를 누를 수 있습니다. 웹의 비상정지와 라이트 커튼 감지는 시연용 일시정지입니다.
- 작업 시작은 Isaac Sim의 재생(▶)으로 합니다. 웹의 "작업 시작" 버튼은 꺼 두었습니다 (차를 다시 불러올 때 차가 튀는 문제 때문).

---

## 3. 시스템 구조

```mermaid
flowchart LR
  subgraph PC1["PC1 · Isaac Sim 5.1"]
    CAM["D455 ×2<br/>gripper · nutrunner"] --> CELL["/v14_cell<br/>작업 제어 · IK 보정"] --> PHYS["PhysX 120 Hz<br/>로봇 2대 · 차량"]
  end
  subgraph PC2["PC2 · ROS 2 Jazzy"]
    VIS["/v14_vision<br/>YOLO + 깊이 기하"]
    WEB["/v14_web<br/>웹 서버 :8014"]
  end
  CELL -- "컬러 · 깊이 영상, /vision/request" --> VIS
  VIS -- "/vision/result, /vision/heartbeat" --> CELL
  CELL -- "/webui/state, 영상" --> WEB
  WEB -- "/webui/cmd" --> CELL
```

### ROS 2 노드 (3개)

| 노드 | 위치 | 역할 |
|---|---|---|
| `/v14_cell` | PC1 (Isaac Sim 내장 ROS 2) | 작업 제어, 카메라 촬영, 비전 결과로 보정, 웹에 상태 전달 |
| `/v14_vision` | PC2 | YOLO + 깊이로 휠·너트·허브 위치 계산, 장착 확인, 조 여유 공간 |
| `/v14_web` | PC2 | 웹 서버(:8014). 상태·영상 표시, 명령 전달 |

### 토픽

| 방향 | 토픽 | 메시지 타입 | 내용 |
|---|---|---|---|
| PC1 → PC2 | `/<cam>/color/image_raw` | `sensor_msgs/Image` | 촬영 컬러 영상 |
| PC1 → PC2 | `/<cam>/depth/image_rect_raw` | `sensor_msgs/Image` | 촬영 깊이 영상 (m) |
| PC1 → PC2 | `/<cam>/color/camera_info` | `sensor_msgs/CameraInfo` | 카메라 내부값 |
| PC1 → PC2 | `/<cam>/camera_pose` | `geometry_msgs/PoseStamped` | 월드 기준 카메라 자세 |
| PC1 → PC2 | `/vision/request` | `std_msgs/String` (JSON) | 촬영 요청 (id · cam · kind · car) |
| PC2 → PC1 | `/vision/result` | `std_msgs/String` (JSON) | 인식 결과 (휠 중심·축·너트 5개·장착 확인·여유 공간) |
| PC2 → PC1 | `/vision/heartbeat` | `std_msgs/String` | 생존 신호 (0.5 s마다) |
| PC2 → PC1 | `/<cam>/debug_image` | `sensor_msgs/Image` | 측정 결과 그림 |
| PC1 → PC2 | `/webui/state` | `std_msgs/String` (JSON) | 작업 상태·진행 목록 |
| PC1 → PC2 | `/webui/top/compressed`, `/webui/cam/<cam>/compressed` | `sensor_msgs/CompressedImage` | CCTV·로봇 카메라 영상 |
| PC2 → PC1 | `/webui/cmd` | `std_msgs/String` (JSON) | 비상정지·재개 |

`<cam>` = `gripper`(휠 로봇 D455) · `nutrunner`(너트 로봇 D455)

- 한 번의 촬영은 영상 4종과 요청을 **같은 시뮬레이션 시각**(`header.stamp`)으로 발행하고, PC2가 시각이 같은 것끼리 묶습니다.
- 10 s 안에 결과가 없으면 같은 id로 다시 요청합니다.
- `/clock`과 `/tf`는 발행하지 않습니다. 시각은 각 메시지의 `header.stamp`에 시뮬레이션 시각으로 담고, 카메라 좌표계는 `/<cam>/camera_pose`로 전달합니다.

### 제어 구조

| 단계 | 내용 |
|---|---|
| 계획 | 차종별 허브·스터드 위치로 두 로봇의 경로와 시간을 미리 계산 (60 Hz 샘플, `cell/plans/*.npz`) |
| 추종 | 물리 스텝(120 Hz)마다 계획 경로를 보간해 관절 목표 위치·속도를 전달 |
| 보정 | 촬영 때마다 비전 결과로 IK를 다시 풀어 관절 목표를 수정 |
| 구동 | PD 관절 제어 + 중력 보상. 팔 게인은 하중을 단 채 Gain Tuner로 튜닝한 값(씬 USD에 저장), 레일 게인은 질량 행렬로 계산 |

### 작업 흐름

```mermaid
flowchart TD
  A([대기]) --> B{비전 노드<br/>생존 신호?}
  B -- 아니오 --> A
  B -- 예 --> C[너트 로봇: 차량 스캔]
  C --> D[너트 촬영 → 너트 5개 좌표]
  D --> E[IK 보정 → 너트 5개 풀기]
  E --> F[휠 촬영 → 휠 중심 · 축<br/>조 여유 공간 측정]
  F --> G{여유 ≥ 79 mm?}
  G -- 아니오 --> G1[그리퍼 회전 ±40°] --> G
  G -- 예 --> H[휠 파지 → 탈거 → 반출 컨베이어]
  H --> I[작업자: 타이어 교체 · 밸런싱]
  I --> J[반입 휠 촬영 → 파지 → 허브에 장착]
  J --> K[장착 확인 촬영]
  K --> L{장착 정상?}
  L -- 아니오 --> L1[체결 전 정지]
  L -- 예 --> M[너트 5개 조임 117 N·m]
  M --> N([작업 완료])
```

---

## 4. 실행 환경

| | PC1 (시뮬레이션) | PC2 (비전 + 웹) |
|---|---|---|
| OS | Ubuntu 24.04 LTS | Ubuntu 24.04 LTS |
| 필요한 것 | Isaac Sim 5.1.0 | ROS 2 Jazzy, Python 3.12, YOLO 가상환경 |
| Python | 3.11 (Isaac Sim 내장, 추가 설치 없음) | 3.12 |
| ROS 2 | Isaac Sim 내장 브리지 (Jazzy) | `ros-jazzy-desktop` |
| GPU | NVIDIA RTX (개발: RTX 5080 노트북) | NVIDIA RTX (YOLO 추론) |

- 두 PC는 **같은 네트워크**(같은 스위치/공유기)에 있고 **`ROS_DOMAIN_ID`가 같아야** 합니다 (기본 136).
- PC가 한 대뿐이면 같은 PC에서 두 실행 스크립트를 터미널 두 개로 실행합니다. 이 경우 실제 시간이 더 걸립니다 (시험: 약 18분).

**동작을 확인한 PC2 패키지 버전** ([6. 설치](#6-설치)의 pip 명령이 같은 버전으로 설치)

| 패키지 | 버전 |
|---|---|
| ultralytics | 8.4.226 |
| torch / torchvision | 2.11.0+cu128 / 0.26.0+cu128 |
| numpy | 2.5.5 |
| opencv-python | 5.1.0.95 |
| scipy | 1.18.1 |
| matplotlib | 3.11.2 |

---

## 5. 저장소 완결성

**`git clone` 한 번으로 실행에 필요한 파일이 모두 들어옵니다.** 따로 내려받거나 복사해야 하는 파일은 없습니다.

### 실행에 필요한 것과 저장소 안 위치

| 필요한 것 | 저장소 안 위치 | 비고 |
|---|---|---|
| 셀 장면 | `isaacpjt/tire_cell/cell/tire_cell_v14.usdc` | `../assets`, `./textures`를 상대 경로로 참조 |
| 로봇 에셋 | `assets/rs080n_pzv160_flat.usda`, `assets/rs013n_flat.usdc` | Isaac Sim 에셋에서 추출해 포함 |
| 카메라 에셋 | `assets/rsd455_flat.usdc` | RealSense D455 |
| 그리퍼 | `cell/wheel_gripper_4jaw_v14.usda` | 4조 휠 그리퍼 |
| 차량 4종 | `assets/cars/*.usda`, `assets/car_specs.json` | 차종별 제원 포함 |
| 사전 계산 경로 | `cell/plans/*.npz` (12개) | 차종 4종 × 바퀴 구성 3가지 |
| YOLO 가중치 | `cell/models/yolo_wheel_v2.pt` | 학습 없이 바로 추론 |
| 제어 코드 | `cell/pc1/` | 작업 제어, 경로 계획, 기구학, ROS 브리지 |
| 비전·웹 코드 | `cell/pc2/`, `cell/common/`, `cell/web_ui/` | 비전 노드, 웹 서버, 화면 |
| 실행 스크립트 | `run_pc1.sh`, `run_pc2.sh`, `isaac_gui.sh`, `vision_pc2.sh` | 환경 변수 설정 포함 |

### 문서화한 것

| 항목 | 문서 위치 |
|---|---|
| OS, Isaac Sim, ROS 2, Python 버전 | [4. 실행 환경](#4-실행-환경) |
| 파이썬 패키지와 버전 | [4. 실행 환경](#4-실행-환경), [6. 설치](#6-설치) |
| 설치 명령 | [6. 설치](#6-설치) |
| 실행 순서 | [7. 실행 순서](#7-실행-순서) |
| 환경 변수 12개와 기본값 | [8. 환경 변수](#8-환경-변수) |
| 노드·토픽·메시지 타입 | [3. 시스템 구조](#3-시스템-구조) |

### 경로 의존성

- **절대 경로가 없습니다.** 모든 스크립트와 코드는 자기 파일 위치를 기준으로 다른 파일을 찾으므로, 저장소를 어느 폴더에 받아도 동작합니다.
- 홈 폴더 기준 기본값은 두 개뿐이며, 둘 다 환경 변수로 바꿀 수 있습니다: Isaac Sim 위치(`ISAACSIM_PATH`), YOLO 가상환경(`YOLO_PY`).

### 저장소에 없는 것 (따로 설치)

| 항목 | 설치 방법 |
|---|---|
| NVIDIA GPU 드라이버 | 제조사 안내 |
| Isaac Sim 5.1.0 (PC1) | NVIDIA 공식 배포 |
| ROS 2 Jazzy (PC2) | [6. 설치](#6-설치)의 apt 명령 |
| 파이썬 패키지 (PC2) | [6. 설치](#6-설치)의 pip 명령 |

실행할 때 만들어지는 파일(`cell/runs/`, `cell/logs/`, `v14_*.csv`)은 `.gitignore`로 제외했습니다. 장면·경로 계획을 다시 만드는 도구와 YOLO 학습 도구는 실행에 필요하지 않아 배포판에 넣지 않았습니다.

### 직접 확인하기

저장소를 받은 폴더에서 아래 두 명령으로 확인할 수 있습니다.

핵심 파일이 모두 있는지 (다섯 줄 모두 `OK`가 나와야 함):

```bash
for f in cell/tire_cell_v14.usdc cell/models/yolo_wheel_v2.pt assets/rs080n_pzv160_flat.usda assets/rs013n_flat.usdc assets/rsd455_flat.usdc; do [ -f "isaacpjt/tire_cell/$f" ] && echo "OK  $f" || echo "없음  $f"; done
```

특정 PC의 절대 경로가 코드에 남아 있는지 (아무것도 출력되지 않아야 함):

```bash
grep -rn "/home/" isaacpjt --include=*.py --include=*.sh --include=*.json
```

---

## 6. 설치

아래 명령은 모두 **저장소를 받은 폴더 안에서** 실행합니다. 저장소 위치는 어디든 상관없습니다.

### 공통: 저장소 받기 (PC1, PC2 모두)

```bash
git clone https://github.com/kmins031344-wq/isaac_ws.git
```

```bash
cd isaac_ws
```

### PC1: Isaac Sim

Isaac Sim 5.1.0을 설치합니다. 스크립트는 아래 순서로 설치 위치를 찾습니다.

`$ISAACSIM_PATH` → `~/isaacsim` → `~/isaac-sim` → `~/IsaacSim` → `/isaac-sim` → `/opt/isaacsim`

다른 곳에 설치했다면 실행할 때 `ISAACSIM_PATH=/설치/경로`를 앞에 붙입니다. 추가 파이썬 패키지는 필요 없습니다.

### PC2: ROS 2와 YOLO 가상환경

```bash
sudo apt update && sudo apt install -y ros-jazzy-desktop python3-opencv python3-numpy python3-pil python3-venv
```

```bash
python3 -m venv ~/yolo_env --system-site-packages
```

```bash
~/yolo_env/bin/pip install torch==2.11.0 torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cu128
```

```bash
~/yolo_env/bin/pip install ultralytics==8.4.226 numpy==2.5.5 opencv-python==5.1.0.95 scipy==1.18.1 matplotlib==3.11.2 pillow
```

- `--system-site-packages`는 ROS 2의 `rclpy`·`cv_bridge`를 가상환경에서 쓰기 위해 필요합니다.
- `rclpy`·`cv_bridge`는 pip가 아니라 ROS 2 Jazzy(apt)에서 옵니다. PC1은 Isaac Sim 내장 파이썬만 써서 추가 설치가 없습니다.
- 가상환경을 다른 곳에 만들었다면 실행할 때 `YOLO_PY=/경로/bin/python`을 앞에 붙입니다.

---

## 7. 실행 순서

**PC2를 먼저 켭니다.** 비전 노드가 없으면 PC1의 로봇이 인식 결과를 기다리며 대기합니다.

### 1) PC2: 비전 노드 + 웹 서버

```bash
bash isaacpjt/tire_cell/run_pc2.sh
```

- `/v14_vision`과 `/v14_web`이 켜지고 브라우저가 `http://localhost:8014`로 열립니다.
- PC1이 아직 꺼져 있으면 화면에 "연결 안 됨"이 뜨고, PC1이 켜지면 자동으로 이어집니다.
- 끄기: 이 터미널에서 `Ctrl+C`
- 옵션: `--show`(검출 결과 창 표시), `--opencv`(YOLO 없이 예전 OpenCV 인식)

### 2) PC1: Isaac Sim

```bash
bash isaacpjt/tire_cell/run_pc1.sh
```

- Isaac Sim이 켜지고 셀 장면(`tire_cell_v14.usdc`)을 그랜저로 불러옵니다. ROS 2 브리지는 스크립트가 켭니다.
- 예열 재생(잠깐 재생 후 정지)을 한 번 거친 뒤 자동으로 재생되어 작업을 시작합니다. 준비까지 약 2~3분이 걸립니다.
- 재생 직후 Isaac Sim이 30~50초 멈춘 것처럼 보이는 것은 정상입니다 (물리·GPU 초기화).
- 작업이 끝나면 타임라인이 멈춥니다.

**작업 중 조작 (Isaac Sim 타임라인)**

| 조작 | 동작 |
|---|---|
| 일시정지(⏸) → 재생(▶) | 멈춘 자리에서 이어서 진행 |
| 정지(■) → 재생(▶) | 0초로 돌아가 그랜저를 다시 불러와 처음부터 실행. **정지 후 5~10초 기다린 뒤 재생** |

### 3) 연결 확인 (선택)

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 node list
```

`/v14_cell`, `/v14_vision`, `/v14_web` 세 개가 보이면 정상입니다.

### 창만 띄워 직접 실행하기 (선택)

자동 실행 없이 Isaac Sim 창만 띄웁니다.

```bash
bash isaacpjt/tire_cell/isaac_gui.sh
```

그다음 Isaac Sim의 Window → Script Editor에 아래를 붙여 넣고 실행합니다.

```python
import os
exec(open(os.environ["TIRE_V14_DIR"] + "/pc1/mcp_reload.py", encoding="utf-8").read())
ctl = reload_v14(car="grandeur_gn7", wheels=2, play=True)
```

- `car`: `avante_cn7`, `k5_dl3`, `grandeur_gn7`, `k9_rj` 중 하나
- `wheels`: `2` = 전륜, `1` = 후륜, `4` = 전륜·후륜

---

## 8. 환경 변수

모두 선택 사항이며, 설정하지 않으면 기본값으로 동작합니다. 명령 앞에 붙여 씁니다 (예: `ROS_DOMAIN_ID=20 bash isaacpjt/tire_cell/run_pc2.sh`).

| 변수 | 쓰는 곳 | 기본값 | 내용 |
|---|---|---|---|
| `ROS_DOMAIN_ID` | PC1, PC2 | `136` | 두 PC가 같은 값이어야 함 |
| `RMW_IMPLEMENTATION` | PC1, PC2 | `rmw_fastrtps_cpp` | DDS 구현 |
| `ISAACSIM_PATH` | PC1 | (자동 탐색) | Isaac Sim 설치 폴더 |
| `TIRE_V14_DIR` | PC1 | (스크립트가 설정) | `cell` 폴더 위치. 보통 직접 설정할 필요 없음 |
| `TIRE_AUTOPLAY` | PC1 | `1` | `0`이면 준비 후 자동 재생하지 않음 |
| `TIRE_WEB_LOCAL` | PC1 | (없음) | `1`이면 웹 서버를 PC1에서 직접 띄움 |
| `TIRE_WEB_PORT` | PC1 | `8014` | `TIRE_WEB_LOCAL=1`일 때 웹 포트 |
| `YOLO_PY` | PC2 | `~/yolo_env/bin/python` | YOLO 가상환경의 파이썬 |
| `WEB_PORT` | PC2 | `8014` | 웹 서버 포트 |
| `NO_BROWSER` | PC2 | (없음) | 값이 있으면 브라우저를 자동으로 열지 않음 |
| `V14_DETECTOR` | PC2 | `yolo` | `opencv`면 YOLO 없이 인식 |
| `V14_FIT` | PC2 | `ransac` | 원·평면 맞춤 방식 |

---

## 9. 동적 조건 시험 (랜덤 스폰)

차량이 계획 위치에서 벗어나 있어도 비전이 찾아가 보정하는지 시험할 수 있습니다.
[창만 띄워 직접 실행하기](#창만-띄워-직접-실행하기-선택)의 Script Editor에서 옵션을 바꿔 실행합니다.

```python
ctl = reload_v14(car="grandeur_gn7", car_offset="random", hub_spin="random", play=True)
```

| 옵션 | 값 | 내용 |
|---|---|---|
| `car_offset` | `None` (기본) · `"random"` · `(dx_m, dy_m, yaw_deg)` | 차량을 계획 위치에서 옮김. `"random"`은 x ±30 mm, y ±50 mm, 회전 ±1.5° |
| `hub_spin` | `None` (기본) · `"random"` · 각도 | 허브(휠)를 돌려 놓음. `"random"`은 ±30° |
| `car_once` | `True` (기본) · `False` | `True`면 Stop → Play 할 때마다 차종이 4종 중 무작위로 바뀜 |

자동 실행(`run_pc1.sh`)은 재현성을 위해 차종을 그랜저로 고정하고 오프셋 없이 시작합니다.

---

## 10. 실행 기록과 검증 결과

### 실행 기록

Play 할 때마다 `isaacpjt/tire_cell/cell/runs/<날짜_시각>_<차종>/` 폴더에 결과가 남습니다.

| 파일 | 내용 |
|---|---|
| `summary.json` | 소요 시간, 완주 여부, 부하 설정 |
| `events.csv` | 작업 단계별 시각 |
| `vision.csv` | 촬영마다 비전 결과와 정답(시뮬레이션 TF)의 차이 |
| `contacts.csv` | 접촉 기록 (예정된 접촉과 예정 밖 접촉 구분) |
| `critical_path.csv` | 전체 시간을 정하는 단계 |
| `photos/` | 주요 순간 화면, 카메라 영상과 검출 결과 |

### 검증 결과 (시뮬레이션, 그랜저 왼쪽 앞바퀴)

| 항목 | 결과 |
|---|---|
| 전 공정 시뮬레이션 시간 | 약 297 s, 실패 0 |
| 예정 밖 접촉(보호 정지) | 0건 |
| 비전 오차 (전 공정 촬영 6번) | 휠 중심 0.16~1.6 mm, 너트 위치 최대 1.7 mm, 기울기 0.04° 이하 |
| 소켓 5개 축 어긋남 | 0.1 mm |
| 조 여유 공간 | 83.8 mm (필요 79 mm) |
| 너트 체결 | 5개 117 N·m (규격 107~127, 시뮬레이션 모델값) |
| 로봇 관절 추종 오차 | 최대 1.4° |
| YOLO11s 검증 mAP50-95 | 0.976 (합성 데이터 800장으로 학습) |
| 휠 인식 시간 | 16 ms (OpenCV 방식 542 ms) |
| 허브 인식 정확 성공 | 329 / 348 (95 %), 6가지 조건(잡음·조명·가림) 시험 |

### 인식 개선 과정

| 단계 | 방식 | 결과 |
|---|---|---|
| 1 | OpenCV + 최소제곱 원 맞춤 | 가짜 후보에 끌려가 휠 재장착 실패 (허브에서 450.8 mm 어긋남) |
| 2 | OpenCV + RANSAC | 재장착 성공 (2.4 mm). 깊이 잡음 ×3 조건에서는 58장 중 39장 성공 |
| 3 | YOLO 스터드 박스 + RANSAC | 깊이 잡음 ×3 조건 58장 중 49장, 전체 329 / 348 |

---

## 11. 폴더 구조

```text
isaac_ws/
├── README.md
└── isaacpjt/tire_cell/
    ├── run_pc1.sh                # PC1: Isaac Sim + 자동 시작
    ├── run_pc2.sh                # PC2: 비전 노드 + 웹 서버
    ├── isaac_gui.sh              # PC1: Isaac Sim 창만 띄우기
    ├── vision_pc2.sh             # PC2: 비전 노드만 실행
    ├── assets/                   # 로봇(RS080N, RS013N), D455, 차량 4종 USD, 차량 제원
    └── cell/
        ├── tire_cell_v14.usdc    # 셀 장면
        ├── wheel_gripper_4jaw_v14.usda
        ├── pc1/                  # 작업 제어, 경로 계획, 기구학, ROS 브리지, 실행 기록
        ├── pc2/                  # 비전 노드, YOLO 인식, 웹 서버
        ├── common/               # 비전 기하 계산, 웹 UI 공통 코드
        ├── models/               # YOLO 가중치
        ├── plans/                # 차종별 사전 계산 경로
        ├── web_ui/               # 웹 화면
        └── textures/             # 정비소 소품 텍스처
```

### 파이썬 파일

| 폴더 | 파일 | 내용 |
|---|---|---|
| `pc1/` | `autostart_v14.py` | 시작 자동화: 장면 → 그랜저 고정 → 웹 연결 → 앵글 전환 → 예열 → 자동 재생 |
| | `mcp_reload.py` | `reload_v14()`: 셀 장면을 열고 작업 제어를 설치 |
| | `cell_v14.py` | 작업 제어: 계획 경로 추종 + 비전 보정, 너트·휠 이벤트, 안전 정지, 실행 기록 |
| | `v14_layout.py` | 셀 배치·차량 기하 (`assets`의 차량 USD에서 읽음) |
| | `plan_v14.py`, `arm_kin.py`, `cell_kinematics.py` | 경로 계획·로봇 기구학 |
| | `v14_gripper.py`, `build_scene_v2.py` | 4조 그리퍼 치수·구조 |
| | `ros_bridge_v14.py` | ROS 2 노드 `/v14_cell` (촬영 발행, 결과·생존 신호 구독) |
| | `vision_capture.py` | 카메라 캡처 |
| | `run_record.py` | 실행 기록 (`cell/runs/`) |
| | `demo_cam_v14.py` | 작업 단계에 맞춘 앵글 전환 카메라 |
| `pc2/` | `vision_node.py` | ROS 2 노드 `/v14_vision` |
| | `vision_yolo.py`, `yolo_common.py` | YOLO 검출 → 깊이로 3D 계산 |
| | `web_pc2_v14.py` | ROS 2 노드 `/v14_web` + 웹 서버 |
| `common/` | `vision_v14.py` | 깊이 기하 계산 (RANSAC 평면·원, PCD, 장착 확인, 조 여유 공간) |
| | `web_ui_v14.py` | 웹 상태·영상을 ROS 2로 보냄(PC1), 웹 서버 공용 코드(PC2) |

---

## 12. 문제가 생기면

| 증상 | 확인할 것 |
|---|---|
| 웹 화면이 "연결 안 됨" | PC1이 켜져 있는지, 두 PC의 `ROS_DOMAIN_ID`가 같은지, 같은 네트워크인지 |
| 로봇이 "PC2 비전 대기"에서 멈춤 | PC2에서 `run_pc2.sh`가 실행 중인지, `ros2 node list`에 `/v14_vision`이 보이는지 |
| "Isaac Sim 의 isaac-sim.sh 를 찾지 못했습니다" | `ISAACSIM_PATH=/설치/경로`를 앞에 붙여 실행 |
| "YOLO 용 파이썬을 찾지 못했습니다" | [6. 설치](#6-설치)의 가상환경을 만들었는지 확인하거나 `YOLO_PY`로 위치 지정. 급하면 `--opencv` 옵션 |
| PC2가 PC1의 토픽을 못 받음 | 방화벽이 DDS(UDP)를 막는지, 두 PC가 같은 서브넷인지 |
| 포트 8014가 이미 사용 중 | `WEB_PORT=다른번호`를 앞에 붙여 실행 |
| 재생 후 30~50초 화면이 멈춤 | 첫 재생의 물리·GPU 초기화. 기다리면 진행 |
| 정지(■) 직후 바로 재생하면 차가 튐 | 차를 다시 불러오는 중. 정지 후 5~10초 기다렸다가 재생 |

---

## 13. 한계

- 물리 실행으로 확인한 것은 한 바퀴씩의 작업이며, 바퀴 4개를 동시에 병렬 처리하는 것은 수행하지 못했습니다.
- 허브 인식은 348회 중 19회(5 %) 실패했습니다. 스터드가 가려진 경우와 깊이 잡음이 큰 경우입니다.
- 타이어 교체·밸런싱은 펜스 밖 작업자 공정으로 두었고 로봇이 수행하지 않습니다.
- 웹 화면의 "작업 시작" 버튼은 꺼 두었고, 작업 시작과 차종 변경은 Isaac Sim 쪽에서 합니다.
- 타이어는 강체로 모델링해 변형이 반영되지 않습니다.
- 모든 수치는 시뮬레이션 결과이며 실제 장비로 검증하지 않았습니다.
