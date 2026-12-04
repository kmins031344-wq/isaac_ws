# 타이어 교체 로봇 셀 디지털 트윈 (Isaac Sim + ROS 2, PC 2대)

https://github.com/user-attachments/assets/08704068-e1ea-4ad4-b1e3-c1218b62de08

NVIDIA Isaac Sim 5.1 위에서 로봇 2대가 자동차 바퀴의 **너트 풀기 → 휠 탈거 → 타이어 교체·밸런싱 → 휠 재장착 → 너트 조이기**를 자동으로 수행하는 정비 셀 디지털 트윈입니다.
촬영할 때마다 PC2의 비전(YOLO + 깊이 영상)이 휠·너트 위치를 재고, PC1이 그 값으로 로봇 경로를 보정합니다.

- 휠 로봇: Kawasaki RS080N + 4조 휠 그리퍼 + RealSense D455
- 너트 로봇: Kawasaki RS013N + 5축 너트 헤드(소켓 5개, PCD 가변) + RealSense D455
- 대상 차량 4종: 현대 아반떼 CN7 · 기아 K5 DL3 · 현대 그랜저 GN7 · 기아 K9 RJ (시연: 그랜저 앞바퀴)
- 차량 · 그리퍼 · 너트 헤드 · 설비는 공개 제원으로 만든 모델이며 제조사 CAD가 아닙니다.

## 실행 환경

| | PC1 (시뮬레이션) | PC2 (비전 + 웹) |
|---|---|---|
| OS | Ubuntu (Isaac Sim 5.1 지원 버전) | Ubuntu 24.04 |
| 필요한 것 | Isaac Sim 5.1 (`~/isaacsim`) | ROS 2 Jazzy, Python 3, YOLO 가상환경 `~/yolo_env` |
| GPU | NVIDIA RTX (개발: RTX 5080 노트북) | NVIDIA RTX (YOLO 추론) |

- 두 PC는 같은 네트워크에 연결합니다. ROS 2 설정은 스크립트 기본값 `ROS_DOMAIN_ID=136`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.
- PC1 은 Isaac Sim 만 있으면 됩니다. ROS 2 는 Isaac Sim 내장 브리지를 쓰고, OpenCV · NumPy · PIL 도 Isaac Sim 에 들어 있습니다.

## 설치 (처음 한 번)

**두 PC 공통: 저장소 받기**

```bash
cd ~ && git clone https://github.com/kmins031344-wq/isaac_ws.git
```

이미 받아 둔 PC 는 `cd ~/isaac_ws && git pull`.

**PC1: Isaac Sim 5.1**

Isaac Sim 5.1 을 `~/isaacsim` 에 설치합니다 (`~/isaacsim/isaac-sim.sh` 가 있어야 함). 다른 위치면 실행할 때 `ISAACSIM_PATH=/경로/isaacsim` 을 붙입니다.

**PC2: ROS 2 Jazzy + YOLO 가상환경**

```bash
sudo apt install ros-jazzy-desktop python3-opencv python3-numpy python3-pil python3-venv
python3 -m venv ~/yolo_env --system-site-packages
~/yolo_env/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128   # RTX 50 시리즈 = CUDA 12.8
~/yolo_env/bin/pip install ultralytics
~/yolo_env/bin/pip install --upgrade matplotlib scipy
```

`--system-site-packages` 는 가상환경에서 ROS 2 (rclpy) 가 보이게 하려는 것입니다. YOLO 가중치는 저장소에 들어 있습니다 (`cell/models/yolo_wheel_v2.pt`).
YOLO 환경 없이도 `run_pc2.sh --opencv` 로 실행할 수 있습니다 (OpenCV 인식).

## 실행

**1. PC2 (먼저): 비전 노드 + 웹 서버 + 브라우저**

```bash
bash ~/isaac_ws/isaacpjt/tire_cell/run_pc2.sh
```

브라우저가 `http://localhost:8014` 로 열립니다. PC1 이 켜지기 전에는 "PC1 Isaac 연결 안 됨"이 뜨고, 켜지면 자동으로 이어집니다.

**2. PC1: Isaac Sim**

```bash
bash ~/isaac_ws/isaacpjt/tire_cell/run_pc1.sh
```

켜면 누를 것 없이 자동으로 진행합니다 (약 2 ~ 3 분).

1. 셀 장면을 불러오고 차종을 **그랜저로 고정**, PC2 와 ROS 2 연결, 앵글 전환 카메라 켜기
2. **예열 재생 → 정지**: 첫 재생의 물리 초기화를 미리 하고 같은 차를 다시 불러옴
3. 준비가 끝나면 **자동 재생**. 재생 직후 Isaac 이 30 ~ 50 초 멈춘 것처럼 보이는 것은 정상

**3. 연결 확인 (선택, 아무 PC)**

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 node list
```

`/v14_cell` (PC1), `/v14_vision`, `/v14_web` (PC2) 세 개가 보이면 정상입니다.

**작업 중 조작 (Isaac 타임라인)**

- 일시정지(⏸) → 재생(▶): 멈춘 자리에서 이어서 진행
- 정지(■): 0초로 돌아가 그랜저를 다시 불러옴. **5~10초 기다린 뒤** 재생
- 웹 화면: 작업 진행 · CCTV · 로봇 카메라 실시간/측정 결과 · 라이트 커튼 상태 · 비상정지. 작업 시작은 Isaac 재생으로 합니다(웹의 작업 시작 버튼은 꺼 둠).

**옵션**

| 대상 | 방법 | 내용 |
|---|---|---|
| PC2 | `run_pc2.sh --opencv` | YOLO 없이 OpenCV 인식만 |
| PC2 | `run_pc2.sh --show` | 비전 노드 창에 검출 결과 표시 |
| PC2 | `NO_BROWSER=1`, `WEB_PORT=8014` | 브라우저 자동 열기 끄기, 웹 포트 |
| PC1 | `TIRE_AUTOPLAY=0 bash run_pc1.sh` | 예열까지만 하고 재생은 직접 |
| PC1 | `TIRE_WEB_LOCAL=1 bash run_pc1.sh` | 웹 서버를 PC1에서 띄움 (PC2 없이 확인할 때) |
| 둘 다 | `ROS_DOMAIN_ID=번호` | 도메인 변경 (두 PC 같게) |

Isaac Script Editor에서 다시 불러오기 · 카메라:

```python
import os; D = os.environ["TIRE_V14_DIR"]; exec(open(D + "/pc1/mcp_reload.py").read())
reload_v14(car="grandeur_gn7", wheels=2)          # wheels: 2 = 전륜, 4 = 전륜·후륜, 1 = 후륜
import demo_cam_v14 as DC; DC.start()              # 앵글 전환 (끄기: DC.stop())
```

## 시스템 구성

노드 3개가 **ROS 2 토픽으로만** 통신합니다. Isaac Sim 쪽은 Action Graph를 쓰지 않고, Isaac 내장 ROS 2 브리지 확장의 `rclpy`를 Python에서 직접 씁니다.

| 노드 | 위치 | 역할 |
|---|---|---|
| `/v14_cell` | PC1 (Isaac Sim) | 작업 제어, 카메라 촬영, 비전 결과로 보정, 웹에 상태 전달 |
| `/v14_vision` | PC2 | YOLO + 깊이로 휠 · 너트 · 허브 위치 계산, 장착 확인, 조 여유 공간 |
| `/v14_web` | PC2 | 웹 서버(:8014). PC1 상태 · 영상 표시, 비상정지 명령 전달 |

| 방향 | 토픽 | 내용 |
|---|---|---|
| PC1 → PC2 | `/<cam>/color/image_raw`, `/<cam>/depth/image_rect_raw` | 촬영 컬러(rgb8) · 깊이(32FC1, m) 1280×800 |
| PC1 → PC2 | `/<cam>/color/camera_info`, `/<cam>/camera_pose` | 카메라 내부값 · 월드 기준 자세 |
| PC1 → PC2 | `/vision/request` | 촬영 요청(JSON: 번호 · 카메라 · 종류 · 차종) |
| PC2 → PC1 | `/vision/result` | 인식 결과(JSON: 휠 중심 · 축 · 너트 5개 · 장착 확인 · 여유 공간) |
| PC2 → PC1 | `/vision/heartbeat` | 생존 신호 0.5 s 마다 (5 s 끊기면 PC1 작업 대기) |
| PC1 → PC2 | `/webui/state`, `/webui/top/compressed`, `/webui/cam/<cam>/compressed` | 작업 상태(1 s) · CCTV · 로봇 카메라 영상(JPEG) |
| PC2 → PC1 | `/webui/cmd` | 비상정지 · 재개 |
| PC2 안 | `/<cam>/debug_image` | 측정 결과 그림 (비전 → 웹) |

`<cam>` = `gripper`(휠 로봇 D455) · `nutrunner`(너트 로봇 D455). 촬영 한 번은 요청 번호 하나로 짝을 맞추고, 결과가 올 때까지 PC1은 계획 시계를 멈추고 자세를 유지합니다(보통 0.2 s, 10 s 넘으면 다시 요청).


## 저장소 구조

실행에 필요한 파일만 들어 있습니다.

```text
isaac_ws/
├── README.md
├── .gitignore
└── isaacpjt/
    └── tire_cell/
        ├── run_pc1.sh             # PC1: Isaac + 셀 장면 + 예열 + 자동 재생
        ├── isaac_gui.sh           # PC1: Isaac 실행 (run_pc1.sh 가 씀)
        ├── run_pc2.sh             # PC2: 비전 노드 + 웹 서버 + 브라우저
        ├── vision_pc2.sh          # PC2: 비전 노드 (run_pc2.sh 가 씀)
        ├── assets/                # 로봇(RS080N · RS013N) · D455 · 차량 4종 USD, 차량 제원 JSON
        └── cell/
            ├── tire_cell_v14.usdc         # 셀 장면 (../assets, ./textures 를 상대 경로로 참조)
            ├── wheel_gripper_4jaw_v14.usda # 4조 휠 그리퍼
            ├── textures/          # 장면 장식 그림
            ├── plans/             # 차종 4종 × 전륜(2w) · 전후륜(4w) · 후륜(1w) 경로 · 작업 단계
            ├── models/            # YOLO 가중치 (yolo_wheel_v2.pt)
            ├── web_ui/index.html  # 웹 화면
            ├── pc1/               # PC1 (Isaac Sim 안에서 실행)
            ├── pc2/               # PC2 (비전 · 웹 노드)
            └── common/            # 두 PC 공용
```

### 파이썬 파일

| 폴더 | 파일 | 내용 |
|---|---|---|
| `pc1/` | `autostart_v14.py` | 시작 자동화: 장면 → 그랜저 고정 → 웹 연결 → 앵글 전환 → 예열 → 자동 재생 |
| | `mcp_reload.py` | `reload_v14()`: 셀 장면을 열고 작업 제어를 설치 |
| | `cell_v14.py` | 작업 제어: 계획 경로 재생(60 Hz) + 비전 보정, 너트 · 휠 이벤트, 안전 정지, 실행 기록 |
| | `v14_layout.py` | 셀 배치 · 차량 기하 (assets 의 차량 USD 에서 읽음) |
| | `plan_v14.py`, `arm_kin.py`, `cell_kinematics.py` | 경로 계획 · 로봇 기구학 |
| | `v14_gripper.py`, `build_scene_v2.py` | 4조 그리퍼 치수 · 구조 |
| | `ros_bridge_v14.py` | ROS 2 노드 `/v14_cell` (촬영 발행, 결과 · 생존 신호 구독) |
| | `vision_capture.py` | Replicator 카메라 캡처 |
| | `run_record.py` | 실행 기록 (`cell/runs/`) |
| | `demo_cam_v14.py` | 작업 단계에 맞춘 앵글 전환 카메라 |
| `pc2/` | `vision_node.py` | ROS 2 노드 `/v14_vision` |
| | `vision_yolo.py`, `yolo_common.py` | YOLO 검출 → 깊이로 3D 계산 |
| | `web_pc2_v14.py` | ROS 2 노드 `/v14_web` + 웹 서버 |
| `common/` | `vision_v14.py` | 깊이 기하 계산 (RANSAC 평면 · 원, PCD, 장착 확인, 조 여유 공간) |
| | `web_ui_v14.py` | 웹 상태 · 영상을 ROS 2 로 보냄(PC1), 웹 서버 공용 코드(PC2) |

모든 모듈은 `cell/` 을 기준 경로로 쓰고, `pc1 · pc2 · common` 을 import 경로에 넣습니다.
장면 · 경로 계획을 다시 만드는 도구와 YOLO 학습 도구는 배포판에 넣지 않았습니다.

## 동작 확인 (2026-12-04, 이 배포판 그대로, 그랜저 앞바퀴, YOLO 비전)

- 전 공정 시뮬레이션 시간 약 5분 (296 s), 실패 0, 보호 정지 0
- 비전 (촬영 6번): 휠 중심 오차 0.16 ~ 1.6 mm, 너트 위치 오차 최대 1.7 mm, 기울기 0.04° 이하, 한 번 처리 약 0.2 s
- 조 여유 공간 83.8 mm (필요 79 mm), 장착 확인 정상 (스터드 끝 −0.9 mm, 깊이 차 0.5 mm)
- 너트 5개 117 N·m 체결 (규격 107 ~ 127, 시뮬레이션 모델값), 로봇 관절 추종 오차 최대 1.4°
- PC1 · PC2 를 PC 한 대에서 같이 돌리면 실제 시간이 더 걸림 (시험: 약 18분)

## 알아 둘 것

- **첫 재생 멈춤**: 재생할 때 Isaac이 30~50초 멈춥니다(물리 · GPU 초기화). 이때 제어기보다 물리가 먼저 몇 스텝 돌 수 있어서, 시작 직후에는 너트 충돌을 꺼 두었다가 제어기가 너트를 허브에 맞춘 뒤(0.3 s) 켭니다.
- **조 여유 공간**: PC2가 깊이 영상으로 그리퍼 조 4개 자리의 빈 공간(필요 79 mm)을 잽니다. 모자라면 그리퍼를 ±40° 안에서 돌려 맞추고, 맞는 각도가 없으면 일시정지합니다(재생하면 계속).
- **정지 조건**: PC2 생존 신호 5 s 끊김 → 대기 · 장착 확인 실패 → 체결 전 정지 · 접촉 300 N 초과 → 경고 · 기록
- **웹 화면의 비상정지 · 라이트 커튼 감지**는 시연용 일시정지(부가 기능)입니다.
- 실행하면 `cell/runs/`(실행 기록), `cell/logs/`(촬영 원본), `cell/v14_*.csv`가 생기며 저장소에는 올리지 않습니다(.gitignore).

## 문제 해결

| 증상 | 원인 · 해결 |
|---|---|
| PC1 로그에 `PC2 vision node not running` 이 계속 찍히고 0 초에서 안 움직임 | PC2 비전 노드가 꺼져 있음 → PC2 에서 `run_pc2.sh`. 두 PC 의 `ROS_DOMAIN_ID` · 네트워크 확인 |
| `YOLO 용 파이썬을 찾지 못했습니다` (PC2) | `~/yolo_env` 없음 → 위 설치 또는 `run_pc2.sh --opencv` |
| `Isaac Sim 의 isaac-sim.sh 를 찾지 못했습니다` (PC1) | `ISAACSIM_PATH=/경로/isaacsim bash run_pc1.sh` |
| 재생 후 30 ~ 50 초 화면이 멈춤 | 첫 재생의 물리 · GPU 초기화. 기다리면 진행 |
| 웹 화면이 "PC1 Isaac 연결 안 됨" | PC1 이 아직 켜지는 중이거나 ROS 2 연결 안 됨 (`ros2 node list` 로 확인) |
| 정지(■) 직후 바로 재생하면 차가 튐 | 차를 다시 불러오는 중. 정지 뒤 5 ~ 10 초 기다렸다가 재생 |
