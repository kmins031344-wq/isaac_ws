# 인계: tire_cell_v12 PC2(비전 PC) 설정 (PC2의 Claude가 읽는 문서)

작성일: 2026-11-30
목표: PC2에 v12 비전 노드를 두고 켜서, PC1(Isaac Sim)이 보내는 카메라 그림으로 휠·허브 좌표, 차량 스캔, 장착 확인을 계산해 돌려주게 한다.

## 0. 사용자가 붙여 넣을 말

```
타이어 교체 셀 v12 비전 PC(PC2) 설정해 줘. 묶음 안의 "인계_v12_PC2_Claude용.md" 를 먼저 읽고 그 순서대로 해.
묶음은 <묶음을 푼 경로> 에 있어. 결과와 확인 못 한 것은 따로 정리해서 알려 줘.
```

## 1. PC2가 하는 일 (v12에서 바뀐 점)

- PC1(Isaac Sim)은 카메라 그림(컬러, 깊이, camera_info, 카메라 자세)을 ROS 2로 보내기만 한다.
- **좌표 계산은 PC2 비전 노드만 한다.** PC1은 v12부터 Isaac 안에서 대신 계산하지 않는다.
- 그래서 **PC2 노드가 꺼져 있거나 답이 늦으면 PC1 로봇이 제자리에서 기다린다.** PC2 노드는 PC1보다 먼저 켜 둔다.
- v12 노드는 `/v10/vision/heartbeat`(살아 있음 신호)를 0.5초마다 보낸다. PC1은 이 신호가 5초 끊기면 셀 전체를 멈추고, 신호가 없으면 시작하지 않는다.
- PC2가 계산하는 것:
  - 촬영 5종 (look_nuts, look_wheel, look_hub, look_in, look_seat). v12에서는 탈착기·밸런서 촬영(look_changer, look_bal) 대신 반입 컨베이어 위를 내려다보는 look_in이 있다: 휠·허브 중심과 축, 너트 5개 위치, 타이어 반지름과 집게 여유 공간
  - 차량 스캔 (한 실행에 약 61장, 640×400)
  - 장착 확인 (look_seat): 구멍 속 스터드 끝 깊이 → PC1이 장착 여부를 판정
- **v10 노드는 쓰면 안 된다.** 토픽이 같아서 연결은 되지만 장착 확인 값을 보내지 않아, PC1 셀이 look_seat에서 멈춘다.

## 2. 필요한 것

- Ubuntu + ROS 2 Jazzy (`/opt/ros/jazzy`)
- `python3-opencv`, `python3-numpy`
- (보기용, 선택) `ros-jazzy-rqt-image-view`
- Isaac Sim은 필요 없다.
- 없는 패키지가 있으면 **설치 전에 사용자에게 묻는다.**

## 3. 묶음에서 PC2가 쓰는 파일

| 파일 | 역할 | md5 |
| --- | --- | --- |
| `tire_twin_all/tire_cell_v12/vision_node.py` | ROS 2 비전 노드 (v12) | c2dc61ab6c60403c067cadb372ec59b4 |
| `tire_twin_all/tire_cell_v12/vision_v12.py` | 검출 알고리즘 (노드가 같은 폴더에서 불러옴) | 36d98bacfd1b097af83d2229ffffac4e |
| `tire_twin_all/run_pc2_v12.sh` | 실행 스크립트 (ROS 환경 설정 + 노드 실행) | - |

`tire_cell_v12` 폴더 전체를 두는 것이 가장 간단하다. 최소로는 위 두 `.py`가 같은 폴더에 있으면 된다.

## 4. 지킬 것

- 묶음 안의 코드는 고치지 않는다. 오류가 나면 오류 문장을 그대로 사용자에게 보여 주고 어떻게 할지 묻는다.
- **파일을 옮긴 뒤 md5로 확인한다.** 파일을 보냈다고 나와도 옛 파일이 남은 일이 여러 번 있었다.
- 예전 v10 비전 노드가 켜져 있으면 끈다 (같은 토픽에 노드가 둘이면 답이 두 번 간다). 끄기 전에 사용자에게 알린다.
- 실행해 보지 않은 것은 "미검증"이라고 말한다. 사용자는 결과를 발표에 그대로 쓴다.
- git 커밋은 사용자가 직접 한다.
- 방화벽 설정 변경(ufw 등)은 사용자에게 먼저 묻는다.

## 5. 순서

### 5-1. 파일 두기와 확인
```bash
mkdir -p ~/isaac_ws2
cp -a <묶음>/tire_twin_all ~/isaac_ws2/tire_twin_all_v12_pc2     # 또는 기존 ~/isaac_ws2/tire_twin_all 안에 tire_cell_v12/, run_pc2_v12.sh 를 넣음
cd ~/isaac_ws2/tire_twin_all_v12_pc2
md5sum tire_cell_v12/vision_node.py tire_cell_v12/vision_v12.py
```
md5가 3절 표와 같아야 한다.

### 5-2. 예전 노드 확인
```bash
ps aux | grep -E "vision_node.py" | grep -v grep
```
`tire_cell_v10/vision_node.py`가 돌고 있으면 사용자에게 알리고 끈다.

### 5-3. 네트워크 조건 (PC1과 같아야 함)
1. 같은 네트워크 (같은 공유기·스위치, 가능하면 유선)
2. 같은 `ROS_DOMAIN_ID` (기본 136)
3. 같은 RMW (기본 `rmw_fastrtps_cpp`)
4. 방화벽이 ROS 2(DDS) UDP를 막지 않을 것: `sudo ufw status`로 확인만 하고, 바꿔야 하면 사용자에게 묻는다.

### 5-4. 노드 켜기 (PC1보다 먼저)
```bash
cd ~/isaac_ws2/tire_twin_all_v12_pc2 && bash run_pc2_v12.sh --show
```
도메인 번호가 다르면 `ROS_DOMAIN_ID=번호 bash run_pc2_v12.sh --show`로 켠다. 이 터미널은 실행 내내 켜 둔다.

### 5-5. 연결 확인 (PC1에서 시뮬레이션이 돌 때)
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 topic list | grep v10
```
`/v10/gripper/...`, `/v10/nutrunner/...`, `/v10/vision/request`, `/v10/vision/result`, `/v10/vision/heartbeat`가 보이면 연결된 것이다. 살아 있음 신호는 `ros2 topic hz /v10/vision/heartbeat`로 약 2 Hz인지 확인한다. 토픽 이름이 `/v10/`인 것은 정상이다 (v12에서도 호환을 위해 그대로 둠).

PC1 터미널에는 `shot published on /v10/... (1 vision node listening; computed only on the node)`가 나와야 한다. `0 vision node listening`이면 연결이 안 된 것이고, PC1 로봇은 기다린다.

### 5-6. 동작 확인
PC2 노드 터미널에 촬영마다 이런 줄이 나온다.
```
gripper grandeur_gn7 FL: centre (x, y, z) m, rim 17.9 in, nuts 5  (약 900 ms)
```

| 확인할 것 | 기대값 |
| --- | --- |
| 차량 스캔 | 실행 초반(약 7~26 s)에 nutrunner 줄이 여러 개 (휠이 안 보인 장은 FAILED가 정상) |
| 촬영 6종 | 단계마다 1줄, 대부분 `nuts 5` |
| 장착 확인 (look_seat) | 결과 줄이 나오고, PC1 `events.csv`에 `vision seat check ... -> seated` |
| 처리 시간 | 1280×800 촬영 1장에 약 1초 이하 (v10 기록: 846~1148 ms) |
| 반입 컨베이어 촬영 (look_in) | 위에서 내려다본 휠에서 `nuts 5`. v12에서 새로 생긴 촬영이라 미검증 (못 찾으면 PC1은 계획 위치로 진행) |

카메라 보기 (선택):
```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=136 && ros2 run rqt_image_view rqt_image_view
```
토픽 `/v10/gripper/debug_image` 또는 `/v10/gripper/stream/annotated`를 고른다.

## 6. 문제가 생기면

| 증상 | 확인할 것 |
| --- | --- |
| PC1에 `PC2 vision node not running (no heartbeat ...)` | v12 노드가 켜져 있는지, 같은 네트워크·`ROS_DOMAIN_ID`인지, PC1에서 `ros2 topic hz /v10/vision/heartbeat`가 보이는지 |
| PC1에 `0 vision node listening` | 같은 네트워크인지, 같은 `ROS_DOMAIN_ID`인지, 방화벽, PC2 노드가 켜져 있는지 |
| PC1이 `waiting for PC2 vision reply`에서 계속 멈춤 | PC2 터미널에 오류가 있는지, 노드가 그림을 받았는지 (`ros2 topic hz /v10/gripper/color/image_raw`) |
| PC1이 look_seat에서 `PC2 node sent no seat check`로 정지 | PC2가 v10 노드를 쓰고 있음 → v12 `vision_node.py`로 바꿈 |
| `vision_v12` 모듈을 못 찾음 | `vision_node.py`와 `vision_v12.py`가 같은 폴더에 있는지 |
| `cv2` 또는 `numpy` 없음 | 설치 전에 사용자에게 물음 |

PC2는 결과를 파일로 저장하지 않는다 (터미널 로그만). 결과 파일은 PC1의 `tire_cell_v12/runs/`에 생긴다.

## 7. 사용자에게 보고할 형식
1. 파일 위치와 md5
2. 노드 실행 결과 (오류가 있으면 그대로)
3. 연결 확인 결과 (`ros2 topic list`, PC1의 listening 숫자)
4. 실행 중 받은 촬영 수와 실패한 촬영
5. 확인하지 못한 것

## 8. 묶음을 만들 때 확인하지 못한 것 (참고)
- v12 노드 변경(장착 확인 계산, 스캔 거름 값 `rim_inlier`, `pcd_res`, `u` 추가)은 문법 검사만 했다. 실제 ROS 2 위에서 PC1과 연결해 돌려 보지 않았다.
- PC1 쪽 대기·답 처리 흐름은 가짜 ROS로만 시험했다.
