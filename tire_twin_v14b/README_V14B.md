# 타이어 교체 v14b (2026-12-03)

`tire_twin_v14` 를 그대로 두고 옆에 따로 둔 최신판입니다. 구조는 `tire_twin_v14` 와 같습니다 (`run_pc1_v14.sh`, `run_pc2_v14.sh`, `tire_cell_v14/`).

## v14 와 다른 점
- **앞·뒤 동시 작업 + 너트 보관판** (`변경내용_2026-12-02_앞뒤동시_보관판.md`)
- **동네 정비소 장식** (`decor_v14.py`, `make_decor_textures.py`): 벽·바닥·포스터·천장 형광등. 조명은 실제 정비소처럼 어둡게
  (하늘빛 500 · 햇빛 300 · 형광등 20000). 하늘빛을 220 까지 낮추면 차량 스캔(OpenCV)이 림을 잘못 잼
- **웹 UI** (`web_ui_v14.py`, `web_ui/index.html`, 포트 8014)
  - 왼쪽: CCTV(위에서 본 화면) 크게 + 아래 한 줄에 카메라 4칸 (그리퍼 실시간 · 그리퍼 측정 · 너트러너 실시간 · 너트러너 측정).
    측정 칸 = 비전 노드가 마지막으로 계산한 결과 그림 (/<cam>/debug_image, 다음 촬영까지 유지). 칸을 누르면 크게 보임
  - 작업 진행: 작업 시작 / 로봇 이동 중 / 너트러너 인식 / 타이어 인식 / 너트 작업 중 / 너트 작업 완료
  - 작업자가 차종을 입력하고 바퀴(전륜 / 전륜·후륜)를 고른 뒤 **작업 시작**을 눌러야 로봇이 움직임
  - 켤 때 비전 노드도 같이 켬: 4 초 안에 `/vision/heartbeat` 가 오면(다른 PC 에서 이미 실행 중) 그대로 쓰고, 없으면 같은 PC 에서 `run_pc2_v14.sh` 를 창 없이 띄움
    (결과는 웹 화면에. 창도 보려면 `web_ui_v14.start(show=True)`). `~/yolo_env` 가 없는 PC 면 `--opencv` 로 띄움. 기록 `tire_cell_v14/logs/vision_node_web.log`.
    `web_ui_v14.stop()` 하면 여기서 띄운 비전 노드도 끔
- **차종**: 처음 불러오면 그랜저, 그 뒤 정지 → 재생(또는 작업 끝난 뒤 재생)마다 다른 차종. 불러와도 바로 재생하지 않음 (`reload_v14(play=True)` 면 바로 재생)
- 비전 쪽 파일(`vision_node.py`, `vision_v14.py`, `yolo/`, `run_pc2_v14.sh`)은 `tire_twin_v14` (main) 과 같음 (YOLO 기본). 토픽은 `/vision/...`, `/<cam>/...`

## 켜기
PC1 (Isaac Sim): `bash start_isaac_gui_pc1_v14.sh` 로 Isaac 을 켠 뒤 Script Editor 에서
```python
import os; D = os.environ["TIRE_V14_DIR"]
exec(open(D + "/mcp_reload.py").read())
reload_v14()                                  # 그랜저, 재생 안 함
import web_ui_v14; web_ui_v14.start()         # http://<이 PC 주소>:8014  (비전 노드가 없으면 같이 켬)
```
PC2 (비전, 다른 PC 에서 따로 켤 때): `bash tire_twin_v14b/run_pc2_v14.sh --show` (ROS_DOMAIN_ID 136)

## YOLO 가중치
`*.pt` 는 git 에 안 올라갑니다. `tire_twin_v14b/tire_cell_v14/yolo/runs/wheel_v2/weights/best.pt` 에 없으면
`tire_twin_v14/tire_cell_v14/yolo/runs/wheel_v2/weights/best.pt` 를 씁니다 (이미 v14 에 넣어 둔 것 그대로 사용).

## 시연 실행 (12/03, 웹 서버는 PC2)

PC2 (먼저): 비전 노드 + 웹 서버 + 브라우저
```bash
bash ~/isaac_ws/tire_twin_v14b/start_pc2_v14.sh            # YOLO 없는 PC: --opencv, 검출 창: --show
```
PC1: Isaac + 작업 장면(그랜저, 작업 시작 대기) + PC2 와 ROS 연결
```bash
bash ~/isaac_ws/tire_twin_v14b/start_demo_pc1_v14.sh
```
- 브라우저: PC2 `http://localhost:8014` (다른 기기: `http://<PC2 주소>:8014`)
- PC1 <-> PC2 는 ROS 2 로만 주고받음 (ROS_DOMAIN_ID 136)
  - PC1 -> PC2: `/webui/state` (상태·작업 진행), `/webui/top/compressed` (CCTV), `/webui/cam/<gripper|nutrunner>/compressed`
  - PC2 -> PC1: `/webui/cmd` (작업 시작 · 비상정지 · 재개)
  - 측정 결과 그림은 PC2 비전 노드의 `/<cam>/debug_image` 를 PC2 웹이 바로 받음
- Isaac 이 이미 켜져 있으면 Script Editor: `import web_ui_v14; web_ui_v14.start_ros()`
- 예전처럼 PC1 에서 웹까지: `TIRE_WEB_LOCAL=1 bash start_demo_pc1_v14.sh` (또는 `web_ui_v14.start()`)
