# 타이어 교체 디지털 트윈 V14 (2026-12-02)

**이 폴더 하나만 있으면 셀이 돌아갑니다.** 옛 버전(v7·v8·v12·v13) 폴더나 옛 너트러너(스핀들 1개) 파일은 들어 있지 않고, 필요하지도 않습니다.

## 바로 실행

1. 이 zip 을 `~/isaac_ws/` 에 풉니다 → `~/isaac_ws/tire_twin_v14/`
   (다른 곳에 풀어도 됨. 스크립트는 자기 위치 기준으로 동작)
2. PC2 (비전 노드) 먼저 — 이 노드가 없으면 셀이 시작하지 않고 기다립니다
   ```bash
   bash ~/isaac_ws/tire_twin_v14/run_pc2_v14.sh --show
   ```
3. PC1 (Isaac Sim 5.1) — 둘 중 하나
   - **창 띄워서 보기**
     ```bash
     bash ~/isaac_ws/tire_twin_v14/start_isaac_gui_pc1_v14.sh
     ```
     창이 뜨면 Window → Script Editor 에 아래를 붙여 넣고 실행:
     ```python
     import os; D = os.environ["TIRE_V14_DIR"]
     exec(open(D + "/mcp_reload.py").read())
     reload_v14(car="grandeur_gn7", wheels=2, play=True)
     ```
   - **스크립트로 바로 실행**
     ```bash
     bash ~/isaac_ws/tire_twin_v14/run_pc1_v14.sh --car grandeur_gn7
     ```
     (`--headless --exit` 를 붙이면 창 없이 돌고 끝나면 종료)
4. 결과: `tire_cell_v14/runs/<날짜시각>_<차종>/` (summary.json, events.csv, contacts.csv, photos, replay.npz)

- 차종: `avante_cn7`, `k5_dl3`, `grandeur_gn7`, `k9_rj` (전부 5×114.3, M12×1.5) / 바퀴: `--wheels 2` (같은 쪽 앞+뒤) 또는 `4`
- Isaac Sim 이 `~/isaacsim` 이 아니면 `ISAACSIM_PATH=/경로 bash ...`
- ROS 도메인은 PC1·PC2 같아야 함 (기본 136, `ROS_DOMAIN_ID=번호 bash ...`)
- `~/isaacsim-mcp-server` 가 있으면 시작 스크립트가 Claude 용 MCP 확장을 같이 켭니다 (없으면 그냥 실행)

## 폴더 구성

| 경로 | 내용 |
| --- | --- |
| `start_isaac_gui_pc1_v14.sh` / `run_pc1_v14.sh` / `run_pc2_v14.sh` | 실행 스크립트 |
| `tire_cell_v14/tire_cell_v14.usdc` | **셀 씬 (지금 씬)** |
| `tire_cell_v14/cell_v14.py` | 셀 컨트롤러 (물리 실행, 이벤트, 기록) |
| `tire_cell_v14/plans/` | 4차종 × 바퀴 2·4개 계획 (make_plans.py 로 만든 것) |
| `tire_cell_v14/robot_desc/` | 충돌 구: `rs013n_nut5head.*` (너트러너 + 5축 헤드 + 보관판, 120개), `rs080n_wheelgripper*` (휠 로봇) |
| `tire_cell_v14/gaintune_nutrunner_v14.usd` | 너트러너만 남긴 게인튜닝용 씬 (중력 켬, 최종 게인) |
| `tire_cell_v14/vision_node.py`, `vision_v14.py` | PC2 비전 |
| `assets/` | 차량 4종(cars/), 로봇 RS080N·RS013N, 카메라 D455 |
| `docs/` | 게인튜닝 단계별 PDF, 충돌 구 PDF, 최종 게인표, 게인튜닝 기록(npz) |

## V14 에 들어 있는 것 (= 12/02 까지 한 것)

- **너트 로봇 공구:** 소켓 5개짜리 5축 너트 헤드 (PCD 100~130 가변, 8.0 kg). 너트 5개를 한 번에 풀고 조임
- **소켓:** 21 mm 육각 구멍 (너트 맞변 21 mm + 틈 0.3 mm, 깊이 40 mm)
- **너트:** M12×1.5, 21 mm 육각, 60° 시트. 시트 쪽에 스터드가 들어가는 나사 구멍
- **너트러너 게인 (중력 켬, Gain Tuner 로 다시 튜닝, 전 관절 오버슈트 0%)**
  Stiffness 1e7 / Damping J1 541,000 · J2 1,122,000 · J3 465,000 · J4 428,000 · J5 342,000 · J6 1,928.8
  (토크 포화 기준: Damping ÷ Stiffness ≥ 최고속도 ÷ (2 × 가장 작은 감속도) × 1.2)
- **휠 로봇 게인:** 12/01 값 그대로 (508,377.4 / 734,572.5 / 535,027.8 / 323,167.5 / 38,867.9 / 375,000)
- **헤드 코어 직선 구동:** 2e5 N/m / 2e3 N·s/m (시험에서 오버슈트 0.2% 미만, 그대로)
- **충돌 구:** 5축 헤드 72개 + 너트 보관판 15개 새로 깖 (팔 구는 12/01 그대로)
- **너트 보관판 (12/02 밤 변경):** 캐리지의 원판에 볼트 원 2개 = 스터드 10개 (바깥 PCD 130, 안쪽 PCD 100 을 36° 돌려 놓음. 헤드가 PCD 100~130 으로 오므려지고 펴져서 두 원을 따로 씀).
  **앞·뒤 같이 하는 계획(`wheels=4`)에서 씀:** 앞바퀴 너트 → 바깥 원, 뒷바퀴 너트 → 안쪽 원, 각 바퀴는 제 너트로 다시 조임. 작업자가 앞 휠 타이어를 바꾸는 동안 뒷바퀴 너트를 풀고 뒷 휠을 뺌.
  앞바퀴만 하는 계획(`wheels=2`)은 그대로 (소켓이 문 채로 기다림, 판 안 씀). 판에 충돌체는 없음 (너트는 붙였다 떼는 방식)
- **웹 모니터:** `import web_ui_v14; web_ui_v14.start()` → http://<PC1>:8014 (자세한 것은 `tire_cell_v14/web_ui_v14.py` 머리말)
- **배치:** 컨베이어 작업자 쪽으로 0.6 m 더 김 (빔 위치는 그대로라 ISO 13855 거리 같음), 컨베이어 옆 노란 뮤팅 센서 상자 없앰

## 12/02 확인한 결과 (그랜저, 바퀴 2개)

- 완주 약 297 s (계획 296.3 s), 예상 밖 접촉 0, 보호정지 0, 실패 0
- 소켓 5개 모두 너트 축 어긋남 0.1 mm 로 물음, PCD 측정 113.8~113.9 mm → 114.3 규격
- 너트 로봇 추종오차 최대: J1 3.3°, J4 2.8° (t≈267 s)
- 충돌 구 검사(`python3 tire_cell_v14/sphere_check_v14.py tire_cell_v14/runs/<실행폴더>`): 헤드·보관판 구 겹침 없음.
  너트 로봇 link2-link4 −2.0 cm, 휠 로봇 jaw-link1 −5.9 cm, 타이어-link1 −7.9 cm 는 12/01 부터 있던 팔 구 (물리 실행 접촉은 0)

## 다시 만들 때 (코드를 고쳤을 때만)

pxr 가 있는 파이썬이 필요합니다. Isaac Sim 의 USD 라이브러리를 쓰면 Isaac 을 켜지 않고 됩니다.
```bash
U=$(ls -d ~/isaacsim/extscache/omni.usd.libs-*)
cd ~/isaac_ws/tire_twin_v14/tire_cell_v14
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh make_plans.py        # 계획 (약 3분)
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh build_v14.py         # 씬 -> tire_cell_v14.usdc
PYTHONPATH=$U LD_LIBRARY_PATH=$U/bin ~/isaacsim/python.sh make_gaintune_nut5.py  # 게인튜닝용 씬
```
- 게인은 `build_v14.py` 의 `ARM_DRIVE`, 헤드·보관판 치수는 `v14_layout.py` 의 `HEAD`, `NUT_PLATE`

## 알려진 점 / 남은 일

- **앞·뒤 동시 계획(4w)과 보관판 동작은 계획 계산까지만 확인, Isaac 물리 실행은 아직 안 함** (계획 4차종: 약 489~491 s, 예전 515 s. 로봇끼리 최소 틈 21.6 cm, 너트 로봇-차체 11.7~20.9 cm)
- K9 RJ 너트 규격은 2차 자료로 M12×1.5, 5×114.3, 107~127 N·m 확인 (공식 정비 지침서는 미확인)
- 임팩트 타격, 토크 스틱 토크 제한, 조임 반력은 모델에 없음 (117 N·m 은 기록용 값)
- 로봇 정지시간 T 미측정 (ISO 13855 판정은 T ≤ 0.75 s 가정)
