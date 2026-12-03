# 타이어 교체 셀 모니터 (웹 UI) — v14

## 넣는 곳
`web_ui_v14.py` 와 `web_ui/` 폴더를 `tire_twin_v14/tire_cell_v14/` 안에 그대로 넣습니다 (기존 파일은 안 바꿈).

## 켜기 (Isaac Sim, 셀을 불러온 뒤 Script Editor 에서)
```python
import os; D = os.environ["TIRE_V14_DIR"]
exec(open(D + "/mcp_reload.py").read())
reload_v14(car="grandeur_gn7", wheels=2, play=True)
import web_ui_v14; web_ui_v14.start()        # http://<PC1 주소>:8014
```
끄기: `web_ui_v14.stop()` · 탑뷰 범위 바꾸기: `web_ui_v14.set_top(cx=0.5, cy=-2.2, width_m=14.4, height_m=11.2)`

## Isaac 없이 화면만 보기
```bash
python3 tire_cell_v14/web_ui_v14.py --demo --speed 4      # http://localhost:8014
```

## 확인 상태 (2026-12-02)
- 데모 모드로 확인함: 화면, 작업 순서 로그, 비상정지/재개, 침입 시험 → 정지 → 재개, 차종·바퀴 변경
- **Isaac 안에서는 아직 안 돌려 봄**: 탑뷰 카메라(정사영 범위 값), 타임라인 일시정지/재개, 차종 변경 후 자동 Play, 빔 켜짐 읽기
- 라이트 커튼 감지는 이 파일이 물체 위치만 보고 판단하는 간단한 방식 (cell_v14 에는 감지 로직 없음). 감지 대상은 `/World/Intruder` 아래 물체, 휠이 개구부를 지나가는 것은 '뮤팅'으로 표시만 함
- 포트가 네트워크에 열림: 같은 네트워크의 누구나 비상정지·차종 변경 가능
