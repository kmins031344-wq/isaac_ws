# -*- coding: utf-8 -*-
"""동네 정비소 장식용 그림 (v14b): 벽 포스터 3장, 바닥 베이 번호.  python3 make_decor_textures.py -> textures/decor_*.png"""
import os
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "textures")
FLOOR = (87, 89, 87)                      # decor_v14.COLORS["floor"] 와 같은 색 (바닥 그림 바탕)
SIZES = {"decor_poster_safety": (0.9, 1.2), "decor_poster_torque": (0.9, 1.2), "decor_poster_tire": (1.2, 0.9), "decor_bay01a": (2.6, 1.3)}
PX = 400


def font(size, bold=True):
    p = "/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular")
    return ImageFont.truetype(p, size) if os.path.exists(p) else ImageFont.load_default()


def poster(name, title, head_rgb, lines, w, h):
    W, H = int(w * PX), int(h * PX)
    im = Image.new("RGB", (W, H), (236, 234, 226))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W - 1, H - 1], outline=(70, 70, 70), width=6)
    d.rectangle([6, 6, W - 7, int(H * 0.2)], fill=head_rgb)
    f = font(int(H * 0.085))
    d.text((W / 2, H * 0.105), title, font=f, fill=(255, 255, 255), anchor="mm")
    y = H * 0.27
    fs = font(int(H * 0.052), False)
    for i, ln in enumerate(lines):
        d.ellipse([W * 0.07, y - H * 0.022, W * 0.07 + H * 0.044, y + H * 0.022], fill=head_rgb)
        d.text((W * 0.07 + H * 0.022, y), str(i + 1), font=font(int(H * 0.036)), fill=(255, 255, 255), anchor="mm")
        d.text((W * 0.17, y), ln, font=fs, fill=(40, 40, 40), anchor="lm")
        y += H * 0.105
    im.save(os.path.join(OUT, name + ".png"))


def main():
    poster("decor_poster_safety", "작업 안전 수칙", (28, 70, 140),
           ["리프트 아래 출입 금지", "보호구 착용", "로봇 구역 진입 전 정지 확인", "바닥 기름 즉시 제거", "공구는 제자리에", "비상정지 위치 확인"], *SIZES["decor_poster_safety"])
    poster("decor_poster_torque", "휠 너트 체결", (170, 60, 30),
           ["규격  M12 × 1.5", "PCD  114.3 mm (5홀)", "토크  107 ~ 127 N·m", "대각선 순서로 체결", "주행 50 km 후 재점검", "소켓  21 mm 육각"], *SIZES["decor_poster_torque"])
    poster("decor_poster_tire", "타이어 점검", (30, 110, 70),
           ["공기압 확인", "마모 한계 1.6 mm", "편마모 · 균열 확인", "밸런스 측정"], *SIZES["decor_poster_tire"])
    w, h = SIZES["decor_bay01a"]
    W, H = int(w * PX), int(h * PX)
    im = Image.new("RGBA", (W, H), (30, 62, 150, 0))          # 바탕 투명 (바닥이 그대로 보임)
    d = ImageDraw.Draw(im)
    blue = (30, 62, 150, 255)
    d.text((W / 2, H * 0.44), "01", font=font(int(H * 0.72)), fill=blue, anchor="mm")
    d.rectangle([W * 0.04, H * 0.86, W * 0.96, H * 0.94], fill=blue)
    im.save(os.path.join(OUT, "decor_bay01a.png"))
    print("decor textures ->", OUT)


if __name__ == "__main__":
    main()
