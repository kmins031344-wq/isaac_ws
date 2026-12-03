# -*- coding: utf-8 -*-
"""
벽면 그림(PNG) 만들기: 타이어 랙·작업대·공구함·컴프레서 같은 소품을 3D 형상 대신 벽에 붙이는 그림으로 (씬을 가볍게).
  python3 make_textures.py  ->  textures/*.png   (각 그림의 실제 크기 [m] 는 SIZES)
"""
import os

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "textures")
PX = 200                                    # 1 m 당 픽셀
SIZES = {"rack_new": (4.2, 2.8), "rack_used": (3.4, 2.2), "workbench": (2.4, 2.1), "toolchest": (1.3, 1.6), "compressor": (1.4, 1.3),
         "sign_bay1": (1.6, 0.5), "sign_bay2": (1.6, 0.5), "sign_safety": (2.6, 0.5), "drums": (1.4, 1.0)}
WALL = (204, 194, 168)        # v14b: 벽 색(크림색)에 맞춤. 예전 (209, 211, 204)


def font(size):
    for p in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def canvas(name):
    w, h = SIZES[name]
    im = Image.new("RGB", (int(w * PX), int(h * PX)), WALL)
    return im, ImageDraw.Draw(im), int(w * PX), int(h * PX)


def tire(d, cx, cy, r, new=True):
    """정면에서 본 타이어 (세워 놓은 것)"""
    d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(24, 24, 26))
    d.ellipse([cx - r * 0.93, cy - r * 0.93, cx + r * 0.93, cy + r * 0.93], outline=(52, 52, 56), width=max(2, int(r * 0.05)))
    d.ellipse([cx - r * 0.60, cy - r * 0.60, cx + r * 0.60, cy + r * 0.60], fill=WALL if new else (70, 72, 76))
    if new:
        d.ellipse([cx - r * 0.60, cy - r * 0.60, cx + r * 0.60, cy + r * 0.60], outline=(40, 40, 44), width=3)
        d.rectangle([cx - r * 0.35, cy - r * 0.99, cx + r * 0.35, cy - r * 0.86], fill=(235, 190, 40))       # 새 타이어 라벨


def tire_side(d, x0, y0, w, h):
    """옆에서 본 타이어 (트레드가 보임)"""
    d.rounded_rectangle([x0, y0, x0 + w, y0 + h], radius=int(w * 0.28), fill=(26, 26, 28))
    for k in range(1, 4):
        x = x0 + w * k / 4
        d.line([x, y0 + h * 0.04, x, y0 + h * 0.96], fill=(60, 60, 64), width=max(2, int(w * 0.035)))


def rack(name, new):
    im, d, W, H = canvas(name)
    blue, orange = (30, 52, 120), (225, 110, 25)
    post = int(0.07 * PX)
    for x in (0, W - post):
        d.rectangle([x, int(0.05 * PX), x + post, H], fill=blue)
    levels = 3 if new else 2
    lv_h = (H - int(0.25 * PX)) / levels
    for i in range(levels):
        yb = H - int(0.12 * PX) - i * lv_h                    # 선반 보 윗면
        d.rectangle([0, yb, W, yb + int(0.07 * PX)], fill=orange)
        tw, th = int(0.235 * PX), int(0.64 * PX)
        n = int((W - 2 * post - 10) / (tw + 6))
        for k in range(n):
            x0 = post + 8 + k * (tw + 6)
            tire_side(d, x0, yb - th, tw, th)
            if new:
                d.rectangle([x0 + tw * 0.2, yb - th * 0.62, x0 + tw * 0.8, yb - th * 0.42], fill=(235, 190, 40))
    d.rectangle([int(W * 0.3), 0, int(W * 0.7), int(0.16 * PX)], fill=(140, 30, 25) if not new else (20, 90, 170))
    d.text((W // 2, int(0.08 * PX)), "NEW TIRES" if new else "USED TIRES", fill=(255, 255, 255), font=font(int(0.11 * PX)), anchor="mm")
    im.save(os.path.join(OUT, name + ".png"))


def workbench():
    im, d, W, H = canvas("workbench")
    d.rectangle([int(0.05 * PX), int(0.10 * PX), W - int(0.05 * PX), int(1.05 * PX)], fill=(150, 120, 80))          # 타공판
    for yy in range(int(0.16 * PX), int(1.0 * PX), int(0.06 * PX)):
        for xx in range(int(0.11 * PX), W - int(0.08 * PX), int(0.06 * PX)):
            d.point((xx, yy), fill=(105, 82, 52))
    tools = [(0.25, 0.25, 0.05, 0.55), (0.45, 0.25, 0.04, 0.45), (0.62, 0.25, 0.04, 0.38), (0.80, 0.22, 0.10, 0.10), (1.05, 0.25, 0.05, 0.60), (1.30, 0.25, 0.22, 0.06), (1.30, 0.40, 0.22, 0.06),
             (1.30, 0.55, 0.22, 0.06), (1.75, 0.25, 0.04, 0.50), (1.95, 0.25, 0.04, 0.42), (2.12, 0.25, 0.06, 0.30)]
    for x, y, w, h in tools:
        d.rounded_rectangle([x * PX, y * PX, (x + w) * PX, (y + h) * PX], radius=4, fill=(60, 62, 66))
    d.rectangle([0, int(1.18 * PX), W, int(1.27 * PX)], fill=(120, 86, 50))                                             # 상판
    d.rectangle([int(0.04 * PX), int(1.27 * PX), W - int(0.04 * PX), H], fill=(72, 76, 82))
    for k in range(3):
        x0 = int(0.10 * PX) + k * int(0.76 * PX)
        for j in range(2):
            y0 = int(1.34 * PX) + j * int(0.36 * PX)
            d.rectangle([x0, y0, x0 + int(0.68 * PX), y0 + int(0.30 * PX)], fill=(88, 92, 98), outline=(50, 52, 56), width=2)
            d.rectangle([x0 + int(0.24 * PX), y0 + int(0.12 * PX), x0 + int(0.44 * PX), y0 + int(0.16 * PX)], fill=(190, 190, 195))
    d.rectangle([int(0.9 * PX), int(1.02 * PX), int(1.2 * PX), int(1.18 * PX)], fill=(200, 40, 35))                     # 바이스
    im.save(os.path.join(OUT, "workbench.png"))


def toolchest():
    im, d, W, H = canvas("toolchest")
    red = (190, 30, 28)
    d.rectangle([int(0.12 * PX), int(0.10 * PX), W - int(0.12 * PX), int(0.62 * PX)], fill=red)
    d.rectangle([int(0.06 * PX), int(0.66 * PX), W - int(0.06 * PX), H - int(0.10 * PX)], fill=red)
    for j in range(3):
        y0 = int(0.16 * PX) + j * int(0.15 * PX)
        d.rectangle([int(0.18 * PX), y0, W - int(0.18 * PX), y0 + int(0.11 * PX)], fill=(160, 22, 22), outline=(120, 15, 15), width=2)
        d.rectangle([int(0.5 * PX), y0 + int(0.04 * PX), W - int(0.5 * PX), y0 + int(0.065 * PX)], fill=(205, 205, 210))
    for j in range(5):
        y0 = int(0.72 * PX) + j * int(0.155 * PX)
        d.rectangle([int(0.12 * PX), y0, W - int(0.12 * PX), y0 + int(0.12 * PX)], fill=(160, 22, 22), outline=(120, 15, 15), width=2)
        d.rectangle([int(0.45 * PX), y0 + int(0.045 * PX), W - int(0.45 * PX), y0 + int(0.07 * PX)], fill=(205, 205, 210))
    for x in (int(0.16 * PX), W - int(0.26 * PX)):
        d.ellipse([x, H - int(0.11 * PX), x + int(0.10 * PX), H - int(0.01 * PX)], fill=(30, 30, 32))
    im.save(os.path.join(OUT, "toolchest.png"))


def compressor():
    im, d, W, H = canvas("compressor")
    d.rounded_rectangle([int(0.10 * PX), int(0.55 * PX), W - int(0.10 * PX), int(1.05 * PX)], radius=int(0.24 * PX), fill=(35, 80, 150))     # 탱크
    d.rectangle([int(0.35 * PX), int(0.20 * PX), int(0.85 * PX), int(0.56 * PX)], fill=(55, 58, 62))                    # 펌프
    d.ellipse([int(0.90 * PX), int(0.22 * PX), int(1.22 * PX), int(0.54 * PX)], fill=(40, 42, 46), outline=(90, 92, 96), width=5)   # 풀리 덮개
    d.ellipse([int(0.15 * PX), int(0.34 * PX), int(0.31 * PX), int(0.50 * PX)], fill=(240, 240, 235), outline=(40, 40, 44), width=3)   # 게이지
    for x in (int(0.22 * PX), W - int(0.34 * PX)):
        d.rectangle([x, int(1.04 * PX), x + int(0.12 * PX), H - int(0.04 * PX)], fill=(30, 30, 32))
    d.text((W // 2, int(0.80 * PX)), "AIR  0.8 MPa", fill=(255, 255, 255), font=font(int(0.10 * PX)), anchor="mm")
    im.save(os.path.join(OUT, "compressor.png"))


def drums():
    im, d, W, H = canvas("drums")
    for k, col in enumerate(((30, 90, 160), (45, 48, 52))):
        x0 = int(0.08 * PX) + k * int(0.66 * PX)
        d.rounded_rectangle([x0, int(0.10 * PX), x0 + int(0.58 * PX), H - int(0.02 * PX)], radius=10, fill=col)
        for yy in (0.36, 0.66):
            d.rectangle([x0, int(yy * PX), x0 + int(0.58 * PX), int((yy + 0.025) * PX)], fill=tuple(int(c * 0.7) for c in col))
    im.save(os.path.join(OUT, "drums.png"))


def sign(name, text, bg, fg=(255, 255, 255)):
    im, d, W, H = canvas(name)
    d.rounded_rectangle([4, 4, W - 4, H - 4], radius=14, fill=bg)
    size = int(H * 0.42)
    while size > 10 and d.textlength(text, font=font(size)) > W * 0.88:
        size -= 2
    d.text((W // 2, H // 2), text, fill=fg, font=font(size), anchor="mm")
    im.save(os.path.join(OUT, name + ".png"))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    rack("rack_new", True)
    rack("rack_used", False)
    workbench()
    toolchest()
    compressor()
    drums()
    sign("sign_bay1", "BAY 1  로봇 셀", (20, 90, 170))
    sign("sign_bay2", "BAY 2  대기", (90, 95, 100))
    sign("sign_safety", "로봇 작업 중 출입 금지", (235, 190, 40), (20, 20, 20))
    print(sorted(os.listdir(OUT)))
