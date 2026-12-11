#!/usr/bin/env python3
"""인쇄용 ArUco 마커 PDF를 만든다.

  python3 make_markers.py                       # 25 mm, 0~9번, 3장씩 -> aruco_4x4_25mm.pdf
  python3 make_markers.py --size 20 --ids 0-5   # 크기와 번호를 바꿀 때

인쇄할 때 반드시 '실제 크기(100%)'로 뽑고, 아래쪽 100 mm 눈금을 자로 재서 확인한다.
크기를 바꾸면 인식 노드의 marker_size 도 같은 값(m)으로 바꿔야 한다.
"""
import argparse

import cv2
from PIL import Image, ImageDraw, ImageFont

PX = 24                      # 1 mm = 24 px (609.6 dpi)
A4 = (210, 297)


def marker_image(dictionary, marker_id, side_px):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_px)


def font(mm):
    for path in ('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
                 '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf'):
        try:
            return ImageFont.truetype(path, int(mm * PX))
        except OSError:
            pass
    return ImageFont.load_default()


def parse_ids(text):
    out = []
    for part in text.split(','):
        if '-' in part:
            a, b = part.split('-')
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--size', type=float, default=25.0, help='검은 테두리 한 변 (mm)')
    ap.add_argument('--ids', default='0-9')
    ap.add_argument('--copies', type=int, default=3)
    ap.add_argument('--dict', default='DICT_4X4_50')
    ap.add_argument('--out', default='')
    a = ap.parse_args()

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dict))
    cells = int(a.dict.split('_')[1].split('X')[0]) + 2
    side = int(round(a.size * PX / cells)) * cells          # 칸마다 같은 픽셀 수가 되게
    margin = max(5.0, a.size / cells * 1.2)                  # 흰 여백: 한 칸 이상
    tile_w = a.size + 2 * margin
    tile_h = a.size + margin + margin + 3.0
    cols = int((A4[0] - 20) // tile_w)
    rows = int((A4[1] - 55) // tile_h)
    ids = [i for i in parse_ids(a.ids) for _ in range(a.copies)]
    pages = []
    f_small, f_head = font(2.4), font(4.0)
    for start in range(0, len(ids), cols * rows):
        page = Image.new('L', (A4[0] * PX, A4[1] * PX), 255)
        d = ImageDraw.Draw(page)
        d.text((10 * PX, 9 * PX), '%s  %g mm   -  print at 100%% (actual size), no "fit to page"'
               % (a.dict, a.size), font=f_head, fill=0)
        x0 = (A4[0] - cols * tile_w) / 2
        y0 = 22.0
        for n, marker_id in enumerate(ids[start:start + cols * rows]):
            cx = x0 + (n % cols) * tile_w
            cy = y0 + (n // cols) * tile_h
            box = [int(cx * PX), int(cy * PX), int((cx + tile_w) * PX), int((cy + tile_h) * PX)]
            d.rectangle(box, outline=190, width=2)
            img = Image.fromarray(marker_image(dictionary, marker_id, side))
            page.paste(img, (int((cx + margin) * PX), int((cy + margin) * PX)))
            d.text((int((cx + margin) * PX), int((cy + margin + a.size + margin * 0.55) * PX)),
                   'ID %d' % marker_id, font=f_small, fill=90)
        # 확인용 100 mm 눈금
        by = (A4[1] - 18) * PX
        bx = 20 * PX
        d.line([bx, by, bx + 100 * PX, by], fill=0, width=4)
        for mm in range(0, 101, 10):
            d.line([bx + mm * PX, by - (3 if mm % 50 else 5) * PX, bx + mm * PX, by], fill=0, width=4)
        d.text((bx + 104 * PX, by - 3 * PX), '100 mm  (measure this with a ruler)', font=f_small, fill=0)
        pages.append(page)
    out = a.out or 'aruco_%s_%gmm.pdf' % (a.dict.split('_')[1].lower(), a.size)
    pages[0].save(out, 'PDF', resolution=PX * 25.4, save_all=True, append_images=pages[1:])
    print('%s: %d쪽, 마커 %d개 (한 변 %.2f mm)' % (out, len(pages), len(ids), side / PX))


if __name__ == '__main__':
    main()
