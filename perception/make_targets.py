#!/usr/bin/env python3
"""make_targets.py - printable, exact-size PDFs: minifigure and landmark tag cards, calibration checkerboard.

  python3 make_targets.py     writes targets/minifigure_tags.pdf (ids 0-5), targets/landmark_tags.pdf (ids 10-15)
                              and targets/checkerboard_9x6_25mm.pdf

Print at 100 % ("Actual size", not "Fit to page"), then check the 100 mm bar with a ruler.
The PDFs are drawn as vector squares, so the tag size is exact on any printer.
"""
import os
import sys

import cv2

MM = 72 / 25.4  # PDF points per millimeter
LETTER = (215.9, 279.4)


class Page:
    def __init__(self, w_mm, h_mm):
        self.w, self.h, self.ops = w_mm, h_mm, []

    def rect(self, x, y, w, h, gray=0.0):  # x, y = top-left corner in mm from the page's top-left
        self.ops.append(f'{gray:.2f} g {x * MM:.3f} {(self.h - y - h) * MM:.3f} {w * MM:.3f} {h * MM:.3f} re f')

    def frame(self, x, y, w, h, gray=0.6, width_mm=0.2):
        self.ops.append(f'{gray:.2f} G {width_mm * MM:.2f} w [{2 * MM:.1f} {2 * MM:.1f}] 0 d '
                        f'{x * MM:.3f} {(self.h - y - h) * MM:.3f} {w * MM:.3f} {h * MM:.3f} re S [] 0 d')

    def text(self, x, y, s, size=9):
        s = s.replace('\\', '\\\\').replace('(', '\\(').replace(')', '\\)')
        self.ops.append(f'0 g BT /F1 {size} Tf {x * MM:.2f} {(self.h - y) * MM:.2f} Td ({s}) Tj ET')

    def scale_bar(self, x, y):
        self.rect(x, y, 100, 1.2)
        for i in range(0, 101, 10):
            self.rect(x + i - 0.15, y - 2, 0.3, 2)
        self.text(x + 103, y + 1.5, '100 mm: check this with a ruler (print at 100 %, "Actual size")', 8)


def write_pdf(pages, path):
    objs = ['<< /Type /Catalog /Pages 2 0 R >>', None,
            '<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>']
    kids = []
    for p in pages:
        stream = '\n'.join(p.ops).encode()
        objs.append(f'<< /Length {len(stream)} >>\nstream\n'.encode() + stream + b'\nendstream')
        content_id = len(objs)
        objs.append(f'<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {p.w * MM:.2f} {p.h * MM:.2f}] '
                    f'/Resources << /Font << /F1 3 0 R >> >> /Contents {content_id} 0 R >>')
        kids.append(len(objs))
    objs[1] = f'<< /Type /Pages /Kids [{" ".join(f"{k} 0 R" for k in kids)}] /Count {len(kids)} >>'
    out, offsets = bytearray(b'%PDF-1.4\n'), []
    for i, o in enumerate(objs, 1):
        offsets.append(len(out))
        body = o if isinstance(o, bytes) else o.encode()
        out += f'{i} 0 obj\n'.encode() + body + b'\nendobj\n'
    xref = len(out)
    out += f'xref\n0 {len(objs) + 1}\n0000000000 65535 f \n'.encode()
    out += b''.join(f'{off:010d} 00000 n \n'.encode() for off in offsets)
    out += f'trailer\n<< /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n'.encode()
    with open(path, 'wb') as f:
        f.write(out)


def marker_cells(dict_name, tag_id):
    a = cv2.aruco
    d = a.getPredefinedDictionary(getattr(a, dict_name))
    side = d.markerSize + 2  # data bits + one black border cell on each side
    img = a.generateImageMarker(d, tag_id, side) if hasattr(a, 'generateImageMarker') else a.drawMarker(d, tag_id, side)
    return img < 128  # True = black


def draw_tag(page, x, y, size_mm, cells):
    n = cells.shape[0]
    c = size_mm / n
    for r in range(n):  # one rectangle per horizontal run of black cells
        col = 0
        while col < n:
            if cells[r, col]:
                start = col
                while col < n and cells[r, col]:
                    col += 1
                page.rect(x + start * c, y + r * c, (col - start) * c + 0.01, c + 0.01)
            else:
                col += 1


def tag_cards(path, ids, title, how, label, size_mm=40.0, card_h=110.0, dict_name='DICT_4X4_50'):
    """Six cards per page. The tag sits at the top of a tall card: 62 mm of card below the tag keeps it
    above a minifigure (about 45 mm with hair) standing in front of the card."""
    p = Page(*LETTER)
    p.text(15, 14, f'{title}  ({dict_name}, black square = {size_mm:.0f} mm)', 12)
    p.text(15, 20, how, 8)
    cw = 62.0
    for k, tid in enumerate(ids):
        col, row = k % 3, k // 3
        x, y = 15 + col * (cw + 3), 28 + row * (card_h + 3)
        p.frame(x, y, cw, card_h)
        draw_tag(p, x + (cw - size_mm) / 2, y + 8, size_mm, marker_cells(dict_name, tid))
        p.text(x + 4, y + 8 + size_mm + 7, label.format(tid), 9)
        p.text(x + 4, y + card_h - 4, 'bottom edge (stands on the floor)', 6)
    p.scale_bar(15, 266)
    write_pdf([p], path)


def checkerboard(path, inner=(9, 6), square_mm=25.0):
    cols, rows = inner[0] + 1, inner[1] + 1
    p = Page(LETTER[1], LETTER[0])  # landscape page
    x0 = (p.w - cols * square_mm) / 2
    y0 = 18.0
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                p.rect(x0 + c * square_mm, y0 + r * square_mm, square_mm, square_mm)
    p.text(x0, 12, f'Calibration checkerboard: {inner[0]} x {inner[1]} inner corners, {square_mm:.0f} mm squares. '
                   'Glue it FLAT onto foam board.', 9)
    p.scale_bar(x0, y0 + rows * square_mm + 7)
    write_pdf([p], path)


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'targets')
    os.makedirs(out, exist_ok=True)
    tag_cards(os.path.join(out, 'minifigure_tags.pdf'), range(0, 6), 'Minifigure tag cards',
              'Cut along the dashed lines, glue onto foam board, stand each card upright with its minifigure '
              'right in front of it. The whole tag must stay visible above the head.', 'tag {0} = minifigure {0}')
    tag_cards(os.path.join(out, 'landmark_tags.pdf'), range(10, 16), 'Landmark tag cards',
              'Glue onto foam board, stand upright at a fixed place in the arena. Measure the tag center (x, y) '
              'and the direction its face looks; put them in figures.json.', 'landmark {0}')
    checkerboard(os.path.join(out, 'checkerboard_9x6_25mm.pdf'))
    print('Wrote minifigure_tags.pdf, landmark_tags.pdf and checkerboard_9x6_25mm.pdf in', out)
