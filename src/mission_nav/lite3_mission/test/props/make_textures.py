#!/usr/bin/env python3
"""
Make the prop textures for the Gazebo simulation (output committed here).

Run once from this folder: python3 make_textures.py
- survivor_a/b.png: the printed survivors from perception's front-camera
  fixtures (lab photos, 2026-11), cropped and squared up;
- qr_a/b.png: QR codes (needs the `qrcode` package; checked with zxing-cpp
  if installed, as perception decodes);
- hazard_<label>.png: placeholder hazard signs, one per booklet label
  (drawn here; the real symbols are UNVERIFIED);
- object_<label>.png: placeholder box faces for the toy objects.
"""

import math
import os

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURES = os.path.join(HERE, '..', '..', '..', '..', 'perception',
                        'lite3_perception', 'test', 'fixtures')
QR_MESSAGES = {'qr_a': 'SURVIVOR A: trapped under shelf, conscious',
               'qr_b': 'SURVIVOR B: leg injury, needs stretcher'}
HAZARDS = ('high_voltage', 'radioactive', 'chemical', 'biological',
           'flammable')
OBJECTS = {'medical_kit': ((240, 240, 240), (200, 20, 20)),
           'food': ((230, 140, 40), (90, 40, 10)),
           'water': ((60, 120, 210), (240, 240, 255)),
           'hand_tools': ((200, 40, 40), (30, 30, 30)),
           'utensils': ((180, 180, 190), (40, 40, 60))}


def _font(size):
    try:
        return ImageFont.truetype('DejaVuSans-Bold.ttf', size)
    except OSError:
        return ImageFont.load_default()


def survivors():
    """Crop the two printed survivors from the fixtures."""
    a = Image.open(os.path.join(FIXTURES, 'front_snap_0016.jpg'))
    # Print corners TL, BL, BR, TR in the image (measured by eye).
    quad = (281, 174, 258, 441, 371, 438, 404, 184)
    a.transform((240, 520), Image.QUAD, quad, Image.BICUBIC).save(
        os.path.join(HERE, 'survivor_a.png'))
    b = Image.open(os.path.join(FIXTURES, 'front_snap_0013.jpg'))
    b.crop((254, 0, 402, 290)).resize((240, 470), Image.BICUBIC).save(
        os.path.join(HERE, 'survivor_b.png'))


def qr_codes():
    """Write the QR codes and check they decode."""
    import qrcode
    for name, text in QR_MESSAGES.items():
        q = qrcode.QRCode(error_correction=qrcode.constants.ERROR_CORRECT_M,
                          box_size=10, border=4)
        q.add_data(text)
        q.make(fit=True)
        img = q.make_image(fill_color='black', back_color='white')
        img = img.convert('RGB')
        img.save(os.path.join(HERE, name + '.png'))
        try:
            import zxingcpp
        except ImportError:
            continue
        import numpy as np
        got = [r.text for r in zxingcpp.read_barcodes(np.asarray(img))]
        assert got == [text], (name, got)
        print(name, 'decodes:', got[0])


def _triangle(d, size, fill, edge):
    m = size * 0.06
    pts = [(size / 2, m), (size - m, size - m * 1.6), (m, size - m * 1.6)]
    d.polygon(pts, fill=fill, outline=edge)
    d.line(pts + [pts[0]], fill=edge, width=int(size * 0.05))


def hazard(label):
    """Draw a placeholder hazard sign: warning triangle, glyph, caption."""
    size = 400
    img = Image.new('RGB', (size, size + 90), 'white')
    d = ImageDraw.Draw(img)
    _triangle(d, size, (250, 205, 0), 'black')
    cx, cy, r = size / 2, size * 0.62, size * 0.16
    if label == 'high_voltage':
        d.polygon([(cx + 10, cy - 1.6 * r), (cx - 40, cy + 5),
                   (cx - 2, cy + 5), (cx - 20, cy + 1.5 * r),
                   (cx + 40, cy - 15), (cx + 2, cy - 15)], fill='black')
    elif label == 'radioactive':
        d.ellipse([cx - 14, cy - 14, cx + 14, cy + 14], fill='black')
        for k in range(3):
            a = math.degrees(k * 2 * math.pi / 3) - 90
            d.pieslice([cx - r * 1.4, cy - r * 1.4, cx + r * 1.4,
                        cy + r * 1.4], a - 30, a + 30, fill='black')
        d.ellipse([cx - 24, cy - 24, cx + 24, cy + 24], fill=(250, 205, 0))
        d.ellipse([cx - 14, cy - 14, cx + 14, cy + 14], fill='black')
    elif label == 'biological':
        for k in range(3):
            a = k * 2 * math.pi / 3 - math.pi / 2
            x, y = cx + 0.7 * r * math.cos(a), cy + 0.7 * r * math.sin(a)
            d.ellipse([x - r * 0.8, y - r * 0.8, x + r * 0.8, y + r * 0.8],
                      outline='black', width=12)
        d.ellipse([cx - 16, cy - 16, cx + 16, cy + 16], fill='black')
    elif label == 'chemical':
        d.polygon([(cx - 25, cy - 1.5 * r), (cx + 25, cy - 1.5 * r),
                   (cx + 25, cy - 0.3 * r), (cx + 1.4 * r, cy + 1.3 * r),
                   (cx - 1.4 * r, cy + 1.3 * r), (cx - 25, cy - 0.3 * r)],
                  fill='black')
        d.rectangle([cx - 1.1 * r, cy + 0.6 * r, cx + 1.1 * r,
                     cy + 1.1 * r], fill=(60, 160, 60))
    elif label == 'flammable':
        d.polygon([(cx, cy - 1.7 * r), (cx + 1.1 * r, cy + 0.2 * r),
                   (cx + 0.7 * r, cy + 1.2 * r), (cx - 0.7 * r, cy + 1.2 * r),
                   (cx - 1.1 * r, cy + 0.2 * r)], fill='black')
        d.rectangle([cx - 1.4 * r, cy + 1.3 * r, cx + 1.4 * r,
                     cy + 1.5 * r], fill='black')
    text = label.replace('_', ' ').upper()
    f = _font(44)
    w = d.textlength(text, font=f)
    d.text(((size - w) / 2, size + 15), text, fill='black', font=f)
    img.save(os.path.join(HERE, f'hazard_{label}.png'))


def object_face(label, colours):
    """Draw a placeholder box face for a toy object."""
    bg, fg = colours
    img = Image.new('RGB', (256, 256), bg)
    d = ImageDraw.Draw(img)
    if label == 'medical_kit':
        d.rectangle([103, 48, 153, 208], fill=fg)
        d.rectangle([48, 103, 208, 153], fill=fg)
    else:
        text = label.replace('_', ' ').upper()
        f = _font(34)
        w = d.textlength(text, font=f)
        d.text(((256 - w) / 2, 108), text, fill=fg, font=f)
    img.save(os.path.join(HERE, f'object_{label}.png'))


def main():
    """Write every texture."""
    survivors()
    qr_codes()
    for label in HAZARDS:
        hazard(label)
    for label, colours in OBJECTS.items():
        object_face(label, colours)
    print('written to', HERE)


if __name__ == '__main__':
    main()
