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
- object_<label>.png: placeholder box faces for the toy objects;
- scene_market.png, scene_kitchen.png: drawn fronts of a market stall and
  a toy kitchen (the real props are toys of that kind, owner's photos
  2026-11-25; these drawings are placeholders).

python3 make_textures.py qr | scenes: only those.
"""

import math
import os
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURES = os.path.join(HERE, '..', '..', '..', '..', 'perception',
                        'lite3_perception', 'test', 'fixtures')
QR_MESSAGES = {'qr_a': 'SURVIVOR A: trapped under shelf, conscious',
               'qr_b': 'SURVIVOR B: leg injury, needs stretcher',
               # Names a scene, as perception's QR survivor task expects
               # (its core/qr_text.py; wording from its docstring).
               'qr_market': 'My friend is in the market.'}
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


def scene_market():
    """Draw the front of a market stall: awning, shelves of produce."""
    w, h = 512, 512
    img = Image.new('RGB', (w, h), (120, 200, 190))
    d = ImageDraw.Draw(img)
    for k in range(8):                              # striped awning
        d.rectangle([k * 64, 0, k * 64 + 64, 110],
                    fill=(235, 250, 245) if k % 2 else (110, 200, 185))
    for k in range(8):
        d.pieslice([k * 64, 80, k * 64 + 64, 140], 0, 180,
                   fill=(235, 250, 245) if k % 2 else (110, 200, 185))
    fruit = [(220, 40, 40), (250, 160, 30), (120, 190, 60), (250, 220, 60)]
    for row, y in enumerate((190, 310, 430)):
        d.rectangle([20, y + 40, w - 20, y + 58], fill=(200, 160, 110))
        for col in range(4):                        # crates of produce
            x = 34 + col * 118
            d.rectangle([x, y - 12, x + 96, y + 40], fill=(170, 120, 70))
            for n in range(6):
                fx, fy = x + 10 + (n % 3) * 28, y - 22 + (n // 3) * 22
                d.ellipse([fx, fy, fx + 26, fy + 26],
                          fill=fruit[(row + col + n) % 4],
                          outline=(90, 60, 30))
    img.save(os.path.join(HERE, 'scene_market.png'))


def scene_kitchen():
    """Draw the front of a toy kitchen: hob, oven, sink and tap."""
    w, h = 512, 512
    img = Image.new('RGB', (w, h), (245, 245, 240))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w, 60], fill=(190, 190, 195))            # hood
    d.rectangle([0, 150, w, 180], fill=(110, 110, 115))         # worktop
    for cx in (80, 190):                                        # hob rings
        d.ellipse([cx - 44, 96, cx + 44, 150], fill=(40, 40, 40))
        d.ellipse([cx - 26, 106, cx + 26, 140], outline=(220, 60, 40),
                  width=6)
    d.rectangle([300, 110, 480, 150], fill=(160, 190, 210))     # sink
    d.rectangle([382, 60, 398, 112], fill=(150, 150, 155))      # tap
    d.rectangle([340, 60, 398, 74], fill=(150, 150, 155))
    d.rectangle([24, 210, 250, 480], fill=(225, 225, 225),      # oven
                outline=(90, 90, 90), width=6)
    d.rectangle([50, 270, 224, 450], fill=(50, 55, 60))
    d.rectangle([50, 232, 224, 246], fill=(120, 120, 125))      # handle
    for k in range(4):                                          # knobs
        d.ellipse([280 + k * 52, 196, 312 + k * 52, 228], fill=(60, 60, 60))
    d.rectangle([276, 250, 488, 480], fill=(235, 235, 230),     # cupboard
                outline=(90, 90, 90), width=6)
    d.line([382, 250, 382, 480], fill=(90, 90, 90), width=6)
    img.save(os.path.join(HERE, 'scene_kitchen.png'))


def scenes():
    """Write the scene prop faces."""
    scene_market()
    scene_kitchen()


def main():
    """Write every texture, or only the group named on the command line."""
    only = sys.argv[1] if len(sys.argv) > 1 else ''
    if only == 'qr':
        qr_codes()
    elif only == 'scenes':
        scenes()
    else:
        survivors()
        qr_codes()
        for label in HAZARDS:
            hazard(label)
        for label, colours in OBJECTS.items():
            object_face(label, colours)
        scenes()
    print('written to', HERE)


if __name__ == '__main__':
    main()
