#!/usr/bin/env python3
"""
Make printable A4 QR sheets at exact sizes, one code per page, as a PDF.

The codes are drawn as vector rectangles, so they print sharp at any
resolution. Each page has the code (its size excludes the quiet zone), a
dashed line for cutting that keeps the 4-module quiet zone, a caption with
the text and size, and a 5 cm scale bar for checking that the printer did
not rescale. Print at 100% ("actual size"), then measure the bar.

Every code is decoded back from a rendering of its page before the PDF is
written; the tool stops if any does not decode to its text.

Dev machine or laptop only (needs matplotlib and zxing-cpp).

Usage:
  python3 tools/make_qr_sheet.py -o qr_A.pdf \
      --qr 10 "Another survivor is in the clinic" \
      --qr 15 "A survivor is waiting in the market"
"""

import argparse
import sys
from typing import List, Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
import numpy as np  # noqa: E402

from lite3_perception.core.qr_sheet import (  # noqa: E402
    EC_LEVELS, QUIET_ZONE_MODULES, module_rects, qr_modules)

A4_CM = (21.0, 29.7)
CM_PER_INCH = 2.54
SCALE_BAR_CM = 5.0
CHECK_DPI = 100


def draw_page(text: str, size_cm: float, ec_level: str, index: int,
              total: int) -> plt.Figure:
    """Return a figure of one A4 page, in cm with y downwards."""
    modules = qr_modules(text, ec_level)
    n = modules.shape[0]
    fig = plt.figure(figsize=(A4_CM[0] / CM_PER_INCH,
                              A4_CM[1] / CM_PER_INCH))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4_CM[0])
    ax.set_ylim(A4_CM[1], 0)
    ax.set_axis_off()

    x0 = (A4_CM[0] - size_cm) / 2
    y0 = 3.0
    for x, y, w, h in module_rects(modules, size_cm, (x0, y0)):
        # A thin same-colour edge closes rounding gaps between rows.
        ax.add_patch(Rectangle((x, y), w, h, facecolor='black',
                               edgecolor='black', linewidth=0.1))
    quiet = QUIET_ZONE_MODULES * size_cm / n
    ax.add_patch(Rectangle((x0 - quiet, y0 - quiet), size_cm + 2 * quiet,
                           size_cm + 2 * quiet, fill=False,
                           edgecolor='0.6', linewidth=0.5,
                           linestyle=(0, (4, 4))))

    y_text = y0 + size_cm + quiet + 1.0
    ax.text(A4_CM[0] / 2, y_text, text, ha='center', va='top',
            fontsize=12, wrap=True)
    ax.text(A4_CM[0] / 2, y_text + 1.0,
            f'QR {size_cm:g} cm (modules only, {n} x {n}, EC {ec_level}). '
            f'Cut on the dashed line. Sheet {index} of {total}.',
            ha='center', va='top', fontsize=9, color='0.3')

    bar_y = A4_CM[1] - 2.5
    bar_x = (A4_CM[0] - SCALE_BAR_CM) / 2
    ax.add_patch(Rectangle((bar_x, bar_y), SCALE_BAR_CM, 0.3,
                           facecolor='black', edgecolor='none'))
    ax.text(A4_CM[0] / 2, bar_y + 0.5,
            f'This bar must measure {SCALE_BAR_CM:g} cm. If not, reprint at '
            '100% ("actual size").',
            ha='center', va='top', fontsize=8, color='0.3')
    return fig


def check_page(fig: plt.Figure, text: str) -> None:
    """Decode the rendered page; raise if the code does not read back."""
    import zxingcpp
    fig.canvas.draw()
    rgba = np.asarray(fig.canvas.buffer_rgba())
    gray = np.ascontiguousarray(rgba[:, :, :3].mean(axis=2).astype(np.uint8))
    found = [b.text for b in zxingcpp.read_barcodes(
        gray, formats=zxingcpp.BarcodeFormat.QRCode)]
    if found != [text]:
        raise RuntimeError(f'page for {text!r} decodes as {found}')


def parse_codes(pairs: List[List[str]]) -> List[Tuple[float, str]]:
    """Turn --qr SIZE TEXT pairs into (size_cm, text)."""
    codes = []
    for size, text in pairs:
        size_cm = float(size)
        if not 1.0 <= size_cm <= 18.0:
            raise ValueError(f'size {size_cm} cm does not fit on A4 '
                             '(1-18 cm)')
        codes.append((size_cm, text))
    return codes


def main() -> int:
    """Write the PDF; return the exit code."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('-o', '--output', required=True, help='PDF path')
    parser.add_argument('--qr', nargs=2, action='append', required=True,
                        metavar=('SIZE_CM', 'TEXT'),
                        help='one code; repeat for more')
    parser.add_argument('--ec', default='M', choices=EC_LEVELS,
                        help='error correction level (default M)')
    args = parser.parse_args()
    try:
        codes = parse_codes(args.qr)
    except ValueError as e:
        parser.error(str(e))

    figs = []
    for i, (size_cm, text) in enumerate(codes, start=1):
        fig = draw_page(text, size_cm, args.ec, i, len(codes))
        fig.set_dpi(CHECK_DPI)
        try:
            check_page(fig, text)
        except RuntimeError as e:
            print(f'error: {e}', file=sys.stderr)
            return 1
        figs.append(fig)

    with PdfPages(args.output) as pdf:
        for fig in figs:
            pdf.savefig(fig)
            plt.close(fig)
    for size_cm, text in codes:
        print(f'{size_cm:g} cm: {text}')
    print(f'wrote {args.output} ({len(codes)} pages); every code decoded '
          'back. Print at 100% and check the 5 cm bar.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
