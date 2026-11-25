#!/usr/bin/env python3
"""
Tune the balloon colour thresholds by eye on images or a bag.

  python3 tools/balloon_tune.py <image | folder | bag> [--topic T]

Sliders set the hue range(s), minimum saturation and value. Keys: space
or n next frame, p pause/play, s print the YAML for config/launch_seq.yaml,
q quit. Click a pixel to print its HSV.
"""

import argparse

import cv2

from _common import balloon_params, DEFAULT_TOPIC, frames, load_params
from lite3_launch_seq.core import balloon


def main() -> None:
    """Run the tuning window."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('source')
    ap.add_argument('--topic', default=DEFAULT_TOPIC)
    args = ap.parse_args()
    cfg = load_params()
    b = cfg['balloon']
    hue = list(b['hue_ranges']) + [0, 0] * (2 - len(b['hue_ranges']) // 2)

    win = 'balloon_tune'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    sliders = {'h1_lo': hue[0], 'h1_hi': hue[1], 'h2_lo': hue[2],
               'h2_hi': hue[3], 's_min': b['min_saturation'],
               'v_min': b['min_value']}
    for name, val in sliders.items():
        top = 179 if name.startswith('h') else 255
        cv2.createTrackbar(name, win, int(val), top, lambda _: None)
    state = {'hsv': None}

    def on_click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and state['hsv'] is not None:
            h, w = state['hsv'].shape[:2]
            print('HSV at', (x % w, y), state['hsv'][y, x % w].tolist())
    cv2.setMouseCallback(win, on_click)

    playing = False
    for t, bgr in frames(args.source, args.topic):
        state['hsv'] = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        while True:
            v = {n: cv2.getTrackbarPos(n, win) for n in sliders}
            ranges = [v['h1_lo'], v['h1_hi']]
            if v['h2_hi'] > v['h2_lo']:
                ranges += [v['h2_lo'], v['h2_hi']]
            try:
                p = balloon_params(cfg, hue_ranges=ranges,
                                   min_saturation=v['s_min'],
                                   min_value=v['v_min'])
            except ValueError as e:
                print(e)
                p = balloon_params(cfg)
            det = balloon.detect(bgr, p)
            mask = cv2.cvtColor(balloon.colour_mask(bgr, p),
                                cv2.COLOR_GRAY2BGR)
            text = 't=%.2f %s' % (t, 'none' if det is None else
                                  'err=%+.0f conf=%.2f'
                                  % (det.cx - bgr.shape[1] / 2,
                                     det.confidence))
            cv2.imshow(win, cv2.hconcat([balloon.draw_overlay(bgr, det, text),
                                         mask]))
            key = cv2.waitKey(30 if playing else 50) & 0xFF
            if key == ord('q'):
                return
            if key == ord('p'):
                playing = not playing
            if key == ord('s'):
                print('      hue_ranges: %s\n      min_saturation: %d\n'
                      '      min_value: %d' % (ranges, v['s_min'], v['v_min']))
            if key in (ord(' '), ord('n')) or playing:
                break
    cv2.waitKey(0)


if __name__ == '__main__':
    main()
