"""A tiny OpenVINO model that returns fixed ball boxes, for tests."""

import os

import numpy as np

IMGSZ = 416


def make_model(directory, boxes, names=('ball',)):
    """
    Save a model in directory returning boxes in 640 x 480 image pixels.

    boxes: rows (cx, cy, w, h, score) for class 0, whatever the input. Image
    pixels map to model pixels by the letterbox for 640 x 480 at 416: scale
    0.65, y pad 52. Return the directory.
    """
    import openvino as ov
    import openvino.opset15 as ops
    nc = len(names)
    out = np.zeros((1, 4 + nc, max(1, len(boxes))), np.float32)
    s, py = IMGSZ / 640.0, (IMGSZ - round(480 * IMGSZ / 640.0)) // 2
    for i, (cx, cy, w, h, score) in enumerate(boxes):
        out[0, :4, i] = (cx * s, cy * s + py, w * s, h * s)
        out[0, 4, i] = score
    p = ops.parameter([1, 3, IMGSZ, IMGSZ], np.float32, name='images')
    zero = ops.multiply(ops.reduce_mean(p, np.array([0, 1, 2, 3]),
                                        keep_dims=True), np.float32(0))
    y = ops.add(ops.reshape(zero, np.array([1, 1, 1]), special_zero=False),
                ops.constant(out))
    os.makedirs(directory, exist_ok=True)
    ov.save_model(ov.Model([y], [p], 'fixed'),
                  os.path.join(directory, 'ball.xml'))
    meta = 'imgsz:\n- %d\n- %d\nnames:\n' % (IMGSZ, IMGSZ)
    meta += ''.join(f'  {i}: {n}\n' for i, n in enumerate(names))
    with open(os.path.join(directory, 'metadata.yaml'), 'w',
              encoding='utf-8') as f:
        f.write(meta)
    return directory
