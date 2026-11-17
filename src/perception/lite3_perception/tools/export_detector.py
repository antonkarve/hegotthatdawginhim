#!/usr/bin/env python3
"""
Export YOLO weights to an OpenVINO model directory (SPEC_PERCEPTION.md 7).

Runs in the export venv (tools/requirements-export.txt), never on the robot,
and without the ROS environment:

  env -u PYTHONPATH ~/venvs/lite3-export/bin/python tools/export_detector.py \
      --weights models/yolo11n.pt --imgsz 416 --name yolo11n_coco_416

Writes models/<name>_openvino/ (or <name>_int8_openvino/ with --int8) with
the .xml, .bin and metadata.yaml, then prints an entry for tools/models.yaml.
"""

import argparse
import hashlib
import os
import shutil
import sys

import yaml


def sha256(path: str) -> str:
    """Return the hex sha256 of a file."""
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    """Export and print the manifest entry."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--weights', required=True,
                        help='.pt file; a stock name such as '
                             'models/yolo11n.pt is downloaded if missing')
    parser.add_argument('--imgsz', type=int, required=True)
    parser.add_argument('--name', required=True,
                        help='output name, e.g. yolo11n_coco_416')
    parser.add_argument('--out', default=None,
                        help='output parent directory (default: next to '
                             'the weights)')
    parser.add_argument('--int8', action='store_true',
                        help='INT8 post-training quantisation (needs nncf)')
    parser.add_argument('--data', default='coco8.yaml',
                        help='calibration dataset for --int8')
    parser.add_argument('--force', action='store_true',
                        help='replace an existing output directory')
    parser.add_argument('--work-dir',
                        default=os.path.expanduser('~/.cache/lite3-export'),
                        help='Ultralytics working directory (calibration '
                             'datasets land here, outside the workspace)')
    args = parser.parse_args()
    args.weights = os.path.abspath(args.weights)
    if args.out:
        args.out = os.path.abspath(args.out)
    os.makedirs(args.work_dir, exist_ok=True)
    os.chdir(args.work_dir)

    import ultralytics
    from ultralytics import YOLO

    out_parent = args.out or os.path.dirname(args.weights)
    suffix = '_int8_openvino' if args.int8 else '_openvino'
    target = os.path.join(out_parent, args.name + suffix)
    if os.path.exists(target):
        if not args.force:
            print(f'{target} exists; use --force to replace it',
                  file=sys.stderr)
            return 1
        shutil.rmtree(target)

    model = YOLO(args.weights)
    kwargs = {'format': 'openvino', 'imgsz': args.imgsz, 'dynamic': False,
              'half': False, 'int8': args.int8}
    if args.int8:
        kwargs['data'] = args.data
    exported = model.export(**kwargs)
    shutil.move(str(exported), target)

    with open(os.path.join(target, 'metadata.yaml'), 'r') as f:
        metadata = yaml.safe_load(f)
    files = sorted(os.listdir(target))
    entry = {args.name + suffix: {
        'source_weights': os.path.basename(args.weights),
        'source_sha256': sha256(args.weights),
        'imgsz': args.imgsz,
        'int8': args.int8,
        'calibration_data': args.data if args.int8 else None,
        'ultralytics': ultralytics.__version__,
        'classes': len(metadata.get('names', {})),
        'command': ' '.join(['tools/export_detector.py'] + [
            a for a in sys.argv[1:] if a != '--force']),
        'files': {f: sha256(os.path.join(target, f)) for f in files
                  if os.path.isfile(os.path.join(target, f))},
    }}
    print(f'exported to {target}')
    print('--- tools/models.yaml entry ---')
    print(yaml.safe_dump(entry, sort_keys=False), end='')
    return 0


if __name__ == '__main__':
    sys.exit(main())
