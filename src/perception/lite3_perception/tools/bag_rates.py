#!/usr/bin/env python3
"""
Print message count and mean rate per topic of a recorded bag.

Reads only the bag's metadata, so it is instant even for large bags. Use it
to check a recording for dropped messages against the expected rates.

Usage (ROS sourced):
  python3 tools/bag_rates.py ~/bags/<bag_name>
"""

import argparse
import sys

import rosbag2_py


def main() -> int:
    """Print the per-topic table; exit 1 if the bag cannot be read."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag', help='bag directory')
    args = parser.parse_args()

    try:
        info = rosbag2_py.Info().read_metadata(args.bag, '')
    except RuntimeError as e:
        print(f'cannot read {args.bag}: {e}', file=sys.stderr)
        return 1
    duration_s = info.duration.nanoseconds / 1e9
    print(f'{args.bag}')
    print(f'duration {duration_s:.1f} s, {info.message_count} messages, '
          f'storage {info.storage_identifier}')
    print(f'{"topic":45s} {"count":>8s} {"mean Hz":>8s}')
    for t in sorted(info.topics_with_message_count,
                    key=lambda t: t.topic_metadata.name):
        rate = t.message_count / duration_s if duration_s > 0 else 0.0
        print(f'{t.topic_metadata.name:45s} {t.message_count:8d} '
              f'{rate:8.1f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
