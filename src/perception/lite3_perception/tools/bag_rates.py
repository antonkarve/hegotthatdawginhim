#!/usr/bin/env python3
"""
Print message count and mean rate per topic of a recorded bag.

The table reads only the bag's metadata, so it is instant even for large
bags. With --stamps, the named topics are also read message by message, and
their header stamps give the real rate and the longest gap. Large gaps cost
G3 more than a lower rate does. Topics need a leading std_msgs/Header.

Usage (workspace sourced):
  python3 tools/bag_rates.py ~/bags/<bag_name>
  python3 tools/bag_rates.py ~/bags/<bag_name> --stamps /cam_left/image_raw/compressed
"""

import argparse
import sys

import rosbag2_py

from lite3_perception.core.rate_stats import rate_stats, stamp_from_cdr


def main() -> int:
    """Print the per-topic table; exit 1 if the bag cannot be read."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag', help='bag directory')
    parser.add_argument('--stamps', nargs='+', default=[], metavar='TOPIC',
                        help='topics to check from their header stamps')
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
    if args.stamps:
        print_stamp_stats(args.bag, info.storage_identifier, args.stamps)
    return 0


def print_stamp_stats(bag: str, storage_id: str, topics) -> None:
    """Read the topics' header stamps and print rate and gap statistics."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage_id),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    stamps = {t: [] for t in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        sec, nsec = stamp_from_cdr(data)
        stamps[topic].append(sec + nsec * 1e-9)
    print('header stamps:')
    for topic in topics:
        stats = rate_stats(sorted(stamps[topic]))
        print(f'  {topic}: '
              + (stats.format() if stats else f'n={len(stamps[topic])}'))


if __name__ == '__main__':
    sys.exit(main())
