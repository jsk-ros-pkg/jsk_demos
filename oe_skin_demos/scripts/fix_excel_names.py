#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Correct Excel filenames in a text log using the corresponding ROS 1 bag."""

from __future__ import annotations

import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile


POSE_TOPIC = '/pressure_rod_pose/output'
EXCEL_TOPIC = '/sensor/excel_name'
TOPIC_TYPES = {
    POSE_TOPIC: 'geometry_msgs/PoseStamped',
    EXCEL_TOPIC: 'std_msgs/String',
}
NS_PER_SECOND = 1_000_000_000
NS_PER_MS = 1_000_000

LOG_PREFIX = rb'^[ \t]*\[[A-Z]+\][ \t]+\[[^\]\r\n]+\]:[ \t]*'
LOG_LINE = re.compile(LOG_PREFIX)
EXCEL_LINE = re.compile(
    LOG_PREFIX + rb'Excel name of used data:[ \t]*(?P<name>[^\r\n]*?)[ \t]*(?:\r\n|\n|\r)?$'
)
POSE_LINE = re.compile(LOG_PREFIX + rb'rod-pose-msg-:[ \t]*(?:\r\n|\n|\r)?$')
POSE_STAMP = re.compile(
    rb'^[ \t]*:stamp[ \t]+--[ \t]+ros::time[ \t]*\r?\n'
    rb'[ \t]*:sec-nsec[ \t]*\r?\n'
    rb'[ \t]*#i\(([0-9]+)[ \t]+([0-9]+)\)[ \t]*\r?$',
    re.MULTILINE,
)


def read_bag(path: Path) -> tuple[list[tuple[int, int]], list[tuple[int, bytes]]]:
    try:
        import rosbag
    except ImportError as error:
        raise ValueError(
            f'Could not import ROS 1 rosbag. Source your ROS 1 setup.bash and use its Python 3 interpreter: {error}'
        ) from error

    poses = []
    excel_names = []
    topics = list(TOPIC_TYPES)
    try:
        with rosbag.Bag(str(path), 'r') as bag:
            topic_info = bag.get_type_and_topic_info(topic_filters=topics).topics
            missing = TOPIC_TYPES.keys() - topic_info.keys()
            if missing:
                raise ValueError(f'Bag is missing required topics: {", ".join(sorted(missing))}')
            for topic, expected_type in TOPIC_TYPES.items():
                actual_type = topic_info[topic].msg_type
                if actual_type != expected_type:
                    raise ValueError(f'Unexpected message type for {topic}: {actual_type}')

            for topic, message, observed_at in bag.read_messages(topics=topics):
                if message._type != TOPIC_TYPES[topic]:
                    raise ValueError(f'Unexpected message type for {topic}: {message._type}')
                observed_ns = observed_at.to_nsec()
                if topic == POSE_TOPIC:
                    poses.append((observed_ns, message.header.stamp.to_nsec()))
                else:
                    excel_names.append((observed_ns, message.data.encode('utf-8')))
    except rosbag.ROSBagException as error:
        raise ValueError(f'Could not read the ROS 1 bag: {error}') from error
    return sorted(poses), sorted(excel_names)


def pose_stamp_from_log(lines: list[bytes], pose_line: int, block_end: int) -> int:
    if pose_line >= len(lines) or not POSE_LINE.fullmatch(lines[pose_line]):
        raise ValueError('Expected a rod-pose-msg- entry immediately after the Excel filename entry')
    stamps = POSE_STAMP.findall(b''.join(lines[pose_line + 1:block_end]))
    if len(stamps) != 1:
        raise ValueError('Expected exactly one header.stamp in the rod-pose-msg- block')
    sec, nanosec = map(int, stamps[0])
    if not 0 <= nanosec < NS_PER_SECOND:
        raise ValueError('The nanoseconds field of header.stamp is out of range')
    return sec * NS_PER_SECOND + nanosec


def nearest_index(times: list[int], target: int, max_gap: int) -> int | None:
    """Find the nearest timestamp within the tolerance and reject ties."""
    lower = bisect_left(times, target - max_gap)
    upper = bisect_right(times, target + max_gap)
    if lower == upper:
        return None
    candidates = range(lower, upper)
    best = min(candidates, key=lambda index: abs(times[index] - target))
    distance = abs(times[best] - target)
    if sum(abs(times[index] - target) == distance for index in candidates) > 1:
        raise ValueError('Multiple candidates are equally close in recorded time')
    return best


def corrected_text(text_path: Path, bag_path: Path, max_gap: int) -> tuple[bytes, list[tuple[int, bytes, bytes]]]:
    original = text_path.read_bytes()
    lines = original.splitlines(keepends=True)
    log_lines = [index for index, line in enumerate(lines) if LOG_LINE.match(line)]
    excel_entries = []
    for log_index, line_index in enumerate(log_lines):
        match = EXCEL_LINE.fullmatch(lines[line_index])
        if match:
            excel_entries.append((log_index, line_index, match))
    if not excel_entries:
        return original, []

    poses, excel_names = read_bag(bag_path)
    pose_times = [time for time, _ in poses]
    excel_times = [time for time, _ in excel_names]
    indices_by_stamp = defaultdict(list)
    for index, (_, stamp) in enumerate(poses):
        indices_by_stamp[stamp].append(index)

    changes = []
    end = len(lines)
    log_lines += [end, end]
    for log_index, line_index, match in excel_entries:
        try:
            stamp = pose_stamp_from_log(lines, log_lines[log_index + 1], log_lines[log_index + 2])
            pose_indices = indices_by_stamp.get(stamp, [])
            if len(pose_indices) != 1:
                raise ValueError(f'Expected one pose with this header.stamp, found {len(pose_indices)}')
            pose_index = pose_indices[0]
            excel_index = nearest_index(excel_times, pose_times[pose_index], max_gap)
            if excel_index is None:
                raise ValueError(f'No Excel filename within {max_gap // NS_PER_MS} ms of the pose record time')
            if nearest_index(pose_times, excel_times[excel_index], max_gap) != pose_index:
                raise ValueError('The nearest Excel filename is closer in time to a different pose')

            _, correct = excel_names[excel_index]
            if not correct.strip() or b'\r' in correct or b'\n' in correct:
                raise ValueError('The Excel filename in the bag is empty or contains a line break')

            current = match.group('name')
            if current != correct:
                start, stop = match.span('name')
                lines[line_index] = lines[line_index][:start] + correct + lines[line_index][stop:]
                changes.append((line_index + 1, current, correct))
        except ValueError as error:
            raise ValueError(f'Line {line_index + 1}: {error}') from error
    return b''.join(lines), changes


def process_file(text_path: Path, bag_path: Path, output_path: Path, max_gap: int) -> None:
    if output_path.resolve() in (text_path.resolve(), bag_path.resolve()):
        raise ValueError('Specify an output path different from the input paths')
    content, changes = corrected_text(text_path, bag_path, max_gap)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    # Replace the destination only after the temporary file has been fully written.
    temporary_path = None
    try:
        with NamedTemporaryFile(dir=output_path.parent, delete=False) as temporary:
            temporary_path = Path(temporary.name)
            temporary.write(content)
        temporary_path.replace(output_path)
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)

    for line_number, old, new in changes:
        old_name = old.decode('utf-8', errors='backslashreplace')
        print(f'{text_path}:{line_number}: {old_name!r} -> {new.decode("utf-8")!r}')
    print(f'{text_path} -> {output_path} (lines changed: {len(changes)})')


def process_directory(text_dir: Path, bag_dir: Path, output_dir: Path, max_gap: int) -> int:
    if output_dir.resolve() == text_dir.resolve():
        raise ValueError('Specify an output directory different from the text input directory')
    if output_dir.exists() and not output_dir.is_dir():
        raise ValueError('Batch mode requires an output directory')

    bags = defaultdict(list)
    for path in sorted(bag_dir.iterdir()):
        if path.is_file() and path.suffix.lower() == '.bag':
            bags[path.stem].append(path)
    texts = sorted(path for path in text_dir.iterdir() if path.is_file() and path.suffix.lower() == '.txt')
    if not texts:
        raise ValueError(f'No .txt files found in {text_dir}')

    failures = 0
    for text_path in texts:
        candidates = bags.get(text_path.stem, [])
        try:
            if len(candidates) != 1:
                raise ValueError(f'Expected one .bag with the same base name, found {len(candidates)}')
            process_file(text_path, candidates[0], output_dir / text_path.name, max_gap)
        except (OSError, ValueError) as error:
            print(f'{text_path}: {error}', file=sys.stderr)
            failures += 1
    return int(failures > 0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('text', type=Path, help='Input .txt file or directory containing .txt files')
    parser.add_argument('bag', type=Path, help='Input ROS 1 .bag file or directory containing .bag files')
    parser.add_argument('output', type=Path, help='Output file or output directory for batch mode')
    parser.add_argument(
        '--max-gap-ms', type=int, default=50, metavar='MS',
        help='Maximum difference between pose and Excel filename record times in milliseconds (default: 50, either order)',
    )
    args = parser.parse_args()
    if args.max_gap_ms < 0:
        parser.error('--max-gap-ms must be a non-negative integer')
    max_gap = args.max_gap_ms * NS_PER_MS

    try:
        if args.text.is_dir() and args.bag.is_dir():
            return process_directory(args.text, args.bag, args.output, max_gap)
        if args.text.is_file() and args.bag.is_file():
            process_file(args.text, args.bag, args.output, max_gap)
            return 0
        parser.error('Text and bag inputs must both be existing files or both be existing directories')
    except (OSError, ValueError) as error:
        print(f'{args.text}: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
