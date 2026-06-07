#!/usr/bin/env python3
import argparse
import csv
import math
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node


@dataclass
class Sample:
    x: float
    y: float
    z: float


class TargetCollector(Node):
    def __init__(self, topic: str):
        super().__init__('target_position_stats')
        self.samples: List[Sample] = []
        self.subscription = self.create_subscription(
            PointStamped,
            topic,
            self._cb,
            10,
        )

    def _cb(self, msg: PointStamped) -> None:
        self.samples.append(Sample(msg.point.x, msg.point.y, msg.point.z))


def parse_actual_point(raw: Optional[str]) -> Optional[Tuple[float, float, float]]:
    if not raw:
        return None
    try:
        x_str, y_str, z_str = [s.strip() for s in raw.split(',')]
        return float(x_str), float(y_str), float(z_str)
    except Exception as exc:
        raise ValueError('actual point must be in format x,y,z') from exc


def mean(values: List[float]) -> float:
    return sum(values) / len(values)


def std(values: List[float], m: float) -> float:
    if len(values) < 2:
        return 0.0
    return math.sqrt(sum((v - m) ** 2 for v in values) / (len(values) - 1))


def summarize(samples: List[Sample], actual: Optional[Tuple[float, float, float]]) -> dict:
    xs = [s.x for s in samples]
    ys = [s.y for s in samples]
    zs = [s.z for s in samples]

    mx = mean(xs)
    my = mean(ys)
    mz = mean(zs)

    sx = std(xs, mx)
    sy = std(ys, my)
    sz = std(zs, mz)

    result = {
        'count': len(samples),
        'mean_x': mx,
        'mean_y': my,
        'mean_z': mz,
        'std_x': sx,
        'std_y': sy,
        'std_z': sz,
        'min_x': min(xs),
        'min_y': min(ys),
        'min_z': min(zs),
        'max_x': max(xs),
        'max_y': max(ys),
        'max_z': max(zs),
    }

    if actual is not None:
        ax, ay, az = actual
        errs = [
            math.sqrt((s.x - ax) ** 2 + (s.y - ay) ** 2 + (s.z - az) ** 2)
            for s in samples
        ]
        result['mean_err'] = mean(errs)
        result['max_err'] = max(errs)
        result['min_err'] = min(errs)

    return result


def append_csv(csv_path: str, label: str, summary: dict, actual: Optional[Tuple[float, float, float]]) -> None:
    fieldnames = [
        'time', 'label', 'count',
        'mean_x', 'mean_y', 'mean_z',
        'std_x', 'std_y', 'std_z',
        'min_x', 'min_y', 'min_z',
        'max_x', 'max_y', 'max_z',
        'actual_x', 'actual_y', 'actual_z',
        'mean_err', 'min_err', 'max_err',
    ]

    row = {
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'label': label,
        **summary,
        'actual_x': '',
        'actual_y': '',
        'actual_z': '',
        'mean_err': summary.get('mean_err', ''),
        'min_err': summary.get('min_err', ''),
        'max_err': summary.get('max_err', ''),
    }

    if actual is not None:
        row['actual_x'] = actual[0]
        row['actual_y'] = actual[1]
        row['actual_z'] = actual[2]

    need_header = False
    try:
        with open(csv_path, 'r', encoding='utf-8'):
            pass
    except FileNotFoundError:
        need_header = True

    with open(csv_path, 'a', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        if need_header:
            writer.writeheader()
        writer.writerow(row)


def main() -> int:
    parser = argparse.ArgumentParser(description='Collect /target_position samples and compute statistics.')
    parser.add_argument('--topic', default='/target_position', help='PointStamped topic to subscribe')
    parser.add_argument('--samples', type=int, default=30, help='Number of samples to collect')
    parser.add_argument('--timeout', type=float, default=20.0, help='Timeout in seconds')
    parser.add_argument('--label', default='face_unknown', help='Label for this run, e.g. face_1')
    parser.add_argument('--actual', default=None, help='Actual point in mm, format x,y,z')
    parser.add_argument('--csv', default=None, help='Append result to CSV path')
    args = parser.parse_args()

    if args.samples <= 0:
        print('samples must be > 0')
        return 2

    try:
        actual = parse_actual_point(args.actual)
    except ValueError as exc:
        print(f'Invalid --actual: {exc}')
        return 2

    rclpy.init(args=None)
    node = TargetCollector(args.topic)

    start = time.time()
    try:
        while rclpy.ok() and len(node.samples) < args.samples:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() - start > args.timeout:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if len(node.samples) == 0:
        print('No samples received. Check topic publishing and target_class setting.')
        return 1

    summary = summarize(node.samples, actual)

    print('=== target_position statistics ===')
    print(f'label: {args.label}')
    print(f'count: {summary["count"]}')
    print(f'mean(mm): x={summary["mean_x"]:.3f}, y={summary["mean_y"]:.3f}, z={summary["mean_z"]:.3f}')
    print(f'std(mm):  x={summary["std_x"]:.3f}, y={summary["std_y"]:.3f}, z={summary["std_z"]:.3f}')
    print(f'min(mm):  x={summary["min_x"]:.3f}, y={summary["min_y"]:.3f}, z={summary["min_z"]:.3f}')
    print(f'max(mm):  x={summary["max_x"]:.3f}, y={summary["max_y"]:.3f}, z={summary["max_z"]:.3f}')

    if actual is not None:
        print(
            'err(mm): '
            f'mean={summary["mean_err"]:.3f}, min={summary["min_err"]:.3f}, max={summary["max_err"]:.3f}'
        )

    if args.csv:
        append_csv(args.csv, args.label, summary, actual)
        print(f'csv appended: {args.csv}')

    return 0


if __name__ == '__main__':
    sys.exit(main())
