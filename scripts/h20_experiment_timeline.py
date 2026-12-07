"""Extract task transitions from a navigation bag offline. No ROS node is started."""
import argparse
import json
import os
import sqlite3
import tempfile
from contextlib import closing
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

import yaml

TOPIC = '/b2w_nav/task_status'
ZONE = ZoneInfo('Asia/Shanghai')


def display_time(stamp):
    seconds, nanos = divmod(stamp, 1_000_000_000)
    return datetime.fromtimestamp(seconds, ZONE).strftime('%Y-%m-%d %H:%M:%S') + f'.{nanos // 1_000_000:03d}'


def write_events(events, start_ns, outfile, scope):
    lines = []
    starts = 0
    leg = None
    for stamp, data in events:
        state = data['state']
        if state == 'planning':
            starts += 1
            leg = starts
        if state == 'idle':
            leg = None
        memo = data.get('reason', '') or '—'
        if data.get('post_stop_error_m') is not None:
            memo += f" · 停车后目标位置误差 {data['post_stop_error_m']:.3f} m"
        # A concurrent rejection cannot be assigned to the already accepted goal.
        label = '—' if leg is None or state == 'rejected' else str(leg)
        memo = str(memo).replace('|', r'\|').replace('\n', ' ')
        lines.append(f'| {display_time(stamp)} | {(stamp-start_ns)/1e9:.3f} | {label} | `{state}` | {memo} |')
        if state in ('succeeded', 'cancelled', 'failed'):
            leg = None
    text = ('# 导航任务时间线\n\n' + scope + '\n\n'
            + f'按上海时间列出 `{TOPIC}` 的 {len(lines)} 条已记录状态，包含 {starts} 次开始规划。'
            + '一次多航点任务可包含多段目标。序号从每条 `planning` 起计，未观测到开始的事件不分配序号。'
            + '状态取自机载程序，物理行走结果以现场记录为准。\n')
    if lines:
        text += ('\n| 接收时间 | 距起录（秒） | 目标段 | 状态 | 原因与观测 |\n'
                 '|---|---:|---:|---|---|\n' + '\n'.join(lines) + '\n')
    else:
        text += '\n这个数据范围内没有收到任务状态，无法从该话题还原一次行走。\n'
    outfile = Path(outfile)
    with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=outfile.parent, delete=False) as tmp:
        tmp.write(text)
        tempname = tmp.name
    os.replace(tempname, outfile)
    return len(lines)


def sqlite_events(parts, compression):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    if compression == 'zstd':
        import zstandard
        decompress = zstandard.ZstdDecompressor().decompress
    elif not compression:
        decompress = bytes
    else:
        raise ValueError(f'不支持的分片压缩格式 {compression}')
    events = []
    for part in parts:
        # The task topic is sparse. Read only its payloads from each finished
        # split instead of decompressing full-resolution camera frames.
        wal = part.with_name(part.name + '-wal')
        if wal.exists() and wal.stat().st_size:
            raise ValueError(f'分片 {part.name} 仍有未封存的 WAL')
        with closing(sqlite3.connect(part.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)) as db:
            rows = db.execute(
                'SELECT timestamp, data FROM messages WHERE topic_id IN '
                '(SELECT id FROM topics WHERE name=? AND type=?)', (TOPIC, 'std_msgs/msg/String'))
            for stamp, raw in rows:
                events.append((stamp, json.loads(deserialize_message(decompress(raw), String).data)))
    return sorted(events, key=lambda x: x[0])


def write_timeline(bag, outfile):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    bag = Path(bag).resolve()
    info = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    start = info['starting_time']['nanoseconds_since_epoch']
    expected = sum(row['message_count'] for row in info['topics_with_message_count']
                   if row['topic_metadata']['name'] == TOPIC)
    events = []
    mode = (info.get('compression_mode') or '').lower()
    codec = (info.get('compression_format') or '').lower()
    if expected and info['storage_identifier'] == 'sqlite3' and mode in ('', 'none', 'message') and codec in ('', 'zstd'):
        events = sqlite_events([bag / name for name in info['relative_file_paths']], codec if mode == 'message' else '')
    elif expected:
        reader = (rosbag2_py.SequentialCompressionReader() if mode in ('file', 'message')
                  else rosbag2_py.SequentialReader())
        reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=info['storage_identifier']),
                    rosbag2_py.ConverterOptions('', ''))
        reader.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
        while reader.has_next():
            topic, raw, stamp = reader.read_next()
            if topic == TOPIC:
                events.append((stamp, json.loads(deserialize_message(raw, String).data)))
        events.sort(key=lambda x: x[0])
    if len(events) != expected:
        raise ValueError(f'任务状态实读 {len(events)} 条，元数据登记 {expected} 条')
    return write_events(events, start, outfile, '已从封存 bag 离线读取，任务状态条数已与元数据核对。')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    print(write_timeline(args.bag, args.output))
