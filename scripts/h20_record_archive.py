"""Archive H20 recordings by session date without opening a live bag database."""
import argparse
from datetime import datetime
import errno
import fcntl
import os
from pathlib import Path
import re
import select
import shutil
import sqlite3
import sys
import tempfile

import yaml


BEGIN = '<!-- h20-recording-status -->'
END = '<!-- /h20-recording-status -->'
OBSERVATIONS = ('/scan', '/scan_localization', '/b2w_nav/odom', '/amcl_pose',
                '/b2w_nav/task_status', '/b2w_nav/checked_plan', '/b2w_nav/corridor_mode',
                '/b2w_camera/front/compressed')


def configured_root():
    value = os.environ.get('H20_RECORD_ARCHIVE_ROOT')
    if value is None:
        config_dir = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config')
        config = config_dir / 'daohang' / 'h20_record_archive_root'
        if not config.exists():
            return None
        value = config.read_text().strip()
    if not value:
        return None
    root = Path(value).expanduser()
    if not root.is_absolute():
        raise ValueError('H20 recording archive root must be absolute')
    return root


def destination(source, root):
    stamp = datetime.strptime(source.name, '%Y%m%d_%H%M%S_%f')
    return root / stamp.date().isoformat() / source.name


def update_section(path, initial, report, *, allow_append=False):
    block = f'{BEGIN}\n{report.strip()}\n{END}'
    if path.exists():
        old = path.read_text()
        if allow_append and BEGIN not in old and END not in old:
            content = f'{old.rstrip()}\n\n{block}\n'
        elif BEGIN not in old or END not in old:
            raise FileExistsError(f'已有人工验证记录，保留原文件 {path}')
        else:
            before, rest = old.split(BEGIN, 1)
            _, after = rest.split(END, 1)
            content = before + block + after
    else:
        content = initial.replace('{status}', block)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, encoding='utf-8', delete=False) as temp:
        temp.write(content)
    os.replace(temp.name, path)


def write_note(entry, source, report):
    initial = (f'# H20 实机导航验证记录　{source.name}\n\n{{status}}\n\n'
               f'[本场 ROS 数据](rosbag/) · [同场 RViz 录像与原始记录](<{source}>)\n\n'
               '## 现场观察\n\n可在此记录测试目标、航点和人工观察。\n')
    update_section(entry / '验证记录.md', initial, report)


def session_notes(date_folder):
    notes = []
    for note in sorted(date_folder.glob('*/验证记录.md')):
        if not re.fullmatch(r'[0-9]{8}_[0-9]{6}_[0-9]{6}', note.parent.name):
            continue
        try:
            date = datetime.strptime(note.parent.name, '%Y%m%d_%H%M%S_%f').date()
        except ValueError:
            continue
        if date.isoformat() == date_folder.name:
            notes.append(note)
    return notes


def index_sessions(date_folder, *, create_daily=True):
    root = date_folder.parent
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        notes = session_notes(date_folder)
        if not notes:
            return
        rows = [f'- [{p.parent.name}]({p.parent.name}/验证记录.md)' for p in notes]
        update_section(date_folder / '现场场次.md', f'# {date_folder.name} 现场录制\n\n{{status}}\n',
                       '\n'.join(rows), allow_append=True)
        if create_daily:
            try:
                with (date_folder/'工作日志.md').open('x', encoding='utf-8') as output:
                    output.write(f'# {date_folder.name} 工作日志\n\n[本日现场录制与验证记录](现场场次.md)\n')
            except FileExistsError:
                pass  # Existing worklogs are operator-owned.
        dates = [p.parent for p in sorted(root.glob('????-??-??/现场场次.md'), reverse=True)
                 if session_notes(p.parent)]
        date_links = [f'- [{d.name}]({d.name}/现场场次.md)' for d in dates]
        update_section(root / '现场日期.md', '# H20 现场录制日期\n\n{status}\n',
                       '\n'.join(date_links), allow_append=True)
    finally:
        os.close(fd)


def begin_recording(source, root, *, adopt=False):
    entry = destination(source, root)
    new_entry = not entry.exists()
    entry.mkdir(parents=True, exist_ok=adopt)
    original, archived = source / 'rosbag', entry / 'rosbag'
    link, target = (archived, original) if adopt else (original, archived)
    created_link = False
    try:
        if adopt and link.is_symlink():
            if link.resolve() != target.resolve():
                raise FileExistsError(f'归档入口已指向另一份数据 {link}')
        else:
            link.symlink_to(target, target_is_directory=True)
            created_link = True
        write_note(entry, source, '**状态**　正在录制。录制结束后核对元数据、各数据库分片和 ROS 2 读取结果。')
    except (OSError, ValueError):
        if created_link and link.is_symlink() and link.readlink() == target:
            link.unlink()
        if new_entry and not any(entry.iterdir()):
            entry.rmdir()
        raise
    # Index failures do not change the already registered bag destination.
    try:
        index_sessions(entry.parent)
    except (OSError, ValueError) as error:
        print(f'本场已关联，日期索引待更新：{error}', file=sys.stderr, flush=True)
    return entry


def verify_closed(bag):
    import rosbag2_py

    info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    files = info['relative_file_paths']
    if not files or len(set(files)) != len(files):
        raise ValueError('元数据的分片列表为空或重复')
    database_total = 0
    for name in files:
        if Path(name).name != name or not name.endswith('.db3'):
            raise ValueError(f'不支持的分片名 {name}')
        part = bag / name
        if not part.is_file():
            raise FileNotFoundError(part)
        wal = Path(str(part) + '-wal')
        if wal.exists() and wal.stat().st_size:
            raise ValueError(f'分片仍有未结算的 WAL，未按封存数据核验 {name}')
        db = sqlite3.connect(part.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)
        try:
            database_total += db.execute('SELECT COUNT(*) FROM messages').fetchone()[0]
        finally:
            db.close()
    counts = {row['topic_metadata']['name']: row['message_count']
              for row in info['topics_with_message_count']}
    if database_total != info['message_count'] or sum(counts.values()) != database_total:
        raise ValueError(f'消息数不一致，数据库 {database_total}，元数据 {info["message_count"]}')
    if not database_total:
        raise ValueError('本场没有可回放的消息')
    reader = (rosbag2_py.SequentialCompressionReader() if str(info.get('compression_mode', '')).lower() in ('message', 'file')
              else rosbag2_py.SequentialReader())
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=info['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    topic, data, _ = reader.read_next()
    if not data or not counts.get(topic):
        raise ValueError('ROS 2 首条采样消息与元数据不一致')
    duration = info['duration']['nanoseconds'] / 1e9
    result = (f'**状态**　已封存。共 {len(files)} 个数据库分片，{database_total:,} 条消息，'
              f'录制时长 {duration:.2f} 秒。已逐片核对总数，并用 ROS 2 离线读取首条消息 `{topic}`。\n\n'
              '| 观测话题 | 元数据消息数 |\n|---|---:|\n')
    result += '\n'.join(f'| `{name}` | {counts.get(name, 0):,} |' for name in OBSERVATIONS)
    return files, result


def finish_recording(entry, source, *, adopt=False):
    bag = entry / 'rosbag'
    try:
        files, report = verify_closed(bag)
        if adopt and bag.is_symlink() and bag.resolve() == (source/'rosbag').resolve():
            # The legacy recorder is closed. Preserve its files independently of
            # the Videos directory without duplicating data on the same filesystem.
            sealed = entry / '封存数据'
            sealed.mkdir(exist_ok=True)
            for name in [*files, 'metadata.yaml']:
                origin, target = bag/name, sealed/name
                if target.exists() and target.samefile(origin):
                    continue
                with tempfile.TemporaryDirectory(dir=sealed) as scratch:
                    staged = Path(scratch) / name
                    try:
                        os.link(origin, staged)
                    except OSError as error:
                        if error.errno != errno.EXDEV:
                            raise
                        shutil.copy2(origin, staged)
                    os.replace(staged, target)
            with tempfile.TemporaryDirectory(dir=entry) as scratch:
                link = Path(scratch) / 'rosbag'
                link.symlink_to(sealed.name, target_is_directory=True)
                os.replace(link, bag)
        try:
            from h20_experiment_timeline import write_timeline
            write_timeline(bag, entry / '任务时间线.md')
            report += '\n\n[本场各次导航尝试及状态变化](任务时间线.md)'
        except Exception as error:
            report += f'\n\n任务时间线生成失败，原始归档仍可读取。原因：{error}'
        try:
            index_sessions(entry.parent)
        except (OSError, ValueError) as error:
            report += f'\n\n现场日期索引待更新。原因：{error}'
        write_note(entry, source, report)
        return True
    except Exception as error:
        write_note(entry, source, f'**状态**　录制已结束，数据核验未通过。\n\n{error}')
        return False


def watch_existing(source, writer_pid, root):
    # pidfd tracks this writer even if the numeric PID is reused after exit.
    pidfd = os.pidfd_open(writer_pid)
    try:
        argv = Path(f'/proc/{writer_pid}/cmdline').read_bytes().decode().strip('\0').split('\0')
        if 'record' not in argv or '-o' not in argv or not any(Path(a).name == 'ros2' for a in argv):
            raise ValueError('PID 不是指定的 ros2 bag record 进程')
        output = Path(argv[argv.index('-o')+1]).resolve()
        if output != (source/'rosbag').resolve():
            raise ValueError('录制进程与指定会话不一致')
        entry = begin_recording(source, root, adopt=True)
        print(f'已关联活动录制 {entry}', flush=True)
        select.select([pidfd], [], [])
    finally:
        os.close(pidfd)
    return finish_recording(entry, source, adopt=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--watch-writer', type=int, required=True)
    options = parser.parse_args()
    archive_root = configured_root()
    if archive_root is None:
        parser.error('请配置 H20_RECORD_ARCHIVE_ROOT 或用户目录中的录制归档根路径')
    raise SystemExit(0 if watch_existing(options.source.resolve(), options.watch_writer, archive_root) else 1)
