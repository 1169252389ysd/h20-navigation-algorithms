import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import h20_record_archive as archive
import h20_record_navigation as recorder

try:
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String
except ImportError:
    rosbag2_py = None


@unittest.skipUnless(rosbag2_py is not None, 'requires sourced ROS 2 Humble')
class ArchiveTest(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.base = Path(scratch.name)
        self.source = self.base / 'videos' / '20261207_091511_123456'
        self.source.mkdir(parents=True)
        self.root = self.base / 'worklog'

    def write_bag(self, path, compressed=False):
        raw = self.base/'input' if compressed else path
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=str(raw), storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        writer.create_topic(rosbag2_py.TopicMetadata(name='/scan', type='std_msgs/msg/String',
                                                   serialization_format='cdr'))
        for i in range(3):
            writer.write('/scan', serialize_message(String(data=f'record {i}')), 1000000000+i)
        writer.create_topic(rosbag2_py.TopicMetadata(name='/b2w_nav/task_status', type='std_msgs/msg/String',
                                                     serialization_format='cdr'))
        for i,state in enumerate(('planning', 'succeeded')):
            writer.write('/b2w_nav/task_status', serialize_message(String(data='{"state":"'+state+'"}')),
                         1000000010+i)
        del writer
        if compressed:
            manifest = self.base/'convert.yaml'
            manifest.write_text(yaml.safe_dump({'output_bags': [dict(uri=str(path), storage_id='sqlite3',
                  all=True, compression_mode='message', compression_format='zstd')]}))
            rosbag2_py.bag_rewrite([rosbag2_py.StorageOptions(uri=str(raw), storage_id='sqlite3')],
                                   str(manifest))

    def test_future_native_output_and_protected_notes(self):
        with patch.dict(os.environ, {'H20_RECORD_ARCHIVE_ROOT': str(self.root)}):
            entry = archive.begin_recording(self.source, archive.configured_root())
        data = entry / 'rosbag'
        self.assertEqual((self.source/'rosbag').resolve(), data)
        note = entry / '验证记录.md'
        self.assertIn('正在录制', note.read_text())
        with note.open('a') as out:
            out.write('操作员备注：航点 A。\n')
        self.write_bag(data, compressed=True)
        self.assertTrue(archive.finish_recording(entry, self.source))
        self.assertTrue(data.is_dir() and not data.is_symlink())
        self.assertIn('已封存', note.read_text())
        self.assertIn('5 条消息', note.read_text())
        self.assertIn('航点 A', note.read_text())
        self.assertIn('[本场各次导航尝试及状态变化](任务时间线.md)', note.read_text())
        self.assertIn('`succeeded`', (entry/'任务时间线.md').read_text())
        self.assertIn(self.source.name, (entry.parent/'现场场次.md').read_text())
        self.assertEqual((self.source/'rosbag/metadata.yaml').read_bytes(), (data/'metadata.yaml').read_bytes())

    def test_adopted_writer_archives_only_after_close(self):
        data = self.source/'rosbag'
        self.write_bag(data)
        entry = archive.begin_recording(self.source, self.root, adopt=True)
        link = entry/'rosbag'
        self.assertEqual(link.resolve(), data)
        self.assertTrue(archive.finish_recording(entry, self.source, adopt=True))
        self.assertEqual(link.resolve(), entry/'封存数据')
        for p in data.iterdir():
            if p.suffix == '.db3' or p.name == 'metadata.yaml':
                self.assertTrue((link/p.name).samefile(p))
        self.assertTrue(archive.finish_recording(entry, self.source, adopt=True))
        (data/'metadata.yaml').unlink()
        self.assertTrue((link/'metadata.yaml').is_file())

    def test_incomplete_metadata_is_visible(self):
        entry = archive.begin_recording(self.source, self.root)
        self.assertFalse(archive.finish_recording(entry, self.source))
        self.assertIn('未通过', (entry/'验证记录.md').read_text())

    def test_site_indexes_only_real_sessions_and_preserves_daily_notes(self):
        entry = archive.begin_recording(self.source, self.root)
        manual = entry.parent/'工作日志.md'
        self.assertIn('现场场次.md', manual.read_text())
        manual.write_text('已编写的工作日志\n')
        for unrelated in ('本机仿真', '20261206_091511_123456', '20261207_255511_123456'):
            other = entry.parent/unrelated
            other.mkdir()
            (other/'验证记录.md').touch()
        archive.index_sessions(entry.parent)
        listing = (entry.parent/'现场场次.md').read_text()
        self.assertIn(self.source.name, listing)
        self.assertNotIn('本机仿真', listing)
        self.assertNotIn('20261206', listing)
        self.assertNotIn('255511', listing)
        next_source = self.source.parent/'20261208_091511_123456'
        next_source.mkdir()
        archive.begin_recording(next_source, self.root)
        dates = (self.root/'现场日期.md').read_text()
        self.assertLess(dates.index('2026-12-08/现场场次.md'), dates.index('2026-12-07/现场场次.md'))
        self.assertEqual(manual.read_text(), '已编写的工作日志\n')

    def test_setup_failure_returns_record_command_to_original_folder(self):
        source = self.source.parent/'20261208_081511_123456'
        with patch.dict(os.environ, {'H20_RECORD_ARCHIVE_ROOT': str(self.root)}), \
             patch.object(archive, 'write_note', side_effect=PermissionError('test write failure')), \
             patch.object(recorder.subprocess, 'Popen') as start, patch.object(recorder.signal, 'signal'):
            recorder.record(99999999, source)
        self.assertFalse((source/'rosbag').is_symlink())
        target = start.call_args_list[0].args[0]
        self.assertEqual(target[target.index('-o')+1], str(source/'rosbag'))
        self.assertFalse(archive.destination(source, self.root).exists())
        self.assertIn('test write failure', (source/'recording.log').read_text())

    def test_index_failure_does_not_split_data_destination(self):
        with patch.object(archive, 'index_sessions', side_effect=PermissionError('test index failure')):
            entry = archive.begin_recording(self.source, self.root)
        self.assertEqual((self.source/'rosbag').resolve(), entry/'rosbag')
        self.assertIn('正在录制', (entry/'验证记录.md').read_text())

    def test_watcher_waits_for_writer_before_archiving(self):
        writer_script = self.base/'ros2'
        writer_script.write_text(
            'import sys,time\n'
            'from pathlib import Path\n'
            'from rosbag2_py import SequentialWriter,StorageOptions,ConverterOptions,TopicMetadata\n'
            'from std_msgs.msg import String\n'
            'from rclpy.serialization import serialize_message\n'
            'p=Path(sys.argv[-1]); w=SequentialWriter()\n'
            "w.open(StorageOptions(uri=str(p),storage_id='sqlite3'),ConverterOptions('',''))\n"
            "w.create_topic(TopicMetadata(name='/scan',type='std_msgs/msg/String',serialization_format='cdr'))\n"
            "w.write('/scan',serialize_message(String(data='fixture')),1000000000)\n"
            "while not (p.parent/'done').exists(): time.sleep(.02)\n"
            'del w\n')
        entry = archive.destination(self.source, self.root)
        writer = subprocess.Popen([sys.executable, str(writer_script), 'bag', 'record', '-o',
                                   str(self.source/'rosbag')], stdout=subprocess.DEVNULL)
        watcher = subprocess.Popen([sys.executable, archive.__file__, str(self.source),
                                    '--watch-writer', str(writer.pid)], stdout=subprocess.DEVNULL,
                                   env={**os.environ, 'H20_RECORD_ARCHIVE_ROOT': str(self.root)})
        try:
            deadline = time.monotonic()+30
            while not (entry/'验证记录.md').exists() and time.monotonic()<deadline:
                self.assertIsNone(watcher.poll(), 'archive watcher exited before linking the active session')
                time.sleep(.02)
            self.assertIn('正在录制', (entry/'验证记录.md').read_text())
            self.assertFalse((entry/'封存数据').exists())
            (self.source/'done').touch()
            self.assertEqual(writer.wait(timeout=30), 0)
            self.assertEqual(watcher.wait(timeout=30), 0)
            self.assertTrue((entry/'封存数据'/'metadata.yaml').is_file())
            self.assertIn('已封存', (entry/'验证记录.md').read_text())
            self.assertIn('0 条', (entry/'任务时间线.md').read_text())
        finally:
            for child in (writer, watcher):
                if child.poll() is None:
                    child.kill()
                child.wait()


if __name__ == '__main__':
    unittest.main()
