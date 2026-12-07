"""Run the workspace matcher on H20. A single SSH channel owns one seed attempt."""
import json
import os
import select
import shlex
import sys
import tempfile
import time
from pathlib import Path

PREFIX = 'H20_MATCH '


def emit(kind, **fields):
    print(PREFIX + json.dumps(dict(kind=kind, **fields), ensure_ascii=False), flush=True)


class SeedPermit:
    def __init__(self, node):
        self.node = node
        self.requested = self.granted = self.used = False
        self.expires = None

    def check(self):
        # The client closes stdin or explicitly cancels on interruption.
        if select.select([sys.stdin], [], [], 0)[0]:
            data = os.read(sys.stdin.fileno(), 64)
            if data != b'A' or not self.requested or self.granted:
                raise RuntimeError('重定位连接已断开或操作已取消')
            self.granted = True
            self.expires = time.monotonic() + 3.

    def authorize(self, origin):
        from h20_scan_match import stable_pose
        if self.requested:
            raise RuntimeError('本次定位初值已经申请过')
        self.requested = True
        emit('authorize_seed')
        deadline = time.monotonic() + 8.
        while not self.granted:
            self.node.spin(.04)
            if self.node.manual_seed_seen:
                return
            if not stable_pose(origin, self.node.stationary()):
                raise ValueError('等待确认期间机身移动')
            if time.monotonic() >= deadline:
                raise RuntimeError('定位发布前未收到电脑的有效确认')

    def consume(self):
        self.check()
        if self.used or not self.granted or time.monotonic() >= self.expires:
            raise RuntimeError('定位发布确认缺失或已过期')
        self.used = True


def worker():
    import rclpy
    from h20_auto_localize import AutoLocalizer
    rclpy.init(args=[])
    with tempfile.TemporaryDirectory(prefix='h20_pose_') as scratch:
        node = AutoLocalizer(Path(scratch))
        try:
            node.watch_manual_pose()
            permit = SeedPermit(node)
            node.abort_check = permit.check
            node.authorize_seed = permit.authorize
            node.consume_seed_permit = permit.consume
            emit('ready')
            node.run()
        except Exception as error:
            reason = str(error) or type(error).__name__
            node.report.update(result='incomplete', reason=reason)
            # Manual seeding is only appropriate for a geometric ambiguity on
            # an otherwise healthy, stationary robot. Never suggest it on a latch.
            if reason in ('地图中有多个相似位置，需手动指定', '扫描与地图贴合不足'):
                try:
                    node.stationary()
                    node.get('scan')
                    if not node.manual_seed_seen and node.report['initialpose_count'] == 0:
                        node.report['result'] = 'manual_required'
                except (ValueError, RuntimeError):
                    pass
        finally:
            emit('result', report=node.report)
            node.n.destroy_node()
            rclpy.shutdown()


def remote_command():
    from h20_navigation_session import DDS_CONFIG, ROOT, ROS_SETUP
    # Both modules are the same files used by the local startup command.
    source = "import sys, types\n"
    for name in ('h20_scan_match', 'h20_auto_localize'):
        code = (ROOT/'scripts'/(name+'.py')).read_text()
        source += (f"m = types.ModuleType({name!r}); sys.modules[{name!r}] = m\n"
                   f"exec(compile({code!r}, {name!r}, 'exec'), m.__dict__)\n")
    source += Path(__file__).read_text()
    setup = ('set -e\nsource /opt/ros/humble/setup.bash\nsource ' + shlex.quote(ROS_SETUP) +
             '\nexport ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n' +
             'export CYCLONEDDS_URI=' + shlex.quote('file://' + DDS_CONFIG) +
             '\nunset ROS_LOCALHOST_ONLY\nexport OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1' +
             ' MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1\n' +
             'exec nice -n 10 timeout -k 3 125 python3 -u -c ' + shlex.quote(source))
    return 'bash -c ' + shlex.quote(setup)


def run_onboard(client, folder, check_cancel, progress):
    folder = Path(folder)/'localization'
    folder.mkdir(exist_ok=False)
    result_file = folder/'result.json'
    report = {'source': 'H20', 'result': 'incomplete', 'motion_goals': 0, 'initialpose_count': 0}
    def save():
        temp = result_file.with_suffix('.tmp')
        temp.write_text(json.dumps(report, ensure_ascii=False, indent=2))
        temp.replace(result_file)
    save()
    channel = None
    sent = False
    complete = False
    try:
        check_cancel()
        _stdin, stdout, _stderr = client.exec_command(remote_command(), timeout=45)
        channel = stdout.channel
        channel.settimeout(2.)
        deadline = time.monotonic() + 140
        pending = b''
        errors = b''
        while True:
            check_cancel()
            if time.monotonic() >= deadline:
                raise TimeoutError('H20 机载定位超时')
            if channel.recv_stderr_ready():
                errors = (errors + channel.recv_stderr(8192))[-4096:]
            if channel.recv_ready():
                pending += channel.recv(8192)
                if len(pending) > 65536:
                    raise ValueError('机载定位响应行过长')
                while b'\n' in pending:
                    raw, pending = pending.split(b'\n', 1)
                    line = raw.decode(errors='replace')
                    if not line.startswith(PREFIX):
                        if line.startswith('正在用实时扫描'):
                            progress('H20 正在匹配机载扫描与地图，请保持停稳')
                        continue
                    event = json.loads(line[len(PREFIX):])
                    if event['kind'] == 'ready':
                        progress('H20 正在等待机载扫描、门控和地图')
                    elif event['kind'] == 'authorize_seed':
                        if sent or complete:
                            raise RuntimeError('H20 已申请过本次定位初值')
                        check_cancel()
                        # Persist uncertainty before writing the only permit.
                        # A lost reply cannot be inferred to mean zero publications.
                        sent = True
                        report.update(initialpose_count=None, result='publication_unconfirmed')
                        save()
                        check_cancel()
                        channel.sendall(b'A')
                    elif event['kind'] == 'result':
                        if complete:
                            raise RuntimeError('H20 返回了重复的定位结果')
                        report.update(event['report'])
                        count = report.get('initialpose_count')
                        if (type(count) is not int or count not in (0, 1) or
                                count > int(sent) or report.get('motion_goals') != 0):
                            raise RuntimeError('H20 定位结果与本次发布许可不一致')
                        complete = True
                        save()
                continue
            if channel.exit_status_ready():
                if channel.recv_exit_status() != 0 or not complete:
                    detail = errors.decode(errors='replace').strip().splitlines()
                    raise RuntimeError(detail[-1] if detail else 'H20 连接中断，未收到完整定位结果')
                break
            time.sleep(.04)
    except BaseException as error:
        if not complete:
            report.update(result='publication_unconfirmed' if sent else 'incomplete',
                          initialpose_count=None if sent else 0, reason=str(error))
            save()
        if sent and not complete:
            raise RuntimeError('定位初值发布结果待核对，请先查看 RViz 和定位健康状态，系统不会自动重试') from error
        raise
    finally:
        if channel is not None:
            channel.close()
    if report['result'] not in ('localized', 'reused_existing'):
        reason = report.get('reason', '机载定位健康检查未通过')
        if report['result'] == 'manual_required':
            reason += '。保持停稳，在 RViz 用 2D Pose Estimate 按实际位置和机头方向标一次，等待定位有效，无需再点重定位'
        elif report.get('initialpose_count') == 0 and any(word in reason for word in ('门控', '扫描', 'scan_gate', '保护')):
            reason += '。先保持停稳，待保护解除、避障扫描就绪后再核对现场位置'
        raise RuntimeError(reason)
    return report


if __name__ == '__main__':
    worker()
