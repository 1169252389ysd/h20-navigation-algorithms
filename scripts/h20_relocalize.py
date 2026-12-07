#!/usr/bin/env python3
"""RViz-requested stop, owned-session recovery and one-shot localization.

No navigation goal or velocity is sent. Credentials stay in the terminal/getpass.
"""
import argparse
import fcntl
import json
import shlex
import os
import time
from pathlib import Path

from h20_onboard_localize import run_onboard
from h20_navigation_session import (ROOT, ROS_SETUP, DDS_CONFIG, connect, call, stop_script,
                                    remote_script, audit_endpoints, classify)


def check_cancel(folder):
    if (folder / 'cancel').exists():
        raise RuntimeError('操作员取消重定位；不发送定位初值或导航目标')


def onboard_stationary_call(c, folder, command, evidence_name):
    """Run the probe in the navigation ROS domain on H20, without installing files."""
    check_cancel(folder)
    probe = (ROOT/'scripts/h20_stationary_probe.py').read_text()
    setup = ('set -e\nsource /opt/ros/humble/setup.bash\nsource ' + shlex.quote(ROS_SETUP) +
             '\nexport ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n' +
             'export CYCLONEDDS_URI=' + shlex.quote('file://' + DDS_CONFIG) +
             '\nunset ROS_LOCALHOST_ONLY\nexec timeout -k 2 40 python3 -c ' +
             shlex.quote(probe + '\nimport json\n' + command))
    evidence_path = folder/evidence_name
    channel = None
    observed = None
    try:
        stdin, stdout, stderr = c.exec_command('bash -c ' + shlex.quote(setup), timeout=45)
        channel = stdout.channel
        stdin.close()
        deadline = time.monotonic() + 45
        while not channel.exit_status_ready():
            check_cancel(folder)
            if time.monotonic() >= deadline:
                raise TimeoutError('等待 H20 停稳核验超时')
            time.sleep(.05)
        output = stdout.read().decode().splitlines()
        errors = stderr.read().decode().strip()
        for line in output:
            if line.startswith('STATIONARY '):
                observed = json.loads(line[len('STATIONARY '):])
                evidence_path.write_text(json.dumps(observed, ensure_ascii=False, indent=2))
        if channel.recv_exit_status() != 0:
            raise RuntimeError(errors.splitlines()[-1] if errors else 'H20 停稳核验未完成')
        if observed is None:
            raise RuntimeError('H20 没有返回本次停稳检查证据')
        if observed.get('ready') is not True:
            raise RuntimeError(observed['reason'])
        return observed
    except Exception as error:
        if observed is None:
            evidence_path.write_text(json.dumps({'ready': False, 'reason': str(error)},
                                                ensure_ascii=False, indent=2))
        raise
    finally:
        if channel is not None:
            channel.close()


def wait_stopped(c, folder):
    return onboard_stationary_call(c, folder,
        "print('STATIONARY ' + json.dumps(stationary_sample()), flush=True)",
        'onboard_stationary.json')


def stop_after_stationary(c, folder, previous):
    # The earlier reply may spend seconds in transit. Recheck on H20 itself
    # under its session lock if any source would already have gone stale.
    command = f"""def verify_stationary_before_signal():
    data = {previous!r}
    now = time.monotonic()
    if not data['checked_monotonic'] <= now < data['valid_until_monotonic']:
        data = stationary_sample()
    if data['ready'] and time.monotonic() >= data['valid_until_monotonic']:
        data.update(ready=False, reason='停稳核验已过期，保留导航服务')
    print('STATIONARY ' + json.dumps(data), flush=True)
    if not data['ready']:
        raise RuntimeError(data['reason'])
"""
    return onboard_stationary_call(c, folder, command + stop_script(verify_stationary=True),
                                   'onboard_stationary_before_stop.json')


def recover_backend(c, folder, progress):
    check_cancel(folder)
    progress('已登录 H20，正在核对机载导航进程')
    state = classify(call(c, remote_script(False, []))['processes'])
    if state != 'stopped':
        progress('在 H20 核验控制失能及里程计连续停稳')
        stopped = wait_stopped(c, folder)
        check_cancel(folder)
        progress('停止本入口创建的导航会话')
        stop_after_stationary(c, folder, stopped)
    check_cancel(folder)
    progress('重新读取H20通讯端点')
    audit = audit_endpoints(c, False)
    check_cancel(folder)
    progress('启动导航与定位服务，尚未发送目标')
    result = call(c, remote_script(True, audit['allowed_gids'], audit))
    if not result.get('started') or result.get('exit_code') is not None:
        raise RuntimeError('导航服务未成功启动，或存在并发会话；本次不初始化')
    return result


def run(folder, progress):
    check_cancel(folder)
    c = connect(progress)
    try:
        recover_backend(c, folder, progress)
        check_cancel(folder)
        progress('在 H20 本机等待扫描并匹配地图，请保持机器人静止')
        run_onboard(c, folder, lambda: check_cancel(folder), progress)
    finally:
        c.close()


def main():
    p = argparse.ArgumentParser(); p.add_argument('--output', required=True)
    folder = Path(p.parse_args().output); folder.mkdir(parents=True, exist_ok=True)
    def report(**values):
        temp = folder/'status.tmp'; temp.write_text(json.dumps(values, ensure_ascii=False))
        os.replace(temp, folder/'status.json')
    stage = '准备重定位'
    def progress(message):
        nonlocal stage
        stage = message
        check_cancel(folder)
        report(done=False, stage=stage, message=message); print(message, flush=True)
    lock_path = ROOT/'runtime/operator/relocalize.lock'
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with lock_path.open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise RuntimeError('已有重定位在进行，请等当前操作完成') from error
            run(folder, progress)
        report(done=True, success=True, message='定位有效，已保留当前位姿。请核对现场位置后再执行航点，无需重复标注或点击重定位')
        return 0
    except BaseException as e:
        message = str(e) or '重定位已中断'
        report(done=True, success=False, stage=stage, message=f'重定位未完成（{stage}）：{message}')
        print(message, flush=True)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
