#!/usr/bin/env python3
"""Start/reuse the reviewed H20 stack. Never sends an initial pose or motion goal."""
import argparse
import getpass
import json
import shlex
import os
import socket
from contextlib import ExitStack
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = Path(os.environ.get('B2W_OPERATOR_CONFIG', ROOT / 'config/operator.json'))
CONFIG = json.loads(CONFIG_PATH.read_text()) if CONFIG_PATH.is_file() else json.loads((ROOT / 'config/operator.example.json').read_text())
HOST = CONFIG['host']
USER = CONFIG['user']
WORKSPACE = CONFIG['repo']
ROUTE = CONFIG.get('route', WORKSPACE + '/robot/route')
ROS_SETUP = CONFIG.get('ros_setup', WORKSPACE + '/robot_ws/install/local_setup.bash')
DDS_CONFIG = CONFIG.get('dds_config', WORKSPACE + '/config/cyclonedds_robot.xml')
MAP = CONFIG['map']
if not WORKSPACE.startswith('/') or not MAP.startswith('/'):
    raise ValueError('operator repo and map must be absolute paths on H20')
CORE = {'amcl', 'map_server', 'planner_server', 'controller_server', 'rviz_goal_session.py', 'cmd_vel_to_sport_mode'}
WATCH = CORE | {'sport_state_to_odom', 'b2w_pointcloud_repack', 'speed_adapter_node.py', 'nav_command_gate.py'}

def classify(processes):
    names = [p['name'] for p in processes]
    if not names:
        return 'stopped'
    if CORE.issubset(names) and all(names.count(k) == 1 for k in names):
        return 'running'
    return 'partial_or_duplicate'

# Executed in memory over SSH; no source/config files are uploaded or overwritten.
INVENTORY = '''
import json,os,subprocess,time,fcntl
from pathlib import Path
def inventory():
 out=[]
 for p in Path('/proc').iterdir():
  if not p.name.isdigit():continue
  try:a=[v.decode(errors='replace') for v in (p/'cmdline').read_bytes().split(bytes([0])) if v]
  except OSError:continue
  for v in a[:2]:
   if Path(v).name in WATCH:
    out.append({'pid':int(p.name),'name':Path(v).name,'argv':a});break
 return out
'''

def remote_script(start, allowed, audit=None):
    code = 'WATCH='+repr(WATCH)+'\n'+INVENTORY
    code += 'processes=inventory()\n'
    if not start:
        return code + "print(json.dumps({'processes':processes}))\n"
    code += f'''
root=Path({WORKSPACE!r})/'logs/operator_ui'
root.mkdir(parents=True,exist_ok=True)
with (root/'start.lock').open('a') as lock:
 fcntl.flock(lock,fcntl.LOCK_EX)
 processes=inventory()
 if processes:
  print(json.dumps({{'processes':processes,'started':False}}))
 else:
  launcher=Path({ROUTE!r})/'run_h20_route.bash'
  assert launcher.is_file() and Path({MAP!r}).is_file(),'H20 launcher/map missing'
  assert int(Path('/proc/sys/net/core/rmem_max').read_text())>=8388608,'H20 receive buffer configuration missing'
  log=root/('navigation_'+time.strftime('%Y%m%d_%H%M%S')+'_'+str(os.getpid())+'.log')
  env=os.environ.copy()
  env['B2W_STRAIGHT_ESCAPE_ENABLED']='true'
  env['B2W_EXTERNAL_REQUEST_GIDS_JSON']={json.dumps(allowed)!r}
  env['B2W_OPTIONAL_REQUEST_GIDS_JSON']={json.dumps(CONFIG.get('optional_native_request_gids', []))!r}
  baseline=root/(log.stem+'_endpoints.json')
  baseline.write_text({json.dumps(audit if audit is not None else {'allowed_gids': allowed}, ensure_ascii=False)!r})
  with log.open('x') as out:
   child=subprocess.Popen(['bash',str(launcher),'real',{MAP!r},'--real-motion-approved'],stdin=subprocess.DEVNULL,stdout=out,stderr=subprocess.STDOUT,env=env,start_new_session=True,close_fds=True)
  time.sleep(.8)
  result={{'pid':child.pid,'log':str(log),'endpoint_baseline':str(baseline),'started':True,'exit_code':child.poll()}}
  (root/'last_session.json').write_text(json.dumps(result,indent=2))
  print(json.dumps(result))
'''
    return code

def connect(progress=None):
    import paramiko
    # Connect and authenticate before issuing any remote command. A slow Wi-Fi
    # handshake must not trigger a second stop or start request.
    options = dict(username=USER, timeout=40, banner_timeout=40, auth_timeout=35)
    for use_password in (False, True):
        if use_password:
            if progress:
                progress('正在等待 H20 登录密码，请在重定位终端输入')
            options.update(password=getpass.getpass('H20 登录密码（输入不显示）: '),
                           look_for_keys=False, allow_agent=False)
        if progress:
            progress('正在连接 H20 SSH 并验证身份')
        try:
            with ExitStack() as cleanup:
                client = paramiko.SSHClient()
                cleanup.callback(client.close)
                client.load_system_host_keys()
                sock = socket.create_connection((HOST, 22), timeout=35)
                cleanup.callback(sock.close)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                # Request low delay for SSH management on the shared Wi-Fi link.
                # Some hosts cannot set a traffic class but can still use SSH.
                if sock.family == socket.AF_INET:
                    qos = (socket.IPPROTO_IP, socket.IP_TOS)
                else:
                    qos = (socket.IPPROTO_IPV6, getattr(socket, 'IPV6_TCLASS', None))
                if qos[1] is not None:
                    try:
                        sock.setsockopt(*qos, 0x10)
                    except OSError:
                        pass
                client.connect(HOST, sock=sock, **options)
                cleanup.pop_all()  # SSHClient owns the connected socket from here.
                return client
        except paramiko.AuthenticationException as error:
            if 'timeout' in str(error).lower():
                raise RuntimeError(f'H20 SSH 身份验证超时（{HOST}）') from error
            if use_password:
                raise RuntimeError('H20 未接受 SSH 登录凭证') from error
        except paramiko.BadHostKeyException:
            raise
        except (OSError, EOFError, paramiko.SSHException) as error:
            if not use_password and str(error) == 'No authentication methods available':
                continue
            raise RuntimeError(f'H20 SSH 连接未建立（{HOST}，{error}）') from error

def stop_script(*, verify_stationary=False):
    """Stop only the detached session created and recorded by this entry."""
    before_signal = '  verify_stationary_before_signal()\n' if verify_stationary else ''
    return 'WATCH='+repr(WATCH)+'\n'+INVENTORY+f'''
import signal
root=Path({WORKSPACE!r})/'logs/operator_ui'
if not root.is_dir():raise SystemExit('No operator session record; refusing broad process cleanup')
with (root/'start.lock').open('a') as lock:
 fcntl.flock(lock,fcntl.LOCK_EX)
 record=json.loads((root/'last_session.json').read_text())
 pid=int(record['pid'])
 def members():
  out=[]
  for p in Path('/proc').iterdir():
   if not p.name.isdigit():continue
   try:
    fields=(p/'stat').read_text().rsplit(')',1)[1].split()
    if int(fields[2])==pid and fields[0]!='Z':out.append(int(p.name))
   except (OSError,ValueError,IndexError):pass
  return out
 live=members()
 if live:
  p=Path('/proc')/str(pid)
  args=[v.decode() for v in (p/'cmdline').read_bytes().split(bytes([0])) if v]
  assert len(args)>=2 and Path(args[0]).name=='bash' and args[1]=={ROUTE!r}+'/run_h20_route.bash','Recorded PID is not our launcher; refusing to signal'
  assert p.stat().st_uid==os.getuid() and os.getpgid(pid)==pid and os.getsid(pid)==pid,'Session identity mismatch'
{before_signal}  os.killpg(pid,signal.SIGINT)
  deadline=time.monotonic()+12
  while members() and time.monotonic()<deadline:time.sleep(.1)
  assert not members(),'Navigation did not exit cleanly; not forcing or restarting'
 processes=inventory()
 assert not processes,'Other or remaining navigation processes exist; not restarting'
 print(json.dumps({{'state':'stopped','session_pid':pid}}))
'''

def call(c, code):
    i,o,e=c.exec_command('python3 -c '+shlex.quote(code),timeout=45);i.close()
    out=o.read().decode();err=e.read().decode();rc=o.channel.recv_exit_status()
    if rc:raise RuntimeError(err.strip() or out.strip())
    return json.loads(out)

def audit_endpoints(c, running):
    # Execute read-only sampling on H20; no source upload or request publishing.
    code=(ROOT/'scripts/h20_endpoint_audit.py').read_text()
    code+='\nprint(json.dumps(sample('+repr(running)+'),ensure_ascii=False))\n'
    setup='set -e\nsource /opt/ros/humble/setup.bash\nsource '+shlex.quote(ROS_SETUP)+'\n'
    setup+='export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp\n'
    setup+='export CYCLONEDDS_URI='+shlex.quote('file://'+DDS_CONFIG)+'\nunset ROS_LOCALHOST_ONLY\n'
    setup+='python3 -c '+shlex.quote(code)
    i,o,e=c.exec_command('bash -c '+shlex.quote(setup),timeout=50);i.close()
    out=o.read().decode();err=e.read().decode();rc=o.channel.recv_exit_status()
    if rc:
        detail = err.strip() or out.strip()
        if detail.startswith('Traceback ') and detail.splitlines()[-1].startswith('ValueError: '):
            detail = detail.splitlines()[-1].removeprefix('ValueError: ')
        raise RuntimeError(detail)
    result=json.loads(out)
    from datetime import datetime
    folder=ROOT/'runtime/operator';folder.mkdir(parents=True,exist_ok=True)
    path=folder/('endpoint_audit_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    path.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(f"本次核验发现 {len(result['allowed_gids'])} 个原生 DDS 发送端，采样期间无非查询指令。记录在 {path}",flush=True)
    return result

def wait_map():
    import time,rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile,DurabilityPolicy
    rclpy.init();n=rclpy.create_node('h20_operator_map_readiness');maps=[]
    sub=n.create_subscription(OccupancyGrid,'/map',lambda m:maps.append((m.info.width,m.info.height)),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end=time.monotonic()+25
    try:
        while not maps and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
        if not maps:raise RuntimeError('H20已连接，但25秒内未收到地图。检查终端所示H20日志和DDS网络；未打开空白执行窗口。')
        print('地图已收到：%s。定位须另行确认，尚未发送运动目标。'%(maps[-1],),flush=True)
    finally:n.destroy_node();rclpy.shutdown()

def main():
    p=argparse.ArgumentParser();p.add_argument('action',choices=['ensure','status','wait-map','stop-owned','audit-endpoints']);a=p.parse_args()
    if a.action=='wait-map':wait_map();return
    c=connect()
    try:
        if a.action=='stop-owned':
            print(json.dumps(call(c,stop_script()),ensure_ascii=False));return
        r=call(c,remote_script(False,[]));state=classify(r['processes'])
        if a.action=='status':print(json.dumps({'state':state,**r},ensure_ascii=False,indent=2));return
        if state=='partial_or_duplicate':raise RuntimeError('H20存在残留、缺失或重复导航节点；不自动杀进程或重启。请检查 --status。')
        print('正在核验通信端点及控制流量，观察至少 12 秒。',flush=True)
        audit=audit_endpoints(c,state=='running');allowed=audit['allowed_gids']
        if a.action=='audit-endpoints':print(json.dumps(audit,ensure_ascii=False,indent=2));return
        if state=='running':
            configured={bytes(g).hex() for g in audit['configured_gids'] or []}
            current={bytes(g).hex() for g in allowed}
            optional=set(CONFIG.get('optional_native_request_gids', []))
            if current-configured or (configured-current)-optional:
                raise RuntimeError('现有会话仍使用旧通信端点。请关闭旧UI后运行 ./start_h20_rviz.sh --recover；恢复时会自动登记本次端点。')
            print('本次端点与运行会话一致，复用服务；保留当前定位及故障状态。',flush=True);return
        print('H20导航未运行，启动已部署服务（不会自动初始化、发目标或切运动模式）。',flush=True)
        result=call(c,remote_script(True,allowed,audit))
        if not result.get('started'):
            if classify(result['processes'])!='running':raise RuntimeError('并发启动发现不完整导航进程；停止准备。')
        elif result['exit_code'] is not None:raise RuntimeError('H20启动退出，请查看 '+result['log'])
        print(json.dumps(result,ensure_ascii=False),flush=True)
    finally:c.close()

if __name__=='__main__':
    try:main()
    except (Exception,KeyboardInterrupt) as e:
        raise SystemExit('H20启动准备失败：'+str(e))
