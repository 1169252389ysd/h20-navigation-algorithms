#!/usr/bin/env python3
"""Read-only, per-start DDS endpoint enrollment. Never publishes robot requests."""
import json
import time

NATIVE = '_CREATED_BY_BARE_DDS_APP_'
QUERY = ['bodyHeight', 'footRaiseHeight', 'speedLevel']

def validate_endpoints(endpoints, running):
    bridges = [e for e in endpoints if e['name'] == 'cmd_vel_to_sport_mode' and e['namespace'] == '/']
    if len(bridges) != int(running):
        raise ValueError('控制桥数量不符，拒绝更新通信端点')
    natives = [e for e in endpoints if e not in bridges]
    if any(e['name'] != NATIVE or e['namespace'] != NATIVE for e in natives):
        raise ValueError('发送端结构改变或存在其他ROS控制程序，拒绝自动登记')
    if not natives:
        raise ValueError('尚未发现机器狗原生运动接口，请检查连接')
    for e in endpoints:
        g = e['gid']
        if e['type'] != 'unitree_api/msg/Request' or not isinstance(g, list) or len(g) != 24 or any(type(v) != int or not 0 <= v <= 255 for v in g):
            raise ValueError('通信端点类型或编号无效')
    gids = sorted(e['gid'] for e in natives)
    if len({tuple(e['gid']) for e in endpoints}) != len(endpoints):
        raise ValueError('重复通信端点')
    return gids

def validate_traffic(messages, endpoints):
    known = {tuple(e['gid']) for e in endpoints}
    for m in messages:
        if 'gid' in m and tuple(m['gid']) not in known:
            raise ValueError('采样期间存在已消失或未知的发送端')
        if m['api'] != 1034 or json.loads(m['parameter']) != QUERY:
            raise ValueError('检测到运动/停止或其他非查询指令，拒绝更新端点；请先结束其他控制任务')

def sample(running):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from unitree_api.msg import Request
    from std_msgs.msg import Bool
    from rcl_interfaces.srv import GetParameters
    rclpy.init()
    n = rclpy.create_node('h20_startup_endpoint_audit')
    traffic = []
    armed = []
    errors = []
    def request(m):
        try:
            # H20 Humble callbacks expose the message, not MessageInfo. Audit all
            # traffic conservatively; do not claim per-message source identity.
            traffic.append({'api': int(m.header.identity.api_id), 'parameter': m.parameter})
            if len(traffic) > 2000:
                raise ValueError('接口消息过多，无法完成启动核验')
            if traffic[-1]['api'] != 1034 or json.loads(m.parameter) != QUERY:
                raise ValueError('检测到非查询控制指令，未登记端点')
        except (ValueError, TypeError) as e:
            errors.append(str(e))
    sub = n.create_subscription(Request, '/api/sport/request', request, qos_profile_sensor_data)
    arm_sub = n.create_subscription(Bool, '/b2w_nav/control_armed', lambda m: armed.append((m.data, time.monotonic())), 10)
    client = n.create_client(GetParameters, '/rviz_goal_session/get_parameters') if running else None
    started = time.monotonic(); previous = None; stable_at = started; endpoints = []; future = None
    try:
        # A late native participant on the H20 LAN can appear after the first six seconds.
        while time.monotonic()-started < 12 or time.monotonic()-stable_at < 3:
            if time.monotonic()-started >= 18:
                raise ValueError('通信端点尚未稳定，请稍后重试')
            rclpy.spin_once(n, timeout_sec=.1)
            if errors:raise ValueError(errors[0])
            if any(v for v, _ in armed):raise ValueError('控制仍已使能；保持现有任务，不更新端点')
            endpoints = sorted([{'name': e.node_name, 'namespace': e.node_namespace, 'type': e.topic_type, 'gid': list(e.endpoint_gid)} for e in n.get_publishers_info_by_topic('/api/sport/request')], key=lambda e:e['gid'])
            if endpoints != previous:
                previous = endpoints;stable_at = time.monotonic()
            if client and future is None and client.service_is_ready():
                req = GetParameters.Request();req.names = ['isolated_external_gids_json'];future = client.call_async(req)
        gids = validate_endpoints(endpoints, running)
        if time.monotonic()-stable_at < 3:raise ValueError('通信端点尚未稳定，请稍后重试')
        validate_traffic(traffic, endpoints)
        configured = None
        if running:
            if not armed or time.monotonic()-armed[-1][1] > .5:raise ValueError('控制失能状态未更新')
            if future is None or not future.done():raise ValueError('无法读取当前会话端点许可参数')
            configured = json.loads(future.result().values[0].string_value)
        return {'allowed_gids': gids, 'endpoints': endpoints, 'observed_requests': len(traffic), 'message_source_attributed': False, 'observation_sec': time.monotonic()-started, 'configured_gids': configured, 'running': running, 'captured_unix': time.time()}
    finally:
        n.destroy_node();rclpy.shutdown()
