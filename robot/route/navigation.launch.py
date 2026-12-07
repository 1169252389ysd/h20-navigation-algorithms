import os, yaml
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from motion_limits import API_FORWARD_MAX, API_YAW_MAX, API_IN_PLACE_YAW_MAX
"""Bounded route navigation; real API only when explicitly selected."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import TimerAction, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def bridge(context):
    setting=LaunchConfiguration('connect_robot').perform(context).lower()
    if setting not in ('true','false'):raise ValueError('connect_robot must be true or false')
    escape=LaunchConfiguration('enable_straight_escape').perform(context).lower()
    if escape not in ('true','false'):raise ValueError('invalid straight escape setting')
    real=setting=='true'
    mode='real' if real else ('simulation' if os.environ.get('ROS_LOCALHOST_ONLY')=='1' and os.environ.get('ROS_DOMAIN_ID')=='103' else 'isolated')
    request='/api/sport/request' if real else '/b2w_dry_run/sport/request'
    response='/api/sport/response' if real else '/b2w_dry_run/sport/response'
    return [Node(package='b2w_turn_bridge',executable='cmd_vel_to_sport_mode',
        output='screen',parameters=[{'max_vx':API_FORWARD_MAX,'max_vy':.01,'max_yaw_rate':API_YAW_MAX,'max_in_place_yaw_rate':API_IN_PLACE_YAW_MAX,'max_yaw_decel':3.0,
                                    'max_enable_duration_sec':910.0,'stop_on_zero':True}],
        remappings=[('/cmd_vel_safe','/b2w_nav/cmd_vel_safe'),
                    ('/emergency_stop','/b2w_nav/emergency_stop'),
                    ('/control_enable','/b2w_nav/control_enable'),
                    ('/control_armed','/b2w_nav/control_armed'),
                    ('/api/sport/request',request),('/api/sport/response',response)]),
        ExecuteProcess(cmd=['python3',str(Path(__file__).resolve().parent/'rviz_goal_session.py'),'--ros-args','-p','execution_mode:='+mode,'-p','enable_straight_escape:='+escape,'-p','auto_resume_enabled:=true','-p','isolated_external_gids_json:='+yaml.safe_dump(os.environ.get('B2W_EXTERNAL_REQUEST_GIDS_JSON',os.environ.get('B2W_ISOLATED_EXTERNAL_GIDS_JSON','[]') if not real else '[]')).strip()],output='screen')]


def generate_launch_description():
    here=Path(__file__).resolve().parent
    cfg=yaml.safe_load((here/'nav2_live.yaml').read_text())
    bt=cfg['/b2w_nav/internal/bt_navigator']['ros__parameters']
    bt['default_nav_to_pose_bt_xml']=str(here/'navigate_checked.xml')
    bt['default_nav_through_poses_bt_xml']=str(here/'through_poses_disabled.xml')
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('connect_robot',default_value='false'),
        DeclareLaunchArgument('enable_straight_escape',default_value='false'),
        ExecuteProcess(cmd=['python3', str(here.parents[1]/'scripts/h20_onboard_queue.py'),
                            '--map', LaunchConfiguration('map'), '--directory', str(here/'queue_state')],
                       output='screen'),
        Node(package='b2w_control_bridge',executable='sport_state_to_odom',output='screen'),
        Node(package='b2w_localization',executable='sport_odom_to_tf.py',output='screen',
             parameters=[{'allow_public_tf':True}]),
        Node(package='airy_lio_sam_adapter',executable='b2w_pointcloud_repack',output='screen',
             parameters=[{'input_topic':'/rslidar_points','output_topic':'/b2w_nav/points',
                          'clock_translate':True,'output_reliable':True}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(here/'localization_static.launch.py')),
            launch_arguments={'map':LaunchConfiguration('map'),
                              'pointcloud_input_topic':'/b2w_nav/points',
                              'scan_queue_size':'1','scan_max_cloud_age_sec':'0.35'}.items()),
        Node(package='b2w_localization',executable='localization_health_node.py',output='screen'),
        TimerAction(period=8.0, actions=[
            Node(package='b2w_safety',executable='safety_monitor',output='screen',parameters=[{
            'imu_topic':'/dog_imu_raw','scan_topic':'/scan','require_scan':True,
            'scan_pause_sec':.25,'scan_timeout_sec':.6,'scan_max_age_sec':.35,
            'scan_future_tolerance_sec':.1,'scan_min_valid_ranges':1,
            'scan_recovery_samples':3,'scan_recovery_span_sec':.2,
            'scan_resume_requires_request':True,
            'require_odom_valid':True,'odom_valid_timeout_sec':.3,
            'odom_valid_topic':'/b2w_nav/navigation_valid'}],
            remappings=[('/cmd_vel','/b2w_nav/actuator_input'),
                        ('/cmd_vel_safe','/b2w_nav/cmd_vel_safe'),
                        ('/scan_gate_state','/b2w_nav/scan_gate_state'),
                        ('/scan_resume','/b2w_nav/scan_resume'),
                        ('/emergency_stop','/b2w_nav/emergency_stop')])]),
        *[Node(package=pkg,executable=exe,name=exe,output='screen',
            parameters=[str(here/'nav2_live.yaml')],
            remappings=[('cmd_vel','/b2w_nav/nav_raw')] if exe=='controller_server' else [])
          for pkg,exe in [('nav2_planner','planner_server'),('nav2_controller','controller_server')]],
        ExecuteProcess(cmd=['python3',str(here/'checked_planner.py')],output='screen'),
        Node(package='nav2_bt_navigator',executable='bt_navigator',namespace='/b2w_nav/internal',name='bt_navigator',output='screen',parameters=[bt]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
             name='lifecycle_manager_navigation',output='screen',
             parameters=[{'autostart':True,'use_sim_time':False,'node_names':['planner_server','controller_server']}]),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
             namespace='/b2w_nav/internal',name='lifecycle_manager_navigator',output='screen',
             parameters=[{'autostart':True,'use_sim_time':False,'node_names':['bt_navigator']}]),
        ExecuteProcess(cmd=['python3',str(here/'yaw_feedback_node.py'),'--ros-args','-r','__ns:=/b2w_nav'],output='screen'),
        ExecuteProcess(cmd=['python3',str(here/'nav_command_gate.py'),'--ros-args','-r','__ns:=/b2w_nav'],output='screen'),
        ExecuteProcess(cmd=['python3',str(here/'speed_adapter_node.py'),'--ros-args','-r','__ns:=/b2w_nav','-p','enabled:=true'],output='screen'),
        OpaqueFunction(function=bridge),
    ])
