import json
import os
import random
import sys
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(get_package_share_directory('widowx_gz_sim'), 'launch'))
from warehouse import add_warehouse  # noqa: E402

BIN_FOR = {'arm1': 'bin_plastic', 'arm2': 'bin_metal', 'arm3': 'bin_paper'}
OBJECT_FOR = {'arm1': 'plastic', 'arm2': 'metal', 'arm3': 'paper'}


def world_folder():
    """Where generated worlds go: one folder per ROS_DOMAIN_ID, so two simulations do not clash."""
    folder = os.path.expanduser(
        f"~/.ros/widowx_random_belt/domain_{os.environ.get('ROS_DOMAIN_ID', '0')}")
    os.makedirs(folder, exist_ok=True)
    return folder


def with_warehouse(pkg_share, world_file):
    """Return a copy of the world with the warehouse built around the line."""
    tree = ET.parse(world_file)
    add_warehouse(tree.getroot().find('world'), os.path.join(pkg_share, 'media', 'signs'))
    path = os.path.join(world_folder(), 'warehouse.sdf')
    tree.write(path)
    return path


def make_random_world(pkg_share, count, seed):
    """Fill the running conveyor with random objects and turn the solid bins into open boxes.

    Returns the world file and the list of objects (name, arm, start x). The list is also saved
    next to the world, where continuous_sorter.py reads it.
    """
    seed = int(seed) if seed else random.randrange(10000)
    rng = random.Random(seed)
    tree = ET.parse(os.path.join(pkg_share, 'worlds', 'sorting_line_moving.sdf'))
    world = tree.getroot().find('world')
    models = {m.get('name'): m for m in world.findall('model')}

    # Random colours and gaps. The same colour comes at least 0.6 m apart: an arm needs about 12 s
    # to pick, place and get back. Any other neighbour comes at least 0.24 m apart.
    batch, last, x = [], {}, -1.25
    arms = [rng.choice(list(OBJECT_FOR)) for _ in range(count)]
    for i, arm in enumerate(arms):
        if i:
            x -= rng.uniform(0.24, 0.34)
        if arm in last:
            x = min(x, last[arm] - rng.uniform(0.60, 0.66))
        last[arm] = x
        name = f'{OBJECT_FOR[arm]}_{1 + sum(o["arm"] == arm for o in batch)}'
        batch.append({'name': name, 'arm': arm, 'x': round(x, 4)})

        model = ET.fromstring(ET.tostring(models[f'trash_{OBJECT_FOR[arm]}']))
        model.set('name', f'trash_{name}')
        z = model.find('pose').text.split()[2]
        model.find('pose').text = f'{x:.4f} {0.28 + rng.uniform(-0.012, 0.012):.4f} {z} 0 0 0'
        world.append(model)
    for kind in OBJECT_FOR.values():
        world.remove(models[f'trash_{kind}'])

    # belt long enough to hold them all; its downstream end stays at x = 1.3
    start = x - 0.3
    belt = models['conveyor_belt']
    belt.find('pose').text = f'{(1.3 + start) / 2:.4f} 0.28 0.08 0 0 0'
    for size in belt.iter('size'):
        size.text = f'{1.3 - start:.4f} 0.24 0.16'

    # open-top bins, same outside size and place as the solid ones: floor + 4 walls
    parts = {'floor': ('0 0 -0.085', '0.24 0.24 0.01'),
             'wall_xp': ('0.115 0 0', '0.01 0.24 0.18'), 'wall_xn': ('-0.115 0 0', '0.01 0.24 0.18'),
             'wall_yp': ('0 0.115 0', '0.24 0.01 0.18'), 'wall_yn': ('0 -0.115 0', '0.24 0.01 0.18')}
    for bin_name in BIN_FOR.values():
        link = models[bin_name].find('link')
        material = ET.tostring(link.find('visual/material'), encoding='unicode')
        for child in list(link):
            link.remove(child)
        for part, (pos, size) in parts.items():
            shape = f'<pose>{pos} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry>'
            link.append(ET.fromstring(f'<collision name="{part}">{shape}</collision>'))
            link.append(ET.fromstring(f'<visual name="{part}_visual">{shape}{material}</visual>'))

    folder = world_folder()
    path = os.path.join(folder, 'world.sdf')
    tree.write(path)
    with open(os.path.join(folder, 'objects.json'), 'w') as f:
        json.dump(batch, f, indent=1)
    print(f'Random belt, seed {seed}: ' + ', '.join(o['name'] for o in batch))
    return path, batch


def graphics_card(use):
    """In WSL, draw on the graphics card instead of the CPU. Off by default, see the gpu argument."""
    if use != 'true' or not os.path.exists('/dev/dxg') or 'GALLIUM_DRIVER' in os.environ:
        return []
    return [
        SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12'),
        # With two graphics cards, take the Intel one: the NVIDIA driver for WSL crashed about one in
        # four Gazebo window starts (segfault in libnvwgf2umx.so). Ignored if there is no Intel one.
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME',
                               os.environ.get('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'Intel')),
    ]


def launch_setup(context):
    pkg_share = get_package_share_directory('widowx_gz_sim')
    xacro_file = os.path.join(pkg_share, 'urdf', 'wx250s_gz.urdf.xacro')
    controllers_file = os.path.join(pkg_share, 'config', 'widowx_controllers.yaml')

    # Lets Gazebo resolve model://interbotix_xsarm_descriptions/meshes/... (must run before Gazebo starts)
    mesh_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        get_package_prefix('interbotix_xsarm_descriptions') + '/share'
    )

    count = int(LaunchConfiguration('random_objects').perform(context))
    batch = []
    if count > 0:
        world, batch = make_random_world(pkg_share, count, LaunchConfiguration('seed').perform(context))
    elif LaunchConfiguration('moving_belt').perform(context) == 'true':
        world = os.path.join(pkg_share, 'worlds', 'sorting_line_moving.sdf')
    else:
        world = os.path.join(pkg_share, 'worlds', 'sorting_line.sdf')
    if LaunchConfiguration('warehouse').perform(context) == 'true':
        world = with_warehouse(pkg_share, world)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r ' + world}.items()
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloud2',
            '/arm1/wrist_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/arm1/wrist_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/arm1/wrist_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/arm2/wrist_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/arm2/wrist_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/arm2/wrist_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/arm3/wrist_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/arm3/wrist_cam/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/arm3/wrist_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/conveyor/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
            '/arm1/attach_plastic@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm1/detach_plastic@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm2/attach_metal@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm2/detach_metal@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm3/attach_paper@std_msgs/msg/Empty]gz.msgs.Empty',
            '/arm3/detach_paper@std_msgs/msg/Empty]gz.msgs.Empty',
        ] + [
            f"/{o['arm']}/{verb}_{o['name']}@std_msgs/msg/Empty]gz.msgs.Empty"
            for o in batch for verb in ('attach', 'detach')
        ],
        output='screen'
    )

    arms = [
        {'name': 'arm1', 'obj': 'plastic', 'x': '-0.8', 'y': '0.0', 'z': '0.0'},
        {'name': 'arm2', 'obj': 'metal', 'x': '0.0',  'y': '0.0', 'z': '0.0'},
        {'name': 'arm3', 'obj': 'paper', 'x': '0.8',  'y': '0.0', 'z': '0.0'},
    ]

    nodes = [mesh_path, *graphics_card(LaunchConfiguration('gpu').perform(context)), gazebo, clock_bridge]

    # Gazebo blocks for seconds while loading each arm; the default 5 s switch timeout then
    # expires now and then and leaves a controller inactive.
    spawner_timeouts = ['--controller-manager-timeout', '60', '--switch-timeout', '60',
                        '--service-call-timeout', '60']

    for arm in arms:
        name = arm['name']
        robot_description = Command([
            'xacro ', xacro_file,
            ' robot_name:=', name,
            ' x_pos:=', arm['x'],
            ' y_pos:=', arm['y'],
            ' z_pos:=', arm['z'],
            ' controllers_file:=', controllers_file,
            ' objects:=', "'" + ','.join(o['name'] for o in batch if o['arm'] == name) + "'",
        ])

        rsp = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=name,
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen'
        )

        spawn = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', f'/{name}/robot_description', '-name', name],
            output='screen'
        )

        # DetachableJoint welds the object to the gripper on spawn; release it.
        # Runs after joint_state_broadcaster is up: that proves the arm model (and so the
        # DetachableJoint plugin) is loaded. Sent any earlier, the message is lost.
        # (With random objects, continuous_sorter.py releases them before it moves the arms.)
        release_obj = ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '-w', '1', '--times', '3', '--rate', '2',
                 f"/{name}/detach_{arm['obj']}", 'std_msgs/msg/Empty', '{}'],
            output='log'
        )

        load_jsb = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', f'/{name}/controller_manager', *spawner_timeouts]
        )

        load_arm = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['arm_controller', '--controller-manager', f'/{name}/controller_manager', *spawner_timeouts]
        )

        load_gripper = Node(
            package='controller_manager',
            executable='spawner',
            arguments=['gripper_controller', '--controller-manager', f'/{name}/controller_manager', *spawner_timeouts]
        )

        nodes.extend([
            rsp,
            spawn,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[load_jsb])),
            RegisterEventHandler(OnProcessExit(target_action=load_jsb, on_exit=[load_arm, load_gripper] + ([] if batch else [release_obj]))),
        ])

    return nodes


def generate_launch_description():
    return LaunchDescription([
        # running conveyor with 3 objects, use with scripts/moving_sorter.py
        DeclareLaunchArgument('moving_belt', default_value='false', choices=['true', 'false']),
        # running conveyor with this many random objects (e.g. 15), use with scripts/continuous_sorter.py
        DeclareLaunchArgument('random_objects', default_value='0'),
        # warehouse:=false leaves the sorting line on a bare floor
        DeclareLaunchArgument('warehouse', default_value='true', choices=['true', 'false']),
        # set a number to get the same random objects again
        DeclareLaunchArgument('seed', default_value=''),
        # Keep this off: gpu:=true froze the whole laptop twice on Intel graphics (2026-12-29),
        # and the NVIDIA driver crashed Gazebo (WSL only)
        DeclareLaunchArgument('gpu', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_setup),
    ])
