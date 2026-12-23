#!/usr/bin/env python3

import os
import tempfile
import yaml
import sys
import subprocess
import re

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction
)

from launch.substitutions import LaunchConfiguration

from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from px4_gz_env import px4_gz_env_actions


def launch_setup(context, *args, **kwargs):

    # Ensure GZ_PARTITION is set (critical for Docker/containerized environments)
    if 'GZ_PARTITION' not in os.environ:
        os.environ['GZ_PARTITION'] = 'docker_sim_harmonic'

    gz_log_arg = LaunchConfiguration("gz_log_level").perform(context)
    headless = LaunchConfiguration("headless").perform(context)
    autostart = LaunchConfiguration("autostart").perform(context)
    user_config = LaunchConfiguration("user_config").perform(context)
    world_template = LaunchConfiguration("world_template").perform(context)
    terrain = LaunchConfiguration("terrain").perform(context).lower() == 'true'
    world_file = os.path.join(get_package_share_directory('muav_gcs_gz'), 'world', 'plazaAgua.sdf')
    

    # Use default config if user_config is empty
    if user_config == "":
        user_config = os.path.join(get_package_share_directory('muav_gcs_gz'), 'config', 'scene.yaml')

    # Load the config file to access origin data
    with open(user_config, 'r') as file:
        config_data = yaml.safe_load(file)

    if 'origin' in config_data and config_data['origin']:
        lat = config_data['origin'][0]
        lon = config_data['origin'][1]
        alt = config_data['origin'][2]
        build_world_file_template = os.path.join(get_package_share_directory('muav_gcs_gz'), 'world', world_template)
        ground_uri = 'model://ground_grass'
        if terrain:
            ground_uri = 'file://' + generate_terrain(user_config)
        world_file = build_world_file(build_world_file_template, lat, lon, alt, ground_uri)
    elif terrain:
        raise RuntimeError(f'terrain:=true needs an `origin` in {user_config}')

    # Build gz_args string for ros_gz_sim
    gz_log_levels = {"error": 1, "warn": 2, "msg": 3, "dbg": 4}
    gz_log_level = gz_log_levels.get(gz_log_arg, 4)

    # Build flags
    # -s = headless (server only), -r = run on start (auto-play)
    # If not using -r, simulation starts paused and must be started manually
    headless_flag = '-s' if headless.lower() == 'true' else ''
    run_flag = '-r' if autostart.lower() == 'true' else ''

    gz_args = f'{headless_flag} {run_flag} --verbose {gz_log_level} {world_file}'.strip()

    # Use ros_gz_sim to properly set up rendering environment
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments=[
            ('gz_args', gz_args),
            ('on_exit_shutdown', 'true')
        ]
    )

    gz_sim_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        parameters=[{'use_sim_time': True}],
        output="screen"
    )

    # Gazebo service bridges for spawn/delete
    gzSERVICE_bridge_spawn = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_spawn_service_bridge',
        arguments=['/world/default/create@ros_gz_interfaces/srv/SpawnEntity'],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    gzSERVICE_bridge_delete = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_delete_service_bridge',
        arguments=['/world/default/remove@ros_gz_interfaces/srv/DeleteEntity'],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # spawn elements defined in user config with delay
    startup = TimerAction(
        period=3.0,  # Wait 3 seconds for Gazebo to be ready
        actions=[
            Node(
                package='muav_gcs_gz',
                executable='startup_spawner.py',
                name='startup_spawner',
                output='screen',
                parameters=[{
                    'config_file': user_config
                }]
            )
        ]
    )
    
    #  drone spawning
    drones_to_spawn = []
    # Common `map` frame = ENU at the scene origin (same frame as the poses of the scene yaml)
    map_origin = ''
    if config_data.get('origin'):
        map_origin = ','.join(str(v) for v in config_data['origin'])
    for entity_name, entity_data in config_data.items():
        # Skip non-dict entries (like 'origin' which is a list)
        if not isinstance(entity_data, dict):
            continue

        if entity_data.get('type') == 'drone':
            # Get pose data
            pose = entity_data.get('pose', {})
            xyz = pose.get('xyz', [0, 0, 0])
            rpy = pose.get('rpy', [0, 0, 0])

            drone_launch = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [os.path.join(get_package_share_directory("muav_gcs_gz"), "launch", "spawn_px4.launch.py")]
                ),
                launch_arguments=[
                    ("ID", str(entity_data.get('id', 0))),
                    ("namespace", entity_data.get('ns', f'px4_{entity_data.get("id", 0)}')),
                    ("vehicle", entity_data.get('vehicle', 'x500_mono_cam')),
                    ("enable_camera", str(entity_data.get('enable_camera', 'true'))),
                    ("enable_lidar", str(entity_data.get('enable_lidar', 'false'))),
                    ("enable_tf", str(entity_data.get('enable_tf', 'true'))),
                    ("map_origin", map_origin),
                    ("x", str(xyz[0])),
                    ("y", str(xyz[1])),
                    ("z", str(xyz[2])),
                    ("roll", str(rpy[0])),
                    ("pitch", str(rpy[1])),
                    ("yaw", str(rpy[2])),
                    ("autostart", str(entity_data.get('autostart', '4001'))),
                    ("gz_model_name", entity_data.get('gz_model_name', '')),
                ]
            )

            # Add delay to ensure Gazebo is ready (wait 5 seconds for first drone, then stagger additional drones)
            delay_period = 25.0 + (len(drones_to_spawn) * 10.0)
            drones_to_spawn.append(
                TimerAction(
                    period=delay_period,
                    actions=[drone_launch]
                )
            )


    return [
        *px4_gz_env_actions(),
        gz,
        gz_sim_bridge,
        gzSERVICE_bridge_spawn,
        gzSERVICE_bridge_delete,
        startup,
    ] + drones_to_spawn

def calculate_magnetic_field_for_location(latitude, longitude, altitude=0):
    """
    Call the calculate_magnetic_field.py script to get magnetic field values.
    Returns: (Bx, By, Bz) as string in scientific notation
    """
    try:
        # Get the script path
        pkg_share = get_package_share_directory('muav_gcs_gz')
        script_path = os.path.join(pkg_share, 'scripts', 'calculate_magnetic_field.py')

        # Call the script
        result = subprocess.run(
            ['python3', script_path, str(latitude), str(longitude), str(altitude)],
            capture_output=True,
            text=True,
            timeout=5
        )

        # Parse output to extract magnetic field line
        # Looking for line like: "<magnetic_field>2.64e-05 -4.11e-07 3.50e-05</magnetic_field>"
        for line in result.stdout.split('\n'):
            if '<magnetic_field>' in line:
                # Extract the values between tags
                match = re.search(r'<magnetic_field>([^<]+)</magnetic_field>', line)
                if match:
                    mag_field = match.group(1).strip()
                    print(f"[INFO] Calculated magnetic field for ({latitude:.2f}°, {longitude:.2f}°): {mag_field}")
                    return mag_field

        # Fallback if parsing failed
        print(f"[WARNING] Could not parse magnetic field from script output, using default")
        return "-4.11e-07 2.64e-05 -3.50e-05"  # Default to Sevilla (ENU)

    except Exception as e:
        print(f"[ERROR] Failed to calculate magnetic field: {e}")
        print(f"[INFO] Using default magnetic field (Sevilla)")
        return "-4.11e-07 2.64e-05 -3.50e-05"


def generate_terrain(user_config):
    """
    Generate the terrain model of the scene, or reuse the cached one, and return its directory.
    Raises if it fails: on a flat world the scene poses would be buried or floating.
    """
    script_path = os.path.join(
        get_package_share_directory('muav_gcs_gz'), 'scripts', 'generate_terrain.py')
    print('[INFO] Preparing terrain (the first time it downloads the map of the area)...', flush=True)
    # The progress goes to stderr (the console); stdout is the directory of the model
    result = subprocess.run(
        ['python3', script_path, user_config], stdout=subprocess.PIPE, text=True)
    if result.returncode != 0:
        raise RuntimeError('Could not generate the terrain, see the error above')
    return result.stdout.strip().splitlines()[-1]


def build_world_file(template_path, latitude, longitude, elevation, ground_uri):
    """
    Builds a world file from a template, substituting in the given parameters.
    Automatically calculates and replaces magnetic field based on location.
    """
    with open(template_path, 'r') as file:
        sdf_content = file.read()

    if '$(ground_uri)' not in sdf_content and not ground_uri.startswith('model://'):
        print(f'[WARNING] {template_path} has its own ground: terrain:=true is ignored')
    sdf_content = sdf_content.replace('$(ground_uri)', ground_uri)

    # Replace geographic coordinates
    sdf_content = sdf_content.replace('$(latitude)', str(latitude))
    sdf_content = sdf_content.replace('$(longitude)', str(longitude))
    sdf_content = sdf_content.replace('$(elevation)', str(elevation))
    sdf_content = sdf_content.replace('$(ocean_z)', f'{-float(elevation) - 0.1:.2f}')

    # Calculate magnetic field for this location using the script
    magnetic_field_str = calculate_magnetic_field_for_location(latitude, longitude, elevation)

    # Replace magnetic field in template
    # Look for pattern: <magnetic_field>...</magnetic_field>
    sdf_content = re.sub(
        r'<magnetic_field>[^<]*</magnetic_field>(\s*<!--[^>]*-->)?',
        f'<magnetic_field>{magnetic_field_str}</magnetic_field>  <!-- Auto-calculated for lat={latitude:.4f}, lon={longitude:.4f} -->',
        sdf_content
    )

    print(f"[INFO] World file configured:")
    print(f"  - Location: {latitude:.4f}°N, {longitude:.4f}°E, {elevation}m")
    print(f"  - Magnetic field: {magnetic_field_str}")

    # Write to a temporary file
    temp_world_file = tempfile.NamedTemporaryFile(delete=False, suffix='.sdf', mode='w')
    temp_world_file.write(sdf_content)
    temp_world_file.close()

    return temp_world_file.name


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gz_log_level", default_value="msg",
                              description="Log level for Gazebo Options: [dbg, msg, warn, error]"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="Run Gazebo in headless mode (no GUI). Options: [true, false]"),
        DeclareLaunchArgument("autostart", default_value="true",
                              description="Start Gazebo automatically. Options: [true, false]"),
        DeclareLaunchArgument("user_config", default_value="",
                              description="Path to a user config"),
        DeclareLaunchArgument("world_template", default_value="template.sdf",
                              description="World template under world/ used when the config has an origin "
                                          "(e.g. template_obstacles.sdf for the wall arena)"),
        DeclareLaunchArgument("terrain", default_value="false",
                              description="Use the real relief and satellite image of the area instead of "
                                          "flat grass. Needs network the first time. Options: [true, false]"),
        OpaqueFunction(function=launch_setup)
    ])