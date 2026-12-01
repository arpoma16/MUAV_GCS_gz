#!/usr/bin/env python3

import os
import yaml
import subprocess
import time
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory


class StartupSpawner(Node):
    def __init__(self):
        super().__init__('startup_spawner')

        # Declare parameters
        self.declare_parameter('config_file', '')

        # Get config file path
        config_file = self.get_parameter('config_file').get_parameter_value().string_value

        # Use default if empty
        if config_file == "":
            config_file = os.path.join(
                get_package_share_directory('muav_gcs_gz'),
                'config',
                'scene.yaml'
            )

        self.get_logger().info(f'Loading configuration from: {config_file}')

        # Load configuration
        with open(config_file, 'r') as file:
            self.config_data = yaml.safe_load(file)

        # Get models directory
        self.models_dir = os.path.join(
            get_package_share_directory('muav_gcs_gz'),
            'models'
        )

        # Wait a bit for Gazebo to be fully ready
        time.sleep(2)

        # Spawn entities from config
        self.spawn_entities()

    def model_exists(self, model_name):
        """True if <model_name>/model.sdf exists in this package's models dir or in any
        directory of GZ_SIM_RESOURCE_PATH (the same places model:// is resolved from)."""
        search_dirs = [self.models_dir]
        search_dirs += [d for d in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if d]
        return any(
            os.path.isfile(os.path.join(d, model_name, 'model.sdf'))
            for d in search_dirs
        )

    def spawn_entities(self):
        """Spawn all entities defined in the configuration file.

        Scene entry format:
            <name>: {type: object, model: <gazebo model name>, pose: {xyz: [...], rpy: [...]}}
        Drones (type: drone) are spawned by the launch file, not here.
        """

        for entity_name, entity_data in self.config_data.items():
            # Skip non-dict entries (like 'origin', which is a list)
            if not isinstance(entity_data, dict):
                continue

            entity_type = entity_data.get('type')

            # Skip drones - they are spawned by the launch file
            if entity_type == 'drone':
                continue

            if entity_type != 'object':
                self.get_logger().warn(
                    f"{entity_name}: unknown type '{entity_type}' (expected 'object' or 'drone'), skipping")
                continue

            model_name = entity_data.get('model')
            if not model_name:
                self.get_logger().error(f"{entity_name}: type 'object' requires a 'model' field, skipping")
                continue

            if not self.model_exists(model_name):
                self.get_logger().error(
                    f"{entity_name}: model '{model_name}' not found in {self.models_dir} "
                    f"nor in GZ_SIM_RESOURCE_PATH, skipping")
                continue

            pose = entity_data.get('pose', {})

            # Get pose data
            xyz = pose.get('xyz', [0, 0, 0])
            rpy = pose.get('rpy', [0, 0, 0])

            # Spawn the entity
            self.spawn_entity_with_include(entity_name, model_name, xyz, rpy)

    def spawn_entity(self, entity_name, model_name, xyz, rpy):
        """Spawn a single entity in Gazebo using ros_gz_sim create"""

        model_path = os.path.join(self.models_dir, model_name, 'model.sdf')

        # Check if model file exists
        if not os.path.exists(model_path):
            self.get_logger().error(f'Model file not found: {model_path}')
            return

        # Read the SDF file
        with open(model_path, 'r') as file:
            sdf_content = file.read()

        # Build the spawn command using ros2 run ros_gz_sim create
        self.get_logger().info(f'Spawning {entity_name} ({model_name}) at {xyz}')

        # Use ros2 run ros_gz_sim create
        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-name', entity_name,
            '-file', model_path,
            '-x', str(xyz[0]),
            '-y', str(xyz[1]),
            '-z', str(xyz[2]),
            '-R', str(rpy[0]),
            '-P', str(rpy[1]),
            '-Y', str(rpy[2]),
            '-world', 'default'
        ]

        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            if result.returncode == 0:
                self.get_logger().info(f'Successfully spawned: {entity_name}')
            else:
                self.get_logger().error(f'Failed to spawn {entity_name}: {result.stderr}')
        except subprocess.TimeoutExpired:
            self.get_logger().error(f'Timeout spawning {entity_name}')
        except Exception as e:
            self.get_logger().error(f'Error spawning {entity_name}: {str(e)}')

    def spawn_entity_with_include(self, entity_name, model_name, xyz, rpy):
        """Spawn a single entity using <include> with model URI

        This method uses the model:// URI scheme which requires GZ_SIM_RESOURCE_PATH
        to be properly configured to find the models directory.

        Advantages:
        - More efficient (doesn't read entire SDF file)
        - Better Gazebo practice
        - Allows model caching and resource sharing
        """

        self.get_logger().info(f'Spawning {entity_name} ({model_name}) at {xyz} using <include>')

        # Create SDF with include directive - pose must be inside <include>
        sdf_string = f"""<?xml version="1.0" ?>
        <sdf version="1.6">
            <model name="{entity_name}">
                <include>
                    <uri>model://{model_name}</uri>
                    <pose>{xyz[0]} {xyz[1]} {xyz[2]} {rpy[0]} {rpy[1]} {rpy[2]}</pose>
                </include>
            </model>
        </sdf>"""

        # Use ros2 run ros_gz_sim create with -string parameter
        cmd = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-string', sdf_string,
            '-world', 'default'
        ]

        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            if result.returncode == 0:
                self.get_logger().info(f'Successfully spawned: {entity_name}')
            else:
                self.get_logger().error(f'Failed to spawn {entity_name}: {result.stderr}')
        except subprocess.TimeoutExpired:
            self.get_logger().error(f'Timeout spawning {entity_name}')
        except Exception as e:
            self.get_logger().error(f'Error spawning {entity_name}: {str(e)}')


def main(args=None):
    rclpy.init(args=args)

    spawner = StartupSpawner()

    spawner.get_logger().info('Startup spawning complete')

    spawner.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
