import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('dpcbf_controller'), 'config', 'experiment.yaml')
    log_directory = os.environ.get('DPCBF_LOG_DIRECTORY', os.path.expanduser('~/colcon_ws/dpcbf_runs'))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        DeclareLaunchArgument('obstacle_count', default_value='12'),
        DeclareLaunchArgument('goal_count', default_value='6'),
        DeclareLaunchArgument('minimum_mission_duration', default_value='75.0'),
        DeclareLaunchArgument('seed', default_value='7'),
        DeclareLaunchArgument('vehicle_namespace', default_value='/px4_201'),
        DeclareLaunchArgument('log_directory', default_value=log_directory),
        Node(package='dpcbf_controller', executable='controller', name='dpcbf_controller', output='screen',
             additional_env={
                 'OPENBLAS_NUM_THREADS': os.environ.get('OPENBLAS_NUM_THREADS', '1'),
                 'OMP_NUM_THREADS': os.environ.get('OMP_NUM_THREADS', '1'),
                 'JAX_PLATFORM_NAME': os.environ.get('JAX_PLATFORM_NAME', 'cpu'),
                 'XLA_FLAGS': os.environ.get(
                     'XLA_FLAGS', '--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1'),
             },
             parameters=[LaunchConfiguration('config'), {
                 'obstacle_count': ParameterValue(LaunchConfiguration('obstacle_count'), value_type=int),
                 'goal_count': ParameterValue(LaunchConfiguration('goal_count'), value_type=int),
                 'minimum_mission_duration': ParameterValue(LaunchConfiguration('minimum_mission_duration'), value_type=float),
                 'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
                 'vehicle_namespace': LaunchConfiguration('vehicle_namespace'),
                 'log_directory': LaunchConfiguration('log_directory'),
             }]),
    ])
