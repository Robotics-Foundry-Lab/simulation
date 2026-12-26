"""Start sim_adapter with the numbers of config/sensors.yaml (SIM_ROOT = this repository)."""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.join(os.environ.get('SIM_ROOT', '/simulation'), 'sim'))
import simconfig  # noqa: E402


def adapter_parameters(cfg: dict) -> dict:
    lidar, tof, cam, rates = cfg['lidar'], cfg['tof'], cfg['camera'], cfg['rates']

    def info(name, profile=''):
        k = simconfig.intrinsics(cfg, name, profile)
        return [float(k[key]) for key in ('width', 'height', 'fx', 'fy', 'cx', 'cy')]

    params = {'use_sim_time': True, 'noise_seed': cfg['noise_seed'], 'camera': cam['prefix'],
              'gyro_rate': float(rates['gyro']), 'accel_every': rates['physics'] // rates['accel'],
              'baseline': cam['baseline'],
              'color_transform': [float(v) for v in cam['color_translation'] + cam['color_quaternion_xyzw']],
              'imu_translation': cam['imu_translation'],
              'infra1_info': info('infra'), 'infra2_info': info('infra'), 'depth_info': info('infra'),
              # The navigation chooses one of them while the simulator runs
              'color_profiles': list(cam['color_profiles'])}
    params.update({f'color_info.{p}': info('color', p) for p in cam['color_profiles']})
    params.update({f'lidar.{k}': lidar[k] for k in
                   ('frame', 'rays', 'near', 'far', 'dropout', 'noise_limits', 'noise_std')})
    params.update({f'lidar.{k}': v for k, v in lidar['message'].items()})
    params.update({f'tof.{k}': v for k, v in tof.items()})
    params.update({f'depth.{k}': v for k, v in cam['depth'].items()})
    params.update({f'imu.{k}': v for k, v in cfg['imu'].items()})
    return params


def setup(context):
    cfg = simconfig.load_config(LaunchConfiguration('profile').perform(context))
    nodes = [Node(package='sim_adapter', executable='sim_adapter', output='screen',
                  parameters=[adapter_parameters(cfg)])]
    if LaunchConfiguration('scan_mask_standin').perform(context).lower() == 'true':
        low, high = cfg['lidar']['mask_deg']
        nodes.append(Node(package='sim_adapter', executable='scan_mask_standin', output='screen',
                          parameters=[{'use_sim_time': True, 'from_deg': low, 'to_deg': high}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=os.environ.get('SIM_PROFILE', 'base')),
        DeclareLaunchArgument('scan_mask_standin', default_value='true',
                              description="false as soon as the robot's own scan_mask runs"),
        OpaqueFunction(function=setup),
    ])
