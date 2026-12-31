"""Start the robot's unmodified feature manager for the simulation (docker/sim.sh up starts it).

Its features.yml is adapted: only what runs here, under the names of these containers. On the robot it calls
`docker compose` in the folders of the features, which would start the real ones. Here it can only start, stop
and recreate the containers that docker/sim.sh has created, all in ROS domain 42. Maps, recordings and 3D
models are saved in results/.
"""

import os
from pathlib import Path
import sys

import docker
import yaml

REPO = Path('/robot_ws/feature_manager/src/feature_manager')
RESULTS = Path('/simulation/results')
STATE = RESULTS / 'feature_manager'
PROJECT = 'roberta-sim'
NAVIGATION = os.environ['NAV_CONTAINER']
CONTAINERS = {'motor_control': 'motor-control', 'transformations': 'transformations',
              'joy_to_twist': 'joy_to_twist', 'navigation': NAVIGATION,
              'env_reconstruction': 'env_reconstruction', 'frontier_exploration': 'frontier_exploration'}


def navigation_options(options):
    """Those that work with this navigation and the simulated cameras."""
    if NAVIGATION == 'navigation-lite':
        # It always has Nav2, without the switch for it
        return {'NAV_PLANNER': {k: v for k, v in options['NAV_PLANNER'].items() if k != 'visible_if'}}
    with open(f'/simulation/config/profiles/{os.environ["SIM_PROFILE"]}.yaml', encoding='utf-8') as f:
        sensors = yaml.safe_load(f)['sensors']
    needs = {'USE_VSLAM': 'infra', 'USE_NVBLOX': 'depth', 'COLOR_PROFILE': 'color'}
    return {k: v for k, v in options.items() if needs.get(k) in (None, *sensors)}


def adapted_config():
    with open(REPO / 'config' / 'features.yml', encoding='utf-8') as f:
        config = yaml.safe_load(f)
    config['workspace_root'] = '/robot_ws'
    maps = str(RESULTS / 'maps')
    config['viewer'].update(bridge_url=f'ws://{{host}}:{os.environ.get("FOXGLOVE_PORT", "8765")}',
                            maps_folder=maps, slam_maps_folder=maps)
    config['reconstruction'].update(recordings_folder=str(RESULTS / 'recordings'),
                                    models_folder=str(RESULTS / 'models'))
    features = {}
    for name, container in CONTAINERS.items():
        feature = config['features'][name]
        feature.update(container=container, autostart=False, description='SIMULATION. ' + feature['description'])
        feature['requires'] = [r for r in feature.get('requires', []) if r in CONTAINERS]
        if name == 'transformations':
            feature['options'].pop('CAMERA_MODEL', None)    # the simulated camera is always the D435i
        if name == 'navigation':
            feature['options'] = navigation_options(feature['options'])
        features[name] = feature
    config['features'] = features
    return config


def compose(controller, feature, *args, env=None):
    """Instead of FeatureController._compose: up -d, stop or restart of a container of the simulation."""
    client = controller.client
    try:
        container = client.containers.get(feature.container)
    except docker.errors.NotFound:
        raise RuntimeError(f'There is no container {feature.container}. Start the simulation again: docker/sim.sh up')
    attrs = container.attrs
    config, host = attrs['Config'], attrs['HostConfig']
    if config['Labels'].get('com.docker.compose.project') != PROJECT:
        raise RuntimeError(f'{feature.container} does not belong to the simulation')
    grace = config.get('StopTimeout') or 10
    if args[0] == 'stop':
        container.stop(timeout=grace)
    elif args[0] == 'restart':
        container.restart(timeout=grace)
    else:
        old = dict(item.split('=', 1) for item in config['Env'])
        new = {**old, **(env or {})}
        if new != old:                  # like compose: another option needs a new container
            container.stop(timeout=grace)
            container.remove()
            body = {**config, 'Env': [f'{k}={v}' for k, v in new.items()], 'HostConfig': host}
            api = client.api
            created = api._result(api._post_json(api._url('/containers/create'), data=body,
                                                 params={'name': feature.container}), json=True)
            container = client.containers.get(created['Id'])
        container.start()


def main():
    for folder in (STATE, *(RESULTS / n for n in ('maps', 'recordings', 'models'))):
        folder.mkdir(parents=True, exist_ok=True)
    path = STATE / 'features.yml'
    path.write_text(yaml.safe_dump(adapted_config(), sort_keys=False, allow_unicode=True), encoding='utf-8')
    sys.path.insert(0, str(REPO))
    from feature_manager import controller, main as feature_manager
    controller.FeatureController._compose = compose
    feature_manager.main(['--config', str(path), '--web-dir', str(REPO / 'web'), '--port', '8081',
                          '--state-file', str(STATE / 'state.json'), '--no-autostart', '--no-terminal'])


if __name__ == '__main__':
    main()
