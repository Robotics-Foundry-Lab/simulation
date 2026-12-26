"""Start the robot's unmodified feature manager for the simulation (docker/sim.sh up starts it).

Its features.yml is adapted: only what runs here, under the names of these containers, and without compose
folders, so that nothing can be started or stopped. Maps are saved in results/maps.
"""

import os
from pathlib import Path
import sys

import yaml

REPO = Path('/robot_ws/feature_manager/src/feature_manager')
STATE = Path('/simulation/results/feature_manager')
MAPS = Path('/simulation/results/maps')
CONTAINERS = {'motor_control': 'motor-control', 'transformations': 'transformations',
              'joy_to_twist': 'joy_to_twist', 'navigation': os.environ['NAV_CONTAINER']}

with open(REPO / 'config' / 'features.yml', encoding='utf-8') as f:
    config = yaml.safe_load(f)
config['workspace_root'] = '/robot_ws'
config['viewer'].update(bridge_url=f'ws://{{host}}:{os.environ.get("FOXGLOVE_PORT", "8765")}',
                        maps_folder=str(MAPS), slam_maps_folder=str(MAPS))
features = {}
for name, container in CONTAINERS.items():
    feature = config['features'][name]
    # A folder without docker-compose.yml: start and stop end with an error message
    feature.update(container=container, autostart=False, folder='simulation/docker/not_controlled_here')
    feature.pop('options', None)
    feature['requires'] = [r for r in feature.get('requires', []) if r in CONTAINERS]
    feature['description'] = 'SIMULATION, started and stopped by docker/sim.sh. ' + feature['description']
    features[name] = feature
config['features'] = features

for folder in (STATE, MAPS):
    folder.mkdir(parents=True, exist_ok=True)
path = STATE / 'features.yml'
path.write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding='utf-8')

sys.path.insert(0, str(REPO))
from feature_manager.main import main  # noqa: E402

main(['--config', str(path), '--web-dir', str(REPO / 'web'), '--state-file', str(STATE / 'state.json'),
      '--port', '8081', '--no-autostart', '--no-terminal'])
