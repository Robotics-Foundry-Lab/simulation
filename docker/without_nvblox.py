"""Take the layers that need nvblox out of the installed copy of nav2_nvblox.yaml (not the repository's).

What remains is the robot's configuration with the ToF layer, for navigation-lite (docker/sim.sh --nav tof).
"""

import sys

import yaml

GONE = {'nvblox_layer', 'low_obstacle_layer'}


def clean(node):
    if isinstance(node, dict):
        return {k: [p for p in v if p not in GONE] if k == 'plugins' else clean(v)
                for k, v in node.items() if k not in GONE}
    return node


path = sys.argv[1]
with open(path) as f:
    config = clean(yaml.safe_load(f))
with open(path, 'w') as f:
    yaml.safe_dump(config, f, sort_keys=False)
for name in ('local_costmap', 'global_costmap'):
    print(name, config[name][name]['ros__parameters']['plugins'])
