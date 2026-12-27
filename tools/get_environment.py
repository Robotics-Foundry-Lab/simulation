"""Download one of NVIDIA's ready-made environments for sim/worlds.py (about 0.1 to 1.1 GB, can be resumed).

    python tools/get_environment.py Office --accept-license [--to FOLDER]

They have an extra license (own use, unmodified, no passing on), so they stay out of this repository.
FOLDER: ISAAC_ASSETS in docker/.env, else assets/generated/isaac.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import html
import os
from pathlib import Path
import re
import sys
import urllib.parse
import urllib.request

SERVER = 'https://omniverse-content-production.s3-us-west-2.amazonaws.com/'
PREFIX = 'Assets/Isaac/6.2/Isaac/Environments/'
LICENSE = 'environment-supplement-LICENSE.txt'
# Used by the environments but outside of their folders
SHARED = {'Office': ['Skies/Clear/sunflowers_4k.hdr'], 'Hospital': ['Skies/Cloudy/abandoned_parking_4k.hdr']}


def files(prefix):
    """(key, size) of everything on the server that starts with prefix."""
    query = {'list-type': 2, 'prefix': prefix}
    while True:
        with urllib.request.urlopen(SERVER + '?' + urllib.parse.urlencode(query), timeout=30) as answer:
            page = answer.read().decode()
        for key, size in re.findall(r'<Key>(.*?)</Key>.*?<Size>(\d+)</Size>', page):
            yield html.unescape(key), int(size)
        more = re.search(r'<NextContinuationToken>(.*?)<', page)
        if not more:
            return
        query['continuation-token'] = html.unescape(more[1])


def fetch(folder, key, size):
    """'' or what went wrong."""
    parts = key[len(PREFIX):].split('/')
    if key.endswith('/') or '..' in parts:
        return ''
    path = folder.joinpath(*parts)
    if path.exists() and path.stat().st_size == size:
        return ''
    path.parent.mkdir(parents=True, exist_ok=True)
    problem = ''
    for _ in range(4):
        try:
            with urllib.request.urlopen(SERVER + urllib.parse.quote(key), timeout=60) as answer:
                data = answer.read()
            if len(data) == size:
                part = path.with_name(path.name + '.part')
                part.write_bytes(data)
                part.replace(path)
                return ''
            problem = 'incomplete'
        except OSError as exc:
            problem = str(exc)
    return f'{key}: {problem}'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('name', help='Office, Hospital, Simple_Warehouse, Digital_Twin_Warehouse, Simple_Room, ...')
    p.add_argument('--accept-license', action='store_true')
    p.add_argument('--to', type=Path, default=os.environ.get('ISAAC_ASSETS') or
                   Path(__file__).resolve().parent.parent / 'assets' / 'generated' / 'isaac')
    args = p.parse_args()
    if not args.accept_license:
        sys.exit(f'Read {SERVER}{PREFIX}{LICENSE}\nand if you agree add --accept-license.')
    name = args.name.strip('/')
    own = list(files(PREFIX + name + '/'))
    if not own:
        sys.exit(f'There is no environment {args.name}')
    wanted = own + [f for prefix in (LICENSE, *SHARED.get(name, [])) for f in files(PREFIX + prefix)]
    print(f'{len(wanted)} files, {sum(size for _, size in wanted) / 1e6:.0f} MB to {args.to}', flush=True)
    with ThreadPoolExecutor(16) as pool:
        problems = [r for r in pool.map(lambda f: fetch(args.to, *f), wanted) if r]
    if problems:
        sys.exit('\n'.join(problems[:10]) + f'\n{len(problems)} files are missing, start it again')
    print('Complete')


if __name__ == '__main__':
    main()
