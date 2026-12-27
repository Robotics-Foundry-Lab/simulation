#!/usr/bin/env python3
"""Offers the recordings to the page of env_reconstruction/host on another PC, which downloads them like from the robot:
enter ADDRESS_OF_THIS_PC:8080 there as robot. Read only, without the simulation; Ctrl+C stops it.

    python tools/share_recordings.py [--host 127.0.0.1] [--port 8080]
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import shutil
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1] / 'results' / 'recordings'
FILES = '/api/reconstruction/recordings/'


def recordings():
    """Name -> what the page wants to know, only of complete recordings."""
    out = {}
    for folder in sorted(ROOT.iterdir()) if ROOT.is_dir() else []:
        meta = folder / 'bag' / 'metadata.yaml'
        if not meta.is_file():
            continue
        info = folder / 'recording.json'
        started = json.loads(info.read_text(encoding='utf-8')).get('started') if info.is_file() else None
        duration = re.search(r'duration:\s*nanoseconds:\s*(\d+)', meta.read_text(encoding='utf-8'))
        files = [{'path': f.relative_to(folder).as_posix(), 'size': f.stat().st_size}
                 for f in sorted(folder.rglob('*')) if f.is_file()]
        out[folder.name] = {'id': folder.name, 'state': 'complete', 'started': started, 'files': files,
                            'duration': int(duration[1]) / 1e9 if duration else None,
                            'size': sum(f['size'] for f in files)}
    return out


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = unquote(urlsplit(self.path).path)
        if path == '/api/reconstruction':
            body = json.dumps({'recordings': list(recordings().values()), 'models': []}).encode()
            self.start(len(body), 'application/json')
            self.wfile.write(body)
            return
        name, _, file = path[len(FILES):].partition('/files/') if path.startswith(FILES) else ('', '', '')
        # Only files of the list, so nothing else on this PC can be asked for
        if file not in [f['path'] for f in recordings().get(name, {'files': []})['files']]:
            self.send_error(404)
            return
        with open(ROOT / name / file, 'rb') as f:
            self.start((ROOT / name / file).stat().st_size, 'application/octet-stream')
            shutil.copyfileobj(f, self.wfile, 1 << 20)

    def start(self, size, kind):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(size))
        self.end_headers()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    print(f'{len(recordings())} recordings in {ROOT}, port {args.port}', flush=True)
    try:
        ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
