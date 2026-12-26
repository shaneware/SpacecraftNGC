"""
python -m spacecraft_ngc.web [--port 8080] [--host 127.0.0.1] [--hosted] [--no-browser]
python -m spacecraft_ngc.web record [--force]      record the guided tours' runs
"""

import argparse
import sys


def main(argv=None) -> int:
    sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    p = argparse.ArgumentParser(prog='python -m spacecraft_ngc.web', description='The SpacecraftNGC web GUI.')
    p.add_argument('command', nargs='?', default='serve', choices=('serve', 'record'))
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--host', default='127.0.0.1', help='0.0.0.0 to serve other machines (the Docker image does)')
    p.add_argument('--hosted', action='store_true',
                   help='public demo: per-visitor limits, no C++ target, campaigns capped')
    p.add_argument('--no-browser', action='store_true', help='do not open a browser tab')
    p.add_argument('--force', action='store_true', help='record: fly every recipe again')
    a = p.parse_args(argv)
    if a.command == 'record':
        from ..app.recordings import record
        from ..app.tours import all_recipes
        print('Recording the tours\' runs:')
        record(all_recipes(), force=a.force)
        return 0
    from .app import serve
    serve(port=a.port, host=a.host, hosted=a.hosted, show=not a.no_browser)
    return 0


if __name__ == '__main__':
    sys.exit(main())
