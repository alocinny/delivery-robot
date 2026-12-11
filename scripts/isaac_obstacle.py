#!/usr/bin/env python3
"""Insert or clear the existing test barrier in an Isaac platform session."""
import argparse
import json
import math
from pathlib import Path
import tempfile
import time
import uuid


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path, help='Pasta da sessão iniciada com -SomentePlataforma')
    parser.add_argument('command', choices=('block', 'reset_block'))
    parser.add_argument('--ahead', type=float, default=3.0, help='Distância à frente, em metros')
    parser.add_argument('--side', type=float, default=0.0, help='Deslocamento lateral, em metros')
    parser.add_argument('--yaw', type=float, default=0.0, help='Rotação relativa, em graus')
    args = parser.parse_args()
    if not (args.run / 'footprint.json').is_file():
        parser.error('Sessão Isaac em modo plataforma ainda indisponível')
    if not all(math.isfinite(value) for value in (args.ahead, args.side, args.yaw)):
        parser.error('Informe medidas finitas')

    command_id = uuid.uuid4().hex
    request = {'id': command_id, 'op': args.command,
               'placement': [args.ahead, args.side, math.radians(args.yaw)]}
    with tempfile.NamedTemporaryFile(mode='w', dir=args.run, delete=False) as staged:
        json.dump(request, staged)
    Path(staged.name).replace(args.run / 'request.json')
    deadline = time.monotonic() + 10.0
    reply_file = args.run / 'reply.json'
    while time.monotonic() < deadline:
        if reply_file.is_file():
            result = json.loads(reply_file.read_text())
            if result.get('id') == command_id:
                print(json.dumps(result))
                return 0 if result.get('ok') else 1
        time.sleep(0.05)
    parser.exit(1, 'Isaac não confirmou a mudança. Confira o log antes de repetir.\n')


if __name__ == '__main__':
    raise SystemExit(main())
