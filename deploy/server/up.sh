#!/bin/bash
# Writes .env and fleetd.yaml from server.yaml, then starts (or updates) zenohd and fleetd.
# sudo ./up.sh   (root for docker unless the user is in the docker group)
set -euo pipefail
cd "$(dirname "$0")"
python3 - <<'PY'
import yaml

c = yaml.safe_load(open('server.yaml'))
p = c['ports']
with open('.env', 'w') as f:
    f.write('# Written by up.sh from server.yaml.\n')
    f.write(f"TCP_PORT={p['tcp']}\nUDP_PORT={p['udp']}\nLOCAL_PORT={p['local']}\n")
    f.write(f"FLEETD_CONFIG=./fleetd.yaml\nDATA_DIR={c['data_dir']}\n")
fleetd = {
    'connect': [f"tcp/127.0.0.1:{p['local']}"],
    'data_dir': '/data',
    'history_seconds': c['history_seconds'],
    'vehicles': c['vehicles'],
}
with open('fleetd.yaml', 'w') as f:
    f.write('# Written by up.sh from server.yaml.\n')
    yaml.safe_dump(fleetd, f, sort_keys=False)
PY
docker compose up -d --build
