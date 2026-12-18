#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 2 ]]; then
  echo "Usage: $0 <path-to-device.json> <user@robot-host> [systemd-service-name]"
  echo "Example: $0 ./device.json pi@192.168.1.50 libot-robot.service"
  exit 1
fi

DEVICE_JSON="$1"
TARGET_HOST="$2"
SERVICE_NAME="${3:-libot-robot.service}"

if [[ ! -f "${DEVICE_JSON}" ]]; then
  echo "Error: file '${DEVICE_JSON}' not found." >&2
  exit 1
fi

python3 - "${DEVICE_JSON}" <<'PY'
import json, sys
path = sys.argv[1]
with open(path, "r", encoding="utf-8") as f:
    data = json.load(f)
required = ["robot_id", "serial_number", "mqtt_secret", "broker_host", "api_base_url"]
missing = [k for k in required if not data.get(k)]
if missing:
    raise SystemExit(f"Invalid device.json: missing required fields: {', '.join(missing)}")
print(f"Validated device.json for robot_id={data['robot_id']} serial={data['serial_number']}")
PY

REMOTE_TMP="/tmp/libot_device_$(date +%s).json"
scp "${DEVICE_JSON}" "${TARGET_HOST}:${REMOTE_TMP}"

ssh -t "${TARGET_HOST}" "
  set -euo pipefail
  sudo mkdir -p /etc/libot
  sudo mv '${REMOTE_TMP}' /etc/libot/device.json
  sudo chown root:root /etc/libot/device.json
  sudo chmod 600 /etc/libot/device.json
  if systemctl list-unit-files | grep -q '^${SERVICE_NAME}'; then
    sudo systemctl restart '${SERVICE_NAME}'
    sudo systemctl status --no-pager '${SERVICE_NAME}' || true
  else
    echo 'Note: systemd unit ${SERVICE_NAME} not found; restart robot_app manually.'
  fi
"

echo "Provisioning completed for ${TARGET_HOST}."
