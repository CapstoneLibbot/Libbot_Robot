#!/usr/bin/env bash
set -euo pipefail

if [[ "$(uname -s)" != "Linux" ]]; then
  echo "Run this configuration script on the Raspberry Pi." >&2
  exit 1
fi

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo -- "$0" "$@"
fi

environment_file="/etc/libot/imx500-camera.env"
service_name="libot-imx500-camera.service"
camera_python="/usr/local/lib/libot/imx500-venv/bin/python"
keep_existing_key=0
case "${1:-}" in
  "") ;;
  --keep-existing-key) keep_existing_key=1 ;;
  *) echo "Usage: $0 [--keep-existing-key]" >&2; exit 2 ;;
esac

if [[ ! -f "${environment_file}" ]]; then
  echo "${environment_file} is missing. Install the IMX500 camera service first." >&2
  exit 1
fi
if [[ ! -x "${camera_python}" ]]; then
  echo "${camera_python} is missing. Install the IMX500 camera service first." >&2
  exit 1
fi

"${camera_python}" -m pip install --disable-pip-version-check \
  "inference-sdk>=1.8.6,<2" \
  "pycocotools>=2.0.7"

if ((keep_existing_key)); then
  if ! grep -q '^ROBOFLOW_API_KEY=.' "${environment_file}"; then
    echo "No existing ROBOFLOW_API_KEY was found; run without --keep-existing-key." >&2
    exit 1
  fi
else
  read -r -s -p "Roboflow API key: " roboflow_api_key
  printf '\n'
  if [[ -z "${roboflow_api_key}" || "${roboflow_api_key}" == *$'\n'* ]]; then
    echo "A single-line Roboflow API key is required." >&2
    exit 1
  fi
fi

temporary_file="$(mktemp /etc/libot/imx500-camera.env.XXXXXX)"
trap 'rm -f "${temporary_file}"' EXIT
while IFS= read -r line || [[ -n "${line}" ]]; do
  case "${line}" in
    ROBOFLOW_API_KEY=*)
      if ((keep_existing_key)); then printf '%s\n' "${line}" >> "${temporary_file}"; fi
      continue
      ;;
    ROBOFLOW_API_URL=*|ROBOFLOW_WORKSPACE=*|ROBOFLOW_WORKFLOW_ID=*|ROBOFLOW_CLASS=*) continue ;;
  esac
  printf '%s\n' "${line}" >> "${temporary_file}"
done < "${environment_file}"

if ((!keep_existing_key)); then
  printf 'ROBOFLOW_API_KEY=%s\n' "${roboflow_api_key}" >> "${temporary_file}"
  unset roboflow_api_key
fi
cat >> "${temporary_file}" <<'EOF'
ROBOFLOW_API_URL=https://serverless.roboflow.com
ROBOFLOW_WORKSPACE=ok-ok-ziiym
ROBOFLOW_WORKFLOW_ID=libot
ROBOFLOW_CLASS="cardboard box"
EOF
chmod 0600 "${temporary_file}"
chown root:root "${temporary_file}"
mv "${temporary_file}" "${environment_file}"
trap - EXIT

systemctl restart "${service_name}"
systemctl --no-pager --full status "${service_name}"
