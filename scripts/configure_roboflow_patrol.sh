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
if [[ ! -f "${environment_file}" ]]; then
  echo "${environment_file} is missing. Install the IMX500 camera service first." >&2
  exit 1
fi

read -r -s -p "Roboflow API key: " roboflow_api_key
printf '\n'
if [[ -z "${roboflow_api_key}" || "${roboflow_api_key}" == *$'\n'* ]]; then
  echo "A single-line Roboflow API key is required." >&2
  exit 1
fi

temporary_file="$(mktemp /etc/libot/imx500-camera.env.XXXXXX)"
trap 'rm -f "${temporary_file}"' EXIT
while IFS= read -r line || [[ -n "${line}" ]]; do
  case "${line}" in
    ROBOFLOW_API_KEY=*|ROBOFLOW_API_URL=*|ROBOFLOW_WORKSPACE=*|ROBOFLOW_WORKFLOW_ID=*|ROBOFLOW_CLASS=*) continue ;;
  esac
  printf '%s\n' "${line}" >> "${temporary_file}"
done < "${environment_file}"

cat >> "${temporary_file}" <<EOF
ROBOFLOW_API_KEY=${roboflow_api_key}
ROBOFLOW_API_URL=https://serverless.roboflow.com
ROBOFLOW_WORKSPACE=ok-ok-ziiym
ROBOFLOW_WORKFLOW_ID=libot
ROBOFLOW_CLASS="cardboard box"
EOF
unset roboflow_api_key
chmod 0600 "${temporary_file}"
chown root:root "${temporary_file}"
mv "${temporary_file}" "${environment_file}"
trap - EXIT

systemctl restart "${service_name}"
systemctl --no-pager --full status "${service_name}"
