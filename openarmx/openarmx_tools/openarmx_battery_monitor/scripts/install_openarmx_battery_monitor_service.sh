#!/usr/bin/env bash
set -euo pipefail

SERVICE_NAME="openarmx-battery-monitor.service"
PACKAGE_SHARE_DEFAULT="/home/openarmx/openarmx_ws_1/install/openarmx_battery_monitor/share/openarmx_battery_monitor"
PACKAGE_SHARE="${PACKAGE_SHARE:-${PACKAGE_SHARE_DEFAULT}}"
DEFAULT_ENV_FILE="/etc/default/openarmx-battery-monitor"

SERVICE_SRC="${PACKAGE_SHARE}/systemd/openarmx-battery-monitor.service"
ENV_SRC="${PACKAGE_SHARE}/systemd/openarmx-battery-monitor.env"
SERVICE_DST="/etc/systemd/system/${SERVICE_NAME}"

if [[ ! -f "${SERVICE_SRC}" ]]; then
  echo "Missing file: ${SERVICE_SRC}"
  exit 1
fi

if [[ ! -f "${ENV_SRC}" ]]; then
  echo "Missing file: ${ENV_SRC}"
  exit 1
fi

sudo install -m 0644 "${SERVICE_SRC}" "${SERVICE_DST}"
if [[ ! -f "${DEFAULT_ENV_FILE}" ]]; then
  sudo install -m 0644 "${ENV_SRC}" "${DEFAULT_ENV_FILE}"
  echo "Created ${DEFAULT_ENV_FILE}"
else
  echo "Keep existing ${DEFAULT_ENV_FILE}"
fi

sudo systemctl daemon-reload
sudo systemctl enable --now "${SERVICE_NAME}"
sudo systemctl status "${SERVICE_NAME}" --no-pager -l || true
