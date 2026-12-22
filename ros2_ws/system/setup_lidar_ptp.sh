#!/usr/bin/env bash
set -euo pipefail

# Configure hardware IEEE 1588 PTP Grandmaster on the dedicated MID-360 Ethernet
# NIC (Intel I226-V enp86s0 with /dev/ptp0) so both MID-360 sensors lock to
# sub-millisecond hardware timestamps and aligned 100 ms frame boundaries.
#
# Usage: sudo bash ros2_ws/system/setup_lidar_ptp.sh [NIC]

NIC="${1:-enp86s0}"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONF_SRC="${SCRIPT_DIR}/ptp4l-mid360.conf"
CONF_DST="/etc/linuxptp/ptp4l-mid360.conf"

if [ "$(id -u)" -ne 0 ]; then
  echo "Run with sudo: sudo bash $0 ${NIC}" >&2
  exit 1
fi

if [ ! -d "/sys/class/net/${NIC}/device/ptp" ]; then
  echo "Error: NIC ${NIC} does not expose a hardware PTP clock (/sys/class/net/${NIC}/device/ptp)." >&2
  exit 2
fi

if ! command -v ptp4l >/dev/null 2>&1 || ! command -v phc2sys >/dev/null 2>&1; then
  echo ">>> Installing linuxptp..."
  apt-get update
  apt-get install -y linuxptp
fi

install -d -m 0755 /etc/linuxptp
install -m 0644 "${CONF_SRC}" "${CONF_DST}"

cat >/etc/systemd/system/nyush-mid360-ptp4l.service <<EOF
[Unit]
Description=NYUSH MID-360 Hardware PTP Grandmaster (${NIC})
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
ExecStart=/usr/sbin/ptp4l -i ${NIC} -f ${CONF_DST} -m
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

cat >/etc/systemd/system/nyush-mid360-phc2sys.service <<EOF
[Unit]
Description=NYUSH MID-360 Sync NIC PHC (${NIC}) from System Clock
After=nyush-mid360-ptp4l.service
Requires=nyush-mid360-ptp4l.service

[Service]
Type=simple
ExecStart=/usr/sbin/phc2sys -s CLOCK_REALTIME -c ${NIC} -O 0 -w -m
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable --now nyush-mid360-ptp4l.service nyush-mid360-phc2sys.service
echo ">>> PTP Grandmaster enabled on ${NIC}. Verify with:"
echo "    systemctl status nyush-mid360-ptp4l nyush-mid360-phc2sys"
