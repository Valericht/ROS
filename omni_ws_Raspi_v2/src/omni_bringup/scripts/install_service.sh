#!/usr/bin/env bash
# R-R15: pasang service systemd. Pakai: sudo scripts/install_service.sh [user] [jalur_ws]
set -euo pipefail
U="${1:-omni}"; WS="${2:-/home/$U/omni_ws}"
sed -e "s|^User=.*|User=$U|" -e "s|/home/omni/omni_ws|$WS|g" "$(dirname "$0")/../systemd/omni-robot.service" > /etc/systemd/system/omni-robot.service
systemctl daemon-reload
systemctl enable omni-robot.service
echo "Terpasang. Mulai: systemctl start omni-robot ; log: journalctl -u omni-robot -f"
