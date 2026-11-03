#!/usr/bin/env bash
# Re-runnable setup of bonq-autonomy on the Pi 5 (after bonq-vision's setup_pi.sh, which already
# enables UART0 on GPIO14/15 for the flight controller and adds the user to `dialout`).
#   cd ~/bonq-autonomy && ./scripts/setup_pi.sh [missions/<mission>.yaml]
# Builds the venv, installs the bonq-auto CLI and the systemd unit (installed, not enabled).
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
VENV="$REPO/.venv"
MISSION="${1:-$REPO/missions/mission.yaml}"

echo "== python venv"
if [ ! -d "$VENV" ]; then
    python3 -m venv --system-site-packages "$VENV"   # picks up apt's python3-yaml
fi
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q -e "$REPO[dev]"
sudo ln -sf "$VENV/bin/bonq-auto" /usr/local/bin/bonq-auto

echo "== systemd unit (installed, not enabled) - mission: $MISSION"
sed "s#@REPO@#$REPO#g; s#@USER@#$USER#g; s#@MISSION@#$MISSION#g" "$REPO/systemd/bonq-autonomy.service" \
    | sudo tee /etc/systemd/system/bonq-autonomy.service >/dev/null
sudo systemctl daemon-reload

echo "== git: allow pushes from the laptop to update this checkout"
git -C "$REPO" config receive.denyCurrentBranch updateInstead

ls -l /dev/ttyAMA0 || echo "!! /dev/ttyAMA0 missing: run bonq-vision/scripts/setup_pi.sh and reboot"
"$VENV/bin/python" -c "import pymavlink, yaml; print('pymavlink', pymavlink.__version__, '| pyyaml', yaml.__version__)"
echo "done. Bring-up check with the FC wired: bonq-auto mav"
