#!/usr/bin/env bash
# Re-runnable setup of bonq-autonomy on the Pi 5 (after bonq-vision's setup_pi.sh, which already
# enables UART0 on GPIO14/15 for the flight controller and adds the user to `dialout`).
#   cd ~/bonq-autonomy && ./scripts/setup_pi.sh missions/<mission>.yaml
# Builds the venv, installs the bonq-auto CLI and the systemd unit (installed, not enabled), and
# creates the operator-page token. Re-run it whenever systemd/bonq-autonomy.service or the mission
# path changes: the unit in /etc/systemd/system is a rendered copy, `git pull` doesn't update it.
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
VENV="$REPO/.venv"
if [ $# -lt 1 ]; then
    echo "usage: $0 missions/<mission>.yaml   (the mission the service flies; validate it with bonq-auto check)" >&2
    exit 2
fi
MISSION="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
[ -f "$MISSION" ] || { echo "!! mission file not found: $MISSION" >&2; exit 2; }

echo "== python venv"
if [ ! -d "$VENV" ]; then
    python3 -m venv --system-site-packages "$VENV"   # picks up apt's python3-yaml
fi
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q -e "$REPO[dev]"
sudo ln -sf "$VENV/bin/bonq-auto" /usr/local/bin/bonq-auto

echo "== mission check: $MISSION"
"$VENV/bin/bonq-auto" check "$MISSION" >/dev/null || echo "!! the mission has problems: bonq-auto check $MISSION"

echo "== operator page token (/etc/default/bonq-autonomy)"
if ! sudo test -f /etc/default/bonq-autonomy; then
    TOKEN="$("$VENV/bin/python" -c 'import secrets; print(secrets.token_urlsafe(9))')"
    echo "BONQ_TOKEN=$TOKEN" | sudo tee /etc/default/bonq-autonomy >/dev/null
    sudo chmod 640 /etc/default/bonq-autonomy
    sudo chown "root:$USER" /etc/default/bonq-autonomy
fi
echo "   operator page: http://$(hostname).local:8081/?token=$(sudo sed -n 's/^BONQ_TOKEN=//p' /etc/default/bonq-autonomy)"

echo "== systemd unit (installed, not enabled) - mission: $MISSION"
sed "s#@REPO@#$REPO#g; s#@USER@#$USER#g; s#@MISSION@#$MISSION#g" "$REPO/systemd/bonq-autonomy.service" \
    | sudo tee /etc/systemd/system/bonq-autonomy.service >/dev/null
sudo systemctl daemon-reload
mkdir -p "$REPO/data/flights"

echo "== git: allow pushes from the laptop to update this checkout"
git -C "$REPO" config receive.denyCurrentBranch updateInstead

ls -l /dev/ttyAMA0 || echo "!! /dev/ttyAMA0 missing: run bonq-vision/scripts/setup_pi.sh and reboot"
"$VENV/bin/python" -c "import pymavlink, serial, yaml; print('pymavlink', pymavlink.__version__, '| pyserial', serial.VERSION, '| pyyaml', yaml.__version__)"
echo "done. Bring-up check with the FC wired: bonq-auto mav"
echo "FC parameters: load params/bonq_fc.param in Mission Planner (see the PACK-DEPENDENT notes at its top)."
