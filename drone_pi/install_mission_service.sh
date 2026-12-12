#!/usr/bin/env bash
# Run the balloon mission on every boot (systemd service "balloon-mission").
#
#   bash install_mission_service.sh             # asks for your password once (sudo)
#   bash install_mission_service.sh --remove
#   bash install_mission_service.sh --car       # the car-following mission (car_mission.py) instead
#
# The mission waits on the ground until the pilot arms (LOITER) and flips the mode switch to GUIDED.
# It never arms by itself. The camera-only service (cam-stream) is disabled, because only one program can use
# the camera: the mission serves the same kind of page itself, on port 8000.
# Logs: journalctl -u balloon-mission -f     Flight records: ~/flights/<date_time>.csv and .mp4
set -euo pipefail

DIR=$(cd "$(dirname "$0")" && pwd)
USER_NAME=$(id -un)
UNIT=/etc/systemd/system/balloon-mission.service
PY="$HOME/yolo/bin/python"

MISSION=balloon_mission.py
WHAT=Balloon
if [ "${1:-}" = "--car" ]; then      # same service name, so only one mission ever owns the camera
    MISSION=car_mission.py
    WHAT=Car
    shift
    [ -d "$DIR/car_ncnn_model" ] || { echo "missing $DIR/car_ncnn_model: copy it from ObjectTracker (train_car.py)"; exit 1; }
fi

if [ "${1:-}" = "--remove" ]; then
    sudo systemctl disable --now balloon-mission 2>/dev/null || true
    sudo rm -f "$UNIT"
    sudo systemctl daemon-reload
    echo "balloon-mission service removed (re-enable the camera page with: bash install_stream_service.sh --ai)"
    exit 0
fi

[ -x "$PY" ] || { echo "missing $PY: create the venv first (README step 3)"; exit 1; }
[ -e /dev/ttyAMA0 ] || echo "warning: /dev/ttyAMA0 not found - enable the UART (README step 2) and reboot"
id -nG | grep -qw dialout || { sudo usermod -aG dialout "$USER_NAME"; echo "added $USER_NAME to dialout (serial port access)"; }

sudo systemctl disable --now cam-stream 2>/dev/null || true

# lets the page switch Wi-Fi (access point <-> normal) without sudo; same rule as install_stream_service.sh
sudo tee /etc/polkit-1/rules.d/50-cam-stream-network.rules > /dev/null <<EOF
// Lets $USER_NAME switch the Pi's Wi-Fi between access point and normal mode from the drone's web page.
polkit.addRule(function (action, subject) {
    if (subject.user == "$USER_NAME" && [
            "org.freedesktop.NetworkManager.network-control",
            "org.freedesktop.NetworkManager.settings.modify.system",
            "org.freedesktop.NetworkManager.wifi.share.protected",
            "org.freedesktop.NetworkManager.wifi.share.open",
            "org.freedesktop.NetworkManager.enable-disable-wifi"].indexOf(action.id) >= 0) {
        return polkit.Result.YES;
    }
});
EOF

sudo tee "$UNIT" > /dev/null <<EOF
[Unit]
Description=$WHAT-following mission (starts when the pilot selects GUIDED)
After=network-online.target
Wants=network-online.target

[Service]
User=$USER_NAME
WorkingDirectory=$DIR
ExecStart=$PY $DIR/$MISSION --source picam --connect /dev/ttyAMA0,921600 --rc-start --headless --web 8000 --log-dir $HOME/flights --record auto $*
Restart=always
RestartSec=3
# Ctrl+C-style stop so the flight log and video are closed properly
KillSignal=SIGINT
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable balloon-mission
sudo systemctl restart balloon-mission
sleep 8
systemctl --no-pager --lines=8 status balloon-mission || true
echo
echo "Installed. Status page: http://$(hostname -I | awk '{print $1}'):8000  (on the access point: http://10.42.0.1:8000)"
