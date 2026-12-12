#!/usr/bin/env bash
# Turn the Pi 5's Wi-Fi into an access point (Raspberry Pi OS Bookworm / NetworkManager).
#
#   sudo bash setup_ap.sh                          # SSID ElepDroneCam, asks for a password
#   sudo bash setup_ap.sh -s ElepDroneCam -p 'secret123' -c BD -b a     # 5 GHz (-n sets the channel)
#   sudo bash setup_ap.sh --undo                   # back to the normal Wi-Fi client
#
# Phone/laptop: join the SSID, then the Pi is at 10.42.0.1 (DHCP is built in).
# The access point starts by itself on every boot until --undo.
#
# NOTE: if you are logged in over Wi-Fi (not Ethernet), this SSH session drops when the AP starts.
# Reconnect by joining the new Wi-Fi network and running:  ssh <user>@10.42.0.1
set -euo pipefail

CON=drone-ap
SSID=ElepDroneCam
PASS=""
COUNTRY=BD        # Wi-Fi regulatory country (2 letters); sets the legal channels and power
BAND=bg           # bg = 2.4 GHz (longer range, every phone); a = 5 GHz (faster, shorter range)
CHANNEL=""
IFACE=wlan0

usage() { sed -n '2,12p' "$0"; exit 1; }

if [ "${1:-}" = "--undo" ]; then
    nmcli con down "$CON" 2>/dev/null || true
    nmcli con modify "$CON" connection.autoconnect no 2>/dev/null || true
    nmcli device wifi rescan 2>/dev/null || true
    nmcli device connect "$IFACE" || true
    echo "Access point off. The Pi reconnects to its saved Wi-Fi network(s)."
    exit 0
fi

while getopts "s:p:c:b:n:" opt; do
    case $opt in
        s) SSID=$OPTARG ;;
        p) PASS=$OPTARG ;;
        c) COUNTRY=$OPTARG ;;
        b) BAND=$OPTARG ;;
        n) CHANNEL=$OPTARG ;;
        *) usage ;;
    esac
done

[ "$(id -u)" -eq 0 ] || { echo "run with sudo"; exit 1; }
command -v nmcli >/dev/null || { echo "NetworkManager (nmcli) not found: this needs Raspberry Pi OS Bookworm or newer"; exit 1; }
if [ -z "$PASS" ]; then
    read -r -s -p "Password for Wi-Fi '$SSID' (8+ characters): " PASS; echo
fi
[ ${#PASS} -ge 8 ] || { echo "the password must be at least 8 characters"; exit 1; }
case $BAND in
    bg) CHANNEL=${CHANNEL:-6} ;;
    a)  CHANNEL=${CHANNEL:-36} ;;
    *)  echo "-b must be bg or a"; exit 1 ;;
esac

raspi-config nonint do_wifi_country "$COUNTRY"
rfkill unblock wifi || true

nmcli con delete "$CON" >/dev/null 2>&1 || true
nmcli con add type wifi ifname "$IFACE" con-name "$CON" ssid "$SSID" \
    802-11-wireless.mode ap 802-11-wireless.band "$BAND" 802-11-wireless.channel "$CHANNEL" \
    802-11-wireless.powersave 2 \
    wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.psk "$PASS" \
    ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled \
    connection.autoconnect yes connection.autoconnect-priority 100 >/dev/null

echo "Starting access point '$SSID' on $IFACE (band $BAND, channel $CHANNEL, country $COUNTRY)..."
echo "If this SSH session is over Wi-Fi it will now drop: join '$SSID' and ssh to 10.42.0.1"
sleep 1
nmcli con up "$CON"
echo
nmcli -f GENERAL.STATE,IP4.ADDRESS device show "$IFACE"
echo "Done. Join '$SSID' and open http://10.42.0.1:8000"
