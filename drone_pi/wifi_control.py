"""
Switch the Pi's Wi-Fi between its own access point (ElepDroneCam, made by setup_ap.sh) and the normal saved Wi-Fi,
from a web page, without sudo. Needs the NetworkManager polkit rule that install_mission_service.sh (or
install_stream_service.sh) installs. Used by balloon_mission.py's page and cam_stream.py.

Safety: after switching to normal Wi-Fi, if the Pi is not connected to a network within FALLBACK_S (e.g. out in
the field), the access point comes back by itself, so the page can always be reached again.
"""

import subprocess
import threading
import time

AP_CON = "drone-ap"            # NetworkManager profile made by setup_ap.sh
IFACE = "wlan0"
FALLBACK_S = 90                # back to AP if normal Wi-Fi doesn't connect within this time


def nmcli(*args, timeout=20):
    try:
        p = subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as e:      # no NetworkManager here (e.g. a Windows test PC)
        return 1, str(e)
    return p.returncode, (p.stdout + p.stderr).strip()


def ap_ssid():
    code, out = nmcli("-g", "802-11-wireless.ssid", "con", "show", AP_CON)
    return out if code == 0 else ""


def network_state():
    """{'mode': 'ap' | 'client' | 'none', 'ssid', 'ip', 'ap_profile': bool}"""
    _, out = nmcli("-t", "-f", "GENERAL.CONNECTION,IP4.ADDRESS", "device", "show", IFACE)
    info = dict(line.split(":", 1) for line in out.splitlines() if ":" in line)
    con = info.get("GENERAL.CONNECTION", "")
    ip = next((v.split("/")[0] for k, v in info.items() if k.startswith("IP4.ADDRESS")), "")
    _, profiles = nmcli("-t", "-f", "NAME", "con", "show")
    has_ap = AP_CON in profiles.splitlines()
    if con == AP_CON:
        ssid, mode = ap_ssid(), "ap"
    else:
        code, ssid = nmcli("-g", "802-11-wireless.ssid", "con", "show", con) if con else (1, "")
        ssid, mode = (ssid if code == 0 and ssid else con), ("client" if con else "none")
    return {"mode": mode, "ssid": ssid, "ip": ip, "ap_profile": has_ap}


def client_profiles():
    """Saved Wi-Fi client profiles (not the access point) -> [(profile name, SSID)]."""
    _, out = nmcli("-t", "-f", "NAME,TYPE", "con", "show")
    names = [l.rsplit(":", 1)[0].replace("\\:", ":") for l in out.splitlines() if l.endswith(":802-11-wireless")]
    pairs = []
    for name in names:
        if name == AP_CON:
            continue
        code, ssid = nmcli("-g", "802-11-wireless.ssid", "con", "show", name)
        if code == 0 and ssid:
            pairs.append((name, ssid))
    return pairs


def visible_ssids():
    """Wait for a fresh scan (an access point does not scan, so the list is empty or stale right after it stops)."""
    _, out = nmcli("-t", "-f", "SSID", "device", "wifi", "list", "--rescan", "yes", timeout=30)
    return {l.replace("\\:", ":") for l in out.splitlines() if l}


def switch_network(mode, log):
    """Runs in a thread, a moment after the HTTP reply, because the viewer's connection drops."""
    time.sleep(1.5)
    if mode == "ap":
        nmcli("con", "modify", AP_CON, "connection.autoconnect", "yes")
        code, out = nmcli("con", "up", AP_CON, timeout=40)
        log("access point on" if code == 0 else f"access point failed: {out}")     # success text is a long D-Bus path
        return
    nmcli("con", "modify", AP_CON, "connection.autoconnect", "no")
    nmcli("con", "down", AP_CON)
    saved = client_profiles()
    if not saved:
        log("no saved Wi-Fi network on the Pi: add one with nmcli or raspi-config; keeping the access point")
        nmcli("con", "modify", AP_CON, "connection.autoconnect", "yes")
        nmcli("con", "up", AP_CON, timeout=40)
        return
    log("access point off, looking for: " + ", ".join(ssid for _, ssid in saved))
    t_end, said = time.time() + FALLBACK_S, set()
    while time.time() < t_end:
        st = network_state()
        if st["mode"] == "client" and st["ip"]:
            log(f"normal Wi-Fi: {st['ssid']} at {st['ip']}")
            return
        seen = visible_ssids()
        in_range = [(n, ssid) for n, ssid in saved if ssid in seen]
        if not in_range and "none" not in said:
            log("none of the saved networks is in range yet (" + ", ".join(ssid for _, ssid in saved) + ")")
            said.add("none")
        for name, ssid in in_range:              # connect by name: 'device connect' fails on an empty scan list
            code, out = nmcli("con", "up", name, timeout=40)
            if code == 0:
                break
            if ssid not in said:
                log(f"could not join {ssid}: {out.splitlines()[-1] if out else 'no reason given'}")
                said.add(ssid)
        time.sleep(2)
    log(f"no Wi-Fi network after {FALLBACK_S} s: starting the access point again")
    nmcli("con", "modify", AP_CON, "connection.autoconnect", "yes")
    nmcli("con", "up", AP_CON, timeout=40)


def request_switch(mode, log):
    """Check and start a switch to 'ap' or 'client'. -> (http code, message)."""
    if mode not in ("ap", "client"):
        return 400, "mode must be 'ap' or 'client'"
    code, out = nmcli("general", "permissions")
    needed = [l for l in out.splitlines() if "network-control" in l or "settings.modify.system" in l]
    if code != 0 or not needed or any(l.split()[-1] != "yes" for l in needed):
        return 403, "no permission to change Wi-Fi: run install_mission_service.sh once (it installs the network rule)"
    if mode == "ap" and not network_state()["ap_profile"]:
        return 409, "no access point profile yet: run sudo bash setup_ap.sh once"
    threading.Thread(target=switch_network, args=(mode, log), daemon=True).start()
    if mode == "ap":
        return 200, f"switching to the access point '{ap_ssid() or 'ElepDroneCam'}': join it and open http://10.42.0.1:8000"
    return 200, (f"switching to normal Wi-Fi: join the same network and open the Pi's address on port 8000. "
                 f"If no saved Wi-Fi is in range, the access point comes back after {FALLBACK_S} s.")
