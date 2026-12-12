"""Self-check of the AP -> normal Wi-Fi switch with a fake nmcli (runs on any PC):  python test_wifi_control.py"""

import wifi_control as wc


class FakeNM:
    """Just enough NetworkManager: one AP profile, one saved home profile, scans that start empty."""

    def __init__(self, home_in_range=True):
        self.active, self.scans, self.home_in_range = wc.AP_CON, 0, home_in_range
        self.calls = []

    def __call__(self, *args, timeout=20):
        self.calls.append(args)
        a = list(args)
        if a[:5] == ["-t", "-f", "GENERAL.CONNECTION,IP4.ADDRESS", "device", "show"]:
            ip = "10.42.0.1/24" if self.active == wc.AP_CON else "192.168.0.164/24" if self.active else ""
            return 0, f"GENERAL.CONNECTION:{self.active}\nIP4.ADDRESS[1]:{ip}" if self.active else "GENERAL.CONNECTION:"
        if a[:4] == ["-t", "-f", "NAME,TYPE", "con"]:
            return 0, f"{wc.AP_CON}:802-11-wireless\nnetplan-wlan0-MakerStation:802-11-wireless\nlo:loopback"
        if a[:4] == ["-t", "-f", "NAME", "con"]:
            return 0, f"{wc.AP_CON}\nnetplan-wlan0-MakerStation\nlo"
        if a[:2] == ["-g", "802-11-wireless.ssid"]:
            return 0, "ElepDroneCam" if a[-1] == wc.AP_CON else "MakerStation"
        if a[:4] == ["-t", "-f", "SSID", "device"]:
            self.scans += 1                                  # the first scan after the AP stops finds nothing
            return 0, "MakerStation\nNeighbour" if self.home_in_range and self.scans > 1 else ""
        if a[:2] == ["con", "down"]:
            self.active = ""
            return 0, ""
        if a[:2] == ["con", "up"]:
            if a[2] == wc.AP_CON or self.home_in_range:
                self.active = a[2]
                return 0, "Connection successfully activated"
            return 4, "Error: no network with SSID 'MakerStation' found."
        return 0, ""


wc.time.sleep = lambda s: None
logs = []

# 1. home network in range, but the first scan is empty (the bug): it must still connect
nm = FakeNM()
wc.nmcli = nm
wc.switch_network("client", logs.append)
assert nm.active == "netplan-wlan0-MakerStation", (nm.active, logs)
assert any("normal Wi-Fi: MakerStation at 192.168.0.164" in x for x in logs), logs
assert ("device", "connect", wc.IFACE) not in nm.calls                     # no more blind 'device connect'

# 2. home network out of range: the access point comes back, and the page is told why
logs.clear()
wc.FALLBACK_S = 0.05
nm = FakeNM(home_in_range=False)
wc.nmcli = nm
wc.switch_network("client", logs.append)
assert nm.active == wc.AP_CON, (nm.active, logs)
assert any("none of the saved networks is in range" in x for x in logs), logs
assert any("starting the access point again" in x for x in logs), logs
print("ok")
