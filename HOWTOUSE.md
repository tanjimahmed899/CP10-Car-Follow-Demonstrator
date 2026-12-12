# Car-following hexacopter (elephant-follow demonstrator): how to use

A Raspberry Pi 5 on the drone looks **straight down** with its camera, finds the car with a trained YOLO model, tracks it, and
tells the Pixhawk (ArduPilot, GUIDED mode) how to move so the drone stays **1.2–1.8 m (4–6 ft) above the car**. The toy car
stands in for an elephant; the code is the same pipeline the elephant drone will use.

- **The safety pilot is always in charge:** the mission only flies while the RC mode switch is on GUIDED. Any other mode and the
  program sends nothing.
- **Phone page:** live camera with the detection, what the drone will do, an event log, and a LAND button.

What the drone does in GUIDED:
1. **Take-off:** climbs to the set height (1.5 m by default).
2. **Search:** hovers until the car is seen in 3 frames in a row.
3. **Follow:** stays over the car, holds height, never turns (no yaw). Top speed 1.2 m/s.
4. **Car lost:** hovers after 0.4 s; lands if the car is still missing after 20 s.
5. **Height guard:** below 1.0 m or above 2.2 m it stops moving sideways and corrects the height first.

> **Safety first.** Experimental software. Fly only in an open area, props off for every bench test, a safety pilot with a thumb
> on the mode switch for the whole flight, nobody under the drone. Drive the car slowly (under 1 m/s): at 1.5 m the camera sees
> only about 2 × 1 m of ground.

---

## 1. What is in this folder

```
Client_CarFollow/
├── HOWTOUSE.md                 this guide
├── sample_output/
│   └── Test1_detected.mp4      the model on a test flight video (H.264, plays everywhere)
├── drone_pi/                   copy this whole folder to the Raspberry Pi
│   ├── car_mission.py          THE MISSION: camera -> detection + tracking -> ground offset -> state machine -> Pixhawk
│   ├── car_page.py             the phone page (layout)
│   ├── car_ncnn_model/         the trained car detector (YOLO11n, NCNN for the Pi; best.pt = PyTorch weights)
│   ├── detect_video.py         run the detector + tracker on a video file and save an annotated copy (PC or Pi)
│   ├── drone_vision.py, pi_detect.py   camera sources and the camera model
│   ├── balloon_mission.py      shared helper (camera watchdog) used by car_mission.py
│   ├── mav_vehicle.py          MAVLink link to the Pixhawk (and a simulated drone for tests)
│   ├── web_status.py           web server for the phone page
│   ├── wifi_control.py         switch between the drone's own Wi-Fi and a normal network
│   ├── install_mission_service.sh   start the mission on every boot
│   ├── setup_ap.sh             make the Pi its own Wi-Fi network (ElepDroneCam) for the field
│   ├── fc_params.py            back up / apply Pixhawk parameters from the Pi
│   ├── check_pixhawk_link.py   test the Pi <-> Pixhawk wiring
│   ├── test_car_mission.py, test_wifi_control.py   logic tests, run on any PC, no hardware
│   └── *.parm                  copies of the Pixhawk files below
└── pixhawk/
    ├── pi_link_and_mode.parm   TELEM2 at 921600 (MAVLink 2) and mode-switch slot 6 = GUIDED
    ├── car_field_safety.parm   RC-loss/EKF failsafes = LAND, crash check, fence 20 m radius / 4 m high
    └── bench_no_gps.parm       fence OFF so the Pixhawk arms indoors without GPS (bench only, props off)
```

## 2. How the detection and tracking works

| Step | What happens |
|---|---|
| Camera | Pi Camera Module 3, 1280×720, facing down, **top of the picture = nose of the drone** |
| Detector | YOLO11n trained on one class, `car`, input 416 px, NCNN on the Pi CPU (about 34 FPS for the model, 26 FPS for the whole loop) |
| Tracker | ByteTrack keeps the same ID on the same car from frame to frame |
| Box check | A box covering more than 25 % of the picture, or touching 3 picture edges, is ignored (not a car seen from 4–6 ft) |
| Ground offset | Pixel position -> metres forward/right of the drone, using the height and the drone's roll/pitch from the Pixhawk |
| Control | velocity = 0.8 × offset + 0.9 × the car's own speed, capped at 1.2 m/s; 0.10 m dead band; yaw 0 |
| Output | MAVLink velocity command in the body frame, every frame, GUIDED mode. If the program stops, ArduPilot stops the drone (GUID_TIMEOUT). |

**Try the detector on a video (any PC):**
```bash
pip install ultralytics ncnn lap imageio-ffmpeg
python drone_pi/detect_video.py my_video.mp4          # -> my_video_detected.mp4 (H.264)
```
Green box = car the drone would follow (with track ID and trail). Grey box = rejected by the box check. White cross = the drone.

The model was trained on indoor tile floors and works on the outdoor test video, but it can still mark a grass/tile edge as a car
now and then. Before real flights, record a few minutes over the flying area (with and without the car) and retrain with those
frames added; ask us for the training scripts.

## 3. Hardware

| Part | Notes |
|---|---|
| Hexacopter, X layout | ArduPilot ArduCopter on a Pixhawk (frame type 13 used in testing) |
| Raspberry Pi 5 (4 or 8 GB) | Powered from its **own 5 V / 5 A BEC** off the flight battery |
| Raspberry Pi Camera Module 3 | **Pointing straight down**, top edge of the picture towards the nose, on vibration damping |
| GPS + compass | Needed: GUIDED mode and the fence require a position fix |
| RC transmitter + receiver | Mode switch on channel 5; position 6 = GUIDED |

**Wiring**

| From | To |
|---|---|
| Pi GPIO14 / TX (pin 8) | Pixhawk TELEM2 **RX** |
| Pi GPIO15 / RX (pin 10) | Pixhawk TELEM2 **TX** |
| Pi GND (pin 6) | TELEM2 GND (**do not** connect TELEM2's 5 V to the Pi) |
| Camera ribbon | Pi CAM/DISP port, firmly seated, away from motor and ESC wires |

## 4. Set up the Raspberry Pi (once, with internet)

Raspberry Pi OS 64-bit (Bookworm or Trixie), SSH enabled in Raspberry Pi Imager.

```bash
sudo apt update && sudo apt install -y python3-picamera2 python3-opencv python3-venv
python3 -m venv --system-site-packages ~/yolo
~/yolo/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/yolo/bin/pip install ultralytics ncnn lap pymavlink pyserial
~/yolo/bin/python -c "import ultralytics, ncnn, lap, pymavlink, picamera2, cv2; print('ok')"
```
(The first `pip` line installs the CPU-only PyTorch; without it pip downloads a 600 MB GPU build.)

**Copy the files** (from your PC; replace `<user>` and `<pi-ip>`):
```powershell
scp -r drone_pi <user>@<pi-ip>:~/CarFollow
```

**Enable the serial port to the Pixhawk**, then reboot:
```bash
sudo raspi-config nonint do_serial_cons 1      # no login shell on the serial port
sudo raspi-config nonint do_serial_hw 0        # serial hardware on
echo "dtparam=uart0=on" | sudo tee -a /boot/firmware/config.txt
sudo reboot
```
After the reboot `ls -l /dev/ttyAMA0` must show the port, and `rpicam-hello --list-cameras` must list `imx708`.

**Run the logic tests** (no hardware needed; both must print `ok`):
```bash
cd ~/CarFollow && ~/yolo/bin/python test_car_mission.py && ~/yolo/bin/python test_wifi_control.py
```

## 5. Set up the Pixhawk (props OFF)

1. **Do the normal ArduPilot setup first** in Mission Planner: frame (hexa X), accelerometer, compass (outdoors), radio, ESC
   calibration, motor test (order and spin directions).
2. **Link and mode switch** (from the Pi; it saves a full backup of all parameters to `~/fc_backup_<date>.parm` first):
   ```bash
   cd ~/CarFollow
   ~/yolo/bin/python fc_params.py --port /dev/ttyAMA0,57600 apply pi_link_and_mode.parm --reboot
   ~/yolo/bin/python check_pixhawk_link.py            # must say LINK OK at 921600
   ```
   Or load the same values in Mission Planner: CONFIG → Full Parameter List → Load from file → Write Params → reboot.
3. **Field safety:**
   ```bash
   ~/yolo/bin/python fc_params.py apply car_field_safety.parm
   ```
4. **Battery failsafe** (not in the files, it depends on your power module and pack): set `BATT_MONITOR` for your power module,
   then `BATT_FS_LOW_ACT 1` / `BATT_FS_CRT_ACT 1` (Land) with thresholds for your pack, e.g. 4S `BATT_LOW_VOLT 14.0`,
   `BATT_CRT_VOLT 13.6`. Without it there is no low-battery protection: time your flights.
5. **Mode switch:** check in Radio Calibration that the GUIDED position sits well inside slot 6 (PWM above 1749 µs) and the
   LOITER position is far from it.

> **Height:** this drone has no lidar, so ArduPilot measures height with the barometer, which drifts by tens of centimetres
> and is disturbed by prop wash close to the ground. A downward lidar or rangefinder is strongly recommended.

## 6. Start the mission on every boot

```bash
cd ~/CarFollow && bash install_mission_service.sh --car
```
It asks for your password once, installs the `balloon-mission` service running `car_mission.py`, lets the page switch Wi-Fi, and
adds you to the `dialout` group. On every boot the mission waits on the ground. **It never arms and never changes mode itself.**

- live log: `journalctl -u balloon-mission -f`
- restart: `sudo systemctl restart balloon-mission`
- remove: `bash install_mission_service.sh --remove`
- flight records: `~/flights/car_<date_time>.csv` and `.mp4`

Phone page: **http://\<pi-ip\>:8000**

## 7. Wi-Fi

**Field (no router):**
```bash
cd ~/CarFollow && sudo bash setup_ap.sh            # asks for a Wi-Fi password (8+ characters)
```
The Pi becomes the network **ElepDroneCam**; join it and open **http://10.42.0.1:8000** (SSH: `ssh <user>@10.42.0.1`).
Do all `apt`/`pip` installs before this: in access point mode the Pi has no internet.

**Save your normal Wi-Fi first** (otherwise the Pi has nothing to go back to and the access point keeps returning):
```bash
sudo nmcli con add type wifi ifname wlan0 con-name home ssid "YOUR_WIFI" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "YOUR_PASSWORD" connection.autoconnect-priority 10
sudo nmcli con modify drone-ap connection.autoconnect-priority -10
```
Then switch with the **Wi-Fi** button on the page (only while disarmed). If no saved network is in range, the access point comes
back by itself. With no known network at boot, the access point starts after about 90 s.

## 8. The phone page

| Part | What it shows / does |
|---|---|
| Header | Mission state, Pixhawk mode, armed, height, link, frame rate |
| Video | Camera with the car box, offset arrow and commanded speed |
| Where the car is | The camera's ground area and the car's offset in metres |
| In GUIDED it will | Plain-language list of what the drone will do if the pilot selects GUIDED now |
| Event log | State changes, car found/lost, mode and arming, warnings, Pixhawk messages (PreArm errors), Wi-Fi; with filters |
| Wi-Fi | Current network; switch access point ↔ normal Wi-Fi (disarmed only) |
| **LAND** | Lands the drone from any state |

## 9. Bench test without GPS (indoors, PROPS OFF)

The geofence needs GPS, so indoors the Pixhawk refuses to arm ("PreArm: Fence requires position"):
```bash
cd ~/CarFollow
sudo systemctl stop balloon-mission                # frees the serial port
~/yolo/bin/python fc_params.py apply bench_no_gps.parm
sudo systemctl start balloon-mission
```
Arm in **STABILIZE** or **ALT_HOLD** (LOITER and GUIDED still need GPS). Hold the drone over the car by hand and check on the page
that the box, the arrow and "In GUIDED it will" make sense. Watch the event log for PreArm messages (e.g. `RC not found` = the
transmitter is off or the receiver is not connected).

**Before any outdoor flight** turn the fence back on the same way with `car_field_safety.parm`.

## 10. Flying

**Before every flight**
- [ ] Open area, at least 20 m clear (fence radius), nobody under the flight path; wind under 5 m/s
- [ ] `car_field_safety.parm` applied (fence ON); battery charged, flight time planned
- [ ] Page open: state **IDLE**, link OK, no PreArm messages, GPS 3D fix
- [ ] RC failsafe tested once with props off (transmitter off → Pixhawk goes to LAND)
- [ ] Mode switch on LOITER; car driver briefed: slow, gentle turns

**Flight**
1. Arm and take off in **LOITER**, climb to about 1.5 m, bring the drone over the car.
2. Switch to **GUIDED** (position 6). The page shows SEARCH, then FOLLOW when the car is seen.
3. Drive the car slowly. The pilot watches the drone; a second person watches the page.
4. **To take over:** switch to LOITER at any time; the program stops sending commands at once. Switching back to GUIDED resumes
   from SEARCH. Or press **LAND** on the page.
5. After landing: disarm and copy `~/flights/car_<date_time>.csv` and `.mp4`.

## 11. Settings (command line of car_mission.py)

Defaults are set in the service; change them by adding options after `--car` when installing:
`bash install_mission_service.sh --car --alt 1.8 --v-max 1.0`

| Option | Default | Meaning |
|---|---|---|
| `--alt` | 1.5 | flight height in m, 1.2–1.85 (4–6 ft) |
| `--v-max` | 1.2 | top horizontal speed, m/s |
| `--lost-land-s` | 20 | land after the car has been lost this long |
| `--conf` | 0.4 | detector confidence threshold |
| `--hfov` | 66 | camera horizontal field of view (Pi Camera 3 standard lens) |
| `--dry-run` | off | decide everything but never command the drone (hand-held tests) |

## 12. Troubleshooting

| Symptom | Fix |
|---|---|
| Page shows `link_ok: false` | Check TX/RX are crossed, GND connected, `SERIAL2_BAUD 921`; run `check_pixhawk_link.py` |
| `PreArm: RC not found` | Transmitter off or receiver not wired/bound |
| `PreArm: Fence requires position` | No GPS fix: go outdoors, or bench mode (section 9) |
| Won't enter GUIDED | No GPS fix / EKF not ready; wait for 3D fix |
| Fast beeping from motors after arming switch | ESCs not calibrated |
| Video won't play on a phone | Use the H.264 output of `detect_video.py` (needs `imageio-ffmpeg`) |
| Access point keeps coming back | No saved normal Wi-Fi: section 7 |
| `install_mission_service.sh` fails with `$'\r'` errors | File got Windows line endings: `sed -i 's/\r$//' *.sh` |
