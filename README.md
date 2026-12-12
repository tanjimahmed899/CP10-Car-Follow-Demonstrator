# CP10 — Drone-Assisted Wildlife Monitoring

## Car-Follow Demonstrator | Appendix E

![Python](https://img.shields.io/badge/Python-Software-3776AB)
![Raspberry Pi](https://img.shields.io/badge/Raspberry_Pi-5-A22846)
![Pixhawk](https://img.shields.io/badge/Pixhawk-ArduCopter-blue)
![YOLO11n](https://img.shields.io/badge/YOLO11n-Detection-orange)
![MAVLink](https://img.shields.io/badge/MAVLink-2-009688)
![Status](https://img.shields.io/badge/Status-Research_Prototype-yellow)

## 1. Project Overview

This repository contains the original source code,
trained detector assets, deployment configurations,
software self-tests and supporting documentation
associated with Appendix E of the CP10 capstone project.

The car-follow demonstrator uses an orange toy car
as a controlled substitute for a wild elephant.

## 2. System Architecture

- S550 hexacopter platform
- Raspberry Pi 5 (8 GB)
- Raspberry Pi Camera Module 3
- Pixhawk 2.4.8 with ArduCopter
- YOLO11n NCNN object detection
- ByteTrack target tracking
- Attitude-compensated ground-offset estimation
- Proportional and velocity feed-forward control
- Seven-state mission controller
- MAVLink 2 communication
- Browser-based operator monitoring

## 3. Repository Structure

| Directory / File | Description |
|---|---|
| drone_pi/ | Original onboard mission software |
| drone_pi/car_ncnn_model/ | Trained detector and NCNN assets |
| pixhawk/ | Flight controller parameter profiles |
| sample_output/ | Sample detection output video |
| archives/ | Original supplied ZIP archives |
| HOWTOUSE.md | Original deployment documentation |
| SHA256SUMS | File integrity verification |
| .gitattributes | Original file-content preservation |

## 4. Validation Status

| Component | Status |
|---|---|
| Hexacopter prototype | Assembled |
| Car-follow software | Implemented |
| Software self-tests | Passed |
| Controller simulation | Documented |
| Raspberry Pi detector | Reported bench-tested |
| Outdoor closed-loop flight | Not validated |
| ESP32 event-triggered wake-up | Proposed |
| Operational elephant following | Not demonstrated |

## 5. Known Limitations

- Outdoor closed-loop flight remains unverified.
- Battery monitoring and low-battery failsafe are unconfigured.
- No installed downward-facing lidar is reported.
- No dedicated obstacle avoidance is implemented.
- Car-detector training data are limited to indoor conditions.
- Negative training examples are insufficient.
- Low-altitude camera field of view is limited.
- Physical flight endurance remains unmeasured.
- The proposed ESP32 wake-up subsystem is not implemented.
- Integrated onboard wildlife forecasting is not demonstrated.
- The local HTTP operator interface lacks application-level authentication.

## 6. Source Code Integrity

The supplied original source files are preserved without
modification to their algorithms, parameters, comments,
indentation or program logic.

The original ZIP archives are retained as supplementary
electronic assets.

To verify file integrity:

    sha256sum -c SHA256SUMS

## 7. Software Provenance

The original car-follow demonstrator software and
associated technical documentation were supplied
under the MakerStation name.

This repository serves as the electronic source-code
appendix of the CP10 capstone project.

The inclusion of supplied software does not imply
independent authorship of every software component.

Original copyright and applicable licensing conditions
remain in effect.

## 8. Reproducibility Boundary

The repository contains the supplied car-follow
deployment package and its original software self-tests.

The separate extended engineering simulation and
wildlife trajectory forecasting research packages
are not included in this repository.

## 9. Safety Notice

This project is an engineering and research prototype,
not a flight-certified autonomous system.

Bench-only flight controller parameter profiles must
not be treated as approved outdoor flight configurations.

Further hardware validation, safety verification and
appropriate authorization are required before field use.

## 10. Academic Reference

CP10 Capstone Project
Drone-Assisted Wildlife Monitoring

Appendix E — Original Source Code of the Car-Follow Demonstrator

December 2026

---
Preserved for academic documentation, traceability
and engineering reproducibility.
