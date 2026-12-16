<h1 align="center">Portable Hip Exoskeleton — Hybrid-Oscillator Walking Assistance</h1>

<p align="center">
  Embedded firmware for a portable hip exoskeleton that estimates gait phase in real time
  and delivers <b>no-delay hip flexion/extension assistance</b> during everyday walking.
</p>

<p align="center">
  <a href="https://doi.org/10.1108/IR-02-2021-0038"><img src="https://img.shields.io/badge/Paper-Industrial%20Robot%202021-1f6feb" alt="Paper"></a>
  <img src="https://img.shields.io/badge/MCU-STM32F103-03234B?logo=stmicroelectronics" alt="STM32F103">
  <img src="https://img.shields.io/badge/language-C-555555?logo=c" alt="C">
  <img src="https://img.shields.io/badge/bus-CAN%20%7C%20UART-orange" alt="CAN | UART">
</p>

<p align="center">
  <img src="docs/exoskeleton.jpg" width="480" alt="Hip exoskeleton illustration">
</p>

## Demo videos

<table>
  <tr>
    <td width="33%"><video src="https://github.com/user-attachments/assets/7f5660f8-96cb-4438-88d9-6d96de838a20" controls muted></video></td>
    <td width="33%"><video src="https://github.com/user-attachments/assets/46c0d5ee-49f5-4f54-b6a2-c4490c0ca2f8" controls muted></video></td>
    <td width="33%"><video src="https://github.com/user-attachments/assets/d4eda3dc-a19f-447b-ab03-9312fcf21cb6" controls muted></video></td>
  </tr>
</table>

## Highlights

- **Hybrid oscillators (HOs)** — combines *adaptive oscillators* (AOs) with a *phase-portrait oscillator* and switches between them depending on how well the AOs predict the hip angle. Handles irregular gait: frequent start/stop and rapid speed changes.
- **Delay compensation** — in AO mode the gait phase is predicted ahead of time (200 ms by default), cancelling the sensing-to-actuation delay. Published experiments show smoother human–robot interaction force and lower interaction-force peaks.
- **Fully embedded** — runs on a single STM32F103 with two thigh IMUs and two hip motors; no PC in the loop.
- **Validated in treadmill and free-walking experiments**, published in *Industrial Robot* (2021).

## System overview

<p align="center">
  <img src="docs/system-overview.png" width="340" alt="System overview: IMUs, filtering, AO/PO phase estimation, mode switch, assistive current, motors">
</p>

Every control cycle (50 ms), for each leg:

1. Read hip angle θ and angular velocity ω from the thigh IMU and smooth them.
2. Detect the hip-extension peak to estimate the current gait period.
3. Compute the gait phase φ with either:
   - **AO mode**: adaptive oscillators learn the periodic hip trajectory and *predict* the phase ahead, compensating delay; or
   - **PO mode**: phase portrait φ = atan2(ω, θ), which reacts instantly to non-periodic motion such as starting, stopping and speed changes.
4. Switch modes depending on whether the AO prediction error stays within a threshold (`switch_task` in `Core/1-Func/AO.c`).
5. Send the assistive current command `I = K · sin(φ)` to each hip motor over CAN.

Standing still is detected from low angle and velocity and forces PO mode.

## Hardware

| Component | Interface | |
|---|---|---|
| Brushless motor + ODrive driver on each hip joint | CAN1, 250 kbit/s | <img src="readme.assets/image-20210819205816978.png" width="120"> <img src="readme.assets/image-20210819205839169.png" width="120"> |
| IMU on each thigh (angle + angular velocity) | UART4, UART5 | <img src="readme.assets/image-20210819205759538.png" width="105"> |
| Force-sensitive resistor for human–robot interaction force | ADC1 | <img src="readme.assets/image-20210819212916782.png" width="105"> |
| STM32F103 controller, custom PCB | — | <img src="readme.assets/image-20210819212850589.png" width="120"> |
| 24 V battery and back-worn frame | — | <img src="readme.assets/image-20210819210211251.png" width="120"> |

## Repository structure

```text
Core/
├── 0-Conf/   peripheral configuration (CAN, UART, ADC, timers, GPIO)
├── 1-Func/   algorithms and device drivers
│   ├── AO.c        adaptive oscillators, phase prediction, AO/PO mode switching
│   ├── PO.c        phase-portrait phase estimation
│   ├── Odrive.c    ODrive CAN protocol (current / velocity / position control)
│   ├── FSR.c       interaction-force sensing
│   └── win.c       sliding-window filtering and peak detection
├── 2-Task/   debug output (J-Link ITM)
└── Src/main.c  control loop
Keil/         Keil MDK project (rct6.uvprojx)
assistive_exso.ioc   STM32CubeMX configuration
```

## Build & run

1. Open `Keil/rct6.uvprojx` in Keil MDK-ARM (or regenerate from `assistive_exso.ioc` with STM32CubeMX).
2. Set the ODrive CAN node IDs in `Core/Src/main.c` (`CANID_lefthip_odriver`, `CANID_righthip_odriver`).
3. Build and flash through J-Link / SWD.
4. Monitor angles, phase and assistive current in real time with **SEGGER J-Scope** (variables prefixed `debug_`).

Key parameters in `Core/Src/main.c` and `Core/1-Func/AO.c`:

| Parameter | Meaning | Default |
|---|---|---|
| `PERIOD` | control period | 50 ms |
| `PREDICT_TIME` | AO phase-prediction horizon, in control periods | 4 (200 ms) |
| `AssisTor`, `K` | assistive gain, left / right | 0.3 / 0.4 |
| `TH_W`, `TH_D` | standing-still detection thresholds | 6 °/s, 10 ° |

> **Note:** In the current `main.c` the mode is fixed to PO after `switch_task` (lines 249 and 310). Remove those two lines to enable hybrid AO/PO switching as described in the paper.

## Results

<!-- TODO: add one key figure from the paper (e.g. assistive torque vs. hip angle, or interaction force with and without delay compensation) as docs/result.png. -->

Experiments on the treadmill and in free walking showed that HO-based assistance stays effective under irregular gait. Under quasi-periodic gait the delay was fully compensated, which gave smoother human–robot interaction force and lower interaction-force peaks. See the paper for full results.

## Citation

```bibtex
@article{yang2021hybrid,
  title   = {Hybrid oscillator-based no-delay hip exoskeleton control for free walking assistance},
  author  = {Yang, Wei and Xu, Linghui and Yu, Linfan and Chen, Yuting and Yan, Zehao and Yang, Canjun},
  journal = {Industrial Robot: the international journal of robotics research and application},
  volume  = {48},
  number  = {6},
  pages   = {906--914},
  year    = {2021},
  doi     = {10.1108/IR-02-2021-0038}
}
```

## Author

**Linghui Xu** — PhD candidate, KTH MoveAbility Lab, KTH Royal Institute of Technology.
Research: exoskeletons, rehabilitation, gait analysis, wearable sensors.
Website: [linghuix.github.io](https://linghuix.github.io)

Developed at Zhejiang University (supervisor: Prof. Canjun Yang).
