<h1 align="center">STM32 Autonomous Quadcopter Flight Controller</h1>

<p align="center">
  A bare-metal, GPS-capable quadcopter flight controller on an STM32 Blue Pill.<br>
  250 Hz control loop · no RTOS · no flight stack · every filter and controller written out.
</p>

<p align="center">
  <img alt="MCU" src="https://img.shields.io/badge/MCU-STM32F103C8T6-03234B?logo=stmicroelectronics&logoColor=white">
  <img alt="Loop rate" src="https://img.shields.io/badge/control%20loop-250%20Hz-2ea44f">
  <img alt="Framework" src="https://img.shields.io/badge/Arduino-libmaple%20core-00979D?logo=arduino&logoColor=white">
  <img alt="PCB" src="https://img.shields.io/badge/PCB-KiCad%20Rev%20A-314CB0?logo=kicad&logoColor=white">
  <a href="LICENSE"><img alt="License" src="https://img.shields.io/badge/license-MIT-blue"></a>
  <a href="CONTRIBUTING.md"><img alt="PRs welcome" src="https://img.shields.io/badge/PRs-welcome-brightgreen"></a>
</p>

<p align="center">
  <img src="media/test_flight.gif" alt="Quadcopter test flight, take-off" width="260">
</p>
<p align="center">
  <em>Take-off under its own control. Full 18 s flight: <a href="media/test_flight_540p.mp4">test_flight_540p.mp4</a></em>
</p>

---

## Contents

- [Highlights](#highlights)
- [Gallery](#gallery)
- [Hardware](#hardware)
- [Quick start](#quick-start)
- [Wiring](#wiring)
- [How it works](#how-it-works)
- [Repository layout](#repository-layout)
- [Roadmap](#roadmap)
- [Contributing and community builds](#contributing-and-community-builds)
- [Safety](#safety)
- [License and acknowledgements](#license-and-acknowledgements)

## Highlights

- **Six control loops on a Cortex-M3 with no FPU:** three rate PIDs, an attitude
  cascade, altitude hold and GPS position hold, all inside a hard 4 ms budget.
- **Sensor fusion from first principles:** MPU-6050 gyro and accelerometer
  through a complementary filter, a tilt-compensated HMC5883L heading, an MS5611
  barometer and u-blox GPS.
- **Flight modes:** self-levelling, altitude hold, GPS position hold and heading
  lock, plus live telemetry over a 433 MHz link to a ground receiver with an LCD.
- **Custom carrier PCB (Rev A):** a two-layer KiCad board for the Blue Pill and
  sensor modules, with Gerbers, BOM and pin map ready to review.
- **Fully documented:** every constant in the loop is derived in
  [docs/flight-control-theory.md](docs/flight-control-theory.md), and the wiring
  schematic is generated from the firmware so the two cannot drift apart.
- **Flown, not simulated:** built in 2023, then flown, re-tuned and upgraded
  across my undergraduate years.

## Gallery

<p align="center">
  <img src="media/project_img2.jpeg" alt="Flight controller board on the airframe" width="440">
</p>
<p align="center">
  <img src="media/project_img1.jpeg" alt="Hand-soldered avionics, powered up" width="200">
  <img src="media/project_img3.jpeg" alt="Bench setup with transmitter" width="268">
  <img src="media/project_img4.jpeg" alt="Pre-flight in the field" width="200">
</p>
<p align="center">
  <em>The flown aircraft: hand-soldered perfboard avionics with the STM32 board,
  MPU-6050, MS5611, HMC5883L, GPS and the 433 MHz telemetry radio, wired to four ESCs.</em>
</p>

> **Built one?** Photos and videos of your own build are welcome. See
> [Contributing and community builds](#contributing-and-community-builds).

## Hardware

### Devices and interfaces

| Part | Device | Interface |
| --- | --- | --- |
| MCU | STM32F103C8T6 (Blue Pill), 72 MHz Cortex-M3, 20 KB RAM, no FPU | — |
| IMU | MPU-6050, gyro ±500 °/s, accelerometer ±8 g | I²C2 @ 400 kHz |
| Magnetometer | HMC5883L | I²C2 @ 400 kHz |
| Barometer | MS5611, 24-bit pressure and temperature | I²C2 @ 400 kHz |
| GNSS | u-blox, UBX binary at 57 600 baud, 5 Hz | USART1 |
| Telemetry | 433 MHz link to a ground receiver | bit-banged, 1 byte/loop |
| Receiver | 6 channels decoded from one PPM/CPPM-sum signal | TIM2, PA0 |
| Motors | 4 × ESC, 1000–2000 µs pulses at 250 Hz | TIM4 PWM |

The missing FPU matters more than anything else on this list. Every `float`
operation runs as a software routine, so arithmetic that would cost nothing on
an F4 takes up most of the loop time.

### Module-carrier PCB (Rev A prototype)

<p align="center">
  <img src="hardware/stm32_f450_carrier_rev_a/board-top.png" alt="Top view of the Rev A module-carrier PCB" width="420">
  <img src="hardware/stm32_f450_carrier_rev_a/assembled-preview.png" alt="Populated Rev A module carrier, 3D preview" width="420">
</p>

A **90 × 70 mm, two-layer PCB** for the Blue Pill and plug-in IMU, compass and
barometer modules, with connectors for GPS, telemetry, a PPM-sum receiver and
four ESCs. It targets an F450-style frame. The 80 × 60 mm mounting pattern needs
a checked adapter or standoffs, so don't assume it fits the frame directly.

| | |
| --- | --- |
| Design files | [KiCad project and assembly notes](hardware/stm32_f450_carrier_rev_a/README.md) |
| Fabrication | [Gerbers and drill files](hardware/stm32_f450_carrier_rev_a/fabrication/) · [ZIP](hardware/stm32_f450_carrier_rev_a/stm32_f450_carrier_rev_a_gerbers.zip) |
| Parts | [BOM](hardware/stm32_f450_carrier_rev_a/BOM.csv) · [connector pin map](hardware/stm32_f450_carrier_rev_a/pinmap.csv) |
| Checks | [DRC report](hardware/stm32_f450_carrier_rev_a/drc.rpt) (0 violations, 0 unconnected) · [mechanical fit](hardware/stm32_f450_carrier_rev_a/MECHANICAL_BASELINE.md) · [3D model sources](hardware/stm32_f450_carrier_rev_a/MODEL_SOURCES.md) |

> [!IMPORTANT]
> The renders are **CAD previews, not photos of built hardware**. The flight
> photos show the earlier perfboard controller. A clean DRC checks layout rules
> only, not electrical correctness or whether the board is ready to fly. Before
> ordering, confirm module pinouts, frame fit and power paths, then bench-test
> with current limiting and no propellers.

## Quick start

### 1. Toolchain

The STM32 sketches use the **libmaple** core
([`Arduino_STM32`](https://github.com/rogerclarkmelbourne/Arduino_STM32)), not
the official STM32 core. They call libmaple APIs directly, such as
`TIMER4_BASE->CCR1`, `afio_cfg_debug_ports()` and `TwoWire HWire(2, I2C_FAST_MODE)`.
That core also needs `arduino:sam` installed, because its `arm-none-eabi-gcc`
comes from there.

| Sketch | Board (FQBN) | Flash | RAM |
| --- | --- | --- | --- |
| `firmware/flight_controller` | `Arduino_STM32:STM32F1:genericSTM32F103C` | 43 280 B (66%) | 4 072 B (19%) |
| `firmware/test_bench` | `Arduino_STM32:STM32F1:genericSTM32F103C` | 40 112 B (61%) | 2 616 B (12%) |
| `firmware/telemetry_receiver` | `arduino:avr:uno` | 9 426 B (29%) | 662 B (32%) |

The figures come from a clean build of this tree.

> [!NOTE]
> The **telemetry receiver is an AVR sketch** for an Arduino Uno, and it needs
> the `LiquidCrystal` library. If you build it for the STM32, you get
> undeclared-register errors (`TCCR2A`, `TCCR2B`), which only mean the wrong
> board is selected.

Prefer VS Code? A PlatformIO setup would be a welcome contribution. See the
[Roadmap](#roadmap).

### 2. Bring-up order

Do these steps in order. Each one depends on the step before it.

1. **`test_bench`**: checks that the I²C devices respond, the receiver channels
   map to the right axes, and the motors spin in the right directions.
2. **Level and compass calibration**: with the aircraft disarmed, move both
   sticks to a corner. The calibration is stored in EEPROM.
3. **`flight_controller`**: take the propellers off for the first arm.

**Arming:** throttle low **and** yaw left to arm. Throttle low **and** yaw right
to disarm.

## Wiring

<p align="center">
  <img src="docs/schematic.svg" alt="Wiring diagram: Blue Pill pins wired to each sensor, ESC, receiver and radio" width="980">
</p>

<details>
<summary><strong>Pin assignment</strong> (taken from the firmware)</summary>

| Pin | Peripheral | Net | Connects to |
| --- | --- | --- | --- |
| PA0 | TIM2_CH1 input capture | `PPM` | RC receiver, PPM out |
| PB10 | I2C2 SCL | `SCL` | MPU-6050, HMC5883L, MS5611 |
| PB11 | I2C2 SDA | `SDA` | MPU-6050, HMC5883L, MS5611 |
| PA9 | USART1 TX | `GPS_RX` | u-blox GNSS, RX |
| PA10 | USART1 RX | `GPS_TX` | u-blox GNSS, TX |
| PB0 | GPIO | `TLM_TX` | 433 MHz telemetry radio |
| PA4 | ADC_IN4 | `VBAT_SNS` | 10k/1k divider from the pack |
| PB6 | TIM4_CH1 PWM | `ESC1` | front-right motor, CCW |
| PB7 | TIM4_CH2 PWM | `ESC2` | rear-right motor, CW |
| PB8 | TIM4_CH3 PWM | `ESC3` | rear-left motor, CCW |
| PB9 | TIM4_CH4 PWM | `ESC4` | front-left motor, CW |
| PB3 | GPIO | `LED_GRN` | green LED, flight mode |
| PB4 | GPIO | `LED_RED` | red LED, error |
| PC13 | GPIO | `LED_BRD` | on-board LED, GPS fix, inverted |

Every row is cross-checked against the firmware. The timer compare registers
give the ESC pins, the input-capture setup gives the receiver pin, `Serial1`
gives the GPS pins, and `HWire(2, ...)` gives the I²C pins.

The battery divider checks out arithmetically too. The firmware divides the ADC
count by 112.81. A 10k/1k divider into a 12-bit ADC on a 3.3 V reference gives
4095 / (3.3 × 11) = 112.8.

</details>

`docs/make_schematic.py` regenerates this diagram from the firmware pin map, so it
stays in step with the code.

## How it works

One loop runs every 4000 µs, with no scheduler. Sensors are read first, then the
estimate is updated and the controllers run on it. The motor pulses are written
last so they are as fresh as possible.

```
   ┌─ 250 Hz, Δt = 4 ms ─────────────────────────────────────────────┐
   │  read IMU ─ barometer ─ compass ─ GPS                           │
   │        ↓                                                        │
   │  attitude estimate  (complementary filter)                      │
   │        ↓                                                        │
   │  altitude hold ── GPS position hold ── heading lock             │
   │        ↓                                                        │
   │  angle → rate cascade                                           │
   │        ↓                                                        │
   │  three rate PIDs: roll, pitch, yaw                              │
   │        ↓                                                        │
   │  motor mixing + battery compensation                            │
   │        ↓                                                        │
   │  TIM4 compare registers → ESCs                                  │
   └─────────────────────────────────────────────────────────────────┘
```

The loop is **hard real-time by design**. It busy-waits on `micros()` until
4000 µs have passed, and it raises an error flag if the work took longer than
4050 µs. The 4 ms period is built into the integration constants, so running
slower would silently skew the attitude estimate.

| Axis | $K_p$ | $K_i$ | $K_d$ | limit |
| --- | --- | --- | --- | --- |
| Roll / Pitch | 1.3 | 0.04 | 18.0 | ±400 |
| Yaw | 4.0 | 0.02 | 0.0 | ±400 |
| Altitude | 1.4 | 0.2 | 0.75 | ±400 |

**Full derivation:** [docs/flight-control-theory.md](docs/flight-control-theory.md)
covers sensor scaling, the complementary filter, the cascade, the X-quad mixer
matrix, MS5611 compensation, GPS hold in the north-east frame and heading lock.
It also lists the known firmware issues. Fixes that change how the aircraft
flies are opt-in switches in `config.h`, off by default.

## Repository layout

```
firmware/
  flight_controller/          the flight controller
  test_bench/                 sensor and receiver bring-up (run this first)
  telemetry_receiver/         ground-station side of the 433 MHz link (Arduino Uno)
hardware/
  stm32_f450_carrier_rev_a/   KiCad PCB, previews, BOM, pin map, fabrication files
docs/                         control theory, schematic and its generator
tools/                        media tooling (make_card_clip.py)
media/                        build photos, flight GIF and footage
```

## Roadmap

- [ ] **Return-to-home (RTH)** on signal loss, button press and low battery
  ([#1](https://github.com/promit7473/stm32_flight_controller/issues/1))
- [ ] **PlatformIO / VS Code build** alongside the Arduino IDE
- [x] Replace software `pow(2, n)` with exact constants to recover loop-time margin
- [x] Opt-in `config.h` fixes for the two behaviour-changing findings
- [ ] Flight-test those fixes and make them the default
- [ ] Build and bench-test the Rev A carrier PCB
- [ ] Native KiCad schematic and full electrical review for the carrier

## Contributing and community builds

Contributions are welcome, whether code, hardware fixes, documentation or flight
reports. See [CONTRIBUTING.md](CONTRIBUTING.md) for how to open a pull request
and how to share photos or videos of your build.

If you have built, ported or extended this controller, please open an issue or a
pull request. Builds that people share will be featured here, with credit.

## Safety

> [!WARNING]
> **Remove the propellers** for every bench test. If a receiver channel is
> mapped wrong, an armed quadcopter applies full corrective thrust in the wrong
> direction. The mixer cannot tell whether the airframe is in the air.

This is experimental firmware for a hobby aircraft. Follow your local drone
regulations, and fly only where it is safe and legal.

## License and acknowledgements

Released under the [MIT License](LICENSE). See [NOTICE.md](NOTICE.md) for the
terms that apply to firmware derived from YMFC-32.

The firmware started from Joop Brokking's open-source YMFC-32 project and has
since been substantially reworked:

- **Restructured** into named modules, with identifiers renamed to describe what
  they hold.
- **Configuration extracted** into `config.h`, with one shared rate controller
  for all three axes.
- **`loop()` split** into named phases.
- **Re-tuned and flight-tested** on this airframe over several years.

The rest is original to this project: the custom carrier PCB, the generated
wiring schematic, the flight-footage tooling, the control-theory
documentation, and the analysis of known firmware issues.
