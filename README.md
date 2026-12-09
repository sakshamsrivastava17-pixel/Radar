# Dual-Turret Stereo Ultrasonic Radar & Target Tracker

A bare-metal embedded systems project on the **STM32 NUCLEO-F446RE** that tracks close-range targets in 2D space using two ultrasonic turrets separated by a 16.0 cm baseline. Telemetry streams over DMA-backed UART to a Python host scope for real-time visualization.

---

## System Overview

Standard single-sensor ultrasonic radars only sweep open-loop and plot raw distance vs. angle. By mounting two HC-SR04 sensors on independent SG90 servos 16.0 cm apart, this system triangulates target coordinates $(x, y)$ and actively steers both turrets onto the target.

* **Center-Cross Outward Scan:** Both turrets initialize at a $25^\circ$ inward cross ($65^\circ$ Left, $115^\circ$ Right) to cover the center blind spot without direct sensor-to-sensor acoustic interference, then sweep outward across a $180^\circ$ field of view.
* **20 cm Lock Zone:** When an object enters within $20.0\text{ cm}$ and registers 2 consecutive valid hits, the state machine switches from `SCANNING` to `LOCKED`.
* **Master-Slave Cross-Cueing:** If only one turret detects the object, it locks on as the Master, computes the target's Cartesian coordinates $(tx, ty)$, and cues the blind Slave turret to converge using $\text{atan2}$ inverse kinematics and proportional error control.

---

## Hardware Setup & Pinout

* **MCU:** STMicroelectronics NUCLEO-F446RE (`STM32F446RET6`, 16 MHz HSI, register-level CMSIS C)
* **Servos:** $2\times$ SG90 Micro Servos (50 Hz PWM, $500\text{–}2500\ \mu\text{s}$ pulse width)
* **Ultrasonic Sensors:** $2\times$ HC-SR04 Modules
* **Baseline Geometry:** $16.0\text{ cm}$ center-to-center spacing ($X_L = -8.0\text{ cm}$, $X_R = +8.0\text{ cm}$)

| Turret | Function | STM32 Pin | Peripheral / Alternate Function | Arduino Header |
| :--- | :--- | :--- | :--- | :--- |
| **Left** ($X = -8\text{ cm}$) | Servo PWM | `PB10` | `TIM2_CH3` (AF1) | `D6` |
| **Left** ($X = -8\text{ cm}$) | Ultrasonic Trig | `PB4` | GPIO Output (JTRST pull-up cleared) | `D5` |
| **Left** ($X = -8\text{ cm}$) | Ultrasonic Echo | `PB5` | GPIO Input (with latch recovery) | `D4` |
| **Right** ($X = +8\text{ cm}$) | Servo PWM | `PA1` | `TIM2_CH2` (AF1) | `A1` |
| **Right** ($X = +8\text{ cm}$) | Ultrasonic Trig | `PA8` | GPIO Output | `D7` |
| **Right** ($X = +8\text{ cm}$) | Ultrasonic Echo | `PA9` | GPIO Input (with latch recovery) | `D8` |
| **Telemetry** | UART TX (DMA) | `PA2` | `USART2_TX` (AF7) / `DMA1_Stream6` | ST-LINK VCP |
| **Status** | Lock Indicator | `PA5` | GPIO Output | Onboard `LD2` |

> **Power Note:** Supply the two SG90 servos from a clean 5V rail sharing a common ground with the NUCLEO board. Powering both motors through thin jumper wires from a weak 5V pin causes voltage dips and servo jitter during simultaneous movement.

---

## Firmware Design (`Core/Src/main.c`)

The firmware runs without an RTOS or HAL blocking delays, executing inside a deterministic $65\text{ ms}$ ($\approx 15.4\text{ Hz}$) control loop:

1. **Timers & PWM:**
   * **`SysTick` (1 ms IRQ):** Provides a non-blocking millisecond timebase for loop scheduling.
   * **`TIM2` (1 MHz tick, 20 ms ARR):** Generates 50 Hz hardware PWM on Channels 2 and 3 for simultaneous servo positioning.
   * **`TIM5` (32-bit free-running @ 1 MHz):** Measures echo pulse width with $1\ \mu\text{s}$ resolution ($d = \Delta t / 58.0\text{ cm}$).
2. **Acoustic & Sensor Fault Handling:**
   * **Staggered Pinging:** Fires the Left sensor first, waits $22\text{ ms}$ for echoes to decay, and then fires the Right sensor to prevent cross-talk.
   * **Echo-Latch Recovery:** Cheap HC-SR04 modules occasionally latch their Echo pin HIGH indefinitely after a missed return. Before triggering, the driver checks if Echo is stuck HIGH and briefly forces the pin Output LOW for $500\ \mu\text{s}$ to reset its internal comparator.
3. **Non-Blocking DMA Telemetry (`USART2` + `DMA1_Stream6`):**
   * Streams `angL,distL,angR,distR,tx,ty,locked\r\n` at 115200 baud via DMA Channel 4 with transfer-complete interrupt synchronization (`DMA1_Stream6_IRQHandler`), keeping CPU overhead near zero during sonar timing.
4. **Stereo Fusion & Control:**
   * Converts polar readings $(d_L, \theta_L)$ and $(d_R, \theta_R)$ to world Cartesian coordinates on the Cortex-M4 FPU, applies an exponential low-pass filter ($0.65\text{ old} + 0.35\text{ new}$), and updates servo angles via a proportional controller ($K_p = 0.28$) clamped by a $3.0^\circ/\text{cycle}$ slew-rate limiter.

---

## Repository Structure

```text
.
├── Core/Src/main.c       # Bare-metal STM32F446RE firmware (timers, DMA, stereo tracker)
├── simple_radar.py       # Real-time Pygame radar scope & serial diagnostics monitor
└── README.md
```

---

## Build & Run

### 1. STM32 Firmware
1. Open the project in **STM32CubeIDE** (verify `-lm` math library linking is enabled under project properties).
2. Place `main.c` in `Core/Src/`.
3. Build (`Ctrl + B`) and flash (`F11`) to the **NUCLEO-F446RE**.
4. Keep the CubeIDE Serial Monitor closed so the ST-LINK COM port stays available for the Python host.

### 2. Host Radar Monitor
Install dependencies:

```bash
pip install pygame pyserial
```

Run the visualizer (auto-detects the ST-LINK Virtual COM Port):

```bash
python simple_radar.py
```

Optional flags:

```bash
python simple_radar.py --port COM15   # Specify COM port manually
python simple_radar.py --demo         # Run offline physics simulator without hardware
```

**Controls:** `D` (Toggle Demo Mode) | `R` (Reconnect Serial) | `F11` (Fullscreen) | `ESC` (Quit)

---

## Team Contributions

* **Member 1 — Peripherals, Timers & DMA Telemetry:** Hardware rig & pinout (`PB4` JTRST fix, AF1/AF7), `TIM2` PWM, `TIM5` $\mu\text{s}$ capture, `SysTick` loop timing, HC-SR04 echo-latch recovery, and `USART2` + `DMA1_Stream6` telemetry.
* **Member 2 — Stereo Triangulation & Sensor Fusion:** FPU polar-to-Cartesian coordinate transforms, dual-sensor fusion, exponential range filtering, and 2-hit false-lock filtering.
* **Member 3 — Cooperative Cueing & Servo Control:** $\text{atan2f}$ inverse kinematics, Master-Slave single-sensor cross-cueing state machine, proportional error control ($K_p = 0.28$), and slew-rate limiting.