---
id: microcontrollers
title: "Microcontrollers"
summary: "What is inside a microcontroller and how robot firmware uses it: GPIO, clocks, interrupts, timers, PWM, encoder counters, ADCs and DMA, plus where an MCU ends and a Linux computer begins."
difficulty: beginner
status: draft
order: 2
prerequisites: ["circuit-basics"]
also_in: []
tags: [microcontroller, mcu, stm32, esp32, rp2040, arm cortex-m, gpio, interrupt, timer, pwm, h-bridge, servo, quadrature encoder, dma, watchdog, firmware, micro-ros]
resources: [zephyr-docs, micro-ros-docs]
added: 2026-12-20
---

# Microcontrollers

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Circuit basics](../circuit-basics/index.md) &nbsp;·&nbsp; **Leads to:** [Communication buses](../communication-buses/index.md), [Real-time systems](../real-time-systems/index.md), [Encoders](../../../sensing/sensors/encoders/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot's "brain" is usually two brains. A Linux computer (a laptop, a Raspberry Pi, an NVIDIA Jetson) runs the
heavy software: perception, planning, ROS 2. But Linux cannot promise to answer within a microsecond, and it does
not have pins that can count encoder pulses at 100 kHz or switch a motor driver 20 000 times a second. That job
goes to a **microcontroller** (MCU): a whole small computer on one chip, with timers and analogue inputs built in,
running one program, forever, with timing you can count in clock cycles.

The flight controller in a drone, the motor driver in a robot arm joint, the board that reads a robot vacuum's
bump sensors: all microcontrollers. This page explains what is inside one and the handful of peripherals that do
most of the robotics work.

| Part | You will be able to… |
|---|---|
| [1. What is inside](#1-what-is-inside-a-microcontroller) | read an MCU's block diagram and pick a family |
| [2. GPIO](#2-gpio-pins-that-talk-to-the-world) | configure pins as inputs and outputs |
| [3. Clocks and timers](#3-clocks-and-timers) | generate exact timing in hardware |
| [4. Interrupts](#4-interrupts) | react to events without polling |
| [5. PWM and motors](#5-pwm-and-driving-motors) | drive motors, servos and ESCs |
| [6. Counting encoders](#6-counting-encoders-in-hardware) | read quadrature encoders with no CPU load |
| [7. ADC and DMA](#7-adc-and-dma) | sample analogue signals steadily |
| [8. Firmware structure](#8-firmware-structure-and-safety) | organise firmware and keep it safe |
| [9. MCU vs computer](#9-microcontroller-or-computer) | split work between an MCU and a Linux board |
| [10. On the robot](#10-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. What is inside a microcontroller

| Block | What it does | Typical size |
|---|---|---|
| CPU core | runs your code, one instruction per clock or so | ARM Cortex-M0 to M7, RISC-V, Xtensa; 16–600 MHz |
| Flash | holds the program, survives power-off | 32 KB – 2 MB |
| RAM | variables and stack | 4 KB – 1 MB |
| FPU (some) | hardware floating point | Cortex-M4F/M7: single (M7: double) precision |
| Timers | count clock ticks: PWM, input capture, encoder mode | 4–20 of them |
| ADC | analogue inputs ([Circuit basics](../circuit-basics/index.md#7-from-voltage-to-number-the-adc)) | 12-bit, 1–5 Msps |
| Serial peripherals | UART, SPI, I²C, CAN, USB, Ethernet ([Communication buses](../communication-buses/index.md)) | several of each |
| DMA | copies data between peripherals and memory without the CPU | 8–16 channels |
| Interrupt controller | lets hardware events pause the CPU and run a handler | dozens of sources, with priorities |
| Watchdog | resets the chip if the code stops checking in | one or two |

Common families in robotics: **STM32** (huge range, most flight controllers and motor drives), **ESP32**
(built-in Wi-Fi and Bluetooth, popular for hobby robots), **RP2040/RP2350** (cheap, with programmable I/O state machines),
**Teensy** (fast Cortex-M7 boards), **nRF52** (Bluetooth), and the AVR chips on classic Arduinos.

## 2. GPIO: pins that talk to the world

A general-purpose input/output pin can be:

- an **output**, push-pull (drives high and low) or open-drain (only pulls low, needs a pull-up),
- an **input**, with optional internal pull-up or pull-down resistors so it never floats,
- an **alternate function**, handed over to a peripheral (a timer's PWM output, a UART's TX line).

Pins are controlled by writing bits in memory-mapped **registers**. Libraries (Arduino `digitalWrite`, STM32 HAL,
Zephyr's GPIO API) wrap those registers. Mechanical inputs such as bump switches **bounce** for a few milliseconds when
pressed, so debounce them in software or with an RC filter.

## 3. Clocks and timers

Everything in an MCU marches to a clock from a crystal or an internal oscillator, multiplied up by a PLL. A **timer** is a
counter that increments on that clock (through a prescaler) and does something when it reaches a value:

$$
f_{\text{timer}} = \frac{f_{\text{clock}}}{(\text{prescaler} + 1)\,(\text{period} + 1)}
$$

With a 170 MHz clock, prescaler 0 and period 8499, a timer overflows at exactly 20 kHz: a PWM carrier. Timers can also
**capture** the exact count when an input edge arrives (measuring pulse widths, ultrasonic echo times in
[Ultrasonic and proximity sensors](../../../sensing/sensors/ultrasonic-and-proximity/index.md)) and **trigger** the ADC at
exact moments. Hardware timing never jitters the way a software delay loop does.

## 4. Interrupts

Instead of checking a pin over and over (**polling**), you let the hardware **interrupt** the CPU: on a pin edge, a timer
overflow, a byte arriving. The CPU saves its place, runs an **interrupt service routine** (ISR), and goes back.

Rules that keep interrupt code safe:

1. Keep ISRs **short**: grab the data, set a flag or push to a queue, return. Do the heavy work in the main loop or a task.
2. Variables shared between an ISR and the main code must be `volatile`, and read or written **atomically** (disable
   interrupts briefly, or use atomic types), or the main code can see half-updated values.
3. Use **priorities** deliberately: the motor-control timer interrupt should preempt the logging UART, never the reverse.
4. Interrupt **latency** on a Cortex-M is a dozen cycles, so a well-written MCU reacts in well under a microsecond.

The timing consequences of all this are the subject of [Real-time systems](../real-time-systems/index.md).

## 5. PWM and driving motors

An MCU pin can only be fully on or fully off. **Pulse-width modulation** switches it fast and varies the fraction of time it
is on (the **duty cycle** $D$). A motor, an LED or an RC filter averages the pulses:

$$
V_{\text{avg}} = D\cdot V_{\text{supply}}
$$

### See it

<div class="kb-widget" data-widget="pwm-duty"></div>

The motor winding is an inductor with a time constant $L/R$ ([Circuit basics](../circuit-basics/index.md#4-capacitors-and-inductors)),
so its current ripples around the average. Faster PWM, or a slower winding, gives smoother current and torque. Motor
drivers typically run at 20–40 kHz, above human hearing.

How PWM reaches different actuators:

| Actuator | Signal from the MCU | What is in between |
|---|---|---|
| brushed DC motor | PWM duty + direction pin | an H-bridge driver chip (four MOSFETs) |
| brushless (BLDC) motor | three PWM pairs, timed from rotor position | three half-bridges; field-oriented control (FOC) firmware on the MCU |
| hobby servo | a 1–2 ms pulse every 20 ms (50 Hz); pulse width = angle | the servo's own controller |
| drone ESC | PWM, OneShot or the digital DShot protocol | the ESC's own MCU runs the motor |
| stepper motor | step and direction pulses | a stepper driver with microstepping |

Higher layers turn speed or torque commands into these duty cycles: the [PID controllers](../../../acting/control/pid-control/index.md)
in a joint or the mixer in a [quadrotor](../../../acting/dynamics/quadrotor-dynamics/index.md).

## 6. Counting encoders in hardware

A quadrature [encoder](../../../sensing/sensors/encoders/index.md) outputs two square waves 90° apart. Many MCU timers have an
**encoder mode**: connect A and B to two timer pins and the counter goes up or down on every edge (4× decoding)
in hardware. The CPU just reads the count when it wants, with no interrupts and no missed pulses even at hundreds of kHz.
Speed is then the change in count per control period, or, at low speeds, the time between edges measured with input capture.

## 7. ADC and DMA

For steady analogue sampling, let a **timer trigger the ADC** at a fixed rate and let **DMA** move each result into a buffer in RAM.
The CPU is interrupted only when half the buffer is full, processes that half while DMA fills the other (double buffering), and
never misses a sample. Motor-current sensing in FOC drives samples the ADC at the exact middle of each PWM pulse this way. The same
pattern streams SPI data from an [IMU](../../../sensing/sensors/imu/index.md) at several kHz.

**Floating point or fixed point?** MCUs with an FPU do single-precision floats as fast as integers. Without one, firmware uses
**fixed-point**: integers with an implied binary point (Q15, Q31), which is exact and fast but needs care with overflow.

## 8. Firmware structure and safety

- **Superloop**: `setup()` then `while (1) { read sensors; compute; write outputs; }`, with interrupts for urgent events. Fine for
  simple robots; timing depends on how long each pass takes.
- **RTOS**: a real-time operating system (FreeRTOS, Zephyr, NuttX, ChibiOS) runs several tasks with priorities, so the control loop
  runs every millisecond no matter what the logger is doing. See [Real-time systems](../real-time-systems/index.md).
- **Watchdog**: a timer that resets the chip unless the code "kicks" it regularly. If the firmware hangs, the robot restarts into a safe
  state instead of driving off with the last command.
- **Fail-safes**: if commands from the main computer stop arriving for, say, 100 ms, stop the motors. Brown-out detection resets cleanly
  when the battery sags.
- **Bootloader and flashing**: programs are loaded over SWD/JTAG (with a debugger, which also lets you step through code) or over USB/UART
  through a bootloader. Tooling: STM32CubeIDE, ESP-IDF, the Pico SDK, PlatformIO, Arduino, Zephyr's `west`.

## 9. Microcontroller or computer?

| | Microcontroller | Linux computer (Pi, Jetson, x86) |
|---|---|---|
| timing | deterministic, sub-microsecond | milliseconds, with occasional long pauses |
| boot time | milliseconds | tens of seconds |
| power | milliwatts to a watt | 5–100 W |
| peripherals | timers, ADC, PWM, CAN on the chip | USB, Ethernet, cameras, GPU |
| software | C, C++, Rust, MicroPython | ROS 2, Python, C++, deep learning |
| good at | motor control, sensor sampling, safety | perception, mapping, planning, learning |

Most robots use both, linked by UART, USB, CAN or Ethernet. **micro-ROS** puts a small ROS 2 client on the MCU so it appears as a
normal node on the robot's network ([ROS 2 basics](../../robot-software/ros-2-basics/index.md)).

## 10. Where it shows up on the robot

| Peripheral or idea | Lesson |
|---|---|
| timer encoder mode, input capture | [Encoders](../../../sensing/sensors/encoders/index.md) |
| SPI + DMA streaming, data-ready interrupts | [IMU](../../../sensing/sensors/imu/index.md) |
| timer capture of echo time | [Ultrasonic and proximity sensors](../../../sensing/sensors/ultrasonic-and-proximity/index.md) |
| PWM to ESCs, fixed-rate loops | [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md), [PID control](../../../acting/control/pid-control/index.md) |
| PPS and timer timestamping | [GNSS](../../../sensing/sensors/gnss/index.md) |
| ADC triggered by a timer | [Circuit basics](../circuit-basics/index.md), [Force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md) |
| buses to sensors and the main computer | [Communication buses](../communication-buses/index.md) |
| task priorities, deadlines | [Real-time systems](../real-time-systems/index.md) |

## Worked example

A differential-drive robot has 1024-line encoders on 30:1 gearmotors and 10 cm wheels, and runs its speed loop at 1 kHz on an STM32.

1. Counts per wheel turn with 4× decoding: $1024\times4\times30 = 122\,880$.
2. Distance per count: $\pi\times0.1/122\,880 \approx 2.6$ µm. Resolution is not the problem.
3. At 1 m/s the wheel turns $1/(\pi\times0.1) = 3.18$ rev/s, giving $391\,000$ counts per second. Software interrupts on every edge
   would eat the CPU; the timer's encoder mode counts them for free.
4. Each 1 ms control period sees about 391 counts at full speed but only 4 at 1 cm/s, so speed from count differences is coarse at low
   speed. Measure time between edges there instead ([Encoders](../../../sensing/sensors/encoders/index.md)).
5. The speed PID writes a duty cycle to a 20 kHz PWM timer feeding an H-bridge; a watchdog stops the motors if the main computer goes quiet.

## Try it yourself

1. In the widget, set the PWM to 0.5 kHz and $L/R$ to 0.2 ms. What does the current look like? Now raise the PWM to 20 kHz.
2. Find the duty cycle that gives 3.3 V average from the 12 V supply.
3. A timer runs at 84 MHz. Which prescaler and period give a 50 Hz servo signal with 1 µs resolution? (Answer: prescaler 83, period 19 999.)
4. Why should an ISR that receives UART bytes not parse the whole message itself?
5. List three things the MCU should do if the USB link to the main computer drops.

## Key takeaways

- A microcontroller is a complete small computer with timers, ADCs and serial peripherals on one chip, built for exact timing.
- Use hardware: timers for PWM and encoder counting, timer-triggered ADC with DMA for sampling, interrupts for events.
- Keep interrupt handlers short and protect shared data.
- PWM averages to $D\cdot V$; H-bridges, ESCs and servo controllers turn it into motion.
- Watchdogs and command timeouts are the last line of safety.
- Robots pair an MCU (timing, safety) with a Linux computer (perception, planning), often joined by micro-ROS.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [Zephyr RTOS documentation](https://docs.zephyrproject.org/latest/) <span class="kb-summary">· Zephyr Project · docs · free</span><br><span class="kb-summary">An open real-time OS for microcontrollers, with drivers for hundreds of boards.</span>
- :material-book-open-variant: [micro-ROS](https://micro.ros.org/) <span class="kb-summary">· micro-ROS project · docs · free</span><br><span class="kb-summary">ROS 2 on microcontrollers, so firmware can publish and subscribe directly.</span>
- :material-school-outline: [SparkFun tutorials](https://learn.sparkfun.com/tutorials) <span class="kb-summary">· SparkFun · course · free</span><br><span class="kb-summary">Beginner-friendly hands-on tutorials on voltage, resistors, sensors, motors and soldering.</span>
- :material-book-open-variant: [FreeRTOS](https://www.freertos.org/) <span class="kb-summary">· FreeRTOS / AWS · docs · free</span><br><span class="kb-summary">The most widely used microcontroller RTOS, with tasks, queues, semaphores and priorities.</span>

<!-- /kb:resources -->
