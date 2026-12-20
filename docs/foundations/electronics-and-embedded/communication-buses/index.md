---
id: communication-buses
title: "Communication buses"
summary: "How chips, boards and computers on a robot talk: UART, SPI, I²C, CAN, USB and Ethernet (with EtherCAT), framing and checksums, bandwidth budgets, and keeping sensor timestamps in sync."
difficulty: beginner
status: draft
order: 3
prerequisites: ["microcontrollers"]
also_in: []
tags: [uart, rs-485, spi, i2c, can bus, can fd, usb, ethernet, ethercat, crc, checksum, baud rate, bandwidth, time synchronization, pps, ptp, dronecan]
resources: [sparkfun-serial-tutorials, can-bus-explained]
added: 2026-12-20
---

# Communication buses

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Microcontrollers](../microcontrollers/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot is a network. The IMU chip talks to the flight controller, the flight controller talks to the companion
computer, a dozen joint drives talk to the arm controller, a lidar streams a hundred thousand points a second to the
perception computer. Each link is a **bus**: an agreed way of turning bytes into voltages on wires and back.

Choosing the wrong one shows up as dropped messages, jittery control or a cable harness from hell. This page shows
what each common bus looks like on the wire, what it is good at, and the two problems they all share: making sure a
message arrived intact, and knowing *when* the measurement in it was taken.

| Part | You will be able to… |
|---|---|
| [1. Vocabulary](#1-vocabulary) | tell serial from parallel, synchronous from asynchronous |
| [2. UART](#2-uart-and-rs-485) | wire and configure a serial port |
| [3. SPI](#3-spi) | read a fast sensor chip |
| [4. I²C](#4-i2c) | put many slow chips on two wires |
| [5. CAN](#5-can) | connect motor drives and modules robustly |
| [6. USB and Ethernet](#6-usb-ethernet-and-ethercat) | link computers, cameras and lidars |
| [7. Messages that survive](#7-framing-checksums-and-bandwidth) | frame, check and budget data |
| [8. Time](#8-time-synchronisation) | keep timestamps consistent across devices |
| [9. Choosing](#9-choosing-a-bus) | pick a bus for a job |

## 1. Vocabulary

- **Serial** buses send one bit at a time over one wire (or a pair); **parallel** buses send many at once. Almost
  everything modern is serial, because one fast line is easier than many perfectly matched slow ones.
- **Synchronous** buses carry a **clock** line that says when to read each bit (SPI, I²C). **Asynchronous** buses
  have no clock; both ends agree on a bit rate in advance (UART) or recover the clock from the data (CAN, USB, Ethernet).
- **Point-to-point** links join two devices; **multi-drop** buses share wires among many and need **addresses** and rules
  for who talks when (arbitration).
- **Single-ended** signals are measured against ground; **differential** signals use a pair of wires carrying opposite
  voltages, so noise that hits both wires cancels. Long cables near motors should be differential.
- **Bit rate** (bits per second) is not **throughput**: framing, addresses and gaps take their share.

### See it

<div class="kb-widget" data-widget="bus-waveforms"></div>

## 2. UART and RS-485

A **UART** (universal asynchronous receiver-transmitter) sends each byte as a start bit (0), eight data bits
least-significant first, an optional parity bit and a stop bit (1). Both ends must use the same **baud rate**
(9600, 115 200, 921 600…) to within a few percent, because there is no clock. Wiring is TX to RX, RX to TX, and a shared
ground. Logic-level UART is good for a metre or so between boards.

- **USB-to-serial** adapters make a UART appear as `/dev/ttyUSB0` on Linux: the most common way an MCU talks to a robot
  computer ([Microcontrollers](../microcontrollers/index.md#9-microcontroller-or-computer)).
- [GNSS](../../../sensing/sensors/gnss/index.md) receivers stream NMEA sentences or binary messages over UART; many lidars,
  servos and autopilots (MAVLink) use it too.
- **RS-485** is the same idea sent differentially over a twisted pair, good for hundreds of metres and for several
  devices on one bus (half-duplex). Industrial servos and Modbus use it.

## 3. SPI

**SPI** (serial peripheral interface) has a master that drives a clock (SCK), sends on MOSI, receives on MISO at the same
time, and selects one device by pulling its chip-select (CS) line low. It is **fast** (10–50 MHz), simple, full duplex,
and has no addressing overhead, but needs one CS wire per device and only works over short PCB distances. High-rate IMUs,
ADCs, displays and flash memory use SPI, often streamed by DMA. Four **modes** (clock polarity and phase) must match the
device's datasheet; a wrong mode gives shifted garbage.

## 4. I²C

**I²C** uses just two wires, clock (SCL) and data (SDA), shared by many devices, each with a 7-bit address. Both lines are
**open-drain** with pull-up resistors ([Circuit basics](../circuit-basics/index.md#8-digital-lines-grounding-and-noise)):
any device can pull low, nobody drives high, so devices cannot fight. A transaction is START, address + read/write,
acknowledge, data bytes each acknowledged, STOP. Speeds are 100 kHz, 400 kHz and 1 MHz.

It is perfect for slow, nearby chips: [magnetometers](../../../sensing/sensors/magnetometers/index.md), barometers
([Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md)), [time-of-flight distance sensors](../../../sensing/sensors/ultrasonic-and-proximity/index.md),
battery gauges. Common troubles: two chips with the same address, missing or too-weak pull-ups, long wires adding capacitance,
and a device holding SDA low after a reset (clock it out with nine SCL pulses).

## 5. CAN

**CAN** (controller area network) was designed for cars: two wires (CAN-H, CAN-L) twisted together, differential,
terminated with 120 Ω at each end, running up to 1 Mbit/s over tens of metres with dozens of nodes. Messages carry an
**identifier** rather than a destination address; every node hears every message and keeps the ones it cares about.

Its trick is **arbitration**: when two nodes start at once, each bit of the identifier is sent; a dominant 0 overwrites a
recessive 1, and the node that sent a 1 but sees a 0 backs off silently. So the lowest identifier always wins and no time is
lost to collisions, which makes latency predictable for high-priority messages. A built-in CRC, acknowledgement and error
counters let faulty nodes take themselves off the bus. **CAN FD** raises the data phase to several Mbit/s and payloads from 8 to 64 bytes.

Robot joint drives, battery management systems, many motor controllers and drone peripherals (**DroneCAN**, **Cyphal**) use CAN.
On Linux it appears as a network interface (`can0`) through SocketCAN.

## 6. USB, Ethernet and EtherCAT

**USB** links peripherals to a computer: cameras (UVC), depth cameras ([Depth cameras](../../../sensing/sensors/depth-cameras/index.md)),
USB-serial adapters, gamepads. It is fast (480 Mbit/s for USB 2, 5–20 Gbit/s for USB 3) but host-centric, has limited cable length and
its latency depends on the host's scheduling.

**Ethernet** connects computers, lidars, industrial cameras (GigE Vision) and robot arms: 100 Mbit/s to 10 Gbit/s, long cables,
switches, and standard IP networking, which is what ROS 2 uses between machines ([ROS 2 basics](../../robot-software/ros-2-basics/index.md)).
[Lidar](../../../sensing/sensors/lidar-and-radar/index.md) units typically stream UDP packets of points over Ethernet. Plain Ethernet
does not guarantee timing; **TSN** (time-sensitive networking) extensions add scheduling.

**EtherCAT** is industrial Ethernet for motion control: one frame passes through every drive in a chain, and each drive reads its
commands and inserts its feedback on the fly, so a whole robot's joints update together every 1 ms or faster with sub-microsecond
synchronisation. Many industrial arms and humanoids use it.

**Wireless** (Wi-Fi, Bluetooth LE, cellular) carries teleoperation and telemetry, never safety-critical loops: latency and dropouts are
unpredictable.

## 7. Framing, checksums and bandwidth

A byte stream needs structure. A **frame** typically has a start marker, a length or type, the payload, and a **checksum**:

| Check | Catches | Used in |
|---|---|---|
| parity bit | any single flipped bit in a byte | optional on UART |
| sum / XOR checksum | most single errors, cheap | NMEA sentences |
| CRC (cyclic redundancy check) | all bursts shorter than the CRC, nearly everything else | CAN, Ethernet, USB, MAVLink, most binary protocols |

Also plan what happens when frames are lost: sequence numbers to detect gaps, timeouts that put actuators in a safe state, and
**byte stuffing** (COBS, SLIP) so a start marker inside the payload cannot be mistaken for a new frame.

**Bandwidth budget.** Add up what must flow, with overhead. An IMU sending 6 values × 2 bytes at 1 kHz needs 12 KB/s plus
framing: fine on SPI, tight on a 115 200-baud UART (about 11.5 KB/s of bytes). A 1080p camera at 30 fps uncompressed needs about
190 MB/s: USB 3 or Ethernet, never a UART.

## 8. Time synchronisation

Fusing sensors needs to know **when** each measurement was taken, not when it arrived. A camera frame that sat in a USB
buffer for 30 ms, fused as if it were fresh, puts a moving robot 30 cm in the wrong place at 10 m/s.

- **Hardware timestamps**: the sensor or the MCU stamps the data at capture (a timer captures the "data ready" edge).
- **PPS** (pulse per second): a GNSS receiver outputs a pulse aligned to GPS time to within tens of nanoseconds; an MCU timer
  captures it to discipline its clock ([GNSS](../../../sensing/sensors/gnss/index.md)).
- **Trigger lines**: one pin starts several cameras' exposures at the same instant ([Image sensors and shutters](../../../sensing/sensors/image-sensors/index.md)).
- **PTP** (IEEE 1588): synchronises computer and sensor clocks over Ethernet to microseconds; many lidars support it.
- **Estimating offsets**: when hardware sync is missing, filters can estimate a constant time offset between sensors as part of
  the state, as visual-inertial systems do ([Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md)).

## 9. Choosing a bus

| Bus | Speed | Distance | Topology | Typical robot use |
|---|---|---|---|---|
| UART | 9.6 k – 3 Mbit/s | < 1 m (logic), longer as RS-232 | point-to-point | MCU ↔ computer, GNSS, servos |
| RS-485 | up to 10 Mbit/s | 1 km | multi-drop | industrial servos, Modbus |
| SPI | 10–50 Mbit/s | on a board | one master, CS per device | IMUs, ADCs, displays |
| I²C | 0.1–1 Mbit/s | on a board, < 1 m | multi-drop, addressed | magnetometers, barometers, ToF sensors |
| CAN / CAN FD | 1 / 5–8 Mbit/s | 40 m at 1 Mbit/s | multi-drop, prioritised | joint drives, batteries, drone peripherals |
| USB | 0.48–20 Gbit/s | 5 m | host–device tree | cameras, depth cameras, adapters |
| Ethernet | 0.1–10 Gbit/s | 100 m per segment | switched network | computers, lidars, ROS 2 between machines |
| EtherCAT | 100 Mbit/s, µs sync | 100 m per hop | daisy chain | synchronised multi-axis motion |

## Worked example

A small mobile robot: an MCU reads an IMU at 1 kHz and two encoders, and reports to a Raspberry Pi running ROS 2.

1. **IMU to MCU**: SPI at 8 MHz. Reading 14 bytes takes about 14 µs, so 1 kHz costs 1.4% of the bus. A data-ready interrupt timestamps
   each sample.
2. **MCU to Pi**: a message with timestamp, 6 IMU values and 2 encoder counts, about 40 bytes with header and CRC, at 1 kHz = 40 KB/s.
   A 115 200-baud UART carries only about 11.5 KB/s, so either raise it to 921 600 baud (about 92 KB/s), send at 200 Hz, or use USB.
3. **Framing**: COBS-encoded frames with a CRC-16; the Pi drops frames with bad CRCs and counts sequence gaps.
4. **Time**: the MCU's timestamps are mapped to the Pi's clock by having the Pi echo occasional time requests and estimating the offset.
5. **Safety**: the MCU stops the motors if no velocity command arrives for 200 ms.

## Try it yourself

1. In the widget, send 0x55 on UART. Why is this byte popular for auto-detecting baud rates?
2. Switch to SPI with 0x81 and to I²C with the same byte. Which bus takes the fewest clock periods per byte? Which needs the most wires per device?
3. Two CAN nodes send identifiers 0x120 and 0x0F0 at the same instant. Which one wins arbitration, and why does the loser not need to resend from scratch later?
4. A lidar sends 300 000 points per second, each 16 bytes. How much bandwidth is that? Which buses can carry it? (Answer: 4.8 MB/s, about 38 Mbit/s: 100 Mbit Ethernet or USB.)
5. A camera frame arrives 25 ms after exposure. Your robot turns at 1 rad/s. How large is the heading error if you ignore the delay?

## Key takeaways

- SPI is fast and simple for chips on a board; I²C puts many slow chips on two wires; UART links boards and computers.
- CAN is the robust, prioritised field bus for drives and modules; EtherCAT synchronises many axes; Ethernet and USB carry heavy sensor data.
- Differential signalling and termination keep long cables reliable near motors.
- Frame messages, check them with a CRC, and decide what the robot does when they stop arriving.
- Budget bandwidth with overhead, and timestamp measurements at capture, not at arrival.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [Serial communication tutorials (UART, I2C, SPI)](https://learn.sparkfun.com/tutorials/serial-communication) <span class="kb-summary">· SparkFun · docs · free</span><br><span class="kb-summary">Clear explanations of the common embedded serial buses, with timing diagrams.</span>
- :material-book-open-variant: [CAN bus explained, a simple intro](https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial) <span class="kb-summary">· CSS Electronics · docs · free</span><br><span class="kb-summary">Frames, arbitration, bit rates and CAN FD in one page.</span>

<!-- /kb:resources -->
