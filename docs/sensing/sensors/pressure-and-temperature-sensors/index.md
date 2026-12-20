---
id: pressure-and-temperature-sensors
title: "Pressure and temperature sensors"
summary: "Barometers turn air pressure into altitude (about 8 m per hPa) but drift with the weather, so drones fuse them with the accelerometer; temperature sensors (thermistors, RTDs, thermocouples, chip sensors) keep batteries and motors safe and let you correct other sensors' temperature drift."
difficulty: beginner
status: complete
prerequisites: ["imu", "circuit-basics"]
also_in: []
tags: [barometer, pressure sensor, altimeter, altitude, complementary filter, temperature sensor, thermistor, rtd, thermocouple, internal sensors]
resources: []
added: 2026-12-20
---

# Pressure and temperature sensors

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [IMU](../imu/index.md), [Circuit basics](../../../foundations/electronics-and-embedded/circuit-basics/index.md)</p>

<!-- /kb:meta -->

## The idea

Two humble sensors sit on almost every robot's circuit board.

A **barometer** measures air pressure. Air gets thinner as you climb, so pressure tells you your altitude: a
drone uses it to hold height, a phone uses it to count the floors you climb. Modern MEMS barometers sense
changes of a few centimetres of height. The catch: air pressure also changes with the **weather**, so a
barometer slowly drifts even when the drone is not moving. Underwater, a pressure sensor measures **depth**
instead (about 1 bar per 10 m of water), and it is the main depth sensor of every underwater robot.

A **temperature sensor** answers "is anything overheating?" for batteries, motors and drivers, and it is the
hidden helper behind other sensors: an [IMU](../imu/index.md)'s bias and a [force sensor](../force-torque-sensors/index.md)'s
zero both shift with temperature, and that drift is corrected using a temperature reading.

## The equation

Altitude from pressure (standard atmosphere, valid in the lower few km):

$$
h = 44330\left[1 - \left(\frac{p}{p_0}\right)^{1/5.255}\right]\ \text{m}, \qquad \frac{dh}{dp} \approx -8.3\ \text{m/hPa near sea level}
$$

Fusing with the vertical accelerometer in a complementary filter (time constant $\tau$):

$$
\hat v \mathrel{+}= \big(a_z - \hat b + k_1 (h_\text{baro} - \hat h)\big)\,\Delta t, \qquad
\hat h \mathrel{+}= \big(\hat v + k_2 (h_\text{baro} - \hat h)\big)\,\Delta t, \qquad k_2 = \frac{2}{\tau},\ k_1 = \frac{1}{\tau^2}
$$

A thermistor's temperature from its resistance (the Beta equation):

$$
\frac{1}{T} = \frac{1}{T_0} + \frac{1}{\beta}\ln\frac{R}{R_0}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $p$ | measured pressure | in hPa (= mbar); about 1013 hPa at sea level |
| $p_0$ | reference pressure | the pressure at your zero altitude, usually set at take-off; the weather changes it during the flight |
| 8.3 m/hPa | sensitivity | a weather change of 1 hPa looks like 8 m of climb |
| $a_z$ | vertical acceleration | from the IMU, with gravity removed |
| $\tau$ | filter time constant | faster than $\tau$, trust the accelerometer; slower than $\tau$, trust the barometer |
| $\hat b$ | accelerometer bias estimate | an uncorrected bias $b$ leaves a steady height error of about $b\tau^2$ |
| $R,\ R_0,\ T_0$ | thermistor resistance, and its value at reference temperature | an NTC thermistor's resistance falls as it warms, e.g. 10 kΩ at 25 °C |
| $\beta$ | Beta constant | how steeply resistance changes with temperature, e.g. 3950 K |

</div>

## See it

A drone climbs, hovers and hops while the weather slowly changes. Compare the barometer, the accelerometer
alone, and the two fused.

<div class="kb-widget" data-widget="baro-altitude"></div>

The fused estimate is smooth and responsive, but notice it still follows the weather drift: the barometer is
the only height reference in this filter, so a slow pressure change looks like a slow climb. Drones fix that
with GNSS altitude, a downward rangefinder near the ground (see [optical flow sensors](../optical-flow-sensors/index.md)),
or by re-zeroing $p_0$ before each flight.

## Barometer quirks on real robots

| Quirk | Why | Fix |
|---|---|---|
| Weather drift | pressure changes 1–3 hPa per hour as weather systems pass, worse in storms | fuse with GNSS or a rangefinder; re-zero on the ground |
| Propeller wash and airspeed | air rushing over the sensor changes the local pressure (dynamic pressure) | put it in a sealed box with a small vent, add foam |
| Ground effect | a drone close to the ground pressurises the air under it and reads too low | trust a rangefinder near the ground |
| Light | some MEMS barometers react to sunlight on the die | cover the sensor with opaque foam |
| Temperature | the sensor's own reading shifts with its temperature | the chip has a built-in temperature sensor for compensation; let it warm up |

## Temperature sensors

| Type | How it works | Range, accuracy | Where you see it |
|---|---|---|---|
| **NTC thermistor** | resistance falls strongly as temperature rises (Beta equation above) | −40 to 125 °C, ±0.5–1 °C, very sensitive | battery packs, motor windings, ESCs |
| **RTD (Pt100, Pt1000)** | platinum wire whose resistance rises almost linearly ($R \approx R_0(1 + \alpha T)$, $\alpha \approx 0.00385$/°C) | −200 to 600 °C, ±0.1–0.5 °C, stable | industrial machines, calibration |
| **Thermocouple** | two different metals joined make a small voltage proportional to the temperature difference (tens of µV/°C) | up to 1000 °C and beyond, ±1–2 °C, needs cold-junction compensation | hot tools, exhausts, furnaces |
| **Digital IC sensor** | a calibrated silicon sensor with an I²C or SPI output | −40 to 125 °C, ±0.1–0.5 °C, easy to use | boards, enclosures, inside IMUs and barometers |
| **Thermal camera** | an array of heat sensors, a temperature image | see [Image sensors](../image-sensors/index.md) | hot-spot inspection |

Why a robot cares:

- **Batteries**: lithium cells must not be charged below about 0 °C or run hot above about 60 °C. The battery
  management system shuts down on thermistor readings.
- **Motors and drivers**: copper windings and MOSFETs overheat under sustained load. Controllers derate the
  current limit as temperature rises, which is why a robot arm can get weaker after a long heavy task.
- **Sensor compensation**: IMUs, barometers, force sensors and even cameras drift with temperature. Factory
  calibration tables, or a temperature state in your filter, remove most of it.

## Worked example

A drone takes off at 1013.0 hPa. Ten minutes later it hovers at 10 m, but a front has moved in and the
ground-level pressure has fallen by 0.5 hPa.

1. At 10 m the true pressure is about $1013.0 - 10/8.3 = 1011.8$ hPa, minus the weather's 0.5 hPa: 1011.3 hPa.
2. Using the take-off $p_0$, the barometer reports $(1013.0 - 1011.3) \times 8.3 \approx 14$ m: 4 m too high.
3. An accelerometer bias of 0.05 m/s² with $\tau = 3$ s adds a steady error of $0.05 \times 3^2 = 0.45$ m. With
   $\tau = 15$ s it would be 11 m, which is why the filter cannot simply ignore the barometer.

**Thermistor.** A 10 kΩ NTC thermistor with $\beta = 3950$ K reads 3.6 kΩ:
$1/T = 1/298.15 + \ln(3.6/10)/3950 = 0.003354 - 0.000259 = 0.003095$, so $T \approx 323$ K = 50 °C.

## Try it yourself

1. Set the weather change to zero. How low can you get the fused error by tuning $\tau$?
2. Set τ very small and then very large. Which error appears in each case, and why?
3. Raise the accelerometer bias to 0.2 m/s². How does the best τ change?
4. A rover's battery thermistor reads 30 kΩ (10 kΩ at 25 °C, β = 3950). Is it safe to charge?

## Key takeaways

- A barometer gives altitude at about 8 m per hPa with centimetre-level short-term resolution, but drifts with the weather.
- Fuse it with the accelerometer (complementary or Kalman filter); add GNSS or a rangefinder for drift-free height.
- Underwater, pressure gives depth directly (about 1 bar per 10 m).
- Thermistors, RTDs, thermocouples and IC sensors keep batteries and motors safe and correct other sensors' temperature drift.

## Learn more

<!-- kb:resources -->
*Nothing yet.*

<!-- /kb:resources -->
