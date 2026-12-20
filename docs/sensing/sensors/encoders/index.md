---
id: encoders
title: "Encoders"
summary: "How incremental and absolute encoders measure rotation, what PPR, CPR and quadrature mean, and why counts per loop limit how well you can measure slow speeds and odometry."
difficulty: beginner
status: complete
prerequisites: ["microcontrollers"]
also_in: []
tags: [encoder, quadrature, odometry, ppr, cpr, absolute encoder, incremental encoder, velocity estimation]
resources: []
added: 2026-12-20
---

# Encoders

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Microcontrollers](../../../foundations/electronics-and-embedded/microcontrollers/index.md) &nbsp;·&nbsp; **Leads to:** [Odometry](../../localization-and-mapping/odometry/index.md)</p>

<!-- /kb:meta -->

## The idea

An encoder tells you how far a shaft has turned. Picture a disc with evenly spaced slots and a light shining
through it: every slot that passes makes a pulse, and counting pulses counts the angle. Encoders sit on
almost every motor in a robot: wheels, arm joints, steering racks, gimbals.

Two families:

- **Incremental** encoders output pulses. You count them from wherever you started, so you lose the angle at
  power-off and need to **home** the joint (drive to a switch or use the once-per-turn **index** pulse).
- **Absolute** encoders output the angle itself as a number (for example 14 bits = 16384 positions per turn),
  over SPI, SSI, BiSS or similar. They know where they are at power-up. **Multi-turn** versions also count
  revolutions.

They can be **optical** (slotted disc and light, very fine), **magnetic** (a magnet and a Hall-effect chip,
cheap and dirt-proof, typical on hobby and robot joints), or **capacitive**. The three Hall sensors inside a
brushless motor are a very coarse encoder used for commutation.

### Quadrature: direction for free

An incremental encoder has two channels, **A** and **B**, offset by a quarter of a cycle. If A rises before B
you are turning one way; if B leads, the other. Counting **every edge** of both channels gives four counts per
line, called ×4 decoding. Microcontrollers often have a hardware quadrature decoder so no pulse is missed.

## The equation

With $\text{PPR}$ lines on the disc and ×4 decoding, the counts per revolution and angle are

$$
C = 4\,\text{PPR}, \qquad \theta = \frac{2\pi\,n}{C}
$$

Speed is usually estimated by counting ticks over one control period $T_s$ (the "M method"):

$$
\hat\omega_k = \frac{2\pi\,(n_k - n_{k-1})}{C\,T_s}, \qquad \Delta\omega = \frac{2\pi}{C\,T_s}
$$

For a wheel of radius $r$ behind a gearbox of ratio $G$ (motor turns per wheel turn), the distance per count is

$$
\Delta s = \frac{2\pi r}{G\,C}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| PPR | pulses (lines) per revolution | slots on the disc, as printed on the datasheet. Some vendors write CPR when they mean PPR, so check. |
| $C$ | counts per revolution | edges you actually count, 4 × PPR with quadrature |
| $n_k$ | count at step $k$ | the running total from the decoder |
| $T_s$ | control period | how often you read the counter, e.g. 1 ms |
| $\Delta\omega$ | speed resolution | the smallest speed step you can see: one extra count in one period |
| $G,\ r$ | gear ratio, wheel radius | a motor-side encoder gets $G$ times finer at the wheel |

</div>

The speed estimate jumps in steps of $\Delta\omega$. At high speed that is negligible; at low speed you may
see 0, 1, 0, 1 counts per period, and the speed looks like noise. Fixes: a finer encoder, a longer window,
measuring the **time between pulses** instead (the "T method"), or a small Kalman filter on angle and speed.

## See it

The wheel speeds up and slows down smoothly. The blue staircase is what you get by counting ticks each loop.

<div class="kb-widget" data-widget="encoder-velocity"></div>

## Worked example

A 1024-line encoder on a motor, ×4 decoding, 30:1 gearbox, 5 cm wheel radius, read at 1 kHz.

1. $C = 4096$ counts per motor turn, so $30 \times 4096 = 122{,}880$ counts per wheel turn.
2. Distance per count: $2\pi (0.05) / 122{,}880 \approx 2.6\ \mu$m. Resolution is not the problem.
3. Wheel speed resolution: $2\pi / (122{,}880 \times 0.001) \approx 0.051$ rad/s, or 2.6 mm/s at the rim.

The real limits of wheel odometry are elsewhere: a wheel radius off by 1% gives 1 m of error every 100 m,
two wheels of slightly different size make the robot think it is turning, and wheels slip on dust, carpet
edges and during hard acceleration. Those errors grow without bound, which is why
<span class="kb-missing" title="not written yet">odometry</span> is fused with an [IMU](../imu/index.md),
lidar or GNSS in a [Kalman filter](../../state-estimation/kalman-filter/index.md).

## Datasheet words

| Term | What to know |
|---|---|
| Resolution (PPR, CPR, bits) | lines per turn, counts per turn, or bits for an absolute encoder ($2^{14} = 16384$) |
| Accuracy | how far the reported angle can be from the true one, in arcminutes. Can be much worse than the resolution, especially on magnetic encoders with an off-centre magnet. |
| Max speed / max frequency | above this the decoder misses pulses. Check PPR × rpm / 60 against the input frequency limit. |
| Output type | open collector, push-pull, or differential (RS-422) line driver. Use differential for long cables near motors. |
| Index (Z) | one pulse per turn, for homing |
| Interface (absolute) | SPI, SSI, BiSS-C, EnDat, CAN. Latency and update rate matter for control. |

## Try it yourself

1. Set 64 lines without quadrature at 1 kHz. At what speed does the staircase become a usable estimate?
2. Turn ×4 decoding on. How much does the speed resolution improve?
3. Halve the loop rate. Why does the speed estimate get *better* at low speed even though you read less often?
4. A robot with 10 cm diameter wheels is driven 10 m. One wheel is actually 0.5% larger. Roughly how far off
   is the heading if the track width is 40 cm? (Hint: the difference in distance is 5 cm.)

## Key takeaways

- Incremental encoders count pulses and need homing; absolute encoders report the angle directly.
- Quadrature (A and B in quarter-phase) gives direction and four counts per line.
- Speed from counts per loop has a resolution of $2\pi/(C\,T_s)$: slow speeds need more counts or a longer window.
- Encoder resolution is rarely the limit of odometry; wheel slip and size errors are, so we fuse it with other sensors.

## Learn more

<!-- kb:resources -->
*Nothing yet.*

<!-- /kb:resources -->
