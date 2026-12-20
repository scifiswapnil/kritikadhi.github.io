---
id: real-time-systems
title: "Real-time systems"
summary: "Deadlines, latency and jitter; periodic tasks, worst-case execution time and utilisation; rate-monotonic and EDF scheduling; priority inversion; RTOS building blocks; and real-time Linux and ROS 2 control loops."
difficulty: intermediate
status: draft
order: 4
prerequisites: ["microcontrollers"]
also_in: []
tags: [real time, deadline, latency, jitter, wcet, scheduling, rate monotonic, edf, utilization, priority inversion, priority inheritance, rtos, freertos, zephyr, preempt_rt, sched_fifo, ros2_control]
resources: [freertos-docs, linux-rt-docs, ros2-realtime-docs]
added: 2026-12-20
---

# Real-time systems

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Microcontrollers](../microcontrollers/index.md)</p>

<!-- /kb:meta -->

## The idea

"Real-time" does not mean fast. It means **on time, every time**. A balancing robot's controller that usually runs
in 0.2 ms but once a minute takes 30 ms will fall over once a minute. A slower controller that always finishes in 2 ms
will not. In a real-time system, a correct answer delivered late is a wrong answer.

Robots are full of these deadlines: read the IMU before the next sample arrives, update the motor current every 50 µs,
send joint commands every millisecond, stop within 100 ms of an e-stop. This page gives the vocabulary, the one
scheduling result everyone uses, the classic bug that nearly lost a Mars rover, and how real-time works on
microcontrollers, on Linux and in ROS 2.

| Part | You will be able to… |
|---|---|
| [1. Deadlines](#1-deadlines-latency-and-jitter) | tell hard, firm and soft real-time apart, and latency from jitter |
| [2. Periodic tasks](#2-periodic-tasks-and-worst-case-execution-time) | describe a workload with periods and worst-case times |
| [3. Scheduling](#3-scheduling) | use rate-monotonic and EDF, and the utilisation test |
| [4. Sharing safely](#4-sharing-resources-and-priority-inversion) | avoid races and priority inversion |
| [5. An RTOS](#5-what-an-rtos-gives-you) | use tasks, queues, mutexes and timers |
| [6. Real-time Linux](#6-real-time-on-linux) | configure PREEMPT_RT, priorities and CPU isolation |
| [7. ROS 2 control loops](#7-real-time-in-ros-2) | see where real-time fits in a ROS 2 robot |
| [8. Why timing matters to control](#8-why-timing-matters-to-control-and-estimation) | relate delay and jitter to stability |

## 1. Deadlines, latency and jitter

| Kind | Missing a deadline… | Example |
|---|---|---|
| hard | is a failure, possibly dangerous | motor current loop, airbag, e-stop |
| firm | makes that result worthless, but the system survives an occasional miss | a control update that arrives after the next one is due |
| soft | degrades quality | video frames, map updates, a user interface |

- **Latency**: time from an event (sample ready, command sent) to the response.
- **Jitter**: how much that time *varies*. A loop meant to run every 1 ms that sometimes runs at 0.7 and sometimes at 1.4 ms has
  jitter, and controllers tuned for exactly 1 ms behave worse.
- **Throughput**: how much work per second. Desktop systems optimise throughput; real-time systems optimise the **worst case**.

## 2. Periodic tasks and worst-case execution time

Most robot work is periodic. Describe each task $i$ by its **period** $T_i$, its **worst-case execution time** (WCET) $C_i$ and its
**deadline** $D_i$ (usually $D_i = T_i$: finish before the next release). The **utilisation** is the fraction of the CPU it needs:

$$
U = \sum_i \frac{C_i}{T_i}
$$

$U > 1$ is impossible on one core whatever you do. WCET is the hard part: caches, branch prediction, interrupts and memory allocation make
execution time vary. Measure it under worst-case load (with tracing or a scope on a toggled pin), add margin, and avoid things with
unbounded time inside periodic tasks: dynamic memory allocation, unbounded loops, blocking I/O, printing to a console.

## 3. Scheduling

**Cyclic executive**: a fixed timetable repeated forever ("at 0 ms read IMU, at 0.2 ms run filter…"). Simple and predictable, rigid to change.

**Fixed-priority preemptive, rate-monotonic (RM)**: give the shortest period the highest priority. A ready higher-priority task immediately
preempts a lower one. Liu and Layland proved that for $n$ independent periodic tasks, RM meets every deadline if

$$
U \le n\left(2^{1/n} - 1\right) \qquad (n = 1: 100\%,\ n = 2: 82.8\%,\ n = 3: 78.0\%,\ n\to\infty: 69.3\%)
$$

It is a sufficient test: sets above the bound may still be schedulable, and response-time analysis can check exactly.

**Earliest deadline first (EDF)**: always run the job whose deadline is nearest. It can use up to 100% of the CPU, but when overloaded it can
miss deadlines all over the place instead of only in low-priority tasks.

### See it

<div class="kb-widget" data-widget="rt-scheduler"></div>

Three tasks: a 200 Hz control loop, a 100 Hz estimator and a 40 Hz logger. Under rate-monotonic scheduling the control loop is never late until
utilisation gets close to 100%; misses land on the logger first. Switch to **non-preemptive FIFO**, like a simple main loop that runs each job to
completion, and lengthen the logging job: the control loop starts missing deadlines even at low utilisation, because it has to wait for the logger to
finish. That is why time-critical work goes in an interrupt or a high-priority task.

## 4. Sharing resources and priority inversion

Tasks share data (the latest state estimate) and devices (a SPI bus). Without protection, a task preempted halfway through writing can leave
half-updated data for another to read: a **race condition**. Protect shared data with a **mutex** (only one task inside at a time), keep the protected
section short, or avoid sharing with message **queues** and double buffers.

Mutexes bring a trap. **Priority inversion**: a low-priority task holds a mutex; a high-priority task waits for it; a medium-priority task, which needs
neither, preempts the low one, so the high-priority task is stuck behind a medium one indefinitely. In 1997 the Mars Pathfinder lander kept resetting
because of exactly this, until engineers enabled **priority inheritance** remotely: while a low-priority task holds a mutex that a higher-priority task
wants, it temporarily runs at the higher priority. Use mutexes with priority inheritance (or priority ceiling) in real-time code.

## 5. What an RTOS gives you

A **real-time operating system** on a microcontroller ([FreeRTOS](https://www.freertos.org/), Zephyr, NuttX, ChibiOS) provides:

| Building block | What it does |
|---|---|
| tasks (threads) with priorities | independent loops, preemptive scheduling, each with its own stack |
| delay until | sleep until an absolute time, so a loop keeps its period without drift |
| queues | pass messages between tasks and from ISRs, safely |
| semaphores and mutexes | signal events, protect resources (with priority inheritance) |
| software timers | call a function after a delay or periodically |
| tick or tickless timing | a periodic tick, or sleep until the next event to save power |

A typical flight controller runs the gyro read and attitude controller as the highest-priority task at 1–8 kHz, position control lower, telemetry and
logging lowest. PX4 runs on NuttX; ArduPilot on ChibiOS. [micro-ROS](../../robot-software/ros-2-basics/index.md) runs on top of FreeRTOS, Zephyr or NuttX.

## 6. Real-time on Linux

Standard Linux optimises throughput and can pause any thread for milliseconds. For control loops on a Linux computer:

1. **PREEMPT_RT**: the real-time patch set, now part of the mainline kernel since 6.12, makes almost all kernel code preemptible. Worst-case scheduling
   latency drops from milliseconds to tens of microseconds on suitable hardware.
2. **Real-time scheduling classes**: run the control thread with `SCHED_FIFO` at a high priority (`chrt`, or `pthread_setschedparam`). Normal threads
   can no longer preempt it.
3. **Lock memory** (`mlockall`) and pre-allocate everything before the loop starts, so no page faults or allocations happen inside it.
4. **Isolate CPUs**: dedicate a core to the control thread (`isolcpus`, `taskset`, cgroups) and keep interrupts off it.
5. **Sleep on absolute deadlines** with `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, …)`. Use monotonic clocks, never wall-clock time, for timing.
6. **Measure**: `cyclictest` reports worst-case latency under load; watch for SMIs, power-saving states and frequency scaling, which add spikes.

## 7. Real-time in ROS 2

ROS 2 was designed so real-time code is possible, but not everything in it is real-time:

- **ros2_control** runs the hardware read → controllers → hardware write loop in one dedicated real-time thread at a fixed rate (often 100 Hz – 1 kHz), and
  uses lock-free buffers to exchange commands with the non-real-time ROS world ([Navigation and manipulation stacks](../../robot-software/navigation-and-manipulation-stacks/index.md)).
- **Executors** decide which callbacks run when. Put time-critical callbacks in their own callback group and executor thread with real-time priority.
- **DDS** middleware and the network are not hard real-time; treat topic data as "latest value" with timestamps, not as a timing source.
- Hard loops (current control, joint-level PID) stay on microcontrollers or drive firmware; ROS 2 sends setpoints.

## 8. Why timing matters to control and estimation

- A **delay** of $t_d$ in a feedback loop adds a phase lag of $\omega t_d$ at frequency $\omega$, eating phase margin. A loop that is stable with 1 ms of delay
  can oscillate with 10 ms ([Fourier and filtering, part 8](../../mathematics/fourier-and-filtering/index.md#8-the-price-of-filtering-delay)).
- **Jitter** means the controller's discrete model ($\Phi = e^{A\Delta t}$, [Differential equations](../../mathematics/differential-equations/index.md#6-the-matrix-exponential-and-discretisation))
  is wrong whenever $\Delta t$ differs from the design value. Use the measured $\Delta t$ in integrators and filters.
- **Late sensor data** must be fused at the time it was measured, not when it arrived ([Communication buses](../communication-buses/index.md#8-time-synchronisation)).
  Filters handle this by buffering and re-processing, or by predicting the measurement back in time.

| Loop | Typical rate | Usually runs on |
|---|---|---|
| motor current (FOC) | 10–40 kHz | motor driver MCU, in an ISR |
| joint position / velocity | 1–10 kHz | drive MCU or EtherCAT master |
| drone attitude | 0.5–8 kHz | flight-controller RTOS |
| whole-body or arm control | 100 Hz – 1 kHz | real-time Linux thread (ros2_control) |
| [MPC](../../../acting/control/model-predictive-control/index.md), [path tracking](../../../acting/control/path-tracking/index.md) | 10–100 Hz | Linux, high priority |
| localisation, mapping | 10–30 Hz | Linux, normal priority |
| global planning | 0.1–10 Hz | Linux, normal priority |

## Worked example

An MCU runs three tasks: attitude control ($C = 0.3$ ms every 1 ms), state estimation ($C = 0.8$ ms every 4 ms) and telemetry ($C = 2$ ms every 20 ms).

1. Utilisation: $0.3/1 + 0.8/4 + 2/20 = 0.30 + 0.20 + 0.10 = 0.60$.
2. RM bound for three tasks: 0.780. Since $0.60 \le 0.780$, rate-monotonic priorities (attitude > estimation > telemetry) guarantee every deadline.
3. Now the telemetry task blocks on a slow UART write for 3 ms while holding the mutex for the shared state. If attitude control needs that mutex, it can
   wait up to 3 ms and miss three deadlines. Fix: copy the state into a local buffer while holding the mutex (microseconds), then write the UART without it.
4. Add priority inheritance to the mutex so a medium-priority task can never stretch that wait.

## Try it yourself

1. In the widget, raise the control loop's compute time until it starts missing deadlines under rate-monotonic scheduling. What is the utilisation then?
2. Keep utilisation around 60% but make the logging job long (15 ms). Compare the two schedulers. Which task suffers under FIFO?
3. Find a task set above the 78% bound that still meets every deadline under RM. Why is that allowed?
4. Why should a real-time loop sleep until an absolute time rather than sleep for a fixed duration after its work?
5. List three operations that should never appear inside a 1 kHz control callback.

## Key takeaways

- Real-time means predictably on time; design for the worst case, not the average.
- Describe work as periodic tasks with periods and worst-case execution times; utilisation above 100% is impossible.
- Rate-monotonic priorities are safe below the Liu–Layland bound; EDF can use the whole CPU.
- Protect shared data briefly, and use priority inheritance to avoid priority inversion.
- Hard loops live on microcontrollers; Linux can host firm loops with PREEMPT_RT, SCHED_FIFO, locked memory and isolated cores.
- Delay and jitter directly degrade control and estimation, so timestamp everything and use the real $\Delta t$.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [FreeRTOS](https://www.freertos.org/) <span class="kb-summary">· FreeRTOS / AWS · docs · free</span><br><span class="kb-summary">The most widely used microcontroller RTOS, with tasks, queues, semaphores and priorities.</span>
- :material-book-open-variant: [Real-time Linux (PREEMPT_RT)](https://wiki.linuxfoundation.org/realtime/start) <span class="kb-summary">· Linux Foundation · docs · free</span><br><span class="kb-summary">How the PREEMPT_RT patch makes Linux suitable for real-time control.</span>
- :material-book-open-variant: [ROS 2 real-time working group](https://ros-realtime.github.io/) <span class="kb-summary">· ROS Real-Time Working Group · docs · free</span><br><span class="kb-summary">Guides and tools for real-time ROS 2 systems.</span>
- :material-book-open-variant: [Zephyr RTOS documentation](https://docs.zephyrproject.org/latest/) <span class="kb-summary">· Zephyr Project · docs · free</span><br><span class="kb-summary">An open real-time OS for microcontrollers, with drivers for hundreds of boards.</span>

<!-- /kb:resources -->
