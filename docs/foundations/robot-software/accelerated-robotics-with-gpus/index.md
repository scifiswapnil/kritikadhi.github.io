---
id: accelerated-robotics-with-gpus
title: "Accelerated robotics with GPUs"
summary: "Why GPUs speed up perception, planning, simulation and learning: data parallelism, the CUDA programming model, memory and copy costs, inference optimisation, embedded Jetson boards, and the GPU-accelerated ROS 2 packages that put it together."
difficulty: intermediate
status: draft
order: 4
prerequisites: ["linear-algebra-essentials", "ros-2-basics"]
also_in: []
tags: [gpu, cuda, parallel computing, simt, kernel, memory bandwidth, tensorrt, quantization, jetson, isaac ros, nitros, nvblox, cuvslam, curobo, mppi, cupy, pytorch, edge ai]
resources: [nvidia-physical-ai-learning, cuda-programming-guide, isaac-ros-docs]
added: 2026-12-20
---

# Accelerated robotics with GPUs

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Linear algebra essentials](../../mathematics/linear-algebra-essentials/index.md), [ROS 2 basics](../ros-2-basics/index.md)</p>

<!-- /kb:meta -->

## The idea

A camera produces two million pixels thirty times a second. A 3-D lidar produces hundreds of thousands of points.
A sampling-based controller wants to try thousands of possible futures every 20 ms. Each of those is the **same small
calculation repeated on a huge number of independent items**. A CPU has a handful of very clever cores that do things
one after another; a **GPU** has thousands of simple lanes that do the same thing to many items at once.

That is why modern robots carry GPUs: for neural-network perception, for mapping and planning that used to be too slow
to run live, and for simulation and learning at a scale no CPU cluster can match cheaply. This page explains what kind
of work speeds up, what slows it down (usually moving data, not computing it), and how the robotics software stack uses it.

| Part | You will be able to… |
|---|---|
| [1. CPU vs GPU](#1-cpu-vs-gpu) | tell which work belongs on which processor |
| [2. What parallelises in robotics](#2-what-parallelises-in-robotics) | spot GPU-friendly problems across the pillars |
| [3. The programming model](#3-the-cuda-programming-model) | read a CUDA kernel and its thread layout |
| [4. Memory is the bottleneck](#4-memory-is-usually-the-bottleneck) | avoid copies and use bandwidth well |
| [5. Neural-network inference](#5-running-neural-networks-fast) | speed up models with TensorRT and quantisation |
| [6. Embedded GPUs](#6-gpus-on-the-robot) | size a Jetson-class computer for a robot |
| [7. The accelerated ROS 2 stack](#7-the-accelerated-ros-2-stack) | know what Isaac ROS and friends provide |
| [8. Using it from Python](#8-using-gpus-from-python-and-c) | get speed-ups without writing CUDA |

## 1. CPU vs GPU

| | CPU | GPU |
|---|---|---|
| cores | 4–64 big cores, each fast and independent | thousands of small lanes in groups that execute in lockstep |
| good at | branching logic, irregular work, low latency on one task | the same operation on many data items (data parallelism) |
| memory | large caches, moderate bandwidth | huge bandwidth, smaller caches, high latency per access |
| robotics jobs | behaviour logic, graph search, state machines, small filters, ROS plumbing | images, point clouds, neural networks, ray casting, rollouts, physics batches |

### See it

<div class="kb-widget" data-widget="gpu-parallel"></div>

With a million items, the GPU wins by a large factor. Drop to a few hundred and the CPU wins, because the GPU pays a fixed cost to
launch work and to copy the data across. The lessons: **batch** work into big uniform chunks, and **keep data on the GPU** from the
sensor to the result instead of copying it back and forth.

## 2. What parallelises in robotics

| Problem | The parallel part | Lessons |
|---|---|---|
| image processing, rectification, stereo | every pixel independently | [Cameras](../../../sensing/sensors/cameras/index.md), [Depth cameras](../../../sensing/sensors/depth-cameras/index.md) |
| neural-network perception (detection, segmentation, depth) | huge matrix multiplications ([Linear algebra](../../mathematics/linear-algebra-essentials/index.md)) | [Computer vision](../../../sensing/computer-vision/index.md) |
| point-cloud filtering, normals, voxelisation | every point or voxel | [Point cloud sampling and normals](../../../sensing/computer-vision/point-cloud-processing/index.md) |
| scan matching | every correspondence, every cell | [Scan matching: ICP and NDT](../../../sensing/localization-and-mapping/scan-matching/index.md) |
| 3-D mapping, distance fields | every voxel updated from every depth pixel | [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md) |
| particle filters | every particle's prediction and weight | [Particle filter](../../../sensing/state-estimation/particle-filter/index.md) |
| sampling-based MPC (MPPI) | thousands of rollouts of the vehicle model | [Model predictive control](../../../acting/control/model-predictive-control/index.md) |
| motion planning and collision checking | many configurations or trajectory candidates at once | [RRT](../../../thinking/motion-planning/rrt/index.md), [Configuration space](../../../thinking/motion-planning/configuration-space/index.md) |
| physics simulation and RL | thousands of environments stepped together | [Simulation](../simulation/index.md), [Intelligence](../../../intelligence/index.md) |

What does **not** parallelise well: long chains where each step depends on the previous one (a single Kalman filter, a single A* search),
branchy decision logic, and tiny problems.

## 3. The CUDA programming model

You write a **kernel**: a function that describes what *one* thread does to *one* item. The GPU launches it on a grid of threads.

```cpp
// Transform every lidar point into the map frame: p' = R p + t
__global__ void transform(const float3* in, float3* out, int n, Mat3 R, float3 t) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;   // which point am I?
  if (i < n) out[i] = R * in[i] + t;
}
// launch: enough blocks of 256 threads to cover n points
transform<<<(n + 255) / 256, 256>>>(d_in, d_out, n, R, t);
```

- **Threads** are grouped into **blocks** (up to 1024 threads) that can share fast on-chip memory and synchronise; blocks form a **grid**.
- The hardware runs threads in groups of 32 called **warps**, in lockstep. If threads in a warp take different branches, both branches run one
  after another (**divergence**), so keep code paths uniform.
- Many thousands of threads are in flight at once, so while some wait for memory, others compute. That hides memory latency, but only if
  there is enough work: another reason small jobs do not speed up.
- **Streams** let copies and kernels overlap, so the next camera frame uploads while the current one is processed.

The rotation-and-translation in that kernel is exactly the homogeneous transform from
[Rotations and transforms](../../mathematics/rotations-and-transforms/index.md#7-homogeneous-transforms), applied to every point at once.

## 4. Memory is usually the bottleneck

Most robotics kernels do little arithmetic per byte, so they are limited by **memory bandwidth**, not compute.

- **Copies across PCIe** (desktop GPU) run at tens of GB/s, far slower than the GPU's own memory (hundreds of GB/s to a few TB/s). A pipeline that
  copies every image to the GPU, back for a ROS message, and to the GPU again for the next node can spend more time copying than computing.
- **Jetson-class** boards share one physical memory between CPU and GPU, so copies can be avoided entirely with unified or pinned memory, if the
  software is written for it.
- **Coalescing**: neighbouring threads should read neighbouring addresses so the hardware fetches them in one transaction. Store point clouds as
  structure-of-arrays (all x, then all y) or packed float4 rather than scattered objects.
- **Shared memory** (fast, per block) holds data that many threads in a block reuse, such as an image tile for a convolution.

A good rule: estimate bytes moved and divide by bandwidth before optimising arithmetic.

## 5. Running neural networks fast

Perception networks are trained in frameworks such as PyTorch, then deployed with an inference engine:

1. **Export** the model (often to ONNX).
2. **Optimise** with TensorRT (or a similar compiler): fuse layers, pick the fastest kernels for this exact GPU, plan memory.
3. **Lower precision**: FP16 roughly doubles speed with almost no accuracy loss; INT8 or FP8 **quantisation** is faster again but needs calibration
   data to keep accuracy. Newer GPUs add even lower-precision formats for large models.
4. **Batch and pipeline**: process several cameras together, and overlap pre-processing, inference and post-processing.
5. Measure **latency** (one frame through the pipeline), not just throughput, because the controller cares about how old the result is
   ([Real-time systems](../../electronics-and-embedded/real-time-systems/index.md#8-why-timing-matters-to-control-and-estimation)).

Some embedded chips also include fixed-function accelerators (deep-learning accelerators, vision accelerators, video encoders) that run parts
of the pipeline at lower power than the GPU.

## 6. GPUs on the robot

Robots run GPUs within a **power and thermal budget**. Embedded modules such as NVIDIA's Jetson family (Orin, and the newer Thor for humanoids
and other demanding robots) put CPU cores, a GPU, accelerators and shared memory in a module that draws roughly 10 to 130 W depending on the
model and power mode. Practical points:

- Choose by the full pipeline's needs: cameras × resolution × frame rate × network size, plus mapping and planning, with margin.
- Power modes trade speed for watts; check the [power budget](../../electronics-and-embedded/circuit-basics/index.md#9-power-batteries-and-regulators)
  and cooling, because a hot module throttles exactly when the robot is busiest.
- Keep hard real-time loops on a microcontroller; the GPU computer sends setpoints ([Microcontrollers](../../electronics-and-embedded/microcontrollers/index.md#9-microcontroller-or-computer)).
- Desktop and cloud GPUs are for training, large simulations and offline data processing.

## 7. The accelerated ROS 2 stack

Plain ROS 2 messages live in CPU memory, so a naive GPU pipeline copies at every node. GPU-aware ROS 2 packages avoid that:

| Component | What it provides | Classic lesson it accelerates |
|---|---|---|
| Isaac ROS NITROS / type adaptation | passes GPU buffers between nodes in the same process without copies | [ROS 2 basics](../ros-2-basics/index.md) |
| image pipeline, stereo depth, rectification | per-pixel work on the GPU | [Cameras](../../../sensing/sensors/cameras/index.md), [Depth cameras](../../../sensing/sensors/depth-cameras/index.md) |
| cuVSLAM | GPU visual-inertial odometry and SLAM | [SLAM](../../../sensing/localization-and-mapping/slam/index.md), [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md) |
| nvblox | live 3-D reconstruction and distance fields, exported as Nav2 costmaps | [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md) |
| DNN inference nodes (TensorRT) | object detection, segmentation, pose estimation | [Computer vision](../../../sensing/computer-vision/index.md) |
| cuMotion / cuRobo | GPU motion generation and collision checking for arms, as a MoveIt planner | [RRT](../../../thinking/motion-planning/rrt/index.md), [Trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md) |
| Nav2 MPPI controller | thousands of rollouts per cycle (vectorised on CPU, a natural fit for GPUs) | [Model predictive control](../../../acting/control/model-predictive-control/index.md) |
| Isaac Sim / Isaac Lab | GPU physics and rendering for simulation and learning | [Simulation](../simulation/index.md) |

NVIDIA's free [Physical AI learning](https://docs.nvidia.com/learning/physical-ai/) courses walk through these tools in order.

## 8. Using GPUs from Python and C++

You rarely need to write CUDA by hand:

| Tool | Use |
|---|---|
| PyTorch, JAX | tensors on the GPU, automatic differentiation, batching; good for MPPI, particle filters and learning, not just networks |
| CuPy | a NumPy look-alike that runs on the GPU |
| Numba (CUDA) | write kernels in Python |
| Open3D, cuPCL-style libraries | point-cloud processing |
| CV-CUDA, VPI, OpenCV CUDA module | image processing |
| Warp | Python-written GPU kernels for simulation and geometry |
| Thrust, CUB (C++) | parallel sort, scan, reduce on the GPU |

Start by vectorising: write the operation for a whole array at once (NumPy style), then move the arrays to the GPU.

## Worked example

Transforming and voxel-filtering a 3-D lidar scan of 250 000 points at 20 Hz.

1. Work per scan: each point needs a $3\times3$ rotation and an add (about 15 floating-point operations) plus a hash into a voxel grid.
2. Data per scan: 250 000 points × 16 bytes = 4 MB. At 20 Hz that is 80 MB/s in, before anything else.
3. A CPU core at roughly 1 ns per simple operation takes about 4–8 ms per scan for the transform and hashing on one core: workable, but it competes
   with everything else.
4. A GPU does the arithmetic in well under 1 ms. If the scan is copied over PCIe at about 10 GB/s, the copy itself costs about 0.4 ms each way, so the
   win is real but modest if you copy back afterwards.
5. The big win comes from keeping the cloud on the GPU for the next steps too (ground removal, clustering, a costmap or distance field), which is what
   GPU-aware pipelines do.

## Try it yourself

1. In the widget, find the number of items where the GPU starts to beat 8 CPU cores. How does it change if you untick "count the copy"?
2. Which of these would you move to a GPU: an EKF with 15 states, a particle filter with 50 000 particles, A* on a 200 × 200 grid, MPPI with 2000 rollouts? Why?
3. A kernel reads 12 bytes and does 10 operations per point. On a GPU with 200 GB/s and 20 TFLOP/s, is it limited by memory or compute?
4. Why does INT8 quantisation need calibration data, while FP16 usually does not?
5. Sketch a camera → detection → 3-D position pipeline and mark every place data could be copied between CPU and GPU.

## Key takeaways

- GPUs win on data-parallel work: the same small operation on many independent items.
- Pixels, points, rollouts, particles and neural networks parallelise; long sequential chains and branchy logic do not.
- Moving data usually costs more than computing it: batch work and keep data on the GPU end to end.
- Deploy networks with an optimiser such as TensorRT and lower precision, and measure latency, not just throughput.
- Embedded GPU computers bring this to the robot within a power budget; real-time loops stay on microcontrollers.
- GPU-aware ROS 2 packages (Isaac ROS, nvblox, cuVSLAM, cuMotion) and simulators (Isaac Sim, Isaac Lab) package these ideas for robots.

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Physical AI Learning](https://docs.nvidia.com/learning/physical-ai/) <span class="kb-summary">· NVIDIA · course · free</span><br><span class="kb-summary">Self-paced courses on Isaac Sim, Isaac Lab, Isaac ROS and robot learning, from first robot to sim-to-real.</span>
- :material-book-open-variant: [CUDA C++ Programming Guide](https://docs.nvidia.com/cuda/cuda-c-programming-guide/) <span class="kb-summary">· NVIDIA · docs · free</span><br><span class="kb-summary">Threads, blocks, memory hierarchy and how to write fast GPU kernels.</span>
- :material-book-open-variant: [Isaac ROS](https://nvidia-isaac-ros.github.io/) <span class="kb-summary">· NVIDIA · docs · free</span><br><span class="kb-summary">GPU-accelerated ROS 2 packages for perception, SLAM and navigation on Jetson.</span>

<!-- /kb:resources -->
