---
id: python-for-robotics
title: "Python for robotics"
summary: "Python the way robotics uses it: the language essentials, NumPy and SciPy for vectorised maths, the classic algorithms and data structures behind planners and perception (with a map into TheAlgorithms/Python for deep study), and when to move code to C++."
difficulty: beginner
status: draft
prerequisites: []
also_in: []
tags: [python, numpy, scipy, vectorization, broadcasting, algorithms, data structures, big o, heap, priority queue, graph search, kd tree, union find, dynamic programming, rclpy, numba, profiling]
resources: [the-algorithms-python, numpy-docs, scipy-docs]
added: 2026-12-20
---

# Python for robotics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner</p>

<!-- /kb:meta -->

## The idea

Most robotics ideas are first tried in Python. It is quick to write, it has NumPy and SciPy for maths, Matplotlib for
plots, PyTorch for learning, and `rclpy` for ROS 2. The algorithms behind most lessons on this site (A*, RRT, Kalman
filters, ICP) were prototyped this way, and many robots ship Python nodes for everything that is not time-critical.

Two skills make the difference between Python that crawls and Python that flies: **thinking in arrays** (let NumPy do
the loops in C) and **picking the right algorithm and data structure** (a heap instead of a sorted list, a k-d tree instead
of comparing everything with everything). This page covers both, then gives a map into
[TheAlgorithms/Python](https://github.com/TheAlgorithms/Python), a huge open collection of readable implementations, so you
know which files are worth studying for robotics. The fast, real-time side is the
[C++ track](../c-plus-plus-compilation-and-cmake/index.md).

| Part | You will be able to… |
|---|---|
| [1. Language essentials](#1-the-language-essentials-robotics-code-uses) | read and write idiomatic robotics Python |
| [2. NumPy](#2-numpy-thinking-in-arrays) | vectorise maths and use broadcasting |
| [3. SciPy and friends](#3-scipy-and-the-scientific-stack) | reach for ready-made rotations, solvers, filters and trees |
| [4. Complexity](#4-how-fast-will-it-be-complexity) | estimate whether an algorithm fits the time budget |
| [5. Data structures](#5-data-structures-robotics-leans-on) | choose queues, heaps, hash maps, trees and union-find |
| [6. Algorithm families](#6-algorithm-families-and-where-they-run-on-a-robot) | recognise search, geometry, numerical and DP patterns |
| [7. TheAlgorithms/Python map](#7-a-robotics-map-of-thealgorithmspython) | find the right file to study |
| [8. Speed and C++](#8-making-it-fast-and-when-to-switch-to-c) | profile, accelerate, and know when to switch |
| [9. Python in ROS 2](#9-python-on-the-robot) | structure nodes, packages and tests |

## 1. The language essentials robotics code uses

```python
from dataclasses import dataclass
import math

@dataclass
class Pose2D:
    x: float
    y: float
    theta: float  # radians

    def compose(self, other: "Pose2D") -> "Pose2D":
        """self ⊕ other: apply 'other', expressed in this pose's frame."""
        c, s = math.cos(self.theta), math.sin(self.theta)
        return Pose2D(self.x + c * other.x - s * other.y,
                      self.y + s * other.x + c * other.y,
                      math.atan2(math.sin(self.theta + other.theta), math.cos(self.theta + other.theta)))
```

- **Types you use constantly**: `list` (ordered, growable), `tuple` (fixed), `dict` (key → value, average O(1) lookup),
  `set` (membership), plus `collections.deque` and `heapq` (part 5).
- **Dataclasses and type hints** make state, poses and messages self-documenting; tools like mypy and editors catch mistakes early.
- **Generators** (`yield`) stream data such as log lines or sensor frames without loading everything at once.
- **Context managers** (`with open(...)`) close files and devices even when errors happen.
- Python integers never overflow and floats are 64-bit doubles. Angles need wrapping by hand (as above), the same trap as in
  [Rotations and transforms](../../mathematics/rotations-and-transforms/index.md#2-rotation-in-2d).

## 2. NumPy: thinking in arrays

A Python `for` loop costs tens of nanoseconds per step; a NumPy operation runs the loop in compiled code at about a nanosecond per element.
So write operations on **whole arrays**:

```python
import numpy as np

# 10 000 lidar points (N×2), robot pose (x, y, θ): transform all points into the map frame at once
pts = np.random.rand(10_000, 2)
x, y, th = 1.0, 2.0, np.pi / 6
R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
pts_map = pts @ R.T + np.array([x, y])          # (N×2)(2×2) + (2,)  → broadcasting adds the translation to every row

# ranges and bearings from a 2-D scan to Cartesian points, no loop
ranges = np.full(360, 5.0); angles = np.deg2rad(np.arange(360))
xy = np.column_stack([ranges * np.cos(angles), ranges * np.sin(angles)])

# keep only points closer than 3 m: boolean masks instead of if-statements
near = xy[np.linalg.norm(xy, axis=1) < 3.0]
```

- **Shapes** are the grammar: know whether you hold an `(N, 3)` array of points or a `(3, N)` one. `@` is matrix multiplication.
- **Broadcasting** stretches size-1 dimensions to match, so adding a `(3,)` offset to an `(N, 3)` array shifts every point.
- **Linear algebra** lives in `np.linalg`: `solve` (prefer it to `inv`), `lstsq`, `eig`/`eigh`, `svd`, `cholesky`. Every one of them is
  a part of [Linear algebra essentials](../../mathematics/linear-algebra-essentials/index.md).
- **Random numbers**: `rng = np.random.default_rng(seed)`, then `rng.normal(...)`, for repeatable simulations and particle filters.
- **Views vs copies**: slicing returns a view onto the same memory; changing it changes the original. Use `.copy()` when you mean it.

## 3. SciPy and the scientific stack

| Need | Use | Background lesson |
|---|---|---|
| rotations, quaternions, Euler angles, slerp | `scipy.spatial.transform.Rotation`, `Slerp` | [Rotations and transforms](../../mathematics/rotations-and-transforms/index.md) |
| nearest neighbours | `scipy.spatial.KDTree` | [Scan matching](../../../sensing/localization-and-mapping/scan-matching/index.md) |
| convex hulls, Delaunay, Voronoi | `scipy.spatial` | [Roadmaps](../../../thinking/motion-planning/roadmap-planners/index.md) |
| least squares, minimisation, root finding | `scipy.optimize.least_squares`, `minimize`, `root` | [Optimization basics](../../mathematics/optimization-basics/index.md) |
| ODE integration | `scipy.integrate.solve_ivp` | [Differential equations](../../mathematics/differential-equations/index.md) |
| filter design, FFT, spectra | `scipy.signal` (`butter`, `sosfilt`, `welch`), `scipy.fft` | [Fourier and filtering](../../mathematics/fourier-and-filtering/index.md) |
| statistics, chi-square gates | `scipy.stats` | [Probability and Gaussians](../../mathematics/probability-and-gaussians/index.md) |
| interpolation, splines | `scipy.interpolate` (`CubicSpline`, `make_interp_spline`) | [Splines and smooth curves](../../../thinking/motion-planning/splines-and-curves/index.md) |
| sparse matrices and solvers | `scipy.sparse`, `scipy.sparse.linalg` | [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) |

Also worth knowing: Matplotlib for plots, OpenCV (`cv2`) for images and camera calibration, Open3D for point clouds, NetworkX for graphs,
Shapely for 2-D geometry, PyTorch and JAX for learning and automatic differentiation, and
[PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics), the source of many lessons on this site.

## 4. How fast will it be? Complexity

**Big-O notation** says how the work grows with the input size $, ignoring constant factors. It decides whether an algorithm
survives contact with real data sizes.

### See it

<div class="kb-widget" data-widget="algo-complexity"></div>

At a few hundred points everything is fast. At a 3-D lidar's hundred thousand points, an (n^2)$ all-pairs match takes minutes in
pure Python while an (n\log n)$ k-d tree takes milliseconds. Changing the language (Python to C++, about 50×) moves a curve down;
changing the algorithm changes its slope, which matters far more as $ grows.

| Complexity | Example | 10⁶ items at 1 ns per step |
|---|---|---|
| (1)$ | dict lookup, array index | 1 ns |
| (\log n)$ | binary search in sorted timestamps, heap push/pop | 20 ns |
| (n)$ | one pass over a scan, voxel downsampling with a hash map | 1 ms |
| (n\log n)$ | sorting, building a k-d tree, n nearest-neighbour queries | 20 ms |
| (n^2)$ | comparing every point with every other | 17 minutes |
| (n^3)$ | dense matrix solve of size $ | 30 years |
| (b^d)$ | exhaustive search, branching $, depth $ | hopeless; use heuristics (A*), sampling (RRT) or DP |

## 5. Data structures robotics leans on

| Structure | Python | Operations | Robot use |
|---|---|---|---|
| dynamic array | `list`, `np.ndarray` | index O(1), append amortised O(1) | scans, trajectories, waypoints |
| hash map / set | `dict`, `set` | insert, lookup O(1) average | visited cells in search, voxel grids, landmark IDs |
| queue (FIFO), deque | `collections.deque` | push/pop both ends O(1) | breadth-first search, sensor buffers, sliding windows |
| ring buffer | `deque(maxlen=N)` | keeps the last N | last second of IMU data, moving averages |
| binary heap / priority queue | `heapq` | push/pop O(log n), peek min O(1) | the open list of [Dijkstra and A*](../../../thinking/motion-planning/a-star-search/index.md), event scheduling |
| k-d tree | `scipy.spatial.KDTree` | build O(n log n), nearest neighbour ~O(log n) | ICP correspondences, RRT nearest node, normals |
| graph (adjacency list) | `dict[node, list[node]]`, NetworkX | neighbours O(degree) | roadmaps, pose graphs, behaviour of state machines |
| disjoint set (union-find) | small class | union/find nearly O(1) | clustering lidar points, connected regions, Kruskal's tree |
| grid | 2-D `np.ndarray` | cell access O(1) | occupancy and cost maps |
| trie, octree, quadtree | small classes or libraries | hierarchical lookup | 3-D maps (OctoMap), spatial indexing |

## 6. Algorithm families and where they run on a robot

- **Graph search**: BFS (unweighted shortest path), Dijkstra (weighted), A* (with a heuristic), bidirectional and multi-heuristic variants.
  The heart of [grid planning](../../../thinking/motion-planning/a-star-search/index.md), [roadmaps](../../../thinking/motion-planning/roadmap-planners/index.md)
  and [replanning](../../../thinking/motion-planning/dynamic-replanning/index.md).
- **Spanning trees and connectivity**: Kruskal, Prim, union-find and connected components group points into objects
  ([Clustering and shape fitting](../../../sensing/computer-vision/lidar-object-fitting/index.md)) and find regions in maps.
- **Computational geometry**: convex hull, segment intersection, point in polygon, polygon area (shoelace), line simplification
  (Ramer–Douglas–Peucker for compressing paths and map outlines), rotating calipers (minimum bounding boxes).
- **Numerical methods**: Gaussian elimination and LU, Newton–Raphson and bisection for roots, interpolation, Simpson and Runge–Kutta
  integration ([Differential equations](../../mathematics/differential-equations/index.md#7-numerical-solvers)).
- **Dynamic programming**: solve a big problem from overlapping smaller ones: Viterbi decoding (most likely state sequence in a hidden Markov
  model), shortest paths (Floyd–Warshall), minimum-cost paths on grids, value iteration, and the Riccati recursion of [LQR](../../../acting/control/lqr/index.md).
- **Search heuristics and metaheuristics**: hill climbing, simulated annealing, tabu search, genetic algorithms, ant colonies: for problems with
  no gradient, such as tour planning and coverage ([Coverage path planning](../../../thinking/motion-planning/coverage-path-planning/index.md)).
- **Signal and image processing**: FFT, IIR and Butterworth filters, convolution, Sobel and Canny edges, Harris corners, optical flow
  ([Fourier and filtering](../../mathematics/fourier-and-filtering/index.md), [Cameras](../../../sensing/sensors/cameras/index.md)).
- **Machine learning basics**: k-means, DBSCAN, PCA, linear and logistic regression, gradient descent, Q-learning ([Intelligence](../../../intelligence/index.md)).

## 7. A robotics map of TheAlgorithms/Python

[TheAlgorithms/Python](https://github.com/TheAlgorithms/Python) holds thousands of small, readable, tested implementations. Most of it is
general computer science; these are the files that matter most for robotics. Read them to understand the idea, then use the optimised
library version in real code.

| Folder or file | What to study | Robotics use on this site |
|---|---|---|
| [graphs/breadth_first_search.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/breadth_first_search.py), [graphs/dijkstra.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/dijkstra.py), [graphs/a_star.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/a_star.py) | frontier-based search | [Grid search: BFS, Dijkstra and A*](../../../thinking/motion-planning/a-star-search/index.md) |
| [graphs/bidirectional_a_star.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/bidirectional_a_star.py), [graphs/multi_heuristic_astar.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/multi_heuristic_astar.py), [graphs/greedy_best_first.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/greedy_best_first.py) | search variants and heuristics | [Hybrid A*](../../../thinking/motion-planning/hybrid-a-star/index.md), [Replanning](../../../thinking/motion-planning/dynamic-replanning/index.md) |
| [graphs/minimum_spanning_tree_kruskal.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/minimum_spanning_tree_kruskal.py), [graphs/connected_components.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/connected_components.py), [data_structures/disjoint_set/](https://github.com/TheAlgorithms/Python/tree/master/data_structures/disjoint_set) | union-find and connectivity | [Clustering lidar points](../../../sensing/computer-vision/lidar-object-fitting/index.md) |
| [graphs/travelling_salesman_problem.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/travelling_salesman_problem.py), [graphs/markov_chain.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/markov_chain.py) | tours, Markov chains | [Coverage path planning](../../../thinking/motion-planning/coverage-path-planning/index.md), [Histogram filter](../../../sensing/state-estimation/histogram-filter/index.md) |
| [data_structures/heap/](https://github.com/TheAlgorithms/Python/tree/master/data_structures/heap), [data_structures/queues/](https://github.com/TheAlgorithms/Python/tree/master/data_structures/queues) | priority queues, circular buffers | open lists, sensor buffers ([Real-time systems](../../electronics-and-embedded/real-time-systems/index.md)) |
| [data_structures/kd_tree/](https://github.com/TheAlgorithms/Python/tree/master/data_structures/kd_tree) | building and querying a k-d tree | [Scan matching](../../../sensing/localization-and-mapping/scan-matching/index.md), [RRT](../../../thinking/motion-planning/rrt/index.md) nearest node |
| [geometry/graham_scan.py](https://github.com/TheAlgorithms/Python/blob/master/geometry/graham_scan.py), [geometry/segment_intersection.py](https://github.com/TheAlgorithms/Python/blob/master/geometry/segment_intersection.py), [geometry/ramer_douglas_peucker.py](https://github.com/TheAlgorithms/Python/blob/master/geometry/ramer_douglas_peucker.py), [geometry/rotating_calipers.py](https://github.com/TheAlgorithms/Python/blob/master/geometry/rotating_calipers.py) | hulls, intersections, simplification, bounding boxes | [Shape fitting](../../../sensing/computer-vision/lidar-object-fitting/index.md), [Configuration space](../../../thinking/motion-planning/configuration-space/index.md) |
| [linear_algebra/](https://github.com/TheAlgorithms/Python/tree/master/linear_algebra) (Gaussian elimination, LU), [matrix/sherman_morrison.py](https://github.com/TheAlgorithms/Python/blob/master/matrix/sherman_morrison.py) | solving linear systems, rank-one updates | [Linear algebra essentials](../../mathematics/linear-algebra-essentials/index.md#4-solving-ax-b) |
| [maths/numerical_analysis/runge_kutta.py](https://github.com/TheAlgorithms/Python/blob/master/maths/numerical_analysis/runge_kutta.py), [newton_raphson.py](https://github.com/TheAlgorithms/Python/blob/master/maths/numerical_analysis/newton_raphson.py), [maths/euler_method.py](https://github.com/TheAlgorithms/Python/blob/master/maths/euler_method.py) | integrators and root finding | [Differential equations](../../mathematics/differential-equations/index.md#7-numerical-solvers) |
| [maths/radix2_fft.py](https://github.com/TheAlgorithms/Python/blob/master/maths/radix2_fft.py), [audio_filters/butterworth_filter.py](https://github.com/TheAlgorithms/Python/blob/master/audio_filters/butterworth_filter.py), [audio_filters/iir_filter.py](https://github.com/TheAlgorithms/Python/blob/master/audio_filters/iir_filter.py) | FFT and IIR filter design | [Fourier and filtering](../../mathematics/fourier-and-filtering/index.md) |
| [maths/monte_carlo.py](https://github.com/TheAlgorithms/Python/blob/master/maths/monte_carlo.py), [maths/gaussian.py](https://github.com/TheAlgorithms/Python/blob/master/maths/gaussian.py), [maths/entropy.py](https://github.com/TheAlgorithms/Python/blob/master/maths/entropy.py) | sampling, Gaussians, entropy | [Particle filter](../../../sensing/state-estimation/particle-filter/index.md), [Information theory](../../mathematics/information-theory/index.md) |
| [dynamic_programming/viterbi.py](https://github.com/TheAlgorithms/Python/blob/master/dynamic_programming/viterbi.py), [dynamic_programming/minimum_cost_path.py](https://github.com/TheAlgorithms/Python/blob/master/dynamic_programming/minimum_cost_path.py), [dynamic_programming/floyd_warshall.py](https://github.com/TheAlgorithms/Python/blob/master/dynamic_programming/floyd_warshall.py) | dynamic programming | [LQR](../../../acting/control/lqr/index.md), grid planning |
| [searches/simulated_annealing.py](https://github.com/TheAlgorithms/Python/blob/master/searches/simulated_annealing.py), [searches/hill_climbing.py](https://github.com/TheAlgorithms/Python/blob/master/searches/hill_climbing.py), [genetic_algorithm/](https://github.com/TheAlgorithms/Python/tree/master/genetic_algorithm), [graphs/ant_colony_optimization_algorithms.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/ant_colony_optimization_algorithms.py) | derivative-free optimisation | [Potential fields and particle swarms](../../../thinking/motion-planning/potential-fields/index.md), [Optimization basics](../../mathematics/optimization-basics/index.md#8-when-there-are-no-useful-gradients) |
| [linear_programming/simplex.py](https://github.com/TheAlgorithms/Python/blob/master/linear_programming/simplex.py) | linear programming | [Optimization basics](../../mathematics/optimization-basics/index.md#7-constraints-lagrange-kkt-and-quadratic-programs) |
| [digital_image_processing/filters/](https://github.com/TheAlgorithms/Python/tree/master/digital_image_processing/filters), [edge_detection/canny.py](https://github.com/TheAlgorithms/Python/blob/master/digital_image_processing/edge_detection/canny.py), [computer_vision/harris_corner.py](https://github.com/TheAlgorithms/Python/blob/master/computer_vision/harris_corner.py), [computer_vision/horn_schunck.py](https://github.com/TheAlgorithms/Python/blob/master/computer_vision/horn_schunck.py) | convolution, edges, corners, optical flow | [Cameras](../../../sensing/sensors/cameras/index.md), [Optical flow sensors](../../../sensing/sensors/optical-flow-sensors/index.md) |
| [machine_learning/k_means_clust.py](https://github.com/TheAlgorithms/Python/blob/master/machine_learning/k_means_clust.py), [dbscan.py](https://github.com/TheAlgorithms/Python/blob/master/machine_learning/dbscan.py), [principle_component_analysis.py](https://github.com/TheAlgorithms/Python/blob/master/machine_learning/principle_component_analysis.py), [q_learning.py](https://github.com/TheAlgorithms/Python/blob/master/machine_learning/q_learning.py) | clustering, PCA, reinforcement learning | [Point cloud normals](../../../sensing/computer-vision/point-cloud-processing/index.md), [Intelligence](../../../intelligence/index.md) |
| [electronics/wheatstone_bridge.py](https://github.com/TheAlgorithms/Python/blob/master/electronics/wheatstone_bridge.py), [charging_capacitor.py](https://github.com/TheAlgorithms/Python/blob/master/electronics/charging_capacitor.py), [ohms_law.py](https://github.com/TheAlgorithms/Python/blob/master/electronics/ohms_law.py) | circuit formulas | [Circuit basics](../../electronics-and-embedded/circuit-basics/index.md) |
| [scheduling/](https://github.com/TheAlgorithms/Python/tree/master/scheduling) | CPU scheduling policies | [Real-time systems](../../electronics-and-embedded/real-time-systems/index.md) |
| [geodesy/haversine_distance.py](https://github.com/TheAlgorithms/Python/blob/master/geodesy/haversine_distance.py) | distances on the Earth | [GNSS](../../../sensing/sensors/gnss/index.md) |
| [physics/n_body_simulation.py](https://github.com/TheAlgorithms/Python/blob/master/physics/n_body_simulation.py), [physics/period_of_pendulum.py](https://github.com/TheAlgorithms/Python/blob/master/physics/period_of_pendulum.py) | simple physics simulation | [Simulation](../../robot-software/simulation/index.md) |

A good way to use the repository: pick a lesson here, read the matching file there, re-implement it yourself with NumPy, and test your version
against SciPy or the lesson's widget.

## 8. Making it fast, and when to switch to C++

1. **Measure first**: `python -m cProfile`, `line_profiler`, or `time.perf_counter()` around suspects. The slow part is rarely where you guess.
2. **Pick a better algorithm** (part 4): the biggest win by far.
3. **Vectorise** with NumPy; replace Python loops over points with array operations.
4. **Compile hot loops** you cannot vectorise with Numba (`@njit`) or Cython.
5. **Use the GPU** for large uniform work with CuPy, PyTorch or JAX ([Accelerated robotics with GPUs](../../robot-software/accelerated-robotics-with-gpus/index.md)).
6. **Move to C++** when you need hard timing (a 1 kHz control loop), tight memory control, or embedded targets. The global interpreter lock,
   garbage collection pauses and interpreter overhead make Python unsuitable for [real-time](../../electronics-and-embedded/real-time-systems/index.md)
   loops. Common pattern: prototype in Python, port the hot node to C++ (see [C++ compilation and CMake](../c-plus-plus-compilation-and-cmake/index.md)),
   or bind C++ into Python with pybind11 or nanobind.

## 9. Python on the robot

- **ROS 2 nodes** with `rclpy` are fine for perception glue, mission logic, tools and anything at tens of hertz
  ([ROS 2 basics](../../robot-software/ros-2-basics/index.md#6-a-first-node-in-python) has a full example).
- **Environments**: one virtual environment per project (`venv` or `uv`); in ROS 2 workspaces install system dependencies with `rosdep`.
- **Tests**: `pytest` for algorithms (compare against known answers and against SciPy), and `launch_testing` for nodes.
- **Style and safety**: type hints, `ruff` for linting and formatting, and `mypy` for type checks catch most bugs before the robot does.
- **Notebooks** (Jupyter) for exploring logs and bags; turn the code into modules once it works.
- **MicroPython and CircuitPython** run on microcontrollers for simple hobby robots, but timing-critical firmware stays in C or C++
  ([Microcontrollers](../../electronics-and-embedded/microcontrollers/index.md)).

## Worked example

Downsample a 200 000-point cloud to one point per 10 cm voxel.

1. **Naive**: for each point, compare with every kept point to see if one is within 10 cm. That is (n^2)$: about \times10^{10}$ checks,
   hours in Python.
2. **Hash map**: compute each point's voxel index `tuple((p // 0.1).astype(int))` and keep the first point per key in a `dict`. That is (n)$
   but still a Python loop: about a second.
3. **Vectorised**: `keys = np.floor(pts / 0.1).astype(np.int64)`, then `np.unique(keys, axis=0, return_index=True)` returns one index per voxel.
   About 50 ms, all in compiled code.
4. **Library**: Open3D's `voxel_down_sample` does the same in C++ in a few milliseconds, and averages the points in each voxel too
   ([Point cloud sampling and normals](../../../sensing/computer-vision/point-cloud-processing/index.md)).

The algorithm change (from (n^2)$ to (n)$) bought a factor of thousands; vectorisation bought another 20.

## Try it yourself

1. In the widget, set the budget to 100 ms and Python speed (50 ns per step). What is the largest $ for (n^2)0 For (n\log n)0
2. Switch to 1 ns per step (NumPy or C++). How much bigger can each $ get? Which helps more, the language or the algorithm?
3. Rewrite the `Pose2D.compose` method above so it composes an array of N poses at once with NumPy.
4. Implement A* with `heapq` on a NumPy occupancy grid, then compare its path with [graphs/a_star.py](https://github.com/TheAlgorithms/Python/blob/master/graphs/a_star.py).
5. Use `scipy.spatial.KDTree` to find, for each point of one scan, the nearest point in another: the inner step of ICP.

## Key takeaways

- Python is the prototyping language of robotics; NumPy and SciPy provide the maths, PyTorch and JAX the learning.
- Think in arrays: vectorised NumPy is tens of times faster than Python loops.
- The right algorithm and data structure (heap, hash map, k-d tree, union-find) matter more than the language.
- TheAlgorithms/Python is a readable library of the classics; study the robotics-relevant files, then use optimised libraries in practice.
- Profile before optimising; move hard real-time and embedded code to C++.

## Learn more

<!-- kb:resources -->
- :material-code-braces: [TheAlgorithms/Python](https://github.com/TheAlgorithms/Python) <span class="kb-summary">· The Algorithms community · code · free</span><br><span class="kb-summary">Thousands of readable, tested algorithm implementations; the Python lesson maps the robotics-relevant files.</span>
- :material-book-open-variant: [NumPy documentation](https://numpy.org/doc/stable/) <span class="kb-summary">· NumPy · docs · free</span><br><span class="kb-summary">Arrays, broadcasting and linear algebra; start with the absolute beginner's guide.</span>
- :material-book-open-variant: [SciPy documentation](https://docs.scipy.org/doc/scipy/) <span class="kb-summary">· SciPy · docs · free</span><br><span class="kb-summary">Rotations, spatial trees, optimisation, integration, signal processing and sparse solvers.</span>

<!-- /kb:resources -->
