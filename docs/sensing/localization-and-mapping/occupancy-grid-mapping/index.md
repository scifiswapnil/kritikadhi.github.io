---
id: occupancy-grid-mapping
title: "Occupancy grid mapping"
summary: "Turn lidar scans into a map: split the world into cells and let every beam vote, free along its length and occupied where it hits, using log-odds so the votes simply add up."
difficulty: beginner
status: draft
order: 10
prerequisites: ["lidar-and-radar", "probability-and-gaussians"]
also_in: []
tags: [mapping, lidar, grid-map, log-odds, distance-map, pythonrobotics]
resources: []
added: 2026-12-20
---

# Occupancy grid mapping

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Lidar and radar](../../sensors/lidar-and-radar/index.md), [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md) &nbsp;·&nbsp; **Leads to:** [Dense maps: TSDF and distance fields](../dense-mapping/index.md)</p>

<!-- /kb:meta -->

## The idea

Lay graph paper over the floor. Every cell holds one number: the probability that something solid is
there. Start every cell at 50 % ("don't know"). Now fire a lidar beam. Everything the beam **passed through**
must be empty, so those cells get a little more "free". The cell where it **stopped** gets a little more
"occupied". Do this for thousands of beams from many positions and the room appears.

Two tricks make it fast and robust:

- **Log-odds.** Store $\ell = \log\frac{p}{1-p}$ instead of $p$. Then Bayes' rule becomes plain addition, and
  one bad beam can't flip a cell that many good beams agreed on.
- **Ray casting.** Walk along each beam cell by cell (Bresenham's line algorithm) to find the cells it crossed.

Once you have a grid, a **distance map** (the distance from every cell to the nearest obstacle) is one pass
away. Planners and scan matchers love it because "how close am I to a wall?" becomes a single lookup.

## The equation

$$
\ell_k(m) = \ell_{k-1}(m) +
\begin{cases}
\ell_\text{hit} & \text{if the beam ended in cell } m \\
-\ell_\text{free} & \text{if the beam passed through } m \\
0 & \text{otherwise}
\end{cases}
\qquad
p(m) = 1 - \frac{1}{1 + e^{\ell(m)}}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $m$ | a map cell | one square of the graph paper |
| $\ell(m)$ | log-odds of occupied | 0 means 50/50, positive means probably a wall, negative probably free |
| $\ell_\text{hit}$ | inverse sensor model, hit | how much one beam ending here convinces us it is solid |
| $\ell_\text{free}$ | inverse sensor model, miss | how much one beam passing through convinces us it is empty |
| $p(m)$ | probability | convert back to 0..1 for display or planning |

</div>

Adding log-odds is exactly Bayes' rule for independent cells, which is why it is so cheap: no
multiplication, no normalisation, just one addition per cell per beam.

## See it

The robot drives a loop through a small apartment, scanning as it goes. Tick "Show distance map" to colour
cells by their distance to the nearest wall.

<div class="kb-widget" data-widget="occupancy-grid"></div>

**Other grids for obstacles.** A *Gaussian grid map* stores how likely each cell is to be occupied given
uncertain obstacle points, $1 - \Phi(d/\sigma)$ for distance $d$ to the nearest point. A *distance map* stores
the distance to the nearest obstacle in every cell (negative inside obstacles for a *signed* distance field),
which planners use for instant clearance checks.

<div class="kb-widget" data-widget="grid-maps"></div>

## Worked example

$\ell_\text{hit} = 0.9$. A cell hit by three beams and passed by one ($\ell_\text{free} = 0.4$):
$\ell = 3(0.9) - 0.4 = 2.3$, so $p = 1 - 1/(1 + e^{2.3}) = 0.91$. One more contradictory pass only lowers
it to $\ell = 1.9$, $p = 0.87$: the cell remembers the majority.

## Try it yourself

1. Drop to 8 beams per scan. Which parts of the map stay grey, and why?
2. Make $\ell_\text{free}$ larger than $\ell_\text{hit}$. What happens to thin walls hit at a grazing angle?
3. Add 0.3 m of range noise. Walls thicken. How would a finer grid change this?
4. A person walks through the room. Why do log-odds clamped at ±6 (as here) help the map "forget" them?

## Key takeaways

- An occupancy grid stores, per cell, the probability that it is occupied.
- Each beam lowers the log-odds along its path and raises it at its end point; updates are additions.
- Grids assume the robot's pose is known. Estimating the pose at the same time is [SLAM](../slam/index.md).
- A distance map (distance transform) of the grid speeds up planning, collision checks and scan matching.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/lidar_to_grid_map">lidar_to_grid_map</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/ray_casting_grid_map">ray_casting_grid_map</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/gaussian_grid_map">gaussian_grid_map</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/grid_map_lib">grid_map_lib</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/DistanceMap">DistanceMap</a> by Atsushi Sakai and contributors (MIT License). The widgets are browser re-implementations.</p>

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 5, Dense Map Representations**, §5.2.1 (occupancy maps and the log-odds update) and §5.2.3
    (when to prefer occupancy over distance fields). Next lesson here:
    [Dense maps: TSDF and distance fields](../dense-mapping/index.md).
    [Open the book (PDF page 139)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-bookshelf: [Probabilistic Robotics](http://www.probabilistic-robotics.org/) <span class="kb-summary">· Sebastian Thrun, Wolfram Burgard and Dieter Fox · book</span><br><span class="kb-summary">The standard reference for Bayes filters, localization and mapping.</span>

<!-- /kb:resources -->
