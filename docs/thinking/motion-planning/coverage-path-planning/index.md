---
id: coverage-path-planning
title: "Coverage path planning"
summary: "Plan a route that passes over every free spot in an area, as a vacuum robot, lawn mower or crop sprayer must: back-and-forth sweeps, wavefront ordering, or walking around a spanning tree."
difficulty: beginner
status: draft
prerequisites: ["a-star-search"]
also_in: []
tags: [planning, coverage, boustrophedon, wavefront, spanning-tree, pythonrobotics]
resources: []
added: 2026-12-20
---

# Coverage path planning

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Grid search: BFS, Dijkstra and A*](../a-star-search/index.md)</p>

<!-- /kb:meta -->

## The idea

Most planners get from A to B. A floor-cleaning robot has to get **everywhere**. The question becomes: what
order of cells visits every free cell, with as little repetition and turning as possible?

- **Boustrophedon sweep** ("as the ox ploughs"): go up one column, step over, come down the next. When
  blocked, jump to the nearest unvisited cell. Simple, few turns; obstacles cause some repeat travel.
- **Wavefront:** compute every cell's distance to a goal cell (a breadth-first flood). Starting far away,
  always step to the unvisited neighbour that is *farthest* from the goal. You sweep in rings and finish at the goal.
- **Spiral spanning tree coverage (STC):** group cells into 2×2 blocks, build a spanning tree over the free
  blocks, then walk around the tree keeping it on one side. Every cell is visited **exactly once** and the
  robot ends where it started.

## The equation

Wavefront distance (4-connected) and the greedy rule:

$$
D(\text{goal}) = 0,\qquad D(c) = 1 + \min_{n \in \mathcal N(c)} D(n),
\qquad
c_{k+1} = \arg\max_{n \in \mathcal N(c_k),\ n \text{ unvisited}} D(n)
$$

Spanning-tree walk on the fine grid: two neighbouring cells are joined if they are in different blocks **with** a tree edge between them, or in the same block **without** a tree edge running between them. Every cell then has exactly two neighbours, so the cells form one closed loop.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $D(c)$ | wavefront distance | number of steps from cell $c$ to the goal, around obstacles |
| $\mathcal N(c)$ | neighbours | the four cells sharing a side with $c$ |
| $\arg\max D$ | farthest-first rule | keep the far-away cells for now and leave the goal region for last |
| 2×2 block | coarse cell | the unit the spanning tree is built on |
| tree edge | spanning-tree link | a corridor the walk goes down one side of and back up the other |

</div>

## See it

Green cells are covered once, orange cells were visited again.

<div class="kb-widget" data-widget="coverage"></div>

## Worked example

An empty 4×2 grid is two 2×2 blocks, A (left) and B (right), with one tree edge A–B. Start at A's bottom-left.
Within A the edge to B runs between A's two right cells, so A's right column is split: the walk goes up A's
left column, crosses to B along the top, goes down B's right column and returns along the bottom: 8 cells, 8 moves, no repeats.

## Try it yourself

1. Compare repeat visits for the three methods in "two pillars". Which is perfect and why?
2. In the L-shaped room, which method makes the fewest turns? Why do turns matter for a real mower?
3. The spanning tree needs obstacles aligned to 2×2 blocks. What happens to cells next to a pillar that isn't aligned?
4. How would you cover a 3D surface, like a ship's hull, with these ideas?

## Key takeaways

- Coverage planning orders cells to visit everything with little overlap.
- Boustrophedon sweeps are simple with few turns; obstacles add backtracking.
- Wavefront ordering uses a distance-to-goal map; spanning-tree coverage guarantees no repeats on a coarse grid.
- Real systems split the area into simple cells (cell decomposition) and sweep each.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/GridBasedSweepCPP">GridBasedSweepCPP</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/WavefrontCPP">WavefrontCPP</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/SpiralSpanningTreeCPP">SpiralSpanningTreeCPP</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
