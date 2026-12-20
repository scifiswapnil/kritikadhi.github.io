---
id: dynamic-replanning
title: "Replanning: D* Lite and space-time A*"
summary: "When the map changes under you, repair the old plan instead of starting over (D* and D* Lite), and when other things move on a schedule, plan in space and time together (space-time A* and safe intervals)."
difficulty: advanced
status: draft
prerequisites: ["a-star-search"]
also_in: []
tags: [planning, replanning, d-star-lite, incremental-search, multi-agent, pythonrobotics]
resources: []
added: 2026-12-20
---

# Replanning: D\* Lite and space-time A\*

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Grid search: BFS, Dijkstra and A*](../a-star-search/index.md)</p>

<!-- /kb:meta -->

## The idea

A Mars rover plans across a map it has never seen up close. Every few metres its cameras reveal a rock the
map didn't show. Re-running [A\*](../a-star-search/index.md) from scratch each time works, but wastes almost all
of its effort recomputing parts of the plan that didn't change.

**D\*** (Stentz, 1994) and its simpler rewrite **D\* Lite** (Koenig and Likhachev, 2002) keep the search
results between replans and **repair only what the new obstacle affects**. Two ideas make it work:

1. **Search backwards from the goal.** The goal never moves; the robot does. So the stored cost-to-goal values stay valid as the robot drives.
2. **Track inconsistency.** Each cell keeps its cost $g$ and a one-step look-ahead $rhs$. When an edge changes,
   only cells where $g \ne rhs$ go back on the queue, and the repair ripples out only as far as it must.

A different kind of change is **other moving things** whose motion you know: other robots in a warehouse,
a train crossing. Then plan in **space-time**: a node is (cell, time), waiting is a move, and a cell is blocked
only at the times something occupies it. *Space-time A\** does exactly that; *safe interval path planning*
groups times into free intervals to keep the graph small; *priority-based planning* plans robots one by one,
each treating the earlier ones as moving obstacles.

## The equation

D\* Lite, searching from goal to the robot's current cell $s_\text{start}$:

$$
rhs(s) = \min_{s' \in \text{succ}(s)} \big( c(s, s') + g(s') \big),\qquad
\text{key}(s) = \Big[\, \min(g, rhs) + h(s_\text{start}, s) + k_m,\ \ \min(g, rhs) \,\Big]
$$

Cells with $g(s) \ne rhs(s)$ wait in a priority queue ordered by key. When the robot moves from $s_\text{last}$ to $s_\text{start}$ and sees changes, it adds $k_m \mathrel{+}= h(s_\text{last}, s_\text{start})$ instead of re-sorting the queue.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $g(s)$ | stored cost-to-goal | what we believed the distance from $s$ to the goal was |
| $rhs(s)$ | one-step look-ahead | what that distance *should* be given the neighbours' current values |
| $g \ne rhs$ | inconsistent cell | its belief is out of date: it needs fixing |
| $h(s_\text{start}, s)$ | heuristic | focuses repairs on cells that matter for the robot's current position |
| $k_m$ | key modifier | a running correction so old queue entries stay comparable after the robot moves |
| key | priority | fix the most important inconsistent cells first; stop once the robot's own cell is consistent |

</div>

## See it

The robot only knows walls within its sensor radius (the circle). Hidden walls are faint. Watch the plan
(dashed) bend as it discovers them. The readout compares D\* Lite's repair work with re-running A\* each time.

<div class="kb-widget" data-widget="dstar-lite"></div>

Space-time A\* handles robots that move on a known schedule. The search state is (cell, time), "wait" is a
move, and a cell is blocked only at the moments another robot is in it. Compare it with plain A\*, which plans
as if the other robots were not there.

<div class="kb-widget" data-widget="space-time-astar"></div>

**Many robots, and safe intervals.** In priority planning, three robots must share a one-cell door: each is
planned with space-time A\* against the paths already reserved by higher-priority robots. The second mode plans
one robot over (cell, safe interval) states and compares the work done with space-time A\*.

<div class="kb-widget" data-widget="multi-robot-grid"></div>

## Worked example

Corridor of cells $0..5$, goal at 5, robot at 0, unit costs. Initially $g = rhs = (5,4,3,2,1,0)$. The robot
moves to cell 1 and discovers that cell 3 is blocked. Only cells whose best neighbour went through 3 become
inconsistent: $rhs(2)$ becomes $\infty$ (if there is no other way), then cell 1's. Cells 4 and 5 are untouched:
their values are still right. A from-scratch search would redo all six.

## Try it yourself

1. Run "dead end". Count how often the plan changes. Why does the robot drive *into* the U before turning back?
2. Increase the sensor radius to 8. How does the driven path change, and why are there fewer replans?
3. Compare total expansions for D\* Lite and repeated A\* in the "maze" layout.
4. Two robots must swap places in a one-cell-wide corridor with a single side pocket. Sketch the space-time
   graph that lets one wait in the pocket.

## Key takeaways

- Incremental search reuses previous results and repairs only what changed.
- D\* Lite searches from the goal so the moving robot only shifts the heuristic ($k_m$).
- It is the classic method for navigation in partially known terrain.
- For known moving obstacles, plan over (position, time): space-time A\*, safe intervals, priority-based multi-robot planning.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DStar">DStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DStarLite">DStarLite</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/TimeBasedPathPlanning">TimeBasedPathPlanning</a> (space-time A*, safe intervals, priority-based planning) by Atsushi Sakai and contributors (MIT License). The widgets are browser re-implementations of D* Lite, space-time A*, priority-based planning and safe interval path planning.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
