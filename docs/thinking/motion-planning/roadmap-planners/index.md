---
id: roadmap-planners
title: "Roadmaps: PRM, Voronoi and visibility graphs"
summary: "Build a reusable network of free points once, then answer any start-to-goal query with a quick graph search. Random samples (PRM), maximum-clearance ridges (Voronoi) or obstacle corners (visibility graph) give different trade-offs."
difficulty: intermediate
status: draft
prerequisites: ["configuration-space", "a-star-search"]
also_in: []
tags: [planning, roadmap, prm, voronoi, visibility-graph, pythonrobotics]
resources: []
added: 2026-12-20
---

# Roadmaps: PRM, Voronoi and visibility graphs

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Configuration space](../configuration-space/index.md), [Grid search: BFS, Dijkstra and A*](../a-star-search/index.md)</p>

<!-- /kb:meta -->

## The idea

A city's road map lets you plan any trip without re-surveying the city. Roadmap planners do the same for a robot:

1. **Build** (once): put down nodes in free space and connect pairs that can reach each other in a straight, collision-free line.
2. **Query** (many times): connect the start and goal to the roadmap and run [Dijkstra or A\*](../a-star-search/index.md).

The planners differ in where the nodes go:

| Roadmap | Nodes | Path character |
|---|---|---|
| **PRM** (probabilistic roadmap) | random free samples, each linked to its $k$ nearest | works in any dimension; paths wander a bit |
| **Voronoi roadmap** | points equally far from the two nearest obstacles | maximum clearance: safest, but longer |
| **Visibility graph** | the (inflated) corners of obstacles | shortest possible paths, but they graze obstacles |

## The equation

PRM edges and the Voronoi condition:

$$
E = \big\{ (\mathbf q_i, \mathbf q_j) \;:\; \mathbf q_j \in \text{kNN}(\mathbf q_i),\ \overline{\mathbf q_i\mathbf q_j} \subset \mathcal C_\text{free} \big\},
\qquad
\text{Voronoi: } d_1(\mathbf q) = d_2(\mathbf q)
$$

where $d_1 \le d_2$ are the distances from $\mathbf q$ to the nearest and second-nearest obstacles. Path cost is the sum of edge lengths, minimised by Dijkstra.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf q_i$ | roadmap node | a free spot we may drive through |
| $\text{kNN}(\mathbf q_i)$ | k nearest neighbours | the $k$ closest other nodes: candidates for a road |
| $\overline{\mathbf q_i\mathbf q_j} \subset \mathcal C_\text{free}$ | local planner check | the straight line between them does not hit anything |
| $d_1 = d_2$ | Voronoi ridge | points exactly in the middle between two obstacles |
| corners | visibility nodes | a shortest path in a polygon world only ever bends at obstacle corners |

</div>

## See it

Dashed outlines show obstacles grown by the robot radius (that is the C-space obstacle of a round robot).

<div class="kb-widget" data-widget="roadmaps"></div>

## Worked example

Why does the shortest path bend only at corners? Stretch a rubber band from start to goal around obstacles: it
snaps tight and touches obstacles only at their corners. Any bend in open space could be cut short. So the
visibility graph, with corners as nodes, must contain the shortest path.

## Try it yourself

1. PRM with 30 samples and $k = 3$: is the start connected to the goal? Raise one at a time. Which helps more?
2. Compare the closest approach to an obstacle for Voronoi and the visibility graph.
3. Increase the robot radius until a gap closes. Which roadmap notices first?
4. Why is a PRM good for a robot arm doing many different pick-and-place moves in the same cell?

## Key takeaways

- Roadmaps split planning into an expensive build and cheap queries; good for many queries in the same world.
- PRM scales to high dimensions; it is probabilistically complete.
- Voronoi roadmaps maximise clearance; visibility graphs give shortest paths in 2D polygon worlds.
- Grow obstacles by the robot's radius so a point robot planner stays safe.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ProbabilisticRoadMap">ProbabilisticRoadMap</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/VoronoiRoadMap">VoronoiRoadMap</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/VisibilityRoadMap">VisibilityRoadMap</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation (the Voronoi ridge is found by sampling).</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
