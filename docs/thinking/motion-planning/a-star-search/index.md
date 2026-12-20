---
id: a-star-search
title: "Grid search: BFS, Dijkstra and A*"
summary: "Find the shortest path on a grid by growing a frontier from the start. Dijkstra grows it evenly, A* leans it toward the goal with a heuristic, and a handful of variants trade optimality for speed."
difficulty: beginner
status: draft
prerequisites: ["configuration-space"]
also_in: []
tags: [planning, graph-search, a-star, dijkstra, bfs, theta-star, flow-field, pythonrobotics]
resources: []
added: 2026-12-20
---

# Grid search: BFS, Dijkstra and A*

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Configuration space](../configuration-space/index.md) &nbsp;·&nbsp; **Leads to:** [Coverage path planning](../coverage-path-planning/index.md), [Roadmaps: PRM, Voronoi and visibility graphs](../roadmap-planners/index.md), [Hybrid A* and state lattices](../hybrid-a-star/index.md), [Replanning: D* Lite and space-time A*](../dynamic-replanning/index.md)</p>

<!-- /kb:meta -->

## The idea

Cover the map with squares. Free squares are nodes; neighbouring free squares are joined by edges with a
cost (1 for a side step, $\sqrt2$ for a diagonal). The shortest path is now a graph-search problem.

All the classic searches keep a **frontier** of squares to look at next and differ only in *which* square they pick:

| Search | Picks next | Shortest? | Effort |
|---|---|---|---|
| Breadth-first (BFS) | oldest square (a queue) | yes, if every step costs the same | floods everything |
| Depth-first (DFS) | newest square (a stack) | no | dives down one corridor |
| Dijkstra | cheapest so far, $g(n)$ | yes | floods evenly in cost |
| Greedy best-first | closest to the goal, $h(n)$ | no | very fast, can be fooled |
| **A\*** | $g(n) + h(n)$ | yes, with an admissible $h$ | floods only toward the goal |
| Bidirectional A\* | grows from both ends until they meet | nearly | about half the area |
| Theta\* | like A\*, but a node may link to its grandparent if it can see it | shorter, any-angle | similar to A\* |
| Flow field | Dijkstra from the goal over the whole map | yes, from *every* square | one search serves many robots |

## The equation

A\* expands, at every step, the frontier node with the smallest

$$
f(n) = g(n) + w\, h(n),\qquad
h(n) = \lVert n - \text{goal} \rVert
$$

and relaxes each neighbour $m$ of $n$: if $g(n) + c(n, m) < g(m)$, set $g(m) = g(n) + c(n, m)$ and remember $n$ as $m$'s parent.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $g(n)$ | cost so far | how far we actually walked from the start to reach square $n$ |
| $h(n)$ | heuristic | an optimistic guess of how far is left (straight-line distance) |
| $f(n)$ | priority | the estimated total trip through $n$; smallest goes first |
| $w$ | heuristic weight | 0 gives Dijkstra; 1 gives A\*; more than 1 is faster but may miss the shortest path |
| $c(n, m)$ | edge cost | 1 for a side step, $\sqrt 2$ for a diagonal |
| parent | back-pointer | follow these from the goal to read off the path |

</div>

If $h$ never overestimates (it is **admissible**), A\* returns the shortest path and expands no more nodes
than any other algorithm that guarantees that. The straight-line distance is admissible because nothing is
shorter than a straight line.

## See it

Draw walls with the mouse, pick an algorithm and press **Animate search**. Violet cells are expanded; the
blue line is the path.

<div class="kb-widget" data-widget="grid-search"></div>

## Worked example

Start $(0,0)$, goal $(3,0)$, a wall at $(1,0)$. After expanding the start, two frontier squares compete:
$(0,1)$ with $g = 1$, $h = \sqrt{10} = 3.16$, $f = 4.16$, and $(1,1)$ with $g = \sqrt2 = 1.41$, $h = \sqrt5 = 2.24$, $f = 3.65$.
A\* picks $(1,1)$ because it promises the shorter total trip. Dijkstra would pick $(0,1)$ first, because only $g$ counts.

## Try it yourself

1. Compare cells expanded by Dijkstra and A\* with the default walls. Why is A\* cheaper but the path the same?
2. Set $w = 5$. A\* gets faster. Can you draw walls that make its path longer than Dijkstra's?
3. Run Depth-first. Why is its path so silly, and when could DFS still be useful?
4. Switch to Theta\*. Why is its path shorter than A\*'s, even though both are "optimal"?
5. With the flow field, every square has an arrow. Why is that useful for a swarm of robots heading to the same goal?

## Key takeaways

- Grid search turns planning into finding the cheapest path in a graph.
- Dijkstra and BFS are complete and optimal but explore in all directions.
- A\* adds an admissible heuristic to explore toward the goal and stays optimal.
- Variants trade guarantees for speed (greedy, weighted A\*), smoothness (Theta\*) or reuse (bidirectional, flow fields).
- Grid paths are jagged and ignore how the robot turns: see [Hybrid A\*](../hybrid-a-star/index.md) for cars.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BreadthFirstSearch">BreadthFirstSearch</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DepthFirstSearch">DepthFirstSearch</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/Dijkstra">Dijkstra</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/GreedyBestFirstSearch">GreedyBestFirstSearch</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/AStar">AStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BidirectionalAStar">BidirectionalAStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BidirectionalBreadthFirstSearch">BidirectionalBreadthFirstSearch</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ThetaStar">ThetaStar</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/FlowField">FlowField</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
