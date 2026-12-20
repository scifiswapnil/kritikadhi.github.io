---
id: state-machines-and-behaviour-trees
title: "State machines and behaviour trees"
summary: "Two ways to organise what a robot does next. A state machine is a set of modes joined by events; a behaviour tree is a tree of tasks ticked many times a second, which stays readable as behaviour grows."
difficulty: beginner
status: draft
prerequisites: []
also_in: []
tags: [decision-making, fsm, behaviour-tree, mission-planning, nav2, pythonrobotics]
resources: []
added: 2026-12-20
---

# State machines and behaviour trees

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner</p>

<!-- /kb:meta -->

## The idea

Planning finds *how* to get somewhere; mission logic decides *what* to do: deliver, then charge, then wait,
but stop if a person steps in front.

**Finite state machine (FSM).** The robot is always in exactly one state (Idle, Navigating, Delivering,
Charging). Events move it along arrows ("arrived", "battery low"). Easy to draw and to verify. But every new
behaviour adds arrows to many states, and big FSMs turn into spaghetti.

**Behaviour tree (BT).** Many times a second the root is **ticked**. Each node returns **SUCCESS**,
**FAILURE** or **RUNNING**:

- **Sequence (→):** do children in order; stop at the first that doesn't succeed. ("Battery OK, then reach room, then move, then drop".)
- **Fallback (?):** try children in order; stop at the first that doesn't fail. ("Door open? If not, open it.")
- **Conditions** check the world; **actions** do things and may stay RUNNING for many ticks.

Because the whole tree is re-ticked from the root, a BT reacts immediately when a condition changes, and
subtrees can be reused like functions. Nav2 in ROS 2 and most game AIs are built on behaviour trees.

## The equation

Status of a sequence $\rightarrow(c_1, \dots, c_n)$ and a fallback $?(c_1, \dots, c_n)$:

$$
\text{tick}(\rightarrow) =
\begin{cases}
\text{tick}(c_k) & \text{for the first } k \text{ with } \text{tick}(c_k) \ne \text{SUCCESS} \\
\text{SUCCESS} & \text{if all succeed}
\end{cases}
\qquad
\text{tick}(?) =
\begin{cases}
\text{tick}(c_k) & \text{for the first } k \text{ with } \text{tick}(c_k) \ne \text{FAILURE} \\
\text{FAILURE} & \text{if all fail}
\end{cases}
$$

A state machine is a transition function $\delta(\text{state}, \text{event}) \to \text{state}$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| tick | one evaluation | "what should I be doing right now?", asked from the root several times a second |
| Sequence (→) | AND, in order | all of these must work, one after another |
| Fallback (?) | OR, in priority order | try plan A; if it fails try plan B |
| RUNNING | still busy | the action needs more ticks; the parent waits and reports RUNNING too |
| $\delta(\text{state}, \text{event})$ | FSM transition | in this mode, this event takes me to that mode |

</div>

## See it

Tick the tree and change the world on the right. Switch to "State machine" to drive the FSM with events.

<div class="kb-widget" data-widget="behavior-tree"></div>

## Worked example

Battery OK, door closed, not locked. Tick 1: root fallback ticks "deliver" sequence → "Battery OK?" SUCCESS →
"reach room" fallback → "Door open?" FAILURE → "Open door" RUNNING. The fallback returns RUNNING, the sequence
returns RUNNING, the root returns RUNNING. Tick 2: "Open door" finishes (SUCCESS, door now open), so "Move to room" starts, RUNNING.

## Try it yourself

1. Lock the door and tick. Follow the statuses: why does "Ask for help" run?
2. Untick "battery OK" mid-delivery. On the next tick, what happens to the running "Move to room"?
3. In the state machine, send "battery low" from every state. How many arrows would you need to add a new "Emergency stop" state?
4. Add a "Person in the way?" condition to the tree (on paper). Where would you put it so it pre-empts everything?

## Key takeaways

- FSMs are simple and verifiable but grow messy as behaviours multiply.
- Behaviour trees compose tasks with sequences and fallbacks and re-evaluate from the root every tick.
- RUNNING lets long actions span many ticks while the tree stays reactive.
- Many real systems mix both: a small FSM for top-level modes, BTs inside each mode.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/MissionPlanning/BehaviorTree">MissionPlanning/BehaviorTree</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/MissionPlanning/StateMachine">MissionPlanning/StateMachine</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
