---
id: c-plus-plus-containers-and-algorithms
title: "C++ containers and algorithms"
summary: "std::vector, std::array, iterators and the STL algorithms: how to store and filter sensor data without hidden allocations or dangling iterators."
difficulty: beginner
status: draft
prerequisites: [c-plus-plus-types-and-data-layout]
also_in: []
tags: [c++, stl, vector, iterators, ranges, real-time]
resources: [robotics-cpp-notes, cppreference]
added: 2026-12-20
---

# C++ containers and algorithms

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [C++ types and data layout](../c-plus-plus-types-and-data-layout/index.md) &nbsp;·&nbsp; **Leads to:** [C++ memory and ownership](../c-plus-plus-memory-and-ownership/index.md)</p>

<!-- /kb:meta -->

## The idea

A lidar scan is 1 000 ranges. A point cloud is 100 000 points. A trajectory is a few hundred poses. Almost all
robot data is *a list of the same thing*, and in C++ that list is nearly always a `std::vector`: one
contiguous block of memory that the CPU can stream through at full speed.

A vector has two numbers: its **size** (how many elements you put in) and its **capacity** (how many fit before
it must move house). When you `push_back` past capacity, the vector allocates a bigger block (typically 1.5x
or 2x), moves every element across, and frees the old block. That is fast *on average*, but each move is a
latency spike, and every pointer, reference and iterator into the old block now points at freed memory.

On a control loop that must finish in 1 ms, both matter. So the robotics habits are:

- `reserve()` once, up front, to the size you expect. Then `push_back` never reallocates in the loop.
- Use `std::array<T, N>` when the size is fixed at compile time (a 6-joint arm, a 4-wheel drive). No heap at all.
- Never keep an iterator or pointer across an operation that can grow or erase the container.
- Prefer named algorithms (`std::ranges::sort`, `std::erase_if`, `std::count_if`) over hand-written loops: clearer, and harder to get off-by-one.

## The code

```cpp
#include <algorithm>
#include <array>
#include <cmath>
#include <ranges>
#include <vector>

struct Point { float x, y, z; };

std::array<double, 6> joint_limits{2.9, 1.8, 2.9, 3.1, 2.9, 3.8};   // fixed: stack, no allocation

std::vector<Point> filter_scan(const std::vector<Point>& raw) {
    std::vector<Point> out;
    out.reserve(raw.size());                       // one allocation, before the loop

    for (const Point& p : raw) {                   // range-for: no index to get wrong
        float r = std::hypot(p.x, p.y);
        if (r > 0.3f && r < 30.0f) out.push_back(p);
    }
    return out;                                    // moved out, not copied
}

void clean(std::vector<Point>& cloud) {
    std::erase_if(cloud, [](const Point& p) { return std::isnan(p.z); });   // C++20

    auto close = cloud | std::views::filter([](const Point& p) { return p.x < 5.0f; })
                       | std::views::take(100);    // lazy: nothing copied until used
    for (const Point& p : close) { /* ... */ }

    std::ranges::sort(cloud, {}, &Point::x);       // sort by x using a projection
}
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| `std::vector<T>` | dynamic array | one contiguous block on the heap that can grow |
| `size()` / `capacity()` | used vs reserved | how many elements are in it vs how many fit before it reallocates |
| `reserve(n)` | pre-allocate | grab room for `n` elements now so growing later is free |
| `std::array<T, N>` | fixed array | size known while compiling, lives inline, never allocates |
| iterator | generalised pointer | a position in a container; `begin()` is the first, `end()` is one past the last |
| `[begin, end)` | half-open range | start included, end excluded; empty when `begin == end` |
| invalidation | stale iterator | after a reallocation or erase, old positions may point at freed memory |
| `std::erase_if` | algorithm | remove every element matching a condition, in one pass |
| `std::views::filter` | lazy view | a filtered *window* onto the data, computed as you walk it |

</div>

In one sentence: **keep data contiguous, allocate before the loop, and never trust an iterator across a call that can resize the container.**

## See it

Push elements into the vector. Watch the capacity jump, the elements copy to a new block, and the iterator you
were holding turn red. Then try again with `reserve`.

<div class="kb-widget" data-widget="cpp-vector-growth"></div>

## Worked example

A 100 Hz node collects lidar returns into `std::vector<Point> points;` with no `reserve`, growth factor 2,
and a typical scan of 1 080 points.

- The capacity steps through 1, 2, 4, ..., 2 048: that is **12 allocations**, and each time the old elements
  are copied across, $1 + 2 + 4 + \dots + 1024 = 2047$ copies on top of the 1 080 writes you wanted.
- Worse, each allocation can call into the OS allocator, which may take a lock. One unlucky scan costs
  milliseconds instead of microseconds, and the control loop misses its deadline.

With `points.reserve(1200);` before the loop: **one allocation, zero copies**, and the timing is the same
every cycle. Better still, keep the vector as a member, call `clear()` each cycle (which keeps capacity), and
there are no allocations at all after the first scan.

## Try it yourself

1. In the widget, push 33 elements with growth 2x and no reserve. How many copies happened? Repeat with 1.5x. Which wastes more memory, and which copies more?
2. Grab an iterator at element 0, push until it goes red. Why is reading through it undefined behaviour, not just "an old value"?
3. Rewrite a loop that erases elements while iterating (`for (auto it = v.begin(); ...) v.erase(it)`) using `std::erase_if`. What bug did the old loop have?
4. Which is faster for summing the `x` of 1 million points: `std::vector<Point>` or `std::list<Point>`? Explain using the cache, then see the performance lesson.

## Key takeaways

- `std::vector` is the default container; it is contiguous, cache friendly and fast.
- Size is what you stored, capacity is what you can store; growing past capacity reallocates and copies.
- `reserve` before hot loops; reuse buffers with `clear()`; use `std::array` for fixed sizes.
- Reallocation and erase invalidate iterators, pointers and references: re-acquire them afterwards.
- Reach for STL algorithms and C++20 ranges before hand-written loops.

!!! tip "Deep study"
    Modules 04 and 05 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-05) cover C++17
    `if`-with-initialiser, `operator[]` vs `.at()`, cache locality, `std::pmr` allocators for real-time code,
    `std::minmax_element`, erase-remove vs `std::erase_if`, and a detailed iterator invalidation table.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>

<!-- /kb:resources -->
