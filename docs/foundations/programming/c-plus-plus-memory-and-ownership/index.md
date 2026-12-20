---
id: c-plus-plus-memory-and-ownership
title: "C++ memory and ownership"
summary: "Stack vs heap, pointers vs references, RAII, unique_ptr, shared_ptr, weak_ptr and move semantics: who owns a resource and when it is released."
difficulty: intermediate
status: draft
prerequisites: [c-plus-plus-containers-and-algorithms]
also_in: []
tags: [c++, memory, raii, smart pointers, move semantics]
resources: [robotics-cpp-notes, cppreference, cpp-core-guidelines]
added: 2026-12-20
---

# C++ memory and ownership

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [C++ containers and algorithms](../c-plus-plus-containers-and-algorithms/index.md) &nbsp;·&nbsp; **Leads to:** [C++ functions and error handling](../c-plus-plus-functions-and-error-handling/index.md)</p>

<!-- /kb:meta -->

## The idea

C++ has no garbage collector. Something has to decide when a camera driver closes its device, when a map frees
its 200 MB of cells, when a serial port releases its file descriptor. In modern C++ that something is
**ownership**: every resource has an owner object, and when the owner goes away, the resource is released
automatically. This idea is called **RAII** (Resource Acquisition Is Initialisation), and it is the single most
important idea in the language.

Two places to keep things:

- **The stack** is a pile of plates. Each function call puts a plate (its local variables) on top; returning takes
  it off. Allocation is free and release is automatic, but the size must be known and the data dies with the function.
- **The heap** is a warehouse. You can rent any amount of space for as long as you like, but renting costs time and
  someone must remember to give it back. Forget and you **leak**; give it back twice or use it after returning and you **crash**.

Smart pointers put a stack object in charge of a heap object, so the warehouse is returned when the plate is cleared:

- `std::unique_ptr<T>`: exactly one owner. Cannot be copied, only **moved**. Zero overhead over a raw pointer. The default.
- `std::shared_ptr<T>`: shared ownership with a reference count; freed when the last owner goes. Costs an atomic count.
- `std::weak_ptr<T>`: watches a shared object without owning it. Used to break cycles and for caches.
- A raw `T*` or `T&` means "I am using this, I do **not** own it".

## The code

```cpp
#include <memory>
#include <utility>
#include <vector>

class Lidar {
public:
    explicit Lidar(int port) : fd_(open_port(port)) {}  // acquire in the constructor
    ~Lidar() { close_port(fd_); }                       // release in the destructor
    Lidar(const Lidar&) = delete;                       // a device cannot be duplicated
    Lidar& operator=(const Lidar&) = delete;
private:
    int fd_;
    static int open_port(int p) { return p; }           // stand-ins for real driver calls
    static void close_port(int) {}
};

void use(const Lidar& l);                               // borrows: no ownership change

int main() {
    auto lidar = std::make_unique<Lidar>(3);            // one owner
    use(*lidar);                                        // lend it out

    std::vector<std::unique_ptr<Lidar>> sensors;
    sensors.push_back(std::move(lidar));                // hand ownership over; lidar is now null

    auto map = std::make_shared<std::vector<float>>(1'000'000);
    auto planner_view = map;                            // count = 2
    std::weak_ptr<std::vector<float>> cache = map;      // count still 2
    if (auto m = cache.lock()) { /* use *m safely */ }
}   // sensors, map and planner_view leave scope: port closed, map freed. No delete anywhere.
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| RAII | design rule | tie a resource's lifetime to an object's lifetime: constructor grabs it, destructor returns it |
| `T&` | reference | another name for an existing object; never null, never reseated |
| `T*` | raw pointer | an address; may be null; in modern code it means "not the owner" |
| `std::make_unique<T>(...)` | factory | create a heap `T` owned by exactly one `unique_ptr` |
| `std::move(x)` | cast to rvalue | "you may steal from `x`"; ownership moves, `x` is left empty but valid |
| `std::make_shared<T>(...)` | factory | create a heap `T` with a shared reference count |
| use count | strong references | how many `shared_ptr`s own the object; at 0 it is destroyed |
| `weak_ptr::lock()` | safe access | get a temporary `shared_ptr` if the object is still alive, or null if not |
| Rule of Zero | design rule | if members manage themselves, write no destructor, copy or move functions at all |

</div>

In one sentence: **every resource has exactly one clear owner, ownership is passed with `std::move`, and nobody ever types `delete`.**

## See it

Step through each scenario line by line. The left column is the stack, the right is the heap; numbers are
reference counts. Watch what is freed, and what is never freed.

<div class="kb-widget" data-widget="cpp-ownership"></div>

## Worked example

A planner node holds `std::shared_ptr<MapNode> map_`, and the map node holds
`std::shared_ptr<PlannerNode> planner_` so it can call back when the map changes.

1. Create both: each has use count 1 (from `main`).
2. Wire them up: each now also owned by the other, count 2.
3. `main` drops its two pointers: each count falls to **1**, never 0.
4. Neither destructor runs. Every reset of the stack leaks another pair, until the OS kills the process.

Fix: the child should not own its parent. Make it `std::weak_ptr<PlannerNode> planner_;` and call
`if (auto p = planner_.lock()) p->on_map_changed();`. Now step 3 takes the planner to 0, it frees its map
pointer, and the map goes to 0 too. Run the "cycle" and "weak_ptr fix" scenarios above to see both.

## Try it yourself

1. In the "unique_ptr move" scenario, what does `lidar` hold after the move? What happens if you dereference it?
2. Why must a function that *uses* a sensor take `const Lidar&` rather than `std::shared_ptr<Lidar>`? Count the atomic operations each call costs.
3. Write a `SerialPort` class with RAII. Delete copy; implement move so that the moved-from object does not close the port twice.
4. Turn on AddressSanitizer (`-fsanitize=address`) and return a reference to a local variable. Read the report.

## Key takeaways

- Stack is automatic and fast; heap is flexible but must be owned by something.
- RAII: acquire in constructors, release in destructors; resources then clean up on every path, including exceptions.
- Default to `std::unique_ptr`; use `std::shared_ptr` only for truly shared lifetime; break cycles with `std::weak_ptr`.
- Pass `T&` / `const T&` / `T*` to functions that only use an object; pass smart pointers only to transfer or share ownership.
- Follow the Rule of Zero: let members manage themselves and write no special member functions.

!!! tip "Deep study"
    Module 07 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-07) has the pointer
    `const` matrix, move semantics in depth, an ownership decision tree and a parameter-passing cheat sheet.
    Appendix A walks through a real `shared_ptr` cycle leak in a ROS 2 node.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>
- :material-book-open-variant: [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines) <span class="kb-summary">· Bjarne Stroustrup and Herb Sutter · docs · free</span><br><span class="kb-summary">Rules for safe, modern C++ (ownership, interfaces, concurrency) that clang-tidy can check for you.</span>

<!-- /kb:resources -->
