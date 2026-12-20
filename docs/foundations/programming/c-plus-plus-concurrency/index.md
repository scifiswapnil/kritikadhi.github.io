---
id: c-plus-plus-concurrency
title: "C++ concurrency"
summary: "Threads, mutexes, condition variables, atomics and a lock-free ring buffer: running sensing, planning and control at different rates without data races."
difficulty: advanced
status: draft
prerequisites: [c-plus-plus-classes-and-templates]
also_in: []
tags: [c++, threads, mutex, atomic, lock-free, real-time]
resources: [robotics-cpp-notes, cppreference, cpp-core-guidelines]
added: 2026-12-20
---

# C++ concurrency

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [C++ classes and templates](../c-plus-plus-classes-and-templates/index.md) &nbsp;·&nbsp; **Leads to:** [C++ tooling and performance](../c-plus-plus-tooling-and-performance/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot does many things at once, at different speeds. The IMU arrives at 1 kHz, the camera at 30 Hz, the planner
replans at 10 Hz, and the motor loop must run every millisecond no matter what. Putting each in its own thread lets
a slow job (planning) never delay a fast one (control). The price is that threads share memory, and two threads
touching the same data without coordination is a **data race**: undefined behaviour, the worst kind of bug,
because it shows up once a week on the real robot and never in the lab.

The toolbox, from simplest to sharpest:

- `std::jthread`: a thread that joins itself when it goes out of scope and can be asked to stop.
- `std::mutex` + `std::lock_guard` / `std::scoped_lock`: only one thread inside the protected section at a time. `scoped_lock` can lock several mutexes at once without deadlock.
- `std::condition_variable`: sleep until another thread says "there is new data", instead of spinning.
- `std::atomic<T>`: a single variable that can be read and written from many threads safely, without a lock.
- **Lock-free single-producer single-consumer (SPSC) ring buffer**: the standard way to pass sensor samples from a driver thread to a real-time control thread. Neither side ever blocks; if the buffer is full, the newest (or oldest) sample is dropped and counted.

The real-time rule ties it together: **inside the hard real-time loop, never block, never allocate, never do I/O.**
A mutex can block for as long as the other thread holds it; if that thread is low priority and gets preempted, the
control loop waits for it (*priority inversion*). Lock-free queues and atomics avoid that.

## The code

```cpp
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <optional>
#include <thread>

// A shared pose, protected by a mutex (fine for 10-100 Hz consumers)
struct Pose { double x{}, y{}, yaw{}; };
class PoseStore {
public:
    void set(const Pose& p) { std::lock_guard lk(m_); pose_ = p; }
    Pose get() const        { std::lock_guard lk(m_); return pose_; }
private:
    mutable std::mutex m_;
    Pose pose_;
};

// Lock-free SPSC ring buffer (driver thread pushes, control thread pops)
template <class T, std::size_t N>
class SpscRing {
    static_assert((N & (N - 1)) == 0, "N must be a power of two");
public:
    bool push(const T& v) {                                   // producer only
        auto h = head_.load(std::memory_order_relaxed);
        if (h - tail_.load(std::memory_order_acquire) == N) return false;   // full: drop
        buf_[h & (N - 1)] = v;
        head_.store(h + 1, std::memory_order_release);        // publish the slot
        return true;
    }
    std::optional<T> pop() {                                  // consumer only
        auto t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) return std::nullopt; // empty
        T v = buf_[t & (N - 1)];
        tail_.store(t + 1, std::memory_order_release);        // free the slot
        return v;
    }
private:
    std::array<T, N> buf_{};
    alignas(64) std::atomic<std::size_t> head_{0};           // separate cache lines:
    alignas(64) std::atomic<std::size_t> tail_{0};           // no false sharing
};

int main() {
    SpscRing<double, 64> imu_q;
    std::atomic<bool> run{true};
    std::jthread driver([&] { double g = 0; while (run) { imu_q.push(g += 0.001); } });
    std::jthread control([&] { while (run) { if (auto s = imu_q.pop()) { /* control step */ } } });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    run = false;
}   // jthreads join here
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| data race | undefined behaviour | two threads touch the same memory, at least one writes, with no synchronisation |
| `std::mutex` | lock | a token only one thread can hold; others wait |
| `std::lock_guard lk(m)` | RAII lock | locks now, unlocks automatically at the closing brace, even on exceptions |
| `std::scoped_lock lk(a, b)` | multi-lock | takes several mutexes in a deadlock-free way |
| `std::condition_variable` | wake-up signal | lets a thread sleep until notified that data is ready |
| `std::atomic<T>` | atomic variable | reads and writes that cannot tear and are visible across threads |
| `memory_order_release` / `acquire` | ordering | "everything I wrote before this store is visible to whoever acquires it" |
| SPSC ring buffer | lock-free queue | fixed array with a write index and a read index chasing each other around |
| false sharing | cache contention | two hot variables on one 64-byte cache line make cores fight over it |

</div>

In one sentence: **share as little as possible, protect what you share, and keep locks and allocations out of the real-time thread.**

## See it

A driver thread produces samples and a control thread consumes them through an 8-slot ring. Change the two rates
and watch the head and tail chase each other. When the producer laps the consumer, samples are dropped.

<div class="kb-widget" data-widget="cpp-spsc-ring"></div>

## Worked example

An IMU driver pushes at 1 000 Hz. The control thread pops everything waiting each cycle at 500 Hz. How big must
the ring be?

1. Per control cycle, $1000 / 500 = 2$ samples arrive on average.
2. Add jitter: if a control cycle occasionally runs 3 ms late, $3 \times 1 = 3$ extra samples pile up.
3. So at least $2 + 3 = 5$ slots; round to the next power of two for the cheap `& (N-1)` index: **N = 8**.

If you need the latest value only (not every sample), you do not need a queue at all: a single
`std::atomic<Sample>` (if lock-free for that size) or a triple buffer is simpler.

## Try it yourself

1. In the widget, set producer 1 000 Hz and consumer 300 Hz. How fast do drops grow? What ring size would stop them for one second? For ever?
2. Two threads each lock mutex A then B, and B then A. Draw how they deadlock, then fix it with one line using `std::scoped_lock`.
3. Remove the `alignas(64)` and benchmark the ring with two busy threads. Explain the slowdown.
4. Build with `-fsanitize=thread` and increment a plain `int` from two threads. Read the report, then fix it with `std::atomic<int>`.

## Key takeaways

- Unsynchronised shared writes are undefined behaviour; ThreadSanitizer finds them.
- Use RAII locks (`lock_guard`, `scoped_lock`), and `scoped_lock` for more than one mutex.
- `condition_variable` for "wait until there is work"; `std::jthread` for threads that clean up after themselves.
- Hard real-time threads must not block, allocate or do I/O; use atomics and lock-free SPSC queues to feed them.
- On Linux, real-time also needs `SCHED_FIFO` priority, locked memory (`mlockall`) and pinned CPUs.

!!! tip "Deep study"
    Module 12 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-12) covers
    `std::shared_mutex`, `join` vs `detach`, `std::async` and futures, concurrency pitfalls, a full SPSC ring buffer
    and real-time Linux thread hardening. Appendix D covers ROS 2 executors and callback groups.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>
- :material-book-open-variant: [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines) <span class="kb-summary">· Bjarne Stroustrup and Herb Sutter · docs · free</span><br><span class="kb-summary">Rules for safe, modern C++ (ownership, interfaces, concurrency) that clang-tidy can check for you.</span>

<!-- /kb:resources -->
