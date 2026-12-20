---
id: c-plus-plus-classes-and-templates
title: "C++ classes and templates"
summary: "Classes that protect their invariants, run-time polymorphism with virtual functions, compile-time polymorphism with templates and concepts, and std::variant."
difficulty: intermediate
status: draft
prerequisites: [c-plus-plus-functions-and-error-handling]
also_in: []
tags: [c++, classes, polymorphism, templates, concepts, variant]
resources: [robotics-cpp-notes, cppreference, cpp-core-guidelines]
added: 2026-12-20
---

# C++ classes and templates

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [C++ functions and error handling](../c-plus-plus-functions-and-error-handling/index.md) &nbsp;·&nbsp; **Leads to:** [C++ concurrency](../c-plus-plus-concurrency/index.md)</p>

<!-- /kb:meta -->

## The idea

A **class** bundles data with the rules that keep it valid. A PID controller's gains should never be negative;
a quaternion should stay unit length; a joint command should stay inside its limits. If the data is `private` and
the only way in is through member functions that check, then the rule (the *invariant*) holds everywhere,
always. That is encapsulation, and it is what lets a 200 000-line robot stack stay sane.

Then comes the question every driver layer faces: *how do I write code that works with any sensor?* C++ offers
two answers.

- **Run-time polymorphism (virtual functions).** Define an interface `Sensor` with `virtual double read() = 0;`.
  Each concrete sensor overrides it. Code holds a `Sensor&` and the right function is found at run time through a
  small table of function pointers (the *vtable*). Flexible: you can load a sensor type from a config file.
- **Compile-time polymorphism (templates).** Write `template <class S> void log(S& s)`. The compiler stamps out a
  separate copy for each type you use. No table lookup and the calls can be inlined, but the type must be known
  while compiling. C++20 **concepts** let you state what `S` must provide, and give readable errors when it does not.

A third option, `std::variant<A, B, C>`, holds exactly one of a *closed* set of types and dispatches with
`std::visit`. It suits messages and state machines, where the list of alternatives is fixed.

## The code

```cpp
#include <algorithm>
#include <concepts>
#include <memory>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

// 1. A class that guards its invariant
class Pid {
public:
    Pid(double kp, double ki, double kd) { set_gains(kp, ki, kd); }
    void set_gains(double kp, double ki, double kd) {
        if (kp < 0 || ki < 0 || kd < 0) throw std::invalid_argument("negative gain");
        kp_ = kp; ki_ = ki; kd_ = kd;
    }
    [[nodiscard]] double update(double error, double dt) {
        integral_ += error * dt;
        double d = (error - prev_) / dt; prev_ = error;
        return kp_ * error + ki_ * integral_ + kd_ * d;
    }
private:
    double kp_{}, ki_{}, kd_{}, integral_{}, prev_{};
};

// 2. Run-time polymorphism
struct Sensor {
    virtual ~Sensor() = default;                // always virtual in a base class
    virtual double read() = 0;                  // pure virtual: must be overridden
};
struct Sonar : Sensor { double read() override { return 1.2; } };
struct Lidar : Sensor { double read() override { return 4.7; } };

double nearest(const std::vector<std::unique_ptr<Sensor>>& all) {
    double best = 1e9;
    for (auto& s : all) best = std::min(best, s->read());   // vtable lookup per call
    return best;
}

// 3. Compile-time polymorphism with a concept
template <class S>
concept RangeSensor = requires(S s) { { s.read() } -> std::convertible_to<double>; };

template <RangeSensor S>
double twice(S& s) { return 2 * s.read(); }     // a separate, inlinable copy per type

// 4. A closed set of alternatives
struct Stop {}; struct Drive { double v; }; struct Turn { double w; };
using Command = std::variant<Stop, Drive, Turn>;
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| `private:` | access control | only the class's own functions can touch these members |
| invariant | rule that always holds | e.g. "gains are never negative"; checked at every way in |
| constructor | `Pid(...)` | runs on creation and must leave the object valid |
| `virtual` / `override` | dynamic dispatch | which function runs is decided at run time by the object's real type |
| `= 0` | pure virtual | no body here; makes `Sensor` an interface you cannot create directly |
| `virtual ~Sensor()` | virtual destructor | deleting through a base pointer runs the right destructor |
| vtable | hidden table | one per class; each object carries a pointer to it |
| `template <class S>` | generic code | a recipe the compiler fills in once per type you use |
| `concept` | compile-time requirement | names what a template parameter must be able to do |
| `std::variant` | type-safe union | holds exactly one of a fixed list of types |

</div>

In one sentence: **classes protect their rules; virtual functions choose behaviour at run time, templates choose it at compile time.**

## See it

Call `read()` on each sensor. With virtual dispatch the call hops through the object's vtable; with a template
the compiler has already picked the function. Watch where the work happens.

<div class="kb-widget" data-widget="cpp-dispatch"></div>

## Worked example

A perception node runs `nearest()` on 3 sensors at 1 kHz.

- Virtual: 3 000 indirect calls per second. Each costs a pointer load plus an indirect jump, a few nanoseconds.
  Total: around 10 µs per second, or **0.001 %** of the CPU. Irrelevant. Pick virtual for the flexibility.
- Inner loop of a point-cloud filter: 100 000 points × 30 Hz = 3 million calls per second. Here the real cost of
  virtual is not the jump, it is that the compiler **cannot inline** the call, so it cannot vectorise the loop.
  A template (or a plain function) lets the whole loop compile to SIMD instructions, often several times faster.

Rule of thumb: virtual at the architecture level (drivers, plugins, test doubles), templates in hot inner loops.

## Try it yourself

1. Remove `virtual` from `~Sensor()`, then delete a `Lidar` through a `Sensor*` that owns a buffer. What leaks, and why?
2. Pass a type without `read()` to `twice`. Compare the error with and without the `RangeSensor` concept.
3. Write a `std::visit` with an overload set that turns a `Command` into wheel speeds. What happens at compile time when you add a fourth alternative and forget to handle it?
4. Write a `MockSensor` that returns a scripted sequence, and use it to unit test `nearest()` without hardware.

## Key takeaways

- Keep data `private` and enforce invariants in constructors and setters.
- Base classes with virtual functions need a virtual destructor; mark overrides with `override`.
- Use virtual interfaces for plug-in style flexibility and for test doubles (dependency injection).
- Use templates with concepts for zero-overhead generic code in hot paths.
- Use `std::variant` + `std::visit` when the set of alternatives is closed, such as message or state types.

!!! tip "Deep study"
    Modules 10, 11 and 14 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-10) cover
    `this` and C++23 deducing `this`, constructors and destructors in depth, good and bad template use, fold
    expressions, `std::any`, `std::tuple`, `std::function` and `std::filesystem`. Appendix B adds PIMPL and
    dependency injection.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>
- :material-book-open-variant: [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines) <span class="kb-summary">· Bjarne Stroustrup and Herb Sutter · docs · free</span><br><span class="kb-summary">Rules for safe, modern C++ (ownership, interfaces, concurrency) that clang-tidy can check for you.</span>

<!-- /kb:resources -->
