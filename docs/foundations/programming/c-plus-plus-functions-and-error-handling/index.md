---
id: c-plus-plus-functions-and-error-handling
title: "C++ functions and error handling"
summary: "Passing parameters cheaply, lambdas as small callbacks, [[nodiscard]], and reporting failure with std::optional, std::expected or exceptions."
difficulty: intermediate
status: draft
prerequisites: [c-plus-plus-memory-and-ownership]
also_in: []
tags: [c++, functions, lambdas, optional, expected, exceptions]
resources: [robotics-cpp-notes, cppreference, cpp-core-guidelines]
added: 2026-12-20
---

# C++ functions and error handling

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [C++ memory and ownership](../c-plus-plus-memory-and-ownership/index.md) &nbsp;·&nbsp; **Leads to:** [C++ classes and templates](../c-plus-plus-classes-and-templates/index.md)</p>

<!-- /kb:meta -->

## The idea

A function signature is a contract. Just by reading `Pose integrate(const Twist& cmd, double dt)` you should
know: it reads a twist without copying it, it returns a fresh pose, and it changes nothing else. Good robot code
makes signatures say as much as possible, so the compiler can enforce it.

The harder part is **failure**. Sensors time out, inverse kinematics has no solution, a config file is missing.
C++ gives you three ways to say "this did not work", and each fits a different job:

| Tool | Use it when | Example |
|---|---|---|
| `std::optional<T>` | "no answer" is normal and needs no explanation | nearest obstacle in an empty scan |
| `std::expected<T, E>` (C++23) | failure is expected and the caller needs to know *why* | IK failed: out of reach vs joint limit |
| exceptions | failure is rare and cannot be handled locally | config file missing at start-up |

In hard real-time loops, many teams avoid exceptions (unpredictable unwinding time, and some embedded toolchains
disable them), so `optional` and `expected` carry errors as plain return values. Exceptions are still fine at
start-up and in non-real-time tools.

## The code

```cpp
#include <algorithm>
#include <cmath>
#include <expected>      // C++23
#include <optional>
#include <vector>

enum class ImuError { Timeout, OutOfRange, NotANumber };

struct Reading { double yaw_rate; };

[[nodiscard]] std::expected<Reading, ImuError> read_imu(bool timed_out, double raw) {
    if (timed_out)          return std::unexpected(ImuError::Timeout);
    if (std::isnan(raw))    return std::unexpected(ImuError::NotANumber);
    return Reading{raw};
}

std::expected<Reading, ImuError> check_range(Reading r) {
    if (std::abs(r.yaw_rate) > 35.0) return std::unexpected(ImuError::OutOfRange);
    return r;
}

double to_deg(Reading r) { return r.yaw_rate * 57.2958; }

double yaw_rate_deg(bool timed_out, double raw) {
    return read_imu(timed_out, raw)
        .and_then(check_range)          // runs only if the previous step succeeded
        .transform(to_deg)              // map the value, keep the error
        .value_or(0.0);                 // fallback for the controller
}

std::optional<double> nearest(const std::vector<double>& ranges) {
    if (ranges.empty()) return std::nullopt;
    return *std::ranges::min_element(ranges);
}

auto count_close(const std::vector<double>& r, double limit) {
    return std::ranges::count_if(r, [limit](double d) { return d < limit; });   // lambda captures limit
}
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| `const T&` | pass by const reference | read a big object without copying it |
| `T` by value | pass a copy | right for small things (`int`, `double`, a 3-float point) or when you keep a copy anyway |
| `[[nodiscard]]` | attribute | warn if the caller ignores the result; stops silently dropped errors |
| `std::optional<T>` | maybe-a-value | either a `T` or "nothing" (`std::nullopt`) |
| `std::expected<T, E>` | value-or-error | either a good `T` or an error `E` saying what went wrong |
| `.and_then(f)` | monadic chain | call `f` on the value if there is one; otherwise pass the error through |
| `.transform(f)` | map | change the value, leave an error untouched |
| lambda `[limit](double d){...}` | inline function | a tiny unnamed function; `[limit]` copies `limit` into it |
| RVO | return value optimisation | returning a local by value builds it directly in the caller; no copy |

</div>

In one sentence: **make the signature tell the truth, and make failure a value the caller cannot forget to look at.**

## See it

Each box is one step of `yaw_rate_deg`. Inject a fault and watch the error skip every remaining step and come
out the end, without a single `if` in the calling code.

<div class="kb-widget" data-widget="cpp-expected-chain"></div>

## Worked example

`yaw_rate_deg(false, 0.5)`:

1. `read_imu` returns `Reading{0.5}`.
2. `and_then(check_range)`: $|0.5| \le 35$, returns `Reading{0.5}`.
3. `transform(to_deg)`: $0.5 \times 57.2958 = 28.65$.
4. `value_or(0.0)`: there is a value, so the result is **28.65 deg/s**.

`yaw_rate_deg(false, 40.0)`: step 2 returns `unexpected(OutOfRange)`, step 3 is skipped, step 4 returns
the fallback **0.0**. To log the reason instead, replace `value_or` with
`.or_else([](ImuError e) { log(e); return std::expected<double, ImuError>{0.0}; })`.

## Try it yourself

1. In the widget, make two faults happen at once. Which one is reported, and why?
2. A lambda captures `[&]` (everything by reference) and is stored as a callback that runs after the function returns. What breaks?
3. Change `read_imu` to drop `[[nodiscard]]`, then call it without using the result. Turn on `-Wall`. What do you see with and without the attribute?
4. When is passing `std::vector<double>` by value *better* than by `const&`? (Hint: you were going to copy it into a member anyway.)

## Key takeaways

- Pass small types by value, large read-only types by `const&`, and things you keep by value plus `std::move`.
- Return by value: RVO and move semantics make it cheap.
- Lambdas are the natural way to pass behaviour to algorithms and callbacks; watch what they capture by reference.
- `optional` for "maybe nothing", `expected` for "value or reason", exceptions for rare, non-local failures.
- Mark result-carrying functions `[[nodiscard]]` so ignored errors become compiler warnings.

!!! tip "Deep study"
    Module 08 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-08) covers `inline`
    functions and variables, predicates, a lidar filter challenge, exception safety and stack unwinding, monadic
    `std::expected`, and `[[maybe_unused]]`.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>
- :material-book-open-variant: [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines) <span class="kb-summary">· Bjarne Stroustrup and Herb Sutter · docs · free</span><br><span class="kb-summary">Rules for safe, modern C++ (ownership, interfaces, concurrency) that clang-tidy can check for you.</span>

<!-- /kb:resources -->
