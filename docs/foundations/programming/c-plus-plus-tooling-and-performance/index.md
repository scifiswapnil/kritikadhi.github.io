---
id: c-plus-plus-tooling-and-performance
title: "C++ tooling and performance"
summary: "Warnings, sanitizers, clang-tidy, GoogleTest and profiling, plus the cache-friendly data layouts that make robot code fast in practice."
difficulty: advanced
status: draft
prerequisites: [c-plus-plus-concurrency]
also_in: []
tags: [c++, testing, sanitizers, profiling, cache, performance]
resources: [robotics-cpp-notes, cppreference, cpp-core-guidelines]
added: 2026-12-20
---

# C++ tooling and performance

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [C++ concurrency](../c-plus-plus-concurrency/index.md)</p>

<!-- /kb:meta -->

## The idea

Writing C++ that compiles is the start. Production robot code also has to be **correct under stress** and
**fast when it matters**, and you cannot get either by reading code alone. You get them from tools.

Correctness tools, in the order a CI pipeline runs them:

1. **Warnings as errors**: `-Wall -Wextra -Wpedantic -Wconversion -Werror`. Free bug reports from the compiler.
2. **Unit tests** (GoogleTest): deterministic, no hardware, no wall-clock sleeps. Hardware goes behind interfaces you can mock.
3. **Sanitizers**: the compiler instruments the binary to catch bugs as they happen. AddressSanitizer (use-after-free, overflows), UndefinedBehaviorSanitizer (signed overflow, bad shifts), ThreadSanitizer (data races).
4. **Static analysis**: `clang-tidy` flags risky patterns and suggests modern replacements before the code runs.

Performance tools and habits:

- **Measure first.** `perf record` / `perf report`, flame graphs, or Tracy show where the time goes. It is rarely where you guess.
- **Data layout beats clever code.** The CPU loads memory in 64-byte *cache lines*. Walking a contiguous array uses every byte of every line; chasing pointers through a linked list wastes most of each one. Keep hot data together.
- **Build in Release** (`-O2`/`-O3`, `-DNDEBUG`) before timing anything. Debug builds can be ten times slower.

## The code

```cmake
# CMakeLists.txt: a sanitizer build type and tests
option(ENABLE_ASAN "AddressSanitizer + UBSan" OFF)
if(ENABLE_ASAN)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

find_package(GTest REQUIRED)
add_executable(filter_test filter_test.cpp)
target_link_libraries(filter_test PRIVATE filter GTest::gtest_main)
include(GoogleTest)
gtest_discover_tests(filter_test)
```

```cpp
// filter_test.cpp
#include <gtest/gtest.h>
#include "filter.hpp"          // std::vector<float> clip(const std::vector<float>&, float lo, float hi)

TEST(Clip, DropsOutOfRange) {
    std::vector<float> in{0.1f, 1.0f, 50.0f};
    auto out = clip(in, 0.3f, 30.0f);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_FLOAT_EQ(out[0], 1.0f);
}
```

```cpp
// Array of structs (AoS) vs struct of arrays (SoA)
#include <vector>

struct ParticleAoS { float x, y, yaw, weight, vx, vy, age, id; };   // 32 bytes each
std::vector<ParticleAoS> aos(10'000);

struct ParticlesSoA {                                                // one array per field
    std::vector<float> x, y, yaw, weight, vx, vy, age, id;
};

float sum_weights(const ParticlesSoA& p) {   // touches only the 'weight' array:
    float s = 0;                              // 16 weights per cache line, and
    for (float w : p.weight) s += w;          // the compiler can vectorise it
    return s;
}
```

```bash
cmake -S . -B build-asan -DENABLE_ASAN=ON && cmake --build build-asan && ctest --test-dir build-asan
clang-tidy -p build src/*.cpp --checks='bugprone-*,performance-*,modernize-*'
perf record -g ./build/robot_node && perf report
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| `-Werror` | compiler flag | treat every warning as a build failure |
| AddressSanitizer | `-fsanitize=address` | catches use-after-free, out-of-bounds and leaks at run time, with a stack trace |
| ThreadSanitizer | `-fsanitize=thread` | catches data races between threads |
| `clang-tidy` | static analyser | reads your code and flags bug-prone or old-fashioned patterns |
| `TEST`, `EXPECT_*`, `ASSERT_*` | GoogleTest | a named test; `EXPECT` continues on failure, `ASSERT` stops |
| `perf` | Linux profiler | samples where the CPU spends time, per function |
| cache line | 64 bytes | the smallest chunk the CPU ever fetches from memory |
| AoS / SoA | data layouts | one array of whole objects vs one array per field |

</div>

In one sentence: **let tools find the bugs, let the profiler find the slow parts, and lay data out the way the CPU reads it.**

## See it

Update one field of every particle. Each cell is 4 bytes, each row one 64-byte cache line. Compare how many
lines the CPU must fetch for each layout.

<div class="kb-widget" data-widget="cpp-cache-lines"></div>

## Worked example

A particle filter with 10 000 particles of 32 bytes runs the resampling step, which reads only `weight`.

- **AoS**: weights are 32 bytes apart, so each 64-byte cache line holds 2 useful floats.
  $10\,000 / 2 = 5\,000$ lines fetched, 320 KB moved for 40 KB of data.
- **SoA**: weights are packed, 16 per line. $10\,000 / 16 = 625$ lines, 40 KB moved. **8x less memory traffic**,
  and the loop vectorises.
- **Linked list of particles**: every node is somewhere random on the heap. Up to 10 000 lines, each a likely
  cache miss of about 100 ns: about **1 ms** just waiting for memory, a whole control period.

## Try it yourself

1. In the widget, switch the task to "update x, y and yaw". How does the gap between AoS and SoA change? When would AoS win?
2. Write a function with an off-by-one write past the end of a `std::vector`. Run it normally, then with AddressSanitizer.
3. Add `clang-tidy` with `modernize-*` to a small old-style file (raw loops, `NULL`, `new`). List the suggestions it makes.
4. Profile a debug build and a release build of the same filter. Which functions disappear from the release profile, and why?

## Key takeaways

- CI order: warnings as errors, unit tests, sanitizers, static analysis.
- Hardware goes behind interfaces so tests run on any laptop or CI server.
- Profile release builds before optimising; guesses are usually wrong.
- Memory access patterns dominate: contiguous, cache-line friendly data beats clever algorithms on pointer-heavy data.
- Keep the hot loop free of allocation, locks, I/O and virtual calls that block inlining.

!!! tip "Deep study"
    Modules 13, 15 and 16 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-13) cover
    thread-safe logging, `std::error_code`, CMake `PUBLIC`/`PRIVATE`, a performance checklist with profiling
    workflow, and a capstone multi-threaded sensor pipeline with tests and sanitizers (its source is in the repo's
    `capstone/` folder). Appendices A and C have real failure case studies and a testing discipline checklist.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>
- :material-book-open-variant: [C++ Core Guidelines](https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines) <span class="kb-summary">· Bjarne Stroustrup and Herb Sutter · docs · free</span><br><span class="kb-summary">Rules for safe, modern C++ (ownership, interfaces, concurrency) that clang-tidy can check for you.</span>

<!-- /kb:resources -->
