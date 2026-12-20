---
id: c-plus-plus-compilation-and-cmake
title: "C++ compilation and CMake"
summary: "How a folder of .cpp and .hpp files becomes one robot executable: preprocessor, compiler, linker, and the CMake file that drives them."
difficulty: beginner
status: draft
prerequisites: []
also_in: []
tags: [c++, cmake, compiler, linker, build]
resources: [robotics-cpp-notes, cppreference, cmake-tutorial]
added: 2026-12-20
---

# C++ compilation and CMake

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Leads to:** [C++ types and data layout](../c-plus-plus-types-and-data-layout/index.md)</p>

<!-- /kb:meta -->

## The idea

Python reads your script and runs it line by line. C++ does all the reading up front. Before the robot moves
a single joint, a chain of tools turns your text into machine code for one specific CPU, checks every type,
and stitches the pieces together. That is why C++ is fast and predictable enough for a 1 kHz motor loop, and
also why its errors can look scary: each tool in the chain complains in its own voice.

Think of a car factory line with four stations:

1. **Preprocessor.** Pastes in every `#include`d header and expands macros. Output: one huge text file per `.cpp`, called a *translation unit*.
2. **Compiler.** Turns each translation unit into machine code, one `.o` object file each. It checks syntax and types, but it only ever sees *one file at a time*.
3. **Linker.** Joins all the `.o` files and libraries into one executable and connects every function call to the one place that function is defined.
4. **Loader.** At run time the OS maps the executable and its shared libraries (`.so`) into memory and starts `main()`.

Knowing which station complained tells you where to look. A missing semicolon is a compiler error. An
"undefined reference" is a linker error: everything looked fine file by file, but nobody actually *defined*
the function you promised.

## The code

A tiny robot project split the way real ones are: a header that *declares*, a source file that *defines*, and a `main`.

```cpp
// imu.hpp: the promise (declarations only)
#pragma once                 // paste me at most once per translation unit
namespace robot {
double read_yaw_rate();      // "this exists somewhere"
}
```

```cpp
// imu.cpp: the delivery (definition)
#include "imu.hpp"
namespace robot {
double read_yaw_rate() { return 0.02; }  // rad/s, a stand-in for a real driver
}
```

```cpp
// main.cpp
#include <iostream>
#include "imu.hpp"
int main() {
    std::cout << "yaw rate: " << robot::read_yaw_rate() << " rad/s\n";
}
```

```cmake
# CMakeLists.txt
cmake_minimum_required(VERSION 3.20)
project(robot_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(imu imu.cpp)                       # a reusable piece
target_include_directories(imu PUBLIC .)       # users of imu can find imu.hpp
target_compile_options(imu PRIVATE -Wall -Wextra -Wpedantic)

add_executable(robot_demo main.cpp)
target_link_libraries(robot_demo PRIVATE imu)  # link step: main.o + libimu.a
```

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release   # configure: write Makefiles/Ninja files
cmake --build build -j                           # compile + link, in parallel
./build/robot_demo
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| `#include "imu.hpp"` | preprocessor directive | copy-paste the header's text right here |
| `#pragma once` | include guard | stop the same header being pasted twice into one file |
| declaration | `double read_yaw_rate();` | a promise: "a function with this shape exists" |
| definition | `{ return 0.02; }` | the actual body; must exist exactly once in the program |
| translation unit | one `.cpp` after preprocessing | the only thing the compiler ever sees at once |
| `.o` object file | compiler output | machine code with "holes" where calls to other files go |
| linker | `ld`, `lld` | fills the holes by matching names across all `.o` files |
| `add_library` / `add_executable` | CMake targets | named things CMake knows how to build |
| `PUBLIC` / `PRIVATE` | usage requirements | whether a setting is passed on to whoever links this target |

</div>

In one sentence: **headers promise, source files deliver, the compiler checks each file alone, and the linker checks that every promise was kept exactly once.**

That last rule has a name, the **One Definition Rule (ODR)**. Break it one way (no definition) and you get
*undefined reference*. Break it the other way (a function body in a header without `inline`, included by two
`.cpp` files) and you get *multiple definition*. Break it silently (two different `struct Pose` in two files)
and you get undefined behaviour that no tool may catch.

## See it

Pick a bug and press **Build**. Watch which station stops the line, and read the message it prints.

<div class="kb-widget" data-widget="cpp-build-pipeline"></div>

## Worked example

You add `double read_pitch();` to `imu.hpp`, call it from `main.cpp`, and forget to write it in `imu.cpp`.

1. Preprocessor: fine, it only pastes text.
2. Compiler on `main.cpp`: fine. It saw the declaration, so it knows the call is legal, and leaves a hole named `robot::read_pitch()`.
3. Compiler on `imu.cpp`: fine. Nothing there mentions `read_pitch`.
4. Linker: looks for a definition of `robot::read_pitch()` in every `.o` and library. Finds none:
   `undefined reference to 'robot::read_pitch()'`.

The fix is in `imu.cpp`, not in `main.cpp`, even though the error mentions `main.o`. The linker tells you
*who called*, not *who forgot*.

## Try it yourself

1. In the widget, compare "missing semicolon" with "missing definition". Which one names a line number, and why can the other not?
2. Put `double gain() { return 2.0; }` (no `inline`) in a header included by two `.cpp` files. Predict the error, then check in the widget. Then fix it two ways: `inline`, or move the body to a `.cpp`.
3. Change only a comment in `imu.hpp`. Which files does CMake recompile? Now change only `imu.cpp`. Why is splitting declarations from definitions a build-time win in a large robot codebase?
4. Add `-Werror` to the compile options and write `int x; return x;`. Which station now stops the build?

## Key takeaways

- C++ builds in stages: preprocess, compile each `.cpp` alone, link everything, then load.
- Compiler errors are about one file; linker errors are about the whole program (missing or duplicate definitions).
- Headers hold declarations (and `inline`/template code); exactly one `.cpp` holds each definition.
- Use target-based CMake (`target_link_libraries`, `target_include_directories`) with `PUBLIC`/`PRIVATE`, never global flags.
- Turn warnings up (`-Wall -Wextra -Wpedantic`, ideally `-Werror` in CI): the compiler is your first test.

!!! tip "Deep study"
    Modules 01 and 09 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-01) go further into
    include guards, ODR failure cases, reading compiler errors and laying out a multi-target CMake project with GTest.

<p class="kb-credit">This C++ series follows the outline of <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar. The explanations, code and widgets here are written fresh for this site; go to the notes for the full deep dive.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>
- :material-book-open-variant: [CMake tutorial](https://cmake.org/cmake/help/latest/guide/tutorial/index.html) <span class="kb-summary">· Kitware · docs · free</span><br><span class="kb-summary">The official step-by-step guide to modern, target-based CMake.</span>

<!-- /kb:resources -->
