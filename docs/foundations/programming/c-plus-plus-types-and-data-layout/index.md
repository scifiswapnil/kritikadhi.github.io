---
id: c-plus-plus-types-and-data-layout
title: "C++ types and data layout"
summary: "Fixed-width integers, const and constexpr, strings, enums and structs, and why the exact bytes of a sensor packet matter on a robot."
difficulty: beginner
status: draft
prerequisites: [c-plus-plus-compilation-and-cmake]
also_in: []
tags: [c++, types, struct, constexpr, endianness]
resources: [robotics-cpp-notes, cppreference]
added: 2026-12-20
---

# C++ types and data layout

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [C++ compilation and CMake](../c-plus-plus-compilation-and-cmake/index.md) &nbsp;·&nbsp; **Leads to:** [C++ containers and algorithms](../c-plus-plus-containers-and-algorithms/index.md)</p>

<!-- /kb:meta -->

## The idea

In C++ a variable is not a label on some value floating in the air. It is **a box of a known number of bytes
at a known place in memory**. The type tells the compiler how big the box is and how to read the bits inside.

That matters on a robot because the bytes leave the program. A motor controller on a CAN bus expects exactly
8 bytes, little-endian, with the speed in the first 2. An IMU over UART sends a 32-byte frame. If your `int`
is 4 bytes on the laptop and 2 on the microcontroller, or the compiler sneaks padding into your struct, the
robot reads garbage. Good C++ makes these sizes explicit and lets the compiler check them for you.

Four habits cover most of it:

- **Say the width.** Use `std::int16_t`, `std::uint32_t` from `<cstdint>` for anything that touches hardware or a wire format.
- **Lock what should not change.** `const` for values fixed at run time, `constexpr` for values the compiler can compute while building.
- **Name your states.** `enum class` instead of magic integers, so `Mode::Estop` can never be mixed up with `Error::Timeout`.
- **Know your layout.** Members are laid out in order, each aligned to its size, with padding in between. Order fields largest first.

## The code

```cpp
#include <bit>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

constexpr double kWheelRadius = 0.05;              // m, computed into the binary
constexpr double kTicksPerRev = 4096.0;
constexpr double kMetersPerTick = 2 * 3.14159265358979 * kWheelRadius / kTicksPerRev;
static_assert(kMetersPerTick < 1e-4, "encoder too coarse for odometry");

enum class Mode : std::uint8_t { Idle, Drive, Estop };   // 1 byte, type-safe

struct ImuSample {              // ordered largest first: no wasted bytes
    double        stamp_s;      // 8
    float         gyro_z;       // 4
    std::uint16_t seq;          // 2
    Mode          mode;         // 1
    std::uint8_t  flags;        // 1
};
static_assert(sizeof(ImuSample) == 16);

// Read a little-endian uint32 out of a raw byte buffer, safely.
std::uint32_t read_u32_le(const std::uint8_t* p) {
    std::uint32_t v;
    std::memcpy(&v, p, sizeof v);                        // no aliasing UB
    if constexpr (std::endian::native == std::endian::big) v = std::byteswap(v);  // C++23
    return v;
}

void log_topic(std::string_view name);                   // borrows, never copies
```

## The code in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| `std::uint16_t` | fixed-width integer | exactly 16 bits on every platform, unsigned |
| `const` | run-time constant | set once, then the compiler refuses any change |
| `constexpr` | compile-time constant | worked out while building, costs nothing at run time |
| `static_assert` | compile-time check | the build fails if this is false; a test that runs before the robot does |
| `enum class Mode : std::uint8_t` | scoped enumeration | named states, stored in 1 byte, no silent conversion to `int` |
| `sizeof`, `alignof` | layout queries | how many bytes a type takes, and which address multiples it may sit at |
| padding | invisible bytes | filler the compiler inserts so each member is aligned |
| endianness | byte order | which end of a multi-byte number comes first in memory or on the wire |
| `std::string_view` | non-owning string | a pointer plus length into someone else's text; cheap, but must not outlive it |

</div>

The rule behind struct layout: **each member starts at an address that is a multiple of its own alignment,
and the whole struct's size is rounded up to a multiple of its largest alignment.** Put a 1-byte field before an
8-byte field and the compiler must skip 7 bytes.

## See it

Choose a field order for the same IMU packet. Coloured cells are real data; hatched cells are padding.

<div class="kb-widget" data-widget="cpp-struct-layout"></div>

## Worked example

`struct Bad { std::uint8_t id; double ax; std::uint16_t seq; };`

1. `id` at offset 0, 1 byte.
2. `ax` needs an 8-aligned address: skip offsets 1 to 7 (7 bytes padding), place at 8, ends at 16.
3. `seq` needs 2-alignment: place at 16, ends at 18.
4. Largest alignment is 8, so round 18 up to **24**. Ten of 24 bytes are useful data.

Reorder to `double ax; std::uint16_t seq; std::uint8_t id;`: offsets 0, 8, 10, end at 11, round to **16**.
Same information, a third less memory, which matters when you keep 100 000 samples in a buffer.

For a wire format, do not rely on any compiler's padding at all. Either `static_assert` the exact `sizeof` and
offsets, or serialise field by field with `memcpy` (or `std::bit_cast`) as `read_u32_le` does.

## Try it yourself

1. In the widget, find the ordering with the most padding. How many bytes of a 1000-sample log are wasted?
2. Turn on "packed". The size drops, so why do embedded engineers still avoid packed structs for maths-heavy code? (Hint: unaligned loads.)
3. Write `constexpr` code that computes `kMetersPerTick` and add a `static_assert` that a 10 000-tick move is under 1 m. Break the assertion on purpose.
4. A `std::string_view` is stored in a class and points into a temporary `std::string`. Explain exactly when it starts pointing at freed memory.

## Key takeaways

- Every type is a box with a size and an alignment; use `<cstdint>` widths for anything hardware or wire facing.
- Prefer `constexpr` over `#define` for constants; use `static_assert` to turn assumptions into build errors.
- `enum class` gives named, scoped, sized states that cannot be mixed up with plain integers.
- Order struct members largest first; never assume a struct's bytes match a wire format without checking.
- Decode raw bytes with `memcpy` / `std::bit_cast` and handle endianness explicitly, never by casting pointers.

!!! tip "Deep study"
    Modules 02, 03 and 06 of [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes#module-02) cover
    scope and shadowing, namespaces, `auto`, const correctness, `std::chrono` timing, C++23 `std::println`, and
    `std::bit_cast` / `std::endian` for safe hardware deserialisation.

<p class="kb-credit">Outline after <a href="https://github.com/arjunskumar/Robotics_CPP_Notes">Robotics C++ Notes</a> by arjunskumar; text, code and widget written for this site.</p>

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Robotics C++ Notes](https://github.com/arjunskumar/Robotics_CPP_Notes) <span class="kb-summary">· arjunskumar · course · free</span><br><span class="kb-summary">Modern C++17/20/23 for robotics engineers in 16 modules, from compilation to lock-free concurrency, with a multi-threaded sensor-pipeline capstone. The outline Kritikadhi's C++ lessons follow; go here for the deep study.</span>
- :material-book-open-variant: [cppreference.com](https://en.cppreference.com/w/cpp) <span class="kb-summary">· community · docs · free</span><br><span class="kb-summary">The reference for the C++ language and standard library, with which standard each feature arrived in.</span>

<!-- /kb:resources -->
