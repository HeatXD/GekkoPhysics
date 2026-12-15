# GekkoPhysics

Deterministic fixed-point physics for rollback games, in C++20. Every number is a 64-bit fixed point value with 16 fractional bits, so the same inputs give the same bits on every platform, and a world saves and loads as plain bytes. It has 2D and 3D worlds, spheres, boxes and capsules grouped into compound bodies, triggers, contact events, queries, character movement and sleeping, and it fits next to [GekkoNet](https://github.com/HeatXD/GekkoNet).

```cpp
#include "gekkophysics.h"

using namespace GekkoPhysics;

World world({.type = WorldType::World2D});

BodyId floor = world.CreateBody({.type = BodyType::Static, .position = Vec3(Unit{0}, Unit{-1}, Unit{0})});
world.AddShape(floor, ShapeDef::Box(Vec3(Unit{20}, Unit{1}, Unit{1})));

BodyId ball = world.CreateBody({.position = Vec3(Unit{0}, Unit{4}, Unit{0})});
world.AddShape(ball, ShapeDef::Sphere(Ratio(1, 2)));

world.Step();
std::span<const uint8_t> state = world.Save();
```

## Building

```sh
git clone --recursive https://github.com/HeatXD/GekkoPhysics
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --build-config Release
```

Add `-DGEKKOPHYSICS_BUILD_EXAMPLES=ON` to build the examples. They download raylib on configure.

To use it in your own project, add it as a subdirectory, link `GekkoPhysics` and include `gekkophysics.h`:

```cmake
add_subdirectory(GekkoPhysics)
target_link_libraries(MyGame PRIVATE GekkoPhysics)
```

## Docs

- [Getting started](docs/getting-started.md): worlds, bodies, shape groups, stepping and events
- [Values](docs/values.md): making exact values, limits and deterministic math
- [Rollback](docs/rollback.md): save, load, checksums and GekkoNet
- [Characters and queries](docs/characters.md): `MoveAndSlide`, rays, casts and overlaps
- [Examples](docs/examples.md): the example programs with screenshots
- [Performance](docs/performance.md): benchmark numbers
- [Architecture](docs/architecture.md): how a world is laid out and what a step does

![pile_3d](docs/images/pile_3d.png)

## License

GekkoPhysics is licensed under the [BSD-2-Clause license](LICENSE.md).

| Library | License |
| --- | --- |
| [fpm](https://github.com/MikeLankamp/fpm) | MIT |
| [xxHash](https://github.com/Cyan4973/xxHash) | BSD-2-Clause |
| [doctest](https://github.com/doctest/doctest) | MIT |
| [raylib](https://github.com/raysan5/raylib) | zlib |
