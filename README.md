# GekkoPhysics

Deterministic fixed-point physics for rollback games. Every number is a 64-bit fixed point value with 16 fractional bits, so the same inputs give the same bits on every platform, and a world saves and loads as plain bytes. It has a C API in the style of [GekkoNet](https://github.com/HeatXD/GekkoNet): 2D and 3D worlds, spheres, boxes and capsules, triggers, contact events, queries, character movement and sleeping.

```c
#include "gekkophysics.h"

GekkoWorld* world = NULL;
GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
gekko_world_create(&world, &config);

GekkoBodyConfig body = gekko_body_config(GekkoDynamicBody, gekko_vec3(0, GEKKO_FIXED(4), 0));
GekkoShapeConfig sphere = gekko_sphere(gekko_fixed_ratio(1, 2));
int ball = gekko_body_create(world, &body);
gekko_shape_add(world, ball, &sphere);

int count = 0;
GekkoWorldEvent** events = gekko_world_step(world, &count);

gekko_world_destroy(&world);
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

- [Getting started](docs/getting-started.md): worlds, bodies, shapes, stepping and events
- [Values](docs/values.md): making exact fixed point values, limits and deterministic math
- [Rollback](docs/rollback.md): save, load, checksums and GekkoNet
- [Characters and queries](docs/characters.md): `gekko_body_move`, rays, casts and overlaps
- [Examples](docs/examples.md): the example programs with screenshots
- [Performance](docs/performance.md): benchmark numbers

![pile_3d](docs/images/pile_3d.png)

## License

GekkoPhysics is licensed under the [BSD-2-Clause license](LICENSE.md).

| Library | License |
| --- | --- |
| [fpm](https://github.com/MikeLankamp/fpm), patched at build time for 64-bit numbers on MSVC | MIT |
| [xxHash](https://github.com/Cyan4973/xxHash) (checksums) | BSD-2-Clause |
| [doctest](https://github.com/doctest/doctest) (tests) | MIT |
| [raylib](https://github.com/raysan5/raylib) (examples) | zlib |
