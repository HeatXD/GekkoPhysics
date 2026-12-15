# GekkoPhysics

Deterministic fixed-point physics for rollback games, using 64-bit numbers with 16 fractional bits. The same inputs give the same result on every platform, and a world saves and loads as plain bytes.

## Building

```sh
git clone --recursive https://github.com/HeatXD/GekkoPhysics
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --build-config Release
```

Add `-DGEKKOPHYSICS_BUILD_EXAMPLES=ON` to build the examples. They download raylib on configure.

To use it in your own project, add it as a subdirectory and link `GekkoPhysics`:

```cmake
add_subdirectory(GekkoPhysics)
target_link_libraries(MyGame PRIVATE GekkoPhysics)
```

## Usage

```cpp
#include "gekko_physics.h"

using namespace GekkoPhysics;

World world;

BodyDef floor;
floor.type = BodyType::Static;
floor.position = Vec3(Unit{0}, Unit{-1}, Unit{0});
world.AddShape(world.CreateBody(floor), ShapeDef::Box(Vec3(Unit{10}, Unit{1}, Unit{10})));

BodyDef box;
box.position = Vec3(Unit{0}, Unit{4}, Unit{0});
BodyId id = world.CreateBody(box);
world.AddShape(id, ShapeDef::Box(Vec3(Unit{1} / Unit{2}, Unit{1} / Unit{2}, Unit{1} / Unit{2})));

for (int tick = 0; tick < 60; tick++) {
    world.Step();
}
Unit height = world.GetBody(id).position.y;
```

`WorldDef` picks 2D or 3D, gravity and the tick rate. Bodies are static, kinematic or dynamic, with mass, friction, restitution, layers and triggers. `GetContacts`, `GetContactBegins` and `GetContactEnds` report what touches. `RayCast`, `OverlapShape` and `ShapeCast` query the world, and `MoveAndSlide` moves a character the way Godot's `CharacterBody` does. Bodies that come to rest sleep until something hits them.

`World::Save` writes the whole state as compact bytes and `World::Load` reads it back, which is all a rollback needs. `Load` refuses anything that is not a valid save, and `Checksum` hashes the state with xxHash to compare worlds between players.

Positions are limited to ±2^20 units, speeds to 2^16 units per second and shape sizes to 2^10 units, so no product overflows; the world clamps to these limits rather than breaking.

## Examples

Build with `-DGEKKOPHYSICS_BUILD_EXAMPLES=ON`, then run them from `build/examples`. Every window example takes `--screenshot <path> --frames <n>` to save frame n and exit. Right drag orbits the 3D views, the wheel zooms, C shows contacts.

**hello_world**: a box falls on a floor and its height is printed. No window.

```sh
build/examples/example_hello_world
```

**pyramid_2d**: a 2D box pyramid. Left click drops a sphere, right click a box.

```sh
build/examples/example_pyramid_2d
```

![pyramid_2d](docs/images/pyramid_2d.png)

**pile_3d**: spheres, boxes and capsules falling into a container.

```sh
build/examples/example_pile_3d
```

![pile_3d](docs/images/pile_3d.png)

**triggers**: a trigger area turns green while bodies pass through it, counted with the begin and end events.

```sh
build/examples/example_triggers
```

![triggers](docs/images/triggers.png)

**rollback**: saves every tick, rewinds 60 ticks with R (and every two seconds on its own), replays the inputs and checks the state hash matches.

```sh
build/examples/example_rollback
```

![rollback](docs/images/rollback.png)

**stress**: the benchmark scenes. 1, 2 and 3 pick the scene, up and down the body count. Shows step, save and load time and the save size.

```sh
build/examples/example_stress --scene spheres2d --count 1000
```

| spheres2d | boxes2d | mixed3d |
| --- | --- | --- |
| ![spheres2d](docs/images/stress_spheres2d.png) | ![boxes2d](docs/images/stress_boxes2d.png) | ![mixed3d](docs/images/stress_mixed3d.png) |

**test_scene**: a sphere you move with the arrows and space, next to boxes, a capsule and a body made of three spheres. Tab switches to a capsule on a slope.

```sh
build/examples/example_test_scene
```

![test_scene](docs/images/test_scene.png)

## Performance

`GekkoPhysicsBenchmark --ticks=300 --max=1000`, Release, AMD Ryzen 7 5800X, single-threaded. Every tick saves, loads and steps the world, like a rollback would. Times are averages per tick over the first five seconds, while the scenes are still falling and settling.

| Scene | Bodies | Step µs | Save µs | Load µs | Save size |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D spheres | 100 | 57 | 29 | 59 | 10 KB |
| 2D spheres | 250 | 160 | 62 | 81 | 27 KB |
| 2D spheres | 500 | 346 | 105 | 97 | 57 KB |
| 2D spheres | 1000 | 695 | 203 | 169 | 117 KB |
| 2D boxes | 100 | 33 | 18 | 17 | 9 KB |
| 2D boxes | 250 | 122 | 47 | 39 | 24 KB |
| 2D boxes | 500 | 279 | 93 | 78 | 49 KB |
| 2D boxes | 1000 | 594 | 187 | 158 | 102 KB |
| 3D mixed | 100 | 31 | 20 | 16 | 10 KB |
| 3D mixed | 250 | 117 | 51 | 42 | 27 KB |
| 3D mixed | 500 | 344 | 104 | 86 | 56 KB |
| 3D mixed | 1000 | 1118 | 215 | 179 | 115 KB |

Once a pile comes to rest it falls asleep. The same 1000-body scenes step in 208 µs (2D spheres), 204 µs (2D boxes) and 397 µs (3D mixed) after twenty seconds.

Queries against the 1000-body scenes, per query: a ray across the scene takes 8 to 10 µs, a sphere overlap 4 to 5 µs and a sphere cast 6 to 7 µs.

## License

GekkoPhysics is licensed under the [BSD-2-Clause license](LICENSE.md).

| Library | License |
| --- | --- |
| [fpm](https://github.com/MikeLankamp/fpm), patched at build time for 64-bit numbers on MSVC | MIT |
| [xxHash](https://github.com/Cyan4973/xxHash) (checksums) | BSD-2-Clause |
| [doctest](https://github.com/doctest/doctest) (tests) | MIT |
| [raylib](https://github.com/raysan5/raylib) (examples) | zlib |
