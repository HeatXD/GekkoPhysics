# Examples

Build with `-DGEKKOPHYSICS_BUILD_EXAMPLES=ON`, then run them from `build/examples`. They use only `gekkophysics.h` and draw with raylib. Every window example takes `--screenshot <path> --frames <n>` to save frame n and exit. Right drag orbits the 3D views, the wheel zooms, C shows contacts.

## hello_world

A box falls on a floor and its height is printed. No window.

```sh
build/examples/example_hello_world
```

## pyramid_2d

A 2D box pyramid. Left click drops a sphere, right click a box.

```sh
build/examples/example_pyramid_2d
```

![pyramid_2d](images/pyramid_2d.png)

## pile_3d

Spheres, boxes and capsules falling into a container.

```sh
build/examples/example_pile_3d
```

![pile_3d](images/pile_3d.png)

## triggers

A trigger area turns green while bodies pass through it, counted with the contact events.

```sh
build/examples/example_triggers
```

![triggers](images/triggers.png)

## rollback

Saves every tick, rewinds 60 ticks with R (and every two seconds on its own), replays the inputs and checks the checksum matches.

```sh
build/examples/example_rollback
```

![rollback](images/rollback.png)

## stress

The benchmark scenes. 1, 2 and 3 pick the scene, up and down the body count. Shows step, save and load time and the save size.

```sh
build/examples/example_stress --scene spheres2d --count 1000
```

| spheres2d | boxes2d | mixed3d |
| --- | --- | --- |
| ![spheres2d](images/stress_spheres2d.png) | ![boxes2d](images/stress_boxes2d.png) | ![mixed3d](images/stress_mixed3d.png) |

## test_scene

A sphere you move with the arrows and space, next to boxes, a capsule and a body made of three spheres. Tab switches to a capsule on a slope.

```sh
build/examples/example_test_scene
```

![test_scene](images/test_scene.png)
