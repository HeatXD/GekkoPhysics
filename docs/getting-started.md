# Getting started

Everything is in `gekkophysics.h`. A world owns all of its memory; bodies and shapes are `int` handles, `GEKKO_INVALID` when missing.

## World

```c
GekkoWorld* world = NULL;
GekkoWorldConfig config = gekko_world_config(GekkoWorld2D);
config.gravity = gekko_vec3(0, GEKKO_FIXED(-20), 0);
gekko_world_create(&world, &config);
```

`gekko_world_config` fills in 60 ticks per second, a gravity of -10 on y and 8 solver iterations. In a `GekkoWorld2D` world bodies move in the xy plane only.

## Bodies and shapes

```c
GekkoBodyConfig floor = gekko_body_config(GekkoStaticBody, gekko_vec3(0, GEKKO_FIXED(-1), 0));
GekkoShapeConfig ground = gekko_box(gekko_vec3(GEKKO_FIXED(20), GEKKO_FIXED(1), GEKKO_FIXED(1)));
gekko_shape_add(world, gekko_body_create(world, &floor), &ground);

GekkoBodyConfig crate = gekko_body_config(GekkoDynamicBody, gekko_vec3(0, GEKKO_FIXED(4), 0));
crate.velocity = gekko_vec3(GEKKO_FIXED(2), 0, 0);
int box = gekko_body_create(world, &crate);

GekkoFixed half = gekko_fixed_ratio(1, 2);
GekkoShapeConfig shape = gekko_box(gekko_vec3(half, half, half));
shape.bounce = gekko_fixed_ratio(1, 5);
gekko_shape_add(world, box, &shape);
```

- **Static** bodies never move. **Kinematic** bodies move by their velocity or by `gekko_body_move` and push without being pushed; a `manual` one is never moved by the step. **Dynamic** bodies fall, collide and get pushed; they never rotate by themselves.
- A body can hold several shapes. `offset` and `basis` place a shape on its body; `gekko_basis_euler` turns one by degrees.
- `gekko_sphere`, `gekko_box` and `gekko_capsule` start with friction 1/2, no bounce, layer 1 and a mask that touches every layer. Two shapes touch when either mask holds the other's layer.
- A `trigger` shape reports touches without pushing anything.
- Bodies that come to rest sleep until something wakes them. Setting a position, velocity or basis wakes a body.

## Stepping and events

```c
int count = 0;
GekkoWorldEvent** events = gekko_world_step(world, &count);
for (int i = 0; i < count; i++) {
    switch (events[i]->type) {
    case GekkoContactStarted:
        break;
    case GekkoContactEnded:
        break;
    }
}

GekkoVec3 position = gekko_body_position(world, box);
```

Each step advances one tick and returns the contacts that started or ended, in order. `events[i]->data.contact` holds both bodies and shapes and whether it was a trigger. `gekko_world_contacts` lists every touching pair with its point, normal and depth.

Destroying a body or removing a shape ends its contacts in the next step.

## Drawing

`gekko_world_debug_draw` calls back for every shape, and for every contact when asked, with float positions meant for drawing only. The examples use it with raylib in `examples/common/raylib_debug_draw.cpp`.
