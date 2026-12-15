# Getting started

Everything is in `gekkophysics.h`, in the `GekkoPhysics` namespace. A world owns all of its memory; bodies and shapes are `BodyId` and `ShapeId` handles, `INVALID_ID` when missing.

## World

```cpp
World world({
    .dimensions = Dimensions::Two,
    .gravity = Vec3(Unit{0}, Unit{-20}, Unit{0}),
});
```

Every def is a plain struct with defaults, so designated initializers name only what differs. A `WorldDef` starts with 3D, a gravity of -10 on y, 60 ticks per second and 8 solver iterations. In a 2D world bodies move in the xy plane and rotate only around z.

## Bodies and shapes

```cpp
BodyId floor = world.CreateBody({
    .type = BodyType::Static,
    .position = Vec3(Unit{0}, Unit{-1}, Unit{0}),
});
world.AddShape(floor, ShapeDef::Box(Vec3(Unit{20}, Unit{1}, Unit{1})));

BodyId crate = world.CreateBody({
    .position = Vec3(Unit{0}, Unit{4}, Unit{0}),
    .velocity = Vec3(Unit{2}, Unit{0}, Unit{0}),
});
Unit half = Ratio(1, 2);
ShapeDef box = ShapeDef::Box(Vec3(half, half, half));
box.restitution = Ratio(1, 5);
world.AddShape(crate, box);
```

- **Static** bodies never move. **Kinematic** bodies move by their velocity or by `MoveAndSlide` and push without being pushed; a `manual` one is never moved by the step. **Dynamic** bodies fall, collide and get pushed; they never rotate by themselves.
- A body can hold several shapes; `BodyShapes(body)` lists them. `center` and `rotation` place a shape on its body, and `Mat3::RotateX`, `RotateY` and `RotateZ` turn one by whole degrees.
- `ShapeDef::Sphere`, `Box` and `Capsule` start with friction 1/2, no restitution, layer 1 and a mask that touches every layer. Two shapes touch when either mask holds the other's layer. `SetShapeFilter` changes the layer, mask and trigger flag later.
- A trigger shape (`is_trigger`) reports touches without pushing anything.
- `GetBody` gives the body to read or change. Bodies that come to rest sleep until something wakes them: giving one a velocity wakes it, and `WakeBody` wakes one moved by hand.

## Stepping and events

```cpp
world.Step();
for (const ContactEvent& begin : world.GetContactBegins()) {
    if (begin.is_trigger) {
        Collect(begin.body_a, begin.body_b);
    }
}
for (const Contact& contact : world.GetContacts()) {
    Unit depth = contact.depth;
}
Vec3 position = world.GetBody(crate).position;
```

Each step advances one tick. `GetContactBegins` and `GetContactEnds` list the pairs that started or stopped touching, with both bodies and shapes and whether it was a trigger. `GetContacts` lists every touching pair with its point, normal and depth. The spans belong to the world and stay valid until the next step.

Destroying a body or removing a shape ends its contacts in the next step.

## Drawing

Derive from `DebugDraw`, pass it to `SetDebugDraw` and call `DrawDebug`. It gets every shape, and every contact when its flags ask for them, in floats meant for drawing only. The examples draw with raylib in `examples/common/raylib_debug_draw.cpp`.
