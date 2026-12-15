# Getting started

Everything is in `gekkophysics.h`, in the `GekkoPhysics` namespace. A world owns all of its memory; bodies, shape groups and shapes are `BodyId`, `ShapeGroupId` and `ShapeId` handles, `INVALID_ID` when missing.

## World

```cpp
World world({
    .type = WorldType::World2D,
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
- `ShapeDef::Sphere`, `Box` and `Capsule` start with friction 1/2 and no restitution. `center` and `rotation` place a shape on its body, and `Mat3::RotateX`, `RotateY` and `RotateZ` turn one by whole degrees.
- `GetBody` gives the body to read or change. Bodies that come to rest sleep until something wakes them: giving one a velocity wakes it, and `WakeBody` wakes one moved by hand.

## Shape groups

Every shape lives in a shape group of its body. A group holds the collision filter and is one entry in the broadphase, so a body made of many shapes costs about as much as one until it gets close to something. `AddShape(body, def)` adds to the body's oldest group and makes a default one when there is none, which is all a simple body needs.

```cpp
BodyId ship = world.CreateBody();
world.AddShape(ship, ShapeDef::Box(Vec3(Unit{2}, half, half)));
world.AddShape(ship, ShapeDef::Sphere(half, Vec3(Unit{2}, Unit{0}, Unit{0})));

ShapeGroupId pickup = world.AddShapeGroup(ship, {.layer = 4, .is_trigger = true});
world.AddGroupShape(pickup, ShapeDef::Sphere(Unit{3}));
```

- A group starts on layer 1 with a mask that touches every layer. Two groups touch when either mask holds the other's layer; the groups of one body never touch each other.
- A trigger group (`is_trigger`) reports touches without pushing anything.
- `SetGroupFilter` changes the layer, mask and trigger flag later, and `SetGroupEnabled` turns a group off: it touches nothing and queries skip it. Both wake what the group touches, and pairs that stop matching end in the next step.
- `BodyGroups(body)`, `GroupShapes(group)` and `BodyShapes(body)` list the ids, newest first. `RemoveShapeGroup` removes a group with its shapes.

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

Each step advances one tick. `GetContactBegins` and `GetContactEnds` list the pairs that started or stopped touching, with both bodies, groups and shapes and whether it was a trigger. `GetContacts` lists every touching pair with its point, normal and depth. The spans belong to the world and stay valid until the next step.

Destroying a body or removing a group or shape ends its contacts in the next step.

## Drawing

Derive from `DebugDraw`, pass it to `SetDebugDraw` and call `DrawDebug`. It gets every shape, and every contact when its flags ask for them, in floats meant for drawing only. The examples draw with raylib in `examples/common/raylib_debug_draw.cpp`.
