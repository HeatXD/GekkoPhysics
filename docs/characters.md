# Characters and queries

## Moving a character

`MoveAndSlide` moves a kinematic body by a velocity for one tick and slides along what it hits instead of stopping, the way Godot's `CharacterBody` does.

```cpp
BodyId player = world.CreateBody({
    .type = BodyType::Kinematic,
    .position = Vec3(Unit{0}, Unit{2}, Unit{0}),
});
world.AddShape(player, ShapeDef::Capsule(Ratio(1, 2), Unit{2}));

Vec3 velocity;
velocity.x = Unit{input * 6};
velocity.y -= Ratio(10, 60);
MoveResult result = world.MoveAndSlide(player, velocity);
velocity = result.velocity;
if (result.on_floor && jump) {
    velocity.y = Unit{8};
}
```

Feed `result.velocity` into the next move. `on_floor`, `on_wall`, `on_ceiling`, `floor_normal` and `wall_normal` say what the body touched. In the `MoveDef`, `up` and `floor_max_angle` set which slopes count as floor, and `snap_length` keeps the body on the floor walking down steps and slopes. The body's own velocity is left alone.

`GetMoveHits` lists every hit of the last move in order, like Godot's `get_slide_collision`: the body, group and shape, the point, the normal, the `travel` before the hit and the `remainder` left at it. Dynamic bodies are not pushed by a move; push them yourself:

```cpp
for (const MoveHit& hit : world.GetMoveHits()) {
    if (world.GetBody(hit.body).user_data == CRATE) {
        world.GetBody(hit.body).velocity = push;
    }
}
```

## Manual kinematic bodies

The step moves a kinematic body by its velocity. Set `manual` and the step never moves it: only `MoveAndSlide` and changing its position do, while its velocity still pushes and carries the dynamic bodies it touches. Give a character its move velocity so what it touches sees it moving:

```cpp
BodyId player = world.CreateBody({.type = BodyType::Kinematic, .manual = true});

MoveResult result = world.MoveAndSlide(player, velocity);
world.GetBody(player).velocity = result.velocity;
```

## Queries

```cpp
QueryFilter filter{.exclude_body = player};

RayHit hit;
if (world.RayCast(from, to, hit, filter)) {
    BodyId target = hit.body;
}

ShapeDef probe = ShapeDef::Sphere(Ratio(1, 2));
world.ShapeCast(probe, Mat3(), from, to, hit, filter);

for (ShapeId shape : world.OverlapShape(probe, center, Mat3(), filter)) {
    BodyId body = world.GetShape(shape).body;
}
```

- `RayCast` finds the first shape the segment hits, `ShapeCast` the first shape a moving shape hits. `hit.fraction` says how far along, from 0 to 1.
- `OverlapShape` lists every shape overlapping a shape, sorted by id. The span belongs to the world and stays valid until the next overlap query.
- Filters use the groups: trigger groups are skipped unless `include_triggers` is set, `mask` picks the group layers to look at, and disabled groups are never seen. Hits carry the `body`, `group` and `shape`.
- `MoveAndSlide` moves with the enabled solid groups of the body and hits what their masks touch.
