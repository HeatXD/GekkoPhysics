# Characters and queries

## Moving a character

`gekko_body_move` moves a kinematic body by a velocity for one tick and slides along what it hits instead of stopping, the way Godot's `CharacterBody` does.

```c
GekkoBodyConfig config = gekko_body_config(GekkoKinematicBody, gekko_vec3(0, GEKKO_FIXED(2), 0));
int player = gekko_body_create(world, &config);
GekkoShapeConfig capsule = gekko_capsule(gekko_fixed_ratio(1, 2), GEKKO_FIXED(2));
gekko_shape_add(world, player, &capsule);

GekkoMoveConfig move = gekko_move_config(gekko_vec3(0, GEKKO_FIXED_ONE, 0));
GekkoVec3 velocity = gekko_vec3(0, 0, 0);

velocity.x = input * GEKKO_FIXED(6);
velocity.y -= gekko_fixed_ratio(10, 60);
GekkoMoveResult result = gekko_body_move(world, player, velocity, &move);
velocity = result.velocity;
if (result.on_floor && jump) {
    velocity.y = GEKKO_FIXED(8);
}
```

Feed `result.velocity` into the next move. `on_floor`, `on_wall`, `on_ceiling`, `floor_normal` and `wall_normal` say what the body touched. In the move config, `floor_max_angle` sets which slopes count as floor, and `snap_length` keeps the body on the floor walking down steps and slopes. The body's own velocity is left alone.

`gekko_body_move_hits` lists every hit of the last move in order, like Godot's `get_slide_collision`: the body and shape, the point, the normal, the `travel` before the hit and the `remainder` left at it. The list belongs to the world and stays valid until the next move. Dynamic bodies are not pushed by a move; push them yourself:

```c
int count = 0;
const GekkoMoveHit* hits = gekko_body_move_hits(world, &count);
for (int i = 0; i < count; i++) {
    if (gekko_body_user_data(world, hits[i].body) == CRATE) {
        gekko_body_set_velocity(world, hits[i].body, push);
    }
}
```

## Manual kinematic bodies

The step moves a kinematic body by its velocity. Set `manual` in its config and the step never moves it: only `gekko_body_move` and `gekko_body_set_position` do, while its velocity still pushes and carries the dynamic bodies it touches. Give a character its move velocity so what it touches sees it moving:

```c
config.manual = true;

GekkoMoveResult result = gekko_body_move(world, player, velocity, &move);
gekko_body_set_velocity(world, player, result.velocity);
```

## Queries

```c
GekkoQueryFilter filter = gekko_query_filter(GEKKO_ALL_LAYERS);
filter.exclude_body = player;

GekkoQueryHit hit;
if (gekko_query_ray(world, from, to, &filter, &hit)) {
    int target = hit.body;
}

GekkoShapeConfig probe = gekko_sphere(gekko_fixed_ratio(1, 2));
gekko_query_cast(world, &probe, gekko_basis_identity(), from, to, &filter, &hit);

int count = 0;
const int* shapes = gekko_query_overlap(world, &probe, center, gekko_basis_identity(), &filter, &count);
```

- `gekko_query_ray` finds the first shape the segment hits, `gekko_query_cast` the first shape a moving shape hits. `hit.fraction` says how far along, from 0 to `GEKKO_FIXED_ONE`.
- `gekko_query_overlap` lists every shape overlapping a shape, sorted by handle. The list belongs to the world and stays valid until the next overlap query.
- Triggers are skipped unless `include_triggers` is set.
