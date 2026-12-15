# Architecture

## Data

A world owns everything in dense sparse sets, so saving is a walk over arrays and ids stay stable across saves and loads.

```mermaid
flowchart LR
    World --> Bodies
    World --> Contacts
    Bodies -- "groups" --> Groups["Shape groups"]
    Groups -- "shapes" --> Shapes
    Contacts -. "body, group and shape of each side" .-> Shapes
```

| Part | Holds |
| --- | --- |
| Body | Position, velocity, rotation, inverse mass, damping, sleep state, user data. Static, kinematic or dynamic. |
| Shape group | The filter for its shapes: layer, mask, trigger and enabled. One broadphase proxy. |
| Shape | Geometry relative to its body, friction and restitution. |
| Contact | Both bodies, groups and shapes, normal, point, depth and the impulses solved last tick. |

## A step

```mermaid
flowchart TD
    A[Integrate velocities<br/>gravity and damping] --> B[Build proxies<br/>one box per enabled group]
    B --> C[Uniform grid<br/>overlapping group pairs; groups spanning many cells swept on x]
    C --> D[Shape pairs<br/>shape box against the other group's box]
    D --> E[Narrowphase<br/>pairs in key order, warm started from last tick]
    E --> F[Events<br/>begins and ends from sorted contacts]
    F --> G[Solve velocities<br/>sequential impulses, friction, restitution]
    G --> H[Integrate positions]
    H --> I[Solve positions<br/>push out overlap past the slop]
    I --> J[Sleep<br/>islands of touching bodies]
```

Every list the step builds is sorted by id or pair key before it is used, so the same world always takes the same path.

With `WorldDef::thread_count` above one and at least 1000 shapes, proxies, grid pairs, narrowphase, the solver and `Save` split their work over a worker pool. Pairs found in parallel are merged by key, contacts are built in key order on the calling thread, and the solver runs separate islands of touching bodies in parallel while each island keeps its contact order. Any thread count gives the same bytes. Values are clamped to the limits on creation, every step and every load.

## Around the step

```mermaid
flowchart LR
    Game -- "CreateBody, AddShapeGroup, AddShape" --> World
    Game -- "Step" --> World
    World -- "contacts, begins, ends" --> Game
    Game -- "RayCast, ShapeCast, OverlapShape" --> Queries
    Game -- "MoveAndSlide" --> Characters
    Queries --> World
    Characters --> World
    World -- "Save" --> Bytes
    Bytes -- "Load, validated" --> World
```

`Load` checks counts, ids, links and limits into temporaries first and changes nothing when the data is not a valid save.

## Files

| File | Holds |
| --- | --- |
| `include/gekkophysics.h` | The one header to include. |
| `include/gekko_defs.h` | Ids, limits, defs, bodies, shapes, contacts and query results. |
| `include/gekko_world.h` | `World`, `GroupList` and `ShapeList`. |
| `include/gekko_math.h` | `Unit`, `Vec3`, `Mat3` and fixed point helpers. |
| `include/gekko_shapes.h`, `gekko_algo.h` | Shape geometry and the collision, cast and bounds functions. |
| `include/gekko_vec.h`, `gekko_stream.h`, `gekko_sparse_set.h` | Containers and the save reader and writer, all included by `gekko_ds.h`. |
| `include/gekko_workers.h`, `gekko_debug_draw.h` | The worker pool and the debug draw interface. |
| `src/gekko_world_internal.h` | Helpers shared by the world sources. |
| `src/gekko_world.cpp` | Creating and removing bodies, groups and shapes. |
| `src/gekko_step.cpp` | The step, integration and sleep. |
| `src/gekko_broadphase.cpp` | Proxies, the grid and pairs. |
| `src/gekko_contacts.cpp` | Narrowphase, contacts and events. |
| `src/gekko_solver.cpp` | Islands and the velocity and position solver. |
| `src/gekko_save.cpp` | Save, load and checksum. |
| `src/gekko_queries.cpp` | Ray casts, shape casts and overlaps. |
| `src/gekko_character.cpp` | `MoveAndSlide`. |
| `src/gekko_debug_draw.cpp` | `DrawDebug`. |
| `src/gekko_algo.cpp`, `gekko_algo_casts.cpp` | Collisions and bounds, ray casts and sweeps. |
| `src/gekko_workers.cpp` | The worker pool. |
