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
    B --> C[Sort and sweep<br/>overlapping group pairs]
    C --> D[Shape pairs<br/>shape box against the other group's box]
    D --> E[Narrowphase<br/>pairs in key order, warm started from last tick]
    E --> F[Events<br/>begins and ends from sorted contacts]
    F --> G[Solve velocities<br/>sequential impulses, friction, restitution]
    G --> H[Integrate positions]
    H --> I[Solve positions<br/>push out overlap past the slop]
    I --> J[Sleep<br/>islands of touching bodies]
```

Every list the step builds is sorted by id or pair key before it is used, so the same world always takes the same path. Values are clamped to the limits on creation, every step and every load.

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
