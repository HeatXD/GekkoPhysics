# Performance

`GekkoPhysicsBenchmark --ticks=300 --max=1000`, Release, AMD Ryzen 7 5800X, single-threaded. Every tick saves, loads and steps the world, like a rollback would. Times are averages per tick over the first five seconds, while the scenes are still falling and settling.

| Scene | Bodies | Step µs | Save µs | Load µs | Save size |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D spheres | 100 | 44 | 6 | 10 | 10 KB |
| 2D spheres | 250 | 127 | 16 | 26 | 29 KB |
| 2D spheres | 500 | 281 | 33 | 56 | 63 KB |
| 2D spheres | 1000 | 539 | 62 | 105 | 129 KB |
| 2D boxes | 100 | 32 | 6 | 10 | 10 KB |
| 2D boxes | 250 | 113 | 14 | 24 | 26 KB |
| 2D boxes | 500 | 251 | 29 | 49 | 54 KB |
| 2D boxes | 1000 | 518 | 57 | 97 | 112 KB |
| 3D mixed | 100 | 29 | 8 | 10 | 10 KB |
| 3D mixed | 250 | 103 | 16 | 28 | 28 KB |
| 3D mixed | 500 | 253 | 32 | 54 | 60 KB |
| 3D mixed | 1000 | 779 | 67 | 111 | 125 KB |
| 3D compound | 100 | 54 | 13 | 25 | 24 KB |
| 3D compound | 250 | 207 | 35 | 66 | 64 KB |
| 3D compound | 500 | 433 | 71 | 136 | 130 KB |
| 3D compound | 1000 | 1042 | 155 | 281 | 265 KB |

The compound scene gives every body a box and two to five spheres and capsules, about 4.4 shapes per body, a quarter of them split over two groups. Each group is one broadphase entry; its shapes are only tested against the shapes of groups whose bounds they reach.

`--max=10000` adds larger scenes:

| Scene | 2000 | 4000 | 10000 |
| --- | ---: | ---: | ---: |
| 2D spheres step µs | 1064 | 2059 | 4589 |
| 2D boxes step µs | 1011 | 2073 | 4959 |
| 3D mixed step µs | 1745 | 3795 | 10247 |
| 3D compound step µs | 2252 | 4933 | 13743 |
| 2D spheres save / load µs | 120 / 202 | 236 / 396 | 661 / 950 |
| 3D compound save / load µs | 291 / 566 | 673 / 1246 | 1757 / 3132 |

Once a pile comes to rest it falls asleep. The same 1000-body scenes step in 159 µs (2D spheres), 126 µs (2D boxes) and 267 µs (3D mixed) after twenty seconds.

Queries against the 1000-body scenes, per query: a ray across the scene takes 7 to 8 µs, a sphere overlap 4 to 5 µs and a sphere cast 5 to 6 µs.

## Threads

`WorldDef::thread_count` defaults to 1, since the game usually owns the CPU budget. With more threads and at least 1000 shapes, the step and `Save` share their work with a worker pool; results are the same for any thread count. Piles that touch form one island and solve on one thread, so the solver limits the gain. Step µs at 10000 bodies with `--threads`:

| Scene | 1 | 2 | 4 | 8 |
| --- | ---: | ---: | ---: | ---: |
| 2D spheres | 4589 | 3945 | 3452 | 3309 |
| 2D boxes | 4959 | 3956 | 2926 | 2605 |
| 3D mixed | 10247 | 7865 | 6670 | 6040 |
| 3D compound | 13743 | 9778 | 7953 | 6935 |

Save at 10000 bodies drops from 661 to 382 µs (2D spheres) and from 1757 to 1106 µs (3D compound) with 8 threads; load stays on one thread.
