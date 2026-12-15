# Performance

`GekkoPhysicsBenchmark --ticks=300 --max=1000`, Release, AMD Ryzen 7 5800X, single-threaded. Every tick saves, loads and steps the world, like a rollback would. Times are averages per tick over the first five seconds, while the scenes are still falling and settling.

| Scene | Bodies | Step µs | Save µs | Load µs | Save size |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D spheres | 100 | 51 | 23 | 63 | 10 KB |
| 2D spheres | 250 | 156 | 58 | 105 | 29 KB |
| 2D spheres | 500 | 346 | 112 | 115 | 63 KB |
| 2D spheres | 1000 | 697 | 223 | 205 | 129 KB |
| 2D boxes | 100 | 34 | 20 | 21 | 10 KB |
| 2D boxes | 250 | 121 | 51 | 50 | 26 KB |
| 2D boxes | 500 | 279 | 104 | 98 | 54 KB |
| 2D boxes | 1000 | 594 | 208 | 197 | 112 KB |
| 3D mixed | 100 | 31 | 22 | 21 | 10 KB |
| 3D mixed | 250 | 119 | 57 | 54 | 28 KB |
| 3D mixed | 500 | 346 | 117 | 113 | 60 KB |
| 3D mixed | 1000 | 1127 | 235 | 230 | 125 KB |
| 3D compound | 100 | 68 | 49 | 55 | 24 KB |
| 3D compound | 250 | 281 | 129 | 145 | 64 KB |
| 3D compound | 500 | 633 | 259 | 280 | 130 KB |
| 3D compound | 1000 | 1686 | 531 | 1022 | 265 KB |

The compound scene gives every body a box and two to five spheres and capsules, about 4.4 shapes per body, a quarter of them split over two groups. Each group is one broadphase entry; its shapes are only tested against the shapes of groups whose bounds they reach.

`--max=10000` adds larger scenes:

| Scene | 2000 | 4000 | 10000 |
| --- | ---: | ---: | ---: |
| 2D spheres step µs | 1472 | 2988 | 7471 |
| 2D boxes step µs | 1240 | 2719 | 7371 |
| 3D mixed step µs | 2726 | 6561 | 22060 |
| 3D compound step µs | 4227 | 10980 | 40193 |
| 2D spheres save / load µs | 440 / 400 | 873 / 864 | 2131 / 4490 |
| 3D compound save / load µs | 1053 / 2386 | 2189 / 5096 | 5606 / 12320 |

Once a pile comes to rest it falls asleep. The same 1000-body scenes step in 208 µs (2D spheres), 204 µs (2D boxes) and 397 µs (3D mixed) after twenty seconds.

Queries against the 1000-body scenes, per query: a ray across the scene takes 8 to 10 µs, a sphere overlap 4 to 5 µs and a sphere cast 6 to 7 µs.
