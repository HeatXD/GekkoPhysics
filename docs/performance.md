# Performance

`GekkoPhysicsBenchmark --ticks=300 --max=1000`, Release, AMD Ryzen 7 5800X, single-threaded. Every tick saves, loads and steps the world, like a rollback would. Times are averages per tick over the first five seconds, while the scenes are still falling and settling.

| Scene | Bodies | Step µs | Save µs | Load µs | Save size |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D spheres | 100 | 57 | 29 | 59 | 10 KB |
| 2D spheres | 250 | 160 | 62 | 81 | 27 KB |
| 2D spheres | 500 | 346 | 105 | 97 | 57 KB |
| 2D spheres | 1000 | 695 | 203 | 169 | 117 KB |
| 2D boxes | 100 | 33 | 18 | 17 | 9 KB |
| 2D boxes | 250 | 122 | 47 | 39 | 24 KB |
| 2D boxes | 500 | 279 | 93 | 78 | 49 KB |
| 2D boxes | 1000 | 594 | 187 | 158 | 102 KB |
| 3D mixed | 100 | 31 | 20 | 16 | 10 KB |
| 3D mixed | 250 | 117 | 51 | 42 | 27 KB |
| 3D mixed | 500 | 344 | 104 | 86 | 56 KB |
| 3D mixed | 1000 | 1118 | 215 | 179 | 115 KB |

Once a pile comes to rest it falls asleep. The same 1000-body scenes step in 208 µs (2D spheres), 204 µs (2D boxes) and 397 µs (3D mixed) after twenty seconds.

Queries against the 1000-body scenes, per query: a ray across the scene takes 8 to 10 µs, a sphere overlap 4 to 5 µs and a sphere cast 6 to 7 µs.
