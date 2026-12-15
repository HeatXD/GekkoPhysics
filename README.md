# GekkoPhysics

Deterministic fixed-point physics for rollback games, using 64-bit numbers with 16 fractional bits. The same inputs give the same result on every platform, and a world saves and loads as plain bytes.

## Building

```sh
git clone --recursive https://github.com/HeatXD/GekkoPhysics
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --build-config Release
```

Add `-DGEKKOPHYSICS_BUILD_EXAMPLES=ON` to build the raylib test scene.

To use it in your own project, add it as a subdirectory and link `GekkoPhysics`:

```cmake
add_subdirectory(GekkoPhysics)
target_link_libraries(MyGame PRIVATE GekkoPhysics)
```

## License

GekkoPhysics is licensed under the [BSD-2-Clause license](LICENSE.md).

| Library | License |
| --- | --- |
| [fpm](https://github.com/MikeLankamp/fpm), patched at build time for 64-bit numbers on MSVC | MIT |
| [xxHash](https://github.com/Cyan4973/xxHash) (checksums) | BSD-2-Clause |
| [doctest](https://github.com/doctest/doctest) (tests) | MIT |
| [raylib](https://github.com/raysan5/raylib) and [raylib-cpp](https://github.com/RobLoach/raylib-cpp) (example) | zlib |
