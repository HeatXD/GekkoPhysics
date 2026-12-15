# Values

`Unit` is a 64-bit fixed point number with 16 fractional bits. Every value the world simulates with is one, so the result is the same bits on every platform. `Vec3` holds three of them and `Mat3` a rotation as three axes.

## Making values

A float never becomes a `Unit`: two machines can round the same float differently, and one bit of difference grows into a desync. `Unit{1.5}` does not compile. Make every constant exactly instead, so every player starts from identical bits:

```cpp
Unit three{3};
Unit half = Ratio(1, 2);
std::optional<Unit> speed = ParseUnit("1.25");
```

- `Unit{n}` makes a whole number.
- `Ratio(num, den)` rounds a fraction to the nearest value, ties away from zero.
- `ParseUnit` reads a decimal like `"-0.75"` from text, such as a config file, without going through a float. It returns nothing for anything that is not a plain decimal.

`static_cast<float>(value)` and `Vec3::AsFloat` give floats for drawing and display. Never feed them back into the simulation.

## Math

`+`, `-`, `*` and `/` on units and vectors, `sqrt`, `abs`, `length`, `normalize`, `Dot` and `Cross`, `sindeg` and `cosdeg` for whole degrees and `fpm::sin` and `fpm::cos` for radians are all deterministic, for game code that works with the same values.

## Limits

Positions are clamped to ±2^20 units, speeds to 2^16 units per second and shape sizes to 2^10 units, so no product the world computes overflows 64 bits.
