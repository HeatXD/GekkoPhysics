# Values

`GekkoFixed` is an `int64_t` holding a number with 16 fractional bits: `GEKKO_FIXED_ONE` is 65536. Every value the world simulates with is one, so the result is the same bits on every platform.

## Making values

Never convert a float into a simulated value. Two machines can round the same float differently, and one bit of difference grows into a desync. Make every constant exactly instead, so every player starts from identical bits:

```c
GekkoFixed three = GEKKO_FIXED(3);
GekkoFixed half = gekko_fixed_ratio(1, 2);
GekkoFixed speed = 0;
gekko_fixed_parse("1.25", &speed);
```

- `GEKKO_FIXED(whole)` makes a whole number.
- `gekko_fixed_ratio(num, den)` rounds a fraction to the nearest value.
- `gekko_fixed_parse` reads a decimal like `"-0.75"` from text, such as a config file, without going through a float.

`gekko_fixed_to_float` turns a value into a `double` for drawing and display. Never feed the result back into the simulation.

## Math

`gekko_fixed_mul`, `gekko_fixed_div`, `gekko_fixed_sqrt`, `gekko_fixed_sin` and `gekko_fixed_cos` (in degrees), `gekko_vec3_length`, `gekko_vec3_normalize` and `gekko_basis_euler` are deterministic, for game code that works with the same values. Adding and subtracting two `GekkoFixed` values, or multiplying one by an `int`, is plain integer math and exact.

## Limits

Positions are clamped to ±2^20 units, speeds to 2^16 units per second and shape sizes to 2^10 units, so no product the world computes overflows 64 bits.
