#include "doctest/doctest.h"
#include "gekko_math.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <type_traits>

using GekkoMath::ParseUnit;
using GekkoMath::Ratio;
using GekkoMath::Unit;
using GekkoMath::Wide;

namespace {

const int CASES = 20000;
const int FRACTION_BITS = 16;
const int MAX_RAW_BITS = 62;
const int64_t ONE_RAW = int64_t{1} << FRACTION_BITS;
const long double PI = 3.141592653589793238462643383279502884L;

struct Rng {
    uint64_t state;

    uint64_t Next() {
        uint64_t z = (state += 0x9e3779b97f4a7c15ull);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        return z ^ (z >> 31);
    }

    int Between(int lo, int hi) {
        return lo + static_cast<int>(Next() % static_cast<uint64_t>(hi - lo + 1));
    }
};

int64_t RandomRaw(Rng& rng, int bits) {
    if (bits <= 0) {
        return 0;
    }
    uint64_t top = uint64_t{1} << (bits - 1);
    int64_t magnitude = static_cast<int64_t>(top | (rng.Next() & (top - 1)));
    return (rng.Next() & 1) ? -magnitude : magnitude;
}

int64_t RandomNearOneRaw(Rng& rng) {
    int64_t magnitude = ONE_RAW + rng.Between(-1024, 1024);
    return (rng.Next() & 1) ? -magnitude : magnitude;
}

int RandomBits(Rng& rng, int min_bits, int max_bits) {
    return rng.Between(min_bits, max_bits);
}

int64_t RandomOperand(Rng& rng, int max_bits) {
    if (max_bits > FRACTION_BITS && rng.Between(0, 3) == 0) {
        return RandomNearOneRaw(rng);
    }
    return RandomRaw(rng, RandomBits(rng, 1, max_bits));
}

int RawBits(int64_t raw) {
    uint64_t magnitude = raw < 0 ? 0 - static_cast<uint64_t>(raw) : static_cast<uint64_t>(raw);
    int bits = 0;
    while (magnitude != 0) {
        ++bits;
        magnitude >>= 1;
    }
    return bits;
}

Unit Raw(int64_t raw) {
    return Unit::from_raw_value(raw);
}

Wide Magnitude(Wide value) {
    return value < Wide{0} ? -value : value;
}

int64_t QuotientRoundedHalfAwayFromZero(Wide numerator, Wide denominator) {
    bool negative = (numerator < Wide{0}) != (denominator < Wide{0});
    Wide n = Magnitude(numerator);
    Wide d = Magnitude(denominator);
    Wide quotient = n / d;
    Wide remainder = n % d;
    if (remainder * Wide{2} >= d) {
        quotient = quotient + Wide{1};
    }
    return static_cast<int64_t>(negative ? -quotient : quotient);
}

int64_t ExactProductRaw(int64_t a, int64_t b) {
    Wide product = Wide{a} * Wide{b};
    Wide floor = product / Wide{ONE_RAW};
    Wide remainder = product - floor * Wide{ONE_RAW};
    if (remainder < 0) {
        floor -= 1;
        remainder += Wide{ONE_RAW};
    }
    return static_cast<int64_t>(remainder * 2 >= Wide{ONE_RAW} ? floor + 1 : floor);
}

int64_t ExactQuotientRaw(int64_t a, int64_t b) {
    return QuotientRoundedHalfAwayFromZero(Wide{a} * Wide{ONE_RAW}, Wide{b});
}

int64_t ExactSqrtRaw(int64_t raw) {
    Wide scaled = Wide{raw} * Wide{ONE_RAW};
    int64_t root = static_cast<int64_t>(std::sqrt(static_cast<double>(raw)) * 256.0);
    while (Wide{root} * Wide{root} > scaled) {
        --root;
    }
    while (Wide{root + 1} * Wide{root + 1} <= scaled) {
        ++root;
    }
    Wide twice_root_plus_one = Wide{2 * root + 1};
    if (scaled * Wide{4} > twice_root_plus_one * twice_root_plus_one) {
        ++root;
    }
    return root;
}

long double ToReal(Unit value) {
    return static_cast<long double>(value.raw_value()) / ONE_RAW;
}

long double SinCosError(Unit angle) {
    long double real = ToReal(angle);
    long double sin_error = std::fabs(ToReal(fpm::sin(angle)) - std::sin(real));
    long double cos_error = std::fabs(ToReal(fpm::cos(angle)) - std::cos(real));
    return sin_error > cos_error ? sin_error : cos_error;
}

struct Fnv {
    uint64_t hash = 0xcbf29ce484222325ull;

    void Add(Unit value) {
        uint64_t raw = static_cast<uint64_t>(value.raw_value());
        for (int i = 0; i < 8; ++i) {
            hash ^= (raw >> (i * 8)) & 0xff;
            hash *= 0x100000001b3ull;
        }
    }
};

} // namespace

TEST_CASE("fixed point addition and subtraction are exact for values up to 2^46") {
    Rng rng{1};
    for (int i = 0; i < CASES; ++i) {
        int64_t a = RandomOperand(rng, MAX_RAW_BITS);
        int64_t b = RandomOperand(rng, MAX_RAW_BITS);
        CHECK((Raw(a) + Raw(b)).raw_value() == a + b);
        CHECK((Raw(a) - Raw(b)).raw_value() == a - b);
    }
}

TEST_CASE("fixed point multiplication rounds to nearest with ties up") {
    Rng rng{2};
    for (int i = 0; i < CASES; ++i) {
        int64_t a = RandomOperand(rng, MAX_RAW_BITS);
        int64_t b = RandomOperand(rng, MAX_RAW_BITS + FRACTION_BITS - RawBits(a));
        CHECK((Raw(a) * Raw(b)).raw_value() == ExactProductRaw(a, b));
    }

    Unit half = Raw(ONE_RAW / 2);
    CHECK((Raw(1) * half).raw_value() == 1);
    CHECK((Raw(-1) * half).raw_value() == 0);
    CHECK((Raw(3) * half).raw_value() == 2);
    CHECK((Raw(-3) * half).raw_value() == -1);
    CHECK((Raw(1) * Raw(ONE_RAW / 2 - 1)).raw_value() == 0);
}

TEST_CASE("fixed point division rounds to nearest with ties away from zero") {
    Rng rng{3};
    for (int i = 0; i < CASES; ++i) {
        int64_t a = RandomOperand(rng, MAX_RAW_BITS);
        int min_divisor_bits = RawBits(a) + FRACTION_BITS + 1 - MAX_RAW_BITS;
        int64_t b =
            RandomRaw(rng, RandomBits(rng, min_divisor_bits < 1 ? 1 : min_divisor_bits, 62));
        if (rng.Between(0, 3) == 0) {
            b = RandomNearOneRaw(rng);
        }
        CHECK((Raw(a) / Raw(b)).raw_value() == ExactQuotientRaw(a, b));
    }

    CHECK((Raw(1) / Unit{2}).raw_value() == 1);
    CHECK((Raw(-1) / Unit{2}).raw_value() == -1);
    CHECK((Raw(3) / Unit{2}).raw_value() == 2);
    CHECK((Raw(1) / Unit{3}).raw_value() == 0);
    CHECK((Unit{1} / Unit{3}).raw_value() == 21845);
    CHECK((Unit{2} / Unit{3}).raw_value() == 43691);
}

TEST_CASE("fixed point sqrt rounds to nearest over the whole positive range") {
    Rng rng{4};
    for (int i = 0; i < CASES; ++i) {
        int64_t raw = RandomRaw(rng, RandomBits(rng, 1, 63));
        raw = raw < 0 ? -raw : raw;
        CHECK(fpm::sqrt(Raw(raw)).raw_value() == ExactSqrtRaw(raw));
    }

    int64_t largest = std::numeric_limits<int64_t>::max();
    CHECK(fpm::sqrt(Raw(largest)).raw_value() == ExactSqrtRaw(largest));
    CHECK(fpm::sqrt(Unit{0}) == Unit{0});
    CHECK(fpm::sqrt(Unit{1}) == Unit{1});
    CHECK(fpm::sqrt(Unit{1 << 20}) == Unit{1 << 10});
    CHECK(GekkoMath::sqrt(Raw(1)).raw_value() == 256);
}

TEST_CASE("the fast sqrt matches fpm everywhere") {
    Rng rng{14};
    for (int i = 0; i < CASES * 5; ++i) {
        int64_t raw = RandomRaw(rng, RandomBits(rng, 1, 63));
        raw = raw < 0 ? -raw : raw;
        CHECK(GekkoMath::sqrt(Raw(raw)) == fpm::sqrt(Raw(raw)));
    }
    for (int64_t raw = 0; raw < 70000; ++raw) {
        CHECK(GekkoMath::sqrt(Raw(raw)) == fpm::sqrt(Raw(raw)));
    }
    for (int64_t root = 1; root < (int64_t{1} << 31); root = root * 3 + 1) {
        for (int64_t offset = -2; offset <= 2; ++offset) {
            const int64_t raw = ((root * root) >> FRACTION_BITS) + offset;
            if (raw >= 0) {
                CHECK(GekkoMath::sqrt(Raw(raw)) == fpm::sqrt(Raw(raw)));
            }
        }
    }
    const int64_t edge = int64_t{1} << 48;
    for (int64_t raw = edge - 3; raw <= edge + 3; ++raw) {
        CHECK(GekkoMath::sqrt(Raw(raw)) == fpm::sqrt(Raw(raw)));
    }
}

TEST_CASE("halving matches dividing by two") {
    Rng rng{15};
    for (int i = 0; i < CASES; ++i) {
        const Unit value = Raw(RandomOperand(rng, 46));
        CHECK(GekkoMath::Half(value) == value / Unit{2});
    }
    for (int64_t raw = -5; raw <= 5; ++raw) {
        CHECK(GekkoMath::Half(Raw(raw)) == Raw(raw) / Unit{2});
    }
}

TEST_CASE("fixed point products and quotients at the int64 edge stay exact") {
    Unit largest = std::numeric_limits<Unit>::max();
    Unit lowest = std::numeric_limits<Unit>::lowest();
    CHECK(largest * Unit{1} == largest);
    CHECK(lowest * Unit{1} == lowest);
    CHECK((largest * Raw(ONE_RAW / 2)).raw_value() ==
          ExactProductRaw(largest.raw_value(), ONE_RAW / 2));
    CHECK(largest / Unit{1} == largest);
    CHECK(lowest / Unit{1} == lowest);
    CHECK((largest / largest) == Unit{1});
}

TEST_CASE("fixed point multiplication past the int64 range wraps around silently") {
    CHECK(Unit{int64_t{1} << 23} * Unit{int64_t{1} << 24} == std::numeric_limits<Unit>::lowest());
    CHECK(Unit{int64_t{1} << 24} * Unit{int64_t{1} << 24} == Unit{0});
    CHECK(Unit{int64_t{1} << 30} * Unit{int64_t{1} << 20} == Unit{0});
}

TEST_CASE("fixed point division to a quotient past the int64 range wraps around silently") {
    CHECK(Unit{int64_t{1} << 40} / Raw(1) == Unit{0});
    CHECK(Unit{int64_t{1} << 31} / Raw(1) == std::numeric_limits<Unit>::lowest());
}

TEST_CASE("fixed point construction from an integer at 2^47 or beyond wraps around silently") {
    CHECK(Unit{(int64_t{1} << 47) - 1}.raw_value() == ((int64_t{1} << 47) - 1) << FRACTION_BITS);
    CHECK(Unit{int64_t{1} << 47} == std::numeric_limits<Unit>::lowest());
    CHECK(Unit{int64_t{1} << 48} == Unit{0});
}

#ifdef NDEBUG
TEST_CASE("fixed point sqrt of a negative number asserts in debug and returns zero in release") {
    CHECK(fpm::sqrt(Raw(-1)) == Unit{0});
    CHECK(fpm::sqrt(Unit{-4}) == Unit{0});
    CHECK(fpm::sqrt(std::numeric_limits<Unit>::lowest()) == Unit{0});
}
#endif

TEST_CASE("fixed point sin and cos stay within 4.5e-4 for angles up to 100 radians") {
    Rng rng{5};
    long double worst = 0;
    int64_t limit = 100 * ONE_RAW;
    for (int64_t raw = -limit; raw <= limit; raw += 97) {
        long double error = SinCosError(Raw(raw));
        worst = error > worst ? error : worst;
    }
    for (int i = 0; i < CASES; ++i) {
        Unit angle = Raw(static_cast<int64_t>(rng.Next() % (2 * limit + 1)) - limit);
        long double error = SinCosError(angle);
        worst = error > worst ? error : worst;
    }
    CHECK(worst < 4.5e-4L);
}

TEST_CASE("fixed point sin and cos drift with the angle because two pi is rounded") {
    CHECK(SinCosError(Unit{1000}) < 7e-4L);
    CHECK(SinCosError(Unit{-1000}) < 7e-4L);
    CHECK(SinCosError(Unit{100000} + Raw(ONE_RAW / 2)) > 1e-2L);
}

TEST_CASE("sindeg and cosdeg stay within 4.5e-4 for every whole degree in three turns") {
    long double worst = 0;
    for (int degrees = -1080; degrees <= 1080; ++degrees) {
        long double radians = degrees * PI / 180;
        long double sin_error = std::fabs(ToReal(GekkoMath::sindeg(degrees)) - std::sin(radians));
        long double cos_error = std::fabs(ToReal(GekkoMath::cosdeg(degrees)) - std::cos(radians));
        worst = sin_error > worst ? sin_error : worst;
        worst = cos_error > worst ? cos_error : worst;
        if (degrees % 90 == 0) {
            CHECK(ToReal(GekkoMath::sindeg(degrees)) == std::round(std::sin(radians)));
            CHECK(ToReal(GekkoMath::cosdeg(degrees)) == std::round(std::cos(radians)));
        }
    }
    CHECK(worst < 4.5e-4L);
}

TEST_CASE("fixed point results are the same on every platform") {
    Rng rng{6};
    Fnv fnv;
    Unit accumulator = Unit{1};
    for (int i = 0; i < CASES; ++i) {
        int64_t a = RandomOperand(rng, MAX_RAW_BITS);
        int64_t b = RandomOperand(rng, MAX_RAW_BITS + FRACTION_BITS - RawBits(a));
        int64_t divisor = RandomRaw(rng, RandomBits(rng, 20, 62));
        int64_t angle = static_cast<int64_t>(rng.Next() % (2000 * ONE_RAW + 1)) - 1000 * ONE_RAW;
        fnv.Add(Raw(a) + Raw(b));
        fnv.Add(Raw(a) - Raw(b));
        fnv.Add(Raw(a) * Raw(b));
        fnv.Add(Raw(b) / Raw(divisor));
        fnv.Add(fpm::sqrt(fpm::abs(Raw(a))));
        fnv.Add(fpm::sin(Raw(angle)));
        fnv.Add(fpm::cos(Raw(angle)));
        fnv.Add(GekkoMath::sindeg(i % 720 - 360));
        fnv.Add(GekkoMath::cosdeg(i % 720 - 360));
        accumulator = fpm::sqrt(accumulator * accumulator +
                                Raw(static_cast<int64_t>(rng.Next() % (16 * ONE_RAW))) / Unit{7});
        fnv.Add(accumulator);
    }
    CHECK(fnv.hash == 0x7fead3c5c8af9593ull);
}

static_assert(!std::is_constructible_v<Unit, double>);
static_assert(!std::is_constructible_v<Unit, float>);

TEST_CASE("ratios round to the nearest unit, ties away from zero") {
    CHECK(Ratio(1, 2).raw_value() == ONE_RAW / 2);
    CHECK(Ratio(-3, 4).raw_value() == -ONE_RAW * 3 / 4);
    CHECK(Ratio(3, -4).raw_value() == -ONE_RAW * 3 / 4);
    CHECK(Ratio(1, 3).raw_value() == 21845);
    CHECK(Ratio(-1, 3).raw_value() == -21845);
    CHECK(Ratio(2, 3).raw_value() == 43691);
    CHECK(Ratio(1, 2 * ONE_RAW).raw_value() == 1);
    CHECK(Ratio(-1, 2 * ONE_RAW).raw_value() == -1);
    CHECK(Ratio(1, 0) == Unit{0});
    CHECK(Ratio(INT64_MAX, 1).raw_value() == INT64_MAX);
    CHECK(Ratio(INT64_MIN, 1).raw_value() == -INT64_MAX);
    CHECK(Ratio(INT64_MIN, -1).raw_value() == INT64_MAX);
}

TEST_CASE("decimals are parsed exactly") {
    CHECK(ParseUnit("-1.25") == Ratio(-5, 4));
    CHECK(ParseUnit("0.1") == Ratio(1, 10));
    CHECK(ParseUnit("3") == Unit{3});
    CHECK(ParseUnit("+2.5") == Ratio(5, 2));
    CHECK(ParseUnit(".5") == Ratio(1, 2));
    CHECK(ParseUnit("7.") == Unit{7});
    CHECK(ParseUnit("-0") == Unit{0});
    CHECK(ParseUnit("0.33333333333333333333") == Ratio(1, 3));

    CHECK_FALSE(ParseUnit("1.2x"));
    CHECK_FALSE(ParseUnit(""));
    CHECK_FALSE(ParseUnit("-"));
    CHECK_FALSE(ParseUnit("."));
    CHECK_FALSE(ParseUnit(" 1"));
    CHECK_FALSE(ParseUnit("1e3"));
    CHECK_FALSE(ParseUnit("--1"));
    CHECK_FALSE(ParseUnit("1.2.3"));
    CHECK_FALSE(ParseUnit("99999999999999999999"));
}
