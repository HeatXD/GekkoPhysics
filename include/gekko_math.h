#pragma once

#include "fpm/fixed.hpp"
#include "fpm/math.hpp"

#if defined(_MSC_VER) && !defined(__clang__)
#include <__msvc_int128.hpp>
#endif

#include <algorithm>
#include <bit>
#include <cstdint>
#include <limits>
#include <optional>
#include <string_view>

namespace GekkoMath {
#if defined(_MSC_VER) && !defined(__clang__)
using Wide = std::_Signed128;
#else
using Wide = __int128;
#endif

using Unit = fpm::fixed<int64_t, Wide, 16>;

// num / den rounded to the nearest unit, ties away from zero; 0 when den is 0, saturating.
inline Unit Ratio(int64_t num, int64_t den) {
    if (den == 0) {
        return Unit{0};
    }
    const bool negative = (num < 0) != (den < 0);
    const Wide n = num < 0 ? Wide(0) - Wide(num) : Wide(num);
    const Wide d = den < 0 ? Wide(0) - Wide(den) : Wide(den);
    Wide magnitude = ((n << 16) + d / Wide(2)) / d;
    if (magnitude > Wide(std::numeric_limits<int64_t>::max())) {
        magnitude = Wide(std::numeric_limits<int64_t>::max());
    }
    const int64_t raw = int64_t(magnitude);
    return Unit::from_raw_value(negative ? -raw : raw);
}

// Reads a plain decimal like "-1.25" exactly, rounded to the nearest unit.
inline std::optional<Unit> ParseUnit(std::string_view text) {
    constexpr int64_t MAX_WHOLE = std::numeric_limits<int64_t>::max() >> 17;
    constexpr int64_t MAX_SCALE = 1000000000000;
    const bool negative = text.starts_with('-');
    if (negative || text.starts_with('+')) {
        text.remove_prefix(1);
    }
    auto is_digit = [](char c) { return c >= '0' && c <= '9'; };
    int64_t whole = 0;
    int64_t fraction = 0;
    int64_t scale = 1;
    bool digits = false;
    size_t at = 0;
    for (; at < text.size() && is_digit(text[at]); at++, digits = true) {
        whole = whole * 10 + (text[at] - '0');
        if (whole > MAX_WHOLE) {
            return std::nullopt;
        }
    }
    if (at < text.size() && text[at] == '.') {
        for (at++; at < text.size() && is_digit(text[at]); at++, digits = true) {
            if (scale < MAX_SCALE) {
                fraction = fraction * 10 + (text[at] - '0');
                scale *= 10;
            }
        }
    }
    if (!digits || at != text.size()) {
        return std::nullopt;
    }
    const Unit value = Unit::from_raw_value(whole << 16) + Ratio(fraction, scale);
    return negative ? -value : value;
}

// VISUALIZATION ONLY
struct Vec3F {
    float x, y, z;
    Vec3F() : x(0), y(0), z(0) {}
    Vec3F(float xx, float yy, float zz) : x(xx), y(yy), z(zz) {}
};

// VISUALIZATION ONLY
struct Mat3F {
    Vec3F cols[3];
    Mat3F() : cols{{0, 0, 0}, {0, 0, 0}, {0, 0, 0}} {}
    Mat3F(const Vec3F& c0, const Vec3F& c1, const Vec3F& c2) : cols{c0, c1, c2} {}
};

struct Vec3 {
    Unit x, y, z;

    Vec3() : x{0}, y{0}, z{0} {}
    Vec3(const Vec3& v) = default;
    Vec3(const Unit& xx, const Unit& yy, const Unit& zz) : x(xx), y(yy), z(zz) {}

    Unit Dot(const Vec3& other) const {
        return (x * other.x) + (y * other.y) + (z * other.z);
    }

    Vec3 Cross(const Vec3& other) const {
        return Vec3(
            y * other.z - z * other.y, z * other.x - x * other.z, x * other.y - y * other.x);
    }

    Vec3 operator+(const Vec3& other) const {
        return Vec3(x + other.x, y + other.y, z + other.z);
    }

    Vec3& operator+=(const Vec3& other) {
        *this = *this + other;
        return *this;
    }

    Vec3 operator+(const Unit& other) const {
        return Vec3(x + other, y + other, z + other);
    }

    Vec3& operator+=(const Unit& other) {
        *this = *this + other;
        return *this;
    }

    Vec3 operator-(const Vec3& other) const {
        return Vec3(x - other.x, y - other.y, z - other.z);
    }

    Vec3& operator-=(const Vec3& other) {
        *this = *this - other;
        return *this;
    }

    Vec3 operator-(const Unit& other) const {
        return Vec3(x - other, y - other, z - other);
    }

    Vec3& operator-=(const Unit& other) {
        *this = *this - other;
        return *this;
    }

    Vec3 operator/(const Vec3& other) const {
        return Vec3(x / other.x, y / other.y, z / other.z);
    }

    Vec3 operator/(const Unit& other) const {
        return Vec3(x / other, y / other, z / other);
    }

    Vec3& operator/=(const Vec3& other) {
        *this = *this / other;
        return *this;
    }

    Vec3& operator/=(const Unit& other) {
        *this = *this / other;
        return *this;
    }

    Vec3 operator*(const Vec3& other) const {
        return Vec3(x * other.x, y * other.y, z * other.z);
    }

    Vec3 operator*(const Unit& other) const {
        return Vec3(x * other, y * other, z * other);
    }

    Vec3& operator*=(const Vec3& other) {
        *this = *this * other;
        return *this;
    }

    Vec3& operator*=(const Unit& other) {
        *this = *this * other;
        return *this;
    }

    bool operator==(const Vec3& other) const {
        return x == other.x && y == other.y && z == other.z;
    }

    bool operator!=(const Vec3& other) const {
        return !(*this == other);
    }

    // VISUALIZATION ONLY
    Vec3F AsFloat() const {
        return Vec3F(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    }
};

inline Unit cosdeg(int deg) {
    int a = ((deg % 360) + 360) % 360;
    switch (a) {
    case 0:
        return Unit{1};
    case 90:
        return Unit{0};
    case 180:
        return Unit{-1};
    case 270:
        return Unit{0};
    default:
        return fpm::cos(Unit::pi() * Unit{deg} / Unit{180});
    }
}

inline Unit sindeg(int deg) {
    int a = ((deg % 360) + 360) % 360;
    switch (a) {
    case 0:
        return Unit{0};
    case 90:
        return Unit{1};
    case 180:
        return Unit{0};
    case 270:
        return Unit{-1};
    default:
        return fpm::sin(Unit::pi() * Unit{deg} / Unit{180});
    }
}

struct Mat3 {
    Vec3 cols[3]; // column-major: [right, up, forward]

    Mat3()
        : cols{Vec3(Unit{1}, Unit{0}, Unit{0}),
               Vec3(Unit{0}, Unit{1}, Unit{0}),
               Vec3(Unit{0}, Unit{0}, Unit{1})} {}

    Mat3(const Vec3& x, const Vec3& y, const Vec3& z) : cols{x, y, z} {}

    Vec3 operator*(const Vec3& v) const {
        return cols[0] * v.x + cols[1] * v.y + cols[2] * v.z;
    }

    Vec3 Transform(const Vec3& v) const {
        return *this * v;
    }

    // Transform point from local to world: world = origin + rotation * local
    Vec3 TransformPoint(const Vec3& local, const Vec3& origin) const {
        return origin + Transform(local);
    }

    Mat3 operator*(const Mat3& o) const {
        return Mat3(*this * o.cols[0], *this * o.cols[1], *this * o.cols[2]);
    }

    Mat3& operator*=(const Mat3& o) {
        *this = *this * o;
        return *this;
    }

    bool operator==(const Mat3& o) const {
        return cols[0] == o.cols[0] && cols[1] == o.cols[1] && cols[2] == o.cols[2];
    }

    static Mat3 RotateX(int deg) {
        Unit c = cosdeg(deg), s = sindeg(deg);
        return Mat3(
            Vec3(Unit{1}, Unit{0}, Unit{0}), Vec3(Unit{0}, c, s), Vec3(Unit{0}, Unit{0} - s, c));
    }

    static Mat3 RotateY(int deg) {
        Unit c = cosdeg(deg), s = sindeg(deg);
        return Mat3(
            Vec3(c, Unit{0}, Unit{0} - s), Vec3(Unit{0}, Unit{1}, Unit{0}), Vec3(s, Unit{0}, c));
    }

    // VISUALIZATION ONLY
    Mat3F AsFloat() const {
        return Mat3F(cols[0].AsFloat(), cols[1].AsFloat(), cols[2].AsFloat());
    }

    static Mat3 RotateZ(int deg) {
        Unit c = cosdeg(deg), s = sindeg(deg);
        return Mat3(
            Vec3(c, s, Unit{0}), Vec3(Unit{0} - s, c, Unit{0}), Vec3(Unit{0}, Unit{0}, Unit{1}));
    }
};

// util funcs
inline Unit abs(Unit num) {
    return fpm::abs(num);
}

namespace Detail {
constexpr uint64_t SlowFloorSqrt(uint64_t value) {
    uint64_t root = 0;
    while ((root + 1) * (root + 1) <= value) {
        root++;
    }
    return root;
}

struct SqrtTable {
    uint8_t roots[256] = {};

    constexpr SqrtTable() {
        for (uint64_t i = 0; i < 256; i++) {
            roots[i] = uint8_t(SlowFloorSqrt(i << 8));
        }
    }
};

inline constexpr SqrtTable SQRT_TABLE;

inline uint64_t FloorSqrt(uint64_t value) {
    constexpr uint64_t MAX_ROOT = 0xffffffffu;
    const int shift = std::max(0, (int(std::bit_width(value)) - 7) & ~1);
    uint64_t root = (uint64_t(SQRT_TABLE.roots[value >> shift]) << (shift / 2)) >> 4;
    root = root < 1 ? 1 : root;
    root = (root + value / root) / 2;
    root = (root + value / root) / 2;
    root = root > MAX_ROOT ? MAX_ROOT : root;
    while (root * root > value) {
        root--;
    }
    while (root < MAX_ROOT && (root + 1) * (root + 1) <= value) {
        root++;
    }
    return root;
}
} // namespace Detail

// Same result as fpm::sqrt, rounded to nearest, but without its bit loop when the value allows.
inline Unit sqrt(Unit num) {
    constexpr int64_t FAST_LIMIT = int64_t(1) << (64 - 16);
    if (num.raw_value() <= 0 || num.raw_value() >= FAST_LIMIT) {
        return fpm::sqrt(num);
    }
    const uint64_t scaled = uint64_t(num.raw_value()) << 16;
    uint64_t root = Detail::FloorSqrt(scaled);
    if (scaled - root * root > root) {
        root++;
    }
    return Unit::from_raw_value(int64_t(root));
}

// Same as dividing by Unit{2}, ties away from zero, without a division.
inline Unit Half(Unit value) {
    const int64_t raw = value.raw_value();
    return Unit::from_raw_value(raw / 2 + raw % 2);
}

inline Vec3 Half(const Vec3& v) {
    return Vec3(Half(v.x), Half(v.y), Half(v.z));
}

inline Unit clamp(Unit num, Unit lo, Unit hi) {
    return (num < lo) ? lo : (num > hi ? hi : num);
}

inline Unit length(const Vec3& vector) {
    return sqrt(vector.Dot(vector));
}

inline Vec3 DivideByLength(const Vec3& v, Unit len) {
    const Wide inverse = len.raw_value() > 0 ? Wide((int64_t(1) << 48) / len.raw_value())
                                             : (Wide(1) << 48) / Wide(len.raw_value());
    const Wide half = Wide(1) << 31;
    auto scale = [&](Unit component) {
        return Unit::from_raw_value(int64_t((Wide(component.raw_value()) * inverse + half) >> 32));
    };
    return Vec3(scale(v.x), scale(v.y), scale(v.z));
}

inline Vec3 normalize(const Vec3& v) {
    Unit len = length(v);
    if (len == Unit{0})
        return Vec3();
    return DivideByLength(v, len);
}

// Builds a rotation matrix orienting forward_axis (0=X, 1=Y, 2=Z)
// from `from` toward `to`, with `up` as the up hint.
inline Mat3 LookAt(const Vec3& from, const Vec3& to, const Vec3& up, int forward_axis = 2) {
    Vec3 fwd = to - from;
    Unit len = length(fwd);
    if (len == Unit{0})
        return Mat3();
    fwd = fwd / len;

    Vec3 right = fwd.Cross(up);
    Unit rlen = length(right);
    if (rlen == Unit{0}) {
        // fwd parallel to up — pick a fallback
        Vec3 fallback = (abs(fwd.x) < abs(fwd.y)) ? Vec3(Unit{1}, Unit{0}, Unit{0})
                                                  : Vec3(Unit{0}, Unit{1}, Unit{0});
        right = fwd.Cross(fallback);
        rlen = length(right);
    }
    right = right / rlen;
    Vec3 actual_up = right.Cross(fwd);

    switch (forward_axis) {
    case 0: // X-forward
        return Mat3(fwd, actual_up, right);
    case 1: // Y-forward
        return Mat3(right, fwd, actual_up);
    case 2: // Z-forward (default)
    default:
        return Mat3(right, actual_up, fwd);
    }
}

} // namespace GekkoMath