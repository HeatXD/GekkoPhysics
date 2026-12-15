#pragma once

#include "gekko_ds.h"
#include "gekko_math.h"

namespace GekkoPhysics {
using namespace GekkoDS;
using namespace GekkoMath;

using BodyId = int32_t;
using ShapeId = int32_t;
using ShapeGroupId = int32_t;

constexpr int32_t INVALID_ID = -1;
constexpr uint32_t ALL_LAYERS = 0xffffffffu;

// Products of coordinates must fit in 47 integer bits, so the world clamps everything to these.
constexpr int64_t MAX_COORDINATE = 1 << 20;
constexpr int64_t MAX_SPEED = 1 << 16;
constexpr int64_t MAX_SHAPE_SIZE = 1 << 10;
constexpr Unit MIN_SHAPE_SIZE = Unit::from_raw_value(64);
constexpr Unit MIN_MASS = Unit::from_raw_value(64);

// Touching bodies that all stay slower than SLEEP_SPEED for SLEEP_TICKS steps sleep together
// until something wakes one of them.
constexpr uint8_t SLEEP_TICKS = 30;
constexpr Unit SLEEP_SPEED = Unit::from_raw_value(1 << 12);

enum class WorldType : uint8_t {
    World3D,
    World2D,
};

enum class BodyType : uint8_t {
    Static,
    Kinematic,
    Dynamic,
};

enum class ShapeType : uint8_t {
    Sphere,
    Box,
    Capsule,
};

struct WorldDef {
    // In a 2D world bodies move in the xy plane and rotate only around z.
    WorldType type = WorldType::World3D;
    Vec3 gravity = Vec3(Unit{0}, Unit{-10}, Unit{0});
    Unit ticks_per_second{60};
    uint8_t solver_iterations = 8;
    // Threads a step may use, the calling thread included. Worlds with few shapes always step on
    // one thread, and every thread count gives the same results.
    uint8_t thread_count = 1;
};

struct BodyDef {
    BodyType type = BodyType::Dynamic;
    Vec3 position{};
    Mat3 rotation{};
    Vec3 velocity{};
    Unit mass{1};
    Unit gravity_scale{1};
    Unit linear_damping{0};
    uint64_t user_data = 0;
    bool can_sleep = true;
    // Kinematic only: the step never moves the body, but its velocity still pushes and carries
    // what it touches.
    bool manual = false;
};

struct ShapeDef {
    ShapeType type = ShapeType::Sphere;
    Vec3 center{};
    Mat3 rotation{};
    // Boxes use half_extents, spheres radius, capsules radius and height (caps included) along y.
    Vec3 half_extents = Vec3(Unit{1} / 2, Unit{1} / 2, Unit{1} / 2);
    Unit radius = Unit{1} / 2;
    Unit height{2};
    Unit friction = Unit{1} / 2;
    Unit restitution{0};

    static ShapeDef Sphere(Unit radius, Vec3 center = Vec3());
    static ShapeDef Box(Vec3 half_extents, Vec3 center = Vec3(), Mat3 rotation = Mat3());
    static ShapeDef Capsule(Unit radius, Unit height, Vec3 center = Vec3(), Mat3 rotation = Mat3());
};

// Shapes of a group share the filter and one broadphase bounds. Two groups touch when either mask
// holds the other's layer; a disabled group touches nothing and queries skip it.
struct ShapeGroupDef {
    uint32_t layer = 1;
    uint32_t mask = ALL_LAYERS;
    bool is_trigger = false;
    bool enabled = true;
};

struct Body {
    Vec3 position;
    Vec3 velocity;
    Mat3 rotation;
    Unit inverse_mass{1};
    Unit gravity_scale{1};
    Unit linear_damping{0};
    uint64_t user_data = 0;
    ShapeGroupId first_group = INVALID_ID;
    BodyType type = BodyType::Dynamic;
    bool can_sleep = true;
    bool manual = false;
    bool is_sleeping = false;
    uint8_t still_ticks = 0;

    bool IsDynamic() const {
        return type == BodyType::Dynamic;
    }

    bool IsSleeping() const {
        return is_sleeping;
    }

    bool IsAwakeDynamic() const {
        return IsDynamic() && !IsSleeping();
    }
};

struct ShapeGroup {
    BodyId body = INVALID_ID;
    ShapeGroupId next_group = INVALID_ID;
    ShapeId first_shape = INVALID_ID;
    uint32_t layer = 1;
    uint32_t mask = ALL_LAYERS;
    bool is_trigger = false;
    bool enabled = true;
    uint8_t padding[2] = {};
};

struct Shape {
    Vec3 center;
    Mat3 rotation;
    Vec3 half_extents;
    Unit radius{0};
    Unit height{0};
    Unit friction{0};
    Unit restitution{0};
    BodyId body = INVALID_ID;
    ShapeGroupId group = INVALID_ID;
    ShapeId next_shape = INVALID_ID;
    ShapeType type = ShapeType::Sphere;
    uint8_t padding[3] = {};
};

struct Contact {
    BodyId body_a = INVALID_ID;
    BodyId body_b = INVALID_ID;
    ShapeGroupId group_a = INVALID_ID;
    ShapeGroupId group_b = INVALID_ID;
    ShapeId shape_a = INVALID_ID;
    ShapeId shape_b = INVALID_ID;
    // Points from a to b.
    Vec3 normal;
    Vec3 point;
    Unit depth{0};
    Unit normal_impulse{0};
    Unit tangent_impulses[2] = {Unit{0}, Unit{0}};
    bool is_trigger = false;
    uint8_t padding[7] = {};
};

struct ContactEvent {
    BodyId body_a = INVALID_ID;
    BodyId body_b = INVALID_ID;
    ShapeGroupId group_a = INVALID_ID;
    ShapeGroupId group_b = INVALID_ID;
    ShapeId shape_a = INVALID_ID;
    ShapeId shape_b = INVALID_ID;
    bool is_trigger = false;
    uint8_t padding[3] = {};
};

struct QueryFilter {
    uint32_t mask = ALL_LAYERS;
    bool include_triggers = false;
    BodyId exclude_body = INVALID_ID;
};

struct RayHit {
    BodyId body = INVALID_ID;
    ShapeGroupId group = INVALID_ID;
    ShapeId shape = INVALID_ID;
    Vec3 point;
    // Points out of the hit shape, or against the motion when the query started inside it.
    Vec3 normal;
    Unit fraction{0};
};

// Moves a character like Godot's CharacterBody move_and_slide.
struct MoveDef {
    Vec3 up = Vec3(Unit{0}, Unit{1}, Unit{0});
    // Surfaces steeper than this many degrees from up are walls.
    int floor_max_angle = 45;
    uint8_t max_slides = 4;
    Unit margin = Unit{1} / Unit{128};
    // Keeps a character that walks off a step or down a slope on the floor; 0 turns it off.
    Unit snap_length = Unit{1} / Unit{10};
};

struct MoveHit {
    BodyId body = INVALID_ID;
    ShapeGroupId group = INVALID_ID;
    ShapeId shape = INVALID_ID;
    Vec3 point;
    // Points out of the hit shape.
    Vec3 normal;
    Vec3 travel;
    Vec3 remainder;
};

struct MoveResult {
    Vec3 velocity;
    Vec3 floor_normal;
    Vec3 wall_normal;
    uint32_t collisions = 0;
    bool on_floor = false;
    bool on_wall = false;
    bool on_ceiling = false;
};
} // namespace GekkoPhysics
