#pragma once

#include "doctest/doctest.h"
#include "gekko_algo.h"
#include "test_scenes.h"

#include <cstring>
#include <span>
#include <vector>

using namespace GekkoPhysics;
using TestScenes::Fraction;

namespace {
const Unit DT = Unit{1} / Unit{60};
const Unit SLOP = Fraction(1, 100);
const Unit HALF = Fraction(1, 2);

inline Vec3 V(Unit x, Unit y, Unit z = Unit{0}) {
    return Vec3(x, y, z);
}

inline World MakeWorld(WorldType type = WorldType::World3D,
                       Vec3 gravity = Vec3(Unit{0}, Unit{-10}, Unit{0})) {
    WorldDef def;
    def.type = type;
    def.gravity = gravity;
    return World(def);
}

inline World MakeWeightlessWorld(WorldType type = WorldType::World2D) {
    return MakeWorld(type, Vec3());
}

inline BodyId AddBody(World& world,
                      BodyType type,
                      Vec3 position,
                      const ShapeDef& shape,
                      Vec3 velocity = Vec3(),
                      Unit mass = Unit{1}) {
    BodyDef def;
    def.type = type;
    def.position = position;
    def.velocity = velocity;
    def.mass = mass;
    BodyId id = world.CreateBody(def);
    world.AddShape(id, shape);
    return id;
}

inline BodyId AddFilteredBody(
    World& world, BodyType type, Vec3 position, const ShapeDef& shape, const ShapeGroupDef& group) {
    BodyDef def;
    def.type = type;
    def.position = position;
    BodyId id = world.CreateBody(def);
    world.AddGroupShape(world.AddShapeGroup(id, group), shape);
    return id;
}

inline ShapeGroupId FirstGroup(const World& world, BodyId body) {
    return *world.BodyGroups(body).begin();
}

inline ShapeId FirstShape(const World& world, BodyId body) {
    return *world.BodyShapes(body).begin();
}

inline BodyId AddFloor(World& world) {
    return AddBody(world,
                   BodyType::Static,
                   V(Unit{0}, Unit{-1}),
                   ShapeDef::Box(V(Unit{50}, Unit{1}, Unit{50})));
}

inline ShapeDef Ball() {
    return ShapeDef::Sphere(HALF);
}

inline ShapeDef Cube() {
    return ShapeDef::Box(V(HALF, HALF, HALF));
}

inline void Run(World& world, int ticks) {
    for (int i = 0; i < ticks; i++) {
        world.Step();
    }
}

struct RestingCrate {
    World world = MakeWorld();
    ShapeGroupId floor_group = INVALID_ID;
    BodyId crate = INVALID_ID;
    ShapeGroupId crate_group = INVALID_ID;

    RestingCrate() {
        floor_group = FirstGroup(world, AddFloor(world));
        crate = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        crate_group = FirstGroup(world, crate);
        Run(world, 120);
    }

    void SetMask(ShapeGroupId id, uint32_t mask) {
        const ShapeGroup& group = world.GetShapeGroup(id);
        world.SetGroupFilter(id, group.layer, mask, group.is_trigger);
    }
};

inline std::vector<ShapeId> ShapesOf(const World& world, BodyId body) {
    ShapeList shapes = world.BodyShapes(body);
    return std::vector<ShapeId>(shapes.begin(), shapes.end());
}

inline uint64_t Key(ShapeId a, ShapeId b) {
    return (uint64_t(uint32_t(a)) << 32) | uint32_t(b);
}

inline bool InRange(const Vec3& v, int64_t limit) {
    Unit high{limit};
    Unit low{-limit};
    return v.x >= low && v.x <= high && v.y >= low && v.y <= high && v.z >= low && v.z <= high;
}

inline bool SameEvents(std::span<const ContactEvent> a, std::span<const ContactEvent> b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (uint32_t i = 0; i < a.size(); i++) {
        if (std::memcmp(&a[i], &b[i], sizeof(ContactEvent)) != 0) {
            return false;
        }
    }
    return true;
}

inline bool SameContacts(std::span<const Contact> a, std::span<const Contact> b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (uint32_t i = 0; i < a.size(); i++) {
        if (std::memcmp(&a[i], &b[i], sizeof(Contact)) != 0) {
            return false;
        }
    }
    return true;
}

inline void CheckResting(World& world, BodyId body, Unit rest_height) {
    const Body& state = world.GetBody(body);
    CHECK(state.position.y <= rest_height);
    CHECK(state.position.y >= rest_height - SLOP * 2);
    CHECK(abs(state.velocity.y) < Fraction(1, 2));
    CHECK(abs(state.position.x) < Fraction(1, 100));
    CHECK(abs(state.position.z) < Fraction(1, 100));
    for (const Contact& contact : world.GetContacts()) {
        if (contact.body_a == body || contact.body_b == body) {
            CHECK(contact.depth <= SLOP * 2);
        }
    }
}

inline void DropAndCheck(WorldType type, const ShapeDef& shape, Unit rest_height) {
    World world = MakeWorld(type);
    AddFloor(world);
    BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, rest_height + Unit{3}), shape);
    Run(world, 300);
    CheckResting(world, body, rest_height);
    CHECK(world.GetContacts().size() == 1);
}
} // namespace
