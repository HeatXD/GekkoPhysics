#pragma once

#include "gekkophysics.h"

#include <cstdlib>
#include <cstring>
#include <vector>

namespace TestScenes {
using namespace GekkoPhysics;

enum class SceneKind { Spheres2D, Boxes2D, Mixed3D, Compound3D };

struct Rng {
    uint32_t state;

    uint32_t Next() {
        state = state * 1664525u + 1013904223u;
        return state >> 8;
    }

    int Range(int low, int high) {
        return low + int(Next() % uint32_t(high - low + 1));
    }
};

inline Unit Fraction(int numerator, int denominator) {
    return Unit{numerator} / Unit{denominator};
}

struct Scene {
    World world;
    std::vector<BodyId> bodies;
};

inline void AddWall(Scene& scene, Vec3 center, Vec3 half_extents) {
    BodyDef def;
    def.type = BodyType::Static;
    def.position = center;
    scene.world.AddShape(scene.world.CreateBody(def), ShapeDef::Box(half_extents));
}

inline int CeilRoot(int count, int power) {
    int root = 1;
    while ((power == 2 ? root * root : root * root * root) < count) {
        root++;
    }
    return root;
}

inline void AddCompoundShapes(World& world, BodyId body, Rng& rng, bool split) {
    const Unit reach = Fraction(4, 5);
    const Unit zero{0};
    const Vec3 offsets[] = {Vec3(reach, zero, zero),
                            Vec3(zero - reach, zero, zero),
                            Vec3(zero, reach, zero),
                            Vec3(zero, zero, reach),
                            Vec3(zero, zero, zero - reach)};
    world.AddShape(body, ShapeDef::Box(Vec3(Fraction(1, 2), Fraction(1, 2), Fraction(1, 2))));
    ShapeGroupId extras = split ? world.AddShapeGroup(body) : *world.BodyGroups(body).begin();
    int extra_count = rng.Range(2, 5);
    for (int i = 0; i < extra_count; i++) {
        ShapeDef shape =
            i % 2 == 0
                ? ShapeDef::Sphere(Fraction(7, 20), offsets[i])
                : ShapeDef::Capsule(Fraction(1, 4), Fraction(6, 5), offsets[i], Mat3::RotateZ(90));
        world.AddGroupShape(extras, shape);
    }
}

inline void Build(Scene& scene, SceneKind kind, int count, uint8_t thread_count = 1) {
    bool flat = kind == SceneKind::Spheres2D || kind == SceneKind::Boxes2D;
    WorldDef world_def;
    world_def.type = flat ? WorldType::World2D : WorldType::World3D;
    world_def.thread_count = thread_count;
    scene.world = World(world_def);
    int per_row = CeilRoot(count, flat ? 2 : 3);
    int spacing = kind == SceneKind::Compound3D ? 3 : 2;
    Unit half_width{per_row * spacing / 2 + 4};
    Unit half_depth = flat ? Unit{1} : half_width;
    Unit height{per_row * spacing + 8};
    Unit thick{1};
    Unit half_height = height / Unit{2};

    AddWall(scene,
            Vec3(Unit{0}, Unit{0} - thick, Unit{0}),
            Vec3(half_width + thick, thick, half_depth + thick));
    AddWall(scene,
            Vec3(Unit{0} - half_width - thick, half_height, Unit{0}),
            Vec3(thick, height, half_depth + thick));
    AddWall(scene,
            Vec3(half_width + thick, half_height, Unit{0}),
            Vec3(thick, height, half_depth + thick));
    if (!flat) {
        AddWall(scene,
                Vec3(Unit{0}, half_height, Unit{0} - half_depth - thick),
                Vec3(half_width + thick, height, thick));
        AddWall(scene,
                Vec3(Unit{0}, half_height, half_depth + thick),
                Vec3(half_width + thick, height, thick));
    }

    Rng rng{12345u + uint32_t(kind) * 77u + uint32_t(count)};
    Unit start = Unit{0} - Unit{per_row * spacing / 2} + Unit{1};
    Unit half = Fraction(1, 2);
    for (int i = 0; i < count; i++) {
        int x = i % per_row;
        int y = flat ? i / per_row : (i / per_row) % per_row;
        int z = flat ? 0 : i / (per_row * per_row);

        BodyDef body;
        body.position = Vec3(start + Unit{x * spacing},
                             Unit{2 + y * spacing},
                             flat ? Unit{0} : start + Unit{z * spacing});
        Unit velocity_x = Fraction(rng.Range(-50, 50), 10);
        Unit velocity_y = Fraction(rng.Range(-50, 50), 10);
        Unit velocity_z = flat ? Unit{0} : Fraction(rng.Range(-50, 50), 10);
        body.velocity = Vec3(velocity_x, velocity_y, velocity_z);
        BodyId body_id = scene.world.CreateBody(body);

        if (kind == SceneKind::Compound3D) {
            AddCompoundShapes(scene.world, body_id, rng, i % 4 == 0);
        } else if (kind == SceneKind::Spheres2D || (kind == SceneKind::Mixed3D && i % 3 == 0)) {
            scene.world.AddShape(body_id, ShapeDef::Sphere(half));
        } else if (kind == SceneKind::Boxes2D) {
            scene.world.AddShape(body_id, ShapeDef::Box(Vec3(half, half, half)));
        } else if (i % 3 == 1) {
            scene.world.AddShape(
                body_id,
                ShapeDef::Box(Vec3(half, half, half), Vec3(), Mat3::RotateY(rng.Range(0, 89))));
        } else {
            scene.world.AddShape(body_id, ShapeDef::Capsule(Fraction(2, 5), Fraction(9, 5)));
        }
        scene.bodies.push_back(body_id);
    }
}

inline std::vector<uint8_t> Save(const World& world) {
    std::span<const uint8_t> bytes = world.Save();
    return std::vector<uint8_t>(bytes.begin(), bytes.end());
}

inline void Load(World& world, const std::vector<uint8_t>& bytes) {
    world.Load(bytes);
}

inline void HashBytes(uint64_t& hash, const void* data, size_t size) {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < size; i++) {
        hash ^= bytes[i];
        hash *= 1099511628211ull;
    }
}

inline uint64_t HashState(World& world) {
    std::span<const uint8_t> bytes = world.Save();
    const uint32_t size = uint32_t(bytes.size());
    uint64_t hash = 1469598103934665603ull;
    HashBytes(hash, &size, sizeof(size));
    HashBytes(hash, bytes.data(), bytes.size());
    return hash;
}

inline uint64_t HashBodies(Scene& scene) {
    uint64_t hash = 1469598103934665603ull;
    for (BodyId id : scene.bodies) {
        const Body& body = scene.world.GetBody(id);
        int64_t values[6] = {body.position.x.raw_value(),
                             body.position.y.raw_value(),
                             body.position.z.raw_value(),
                             body.velocity.x.raw_value(),
                             body.velocity.y.raw_value(),
                             body.velocity.z.raw_value()};
        HashBytes(hash, values, sizeof(values));
    }
    return hash;
}

inline void DirtyHeap() {
    std::vector<void*> blocks;
    for (int i = 0; i < 4000; i++) {
        size_t size = 16 + (i % 64) * 64;
        void* block = std::malloc(size);
        std::memset(block, 0xCD, size);
        blocks.push_back(block);
    }
    for (void* block : blocks) {
        std::free(block);
    }
}

} // namespace TestScenes
