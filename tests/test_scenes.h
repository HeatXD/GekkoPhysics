#pragma once

#include "gekko_physics.h"

#include <cstdlib>
#include <cstring>
#include <vector>

namespace TestScenes {
using namespace GekkoPhysics;

enum class SceneKind { Spheres2D, Boxes2D, Mixed3D };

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
    std::vector<Identifier> bodies;
};

inline void AddWall(Scene& scene, Vec3 center, Vec3 half_extents) {
    Identifier body = scene.world.CreateBody();
    scene.world.GetBody(body).is_static = true;
    scene.world.GetBody(body).position = center;
    Identifier group = scene.world.AddShapeGroup(body);
    scene.world.GetShapeGroup(group).layer = 1;
    scene.world.GetShapeGroup(group).mask = 1;
    scene.world.AddOBB(group, Vec3(), half_extents);
}

inline int CeilRoot(int count, int power) {
    int root = 1;
    while ((power == 2 ? root * root : root * root * root) < count) {
        root++;
    }
    return root;
}

inline void Build(Scene& scene, SceneKind kind, int count) {
    bool flat = kind != SceneKind::Mixed3D;
    scene.world.SetDimensions(flat ? Dimensions::Two : Dimensions::Three);
    int per_row = CeilRoot(count, flat ? 2 : 3);
    int spacing = 2;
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

        Identifier body_id = scene.world.CreateBody();
        Body& body = scene.world.GetBody(body_id);
        body.position = Vec3(start + Unit{x * spacing},
                             Unit{2 + y * spacing},
                             flat ? Unit{0} : start + Unit{z * spacing});
        Unit velocity_x = Fraction(rng.Range(-50, 50), 10);
        Unit velocity_y = Fraction(rng.Range(-50, 50), 10);
        Unit velocity_z = flat ? Unit{0} : Fraction(rng.Range(-50, 50), 10);
        body.velocity = Vec3(velocity_x, velocity_y, velocity_z);
        body.acceleration = Vec3(Unit{0}, Unit{-10}, Unit{0});

        Identifier group = scene.world.AddShapeGroup(body_id);
        scene.world.GetShapeGroup(group).layer = 1;
        scene.world.GetShapeGroup(group).mask = 1;
        if (kind == SceneKind::Spheres2D || (kind == SceneKind::Mixed3D && i % 3 == 0)) {
            scene.world.AddSphere(group, Vec3(), half);
        } else if (kind == SceneKind::Boxes2D) {
            scene.world.AddOBB(group, Vec3(), Vec3(half, half, half));
        } else if (i % 3 == 1) {
            scene.world.AddOBB(
                group, Vec3(), Vec3(half, half, half), Mat3::RotateY(rng.Range(0, 89)));
        } else {
            scene.world.AddCapsule(group,
                                   Vec3(Unit{0}, Fraction(-1, 2), Unit{0}),
                                   Vec3(Unit{0}, half, Unit{0}),
                                   Fraction(2, 5));
        }
        scene.bodies.push_back(body_id);
    }
}

inline std::vector<uint8_t> Save(World& world) {
    Vec<uint8_t> buffer;
    MemStream stream(&buffer);
    world.Save(stream);
    return std::vector<uint8_t>(buffer.begin(), buffer.end());
}

inline void Load(World& world, const std::vector<uint8_t>& bytes) {
    Vec<uint8_t> buffer;
    buffer.push_back_range(bytes.data(), uint32_t(bytes.size()));
    MemStream stream(&buffer);
    world.Load(stream);
}

inline void HashBytes(uint64_t& hash, const void* data, size_t size) {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < size; i++) {
        hash ^= bytes[i];
        hash *= 1099511628211ull;
    }
}

inline uint64_t HashState(World& world) {
    std::vector<uint8_t> bytes = Save(world);
    uint64_t hash = 1469598103934665603ull;
    HashBytes(hash, bytes.data(), bytes.size());
    return hash;
}

inline uint64_t HashBodies(Scene& scene) {
    uint64_t hash = 1469598103934665603ull;
    for (Identifier id : scene.bodies) {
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
