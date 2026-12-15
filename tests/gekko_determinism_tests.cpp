#include "doctest/doctest.h"
#include "test_scenes.h"

#include <vector>

using namespace GekkoPhysics;

namespace {
using namespace TestScenes;

const int TICKS = 600;

struct Expected {
    SceneKind kind;
    uint64_t bodies;
    uint64_t state;
};

const Expected EXPECTED[] = {
    {SceneKind::Spheres2D, 0x9d31edeed3dc04adull, 0x579a5af2a6a0e668ull},
    {SceneKind::Boxes2D, 0xa506cf574d4bc4d9ull, 0x36f56d087741fb67ull},
    {SceneKind::Mixed3D, 0x2cb855c05bc47896ull, 0xd25d7c3f1152ff33ull},
    {SceneKind::Compound3D, 0xb7e1c7e25dcf28c2ull, 0xa19fcf760655b35aull},
};

} // namespace

TEST_CASE("simulation gives the same result on every platform") {
    for (const Expected& expected : EXPECTED) {
        Scene scene;
        Build(scene, expected.kind, 100);
        for (int tick = 0; tick < TICKS; tick++) {
            scene.world.Step();
        }
        CHECK(HashBodies(scene) == expected.bodies);
        CHECK(HashState(scene.world) == expected.state);
    }
}

TEST_CASE("identical worlds save identical bytes") {
    for (const Expected& expected : EXPECTED) {
        Scene first;
        Build(first, expected.kind, 100);
        first.world.Step();

        DirtyHeap();
        Scene second;
        Build(second, expected.kind, 100);
        second.world.Step();

        CHECK(Save(first.world) == Save(second.world));
    }
}

TEST_CASE("rolling back and resimulating matches the straight run") {
    const int rollback = 7;
    for (const Expected& expected : EXPECTED) {
        Scene scene;
        Build(scene, expected.kind, 100);
        std::vector<std::vector<uint8_t>> history;
        for (int tick = 0; tick < TICKS; tick++) {
            history.push_back(Save(scene.world));
            scene.world.Step();
            if (tick < rollback) {
                continue;
            }
            Load(scene.world, history[tick - rollback + 1]);
            for (int replay = tick - rollback + 1; replay <= tick; replay++) {
                history[replay] = Save(scene.world);
                scene.world.Step();
            }
        }
        CHECK(HashBodies(scene) == expected.bodies);
        CHECK(HashState(scene.world) == expected.state);
    }
}
