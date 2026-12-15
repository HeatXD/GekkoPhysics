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
    {SceneKind::Spheres2D, 0xdf5c12a6390e4227ull, 0x5684492d06e4c5f7ull},
    {SceneKind::Boxes2D, 0xedac32883ed400e3ull, 0xfac4248affb51b27ull},
    {SceneKind::Mixed3D, 0xba4040ac7993613eull, 0x4dbca2c5472c2153ull},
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
