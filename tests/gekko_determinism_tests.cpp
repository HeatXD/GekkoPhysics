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
    {SceneKind::Spheres2D, 0x9d74d4a1bdb88e01ull, 0x9be225a583633db7ull},
    {SceneKind::Boxes2D, 0x432901ecf229ae0bull, 0xd965499cfdfc4a27ull},
    {SceneKind::Mixed3D, 0xfae3ef60db6e79b8ull, 0x054df2d61ac5d894ull},
};

} // namespace

TEST_CASE("simulation gives the same result on every platform") {
    for (const Expected& expected : EXPECTED) {
        Scene scene;
        Build(scene, expected.kind, 100);
        for (int tick = 0; tick < TICKS; tick++) {
            scene.world.Update();
        }
        CHECK(HashBodies(scene) == expected.bodies);
        CHECK(HashState(scene.world) == expected.state);
    }
}

TEST_CASE("identical worlds save identical bytes") {
    for (const Expected& expected : EXPECTED) {
        Scene first;
        Build(first, expected.kind, 100);
        first.world.Update();

        DirtyHeap();
        Scene second;
        Build(second, expected.kind, 100);
        second.world.Update();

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
            scene.world.Update();
            if (tick < rollback) {
                continue;
            }
            Load(scene.world, history[tick - rollback + 1]);
            for (int replay = tick - rollback + 1; replay <= tick; replay++) {
                history[replay] = Save(scene.world);
                scene.world.Update();
            }
        }
        CHECK(HashBodies(scene) == expected.bodies);
        CHECK(HashState(scene.world) == expected.state);
    }
}
