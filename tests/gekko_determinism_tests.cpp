#include "doctest/doctest.h"
#include "test_scenes.h"

#include <iterator>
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
    {SceneKind::Spheres2D, 0x9d31edeed3dc04adull, 0xdc8ceba91ff418ffull},
    {SceneKind::Boxes2D, 0xa506cf574d4bc4d9ull, 0x506774b0aff79408ull},
    {SceneKind::Mixed3D, 0x6df0792c081daf1aull, 0xbaeb76758341a3e6ull},
    {SceneKind::Compound3D, 0xebe9397b00be3efbull, 0x90511ffd55f5d6feull},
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

TEST_CASE("every thread count steps to the same bytes") {
    const uint8_t thread_counts[] = {2, 3, 8};
    for (const Expected& expected : EXPECTED) {
        Scene single;
        Build(single, expected.kind, 1200);
        std::vector<Scene> threaded(std::size(thread_counts));
        for (size_t i = 0; i < threaded.size(); i++) {
            Build(threaded[i], expected.kind, 1200, thread_counts[i]);
        }
        for (int tick = 0; tick < 90; tick++) {
            single.world.Step();
            const std::vector<uint8_t> bytes = Save(single.world);
            for (Scene& scene : threaded) {
                scene.world.Step();
                REQUIRE(Save(scene.world) == bytes);
            }
        }
    }
}
