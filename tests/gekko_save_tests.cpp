#include "doctest/doctest.h"
#include "test_scenes.h"

using namespace TestScenes;

namespace {
std::vector<uint8_t> SaveBytes(const World& world) {
    Vec<uint8_t> bytes;
    world.Save(bytes);
    return std::vector<uint8_t>(bytes.begin(), bytes.end());
}

Scene SettledScene() {
    Scene scene;
    Build(scene, SceneKind::Mixed3D, 50);
    for (int tick = 0; tick < 30; tick++) {
        scene.world.Step();
    }
    return scene;
}
} // namespace

TEST_CASE("a save loads into a fresh world and continues identically") {
    Scene scene = SettledScene();
    std::vector<uint8_t> bytes = SaveBytes(scene.world);

    World copy;
    REQUIRE(copy.Load(bytes.data(), bytes.size()));
    CHECK(SaveBytes(copy) == bytes);
    CHECK(copy.Checksum() == scene.world.Checksum());

    for (int tick = 0; tick < 30; tick++) {
        scene.world.Step();
        copy.Step();
    }
    CHECK(copy.Checksum() == scene.world.Checksum());
}

TEST_CASE("every truncated save is refused and leaves the world unchanged") {
    Scene scene = SettledScene();
    std::vector<uint8_t> bytes = SaveBytes(scene.world);
    const uint64_t before = scene.world.Checksum();

    for (size_t size = 0; size < bytes.size(); size += 7) {
        CHECK_FALSE(scene.world.Load(bytes.data(), size));
    }
    CHECK(scene.world.Checksum() == before);
}

TEST_CASE("corrupted saves never crash and are refused or load a valid world") {
    Scene scene = SettledScene();
    std::vector<uint8_t> bytes = SaveBytes(scene.world);
    Rng rng{99};
    for (int attempt = 0; attempt < 2000; attempt++) {
        std::vector<uint8_t> corrupt = bytes;
        int flips = rng.Range(1, 8);
        for (int i = 0; i < flips; i++) {
            corrupt[rng.Next() % corrupt.size()] ^= uint8_t(1 + rng.Next() % 255);
        }
        World world;
        if (world.Load(corrupt.data(), corrupt.size())) {
            for (int tick = 0; tick < 3; tick++) {
                world.Step();
            }
        }
    }
}

TEST_CASE("a save from another version is refused") {
    Scene scene = SettledScene();
    std::vector<uint8_t> bytes = SaveBytes(scene.world);
    bytes[0] ^= 0x7f;
    World world;
    CHECK_FALSE(world.Load(bytes.data(), bytes.size()));
}

TEST_CASE("trailing bytes after a save are refused") {
    Scene scene = SettledScene();
    std::vector<uint8_t> bytes = SaveBytes(scene.world);
    bytes.push_back(0);
    World world;
    CHECK_FALSE(world.Load(bytes.data(), bytes.size()));
}
