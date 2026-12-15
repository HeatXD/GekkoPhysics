#include "doctest/doctest.h"
#include "world_helpers.h"

#include <vector>

TEST_SUITE("World save and load") {
    TEST_CASE("a saved world loads into identical bytes") {
        TestScenes::Scene scene;
        TestScenes::Build(scene, TestScenes::SceneKind::Mixed3D, 40);
        Run(scene.world, 50);
        std::vector<uint8_t> bytes = TestScenes::Save(scene.world);

        World copy;
        TestScenes::Load(copy, bytes);
        CHECK(TestScenes::Save(copy) == bytes);
        CHECK(copy.BodyCount() == scene.world.BodyCount());
        CHECK(SameContacts(copy.GetContacts(), scene.world.GetContacts()));
    }

    TEST_CASE("a crate crushed between kinematic bodies resimulates the same after loading") {
        World world = MakeWeightlessWorld();
        BodyId crate = AddBody(world, BodyType::Dynamic, Vec3(), Cube());
        for (int side : {-1, 1}) {
            BodyDef def;
            def.type = BodyType::Kinematic;
            def.manual = true;
            def.position = V(Fraction(side * 9, 10), Unit{0});
            def.velocity = V(Unit{side < 0 ? 240 : 0}, Unit{0});
            world.AddShape(world.CreateBody(def), Cube());
        }
        Run(world, 60);
        REQUIRE(world.GetContacts().size() == 2);

        std::vector<uint8_t> saved = TestScenes::Save(world);
        World copy = MakeWeightlessWorld();
        TestScenes::Load(copy, saved);
        CHECK(TestScenes::Save(copy) == saved);
        for (const Contact& contact : world.GetContacts()) {
            CHECK(abs(contact.normal_impulse) <= Unit{MAX_SPEED});
            CHECK(abs(contact.tangent_impulses[0]) <= Unit{MAX_SPEED});
        }

        world.Step();
        copy.Step();
        CHECK(TestScenes::Save(copy) == TestScenes::Save(world));
        CHECK(copy.GetBody(crate).position == world.GetBody(crate).position);
    }

    TEST_CASE("the gravity is saved") {
        World world = MakeWorld();
        world.SetGravity(V(Unit{3}, Unit{4}, Unit{5}));
        std::vector<uint8_t> bytes = TestScenes::Save(world);
        World copy = MakeWorld();
        TestScenes::Load(copy, bytes);
        CHECK(copy.GetDef().gravity == V(Unit{3}, Unit{4}, Unit{5}));
    }

    TEST_CASE("loading an older save and resimulating reproduces the same states") {
        for (TestScenes::SceneKind kind : {TestScenes::SceneKind::Spheres2D,
                                           TestScenes::SceneKind::Boxes2D,
                                           TestScenes::SceneKind::Mixed3D}) {
            TestScenes::Scene scene;
            TestScenes::Build(scene, kind, 40);
            Run(scene.world, 20);
            std::vector<uint8_t> saved = TestScenes::Save(scene.world);
            std::vector<std::vector<uint8_t>> states;
            std::vector<uint64_t> bodies;
            for (int tick = 0; tick < 60; tick++) {
                scene.world.Step();
                states.push_back(TestScenes::Save(scene.world));
                bodies.push_back(TestScenes::HashBodies(scene));
            }
            int destroyed = 0;
            for (BodyId id : scene.bodies) {
                if (id % 3 == 0) {
                    scene.world.DestroyBody(id);
                    destroyed++;
                }
            }
            REQUIRE(destroyed > 0);

            TestScenes::Load(scene.world, saved);
            for (int tick = 0; tick < 60; tick++) {
                scene.world.Step();
                CHECK(TestScenes::Save(scene.world) == states[tick]);
                CHECK(TestScenes::HashBodies(scene) == bodies[tick]);
            }
        }
    }

    TEST_CASE("events after loading follow the loaded contacts") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{2}), Ball());
        std::vector<uint8_t> falling = TestScenes::Save(world);

        int land_tick = -1;
        for (int tick = 0; tick < 60 && land_tick < 0; tick++) {
            world.Step();
            if (world.GetContactBegins().size() == 1) {
                land_tick = tick;
            }
        }
        REQUIRE(land_tick > 0);
        Run(world, 30);
        std::vector<uint8_t> resting = TestScenes::Save(world);

        SUBCASE("loading clears the events") {
            world.GetBody(body).velocity = V(Unit{0}, Unit{20});
            Run(world, 2);
            REQUIRE(world.GetContactEnds().size() == 1);
            TestScenes::Load(world, resting);
            CHECK(world.GetContactBegins().size() == 0);
            CHECK(world.GetContactEnds().size() == 0);
        }

        SUBCASE("a resting save does not begin again") {
            World fresh = MakeWorld();
            TestScenes::Load(fresh, resting);
            REQUIRE(fresh.GetContacts().size() == 1);
            for (int tick = 0; tick < 30; tick++) {
                fresh.Step();
                CHECK(fresh.GetContactBegins().size() == 0);
                CHECK(fresh.GetContactEnds().size() == 0);
            }
        }

        SUBCASE("a falling save begins again on the same tick") {
            TestScenes::Load(world, falling);
            CHECK(world.GetContacts().size() == 0);
            for (int tick = 0; tick <= land_tick; tick++) {
                world.Step();
                CHECK(world.GetContactEnds().size() == 0);
                CHECK(world.GetContactBegins().size() == (tick == land_tick ? 1u : 0u));
            }
        }

        SUBCASE("a resting save loaded mid flight ends when stepped apart") {
            World other = MakeWorld();
            TestScenes::Load(other, resting);
            other.GetBody(body).velocity = V(Unit{0}, Unit{20});
            other.Step();
            CHECK(other.GetContactBegins().size() == 0);
            CHECK(other.GetContactEnds().size() == 0);
            other.Step();
            CHECK(other.GetContactBegins().size() == 0);
            CHECK(other.GetContactEnds().size() == 1);
        }
    }
}
