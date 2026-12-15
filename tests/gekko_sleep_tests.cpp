#include "doctest/doctest.h"
#include "world_helpers.h"

#include <vector>

TEST_SUITE("World sleeping") {
    TEST_CASE("a resting stack falls asleep as one island") {
        World world = MakeWorld();
        AddFloor(world);
        std::vector<BodyId> stack;
        for (int i = 0; i < 5; i++) {
            stack.push_back(AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF + Unit{i}), Cube()));
        }
        Run(world, 300);
        for (BodyId id : stack) {
            CHECK(world.GetBody(id).IsSleeping());
            CHECK(world.GetBody(id).velocity == Vec3());
        }
    }

    TEST_CASE("sleeping bodies keep their contacts and report no events") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        Run(world, 300);
        REQUIRE(world.GetBody(body).IsSleeping());
        uint32_t contacts = world.GetContacts().size();
        CHECK(contacts > 0);
        world.Step();
        CHECK(world.GetContacts().size() == contacts);
        CHECK(world.GetContactBegins().size() == 0);
        CHECK(world.GetContactEnds().size() == 0);
    }

    TEST_CASE("a falling body wakes the island it lands on") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId bottom = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        BodyId top = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF + Unit{1}), Cube());
        Run(world, 300);
        REQUIRE(world.GetBody(bottom).IsSleeping());

        AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{8}), Cube(), V(Unit{0}, Unit{-20}));
        bool woke = false;
        for (int tick = 0; tick < 60 && !woke; tick++) {
            world.Step();
            woke = !world.GetBody(top).IsSleeping() && !world.GetBody(bottom).IsSleeping();
        }
        CHECK(woke);
    }

    TEST_CASE("giving a sleeping body a velocity wakes it") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        Run(world, 300);
        REQUIRE(world.GetBody(body).IsSleeping());
        world.GetBody(body).velocity = V(Unit{0}, Unit{5});
        world.Step();
        CHECK_FALSE(world.GetBody(body).IsSleeping());
        CHECK(world.GetBody(body).position.y > HALF);
    }

    TEST_CASE("waking by hand moves a teleported body") {
        World world = MakeWeightlessWorld(WorldType::World3D);
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{0}), Ball());
        Run(world, 60);
        REQUIRE(world.GetBody(body).IsSleeping());
        world.GetBody(body).position = V(Unit{3}, Unit{0});
        world.WakeBody(body);
        CHECK_FALSE(world.GetBody(body).IsSleeping());
    }

    TEST_CASE("bodies that cannot sleep stay awake") {
        World world = MakeWorld();
        AddFloor(world);
        BodyDef def;
        def.position = V(Unit{0}, HALF);
        def.can_sleep = false;
        BodyId body = world.CreateBody(def);
        world.AddShape(body, Cube());
        Run(world, 300);
        CHECK_FALSE(world.GetBody(body).IsSleeping());
    }

    TEST_CASE("destroying a support wakes what rests on it") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId bottom = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        BodyId top = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF + Unit{1}), Cube());
        Run(world, 300);
        REQUIRE(world.GetBody(top).IsSleeping());
        world.DestroyBody(bottom);
        Run(world, 30);
        CHECK(world.GetBody(top).position.y < HALF + Unit{1} - Fraction(1, 4));
    }

    TEST_CASE("sleep state survives save and load") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        Run(world, 300);
        REQUIRE(world.GetBody(body).IsSleeping());
        std::vector<uint8_t> bytes = TestScenes::Save(world);
        World copy;
        TestScenes::Load(copy, bytes);
        CHECK(copy.GetBody(body).IsSleeping());
    }
}
