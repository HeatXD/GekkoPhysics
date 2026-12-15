#include "doctest/doctest.h"
#include "world_helpers.h"

#include <algorithm>
#include <span>
#include <vector>

TEST_SUITE("World triggers and events") {
    TEST_CASE("a trigger reports contacts and events but does not push") {
        World world = MakeWorld();
        BodyId trigger = AddFilteredBody(world,
                                         BodyType::Static,
                                         V(Unit{0}, Unit{0}),
                                         ShapeDef::Box(V(Unit{2}, Unit{2}, Unit{2})),
                                         {.is_trigger = true});
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{5}), Ball());

        Vec3 velocity;
        Vec3 position = V(Unit{0}, Unit{5});
        int begins = 0;
        int ends = 0;
        int touching = 0;
        for (int tick = 0; tick < 120; tick++) {
            world.Step();
            velocity += V(Unit{0}, Unit{-10}) * DT;
            position += velocity * DT;
            CHECK(world.GetBody(body).position == position);
            for (const Contact& contact : world.GetContacts()) {
                CHECK(contact.is_trigger);
                CHECK(contact.normal_impulse == Unit{0});
                touching++;
            }
            for (const ContactEvent& event : world.GetContactBegins()) {
                CHECK(event.is_trigger);
                CHECK((event.body_a == trigger || event.body_b == trigger));
                CHECK((event.body_a == body || event.body_b == body));
                begins++;
            }
            for (const ContactEvent& event : world.GetContactEnds()) {
                CHECK(event.is_trigger);
                ends++;
            }
        }
        CHECK(world.GetBody(body).position.y < Unit{-3});
        CHECK(touching > 0);
        CHECK(begins == 1);
        CHECK(ends == 1);
    }

    TEST_CASE("a trigger on a dynamic body passes through the floor") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = AddFilteredBody(
            world, BodyType::Dynamic, V(Unit{0}, HALF), Ball(), {.is_trigger = true});
        world.Step();
        REQUIRE(world.GetContacts().size() == 1);
        CHECK(world.GetContacts()[0].is_trigger);
        Run(world, 60);
        CHECK(world.GetBody(body).position.y < Unit{-1});
    }

    TEST_CASE("contact events begin once, stay quiet while touching and end once") {
        World world = MakeWorld();
        BodyId floor = AddFloor(world);
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{2}), Ball());

        int begin_tick = -1;
        int begins = 0;
        for (int tick = 0; tick < 120; tick++) {
            world.Step();
            CHECK(world.GetContactEnds().size() == 0);
            if (world.GetContactBegins().size() > 0) {
                begin_tick = tick;
                begins += int(world.GetContactBegins().size());
                const ContactEvent& event = world.GetContactBegins()[0];
                CHECK_FALSE(event.is_trigger);
                CHECK(event.body_a == floor);
                CHECK(event.body_b == body);
            }
        }
        CHECK(begins == 1);
        CHECK(begin_tick > 0);
        CHECK(begin_tick < 60);
        CHECK(world.GetContacts().size() == 1);

        world.GetBody(body).velocity = V(Unit{0}, Unit{8});
        int ends = 0;
        int end_tick = -1;
        int land_tick = -1;
        for (int tick = 0; tick < 240; tick++) {
            world.Step();
            if (world.GetContactEnds().size() > 0) {
                ends += int(world.GetContactEnds().size());
                end_tick = tick;
                CHECK(world.GetContactEnds()[0].body_b == body);
            }
            if (world.GetContactBegins().size() > 0 && land_tick < 0) {
                land_tick = tick;
            }
        }
        CHECK(ends == 1);
        CHECK(end_tick == 1);
        CHECK(land_tick > 0);
    }

    TEST_CASE("events and contacts are sorted by shape") {
        World world = MakeWorld(WorldType::World2D);
        AddFloor(world);
        std::vector<BodyId> bodies;
        for (int i = 4; i >= 0; i--) {
            bodies.push_back(
                AddBody(world, BodyType::Dynamic, V(Unit{i * 2}, Fraction(2, 5)), Ball()));
        }
        world.Step();
        REQUIRE(world.GetContacts().size() == 5);
        REQUIRE(world.GetContactBegins().size() == 5);
        std::span<const Contact> contacts = world.GetContacts();
        std::span<const ContactEvent> begins = world.GetContactBegins();
        for (size_t i = 0; i < contacts.size(); i++) {
            CHECK(contacts[i].shape_a < contacts[i].shape_b);
            CHECK(contacts[i].shape_a == begins[i].shape_a);
            CHECK(contacts[i].shape_b == begins[i].shape_b);
            CHECK(world.GetShape(contacts[i].shape_a).body == contacts[i].body_a);
            CHECK(world.GetShape(contacts[i].shape_b).body == contacts[i].body_b);
            if (i > 0) {
                CHECK(Key(contacts[i - 1].shape_a, contacts[i - 1].shape_b) <
                      Key(contacts[i].shape_a, contacts[i].shape_b));
            }
        }
    }

    TEST_CASE("every touching pair is found whatever the shape sizes") {
        const Unit radii[] = {Fraction(1, 20), Fraction(1, 4), Unit{1}, Unit{3}, Unit{40}};
        for (WorldType type : {WorldType::World3D, WorldType::World2D}) {
            World world = MakeWeightlessWorld(type);
            TestScenes::Rng rng{7};
            std::vector<Sphere> spheres;
            std::vector<ShapeId> shapes;
            std::vector<bool> dynamic;
            for (int i = 0; i < 400; i++) {
                const Unit radius = radii[rng.Range(0, 4) == 4 ? 4 : rng.Range(0, 3)];
                const Unit z = type == WorldType::World2D ? Unit{0} : Unit{rng.Range(-30, 30)};
                const Vec3 center = V(Unit{rng.Range(-30, 30)}, Unit{rng.Range(-30, 30)}, z) +
                                    Fraction(rng.Range(0, 99), 100);
                const Vec3 position = type == WorldType::World2D ? V(center.x, center.y) : center;
                const BodyType body_type = i % 5 == 0 ? BodyType::Static : BodyType::Dynamic;
                const BodyId body = AddBody(world, body_type, position, ShapeDef::Sphere(radius));
                spheres.push_back(Sphere{position, radius});
                shapes.push_back(*world.BodyShapes(body).begin());
                dynamic.push_back(body_type == BodyType::Dynamic);
            }
            world.Step();

            std::vector<uint64_t> expected;
            for (size_t i = 0; i < spheres.size(); i++) {
                for (size_t j = i + 1; j < spheres.size(); j++) {
                    if ((dynamic[i] || dynamic[j]) &&
                        Algo::CollideSpheres(spheres[i], spheres[j]).hit) {
                        expected.push_back(Key(shapes[i], shapes[j]));
                    }
                }
            }
            std::vector<uint64_t> found;
            for (const Contact& contact : world.GetContacts()) {
                found.push_back(Key(contact.shape_a, contact.shape_b));
            }
            std::sort(expected.begin(), expected.end());
            CHECK(expected.size() > 100);
            CHECK(found == expected);
        }
    }

    TEST_CASE("contact normals point from a to b") {
        World world = MakeWeightlessWorld(WorldType::World3D);
        BodyId low = AddBody(world, BodyType::Dynamic, Vec3(), Ball());
        BodyId high = AddBody(world, BodyType::Dynamic, V(Unit{0}, Fraction(9, 10)), Cube());
        BodyId side = AddBody(world,
                              BodyType::Dynamic,
                              V(Fraction(-9, 10), Unit{0}),
                              ShapeDef::Capsule(HALF, Unit{2}));
        world.Step();
        REQUIRE(world.GetContacts().size() >= 2);
        for (const Contact& contact : world.GetContacts()) {
            Vec3 between =
                world.GetBody(contact.body_b).position - world.GetBody(contact.body_a).position;
            CHECK(between.Dot(contact.normal) > Unit{0});
        }
        CHECK(world.IsValid(low));
        CHECK(world.IsValid(high));
        CHECK(world.IsValid(side));
    }

    TEST_CASE("identical worlds report identical contacts and events") {
        TestScenes::Scene first;
        TestScenes::Scene second;
        TestScenes::Build(first, TestScenes::SceneKind::Mixed3D, 60);
        TestScenes::DirtyHeap();
        TestScenes::Build(second, TestScenes::SceneKind::Mixed3D, 60);
        int events = 0;
        for (int tick = 0; tick < 200; tick++) {
            first.world.Step();
            second.world.Step();
            CHECK(SameContacts(first.world.GetContacts(), second.world.GetContacts()));
            CHECK(SameEvents(first.world.GetContactBegins(), second.world.GetContactBegins()));
            CHECK(SameEvents(first.world.GetContactEnds(), second.world.GetContactEnds()));
            events +=
                int(first.world.GetContactBegins().size() + first.world.GetContactEnds().size());
        }
        CHECK(events > 0);
    }
}

TEST_SUITE("World layers") {
    bool Touches(uint32_t layer_a, uint32_t mask_a, uint32_t layer_b, uint32_t mask_b) {
        World world = MakeWeightlessWorld();
        BodyId first = AddFilteredBody(
            world, BodyType::Dynamic, Vec3(), Ball(), {.layer = layer_a, .mask = mask_a});
        BodyId second = AddFilteredBody(
            world, BodyType::Dynamic, V(HALF, Unit{0}), Ball(), {.layer = layer_b, .mask = mask_b});
        world.Step();
        bool moved = world.GetBody(first).position != Vec3() ||
                     world.GetBody(second).position != V(HALF, Unit{0});
        bool touching = world.GetContacts().size() == 1;
        CHECK(moved == touching);
        return touching;
    }

    TEST_CASE("groups touch when either mask matches the other's layer") {
        CHECK(Touches(1, ALL_LAYERS, 1, ALL_LAYERS));
        CHECK(Touches(1, 2, 2, 0));
        CHECK(Touches(1, 0, 2, 1));
        CHECK(Touches(1, 2, 2, 1));
        CHECK_FALSE(Touches(1, 4, 2, 8));
        CHECK_FALSE(Touches(1, 0, 2, 0));
        CHECK_FALSE(Touches(0, ALL_LAYERS, 0, ALL_LAYERS));
    }

    TEST_CASE("changing layers and masks ends contacts and wakes the bodies") {
        RestingCrate scene;
        REQUIRE(scene.world.GetBody(scene.crate).IsSleeping());

        scene.world.SetGroupFilter(scene.crate_group, 2, 2, false);
        scene.SetMask(scene.floor_group, 1);
        CHECK(scene.world.GetShapeGroup(scene.crate_group).layer == 2);
        CHECK(scene.world.GetShapeGroup(scene.crate_group).mask == 2);
        CHECK(scene.world.GetShapeGroup(scene.floor_group).mask == 1);
        CHECK_FALSE(scene.world.GetBody(scene.crate).IsSleeping());

        scene.world.Step();
        CHECK(scene.world.GetContactBegins().size() == 0);
        REQUIRE(scene.world.GetContactEnds().size() == 1);
        CHECK_FALSE(scene.world.GetContactEnds()[0].is_trigger);
        CHECK(scene.world.GetContacts().size() == 0);

        Unit before = scene.world.GetBody(scene.crate).position.y;
        for (int tick = 0; tick < 10; tick++) {
            scene.world.Step();
            CHECK(scene.world.GetContactBegins().size() == 0);
            CHECK(scene.world.GetContactEnds().size() == 0);
        }
        CHECK(scene.world.GetBody(scene.crate).position.y < before);
    }

    TEST_CASE("turning a group into a trigger restarts its contacts as triggers") {
        RestingCrate scene;
        REQUIRE(scene.world.GetBody(scene.crate).IsSleeping());

        scene.world.SetGroupFilter(scene.crate_group, 1, ALL_LAYERS, true);
        CHECK(scene.world.GetShapeGroup(scene.crate_group).is_trigger);
        CHECK_FALSE(scene.world.GetBody(scene.crate).IsSleeping());

        scene.world.Step();
        REQUIRE(scene.world.GetContactEnds().size() == 1);
        REQUIRE(scene.world.GetContactBegins().size() == 1);
        CHECK_FALSE(scene.world.GetContactEnds()[0].is_trigger);
        CHECK(scene.world.GetContactBegins()[0].is_trigger);

        Unit before = scene.world.GetBody(scene.crate).position.y;
        Run(scene.world, 10);
        CHECK(scene.world.GetBody(scene.crate).position.y < before);
    }

    TEST_CASE("widening a static mask wakes the body resting on it") {
        RestingCrate scene;
        scene.SetMask(scene.crate_group, 0);
        scene.SetMask(scene.floor_group, 0);
        Run(scene.world, 120);
        REQUIRE(scene.world.GetBody(scene.crate).position.y < Unit{-1});

        scene.world.GetBody(scene.crate).position = V(Unit{0}, Unit{-1});
        scene.world.GetBody(scene.crate).velocity = Vec3();
        scene.world.SetGravity(Vec3());
        Run(scene.world, 120);
        REQUIRE(scene.world.GetBody(scene.crate).IsSleeping());

        scene.SetMask(scene.floor_group, ALL_LAYERS);
        CHECK_FALSE(scene.world.GetBody(scene.crate).IsSleeping());
        scene.world.Step();
        REQUIRE(scene.world.GetContactBegins().size() == 1);
        CHECK_FALSE(scene.world.GetContactBegins()[0].is_trigger);
    }

    TEST_CASE("setting an unchanged filter keeps the body asleep") {
        RestingCrate scene;
        REQUIRE(scene.world.GetBody(scene.crate).IsSleeping());
        scene.SetMask(scene.crate_group, ALL_LAYERS);
        CHECK(scene.world.GetBody(scene.crate).IsSleeping());
        scene.world.SetGroupFilter(INVALID_ID, 2, 2, true);
    }
}
