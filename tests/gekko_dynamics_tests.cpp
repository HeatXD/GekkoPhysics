#include "doctest/doctest.h"
#include "world_helpers.h"

#include <vector>

TEST_SUITE("World resting") {
    TEST_CASE("shapes dropped on a floor come to rest above it in 3D") {
        DropAndCheck(WorldType::World3D, Ball(), HALF);
        DropAndCheck(WorldType::World3D, Cube(), HALF);
        DropAndCheck(WorldType::World3D, ShapeDef::Capsule(HALF, Unit{2}), Unit{1});
        DropAndCheck(
            WorldType::World3D, ShapeDef::Capsule(HALF, Unit{2}, Vec3(), Mat3::RotateZ(90)), HALF);
        DropAndCheck(
            WorldType::World3D, ShapeDef::Capsule(HALF, Unit{2}, Vec3(), Mat3::RotateX(90)), HALF);
    }

    TEST_CASE("shapes dropped on a floor come to rest above it in 2D") {
        DropAndCheck(WorldType::World2D, Ball(), HALF);
        DropAndCheck(WorldType::World2D, Cube(), HALF);
        DropAndCheck(WorldType::World2D, ShapeDef::Capsule(HALF, Unit{2}), Unit{1});
        DropAndCheck(
            WorldType::World2D, ShapeDef::Capsule(HALF, Unit{2}, Vec3(), Mat3::RotateZ(90)), HALF);
    }

    TEST_CASE("a stack of ten boxes stays stacked and comes to rest") {
        for (WorldType type : {WorldType::World3D, WorldType::World2D}) {
            CAPTURE(int(type));
            World world = MakeWorld(type);
            AddFloor(world);
            std::vector<BodyId> boxes;
            for (int i = 0; i < 10; i++) {
                boxes.push_back(AddBody(world,
                                        BodyType::Dynamic,
                                        V(Unit{0}, HALF + Unit{i} + Fraction(i, 20)),
                                        Cube()));
            }
            Run(world, 600);
            for (int i = 0; i < 10; i++) {
                CAPTURE(i);
                const Body& box = world.GetBody(boxes[i]);
                CHECK(abs(box.position.x) < Fraction(1, 100));
                CHECK(abs(box.position.z) < Fraction(1, 100));
                CHECK(box.position.y <= HALF + Unit{i});
                CHECK(box.position.y >= HALF + Unit{i} - SLOP * Unit{2 * (i + 1)});
                CHECK(abs(box.velocity.y) < Fraction(1, 2));
            }
            CHECK(world.GetContacts().size() == 10);
        }
    }
}

TEST_SUITE("World mass") {
    TEST_CASE("mass is guarded against zero and negative values") {
        World world;
        BodyDef def;
        def.mass = Unit{0};
        BodyId zero = world.CreateBody(def);
        def.mass = Unit{-3};
        BodyId negative = world.CreateBody(def);
        def.mass = Unit{4};
        BodyId four = world.CreateBody(def);
        CHECK(world.GetBody(zero).inverse_mass == Unit{1} / MIN_MASS);
        CHECK(world.GetBody(negative).inverse_mass == Unit{1} / MIN_MASS);
        CHECK(world.GetBody(four).inverse_mass == Fraction(1, 4));

        world.SetMass(four, Unit{0});
        CHECK(world.GetBody(four).inverse_mass == Unit{1} / MIN_MASS);
        world.SetMass(four, Unit{-1});
        CHECK(world.GetBody(four).inverse_mass == Unit{1} / MIN_MASS);
        world.SetMass(four, Unit{2});
        CHECK(world.GetBody(four).inverse_mass == HALF);
    }

    TEST_CASE("only dynamic bodies have mass") {
        World world;
        BodyDef def;
        def.mass = Unit{5};
        def.type = BodyType::Static;
        BodyId fixed = world.CreateBody(def);
        def.type = BodyType::Kinematic;
        BodyId mover = world.CreateBody(def);
        world.SetMass(fixed, Unit{2});
        world.SetMass(mover, Unit{2});
        CHECK(world.GetBody(fixed).inverse_mass == Unit{0});
        CHECK(world.GetBody(mover).inverse_mass == Unit{0});
    }

    TEST_CASE("a heavy body pushes a light one and keeps the momentum") {
        World world = MakeWeightlessWorld();
        BodyId heavy = AddBody(
            world, BodyType::Dynamic, V(Unit{-2}, Unit{0}), Ball(), V(Unit{5}, Unit{0}), Unit{10});
        BodyId light = AddBody(world, BodyType::Dynamic, Vec3(), Ball());
        Run(world, 60);
        Unit heavy_speed = world.GetBody(heavy).velocity.x;
        Unit light_speed = world.GetBody(light).velocity.x;
        CHECK(heavy_speed > Unit{4});
        CHECK(light_speed >= heavy_speed);
        Unit momentum = heavy_speed * Unit{10} + light_speed;
        CHECK(abs(momentum - Unit{50}) < Fraction(1, 10));
        CHECK(abs(heavy_speed - Fraction(50, 11)) < Fraction(1, 20));
        CHECK(world.GetBody(heavy).velocity.y == Unit{0});
    }

    TEST_CASE("a light body barely moves a heavy one") {
        World world = MakeWeightlessWorld();
        BodyId light =
            AddBody(world, BodyType::Dynamic, V(Unit{-2}, Unit{0}), Ball(), V(Unit{5}, Unit{0}));
        BodyId heavy = AddBody(world, BodyType::Dynamic, Vec3(), Ball(), Vec3(), Unit{10});
        Run(world, 60);
        Unit heavy_speed = world.GetBody(heavy).velocity.x;
        Unit light_speed = world.GetBody(light).velocity.x;
        CHECK(heavy_speed > Unit{0});
        CHECK(heavy_speed < Unit{1});
        CHECK(light_speed <= heavy_speed);
        CHECK(abs(heavy_speed * Unit{10} + light_speed - Unit{5}) < Fraction(1, 10));
    }

    TEST_CASE("an elastic collision follows the textbook velocities") {
        World world = MakeWeightlessWorld();
        ShapeDef bouncy = Ball();
        bouncy.restitution = Unit{1};
        BodyId heavy = AddBody(
            world, BodyType::Dynamic, V(Unit{-2}, Unit{0}), bouncy, V(Unit{5}, Unit{0}), Unit{10});
        BodyId light = AddBody(world, BodyType::Dynamic, Vec3(), bouncy);
        Run(world, 60);
        CHECK(abs(world.GetBody(heavy).velocity.x - Fraction(45, 11)) < Fraction(1, 10));
        CHECK(abs(world.GetBody(light).velocity.x - Fraction(100, 11)) < Fraction(1, 10));
    }

    TEST_CASE("equal masses meeting head on stop each other") {
        World world = MakeWeightlessWorld();
        BodyId left =
            AddBody(world, BodyType::Dynamic, V(Unit{-2}, Unit{0}), Ball(), V(Unit{3}, Unit{0}));
        BodyId right =
            AddBody(world, BodyType::Dynamic, V(Unit{2}, Unit{0}), Ball(), V(Unit{-3}, Unit{0}));
        Run(world, 60);
        CHECK(abs(world.GetBody(left).velocity.x) < Fraction(1, 100));
        CHECK(abs(world.GetBody(right).velocity.x) < Fraction(1, 100));
        CHECK(world.GetBody(left).position.x < world.GetBody(right).position.x);
    }
}

TEST_SUITE("World materials") {
    Unit HighestAfterBounce(Unit restitution) {
        World world = MakeWorld();
        AddFloor(world);
        ShapeDef ball = Ball();
        ball.restitution = restitution;
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{5}), ball);
        bool bounced = false;
        Unit highest{0};
        for (int tick = 0; tick < 240; tick++) {
            world.Step();
            const Body& state = world.GetBody(body);
            if (state.velocity.y > Unit{0}) {
                bounced = true;
            }
            if (bounced && state.position.y > highest) {
                highest = state.position.y;
            }
        }
        return highest;
    }

    TEST_CASE("restitution decides the bounce height") {
        Unit dead = HighestAfterBounce(Unit{0});
        Unit half = HighestAfterBounce(HALF);
        Unit full = HighestAfterBounce(Unit{1});
        CHECK(dead < Unit{1});
        CHECK(half > Unit{1});
        CHECK(half < Unit{3});
        CHECK(full > Fraction(9, 2));
        CHECK(full <= Unit{6});
    }

    TEST_CASE("restitution and friction are clamped") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeDef def = Ball();
        def.restitution = Unit{3};
        def.friction = Unit{-1};
        ShapeId high = world.AddShape(body, def);
        def.restitution = Unit{-3};
        ShapeId low = world.AddShape(body, def);
        CHECK(world.GetShape(high).restitution == Unit{1});
        CHECK(world.GetShape(high).friction == Unit{0});
        CHECK(world.GetShape(low).restitution == Unit{0});
    }

    Unit SlideSpeed(WorldType type, Unit friction) {
        World world = MakeWorld(type);
        BodyId floor = AddFloor(world);
        world.GetShape(FirstShape(world, floor)).friction = friction;
        ShapeDef box = Cube();
        box.friction = friction;
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), box, V(Unit{5}, Unit{0}));
        Run(world, 120);
        return world.GetBody(body).velocity.x;
    }

    TEST_CASE("friction decides how far a box slides") {
        for (WorldType type : {WorldType::World3D, WorldType::World2D}) {
            CAPTURE(int(type));
            Unit slippery = SlideSpeed(type, Unit{0});
            Unit rough = SlideSpeed(type, Unit{1});
            Unit medium = SlideSpeed(type, Fraction(1, 10));
            CHECK(slippery == Unit{5});
            CHECK(abs(rough) < Fraction(1, 100));
            CHECK(medium < Unit{5});
            CHECK(medium > Unit{2});
        }
    }

    TEST_CASE("a box slides down a frictionless slope and holds on a rough one") {
        for (Unit friction : {Unit{0}, Unit{1}}) {
            World world = MakeWorld(WorldType::World2D);
            ShapeDef ramp = ShapeDef::Box(V(Unit{20}, Unit{1}, Unit{1}), Vec3(), Mat3::RotateZ(20));
            ramp.friction = friction;
            AddBody(world, BodyType::Static, V(Unit{0}, Unit{0}), ramp);
            ShapeDef box = ShapeDef::Box(V(HALF, HALF, HALF), Vec3(), Mat3::RotateZ(20));
            box.friction = friction;
            Vec3 start = Mat3::RotateZ(20) * V(Unit{0}, Fraction(3, 2));
            BodyId body = AddBody(world, BodyType::Dynamic, start, box);
            Run(world, 60);
            Unit moved = world.GetBody(body).position.x - start.x;
            if (friction == Unit{0}) {
                CHECK(moved < Unit{-1});
            } else {
                CHECK(abs(moved) < Fraction(1, 10));
            }
        }
    }
}

TEST_SUITE("World 2D") {
    TEST_CASE("bodies stay in the xy plane") {
        World world = MakeWorld(WorldType::World2D);
        AddFloor(world);
        BodyDef def;
        def.position = V(Unit{0}, Unit{3}, Unit{7});
        def.velocity = V(Unit{1}, Unit{1}, Unit{5});
        BodyId body = world.CreateBody(def);
        world.AddShape(body, ShapeDef::Box(V(HALF, HALF, HALF), Vec3(), Mat3::RotateY(30)));
        CHECK(world.GetBody(body).position.z == Unit{0});
        CHECK(world.GetBody(body).velocity.z == Unit{0});
        world.SetGravity(V(Unit{0}, Unit{-10}, Unit{-10}));
        world.GetBody(body).velocity.z = Unit{9};
        for (int tick = 0; tick < 120; tick++) {
            world.Step();
            CHECK(world.GetBody(body).position.z == Unit{0});
            CHECK(world.GetBody(body).velocity.z == Unit{0});
        }
    }

    TEST_CASE("a busy 2D scene stays in the xy plane") {
        for (TestScenes::SceneKind kind :
             {TestScenes::SceneKind::Spheres2D, TestScenes::SceneKind::Boxes2D}) {
            TestScenes::Scene scene;
            TestScenes::Build(scene, kind, 50);
            for (int tick = 0; tick < 200; tick++) {
                scene.world.Step();
            }
            for (BodyId id : scene.bodies) {
                CHECK(scene.world.GetBody(id).position.z == Unit{0});
                CHECK(scene.world.GetBody(id).velocity.z == Unit{0});
            }
            for (const Contact& contact : scene.world.GetContacts()) {
                CHECK(contact.normal.z == Unit{0});
            }
        }
    }
}
