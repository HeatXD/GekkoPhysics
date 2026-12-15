#include "doctest/doctest.h"
#include "world_helpers.h"

#include <ranges>
#include <stdexcept>
#include <vector>

TEST_SUITE("World bodies and shapes") {
    TEST_CASE("created bodies get distinct valid ids") {
        World world;
        BodyId a = world.CreateBody(BodyDef());
        BodyId b = world.CreateBody(BodyDef());
        BodyId c = world.CreateBody(BodyDef());
        CHECK(a != b);
        CHECK(b != c);
        CHECK(a != c);
        CHECK(world.IsValid(a));
        CHECK(world.IsValid(b));
        CHECK(world.IsValid(c));
        CHECK(world.BodyCount() == 3);
    }

    TEST_CASE("destroyed body ids are reused") {
        World world;
        BodyId a = world.CreateBody(BodyDef());
        BodyId b = world.CreateBody(BodyDef());
        world.DestroyBody(a);
        CHECK_FALSE(world.IsValid(a));
        CHECK(world.IsValid(b));
        CHECK(world.BodyCount() == 1);
        BodyId c = world.CreateBody(BodyDef());
        CHECK(c == a);
        CHECK(world.IsValid(c));
        CHECK(world.BodyCount() == 2);
    }

    TEST_CASE("removed shape ids are reused") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId a = world.AddShape(body, Ball());
        ShapeId b = world.AddShape(body, Ball());
        CHECK(a != b);
        world.RemoveShape(a);
        CHECK_FALSE(world.IsValidShape(a));
        ShapeId c = world.AddShape(body, Cube());
        CHECK(c == a);
        CHECK(world.GetShape(c).type == ShapeType::Box);
        CHECK(world.GetShape(c).body == body);
    }

    TEST_CASE("shapes keep their definition") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeDef def = ShapeDef::Capsule(Fraction(1, 4), Unit{3}, V(Unit{1}, Unit{2}, Unit{3}));
        def.friction = Fraction(1, 5);
        def.restitution = Fraction(3, 10);
        ShapeId id = world.AddShape(body, def);
        const Shape& shape = world.GetShape(id);
        CHECK(shape.type == ShapeType::Capsule);
        CHECK(shape.radius == Fraction(1, 4));
        CHECK(shape.height == Unit{3});
        CHECK(shape.center == V(Unit{1}, Unit{2}, Unit{3}));
        CHECK(shape.friction == Fraction(1, 5));
        CHECK(shape.restitution == Fraction(3, 10));
        CHECK(shape.body == body);
        CHECK(shape.group == FirstGroup(world, body));
    }

    TEST_CASE("destroying a body removes its shapes") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId a = world.AddShape(body, Ball());
        ShapeId b = world.AddShape(body, Cube());
        BodyId other = world.CreateBody(BodyDef());
        ShapeId kept = world.AddShape(other, Ball());
        world.DestroyBody(body);
        CHECK_FALSE(world.IsValidShape(a));
        CHECK_FALSE(world.IsValidShape(b));
        CHECK(world.IsValidShape(kept));
        CHECK(ShapesOf(world, other) == std::vector<ShapeId>{kept});
    }

    TEST_CASE("destroying a body removes its contacts") {
        World world = MakeWorld();
        BodyId floor = AddFloor(world);
        BodyId first = AddBody(world, BodyType::Dynamic, V(Unit{-5}, HALF), Cube());
        BodyId second = AddBody(world, BodyType::Dynamic, V(Unit{5}, HALF), Cube());
        world.Step();
        REQUIRE(world.GetContacts().size() == 2);
        world.DestroyBody(first);
        REQUIRE(world.GetContacts().size() == 1);
        CHECK(world.GetContacts()[0].body_a != first);
        CHECK(world.GetContacts()[0].body_b != first);
        CHECK((world.GetContacts()[0].body_a == second || world.GetContacts()[0].body_b == second));
        world.Step();
        CHECK(world.GetContacts().size() == 1);
        CHECK(world.GetContactBegins().size() == 0);
        CHECK(world.IsValid(floor));
    }

    TEST_CASE("shapes are listed newest first") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId a = world.AddShape(body, Ball());
        ShapeId b = world.AddShape(body, Ball());
        ShapeId c = world.AddShape(body, Ball());
        CHECK(ShapesOf(world, body) == std::vector<ShapeId>{c, b, a});
    }

    TEST_CASE("removing a shape unlinks it from its body") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId a = world.AddShape(body, Ball());
        ShapeId b = world.AddShape(body, Ball());
        ShapeId c = world.AddShape(body, Ball());

        SUBCASE("first") {
            world.RemoveShape(c);
            CHECK(ShapesOf(world, body) == std::vector<ShapeId>{b, a});
        }
        SUBCASE("middle") {
            world.RemoveShape(b);
            CHECK(ShapesOf(world, body) == std::vector<ShapeId>{c, a});
        }
        SUBCASE("last") {
            world.RemoveShape(a);
            CHECK(ShapesOf(world, body) == std::vector<ShapeId>{c, b});
        }
        SUBCASE("all") {
            world.RemoveShape(b);
            world.RemoveShape(a);
            world.RemoveShape(c);
            CHECK(std::ranges::empty(world.BodyShapes(body)));
            CHECK(world.IsValid(body));
        }
    }

    TEST_CASE("removing a shape removes its contacts") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = world.CreateBody(BodyDef());
        ShapeId low = world.AddShape(body, ShapeDef::Sphere(HALF, V(Unit{0}, HALF)));
        ShapeId side = world.AddShape(body, ShapeDef::Sphere(HALF, V(Unit{3}, HALF)));
        world.Step();
        REQUIRE(world.GetContacts().size() == 2);
        world.RemoveShape(low);
        REQUIRE(world.GetContacts().size() == 1);
        CHECK((world.GetContacts()[0].shape_a == side || world.GetContacts()[0].shape_b == side));
    }

    TEST_CASE("invalid ids are ignored") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId shape = world.AddShape(body, Ball());

        CHECK_FALSE(world.IsValid(INVALID_ID));
        CHECK_FALSE(world.IsValid(1000));
        CHECK_FALSE(world.IsValidShape(INVALID_ID));
        CHECK_FALSE(world.IsValidShape(1000));
        CHECK(world.AddShape(INVALID_ID, Ball()) == INVALID_ID);
        CHECK(world.AddShape(1000, Ball()) == INVALID_ID);
        CHECK_NOTHROW(world.DestroyBody(INVALID_ID));
        CHECK_NOTHROW(world.DestroyBody(1000));
        CHECK_NOTHROW(world.RemoveShape(INVALID_ID));
        CHECK_NOTHROW(world.RemoveShape(1000));
        CHECK_THROWS_AS(world.GetBody(INVALID_ID), std::out_of_range);
        CHECK_THROWS_AS(world.GetShape(INVALID_ID), std::out_of_range);

        world.RemoveShape(shape);
        CHECK_NOTHROW(world.RemoveShape(shape));
        world.DestroyBody(body);
        CHECK_NOTHROW(world.DestroyBody(body));
        CHECK(world.AddShape(body, Ball()) == INVALID_ID);
        CHECK(world.BodyCount() == 0);
        CHECK_NOTHROW(world.Step());
    }

    TEST_CASE("setting the mass of an invalid body is ignored") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        world.DestroyBody(body);
        CHECK_NOTHROW(world.SetMass(body, Unit{2}));
        CHECK_NOTHROW(world.SetMass(INVALID_ID, Unit{2}));
    }

    TEST_CASE("an empty world steps") {
        World world;
        CHECK_NOTHROW(Run(world, 10));
        CHECK(world.GetContacts().size() == 0);
    }
}

TEST_SUITE("World body types") {
    TEST_CASE("a static body never moves") {
        World world = MakeWorld();
        BodyId floor = AddBody(world,
                               BodyType::Static,
                               V(Unit{0}, Unit{-1}),
                               ShapeDef::Box(V(Unit{10}, Unit{1}, Unit{10})),
                               V(Unit{3}, Unit{3}, Unit{3}));
        CHECK(world.GetBody(floor).velocity == Vec3());
        CHECK(world.GetBody(floor).inverse_mass == Unit{0});
        world.GetBody(floor).velocity = V(Unit{1}, Unit{1});
        AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{2}), Cube(), V(Unit{0}, Unit{-20}));
        Run(world, 120);
        CHECK(world.GetBody(floor).position == V(Unit{0}, Unit{-1}));
    }

    TEST_CASE("a kinematic body moves by its velocity only") {
        World world = MakeWorld();
        Vec3 velocity = V(Unit{2}, Unit{-1}, Unit{1});
        BodyId mover =
            AddBody(world, BodyType::Kinematic, V(Unit{0}, Unit{5}), Cube(), velocity, Unit{100});
        BodyId rider = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{5}), Cube());
        CHECK(world.GetBody(mover).inverse_mass == Unit{0});

        Vec3 expected = V(Unit{0}, Unit{5});
        for (int tick = 0; tick < 60; tick++) {
            world.Step();
            expected += velocity * DT;
            CHECK(world.GetBody(mover).position == expected);
            CHECK(world.GetBody(mover).velocity == velocity);
        }
        CHECK(world.GetBody(rider).position != world.GetBody(mover).position);
    }

    TEST_CASE("a manual kinematic body keeps still but carries what rides it") {
        for (bool manual : {false, true}) {
            World world = MakeWorld();
            BodyDef platform_def;
            platform_def.type = BodyType::Kinematic;
            platform_def.velocity = V(Unit{2}, Unit{0});
            platform_def.manual = manual;
            BodyId platform = world.CreateBody(platform_def);
            world.AddShape(platform, ShapeDef::Box(V(Unit{5}, HALF, Unit{5})));
            BodyId crate = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{1}), Cube());
            Run(world, 30);

            World copy = MakeWorld();
            REQUIRE(copy.Load(world.Save()));
            CHECK(copy.GetBody(platform).manual == manual);
            for (int tick = 0; tick < 30; tick++) {
                world.Step();
                copy.Step();
                REQUIRE(world.Checksum() == copy.Checksum());
            }
            CHECK(copy.GetBody(platform).velocity.x == Unit{2});
            CHECK(copy.GetBody(crate).position.x > Unit{1});
            if (manual) {
                CHECK(copy.GetBody(platform).position.x == Unit{0});
            } else {
                CHECK(copy.GetBody(platform).position.x > Unit{1});
            }
        }
    }

    TEST_CASE("only kinematic bodies can be manual") {
        World world = MakeWorld();
        BodyDef def;
        def.manual = true;
        CHECK_FALSE(world.GetBody(world.CreateBody(def)).manual);
    }

    TEST_CASE("a kinematic body passes through static bodies without contacts") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId mover =
            AddBody(world, BodyType::Kinematic, V(Unit{0}, HALF), Cube(), V(Unit{0}, Unit{-1}));
        Run(world, 60);
        CHECK(world.GetContacts().size() == 0);
        CHECK(world.GetBody(mover).velocity == V(Unit{0}, Unit{-1}));
        CHECK(world.GetBody(mover).position.y < Unit{0});
    }

    TEST_CASE("a dynamic body falls under gravity with exact fixed point steps") {
        World world = MakeWorld();
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, Unit{100}), Ball());
        world.Step();
        CHECK(DT.raw_value() == 1092);
        CHECK(world.GetBody(body).velocity.y.raw_value() == -10920);
        CHECK(world.GetBody(body).position.y.raw_value() == (100 << 16) - 182);

        Vec3 velocity = world.GetBody(body).velocity;
        Vec3 position = world.GetBody(body).position;
        for (int tick = 1; tick < 120; tick++) {
            world.Step();
            velocity += Vec3(Unit{0}, Unit{-10}, Unit{0}) * DT;
            position += velocity * DT;
            CHECK(world.GetBody(body).velocity == velocity);
            CHECK(world.GetBody(body).position == position);
        }
        CHECK(world.GetBody(body).velocity.y.raw_value() == -10920 * 120);
    }

    TEST_CASE("gravity scale multiplies gravity") {
        World world = MakeWorld();
        BodyDef def;
        def.position = V(Unit{0}, Unit{100});
        BodyId normal = world.CreateBody(def);
        def.gravity_scale = Unit{0};
        BodyId floating = world.CreateBody(def);
        def.gravity_scale = Unit{2};
        BodyId heavy = world.CreateBody(def);
        def.gravity_scale = Unit{-1};
        BodyId rising = world.CreateBody(def);
        Run(world, 30);
        Unit fall = world.GetBody(normal).velocity.y;
        CHECK(fall < Unit{0});
        CHECK(world.GetBody(floating).velocity == Vec3());
        CHECK(world.GetBody(floating).position == V(Unit{0}, Unit{100}));
        CHECK(world.GetBody(heavy).velocity.y == fall * Unit{2});
        CHECK(world.GetBody(rising).velocity.y == Unit{0} - fall);
    }

    TEST_CASE("set gravity changes the fall") {
        World world = MakeWorld();
        BodyId body = AddBody(world, BodyType::Dynamic, Vec3(), Ball());
        world.SetGravity(V(Unit{6}, Unit{0}));
        CHECK(world.GetDef().gravity == V(Unit{6}, Unit{0}));
        world.Step();
        CHECK(world.GetBody(body).velocity == V(Unit{6} * DT, Unit{0}));
    }

    TEST_CASE("linear damping slows a body") {
        World world = MakeWeightlessWorld(WorldType::World3D);
        BodyDef def;
        def.velocity = V(Unit{10}, Unit{0});
        BodyId free = world.CreateBody(def);
        def.linear_damping = Unit{1};
        BodyId damped = world.CreateBody(def);
        def.linear_damping = Unit{120};
        BodyId stopped = world.CreateBody(def);
        def.linear_damping = Unit{-5};
        BodyId negative = world.CreateBody(def);
        CHECK(world.GetBody(negative).linear_damping == Unit{0});

        Unit expected{10};
        for (int tick = 0; tick < 60; tick++) {
            world.Step();
            expected = expected * (Unit{1} - DT);
            CHECK(world.GetBody(damped).velocity.x == expected);
        }
        CHECK(world.GetBody(damped).velocity.x < Unit{4});
        CHECK(world.GetBody(damped).velocity.x > Unit{3});
        CHECK(world.GetBody(free).velocity.x == Unit{10});
        CHECK(world.GetBody(negative).velocity.x == Unit{10});
        CHECK(world.GetBody(stopped).velocity == Vec3());
    }

    TEST_CASE("user data is kept") {
        World world;
        BodyDef def;
        def.user_data = 0x1234567890abcdefull;
        BodyId body = world.CreateBody(def);
        CHECK(world.GetBody(body).user_data == 0x1234567890abcdefull);
    }
}
