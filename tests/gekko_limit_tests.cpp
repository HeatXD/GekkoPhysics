#include "doctest/doctest.h"
#include "world_helpers.h"

#include <vector>

TEST_SUITE("World limits") {
    TEST_CASE("positions and speeds are clamped on creation") {
        World world;
        BodyDef def;
        def.position = V(Unit{int64_t(1) << 30}, Unit{-(int64_t(1) << 30)}, Unit{12});
        def.velocity = V(Unit{int64_t(1) << 30}, Unit{-(int64_t(1) << 30)}, Unit{12});
        BodyId body = world.CreateBody(def);
        CHECK(world.GetBody(body).position ==
              V(Unit{MAX_COORDINATE}, Unit{-MAX_COORDINATE}, Unit{12}));
        CHECK(world.GetBody(body).velocity == V(Unit{MAX_SPEED}, Unit{-MAX_SPEED}, Unit{12}));
    }

    TEST_CASE("gravity is clamped") {
        WorldDef def;
        def.gravity = V(Unit{0}, Unit{-(int64_t(1) << 30)});
        World world(def);
        CHECK(world.GetDef().gravity.y == Unit{-MAX_SPEED});
        world.SetGravity(V(Unit{int64_t(1) << 30}, Unit{0}));
        CHECK(world.GetDef().gravity.x == Unit{MAX_SPEED});
    }

    TEST_CASE("a moving body stops at the edge of the world") {
        World world = MakeWeightlessWorld(WorldType::World3D);
        BodyId body = AddBody(world,
                              BodyType::Dynamic,
                              V(Unit{MAX_COORDINATE - 10}, Unit{10 - MAX_COORDINATE}),
                              Ball(),
                              V(Unit{MAX_SPEED}, Unit{-MAX_SPEED}));
        world.Step();
        CHECK(world.GetBody(body).position == V(Unit{MAX_COORDINATE}, Unit{-MAX_COORDINATE}));
        Run(world, 10);
        CHECK(world.GetBody(body).position == V(Unit{MAX_COORDINATE}, Unit{-MAX_COORDINATE}));
    }

    TEST_CASE("gravity cannot push a body past the speed limit") {
        World world = MakeWorld(WorldType::World3D, V(Unit{0}, Unit{-MAX_SPEED}));
        BodyId body = AddBody(world, BodyType::Dynamic, Vec3(), Ball());
        Run(world, 1200);
        CHECK(world.GetBody(body).velocity.y == Unit{-MAX_SPEED});
        CHECK(world.GetBody(body).position.y == Unit{-MAX_COORDINATE});
    }

    TEST_CASE("shape sizes are clamped") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId tiny = world.AddShape(body, ShapeDef::Sphere(Unit{0}));
        ShapeId huge = world.AddShape(body, ShapeDef::Sphere(Unit{100000}));
        ShapeId negative = world.AddShape(body, ShapeDef::Sphere(Unit{-5}));
        ShapeId box = world.AddShape(body, ShapeDef::Box(V(Unit{0}, Unit{100000}, Unit{-1})));
        ShapeId far = world.AddShape(body, ShapeDef::Sphere(HALF, V(Unit{100000}, Unit{-100000})));
        CHECK(world.GetShape(tiny).radius == MIN_SHAPE_SIZE);
        CHECK(world.GetShape(huge).radius == Unit{MAX_SHAPE_SIZE});
        CHECK(world.GetShape(negative).radius == MIN_SHAPE_SIZE);
        CHECK(world.GetShape(box).half_extents ==
              V(MIN_SHAPE_SIZE, Unit{MAX_SHAPE_SIZE}, MIN_SHAPE_SIZE));
        CHECK(world.GetShape(far).center == V(Unit{MAX_SHAPE_SIZE}, Unit{-MAX_SHAPE_SIZE}));
    }

    TEST_CASE("capsule height is at least twice the radius") {
        World world;
        BodyId body = world.CreateBody(BodyDef());
        ShapeId flat = world.AddShape(body, ShapeDef::Capsule(Unit{1}, Unit{0}));
        ShapeId round = world.AddShape(body, ShapeDef::Capsule(Unit{1}, Unit{2}));
        ShapeId tall = world.AddShape(body, ShapeDef::Capsule(Unit{1}, Unit{100000}));
        ShapeId thin = world.AddShape(body, ShapeDef::Capsule(Unit{0}, Unit{0}));
        CHECK(world.GetShape(flat).height == Unit{2});
        CHECK(world.GetShape(round).height == Unit{2});
        CHECK(world.GetShape(tall).height == Unit{MAX_SHAPE_SIZE});
        CHECK(world.GetShape(thin).height == MIN_SHAPE_SIZE * 2);
    }

    TEST_CASE("bodies flung at the speed limit stay within the limits") {
        World world = MakeWorld(WorldType::World3D);
        ShapeDef wall =
            ShapeDef::Box(V(Unit{MAX_SHAPE_SIZE}, Unit{MAX_SHAPE_SIZE}, Unit{MAX_SHAPE_SIZE}));
        AddBody(world, BodyType::Static, V(Unit{0}, Unit{-MAX_SHAPE_SIZE}), wall);
        std::vector<BodyId> bodies;
        TestScenes::Rng rng{99};
        for (int i = 0; i < 30; i++) {
            ShapeDef shape = i % 3 == 0   ? ShapeDef::Sphere(Unit{MAX_SHAPE_SIZE})
                             : i % 3 == 1 ? Cube()
                                          : ShapeDef::Capsule(HALF, Unit{3});
            shape.restitution = Unit{1};
            Vec3 velocity = V(Unit{rng.Range(-MAX_SPEED, MAX_SPEED)},
                              Unit{rng.Range(-MAX_SPEED, MAX_SPEED)},
                              Unit{rng.Range(-MAX_SPEED, MAX_SPEED)});
            Vec3 position =
                V(Unit{rng.Range(-20, 20)}, Unit{rng.Range(0, 20)}, Unit{rng.Range(-20, 20)});
            bodies.push_back(
                AddBody(world, BodyType::Dynamic, position, shape, velocity, Unit{1 + i % 4}));
        }
        for (int tick = 0; tick < 300; tick++) {
            world.Step();
            for (BodyId id : bodies) {
                const Body& body = world.GetBody(id);
                CHECK(InRange(body.position, MAX_COORDINATE));
            }
        }
    }

    TEST_CASE("the solver keeps speeds within the limit") {
        World world = MakeWeightlessWorld();
        ShapeDef bouncy = Ball();
        bouncy.restitution = Unit{1};
        BodyId heavy = AddBody(world,
                               BodyType::Dynamic,
                               V(Unit{-1}, Unit{0}),
                               bouncy,
                               V(Unit{MAX_SPEED}, Unit{0}),
                               Unit{100});
        BodyId light =
            AddBody(world, BodyType::Dynamic, Vec3(), bouncy, V(Unit{-MAX_SPEED}, Unit{0}));
        world.Step();
        CHECK(InRange(world.GetBody(heavy).velocity, MAX_SPEED));
        CHECK(InRange(world.GetBody(light).velocity, MAX_SPEED));
    }

    TEST_CASE("position correction keeps bodies inside the world") {
        World world = MakeWeightlessWorld();
        AddBody(world,
                BodyType::Static,
                V(Unit{MAX_COORDINATE - 1}, Unit{0}),
                ShapeDef::Box(V(Unit{1}, Unit{1}, Unit{1})));
        BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{MAX_COORDINATE}, Unit{0}), Ball());
        world.Step();
        CHECK(InRange(world.GetBody(body).position, MAX_COORDINATE));
    }
}
