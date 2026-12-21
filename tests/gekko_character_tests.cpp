#include "doctest/doctest.h"
#include "test_scenes.h"

using namespace GekkoPhysics;
using TestScenes::Fraction;

namespace {
const Unit HALF = Fraction(1, 2);
const Vec3 GRAVITY = Vec3(Unit{0}, Unit{-10}, Unit{0});

Vec3 V(Unit x, Unit y, Unit z = Unit{0}) {
    return Vec3(x, y, z);
}

World MakeWorld(WorldType type = WorldType::World3D) {
    WorldDef def;
    def.type = type;
    return World(def);
}

BodyId AddStatic(World& world, Vec3 position, Vec3 half_extents, Mat3 rotation = Mat3()) {
    BodyDef def;
    def.type = BodyType::Static;
    def.position = position;
    def.rotation = rotation;
    BodyId id = world.CreateBody(def);
    world.AddShape(id, ShapeDef::Box(half_extents));
    return id;
}

BodyId AddFloor(World& world) {
    return AddStatic(world, V(Unit{0}, Unit{-1}), V(Unit{100}, Unit{1}, Unit{100}));
}

BodyId AddCharacter(World& world, Vec3 position) {
    BodyDef def;
    def.type = BodyType::Kinematic;
    def.position = position;
    BodyId id = world.CreateBody(def);
    world.AddShape(id, ShapeDef::Capsule(Fraction(2, 5), Unit{2}));
    return id;
}

struct Walker {
    World& world;
    BodyId body;
    Vec3 velocity;
    MoveResult last;

    void Walk(Vec3 move, int ticks, const MoveDef& def = {}) {
        for (int i = 0; i < ticks; i++) {
            velocity.x = move.x;
            velocity.z = move.z;
            velocity += GRAVITY * (Unit{1} / Unit{60});
            last = world.MoveAndSlide(body, velocity, def);
            velocity = last.velocity;
            world.Step();
        }
    }

    const Vec3& Position() const {
        return world.GetBody(body).position;
    }
};
} // namespace

TEST_SUITE("Character movement") {
    TEST_CASE("a character falls onto the floor and stands on it") {
        World world = MakeWorld();
        AddFloor(world);
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{3}))};
        walker.Walk(Vec3(), 120);
        CHECK(walker.last.on_floor);
        CHECK(walker.Position().y > Unit{1} - Fraction(1, 20));
        CHECK(walker.Position().y < Unit{1} + Fraction(1, 20));
        CHECK(walker.velocity.y == Unit{0});
    }

    TEST_CASE("walking on a flat floor covers the expected distance and stays level") {
        World world = MakeWorld();
        AddFloor(world);
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{3}))};
        walker.Walk(Vec3(), 120);
        Unit height = walker.Position().y;
        walker.Walk(V(Unit{3}, Unit{0}), 60);
        CHECK(walker.last.on_floor);
        CHECK(walker.Position().x > Unit{3} - Fraction(1, 10));
        CHECK(walker.Position().x < Unit{3} + Fraction(1, 10));
        CHECK(abs(walker.Position().y - height) < Fraction(1, 50));
    }

    TEST_CASE("a wall stops the character and reports it") {
        World world = MakeWorld();
        AddFloor(world);
        AddStatic(world, V(Unit{3}, Unit{2}), V(HALF, Unit{2}, Unit{10}));
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{1}))};
        walker.Walk(V(Unit{5}, Unit{0}), 120);
        CHECK(walker.last.on_wall);
        CHECK(walker.last.on_floor);
        CHECK(walker.Position().x < Unit{3} - HALF - Fraction(2, 5) + Fraction(1, 20));
        CHECK(walker.Position().x > Unit{3} - HALF - Fraction(2, 5) - Fraction(1, 10));
        CHECK(abs(walker.velocity.x) < Fraction(1, 100));
    }

    TEST_CASE("moving diagonally into a wall slides along it") {
        World world = MakeWorld();
        AddFloor(world);
        AddStatic(world, V(Unit{2}, Unit{2}), V(HALF, Unit{2}, Unit{50}));
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{1}))};
        walker.Walk(V(Unit{4}, Unit{0}, Unit{4}), 60);
        CHECK(walker.Position().x < Unit{2} - HALF);
        CHECK(walker.Position().z > Unit{3});
    }

    TEST_CASE("a jump along a wall rises like one in the open") {
        auto highest = [](Unit into_wall) {
            World world = MakeWorld();
            AddFloor(world);
            AddStatic(world, V(Unit{2}, Unit{5}), V(HALF, Unit{5}, Unit{10}));
            Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{1}))};
            walker.Walk(V(into_wall, Unit{0}), 60);
            walker.velocity.y = Unit{6};
            walker.last = MoveResult();
            Unit top{0};
            for (int i = 0; i < 60; i++) {
                walker.Walk(V(into_wall, Unit{0}), 1);
                top = std::max(top, walker.Position().y);
            }
            return top;
        };
        CHECK(highest(Unit{0}) > Fraction(3, 2));
        CHECK(abs(highest(Unit{5}) - highest(Unit{0})) < Fraction(1, 20));
    }

    TEST_CASE("gentle slopes are floor and steep slopes are walls") {
        World world = MakeWorld();
        AddFloor(world);
        AddStatic(world, V(Unit{6}, Unit{0}), V(Unit{4}, HALF, Unit{10}), Mat3::RotateZ(30));
        Walker gentle{world, AddCharacter(world, V(Unit{0}, Unit{1}))};
        gentle.Walk(V(Unit{3}, Unit{0}), 180);
        CHECK(gentle.last.on_floor);
        CHECK(gentle.Position().y > Fraction(3, 2));

        World steep_world = MakeWorld();
        AddFloor(steep_world);
        AddStatic(steep_world, V(Unit{4}, Unit{0}), V(Unit{4}, HALF, Unit{10}), Mat3::RotateZ(60));
        Walker steep{steep_world, AddCharacter(steep_world, V(Unit{0}, Unit{1}))};
        steep.Walk(V(Unit{3}, Unit{0}), 90);
        CHECK(steep.last.on_wall);
        CHECK(steep.Position().y < Unit{2});
    }

    TEST_CASE("jumping into a ceiling stops the rise") {
        World world = MakeWorld();
        AddFloor(world);
        AddStatic(world, V(Unit{0}, Unit{4}), V(Unit{10}, HALF, Unit{10}));
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{1}))};
        walker.Walk(Vec3(), 30);
        walker.velocity.y = Unit{20};
        walker.last = MoveResult();
        bool hit_ceiling = false;
        for (int i = 0; i < 30 && !hit_ceiling; i++) {
            walker.Walk(Vec3(), 1);
            hit_ceiling = walker.last.on_ceiling;
        }
        CHECK(hit_ceiling);
        CHECK(walker.velocity.y <= Unit{0});
        CHECK(walker.Position().y < Unit{4} - HALF - Unit{1} + Fraction(1, 20));
    }

    TEST_CASE("a character inside the floor is pushed out") {
        World world = MakeWorld();
        AddFloor(world);
        Walker walker{world, AddCharacter(world, V(Unit{0}, HALF))};
        walker.Walk(Vec3(), 1);
        CHECK(walker.Position().y > Unit{1} - Fraction(1, 20));
    }

    TEST_CASE("snapping keeps the character on the floor down a step") {
        auto airborne_ticks = [](Unit snap_length) {
            MoveDef def;
            def.snap_length = snap_length;
            World world = MakeWorld();
            AddStatic(world, V(Unit{-10}, Unit{-1}), V(Unit{10}, Unit{1}, Unit{10}));
            AddStatic(world, V(Unit{10}, Fraction(-5, 4)), V(Unit{10}, Unit{1}, Unit{10}));
            Walker walker{world, AddCharacter(world, V(Unit{-1}, Unit{1}))};
            walker.Walk(Vec3(), 30, def);
            REQUIRE(walker.last.on_floor);
            int airborne = 0;
            for (int i = 0; i < 60; i++) {
                walker.Walk(V(Unit{2}, Unit{0}), 1, def);
                airborne += walker.last.on_floor ? 0 : 1;
            }
            CHECK(walker.last.on_floor);
            return airborne;
        };
        CHECK(airborne_ticks(HALF) < airborne_ticks(Unit{0}));
    }

    TEST_CASE("characters move in the plane in 2D") {
        World world = MakeWorld(WorldType::World2D);
        AddFloor(world);
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{3}))};
        walker.Walk(V(Unit{2}, Unit{0}, Unit{5}), 60);
        CHECK(walker.Position().z == Unit{0});
        CHECK(walker.last.on_floor);
        CHECK(walker.Position().x > Unit{1});
    }

    TEST_CASE("walking into a sleeping box wakes and pushes it") {
        World world = MakeWorld();
        AddFloor(world);
        BodyDef box_def;
        box_def.position = V(Unit{2}, HALF);
        BodyId box = world.CreateBody(box_def);
        world.AddShape(box, ShapeDef::Box(V(HALF, HALF, HALF)));
        for (int i = 0; i < 120; i++) {
            world.Step();
        }
        REQUIRE(world.GetBody(box).IsSleeping());
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{1}))};
        walker.Walk(V(Unit{3}, Unit{0}), 30);
        CHECK_FALSE(world.GetBody(box).IsSleeping());
    }

    TEST_CASE("every hit of a move is reported in order") {
        World world = MakeWorld();
        BodyId floor = AddFloor(world);
        BodyDef box_def;
        box_def.position = V(Unit{3}, HALF);
        BodyId box = world.CreateBody(box_def);
        ShapeId box_shape = world.AddShape(box, ShapeDef::Box(V(HALF, HALF, HALF)));
        Walker walker{world, AddCharacter(world, V(Unit{0}, Unit{1}))};

        bool found = false;
        MoveHit pushed;
        for (int tick = 0; tick < 60 && !found; tick++) {
            walker.Walk(V(Unit{4}, Unit{0}), 1);
            CHECK(world.GetMoveHits().size() == walker.last.collisions);
            for (const MoveHit& hit : world.GetMoveHits()) {
                if (hit.body == box) {
                    pushed = hit;
                    found = true;
                }
            }
        }
        REQUIRE(found);
        CHECK(pushed.shape == box_shape);
        CHECK(pushed.normal.x < Fraction(-99, 100));
        CHECK(pushed.point.x > Unit{2});
        CHECK(pushed.remainder.x > Unit{0});
        CHECK(walker.last.on_wall);
        CHECK(walker.last.wall_normal == pushed.normal);

        world.MoveAndSlide(walker.body, V(Unit{-4}, Unit{0}));
        REQUIRE(world.GetMoveHits().size() == 1);
        CHECK(world.GetMoveHits()[0].body == floor);
        CHECK(world.GetMoveHits()[0].normal.y > Fraction(99, 100));
    }

    TEST_CASE("an unknown body moves nothing") {
        World world = MakeWorld();
        MoveResult result = world.MoveAndSlide(42, V(Unit{1}, Unit{0}));
        CHECK(result.collisions == 0);
        CHECK(world.GetMoveHits().size() == 0);
        CHECK(result.velocity == V(Unit{1}, Unit{0}));
    }
}
