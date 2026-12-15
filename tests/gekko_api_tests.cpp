#include "doctest/doctest.h"
#include "gekkophysics.h"

#include <algorithm>
#include <iterator>
#include <ranges>
#include <type_traits>
#include <vector>

using namespace GekkoPhysics;

static_assert(std::is_aggregate_v<WorldDef>);
static_assert(std::is_aggregate_v<BodyDef>);
static_assert(std::is_aggregate_v<ShapeDef>);
static_assert(std::is_aggregate_v<MoveDef>);
static_assert(std::is_aggregate_v<QueryFilter>);
static_assert(std::is_aggregate_v<ShapeGroupDef>);
static_assert(std::ranges::forward_range<ShapeList>);
static_assert(std::ranges::forward_range<GroupList>);

namespace {
const Unit HALF = Unit{1} / Unit{2};

World MakeScene() {
    World world({.dimensions = Dimensions::Two});
    BodyId floor = world.CreateBody({
        .type = BodyType::Static,
        .position = Vec3(Unit{0}, Unit{-1}, Unit{0}),
    });
    world.AddShape(floor, ShapeDef::Box(Vec3(Unit{50}, Unit{1}, Unit{1})));
    for (int i = 0; i < 20; i++) {
        BodyId crate =
            world.CreateBody({.position = Vec3(Unit{i * 3} / Unit{2}, Unit{2 + i}, Unit{0})});
        world.AddShape(crate, ShapeDef::Box(Vec3(HALF, HALF, HALF)));
    }
    return world;
}
} // namespace

TEST_SUITE("API") {
    TEST_CASE("defs take designated initializers and keep their defaults") {
        World world({.dimensions = Dimensions::Two, .solver_iterations = 4});
        CHECK(world.GetDef().dimensions == Dimensions::Two);
        CHECK(world.GetDef().solver_iterations == 4);
        CHECK(world.GetDef().gravity == Vec3(Unit{0}, Unit{-10}, Unit{0}));

        BodyId body = world.CreateBody({
            .type = BodyType::Kinematic,
            .position = Vec3(Unit{1}, Unit{2}, Unit{0}),
            .user_data = 7,
            .manual = true,
        });
        CHECK(world.GetBody(body).type == BodyType::Kinematic);
        CHECK(world.GetBody(body).position == Vec3(Unit{1}, Unit{2}, Unit{0}));
        CHECK(world.GetBody(body).user_data == 7);
        CHECK(world.GetBody(body).manual);
        CHECK(world.GetBody(body).can_sleep);

        ShapeGroupId group = world.AddShapeGroup(body, {.layer = 2, .is_trigger = true});
        CHECK(world.GetShapeGroup(group).layer == 2);
        CHECK(world.GetShapeGroup(group).mask == ALL_LAYERS);
        CHECK(world.GetShapeGroup(group).is_trigger);
        CHECK(world.GetShapeGroup(group).enabled);

        ShapeId shape = world.AddGroupShape(group,
                                            {
                                                .type = ShapeType::Sphere,
                                                .radius = HALF,
                                                .friction = Unit{1},
                                            });
        CHECK(world.GetShape(shape).radius == HALF);
        CHECK(world.GetShape(shape).friction == Unit{1});
        CHECK(world.GetShape(shape).group == group);

        MoveDef move{.snap_length = Unit{0}};
        CHECK(move.floor_max_angle == 45);
        QueryFilter filter{.mask = 2, .include_triggers = true};
        CHECK(filter.exclude_body == INVALID_ID);
    }

    TEST_CASE("a body lists its shapes newest first") {
        World world;
        BodyId body = world.CreateBody();
        CHECK(std::ranges::empty(world.BodyShapes(body)));
        ShapeId first = world.AddShape(body, ShapeDef::Sphere(HALF));
        ShapeId second = world.AddShape(body, ShapeDef::Box(Vec3(HALF, HALF, HALF)));
        ShapeId third = world.AddShape(body, ShapeDef::Capsule(HALF, Unit{2}));
        world.AddShape(world.CreateBody(), ShapeDef::Sphere(HALF));

        std::vector<ShapeId> shapes;
        for (ShapeId id : world.BodyShapes(body)) {
            shapes.push_back(id);
        }
        CHECK(shapes == std::vector<ShapeId>{third, second, first});

        world.RemoveShape(second);
        CHECK(std::ranges::distance(world.BodyShapes(body)) == 2);
        CHECK(std::ranges::empty(world.BodyShapes(INVALID_ID)));
        world.DestroyBody(body);
        CHECK(std::ranges::empty(world.BodyShapes(body)));
    }

    TEST_CASE("bodies are counted") {
        World world = MakeScene();
        CHECK(world.BodyCount() == 21);
        world.DestroyBody(0);
        CHECK(world.BodyCount() == 20);
    }

    TEST_CASE("contacts and events come as spans") {
        World world = MakeScene();
        size_t started = 0;
        for (int tick = 0; tick < 120; tick++) {
            world.Step();
            started += world.GetContactBegins().size();
            for (const ContactEvent& event : world.GetContactEnds()) {
                CHECK_FALSE(event.is_trigger);
            }
        }
        CHECK(started > 0);
        CHECK_FALSE(world.GetContacts().empty());
    }

    TEST_CASE("loading a save resimulates the same ticks") {
        World world = MakeScene();
        for (int tick = 0; tick < 30; tick++) {
            world.Step();
        }
        std::span<const uint8_t> save = world.Save();
        std::vector<uint8_t> saved(save.begin(), save.end());
        CHECK(world.Checksum() != 0);
        CHECK(std::ranges::equal(world.Save(), saved));

        std::vector<uint64_t> first;
        for (int tick = 0; tick < 60; tick++) {
            world.Step();
            first.push_back(world.Checksum());
        }
        REQUIRE(world.Load(saved));
        for (int tick = 0; tick < 60; tick++) {
            world.Step();
            REQUIRE(world.Checksum() == first[tick]);
        }
        CHECK_FALSE(world.Load(std::span(saved).first(3)));
        CHECK_FALSE(world.Load({}));
    }

    TEST_CASE("two worlds built the same stay the same") {
        World a = MakeScene();
        World b = MakeScene();
        for (int tick = 0; tick < 240; tick++) {
            a.Step();
            b.Step();
            REQUIRE(a.Checksum() == b.Checksum());
        }
    }
}
