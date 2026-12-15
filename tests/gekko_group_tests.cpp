#include "doctest/doctest.h"
#include "test_scenes.h"

#include <algorithm>
#include <ranges>
#include <tuple>
#include <vector>

using namespace GekkoPhysics;
using TestScenes::Fraction;

namespace {
const Unit HALF = Fraction(1, 2);

Vec3 V(Unit x, Unit y, Unit z = Unit{0}) {
    return Vec3(x, y, z);
}

World MakeWorld(Vec3 gravity = Vec3(Unit{0}, Unit{-10}, Unit{0})) {
    return World({.gravity = gravity});
}

BodyId AddFloor(World& world) {
    BodyId floor = world.CreateBody({.type = BodyType::Static, .position = V(Unit{0}, Unit{-1})});
    world.AddShape(floor, ShapeDef::Box(V(Unit{50}, Unit{1}, Unit{50})));
    return floor;
}

void Run(World& world, int ticks) {
    for (int i = 0; i < ticks; i++) {
        world.Step();
    }
}

std::vector<ShapeId> Collect(auto range) {
    return std::vector<ShapeId>(range.begin(), range.end());
}

struct Dumbbell {
    World world = MakeWorld();
    BodyId floor = AddFloor(world);
    BodyId body = world.CreateBody({.position = V(Unit{0}, HALF)});
    ShapeGroupId left = world.AddShapeGroup(body);
    ShapeGroupId right = world.AddShapeGroup(body);
    ShapeId left_ball = world.AddGroupShape(left, ShapeDef::Sphere(HALF, V(Unit{-1}, Unit{0})));
    ShapeId right_ball = world.AddGroupShape(right, ShapeDef::Sphere(HALF, V(Unit{1}, Unit{0})));

    void Settle() {
        Run(world, 120);
        REQUIRE(world.GetBody(body).IsSleeping());
        REQUIRE(world.GetContacts().size() == 2);
    }
};

struct ContactShape {
    Vec3 point;
    Vec3 normal;
    Unit depth;

    auto Tie() const {
        return std::make_tuple(point.x.raw_value(),
                               point.y.raw_value(),
                               point.z.raw_value(),
                               normal.x.raw_value(),
                               normal.y.raw_value(),
                               normal.z.raw_value(),
                               depth.raw_value());
    }

    bool operator<(const ContactShape& other) const {
        return Tie() < other.Tie();
    }

    bool operator==(const ContactShape& other) const {
        return Tie() == other.Tie();
    }
};

bool LinksAreConsistent(const World& world) {
    const int limit = 10000;
    int visited = 0;
    for (BodyId body = 0; body < 1000; body++) {
        if (!world.IsValid(body)) {
            continue;
        }
        for (ShapeGroupId group : world.BodyGroups(body)) {
            if (world.GetShapeGroup(group).body != body || ++visited > limit) {
                return false;
            }
            for (ShapeId shape : world.GroupShapes(group)) {
                const Shape& state = world.GetShape(shape);
                if (state.group != group || state.body != body || ++visited > limit) {
                    return false;
                }
            }
        }
    }
    for (const Contact& contact : world.GetContacts()) {
        if (world.GetShape(contact.shape_a).group != contact.group_a ||
            world.GetShape(contact.shape_b).group != contact.group_b) {
            return false;
        }
    }
    return true;
}
} // namespace

TEST_SUITE("Shape groups") {
    TEST_CASE("a body lists its groups and shapes newest first") {
        World world;
        BodyId body = world.CreateBody();
        CHECK(std::ranges::empty(world.BodyGroups(body)));
        ShapeId a = world.AddShape(body, ShapeDef::Sphere(HALF));
        ShapeGroupId first = world.GetShape(a).group;
        ShapeGroupId second = world.AddShapeGroup(body, {.layer = 2});
        ShapeGroupId empty = world.AddShapeGroup(body);
        ShapeId b = world.AddGroupShape(second, ShapeDef::Sphere(HALF));
        ShapeId c = world.AddShape(body, ShapeDef::Sphere(HALF));
        ShapeGroupId third = world.AddShapeGroup(body);
        ShapeId d = world.AddGroupShape(third, ShapeDef::Sphere(HALF));

        CHECK(Collect(world.BodyGroups(body)) ==
              std::vector<ShapeGroupId>{third, empty, second, first});
        CHECK(world.GetShape(c).group == first);
        CHECK(Collect(world.GroupShapes(first)) == std::vector<ShapeId>{c, a});
        CHECK(Collect(world.GroupShapes(second)) == std::vector<ShapeId>{b});
        CHECK(std::ranges::empty(world.GroupShapes(empty)));
        CHECK(Collect(world.BodyShapes(body)) == std::vector<ShapeId>{d, b, c, a});
        CHECK(std::ranges::empty(world.GroupShapes(INVALID_ID)));
        CHECK(std::ranges::empty(world.BodyGroups(INVALID_ID)));
    }

    TEST_CASE("removing a group removes its shapes and unlinks it") {
        World world;
        BodyId body = world.CreateBody();
        ShapeGroupId a = world.AddShapeGroup(body);
        ShapeGroupId b = world.AddShapeGroup(body);
        ShapeGroupId c = world.AddShapeGroup(body);
        ShapeId in_b = world.AddGroupShape(b, ShapeDef::Sphere(HALF));
        ShapeId kept = world.AddGroupShape(c, ShapeDef::Sphere(HALF));
        world.AddGroupShape(b, ShapeDef::Sphere(HALF));

        world.RemoveShapeGroup(b);
        CHECK_FALSE(world.IsValidShapeGroup(b));
        CHECK_FALSE(world.IsValidShape(in_b));
        CHECK(Collect(world.BodyGroups(body)) == std::vector<ShapeGroupId>{c, a});
        CHECK(Collect(world.BodyShapes(body)) == std::vector<ShapeId>{kept});

        world.RemoveShapeGroup(c);
        world.RemoveShapeGroup(a);
        CHECK(std::ranges::empty(world.BodyGroups(body)));
        CHECK_NOTHROW(world.RemoveShapeGroup(a));
        CHECK_NOTHROW(world.RemoveShapeGroup(INVALID_ID));
        CHECK(world.AddGroupShape(a, ShapeDef::Sphere(HALF)) == INVALID_ID);
        CHECK(world.AddShapeGroup(INVALID_ID) == INVALID_ID);
        CHECK_THROWS(world.GetShapeGroup(a));
    }

    TEST_CASE("destroying a body removes its groups") {
        World world;
        BodyId body = world.CreateBody();
        ShapeGroupId group = world.AddShapeGroup(body);
        ShapeId shape = world.AddGroupShape(group, ShapeDef::Sphere(HALF));
        world.DestroyBody(body);
        CHECK_FALSE(world.IsValidShapeGroup(group));
        CHECK_FALSE(world.IsValidShape(shape));
    }

    TEST_CASE("removing a group ends its contacts and wakes the body") {
        Dumbbell scene;
        scene.Settle();
        scene.world.RemoveShapeGroup(scene.left);
        CHECK_FALSE(scene.world.GetBody(scene.body).IsSleeping());
        REQUIRE(scene.world.GetContacts().size() == 1);
        CHECK(scene.world.GetContacts()[0].group_b == scene.right);
        scene.world.Step();
        REQUIRE(scene.world.GetContactEnds().size() == 1);
        CHECK(scene.world.GetContactEnds()[0].group_b == scene.left);
        CHECK(scene.world.GetContactEnds()[0].shape_b == scene.left_ball);
    }

    TEST_CASE("a filter change applies to every shape of the group") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId body = world.CreateBody({.position = V(Unit{0}, HALF)});
        ShapeGroupId group = world.AddShapeGroup(body);
        world.AddGroupShape(group, ShapeDef::Sphere(HALF, V(Unit{-1}, Unit{0})));
        world.AddGroupShape(group, ShapeDef::Sphere(HALF, V(Unit{1}, Unit{0})));
        Run(world, 120);
        REQUIRE(world.GetBody(body).IsSleeping());
        REQUIRE(world.GetContacts().size() == 2);

        world.SetGroupFilter(group, 0, 0, false);
        CHECK_FALSE(world.GetBody(body).IsSleeping());
        CHECK(world.GetContacts().empty());
        world.Step();
        CHECK(world.GetContactEnds().size() == 2);
        Run(world, 30);
        CHECK(world.GetBody(body).position.y < Unit{0});
    }

    TEST_CASE("a trigger group senses while the solid group rests") {
        Dumbbell scene;
        scene.Settle();
        scene.world.SetGroupFilter(scene.left, 1, ALL_LAYERS, true);
        scene.world.Step();
        REQUIRE(scene.world.GetContactEnds().size() == 1);
        REQUIRE(scene.world.GetContactBegins().size() == 1);
        CHECK(scene.world.GetContactBegins()[0].is_trigger);
        CHECK(scene.world.GetContactBegins()[0].group_b == scene.left);
        Run(scene.world, 60);
        CHECK(scene.world.GetBody(scene.body).position.y > Unit{0});
    }

    TEST_CASE("a disabled group touches nothing and queries skip it") {
        Dumbbell scene;
        scene.Settle();
        scene.world.SetGroupEnabled(scene.left, false);
        CHECK_FALSE(scene.world.GetShapeGroup(scene.left).enabled);
        CHECK_FALSE(scene.world.GetBody(scene.body).IsSleeping());
        REQUIRE(scene.world.GetContacts().size() == 1);
        scene.world.Step();
        REQUIRE(scene.world.GetContactEnds().size() == 1);
        CHECK(scene.world.GetContactEnds()[0].shape_b == scene.left_ball);

        const Vec3 left = scene.world.GetBody(scene.body).position + V(Unit{-1}, Unit{0});
        RayHit hit;
        CHECK_FALSE(scene.world.RayCast(left + V(Unit{0}, Unit{3}), left, hit));
        CHECK(scene.world.OverlapShape(ShapeDef::Sphere(Fraction(1, 10)), left).empty());

        scene.world.SetGroupEnabled(scene.left, true);
        REQUIRE(scene.world.RayCast(left + V(Unit{0}, Unit{3}), left, hit));
        CHECK(hit.group == scene.left);
        CHECK(hit.shape == scene.left_ball);
        CHECK(hit.body == scene.body);
        scene.world.Step();
        CHECK(scene.world.GetContactBegins().size() == 1);
        CHECK(scene.world.GetContacts().size() == 2);
    }

    TEST_CASE("disabling a group with a body asleep on it wakes the body") {
        World world = MakeWorld();
        BodyId floor =
            world.CreateBody({.type = BodyType::Static, .position = V(Unit{0}, Unit{-1})});
        ShapeGroupId ground = world.AddShapeGroup(floor);
        world.AddGroupShape(ground, ShapeDef::Box(V(Unit{50}, Unit{1}, Unit{50})));
        BodyId crate = world.CreateBody({.position = V(Unit{0}, HALF)});
        world.AddShape(crate, ShapeDef::Box(V(HALF, HALF, HALF)));
        Run(world, 120);
        REQUIRE(world.GetBody(crate).IsSleeping());

        world.SetGroupEnabled(ground, false);
        CHECK_FALSE(world.GetBody(crate).IsSleeping());
        Run(world, 30);
        CHECK(world.GetBody(crate).position.y < Unit{0});
        world.SetGroupEnabled(ground, false);
        world.SetGroupEnabled(INVALID_ID, true);
    }

    TEST_CASE("the shapes of one body never touch each other") {
        World world = MakeWorld(Vec3());
        BodyId body = world.CreateBody();
        world.AddShape(body, ShapeDef::Sphere(HALF));
        ShapeGroupId other = world.AddShapeGroup(body);
        world.AddGroupShape(other, ShapeDef::Sphere(HALF));
        world.Step();
        CHECK(world.GetContacts().empty());
        CHECK(world.GetBody(body).position == Vec3());
    }

    TEST_CASE("compound bodies find the same contacts as separate bodies") {
        TestScenes::Rng rng{7};
        World compound = MakeWorld(Vec3());
        World separate = MakeWorld(Vec3());
        for (int i = 0; i < 40; i++) {
            Vec3 position =
                V(Unit{rng.Range(-4, 4)}, Unit{rng.Range(-4, 4)}, Unit{rng.Range(-4, 4)}) / Unit{2};
            BodyId body = compound.CreateBody(
                {.position = position, .rotation = Mat3::RotateY(rng.Range(0, 89))});
            TestScenes::AddCompoundShapes(compound, body, rng, i % 2 == 0);
        }
        for (ShapeId id = 0; compound.IsValidShape(id); id++) {
            const Shape& shape = compound.GetShape(id);
            const Body& owner = compound.GetBody(shape.body);
            ShapeDef def;
            def.type = shape.type;
            def.half_extents = shape.half_extents;
            def.radius = shape.radius;
            def.height = shape.height;
            def.rotation = owner.rotation * shape.rotation;
            BodyId part = separate.CreateBody(
                {.position = owner.rotation.TransformPoint(shape.center, owner.position)});
            REQUIRE(separate.AddShape(part, def) == id);
        }
        compound.Step();
        separate.Step();

        std::vector<ContactShape> expected;
        for (const Contact& contact : separate.GetContacts()) {
            if (compound.GetShape(contact.shape_a).body !=
                compound.GetShape(contact.shape_b).body) {
                expected.push_back({contact.point, contact.normal, contact.depth});
            }
        }
        std::vector<ContactShape> found;
        for (const Contact& contact : compound.GetContacts()) {
            CHECK(compound.GetShape(contact.shape_a).group == contact.group_a);
            CHECK(compound.GetShape(contact.shape_b).group == contact.group_b);
            found.push_back({contact.point, contact.normal, contact.depth});
        }
        std::sort(expected.begin(), expected.end());
        std::sort(found.begin(), found.end());
        CHECK(expected.size() > 20);
        CHECK(found == expected);
    }

    TEST_CASE("a compound pile settles inside its box") {
        TestScenes::Scene scene;
        TestScenes::Build(scene, TestScenes::SceneKind::Compound3D, 64);
        Run(scene.world, 600);
        int sleeping = 0;
        for (BodyId id : scene.bodies) {
            const Body& body = scene.world.GetBody(id);
            CHECK(body.position.y > Unit{0});
            CHECK(abs(body.position.x) < Unit{12});
            CHECK(abs(body.position.z) < Unit{12});
            sleeping += body.IsSleeping();
        }
        CHECK(sleeping > 32);
    }

    TEST_CASE("a character ignores its trigger and disabled groups") {
        World world = MakeWorld();
        AddFloor(world);
        BodyId wall = world.CreateBody({.type = BodyType::Static, .position = V(Unit{3}, Unit{1})});
        ShapeGroupId wall_group = world.AddShapeGroup(wall);
        world.AddGroupShape(wall_group, ShapeDef::Box(V(HALF, Unit{2}, Unit{2})));

        BodyId character =
            world.CreateBody({.type = BodyType::Kinematic, .position = V(Unit{0}, Unit{1})});
        world.AddShape(character, ShapeDef::Capsule(Fraction(2, 5), Unit{2}));
        ShapeGroupId sensor = world.AddShapeGroup(character, {.is_trigger = true});
        world.AddGroupShape(sensor, ShapeDef::Sphere(Unit{2}));
        ShapeGroupId hidden = world.AddShapeGroup(character, {.enabled = false});
        world.AddGroupShape(hidden, ShapeDef::Sphere(Unit{2}));

        for (int tick = 0; tick < 60; tick++) {
            world.MoveAndSlide(character, V(Unit{3}, Unit{0}));
        }
        Unit x = world.GetBody(character).position.x;
        CHECK(x > Unit{2});
        CHECK(x < Fraction(25, 10));
        REQUIRE_FALSE(world.GetMoveHits().empty());
        CHECK(world.GetMoveHits()[0].group == wall_group);
    }

    TEST_CASE("groups survive a save and load") {
        Dumbbell scene;
        ShapeGroupId sensor =
            scene.world.AddShapeGroup(scene.body, {.layer = 4, .mask = 6, .is_trigger = true});
        scene.world.AddGroupShape(sensor, ShapeDef::Sphere(Unit{1}));
        scene.world.SetGroupEnabled(scene.right, false);
        Run(scene.world, 10);
        std::vector<uint8_t> bytes = TestScenes::Save(scene.world);

        World copy;
        REQUIRE(copy.Load(bytes));
        CHECK(TestScenes::Save(copy) == bytes);
        const ShapeGroup& group = copy.GetShapeGroup(sensor);
        CHECK(group.body == scene.body);
        CHECK(group.layer == 4);
        CHECK(group.mask == 6);
        CHECK(group.is_trigger);
        CHECK_FALSE(copy.GetShapeGroup(scene.right).enabled);
        CHECK(Collect(copy.BodyGroups(scene.body)) == Collect(scene.world.BodyGroups(scene.body)));
        Run(copy, 30);
        Run(scene.world, 30);
        CHECK(copy.Checksum() == scene.world.Checksum());
    }

    TEST_CASE("saves with broken group links are refused") {
        TestScenes::Scene scene;
        TestScenes::Build(scene, TestScenes::SceneKind::Compound3D, 8);
        Run(scene.world, 20);
        std::vector<uint8_t> bytes = TestScenes::Save(scene.world);
        int refused = 0;
        for (size_t i = 1; i < bytes.size(); i++) {
            for (uint8_t value : {0, 1, 2, 3, 5, 9}) {
                if (bytes[i] == value) {
                    continue;
                }
                std::vector<uint8_t> corrupt = bytes;
                corrupt[i] = value;
                World world;
                if (!world.Load(corrupt)) {
                    refused++;
                    continue;
                }
                REQUIRE(LinksAreConsistent(world));
                CHECK_NOTHROW(Run(world, 2));
            }
        }
        CHECK(refused > 0);
    }

    TEST_CASE("compound worlds roll back to the same state") {
        TestScenes::Scene scene;
        TestScenes::Build(scene, TestScenes::SceneKind::Compound3D, 50);
        ShapeGroupId toggled = *scene.world.BodyGroups(scene.bodies[0]).begin();
        std::vector<std::vector<uint8_t>> history;
        auto step = [&](int tick) {
            if (tick % 40 == 20) {
                scene.world.SetGroupEnabled(toggled, tick % 80 != 20);
            }
            scene.world.Step();
        };
        std::vector<uint64_t> straight;
        for (int tick = 0; tick < 200; tick++) {
            history.push_back(TestScenes::Save(scene.world));
            step(tick);
            straight.push_back(scene.world.Checksum());
        }
        for (int start : {150, 63, 7}) {
            REQUIRE(scene.world.Load(history[start]));
            for (int tick = start; tick < 200; tick++) {
                step(tick);
                REQUIRE(scene.world.Checksum() == straight[tick]);
            }
        }
    }
}
