#include "doctest/doctest.h"
#include "gekko_algo.h"
#include "test_scenes.h"

#include <algorithm>
#include <cstring>
#include <ranges>
#include <stdexcept>
#include <vector>

using namespace GekkoPhysics;
using TestScenes::Fraction;

namespace {
const Unit DT = Unit{1} / Unit{60};
const Unit SLOP = Fraction(1, 100);
const Unit HALF = Fraction(1, 2);

Vec3 V(Unit x, Unit y, Unit z = Unit{0}) {
    return Vec3(x, y, z);
}

World MakeWorld(WorldType type = WorldType::World3D,
                Vec3 gravity = Vec3(Unit{0}, Unit{-10}, Unit{0})) {
    WorldDef def;
    def.type = type;
    def.gravity = gravity;
    return World(def);
}

World MakeWeightlessWorld(WorldType type = WorldType::World2D) {
    return MakeWorld(type, Vec3());
}

BodyId AddBody(World& world,
               BodyType type,
               Vec3 position,
               const ShapeDef& shape,
               Vec3 velocity = Vec3(),
               Unit mass = Unit{1}) {
    BodyDef def;
    def.type = type;
    def.position = position;
    def.velocity = velocity;
    def.mass = mass;
    BodyId id = world.CreateBody(def);
    world.AddShape(id, shape);
    return id;
}

BodyId AddFilteredBody(
    World& world, BodyType type, Vec3 position, const ShapeDef& shape, const ShapeGroupDef& group) {
    BodyDef def;
    def.type = type;
    def.position = position;
    BodyId id = world.CreateBody(def);
    world.AddGroupShape(world.AddShapeGroup(id, group), shape);
    return id;
}

ShapeGroupId FirstGroup(const World& world, BodyId body) {
    return *world.BodyGroups(body).begin();
}

ShapeId FirstShape(const World& world, BodyId body) {
    return *world.BodyShapes(body).begin();
}

BodyId AddFloor(World& world) {
    return AddBody(world,
                   BodyType::Static,
                   V(Unit{0}, Unit{-1}),
                   ShapeDef::Box(V(Unit{50}, Unit{1}, Unit{50})));
}

ShapeDef Ball() {
    return ShapeDef::Sphere(HALF);
}

ShapeDef Cube() {
    return ShapeDef::Box(V(HALF, HALF, HALF));
}

void Run(World& world, int ticks) {
    for (int i = 0; i < ticks; i++) {
        world.Step();
    }
}

struct RestingCrate {
    World world = MakeWorld();
    ShapeGroupId floor_group = INVALID_ID;
    BodyId crate = INVALID_ID;
    ShapeGroupId crate_group = INVALID_ID;

    RestingCrate() {
        floor_group = FirstGroup(world, AddFloor(world));
        crate = AddBody(world, BodyType::Dynamic, V(Unit{0}, HALF), Cube());
        crate_group = FirstGroup(world, crate);
        Run(world, 120);
    }

    void SetMask(ShapeGroupId id, uint32_t mask) {
        const ShapeGroup& group = world.GetShapeGroup(id);
        world.SetGroupFilter(id, group.layer, mask, group.is_trigger);
    }
};

std::vector<ShapeId> ShapesOf(const World& world, BodyId body) {
    ShapeList shapes = world.BodyShapes(body);
    return std::vector<ShapeId>(shapes.begin(), shapes.end());
}

uint64_t Key(ShapeId a, ShapeId b) {
    return (uint64_t(uint32_t(a)) << 32) | uint32_t(b);
}

bool InRange(const Vec3& v, int64_t limit) {
    Unit high{limit};
    Unit low{-limit};
    return v.x >= low && v.x <= high && v.y >= low && v.y <= high && v.z >= low && v.z <= high;
}

bool SameEvents(std::span<const ContactEvent> a, std::span<const ContactEvent> b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (uint32_t i = 0; i < a.size(); i++) {
        if (std::memcmp(&a[i], &b[i], sizeof(ContactEvent)) != 0) {
            return false;
        }
    }
    return true;
}

bool SameContacts(std::span<const Contact> a, std::span<const Contact> b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (uint32_t i = 0; i < a.size(); i++) {
        if (std::memcmp(&a[i], &b[i], sizeof(Contact)) != 0) {
            return false;
        }
    }
    return true;
}

void CheckResting(World& world, BodyId body, Unit rest_height) {
    const Body& state = world.GetBody(body);
    CHECK(state.position.y <= rest_height);
    CHECK(state.position.y >= rest_height - SLOP * 2);
    CHECK(abs(state.velocity.y) < Fraction(1, 2));
    CHECK(abs(state.position.x) < Fraction(1, 100));
    CHECK(abs(state.position.z) < Fraction(1, 100));
    for (const Contact& contact : world.GetContacts()) {
        if (contact.body_a == body || contact.body_b == body) {
            CHECK(contact.depth <= SLOP * 2);
        }
    }
}

void DropAndCheck(WorldType type, const ShapeDef& shape, Unit rest_height) {
    World world = MakeWorld(type);
    AddFloor(world);
    BodyId body = AddBody(world, BodyType::Dynamic, V(Unit{0}, rest_height + Unit{3}), shape);
    Run(world, 300);
    CheckResting(world, body, rest_height);
    CHECK(world.GetContacts().size() == 1);
}
} // namespace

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
