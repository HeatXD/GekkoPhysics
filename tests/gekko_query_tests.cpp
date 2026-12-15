#include "doctest/doctest.h"
#include "gekko_algo.h"
#include "test_scenes.h"

#include <vector>

using namespace GekkoPhysics;

namespace {
Unit U(int value) {
    return Unit{value};
}

Unit F(int numerator, int denominator) {
    return Unit{numerator} / Unit{denominator};
}

Vec3 V(Unit x, Unit y, Unit z) {
    return Vec3(x, y, z);
}

bool Near(Unit a, Unit b, Unit tolerance = F(1, 1000)) {
    return GekkoMath::abs(a - b) <= tolerance;
}

bool Near(const Vec3& a, const Vec3& b, Unit tolerance = F(1, 1000)) {
    return Near(a.x, b.x, tolerance) && Near(a.y, b.y, tolerance) && Near(a.z, b.z, tolerance);
}

BodyId AddStatic(World& world,
                 const Vec3& position,
                 const ShapeDef& shape,
                 Mat3 rotation = Mat3(),
                 const ShapeGroupDef& group = {}) {
    BodyDef def;
    def.type = BodyType::Static;
    def.position = position;
    def.rotation = rotation;
    BodyId body = world.CreateBody(def);
    world.AddGroupShape(world.AddShapeGroup(body, group), shape);
    return body;
}

ShapeId FirstShape(const World& world, BodyId body) {
    return *world.BodyShapes(body).begin();
}

const Unit HALF = F(1, 2);
} // namespace

TEST_SUITE("Ray casts against single shapes") {
    TEST_CASE("sphere hit, misses and inside start") {
        Sphere sphere;
        sphere.center = V(U(0), U(0), U(0));
        sphere.radius = U(1);

        RayCastResult hit =
            Algo::RayCastSphere(V(U(-10), U(0), U(0)), V(U(10), U(0), U(0)), sphere);
        CHECK(hit.hit);
        CHECK(Near(hit.fraction, F(9, 20)));
        CHECK(Near(hit.point, V(U(-1), U(0), U(0))));
        CHECK(Near(hit.normal, V(U(-1), U(0), U(0))));

        RayCastResult grazing =
            Algo::RayCastSphere(V(U(-10), HALF, U(0)), V(U(10), HALF, U(0)), sphere);
        CHECK(grazing.hit);
        CHECK(Near(grazing.point, V(Unit{0} - sqrt(F(3, 4)), HALF, U(0))));
        CHECK(Near(grazing.normal, V(Unit{0} - sqrt(F(3, 4)), HALF, U(0))));

        CHECK(!Algo::RayCastSphere(V(U(-10), U(2), U(0)), V(U(10), U(2), U(0)), sphere).hit);
        CHECK(!Algo::RayCastSphere(V(U(5), U(0), U(0)), V(U(10), U(0), U(0)), sphere).hit);
        CHECK(!Algo::RayCastSphere(V(U(-10), U(0), U(0)), V(U(-2), U(0), U(0)), sphere).hit);

        RayCastResult inside =
            Algo::RayCastSphere(V(HALF, U(0), U(0)), V(HALF, U(10), U(0)), sphere);
        CHECK(inside.hit);
        CHECK(inside.fraction == U(0));
        CHECK(inside.point == V(HALF, U(0), U(0)));
        CHECK(inside.normal == V(U(0), U(-1), U(0)));

        RayCastResult still = Algo::RayCastSphere(V(U(0), U(0), U(0)), V(U(0), U(0), U(0)), sphere);
        CHECK(still.hit);
        CHECK(still.normal == Vec3());
        CHECK(!Algo::RayCastSphere(V(U(3), U(0), U(0)), V(U(3), U(0), U(0)), sphere).hit);
    }

    TEST_CASE("box faces, rotation and inside start") {
        OBB box;
        box.center = V(U(0), U(0), U(0));
        box.half_extents = V(U(1), U(2), U(3));

        RayCastResult side = Algo::RayCastOBB(V(U(-10), U(1), U(2)), V(U(10), U(1), U(2)), box);
        CHECK(side.hit);
        CHECK(Near(side.fraction, F(9, 20)));
        CHECK(Near(side.point, V(U(-1), U(1), U(2))));
        CHECK(side.normal == V(U(-1), U(0), U(0)));

        RayCastResult top = Algo::RayCastOBB(V(U(0), U(10), U(0)), V(U(0), U(-10), U(0)), box);
        CHECK(top.hit);
        CHECK(Near(top.point, V(U(0), U(2), U(0))));
        CHECK(top.normal == V(U(0), U(1), U(0)));

        CHECK(!Algo::RayCastOBB(V(U(-10), U(3), U(0)), V(U(10), U(3), U(0)), box).hit);
        CHECK(!Algo::RayCastOBB(V(U(-10), U(0), U(0)), V(U(-2), U(0), U(0)), box).hit);
        CHECK(!Algo::RayCastOBB(V(U(10), U(0), U(0)), V(U(20), U(0), U(0)), box).hit);

        RayCastResult inside = Algo::RayCastOBB(V(U(0), U(0), U(0)), V(U(0), U(0), U(10)), box);
        CHECK(inside.hit);
        CHECK(inside.fraction == U(0));
        CHECK(inside.normal == V(U(0), U(0), U(-1)));
    }

    TEST_CASE("box rotated 45 degrees") {
        OBB box;
        box.center = V(U(0), U(0), U(0));
        box.half_extents = V(U(1), U(1), U(1));
        box.rotation = Mat3::RotateY(45);

        RayCastResult corner =
            Algo::RayCastOBB(V(U(-10), U(0), F(13, 10)), V(U(10), U(0), F(13, 10)), box);
        CHECK(corner.hit);
        CHECK(Near(corner.point.x, F(13, 10) - sqrt(U(2)), F(1, 100)));
        CHECK(!Algo::RayCastOBB(V(U(-10), U(0), F(15, 10)), V(U(10), U(0), F(15, 10)), box).hit);

        Vec3 forward = box.rotation.cols[2];
        RayCastResult face = Algo::RayCastOBB(forward * U(-10), forward * U(10), box);
        CHECK(face.hit);
        CHECK(Near(face.fraction, F(9, 20)));
        CHECK(face.normal == Vec3() - forward);
        CHECK(Near(face.point, Vec3() - forward, F(1, 100)));
    }

    TEST_CASE("capsule side, caps, axis and inside start") {
        Capsule capsule;
        capsule.start = V(U(0), U(-1), U(0));
        capsule.end = V(U(0), U(1), U(0));
        capsule.radius = HALF;

        RayCastResult side =
            Algo::RayCastCapsule(V(U(-10), U(0), U(0)), V(U(10), U(0), U(0)), capsule);
        CHECK(side.hit);
        CHECK(Near(side.point, V(Unit{0} - HALF, U(0), U(0))));
        CHECK(Near(side.normal, V(U(-1), U(0), U(0))));

        RayCastResult cap =
            Algo::RayCastCapsule(V(U(-10), F(13, 10), U(0)), V(U(10), F(13, 10), U(0)), capsule);
        CHECK(cap.hit);
        CHECK(Near(cap.point, V(F(-2, 5), F(13, 10), U(0))));
        CHECK(Near(cap.normal, V(F(-4, 5), F(3, 5), U(0))));

        RayCastResult along =
            Algo::RayCastCapsule(V(U(0), U(10), U(0)), V(U(0), U(-10), U(0)), capsule);
        CHECK(along.hit);
        CHECK(Near(along.fraction, F(17, 40)));
        CHECK(Near(along.normal, V(U(0), U(1), U(0))));

        CHECK(!Algo::RayCastCapsule(V(U(-10), F(16, 10), U(0)), V(U(10), F(16, 10), U(0)), capsule)
                   .hit);
        CHECK(!Algo::RayCastCapsule(V(U(-10), U(0), U(1)), V(U(10), U(0), U(1)), capsule).hit);

        RayCastResult inside =
            Algo::RayCastCapsule(V(U(0), U(1), U(0)), V(U(10), U(1), U(0)), capsule);
        CHECK(inside.hit);
        CHECK(inside.fraction == U(0));
        CHECK(inside.normal == V(U(-1), U(0), U(0)));
    }

    TEST_CASE("tilted capsule") {
        Capsule capsule;
        capsule.start = V(U(-2), U(0), U(0));
        capsule.end = V(U(2), U(0), U(0));
        capsule.radius = HALF;

        RayCastResult down =
            Algo::RayCastCapsule(V(F(9, 10), U(5), U(0)), V(F(9, 10), U(-5), U(0)), capsule);
        CHECK(down.hit);
        CHECK(Near(down.point, V(F(9, 10), HALF, U(0))));
        CHECK(Near(down.normal, V(U(0), U(1), U(0))));
        CHECK(!Algo::RayCastCapsule(V(U(3), U(5), U(0)), V(U(3), U(-5), U(0)), capsule).hit);
    }
}

TEST_SUITE("World ray casts") {
    TEST_CASE("closest hit among many and its body") {
        World world;
        std::vector<BodyId> bodies;
        for (int i = 10; i >= 1; i--) {
            bodies.push_back(AddStatic(world, V(U(i * 5), U(0), U(0)), ShapeDef::Sphere(U(1))));
        }
        RayHit hit;
        REQUIRE(world.RayCast(V(U(0), U(0), U(0)), V(U(100), U(0), U(0)), hit));
        CHECK(hit.body == bodies.back());
        CHECK(world.GetShape(hit.shape).body == hit.body);
        CHECK(Near(hit.point, V(U(4), U(0), U(0))));
        CHECK(Near(hit.fraction, F(4, 100)));

        REQUIRE(world.RayCast(V(U(100), U(0), U(0)), V(U(0), U(0), U(0)), hit));
        CHECK(hit.body == bodies.front());
        CHECK(Near(hit.point, V(U(51), U(0), U(0))));
        CHECK(Near(hit.normal, V(U(1), U(0), U(0))));

        CHECK(!world.RayCast(V(U(0), U(5), U(0)), V(U(100), U(5), U(0)), hit));
        CHECK(hit.body == INVALID_ID);
        CHECK(hit.shape == INVALID_ID);
    }

    TEST_CASE("mixed shapes on rotated bodies") {
        World world;
        AddStatic(
            world, V(U(5), U(0), U(0)), ShapeDef::Box(V(U(1), U(1), U(1))), Mat3::RotateY(45));
        BodyId capsule = AddStatic(
            world, V(U(2), U(0), U(0)), ShapeDef::Capsule(HALF, U(4), Vec3(), Mat3::RotateX(90)));
        RayHit hit;
        REQUIRE(world.RayCast(V(U(0), U(0), U(0)), V(U(10), U(0), U(0)), hit));
        CHECK(hit.body == capsule);
        CHECK(Near(hit.point, V(F(3, 2), U(0), U(0))));

        REQUIRE(world.RayCast(V(U(0), F(3, 4), U(0)), V(U(10), F(3, 4), U(0)), hit));
        CHECK(hit.body != capsule);
        CHECK(Near(hit.point, V(U(5) - sqrt(U(2)), F(3, 4), U(0)), F(1, 100)));
    }

    TEST_CASE("ties go to the lowest shape id whatever the storage order") {
        World world;
        BodyId first = AddStatic(world, V(U(5), U(0), U(0)), ShapeDef::Sphere(U(1)));
        BodyId second = AddStatic(world, V(U(5), U(0), U(0)), ShapeDef::Sphere(U(1)));
        BodyId third = AddStatic(world, V(U(5), U(0), U(0)), ShapeDef::Sphere(U(1)));
        ShapeId first_shape = FirstShape(world, first);
        ShapeId third_shape = FirstShape(world, third);
        world.RemoveShape(first_shape);

        RayHit hit;
        REQUIRE(world.RayCast(V(U(0), U(0), U(0)), V(U(10), U(0), U(0)), hit));
        CHECK(hit.body == second);
        CHECK(hit.shape == FirstShape(world, second));

        ShapeId again = world.AddShape(first, ShapeDef::Sphere(U(1)));
        CHECK(again == first_shape);
        REQUIRE(world.RayCast(V(U(0), U(0), U(0)), V(U(10), U(0), U(0)), hit));
        CHECK(hit.shape == again);
        CHECK(hit.shape < third_shape);
    }

    TEST_CASE("filters by layer, trigger and excluded body") {
        World world;
        BodyId own = AddStatic(world, V(U(0), U(0), U(0)), ShapeDef::Sphere(U(1)));
        BodyId sensor = AddStatic(
            world, V(U(5), U(0), U(0)), ShapeDef::Sphere(U(1)), Mat3(), {.is_trigger = true});
        BodyId wall =
            AddStatic(world, V(U(10), U(0), U(0)), ShapeDef::Sphere(U(1)), Mat3(), {.layer = 2});
        BodyId far = AddStatic(world, V(U(15), U(0), U(0)), ShapeDef::Sphere(U(1)));

        const Vec3 from = V(U(0), U(0), U(0));
        const Vec3 to = V(U(20), U(0), U(0));
        RayHit hit;
        REQUIRE(world.RayCast(from, to, hit));
        CHECK(hit.body == own);
        CHECK(hit.fraction == U(0));

        QueryFilter filter;
        filter.exclude_body = own;
        REQUIRE(world.RayCast(from, to, hit, filter));
        CHECK(hit.body == wall);

        filter.include_triggers = true;
        REQUIRE(world.RayCast(from, to, hit, filter));
        CHECK(hit.body == sensor);

        filter.include_triggers = false;
        filter.mask = 1;
        REQUIRE(world.RayCast(from, to, hit, filter));
        CHECK(hit.body == far);

        filter.mask = 4;
        CHECK(!world.RayCast(from, to, hit, filter));
    }

    TEST_CASE("queries see bodies moved since the last step") {
        World world;
        BodyId body = AddStatic(world, V(U(5), U(0), U(0)), ShapeDef::Sphere(U(1)));
        world.Step();
        world.GetBody(body).position = V(U(5), U(10), U(0));
        RayHit hit;
        CHECK(!world.RayCast(V(U(0), U(0), U(0)), V(U(10), U(0), U(0)), hit));
        CHECK(world.RayCast(V(U(0), U(10), U(0)), V(U(10), U(10), U(0)), hit));
    }

    TEST_CASE("two dimensional worlds cast in the plane") {
        WorldDef def;
        def.dimensions = Dimensions::Two;
        World world(def);
        BodyId box = AddStatic(
            world, V(U(5), U(0), U(0)), ShapeDef::Box(V(U(1), U(1), U(1))), Mat3::RotateZ(45));
        RayHit hit;
        REQUIRE(world.RayCast(V(U(0), U(0), U(7)), V(U(10), U(0), U(-7)), hit));
        CHECK(hit.body == box);
        CHECK(hit.point.z == U(0));
        CHECK(hit.normal.z == U(0));
        CHECK(Near(hit.point, V(U(5) - sqrt(U(2)), U(0), U(0)), F(1, 100)));
    }

    TEST_CASE("coordinates near the world limits") {
        World world;
        const Unit edge{MAX_COORDINATE};
        BodyId sphere = AddStatic(world, V(edge - U(4), edge - U(3), U(0)), ShapeDef::Sphere(U(1)));
        BodyId box = AddStatic(
            world, V(U(0) - edge, U(0) - edge, U(0) - edge), ShapeDef::Box(V(U(2), U(2), U(2))));
        BodyId capsule = AddStatic(world, V(U(0), edge, U(0)), ShapeDef::Capsule(F(1, 16), HALF));

        RayHit hit;
        REQUIRE(world.RayCast(V(U(0) - edge, edge - U(3), U(0)), V(edge, edge - U(3), U(0)), hit));
        CHECK(hit.body == sphere);
        CHECK(Near(hit.point, V(edge - U(5), edge - U(3), U(0)), F(1, 100)));
        CHECK(Near(hit.normal, V(U(-1), U(0), U(0)), F(1, 100)));

        REQUIRE(world.RayCast(V(edge, edge, edge), V(U(0) - edge, U(0) - edge, U(0) - edge), hit));
        CHECK(hit.body == box);
        CHECK(Near(hit.point.x, U(2) - edge, F(1, 100)));
        CHECK(Near(hit.fraction, U(1), F(1, 1 << 14)));

        REQUIRE(
            world.RayCast(V(U(-(1 << 30)), edge + U(10), U(0)), V(edge * U(4), edge, U(0)), hit));
        CHECK(hit.body == capsule);

        REQUIRE(world.RayCast(
            V(U(-7) * edge, edge - F(1, 32), U(0)), V(U(7) * edge, edge - F(1, 32), U(0)), hit));
        CHECK(hit.body == capsule);
        CHECK(Near(hit.point.x, F(-1, 16), F(1, 100)));
    }
}

TEST_SUITE("World overlap queries") {
    TEST_CASE("every overlapping shape sorted by id") {
        World world;
        BodyId a = AddStatic(world, V(U(0), U(0), U(0)), ShapeDef::Sphere(U(1)));
        BodyId b = AddStatic(world, V(U(2), U(0), U(0)), ShapeDef::Box(V(HALF, HALF, HALF)));
        BodyId c = AddStatic(world, V(U(-2), U(0), U(0)), ShapeDef::Capsule(HALF, U(3)));
        AddStatic(world, V(U(10), U(0), U(0)), ShapeDef::Sphere(U(1)));
        world.RemoveShape(FirstShape(world, a));
        ShapeId readded = world.AddShape(a, ShapeDef::Sphere(U(1)));

        std::span<const ShapeId> results = world.OverlapShape(ShapeDef::Sphere(U(2)), Vec3());
        REQUIRE(results.size() == 3);
        CHECK(results[0] == readded);
        CHECK(results[1] == FirstShape(world, b));
        CHECK(results[2] == FirstShape(world, c));

        CHECK(world.OverlapShape(ShapeDef::Sphere(U(2)), V(U(10), U(0), U(0))).size() == 1);
        CHECK(world.OverlapShape(ShapeDef::Sphere(HALF), V(U(5), U(0), U(0))).empty());
    }

    TEST_CASE("rotated query boxes and filters") {
        World world;
        AddStatic(world, V(U(0), U(0), U(0)), ShapeDef::Box(V(HALF, HALF, HALF)));
        BodyId sensor = AddStatic(world,
                                  V(U(2), U(0), U(0)),
                                  ShapeDef::Sphere(HALF),
                                  Mat3(),
                                  {.layer = 2, .is_trigger = true});

        ShapeDef bar = ShapeDef::Box(V(U(2), F(1, 10), F(1, 10)));
        CHECK(world.OverlapShape(bar, V(U(1), U(1), U(0))).empty());
        CHECK(world.OverlapShape(bar, V(U(1), U(1), U(0)), Mat3::RotateZ(45)).size() == 1);

        QueryFilter filter{.include_triggers = true};
        CHECK(world.OverlapShape(bar, V(U(1), U(0), U(0)), Mat3(), filter).size() == 2);
        filter.mask = 2;
        std::span<const ShapeId> results = world.OverlapShape(bar, V(U(1), U(0), U(0)), {}, filter);
        REQUIRE(results.size() == 1);
        CHECK(results[0] == FirstShape(world, sensor));
        filter.exclude_body = sensor;
        CHECK(world.OverlapShape(bar, V(U(1), U(0), U(0)), Mat3(), filter).empty());
    }
}

TEST_SUITE("World shape casts") {
    TEST_CASE("sphere swept into a box") {
        World world;
        BodyId box = AddStatic(world, Vec3(), ShapeDef::Box(V(U(1), U(1), U(1))));
        RayHit hit;
        REQUIRE(world.ShapeCast(
            ShapeDef::Sphere(HALF), Mat3(), V(U(-10), U(0), U(0)), V(U(10), U(0), U(0)), hit));
        CHECK(hit.body == box);
        CHECK(Near(hit.fraction, F(17, 40)));
        CHECK(Near(hit.normal, V(U(-1), U(0), U(0)), F(1, 100)));
        CHECK(Near(hit.point.x, U(-1), F(1, 100)));

        CHECK(!world.ShapeCast(
            ShapeDef::Sphere(HALF), Mat3(), V(U(-10), U(2), U(0)), V(U(10), U(2), U(0)), hit));
        CHECK(!world.ShapeCast(
            ShapeDef::Sphere(HALF), Mat3(), V(U(-10), U(0), U(0)), V(U(-5), U(0), U(0)), hit));
    }

    TEST_CASE("starting in contact hits at fraction zero") {
        World world;
        AddStatic(world, Vec3(), ShapeDef::Sphere(U(1)));
        RayHit hit;
        REQUIRE(world.ShapeCast(
            ShapeDef::Sphere(U(1)), Mat3(), V(U(1), U(0), U(0)), V(U(10), U(0), U(0)), hit));
        CHECK(hit.fraction == U(0));
    }

    TEST_CASE("capsule dropped onto rotated ground and box onto spheres") {
        World world;
        BodyId ground = AddStatic(world, Vec3(), ShapeDef::Box(V(U(10), U(1), U(10))));
        RayHit hit;
        REQUIRE(world.ShapeCast(ShapeDef::Capsule(HALF, U(2)),
                                Mat3(),
                                V(U(0), U(10), U(0)),
                                V(U(0), U(-10), U(0)),
                                hit));
        CHECK(hit.body == ground);
        CHECK(Near(hit.fraction, F(8, 20)));
        CHECK(Near(hit.normal, V(U(0), U(1), U(0)), F(1, 100)));

        REQUIRE(world.ShapeCast(ShapeDef::Capsule(HALF, U(2)),
                                Mat3::RotateZ(90),
                                V(U(0), U(10), U(0)),
                                V(U(0), U(-10), U(0)),
                                hit));
        CHECK(Near(hit.fraction, F(17, 40)));

        BodyId near = AddStatic(world, V(U(3), U(3), U(0)), ShapeDef::Sphere(U(1)));
        BodyId upper = AddStatic(world, V(U(3), U(6), U(0)), ShapeDef::Sphere(U(1)));
        REQUIRE(world.ShapeCast(ShapeDef::Box(V(HALF, HALF, HALF)),
                                Mat3(),
                                V(U(3), U(-5), U(5)),
                                V(U(3), U(10), U(0)),
                                hit));
        CHECK(hit.body == ground);
        REQUIRE(world.ShapeCast(ShapeDef::Box(V(HALF, HALF, HALF)),
                                Mat3(),
                                V(U(3), U(10), U(0)),
                                V(U(3), U(-5), U(0)),
                                hit));
        CHECK(hit.body == upper);
        CHECK(hit.body != near);
        CHECK(Near(hit.point.y, U(7), F(1, 100)));
    }

    TEST_CASE("fast thin casts do not tunnel through thin walls") {
        World world;
        BodyId wall = AddStatic(world, V(U(0), U(0), U(0)), ShapeDef::Box(V(F(1, 20), U(5), U(5))));
        RayHit hit;
        REQUIRE(world.ShapeCast(ShapeDef::Sphere(F(1, 20)),
                                Mat3(),
                                V(U(-500), U(0), U(0)),
                                V(U(500), U(0), U(0)),
                                hit));
        CHECK(hit.body == wall);
        CHECK(Near(hit.fraction, F(4999, 10000), F(1, 10000)));
    }

    TEST_CASE("filters and two dimensional casts") {
        WorldDef def;
        def.dimensions = Dimensions::Two;
        World world(def);
        BodyId first = AddStatic(
            world, V(U(5), U(0), U(0)), ShapeDef::Box(V(U(1), U(1), U(1))), Mat3::RotateZ(45));
        BodyId second = AddStatic(world, V(U(10), U(0), U(0)), ShapeDef::Box(V(U(1), U(1), U(1))));
        RayHit hit;
        REQUIRE(world.ShapeCast(ShapeDef::Box(V(HALF, HALF, HALF)),
                                Mat3(),
                                V(U(0), U(0), U(3)),
                                V(U(20), U(0), U(3)),
                                hit));
        CHECK(hit.body == first);
        CHECK(hit.normal.z == U(0));
        CHECK(Near(hit.fraction, (U(5) - sqrt(U(2)) - HALF) / U(20), F(1, 100)));

        QueryFilter filter;
        filter.exclude_body = first;
        REQUIRE(world.ShapeCast(ShapeDef::Box(V(HALF, HALF, HALF)),
                                Mat3(),
                                V(U(0), U(0), U(0)),
                                V(U(20), U(0), U(0)),
                                hit,
                                filter));
        CHECK(hit.body == second);
        CHECK(Near(hit.fraction, F(17, 40)));
        filter.mask = 0;
        CHECK(!world.ShapeCast(ShapeDef::Box(V(HALF, HALF, HALF)),
                               Mat3(),
                               V(U(0), U(0), U(0)),
                               V(U(20), U(0), U(0)),
                               hit,
                               filter));
    }
}

TEST_SUITE("Query determinism") {
    struct Recorded {
        std::vector<int64_t> values;

        void Add(bool found, const RayHit& hit) {
            values.insert(values.end(),
                          {int64_t(found),
                           hit.body,
                           hit.shape,
                           hit.fraction.raw_value(),
                           hit.point.x.raw_value(),
                           hit.point.y.raw_value(),
                           hit.point.z.raw_value(),
                           hit.normal.x.raw_value(),
                           hit.normal.y.raw_value(),
                           hit.normal.z.raw_value()});
        }
    };

    Recorded Query(World & world, uint32_t seed) {
        using namespace TestScenes;
        Rng rng{seed};
        Recorded recorded;
        for (int i = 0; i < 100; i++) {
            Vec3 from(U(rng.Range(-15, 15)), U(rng.Range(0, 30)), U(rng.Range(-15, 15)));
            Vec3 to(U(rng.Range(-15, 15)), U(rng.Range(0, 30)), U(rng.Range(-15, 15)));
            RayHit hit;
            bool found = world.RayCast(from, to, hit);
            recorded.Add(found, hit);
            found = world.ShapeCast(ShapeDef::Sphere(F(1, 3)), Mat3(), from, to, hit);
            recorded.Add(found, hit);
            std::span<const ShapeId> overlaps =
                world.OverlapShape(ShapeDef::Box(V(U(1), U(2), U(1))), from, Mat3::RotateY(30));
            recorded.values.push_back(int64_t(overlaps.size()));
            for (ShapeId id : overlaps) {
                recorded.values.push_back(id);
            }
        }
        return recorded;
    }

    TEST_CASE("same answers after save and load and in a rebuilt world") {
        using namespace TestScenes;
        Scene scene;
        Build(scene, SceneKind::Mixed3D, 100);
        for (int tick = 0; tick < 30; tick++) {
            scene.world.Step();
        }
        std::vector<uint8_t> state = Save(scene.world);
        Recorded before = Query(scene.world, 7);
        CHECK(before.values.size() > 0);

        for (int tick = 0; tick < 30; tick++) {
            scene.world.Step();
        }
        Load(scene.world, state);
        CHECK(Query(scene.world, 7).values == before.values);

        Scene rebuilt;
        Build(rebuilt, SceneKind::Mixed3D, 100);
        Load(rebuilt.world, state);
        CHECK(Query(rebuilt.world, 7).values == before.values);
    }
}
