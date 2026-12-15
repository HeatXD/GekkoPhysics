#include "doctest/doctest.h"
#include "gekko_algo.h"

using namespace GekkoMath;
using namespace GekkoPhysics;

static Unit U(int v) {
    return Unit{v};
}
static Unit UF(int num, int den) {
    return Unit{num} / Unit{den};
} // e.g. UF(3,2) = 1.5

// ============================================================================
// Collision: Sphere vs OBB
// ============================================================================

TEST_SUITE("Collision: Sphere vs OBB") {
    TEST_CASE("sphere outside OBB face") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(U(5), U(0), U(0));
        s.radius = U(1);
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(!r.hit);
    }

    TEST_CASE("sphere touching OBB face") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(U(3), U(0), U(0));
        s.radius = U(1);
        // closest point on OBB = (2,0,0), dist = 1 = radius => just touching
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("sphere overlapping OBB face") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(U(2), U(0), U(0));
        s.radius = U(1);
        // closest on OBB = (2,0,0), dist = 0 but center exactly on face => inside?
        // lx = 2 = half_ext.x, so inside check: 2 <= 2 => inside
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("sphere center inside OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(5), U(5), U(5));
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(U(1), U(0), U(0));
        s.radius = U(1);
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        // inside: min pen axis is x (pen_x=4), y (pen_y=5), z (pen_z=5) => min is x with 4
        // depth = 4 + 1 = 5
        // normal points from sphere toward nearest OBB face (negative x direction)
        CHECK(r.depth == U(5));
        CHECK(r.normal.x == U(-1));
    }

    TEST_CASE("sphere outside OBB corner") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(1), U(1), U(1));
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(U(10), U(10), U(10));
        s.radius = U(1);
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(!r.hit);
    }

    TEST_CASE("rotated OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(3), U(1), U(1));
        box.rotation = Mat3::RotateY(90);
        // The box is 6 units long along world-Z, 2 along world-Y, 2 along world-X

        Sphere s;
        s.center = Vec3(U(0), U(0), U(4));
        s.radius = U(1);
        // OBB extends 3 along its local-X, which is world-Z
        // Closest point on OBB = (0,0,3), dist = 1 = radius => just touching
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("fractional half-extents") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(UF(3, 2), UF(3, 2), UF(3, 2)); // 1.5 each
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(U(2), U(0), U(0));
        s.radius = UF(1, 2); // r=0.5
        // closest on OBB = (1.5,0,0), dist = 0.5 = radius => just touching
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("fractional sphere inside OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Sphere s;
        s.center = Vec3(UF(1, 2), U(0), U(0));
        s.radius = UF(1, 4); // center 0.5, r=0.25
        // inside: pen_x = 2-0.5 = 1.5, pen_y = 2, pen_z = 2 => min is x with 1.5
        // depth = 1.5 + 0.25 = 1.75
        // normal points from sphere toward nearest OBB face (negative x direction)
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        CHECK(r.depth == UF(7, 4));
        CHECK(r.normal.x == U(-1));
    }

    TEST_CASE("sphere overlapping 30-deg-Z rotated OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(3), U(1), U(1));
        box.rotation = Mat3::RotateZ(30);
        // Box long axis tilted 30 deg from X toward Y

        Sphere s;
        s.center = Vec3(U(0), U(2), U(0));
        s.radius = U(1);
        // Closest on OBB ~0.55 away from sphere center (< radius 1)
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("sphere separated from 30-deg-Z rotated OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(3), U(1), U(1));
        box.rotation = Mat3::RotateZ(30);

        Sphere s;
        s.center = Vec3(U(0), U(4), U(0));
        s.radius = U(1);
        // OBB max Y extent ~2.37, sphere at y=4 with r=1 => gap > 0.6
        auto r = Algo::CollideSphereOBB(s, box);
        CHECK(!r.hit);
    }
}

// ============================================================================
// Collision: Capsule vs OBB
// ============================================================================

TEST_SUITE("Collision: Capsule vs OBB") {
    TEST_CASE("capsule parallel to OBB face - separated") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Capsule c;
        c.start = Vec3(U(-5), U(5), U(0));
        c.end = Vec3(U(5), U(5), U(0));
        c.radius = U(1);
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(!r.hit);
    }

    TEST_CASE("capsule parallel to OBB face - overlapping") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Capsule c;
        c.start = Vec3(U(-5), U(2), U(0));
        c.end = Vec3(U(5), U(2), U(0));
        c.radius = U(1);
        // closest on seg to OBB center is (0,2,0), closest on OBB = (0,2,0), dist = 0
        // sphere center on box surface => inside
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(r.hit);
    }

    TEST_CASE("capsule endpoint near OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(2), U(2));
        box.rotation = Mat3();

        Capsule c;
        c.start = Vec3(U(10), U(0), U(0));
        c.end = Vec3(U(3), U(0), U(0));
        c.radius = U(1);
        // closest point on seg to OBB center is (3,0,0), closest on OBB = (2,0,0), dist = 1 =
        // radius
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("capsule far from OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(1), U(1), U(1));
        box.rotation = Mat3();

        Capsule c;
        c.start = Vec3(U(10), U(10), U(10));
        c.end = Vec3(U(15), U(10), U(10));
        c.radius = U(1);
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(!r.hit);
    }

    TEST_CASE("rotated OBB with capsule") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(3), U(1), U(1));
        box.rotation = Mat3::RotateY(90);

        Capsule c;
        c.start = Vec3(U(0), U(0), U(5));
        c.end = Vec3(U(0), U(0), U(10));
        c.radius = U(1);
        // Box extends 3 along world-Z. Capsule starts at z=5. Closest on seg = (0,0,5).
        // Closest on OBB = (0,0,3). dist = 2, radius = 1 => separated
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(!r.hit);
    }

    TEST_CASE("fractional capsule radius near OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(1), U(1), U(1));
        box.rotation = Mat3();

        Capsule c;
        c.start = Vec3(U(-3), UF(5, 4), U(0));
        c.end = Vec3(U(3), UF(5, 4), U(0));
        c.radius = UF(1, 4);
        // closest on seg to box center = (0, 1.25, 0). closest on OBB = (0, 1, 0).
        // dist = 0.25 = radius => just touching
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("capsule overlapping 30-deg-Z rotated OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(1), U(1));
        box.rotation = Mat3::RotateZ(30);

        Capsule c;
        c.start = Vec3(U(-3), U(2), U(0));
        c.end = Vec3(U(3), U(2), U(0));
        c.radius = U(1);
        // Capsule runs horizontally at y=2. OBB tilted 30 deg extends ~1.87 along Y.
        // Closest OBB surface ~0.55 from capsule axis, well within radius 1.
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("capsule separated from 60-deg-Y rotated OBB") {
        OBB box;
        box.center = Vec3(U(0), U(0), U(0));
        box.half_extents = Vec3(U(2), U(1), U(1));
        box.rotation = Mat3::RotateY(60);

        Capsule c;
        c.start = Vec3(U(-3), U(0), U(4));
        c.end = Vec3(U(3), U(0), U(4));
        c.radius = U(1);
        // OBB max Z extent ~2.23, capsule at z=4 with r=1 => gap ~0.77
        auto r = Algo::CollideCapsuleOBB(c, box);
        CHECK(!r.hit);
    }
}
