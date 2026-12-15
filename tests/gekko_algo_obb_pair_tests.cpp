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
// Collision: OBB vs OBB
// ============================================================================

TEST_SUITE("Collision: OBB vs OBB") {
    TEST_CASE("separated along one axis") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(5), U(0), U(0));
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3();

        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("face-to-face overlap") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(2), U(2), U(2));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(3), U(0), U(0));
        b.half_extents = Vec3(U(2), U(2), U(2));
        b.rotation = Mat3();

        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
        CHECK(r.normal.x == U(1));
    }

    TEST_CASE("just touching") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(2), U(0), U(0));
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3();

        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("identical OBBs - full overlap") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(2), U(3), U(4));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(0), U(0));
        b.half_extents = Vec3(U(2), U(3), U(4));
        b.rotation = Mat3();

        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        // depth = 2*min_half_extent = 4 (along x)
        CHECK(r.depth == U(4));
    }

    TEST_CASE("separated along Y") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(10), U(0));
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3();

        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("overlap along Y") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(2), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(3), U(0));
        b.half_extents = Vec3(U(1), U(2), U(1));
        b.rotation = Mat3();

        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
        CHECK(r.normal.y == U(1));
    }

    TEST_CASE("fractional half-extents - separated") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(UF(3, 4), UF(3, 4), UF(3, 4)); // 0.75
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(2), U(0), U(0));
        b.half_extents = Vec3(UF(3, 4), UF(3, 4), UF(3, 4)); // 0.75
        b.rotation = Mat3();

        // proj_a + proj_b = 0.75 + 0.75 = 1.5, dist = 2 => separated
        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("fractional half-extents - overlapping") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(UF(3, 2), UF(1, 2), UF(1, 2)); // 1.5, 0.5, 0.5
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(2), U(0), U(0));
        b.half_extents = Vec3(UF(3, 2), UF(1, 2), UF(1, 2)); // 1.5, 0.5, 0.5
        b.rotation = Mat3();

        // along x: 1.5 + 1.5 - 2 = 1
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
        CHECK(r.normal.x == U(1));
    }

    TEST_CASE("one OBB rotated 90 deg around Z - overlapping") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(4), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(3), U(0));
        b.half_extents = Vec3(U(4), U(1), U(1));
        b.rotation = Mat3::RotateZ(90);
        // b extends 4 along world-Y from center y=3
        // proj_a on Y = 1, proj_b on Y = 4, dist = 3, overlap = 1+4-3 = 2
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
    }

    TEST_CASE("one OBB rotated 90 deg around Z - separated") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(6), U(0));
        b.half_extents = Vec3(U(4), U(1), U(1));
        b.rotation = Mat3::RotateZ(90);
        // b extends 4 along world-Y from y=6: y=2 to y=10
        // a extends 1 along world-Y: y=-1 to y=1
        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("both OBBs rotated 45 deg - overlapping") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(2), U(1), U(1));
        a.rotation = Mat3::RotateZ(45);

        OBB b;
        b.center = Vec3(U(3), U(0), U(0));
        b.half_extents = Vec3(U(2), U(1), U(1));
        b.rotation = Mat3::RotateZ(-45);

        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("both OBBs rotated 45 deg - separated") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3::RotateZ(45);

        OBB b;
        b.center = Vec3(U(5), U(0), U(0));
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3::RotateZ(-45);

        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("edge-edge cross product axis") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(5), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(0), U(3));
        b.half_extents = Vec3(U(1), U(5), U(1));
        b.rotation = Mat3::RotateX(90);
        // b is long along world-Z (half=5), centered at z=3
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
    }

    TEST_CASE("one OBB rotated 90 deg around Y - just touching") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(3), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(4), U(0), U(0));
        b.half_extents = Vec3(U(3), U(1), U(1));
        b.rotation = Mat3::RotateY(90);
        // b long axis now along world-Z. Along X: b projects 1
        // dist on X = 4, a projects 3, overlap = 3+1-4 = 0
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("fractional center offset") {
        OBB a;
        a.center = Vec3(UF(1, 4), U(0), U(0)); // 0.25
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(UF(9, 4), U(0), U(0)); // 2.25
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3();

        // dist = 2.0, sum half = 2, overlap = 0 => just touching
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("one OBB rotated 30 deg around Z - overlapping") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(2), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(3), U(0), U(0));
        b.half_extents = Vec3(U(2), U(1), U(1));
        b.rotation = Mat3::RotateZ(30);

        // b's X-axis is (cos30,sin30,0). Projections on a's X give overlap ~1.2
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("one OBB rotated 30 deg around Z - separated") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(4), U(0), U(0));
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3::RotateZ(30);

        // Along a's X: proj_a=1, proj_b=cos30+sin30~1.37, dist=4 => gap ~1.63
        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("one OBB rotated 60 deg around Y - overlapping") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(3), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(4), U(0), U(0));
        b.half_extents = Vec3(U(3), U(1), U(1));
        b.rotation = Mat3::RotateY(60);

        // b's long axis rotated 60 deg into XZ plane.
        // All 15 SAT axes show overlap (min ~0.63 on cross-product axis a[1]xb[0])
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("compound rotation (30X then 60Y) - overlapping") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(2), U(2), U(2));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(3), U(1), U(0));
        b.half_extents = Vec3(U(2), U(1), U(1));
        b.rotation = Mat3::RotateY(60) * Mat3::RotateX(30);

        // Arbitrary orientation. a is a large cube, b is close enough to overlap.
        auto r = Algo::CollideOBBs(a, b);
        CHECK(r.hit);
        CHECK(r.depth > U(0));
    }

    TEST_CASE("both OBBs with non-45 rotations - separated") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(1), U(1), U(1));
        a.rotation = Mat3::RotateZ(15);

        OBB b;
        b.center = Vec3(U(5), U(0), U(0));
        b.half_extents = Vec3(U(1), U(1), U(1));
        b.rotation = Mat3::RotateZ(60);

        // Max projection of unit cube ~1.41. Sum ~2.83. Distance = 5 => clear gap.
        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("parallel long OBBs, one rotated 30X - separated by oblique axis") {
        OBB a;
        a.center = Vec3(U(0), U(0), U(0));
        a.half_extents = Vec3(U(4), U(1), U(1));
        a.rotation = Mat3();

        OBB b;
        b.center = Vec3(U(0), U(2), U(2));
        b.half_extents = Vec3(U(4), U(1), U(1));
        b.rotation = Mat3::RotateX(30);

        // Both long along X. Along b's Y-axis (0,cos30,sin30):
        // proj_a = cos30+sin30 ~1.37, proj_b = 1, dist = |2*cos30+2*sin30| ~2.73
        // overlap = 1.37+1-2.73 = -0.37 => separated on this oblique axis
        auto r = Algo::CollideOBBs(a, b);
        CHECK(!r.hit);
    }
}
