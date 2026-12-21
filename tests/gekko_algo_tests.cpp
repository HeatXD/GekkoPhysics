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
// Collision: Sphere vs Sphere
// ============================================================================

TEST_SUITE("Collision: Sphere vs Sphere") {
    TEST_CASE("separated spheres") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = U(1);
        Sphere b;
        b.center = Vec3(U(5), U(0), U(0));
        b.radius = U(1);
        auto r = Algo::CollideSpheres(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("just touching") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = U(1);
        Sphere b;
        b.center = Vec3(U(2), U(0), U(0));
        b.radius = U(1);
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
        CHECK(r.normal.x == U(1));
        CHECK(r.normal.y == U(0));
        CHECK(r.normal.z == U(0));
    }

    TEST_CASE("overlapping") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = U(2);
        Sphere b;
        b.center = Vec3(U(3), U(0), U(0));
        b.radius = U(2);
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
        CHECK(r.normal.x == U(1));
        CHECK(r.normal.y == U(0));
        CHECK(r.normal.z == U(0));
    }

    TEST_CASE("concentric spheres - fallback normal") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = U(1);
        Sphere b;
        b.center = Vec3(U(0), U(0), U(0));
        b.radius = U(2);
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(3));
        // fallback normal is up
        CHECK(r.normal.y == U(1));
    }

    TEST_CASE("different radii") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = U(3);
        Sphere b;
        b.center = Vec3(U(4), U(0), U(0));
        b.radius = U(2);
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
    }

    TEST_CASE("overlap along Y axis") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = U(2);
        Sphere b;
        b.center = Vec3(U(0), U(3), U(0));
        b.radius = U(2);
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
        CHECK(r.normal.y == U(1));
        CHECK(r.normal.x == U(0));
    }

    TEST_CASE("fractional radii - overlapping") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = UF(3, 2); // 1.5
        Sphere b;
        b.center = Vec3(U(2), U(0), U(0));
        b.radius = UF(3, 2); // 1.5
        // sum_radii = 3, dist = 2, depth = 1
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
    }

    TEST_CASE("fractional radii - separated") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = UF(1, 4); // 0.25
        Sphere b;
        b.center = Vec3(U(1), U(0), U(0));
        b.radius = UF(1, 4); // 0.25
        // sum_radii = 0.5, dist = 1 => no hit
        auto r = Algo::CollideSpheres(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("fractional positions - overlapping") {
        Sphere a;
        a.center = Vec3(UF(1, 2), U(0), U(0));
        a.radius = U(1); // center at 0.5
        Sphere b;
        b.center = Vec3(UF(3, 2), U(0), U(0));
        b.radius = U(1); // center at 1.5
        // dist = 1, sum_radii = 2, depth = 1
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
    }

    TEST_CASE("fractional - just touching") {
        Sphere a;
        a.center = Vec3(U(0), U(0), U(0));
        a.radius = UF(3, 4); // 0.75
        Sphere b;
        b.center = Vec3(UF(3, 2), U(0), U(0));
        b.radius = UF(3, 4); // 0.75
        // sum_radii = 1.5, dist = 1.5 => depth = 0
        auto r = Algo::CollideSpheres(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }
}

// ============================================================================
// Collision: Sphere vs Capsule
// ============================================================================

TEST_SUITE("Collision: Sphere vs Capsule") {
    TEST_CASE("sphere near capsule middle") {
        Sphere s;
        s.center = Vec3(U(0), U(2), U(0));
        s.radius = U(1);
        Capsule c;
        c.start = Vec3(U(-5), U(0), U(0));
        c.end = Vec3(U(5), U(0), U(0));
        c.radius = U(1);
        // distance from sphere center to segment = 2, sum radii = 2 => just touching
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("sphere near capsule endpoint") {
        Sphere s;
        s.center = Vec3(U(7), U(0), U(0));
        s.radius = U(1);
        Capsule c;
        c.start = Vec3(U(0), U(0), U(0));
        c.end = Vec3(U(5), U(0), U(0));
        c.radius = U(1);
        // closest point on segment is (5,0,0), dist = 2, sum radii = 2 => just touching
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("sphere far away") {
        Sphere s;
        s.center = Vec3(U(0), U(10), U(0));
        s.radius = U(1);
        Capsule c;
        c.start = Vec3(U(-5), U(0), U(0));
        c.end = Vec3(U(5), U(0), U(0));
        c.radius = U(1);
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(!r.hit);
    }

    TEST_CASE("sphere overlapping capsule") {
        Sphere s;
        s.center = Vec3(U(0), U(1), U(0));
        s.radius = U(1);
        Capsule c;
        c.start = Vec3(U(-5), U(0), U(0));
        c.end = Vec3(U(5), U(0), U(0));
        c.radius = U(1);
        // dist = 1, sum radii = 2, depth = 1
        // normal points from sphere(A) toward capsule point(B), so (0,-1,0)
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
        CHECK(r.normal.y == U(-1));
    }

    TEST_CASE("sphere on capsule axis") {
        Sphere s;
        s.center = Vec3(U(3), U(0), U(0));
        s.radius = U(1);
        Capsule c;
        c.start = Vec3(U(0), U(0), U(0));
        c.end = Vec3(U(10), U(0), U(0));
        c.radius = U(1);
        // closest point is (3,0,0), dist = 0 => concentric, depth = 2
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(r.hit);
        CHECK(r.depth == U(2));
    }

    TEST_CASE("fractional radius capsule") {
        Sphere s;
        s.center = Vec3(U(0), UF(3, 2), U(0));
        s.radius = UF(1, 2); // y=1.5, r=0.5
        Capsule c;
        c.start = Vec3(U(-5), U(0), U(0));
        c.end = Vec3(U(5), U(0), U(0));
        c.radius = UF(1, 2); // r=0.5
        // dist to segment = 1.5, sum radii = 1.0 => no hit
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(!r.hit);
    }

    TEST_CASE("fractional positions - partial overlap") {
        Sphere s;
        s.center = Vec3(U(0), UF(3, 4), U(0));
        s.radius = UF(1, 2); // y=0.75, r=0.5
        Capsule c;
        c.start = Vec3(U(-3), U(0), U(0));
        c.end = Vec3(U(3), U(0), U(0));
        c.radius = UF(1, 2); // r=0.5
        // dist = 0.75, sum radii = 1.0, depth = 0.25
        auto r = Algo::CollideSphereCapsule(s, c);
        CHECK(r.hit);
        CHECK(r.depth == UF(1, 4));
    }
}

// ============================================================================
// Collision: Capsule vs Capsule
// ============================================================================

TEST_SUITE("Collision: Capsule vs Capsule") {
    TEST_CASE("parallel capsules separated") {
        Capsule a;
        a.start = Vec3(U(0), U(0), U(0));
        a.end = Vec3(U(10), U(0), U(0));
        a.radius = U(1);
        Capsule b;
        b.start = Vec3(U(0), U(5), U(0));
        b.end = Vec3(U(10), U(5), U(0));
        b.radius = U(1);
        auto r = Algo::CollideCapsules(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("parallel capsules overlapping") {
        Capsule a;
        a.start = Vec3(U(0), U(0), U(0));
        a.end = Vec3(U(10), U(0), U(0));
        a.radius = U(1);
        Capsule b;
        b.start = Vec3(U(0), U(1), U(0));
        b.end = Vec3(U(10), U(1), U(0));
        b.radius = U(1);
        // dist between segments = 1, sum radii = 2, depth = 1
        auto r = Algo::CollideCapsules(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(1));
    }

    TEST_CASE("perpendicular capsules") {
        Capsule a;
        a.start = Vec3(U(0), U(0), U(0));
        a.end = Vec3(U(10), U(0), U(0));
        a.radius = U(1);
        Capsule b;
        b.start = Vec3(U(5), U(0), U(-5));
        b.end = Vec3(U(5), U(0), U(5));
        b.radius = U(1);
        // closest points: (5,0,0) and (5,0,0), dist = 0, sum radii = 2
        auto r = Algo::CollideCapsules(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(2));
    }

    TEST_CASE("collinear capsules end to end") {
        Capsule a;
        a.start = Vec3(U(0), U(0), U(0));
        a.end = Vec3(U(5), U(0), U(0));
        a.radius = U(1);
        Capsule b;
        b.start = Vec3(U(7), U(0), U(0));
        b.end = Vec3(U(12), U(0), U(0));
        b.radius = U(1);
        // closest: (5,0,0) and (7,0,0), dist = 2, sum radii = 2 => just touching
        auto r = Algo::CollideCapsules(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(0));
    }

    TEST_CASE("capsules crossing in an X") {
        // Use smaller values to avoid fixed-point overflow
        Capsule a;
        a.start = Vec3(U(-3), U(0), U(-3));
        a.end = Vec3(U(3), U(0), U(3));
        a.radius = U(1);
        Capsule b;
        b.start = Vec3(U(-3), U(0), U(3));
        b.end = Vec3(U(3), U(0), U(-3));
        b.radius = U(1);
        // Cross at origin, dist = 0, depth = 2
        auto r = Algo::CollideCapsules(a, b);
        CHECK(r.hit);
        CHECK(r.depth == U(2));
    }

    TEST_CASE("fractional radii - parallel near miss") {
        Capsule a;
        a.start = Vec3(U(0), U(0), U(0));
        a.end = Vec3(U(4), U(0), U(0));
        a.radius = UF(1, 4); // 0.25
        Capsule b;
        b.start = Vec3(U(0), U(1), U(0));
        b.end = Vec3(U(4), U(1), U(0));
        b.radius = UF(1, 4); // 0.25
        // dist = 1, sum radii = 0.5 => no hit
        auto r = Algo::CollideCapsules(a, b);
        CHECK(!r.hit);
    }

    TEST_CASE("fractional radii - parallel overlap") {
        Capsule a;
        a.start = Vec3(U(0), U(0), U(0));
        a.end = Vec3(U(4), U(0), U(0));
        a.radius = UF(3, 4); // 0.75
        Capsule b;
        b.start = Vec3(U(0), U(1), U(0));
        b.end = Vec3(U(4), U(1), U(0));
        b.radius = UF(3, 4); // 0.75
        // dist = 1, sum radii = 1.5, depth = 0.5
        auto r = Algo::CollideCapsules(a, b);
        CHECK(r.hit);
        CHECK(r.depth == UF(1, 2));
    }

    TEST_CASE("short crossed capsules overlap") {
        for (int cm : {1, 2, 3, 5, 10}) {
            CAPTURE(cm);
            Unit half = UF(cm, 200);
            Capsule a;
            a.start = Vec3(-half, U(0), U(0));
            a.end = Vec3(half, U(0), U(0));
            a.radius = UF(1, 200);
            Capsule b;
            b.start = Vec3(U(0), UF(3, 1000), -half);
            b.end = Vec3(U(0), UF(3, 1000), half);
            b.radius = UF(1, 200);
            // dist = 0.003, sum radii = 0.01 => hit
            CHECK(Algo::CollideCapsules(a, b).hit);
        }
    }
}

// ============================================================================
// Closest points on segments
// ============================================================================

TEST_SUITE("Closest points on segments") {
    const Unit TOLERANCE = UF(1, 10000);

    TEST_CASE("crossed segments meet in the middle at any length") {
        // up to the longest capsule, near the origin and at the coordinate limit
        for (Unit half : {UF(1, 200), UF(1, 40), UF(1, 20), U(1), U(1024)}) {
            for (int far : {0, 1 << 20}) {
                CAPTURE(half.raw_value());
                CAPTURE(far);
                Vec3 at(U(far), U(far), U(far));
                Vec3 up(U(0), UF(1, 100), U(0));
                Vec3 out1, out2;
                Algo::ClosestPointsBetweenSegments(at - Vec3(half, U(0), U(0)),
                                                   at + Vec3(half, U(0), U(0)),
                                                   at + up - Vec3(U(0), U(0), half),
                                                   at + up + Vec3(U(0), U(0), half),
                                                   out1,
                                                   out2);
                CHECK(length(out1 - at) <= TOLERANCE);
                CHECK(length(out2 - at - up) <= TOLERANCE);
            }
        }
    }

    TEST_CASE("point beside a short segment") {
        Vec3 end(UF(3, 1000), UF(4, 1000), U(0));
        Vec3 closest = Algo::ClosestPointOnSegment(end * UF(1, 4), Vec3(), end);
        CHECK(length(closest - end * UF(1, 4)) <= TOLERANCE);
    }
}
