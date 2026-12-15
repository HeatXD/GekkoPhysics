#include "raylib_debug_draw.h"

#include "rlgl.h"

namespace Examples {
namespace {

constexpr Color SPHERE = {230, 120, 40, 255};
constexpr Color BOX = {50, 100, 200, 255};
constexpr Color CAPSULE = {40, 160, 90, 255};
constexpr Color AABB_COLOR = {0, 160, 0, 255};
constexpr Color CONTACT = {220, 0, 0, 255};
constexpr Color ORIGIN = {140, 40, 200, 255};

Vector3 ToRaylib(const GekkoMath::Vec3F& v) {
    return {v.x, v.y, v.z};
}

Color Fill(Color color) {
    return Fade(color, 0.35f);
}

} // namespace

void RaylibDebugDraw::DrawSphere(const Vec3F& center, float radius) {
    DrawSphereEx(ToRaylib(center), radius, detail, detail, Fill(SPHERE));
    DrawSphereWires(ToRaylib(center), radius, detail, detail, SPHERE);
}

void RaylibDebugDraw::DrawBox(const Vec3F& center,
                              const Vec3F& half_extents,
                              const Mat3F& rotation) {
    Vector3 size = {half_extents.x * 2, half_extents.y * 2, half_extents.z * 2};
    float matrix[16] = {
        rotation.cols[0].x,
        rotation.cols[0].y,
        rotation.cols[0].z,
        0,
        rotation.cols[1].x,
        rotation.cols[1].y,
        rotation.cols[1].z,
        0,
        rotation.cols[2].x,
        rotation.cols[2].y,
        rotation.cols[2].z,
        0,
        0,
        0,
        0,
        1,
    };
    rlPushMatrix();
    rlTranslatef(center.x, center.y, center.z);
    rlMultMatrixf(matrix);
    DrawCubeV({0, 0, 0}, size, Fill(BOX));
    DrawCubeWiresV({0, 0, 0}, size, BOX);
    rlPopMatrix();
}

void RaylibDebugDraw::DrawCapsule(const Vec3F& start, const Vec3F& end, float radius) {
    ::DrawCapsule(ToRaylib(start), ToRaylib(end), radius, detail / 2, detail / 2, Fill(CAPSULE));
    DrawCapsuleWires(ToRaylib(start), ToRaylib(end), radius, detail / 2, detail / 2, CAPSULE);
}

void RaylibDebugDraw::DrawAABB(const Vec3F& min, const Vec3F& max) {
    Vector3 center = {(min.x + max.x) / 2, (min.y + max.y) / 2, (min.z + max.z) / 2};
    DrawCubeWiresV(center, {max.x - min.x, max.y - min.y, max.z - min.z}, AABB_COLOR);
}

void RaylibDebugDraw::DrawLine(const Vec3F& from, const Vec3F& to) {
    DrawLine3D(ToRaylib(from), ToRaylib(to), CONTACT);
}

void RaylibDebugDraw::DrawPoint(const Vec3F& position, float) {
    DrawSphereEx(ToRaylib(position), 0.12f, 6, 6, CONTACT);
}

void RaylibDebugDraw::DrawBodyOrigin(const Vec3F& position) {
    DrawSphereEx(ToRaylib(position), 0.08f, 6, 6, ORIGIN);
}

void RaylibDebugDraw::DrawBodyAxes(const Vec3F& position, const Mat3F& rotation) {
    Vector3 origin = ToRaylib(position);
    Color colors[3] = {RED, GREEN, BLUE};
    for (int axis = 0; axis < 3; axis++) {
        Vector3 tip = {origin.x + rotation.cols[axis].x,
                       origin.y + rotation.cols[axis].y,
                       origin.z + rotation.cols[axis].z};
        DrawLine3D(origin, tip, colors[axis]);
    }
}

} // namespace Examples
