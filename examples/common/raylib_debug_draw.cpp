#include "raylib_debug_draw.h"

#include "rlgl.h"

namespace Examples {
namespace {

constexpr Color SPHERE = {230, 120, 40, 255};
constexpr Color BOX = {50, 100, 200, 255};
constexpr Color CAPSULE = {40, 160, 90, 255};
constexpr Color CONTACT = {220, 0, 0, 255};

Vector3 ToRaylib(const float v[3]) {
    return {v[0], v[1], v[2]};
}

Color Fill(Color color) {
    return Fade(color, 0.35f);
}

int Detail(void* user) {
    return static_cast<RaylibDebugDraw*>(user)->detail;
}

void DrawSphereShape(void* user, const float center[3], float radius) {
    DrawSphereEx(ToRaylib(center), radius, Detail(user), Detail(user), Fill(SPHERE));
    DrawSphereWires(ToRaylib(center), radius, Detail(user), Detail(user), SPHERE);
}

void DrawBoxShape(void*, const float center[3], const float half_extents[3], const float basis[9]) {
    Vector3 size = {half_extents[0] * 2, half_extents[1] * 2, half_extents[2] * 2};
    float matrix[16] = {
        basis[0],
        basis[1],
        basis[2],
        0,
        basis[3],
        basis[4],
        basis[5],
        0,
        basis[6],
        basis[7],
        basis[8],
        0,
        0,
        0,
        0,
        1,
    };
    rlPushMatrix();
    rlTranslatef(center[0], center[1], center[2]);
    rlMultMatrixf(matrix);
    DrawCubeV({0, 0, 0}, size, Fill(BOX));
    DrawCubeWiresV({0, 0, 0}, size, BOX);
    rlPopMatrix();
}

void DrawCapsuleShape(void* user, const float start[3], const float end[3], float radius) {
    int detail = Detail(user) / 2;
    DrawCapsule(ToRaylib(start), ToRaylib(end), radius, detail, detail, Fill(CAPSULE));
    DrawCapsuleWires(ToRaylib(start), ToRaylib(end), radius, detail, detail, CAPSULE);
}

void DrawContact(void*, const float point[3], const float normal[3]) {
    Vector3 from = ToRaylib(point);
    Vector3 to = {point[0] + normal[0], point[1] + normal[1], point[2] + normal[2]};
    DrawSphereEx(from, 0.12f, 6, 6, CONTACT);
    DrawLine3D(from, to, CONTACT);
}

} // namespace

GekkoDebugDraw RaylibDebugDraw::Shapes() {
    return GekkoDebugDraw{DrawSphereShape, DrawBoxShape, DrawCapsuleShape, nullptr, this};
}

GekkoDebugDraw RaylibDebugDraw::Contacts() {
    return GekkoDebugDraw{nullptr, nullptr, nullptr, DrawContact, this};
}

} // namespace Examples
