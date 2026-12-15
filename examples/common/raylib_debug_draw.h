#pragma once

#include "gekko_debug_draw.h"
#include "raylib.h"

namespace Examples {

class RaylibDebugDraw : public GekkoPhysics::DebugDraw {
  public:
    using Vec3F = GekkoMath::Vec3F;
    using Mat3F = GekkoMath::Mat3F;

    int detail = 12;

    void DrawSphere(const Vec3F& center, float radius) override;
    void DrawBox(const Vec3F& center, const Vec3F& half_extents, const Mat3F& rotation) override;
    void DrawCapsule(const Vec3F& start, const Vec3F& end, float radius) override;
    void DrawAABB(const Vec3F& min, const Vec3F& max) override;
    void DrawLine(const Vec3F& from, const Vec3F& to) override;
    void DrawPoint(const Vec3F& position, float size) override;
    void DrawBodyOrigin(const Vec3F& position) override;
    void DrawBodyAxes(const Vec3F& position, const Mat3F& rotation) override;
};

} // namespace Examples
