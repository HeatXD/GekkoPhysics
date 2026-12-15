#include "gekko_world_internal.h"

namespace GekkoPhysics {
void World::SetDebugDraw(DebugDraw* debug_draw) {
    _debug_draw = debug_draw;
}

void World::DrawDebug() const {
    if (!_debug_draw) {
        return;
    }
    const uint32_t flags = _debug_draw->flags;

    for (uint32_t i = 0; i < _bodies.active_size(); i++) {
        const BodyId id = _bodies.entity_id(i);
        const Body& body = _bodies.get(id);
        if (flags & DrawFlag_BodyOrigins) {
            _debug_draw->DrawBodyOrigin(body.position.AsFloat());
        }
        if (flags & DrawFlag_BodyAxes) {
            _debug_draw->DrawBodyAxes(body.position.AsFloat(), body.rotation.AsFloat());
        }
        VisitBodyShapes(id, false, [&](const Shape& shape) {
            WorldShape world = MakeWorldShape(shape, body);
            if (flags & DrawFlag_AABBs) {
                AABB bounds = ComputeAABB(world);
                _debug_draw->DrawAABB(bounds.min.AsFloat(), bounds.max.AsFloat());
            }
            if (!(flags & DrawFlag_Shapes)) {
                return;
            }
            switch (world.type) {
            case ShapeType::Sphere:
                _debug_draw->DrawSphere(world.center.AsFloat(), static_cast<float>(world.radius));
                break;
            case ShapeType::Box:
                _debug_draw->DrawBox(
                    world.center.AsFloat(), world.extent.AsFloat(), world.rotation.AsFloat());
                break;
            case ShapeType::Capsule:
                _debug_draw->DrawCapsule(world.center.AsFloat(),
                                         world.extent.AsFloat(),
                                         static_cast<float>(world.radius));
                break;
            }
        });
    }

    if (flags & DrawFlag_Contacts) {
        for (const Contact& contact : _contacts) {
            Vec3F point = contact.point.AsFloat();
            Vec3F normal = contact.normal.AsFloat();
            _debug_draw->DrawPoint(point, 5.0f);
            _debug_draw->DrawLine(
                point, Vec3F(point.x + normal.x, point.y + normal.y, point.z + normal.z));
        }
    }
}
} // namespace GekkoPhysics
