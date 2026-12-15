#include "gekko_world_internal.h"

#include <algorithm>

namespace GekkoPhysics {
namespace {
const int MAX_SWEEP_STEPS = 64;
const int SWEEP_BISECTIONS = 16;
const Unit QUERY_MARGIN = Unit{1} / Unit{64};
const Unit QUERY_FRACTION_MARGIN = Unit::from_raw_value(16);
} // namespace

RayCastResult World::CastRay(const WorldShape& shape, const Vec3& from, const Vec3& to) {
    switch (shape.type) {
    case ShapeType::Sphere:
        return Algo::RayCastSphere(from, to, shape.AsSphere());
    case ShapeType::Box:
        return Algo::RayCastOBB(from, to, shape.AsBox());
    case ShapeType::Capsule:
        break;
    }
    return Algo::RayCastCapsule(from, to, shape.AsCapsule());
}

World::WorldShape World::Translate(const WorldShape& shape, const Vec3& offset) {
    WorldShape moved = shape;
    moved.center += offset;
    if (shape.type == ShapeType::Capsule) {
        moved.extent += offset;
    }
    return moved;
}

Unit World::Thickness(const WorldShape& shape) {
    switch (shape.type) {
    case ShapeType::Sphere:
        return shape.radius;
    case ShapeType::Box:
        return std::min({shape.extent.x, shape.extent.y, shape.extent.z});
    case ShapeType::Capsule:
        break;
    }
    return shape.radius;
}

Vec3 World::QueryPoint(const Vec3& point) const {
    Vec3 clamped = ClampVec(point, MAX_COORDINATE);
    if (IsPlanar()) {
        clamped.z = ZERO;
    }
    return clamped;
}

World::WorldShape
World::MakeQueryShape(const ShapeDef& def, const Vec3& position, const Mat3& rotation) const {
    Body body;
    body.position = QueryPoint(position);
    body.rotation = rotation;
    return MakeWorldShape(MakeShape(def), body);
}

bool World::RayCast(const Vec3& from,
                    const Vec3& to,
                    RayHit& hit,
                    const QueryFilter& filter) const {
    hit = RayHit();
    const Vec3 start = QueryPoint(from);
    const Vec3 end = QueryPoint(to);
    const Vec3 delta = end - start;
    const Unit distance = length(delta);
    AABB bounds = Algo::UnionAABB(AABB{start, start}, AABB{end, end});
    bool found = false;
    auto near_line = [&](const Vec3& center, Unit reach) {
        if (distance == ZERO) {
            return true;
        }
        Vec3 perpendicular = (center - start).Cross(delta) / distance;
        Unit limit = reach + QUERY_MARGIN;
        return perpendicular.Dot(perpendicular) <= limit * limit;
    };
    VisitShapes(bounds, filter, near_line, [&](const WorldShape& target, const Shape& shape) {
        RayCastResult result = CastRay(target, start, end);
        if (!result.hit || (found && !Closer(result.fraction, target.id, hit))) {
            return;
        }
        found = true;
        hit.body = shape.body;
        hit.group = shape.group;
        hit.shape = target.id;
        hit.point = result.point;
        hit.normal = result.normal;
        hit.fraction = result.fraction;

        Unit reached = std::min(ONE, result.fraction + QUERY_FRACTION_MARGIN);
        Vec3 last = start + delta * reached;
        bounds = Algo::UnionAABB(AABB{start, start}, AABB{last, last});
        bounds.min -= QUERY_MARGIN;
        bounds.max += QUERY_MARGIN;
    });
    return found;
}

std::span<const ShapeId> World::OverlapShape(const ShapeDef& shape,
                                             const Vec3& position,
                                             const Mat3& rotation,
                                             const QueryFilter& filter) const {
    Vec<ShapeId>& results = _overlaps;
    results.clear();
    const WorldShape query = MakeQueryShape(shape, position, rotation);
    const bool planar = IsPlanar();
    VisitShapes(ComputeAABB(query), filter, Anywhere, [&](const WorldShape& target, const Shape&) {
        if (Collide(query, target, planar).hit) {
            results.push_back(target.id);
        }
    });
    std::sort(results.begin(), results.end());
    return {results.data(), results.size()};
}

bool World::ShapeCast(const ShapeDef& shape,
                      const Mat3& rotation,
                      const Vec3& from,
                      const Vec3& to,
                      RayHit& hit,
                      const QueryFilter& filter) const {
    const Vec3 start = QueryPoint(from);
    return CastWorldShape(
        MakeQueryShape(shape, start, rotation), QueryPoint(to) - start, hit, filter);
}

bool World::CastWorldShape(const WorldShape& query,
                           const Vec3& delta,
                           RayHit& hit,
                           const QueryFilter& filter) const {
    hit = RayHit();
    const Unit distance = length(delta);
    const AABB bounds = ComputeAABB(query);
    const AABB swept = Algo::UnionAABB(bounds, AABB{bounds.min + delta, bounds.max + delta});
    const bool planar = IsPlanar();
    bool found = false;
    VisitShapes(swept, filter, Anywhere, [&](const WorldShape& target, const Shape& target_shape) {
        Unit enter, exit;
        if (!Algo::SweepAABB(bounds, delta, ComputeAABB(target), enter, exit) ||
            (found && !Closer(enter, target.id, hit))) {
            return;
        }
        Unit span = (exit - enter) * distance / std::min(Thickness(query), Thickness(target));
        int steps = span >= Unit{MAX_SWEEP_STEPS} ? MAX_SWEEP_STEPS : int(span) + 1;

        CollisionResult contact;
        Unit safe = enter;
        Unit touch = enter;
        int step = 0;
        for (; step <= steps; step++) {
            touch = enter + (exit - enter) * Unit{step} / Unit{steps};
            contact = Collide(Translate(query, delta * touch), target, planar);
            if (contact.hit) {
                break;
            }
            safe = touch;
        }
        if (!contact.hit) {
            return;
        }
        for (int i = 0; step > 0 && i < SWEEP_BISECTIONS; i++) {
            Unit middle = Half(safe + touch);
            CollisionResult result = Collide(Translate(query, delta * middle), target, planar);
            if (result.hit) {
                touch = middle;
                contact = result;
            } else {
                safe = middle;
            }
        }
        if (found && !Closer(touch, target.id, hit)) {
            return;
        }
        found = true;
        hit.body = target_shape.body;
        hit.group = target_shape.group;
        hit.shape = target.id;
        hit.point = contact.point;
        hit.normal = Negate(contact.normal);
        hit.fraction = touch;
    });
    return found;
}
} // namespace GekkoPhysics
