#include "gekko_world_internal.h"

#include <algorithm>

namespace GekkoPhysics {
namespace {
const int MAX_DEPENETRATION_PASSES = 4;
} // namespace

bool World::CastBody(BodyId id,
                     const Vec3& position,
                     const Vec3& motion,
                     RayHit& hit,
                     const QueryFilter& filter) const {
    Body moved = _bodies.get(id);
    moved.position = position;
    bool found = false;
    VisitBodyShapes(id, true, [&](const Shape& shape) {
        RayHit shape_hit;
        if (CastWorldShape(MakeWorldShape(shape, moved), motion, shape_hit, filter) &&
            (!found || Closer(shape_hit.fraction, shape_hit.shape, hit))) {
            hit = shape_hit;
            found = true;
        }
    });
    return found;
}

Vec3 World::Depenetrate(BodyId id, Vec3 position, Unit margin, const QueryFilter& filter) const {
    Body moved = _bodies.get(id);
    for (int pass = 0; pass < MAX_DEPENETRATION_PASSES; pass++) {
        bool pushed = false;
        VisitBodyShapes(id, true, [&](const Shape& shape) {
            moved.position = position;
            WorldShape query = MakeWorldShape(shape, moved);
            VisitShapes(
                ComputeAABB(query), filter, Anywhere, [&](const WorldShape& target, const Shape&) {
                    CollisionResult result = Collide(query, target, IsPlanar());
                    if (result.hit) {
                        position -= result.normal * (result.depth + margin);
                        moved.position = position;
                        query = MakeWorldShape(shape, moved);
                        pushed = true;
                    }
                });
        });
        if (!pushed) {
            break;
        }
    }
    return position;
}

MoveResult World::MoveAndSlide(BodyId id, const Vec3& velocity, const MoveDef& def) {
    MoveResult result;
    result.velocity = ClampVec(velocity, MAX_SPEED);
    _move_hits.clear();
    if (!_bodies.contains(id)) {
        return result;
    }
    QueryFilter filter;
    filter.mask = 0;
    filter.exclude_body = id;
    for (ShapeGroupId group : BodyGroups(id)) {
        const ShapeGroup& state = _groups.get(group);
        if (state.enabled && !state.is_trigger) {
            filter.mask |= state.mask;
        }
    }

    const Unit floor_cos = cosdeg(def.floor_max_angle);
    auto touch = [&](const RayHit& hit, const Vec3& travel, const Vec3& remainder) {
        Unit facing = hit.normal.Dot(def.up);
        if (facing >= floor_cos) {
            result.on_floor = true;
            result.floor_normal = hit.normal;
        } else if (facing <= ZERO - floor_cos) {
            result.on_ceiling = true;
        } else {
            result.on_wall = true;
            result.wall_normal = hit.normal;
        }
        result.collisions++;
        _move_hits.push_back(
            MoveHit{hit.body, hit.group, hit.shape, hit.point, hit.normal, travel, remainder});
        WakeBody(hit.body);
    };
    auto slide = [&](Vec3& v, const Vec3& normal) {
        Unit into = v.Dot(normal);
        Unit rose = std::max(v.Dot(def.up), ZERO);
        if (into < ZERO) {
            v -= normal * into;
        }
        Unit facing = normal.Dot(def.up);
        Unit rise = v.Dot(def.up);
        // A wall is not climbed, but a jump along it goes on.
        if (facing < floor_cos && facing > ZERO - floor_cos && rise > rose) {
            v -= def.up * (rise - rose);
        }
    };

    auto slide_velocity = [&](const Vec3& normal) {
        slide(result.velocity, normal);
        if (normal.Dot(def.up) >= floor_cos) {
            result.velocity -= def.up * result.velocity.Dot(def.up);
        }
    };

    Vec3 position = Depenetrate(id, _bodies.get(id).position, def.margin, filter);
    Vec3 motion = result.velocity * (ONE / _def.ticks_per_second);
    if (IsPlanar()) {
        motion.z = ZERO;
    }
    for (uint8_t i = 0; i < def.max_slides && motion != Vec3(); i++) {
        RayHit hit;
        if (!CastBody(id, position, motion, hit, filter)) {
            position += motion;
            break;
        }
        Vec3 travel = motion * hit.fraction + hit.normal * def.margin;
        position += travel;
        motion = motion * (ONE - hit.fraction);
        touch(hit, travel, motion);
        slide(motion, hit.normal);
        slide_velocity(hit.normal);
    }

    if (def.snap_length > ZERO && !result.on_floor && result.velocity.Dot(def.up) <= ZERO) {
        RayHit hit;
        Vec3 down = def.up * (ZERO - def.snap_length);
        if (CastBody(id, position, down, hit, filter) && hit.normal.Dot(def.up) >= floor_cos) {
            Vec3 travel = down * hit.fraction + hit.normal * def.margin;
            position += travel;
            touch(hit, travel, down * (ONE - hit.fraction));
            slide_velocity(hit.normal);
        }
    }

    if (IsPlanar()) {
        position.z = ZERO;
    }
    _bodies.get(id).position = ClampVec(position, MAX_COORDINATE);
    return result;
}

std::span<const MoveHit> World::GetMoveHits() const {
    return {_move_hits.data(), _move_hits.size()};
}
} // namespace GekkoPhysics
