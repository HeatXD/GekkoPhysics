#pragma once

#include "gekko_algo.h"
#include "gekkophysics.h"

namespace GekkoPhysics {
namespace {
const Unit ZERO{0};
const Unit ONE{1};
const uint32_t PARALLEL_SHAPES = 1000;
const uint32_t TASKS_PER_THREAD = 4;

inline uint32_t ChunkStart(uint32_t count, uint32_t chunks, uint32_t chunk) {
    return uint32_t(uint64_t(count) * chunk / chunks);
}

GEKKO_FORCE_INLINE Unit ClampUnit(Unit value, int64_t limit) {
    return clamp(value, Unit{-limit}, Unit{limit});
}

GEKKO_FORCE_INLINE Vec3 ClampVec(const Vec3& v, int64_t limit) {
    return Vec3(ClampUnit(v.x, limit), ClampUnit(v.y, limit), ClampUnit(v.z, limit));
}

inline Unit ClampSize(Unit value) {
    return clamp(value, MIN_SHAPE_SIZE, Unit{MAX_SHAPE_SIZE});
}

inline Vec3 Negate(const Vec3& v) {
    return Vec3(ZERO - v.x, ZERO - v.y, ZERO - v.z);
}

inline uint64_t PairKey(ShapeId a, ShapeId b) {
    uint64_t low = uint32_t(a < b ? a : b);
    uint64_t high = uint32_t(a < b ? b : a);
    return (low << 32) | high;
}

inline ContactEvent MakeEvent(const Contact& contact) {
    ContactEvent event;
    event.body_a = contact.body_a;
    event.body_b = contact.body_b;
    event.group_a = contact.group_a;
    event.group_b = contact.group_b;
    event.shape_a = contact.shape_a;
    event.shape_b = contact.shape_b;
    event.is_trigger = contact.is_trigger;
    return event;
}

inline uint64_t PairKey(const Contact& contact) {
    return PairKey(contact.shape_a, contact.shape_b);
}

inline Shape MakeShape(const ShapeDef& def) {
    Shape shape;
    shape.type = def.type;
    shape.center = ClampVec(def.center, MAX_SHAPE_SIZE);
    shape.rotation = def.rotation;
    shape.half_extents = Vec3(ClampSize(def.half_extents.x),
                              ClampSize(def.half_extents.y),
                              ClampSize(def.half_extents.z));
    shape.radius = def.type == ShapeType::Capsule
                       ? clamp(ClampSize(def.radius), MIN_SHAPE_SIZE, Unit{MAX_SHAPE_SIZE / 2})
                       : ClampSize(def.radius);
    shape.height = clamp(def.height, shape.radius * 2, Unit{MAX_SHAPE_SIZE});
    shape.friction = def.friction < ZERO ? ZERO : def.friction;
    shape.restitution = clamp(def.restitution, ZERO, ONE);
    return shape;
}

inline bool Anywhere(const Vec3&, Unit) {
    return true;
}

inline bool Closer(Unit fraction, ShapeId shape, const RayHit& best) {
    return fraction < best.fraction || (fraction == best.fraction && shape < best.shape);
}
} // namespace

bool World::IsPlanar() const {
    return _def.type == WorldType::World2D;
}

World::WorldShape World::MakeWorldShape(const Shape& shape, const Body& body) const {
    WorldShape world;
    world.type = shape.type;
    const bool turned = !(body.rotation == Mat3());
    Vec3 center = turned ? body.rotation.TransformPoint(shape.center, body.position)
                         : body.position + shape.center;
    switch (shape.type) {
    case ShapeType::Sphere:
        world.center = center;
        world.radius = shape.radius;
        break;
    case ShapeType::Box:
        world.center = center;
        world.rotation = turned ? body.rotation * shape.rotation : shape.rotation;
        world.extent = shape.half_extents;
        break;
    case ShapeType::Capsule: {
        Vec3 axis = turned ? (body.rotation * shape.rotation).cols[1] : shape.rotation.cols[1];
        Vec3 half_segment = axis * (Half(shape.height) - shape.radius);
        world.center = center - half_segment;
        world.extent = center + half_segment;
        world.radius = shape.radius;
    } break;
    }
    return world;
}

uint32_t World::Threads() const {
    return _shapes.active_size() >= PARALLEL_SHAPES ? _def.thread_count : 1;
}

uint32_t World::TaskCount() const {
    return Threads() == 1 ? 1 : Threads() * TASKS_PER_THREAD;
}

template <typename Task> void World::Parallel(uint32_t task_count, Task&& task) const {
    using Callable = std::remove_reference_t<Task>;
    _workers.Run(
        Threads(),
        task_count,
        [](void* context, uint32_t index) { (*static_cast<Callable*>(context))(index); },
        &task);
}

AABB World::ComputeAABB(const WorldShape& shape) {
    switch (shape.type) {
    case ShapeType::Sphere:
        return Algo::ComputeAABB(shape.AsSphere());
    case ShapeType::Box:
        return Algo::ComputeAABB(shape.AsBox());
    case ShapeType::Capsule:
        break;
    }
    return Algo::ComputeAABB(shape.AsCapsule());
}

template <typename Visit>
void World::VisitBodyShapes(BodyId id, bool solid_only, Visit&& visit) const {
    for (ShapeGroupId group_id : BodyGroups(id)) {
        const ShapeGroup& group = _groups.get(group_id);
        if (!group.enabled || (solid_only && group.is_trigger)) {
            continue;
        }
        for (ShapeId shape = group.first_shape; shape != INVALID_ID;
             shape = _shapes.get(shape).next_shape) {
            visit(_shapes.get(shape));
        }
    }
}

template <typename Accept, typename Visit>
void World::VisitShapes(const AABB& bounds,
                        const QueryFilter& filter,
                        Accept&& accept,
                        Visit&& visit) const {
    const uint32_t count = _shapes.active_size();
    const Shape* shapes = _shapes.begin();
    for (uint32_t i = 0; i < count; i++) {
        const Shape& shape = shapes[i];
        if (shape.body == filter.exclude_body) {
            continue;
        }
        const Body& body = _bodies.get(shape.body);
        Vec3 center = shape.center == Vec3()
                          ? body.position
                          : body.rotation.TransformPoint(shape.center, body.position);
        Unit reach = shape.type == ShapeType::Sphere ? shape.radius
                     : shape.type == ShapeType::Box
                         ? shape.half_extents.x + shape.half_extents.y + shape.half_extents.z
                         : Half(shape.height);
        if (!Algo::OverlapAABB(AABB{center - reach, center + reach}, bounds)) {
            continue;
        }
        const ShapeGroup& group = _groups.get(shape.group);
        if (!group.enabled || (group.layer & filter.mask) == 0 ||
            (group.is_trigger && !filter.include_triggers) || !accept(center, reach)) {
            continue;
        }
        WorldShape world = MakeWorldShape(shape, body);
        world.id = _shapes.entity_id(i);
        visit(world, shape);
    }
}
} // namespace GekkoPhysics
