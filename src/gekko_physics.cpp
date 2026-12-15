#include "gekko_physics.h"

#include "gekko_algo.h"

#include <algorithm>

namespace GekkoPhysics {
void World::SetOrientation(const Vec3& up) {
    _up = up;
}

void World::SetOrigin(const Vec3& origin) {
    _origin = origin;
}

void World::SetUpdateRate(const Unit& rate) {
    _update_rate = rate;
}

void World::SetSolverIterations(uint8_t iterations) {
    _solver_iterations = iterations;
}

void World::SetDimensions(Dimensions dimensions) {
    _dimensions = dimensions;
}

Dimensions World::GetDimensions() const {
    return _dimensions;
}

Identifier World::CreateBody() {
    return _bodies.insert({});
}

Identifier World::AddShapeGroup(Identifier body_id) {
    if (!_bodies.contains(body_id))
        return INVALID_ID;

    // no shapegroups? create a link.
    auto& body = _bodies.get(body_id);
    if (body.link_shape_groups == INVALID_ID) {
        body.link_shape_groups = CreateLink();
        // still invalid? return.
        if (body.link_shape_groups == INVALID_ID) {
            return INVALID_ID;
        }
    }

    Identifier group_id = INVALID_ID;
    auto& link = _links.get(body.link_shape_groups);
    for (size_t i = 0; i < Link::NUM_LINKS; i++) {
        if (link.children[i] == INVALID_ID) {
            group_id = _shape_groups.insert({});
            _shape_groups.get(group_id).owner_body = body_id;
            link.children[i] = group_id;
            break;
        }
    }

    return group_id;
}

Identifier World::AddShape(Identifier shape_group_id, Shape::Type shape_type) {
    if (shape_type == Shape::None || !_shape_groups.contains(shape_group_id)) {
        return INVALID_ID;
    }

    // no shapes? create a link.
    auto& shape_group = _shape_groups.get(shape_group_id);
    if (shape_group.link_shapes == INVALID_ID) {
        shape_group.link_shapes = CreateLink();
        // still invalid? return.
        if (shape_group.link_shapes == INVALID_ID) {
            return INVALID_ID;
        }
    }

    Identifier shape_id = INVALID_ID;
    auto& link = _links.get(shape_group.link_shapes);
    for (size_t i = 0; i < Link::NUM_LINKS; i++) {
        if (link.children[i] == INVALID_ID) {
            auto shape = Shape();
            shape.type = shape_type;

            switch (shape.type) {
            case Shape::OBB:
                shape.shape_type_id = _obbs.insert({});
                break;
            case Shape::Sphere:
                shape.shape_type_id = _spheres.insert({});
                break;
            case Shape::Capsule:
                shape.shape_type_id = _capsules.insert({});
                break;
            }

            link.children[i] = _shapes.insert(shape);
            shape_id = link.children[i];
            break;
        }
    }

    return shape_id;
}

Identifier World::AddSphere(Identifier group_id, Vec3 center, Unit radius) {
    Identifier sid = AddShape(group_id, Shape::Sphere);
    Sphere& s = _spheres.get(_shapes.get(sid).shape_type_id);
    s.center = center;
    s.radius = radius;
    return sid;
}

Identifier World::AddOBB(Identifier group_id, Vec3 center, Vec3 half_extents, Mat3 rotation) {
    Identifier sid = AddShape(group_id, Shape::OBB);
    OBB& o = _obbs.get(_shapes.get(sid).shape_type_id);
    o.center = center;
    o.half_extents = half_extents;
    o.rotation = rotation;
    return sid;
}

Identifier World::AddCapsule(Identifier group_id, Vec3 start, Vec3 end, Unit radius) {
    Identifier sid = AddShape(group_id, Shape::Capsule);
    Capsule& c = _capsules.get(_shapes.get(sid).shape_type_id);
    c.start = start;
    c.end = end;
    c.radius = radius;
    return sid;
}

void World::RemoveBody(Identifier id) {
    // when removing a body also remove all its links, shapegroups and shapes
    if (!_bodies.contains(id))
        return;

    auto& body = _bodies.get(id);
    // cleanup shapegroups
    if (body.link_shape_groups != INVALID_ID) {
        auto& link = _links.get(body.link_shape_groups);
        for (size_t i = 0; i < Link::NUM_LINKS; i++) {
            RemoveShapeGroup(id, link.children[i]);
        }
        _links.remove(body.link_shape_groups);
    }

    // cleanup body
    _bodies.remove(id);
}

void World::RemoveShapeGroup(Identifier body_id, Identifier shape_group_id) {
    if (body_id == INVALID_ID || shape_group_id == INVALID_ID || !_bodies.contains(body_id) ||
        !_shape_groups.contains(shape_group_id))
        return;

    // cleanup shapegroup link in body
    auto& body = _bodies.get(body_id);
    if (body.link_shape_groups == INVALID_ID)
        return;
    auto& shapegroup_link = _links.get(body.link_shape_groups);
    bool found_group = false;
    for (size_t i = 0; i < Link::NUM_LINKS; i++) {
        if (shapegroup_link.children[i] == shape_group_id) {
            // mark link as free/open
            shapegroup_link.children[i] = INVALID_ID;
            found_group = true;
            break;
        }
    }

    // no group found in the right body? dont process
    if (!found_group)
        return;

    // remove shapes within the group
    auto& group = _shape_groups.get(shape_group_id);
    if (group.link_shapes != INVALID_ID) {
        auto& shapes_link = _links.get(group.link_shapes);
        for (size_t i = 0; i < Link::NUM_LINKS; i++) {
            RemoveShape(shape_group_id, shapes_link.children[i]);
        }
        _links.remove(group.link_shapes);
    }

    // remove shapegroup
    _shape_groups.remove(shape_group_id);
}

void World::RemoveShape(Identifier shape_group_id, Identifier shape_id) {
    if (shape_id == INVALID_ID || shape_group_id == INVALID_ID || !_shapes.contains(shape_id) ||
        !_shape_groups.contains(shape_group_id))
        return;

    // cleanup shapes link in shapegroup
    auto& shape_group = _shape_groups.get(shape_group_id);
    if (shape_group.link_shapes == INVALID_ID)
        return;
    auto& shapes_link = _links.get(shape_group.link_shapes);
    bool found_shape = false;
    for (size_t i = 0; i < Link::NUM_LINKS; i++) {
        if (shapes_link.children[i] == shape_id) {
            // mark link as free/open
            shapes_link.children[i] = INVALID_ID;
            found_shape = true;
            break;
        }
    }

    // no shape found? return.
    if (!found_shape)
        return;

    auto& shape = _shapes.get(shape_id);

    // remove collision shape based on shapetype
    switch (shape.type) {
    case Shape::OBB:
        _obbs.remove(shape.shape_type_id);
        break;
    case Shape::Sphere:
        _spheres.remove(shape.shape_type_id);
        break;
    case Shape::Capsule:
        _capsules.remove(shape.shape_type_id);
        break;
    }

    // cleanup shape
    _shapes.remove(shape_id);
}

void World::Save(MemStream& stream) {
    _bodies.save(stream);
    _shape_groups.save(stream);
    _shapes.save(stream);

    _links.save(stream);

    _obbs.save(stream);
    _spheres.save(stream);
    _capsules.save(stream);

    save_vec(_contacts, stream);

    stream.write_chunk(&_origin, sizeof(Vec3));
    stream.write_chunk(&_up, sizeof(Vec3));
    stream.write_chunk(&_update_rate, sizeof(Unit));
    stream.write_chunk(&_solver_iterations, sizeof(uint8_t));
}

void World::Load(MemStream& stream) {
    _bodies.load(stream);
    _shape_groups.load(stream);
    _shapes.load(stream);

    _links.load(stream);

    _obbs.load(stream);
    _spheres.load(stream);
    _capsules.load(stream);

    load_vec(_contacts, stream);

    uint32_t chunk_size = 0;

    auto chunk_data = stream.read_chunk(chunk_size);
    std::memcpy(&_origin, chunk_data, chunk_size);

    chunk_data = stream.read_chunk(chunk_size);
    std::memcpy(&_up, chunk_data, chunk_size);

    chunk_data = stream.read_chunk(chunk_size);
    std::memcpy(&_update_rate, chunk_data, chunk_size);

    chunk_data = stream.read_chunk(chunk_size);
    std::memcpy(&_solver_iterations, chunk_data, chunk_size);
}

void World::Update() {
    const Unit dt = 1 / _update_rate;
    for (auto& body : _bodies) {
        if (body.is_static)
            continue;
        body.velocity += body.acceleration * dt;
        body.position += body.velocity * dt;
        if (_dimensions == Dimensions::Two) {
            body.velocity.z = Unit{0};
            body.position.z = Unit{0};
        }
    }

    CheckCollisions();
    ResolveCollisions();
}

void World::ResolveCollisions() {
    const Unit zero{0};
    const Unit two{2};
    const Unit correction_factor = Unit{2} / Unit{5}; // 0.4
    const Unit slop = Unit{1} / Unit{100};            // 0.01

    // Precompute target separation for each contact so we can
    // re-evaluate effective depth each iteration as positions change.
    // target = (b.pos - a.pos).Dot(normal) + depth  (projection at zero-overlap)
    Vec<Unit>& targets = _contact_targets;
    targets.clear();
    _contact_bodies.resize(size_t(_contacts.size()) * 2);
    for (uint32_t i = 0; i < _contacts.size(); i++) {
        const ContactPair& contact = _contacts[i];
        if (contact.is_trigger) {
            targets.push_back(zero);
            continue;
        }
        _contact_bodies[i * 2] = &_bodies.get(contact.body_a);
        _contact_bodies[i * 2 + 1] = &_bodies.get(contact.body_b);
        const Body& a = *_contact_bodies[i * 2];
        const Body& b = *_contact_bodies[i * 2 + 1];
        Unit proj = (b.position - a.position).Dot(contact.normal);
        targets.push_back(proj + contact.depth);
    }

    // Position correction — multiple iterations for convergence
    for (uint8_t iter = 0; iter < _solver_iterations; iter++) {
        for (uint32_t i = 0; i < _contacts.size(); i++) {
            const ContactPair& contact = _contacts[i];
            if (contact.is_trigger)
                continue;

            Body& a = *_contact_bodies[i * 2];
            Body& b = *_contact_bodies[i * 2 + 1];

            // Recompute effective depth from current positions
            Unit current_proj = (b.position - a.position).Dot(contact.normal);
            Unit effective_depth = targets[i] - current_proj;

            Unit pen = effective_depth - slop;
            if (pen <= zero)
                continue;
            Unit correction = pen * correction_factor;

            if (a.is_static) {
                b.position += contact.normal * correction;
            } else if (b.is_static) {
                a.position -= contact.normal * correction;
            } else {
                Unit half_corr = correction / two;
                a.position -= contact.normal * half_corr;
                b.position += contact.normal * half_corr;
            }
        }
    }

    // Velocity correction — single pass after position settled
    // Normal points from a toward b, so positive v_rel_n means approaching
    for (uint32_t i = 0; i < _contacts.size(); i++) {
        const ContactPair& contact = _contacts[i];
        if (contact.is_trigger)
            continue;

        Body& a = *_contact_bodies[i * 2];
        Body& b = *_contact_bodies[i * 2 + 1];

        Unit v_rel_n = (a.velocity - b.velocity).Dot(contact.normal);
        if (v_rel_n <= zero)
            continue; // separating or still

        if (a.is_static) {
            b.velocity += contact.normal * v_rel_n;
        } else if (b.is_static) {
            a.velocity -= contact.normal * v_rel_n;
        } else {
            Unit half_v = v_rel_n / two;
            a.velocity -= contact.normal * half_v;
            b.velocity += contact.normal * half_v;
        }
    }
}

Identifier World::CreateLink() {
    auto link = Link();
    link.Reset();
    return _links.insert(link);
}

Body& World::GetBody(Identifier id) {
    return _bodies.get(id);
}

ShapeGroup& World::GetShapeGroup(Identifier id) {
    return _shape_groups.get(id);
}

Shape& World::GetShape(Identifier id) {
    return _shapes.get(id);
}

Sphere& World::GetSphere(Identifier id) {
    return _spheres.get(id);
}

OBB& World::GetOBB(Identifier id) {
    return _obbs.get(id);
}

Capsule& World::GetCapsule(Identifier id) {
    return _capsules.get(id);
}

const Vec<ContactPair>& World::GetContacts() const {
    return _contacts;
}

void World::SetDebugDraw(DebugDraw* dd) {
    _debug_draw = dd;
}

void World::DrawDebug() const {
    if (!_debug_draw)
        return;

    const uint32_t flags = _debug_draw->flags;

    // AABBs
    if (flags & DrawFlag_AABBs) {
        for (const auto& ga : _group_aabbs) {
            _debug_draw->DrawAABB(ga.aabb.min.AsFloat(), ga.aabb.max.AsFloat());
        }
    }

    // Iterate bodies
    const uint32_t body_count = _bodies.active_size();
    for (uint32_t body_idx = 0; body_idx < body_count; body_idx++) {
        Identifier body_id = _bodies.entity_id(body_idx);
        const Body& body = _bodies.get(body_id);

        // Body origins
        if (flags & DrawFlag_BodyOrigins) {
            _debug_draw->DrawBodyOrigin(body.position.AsFloat());
        }

        // Body axes
        if (flags & DrawFlag_BodyAxes) {
            _debug_draw->DrawBodyAxes(body.position.AsFloat(), body.rotation.AsFloat());
        }

        // Iterate shape groups
        if (body.link_shape_groups == INVALID_ID)
            continue;
        const auto& group_link = _links.get(body.link_shape_groups);

        for (size_t group_idx = 0; group_idx < Link::NUM_LINKS; group_idx++) {
            Identifier group_id = group_link.children[group_idx];
            if (group_id == INVALID_ID || !_shape_groups.contains(group_id))
                continue;
            const ShapeGroup& group = _shape_groups.get(group_id);

            // Shapes
            if (flags & DrawFlag_Shapes) {
                if (group.link_shapes == INVALID_ID)
                    continue;
                const auto& shape_link = _links.get(group.link_shapes);

                for (size_t shape_idx = 0; shape_idx < Link::NUM_LINKS; shape_idx++) {
                    Identifier shape_id = shape_link.children[shape_idx];
                    if (shape_id == INVALID_ID || !_shapes.contains(shape_id))
                        continue;
                    const Shape& shape = _shapes.get(shape_id);

                    switch (shape.type) {
                    case Shape::Sphere: {
                        Sphere world_sphere = WorldSphere(_spheres.get(shape.shape_type_id), body);
                        _debug_draw->DrawSphere(world_sphere.center.AsFloat(),
                                                static_cast<float>(world_sphere.radius));
                    } break;
                    case Shape::OBB: {
                        OBB world_obb = WorldOBB(_obbs.get(shape.shape_type_id), body);
                        _debug_draw->DrawBox(world_obb.center.AsFloat(),
                                             world_obb.half_extents.AsFloat(),
                                             world_obb.rotation.AsFloat());
                    } break;
                    case Shape::Capsule: {
                        Capsule world_capsule =
                            WorldCapsule(_capsules.get(shape.shape_type_id), body);
                        _debug_draw->DrawCapsule(world_capsule.start.AsFloat(),
                                                 world_capsule.end.AsFloat(),
                                                 static_cast<float>(world_capsule.radius));
                    } break;
                    default:
                        break;
                    }
                }
            }
        }
    }

    // Contacts
    if (flags & DrawFlag_Contacts) {
        for (uint32_t contact_idx = 0; contact_idx < _contacts.size(); contact_idx++) {
            const ContactPair& contact = _contacts[contact_idx];
            Vec3F point = contact.point.AsFloat();
            _debug_draw->DrawPoint(point, 5.0f);

            Vec3F normal = contact.normal.AsFloat();
            _debug_draw->DrawLine(
                point, Vec3F(point.x + normal.x, point.y + normal.y, point.z + normal.z));
        }
    }
}

Sphere World::WorldSphere(const Sphere& local, const Body& body) const {
    Sphere world;
    world.center = body.rotation.TransformPoint(local.center, body.position);
    world.radius = local.radius;
    return world;
}

OBB World::WorldOBB(const OBB& local, const Body& body) const {
    OBB world;
    world.center = body.rotation.TransformPoint(local.center, body.position);
    world.rotation = body.rotation * local.rotation;
    world.half_extents = local.half_extents;
    return world;
}

Capsule World::WorldCapsule(const Capsule& local, const Body& body) const {
    Capsule world;
    world.start = body.rotation.TransformPoint(local.start, body.position);
    world.end = body.rotation.TransformPoint(local.end, body.position);
    world.radius = local.radius;
    return world;
}

static constexpr uint8_t ShapePair(uint8_t a, uint8_t b) {
    return (a << 2) | b;
}

CollisionResult World::CollideShapes(const WorldShape& a, const WorldShape& b, bool planar) {
    // normalize order so first.type <= second.type (OBB=1 < Sphere=2 < Capsule=3)
    bool swapped = a.type > b.type;
    const WorldShape& first = swapped ? b : a;
    const WorldShape& second = swapped ? a : b;

    CollisionResult result;
    switch (ShapePair(first.type, second.type)) {
    case ShapePair(Shape::OBB, Shape::OBB): {
        result = Algo::CollideOBBs(first.obb, second.obb, planar);
    } break;
    case ShapePair(Shape::OBB, Shape::Sphere): {
        result = Algo::CollideSphereOBB(second.sphere, first.obb);
        swapped = !swapped;
    } break;
    case ShapePair(Shape::OBB, Shape::Capsule): {
        result = Algo::CollideCapsuleOBB(second.capsule, first.obb);
        swapped = !swapped;
    } break;
    case ShapePair(Shape::Sphere, Shape::Sphere): {
        result = Algo::CollideSpheres(first.sphere, second.sphere);
    } break;
    case ShapePair(Shape::Sphere, Shape::Capsule): {
        result = Algo::CollideSphereCapsule(first.sphere, second.capsule);
    } break;
    case ShapePair(Shape::Capsule, Shape::Capsule): {
        result = Algo::CollideCapsules(first.capsule, second.capsule);
    } break;
    default:
        return result;
    }

    if (swapped)
        result.normal = Vec3(Unit{0}, Unit{0}, Unit{0}) - result.normal;
    return result;
}

void World::CheckCollisions() {
    _contacts.clear();
    _group_aabbs.clear();

    BuildGroupAABBs();
    SortSweepOrder();
    FindOverlappingPairs();

    for (uint64_t pair : _pairs) {
        const GroupAABB& first = _group_aabbs[uint32_t(pair >> 32)];
        const GroupAABB& second = _group_aabbs[uint32_t(pair)];
        NarrowphaseGroupPair(first, second);
    }
}

void World::BuildGroupAABBs() {
    _world_shapes.clear();
    const uint32_t group_count = _shape_groups.active_size();
    for (uint32_t i = 0; i < group_count; i++) {
        Identifier group_id = _shape_groups.entity_id(i);
        const ShapeGroup& group = _shape_groups.get(group_id);
        const Body& body = _bodies.get(group.owner_body);

        GroupAABB group_aabb;
        group_aabb.group_id = group_id;
        group_aabb.owner_body = group.owner_body;
        group_aabb.layer = group.layer;
        group_aabb.mask = group.mask;
        group_aabb.is_static = body.is_static;
        group_aabb.is_trigger = group.is_trigger;
        group_aabb.first_shape = _world_shapes.size();

        if (group.link_shapes != INVALID_ID) {
            const Link& link = _links.get(group.link_shapes);
            for (size_t child = 0; child < Link::NUM_LINKS; child++) {
                Identifier shape_id = link.children[child];
                if (shape_id == INVALID_ID || !_shapes.contains(shape_id))
                    continue;

                const Shape& shape = _shapes.get(shape_id);
                WorldShape world_shape;
                world_shape.shape_id = shape_id;
                world_shape.type = shape.type;
                AABB shape_aabb;
                switch (shape.type) {
                case Shape::Sphere:
                    world_shape.sphere = WorldSphere(_spheres.get(shape.shape_type_id), body);
                    shape_aabb = Algo::ComputeAABB(world_shape.sphere);
                    break;
                case Shape::Capsule:
                    world_shape.capsule = WorldCapsule(_capsules.get(shape.shape_type_id), body);
                    shape_aabb = Algo::ComputeAABB(world_shape.capsule);
                    break;
                case Shape::OBB:
                    world_shape.obb = WorldOBB(_obbs.get(shape.shape_type_id), body);
                    shape_aabb = Algo::ComputeAABB(world_shape.obb);
                    break;
                default:
                    continue;
                }

                group_aabb.aabb = group_aabb.shape_count == 0
                                      ? shape_aabb
                                      : Algo::UnionAABB(group_aabb.aabb, shape_aabb);
                group_aabb.shape_count++;
                _world_shapes.push_back(world_shape);
            }
        }
        _group_aabbs.push_back(group_aabb);
    }
}

void World::SortSweepOrder() {
    const uint32_t count = _group_aabbs.size();
    if (_sweep_order.size() != count) {
        _sweep_order.clear();
        for (uint32_t i = 0; i < count; i++) {
            _sweep_order.push_back(i);
        }
    }

    auto before = [this](uint32_t a, uint32_t b) {
        Unit min_a = _group_aabbs[a].aabb.min.x;
        Unit min_b = _group_aabbs[b].aabb.min.x;
        return min_a < min_b || (min_a == min_b && a < b);
    };

    for (uint32_t i = 1; i < count; i++) {
        uint32_t index = _sweep_order[i];
        uint32_t j = i;
        while (j > 0 && before(index, _sweep_order[j - 1])) {
            _sweep_order[j] = _sweep_order[j - 1];
            j--;
        }
        _sweep_order[j] = index;
    }
}

void World::FindOverlappingPairs() {
    _pairs.clear();
    const uint32_t count = _sweep_order.size();
    for (uint32_t i = 0; i < count; i++) {
        uint32_t a = _sweep_order[i];
        const GroupAABB& group_a = _group_aabbs[a];
        for (uint32_t j = i + 1; j < count; j++) {
            uint32_t b = _sweep_order[j];
            const GroupAABB& group_b = _group_aabbs[b];
            if (group_a.aabb.max.x < group_b.aabb.min.x) {
                break;
            }
            if (group_a.owner_body == group_b.owner_body ||
                (group_a.is_static && group_b.is_static) || (group_a.layer & group_b.mask) == 0 ||
                (group_b.layer & group_a.mask) == 0 ||
                !Algo::OverlapAABB(group_a.aabb, group_b.aabb)) {
                continue;
            }
            uint64_t low = a < b ? a : b;
            uint64_t high = a < b ? b : a;
            _pairs.push_back((low << 32) | high);
        }
    }
    std::sort(_pairs.begin(), _pairs.end());
}

void World::NarrowphaseGroupPair(const GroupAABB& group_a, const GroupAABB& group_b) {
    for (uint32_t a = 0; a < group_a.shape_count; a++) {
        const WorldShape& shape_a = _world_shapes[group_a.first_shape + a];
        for (uint32_t b = 0; b < group_b.shape_count; b++) {
            const WorldShape& shape_b = _world_shapes[group_b.first_shape + b];

            CollisionResult result =
                CollideShapes(shape_a, shape_b, _dimensions == Dimensions::Two);
            if (result.hit) {
                ContactPair contact;
                contact.body_a = group_a.owner_body;
                contact.body_b = group_b.owner_body;
                contact.shape_a = shape_a.shape_id;
                contact.shape_b = shape_b.shape_id;
                contact.normal = result.normal;
                contact.point = result.point;
                contact.depth = result.depth;
                contact.is_trigger = group_a.is_trigger || group_b.is_trigger;
                _contacts.push_back(contact);
            }
        }
    }
}

void Link::Reset() {
    for (size_t i = 0; i < NUM_LINKS; i++) {
        children[i] = INVALID_ID;
    }
}
} // namespace GekkoPhysics
