#include "gekko_algo.h"
#include "gekkophysics.h"

#include <algorithm>
#include <bit>

#define XXH_INLINE_ALL
#include "xxhash.h"

namespace GekkoPhysics {
namespace {
const Unit ZERO{0};
const Unit ONE{1};
const Unit HALF = ONE / Unit{2};
const Unit POSITION_SLOP = Unit{1} / Unit{100};
const Unit POSITION_CORRECTION = Unit{1} / Unit{5};
const Unit BOUNCE_THRESHOLD{1};
const int MAX_SWEEP_STEPS = 64;
const int SWEEP_BISECTIONS = 16;
const Unit QUERY_MARGIN = Unit{1} / Unit{64};
const Unit QUERY_FRACTION_MARGIN = Unit::from_raw_value(16);
const uint32_t PARALLEL_SHAPES = 1000;
const uint32_t SAVE_SECTIONS = 4;
const uint32_t TASKS_PER_THREAD = 4;
const int MIN_CELL_SHIFT = 8;
const int32_t MAX_CELL_SPAN = 4;

uint32_t CellHash(int32_t x, int32_t y, int32_t z) {
    uint64_t hash = (uint64_t(uint32_t(x)) | uint64_t(uint32_t(y)) << 32) * 0x9e3779b97f4a7c15ull;
    hash ^= uint64_t(uint32_t(z)) * 0xc2b2ae3d27d4eb4full;
    hash ^= hash >> 29;
    return uint32_t((hash * 0xbf58476d1ce4e5b9ull) >> 32);
}

bool Touching(const AABB& a, const AABB& b) {
    return (a.min.x <= b.max.x) & (b.min.x <= a.max.x) & (a.min.y <= b.max.y) &
           (b.min.y <= a.max.y) & (a.min.z <= b.max.z) & (b.min.z <= a.max.z);
}

uint32_t ChunkStart(uint32_t count, uint32_t chunks, uint32_t chunk) {
    return uint32_t(uint64_t(count) * chunk / chunks);
}

int32_t Cell(Unit value, int shift) {
    return int32_t(value.raw_value() >> shift);
}

GEKKO_FORCE_INLINE Unit ClampUnit(Unit value, int64_t limit) {
    return clamp(value, Unit{-limit}, Unit{limit});
}

GEKKO_FORCE_INLINE Vec3 ClampVec(const Vec3& v, int64_t limit) {
    return Vec3(ClampUnit(v.x, limit), ClampUnit(v.y, limit), ClampUnit(v.z, limit));
}

Unit ClampSize(Unit value) {
    return clamp(value, MIN_SHAPE_SIZE, Unit{MAX_SHAPE_SIZE});
}

Vec3 Negate(const Vec3& v) {
    return Vec3(ZERO - v.x, ZERO - v.y, ZERO - v.z);
}

uint64_t PairKey(ShapeId a, ShapeId b) {
    uint64_t low = uint32_t(a < b ? a : b);
    uint64_t high = uint32_t(a < b ? b : a);
    return (low << 32) | high;
}

const uint64_t SAVE_VERSION = 3;
const uint32_t MAX_SAVED_CONTACTS = 1u << 24;

GEKKO_FORCE_INLINE void WriteUnit(StateWriter& writer, Unit value) {
    writer.WriteSigned(value.raw_value());
}

GEKKO_FORCE_INLINE Unit ReadUnit(StateReader& reader) {
    return Unit::from_raw_value(reader.ReadSigned());
}

GEKKO_FORCE_INLINE void WriteVec3(StateWriter& writer, const Vec3& v) {
    WriteUnit(writer, v.x);
    WriteUnit(writer, v.y);
    WriteUnit(writer, v.z);
}

GEKKO_FORCE_INLINE Vec3 ReadVec3(StateReader& reader) {
    Unit x = ReadUnit(reader);
    Unit y = ReadUnit(reader);
    Unit z = ReadUnit(reader);
    return Vec3(x, y, z);
}

GEKKO_FORCE_INLINE void WriteMat3(StateWriter& writer, const Mat3& m) {
    bool identity = m == Mat3();
    writer.Write(identity ? 0 : 1);
    if (!identity) {
        for (const Vec3& column : m.cols) {
            WriteVec3(writer, column);
        }
    }
}

Mat3 ReadMat3(StateReader& reader) {
    Mat3 m;
    if (reader.Read() != 0) {
        for (Vec3& column : m.cols) {
            column = ClampVec(ReadVec3(reader), 2);
        }
    }
    return m;
}

GEKKO_FORCE_INLINE void WriteId(StateWriter& writer, int32_t id) {
    writer.Write(uint64_t(int64_t(id) + 1));
}

GEKKO_FORCE_INLINE int32_t ReadId(StateReader& reader) {
    return int32_t(int64_t(reader.ReadCount(uint32_t(INT32_MAX))) - 1);
}

template <typename E> E ReadEnum(StateReader& reader, E last) {
    return E(reader.ReadCount(uint32_t(last)));
}

GEKKO_FORCE_INLINE void WriteBody(StateWriter& writer, const Body& body) {
    WriteVec3(writer, body.position);
    WriteVec3(writer, body.velocity);
    WriteMat3(writer, body.rotation);
    WriteUnit(writer, body.inverse_mass);
    WriteUnit(writer, body.gravity_scale);
    WriteUnit(writer, body.linear_damping);
    writer.Write(body.user_data);
    WriteId(writer, body.first_group);
    writer.Write(uint64_t(body.type));
    writer.Write(body.can_sleep ? 1 : 0);
    writer.Write(body.manual ? 1 : 0);
    writer.Write(body.is_sleeping ? 1 : 0);
    writer.Write(body.still_ticks);
}

void ReadBody(StateReader& reader, Body& body) {
    body.position = ClampVec(ReadVec3(reader), MAX_COORDINATE);
    body.velocity = ClampVec(ReadVec3(reader), MAX_SPEED);
    body.rotation = ReadMat3(reader);
    body.inverse_mass = clamp(ReadUnit(reader), ZERO, ONE / MIN_MASS);
    body.gravity_scale = ClampUnit(ReadUnit(reader), MAX_SPEED);
    body.linear_damping = clamp(ReadUnit(reader), ZERO, Unit{MAX_SPEED});
    body.user_data = reader.Read();
    body.first_group = ReadId(reader);
    body.type = ReadEnum(reader, BodyType::Dynamic);
    body.can_sleep = reader.ReadCount(1) != 0;
    body.manual = reader.ReadCount(1) != 0 && body.type == BodyType::Kinematic;
    body.is_sleeping = reader.ReadCount(1) != 0;
    body.still_ticks = uint8_t(reader.ReadCount(SLEEP_TICKS));
}

GEKKO_FORCE_INLINE void WriteGroup(StateWriter& writer, const ShapeGroup& group) {
    WriteId(writer, group.body);
    WriteId(writer, group.next_group);
    WriteId(writer, group.first_shape);
    writer.Write(group.layer);
    writer.Write(ALL_LAYERS ^ group.mask);
    writer.Write((group.is_trigger ? 1 : 0) | (group.enabled ? 2 : 0));
}

void ReadGroup(StateReader& reader, ShapeGroup& group) {
    group.body = ReadId(reader);
    group.next_group = ReadId(reader);
    group.first_shape = ReadId(reader);
    group.layer = reader.ReadCount(UINT32_MAX);
    group.mask = ALL_LAYERS ^ reader.ReadCount(UINT32_MAX);
    const uint32_t flags = reader.ReadCount(3);
    group.is_trigger = (flags & 1) != 0;
    group.enabled = (flags & 2) != 0;
}

GEKKO_FORCE_INLINE void WriteShape(StateWriter& writer, const Shape& shape) {
    WriteVec3(writer, shape.center);
    WriteMat3(writer, shape.rotation);
    WriteVec3(writer, shape.half_extents);
    WriteUnit(writer, shape.radius);
    WriteUnit(writer, shape.height);
    WriteUnit(writer, shape.friction);
    WriteUnit(writer, shape.restitution);
    WriteId(writer, shape.body);
    WriteId(writer, shape.group);
    WriteId(writer, shape.next_shape);
    writer.Write(uint64_t(shape.type));
}

void ReadShape(StateReader& reader, Shape& shape) {
    shape.center = ClampVec(ReadVec3(reader), MAX_SHAPE_SIZE);
    shape.rotation = ReadMat3(reader);
    Vec3 half_extents = ReadVec3(reader);
    shape.half_extents =
        Vec3(ClampSize(half_extents.x), ClampSize(half_extents.y), ClampSize(half_extents.z));
    shape.radius = clamp(ReadUnit(reader), MIN_SHAPE_SIZE, Unit{MAX_SHAPE_SIZE / 2});
    shape.height = clamp(ReadUnit(reader), shape.radius * 2, Unit{MAX_SHAPE_SIZE});
    shape.friction = clamp(ReadUnit(reader), ZERO, Unit{MAX_SHAPE_SIZE});
    shape.restitution = clamp(ReadUnit(reader), ZERO, ONE);
    shape.body = ReadId(reader);
    shape.group = ReadId(reader);
    shape.next_shape = ReadId(reader);
    shape.type = ReadEnum(reader, ShapeType::Capsule);
}

GEKKO_FORCE_INLINE void WriteContact(StateWriter& writer, const Contact& contact) {
    WriteId(writer, contact.body_a);
    WriteId(writer, contact.body_b);
    WriteId(writer, contact.group_a);
    WriteId(writer, contact.group_b);
    WriteId(writer, contact.shape_a);
    WriteId(writer, contact.shape_b);
    WriteVec3(writer, contact.normal);
    WriteVec3(writer, contact.point);
    WriteUnit(writer, contact.depth);
    WriteUnit(writer, contact.normal_impulse);
    WriteUnit(writer, contact.tangent_impulses[0]);
    WriteUnit(writer, contact.tangent_impulses[1]);
    writer.Write(contact.is_trigger ? 1 : 0);
}

Contact ReadContact(StateReader& reader) {
    Contact contact;
    contact.body_a = ReadId(reader);
    contact.body_b = ReadId(reader);
    contact.group_a = ReadId(reader);
    contact.group_b = ReadId(reader);
    contact.shape_a = ReadId(reader);
    contact.shape_b = ReadId(reader);
    contact.normal = ClampVec(ReadVec3(reader), 2);
    contact.point = ClampVec(ReadVec3(reader), MAX_COORDINATE);
    contact.depth = ClampUnit(ReadUnit(reader), MAX_SHAPE_SIZE * 4);
    contact.normal_impulse = ClampUnit(ReadUnit(reader), MAX_SPEED);
    contact.tangent_impulses[0] = ClampUnit(ReadUnit(reader), MAX_SPEED);
    contact.tangent_impulses[1] = ClampUnit(ReadUnit(reader), MAX_SPEED);
    contact.is_trigger = reader.ReadCount(1) != 0;
    return contact;
}

bool IsConsistent(const SparseSet<BodyId, Body>& bodies,
                  const SparseSet<ShapeGroupId, ShapeGroup>& groups,
                  const SparseSet<ShapeId, Shape>& shapes,
                  const Vec<Contact>& contacts) {
    if (bodies.disabled_size() != 0 || groups.disabled_size() != 0 || shapes.disabled_size() != 0) {
        return false;
    }
    uint32_t linked_groups = 0;
    uint32_t linked_shapes = 0;
    for (uint32_t i = 0; i < bodies.size(); i++) {
        BodyId body_id = bodies.entity_id(i);
        for (ShapeGroupId group_id = bodies.get(body_id).first_group; group_id != INVALID_ID;
             group_id = groups.get(group_id).next_group) {
            if (!groups.contains(group_id) || groups.get(group_id).body != body_id ||
                ++linked_groups > groups.size()) {
                return false;
            }
            for (ShapeId id = groups.get(group_id).first_shape; id != INVALID_ID;
                 id = shapes.get(id).next_shape) {
                if (!shapes.contains(id) || shapes.get(id).group != group_id ||
                    shapes.get(id).body != body_id || ++linked_shapes > shapes.size()) {
                    return false;
                }
            }
        }
    }
    if (linked_groups != groups.size() || linked_shapes != shapes.size()) {
        return false;
    }
    auto owns = [&](BodyId body, ShapeGroupId group, ShapeId shape) {
        return shapes.contains(shape) && shapes.get(shape).group == group &&
               shapes.get(shape).body == body;
    };
    for (const Contact& contact : contacts) {
        if (!owns(contact.body_a, contact.group_a, contact.shape_a) ||
            !owns(contact.body_b, contact.group_b, contact.shape_b)) {
            return false;
        }
    }
    return true;
}

ContactEvent MakeEvent(const Contact& contact) {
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

const int MAX_DEPENETRATION_PASSES = 4;

uint64_t PairKey(const Contact& contact) {
    return PairKey(contact.shape_a, contact.shape_b);
}

Shape MakeShape(const ShapeDef& def) {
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

bool LayersMatch(const ShapeGroup& a, const ShapeGroup& b) {
    return (a.mask & b.layer) != 0 || (b.mask & a.layer) != 0;
}

bool Anywhere(const Vec3&, Unit) {
    return true;
}

bool Closer(Unit fraction, ShapeId shape, const RayHit& best) {
    return fraction < best.fraction || (fraction == best.fraction && shape < best.shape);
}

void Tangents(const Vec3& normal, bool planar, Vec3& first, Vec3& second) {
    if (planar) {
        first = Vec3(ZERO - normal.y, normal.x, ZERO);
        second = Vec3();
        return;
    }
    Vec3 axis = abs(normal.x) < HALF ? Vec3(ONE, ZERO, ZERO) : Vec3(ZERO, ONE, ZERO);
    first = normalize(normal.Cross(axis));
    second = normal.Cross(first);
}
} // namespace

ShapeDef ShapeDef::Sphere(Unit radius, Vec3 center) {
    ShapeDef def;
    def.type = ShapeType::Sphere;
    def.radius = radius;
    def.center = center;
    return def;
}

ShapeDef ShapeDef::Box(Vec3 half_extents, Vec3 center, Mat3 rotation) {
    ShapeDef def;
    def.type = ShapeType::Box;
    def.half_extents = half_extents;
    def.center = center;
    def.rotation = rotation;
    return def;
}

ShapeDef ShapeDef::Capsule(Unit radius, Unit height, Vec3 center, Mat3 rotation) {
    ShapeDef def;
    def.type = ShapeType::Capsule;
    def.radius = radius;
    def.height = height;
    def.center = center;
    def.rotation = rotation;
    return def;
}

World::World(const WorldDef& def) : _def(def) {
    if (_def.ticks_per_second < ONE) {
        _def.ticks_per_second = ONE;
    }
    if (_def.solver_iterations == 0) {
        _def.solver_iterations = 1;
    }
    if (_def.thread_count == 0) {
        _def.thread_count = 1;
    }
    _def.gravity = ClampVec(_def.gravity, MAX_SPEED);
}

BodyId World::CreateBody(const BodyDef& def) {
    Body body;
    body.type = def.type;
    body.position = ClampVec(def.position, MAX_COORDINATE);
    body.velocity = def.type == BodyType::Static ? Vec3() : ClampVec(def.velocity, MAX_SPEED);
    body.rotation = def.rotation;
    body.gravity_scale = def.gravity_scale;
    body.linear_damping = def.linear_damping < ZERO ? ZERO : def.linear_damping;
    body.user_data = def.user_data;
    body.can_sleep = def.can_sleep;
    body.manual = def.manual && def.type == BodyType::Kinematic;
    if (IsPlanar()) {
        body.position.z = ZERO;
        body.velocity.z = ZERO;
    }
    BodyId id = _bodies.insert(body);
    if (id != INVALID_ID) {
        SetMass(id, def.mass);
    }
    return id;
}

void World::DestroyBody(BodyId id) {
    if (!_bodies.contains(id)) {
        return;
    }
    WakeTouching(id);
    ShapeGroupId group = _bodies.get(id).first_group;
    while (group != INVALID_ID) {
        ShapeGroup& current = _groups.get(group);
        ShapeGroupId next = current.next_group;
        RemoveGroupShapes(current);
        _groups.remove(group);
        group = next;
    }
    _bodies.remove(id);

    DropContacts(
        [id](const Contact& contact) { return contact.body_a == id || contact.body_b == id; });
}

void World::RemoveGroupShapes(ShapeGroup& group) {
    ShapeId shape = group.first_shape;
    while (shape != INVALID_ID) {
        ShapeId next = _shapes.get(shape).next_shape;
        _shapes.remove(shape);
        shape = next;
    }
    group.first_shape = INVALID_ID;
}

template <typename Match> void World::DropContacts(Match match) {
    Vec<Contact> kept;
    for (const Contact& contact : _contacts) {
        if (match(contact)) {
            _pending_ends.push_back(MakeEvent(contact));
        } else {
            kept.push_back(contact);
        }
    }
    _contacts = kept;
}

bool World::IsValid(BodyId id) const {
    return _bodies.contains(id);
}

Body& World::GetBody(BodyId id) {
    return _bodies.get(id);
}

const Body& World::GetBody(BodyId id) const {
    return _bodies.get(id);
}

void World::SetMass(BodyId id, Unit mass) {
    if (!_bodies.contains(id)) {
        return;
    }
    Body& body = _bodies.get(id);
    body.inverse_mass = body.IsDynamic() ? ONE / (mass < MIN_MASS ? MIN_MASS : mass) : ZERO;
}

void World::WakeBody(BodyId id) {
    if (_bodies.contains(id)) {
        Body& body = _bodies.get(id);
        body.is_sleeping = false;
        body.still_ticks = 0;
    }
}

void World::WakeTouching(BodyId id) {
    WakeBody(id);
    for (const Contact& contact : _contacts) {
        if (contact.body_a == id) {
            WakeBody(contact.body_b);
        } else if (contact.body_b == id) {
            WakeBody(contact.body_a);
        }
    }
}

uint32_t World::BodyCount() const {
    return _bodies.active_size();
}

ShapeGroupId World::AddShapeGroup(BodyId body, const ShapeGroupDef& def) {
    if (!_bodies.contains(body)) {
        return INVALID_ID;
    }
    ShapeGroup group;
    group.body = body;
    group.next_group = _bodies.get(body).first_group;
    group.layer = def.layer;
    group.mask = def.mask;
    group.is_trigger = def.is_trigger;
    group.enabled = def.enabled;
    ShapeGroupId id = _groups.insert(group);
    if (id != INVALID_ID) {
        _bodies.get(body).first_group = id;
    }
    return id;
}

void World::RemoveShapeGroup(ShapeGroupId id) {
    if (!_groups.contains(id)) {
        return;
    }
    ShapeGroup& group = _groups.get(id);
    WakeTouching(group.body);
    RemoveGroupShapes(group);
    Body& body = _bodies.get(group.body);
    if (body.first_group == id) {
        body.first_group = group.next_group;
    } else {
        ShapeGroupId previous = body.first_group;
        while (_groups.get(previous).next_group != id) {
            previous = _groups.get(previous).next_group;
        }
        _groups.get(previous).next_group = group.next_group;
    }
    _groups.remove(id);

    DropContacts(
        [id](const Contact& contact) { return contact.group_a == id || contact.group_b == id; });
}

bool World::IsValidShapeGroup(ShapeGroupId id) const {
    return _groups.contains(id);
}

const ShapeGroup& World::GetShapeGroup(ShapeGroupId id) const {
    return _groups.get(id);
}

GroupList World::BodyGroups(BodyId body) const {
    return GroupList(this, _bodies.contains(body) ? _bodies.get(body).first_group : INVALID_ID);
}

void World::SetGroupFilter(ShapeGroupId id, uint32_t layer, uint32_t mask, bool is_trigger) {
    if (!_groups.contains(id)) {
        return;
    }
    ShapeGroup& group = _groups.get(id);
    if (group.layer == layer && group.mask == mask && group.is_trigger == is_trigger) {
        return;
    }
    group.layer = layer;
    group.mask = mask;
    group.is_trigger = is_trigger;
    WakeTouching(group.body);
    WakeOverlapping(id);
    DropContacts([this, id](const Contact& contact) {
        if (contact.group_a != id && contact.group_b != id) {
            return false;
        }
        const ShapeGroup& changed = _groups.get(id);
        const ShapeGroup& other =
            _groups.get(contact.group_a == id ? contact.group_b : contact.group_a);
        return !LayersMatch(changed, other) ||
               contact.is_trigger != (changed.is_trigger || other.is_trigger);
    });
}

void World::SetGroupEnabled(ShapeGroupId id, bool enabled) {
    if (!_groups.contains(id) || _groups.get(id).enabled == enabled) {
        return;
    }
    _groups.get(id).enabled = enabled;
    WakeTouching(_groups.get(id).body);
    if (enabled) {
        WakeOverlapping(id);
    } else {
        DropContacts([id](const Contact& contact) {
            return contact.group_a == id || contact.group_b == id;
        });
    }
}

ShapeId World::AddShape(BodyId body, const ShapeDef& def) {
    if (!_bodies.contains(body)) {
        return INVALID_ID;
    }
    ShapeGroupId oldest = INVALID_ID;
    for (ShapeGroupId group : BodyGroups(body)) {
        oldest = group;
    }
    return AddGroupShape(oldest == INVALID_ID ? AddShapeGroup(body) : oldest, def);
}

ShapeId World::AddGroupShape(ShapeGroupId group_id, const ShapeDef& def) {
    if (!_groups.contains(group_id)) {
        return INVALID_ID;
    }
    ShapeGroup& group = _groups.get(group_id);
    Shape shape = MakeShape(def);
    shape.body = group.body;
    shape.group = group_id;
    shape.next_shape = group.first_shape;

    WakeTouching(group.body);
    ShapeId id = _shapes.insert(shape);
    if (id != INVALID_ID) {
        group.first_shape = id;
    }
    return id;
}

void World::RemoveShape(ShapeId id) {
    if (!_shapes.contains(id)) {
        return;
    }
    const Shape& shape = _shapes.get(id);
    WakeTouching(shape.body);
    ShapeGroup& group = _groups.get(shape.group);
    if (group.first_shape == id) {
        group.first_shape = shape.next_shape;
    } else {
        ShapeId previous = group.first_shape;
        while (_shapes.get(previous).next_shape != id) {
            previous = _shapes.get(previous).next_shape;
        }
        _shapes.get(previous).next_shape = shape.next_shape;
    }
    _shapes.remove(id);

    DropContacts(
        [id](const Contact& contact) { return contact.shape_a == id || contact.shape_b == id; });
}

bool World::IsValidShape(ShapeId id) const {
    return _shapes.contains(id);
}

ShapeList World::BodyShapes(BodyId body) const {
    return ShapeList(
        this, _bodies.contains(body) ? _bodies.get(body).first_group : INVALID_ID, true);
}

ShapeList World::GroupShapes(ShapeGroupId group) const {
    return ShapeList(this, _groups.contains(group) ? group : INVALID_ID, false);
}

GroupList::GroupList(const World* world, ShapeGroupId first) : _world(world), _first(first) {}

GroupList::Iterator GroupList::begin() const {
    return Iterator(_world, _first);
}

GroupList::Iterator GroupList::end() const {
    return Iterator(_world, INVALID_ID);
}

GroupList::Iterator::Iterator(const World* world, ShapeGroupId id) : _world(world), _id(id) {}

ShapeGroupId GroupList::Iterator::operator*() const {
    return _id;
}

GroupList::Iterator& GroupList::Iterator::operator++() {
    _id = _world->GetShapeGroup(_id).next_group;
    return *this;
}

GroupList::Iterator GroupList::Iterator::operator++(int) {
    Iterator previous = *this;
    ++*this;
    return previous;
}

bool GroupList::Iterator::operator==(const Iterator& other) const {
    return _id == other._id;
}

ShapeList::ShapeList(const World* world, ShapeGroupId first, bool whole_body)
    : _world(world), _first(first), _whole_body(whole_body) {}

ShapeList::Iterator ShapeList::begin() const {
    return Iterator(_world, _first, _whole_body);
}

ShapeList::Iterator ShapeList::end() const {
    return Iterator(_world, INVALID_ID, false);
}

ShapeList::Iterator::Iterator(const World* world, ShapeGroupId group, bool whole_body)
    : _world(world), _group(group), _whole_body(whole_body) {
    _id = group == INVALID_ID ? INVALID_ID : world->GetShapeGroup(group).first_shape;
    SkipEmptyGroups();
}

void ShapeList::Iterator::SkipEmptyGroups() {
    while (_whole_body && _id == INVALID_ID && _group != INVALID_ID) {
        _group = _world->GetShapeGroup(_group).next_group;
        if (_group != INVALID_ID) {
            _id = _world->GetShapeGroup(_group).first_shape;
        }
    }
}

ShapeId ShapeList::Iterator::operator*() const {
    return _id;
}

ShapeList::Iterator& ShapeList::Iterator::operator++() {
    _id = _world->GetShape(_id).next_shape;
    SkipEmptyGroups();
    return *this;
}

ShapeList::Iterator ShapeList::Iterator::operator++(int) {
    Iterator previous = *this;
    ++*this;
    return previous;
}

bool ShapeList::Iterator::operator==(const Iterator& other) const {
    return _id == other._id;
}

Shape& World::GetShape(ShapeId id) {
    return _shapes.get(id);
}

const Shape& World::GetShape(ShapeId id) const {
    return _shapes.get(id);
}

void World::WakeOverlapping(ShapeGroupId id) {
    const ShapeGroup& group = _groups.get(id);
    if (group.first_shape == INVALID_ID) {
        return;
    }
    const Body& body = _bodies.get(group.body);
    AABB bounds = ComputeAABB(MakeWorldShape(_shapes.get(group.first_shape), body));
    for (ShapeId shape : GroupShapes(id)) {
        bounds = Algo::UnionAABB(bounds, ComputeAABB(MakeWorldShape(_shapes.get(shape), body)));
    }
    QueryFilter filter;
    filter.include_triggers = true;
    filter.exclude_body = group.body;
    VisitShapes(bounds, filter, Anywhere, [this](const WorldShape&, const Shape& other) {
        WakeBody(other.body);
    });
}

std::span<const Contact> World::GetContacts() const {
    return {_contacts.data(), _contacts.size()};
}

std::span<const ContactEvent> World::GetContactBegins() const {
    return {_begins.data(), _begins.size()};
}

std::span<const ContactEvent> World::GetContactEnds() const {
    return {_ends.data(), _ends.size()};
}

const WorldDef& World::GetDef() const {
    return _def;
}

void World::SetGravity(const Vec3& gravity) {
    _def.gravity = ClampVec(gravity, MAX_SPEED);
}

bool World::IsPlanar() const {
    return _def.type == WorldType::World2D;
}

void World::SaveSection(StateWriter& writer, uint32_t section, uint32_t first, uint32_t end) const {
    switch (section) {
    case 0:
        _bodies.write_entries(writer, WriteBody, first, end);
        break;
    case 1:
        _groups.write_entries(writer, WriteGroup, first, end);
        break;
    case 2:
        _shapes.write_entries(writer, WriteShape, first, end);
        break;
    default:
        for (uint32_t i = first; i < end; i++) {
            WriteContact(writer, _contacts[i]);
        }
        break;
    }
}

void World::SaveChunks(StateWriter& writer, uint32_t section, uint32_t chunks) const {
    for (uint32_t chunk = 0; chunk < chunks; chunk++) {
        writer.WriteBytes(_save_chunks[section * chunks + chunk]);
    }
}

void World::Save(Vec<uint8_t>& out) const {
    const uint32_t sizes[SAVE_SECTIONS] = {
        _bodies.size(), _groups.size(), _shapes.size(), _contacts.size()};
    const uint32_t chunks = TaskCount();
    if (chunks > 1) {
        _save_chunks.resize(SAVE_SECTIONS * chunks);
        Parallel(SAVE_SECTIONS * chunks, [&](uint32_t task) {
            const uint32_t section = task / chunks;
            const uint32_t chunk = task % chunks;
            _save_chunks[task].clear();
            StateWriter writer(_save_chunks[task]);
            SaveSection(writer,
                        section,
                        ChunkStart(sizes[section], chunks, chunk),
                        ChunkStart(sizes[section], chunks, chunk + 1));
        });
    }
    StateWriter writer(out);
    writer.Write(SAVE_VERSION);
    WriteVec3(writer, _def.gravity);
    if (chunks == 1) {
        _bodies.write(writer, WriteBody);
        _groups.write(writer, WriteGroup);
        _shapes.write(writer, WriteShape);
        writer.Write(_contacts.size());
        for (const Contact& contact : _contacts) {
            WriteContact(writer, contact);
        }
    } else {
        _bodies.write_header(writer);
        SaveChunks(writer, 0, chunks);
        _groups.write_header(writer);
        SaveChunks(writer, 1, chunks);
        _shapes.write_header(writer);
        SaveChunks(writer, 2, chunks);
        writer.Write(_contacts.size());
        SaveChunks(writer, 3, chunks);
    }
    writer.Write(_pending_ends.size());
    for (const ContactEvent& event : _pending_ends) {
        WriteId(writer, event.body_a);
        WriteId(writer, event.body_b);
        WriteId(writer, event.group_a);
        WriteId(writer, event.group_b);
        WriteId(writer, event.shape_a);
        WriteId(writer, event.shape_b);
        writer.Write(event.is_trigger ? 1 : 0);
    }
}

std::span<const uint8_t> World::Save() const {
    _saved.clear();
    Save(_saved);
    return {_saved.data(), _saved.size()};
}

bool World::Load(std::span<const uint8_t> data) {
    StateReader reader(data.data(), data.size());
    if (reader.Read() != SAVE_VERSION) {
        return false;
    }
    Vec3 gravity = ReadVec3(reader);
    if (!_loaded_bodies.read(reader, ReadBody) || !_loaded_groups.read(reader, ReadGroup) ||
        !_loaded_shapes.read(reader, ReadShape)) {
        return false;
    }
    _loaded_contacts.clear();
    const uint32_t contact_count = reader.ReadCount(MAX_SAVED_CONTACTS);
    for (uint32_t i = 0; i < contact_count && !reader.Failed(); i++) {
        _loaded_contacts.push_back(ReadContact(reader));
    }
    _loaded_ends.clear();
    const uint32_t pending_count = reader.ReadCount(MAX_SAVED_CONTACTS);
    for (uint32_t i = 0; i < pending_count && !reader.Failed(); i++) {
        ContactEvent event;
        event.body_a = ReadId(reader);
        event.body_b = ReadId(reader);
        event.group_a = ReadId(reader);
        event.group_b = ReadId(reader);
        event.shape_a = ReadId(reader);
        event.shape_b = ReadId(reader);
        event.is_trigger = reader.ReadCount(1) != 0;
        _loaded_ends.push_back(event);
    }
    if (reader.Failed() || !reader.AtEnd() ||
        !IsConsistent(_loaded_bodies, _loaded_groups, _loaded_shapes, _loaded_contacts)) {
        return false;
    }

    _def.gravity = ClampVec(gravity, MAX_SPEED);
    std::swap(_bodies, _loaded_bodies);
    std::swap(_groups, _loaded_groups);
    std::swap(_shapes, _loaded_shapes);
    std::swap(_contacts, _loaded_contacts);
    std::swap(_pending_ends, _loaded_ends);
    _begins.clear();
    _ends.clear();
    return true;
}

uint64_t World::Checksum() const {
    Vec<uint8_t> bytes;
    Save(bytes);
    return XXH3_64bits(bytes.data(), bytes.size());
}

void World::Step() {
    const Unit dt = ONE / _def.ticks_per_second;
    _wake_speed = length(_def.gravity) * dt + SLEEP_SPEED;
    IntegrateVelocities(dt);
    FindContacts();
    UpdateEvents();
    SolveVelocities();
    IntegratePositions(dt);
    SolvePositions();
    UpdateSleep();
}

void World::UpdateSleep() {
    uint32_t id_count = 0;
    for (uint32_t i = 0; i < _bodies.active_size(); i++) {
        id_count = std::max(id_count, uint32_t(_bodies.entity_id(i)) + 1);
    }
    _island_parents.resize(id_count);
    _island_still_ticks.assign(id_count, SLEEP_TICKS);

    for (uint32_t i = 0; i < _bodies.active_size(); i++) {
        BodyId id = _bodies.entity_id(i);
        Body& body = _bodies.get(id);
        _island_parents[id] = id;
        if (!body.IsDynamic() || body.is_sleeping) {
            continue;
        }
        bool still =
            body.can_sleep && body.velocity.Dot(body.velocity) <= SLEEP_SPEED * SLEEP_SPEED;
        body.still_ticks = still ? std::min<uint8_t>(body.still_ticks + 1, SLEEP_TICKS) : 0;
    }

    auto root = [this](int32_t id) {
        while (_island_parents[id] != id) {
            _island_parents[id] = _island_parents[_island_parents[id]];
            id = _island_parents[id];
        }
        return id;
    };

    for (const Contact& contact : _contacts) {
        if (contact.is_trigger || !_bodies.get(contact.body_a).IsDynamic() ||
            !_bodies.get(contact.body_b).IsDynamic()) {
            continue;
        }
        int32_t a = root(contact.body_a);
        int32_t b = root(contact.body_b);
        if (a != b) {
            _island_parents[std::max(a, b)] = std::min(a, b);
        }
    }

    for (uint32_t i = 0; i < _bodies.active_size(); i++) {
        BodyId id = _bodies.entity_id(i);
        const Body& body = _bodies.get(id);
        if (body.IsDynamic()) {
            uint8_t& island = _island_still_ticks[root(id)];
            island = std::min(island, body.still_ticks);
        }
    }

    for (uint32_t i = 0; i < _bodies.active_size(); i++) {
        BodyId id = _bodies.entity_id(i);
        Body& body = _bodies.get(id);
        if (!body.IsDynamic()) {
            continue;
        }
        bool sleep = _island_still_ticks[root(id)] >= SLEEP_TICKS;
        if (sleep && !body.is_sleeping) {
            body.velocity = Vec3();
        }
        if (!sleep && body.is_sleeping) {
            body.still_ticks = 0;
        }
        body.is_sleeping = sleep;
    }
}

void World::IntegrateVelocities(Unit dt) {
    for (Body& body : _bodies) {
        if (body.IsSleeping() && body.velocity != Vec3()) {
            body.is_sleeping = false;
            body.still_ticks = 0;
        }
        if (!body.IsAwakeDynamic()) {
            continue;
        }
        body.velocity += _def.gravity * (body.gravity_scale * dt);
        if (body.linear_damping > ZERO) {
            Unit keep = ONE - body.linear_damping * dt;
            body.velocity *= keep < ZERO ? ZERO : keep;
        }
        body.velocity = ClampVec(body.velocity, MAX_SPEED);
        if (IsPlanar()) {
            body.velocity.z = ZERO;
        }
    }
}

void World::IntegratePositions(Unit dt) {
    for (Body& body : _bodies) {
        if (body.type == BodyType::Static || body.IsSleeping()) {
            continue;
        }
        body.velocity = ClampVec(body.velocity, MAX_SPEED);
        if (body.manual) {
            continue;
        }
        body.position = ClampVec(body.position + body.velocity * dt, MAX_COORDINATE);
        if (IsPlanar()) {
            body.position.z = ZERO;
        }
    }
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

void World::BuildProxies() {
    _proxies.clear();
    _shape_slots.clear();
    const uint32_t group_count = _groups.active_size();
    const ShapeGroup* groups = _groups.begin();
    for (uint32_t i = 0; i < group_count; i++) {
        const ShapeGroup& group = groups[i];
        if (!group.enabled || group.first_shape == INVALID_ID) {
            continue;
        }
        const uint32_t body_index = _bodies.dense_index(group.body);
        const Body& body = _bodies.begin()[body_index];
        Proxy proxy;
        proxy.body = group.body;
        proxy.group = _groups.entity_id(i);
        proxy.layer = group.layer;
        proxy.mask = group.mask;
        proxy.first_shape = _shape_slots.size();
        proxy.body_index = body_index;
        proxy.body_type = body.type;
        proxy.is_awake = body.IsAwakeDynamic() || body.type == BodyType::Kinematic;
        proxy.is_trigger = group.is_trigger;
        for (ShapeId id = group.first_shape; id != INVALID_ID; id = _shapes.get(id).next_shape) {
            _shape_slots.push_back(_shapes.dense_index(id));
            proxy.shape_count++;
        }
        _proxies.push_back(proxy);
    }

    const uint32_t slot_count = _shape_slots.size();
    _world_shapes.resize(slot_count);
    _shape_bounds.resize(slot_count);
    _shape_proxies.resize(slot_count);
    const Body* bodies = _bodies.begin();
    const Shape* shapes = _shapes.begin();
    const uint32_t chunks = TaskCount();
    Parallel(chunks, [&](uint32_t chunk) {
        const uint32_t end = ChunkStart(_proxies.size(), chunks, chunk + 1);
        for (uint32_t p = ChunkStart(_proxies.size(), chunks, chunk); p < end; p++) {
            Proxy& proxy = _proxies[p];
            const Body& body = bodies[proxy.body_index];
            for (uint32_t slot = proxy.first_shape; slot < proxy.first_shape + proxy.shape_count;
                 slot++) {
                const uint32_t index = _shape_slots[slot];
                WorldShape& world = _world_shapes[slot];
                world = MakeWorldShape(shapes[index], body);
                world.id = _shapes.entity_id(index);
                _shape_bounds[slot] = ComputeAABB(world);
                _shape_proxies[slot] = p;
                proxy.bounds = slot == proxy.first_shape
                                   ? _shape_bounds[slot]
                                   : Algo::UnionAABB(proxy.bounds, _shape_bounds[slot]);
            }
        }
    });
}

void World::SortSweepOrder() {
    const uint32_t count = _proxies.size();
    auto before = [this](uint32_t a, uint32_t b) {
        Unit min_a = _proxies[a].bounds.min.x;
        Unit min_b = _proxies[b].bounds.min.x;
        return min_a < min_b || (min_a == min_b && a < b);
    };

    if (_sweep_order.size() != count) {
        _sweep_order.clear();
        for (uint32_t i = 0; i < count; i++) {
            _sweep_order.push_back(i);
        }
        std::sort(_sweep_order.begin(), _sweep_order.end(), before);
        return;
    }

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

void World::FindPairs() {
    const int shift = CellShift();
    FillGrid(shift);
    SortSweepOrder();
    const uint32_t chunks = TaskCount();
    _pair_batches.resize(chunks);
    const uint32_t bucket_count = _bucket_starts.size() - 1;
    const uint32_t large_count = _large_proxies.size();
    Parallel(chunks, [&](uint32_t chunk) {
        PairBatch& batch = _pair_batches[chunk];
        batch.pairs.clear();
        FindGridPairs(shift,
                      ChunkStart(bucket_count, chunks, chunk),
                      ChunkStart(bucket_count, chunks, chunk + 1),
                      batch);
        FindLargePairs(shift,
                       ChunkStart(large_count, chunks, chunk),
                       ChunkStart(large_count, chunks, chunk + 1),
                       batch);
        std::sort(batch.pairs.begin(), batch.pairs.end(), [](const Pair& x, const Pair& y) {
            return x.key < y.key;
        });
    });
    SortPairs();
}

void World::SortPairs() {
    _pairs.clear();
    _pair_runs.clear();
    for (const PairBatch& batch : _pair_batches) {
        _pair_runs.push_back(_pairs.size());
        _pairs.insert(_pairs.end(), batch.pairs.begin(), batch.pairs.end());
    }
    _pair_runs.push_back(_pairs.size());
    _merged_pairs.resize(_pairs.size());
    while (_pair_runs.size() > 2) {
        const uint32_t run_count = _pair_runs.size() - 1;
        Parallel((run_count + 1) / 2, [&](uint32_t merge) {
            const uint32_t first = _pair_runs[2 * merge];
            const uint32_t middle = _pair_runs[std::min(2 * merge + 1, run_count)];
            const uint32_t end = _pair_runs[std::min(2 * merge + 2, run_count)];
            std::merge(_pairs.begin() + first,
                       _pairs.begin() + middle,
                       _pairs.begin() + middle,
                       _pairs.begin() + end,
                       _merged_pairs.begin() + first,
                       [](const Pair& x, const Pair& y) { return x.key < y.key; });
        });
        for (uint32_t run = 1; 2 * run < run_count; run++) {
            _pair_runs[run] = _pair_runs[2 * run];
        }
        _pair_runs[(run_count + 1) / 2] = _pair_runs[run_count];
        _pair_runs.resize((run_count + 1) / 2 + 1);
        std::swap(_pairs, _merged_pairs);
    }
}

int World::CellShift() {
    _proxy_sizes.clear();
    for (const Proxy& proxy : _proxies) {
        const Vec3 size = proxy.bounds.max - proxy.bounds.min;
        int64_t largest = std::max(size.x.raw_value(), size.y.raw_value());
        if (!IsPlanar()) {
            largest = std::max(largest, size.z.raw_value());
        }
        _proxy_sizes.push_back(largest);
    }
    if (_proxy_sizes.empty()) {
        return MIN_CELL_SHIFT;
    }
    int64_t* middle = _proxy_sizes.begin() + _proxy_sizes.size() / 2;
    std::nth_element(_proxy_sizes.begin(), middle, _proxy_sizes.end());
    return std::max(MIN_CELL_SHIFT, int(std::bit_width(uint64_t(*middle))));
}

void World::FillGrid(int shift) {
    _grid_entries.clear();
    _large_proxies.clear();
    const bool planar = IsPlanar();
    for (uint32_t i = 0; i < _proxies.size(); i++) {
        Proxy& proxy = _proxies[i];
        const AABB& bounds = proxy.bounds;
        const int32_t low_x = Cell(bounds.min.x, shift);
        const int32_t low_y = Cell(bounds.min.y, shift);
        const int32_t low_z = planar ? 0 : Cell(bounds.min.z, shift);
        const int32_t high_x = Cell(bounds.max.x, shift);
        const int32_t high_y = Cell(bounds.max.y, shift);
        const int32_t high_z = planar ? 0 : Cell(bounds.max.z, shift);
        proxy.is_large = high_x - low_x >= MAX_CELL_SPAN || high_y - low_y >= MAX_CELL_SPAN ||
                         high_z - low_z >= MAX_CELL_SPAN;
        if (proxy.is_large) {
            _large_proxies.push_back(i);
            continue;
        }
        for (int32_t z = low_z; z <= high_z; z++) {
            for (int32_t y = low_y; y <= high_y; y++) {
                for (int32_t x = low_x; x <= high_x; x++) {
                    _grid_entries.push_back(GridEntry{bounds, x, y, z, i});
                }
            }
        }
    }

    const uint32_t bucket_count = std::bit_ceil(std::max<uint32_t>(_grid_entries.size(), 1));
    const uint32_t mask = bucket_count - 1;
    _bucket_starts.assign(bucket_count + 1, 0);
    for (const GridEntry& entry : _grid_entries) {
        _bucket_starts[(CellHash(entry.x, entry.y, entry.z) & mask) + 1]++;
    }
    for (uint32_t bucket = 0; bucket < bucket_count; bucket++) {
        _bucket_starts[bucket + 1] += _bucket_starts[bucket];
    }
    _grid_cells.resize(_grid_entries.size());
    for (const GridEntry& entry : _grid_entries) {
        _grid_cells[_bucket_starts[CellHash(entry.x, entry.y, entry.z) & mask]++] = entry;
    }
    for (uint32_t bucket = bucket_count; bucket > 0; bucket--) {
        _bucket_starts[bucket] = _bucket_starts[bucket - 1];
    }
    _bucket_starts[0] = 0;
}

void World::FindGridPairs(int shift, uint32_t first_bucket, uint32_t end_bucket, PairBatch& batch) {
    const bool planar = IsPlanar();
    for (uint32_t bucket = first_bucket; bucket < end_bucket; bucket++) {
        const uint32_t end = _bucket_starts[bucket + 1];
        for (uint32_t i = _bucket_starts[bucket]; i < end; i++) {
            const GridEntry& first = _grid_cells[i];
            const AABB& a = first.bounds;
            for (uint32_t j = i + 1; j < end; j++) {
                const GridEntry& second = _grid_cells[j];
                const AABB& b = second.bounds;
                const bool same_cell =
                    (second.x == first.x) & (second.y == first.y) & (second.z == first.z);
                if (!(same_cell & Touching(a, b))) {
                    continue;
                }
                if (Cell(std::max(a.min.x, b.min.x), shift) != first.x ||
                    Cell(std::max(a.min.y, b.min.y), shift) != first.y ||
                    (!planar && Cell(std::max(a.min.z, b.min.z), shift) != first.z)) {
                    continue;
                }
                TestProxies(first.proxy, second.proxy, batch);
            }
        }
    }
}

void World::FindLargePairs(int shift, uint32_t first_large, uint32_t end_large, PairBatch& batch) {
    const int64_t reach = int64_t(MAX_CELL_SPAN) << shift;
    auto min_x = [this](uint32_t index) { return _proxies[index].bounds.min.x.raw_value(); };
    for (uint32_t index = first_large; index < end_large; index++) {
        const uint32_t large = _large_proxies[index];
        const AABB& bounds = _proxies[large].bounds;
        const int64_t low = min_x(large);
        const int64_t high = bounds.max.x.raw_value();
        const uint32_t* from = std::lower_bound(
            _sweep_order.begin(), _sweep_order.end(), low - reach, [&](uint32_t index, int64_t x) {
                return min_x(index) < x;
            });
        for (const uint32_t* it = from; it != _sweep_order.end() && min_x(*it) <= high; ++it) {
            const uint32_t other = *it;
            const Proxy& candidate = _proxies[other];
            if (candidate.is_large &&
                (min_x(other) < low || (min_x(other) == low && other <= large))) {
                continue;
            }
            if (Algo::OverlapAABB(bounds, candidate.bounds)) {
                TestProxies(large, other, batch);
            }
        }
    }
}

void World::TestProxies(uint32_t first, uint32_t second, PairBatch& batch) {
    const Proxy& a = _proxies[first];
    const Proxy& b = _proxies[second];
    const bool can_respond = a.body_type == BodyType::Dynamic || b.body_type == BodyType::Dynamic ||
                             a.is_trigger || b.is_trigger;
    const bool layers_match = (a.mask & b.layer) != 0 || (b.mask & a.layer) != 0;
    if (a.body != b.body && can_respond && layers_match) {
        FindShapePairs(first, second, batch);
    }
}

void World::FindShapePairs(uint32_t first, uint32_t second, PairBatch& batch) {
    const Proxy& a = _proxies[first];
    const Proxy& b = _proxies[second];
    if (a.shape_count == 1 && b.shape_count == 1) {
        AddPair(a.first_shape, b.first_shape, batch);
        return;
    }
    batch.candidates.clear();
    for (uint32_t k = b.first_shape; k < b.first_shape + b.shape_count; k++) {
        if (Algo::OverlapAABB(_shape_bounds[k], a.bounds)) {
            batch.candidates.push_back(k);
        }
    }
    for (uint32_t k = a.first_shape; k < a.first_shape + a.shape_count; k++) {
        if (!Algo::OverlapAABB(_shape_bounds[k], b.bounds)) {
            continue;
        }
        for (uint32_t other : batch.candidates) {
            if (Algo::OverlapAABB(_shape_bounds[k], _shape_bounds[other])) {
                AddPair(k, other, batch);
            }
        }
    }
}

void World::AddPair(uint32_t a, uint32_t b, PairBatch& batch) {
    const ShapeId shape_a = _world_shapes[a].id;
    const ShapeId shape_b = _world_shapes[b].id;
    batch.pairs.push_back(shape_a < shape_b ? Pair{PairKey(shape_a, shape_b), a, b}
                                            : Pair{PairKey(shape_a, shape_b), b, a});
}

static constexpr uint8_t TypePair(ShapeType a, ShapeType b) {
    return uint8_t(uint8_t(a) << 2 | uint8_t(b));
}

CollisionResult World::Collide(const WorldShape& a, const WorldShape& b, bool planar) {
    bool swapped = a.type > b.type;
    const WorldShape& first = swapped ? b : a;
    const WorldShape& second = swapped ? a : b;

    CollisionResult result;
    switch (TypePair(first.type, second.type)) {
    case TypePair(ShapeType::Sphere, ShapeType::Sphere):
        result = Algo::CollideSpheres(first.AsSphere(), second.AsSphere());
        break;
    case TypePair(ShapeType::Sphere, ShapeType::Box):
        result = Algo::CollideSphereOBB(first.AsSphere(), second.AsBox());
        break;
    case TypePair(ShapeType::Sphere, ShapeType::Capsule):
        result = Algo::CollideSphereCapsule(first.AsSphere(), second.AsCapsule());
        break;
    case TypePair(ShapeType::Box, ShapeType::Box):
        result = Algo::CollideOBBs(first.AsBox(), second.AsBox(), planar);
        break;
    case TypePair(ShapeType::Box, ShapeType::Capsule):
        result = Algo::CollideCapsuleOBB(second.AsCapsule(), first.AsBox());
        swapped = !swapped;
        break;
    case TypePair(ShapeType::Capsule, ShapeType::Capsule):
        result = Algo::CollideCapsules(first.AsCapsule(), second.AsCapsule());
        break;
    default:
        return result;
    }

    if (swapped) {
        result.normal = Negate(result.normal);
    }
    return result;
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

void World::FindContacts() {
    BuildProxies();
    FindPairs();

    _pair_results.resize(_pairs.size());
    const bool planar = IsPlanar();
    const uint32_t chunks = TaskCount();
    Parallel(chunks, [&](uint32_t chunk) {
        const uint32_t end = ChunkStart(_pairs.size(), chunks, chunk + 1);
        for (uint32_t i = ChunkStart(_pairs.size(), chunks, chunk); i < end; i++) {
            const Pair& pair = _pairs[i];
            const bool awake = _proxies[_shape_proxies[pair.shape_a]].is_awake ||
                               _proxies[_shape_proxies[pair.shape_b]].is_awake;
            _pair_results[i] =
                awake ? Collide(_world_shapes[pair.shape_a], _world_shapes[pair.shape_b], planar)
                      : CollisionResult{};
        }
    });

    std::swap(_previous_contacts, _contacts);
    _contacts.clear();
    uint32_t previous = 0;
    for (uint32_t i = 0; i < _pairs.size(); i++) {
        const Pair& pair = _pairs[i];
        const uint64_t key = pair.key;
        while (previous < _previous_contacts.size() &&
               PairKey(_previous_contacts[previous]) < key) {
            previous++;
        }
        const Contact* last =
            previous < _previous_contacts.size() && PairKey(_previous_contacts[previous]) == key
                ? &_previous_contacts[previous]
                : nullptr;

        const uint32_t shape_a = pair.shape_a;
        const uint32_t shape_b = pair.shape_b;
        const Proxy& a = _proxies[_shape_proxies[shape_a]];
        const Proxy& b = _proxies[_shape_proxies[shape_b]];
        if (!a.is_awake && !b.is_awake) {
            if (last) {
                _contacts.push_back(*last);
            }
            continue;
        }

        const CollisionResult& result = _pair_results[i];
        if (!result.hit) {
            continue;
        }
        Contact contact;
        contact.body_a = a.body;
        contact.body_b = b.body;
        contact.group_a = a.group;
        contact.group_b = b.group;
        contact.shape_a = _world_shapes[shape_a].id;
        contact.shape_b = _world_shapes[shape_b].id;
        contact.normal = result.normal;
        contact.point = result.point;
        contact.depth = result.depth;
        contact.is_trigger = a.is_trigger || b.is_trigger;
        if (last) {
            contact.normal_impulse = last->normal_impulse;
            contact.tangent_impulses[0] = last->tangent_impulses[0];
            contact.tangent_impulses[1] = last->tangent_impulses[1];
        }
        if (!contact.is_trigger && a.is_awake != b.is_awake) {
            Body& body_a = _bodies.get(a.body);
            Body& body_b = _bodies.get(b.body);
            Vec3 relative = body_b.velocity - body_a.velocity;
            if ((body_a.IsSleeping() || body_b.IsSleeping()) &&
                relative.Dot(relative) > _wake_speed * _wake_speed) {
                WakeBody(body_a.IsSleeping() ? a.body : b.body);
            }
        }
        _contacts.push_back(contact);
    }
}

void World::UpdateEvents() {
    _begins.clear();
    _ends = _pending_ends;
    _pending_ends.clear();
    auto event = MakeEvent;

    uint32_t now = 0;
    uint32_t before = 0;
    while (now < _contacts.size() || before < _previous_contacts.size()) {
        if (before == _previous_contacts.size()) {
            _begins.push_back(event(_contacts[now++]));
            continue;
        }
        if (now == _contacts.size()) {
            _ends.push_back(event(_previous_contacts[before++]));
            continue;
        }
        uint64_t now_key = PairKey(_contacts[now]);
        uint64_t before_key = PairKey(_previous_contacts[before]);
        if (now_key < before_key) {
            _begins.push_back(event(_contacts[now++]));
        } else if (before_key < now_key) {
            _ends.push_back(event(_previous_contacts[before++]));
        } else {
            now++;
            before++;
        }
    }
}

GEKKO_FORCE_INLINE void
World::Store(Vec3* vectors, const SolverContact& solver, const Vec3& a, const Vec3& b) {
    if (solver.inverse_mass_a != ZERO) {
        vectors[solver.body_a] = a;
    }
    if (solver.inverse_mass_b != ZERO) {
        vectors[solver.body_b] = b;
    }
}

void World::GroupSolverIslands() {
    _solver_islands.clear();
    _island_starts.clear();
    if (Threads() == 1) {
        _island_starts.push_back(0);
        _island_starts.push_back(_solver_contacts.size());
        return;
    }
    _solver_parents.resize(_bodies.size());
    for (uint32_t i = 0; i < _bodies.size(); i++) {
        _solver_parents[i] = i;
    }
    auto root = [this](uint32_t index) {
        while (_solver_parents[index] != index) {
            _solver_parents[index] = _solver_parents[_solver_parents[index]];
            index = _solver_parents[index];
        }
        return index;
    };
    for (const SolverContact& solver : _solver_contacts) {
        if (solver.inverse_mass_a != ZERO && solver.inverse_mass_b != ZERO) {
            const uint32_t a = root(solver.body_a);
            const uint32_t b = root(solver.body_b);
            _solver_parents[std::max(a, b)] = std::min(a, b);
        }
    }

    _island_sizes.assign(_bodies.size() + 1, 0);
    for (const SolverContact& solver : _solver_contacts) {
        _island_sizes[root(solver.inverse_mass_a != ZERO ? solver.body_a : solver.body_b) + 1]++;
    }
    for (uint32_t i = 0; i < _bodies.size(); i++) {
        if (_island_sizes[i + 1] != 0) {
            _island_starts.push_back(_island_sizes[i]);
        }
        _island_sizes[i + 1] += _island_sizes[i];
    }
    _island_starts.push_back(_solver_contacts.size());
    _solver_islands.resize(_solver_contacts.size());
    for (const SolverContact& solver : _solver_contacts) {
        const uint32_t island = root(solver.inverse_mass_a != ZERO ? solver.body_a : solver.body_b);
        _solver_islands[_island_sizes[island]++] = solver;
    }
    std::swap(_solver_contacts, _solver_islands);
}

template <typename Solve> void World::ForEachIsland(Solve&& solve) {
    const uint32_t island_count = _island_starts.size() - 1;
    const uint32_t chunks = std::min(TaskCount(), island_count);
    const uint32_t total = _solver_contacts.size();
    Parallel(chunks, [&](uint32_t chunk) {
        auto boundary = [&](uint32_t index) {
            const uint32_t target = ChunkStart(total, chunks, index);
            return uint32_t(
                std::lower_bound(_island_starts.begin(), _island_starts.end() - 1, target) -
                _island_starts.begin());
        };
        const uint32_t first = chunk == 0 ? 0 : boundary(chunk);
        const uint32_t end = chunk + 1 == chunks ? island_count : boundary(chunk + 1);
        for (uint32_t island = first; island < end; island++) {
            solve(_solver_contacts.data() + _island_starts[island],
                  _solver_contacts.data() + _island_starts[island + 1]);
        }
    });
}

void World::SolveVelocities() {
    _solver_contacts.clear();
    Body* bodies = _bodies.begin();
    for (uint32_t i = 0; i < _contacts.size(); i++) {
        const Contact& contact = _contacts[i];
        if (contact.is_trigger) {
            continue;
        }
        const uint32_t index_a = _bodies.dense_index(contact.body_a);
        const uint32_t index_b = _bodies.dense_index(contact.body_b);
        Body& a = bodies[index_a];
        Body& b = bodies[index_b];
        SolverContact solver;
        solver.inverse_mass_a = a.IsSleeping() ? ZERO : a.inverse_mass;
        solver.inverse_mass_b = b.IsSleeping() ? ZERO : b.inverse_mass;
        Unit inverse_mass = solver.inverse_mass_a + solver.inverse_mass_b;
        if (inverse_mass == ZERO) {
            continue;
        }
        const Shape& shape_a = _shapes.get(contact.shape_a);
        const Shape& shape_b = _shapes.get(contact.shape_b);
        solver.normal = contact.normal;
        solver.body_a = index_a;
        solver.body_b = index_b;
        solver.contact = i;
        solver.mass = ONE / inverse_mass;
        solver.friction = sqrt(shape_a.friction * shape_b.friction);
        solver.target = (b.position - a.position).Dot(contact.normal) + contact.depth;
        solver.normal_impulse = contact.normal_impulse;
        solver.tangent_impulses[0] = contact.tangent_impulses[0];
        solver.tangent_impulses[1] = contact.tangent_impulses[1];

        Unit approach = (b.velocity - a.velocity).Dot(contact.normal);
        Unit restitution = std::max(shape_a.restitution, shape_b.restitution);
        if (approach < ZERO - BOUNCE_THRESHOLD) {
            solver.bounce = ZERO - approach * restitution;
        }
        Tangents(contact.normal, IsPlanar(), solver.tangents[0], solver.tangents[1]);

        Vec3 warm = contact.normal * contact.normal_impulse +
                    solver.tangents[0] * contact.tangent_impulses[0] +
                    solver.tangents[1] * contact.tangent_impulses[1];
        a.velocity -= warm * solver.inverse_mass_a;
        b.velocity += warm * solver.inverse_mass_b;
        _solver_contacts.push_back(solver);
    }

    GroupSolverIslands();
    _solver_vectors.resize(_bodies.size());
    for (uint32_t i = 0; i < _bodies.size(); i++) {
        _solver_vectors[i] = bodies[i].velocity;
    }
    Vec3* velocities = _solver_vectors.data();
    const uint8_t tangent_count = IsPlanar() ? 1 : 2;
    const uint8_t iterations = _def.solver_iterations;
    ForEachIsland([&](SolverContact* first, SolverContact* end) {
        for (uint8_t iteration = 0; iteration < iterations; iteration++) {
            for (SolverContact* solver = first; solver != end; ++solver) {
                Vec3 a = velocities[solver->body_a];
                Vec3 b = velocities[solver->body_b];
                auto apply = [&](const Vec3& direction, Unit impulse) {
                    a -= direction * (impulse * solver->inverse_mass_a);
                    b += direction * (impulse * solver->inverse_mass_b);
                };

                Unit speed = (b - a).Dot(solver->normal);
                Unit impulse = (solver->bounce - speed) * solver->mass;
                Unit total = std::max(solver->normal_impulse + impulse, ZERO);
                apply(solver->normal, total - solver->normal_impulse);
                solver->normal_impulse = total;

                Unit limit = solver->friction * solver->normal_impulse;
                for (uint8_t t = 0; t < tangent_count; t++) {
                    const Vec3& tangent = solver->tangents[t];
                    Unit slide = (b - a).Dot(tangent);
                    Unit friction = clamp(
                        solver->tangent_impulses[t] - slide * solver->mass, ZERO - limit, limit);
                    apply(tangent, friction - solver->tangent_impulses[t]);
                    solver->tangent_impulses[t] = friction;
                }
                Store(velocities, *solver, a, b);
            }
        }
    });
    for (uint32_t i = 0; i < _bodies.size(); i++) {
        bodies[i].velocity = velocities[i];
    }
    for (const SolverContact& solver : _solver_contacts) {
        Contact& contact = _contacts[solver.contact];
        contact.normal_impulse = solver.normal_impulse;
        contact.tangent_impulses[0] = solver.tangent_impulses[0];
        contact.tangent_impulses[1] = solver.tangent_impulses[1];
    }
}

void World::SolvePositions() {
    Body* bodies = _bodies.begin();
    for (uint32_t i = 0; i < _bodies.size(); i++) {
        _solver_vectors[i] = bodies[i].position;
    }
    Vec3* positions = _solver_vectors.data();
    const uint8_t iterations = _def.solver_iterations;
    ForEachIsland([&](SolverContact* first, SolverContact* end) {
        for (uint8_t iteration = 0; iteration < iterations; iteration++) {
            for (const SolverContact* solver = first; solver != end; ++solver) {
                Vec3 a = positions[solver->body_a];
                Vec3 b = positions[solver->body_b];
                Unit depth = solver->target - (b - a).Dot(solver->normal);
                Unit error = depth - POSITION_SLOP;
                if (error <= ZERO) {
                    continue;
                }
                Unit push = error * POSITION_CORRECTION * solver->mass;
                a -= solver->normal * (push * solver->inverse_mass_a);
                b += solver->normal * (push * solver->inverse_mass_b);
                Store(positions, *solver, a, b);
            }
        }
    });
    for (uint32_t i = 0; i < _bodies.size(); i++) {
        bodies[i].position = positions[i];
        if (bodies[i].IsAwakeDynamic()) {
            bodies[i].position = ClampVec(bodies[i].position, MAX_COORDINATE);
        }
    }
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
        if (into < ZERO) {
            v -= normal * into;
        }
        Unit facing = normal.Dot(def.up);
        Unit rise = v.Dot(def.up);
        if (facing < floor_cos && facing > ZERO - floor_cos && rise > ZERO) {
            v -= def.up * rise;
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
