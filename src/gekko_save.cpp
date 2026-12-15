#include "gekko_world_internal.h"

#include <utility>

#define XXH_INLINE_ALL
#include "xxhash.h"

namespace GekkoPhysics {
namespace {
const uint32_t SAVE_SECTIONS = 4;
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
} // namespace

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
} // namespace GekkoPhysics
