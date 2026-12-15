#include "gekko_world_internal.h"

namespace GekkoPhysics {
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
} // namespace GekkoPhysics
