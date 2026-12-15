#include "gekko_world_internal.h"

#include <algorithm>

namespace GekkoPhysics {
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
} // namespace GekkoPhysics
