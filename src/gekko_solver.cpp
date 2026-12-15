#include "gekko_world_internal.h"

#include <algorithm>

namespace GekkoPhysics {
namespace {
const Unit HALF = ONE / Unit{2};
const Unit POSITION_SLOP = Unit{1} / Unit{100};
const Unit POSITION_CORRECTION = Unit{1} / Unit{5};
const Unit BOUNCE_THRESHOLD{1};
const Unit MAX_IMPULSE{MAX_SPEED};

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
                Unit total = clamp(solver->normal_impulse + impulse, ZERO, MAX_IMPULSE);
                apply(solver->normal, total - solver->normal_impulse);
                solver->normal_impulse = total;

                Unit limit = std::min(solver->friction * solver->normal_impulse, MAX_IMPULSE);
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
} // namespace GekkoPhysics
