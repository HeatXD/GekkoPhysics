#pragma once

#include "gekko_debug_draw.h"
#include "gekko_ds.h"
#include "gekko_shapes.h"
#include "gekko_workers.h"

#include <cstddef>
#include <iterator>
#include <span>
#include <vector>

namespace GekkoPhysics {
using namespace GekkoDS;
using namespace GekkoMath;

using BodyId = int32_t;
using ShapeId = int32_t;
using ShapeGroupId = int32_t;

constexpr int32_t INVALID_ID = -1;
constexpr uint32_t ALL_LAYERS = 0xffffffffu;

// Products of coordinates must fit in 47 integer bits, so the world clamps everything to these.
constexpr int64_t MAX_COORDINATE = 1 << 20;
constexpr int64_t MAX_SPEED = 1 << 16;
constexpr int64_t MAX_SHAPE_SIZE = 1 << 10;
constexpr Unit MIN_SHAPE_SIZE = Unit::from_raw_value(64);
constexpr Unit MIN_MASS = Unit::from_raw_value(64);

// Touching bodies that all stay slower than SLEEP_SPEED for SLEEP_TICKS steps sleep together
// until something wakes one of them.
constexpr uint8_t SLEEP_TICKS = 30;
constexpr Unit SLEEP_SPEED = Unit::from_raw_value(1 << 12);

enum class WorldType : uint8_t {
    World3D,
    World2D,
};

enum class BodyType : uint8_t {
    Static,
    Kinematic,
    Dynamic,
};

enum class ShapeType : uint8_t {
    Sphere,
    Box,
    Capsule,
};

struct WorldDef {
    // In a 2D world bodies move in the xy plane and rotate only around z.
    WorldType type = WorldType::World3D;
    Vec3 gravity = Vec3(Unit{0}, Unit{-10}, Unit{0});
    Unit ticks_per_second{60};
    uint8_t solver_iterations = 8;
    // Threads a step may use, the calling thread included. Worlds with few shapes always step on
    // one thread, and every thread count gives the same results.
    uint8_t thread_count = 1;
};

struct BodyDef {
    BodyType type = BodyType::Dynamic;
    Vec3 position{};
    Mat3 rotation{};
    Vec3 velocity{};
    Unit mass{1};
    Unit gravity_scale{1};
    Unit linear_damping{0};
    uint64_t user_data = 0;
    bool can_sleep = true;
    // Kinematic only: the step never moves the body, but its velocity still pushes and carries
    // what it touches.
    bool manual = false;
};

struct ShapeDef {
    ShapeType type = ShapeType::Sphere;
    Vec3 center{};
    Mat3 rotation{};
    // Boxes use half_extents, spheres radius, capsules radius and height (caps included) along y.
    Vec3 half_extents = Vec3(Unit{1} / 2, Unit{1} / 2, Unit{1} / 2);
    Unit radius = Unit{1} / 2;
    Unit height{2};
    Unit friction = Unit{1} / 2;
    Unit restitution{0};

    static ShapeDef Sphere(Unit radius, Vec3 center = Vec3());
    static ShapeDef Box(Vec3 half_extents, Vec3 center = Vec3(), Mat3 rotation = Mat3());
    static ShapeDef Capsule(Unit radius, Unit height, Vec3 center = Vec3(), Mat3 rotation = Mat3());
};

// Shapes of a group share the filter and one broadphase bounds. Two groups touch when either mask
// holds the other's layer; a disabled group touches nothing and queries skip it.
struct ShapeGroupDef {
    uint32_t layer = 1;
    uint32_t mask = ALL_LAYERS;
    bool is_trigger = false;
    bool enabled = true;
};

struct Body {
    Vec3 position;
    Vec3 velocity;
    Mat3 rotation;
    Unit inverse_mass{1};
    Unit gravity_scale{1};
    Unit linear_damping{0};
    uint64_t user_data = 0;
    ShapeGroupId first_group = INVALID_ID;
    BodyType type = BodyType::Dynamic;
    bool can_sleep = true;
    bool manual = false;
    bool is_sleeping = false;
    uint8_t still_ticks = 0;

    bool IsDynamic() const {
        return type == BodyType::Dynamic;
    }

    bool IsSleeping() const {
        return is_sleeping;
    }

    bool IsAwakeDynamic() const {
        return IsDynamic() && !IsSleeping();
    }
};

struct ShapeGroup {
    BodyId body = INVALID_ID;
    ShapeGroupId next_group = INVALID_ID;
    ShapeId first_shape = INVALID_ID;
    uint32_t layer = 1;
    uint32_t mask = ALL_LAYERS;
    bool is_trigger = false;
    bool enabled = true;
    uint8_t padding[2] = {};
};

struct Shape {
    Vec3 center;
    Mat3 rotation;
    Vec3 half_extents;
    Unit radius{0};
    Unit height{0};
    Unit friction{0};
    Unit restitution{0};
    BodyId body = INVALID_ID;
    ShapeGroupId group = INVALID_ID;
    ShapeId next_shape = INVALID_ID;
    ShapeType type = ShapeType::Sphere;
    uint8_t padding[3] = {};
};

struct Contact {
    BodyId body_a = INVALID_ID;
    BodyId body_b = INVALID_ID;
    ShapeGroupId group_a = INVALID_ID;
    ShapeGroupId group_b = INVALID_ID;
    ShapeId shape_a = INVALID_ID;
    ShapeId shape_b = INVALID_ID;
    // Points from a to b.
    Vec3 normal;
    Vec3 point;
    Unit depth{0};
    Unit normal_impulse{0};
    Unit tangent_impulses[2] = {Unit{0}, Unit{0}};
    bool is_trigger = false;
    uint8_t padding[7] = {};
};

struct ContactEvent {
    BodyId body_a = INVALID_ID;
    BodyId body_b = INVALID_ID;
    ShapeGroupId group_a = INVALID_ID;
    ShapeGroupId group_b = INVALID_ID;
    ShapeId shape_a = INVALID_ID;
    ShapeId shape_b = INVALID_ID;
    bool is_trigger = false;
    uint8_t padding[3] = {};
};

struct QueryFilter {
    uint32_t mask = ALL_LAYERS;
    bool include_triggers = false;
    BodyId exclude_body = INVALID_ID;
};

struct RayHit {
    BodyId body = INVALID_ID;
    ShapeGroupId group = INVALID_ID;
    ShapeId shape = INVALID_ID;
    Vec3 point;
    // Points out of the hit shape, or against the motion when the query started inside it.
    Vec3 normal;
    Unit fraction{0};
};

// Moves a character like Godot's CharacterBody move_and_slide.
struct MoveDef {
    Vec3 up = Vec3(Unit{0}, Unit{1}, Unit{0});
    // Surfaces steeper than this many degrees from up are walls.
    int floor_max_angle = 45;
    uint8_t max_slides = 4;
    Unit margin = Unit{1} / Unit{128};
    // Keeps a character that walks off a step or down a slope on the floor; 0 turns it off.
    Unit snap_length = Unit{1} / Unit{10};
};

struct MoveHit {
    BodyId body = INVALID_ID;
    ShapeGroupId group = INVALID_ID;
    ShapeId shape = INVALID_ID;
    Vec3 point;
    // Points out of the hit shape.
    Vec3 normal;
    Vec3 travel;
    Vec3 remainder;
};

struct MoveResult {
    Vec3 velocity;
    Vec3 floor_normal;
    Vec3 wall_normal;
    uint32_t collisions = 0;
    bool on_floor = false;
    bool on_wall = false;
    bool on_ceiling = false;
};

class World;

// The groups of one body, newest first.
class GroupList {
  public:
    class Iterator {
      public:
        using iterator_concept = std::forward_iterator_tag;
        using value_type = ShapeGroupId;
        using difference_type = std::ptrdiff_t;

        Iterator() = default;
        ShapeGroupId operator*() const;
        Iterator& operator++();
        Iterator operator++(int);
        bool operator==(const Iterator& other) const;

      private:
        friend class GroupList;
        Iterator(const World* world, ShapeGroupId id);

        const World* _world = nullptr;
        ShapeGroupId _id = INVALID_ID;
    };

    Iterator begin() const;
    Iterator end() const;

  private:
    friend class World;
    GroupList(const World* world, ShapeGroupId first);

    const World* _world = nullptr;
    ShapeGroupId _first = INVALID_ID;
};

// The shape ids of one group, or of every group of one body, newest first.
class ShapeList {
  public:
    class Iterator {
      public:
        using iterator_concept = std::forward_iterator_tag;
        using value_type = ShapeId;
        using difference_type = std::ptrdiff_t;

        Iterator() = default;
        ShapeId operator*() const;
        Iterator& operator++();
        Iterator operator++(int);
        bool operator==(const Iterator& other) const;

      private:
        friend class ShapeList;
        Iterator(const World* world, ShapeGroupId group, bool whole_body);

        void SkipEmptyGroups();

        const World* _world = nullptr;
        ShapeGroupId _group = INVALID_ID;
        ShapeId _id = INVALID_ID;
        bool _whole_body = false;
    };

    Iterator begin() const;
    Iterator end() const;

  private:
    friend class World;
    ShapeList(const World* world, ShapeGroupId first, bool whole_body);

    const World* _world = nullptr;
    ShapeGroupId _first = INVALID_ID;
    bool _whole_body = false;
};

class World {
  public:
    explicit World(const WorldDef& def = {});

    BodyId CreateBody(const BodyDef& def = {});
    void DestroyBody(BodyId id);
    bool IsValid(BodyId id) const;
    Body& GetBody(BodyId id);
    const Body& GetBody(BodyId id) const;
    // Mass only matters for dynamic bodies and must be above zero.
    void SetMass(BodyId id, Unit mass);
    // Call after moving a sleeping body by hand. Giving it a velocity wakes it on its own.
    void WakeBody(BodyId id);
    uint32_t BodyCount() const;

    ShapeGroupId AddShapeGroup(BodyId body, const ShapeGroupDef& def = {});
    // Removes the group with its shapes.
    void RemoveShapeGroup(ShapeGroupId id);
    bool IsValidShapeGroup(ShapeGroupId id) const;
    const ShapeGroup& GetShapeGroup(ShapeGroupId id) const;
    // Empty for an unknown body.
    GroupList BodyGroups(BodyId body) const;
    // Wakes what the group touches. Pairs that stop passing the filter or change between solid
    // and trigger end in the next step.
    void SetGroupFilter(ShapeGroupId id, uint32_t layer, uint32_t mask, bool is_trigger);
    // Wakes what the group touches; disabling it ends its pairs in the next step.
    void SetGroupEnabled(ShapeGroupId id, bool enabled);

    // Adds to the oldest group of the body, creating a default group when it has none.
    ShapeId AddShape(BodyId body, const ShapeDef& def);
    ShapeId AddGroupShape(ShapeGroupId group, const ShapeDef& def);
    void RemoveShape(ShapeId id);
    bool IsValidShape(ShapeId id) const;
    Shape& GetShape(ShapeId id);
    const Shape& GetShape(ShapeId id) const;
    // Empty for an unknown body or group.
    ShapeList BodyShapes(BodyId body) const;
    ShapeList GroupShapes(ShapeGroupId group) const;

    void Step();

    // Every touching pair from the last step, sorted by shape.
    std::span<const Contact> GetContacts() const;
    // Pairs that started or stopped touching in the last step. Destroying a body or removing a
    // shape ends its pairs in the next step.
    std::span<const ContactEvent> GetContactBegins() const;
    std::span<const ContactEvent> GetContactEnds() const;

    // Saves are compact and identical for identical worlds. The bytes stay valid until the next
    // save.
    std::span<const uint8_t> Save() const;
    // Returns false and keeps the world unchanged when the data is not a valid save.
    bool Load(std::span<const uint8_t> data);
    uint64_t Checksum() const;

    const WorldDef& GetDef() const;
    void SetGravity(const Vec3& gravity);

    // Queries see the current body positions and filter by group; ties are broken by the lowest
    // shape id.
    // Closest hit on the segment from `from` to `to`; false when nothing is hit.
    bool
    RayCast(const Vec3& from, const Vec3& to, RayHit& hit, const QueryFilter& filter = {}) const;
    // Sweeps a shape from `from` to `to`; the fraction is where it first touches something.
    bool ShapeCast(const ShapeDef& shape,
                   const Mat3& rotation,
                   const Vec3& from,
                   const Vec3& to,
                   RayHit& hit,
                   const QueryFilter& filter = {}) const;
    // Every shape overlapping the given shape placed at position and rotation, sorted by shape id.
    // The ids stay valid until the next overlap query.
    std::span<const ShapeId> OverlapShape(const ShapeDef& shape,
                                          const Vec3& position,
                                          const Mat3& rotation = {},
                                          const QueryFilter& filter = {}) const;

    // Moves the body by velocity for one tick, sliding along what it hits, and returns the velocity
    // left after sliding. Meant for kinematic bodies whose own velocity stays zero.
    MoveResult MoveAndSlide(BodyId id, const Vec3& velocity, const MoveDef& def = {});
    // Every hit of the last MoveAndSlide in order, including the floor snap.
    std::span<const MoveHit> GetMoveHits() const;

    void SetDebugDraw(DebugDraw* debug_draw);
    void DrawDebug() const;

  private:
    // Spheres use center and radius, boxes center, rotation and extent as half extents, capsules
    // center as start, extent as end and radius.
    struct WorldShape {
        Mat3 rotation;
        Vec3 center;
        Vec3 extent;
        Unit radius{0};
        ShapeId id = INVALID_ID;
        ShapeType type = ShapeType::Sphere;

        GekkoPhysics::Sphere AsSphere() const {
            return GekkoPhysics::Sphere{center, radius};
        }

        OBB AsBox() const {
            return OBB{center, extent, rotation};
        }

        GekkoPhysics::Capsule AsCapsule() const {
            return GekkoPhysics::Capsule{center, extent, radius};
        }
    };

    struct Proxy {
        BodyId body = INVALID_ID;
        ShapeGroupId group = INVALID_ID;
        uint32_t layer = 0;
        uint32_t mask = 0;
        uint32_t first_shape = 0;
        uint32_t shape_count = 0;
        uint32_t body_index = 0;
        BodyType body_type = BodyType::Static;
        bool is_awake = false;
        bool is_trigger = false;
        bool is_large = false;
        AABB bounds;
    };

    struct Pair {
        uint64_t key = 0;
        uint32_t shape_a = 0;
        uint32_t shape_b = 0;
    };

    struct PairBatch {
        std::vector<Pair> pairs;
        std::vector<uint32_t> candidates;
    };

    struct GridEntry {
        AABB bounds;
        int32_t x = 0;
        int32_t y = 0;
        int32_t z = 0;
        uint32_t proxy = 0;
    };

    struct SolverContact {
        Vec3 normal;
        Vec3 tangents[2];
        Unit inverse_mass_a{0};
        Unit inverse_mass_b{0};
        Unit mass{0};
        Unit friction{0};
        Unit target{0};
        Unit bounce{0};
        Unit normal_impulse{0};
        Unit tangent_impulses[2] = {Unit{0}, Unit{0}};
        uint32_t body_a = 0;
        uint32_t body_b = 0;
        uint32_t contact = 0;
    };

    WorldDef _def;
    SparseSet<BodyId, Body> _bodies;
    SparseSet<ShapeGroupId, ShapeGroup> _groups;
    SparseSet<ShapeId, Shape> _shapes;
    Vec<Contact> _contacts;
    Vec<ContactEvent> _begins;
    Vec<ContactEvent> _ends;
    Vec<ContactEvent> _pending_ends;
    Vec<MoveHit> _move_hits;

    Vec<Proxy> _proxies;
    Vec<WorldShape> _world_shapes;
    Vec<AABB> _shape_bounds;
    Vec<uint32_t> _shape_proxies;
    std::vector<uint32_t> _shape_slots;
    Vec<uint32_t> _sweep_order;
    Vec<int64_t> _proxy_sizes;
    std::vector<GridEntry> _grid_entries;
    std::vector<GridEntry> _grid_cells;
    std::vector<uint32_t> _bucket_starts;
    Vec<uint32_t> _large_proxies;
    std::vector<PairBatch> _pair_batches;
    std::vector<uint32_t> _pair_runs;
    std::vector<Pair> _pairs;
    std::vector<Pair> _merged_pairs;
    std::vector<CollisionResult> _pair_results;
    Vec<Contact> _previous_contacts;
    std::vector<SolverContact> _solver_contacts;
    std::vector<SolverContact> _solver_islands;
    std::vector<uint32_t> _solver_parents;
    std::vector<uint32_t> _island_sizes;
    std::vector<uint32_t> _island_starts;
    std::vector<Vec3> _solver_vectors;
    std::vector<int32_t> _island_parents;
    std::vector<uint8_t> _island_still_ticks;

    SparseSet<BodyId, Body> _loaded_bodies;
    SparseSet<ShapeGroupId, ShapeGroup> _loaded_groups;
    SparseSet<ShapeId, Shape> _loaded_shapes;
    Vec<Contact> _loaded_contacts;
    Vec<ContactEvent> _loaded_ends;

    mutable Vec<uint8_t> _saved;
    mutable std::vector<Vec<uint8_t>> _save_chunks;
    mutable Vec<ShapeId> _overlaps;

    Unit _wake_speed{0};
    mutable WorkerPool _workers;
    DebugDraw* _debug_draw = nullptr;

    void Save(Vec<uint8_t>& out) const;
    inline bool IsPlanar() const;
    Vec3 QueryPoint(const Vec3& point) const;
    inline WorldShape MakeWorldShape(const Shape& shape, const Body& body) const;
    WorldShape
    MakeQueryShape(const ShapeDef& def, const Vec3& position, const Mat3& rotation) const;
    bool CastWorldShape(const WorldShape& query,
                        const Vec3& delta,
                        RayHit& hit,
                        const QueryFilter& filter) const;
    bool CastBody(BodyId id,
                  const Vec3& position,
                  const Vec3& motion,
                  RayHit& hit,
                  const QueryFilter& filter) const;
    Vec3 Depenetrate(BodyId id, Vec3 position, Unit margin, const QueryFilter& filter) const;
    template <typename Visit> void VisitBodyShapes(BodyId id, bool solid_only, Visit&& visit) const;
    template <typename Accept, typename Visit>
    void VisitShapes(const AABB& bounds,
                     const QueryFilter& filter,
                     Accept&& accept,
                     Visit&& visit) const;
    void SaveSection(StateWriter& writer, uint32_t section, uint32_t first, uint32_t end) const;
    void SaveChunks(StateWriter& writer, uint32_t section, uint32_t chunks) const;
    inline uint32_t Threads() const;
    inline uint32_t TaskCount() const;
    template <typename Task> void Parallel(uint32_t task_count, Task&& task) const;
    void BuildProxies();
    void SortSweepOrder();
    void FindPairs();
    int CellShift();
    void FillGrid(int shift);
    void FindGridPairs(int shift, uint32_t first_bucket, uint32_t end_bucket, PairBatch& batch);
    void FindLargePairs(int shift, uint32_t first_large, uint32_t end_large, PairBatch& batch);
    void TestProxies(uint32_t first, uint32_t second, PairBatch& batch);
    void FindShapePairs(uint32_t first, uint32_t second, PairBatch& batch);
    void AddPair(uint32_t a, uint32_t b, PairBatch& batch);
    void SortPairs();
    void FindContacts();
    void UpdateEvents();
    void IntegrateVelocities(Unit dt);
    static void Store(Vec3* vectors, const SolverContact& solver, const Vec3& a, const Vec3& b);
    void GroupSolverIslands();
    template <typename Solve> void ForEachIsland(Solve&& solve);
    void SolveVelocities();
    void IntegratePositions(Unit dt);
    void SolvePositions();
    void UpdateSleep();
    void WakeTouching(BodyId id);
    void WakeOverlapping(ShapeGroupId id);
    void RemoveGroupShapes(ShapeGroup& group);
    template <typename Match> void DropContacts(Match match);
    static CollisionResult Collide(const WorldShape& a, const WorldShape& b, bool planar);
    static inline AABB ComputeAABB(const WorldShape& shape);
    static RayCastResult CastRay(const WorldShape& shape, const Vec3& from, const Vec3& to);
    static WorldShape Translate(const WorldShape& shape, const Vec3& offset);
    static Unit Thickness(const WorldShape& shape);
};
} // namespace GekkoPhysics
