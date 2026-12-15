#pragma once

#include "gekko_debug_draw.h"
#include "gekko_ds.h"
#include "gekko_shapes.h"

#include <vector>

namespace GekkoPhysics {
using Identifier = int16_t;
using namespace GekkoDS;
using namespace GekkoMath;

static const Identifier INVALID_ID = -1;

struct Shape {
    Identifier shape_type_id = INVALID_ID;
    enum Type : uint8_t {
        None,
        OBB,
        Sphere,
        Capsule,
    } type = None;
    uint8_t padding = 0;
};

struct ShapeGroup {
    Identifier owner_body = INVALID_ID;
    Identifier link_shapes = INVALID_ID;
    uint32_t layer = 0, mask = 0;
    bool is_trigger = false;
    uint8_t padding[3] = {};
};

struct Body {
    Vec3 position;
    Vec3 velocity;
    Vec3 acceleration;

    Mat3 rotation;

    Identifier link_shape_groups = INVALID_ID;

    bool is_static = false;
    uint8_t padding[5] = {};
};

struct Link {
    static const uint8_t NUM_LINKS = 8;
    Identifier children[NUM_LINKS];
    void Reset();
};

enum class Dimensions : uint8_t {
    Three,
    Two,
};

struct ContactPair {
    Identifier body_a = INVALID_ID;
    Identifier body_b = INVALID_ID;
    Identifier shape_a = INVALID_ID;
    Identifier shape_b = INVALID_ID;
    Vec3 normal;
    Vec3 point;
    Unit depth;
    bool is_trigger = false;
    uint8_t padding[7] = {};
};

class World {
    SparseSet<Identifier, Body> _bodies;
    SparseSet<Identifier, ShapeGroup> _shape_groups;
    SparseSet<Identifier, Shape> _shapes;

    SparseSet<Identifier, Link> _links;

    SparseSet<Identifier, OBB> _obbs;
    SparseSet<Identifier, Sphere> _spheres;
    SparseSet<Identifier, Capsule> _capsules;

    Vec<ContactPair> _contacts;

    Vec3 _origin, _up;
    Unit _update_rate{60};
    uint8_t _solver_iterations = 4;
    Dimensions _dimensions = Dimensions::Three;

    struct WorldShape {
        Identifier shape_id = INVALID_ID;
        Shape::Type type = Shape::None;
        Sphere sphere;
        OBB obb;
        Capsule capsule;
    };

    struct GroupAABB {
        Identifier group_id = INVALID_ID;
        Identifier owner_body = INVALID_ID;
        uint32_t layer = 0;
        uint32_t mask = 0;
        uint32_t first_shape = 0;
        uint32_t shape_count = 0;
        bool is_static = false;
        bool is_trigger = false;
        AABB aabb;
    };

    Vec<GroupAABB> _group_aabbs;
    Vec<WorldShape> _world_shapes;
    std::vector<Body*> _contact_bodies;
    Vec<uint32_t> _sweep_order;
    Vec<uint64_t> _pairs;
    Vec<Unit> _contact_targets;

    DebugDraw* _debug_draw = nullptr;

  public:
    void SetOrientation(const Vec3& up);
    void SetOrigin(const Vec3& origin);

    // Sets the expected number of iterations per second (default 60)
    void SetUpdateRate(const Unit& rate);
    void SetSolverIterations(uint8_t iterations);
    // In two dimensions bodies move in the xy plane and rotate only around z.
    void SetDimensions(Dimensions dimensions);
    Dimensions GetDimensions() const;

    Identifier CreateBody();
    // Adds a shapegroup to a body.
    // Currently limited to NUM_LINK shapegroups per body.
    // And NUM_LINK shapes per shapegroup.
    Identifier AddShapeGroup(Identifier body_id);
    // Returns a shape containing the selected shape.
    Identifier AddShape(Identifier shape_group_id, Shape::Type shape_type);

    Identifier AddSphere(Identifier group_id, Vec3 center, Unit radius);
    Identifier AddOBB(Identifier group_id, Vec3 center, Vec3 half_extents, Mat3 rotation = Mat3());
    Identifier AddCapsule(Identifier group_id, Vec3 start, Vec3 end, Unit radius);

    void RemoveBody(Identifier id);
    void RemoveShapeGroup(Identifier body_id, Identifier shape_group_id);
    void RemoveShape(Identifier shape_group_id, Identifier shape_id);

    void Save(MemStream& stream);
    void Load(MemStream& stream);

    void Update();

    Body& GetBody(Identifier id);
    ShapeGroup& GetShapeGroup(Identifier id);
    Shape& GetShape(Identifier id);
    Sphere& GetSphere(Identifier id);
    OBB& GetOBB(Identifier id);
    Capsule& GetCapsule(Identifier id);
    const Vec<ContactPair>& GetContacts() const;

    void SetDebugDraw(DebugDraw* dd);
    void DrawDebug() const;

  private:
    // Create a link between entites.
    Identifier CreateLink();

    // Transform body-local shapes to world space.
    Sphere WorldSphere(const Sphere& local, const Body& body) const;
    OBB WorldOBB(const OBB& local, const Body& body) const;
    Capsule WorldCapsule(const Capsule& local, const Body& body) const;

    void CheckCollisions();
    void ResolveCollisions();
    void BuildGroupAABBs();
    void SortSweepOrder();
    void FindOverlappingPairs();
    void NarrowphaseGroupPair(const GroupAABB& group_a, const GroupAABB& group_b);
    static CollisionResult CollideShapes(const WorldShape& a, const WorldShape& b, bool planar);
};
} // namespace GekkoPhysics