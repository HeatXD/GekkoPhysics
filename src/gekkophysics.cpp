#include "gekkophysics.h"

#include "gekko_physics.h"

#include <vector>

using namespace GekkoPhysics;

struct GekkoWorld {
    World world;
    std::vector<GekkoWorldEvent> events;
    std::vector<GekkoWorldEvent*> event_list;
    std::vector<GekkoContact> contacts;
    std::vector<GekkoContact*> contact_list;
    Vec<uint8_t> state;
    Vec<ShapeId> overlaps;
    std::vector<GekkoMoveHit> move_hits;

    explicit GekkoWorld(const WorldDef& def) : world(def) {}
};

namespace {
Unit ToUnit(GekkoFixed value) {
    return Unit::from_raw_value(value);
}

GekkoFixed ToFixed(Unit value) {
    return value.raw_value();
}

Vec3 ToVec(GekkoVec3 v) {
    return Vec3(ToUnit(v.x), ToUnit(v.y), ToUnit(v.z));
}

GekkoVec3 ToGekko(const Vec3& v) {
    return GekkoVec3{ToFixed(v.x), ToFixed(v.y), ToFixed(v.z)};
}

Mat3 ToMat(const GekkoBasis& basis) {
    return Mat3(ToVec(basis.x), ToVec(basis.y), ToVec(basis.z));
}

GekkoBasis ToGekko(const Mat3& m) {
    return GekkoBasis{ToGekko(m.cols[0]), ToGekko(m.cols[1]), ToGekko(m.cols[2])};
}

ShapeDef ToShapeDef(const GekkoShapeConfig& config) {
    ShapeDef def;
    def.type = config.type == GekkoBox       ? ShapeType::Box
               : config.type == GekkoCapsule ? ShapeType::Capsule
                                             : ShapeType::Sphere;
    def.center = ToVec(config.offset);
    def.rotation = ToMat(config.basis);
    def.half_extents = ToVec(config.half_extents);
    def.radius = ToUnit(config.radius);
    def.height = ToUnit(config.height);
    def.layer = config.layer;
    def.mask = config.mask;
    def.is_trigger = config.trigger;
    def.friction = ToUnit(config.friction);
    def.restitution = ToUnit(config.bounce);
    return def;
}

QueryFilter ToFilter(const GekkoQueryFilter* filter) {
    QueryFilter result;
    if (filter) {
        result.mask = filter->mask;
        result.include_triggers = filter->include_triggers;
        result.exclude_body = filter->exclude_body;
    }
    return result;
}

GekkoQueryHit ToGekko(const RayHit& hit) {
    return GekkoQueryHit{
        hit.body, hit.shape, ToGekko(hit.point), ToGekko(hit.normal), ToFixed(hit.fraction)};
}

GekkoWorldEvent ToEvent(GekkoWorldEventType type, const ContactEvent& contact) {
    GekkoWorldEvent event;
    event.type = type;
    event.data.contact = {
        contact.body_a, contact.body_b, contact.shape_a, contact.shape_b, contact.is_trigger};
    return event;
}

Unit SinDegrees(Unit degrees) {
    if (degrees.raw_value() % GEKKO_FIXED_ONE == 0) {
        return sindeg(int(degrees.raw_value() / GEKKO_FIXED_ONE % 360));
    }
    return fpm::sin(degrees * Unit::pi() / Unit{180});
}

Unit CosDegrees(Unit degrees) {
    if (degrees.raw_value() % GEKKO_FIXED_ONE == 0) {
        return cosdeg(int(degrees.raw_value() / GEKKO_FIXED_ONE % 360));
    }
    return fpm::cos(degrees * Unit::pi() / Unit{180});
}

Mat3 Rotation(int axis, Unit degrees) {
    Unit c = CosDegrees(degrees);
    Unit s = SinDegrees(degrees);
    Unit zero{0};
    Unit one{1};
    switch (axis) {
    case 0:
        return Mat3(Vec3(one, zero, zero), Vec3(zero, c, s), Vec3(zero, zero - s, c));
    case 1:
        return Mat3(Vec3(c, zero, zero - s), Vec3(zero, one, zero), Vec3(s, zero, c));
    default:
        return Mat3(Vec3(c, s, zero), Vec3(zero - s, c, zero), Vec3(zero, zero, one));
    }
}

class DebugDrawBridge : public DebugDraw {
    const GekkoDebugDraw& _draw;

    static void Copy(const Vec3F& v, float out[3]) {
        out[0] = v.x;
        out[1] = v.y;
        out[2] = v.z;
    }

  public:
    explicit DebugDrawBridge(const GekkoDebugDraw& draw, bool draw_contacts) : _draw(draw) {
        flags = DrawFlag_Shapes | (draw_contacts ? DrawFlag_Contacts : 0);
    }

    void DrawSphere(const Vec3F& center, float radius) override {
        if (_draw.sphere) {
            float c[3];
            Copy(center, c);
            _draw.sphere(_draw.user, c, radius);
        }
    }

    void DrawBox(const Vec3F& center, const Vec3F& half_extents, const Mat3F& rotation) override {
        if (_draw.box) {
            float c[3], h[3], basis[9];
            Copy(center, c);
            Copy(half_extents, h);
            for (int i = 0; i < 3; i++) {
                Copy(rotation.cols[i], basis + i * 3);
            }
            _draw.box(_draw.user, c, h, basis);
        }
    }

    void DrawCapsule(const Vec3F& start, const Vec3F& end, float radius) override {
        if (_draw.capsule) {
            float s[3], e[3];
            Copy(start, s);
            Copy(end, e);
            _draw.capsule(_draw.user, s, e, radius);
        }
    }

    void DrawLine(const Vec3F& from, const Vec3F& to) override {
        if (_draw.contact) {
            float p[3] = {from.x, from.y, from.z};
            float n[3] = {to.x - from.x, to.y - from.y, to.z - from.z};
            _draw.contact(_draw.user, p, n);
        }
    }

    void DrawAABB(const Vec3F&, const Vec3F&) override {}
    void DrawPoint(const Vec3F&, float) override {}
    void DrawBodyOrigin(const Vec3F&) override {}
    void DrawBodyAxes(const Vec3F&, const Mat3F&) override {}
};
} // namespace

GekkoWorldConfig gekko_world_config(GekkoDimensions dimensions) {
    GekkoWorldConfig config{};
    config.dimensions = dimensions;
    config.gravity = GekkoVec3{0, GEKKO_FIXED(-10), 0};
    config.ticks_per_second = 60;
    config.solver_iterations = 8;
    return config;
}

GekkoBodyConfig gekko_body_config(GekkoBodyType type, GekkoVec3 position) {
    GekkoBodyConfig config{};
    config.type = type;
    config.position = position;
    config.basis = gekko_basis_identity();
    config.mass = GEKKO_FIXED_ONE;
    config.gravity_scale = GEKKO_FIXED_ONE;
    config.can_sleep = true;
    return config;
}

static GekkoShapeConfig ShapeConfig(GekkoShapeType type) {
    GekkoShapeConfig config{};
    config.type = type;
    config.basis = gekko_basis_identity();
    config.layer = 1;
    config.mask = GEKKO_ALL_LAYERS;
    config.friction = GEKKO_FIXED_ONE / 2;
    return config;
}

GekkoShapeConfig gekko_sphere(GekkoFixed radius) {
    GekkoShapeConfig config = ShapeConfig(GekkoSphere);
    config.radius = radius;
    return config;
}

GekkoShapeConfig gekko_box(GekkoVec3 half_extents) {
    GekkoShapeConfig config = ShapeConfig(GekkoBox);
    config.half_extents = half_extents;
    return config;
}

GekkoShapeConfig gekko_capsule(GekkoFixed radius, GekkoFixed height) {
    GekkoShapeConfig config = ShapeConfig(GekkoCapsule);
    config.radius = radius;
    config.height = height;
    return config;
}

GekkoMoveConfig gekko_move_config(GekkoVec3 up) {
    MoveDef def;
    GekkoMoveConfig config{};
    config.up = up;
    config.floor_max_angle = GEKKO_FIXED(def.floor_max_angle);
    config.max_slides = def.max_slides;
    config.margin = ToFixed(def.margin);
    config.snap_length = ToFixed(def.snap_length);
    return config;
}

GekkoQueryFilter gekko_query_filter(unsigned int mask) {
    return GekkoQueryFilter{mask, false, GEKKO_INVALID};
}

bool gekko_world_create(GekkoWorld** world, const GekkoWorldConfig* config) {
    if (!world || *world || !config) {
        return false;
    }
    WorldDef def;
    def.dimensions = config->dimensions == GekkoWorld2D ? Dimensions::Two : Dimensions::Three;
    def.gravity = ToVec(config->gravity);
    def.ticks_per_second = Unit{int64_t(config->ticks_per_second)};
    def.solver_iterations = config->solver_iterations;
    *world = new GekkoWorld(def);
    return true;
}

bool gekko_world_destroy(GekkoWorld** world) {
    if (!world || !*world) {
        return false;
    }
    delete *world;
    *world = nullptr;
    return true;
}

GekkoWorldEvent** gekko_world_step(GekkoWorld* world, int* count) {
    world->world.Step();
    world->events.clear();
    for (const ContactEvent& ended : world->world.GetContactEnds()) {
        world->events.push_back(ToEvent(GekkoContactEnded, ended));
    }
    for (const ContactEvent& started : world->world.GetContactBegins()) {
        world->events.push_back(ToEvent(GekkoContactStarted, started));
    }
    world->event_list.clear();
    for (GekkoWorldEvent& event : world->events) {
        world->event_list.push_back(&event);
    }
    *count = int(world->event_list.size());
    return world->event_list.data();
}

GekkoContact** gekko_world_contacts(GekkoWorld* world, int* count) {
    world->contacts.clear();
    for (const Contact& contact : world->world.GetContacts()) {
        world->contacts.push_back(GekkoContact{contact.body_a,
                                               contact.body_b,
                                               contact.shape_a,
                                               contact.shape_b,
                                               ToGekko(contact.normal),
                                               ToGekko(contact.point),
                                               ToFixed(contact.depth),
                                               contact.is_trigger});
    }
    world->contact_list.clear();
    for (GekkoContact& contact : world->contacts) {
        world->contact_list.push_back(&contact);
    }
    *count = int(world->contact_list.size());
    return world->contact_list.data();
}

int gekko_world_body_count(GekkoWorld* world) {
    return int(world->world.BodyCount());
}

void gekko_world_set_gravity(GekkoWorld* world, GekkoVec3 gravity) {
    world->world.SetGravity(ToVec(gravity));
}

const unsigned char* gekko_world_save(GekkoWorld* world, unsigned int* length) {
    world->state.clear();
    world->world.Save(world->state);
    *length = world->state.size();
    return world->state.data();
}

bool gekko_world_load(GekkoWorld* world, const unsigned char* state, unsigned int length) {
    return state && world->world.Load(state, length);
}

unsigned int gekko_world_checksum(GekkoWorld* world) {
    return static_cast<unsigned int>(world->world.Checksum());
}

void gekko_world_debug_draw(GekkoWorld* world, const GekkoDebugDraw* draw, bool draw_contacts) {
    if (!draw) {
        return;
    }
    DebugDrawBridge bridge(*draw, draw_contacts);
    world->world.SetDebugDraw(&bridge);
    world->world.DrawDebug();
    world->world.SetDebugDraw(nullptr);
}

int gekko_body_create(GekkoWorld* world, const GekkoBodyConfig* config) {
    if (!config) {
        return GEKKO_INVALID;
    }
    BodyDef def;
    def.type = config->type == GekkoStaticBody      ? BodyType::Static
               : config->type == GekkoKinematicBody ? BodyType::Kinematic
                                                    : BodyType::Dynamic;
    def.position = ToVec(config->position);
    def.rotation = ToMat(config->basis);
    def.velocity = ToVec(config->velocity);
    def.mass = ToUnit(config->mass);
    def.gravity_scale = ToUnit(config->gravity_scale);
    def.linear_damping = ToUnit(config->damping);
    def.can_sleep = config->can_sleep;
    def.manual = config->manual;
    def.user_data = config->user_data;
    return world->world.CreateBody(def);
}

bool gekko_body_destroy(GekkoWorld* world, int body) {
    if (!world->world.IsValid(body)) {
        return false;
    }
    world->world.DestroyBody(body);
    return true;
}

bool gekko_body_valid(GekkoWorld* world, int body) {
    return world->world.IsValid(body);
}

GekkoVec3 gekko_body_position(GekkoWorld* world, int body) {
    return world->world.IsValid(body) ? ToGekko(world->world.GetBody(body).position) : GekkoVec3{};
}

GekkoVec3 gekko_body_velocity(GekkoWorld* world, int body) {
    return world->world.IsValid(body) ? ToGekko(world->world.GetBody(body).velocity) : GekkoVec3{};
}

GekkoBasis gekko_body_basis(GekkoWorld* world, int body) {
    return world->world.IsValid(body) ? ToGekko(world->world.GetBody(body).rotation)
                                      : gekko_basis_identity();
}

uint64_t gekko_body_user_data(GekkoWorld* world, int body) {
    return world->world.IsValid(body) ? world->world.GetBody(body).user_data : 0;
}

bool gekko_body_sleeping(GekkoWorld* world, int body) {
    return world->world.IsValid(body) && world->world.GetBody(body).IsSleeping();
}

void gekko_body_set_position(GekkoWorld* world, int body, GekkoVec3 position) {
    if (world->world.IsValid(body)) {
        world->world.GetBody(body).position = ToVec(position);
        world->world.WakeBody(body);
    }
}

void gekko_body_set_velocity(GekkoWorld* world, int body, GekkoVec3 velocity) {
    if (world->world.IsValid(body)) {
        world->world.GetBody(body).velocity = ToVec(velocity);
        world->world.WakeBody(body);
    }
}

void gekko_body_set_basis(GekkoWorld* world, int body, GekkoBasis basis) {
    if (world->world.IsValid(body)) {
        world->world.GetBody(body).rotation = ToMat(basis);
        world->world.WakeBody(body);
    }
}

void gekko_body_set_mass(GekkoWorld* world, int body, GekkoFixed mass) {
    world->world.SetMass(body, ToUnit(mass));
}

void gekko_body_wake(GekkoWorld* world, int body) {
    world->world.WakeBody(body);
}

GekkoMoveResult
gekko_body_move(GekkoWorld* world, int body, GekkoVec3 velocity, const GekkoMoveConfig* config) {
    MoveDef def;
    if (config) {
        def.up = ToVec(config->up);
        def.floor_max_angle = int(config->floor_max_angle / GEKKO_FIXED_ONE);
        def.max_slides = config->max_slides;
        def.margin = ToUnit(config->margin);
        def.snap_length = ToUnit(config->snap_length);
    }
    MoveResult moved = world->world.MoveAndSlide(body, ToVec(velocity), def);
    world->move_hits.clear();
    for (const MoveHit& hit : world->world.GetMoveHits()) {
        world->move_hits.push_back(GekkoMoveHit{hit.body,
                                                hit.shape,
                                                ToGekko(hit.point),
                                                ToGekko(hit.normal),
                                                ToGekko(hit.travel),
                                                ToGekko(hit.remainder)});
    }
    return GekkoMoveResult{ToGekko(moved.velocity),
                           ToGekko(moved.floor_normal),
                           ToGekko(moved.wall_normal),
                           moved.collisions,
                           moved.on_floor,
                           moved.on_wall,
                           moved.on_ceiling};
}

const GekkoMoveHit* gekko_body_move_hits(GekkoWorld* world, int* count) {
    *count = int(world->move_hits.size());
    return world->move_hits.data();
}

int gekko_shape_add(GekkoWorld* world, int body, const GekkoShapeConfig* config) {
    if (!config) {
        return GEKKO_INVALID;
    }
    return world->world.AddShape(body, ToShapeDef(*config));
}

bool gekko_shape_remove(GekkoWorld* world, int shape) {
    if (!world->world.IsValidShape(shape)) {
        return false;
    }
    world->world.RemoveShape(shape);
    return true;
}

int gekko_shape_body(GekkoWorld* world, int shape) {
    return world->world.IsValidShape(shape) ? world->world.GetShape(shape).body : GEKKO_INVALID;
}

unsigned int gekko_shape_layer(GekkoWorld* world, int shape) {
    return world->world.IsValidShape(shape) ? world->world.GetShape(shape).layer : 0;
}

unsigned int gekko_shape_mask(GekkoWorld* world, int shape) {
    return world->world.IsValidShape(shape) ? world->world.GetShape(shape).mask : 0;
}

bool gekko_shape_trigger(GekkoWorld* world, int shape) {
    return world->world.IsValidShape(shape) && world->world.GetShape(shape).is_trigger;
}

void gekko_shape_set_layer(GekkoWorld* world, int shape, unsigned int layer) {
    if (world->world.IsValidShape(shape)) {
        const Shape& current = world->world.GetShape(shape);
        world->world.SetShapeFilter(shape, layer, current.mask, current.is_trigger);
    }
}

void gekko_shape_set_mask(GekkoWorld* world, int shape, unsigned int mask) {
    if (world->world.IsValidShape(shape)) {
        const Shape& current = world->world.GetShape(shape);
        world->world.SetShapeFilter(shape, current.layer, mask, current.is_trigger);
    }
}

void gekko_shape_set_trigger(GekkoWorld* world, int shape, bool trigger) {
    if (world->world.IsValidShape(shape)) {
        const Shape& current = world->world.GetShape(shape);
        world->world.SetShapeFilter(shape, current.layer, current.mask, trigger);
    }
}

bool gekko_query_ray(GekkoWorld* world,
                     GekkoVec3 from,
                     GekkoVec3 to,
                     const GekkoQueryFilter* filter,
                     GekkoQueryHit* hit) {
    RayHit result;
    bool found = world->world.RayCast(ToVec(from), ToVec(to), result, ToFilter(filter));
    if (found && hit) {
        *hit = ToGekko(result);
    }
    return found;
}

bool gekko_query_cast(GekkoWorld* world,
                      const GekkoShapeConfig* shape,
                      GekkoBasis basis,
                      GekkoVec3 from,
                      GekkoVec3 to,
                      const GekkoQueryFilter* filter,
                      GekkoQueryHit* hit) {
    if (!shape) {
        return false;
    }
    RayHit result;
    bool found = world->world.ShapeCast(
        ToShapeDef(*shape), ToMat(basis), ToVec(from), ToVec(to), result, ToFilter(filter));
    if (found && hit) {
        *hit = ToGekko(result);
    }
    return found;
}

const int* gekko_query_overlap(GekkoWorld* world,
                               const GekkoShapeConfig* shape,
                               GekkoVec3 position,
                               GekkoBasis basis,
                               const GekkoQueryFilter* filter,
                               int* count) {
    world->overlaps.clear();
    if (shape) {
        world->world.OverlapShape(
            ToShapeDef(*shape), ToVec(position), ToMat(basis), world->overlaps, ToFilter(filter));
    }
    *count = int(world->overlaps.size());
    return world->overlaps.data();
}

GekkoFixed gekko_fixed_mul(GekkoFixed a, GekkoFixed b) {
    return ToFixed(ToUnit(a) * ToUnit(b));
}

GekkoFixed gekko_fixed_div(GekkoFixed a, GekkoFixed b) {
    return b == 0 ? 0 : ToFixed(ToUnit(a) / ToUnit(b));
}

GekkoFixed gekko_fixed_sqrt(GekkoFixed value) {
    return value <= 0 ? 0 : ToFixed(sqrt(ToUnit(value)));
}

GekkoFixed gekko_fixed_sin(GekkoFixed degrees) {
    return ToFixed(SinDegrees(ToUnit(degrees)));
}

GekkoFixed gekko_fixed_cos(GekkoFixed degrees) {
    return ToFixed(CosDegrees(ToUnit(degrees)));
}

GekkoFixed gekko_vec3_length(GekkoVec3 v) {
    return ToFixed(length(ToVec(v)));
}

GekkoVec3 gekko_vec3_normalize(GekkoVec3 v) {
    return ToGekko(normalize(ToVec(v)));
}

GekkoBasis gekko_basis_euler(GekkoVec3 degrees) {
    return ToGekko(Rotation(1, ToUnit(degrees.y)) * Rotation(0, ToUnit(degrees.x)) *
                   Rotation(2, ToUnit(degrees.z)));
}

GekkoBasis gekko_basis_identity(void) {
    return ToGekko(Mat3());
}

GekkoFixed gekko_fixed_ratio(int64_t num, int64_t den) {
    if (den == 0) {
        return 0;
    }
    bool negative = (num < 0) != (den < 0);
    Wide n = num < 0 ? Wide(0) - Wide(num) : Wide(num);
    Wide d = den < 0 ? Wide(0) - Wide(den) : Wide(den);
    Wide magnitude = ((n << 16) + d / Wide(2)) / d;
    if (magnitude > Wide(INT64_MAX)) {
        magnitude = Wide(INT64_MAX);
    }
    return negative ? -GekkoFixed(magnitude) : GekkoFixed(magnitude);
}

bool gekko_fixed_parse(const char* text, GekkoFixed* value) {
    if (!text || !value) {
        return false;
    }
    bool negative = *text == '-';
    if (*text == '-' || *text == '+') {
        text++;
    }
    int64_t whole = 0;
    int64_t fraction = 0;
    int64_t scale = 1;
    bool digits = false;
    for (; *text >= '0' && *text <= '9'; text++, digits = true) {
        if (whole > GEKKO_MAX_COORDINATE * 1024) {
            return false;
        }
        whole = whole * 10 + (*text - '0');
    }
    if (*text == '.') {
        for (text++; *text >= '0' && *text <= '9'; text++, digits = true) {
            if (scale < 1000000000000LL) {
                fraction = fraction * 10 + (*text - '0');
                scale *= 10;
            }
        }
    }
    if (!digits || *text != '\0') {
        return false;
    }
    GekkoFixed result = whole * GEKKO_FIXED_ONE + gekko_fixed_ratio(fraction, scale);
    *value = negative ? -result : result;
    return true;
}

GekkoVec3 gekko_vec3(GekkoFixed x, GekkoFixed y, GekkoFixed z) {
    return GekkoVec3{x, y, z};
}

double gekko_fixed_to_float(GekkoFixed value) {
    return double(value) / double(GEKKO_FIXED_ONE);
}
