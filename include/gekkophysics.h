/*
BSD 2-Clause License

Copyright (c) 2025, Jamie Meyer

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#else
#include <stdbool.h>
#endif

#ifdef _WIN32
#ifdef GEKKOPHYSICS_STATIC
#define GEKKOPHYSICS_API
#else
#ifdef GEKKOPHYSICS_DLL_EXPORT
#define GEKKOPHYSICS_API __declspec(dllexport)
#else
#define GEKKOPHYSICS_API __declspec(dllimport)
#endif
#endif
#else
#define GEKKOPHYSICS_API
#endif

// every number GekkoPhysics simulates with is a 64-bit fixed point value with 16 fractional bits.
// the same inputs give the same bits on every platform, so a world can be rolled back and compared.
typedef int64_t GekkoFixed;

#define GEKKO_FIXED_ONE ((GekkoFixed)65536)
#define GEKKO_FIXED(whole) ((GekkoFixed)(whole) * GEKKO_FIXED_ONE)

typedef struct GekkoVec3 {
    GekkoFixed x, y, z;
} GekkoVec3;

// a rotation as its three axes.
typedef struct GekkoBasis {
    GekkoVec3 x, y, z;
} GekkoBasis;

// positions are clamped to +-2^20, speeds to 2^16 per second and shape sizes to 2^10,
// which keeps every product the world computes inside 64 bits.
#define GEKKO_MAX_COORDINATE ((int64_t)1 << 20)
#define GEKKO_MAX_SPEED ((int64_t)1 << 16)
#define GEKKO_MAX_SHAPE_SIZE ((int64_t)1 << 10)

#define GEKKO_INVALID -1
#define GEKKO_ALL_LAYERS 0xffffffffu

// a world owns all of its memory. bodies and shapes are int handles, GEKKO_INVALID when missing.
typedef struct GekkoWorld GekkoWorld;

typedef enum GekkoDimensions {
    GekkoWorld3D,
    GekkoWorld2D, // bodies move in the xy plane only.
} GekkoDimensions;

typedef struct GekkoWorldConfig {
    GekkoDimensions dimensions;
    GekkoVec3 gravity;
    unsigned int ticks_per_second;
    unsigned char solver_iterations;
} GekkoWorldConfig;

typedef enum GekkoBodyType {
    GekkoStaticBody,    // never moves.
    GekkoKinematicBody, // moves by its velocity or by gekko_body_move, pushes but is never pushed.
    GekkoDynamicBody,   // falls, collides and is pushed. it never rotates by itself.
} GekkoBodyType;

typedef struct GekkoBodyConfig {
    GekkoBodyType type;
    GekkoVec3 position;
    GekkoBasis basis;
    GekkoVec3 velocity;
    GekkoFixed mass;
    GekkoFixed gravity_scale;
    GekkoFixed damping;
    bool can_sleep;
    bool manual; // kinematic only: the step never moves it, its velocity still pushes and carries.
    uint64_t user_data;
} GekkoBodyConfig;

typedef enum GekkoShapeType {
    GekkoSphere,
    GekkoBox,
    GekkoCapsule, // stands along its local y axis, height includes the caps.
} GekkoShapeType;

typedef struct GekkoShapeConfig {
    GekkoShapeType type;
    GekkoVec3 offset;
    GekkoBasis basis;
    GekkoVec3 half_extents;
    GekkoFixed radius;
    GekkoFixed height;
    unsigned int layer;
    unsigned int mask; // two shapes touch when either mask holds the others layer.
    bool trigger;      // reports touches without pushing anything.
    GekkoFixed friction;
    GekkoFixed bounce;
} GekkoShapeConfig;

typedef struct GekkoContact {
    int body_a;
    int body_b;
    int shape_a;
    int shape_b;
    GekkoVec3 normal; // points from a to b.
    GekkoVec3 point;
    GekkoFixed depth;
    bool trigger;
} GekkoContact;

typedef enum GekkoWorldEventType {
    GekkoEmptyWorldEvent = -1,
    GekkoContactStarted,
    GekkoContactEnded,
} GekkoWorldEventType;

typedef struct GekkoWorldEvent {
    GekkoWorldEventType type;

    union GekkoWorldEventData {
        struct GekkoContactChange {
            int body_a;
            int body_b;
            int shape_a;
            int shape_b;
            bool trigger;
        } contact;
    } data;
} GekkoWorldEvent;

typedef struct GekkoQueryFilter {
    unsigned int mask;
    bool include_triggers;
    int exclude_body;
} GekkoQueryFilter;

typedef struct GekkoQueryHit {
    int body;
    int shape;
    GekkoVec3 point;
    GekkoVec3 normal;    // points out of the hit shape, against the motion when starting inside it.
    GekkoFixed fraction; // how far along the motion the hit happened, 0 to GEKKO_FIXED_ONE.
} GekkoQueryHit;

typedef struct GekkoMoveConfig {
    GekkoVec3 up;
    GekkoFixed floor_max_angle; // in degrees. steeper surfaces are walls.
    unsigned char max_slides;
    GekkoFixed margin;
    GekkoFixed
        snap_length; // keeps a body that walks down a step or slope on the floor. 0 disables it.
} GekkoMoveConfig;

typedef struct GekkoMoveResult {
    GekkoVec3 velocity; // the velocity left after sliding, to feed into the next move.
    GekkoVec3 floor_normal;
    GekkoVec3 wall_normal;
    unsigned int collisions;
    bool on_floor;
    bool on_wall;
    bool on_ceiling;
} GekkoMoveResult;

typedef struct GekkoMoveHit {
    int body;
    int shape;
    GekkoVec3 point;
    GekkoVec3 normal;    // points out of the hit shape.
    GekkoVec3 travel;    // how far the body moved before this hit.
    GekkoVec3 remainder; // the motion left at this hit, before sliding.
} GekkoMoveHit;

typedef struct GekkoDebugDraw {
    // positions and sizes are in floats, for drawing only.
    void (*sphere)(void* user, const float center[3], float radius);
    void (*box)(void* user,
                const float center[3],
                const float half_extents[3],
                const float basis[9]);
    void (*capsule)(void* user, const float start[3], const float end[3], float radius);
    void (*contact)(void* user, const float point[3], const float normal[3]);
    void* user;
} GekkoDebugDraw;

// Public Facing API

// fills the configs with defaults: 60 ticks, earth gravity, a dynamic body of mass 1,
// shapes on layer 1 that touch every layer.
GEKKOPHYSICS_API GekkoWorldConfig gekko_world_config(GekkoDimensions dimensions);
GEKKOPHYSICS_API GekkoBodyConfig gekko_body_config(GekkoBodyType type, GekkoVec3 position);
GEKKOPHYSICS_API GekkoShapeConfig gekko_sphere(GekkoFixed radius);
GEKKOPHYSICS_API GekkoShapeConfig gekko_box(GekkoVec3 half_extents);
GEKKOPHYSICS_API GekkoShapeConfig gekko_capsule(GekkoFixed radius, GekkoFixed height);
GEKKOPHYSICS_API GekkoMoveConfig gekko_move_config(GekkoVec3 up);
GEKKOPHYSICS_API GekkoQueryFilter gekko_query_filter(unsigned int mask);

// creates a world. the handle has to be empty.
GEKKOPHYSICS_API bool gekko_world_create(GekkoWorld** world, const GekkoWorldConfig* config);

// destroys the world and clears the handle.
GEKKOPHYSICS_API bool gekko_world_destroy(GekkoWorld** world);

// advances the world one tick and returns the contacts that started or ended in order.
GEKKOPHYSICS_API GekkoWorldEvent** gekko_world_step(GekkoWorld* world, int* count);

// every touching pair after the last step, sorted by shape.
GEKKOPHYSICS_API GekkoContact** gekko_world_contacts(GekkoWorld* world, int* count);

GEKKOPHYSICS_API int gekko_world_body_count(GekkoWorld* world);

GEKKOPHYSICS_API void gekko_world_set_gravity(GekkoWorld* world, GekkoVec3 gravity);

// writes the whole state. identical worlds give identical bytes.
// the memory is owned by the world and stays valid until the next save.
GEKKOPHYSICS_API const unsigned char* gekko_world_save(GekkoWorld* world, unsigned int* length);

// restores a saved state. returns false and leaves the world untouched when the data is not a valid
// save.
GEKKOPHYSICS_API bool
gekko_world_load(GekkoWorld* world, const unsigned char* state, unsigned int length);

// a hash of the state, to compare worlds between players or hand to GekkoNet with a save.
GEKKOPHYSICS_API unsigned int gekko_world_checksum(GekkoWorld* world);

// draws every shape, and every contact when draw_contacts is set.
GEKKOPHYSICS_API void
gekko_world_debug_draw(GekkoWorld* world, const GekkoDebugDraw* draw, bool draw_contacts);

// adds a body and returns its handle, or GEKKO_INVALID when the world is full.
GEKKOPHYSICS_API int gekko_body_create(GekkoWorld* world, const GekkoBodyConfig* config);

// removes a body and its shapes. the contacts it had end in the next step.
GEKKOPHYSICS_API bool gekko_body_destroy(GekkoWorld* world, int body);

GEKKOPHYSICS_API bool gekko_body_valid(GekkoWorld* world, int body);

GEKKOPHYSICS_API GekkoVec3 gekko_body_position(GekkoWorld* world, int body);
GEKKOPHYSICS_API GekkoVec3 gekko_body_velocity(GekkoWorld* world, int body);
GEKKOPHYSICS_API GekkoBasis gekko_body_basis(GekkoWorld* world, int body);
GEKKOPHYSICS_API uint64_t gekko_body_user_data(GekkoWorld* world, int body);
GEKKOPHYSICS_API bool gekko_body_sleeping(GekkoWorld* world, int body);

// setting the position, velocity or basis wakes the body.
GEKKOPHYSICS_API void gekko_body_set_position(GekkoWorld* world, int body, GekkoVec3 position);
GEKKOPHYSICS_API void gekko_body_set_velocity(GekkoWorld* world, int body, GekkoVec3 velocity);
GEKKOPHYSICS_API void gekko_body_set_basis(GekkoWorld* world, int body, GekkoBasis basis);
GEKKOPHYSICS_API void gekko_body_set_mass(GekkoWorld* world, int body, GekkoFixed mass);
GEKKOPHYSICS_API void gekko_body_wake(GekkoWorld* world, int body);

// moves a body by velocity for one tick, sliding along what it hits instead of stopping.
// meant for kinematic bodies that a game steers, like characters. the body's own velocity is left
// alone.
GEKKOPHYSICS_API GekkoMoveResult gekko_body_move(GekkoWorld* world,
                                                 int body,
                                                 GekkoVec3 velocity,
                                                 const GekkoMoveConfig* config);

// every hit of the last move in order, including the floor snap.
// the memory is owned by the world and stays valid until the next move.
GEKKOPHYSICS_API const GekkoMoveHit* gekko_body_move_hits(GekkoWorld* world, int* count);

// adds a shape to a body and returns its handle, or GEKKO_INVALID when the body is missing.
GEKKOPHYSICS_API int gekko_shape_add(GekkoWorld* world, int body, const GekkoShapeConfig* config);

// removes a shape. the contacts it had end in the next step.
GEKKOPHYSICS_API bool gekko_shape_remove(GekkoWorld* world, int shape);

GEKKOPHYSICS_API int gekko_shape_body(GekkoWorld* world, int shape);
GEKKOPHYSICS_API unsigned int gekko_shape_layer(GekkoWorld* world, int shape);
GEKKOPHYSICS_API unsigned int gekko_shape_mask(GekkoWorld* world, int shape);
GEKKOPHYSICS_API bool gekko_shape_trigger(GekkoWorld* world, int shape);

// changing the filter wakes what the shape touches. pairs that stop passing it, or turn between
// solid and trigger, end in the next step.
GEKKOPHYSICS_API void gekko_shape_set_layer(GekkoWorld* world, int shape, unsigned int layer);
GEKKOPHYSICS_API void gekko_shape_set_mask(GekkoWorld* world, int shape, unsigned int mask);
GEKKOPHYSICS_API void gekko_shape_set_trigger(GekkoWorld* world, int shape, bool trigger);

// the first shape the segment from -> to hits.
GEKKOPHYSICS_API bool gekko_query_ray(GekkoWorld* world,
                                      GekkoVec3 from,
                                      GekkoVec3 to,
                                      const GekkoQueryFilter* filter,
                                      GekkoQueryHit* hit);

// the first shape a shape hits when moved from -> to.
GEKKOPHYSICS_API bool gekko_query_cast(GekkoWorld* world,
                                       const GekkoShapeConfig* shape,
                                       GekkoBasis basis,
                                       GekkoVec3 from,
                                       GekkoVec3 to,
                                       const GekkoQueryFilter* filter,
                                       GekkoQueryHit* hit);

// every shape overlapping a shape placed at position, sorted by handle.
// the memory is owned by the world and stays valid until the next overlap query.
GEKKOPHYSICS_API const int* gekko_query_overlap(GekkoWorld* world,
                                                const GekkoShapeConfig* shape,
                                                GekkoVec3 position,
                                                GekkoBasis basis,
                                                const GekkoQueryFilter* filter,
                                                int* count);

// deterministic math for game code that works with GekkoFixed values.
GEKKOPHYSICS_API GekkoFixed gekko_fixed_mul(GekkoFixed a, GekkoFixed b);
GEKKOPHYSICS_API GekkoFixed gekko_fixed_div(GekkoFixed a, GekkoFixed b);
GEKKOPHYSICS_API GekkoFixed gekko_fixed_sqrt(GekkoFixed value);
GEKKOPHYSICS_API GekkoFixed gekko_fixed_sin(GekkoFixed degrees);
GEKKOPHYSICS_API GekkoFixed gekko_fixed_cos(GekkoFixed degrees);
GEKKOPHYSICS_API GekkoFixed gekko_vec3_length(GekkoVec3 v);
GEKKOPHYSICS_API GekkoVec3 gekko_vec3_normalize(GekkoVec3 v);

// a basis rotated by euler angles in degrees, applied in y, x, z order.
GEKKOPHYSICS_API GekkoBasis gekko_basis_euler(GekkoVec3 degrees);
GEKKOPHYSICS_API GekkoBasis gekko_basis_identity(void);

// exact ways to make values, so every player starts from the same bits.
// a ratio rounds to the nearest value, ties away from zero. 0 when den is 0.
GEKKOPHYSICS_API GekkoFixed gekko_fixed_ratio(int64_t num, int64_t den);

// reads a decimal like "-1.25" exactly, rounded to the nearest value.
// returns false and leaves value untouched when the text is not a plain decimal.
GEKKOPHYSICS_API bool gekko_fixed_parse(const char* text, GekkoFixed* value);

GEKKOPHYSICS_API GekkoVec3 gekko_vec3(GekkoFixed x, GekkoFixed y, GekkoFixed z);

// for drawing only. never feed the result back into the simulation.
GEKKOPHYSICS_API double gekko_fixed_to_float(GekkoFixed value);

#ifdef __cplusplus
}
#endif
