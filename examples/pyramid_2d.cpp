#include "example_app.h"

#include <cmath>

namespace {

const int ROWS = 12;
const GekkoFixed HALF = gekko_fixed_ratio(1, 2);

GekkoShapeConfig Sphere() {
    return gekko_sphere(HALF);
}

GekkoShapeConfig Box() {
    return gekko_box(gekko_vec3(HALF, HALF, HALF));
}

void Drop(GekkoWorld* world, GekkoVec3 position, const GekkoShapeConfig& shape) {
    GekkoBodyConfig body = gekko_body_config(GekkoDynamicBody, position);
    body.velocity = gekko_vec3(0, GEKKO_FIXED(-10), 0);
    Examples::AddBody(world, body, shape);
}

GekkoWorld* BuildPyramid() {
    GekkoWorld* world = nullptr;
    GekkoWorldConfig config = gekko_world_config(GekkoWorld2D);
    gekko_world_create(&world, &config);

    Examples::AddBody(world,
                      gekko_body_config(GekkoStaticBody, gekko_vec3(0, GEKKO_FIXED(-1), 0)),
                      gekko_box(gekko_vec3(GEKKO_FIXED(20), GEKKO_FIXED(1), GEKKO_FIXED(1))));

    for (int row = 0; row < ROWS; row++) {
        int count = ROWS - row;
        for (int i = 0; i < count; i++) {
            GekkoVec3 position =
                gekko_vec3(gekko_fixed_ratio(2 * i - count + 1, 2), HALF + GEKKO_FIXED(row), 0);
            Examples::AddBody(world, gekko_body_config(GekkoDynamicBody, position), Box());
        }
    }
    for (int i = 0; i < 6; i++) {
        Drop(world,
             gekko_vec3(gekko_fixed_ratio(8 * i - 19, 4), GEKKO_FIXED(16 + i * 3), 0),
             Sphere());
    }
    return world;
}

GekkoVec3 MouseToWorld(const Camera3D& camera) {
    Ray ray = GetScreenToWorldRay(GetMousePosition(), camera);
    long x = std::lround(ray.position.x * 4);
    long y = std::lround(ray.position.y * 4);
    return gekko_vec3(gekko_fixed_ratio(x, 4), gekko_fixed_ratio(y, 4), 0);
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics 2D pyramid");
    Examples::OrbitCamera orbit;
    orbit.planar = true;
    orbit.target = {0, 6, 0};
    orbit.distance = 16;

    GekkoWorld* world = BuildPyramid();

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_R)) {
            gekko_world_destroy(&world);
            world = BuildPyramid();
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Drop(world, MouseToWorld(camera), Sphere());
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            Drop(world, MouseToWorld(camera), Box());
        }
        int events = 0;
        app.Step(world, &events);

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud({TextFormat("bodies %d  contacts %d",
                                gekko_world_body_count(world),
                                Examples::ContactCount(world)),
                     "left click: drop a sphere",
                     "right click: drop a box",
                     "R: reset"});
        app.EndFrame();
    }
    gekko_world_destroy(&world);
    return 0;
}
