#include "example_app.h"

#include <random>

namespace {

const int MAX_BODIES = 300;
const int SPAWN_INTERVAL = 3;
const GekkoFixed HALF = gekko_fixed_ratio(1, 2);

void AddWall(GekkoWorld* world, GekkoVec3 position, GekkoVec3 half_extents) {
    Examples::AddBody(world, gekko_body_config(GekkoStaticBody, position), gekko_box(half_extents));
}

GekkoWorld* BuildContainer() {
    GekkoWorld* world = nullptr;
    GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
    gekko_world_create(&world, &config);
    AddWall(world, gekko_vec3(0, -HALF, 0), gekko_vec3(GEKKO_FIXED(7), HALF, GEKKO_FIXED(7)));
    AddWall(world,
            gekko_vec3(GEKKO_FIXED(-7), GEKKO_FIXED(1), 0),
            gekko_vec3(HALF, GEKKO_FIXED(2), GEKKO_FIXED(7)));
    AddWall(world,
            gekko_vec3(GEKKO_FIXED(7), GEKKO_FIXED(1), 0),
            gekko_vec3(HALF, GEKKO_FIXED(2), GEKKO_FIXED(7)));
    AddWall(world,
            gekko_vec3(0, GEKKO_FIXED(1), GEKKO_FIXED(-7)),
            gekko_vec3(GEKKO_FIXED(7), GEKKO_FIXED(2), HALF));
    AddWall(world,
            gekko_vec3(0, GEKKO_FIXED(1), GEKKO_FIXED(7)),
            gekko_vec3(GEKKO_FIXED(7), GEKKO_FIXED(2), HALF));
    return world;
}

void Spawn(GekkoWorld* world, std::minstd_rand& random, int index) {
    int x = int(random() % 9) - 4;
    int z = int(random() % 9) - 4;
    GekkoShapeConfig shape;
    switch (index % 3) {
    case 0:
        shape = gekko_sphere(HALF);
        break;
    case 1:
        shape = gekko_box(gekko_vec3(HALF, HALF, HALF));
        shape.basis = gekko_basis_euler(gekko_vec3(0, GEKKO_FIXED(random() % 90), 0));
        break;
    default:
        shape = gekko_capsule(gekko_fixed_ratio(2, 5), GEKKO_FIXED(2));
        shape.basis = gekko_basis_euler(gekko_vec3(0, 0, GEKKO_FIXED(90)));
        break;
    }
    GekkoVec3 position = gekko_vec3(GEKKO_FIXED(x), GEKKO_FIXED(14), GEKKO_FIXED(z));
    Examples::AddBody(world, gekko_body_config(GekkoDynamicBody, position), shape);
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics 3D pile");
    Examples::OrbitCamera orbit;
    orbit.target = {0, 2, 0};
    orbit.distance = 26;

    GekkoWorld* world = BuildContainer();
    std::minstd_rand random;
    int spawned = 0;
    int tick = 0;

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_SPACE)) {
            gekko_world_destroy(&world);
            world = BuildContainer();
            random.seed();
            spawned = 0;
        }
        if (spawned < MAX_BODIES && tick % SPAWN_INTERVAL == 0) {
            Spawn(world, random, spawned++);
        }
        int events = 0;
        app.Step(world, &events);
        tick++;

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud({TextFormat("bodies %d  contacts %d",
                                gekko_world_body_count(world),
                                Examples::ContactCount(world)),
                     "right drag: orbit, wheel: zoom",
                     "space: restart"});
        app.EndFrame();
    }
    gekko_world_destroy(&world);
    return 0;
}
