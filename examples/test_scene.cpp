#include "example_app.h"

namespace {

const GekkoFixed HALF = gekko_fixed_ratio(1, 2);
const GekkoFixed MOVE_SPEED = GEKKO_FIXED(12);
const GekkoFixed JUMP_SPEED = GEKKO_FIXED(8);

GekkoVec3 Whole(int x, int y, int z) {
    return gekko_vec3(GEKKO_FIXED(x), GEKKO_FIXED(y), GEKKO_FIXED(z));
}

GekkoBasis Turned(int x, int y, int z) {
    return gekko_basis_euler(Whole(x, y, z));
}

int AddBody(GekkoWorld* world,
            GekkoBodyType type,
            GekkoVec3 position,
            const GekkoShapeConfig& shape,
            GekkoBasis basis = gekko_basis_identity()) {
    GekkoBodyConfig body = gekko_body_config(type, position);
    body.basis = basis;
    return Examples::AddBody(world, body, shape);
}

GekkoShapeConfig Sphere(GekkoVec3 offset) {
    GekkoShapeConfig sphere = gekko_sphere(GEKKO_FIXED(1));
    sphere.offset = offset;
    return sphere;
}

GekkoWorld* CreateWorld() {
    GekkoWorld* world = nullptr;
    GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
    gekko_world_create(&world, &config);
    return world;
}

int BuildGeneral(GekkoWorld* world) {
    AddBody(world, GekkoStaticBody, Whole(0, -1, 0), gekko_box(Whole(20, 1, 20)));
    AddBody(world, GekkoStaticBody, Whole(0, 2, -11), gekko_box(Whole(20, 4, 1)));
    AddBody(world, GekkoStaticBody, Whole(-11, 2, 0), gekko_box(Whole(1, 4, 20)));

    int controlled = AddBody(world, GekkoDynamicBody, Whole(0, 2, 0), Sphere(Whole(0, 0, 0)));
    AddBody(world, GekkoDynamicBody, Whole(-5, 2, 0), Sphere(Whole(0, 0, 0)));
    AddBody(world, GekkoDynamicBody, Whole(5, 3, 0), gekko_box(Whole(1, 2, 1)));

    GekkoShapeConfig capsule = gekko_capsule(HALF, GEKKO_FIXED(4));
    capsule.basis = Turned(0, 0, -45);
    AddBody(world, GekkoDynamicBody, Whole(0, 2, -5), capsule);
    AddBody(world, GekkoDynamicBody, Whole(-7, 2, -7), gekko_box(Whole(2, 1, 1)), Turned(0, 45, 0));

    int spheres = AddBody(world, GekkoDynamicBody, Whole(5, 2, 5), Sphere(Whole(-2, 0, 0)));
    GekkoShapeConfig middle = Sphere(Whole(0, 0, 0));
    GekkoShapeConfig right = Sphere(Whole(2, 0, 0));
    gekko_shape_add(world, spheres, &middle);
    gekko_shape_add(world, spheres, &right);
    return controlled;
}

int BuildCapsuleSlope(GekkoWorld* world) {
    AddBody(world, GekkoStaticBody, Whole(0, -1, 0), gekko_box(Whole(20, 1, 10)));
    AddBody(world,
            GekkoStaticBody,
            Whole(0, 2, 0),
            gekko_box(gekko_vec3(GEKKO_FIXED(5), HALF, GEKKO_FIXED(3))),
            Turned(0, 0, 30));
    return AddBody(world, GekkoDynamicBody, Whole(4, 8, 0), gekko_capsule(HALF, GEKKO_FIXED(3)));
}

const char* SCENE_NAMES[] = {"general", "capsule on a slope"};

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics test scene");
    app.draw_contacts = true;
    Examples::OrbitCamera orbit;
    orbit.target = {0, 1, 0};
    orbit.distance = 26;

    int scene = 0;
    GekkoWorld* world = CreateWorld();
    int controlled = BuildGeneral(world);

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_TAB)) {
            scene = 1 - scene;
            gekko_world_destroy(&world);
            world = CreateWorld();
            controlled = scene == 0 ? BuildGeneral(world) : BuildCapsuleSlope(world);
        }

        GekkoVec3 velocity = gekko_body_velocity(world, controlled);
        velocity.x = (int(IsKeyDown(KEY_RIGHT)) - int(IsKeyDown(KEY_LEFT))) * MOVE_SPEED;
        velocity.z = (int(IsKeyDown(KEY_DOWN)) - int(IsKeyDown(KEY_UP))) * MOVE_SPEED;
        if (IsKeyPressed(KEY_SPACE)) {
            velocity.y = JUMP_SPEED;
        }
        gekko_body_set_velocity(world, controlled, velocity);
        int events = 0;
        app.Step(world, &events);

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud(
            {TextFormat("scene %s  contacts %d", SCENE_NAMES[scene], Examples::ContactCount(world)),
             "arrows: move, space: jump, tab: next scene",
             "right drag: orbit, wheel: zoom"});
        app.EndFrame();
    }
    gekko_world_destroy(&world);
    return 0;
}
