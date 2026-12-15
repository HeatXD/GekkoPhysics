#include "example_app.h"

#include <vector>

namespace {

const int SPAWN_INTERVAL = 40;
const GekkoFixed HALF = gekko_fixed_ratio(1, 2);

struct Scene {
    GekkoWorld* world = nullptr;
    int area = GEKKO_INVALID;
    std::vector<int> movers;
    int inside = 0;
    int entered = 0;
    int left = 0;
};

void Build(Scene& scene) {
    gekko_world_destroy(&scene.world);
    scene = Scene();
    GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
    gekko_world_create(&scene.world, &config);

    GekkoShapeConfig ice = gekko_box(gekko_vec3(GEKKO_FIXED(16), HALF, GEKKO_FIXED(4)));
    ice.friction = 0;
    Examples::AddBody(
        scene.world, gekko_body_config(GekkoStaticBody, gekko_vec3(0, -HALF, 0)), ice);

    GekkoBodyConfig area = gekko_body_config(GekkoStaticBody, gekko_vec3(0, GEKKO_FIXED(2), 0));
    GekkoShapeConfig area_shape =
        gekko_box(gekko_vec3(GEKKO_FIXED(2), gekko_fixed_ratio(3, 2), GEKKO_FIXED(3)));
    area_shape.trigger = true;
    scene.area = gekko_shape_add(scene.world, gekko_body_create(scene.world, &area), &area_shape);
}

void Spawn(Scene& scene, int index) {
    GekkoBodyConfig body = gekko_body_config(
        GekkoDynamicBody,
        gekko_vec3(GEKKO_FIXED(-14), GEKKO_FIXED(1), GEKKO_FIXED((index % 3 - 1) * 2)));
    body.velocity = gekko_vec3(GEKKO_FIXED(4 + index % 3), 0, 0);
    GekkoShapeConfig shape =
        index % 2 == 0 ? gekko_sphere(HALF) : gekko_box(gekko_vec3(HALF, HALF, HALF));
    scene.movers.push_back(Examples::AddBody(scene.world, body, shape));
}

void Update(Scene& scene, int tick) {
    if (tick % SPAWN_INTERVAL == 0) {
        Spawn(scene, tick / SPAWN_INTERVAL);
    }
    for (size_t i = 0; i < scene.movers.size();) {
        if (gekko_body_position(scene.world, scene.movers[i]).x > GEKKO_FIXED(14)) {
            gekko_body_destroy(scene.world, scene.movers[i]);
            scene.movers.erase(scene.movers.begin() + i);
        } else {
            i++;
        }
    }
}

void CountEvents(Scene& scene, GekkoWorldEvent** events, int count) {
    for (int i = 0; i < count; i++) {
        const GekkoWorldEvent& event = *events[i];
        if (event.data.contact.shape_a != scene.area && event.data.contact.shape_b != scene.area) {
            continue;
        }
        if (event.type == GekkoContactStarted) {
            scene.inside++;
            scene.entered++;
        } else if (event.type == GekkoContactEnded) {
            scene.inside--;
            scene.left++;
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics triggers");
    Examples::OrbitCamera orbit;
    orbit.target = {0, 1, 0};
    orbit.distance = 24;
    orbit.yaw = 20;

    Scene scene;
    Build(scene);
    int tick = 0;

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_R)) {
            Build(scene);
            tick = 0;
        }
        Update(scene, tick++);
        int count = 0;
        GekkoWorldEvent** events = app.Step(scene.world, &count);
        CountEvents(scene, events, count);

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(scene.world);
        Color area_color = scene.inside > 0 ? LIME : GRAY;
        DrawCubeV({0, 2, 0}, {4, 3, 6}, Fade(area_color, 0.3f));
        DrawCubeWiresV({0, 2, 0}, {4, 3, 6}, area_color);
        EndMode3D();
        app.DrawHud(
            {TextFormat("inside %d  entered %d  left %d", scene.inside, scene.entered, scene.left),
             TextFormat("bodies %d", gekko_world_body_count(scene.world)),
             "right drag: orbit, wheel: zoom",
             "R: restart"});
        app.EndFrame();
    }
    gekko_world_destroy(&scene.world);
    return 0;
}
