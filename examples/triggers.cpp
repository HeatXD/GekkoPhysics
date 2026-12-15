#include "example_app.h"

#include <vector>

using namespace GekkoPhysics;

namespace {

const int SPAWN_INTERVAL = 40;
const Unit HALF = Unit{1} / Unit{2};

struct Scene {
    World world;
    ShapeGroupId area = INVALID_ID;
    std::vector<BodyId> movers;
    int inside = 0;
    int entered = 0;
    int left = 0;
};

void Build(Scene& scene) {
    scene = Scene();

    BodyDef floor;
    floor.type = BodyType::Static;
    floor.position = Vec3(Unit{0}, Unit{0} - HALF, Unit{0});
    ShapeDef ice = ShapeDef::Box(Vec3(Unit{16}, HALF, Unit{4}));
    ice.friction = Unit{0};
    scene.world.AddShape(scene.world.CreateBody(floor), ice);

    BodyDef area;
    area.type = BodyType::Static;
    area.position = Vec3(Unit{0}, Unit{2}, Unit{0});
    scene.area = scene.world.AddShapeGroup(scene.world.CreateBody(area), {.is_trigger = true});
    scene.world.AddGroupShape(scene.area, ShapeDef::Box(Vec3(Unit{2}, Unit{3} / Unit{2}, Unit{3})));
}

void Spawn(Scene& scene, int index) {
    BodyDef body;
    body.position = Vec3(Unit{-14}, Unit{1}, Unit{index % 3 - 1} * Unit{2});
    body.velocity = Vec3(Unit{4 + index % 3}, Unit{0}, Unit{0});
    BodyId id = scene.world.CreateBody(body);
    if (index % 2 == 0) {
        scene.world.AddShape(id, ShapeDef::Sphere(HALF));
    } else {
        scene.world.AddShape(id, ShapeDef::Box(Vec3(HALF, HALF, HALF)));
    }
    scene.movers.push_back(id);
}

bool TouchesArea(const Scene& scene, const ContactEvent& event) {
    return event.group_a == scene.area || event.group_b == scene.area;
}

void Update(Scene& scene, int tick) {
    if (tick % SPAWN_INTERVAL == 0) {
        Spawn(scene, tick / SPAWN_INTERVAL);
    }
    for (size_t i = 0; i < scene.movers.size();) {
        if (scene.world.GetBody(scene.movers[i]).position.x > Unit{14}) {
            scene.world.DestroyBody(scene.movers[i]);
            scene.movers.erase(scene.movers.begin() + i);
        } else {
            i++;
        }
    }
}

void CountEvents(Scene& scene) {
    for (const ContactEvent& event : scene.world.GetContactBegins()) {
        if (TouchesArea(scene, event)) {
            scene.inside++;
            scene.entered++;
        }
    }
    for (const ContactEvent& event : scene.world.GetContactEnds()) {
        if (TouchesArea(scene, event)) {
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
        app.Step(scene.world);
        CountEvents(scene);

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(scene.world);
        Color area_color = scene.inside > 0 ? LIME : GRAY;
        DrawCubeV({0, 2, 0}, {4, 3, 6}, Fade(area_color, 0.3f));
        DrawCubeWiresV({0, 2, 0}, {4, 3, 6}, area_color);
        EndMode3D();
        app.DrawHud(
            {TextFormat("inside %d  entered %d  left %d", scene.inside, scene.entered, scene.left),
             TextFormat("bodies %u", scene.world.BodyCount()),
             "right drag: orbit, wheel: zoom",
             "R: restart"});
        app.EndFrame();
    }
    return 0;
}
