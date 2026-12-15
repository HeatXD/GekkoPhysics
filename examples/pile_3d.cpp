#include "example_app.h"

#include <random>

using namespace GekkoPhysics;

namespace {

const int MAX_BODIES = 300;
const int SPAWN_INTERVAL = 3;
const Unit HALF = Unit{1} / Unit{2};

void AddWall(World& world, Vec3 position, Vec3 half_extents) {
    BodyDef wall;
    wall.type = BodyType::Static;
    wall.position = position;
    world.AddShape(world.CreateBody(wall), ShapeDef::Box(half_extents));
}

void BuildContainer(World& world) {
    world = World();
    AddWall(world, Vec3(Unit{0}, Unit{0} - HALF, Unit{0}), Vec3(Unit{7}, HALF, Unit{7}));
    AddWall(world, Vec3(Unit{-7}, Unit{1}, Unit{0}), Vec3(HALF, Unit{2}, Unit{7}));
    AddWall(world, Vec3(Unit{7}, Unit{1}, Unit{0}), Vec3(HALF, Unit{2}, Unit{7}));
    AddWall(world, Vec3(Unit{0}, Unit{1}, Unit{-7}), Vec3(Unit{7}, Unit{2}, HALF));
    AddWall(world, Vec3(Unit{0}, Unit{1}, Unit{7}), Vec3(Unit{7}, Unit{2}, HALF));
}

void Spawn(World& world, std::minstd_rand& random, int index) {
    BodyDef body;
    body.position = Vec3(Unit{int(random() % 9) - 4}, Unit{14}, Unit{int(random() % 9) - 4});
    BodyId id = world.CreateBody(body);
    switch (index % 4) {
    case 0:
        world.AddShape(id, ShapeDef::Sphere(HALF));
        break;
    case 1:
        world.AddShape(
            id, ShapeDef::Box(Vec3(HALF, HALF, HALF), Vec3(), Mat3::RotateY(int(random() % 90))));
        break;
    case 2:
        world.AddShape(id,
                       ShapeDef::Capsule(Unit{2} / Unit{5}, Unit{2}, Vec3(), Mat3::RotateZ(90)));
        break;
    default:
        world.AddShape(id,
                       ShapeDef::Capsule(Unit{1} / Unit{5}, Unit{2}, Vec3(), Mat3::RotateZ(90)));
        world.AddShape(id, ShapeDef::Sphere(Unit{9} / Unit{20}, Vec3(Unit{-1}, Unit{0}, Unit{0})));
        world.AddShape(id, ShapeDef::Sphere(Unit{9} / Unit{20}, Vec3(Unit{1}, Unit{0}, Unit{0})));
        break;
    }
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics 3D pile");
    Examples::OrbitCamera orbit;
    orbit.target = {0, 2, 0};
    orbit.distance = 26;

    World world;
    BuildContainer(world);
    std::minstd_rand random;
    int spawned = 0;
    int tick = 0;

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_SPACE)) {
            BuildContainer(world);
            random.seed();
            spawned = 0;
        }
        if (spawned < MAX_BODIES && tick % SPAWN_INTERVAL == 0) {
            Spawn(world, random, spawned++);
        }
        app.Step(world);
        tick++;

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud(
            {TextFormat("bodies %u  contacts %zu", world.BodyCount(), world.GetContacts().size()),
             "right drag: orbit, wheel: zoom",
             "space: restart"});
        app.EndFrame();
    }
    return 0;
}
