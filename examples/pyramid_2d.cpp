#include "example_app.h"

#include <cmath>

using namespace GekkoPhysics;

namespace {

const int ROWS = 12;
const Unit HALF = Unit{1} / Unit{2};

void Drop(World& world, const Vec3& position, const ShapeDef& shape) {
    BodyDef body;
    body.position = position;
    body.velocity = Vec3(Unit{0}, Unit{-10}, Unit{0});
    world.AddShape(world.CreateBody(body), shape);
}

void BuildPyramid(World& world) {
    world = World(WorldDef{.dimensions = Dimensions::Two});

    BodyDef floor;
    floor.type = BodyType::Static;
    floor.position = Vec3(Unit{0}, Unit{-1}, Unit{0});
    world.AddShape(world.CreateBody(floor), ShapeDef::Box(Vec3(Unit{20}, Unit{1}, Unit{1})));

    for (int row = 0; row < ROWS; row++) {
        int count = ROWS - row;
        for (int i = 0; i < count; i++) {
            BodyDef box;
            box.position = Vec3(Unit{2 * i - count + 1} * HALF, HALF + Unit{row}, Unit{0});
            world.AddShape(world.CreateBody(box), ShapeDef::Box(Vec3(HALF, HALF, HALF)));
        }
    }
    for (int i = 0; i < 6; i++) {
        Drop(world,
             Vec3(Unit{i * 2 - 5} + HALF / Unit{2}, Unit{16 + i * 3}, Unit{0}),
             ShapeDef::Sphere(HALF));
    }
}

Vec3 MouseToWorld(const Camera3D& camera) {
    Ray ray = GetScreenToWorldRay(GetMousePosition(), camera);
    int x = int(std::lround(ray.position.x * 4));
    int y = int(std::lround(ray.position.y * 4));
    return Vec3(Unit{x} / Unit{4}, Unit{y} / Unit{4}, Unit{0});
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics 2D pyramid");
    Examples::OrbitCamera orbit;
    orbit.planar = true;
    orbit.target = {0, 6, 0};
    orbit.distance = 16;

    World world;
    BuildPyramid(world);

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_R)) {
            BuildPyramid(world);
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Drop(world, MouseToWorld(camera), ShapeDef::Sphere(HALF));
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            Drop(world, MouseToWorld(camera), ShapeDef::Box(Vec3(HALF, HALF, HALF)));
        }
        app.Step(world);

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud(
            {TextFormat("bodies %u  contacts %zu", world.BodyCount(), world.GetContacts().size()),
             "left click: drop a sphere",
             "right click: drop a box",
             "R: reset"});
        app.EndFrame();
    }
    return 0;
}
