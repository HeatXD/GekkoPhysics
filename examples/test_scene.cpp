#include "example_app.h"

using namespace GekkoPhysics;

namespace {

const Unit HALF = Unit{1} / Unit{2};

BodyId
AddBody(World& world, BodyType type, Vec3 position, const ShapeDef& shape, Mat3 rotation = Mat3()) {
    BodyDef def;
    def.type = type;
    def.position = position;
    def.rotation = rotation;
    BodyId body = world.CreateBody(def);
    world.AddShape(body, shape);
    return body;
}

BodyId BuildGeneral(World& world) {
    AddBody(world,
            BodyType::Static,
            Vec3(Unit{0}, Unit{-1}, Unit{0}),
            ShapeDef::Box(Vec3(Unit{20}, Unit{1}, Unit{20})));
    AddBody(world,
            BodyType::Static,
            Vec3(Unit{0}, Unit{2}, Unit{-11}),
            ShapeDef::Box(Vec3(Unit{20}, Unit{4}, Unit{1})));
    AddBody(world,
            BodyType::Static,
            Vec3(Unit{-11}, Unit{2}, Unit{0}),
            ShapeDef::Box(Vec3(Unit{1}, Unit{4}, Unit{20})));

    BodyId controlled = AddBody(
        world, BodyType::Dynamic, Vec3(Unit{0}, Unit{2}, Unit{0}), ShapeDef::Sphere(Unit{1}));
    AddBody(world, BodyType::Dynamic, Vec3(Unit{-5}, Unit{2}, Unit{0}), ShapeDef::Sphere(Unit{1}));
    AddBody(world,
            BodyType::Dynamic,
            Vec3(Unit{5}, Unit{3}, Unit{0}),
            ShapeDef::Box(Vec3(Unit{1}, Unit{2}, Unit{1})));
    AddBody(world,
            BodyType::Dynamic,
            Vec3(Unit{0}, Unit{2}, Unit{-5}),
            ShapeDef::Capsule(HALF, Unit{4}, Vec3(), Mat3::RotateZ(-45)));
    AddBody(world,
            BodyType::Dynamic,
            Vec3(Unit{-7}, Unit{2}, Unit{-7}),
            ShapeDef::Box(Vec3(Unit{2}, Unit{1}, Unit{1})),
            Mat3::RotateY(45));

    BodyId spheres = AddBody(world,
                             BodyType::Dynamic,
                             Vec3(Unit{5}, Unit{2}, Unit{5}),
                             ShapeDef::Sphere(Unit{1}, Vec3(Unit{-2}, Unit{0}, Unit{0})));
    world.AddShape(spheres, ShapeDef::Sphere(Unit{1}));
    world.AddShape(spheres, ShapeDef::Sphere(Unit{1}, Vec3(Unit{2}, Unit{0}, Unit{0})));
    return controlled;
}

BodyId BuildCapsuleSlope(World& world) {
    AddBody(world,
            BodyType::Static,
            Vec3(Unit{0}, Unit{-1}, Unit{0}),
            ShapeDef::Box(Vec3(Unit{20}, Unit{1}, Unit{10})));
    AddBody(world,
            BodyType::Static,
            Vec3(Unit{0}, Unit{2}, Unit{0}),
            ShapeDef::Box(Vec3(Unit{5}, HALF, Unit{3})),
            Mat3::RotateZ(30));
    return AddBody(world,
                   BodyType::Dynamic,
                   Vec3(Unit{4}, Unit{8}, Unit{0}),
                   ShapeDef::Capsule(HALF, Unit{3}));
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
    World world;
    BodyId controlled = BuildGeneral(world);
    const Unit move_speed{12};
    const Unit jump_speed{8};

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_TAB)) {
            scene = 1 - scene;
            world = World();
            controlled = scene == 0 ? BuildGeneral(world) : BuildCapsuleSlope(world);
        }

        Body& body = world.GetBody(controlled);
        body.velocity.x = Unit{int(IsKeyDown(KEY_RIGHT)) - int(IsKeyDown(KEY_LEFT))} * move_speed;
        body.velocity.z = Unit{int(IsKeyDown(KEY_DOWN)) - int(IsKeyDown(KEY_UP))} * move_speed;
        if (IsKeyPressed(KEY_SPACE)) {
            body.velocity.y = jump_speed;
        }
        app.Step(world);

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud(
            {TextFormat("scene %s  contacts %zu", SCENE_NAMES[scene], world.GetContacts().size()),
             "arrows: move, space: jump, tab: next scene",
             "right drag: orbit, wheel: zoom"});
        app.EndFrame();
    }
    return 0;
}
