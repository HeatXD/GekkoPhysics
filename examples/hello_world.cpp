#include "gekkophysics.h"

#include <cstdio>

using namespace GekkoPhysics;

int main() {
    World world;

    BodyDef floor_def;
    floor_def.type = BodyType::Static;
    floor_def.position = Vec3(Unit{0}, Unit{-1}, Unit{0});
    BodyId floor = world.CreateBody(floor_def);
    world.AddShape(floor, ShapeDef::Box(Vec3(Unit{10}, Unit{1}, Unit{10})));

    BodyDef box_def;
    box_def.position = Vec3(Unit{0}, Unit{4}, Unit{0});
    BodyId box = world.CreateBody(box_def);
    Unit half = Unit{1} / Unit{2};
    world.AddShape(box, ShapeDef::Box(Vec3(half, half, half)));

    for (int tick = 1; tick <= 90; tick++) {
        world.Step();
        if (tick % 10 == 0) {
            const Body& body = world.GetBody(box);
            std::printf("tick %2d  y %6.3f  velocity %7.3f  contacts %zu\n",
                        tick,
                        static_cast<double>(body.position.y),
                        static_cast<double>(body.velocity.y),
                        world.GetContacts().size());
        }
    }
    return 0;
}
