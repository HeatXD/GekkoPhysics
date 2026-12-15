#include "gekkophysics.h"

#include <stdio.h>

int main() {
    GekkoWorld* world = nullptr;
    GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
    gekko_world_create(&world, &config);

    GekkoBodyConfig floor = gekko_body_config(GekkoStaticBody, gekko_vec3(0, GEKKO_FIXED(-1), 0));
    GekkoShapeConfig floor_box =
        gekko_box(gekko_vec3(GEKKO_FIXED(10), GEKKO_FIXED(1), GEKKO_FIXED(10)));
    gekko_shape_add(world, gekko_body_create(world, &floor), &floor_box);

    GekkoBodyConfig crate = gekko_body_config(GekkoDynamicBody, gekko_vec3(0, GEKKO_FIXED(4), 0));
    int box = gekko_body_create(world, &crate);
    GekkoFixed half = gekko_fixed_ratio(1, 2);
    GekkoShapeConfig crate_box = gekko_box(gekko_vec3(half, half, half));
    gekko_shape_add(world, box, &crate_box);

    for (int tick = 1; tick <= 90; tick++) {
        int events = 0;
        gekko_world_step(world, &events);
        if (tick % 10 == 0) {
            int contacts = 0;
            gekko_world_contacts(world, &contacts);
            GekkoVec3 position = gekko_body_position(world, box);
            GekkoVec3 velocity = gekko_body_velocity(world, box);
            printf("tick %2d  y %6.3f  velocity %7.3f  contacts %d\n",
                   tick,
                   gekko_fixed_to_float(position.y),
                   gekko_fixed_to_float(velocity.y),
                   contacts);
        }
    }

    gekko_world_destroy(&world);
    return 0;
}
