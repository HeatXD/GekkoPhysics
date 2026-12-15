#include "gekkophysics.h"

#include <doctest/doctest.h>
#include <vector>

namespace {
GekkoWorld* MakeScene() {
    GekkoWorld* world = nullptr;
    GekkoWorldConfig config = gekko_world_config(GekkoWorld2D);
    gekko_world_create(&world, &config);

    GekkoBodyConfig ground = gekko_body_config(GekkoStaticBody, gekko_vec3(0, GEKKO_FIXED(-1), 0));
    int floor = gekko_body_create(world, &ground);
    GekkoShapeConfig floor_box =
        gekko_box(gekko_vec3(GEKKO_FIXED(50), GEKKO_FIXED(1), GEKKO_FIXED(1)));
    gekko_shape_add(world, floor, &floor_box);

    for (int i = 0; i < 20; i++) {
        GekkoBodyConfig crate = gekko_body_config(
            GekkoDynamicBody, gekko_vec3(gekko_fixed_ratio(i * 3, 2), GEKKO_FIXED(2 + i), 0));
        int body = gekko_body_create(world, &crate);
        GekkoShapeConfig shape =
            gekko_box(gekko_vec3(GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2));
        gekko_shape_add(world, body, &shape);
    }
    return world;
}
struct Resting {
    GekkoWorld* world = nullptr;
    int floor_shape = GEKKO_INVALID;
    int crate = GEKKO_INVALID;
    int crate_shape = GEKKO_INVALID;
};

Resting MakeRestingCrate() {
    Resting scene;
    GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
    gekko_world_create(&scene.world, &config);
    GekkoBodyConfig ground = gekko_body_config(GekkoStaticBody, gekko_vec3(0, -GEKKO_FIXED_ONE, 0));
    GekkoShapeConfig floor_box =
        gekko_box(gekko_vec3(GEKKO_FIXED(10), GEKKO_FIXED_ONE, GEKKO_FIXED(10)));
    scene.floor_shape =
        gekko_shape_add(scene.world, gekko_body_create(scene.world, &ground), &floor_box);
    GekkoBodyConfig crate =
        gekko_body_config(GekkoDynamicBody, gekko_vec3(0, GEKKO_FIXED_ONE / 2, 0));
    scene.crate = gekko_body_create(scene.world, &crate);
    GekkoShapeConfig crate_box =
        gekko_box(gekko_vec3(GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2));
    scene.crate_shape = gekko_shape_add(scene.world, scene.crate, &crate_box);
    int count = 0;
    for (int tick = 0; tick < 120; tick++) {
        gekko_world_step(scene.world, &count);
    }
    return scene;
}

int CountEvents(GekkoWorldEvent** events, int count, GekkoWorldEventType type, bool trigger) {
    int found = 0;
    for (int i = 0; i < count; i++) {
        found += events[i]->type == type && events[i]->data.contact.trigger == trigger;
    }
    return found;
}
} // namespace

TEST_SUITE("C API") {
    TEST_CASE("Values are made exactly") {
        CHECK(gekko_fixed_ratio(1, 2) == GEKKO_FIXED_ONE / 2);
        CHECK(gekko_fixed_ratio(-3, 4) == -GEKKO_FIXED_ONE * 3 / 4);
        CHECK(gekko_fixed_ratio(1, 3) == 21845);
        CHECK(gekko_fixed_ratio(-1, 3) == -21845);
        CHECK(gekko_fixed_ratio(1, 0) == 0);

        GekkoFixed value = 7;
        CHECK(gekko_fixed_parse("-1.25", &value));
        CHECK(value == -GEKKO_FIXED_ONE * 5 / 4);
        CHECK(gekko_fixed_parse("0.1", &value));
        CHECK(value == gekko_fixed_ratio(1, 10));
        CHECK(gekko_fixed_parse("3", &value));
        CHECK(value == GEKKO_FIXED(3));
        value = 7;
        CHECK_FALSE(gekko_fixed_parse("1.2x", &value));
        CHECK_FALSE(gekko_fixed_parse("", &value));
        CHECK_FALSE(gekko_fixed_parse("-", &value));
        CHECK(value == 7);
    }

    TEST_CASE("Configs start from defaults") {
        GekkoBodyConfig body = gekko_body_config(GekkoDynamicBody, gekko_vec3(0, 0, 0));
        CHECK(body.mass == GEKKO_FIXED_ONE);
        CHECK(body.basis.x.x == GEKKO_FIXED_ONE);
        CHECK(body.basis.y.y == GEKKO_FIXED_ONE);
        GekkoShapeConfig sphere = gekko_sphere(GEKKO_FIXED_ONE);
        CHECK(sphere.layer == 1);
        CHECK(sphere.mask == GEKKO_ALL_LAYERS);
    }

    TEST_CASE("Handles are guarded") {
        GekkoWorld* world = nullptr;
        GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
        CHECK(gekko_world_create(&world, &config));
        CHECK_FALSE(gekko_world_create(&world, &config));
        CHECK_FALSE(gekko_body_valid(world, 3));
        CHECK_FALSE(gekko_body_destroy(world, 3));
        CHECK(gekko_shape_add(world, 3, nullptr) == GEKKO_INVALID);
        CHECK(gekko_world_destroy(&world));
        CHECK(world == nullptr);
        CHECK_FALSE(gekko_world_destroy(&world));
    }

    TEST_CASE("Bodies are counted") {
        GekkoWorld* world = MakeScene();
        CHECK(gekko_world_body_count(world) == 21);
        gekko_body_destroy(world, 0);
        CHECK(gekko_world_body_count(world) == 20);
        gekko_world_destroy(&world);
    }

    TEST_CASE("Two worlds built the same stay the same") {
        GekkoWorld* a = MakeScene();
        GekkoWorld* b = MakeScene();
        int count = 0;
        for (int tick = 0; tick < 240; tick++) {
            gekko_world_step(a, &count);
            gekko_world_step(b, &count);
            REQUIRE(gekko_world_checksum(a) == gekko_world_checksum(b));
        }
        gekko_world_destroy(&a);
        gekko_world_destroy(&b);
    }

    TEST_CASE("Loading a save resimulates the same ticks") {
        GekkoWorld* world = MakeScene();
        int count = 0;
        for (int tick = 0; tick < 30; tick++) {
            gekko_world_step(world, &count);
        }
        unsigned int length = 0;
        const unsigned char* data = gekko_world_save(world, &length);
        std::vector<unsigned char> saved(data, data + length);

        std::vector<unsigned int> first;
        for (int tick = 0; tick < 60; tick++) {
            gekko_world_step(world, &count);
            first.push_back(gekko_world_checksum(world));
        }
        REQUIRE(gekko_world_load(world, saved.data(), unsigned(saved.size())));
        for (int tick = 0; tick < 60; tick++) {
            gekko_world_step(world, &count);
            REQUIRE(gekko_world_checksum(world) == first[tick]);
        }
        CHECK_FALSE(gekko_world_load(world, saved.data(), 3));
        gekko_world_destroy(&world);
    }

    TEST_CASE("Contacts start and end as events") {
        GekkoWorld* world = MakeScene();
        int count = 0;
        int started = 0;
        for (int tick = 0; tick < 120; tick++) {
            GekkoWorldEvent** events = gekko_world_step(world, &count);
            for (int i = 0; i < count; i++) {
                started += events[i]->type == GekkoContactStarted;
            }
        }
        CHECK(started > 0);
        gekko_world_contacts(world, &count);
        CHECK(count > 0);
        gekko_world_destroy(&world);
    }

    TEST_CASE("A character moves and lands") {
        GekkoWorld* world = MakeScene();
        GekkoBodyConfig config =
            gekko_body_config(GekkoKinematicBody, gekko_vec3(GEKKO_FIXED(-20), GEKKO_FIXED(2), 0));
        int character = gekko_body_create(world, &config);
        GekkoShapeConfig capsule = gekko_capsule(GEKKO_FIXED_ONE / 2, GEKKO_FIXED(2));
        gekko_shape_add(world, character, &capsule);

        GekkoMoveConfig move = gekko_move_config(gekko_vec3(0, GEKKO_FIXED_ONE, 0));
        GekkoVec3 velocity = gekko_vec3(0, 0, 0);
        GekkoMoveResult result{};
        for (int tick = 0; tick < 60; tick++) {
            velocity.y -= GEKKO_FIXED(10) / 60;
            result = gekko_body_move(world, character, velocity, &move);
            velocity = result.velocity;
        }
        CHECK(result.on_floor);
        CHECK(gekko_body_position(world, character).y > 0);

        GekkoQueryHit hit;
        GekkoQueryFilter filter = gekko_query_filter(GEKKO_ALL_LAYERS);
        filter.exclude_body = character;
        CHECK(gekko_query_ray(world,
                              gekko_vec3(GEKKO_FIXED(-20), GEKKO_FIXED(5), 0),
                              gekko_vec3(GEKKO_FIXED(-20), GEKKO_FIXED(-5), 0),
                              &filter,
                              &hit));
        CHECK(hit.normal.y == GEKKO_FIXED_ONE);
        gekko_world_destroy(&world);
    }

    TEST_CASE("A character reports the box it walks into and can push it") {
        GekkoWorld* world = nullptr;
        GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
        gekko_world_create(&world, &config);
        GekkoBodyConfig ground =
            gekko_body_config(GekkoStaticBody, gekko_vec3(0, -GEKKO_FIXED_ONE, 0));
        GekkoShapeConfig floor_box =
            gekko_box(gekko_vec3(GEKKO_FIXED(50), GEKKO_FIXED_ONE, GEKKO_FIXED(50)));
        int floor = gekko_body_create(world, &ground);
        gekko_shape_add(world, floor, &floor_box);

        GekkoBodyConfig crate_config =
            gekko_body_config(GekkoDynamicBody, gekko_vec3(GEKKO_FIXED(3), GEKKO_FIXED_ONE / 2, 0));
        int crate = gekko_body_create(world, &crate_config);
        GekkoShapeConfig crate_box =
            gekko_box(gekko_vec3(GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2));
        int crate_shape = gekko_shape_add(world, crate, &crate_box);

        GekkoBodyConfig player_config =
            gekko_body_config(GekkoKinematicBody, gekko_vec3(0, GEKKO_FIXED_ONE, 0));
        int player = gekko_body_create(world, &player_config);
        GekkoShapeConfig capsule = gekko_capsule(GEKKO_FIXED_ONE / 2, GEKKO_FIXED(2));
        gekko_shape_add(world, player, &capsule);

        GekkoMoveConfig move = gekko_move_config(gekko_vec3(0, GEKKO_FIXED_ONE, 0));
        GekkoVec3 velocity = gekko_vec3(0, 0, 0);
        GekkoMoveResult result{};
        GekkoMoveHit pushed{};
        bool found = false;
        int count = 0;
        for (int tick = 0; tick < 60 && !found; tick++) {
            velocity.x = GEKKO_FIXED(4);
            velocity.y -= GEKKO_FIXED(10) / 60;
            result = gekko_body_move(world, player, velocity, &move);
            velocity = result.velocity;
            const GekkoMoveHit* hits = gekko_body_move_hits(world, &count);
            CHECK(count == int(result.collisions));
            for (int i = 0; i < count; i++) {
                if (hits[i].body == crate) {
                    pushed = hits[i];
                    found = true;
                }
            }
            gekko_world_step(world, &count);
        }
        REQUIRE(found);
        CHECK(pushed.shape == crate_shape);
        CHECK(pushed.normal.x == -GEKKO_FIXED_ONE);
        CHECK(pushed.point.x > GEKKO_FIXED(2));
        CHECK(pushed.remainder.x > 0);
        CHECK(result.on_wall);
        CHECK(result.wall_normal.x == -GEKKO_FIXED_ONE);

        GekkoFixed before = gekko_body_position(world, crate).x;
        gekko_body_set_velocity(world, crate, gekko_vec3(GEKKO_FIXED(4), 0, 0));
        gekko_world_step(world, &count);
        CHECK(gekko_body_position(world, crate).x > before);

        gekko_body_move(world, player, gekko_vec3(-GEKKO_FIXED(4), 0, 0), &move);
        const GekkoMoveHit* hits = gekko_body_move_hits(world, &count);
        REQUIRE(count == 1);
        CHECK(hits[0].body == floor);
        CHECK(hits[0].normal.y == GEKKO_FIXED_ONE);
        gekko_world_destroy(&world);
    }

    TEST_CASE("Changing layers and masks ends contacts and wakes the bodies") {
        Resting scene = MakeRestingCrate();
        REQUIRE(gekko_body_sleeping(scene.world, scene.crate));

        gekko_shape_set_layer(scene.world, scene.crate_shape, 2);
        gekko_shape_set_mask(scene.world, scene.crate_shape, 2);
        gekko_shape_set_mask(scene.world, scene.floor_shape, 1);
        CHECK(gekko_shape_layer(scene.world, scene.crate_shape) == 2);
        CHECK(gekko_shape_mask(scene.world, scene.crate_shape) == 2);
        CHECK(gekko_shape_mask(scene.world, scene.floor_shape) == 1);
        CHECK_FALSE(gekko_body_sleeping(scene.world, scene.crate));

        int count = 0;
        GekkoWorldEvent** events = gekko_world_step(scene.world, &count);
        CHECK(count == 1);
        CHECK(CountEvents(events, count, GekkoContactEnded, false) == 1);
        gekko_world_contacts(scene.world, &count);
        CHECK(count == 0);

        GekkoFixed before = gekko_body_position(scene.world, scene.crate).y;
        for (int tick = 0; tick < 10; tick++) {
            gekko_world_step(scene.world, &count);
            CHECK(count == 0);
        }
        CHECK(gekko_body_position(scene.world, scene.crate).y < before);
        gekko_world_destroy(&scene.world);
    }

    TEST_CASE("Turning a shape into a trigger restarts its contacts as triggers") {
        Resting scene = MakeRestingCrate();
        REQUIRE(gekko_body_sleeping(scene.world, scene.crate));

        gekko_shape_set_trigger(scene.world, scene.crate_shape, true);
        CHECK(gekko_shape_trigger(scene.world, scene.crate_shape));
        CHECK_FALSE(gekko_body_sleeping(scene.world, scene.crate));

        int count = 0;
        GekkoWorldEvent** events = gekko_world_step(scene.world, &count);
        CHECK(count == 2);
        CHECK(events[0]->type == GekkoContactEnded);
        CHECK_FALSE(events[0]->data.contact.trigger);
        CHECK(events[1]->type == GekkoContactStarted);
        CHECK(events[1]->data.contact.trigger);

        GekkoFixed before = gekko_body_position(scene.world, scene.crate).y;
        for (int tick = 0; tick < 10; tick++) {
            gekko_world_step(scene.world, &count);
        }
        CHECK(gekko_body_position(scene.world, scene.crate).y < before);
        gekko_world_destroy(&scene.world);
    }

    TEST_CASE("Widening a static mask wakes the body resting on it") {
        Resting scene = MakeRestingCrate();
        gekko_shape_set_mask(scene.world, scene.crate_shape, 0);
        gekko_shape_set_mask(scene.world, scene.floor_shape, 0);
        int count = 0;
        for (int tick = 0; tick < 120; tick++) {
            gekko_world_step(scene.world, &count);
        }
        REQUIRE(gekko_body_position(scene.world, scene.crate).y < -GEKKO_FIXED_ONE);
        gekko_body_set_position(scene.world, scene.crate, gekko_vec3(0, -GEKKO_FIXED_ONE, 0));
        gekko_body_set_velocity(scene.world, scene.crate, gekko_vec3(0, 0, 0));
        gekko_world_set_gravity(scene.world, gekko_vec3(0, 0, 0));
        for (int tick = 0; tick < 120; tick++) {
            gekko_world_step(scene.world, &count);
        }
        REQUIRE(gekko_body_sleeping(scene.world, scene.crate));

        gekko_shape_set_mask(scene.world, scene.floor_shape, GEKKO_ALL_LAYERS);
        CHECK_FALSE(gekko_body_sleeping(scene.world, scene.crate));
        GekkoWorldEvent** events = gekko_world_step(scene.world, &count);
        CHECK(CountEvents(events, count, GekkoContactStarted, false) == 1);
        gekko_world_destroy(&scene.world);
    }

    TEST_CASE("A manual kinematic body keeps still but carries what rides it") {
        for (bool manual : {false, true}) {
            GekkoWorld* world = nullptr;
            GekkoWorldConfig config = gekko_world_config(GekkoWorld3D);
            gekko_world_create(&world, &config);

            GekkoBodyConfig platform_config =
                gekko_body_config(GekkoKinematicBody, gekko_vec3(0, 0, 0));
            platform_config.velocity = gekko_vec3(GEKKO_FIXED(2), 0, 0);
            platform_config.manual = manual;
            int platform = gekko_body_create(world, &platform_config);
            GekkoShapeConfig slab =
                gekko_box(gekko_vec3(GEKKO_FIXED(5), GEKKO_FIXED_ONE / 2, GEKKO_FIXED(5)));
            gekko_shape_add(world, platform, &slab);

            GekkoBodyConfig crate_config =
                gekko_body_config(GekkoDynamicBody, gekko_vec3(0, GEKKO_FIXED_ONE, 0));
            int crate = gekko_body_create(world, &crate_config);
            GekkoShapeConfig crate_box = gekko_box(
                gekko_vec3(GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2, GEKKO_FIXED_ONE / 2));
            gekko_shape_add(world, crate, &crate_box);

            int count = 0;
            for (int tick = 0; tick < 30; tick++) {
                gekko_world_step(world, &count);
            }
            unsigned int length = 0;
            const unsigned char* data = gekko_world_save(world, &length);
            std::vector<unsigned char> saved(data, data + length);
            GekkoWorld* copy = nullptr;
            gekko_world_create(&copy, &config);
            REQUIRE(gekko_world_load(copy, saved.data(), length));

            for (int tick = 0; tick < 30; tick++) {
                gekko_world_step(world, &count);
                gekko_world_step(copy, &count);
                REQUIRE(gekko_world_checksum(world) == gekko_world_checksum(copy));
            }
            GekkoFixed platform_x = gekko_body_position(copy, platform).x;
            CHECK(gekko_body_velocity(copy, platform).x == GEKKO_FIXED(2));
            CHECK(gekko_body_position(copy, crate).x > GEKKO_FIXED_ONE);
            if (manual) {
                CHECK(platform_x == 0);
            } else {
                CHECK(platform_x > GEKKO_FIXED_ONE);
            }
            gekko_world_destroy(&world);
            gekko_world_destroy(&copy);
        }
    }

    TEST_CASE("Deterministic math") {
        CHECK(gekko_fixed_mul(GEKKO_FIXED(3), GEKKO_FIXED_ONE / 2) == GEKKO_FIXED_ONE * 3 / 2);
        CHECK(gekko_fixed_div(GEKKO_FIXED(3), GEKKO_FIXED(2)) == GEKKO_FIXED_ONE * 3 / 2);
        CHECK(gekko_fixed_div(GEKKO_FIXED(3), 0) == 0);
        CHECK(gekko_fixed_sqrt(GEKKO_FIXED(9)) == GEKKO_FIXED(3));
        CHECK(gekko_fixed_sin(GEKKO_FIXED(90)) == GEKKO_FIXED_ONE);
        CHECK(gekko_fixed_cos(GEKKO_FIXED(180)) == -GEKKO_FIXED_ONE);
        GekkoBasis turned = gekko_basis_euler(gekko_vec3(0, 0, GEKKO_FIXED(90)));
        CHECK(turned.x.y == GEKKO_FIXED_ONE);
    }
}
