#include "example_app.h"

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

using Clock = std::chrono::steady_clock;

namespace {

enum class SceneKind { Spheres2D, Boxes2D, Mixed3D };

const char* SCENE_NAMES[] = {"spheres2d", "boxes2d", "mixed3d"};
const int COUNTS[] = {100, 250, 500, 1000, 2000, 4000};
const int COUNT_OPTIONS = 6;

struct Stats {
    double save_microseconds = 0;
    double load_microseconds = 0;
    size_t save_bytes = 0;
};

struct Rng {
    uint32_t state;

    uint32_t Next() {
        state = state * 1664525u + 1013904223u;
        return state >> 8;
    }

    int Range(int low, int high) {
        return low + int(Next() % uint32_t(high - low + 1));
    }
};

int CeilRoot(int count, int power) {
    int root = 1;
    while ((power == 2 ? root * root : root * root * root) < count) {
        root++;
    }
    return root;
}

void AddWall(GekkoWorld* world, GekkoVec3 center, GekkoVec3 half_extents) {
    Examples::AddBody(world, gekko_body_config(GekkoStaticBody, center), gekko_box(half_extents));
}

GekkoShapeConfig BodyShape(SceneKind kind, int index, Rng& rng) {
    GekkoFixed half = gekko_fixed_ratio(1, 2);
    if (kind == SceneKind::Spheres2D || (kind == SceneKind::Mixed3D && index % 3 == 0)) {
        return gekko_sphere(half);
    }
    GekkoShapeConfig box = gekko_box(gekko_vec3(half, half, half));
    if (kind == SceneKind::Boxes2D) {
        return box;
    }
    if (index % 3 == 1) {
        box.basis = gekko_basis_euler(gekko_vec3(0, GEKKO_FIXED(rng.Range(0, 89)), 0));
        return box;
    }
    return gekko_capsule(gekko_fixed_ratio(2, 5), gekko_fixed_ratio(9, 5));
}

GekkoWorld* Build(SceneKind kind, int count) {
    bool flat = kind != SceneKind::Mixed3D;
    GekkoWorld* world = nullptr;
    GekkoWorldConfig config = gekko_world_config(flat ? GekkoWorld2D : GekkoWorld3D);
    gekko_world_create(&world, &config);

    int per_row = CeilRoot(count, flat ? 2 : 3);
    int spacing = 2;
    GekkoFixed half_width = GEKKO_FIXED(per_row * spacing / 2 + 4);
    GekkoFixed half_depth = flat ? GEKKO_FIXED(1) : half_width;
    GekkoFixed height = GEKKO_FIXED(per_row * spacing + 8);
    GekkoFixed thick = GEKKO_FIXED(1);
    GekkoFixed half_height = height / 2;

    AddWall(
        world, gekko_vec3(0, -thick, 0), gekko_vec3(half_width + thick, thick, half_depth + thick));
    AddWall(world,
            gekko_vec3(-half_width - thick, half_height, 0),
            gekko_vec3(thick, height, half_depth + thick));
    AddWall(world,
            gekko_vec3(half_width + thick, half_height, 0),
            gekko_vec3(thick, height, half_depth + thick));
    if (!flat) {
        AddWall(world,
                gekko_vec3(0, half_height, -half_depth - thick),
                gekko_vec3(half_width + thick, height, thick));
        AddWall(world,
                gekko_vec3(0, half_height, half_depth + thick),
                gekko_vec3(half_width + thick, height, thick));
    }

    Rng rng{12345u + uint32_t(kind) * 77u + uint32_t(count)};
    int start = 1 - per_row * spacing / 2;
    for (int i = 0; i < count; i++) {
        int x = i % per_row;
        int y = flat ? i / per_row : (i / per_row) % per_row;
        int z = flat ? 0 : i / (per_row * per_row);

        GekkoBodyConfig body =
            gekko_body_config(GekkoDynamicBody,
                              gekko_vec3(GEKKO_FIXED(start + x * spacing),
                                         GEKKO_FIXED(2 + y * spacing),
                                         flat ? 0 : GEKKO_FIXED(start + z * spacing)));
        GekkoFixed velocity_x = gekko_fixed_ratio(rng.Range(-50, 50), 10);
        GekkoFixed velocity_y = gekko_fixed_ratio(rng.Range(-50, 50), 10);
        GekkoFixed velocity_z = flat ? 0 : gekko_fixed_ratio(rng.Range(-50, 50), 10);
        body.velocity = gekko_vec3(velocity_x, velocity_y, velocity_z);
        Examples::AddBody(world, body, BodyShape(kind, i, rng));
    }
    return world;
}

void Smooth(double& average, Clock::duration duration) {
    double microseconds = std::chrono::duration<double, std::micro>(duration).count();
    average = average == 0 ? microseconds : average * 0.95 + microseconds * 0.05;
}

SceneKind ParseKind(const std::string& name) {
    for (int kind = 0; kind < 3; kind++) {
        if (name == SCENE_NAMES[kind]) {
            return SceneKind(kind);
        }
    }
    return SceneKind::Spheres2D;
}

int ClosestCount(int count) {
    int index = 0;
    while (index + 1 < COUNT_OPTIONS && COUNTS[index] < count) {
        index++;
    }
    return index;
}

void FitCamera(Examples::OrbitCamera& orbit, SceneKind kind, int count) {
    bool flat = kind != SceneKind::Mixed3D;
    float width = float(CeilRoot(count, flat ? 2 : 3) * 2 + 10);
    orbit.planar = flat;
    orbit.distance = flat ? width * 0.65f : width * 1.6f;
    orbit.target = {0, flat ? orbit.distance / 2 - 2 : 2, 0};
    orbit.pitch = 40;
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics stress");
    SceneKind kind = ParseKind(app.Option("--scene", "spheres2d"));
    int count_index = ClosestCount(app.Option("--count", 1000));

    Examples::OrbitCamera orbit;
    GekkoWorld* world = nullptr;
    Stats stats;
    std::vector<unsigned char> state;
    auto rebuild = [&]() {
        gekko_world_destroy(&world);
        world = Build(kind, COUNTS[count_index]);
        FitCamera(orbit, kind, COUNTS[count_index]);
        stats = Stats();
    };
    rebuild();

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        for (int key = KEY_ONE; key <= KEY_THREE; key++) {
            if (IsKeyPressed(key)) {
                kind = SceneKind(key - KEY_ONE);
                rebuild();
            }
        }
        if (IsKeyPressed(KEY_UP) && count_index + 1 < COUNT_OPTIONS) {
            count_index++;
            rebuild();
        }
        if (IsKeyPressed(KEY_DOWN) && count_index > 0) {
            count_index--;
            rebuild();
        }
        if (IsKeyPressed(KEY_R)) {
            rebuild();
        }

        Clock::time_point before_save = Clock::now();
        unsigned int length = 0;
        const unsigned char* data = gekko_world_save(world, &length);
        state.assign(data, data + length);
        Clock::time_point before_load = Clock::now();
        gekko_world_load(world, state.data(), unsigned(state.size()));
        Clock::time_point after_load = Clock::now();
        Smooth(stats.save_microseconds, before_load - before_save);
        Smooth(stats.load_microseconds, after_load - before_load);
        stats.save_bytes = state.size();
        int events = 0;
        app.Step(world, &events);

        app.debug_draw.detail = COUNTS[count_index] > 1000 ? 6 : 10;
        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(world);
        EndMode3D();
        app.DrawHud({TextFormat("save %.1f us  load %.1f us  %zu bytes",
                                stats.save_microseconds,
                                stats.load_microseconds,
                                stats.save_bytes),
                     TextFormat("%s  bodies %d  contacts %d",
                                SCENE_NAMES[int(kind)],
                                gekko_world_body_count(world),
                                Examples::ContactCount(world)),
                     "1 2 3: scene, up/down: body count, R: restart"});
        app.EndFrame();
    }
    gekko_world_destroy(&world);
    return 0;
}
