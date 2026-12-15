#include "test_scenes.h"

#include <chrono>
#include <cstdio>
#include <cstring>

using namespace TestScenes;
using Clock = std::chrono::steady_clock;

namespace {

const char* SCENE_NAMES[] = {"2d spheres", "2d boxes", "3d mixed", "3d compound"};
const int SCENE_COUNT = 4;
const int COUNTS[] = {100, 250, 500, 1000, 2000, 4000, 10000};
const double FRAME_USEC = 1000000.0 / 60.0;

double Microseconds(Clock::duration duration) {
    return std::chrono::duration<double, std::micro>(duration).count();
}

void Run(SceneKind kind, int count, int ticks, int threads) {
    Scene scene;
    Build(scene, kind, count, uint8_t(threads));

    double tick_total = 0;
    double save_total = 0;
    double load_total = 0;
    size_t state_bytes = 0;
    for (int tick = 0; tick < ticks; tick++) {
        Clock::time_point before_save = Clock::now();
        std::vector<uint8_t> state = Save(scene.world);
        Clock::time_point before_load = Clock::now();
        Load(scene.world, state);
        Clock::time_point before_tick = Clock::now();
        scene.world.Step();
        Clock::time_point after_tick = Clock::now();

        save_total += Microseconds(before_load - before_save);
        load_total += Microseconds(before_tick - before_load);
        tick_total += Microseconds(after_tick - before_tick);
        state_bytes = state.size();
    }

    double tick = tick_total / ticks;
    double save = save_total / ticks;
    double load = load_total / ticks;
    int budget = int((FRAME_USEC - load) / (tick + save));
    std::printf("%-11s %6d %10.1f %9.1f %9.1f %10zu %8d %016llx\n",
                SCENE_NAMES[int(kind)],
                count,
                tick,
                save,
                load,
                state_bytes,
                budget,
                static_cast<unsigned long long>(HashBodies(scene)));
}

void RunQueries(SceneKind kind, int count, int ticks, int queries, int threads) {
    Scene scene;
    Build(scene, kind, count, uint8_t(threads));
    bool flat = kind == SceneKind::Spheres2D || kind == SceneKind::Boxes2D;
    int reach = CeilRoot(count, flat ? 2 : 3) + 4;
    int top = reach * 2 + 4;
    Rng rng{99u + uint32_t(kind)};
    auto point = [&]() {
        return Vec3(Unit{rng.Range(-reach, reach)},
                    Unit{rng.Range(0, top)},
                    flat ? Unit{0} : Unit{rng.Range(-reach, reach)});
    };

    double ray_total = 0;
    double overlap_total = 0;
    double cast_total = 0;
    int ray_hits = 0;
    int overlaps = 0;
    int cast_hits = 0;
    const ShapeDef probe = ShapeDef::Sphere(Fraction(1, 2));
    for (int tick = 0; tick < ticks; tick++) {
        scene.world.Step();
        RayHit hit;
        Clock::time_point start = Clock::now();
        for (int i = 0; i < queries; i++) {
            Vec3 from = point();
            ray_hits += scene.world.RayCast(from, point(), hit);
        }
        Clock::time_point after_rays = Clock::now();
        for (int i = 0; i < queries; i++) {
            overlaps += scene.world.OverlapShape(probe, point()).size();
        }
        Clock::time_point after_overlaps = Clock::now();
        for (int i = 0; i < queries; i++) {
            Vec3 from = point();
            Vec3 to =
                from + Vec3(Unit{rng.Range(-5, 5)}, Unit{rng.Range(-5, 5)}, Unit{rng.Range(-5, 5)});
            cast_hits += scene.world.ShapeCast(probe, Mat3(), from, to, hit);
        }
        Clock::time_point after_casts = Clock::now();
        ray_total += Microseconds(after_rays - start);
        overlap_total += Microseconds(after_overlaps - after_rays);
        cast_total += Microseconds(after_casts - after_overlaps);
    }

    double total = double(ticks) * queries;
    std::printf("%-11s %6d %10.2f %10.2f %10.2f %8.3f %8.3f %8.3f\n",
                SCENE_NAMES[int(kind)],
                count,
                ray_total / total,
                overlap_total / total,
                cast_total / total,
                ray_hits / total,
                overlaps / total,
                cast_hits / total);
}

} // namespace

int main(int argc, char** argv) {
    int ticks = 600;
    int max_count = 10000;
    int query_ticks = 60;
    int queries = 1000;
    int threads = 1;
    for (int i = 1; i < argc; i++) {
        if (std::strncmp(argv[i], "--ticks=", 8) == 0) {
            ticks = std::atoi(argv[i] + 8);
        } else if (std::strncmp(argv[i], "--max=", 6) == 0) {
            max_count = std::atoi(argv[i] + 6);
        } else if (std::strncmp(argv[i], "--query-ticks=", 14) == 0) {
            query_ticks = std::atoi(argv[i] + 14);
        } else if (std::strncmp(argv[i], "--threads=", 10) == 0) {
            threads = std::atoi(argv[i] + 10);
        }
    }

    std::printf("%-11s %6s %10s %9s %9s %10s %8s %s\n",
                "scene",
                "bodies",
                "tick us",
                "save us",
                "load us",
                "bytes",
                "budget",
                "bodies hash");
    for (int kind = 0; kind < SCENE_COUNT; kind++) {
        for (int count : COUNTS) {
            if (count <= max_count) {
                Run(SceneKind(kind), count, ticks, threads);
            }
        }
    }

    std::printf("\n%-11s %6s %10s %10s %10s %8s %8s %8s\n",
                "scene",
                "bodies",
                "ray us",
                "overlap us",
                "cast us",
                "ray hit",
                "overlaps",
                "cast hit");
    for (int kind = 0; kind < SCENE_COUNT; kind++) {
        RunQueries(SceneKind(kind), 1000, query_ticks, queries, threads);
    }
    return 0;
}
