#include "example_app.h"

#include <vector>

namespace {

const int HISTORY = 120;
const int REWIND_TICKS = 60;
const int AUTO_REWIND_INTERVAL = 120;
const int MAX_BALLS = 120;
const GekkoFixed HALF = gekko_fixed_ratio(1, 2);

struct Frame {
    std::vector<unsigned char> state;
    int input = 0;
    unsigned int checksum = 0;
};

struct Game {
    GekkoWorld* world = nullptr;
    int paddle = GEKKO_INVALID;
    int tick = 0;
    Frame history[HISTORY];
};

void AddStatic(GekkoWorld* world, GekkoVec3 position, GekkoVec3 half_extents) {
    Examples::AddBody(world, gekko_body_config(GekkoStaticBody, position), gekko_box(half_extents));
}

void Build(Game& game) {
    gekko_world_destroy(&game.world);
    GekkoWorldConfig config = gekko_world_config(GekkoWorld2D);
    gekko_world_create(&game.world, &config);
    game.tick = 0;
    AddStatic(
        game.world, gekko_vec3(0, -HALF, 0), gekko_vec3(GEKKO_FIXED(12), HALF, GEKKO_FIXED(1)));
    AddStatic(game.world,
              gekko_vec3(GEKKO_FIXED(-12), GEKKO_FIXED(6), 0),
              gekko_vec3(HALF, GEKKO_FIXED(6), GEKKO_FIXED(1)));
    AddStatic(game.world,
              gekko_vec3(GEKKO_FIXED(12), GEKKO_FIXED(6), 0),
              gekko_vec3(HALF, GEKKO_FIXED(6), GEKKO_FIXED(1)));

    game.paddle =
        Examples::AddBody(game.world,
                          gekko_body_config(GekkoKinematicBody, gekko_vec3(0, GEKKO_FIXED(3), 0)),
                          gekko_box(gekko_vec3(GEKKO_FIXED(3), gekko_fixed_ratio(1, 4), HALF)));
}

void Save(GekkoWorld* world, std::vector<unsigned char>& state) {
    unsigned int length = 0;
    const unsigned char* data = gekko_world_save(world, &length);
    state.assign(data, data + length);
}

void Simulate(Game& game, int input, Examples::App& app) {
    int tick = game.tick;
    gekko_body_set_velocity(game.world, game.paddle, gekko_vec3(GEKKO_FIXED(input * 8), 0, 0));
    if (tick % 10 == 0 && tick / 10 < MAX_BALLS) {
        GekkoVec3 position = gekko_vec3(GEKKO_FIXED((tick / 10) % 17 - 8), GEKKO_FIXED(14), 0);
        GekkoShapeConfig shape =
            (tick / 10) % 2 ? gekko_sphere(HALF) : gekko_box(gekko_vec3(HALF, HALF, HALF));
        Examples::AddBody(game.world, gekko_body_config(GekkoDynamicBody, position), shape);
    }
    int events = 0;
    app.Step(game.world, &events);
    game.tick++;
}

void Advance(Game& game, int input, Examples::App& app) {
    Frame& frame = game.history[game.tick % HISTORY];
    Save(game.world, frame.state);
    frame.input = input;
    Simulate(game, input, app);
    game.history[game.tick % HISTORY].checksum = gekko_world_checksum(game.world);
}

bool Rewind(Game& game, int ticks, Examples::App& app) {
    int present = game.tick;
    unsigned int expected = game.history[present % HISTORY].checksum;
    game.tick = present - ticks;
    const std::vector<unsigned char>& state = game.history[game.tick % HISTORY].state;
    gekko_world_load(game.world, state.data(), unsigned(state.size()));
    while (game.tick < present) {
        Simulate(game, game.history[game.tick % HISTORY].input, app);
    }
    return gekko_world_checksum(game.world) == expected;
}

} // namespace

int main(int argc, char** argv) {
    Examples::App app(argc, argv, "GekkoPhysics rollback");
    Examples::OrbitCamera orbit;
    orbit.planar = true;
    orbit.target = {0, 6, 0};
    orbit.distance = 16;

    Game game;
    Build(game);
    bool auto_rewind = true;
    int rewinds = 0;
    int last_rewind = -1;
    bool matched = true;

    while (app.Running()) {
        Camera3D camera = orbit.Update();
        if (IsKeyPressed(KEY_A)) {
            auto_rewind = !auto_rewind;
        }
        int input = int(IsKeyDown(KEY_RIGHT)) - int(IsKeyDown(KEY_LEFT));
        if (input == 0 && auto_rewind) {
            input = (game.tick / 90) % 2 ? 1 : -1;
        }
        Advance(game, input, app);

        bool rewind = IsKeyPressed(KEY_R) || (auto_rewind && game.tick % AUTO_REWIND_INTERVAL == 0);
        if (rewind && game.tick > REWIND_TICKS) {
            matched = Rewind(game, REWIND_TICKS, app);
            rewinds++;
            last_rewind = game.tick;
        }

        app.BeginFrame();
        BeginMode3D(camera);
        app.DrawWorld(game.world);
        EndMode3D();
        const char* result = last_rewind < 0 ? "no rewind yet"
                             : matched       ? "checksum matches"
                                             : "CHECKSUM MISMATCH";
        app.DrawHud(
            {TextFormat("tick %d  bodies %d", game.tick, gekko_world_body_count(game.world)),
             TextFormat("state checksum %08x", game.history[game.tick % HISTORY].checksum),
             TextFormat("rewinds %d, last at tick %d: %s", rewinds, last_rewind, result),
             "arrows: move the paddle",
             TextFormat("R: rewind %d ticks and resimulate", REWIND_TICKS),
             auto_rewind ? "A: stop auto rewind and paddle" : "A: auto rewind and paddle"});
        app.EndFrame();
    }
    gekko_world_destroy(&game.world);
    return 0;
}
