#include "example_app.h"

#include <cstdint>
#include <vector>

using namespace GekkoPhysics;

namespace {

const int HISTORY = 120;
const int REWIND_TICKS = 60;
const int AUTO_REWIND_INTERVAL = 120;
const int MAX_BALLS = 120;
const Unit HALF = Unit{1} / Unit{2};

struct Frame {
    Vec<uint8_t> state;
    int input = 0;
    uint64_t hash = 0;
};

struct Game {
    World world;
    BodyId paddle = INVALID_ID;
    int tick = 0;
    Frame history[HISTORY];
};

void AddStatic(World& world, Vec3 position, Vec3 half_extents) {
    BodyDef body;
    body.type = BodyType::Static;
    body.position = position;
    world.AddShape(world.CreateBody(body), ShapeDef::Box(half_extents));
}

void Build(Game& game) {
    game.world = World(WorldDef{.dimensions = Dimensions::Two});
    game.tick = 0;
    AddStatic(game.world, Vec3(Unit{0}, Unit{0} - HALF, Unit{0}), Vec3(Unit{12}, HALF, Unit{1}));
    AddStatic(game.world, Vec3(Unit{-12}, Unit{6}, Unit{0}), Vec3(HALF, Unit{6}, Unit{1}));
    AddStatic(game.world, Vec3(Unit{12}, Unit{6}, Unit{0}), Vec3(HALF, Unit{6}, Unit{1}));

    BodyDef paddle;
    paddle.type = BodyType::Kinematic;
    paddle.position = Vec3(Unit{0}, Unit{3}, Unit{0});
    game.paddle = game.world.CreateBody(paddle);
    game.world.AddShape(game.paddle, ShapeDef::Box(Vec3(Unit{3}, HALF / Unit{2}, HALF)));
}

uint64_t Hash(const Vec<uint8_t>& bytes) {
    uint64_t hash = 1469598103934665603ull;
    for (uint8_t byte : bytes) {
        hash = (hash ^ byte) * 1099511628211ull;
    }
    return hash;
}

Vec<uint8_t> Save(const World& world) {
    Vec<uint8_t> bytes;
    MemStream stream(&bytes);
    world.Save(stream);
    return bytes;
}

void Load(World& world, Vec<uint8_t>& bytes) {
    MemStream stream(&bytes);
    world.Load(stream);
}

void Simulate(Game& game, int input, Examples::App& app) {
    int tick = game.tick;
    Body& paddle = game.world.GetBody(game.paddle);
    paddle.velocity.x = Unit{input * 8};
    if (tick % 10 == 0 && tick / 10 < MAX_BALLS) {
        BodyDef ball;
        ball.position = Vec3(Unit{(tick / 10) % 17 - 8}, Unit{14}, Unit{0});
        game.world.AddShape(game.world.CreateBody(ball),
                            (tick / 10) % 2 ? ShapeDef::Sphere(HALF)
                                            : ShapeDef::Box(Vec3(HALF, HALF, HALF)));
    }
    app.Step(game.world);
    game.tick++;
}

void Advance(Game& game, int input, Examples::App& app) {
    Frame& frame = game.history[game.tick % HISTORY];
    frame.state = Save(game.world);
    frame.input = input;
    Simulate(game, input, app);
    game.history[game.tick % HISTORY].hash = Hash(Save(game.world));
}

bool Rewind(Game& game, int ticks, Examples::App& app) {
    int present = game.tick;
    uint64_t expected = game.history[present % HISTORY].hash;
    game.tick = present - ticks;
    Load(game.world, game.history[game.tick % HISTORY].state);
    while (game.tick < present) {
        Simulate(game, game.history[game.tick % HISTORY].input, app);
    }
    return Hash(Save(game.world)) == expected;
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
                             : matched       ? "hash matches"
                                             : "HASH MISMATCH";
        app.DrawHud(
            {TextFormat("tick %d  bodies %u", game.tick, game.world.BodyCount()),
             TextFormat("state hash %016llx",
                        static_cast<unsigned long long>(game.history[game.tick % HISTORY].hash)),
             TextFormat("rewinds %d, last at tick %d: %s", rewinds, last_rewind, result),
             "arrows: move the paddle",
             TextFormat("R: rewind %d ticks and resimulate", REWIND_TICKS),
             auto_rewind ? "A: stop auto rewind and paddle" : "A: auto rewind and paddle"});
        app.EndFrame();
    }
    return 0;
}
