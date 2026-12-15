# Rollback

A world saves its whole state as bytes and loads it back. That is all a rollback needs.

```cpp
std::span<const uint8_t> state = world.Save();
std::vector<uint8_t> saved(state.begin(), state.end());

world.Load(saved);
uint64_t checksum = world.Checksum();
```

- The saved bytes belong to the world and stay valid until the next save, so copy them.
- Identical worlds give identical bytes. `Load` returns false and leaves the world untouched when the data is not a valid save.
- `Checksum` hashes the state with xxHash, to compare worlds between players.
- Creating and destroying bodies, groups and shapes is part of the state, so spawning during a tick rolls back with everything else.

## With GekkoNet

Answer GekkoNet's save and load events with the world, and step it on advance events. Set `state_size` in the `GekkoConfig` to the largest save the game can make.

```cpp
case GekkoSaveEvent: {
    std::span<const uint8_t> state = world.Save();
    std::memcpy(event->data.save.state, state.data(), state.size());
    *event->data.save.state_len = unsigned(state.size());
    *event->data.save.checksum = unsigned(world.Checksum());
    break;
}
case GekkoLoadEvent:
    world.Load({event->data.load.state, event->data.load.state_len});
    break;
case GekkoAdvanceEvent:
    ApplyInputs(world, event->data.adv.inputs);
    world.Step();
    break;
```

The [rollback example](examples.md#rollback) rewinds 60 ticks, replays the inputs and checks the checksum matches.
