# Rollback

A world saves its whole state as bytes and loads it back. That is all a rollback needs.

```c
unsigned int length = 0;
const unsigned char* data = gekko_world_save(world, &length);
memcpy(saved, data, length);

gekko_world_load(world, saved, length);
unsigned int checksum = gekko_world_checksum(world);
```

- The saved bytes belong to the world and stay valid until the next save, so copy them.
- Identical worlds give identical bytes. `gekko_world_load` returns false and leaves the world untouched when the data is not a valid save.
- `gekko_world_checksum` hashes the state with xxHash, to compare worlds between players.
- Creating and destroying bodies is part of the state, so spawning during a tick rolls back with everything else.

## With GekkoNet

Answer GekkoNet's save and load events with the world, and step it on advance events. Set `state_size` in the `GekkoConfig` to the largest save the game can make.

```c
case GekkoSaveEvent: {
    unsigned int length = 0;
    const unsigned char* data = gekko_world_save(world, &length);
    memcpy(event->data.save.state, data, length);
    *event->data.save.state_len = length;
    *event->data.save.checksum = gekko_world_checksum(world);
    break;
}
case GekkoLoadEvent:
    gekko_world_load(world, event->data.load.state, event->data.load.state_len);
    break;
case GekkoAdvanceEvent:
    apply_inputs(world, event->data.adv.inputs);
    gekko_world_step(world, &count);
    break;
```

The [rollback example](examples.md#rollback) rewinds 60 ticks, replays the inputs and checks the checksum matches.
