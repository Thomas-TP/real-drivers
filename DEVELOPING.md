# How it works and how to change it

Everything is plain Lua, nothing to compile. You need BeamNG.drive and a text editor.

## Try a change

1. In your BeamNG.drive user folder, make the folder `mods/unpacked/real-drivers` and copy the content of [`mod/`](mod) into it. If you have the zip of the mod installed, disable it first.
2. Start the game, load West Coast USA and turn traffic on.
3. Change a file, then reload: `Ctrl+L` for the files under `lua/ge`, `Ctrl+Shift+R` for the files under `lua/vehicle`.
4. Errors show up in the console (`~`). A driver that fails six times hands the car back to the game's own AI.

## See what a driver thinks

[`dev/`](dev) holds a view that is not part of the zip. Copy its content into the same folder, then type in the console:

```lua
extensions.load("bngai_view") bngai_view.show(true)
```

Roads are coloured by class, with their speed limits. Cars are green when the driver sees them, yellow when they are only remembered, red when they were not noticed. Yellow lines are the ways they may take. `bngai_view.follow(<vehicle id>)` follows one driver.

## Which file does what

For the whole map, in `mod/lua/ge/extensions/bngai/`:

| File | Task |
|---|---|
| `start.lua` | starts with the game's traffic, on/off switch |
| `traffic.lua` | puts a driver with a character of their own into each traffic car |
| `roadmap.lua` | works out road classes, speed limits and who gives way, from the map and its signs |
| `terrain.lua` | painted lines, surfaces and buildings beside the roads |
| `maps/<level>.json` | corrections by hand for one map |

For each car, in `mod/lua/vehicle/extensions/bngai/`:

| File | Task |
|---|---|
| `perception.lua` | what this driver can see and notice |
| `prediction.lua` | where the others may be in the next seconds |
| `track.lua` | the line to drive: route, lane, bends |
| `driver.lua` | decides: speed, giving way, passing, evading |
| `maneuver.lua` | tries a move in the head before it is made |
| `room.lua` | finds a way between walls and kerbs in tight places |
| `hands.lua` | turns the wish into steering wheel and pedals |
| `turning.lua` | how tightly each vehicle turns, measured in the game |

Ten times a second a driver looks, foresees and decides; steering and pedals are worked every frame. Three rules hold everywhere:

- A driver only reacts to what `perception.lua` says they saw. Never use the true position of a car elsewhere.
- `ai.lua` and the other files of the game are not changed. The mod takes over in `M.enable` and gives back in `M.disable`, both in `driver.lua`.
- Only ordinary traffic is driven. Chases, fleeing and scripted cars stay with the game.

Good to know about the game: nearly every wall is only there for a ray that hits its front, so look along a line there and back. `getSurfaceHeightBelow` does not know the holes of tunnel mouths; a ray downwards does.

## Common changes

- **Characters:** `person()` in `traffic.lua` draws them, `DEFAULT` in `driver.lua` lists every trait.
- **Speed limits:** the classes and their limits are in `roadmap.lua`. For one wrong road, use `maps/<level>.json`.
- **A new map:** it works from its road data alone. Add `maps/<level>.json` where that data is wrong; `west_coast_usa.json` shows the format.

## Send a change

Fork, change, open a pull request. Say which map and place you tried it at, and what the drivers did before and after. By sending a change you agree that it is published under the [license](LICENSE) of this repository and that the permission for BeamNG GmbH in [NOTICE.md](NOTICE.md) covers it too.
