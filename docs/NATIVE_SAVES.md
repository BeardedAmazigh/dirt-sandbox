# Native: the hangar, digging everywhere, and saved games

These are the native game's own (its highland map). The browser game and `--browser-map` are unchanged.

## Digging everywhere

The browser's map has bare rock on ridge lines and steep slopes that no machine can cut. On the native map the undiggable
layer lies deep under the ground everywhere (`src/terrain/mapgen.cpp`), so those slopes and ridges dig like the rest.

## The hangar

A hangar with a wide asphalt apron before its doors (`mapgen::HangarSite`, centre 56, 24). A new game puts every machine
there in a line. The two older bulldozers, BZ-24 and CZ-7, are no longer in the native game; the heavy bulldozer BZ-72 is.
That leaves 16 machines. With `--browser-map` the browser's 18 are there as before, for comparisons.

## Saved games

Single player only: Esc, **SAVE GAME** or **LOAD GAME**, six slots. The garage offers **LOAD A SAVED GAME** once there is
one. Saving over a slot, or leaving the game being played for a saved one, takes a second click. `--load FILE` starts from a
file. The files are `save1.dirtsave` to `save6.dirtsave`, beside `settings.txt`.

| Kept | Not kept |
|---|---|
| the ground: every 8 m block that differs from the new map, and its loose earth | the tyre and track marks drawn on it (the ruts stay) |
| the water's depths; it flows on from rest | the water's movement |
| each machine's place, joints, tools, load in the bed, counters and gear | speeds: everything starts again at rest |
| boulders, stones dug up, felled trees and their logs, props and what broke | chips and dust in the air |
| the loose grains | what hung on a crane's hook: it is let go |
| the mission, the machine driven, the camera, the time played | |

How it works (`src/save/save_game.hpp`): the map is always made the same way, so a save holds only what play changed. To
load, the game being played is taken down and a new one made, the save is put into it before the water simulation
starts, and play goes on. The file has a version, a checksum and a mark of the map it belongs to; all three are checked
before the current game is given up, so a damaged or foreign file only shows a message. A save is written beside the old
one and then takes its place, so a full disk or a crash leaves the old one.

A later version of the game that changes the machines or the map may refuse older saves, and says so.

Tests: `dirt_save_tests` (the whole world saved, loaded into a new one, compared, and both run on) and, on Windows,
`app_smoke_save` (the real program saves, takes itself down, loads and runs again).
