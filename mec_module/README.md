# Slide AI: module for MEC

AI heroes for the slide maps: they play with you, against you, or in your place (`-ai coop`, `-ai race`, `-ai demo`). They are
played by the map itself, in Lua: no program beside the game. Every player of the game commands them.

| File | Content |
|---|---|
| `slide_ai.lua` | the whole AI, one file, **the same for every map** |
| `slideAi.ts` | a suggestion for MEC's sources: what the AI needs from MEC, checked by the TypeScript compiler |

Written for MEC 2.3.1. Public domain (Unlicense).

## To add it to MEC

1. **One entry** in `MEC_core_API` (below: "The line in MEC").
2. **`slide_ai.lua`** put in the map's script, as it is, any place after MEC.
3. **The map's data** (below: "The data of a map"), one Lua file a map, put there the same way. A map without data: nothing happens.

To take it out: remove the two files. Nothing in MEC depends on them.

It is a file of its own, not mixed with MEC's code: plain Lua, which talks to MEC through `MEC_core` only.

```
war3map.lua
  MEC (get_MEC_core ... MEC_core)        unchanged, + 1 line in MEC_core_API
  Global Initialization, setGameData     unchanged
  slide_ai.lua                           the module: any place after MEC
  the map's AI data                      before or after the module (SAI.DATA = ...)
  the map's own triggers, main()
```

It can also be put at the very end of the script, after `main()`: it finds out by itself.

What it does to a map that does not use it:
- **no data for the map**: nothing at all, but an answer to `-ai`. It can be in every map MEC makes;
- **data, but nobody types `-ai`**: a timer of 0.01 s that looks at a few variables, one message at the start, the triggers of the
  `-ai` commands, one on `EVENT_PLAYER_UNIT_DAMAGING` (the mortars' shells), and `markSlideDirectionSwitch` wrapped (below);
- it gives no rights to anybody, and writes no file.

## The line in MEC

Four things are not in `MEC_core`. In `src/core/API/MEC_core_API.ts`, in the object `MEC_core_API` (and their imports at the top of the file):

```ts
slideAi: { globals, spawned: udg_spawned_monster_units, setCoopModeActive, TurnOnSlide },
```

- `globals` (`globals.ts`): `coopModeActive`, `coopCircles` are read and set (`-ai coop` needs the revive circles, `-ai race` none);
- `spawned` (`udg_spawned_monster_units`, `globals.ts`): the monsters of the spawners and the casters' shots, told from the units that the map's
  own triggers make;
- `setCoopModeActive` (`Mode_coop/creation_dialogue.ts`): the switch to co-op, with its message and its hooks;
- `TurnOnSlide` (`Slide_and_CheckTerrain_triggers/To_turn_on_slide.ts`): `markSlideDirectionSwitch` is wrapped, to know when a slide
  has just turned the hero around.

Without them the module works, less well: the players have to turn the co-op mode on themselves, and an AI can turn back into the
wall just after a slide that reverses; without `spawned`, it does not see the casters' shots.

## The functions to keep

The AI stops working if one of these is renamed or removed. **It says so**: at the start of the game it looks for each of them, and if
one is missing it stays off and shows its name (`off: this version of MEC no longer has escaper.getHero`).

| Object | Functions |
|---|---|
| `MEC_core` | `getEscapers` `getLevels` `getMonstersAll` `getTerrainTypes` |
| `getEscapers()` | `get` `newAt` `destroyEscaper` |
| an escaper: where it is | `getId` `getHero` `getHeroX` `getHeroY` `getHeroFacing` `getSyncedHeroX` `getSyncedHeroY` `getSyncedHeroFacing` `getHeroFlyHeight` `getHeroCollisionSize` `getSpeedZ` `getLastZ` `getOldDiffZ` |
| an escaper: its state | `isAlive` `isSliding` `isCoopInvul` `hasAutorevive` `getStaticSliding` `isSyncedStaticSliding` `getRemainingDegreesToTurn` `getSlideCurrentTurnPerPeriod` |
| an escaper: orders | `setRemainingDegreesToTurn` `setSlideCurrentTurnPerPeriod` `setSlideLastAngleOrder` `enableSlide` `setLastTerrainType` `createHeroAtStart` `removeHero` `moveHero` `setHeroFacing` `setHeroFlyHeight` `setSpeedZ` `setLastZ` `setOldDiffZ` `setHasAutorevive` `setAsyncSlideEnabled` `enableTrigCoopRevive` |
| `getLevels()` | `get` `getCurrentLevel` `getLevelProgression` `setLevelProgression` `setIsNoobEdit` `deactivateEmptyLevels` |
| `getLevels()`, **wrapped** | `goToLevel` `goToNextLevel` `hasPlayersInLevel` |
| a level | `isActivated` `activate` |
| a terrain type, a monster, its type | `getTerrainTypeId` `getKind`, `getId`, `isClickable` |

Fields read: `levels.levelProgressionState` and `currentLevel` (both also set), `lastInstanceId`, `modeState.noobEdit.active`; `level.id`, `monsters.data`,
`monsterSpawns.data`, `meteors.data`; a monster's `u`, `mt`, `x`, `y`, `isDisabledB`; a spawner's `monsters`; a meteor's `getItem()`, `x`, `y`; a
static slide's `x1`, `y1`, `angle`, `canTurnAngle`, `isAligningHero()`; an escaper's `isAsyncSlideEnabled`, `slideSpeedCmd`, `rotationSpeed`, `rotationSpeedAbsolute`, and
`mouseX` / `mouseY` (set once a second, so that an AI is never "AFK").

`slideAi.ts` lists the functions as TypeScript: put in MEC's sources, renaming one becomes an error when compiling, not in the game.

## What changes the AI's play

The AI does not ask MEC how a hero slides: to look two seconds ahead it has its own copy of these rules. If one changes, nothing is
reported missing, but the AIs turn at the wrong moment and die. Please tell us when you change:

- the slide: its period, how a hero turns (`To_turn_on_slide.ts`: the inertia, the turn in "max" mode), the static slides, the gravity;
- when a hero touches a monster or the ground that kills (the tolerance of the terrain types);
- how the monsters move (patrols, circles, spawners, teleports, wandering regions), the casters and their shots;
- the meteors (what brings a monster down, `nbMeteorsToKill`), the portals and the switches (clearMobs);
- the revive circle (60 units).

## The data of a map

The AI does not search its way during the game: the ground, the way to the finish and the distances are computed beforehand, once, and
stored in the map (0.1 to 9 MB of text before the map's compression, 1.5 MB on average). **They have to be made again whenever the ground or the monsters
of the map change.** With [slide-ai-inmap](https://github.com/shelchock/slide-ai-inmap) and [slide-ai](https://github.com/shelchock/slide-ai)
side by side, once `install.bat` has been run in slide-ai (it installs the Python used here), from the folder slide-ai-inmap:

```
..\slide-ai\python\python.exe tools\export_data.py "My map.w3x" data_mymap.lua
```

It takes from 10 seconds to a few minutes a map.

The file made is Lua: it goes in the map's script like the module.

The AI looks for what the map's own triggers do too (ground that opens or closes, monsters they move, regions that kill or teleport): it knows
the ways of doing it met in the 65 maps published, not every possible one.

## Several players

Every computer of the game runs the AI, and all must decide exactly the same. So: no clock, no random numbers but the game's
(`GetRandomInt`), nothing gone through in the order of `pairs()`, its own sines and cosines, and the synchronised positions
(`getSyncedHeroX`...) of the heroes. All the players must have the same map.

If players are disconnected, MEC's `-desyncProbe on` finds what differs.

`slide_ai.lua` is generated: send changes to the files it names (`do -- planner.lua`...), in slide-ai-inmap.
