# Slide AI, built into the map

Warcraft III *Max Escape Creation* slide maps with AI heroes **played by the map itself**: no companion program, nothing
to install. Copy a map, start it in Warcraft III, type `-ai`.

This is the in-map version of [slide-ai](https://github.com/shelchock/slide-ai) (where the AI runs in a Python
program beside the game). The AI's engine is written in Lua and runs inside the map's script; the heavy work (the
levels' terrain, the course to the finish, the meteors' paths) is computed beforehand and stored in the map.

## The maps

Ready to play, in [`maps/`](maps): the 40 maps the AI knows, each a copy of a community map with the AI added. Its name in the game's list
of maps ends with **[inmap]**.

| Map | File |
|---|---|
| Alpha Slide v3.4 | `Alpha Slide v3.4_M2--v2.3.1 [slide_ai inmap].w3m` |
| Another fking Murloc Slide | `Another fking Murloc Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Another Fking Slide | `Another Fking Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Back This Forest | `Back_This_Forest_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Back This Invasion | `Back_This_Invasion_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Back This Originhard | `Back_This_Originhard_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Back This Straight | `Back_This_Straight_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Clusterfuck | `Clusterfuck_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Continental Slide v2.3 | `Continental Slide v2.3_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Crab Slide Edit | `Crab_Slide_Edit_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Fullskill Re-Renewal | `Fullskill_Re-Renewal_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Fullskill Renewal | `Fullskill_Renewal_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Hardcore Slide | `Hardcore Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Hell of a Slide | `Hell_of_a_Slide_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Impossible Slide Vtest | `Impossible_Slide_Vtest_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Insane Slide 2 | `Insane Slide 2_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Insane Slide | `Insane Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Murloc Slide 2023-2024 | `Murloc Slide 2023-2024_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Murloc Slide [v6.0] | `Murloc_Slide_[v6.0]_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Ninja Escape v2.1 | `Ninja Escape v2.1_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Northrend Slide | `Northrend Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Ogre Slide | `Ogre_Slide_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Penguin Slide | `Penguin Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| Project Standy | `Project_Standy_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Slide Performance v2.5 | `Slide Performance v2.5 M2_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Slide Chaos V2 Nomusic | `Slide_Chaos_V2_Nomusic_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| slideme10 v1.3 | `slideme10_v1.3_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| slideme11 | `slideme11_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| slideme13 v1.1 | `slideme13_v1.1_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| slideme2 v2.1 | `slideme2_v2.1_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| slideme9 v1.3 | `slideme9_v1.3_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| SlideProject 2 | `SlideProject_2_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| SlideProject | `SlideProject_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Straightforward Slide | `Straightforward Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| The Slide Garden 2024 | `The Slide Garden 2024_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| The Slide Garden | `The_Slide_Garden_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Troll Slide | `Troll Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |
| TRYHARD | `TRYHARD_M2_20261002--v2.3.1 [slide_ai inmap].w3x` |
| Turtle Slide unfin20 (2) | `Turtle_Slide_unfin20 (2)_M2_20261002--v2.3.1 [slide_ai inmap].w3m` |
| Yet Another Murloc Slide | `Yet Another Murloc Slide_M2_20261023--v-2.3.1 [slide_ai inmap].w3m` |

Install: copy the files to `Documents\Warcraft III\Maps` (any folder under it) and start them from Warcraft III.
The maps belong to their authors; only the AI's script was added.

## In the game

| Command | What it does |
|---|---|
| `-ai coop [1-3]` | the AIs play **with** you: they wait for you and revive you. 1 AI by default (guardian); 2: + best; 3: + rusher |
| `-ai race [racers] [rivals]` | you **against** the AIs: nobody revives anybody. 1 racer by default |
| `-ai demo` | your hero played by the AI (`-ai demo coop 3`: yours + 2 AIs, `-ai demo race 1 1`) |
| `-ai <best\|guardian\|rusher\|racer\|rival> [AI]` | change an AI's profile during the game (AI 1 by default; 0: your hero in demo) |
| `-ai follow <AI> <player>` / `auto` | with other players: that AI follows that player (1 = red); `auto`: its own choice again |
| `-ai skill 1-5` | strength: 5 = full |
| `-ai stop` / `start` / `remove` | pause / resume / remove the AIs |
| `-sai` | show / hide what the AI costs (every 5 s) and what each AI is doing |
| `-sai trace` | for a bug report: the AI's last steps written to `CustomMapData\slide_ai\trace.txt` (slow) |
| `-ai` | the help |

Profiles: **guardian** stays near you, **best** plays ahead of you, **rusher** further ahead and takes more risks;
**racer** runs the whole map at its own pace, **rival** stays on your level.

The AI knows every human player of the game: it follows them, keeps its distance on the ice, and revives the dead
(the nearest by the path first).

Cost: about 1 ms a tick on average for one AI on a recent computer (the next level is prepared in the background, more
while the AI has nothing to do); the first time an AI starts, its level is
prepared at once (a short stop, up to about a second on the largest maps).

### Multiplayer

Every computer of the game runs the AI and must decide exactly the same: the engine never uses the clock, draws its
random numbers from the game (`GetRandomInt`), and orders everything it iterates. **It has not been tested in a game
of several players yet.** If one computer decided differently, Warcraft III would disconnect players: please report it.

## Giving the AI to your own copies of the maps

**`make_maps.bat`**: double-click it and choose the folder of your maps (or drop the folder on it). Every map in it
(sub-folders too) that the AI knows gets its AI version in `<that folder>\slide-ai`, named "... [slide_ai inmap]";
the originals are never modified. A map is recognised by its content, not by its file name:

- a map in the version its data were made for (`data/`): its AI version is written at once (a few seconds);
- a **new version** of a map the AI knows (updated by its author): its data are made again first, then its AI version
  is written. This needs [slide-ai](https://github.com/shelchock/slide-ai) installed beside this folder (the folders
  `slide-ai` and `slide-ai-inmap` side by side; run slide-ai's `install.bat` once): its own Python computes the
  levels, a few minutes a map. The new data are kept in `data/` for the next time;
- any other map: left alone, named in the report.

It needs Python: slide-ai's own one when slide-ai is beside this folder, else Python 3 from python.org (nothing else
to install).

For one map, by hand: `python tools/make_map.py <data> <map>` (`<data>`: `impossible`, or a file of `data/`),
`python tools/export_data.py <map file> <data file>` (with slide-ai) to make the data of a map.

What it does to a map: every file is kept as it is; the map's script (`war3map.lua`) gets the AI added at its end
(the engine in `lua/`, the map's data, the commands in `build/control_inmap.lua`), and one line inside MEC's code
(`SLIDE_AI_REQUIRE = require`) lets the commands reach MEC's settings; the map's name gets "[inmap]".

## What is where

| Folder | Content |
|---|---|
| `maps/` | the maps with the AI |
| `lua/` | the engine: the simulation of the slide (`kernel.lua`), the monsters' positions (`mt.lua`), the planner (`planner.lua`), the levels, the trackers of the monsters, the meteors, the switches, the support of the team, the link with the map (`glue.lua`) |
| `data/` | each map's levels, made beforehand (a file a map version, recognised by the map's content) (terrain as runs of codes; the distance fields in base 64, described in `tools/export_data.py`) |
| `build/control_inmap.lua` | the AI commands (`-ai ...`) and the link with the game |
| `make_maps.bat` | the AI added to the maps of a folder (the one tool to run) |
| `tools/` | `make_maps.py` (behind `make_maps.bat`), `make_map.py` (one map), `mpq.py` (read / write the map archives), `export_data.py` (make a map's data, with slide-ai) |

## License

Public domain ([Unlicense](LICENSE)), like slide-ai. The maps are their authors'.
