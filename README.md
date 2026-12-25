# Slide AI, built into the map

65 Warcraft III slide maps (*Max Escape Creation*) with AI heroes that play with you, against you, or in your place.
The map itself plays them: no program to run, nothing to install.

## Play

1. Copy the files of [`maps/`](maps) to `Documents\Warcraft III\Maps` (any folder under it).
2. Start one from Warcraft III: its name ends with **AI**.
3. Type a command in the chat. Every player of the game can.

| Command | What it does |
|---|---|
| `-ai coop [1-3]` | the AIs play **with** you: they wait for you and revive you (1: guardian, 2: + best, 3: + rusher) |
| `-ai race [racers] [rivals]` | you **against** the AIs: nobody revives anybody, everybody comes back alone |
| `-ai demo [coop\|race]` | the AI plays your hero too: `-ai demo coop 3` is yours and 2 AIs |
| `-ai save [AI]` | you are dead: an AI comes to revive you before anybody else (the nearest one, or the one you name) |
| `-ai best\|guardian\|rusher\|racer\|rival [AI]` | the role of an AI (the first one by default) |
| `-ai skill 1-5 [AI]` | the strength of all the AIs, or of one: 5 is full strength |
| `-ai follow <AI> [player\|auto]` | whom an AI follows: you by default, a player's number (1 = red), or its own choice |
| `-ai stop`, `-ai start`, `-ai remove` | pause, resume, remove the AIs |
| `-restartLevel` | MEC's own command, for the first player: starts the level again, the AIs included |

`coop` and `race` add the AIs at the start of the level and leave the players where they are; `demo` begins at the start of the level.

All the AIs play equally well; their role is where they go:

- **guardian** stays near the player: it is usually the one that comes to revive you;
- **best** plays ahead of the player, **rusher** further ahead;
- **racer** (race) runs through the map without waiting, **rival** (race) stays on your level and starts again with you.

Several players: everybody needs the same file of the map.

## Add the AI to your own maps

Double-click **`make_maps.bat`** and choose the folder of your maps. Each map the AI knows gets its AI version in `<that folder>\slide-ai`; your
maps are not modified, the others are left alone. It needs Python: 3.8 or later from python.org, nothing else.

For a **new version** of a map, put [slide-ai](https://github.com/shelchock/slide-ai) beside this folder and run its `install.bat` once first.

## Add the AI to MEC

One file to put beside MEC's code: see [`mec_module/`](mec_module/README.md).

## License

Public domain ([Unlicense](LICENSE)). The maps belong to their authors; only the AI's script was added.
