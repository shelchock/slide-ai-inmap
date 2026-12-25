// What the AI module (slide_ai.lua) needs from MEC. A suggestion: written from the compiled script of MEC 2.3.1, without its sources, so
// the paths and the names of the types may have to be adapted (the paths are those of the compiled modules).
//
// 1. In src/core/API/MEC_core_API.ts:   slideAi: { globals, spawned: udg_spawned_monster_units, setCoopModeActive, TurnOnSlide },
//
// 2. This file makes the compiler refuse to build if a function the AI uses is renamed or removed. It adds nothing to the maps: types only.

import type { Escaper } from 'core/04_STRUCTURES/Escaper/Escaper'
import type { EscaperArray } from 'core/04_STRUCTURES/Escaper/EscaperArray'
import type { Level } from 'core/04_STRUCTURES/Level/Level'
import type { LevelArray } from 'core/04_STRUCTURES/Level/LevelArray'
import type { Monster } from 'core/04_STRUCTURES/Monster/Monster'
import type { MonsterType } from 'core/04_STRUCTURES/Monster/MonsterType'
import type { TerrainType } from 'core/04_STRUCTURES/TerrainType/TerrainType'

type Has<T, K extends keyof T> = Pick<T, K>

export type SlideAiEscaper = Has<
    Escaper,
    // where it is (the "synced" ones: the same on every machine)
    | 'getId'
    | 'getHero'
    | 'getHeroX'
    | 'getHeroY'
    | 'getHeroFacing'
    | 'getSyncedHeroX'
    | 'getSyncedHeroY'
    | 'getSyncedHeroFacing'
    | 'getHeroFlyHeight'
    | 'getHeroCollisionSize'
    | 'getSpeedZ'
    | 'getLastZ'
    | 'getOldDiffZ'
    // its state
    | 'isAlive'
    | 'isSliding'
    | 'isCoopInvul'
    | 'hasAutorevive'
    | 'getStaticSliding'
    | 'isSyncedStaticSliding'
    | 'getRemainingDegreesToTurn'
    | 'getSlideCurrentTurnPerPeriod'
    // orders
    | 'setRemainingDegreesToTurn'
    | 'setSlideCurrentTurnPerPeriod'
    | 'setSlideLastAngleOrder'
    | 'enableSlide'
    | 'setLastTerrainType'
    | 'createHeroAtStart'
    | 'removeHero'
    | 'moveHero'
    | 'setHeroFacing'
    | 'setHeroFlyHeight'
    | 'setSpeedZ'
    | 'setLastZ'
    | 'setOldDiffZ'
    | 'setHasAutorevive'
    | 'setAsyncSlideEnabled'
    | 'enableTrigCoopRevive'
>

export type SlideAiEscapers = Has<EscaperArray, 'get' | 'newAt' | 'destroyEscaper'>

export type SlideAiLevels = Has<
    LevelArray,
    | 'get'
    | 'getCurrentLevel'
    | 'getLevelProgression'
    | 'setLevelProgression'
    | 'setIsNoobEdit'
    | 'deactivateEmptyLevels'
    // wrapped by the AI
    | 'goToLevel'
    | 'goToNextLevel'
    | 'hasPlayersInLevel'
>

export type SlideAiLevel = Has<Level, 'id' | 'isActivated' | 'activate' | 'monsters' | 'monsterSpawns' | 'meteors'>

export type SlideAiMonster = Has<Monster, 'getId'>

export type SlideAiMonsterType = Has<MonsterType, 'isClickable'>

export type SlideAiTerrainType = Has<TerrainType, 'getTerrainTypeId' | 'getKind'>
