-- slide_ai: all that the AI needs from MEC, in one place. The AI reads the game through MEC_core (its public table) and
-- the objects it gives (escapers, levels, monsters, terrain types): the names below must go on existing. SAI.missing()
-- looks for each of them at the start of the game: if one is not there any more, the AI stays off and says which.

SAI = rawget(_G, "SAI") or {}

-- The four things of MEC that MEC_core does not give: MEC_core.slideAi = {globals = ..., spawned = ..., setCoopModeActive = ...,
-- TurnOnSlide = ...} (README.md). Without it, the maps made by slide-ai-inmap export the `require` of MEC's bundle.
local INSIDE = {
    globals = {"globals", "globals"},
    spawned = {"globals", "udg_spawned_monster_units"},
    setCoopModeActive = {"src.core.08_GAME.Mode_coop.creation_dialogue", "setCoopModeActive"},
    TurnOnSlide = {"src.core.07_TRIGGERS.Slide_and_CheckTerrain_triggers.To_turn_on_slide", "TurnOnSlide"},
}
function SAI.inside(name)
    local given = MEC_core and MEC_core.slideAi
    if given and given[name] ~= nil then return given[name] end
    local req = rawget(_G, "SLIDE_AI_REQUIRE")
    if not req then return nil end
    local ok, m = pcall(req, INSIDE[name][1])
    return ok and type(m) == "table" and m[INSIDE[name][2]] or nil
end

-- The functions (and the fields, in FIELDS) used, by object
local FUNCTIONS = {
    MEC_core = {"getEscapers", "getLevels", "getMonstersAll", "getTerrainTypes"},
    escapers = {"get", "newAt", "destroyEscaper"},
    escaper = {"getId", "getHero", "isAlive", "isSliding", "createHeroAtStart", "removeHero", "moveHero", "enableSlide",
               "getHeroX", "getHeroY", "getHeroFacing", "setHeroFacing", "getRemainingDegreesToTurn",
               "setRemainingDegreesToTurn", "getSlideCurrentTurnPerPeriod", "setSlideLastAngleOrder", "getStaticSliding",
               "setLastTerrainType", "hasAutorevive", "setHasAutorevive", "isCoopInvul", "getHeroCollisionSize",
               "getHeroFlyHeight", "setHeroFlyHeight", "getSpeedZ", "setSpeedZ", "getLastZ", "setLastZ", "getOldDiffZ",
               "setOldDiffZ"},
    levels = {"get", "getCurrentLevel", "goToLevel", "goToNextLevel", "hasPlayersInLevel", "deactivateEmptyLevels",
              "getLevelProgression", "setLevelProgression", "setIsNoobEdit"},
    level = {"isActivated", "activate"},
    terrainType = {"getTerrainTypeId", "getKind"},
    monster = {"getId"},
    monsterType = {"isClickable"},
}
local FIELDS = {levels = {"levelProgressionState"}, level = {"id", "monsters", "monsterSpawns", "meteors"}}
-- With several players, these too (since MEC moves a sliding hero on its player's computer first): without them, the
-- computers of the players would not decide the same.
local ASYNC = {"getSyncedHeroX", "getSyncedHeroY", "getSyncedHeroFacing", "isSyncedStaticSliding", "setAsyncSlideEnabled"}
local ASYNC_FIELDS = {"isAsyncSlideEnabled"}
local ASYNC_ALSO = {"setSlideCurrentTurnPerPeriod"}         -- (an older MEC may have it without the ones above)

local function any(list)
    if type(list) ~= "table" then return nil end
    for i = 0, 200 do if list[i] ~= nil then return list[i] end end
    for _, v in pairs(list) do return v end
end

-- the names that are not there: {"escaper.getHero", ...}
function SAI.missing()
    local out = {}
    local function look(what, object, names, kind)
        if object == nil then return end                         -- (none in this map: a map without monsters)
        for _, n in ipairs(names) do
            local ok, v = pcall(function() return object[n] end)
            if not ok or v == nil or (kind and type(v) ~= kind) then out[#out + 1] = what .. "." .. n end
        end
    end
    look("MEC_core", MEC_core, FUNCTIONS.MEC_core, "function")
    if #out > 0 then return out end
    local ok, err = pcall(function()
        local escapers, levels = MEC_core.getEscapers(), MEC_core.getLevels()
        look("escapers", escapers, FUNCTIONS.escapers, "function")
        look("levels", levels, FUNCTIONS.levels, "function")
        look("levels", levels, FIELDS.levels)
        local e
        for p = 0, 23 do e = e or escapers:get(p) end
        look("escaper", e, FUNCTIONS.escaper, "function")
        local async = false
        for _, n in ipairs(ASYNC) do async = async or (e and e[n] ~= nil) end
        if async or (e and e.isAsyncSlideEnabled ~= nil) then
            look("escaper", e, ASYNC, "function")
            look("escaper", e, ASYNC_ALSO, "function")
            look("escaper", e, ASYNC_FIELDS)
        end
        local lv = levels:get(0) or levels:get(1)
        look("level", lv, FUNCTIONS.level, "function")
        look("level", lv, FIELDS.level)
        local m = lv and lv.monsters and any(lv.monsters.data)
        look("monster", m, FUNCTIONS.monster, "function")
        look("monsterType", m and m.mt, FUNCTIONS.monsterType, "function")
        local types = MEC_core.getTerrainTypes()
        look("terrainTypes", types, {"data"}, "table")
        look("terrainType", any(types and types.data), FUNCTIONS.terrainType, "function")
    end)
    if not ok then out[#out + 1] = tostring(err) end
    return out
end
