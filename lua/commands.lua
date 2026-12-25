-- slide_ai: the AIs' heroes in the game: the chat commands, the players' slots they take, the levels they go through, the
-- orders of the engine given to the heroes (glue.lua's SAI.engine_tick, called from the tick here). The same file in the maps of
-- slide-ai-inmap and in the module for MEC.
-- Modes (chat command -ai): coop (the AIs help the player), race (the player against the AIs, "solo" level progression:
-- everyone advances alone; fast death and respawn, endless lives) and demo (the AIs also play the player's hero). Each AI
-- hero belongs to a computer player, else to a free slot. Time is counted in ticks of 10 ms.
-- Every player of the game commands the AIs. The one who called them last (hero 0, "the host" below) is the one the levels, the
-- race and the demo go by.
-- Every computer of the game runs all this and must do exactly the same: no clock, no reading of a file, nothing that
-- depends on the local player but the texts shown.

SAI = rawget(_G, "SAI") or {}

do
    local PERIOD = 0.01
    local ticks = 0
    local failed = false
    local WALK_REORDER_ANGLE = 20
    -- Walk order towards a near point, renewed before reaching it: towards a point 1500 units away,
    -- the path Warcraft chose strayed from the straight line (120 deg instead of 135, death in the grass at
    -- the start of Back This); at 250 units, there is no path to search.
    local WALK_TARGET_DIST = 250
    local WALK_RENEW_DIST = 120
    local MOVE_ORDER = 851986             -- OrderId("move")
    -- Meteors: picked up when the hero walks over them, thrown at a "clickable" monster in range.
    local METEOR_NORMAL = FourCC("MND1")
    local METEOR_CHEAT = FourCC("MCD1")
    local PICKUP_RADIUS = 120
    local THROW_RANGE_DEFAULT = 600
    local pickRect = nil
    local meteorErrorShown = false
    -- the AIs' names: small text under each of their heroes
    local heroNames = {}                  -- hero index -> name
    -- mode chosen in the chat (-ai ...)
    local MAX_AI = 3
    -- the AIs' roles (support.lua; they all play with the same planner): the word typed in the game, the name shown above the hero
    -- versus only: a "racer" plays the whole map on its own (it passes the levels without waiting for the player, and
    -- waits at the end of the last one); a "rival" (and every other profile) waits for the player at the end of each
    -- level and starts again with the player when the player dies.
    local PROFILE_LABEL = {best = "Best", rusher = "Rusher", guardian = "Guardian", racer = "Racer", rival = "Rival"}
    local DEFAULT_PROFILES = {"best", "guardian", "rusher"}      -- AI 1, AI 2, AI 3 when none is asked
    local aiMode = "none"                 -- "none", "coop", "versus" (-ai race)
    local aiDemo = false                  -- -ai demo coop / race: the AI plays the host's hero too, under the same rules
    local aiCount = 0
    local aiProfiles = {}                 -- AI number k -> its role (best, rusher, guardian, racer, rival)
    local aiPaused = false
    local aiSkills = {}                   -- AI number k (0: the host's hero in demo) -> its strength, 1 to 5 (nil: 5, full)
    local nextLevelOrig = nil
    local HOLD_LOCK = 60                  -- 0.6 s: commands already on their way ignored after a stop at the finish
    local humanDead = false
    local nameTags, nameTagText = {}, {}
    local namesHidden = {}                -- -sn 0 / -sn 1 (like MEC's own -sn): player id -> does not see the names of the AIs
    local NAME_HEIGHT = 0.018             -- size of the text (~8 pt)

    -- State of each piloted hero (1: local player; 2+: the AI heroes)
    local function newHero(index)
        return {index = index, pending = {}, castLockUntil = 0, nextThrow = 0}
    end
    local heroes = {newHero(0)}           -- heroes[1]: local player; heroes[k + 1]: AI number k
    local aiEscs = {}                     -- AI number k -> its escaper
    local followOf = {}                   -- AI k -> player id it follows (-ai follow k p), nil: chosen by the AI
    local saves = {}                      -- -ai save: {player = id, ai = the AI asked for or nil, going = the AI on its way}, oldest first
    local saveOf = {}                     -- AI k -> player id it goes to rescue first
    local levelsPatched = false
    local REVIVE_AFTER = 600              -- 6 s: an AI hero still dead -> recreated at the start of its level

    -- The host: the player who called the AIs last (hero 0)
    local hostId = nil
    -- (in SAI: this function has as many locals as Lua allows. host_left: the host has just changed, the one before left)
    SAI.host_left = false
    function SAI.in_game(p)
        return GetPlayerController(Player(p)) == rawget(_G, "MAP_CONTROL_USER")
            and GetPlayerSlotState(Player(p)) == PLAYER_SLOT_STATE_PLAYING
    end
    local function hostPlayerId()
        if hostId == nil then
            -- before any -ai: the first human player of the game (the same on every computer)
            local ok, id = pcall(function()
                for p = 0, bj_MAX_PLAYERS - 1 do
                    if GetPlayerController(Player(p)) == rawget(_G, "MAP_CONTROL_USER")
                            and GetPlayerSlotState(Player(p)) == PLAYER_SLOT_STATE_PLAYING then
                        return p
                    end
                end
                return nil
            end)
            hostId = (ok and id) or 0
        elseif not SAI.in_game(hostId) then
            -- the host left the game: the next human player still there (the AIs waited for the hero that was left behind), one with a
            -- hero rather than one who only watches
            for _, watching in ipairs({false, true}) do
                for p = 0, bj_MAX_PLAYERS - 1 do
                    local e = SAI.in_game(p) and MEC_core and MEC_core.getEscapers():get(p)
                    if e and e:getHero() or watching and SAI.in_game(p) then
                        hostId, SAI.host_left = p, true
                        return hostId
                    end
                end
            end
        end
        return hostId
    end

    -- (the host's escaper, the same on every computer)
    local function localEscaper()
        local escapers = MEC_core and MEC_core.getEscapers()
        return escapers and escapers:get(hostPlayerId())
    end

    local function heroEscaper(h)
        if h.index == 0 then
            return localEscaper()
        end
        return aiEscs[h.index]
    end

    -- to everybody / to the player who typed the command
    local function say(text)
        DisplayTimedTextToPlayer(GetLocalPlayer(), 0, 0, 8, "|cff00ff00AI|r: " .. text)
    end
    local function tell(text)
        DisplayTimedTextToPlayer(GetTriggerPlayer() or GetLocalPlayer(), 0, 0, 12, "|cff00ff00AI|r: " .. text)
    end

    local function currentLevel(esc)
        local levels = MEC_core.getLevels()
        return levels and levels:getCurrentLevel(esc)
    end

    -- Monsters of the heroes' levels and of the next ones (getMonstersAll: the ~2500 monsters of the map,
    -- going through them 25 times a second cost the game).
    local function monsterLists(levelsOfHeroes)
        local lists, seen = {}, {}
        local ok = pcall(function()
            local levels = MEC_core.getLevels()
            for _, lv in ipairs(levelsOfHeroes) do
                for _, l in ipairs({lv, levels and levels.get and levels:get(lv.id + 1)}) do
                    if l and l.monsters and l.monsters.data and not seen[l] then
                        seen[l] = true
                        lists[#lists + 1] = l.monsters.data
                    end
                end
            end
        end)
        if not ok or not lists[1] then
            lists = {MEC_core.getMonstersAll()}
        end
        return lists
    end

    -- Clickable monsters of a level (the list is looked up again every 2 s: restarting a level makes new monsters)
    local clickables = {}
    local lastShell = {}                  -- mortar monster id -> tick of its last shell
    local shellTrig = nil
    local SENSOR_TYPE = FourCC("Ei01")    -- (Death/MortarSplash: SENSOR_TYPE_ID)
    local function setupShells()
        shellTrig = CreateTrigger()
        for i = 0, bj_MAX_PLAYER_SLOTS - 1 do
            TriggerRegisterPlayerUnitEvent(shellTrig, Player(i), EVENT_PLAYER_UNIT_DAMAGING, nil)
        end
        TriggerAddAction(shellTrig, function()
            local target = BlzGetEventDamageTarget()
            if target and GetUnitTypeId(target) == SENSOR_TYPE then
                lastShell[GetUnitUserData(target)] = ticks
            end
        end)
    end
    -- (the monsters a meteor carried to a region brings down, by unit type: SAI.DATA.delivered)
    local delivered = nil
    local function clickableMonsters(lv)
        if not delivered then
            delivered = {}
            for _, ty in ipairs(SAI and SAI.DATA and SAI.DATA.delivered or {}) do delivered[FourCC(ty)] = true end
        end
        local c = clickables[lv]
        if not c or ticks - c.at > 200 then
            c = {at = ticks, list = {}}
            if lv.monsters and lv.monsters.data then
                for _, m in pairs(lv.monsters.data) do
                    if m.mt and m.mt.isClickable and m.mt:isClickable() then
                        c.list[#c.list + 1] = m
                    elseif next(delivered) and m.u and (delivered[GetUnitTypeId(m.u)] or delivered[m]) then
                        delivered[m] = true         -- (once it is taken away its type is gone)
                        c.list[#c.list + 1] = m
                    end
                end
            end
            clickables[lv] = c
        end
        return c.list
    end

    local function heldMeteor(hero)
        local item = UnitItemInSlot(hero, 0)
        if item then
            local id = GetItemTypeId(item)
            if id == METEOR_NORMAL or id == METEOR_CHEAT then
                return item
            end
        end
        return nil
    end

    -- (for the engine: glue.lua)
    SAI.ctl = {lastShell = lastShell, clickableMonsters = clickableMonsters, heldMeteor = heldMeteor,
               ensureShells = function() end}

    local function handleMeteor(h, esc)
        local hero = esc:getHero()
        if not hero or not esc:isAlive() then
            return
        end
        local hx, hy = GetUnitX(hero), GetUnitY(hero)
        local item = heldMeteor(hero)
        if not item then
            if UnitItemInSlot(hero, 0) then
                return
            end
            -- made where the hero is, never around (0, 0) and moved: the game cuts a rect at the world's edge when it is
            -- made, and slideme14's world ends at y = 0 (a rect of no height: no meteor was ever picked up there)
            local x0, y0, x1, y1 = hx - PICKUP_RADIUS, hy - PICKUP_RADIUS, hx + PICKUP_RADIUS, hy + PICKUP_RADIUS
            if pickRect then
                SetRect(pickRect, x0, y0, x1, y1)
            else
                pickRect = Rect(x0, y0, x1, y1)
            end
            local found = nil
            EnumItemsInRect(pickRect, nil, function()
                local it = GetEnumItem()
                if not found and GetItemTypeId(it) == METEOR_NORMAL and GetWidgetLife(it) > 0 then
                    found = it
                end
            end)
            if found then
                UnitAddItem(hero, found)
            end
            return
        end
        if ticks < h.nextThrow or esc:isSliding() then
            return          -- a meteor can only be thrown while walking
        end
        local range = THROW_RANGE_DEFAULT
        local abil = BlzGetItemAbility(item, FourCC("A002"))
        if abil then
            local r = BlzGetAbilityRealLevelField(abil, ABILITY_RLF_CAST_RANGE, 0)
            if r and r > 0 then
                range = r
            end
        end
        local lv = currentLevel(esc)
        for _, list in ipairs(monsterLists({lv})) do
            for _, m in pairs(list) do
                local u = m.u
                if u and m.mt and m.mt.isClickable and m.mt:isClickable() and IsUnitAliveBJ(u) then
                    local dx, dy = GetUnitX(u) - hx, GetUnitY(u) - hy
                    if dx * dx + dy * dy <= (range - 10) * (range - 10) then
                        UnitUseItemTarget(hero, item, u)
                        h.nextThrow = ticks + 50
                        h.castLockUntil = ticks + 80
                        return
                    end
                end
            end
        end
    end

    local function anglesDiff(a, b)
        local d = (a % 360) - (b % 360)
        if d < -180 then d = d + 360 end
        if d > 180 then d = d - 360 end
        return d
    end

    -- Text under each living hero; hidden otherwise (what a player sees: only the visibility depends on the computer)
    local function updateNameTags()
        local seen = not namesHidden[GetPlayerId(GetLocalPlayer())]
        for _, h in ipairs(heroes) do
            local name = heroNames[h.index]
            local esc = heroEscaper(h)
            local tag = nameTags[h.index]
            if name and esc and esc:getHero() and esc:isAlive() then
                if not tag then
                    tag = CreateTextTag()
                    SetTextTagPermanent(tag, true)
                    nameTags[h.index] = tag
                end
                if nameTagText[h.index] ~= name then
                    SetTextTagText(tag, name, NAME_HEIGHT)
                    SetTextTagColor(tag, 255, 210, 60, 200)
                    nameTagText[h.index] = name
                end
                SetTextTagPos(tag, SAI.hero_x(esc) - 7 * string.len(name), SAI.hero_y(esc) - 90, 0)
                SetTextTagVisibility(tag, seen)
            elseif tag then
                SetTextTagVisibility(tag, false)
            end
        end
    end

    -- Lanes (static slides): MEC's own clicks go through turnSliderToDirection, which ignores them in a lane, or
    -- bounds them to +-canTurnAngle around the lane angle once the hero is aligned. This script turns the hero
    -- directly, so it applies the same rule (To_turn_on_slide.ts).
    local function mod360(a)
        return a - 360 * math.floor(a / 360)
    end

    local function laneAngle(esc, angle)
        local ok, res = pcall(function()
            local ss = esc:getStaticSliding()
            if not ss then
                return angle
            end
            local cta = ss.canTurnAngle
            if not cta or cta <= 0 or ss:isAligningHero(esc) then
                return nil                              -- the click is ignored
            end
            local lane = ss.angle
            local d = mod360(angle - lane)
            if d < cta or d > 360 - cta then
                return angle
            end
            if d < 180 or mod360(lane - angle) > 180 then
                return mod360(lane + cta)
            end
            return mod360(lane - cta)
        end)
        if ok then
            return res
        end
        return angle                                    -- no lane API (older map): normal click
    end

    -- Backward ice (MEC To_turn_on_slide.ts): when the slide turns the hero half a turn (onto ice that slides backwards, off
    -- it onto other ice, onto it from the ground), MEC ignores for 0.5 s a click asking for about that half turn back. This
    -- script turns the hero directly: it applies the same rule, or the AI's command sent a moment before the reversal undid it
    -- (The Slide Garden level 5, 2026-11-21: the hero turned back into the wall). The reversal times are MEC's own, taken
    -- from its markSlideDirectionSwitch; a map without it has no such rule.
    local SWITCH_HOLD_TICKS = 50
    local SWITCH_HALF_TURN = 165
    local KEEP_ON_ANGLE = 45              -- (MEC's: AutoContinueAfterSliding)
    local switchTicks = {}                -- escaper id -> ticks of the last half turn made by the slide
    SAI.switch_ticks = switchTicks
    local function hookSlideSwitch()
        pcall(function()
            local t = SAI.inside("TurnOnSlide")
            if not t or type(t.markSlideDirectionSwitch) ~= "function" or t.slideAiHooked then
                return
            end
            local orig = t.markSlideDirectionSwitch
            t.markSlideDirectionSwitch = function(escaper, ...)
                pcall(function() switchTicks[escaper:getId() + 1] = ticks end)
                return orig(escaper, ...)
            end
            t.slideAiHooked = true
        end)
    end

    local function applyCommand(h, esc, angle, stop)
        local hero = esc:getHero()
        if not hero or not esc:isAlive() then
            return
        end
        h.keepOn = not stop
        if stop then
            -- a walking hero stops where it is; nothing stops a sliding one, but it will stand where it leaves the ice
            h.lastWalkAngle, h.walkX, h.walkY = nil, nil, nil
            if not esc:isSliding() and ticks >= h.castLockUntil then          -- (not during the throw of a meteor)
                pcall(IssueImmediateOrder, hero, "stop")
            end
            return
        end
        if esc:isSliding() then
            angle = laneAngle(esc, angle)
            local sw = switchTicks[esc:getId() + 1]
            if angle ~= nil and sw and ticks - sw < SWITCH_HOLD_TICKS
                    and math.abs(anglesDiff(angle, SAI.hero_facing(esc))) >= SWITCH_HALF_TURN then
                angle = nil                             -- the half turn back, just after the reversal: ignored
            end
            if angle ~= nil then
                esc:setRemainingDegreesToTurn(anglesDiff(angle, SAI.hero_facing(esc)))
                esc:setSlideLastAngleOrder(angle)      -- like a click (used by terrains that reverse)
                h.lastWalkAngle = nil
            end
        else
            -- On grass: a move order, only if the direction changes clearly or if the
            -- hero has stopped (16 orders a second make it stamp on the spot).
            local moving = GetUnitCurrentOrder(hero) == MOVE_ORDER
            if ticks < h.castLockUntil then
                -- meteor throw in progress: do not interrupt it
            elseif h.lastWalkAngle == nil or not moving or math.abs(anglesDiff(angle, h.lastWalkAngle)) > WALK_REORDER_ANGLE
                    or (h.walkX and (SAI.hero_x(esc) - h.walkX) * (SAI.hero_x(esc) - h.walkX) + (SAI.hero_y(esc) - h.walkY) * (SAI.hero_y(esc) - h.walkY) < WALK_RENEW_DIST ^ 2) then
                local a = math.rad(angle)
                local x = SAI.hero_x(esc) + WALK_TARGET_DIST * SAI.cos(a)
                local y = SAI.hero_y(esc) + WALK_TARGET_DIST * SAI.sin(a)
                local area = bj_mapInitialPlayableArea
                x = math.max(GetRectMinX(area) + 64, math.min(GetRectMaxX(area) - 64, x))
                y = math.max(GetRectMinY(area) + 64, math.min(GetRectMaxY(area) - 64, y))
                IssuePointOrder(hero, "move", x, y)
                h.lastWalkAngle = angle
                h.walkX, h.walkY = x, y
            end
        end
    end

    -- The ground that kills (its tiles' ids), from MEC's terrain types
    local DEATH_TILES = {}
    local function findDeathTiles()
        for _, t in pairs(MEC_core.getTerrainTypes().data) do
            if t:getKind() == "death" then DEATH_TILES[t:getTerrainTypeId()] = true end
        end
    end

    local function onDeathTile(x, y)
        local ok, t = pcall(GetTerrainType, x, y)
        return ok and t ~= nil and DEATH_TILES[t] == true
    end

    -- MEC takes a hero revived by a circle out of the death terrain by looking for a non-death point at 60 units, every
    -- 5 degrees. A hero that died deeper than that (it slides on for ~0.1 s after touching the terrain) is revived where it
    -- is, and dies again 0.3 s later: 2026-11-09, the rusher died 5 times at the same point in 25 s. True if MEC cannot
    -- take it out.
    local function trappedInDeathTerrain(x, y)
        if not onDeathTile(x, y) then
            return false
        end
        for a = 0, 71 do
            local r = math.rad(a * 5)
            if not onDeathTile(x + 60 * SAI.cos(r), y + 60 * SAI.sin(r)) then
                return false
            end
        end
        return true
    end

    -- AIs. Each AI has its escaper: a computer player if there is
    -- one in the game, else the first free slot. Modes:
    --   coop   : the player plays, the AIs help (shared "all" progression, MEC revive circles);
    --   versus : race, the player against the AIs ("solo" progression: everyone advances alone);
    --   demo   : the AIs also play the player's hero (hero 0 piloted).
    -- In coop and in race, an AI never finishes a level before the player (it waits at the finish).
    local function aiIndexOf(escaper)
        for k, e in pairs(aiEscs) do
            if e == escaper then
                return k
            end
        end
        return nil
    end

    local function aiHero(k)
        return heroes[k + 1]
    end

    local function isRacer(k)
        return aiMode == "versus" and aiProfiles[k] == "racer"
    end

    local function patchLevels()
        if levelsPatched then
            return
        end
        local levels = MEC_core.getLevels()
        -- MEC switches a level off when no human player is left in it (hasPlayersInLevel): monsters removed, finish
        -- area inactive. The AI heroes count too.
        levelsPatched = true
        local original = levels.hasPlayersInLevel
        levels.hasPlayersInLevel = function(self, lvlId)
            for _, e in pairs(aiEscs) do
                if self.levelProgressionState[e:getId()] == lvlId then
                    return true
                end
            end
            return original(self, lvlId)
        end
        -- -gotl X (and restarting a level): in "solo" progression, MEC only moves the player who types the
        -- command; the AIs follow
        local goTo = levels.goToLevel
        if goTo then
            levels.goToLevel = function(self, escaper, finished, lvlId)
                local ok = goTo(self, escaper, finished, lvlId)
                local mine = localEscaper()
                if ok and (escaper == nil or (mine and escaper == mine)) then
                    for k, e in pairs(aiEscs) do
                        pcall(function()
                            self.levelProgressionState[e:getId()] = lvlId
                            if e:getHero() then
                                e:removeHero()
                            end
                            e:createHeroAtStart()
                            local h = aiHero(k)
                            if h then
                                h.pending, h.lastWalkAngle, h.deadSince = {}, nil, nil
                            end
                        end)
                    end
                    pcall(function() self:deactivateEmptyLevels() end)
                end
                return ok
            end
        end
        -- coop / race: an AI does not pass the level before the player (two levels loaded: lag; in coop, MEC
        -- would move the player along with it)
        nextLevelOrig = levels.goToNextLevel
        if nextLevelOrig then
            levels.goToNextLevel = function(self, escaper, finished)
                local k = escaper and aiIndexOf(escaper)
                if k and (aiMode == "coop" or aiMode == "versus") then
                    local mine = localEscaper()
                    local myLv, dLv = mine and currentLevel(mine), currentLevel(escaper)
                    if isRacer(k) and dLv and dLv.id < (self.lastInstanceId or dLv.id) then
                        -- a racer goes through every level but the last one (there it waits like a rival: finishing
                        -- the map is left to the player)
                        local h = aiHero(k)
                        if h then
                            h.pending, h.lastWalkAngle, h.walkX, h.walkY = {}, nil, nil, nil
                        end
                        local passed = nextLevelOrig(self, escaper, finished)
                        -- (MEC's level stays the player's: its -restartLevel took him to the AI's, and -gotl refused that one)
                        mine = localEscaper()
                        myLv = mine and currentLevel(mine)
                        if myLv and self.currentLevel ~= nil then
                            self.currentLevel = myLv.id
                        end
                        return passed
                    end
                    if myLv and dLv and dLv.id >= myLv.id and aiMode == "coop" and not mine:isAlive() then
                        -- the player is dead: it goes to save them and only passes over the trigger; no
                        -- stop (stopped 0.6 s at each pass, the rescue hesitated)
                        return true
                    end
                    if myLv and dLv and dLv.id >= myLv.id then
                        -- it stops on the trigger (stop order, commands on their way ignored for 0.6 s), and we
                        -- answer "done" without doing anything (answering "impossible": MEC thinks it is the last level,
                        -- "You have finished the game", and in coop it switches the finish off and restarts the game)
                        local h = aiHero(k)
                        if h then
                            h.waitEnd = true
                            h.pending, h.lastWalkAngle, h.walkX, h.walkY = {}, nil, nil, nil
                            h.hold, h.holdUntil = true, ticks + HOLD_LOCK
                            local hero = escaper:getHero()
                            if hero and not escaper:isSliding() then
                                pcall(IssueImmediateOrder, hero, "stop")
                            end
                        end
                        return true
                    end
                end
                return nextLevelOrig(self, escaper, finished)
            end
        end
    end

    -- an escaper for AI number k (1, 2, ...)
    -- The AIs' players: the ids of the escapers this script created. MEC lists every escaper on its leaderboard for good
    -- (removeHero leaves the player there): 3 more players at each -ai command, 11 after three (2026-11-09). An escaper
    -- already created and not in use is reused; the ones the AIs no longer need are destroyed (dropAiEscaper).
    local aiCreated = {}

    local function dropAiEscaper(e)
        pcall(function() e:removeHero() end)
        local escapers = MEC_core.getEscapers()
        for id in pairs(aiCreated) do
            if escapers:get(id) == e then
                pcall(function() escapers:destroyEscaper(id) end)
                aiCreated[id] = nil
            end
        end
    end

    local function newAiEscaper()
        local escapers = MEC_core.getEscapers()
        local me = localEscaper()
        local myId = me and me:getId() or 0
        for id in pairs(aiCreated) do
            local e = escapers:get(id)
            if not e then
                aiCreated[id] = nil
            else
                local used = false
                for _, u in pairs(aiEscs) do
                    if u == e then
                        used = true
                    end
                end
                if not used then
                    return e
                end
            end
        end
        local id = nil
        for p = 0, bj_MAX_PLAYERS - 1 do
            if p ~= myId and not escapers:get(p) and GetPlayerController(Player(p)) == MAP_CONTROL_COMPUTER
                    and GetPlayerSlotState(Player(p)) == PLAYER_SLOT_STATE_PLAYING then
                id = p
                break
            end
        end
        if not id then
            for p = 0, bj_MAX_PLAYERS - 1 do
                if p ~= myId and not escapers:get(p) then
                    id = p
                    break
                end
            end
        end
        if not id then
            return nil
        end
        escapers:newAt(id)
        aiCreated[id] = true
        for p = 0, bj_MAX_PLAYERS - 1 do
            SetPlayerAlliance(Player(id), Player(p), ALLIANCE_SHARED_VISION, true)
        end
        return escapers:get(id)
    end

    -- The revive circles exist only in MEC's co-op mode (chosen at the start of the game, or -enableCoop true), with
    -- coopCircles on. `-ai coop` used to leave a game started in solo mode without any circle (2026-11-09): it switches
    -- the game to co-op, as -enableCoop true would; if MEC's settings are not reachable, the player is told what to type.
    local raceNoobEdit = nil              -- -ai race: nil (not racing), true (the race switched -ne on), false (it was on)

    local function enableCoopCircles()
        local g = SAI.inside("globals")
        if type(g) ~= "table" then
            say("no revive circles? Type -enableCoop true")
            return
        end
        -- MEC's own switch (messages, hooks) first; whatever it does, the flags the death handler reads are set
        if not g.coopModeActive then
            pcall(function() SAI.inside("setCoopModeActive")(true) end)
        end
        g.coopModeActive = true
        g.coopCircles = true
    end

    -- co-op: no automatic respawn (-ne), for the players and the AIs: a hero that has it does not count as alive for MEC (a
    -- player's death looked like the last hero's: back to the start, no circle)
    local function noAutorevive()
        for _, e in pairs(aiEscs) do
            e:setHasAutorevive(false)
        end
        for p = 0, bj_MAX_PLAYERS - 1 do
            local e = SAI.in_game(p) and MEC_core.getEscapers():get(p)
            if e and e:hasAutorevive() then
                e:setHasAutorevive(false)
            end
        end
    end

    -- The players dead now: fn(escaper)
    local function forDeadPlayers(fn)
        for p = 0, bj_MAX_PLAYERS - 1 do
            local e = SAI.in_game(p) and MEC_core.getEscapers():get(p)
            if e and e:getHero() and not e:isAlive() then
                pcall(fn, e)
            end
        end
    end

    -- Everybody on one level ("all") or each on his own ("solo"), the player staying on the level he is on. For "all" MEC keeps the last level
    -- anybody went to: after a race, the level of the AI ahead.
    local function setProgression(how)
        local levels = MEC_core.getLevels()
        if levels:getLevelProgression() == how then
            return
        end
        local me = localEscaper()
        local lv = me and currentLevel(me)
        if lv and how == "all" then
            if levels.currentLevel ~= nil then
                levels.currentLevel = lv.id
            end
        elseif lv and levels:getLevelProgression() == "all" then
            for p = 0, bj_MAX_PLAYERS - 1 do
                if MEC_core.getEscapers():get(p) then
                    levels.levelProgressionState[p] = lv.id
                end
            end
        end
        levels:setLevelProgression(how)
    end

    -- MEC settings for the mode (also checked continuously in tick)
    local function applyMode()
        if aiMode ~= "versus" and raceNoobEdit ~= nil then
            if raceNoobEdit then
                pcall(function() MEC_core.getLevels():setIsNoobEdit(false) end)
            end
            raceNoobEdit = nil
        end
        pcall(function()
            local levels = MEC_core.getLevels()
            local me = localEscaper()
            if aiMode == "coop" then
                enableCoopCircles()
                setProgression("all")
                noAutorevive()
            elseif aiMode == "versus" then
                -- race: everyone for themselves. Nobody revives anybody (MEC's co-op circles off, they may be on from a game
                -- started in co-op or from an earlier -ai coop), and every hero comes back by itself (-ne 1), the player's too.
                setProgression("solo")
                pcall(function()
                    local g = SAI.inside("globals")
                    g.coopModeActive = false
                    g.coopCircles = false
                end)
                -- -ne 1, MEC's own "noob edit": back at the start 0.3 s after a death (instead of 4 s), endless lives, the
                -- death terrain kills in 0.3 s. Put back as it was when the race ends (unless the player had it on already).
                pcall(function()
                    if raceNoobEdit == nil then
                        local st = levels.modeState and levels.modeState.noobEdit
                        raceNoobEdit = not (st and st.active)          -- true: the race switched it on
                        if raceNoobEdit then
                            levels:setIsNoobEdit(true)
                        end
                    end
                end)
                for _, e in pairs(aiEscs) do
                    e:setHasAutorevive(true)
                end
                if me then
                    me:setHasAutorevive(true)
                end
            elseif aiMode == "demo" then
                setProgression("solo")
                for _, e in pairs(aiEscs) do
                    e:setHasAutorevive(me and me:hasAutorevive() or false)
                end
            else
                setProgression("all")                         -- (MEC's default)
            end
        end)
    end

    -- Holds the AI heroes still (even on ice: the slide is cut) / lets them go (MEC reads the ground again).
    -- A hero created by -ai slides on its own until the engine plays it.
    -- except: the AIs (by number) not touched.
    local function holdAiHeroes(on, except)
        for k, e in pairs(aiEscs) do
            local h = aiHero(k)
            if h then
                h.pending = {}
            end
            local hero = not (except and except[k]) and e:getHero()
            if hero then
                if on then
                    pcall(function() e:enableSlide(false) end)
                    pcall(IssueImmediateOrder, hero, "stop")
                    PauseUnit(hero, true)
                else
                    PauseUnit(hero, false)
                    pcall(function() e:setLastTerrainType(nil) end)    -- ice: the slide resumes
                end
            end
        end
    end

    -- (Re)starts the AIs: n heroes, mode. The new ones appear at the start of the player's level; the players, and the AIs alive on
    -- that level, stay where they are. A demo starts from the start of the level: the player who asks for it and all the AIs, no other
    -- player. (Until 2026-12-25 every command did; MEC's -restartLevel does it)
    local function startAi(mode, n, demo)
        local me = localEscaper()
        if not me then
            return
        end
        local levels = MEC_core.getLevels()
        patchLevels()
        -- n AIs beside you; demo: and your hero, played by the AI too (aiCount: the heroes the AI plays)
        local own = demo and 1 or 0
        local nAi = math.max(0, math.min(MAX_AI, n or 1))
        if nAi == 0 and own == 0 then
            nAi = 1
        end
        n = nAi + own
        local lv = currentLevel(me)
        local levelId = lv and lv.id or 0
        -- the AIs that stay where they are (not one waiting at the finish when a race starts or ends: it only passes as it steps on it)
        local stay, elsewhere = {}, false
        for k, e in pairs(aiEscs) do
            local l, h = currentLevel(e), aiHero(k)
            local here = l and l.id == levelId
            elsewhere = elsewhere or not here
            stay[k] = not demo and here and e:getHero() and e:isAlive() and not (h and h.waitEnd and (mode == "versus" or aiMode == "versus")) or false
        end
        -- AI escapers: create the missing ones, remove the extra ones
        for k = 1, MAX_AI do
            if k <= nAi and not aiEscs[k] then
                aiEscs[k] = newAiEscaper()
                if not aiEscs[k] then
                    nAi = k - 1
                    n = nAi + own
                    say("no free slot left.")
                    break
                end
            elseif k > nAi and aiEscs[k] then
                dropAiEscaper(aiEscs[k])
                aiEscs[k] = nil
            end
        end
        for k = 1, MAX_AI do
            heroes[k + 1] = (k <= nAi) and (heroes[k + 1] or newHero(k)) or nil
        end
        local wasPaused = aiPaused
        aiMode, aiCount, aiPaused, aiDemo = mode, n, false, demo and true or false
        heroNames = {}
        for k = 1, math.max(n, 1) do
            aiProfiles[k] = aiProfiles[k] or DEFAULT_PROFILES[k]
            if k <= nAi then
                heroNames[k] = PROFILE_LABEL[aiProfiles[k]] or ("AI " .. k)
            end
        end
        if demo then
            heroNames[0] = "AI 0"
        end
        applyMode()
        levels.levelProgressionState[me:getId()] = levelId
        local function atStart(e)
            if e:getHero() then
                SAI.forget_slide(e)
                e:removeHero()
            end
            e:createHeroAtStart()
        end
        for k = 1, nAi do
            levels.levelProgressionState[aiEscs[k]:getId()] = levelId
            if not stay[k] then
                pcall(atStart, aiEscs[k])
            end
        end
        if elsewhere then
            pcall(function() levels:deactivateEmptyLevels() end)
        end
        if demo or not me:getHero() then
            pcall(atStart, me)
        end
        -- A player who is dead: nobody would bring him back (he died before the circles, or his circle is no use in a race)
        forDeadPlayers(mode == "versus" and atStart or function(e) e:enableTrigCoopRevive() end)
        for i, h in ipairs(heroes) do
            h.pending = {}
            if not stay[i - 1] then
                h.lastWalkAngle, h.waitEnd, h.hold, h.deadSince = nil, nil, nil, nil
            end
        end
        if aiCount > 0 then holdAiHeroes(false, not wasPaused and stay or nil) end
        say((demo and "demo, " or "") .. (mode == "coop" and "co-op" or "race")
            .. (nAi > 0 and ": " .. table.concat(aiProfiles, ", ", 1, nAi) or ""))
    end

    local function removeAi()
        local me, elsewhere = localEscaper(), false
        local lv = me and currentLevel(me)
        for k, e in pairs(aiEscs) do
            local l = currentLevel(e)
            elsewhere = elsewhere or not (l and lv and l.id == lv.id)
            dropAiEscaper(e)
            aiEscs[k] = nil
        end
        for k = 1, MAX_AI do
            heroes[k + 1] = nil
        end
        aiMode, aiCount, aiPaused, aiDemo = "none", 0, false, false
        heroNames, followOf, aiSkills = {}, {}, {}
        for _, tag in pairs(nameTags) do
            SetTextTagVisibility(tag, false)
        end
        applyMode()
        if elsewhere then                    -- (a race: the level of the AI ahead)
            pcall(function() MEC_core.getLevels():deactivateEmptyLevels() end)
        end
    end

    -- Pause: the AI heroes stop (even on ice: slide cut); resume: MEC re-evaluates the ground
    local function pauseAi(on)
        if aiCount == 0 then
            return
        end
        aiPaused = on
        holdAiHeroes(on)
        if on then
            say("paused (-ai start)")
        end
    end

    -- -ai save: which AI goes to whom. The one on its way goes on; else the one asked for; else the nearest along the level. A
    -- request ends when its player is alive again, or somewhere the AIs are not.
    local function assignSaves()
        for k = 1, MAX_AI do
            saveOf[k] = nil
        end
        local kept = {}
        for _, s in ipairs(saves) do
            local body = SAI.in_game(s.player) and MEC_core.getEscapers():get(s.player)
            if aiMode == "coop" and body and body:getHero() and not body:isAlive() then
                local lv = currentLevel(body)
                local best, bestWay = nil, nil
                for k = 1, MAX_AI do
                    local e = aiEscs[k]
                    local l = e and e:getHero() and e:isAlive() and currentLevel(e)
                    if l and lv and l.id == lv.id and not saveOf[k] then
                        local way = SAI.way_between(k, e, body)
                        if k == s.going then
                            way = -2
                        elseif k == s.ai then
                            way = -1
                        end
                        if bestWay == nil or way < bestWay then
                            best, bestWay = k, way
                        end
                    end
                end
                s.going = best
                if best then
                    saveOf[best] = s.player
                end
                kept[#kept + 1] = s
            end
        end
        saves = kept
    end

    local HELP = {
        "|cffffcc00-ai coop [1-3]|r  the AIs play with you and revive you",
        "|cffffcc00-ai race [racers] [rivals]|r  you against the AIs",
        "|cffffcc00-ai demo [coop|race]|r  the AI plays your hero too",
        "|cffffcc00-ai save [AI]|r  you are dead: an AI comes to revive you",
        "|cffffcc00-ai best | guardian | rusher | racer | rival [AI]|r  the role of an AI",
        "|cffffcc00-ai skill 1-5 [AI]|r  the strength of the AIs, or of one (5: full)",
        "|cffffcc00-ai follow <AI> [player | auto]|r  whom an AI follows (you by default)",
        "|cffffcc00-ai stop | start | remove|r",
    }

    local function aiCommand(msg)
        local words = {}
        for w in string.gmatch(string.lower(msg), "%S+") do
            words[#words + 1] = w
        end
        if words[1] ~= "-ai" then
            return
        end
        local cmd = words[2]
        -- -ai demo [coop|race] ...: the same as -ai coop ... / -ai race ..., your hero played by the AI too
        local demo = cmd == "demo"
        if demo then
            cmd = (words[3] == "race") and "race" or "coop"
        end
        -- the AI a command names (from `first` on; 0: the host's hero, in demo): nil if there is no such AI
        local function aiNamed(word, first)
            local k = tonumber(word)
            k = k and math.floor(k)
            if k and k >= first and k <= MAX_AI and heroes[k + 1] then
                return k
            end
            tell("no AI " .. (word or "given") .. " (" .. words[1] .. " for the commands)")
            return nil
        end
        local typer = GetTriggerPlayer() and GetPlayerId(GetTriggerPlayer()) or hostPlayerId()
        if PROFILE_LABEL[cmd] and aiCount > 0 and not demo then
            -- -ai <role> [AI number]: that AI (1 by default) plays that role from now on
            local k = aiNamed(words[3] or "1", aiDemo and 0 or 1)
            if k then
                aiProfiles[k] = cmd
                if heroNames[k] then heroNames[k] = PROFILE_LABEL[cmd] end
                say(string.format("AI %d: %s", k, cmd))
            end
            return
        end
        local n, tokens, nums = nil, {}, {}
        for i = 3, #words do
            if tonumber(words[i]) then
                n = tonumber(words[i])
                nums[#nums + 1] = math.floor(n)
            elseif PROFILE_LABEL[words[i]] then
                tokens[#tokens + 1] = words[i]
            end
        end
        if demo and cmd == "coop" then
            -- -ai demo coop N: N heroes played in all, yours included (AI 0, AI 1, ...): "-ai demo coop 3" used to give your
            -- hero and 3 AIs, 4 heroes (2026-11-18). -ai demo: 3 heroes.
            n = math.max(1, (#nums > 0 and n) or (#tokens > 0 and #tokens + 1) or 1) - 1
        end
        if cmd == "race" and #tokens == 0 then
            -- -ai race [racers] [rivals]: so many racers, then so many rivals (none given: one of each)
            local racers, rivals = nums[1] or 1, nums[2] or 0
            if demo and #nums > 0 and racers + (nums[2] or 0) == 0 then
                rivals = 0                        -- -ai demo race 0 0: your hero alone, played by the AI
            end
            racers = math.max(0, math.min(MAX_AI, racers))
            rivals = math.max(0, math.min(MAX_AI - racers, rivals))
            if racers + rivals == 0 and not demo then
                racers = 1
            end
            for k = 1, racers do tokens[#tokens + 1] = "racer" end
            for k = 1, rivals do tokens[#tokens + 1] = "rival" end
            n = racers + rivals
        elseif cmd == "race" then
            n = #tokens
        end
        local starting = cmd == "coop" or cmd == "race" or (cmd == "start" and aiCount == 0)
        if starting then
            -- (the player who calls the AIs: theirs are the level, the race, the hero played in demo)
            if SAI.in_game(typer) and MEC_core.getEscapers():get(typer) then
                hostId = typer
            end
        end
        if starting then
            aiProfiles[0] = nil
        end
        if #tokens > 0 and starting then
            n = n or #tokens
            for k = 1, MAX_AI do
                aiProfiles[k] = tokens[k] or DEFAULT_PROFILES[k]
            end
        elseif starting then
            for k = 1, MAX_AI do
                aiProfiles[k] = (cmd == "race") and "racer" or ({"guardian", "best", "rusher"})[k]
            end
        end
        if cmd == "coop" or cmd == "race" then
            startAi(cmd == "race" and "versus" or cmd, n, demo)
        elseif cmd == "skill" then
            -- -ai skill <1-5> [AI number]: all the AIs, or that one
            local v = tonumber(words[3])
            v = v and math.floor(v)
            if not v or v < 1 or v > 5 then
                tell("-ai skill 1-5 [AI]")
            elseif words[4] == nil then
                for k = 0, MAX_AI do aiSkills[k] = v end
                say("skill " .. v .. "/5")
            else
                local k = aiNamed(words[4], aiDemo and 0 or 1)
                if k then
                    aiSkills[k] = v
                    say(string.format("AI %d: skill %d/5", k, v))
                end
            end
        elseif cmd == "save" then
            local mine = MEC_core.getEscapers():get(typer)
            if aiCount == 0 or aiMode ~= "coop" then
                tell("only in co-op (-ai coop)")
            elseif aiPaused then
                tell("paused (-ai start)")
            elseif not mine or not mine:getHero() or mine:isAlive() then
                tell("you are alive")
            else
                local k = nil
                if words[3] then
                    k = aiNamed(words[3], 1)
                    if not k then return end
                end
                for i = #saves, 1, -1 do
                    if saves[i].player == typer then table.remove(saves, i) end
                end
                local s = {player = typer, ai = k}
                saves[#saves + 1] = s
                assignSaves()
                tell(s.going and string.format("AI %d is coming", s.going) or "no AI is free: the first one that is will come")
            end
        elseif cmd == "stop" then
            pauseAi(true)
        elseif cmd == "start" then
            if aiCount == 0 then
                startAi("coop", n)
            else
                pauseAi(false)
            end
        elseif cmd == "remove" then
            removeAi()
        elseif cmd == "follow" then
            -- -ai follow <AI> [player number | auto]: that AI follows that player (the one who types it by default)
            local k = aiNamed(words[3], 1)
            local who = words[4] or tostring(typer + 1)
            local pn = tonumber(who)
            pn = pn and math.floor(pn)
            if not k then
                return
            elseif who == "auto" then
                followOf[k] = nil
                say(string.format("AI %d follows whom it chooses", k))
            elseif pn and pn >= 1 and pn <= bj_MAX_PLAYERS and SAI.in_game(pn - 1) then
                followOf[k] = pn - 1
                say(string.format("AI %d follows player %d", k, pn))
            else
                tell("no player " .. who)
            end
        else
            for _, line in ipairs(HELP) do
                tell(line)
            end
        end
    end

    local function chatOfAll(t, text, exact)
        for p = 0, bj_MAX_PLAYERS - 1 do
            TriggerRegisterPlayerChatEvent(t, Player(p), text, exact)
        end
    end

    local function setupAiCommands()
        local t = CreateTrigger()
        chatOfAll(t, "-ai", false)
        TriggerAddAction(t, function()
            local ok, err = pcall(aiCommand, GetEventPlayerChatString())
            if not ok then
                print("slide_ai: -ai: " .. tostring(err))
            end
        end)
        -- -sn 0 / -sn 1: names of the AIs (MEC's own -sn hides the names of the players, not ours)
        local t3 = CreateTrigger()
        chatOfAll(t3, "-sn", false)
        TriggerAddAction(t3, function()
            local id = GetTriggerPlayer() and GetPlayerId(GetTriggerPlayer()) or 0
            local arg = string.match(string.lower(GetEventPlayerChatString() or ""), "^%-sn%s+(%S+)")
            if arg == "0" or arg == "false" or arg == "off" then
                namesHidden[id] = true
            elseif arg == "1" or arg == "true" or arg == "on" then
                namesHidden[id] = nil
            end
            pcall(updateNameTags)
        end)
    end

    -- Race: the player has just respawned; the AI heroes restart with them (same level, same place,
    -- same facing). Dead ones are recreated first.
    local function syncAiToHuman(me, k, e)
        local levels = MEC_core.getLevels()
        local lv = currentLevel(me)
        if lv then
            levels.levelProgressionState[e:getId()] = lv.id
        end
        if not e:getHero() or not e:isAlive() then
            if e:getHero() then
                e:removeHero()
            end
            e:createHeroAtStart()
        end
        local hero = e:getHero()
        if not hero then
            return
        end
        pcall(function() e:enableSlide(false) end)            -- no slide going on, no flight
        pcall(function()
            e:setLastZ(0)
            e:setOldDiffZ(0)
            e:setSpeedZ(0)
            e:setHeroFlyHeight(0, 0)
        end)
        pcall(IssueImmediateOrder, hero, "stop")              -- (StopUnit is internal to MEC)
        e:moveHero(SAI.hero_x(me), SAI.hero_y(me))
        pcall(function() e:setHeroFacing(SAI.hero_facing(me)) end)
        local h = aiHero(k)
        if h then
            h.pending, h.lastWalkAngle, h.deadSince, h.walkX, h.walkY = {}, nil, nil, nil, nil
        end
    end

    -- MEC restarts the level when the last hero dies, but when two heroes die together each one sees the other still
    -- alive and nobody restarts it: 2026-11-10, Impossible Slide level 7, the player and the 3 AIs dead for minutes. After
    -- 6 s with everybody dead (no one left to revive anyone), the level is started again for all, as startAi does.
    local allDeadSince = nil

    local function restartIfAllDead(me)
        if aiMode ~= "coop" and aiMode ~= "demo" then
            allDeadSince = nil
            return
        end
        local dead = not me:isAlive()
        for _, e in pairs(aiEscs) do
            if e:getHero() and e:isAlive() then
                dead = false
            end
        end
        -- (the other players: one of them alive can revive the others. The level used to start again under their feet)
        local lv0 = currentLevel(me)
        local others = {}
        for p = 0, bj_MAX_PLAYERS - 1 do
            local e = p ~= hostPlayerId() and SAI.in_game(p) and MEC_core.getEscapers():get(p) or nil
            local l = e and e:getHero() and currentLevel(e)
            if l and lv0 and l.id == lv0.id then
                others[#others + 1] = e
                if e:isAlive() then
                    dead = false
                end
            end
        end
        if not dead then
            allDeadSince = nil
            return
        end
        allDeadSince = allDeadSince or ticks
        if ticks - allDeadSince < 600 then
            return
        end
        allDeadSince = nil
        local levels = MEC_core.getLevels()
        local lv = currentLevel(me)
        local levelId = lv and lv.id or 0
        local list = {me}
        for _, e in pairs(aiEscs) do
            list[#list + 1] = e
        end
        for _, e in ipairs(others) do
            list[#list + 1] = e
        end
        for _, e in ipairs(list) do
            pcall(function()
                levels.levelProgressionState[e:getId()] = levelId
                if e:getHero() then
                    SAI.forget_slide(e)
                    e:removeHero()
                end
                e:createHeroAtStart()
            end)
        end
    end

    local function tick()
        local me = localEscaper()
        if SAI.host_left then
            SAI.host_left = false
            if aiDemo then
                removeAi()                   -- (never play the hero of a player who did not ask for it)
            end
        end
        if not me or not me:getHero() then
            ticks = ticks + 1
            return
        end
        -- MEC's own commands (-el, -gotl...) are for the names the map's author chose: the first player has them too in these maps, as in the
        -- companion's copies. Nothing else of MEC's commands is touched. (Not in the module: its developers decide.)
        if SAI.GIVE_RIGHTS then
            SAI.GIVE_RIGHTS = false
            pcall(function() me:setIsTrueMaximaxou(true) end)
        end
        -- The AIs must never be "AFK" for MEC (20 s without click, order, mouse or camera). On ice, they
        -- turn without giving orders: AFK after 20 s. And if all living heroes are AFK while a hero
        -- is dead (the player), MEC kills the AFK ones 8 s later: everyone restarts from the start, a life lost. MEC
        -- counts a move of the player's mouse (escaper.mouseX, read every 0.1 s): we move it
        -- by one unit, on the hero, every second.
        if aiCount > 0 and ticks % 100 == 50 then
            for _, e in pairs(aiEscs) do
                pcall(function()
                    if e:getHero() and e:isAlive() then
                        e.mouseX = SAI.hero_x(e) + ((ticks // 100) % 2 == 0 and 1 or -1)
                        e.mouseY = SAI.hero_y(e)
                    end
                end)
            end
        end
        if aiCount > 0 and ticks % 50 == 25 then
            pcall(function()
                local levels = MEC_core.getLevels()
                if aiMode == "coop" then
                    -- (the heroes must count as alive for MEC, and the player must not respawn alone)
                    setProgression("all")
                    noAutorevive()
                end
                -- each AI's level switched on (MEC only counts human players)
                for _, e in pairs(aiEscs) do
                    local l = levels:get(levels.levelProgressionState[e:getId()])
                    if l and not l:isActivated() then
                        l:activate(true)
                    end
                end
            end)
        end
        if aiMode == "versus" and aiCount > 0 and ticks % 10 == 0 then
            -- race: a rival is always on the player's level. The player passed a level (or went to another one) while the
            -- rival was dead or still on its way: it is put at the start of the player's level, alive, at once (it used to
            -- follow only when it was waiting at the finish, or when the player came back to life)
            local myLv = currentLevel(me)
            for k, e in pairs(aiEscs) do
                local dLv = currentLevel(e)
                if not isRacer(k) and myLv and dLv and myLv.id ~= dLv.id then
                    pcall(function()
                        local levels = MEC_core.getLevels()
                        levels.levelProgressionState[e:getId()] = myLv.id
                        if e:getHero() then
                            e:removeHero()
                        end
                        e:createHeroAtStart()
                        local h = aiHero(k)
                        if h then
                            h.pending, h.lastWalkAngle, h.deadSince, h.waitEnd, h.walkX, h.walkY = {}, nil, nil, nil, nil, nil
                        end
                        levels:deactivateEmptyLevels()
                    end)
                end
            end
        end
        if aiCount > 0 and ticks % 10 == 0 then
            for k, e in pairs(aiEscs) do
                local h = aiHero(k)
                if h and h.waitEnd then
                    -- the AI was waiting at the finish: the player passed (race: it passes too; coop: MEC did it)
                    local myLv, dLv = currentLevel(me), currentLevel(e)
                    if not (myLv and dLv) or myLv.id ~= dLv.id then
                        h.waitEnd = false
                        if aiMode == "versus" and not isRacer(k) and myLv and dLv and myLv.id > dLv.id
                                and nextLevelOrig then
                            pcall(nextLevelOrig, MEC_core.getLevels(), e, true)
                        end
                    end
                end
            end
        end
        if ticks % 50 == 0 then
            pcall(restartIfAllDead, me)
            if #saves > 0 then
                assignSaves()
            end
        end
        if aiMode == "versus" and aiCount > 0 then
            local alive = me:isAlive()
            if humanDead and alive then
                for k, e in pairs(aiEscs) do
                    if not isRacer(k) then        -- (a racer runs its own game)
                        local ok, err = pcall(syncAiToHuman, me, k, e)
                        if not ok then
                            print("slide_ai: versus: " .. tostring(err))
                        end
                    end
                end
            end
            humanDead = not alive
        end
        pcall(SAI.demo_slide, aiDemo and aiMode ~= "none" and not aiPaused and me or nil)
        if aiMode ~= "none" and aiCount > 0 and not aiPaused then
            local okE, errE = pcall(SAI.engine_tick, heroes, heroEscaper, me, currentLevel, ticks, aiProfiles,
                {mode = aiMode, demo = aiDemo, skill = aiSkills, follow = followOf, save = saveOf, host = hostPlayerId()})
            if not okE then
                SAI.err_count = (SAI.err_count or 0) + 1
                SAI.last_err = tostring(errE)
                if not SAI.errorShown then
                    SAI.errorShown = true
                    print("slide_ai engine: " .. tostring(errE))
                end
            end
        end
        for _, h in ipairs(heroes) do
            local esc = heroEscaper(h)
            if esc and esc:getHero() then
                if not esc:isAlive() then
                    h.pending = {}             -- dead: commands decided for the previous life
                    if not h.deadSince and (h.index >= 1 or aiDemo) then
                        -- where it was alive 0.5 s before it died (on the ice, away from the wall that killed it)
                        h.safe = nil
                        for i = #(h.trail or {}), 1, -1 do
                            if h.trail[i][1] <= ticks - 50 then
                                h.safe = h.trail[i]
                                break
                            end
                        end
                    end
                    h.deadSince = h.deadSince or ticks
                    if h.index >= 1 and aiMode ~= "coop" and ticks - h.deadSince > REVIVE_AFTER then
                        -- MEC did not respawn it (it only counts human players); coop: the player
                        -- (or another AI) revives it
                        h.deadSince = nil
                        pcall(function()
                            esc:removeHero()
                            esc:createHeroAtStart()
                        end)
                    end
                else
                    if h.deadSince and (h.index >= 1 or aiDemo) and h.safe then
                        -- just revived (circle): trapped in death terrain -> back to where it was safe (demo: the
                        -- player's hero too, the AI plays it)
                        local ok, err = pcall(function()
                            if trappedInDeathTerrain(SAI.hero_x(esc), SAI.hero_y(esc)) then
                                esc:moveHero(h.safe[2], h.safe[3])
                                h.trail = {}
                            end
                        end)
                        if not ok then
                            print("slide_ai: revive: " .. tostring(err))
                        end
                    end
                    h.deadSince = nil
                    if (h.index >= 1 or aiDemo) and ticks % 10 == 0 and not SAI.in_lane(esc) then
                        h.trail = h.trail or {}
                        h.trail[#h.trail + 1] = {ticks, SAI.hero_x(esc), SAI.hero_y(esc)}
                        if #h.trail > 40 then
                            table.remove(h.trail, 1)
                        end
                    end
                end
                if aiPaused and h.index >= 1 then
                    h.pending = {}             -- AI paused: no command
                end
                while h.pending[1] and ticks >= h.pending[1].at do
                    local c = table.remove(h.pending, 1)
                    applyCommand(h, esc, c.angle, c.stop)
                end
                -- Off the ice, the game stops the hero (MEC sends a player's on to its last click: AutoContinueAfterSliding): it gets
                -- its last order again at once, unless that was "stop" or a sharp turn; it stood there until the next order
                -- otherwise, up to 0.09 s. (The planner counts on it: fast.lua, KEEP_ON_ANGLE.)
                if h.index >= 1 or aiDemo then
                    if not esc:isAlive() then
                        h.iceTurn = nil
                    elseif esc:isSliding() then
                        -- (ice that slides backwards: MEC turns the hero round as it leaves it, it stops there)
                        h.iceTurn = (not esc.getSlideSpeed or esc:getSlideSpeed() >= 0) and (esc:getRemainingDegreesToTurn() or 0) or nil
                    elseif h.iceTurn then
                        if h.keepOn and not aiPaused and h.lastWalkAngle == nil and math.abs(h.iceTurn) <= KEEP_ON_ANGLE then
                            applyCommand(h, esc, (SAI.hero_facing(esc) + h.iceTurn) % 360, false)
                        end
                        h.iceTurn = nil
                    end
                end
                if ticks % 3 == 1 and aiMode ~= "none" and not aiPaused and (h.index >= 1 or aiDemo) then
                    local ok, err = pcall(handleMeteor, h, esc)
                    if not ok and not meteorErrorShown then
                        meteorErrorShown = true
                        print("slide_ai: meteor: " .. tostring(err))
                    end
                end
            end
        end
        if ticks % 2 == 0 and aiCount > 0 then
            local ok, err = pcall(updateNameTags)
            if not ok then
                print("slide_ai: hero names: " .. tostring(err))
            end
        end
        ticks = ticks + 1
    end

    local function start()
        if not SAI.DATA and not SAI.level_source_game then
            -- MEC with the AI, in a map nobody made the data of
            local t = CreateTrigger()
            chatOfAll(t, "-ai", true)
            TriggerAddAction(t, function() tell("this map has no data for the AI") end)
            return
        end
        SAI.LEVEL_FROM_GAME = not SAI.DATA    -- (the data may come after this file in the map's script)
        local missing = SAI.missing()
        if #missing > 0 then
            say("off: this version of MEC no longer has " .. table.concat(missing, ", "))
            return
        end
        findDeathTiles()
        hookSlideSwitch()
        setupAiCommands()
        pcall(setupShells)
        TimerStart(CreateTimer(), PERIOD, true, function()
            if failed then
                return
            end
            local ok, err = pcall(tick)
            if not ok then
                failed = true
                print("slide_ai: error, piloting stopped: " .. tostring(err))
            end
        end)
        if SAI.DEV then
            pcall(SAI.setup_chat)             -- (-sai: the test maps only)
        end
        say("type -ai to play with the AIs")
    end

    -- Once the map is started: 0.6 s into the game (MEC has made its escapers and its levels)
    local function atStart()
        local t = CreateTrigger()
        TriggerRegisterTimerEvent(t, 0.6, false)
        TriggerAddAction(t, function()
            local ok, err = pcall(start)
            if not ok then
                print("slide_ai: cannot start: " .. tostring(err))
            end
        end)
    end
    if rawget(_G, "main") then
        -- (this script after the map's own)
        local mapMain = main
        function main()
            mapMain()
            atStart()
        end
    else
        -- (this script among the map's custom scripts, after MEC's: its Global Initialization)
        onInitialization(atStart)
    end
end
