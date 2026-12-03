-- slide_ai in the map: between the engine and control.lua (the "... AI" map's script, patched by tools/build_map.py:
-- no companion, no files; SAI.engine_tick called from its tick). Every 3 ticks (0.03 s) the monsters are looked at,
-- every 9 ticks (0.09 s) each AI hero gets its command, applied by control.lua (applyCommand) on every computer: the
-- engine runs the same on all of them (positions, GetRandomInt: the same everywhere).

SAI = rawget(_G, "SAI") or {}
SAI.INMAP = true
SAI.LEVEL_FROM_GAME = rawget(SAI, "DATA") == nil   -- (no data file in the map: every level computed in the game)
SAI.ASYNC = rawget(_G, "coroutine") ~= nil      -- (the searches spread over the ticks; without coroutines, at once)
SAI.rand_int = function(lo, hi) return GetRandomInt(lo, hi) end
SAI.rand = function() return GetRandomReal(0.0, 1.0) end
SAI.rand_choice = function(list) return list[GetRandomInt(1, #list)] end

local pilots = {}                       -- hero index -> engine pilot
SAI.PILOTS = pilots
local seq = 100000
local perf = {n = 0, sum = 0.0, worst = 0.0, builds = 0.0, shown = false, last = 0, told = {}}
local clock = os and os.clock

local function angles_diff(a, b)
    local d = (a % 360) - (b % 360)
    if d < -180 then d = d + 360 end
    if d > 180 then d = d - 360 end
    return d
end

-- What the game shows of a level now (control.lua's lines M, V, N, W; piloter's state): its monsters {id, x, y, facing}
-- (the flying ones' heights put in the level's data), the spawners' monsters near the heroes {handle, x, y, facing},
-- the mortars' last impacts. epoch: the tick the level's clock starts from.
local MONSTER_RADIUS = 2600.0
local function world_of(mecLevel, L, ticks, epoch, heroes_xy)
    local mons, spawned = {}, {}
    if mecLevel and mecLevel.monsters and mecLevel.monsters.data then
        for _, m in pairs(mecLevel.monsters.data) do
            local u = m.u
            if u and IsUnitAliveBJ(u) and not IsUnitHidden(u) then
                local id, x, y = m:getId(), GetUnitX(u), GetUnitY(u)
                mons[#mons + 1] = {id, x, y, GetUnitFacing(u)}
                -- (a flying monster: its height as the game has it, piloter.load_state's line V)
                local fh = GetUnitFlyHeight and GetUnitFlyHeight(u)
                local k = L and L.index[id]
                if fh and fh > 1 and k and L.mon_z then L.mon_z[k] = math.floor(fh + 0.5) end
            end
        end
    end
    -- (the order of pairs() is not the same on every computer: by id, so that every computer pairs alike)
    table.sort(mons, function(a, b) return a[1] < b[1] end)
    pcall(function()
        local spawns = mecLevel and mecLevel.monsterSpawns and mecLevel.monsterSpawns.data
        if spawns then
            for _, ms in pairs(spawns) do
                if ms.monsters then
                    ForGroup(ms.monsters, function()
                        local u = GetEnumUnit()
                        local x, y = GetUnitX(u), GetUnitY(u)
                        for _, p in ipairs(heroes_xy) do
                            if math.abs(x - p[1]) < MONSTER_RADIUS and math.abs(y - p[2]) < MONSTER_RADIUS then
                                spawned[#spawned + 1] = {GetHandleId(u), x, y, GetUnitFacing(u)}
                                break
                            end
                        end
                    end)
                end
            end
        end
    end)
    table.sort(spawned, function(a, b) return a[1] < b[1] end)
    local impacts, order = {}, {}
    local ctl = SAI.ctl
    if ctl and L and L.mortars then
        ctl.ensureShells()
        for id, tk in pairs(ctl.lastShell) do
            if ticks - tk <= 1000 then
                impacts[id] = (tk - epoch) * 0.01
                order[#order + 1] = id
            end
        end
        table.sort(order)
    end
    return {monsters = mons, spawned = spawned, impacts = impacts, impact_order = order}
end

-- What a meteor level needs (control.lua's lines B and I, and the meteors held): the monsters to bring down that are
-- alive (their ids in the level's data: on the maps whose data has no ids, paired by position, once), the meteors on
-- the ground, and the heroes of the level {n, x, y, has a meteor, is an AI, alive} (n: 0 the player, the AIs their
-- index). Made once a tick per level.
local goal_cache = {}
local function goal_world(mecLevel, L, gl, ticks, heroes, heroEscaper, me)
    local key = L.id
    local c = goal_cache[key]
    if c and c.tick == ticks then return c.w end
    local ctl = SAI.ctl
    local alive = {}
    if ctl and mecLevel then
        gl.alias = gl.alias or {}
        local ok, list = pcall(ctl.clickableMonsters, mecLevel)
        local seen = {}
        for _, m in ipairs(ok and list or {}) do
            local u = m.u
            local id = m:getId()
            if not L.ids_known then
                -- (no ids in the data: the game's id paired with the nearest blocker within 60 units, once)
                if gl.alias[id] == nil and u then
                    local x, y = GetUnitX(u), GetUnitY(u)
                    local best, bd = nil, 60.0
                    for _, b in ipairs(gl.blockers or {}) do
                        local d = math.sqrt((b.x - x) ^ 2 + (b.y - y) ^ 2)
                        if d <= bd then best, bd = b.id, d end
                    end
                    if best then gl.alias[id] = best end
                end
                id = gl.alias[id]
            end
            if id and not seen[id] and u and IsUnitAliveBJ(u) then
                seen[id] = true
                alive[#alive + 1] = id
            end
        end
    end
    table.sort(alive)
    local present = nil
    pcall(function()
        local list = mecLevel.meteors and mecLevel.meteors.data
        if list then
            present = {}
            for _, met in pairs(list) do
                local item = met.getItem and met:getItem()
                if item and GetItemTypeId(item) ~= 0 and not IsItemOwned(item) then
                    local okp, ix, iy = pcall(function() return GetItemX(item), GetItemY(item) end)
                    if not okp or not ix or not iy or (ix == 0 and iy == 0) then ix, iy = met.x, met.y end
                    present[#present + 1] = {math.floor(ix + 0.5), math.floor(iy + 0.5)}
                end
            end
            table.sort(present, function(a, b) return a[1] < b[1] or (a[1] == b[1] and a[2] < b[2]) end)
        end
    end)
    local team = {}
    local function held(esc)
        local okh, it = pcall(function() return ctl and ctl.heldMeteor(esc:getHero()) end)
        return okh and it ~= nil and it ~= false
    end
    if me and me:getHero() then
        local lv = MEC_core.getLevels():getCurrentLevel(me)
        if lv and lv.id == L.id then
            team[#team + 1] = {0, me:getHeroX(), me:getHeroY(), held(me), false, me:isAlive()}
        end
    end
    for _, h in ipairs(heroes) do
        if h.index >= 1 then
            local esc = heroEscaper(h)
            if esc and esc:getHero() then
                local lv = MEC_core.getLevels():getCurrentLevel(esc)
                if lv and lv.id == L.id then
                    team[#team + 1] = {h.index, esc:getHeroX(), esc:getHeroY(), held(esc), true, esc:isAlive()}
                end
            end
        end
    end
    -- the monsters taken away (seen alive, then no more) and those a switch turned off (lines Z and Y)
    local gone, disabled = {}, {}
    if mecLevel and mecLevel.monsters and mecLevel.monsters.data then
        gl.seen_alive = gl.seen_alive or {}
        for _, m in pairs(mecLevel.monsters.data) do
            local u = m.u
            local id = m:getId()
            if u and IsUnitAliveBJ(u) then
                gl.seen_alive[id] = true
                if m.isDisabledB then disabled[id] = true end
            elseif gl.seen_alive[id] then
                gone[id] = true
            end
        end
    end
    local w = {blockers_alive = alive, meteors_present = present, team = team, gone = gone, disabled = disabled}
    goal_cache[key] = {tick = ticks, w = w}
    return w
end

local function show(text)
    DisplayTimedTextToPlayer(GetLocalPlayer(), 0, 0, 8, "|cff00ccffslide AI|r: " .. text)
end

-- heroes: control.lua's heroes (index 0: the player's); heroEscaper(h); me: the player's escaper; currentLevel(esc)
-- The team, once a tick (support.lua's ctx.team): {n, x, y, facing, sliding, alive, level, has a meteor, is an AI,
-- profile} of the heroes (n: 0 the host's, the AIs their index) and of the other human players (100 + player id).
local function team_of(heroes, heroEscaper, currentLevel, piloted, profiles, ctl)
    local team = {}
    local function held(esc)
        local ok, it = pcall(function() return SAI.ctl and SAI.ctl.heldMeteor(esc:getHero()) end)
        return ok and it ~= nil and it ~= false
    end
    local escs = {}
    for _, h in ipairs(heroes) do
        local esc = heroEscaper(h)
        if esc and esc:getHero() then
            escs[esc] = true
            local lv = currentLevel(esc)
            team[#team + 1] = {h.index, esc:getHeroX(), esc:getHeroY(), esc:getHeroFacing(), esc:isSliding(),
                               esc:isAlive(), lv and lv.id or -1, held(esc), piloted(h.index),
                               profiles and profiles[h.index] or "best"}
        end
    end
    -- the other human players (multiplayer): followed, rescued, kept at a distance
    pcall(function()
        local escapers = MEC_core.getEscapers()
        local user = rawget(_G, "MAP_CONTROL_USER")
        for pid = 0, bj_MAX_PLAYERS - 1 do
            if pid ~= ctl.host and user ~= nil and GetPlayerController(Player(pid)) == user
                    and GetPlayerSlotState(Player(pid)) == PLAYER_SLOT_STATE_PLAYING then
                local e = escapers:get(pid)
                if e and e:getHero() and not escs[e] then
                    local lv = currentLevel(e)
                    team[#team + 1] = {100 + pid, e:getHeroX(), e:getHeroY(), e:getHeroFacing(), e:isSliding(),
                                       e:isAlive(), lv and lv.id or -1, held(e), false, nil}
                end
            end
        end
    end)
    return team
end

local function n_levels()
    if SAI.N_LEVELS then return SAI.N_LEVELS end
    local n = 0
    for id in pairs((SAI.DATA and SAI.DATA.levels) or {}) do if id + 1 > n then n = id + 1 end end
    SAI.N_LEVELS = n
    return n
end

-- ctl (control.lua's): {mode ("coop" / "versus"), demo (the host's hero played too), skill, follow ({[AI] = player id}),
-- host (the host's player id)}
-- -sai trace: the last 60 steps of the engine written to a file at every step (Documents\Warcraft III\CustomMapData-- slide_ai	race.txt), so that after a freeze its last line tells where the game stopped. Slow: for a diagnosis only
local trace_buf, trace_n = {}, 0
function SAI.trace(msg)
    if not SAI.TRACE then return end
    trace_n = trace_n + 1
    trace_buf[(trace_n - 1) % 60 + 1] = trace_n .. " " .. msg
    pcall(function()
        PreloadGenClear()
        for i = math.max(1, trace_n - 59), trace_n do Preload(trace_buf[(i - 1) % 60 + 1]) end
        PreloadGenEnd("slide_ai\\trace.txt")
    end)
end
local trace = SAI.trace

function SAI.engine_tick(heroes, heroEscaper, me, currentLevel, ticks, profiles, ctl)
    trace("tick " .. ticks .. " begin")
    ctl = ctl or {mode = "coop"}
    local partner = nil
    if me and me:getHero() then
        local lv = currentLevel(me)
        partner = {x = me:getHeroX(), y = me:getHeroY(), alive = me:isAlive(), level = lv and lv.id or -1,
                   facing = me:getHeroFacing(), sliding = me:isSliding()}
    end
    local function piloted(index) return index >= 1 or (index == 0 and ctl.demo) end
    -- the team and the context of the support (support.lua)
    local ctx = {mode = ctl.mode, demo = ctl.demo, follow = ctl.follow or {}, host_pid = ctl.host, skill = ctl.skill,
                 n_levels = n_levels(), leader_of = {}, has_guardian = false}
    ctx.team = team_of(heroes, heroEscaper, currentLevel, piloted, profiles, ctl)
    local prof_of = SAI.SUPPORT_PROFILES or {}
    local ahead = {}
    for _, h in ipairs(heroes) do
        if piloted(h.index) then
            local name = profiles and profiles[h.index] or "best"
            local pr = prof_of[name] or prof_of.best or {anchor = "ahead"}
            if pr.anchor == "near" then ctx.has_guardian = true end
            ctx.leader_of[h.index] = ahead[#ahead] or 0
            if pr.anchor == "ahead" and h.index >= 1 then ahead[#ahead + 1] = h.index end
        end
    end
    -- (each AI on its own ticks: their checks never fall on the same tick, and their background jobs take turns)
    local n_ai = 0
    for _, h in ipairs(heroes) do if piloted(h.index) then n_ai = n_ai + 1 end end
    for _, h in ipairs(heroes) do
        if piloted(h.index) then
            local observe = ticks % 3 == 0         -- (the level's tracker is shared: the first AI on it looks)
            local decide = (ticks + 4 * (h.index - 1)) % 9 == 0
            local background = (ticks % math.max(n_ai, 1)) == math.max(h.index - 1, 0) % math.max(n_ai, 1)
            local esc = heroEscaper(h)
            if esc and esc:getHero() and not SAI.HERO_RADIUS then
                pcall(function() SAI.HERO_RADIUS = esc:getHeroCollisionSize() end)
            end
            if esc and esc:getHero() then
                local p = pilots[h.index]
                if p and p.level ~= (currentLevel(esc) and currentLevel(esc).id or -1) then
                    p.level = nil                                -- (another level: not piloted until it is ready)
                end
                if not p then
                    p = SAI.new_pilot()
                    p.index = h.index
                    pilots[h.index] = p
                end
                local lv = currentLevel(esc)
                local lid = lv and lv.id or -1
                local c0 = clock and clock()
                trace("AI " .. h.index .. " level " .. tostring(lid) .. " (engine: " .. tostring(p.level) .. "), alive " .. tostring(esc:isAlive()))
                if p.level ~= lid and esc:isAlive() then
                    if not SAI.first_built and SAI.DATA and not SAI.LEVEL_FROM_GAME and SAI.LEVELS
                            and not SAI.LEVELS[lid] and SAI.level_exists(lid) then
                        -- the first level the AIs play: prepared at once when they start (a short stop, once; not when
                        -- the map loads: Warcraft runs the script already in the lobby); the next levels in the
                        -- background during the level before them
                        SAI.first_built = true
                        local okb, Lb = pcall(SAI.build_level, lid)
                        if okb and Lb then SAI.LEVELS[lid] = Lb end
                    end
                    if not p:enter_level(lid, ticks) then
                        p.tracker, p.planner = nil, nil          -- (the level is being prepared: the AI waits)
                        perf.builds = perf.builds + 0.01
                        if SAI.NOT_COVERED and SAI.NOT_COVERED[lid] and not perf.told[lid] then
                            perf.told[lid] = true
                            show(string.format("level %d has what the AIs cannot play yet (spawners, portals, lanes, "
                                .. "meteors, circles or monsters on paths): they wait.", lid))
                        end
                    end
                end
                local t = (ticks - (p.epoch or 0)) * 0.01
                -- (diagnosis, with -sai: a line for each death of an AI)
                local alive = esc:isAlive()
                if p.alive_seen and not alive and perf.shown then
                    show(string.format("AI %d (%s) died: level %d, %.1f s in it, at (%d, %d), %s, last decision: %s%s",
                        h.index, profiles and profiles[h.index] or "?", lid, t, math.floor(esc:getHeroX()),
                        math.floor(esc:getHeroY()), esc:isSliding() and "sliding" or "on foot",
                        p.planner and p.planner.last_kind or "none",
                        p.waiting and " (waiting for the player)" or "")
                        .. (p.speed_seen and string.format("; slide speed forced to %.0f", p.speed_seen) or ""))
                end
                p.alive_seen = alive
                if p.tracker and esc:isAlive() then
                    trace("AI " .. h.index .. " background")
                    p:tick(background)
                end
                if observe and p.tracker then
                    local xy = {{esc:getHeroX(), esc:getHeroY()}}
                    if me and me:getHero() then xy[2] = {me:getHeroX(), me:getHeroY()} end
                    trace("AI " .. h.index .. " observe")
                    p:observe(t, world_of(lv, p.L, ticks, p.epoch or 0, xy))
                end
                if decide and p.tracker then
                    local hero = {x = esc:getHeroX(), y = esc:getHeroY(), facing = esc:getHeroFacing(),
                                  remaining = esc:getRemainingDegreesToTurn() or 0.0,
                                  turn_rate = esc:getSlideCurrentTurnPerPeriod() or 0.0, sliding = esc:isSliding(),
                                  alive = esc:isAlive(), level = lid, walk_angle = h.lastWalkAngle,
                                  profile = profiles and profiles[h.index] or "best"}
                    -- (a meteor level: the monsters to bring down, the meteors, the team)
                    if (p.goals or p.switches) and p.L then
                        local okw, wv = pcall(goal_world, lv, p.L, p.goals or p.switches, ticks, heroes, heroEscaper, me)
                        if okw then hero.world = wv end
                        pcall(function() hero.has_meteor = SAI.ctl and SAI.ctl.heldMeteor(esc:getHero()) ~= nil end)
                    end
                    -- (a slide speed / rotation a command of MEC forces on this hero: -se, -ss)
                    pcall(function()
                        hero.speed_cmd = esc.slideSpeedCmd
                        hero.rotation_cmd = esc.rotationSpeedAbsolute and esc.rotationSpeed or nil
                    end)
                    -- (the lane carrying it: the start of its entry, control.lua's laneKey; its flight: MEC's slide)
                    pcall(function()
                        local ss = esc:getStaticSliding()
                        if ss then hero.ss_x, hero.ss_y = math.floor(ss.x1), math.floor(ss.y1) end
                    end)
                    if esc.getHeroFlyHeight then
                        pcall(function()
                            hero.fly, hero.speed_z = esc:getHeroFlyHeight(), esc:getSpeedZ()
                            hero.last_z, hero.old_dz = esc:getLastZ(), esc:getOldDiffZ()
                        end)
                        if type(hero.fly) ~= "number" or type(hero.speed_z) ~= "number"
                                or type(hero.last_z) ~= "number" or type(hero.old_dz) ~= "number" then
                            hero.fly = nil
                        end
                    end
                    p.speed_seen = hero.speed_cmd
                    hero.ctx = ctx
                    trace("AI " .. h.index .. " decision")
                    local r = p:step(t, hero, h.index ~= 0 and partner or nil)
                    trace("AI " .. h.index .. " decided " .. tostring(r))
                    if r ~= nil then
                        seq = seq + 1
                        local stop = r == "stop"
                        local angle = stop and -1.0 or r
                        if not stop and hero.sliding then
                            -- never a half turn: the game would turn the hero either way (physics.MAX_ORDER_TURN)
                            local d = angles_diff(angle, hero.facing)
                            if d > 165.0 then angle = (hero.facing + 165.0) % 360
                            elseif d < -165.0 then angle = (hero.facing - 165.0) % 360 end
                        end
                        h.pending[#h.pending + 1] = {at = ticks, seq = seq, angle = angle, stop = stop, target = -1}
                    end
                end
                if c0 then
                    local w = clock() - c0
                    perf.n, perf.sum = perf.n + 1, perf.sum + w
                    if w > perf.worst then perf.worst = w end
                end
            end
        end
    end
    -- a small step of Lua's garbage collector every tick: the searches and the level being prepared make garbage, and
    -- left to itself the collector stopped the game 10 to 20 ms at once now and then (it changes no result: safe in a
    -- game of several players)
    trace("tick " .. ticks .. " collector")
    if collectgarbage then pcall(collectgarbage, "step", 0) end
    trace("tick " .. ticks .. " end")
    if perf.shown and ticks - perf.last >= 500 then
        local searches, replays, quicks, spares = 0, 0, 0, 0
        for _, p in pairs(pilots) do
            if p.planner then
                searches = searches + (p.planner.searches or 0)
                replays = replays + (p.planner.replays or 0)
                quicks = quicks + (p.planner.quicks or 0)
                spares = spares + (p.planner.spares or 0)
                p.planner.searches, p.planner.replays, p.planner.quicks, p.planner.spares = 0, 0, 0, 0
            end
        end
        -- (what each AI does now: its support (waiting for the player, rescue...), its last decision; the errors)
        local states = {}
        local ids = {}
        for i in pairs(pilots) do ids[#ids + 1] = i end
        table.sort(ids)
        for _, i in ipairs(ids) do
            local p = pilots[i]
            states[#states + 1] = string.format("AI %d: level %s, %s, %s", i, tostring(p.level),
                tostring(p.support_name or "playing"), p.planner and tostring(p.planner.last_kind) or "no planner")
        end
        show(string.format("engine %.1f ms a tick on average, worst %.0f ms; in 5 s: %d searches, %d plan steps, %d spare plans, %d quick decisions; AI waited %.1f s for a level; %s%s",
            1000 * perf.sum / math.max(perf.n, 1), 1000 * perf.worst, searches, replays, spares, quicks, perf.builds,
            table.concat(states, "; "),
            (SAI.err_count or 0) > 0 and string.format("; %d engine errors, last: %s", SAI.err_count, tostring(SAI.last_err)) or ""))
        SAI.err_count = 0
        perf.n, perf.sum, perf.worst, perf.last = 0, 0.0, 0.0, ticks
        perf.builds = 0.0
    end
end

-- -sai: shows (or hides) what the engine costs, every 5 s
function SAI.setup_chat()
    local t = CreateTrigger()
    for p = 0, bj_MAX_PLAYERS - 1 do
        TriggerRegisterPlayerChatEvent(t, Player(p), "-sai", true)
        TriggerRegisterPlayerChatEvent(t, Player(p), "-sai trace", true)
    end
    TriggerAddAction(t, function()
        if GetEventPlayerChatString() == "-sai trace" then
            SAI.TRACE = not SAI.TRACE
            show(SAI.TRACE and "trace on: CustomMapData\\slide_ai\\trace.txt (slow; -sai trace to stop)." or "trace off.")
            return
        end
        perf.shown = not perf.shown
        show(perf.shown and "engine costs shown every 5 s (-sai to hide)." or "engine costs hidden.")
    end)
end

