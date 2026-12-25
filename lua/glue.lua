-- slide_ai in the map: between the engine and commands.lua (SAI.engine_tick, called from its tick). Every 3 ticks (0.03 s) the
-- monsters are looked at, every 9 ticks (0.09 s) each AI hero gets its command, applied by commands.lua (applyCommand) on
-- every computer: the engine runs the same on all of them (positions, GetRandomInt: the same everywhere).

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

-- Where a hero is, the same on every computer. MEC (2.3) moves the hero of a player who slides as an effect, on his own
-- computer (-slideMode asyncClicks, the default): there getHeroX is where he sees himself, on the others where he was one trip
-- through the network ago. getSyncedHeroX is the same everywhere; an AI that reads the other one plays otherwise on each
-- computer, and the game stops for everybody. (commands.lua reads them through these too)
function SAI.hero_x(e) if e.getSyncedHeroX then return e:getSyncedHeroX() end return e:getHeroX() end
function SAI.hero_y(e) if e.getSyncedHeroY then return e:getSyncedHeroY() end return e:getHeroY() end
function SAI.hero_facing(e) if e.getSyncedHeroFacing then return e:getSyncedHeroFacing() end return e:getHeroFacing() end
local hero_x, hero_y, hero_facing = SAI.hero_x, SAI.hero_y, SAI.hero_facing
-- is it in a lane (a static slide)? The same everywhere too: getStaticSliding is known on its player's computer only
function SAI.in_lane(e)
    if e.isSyncedStaticSliding then return e:isSyncedStaticSliding() end
    return e:getStaticSliding() ~= nil
end

-- What MEC keeps of a hero's slide: the turn it still has to make, its speed upwards... For a player's hero only his own computer knows
-- them, and MEC keeps them when the hero is made again: its next slide, played on every computer, was not the same on each of them, and
-- the game stopped for everybody (an -ai command typed while sliding: 2026-12-24). To be called on every computer, before the hero is
-- made again or taken over.
function SAI.forget_slide(e)
    pcall(function() if e:isSliding() then e:enableSlide(false) end end)          -- (refused in a lane: the rest is done one by one)
    for _, f in ipairs({{"setRemainingDegreesToTurn", 0}, {"setSlideCurrentTurnPerPeriod", 0}, {"setSlideLastAngleOrder", -1},
                        {"setSpeedZ", 0}, {"setOldDiffZ", 0}}) do
        if e[f[1]] then pcall(e[f[1]], e, f[2]) end
    end
    if SAI.switch_ticks then SAI.switch_ticks[e:getId() + 1] = nil end            -- (commands.lua: the slide's last half turn)
end

-- -ai demo: the host's own hero is played by the engine, on every computer: it slides as the AIs' heroes do meanwhile (as an
-- effect of its player's computer, only that one would know where it is). Every tick: the escaper played, or nil.
local slide_taken = nil
function SAI.demo_slide(e)
    if slide_taken and slide_taken ~= e then
        slide_taken:setAsyncSlideEnabled(true)
        slide_taken = nil
    end
    if e and e.isAsyncSlideEnabled and e.setAsyncSlideEnabled and e:getHero() then
        local sliding = e:isSliding()
        e:setAsyncSlideEnabled(false)
        SAI.forget_slide(e)
        -- (in a jump: what brings it down is the slide just stopped, and MEC looks at the ground only below a height of 1: it stayed in the air)
        pcall(function() e:setHeroFlyHeight(0, 0) end)
        if sliding then pcall(function() e:setLastTerrainType(nil) end) end       -- (MEC looks at the ground again: the slide starts anew)
        slide_taken = e
    end
end

local function angles_diff(a, b)
    local d = (a % 360) - (b % 360)
    if d < -180 then d = d + 360 end
    if d > 180 then d = d - 360 end
    return d
end

-- What the game shows of a level now (piloter's state): its monsters {id, x, y, facing}
-- (the flying ones' heights put in the level's data), the spawners' monsters near the heroes {handle, x, y, facing},
-- the mortars' last impacts. epoch: the tick the level's clock starts from.
-- The level's monsters are not all looked at (2026-12-21): the patrols near the heroes (engine.lua T_:watch) and the
-- monsters that are not patrols. heroes_xy: flat x, y of the heroes the AIs play on the level.
local MONSTER_RADIUS = 2600.0
local function by_first(a, b) return a[1] < b[1] end
-- (the numbers of the game's objects may not be the same on every computer: by place)
local function by_place(a, b)
    if a[2] ~= b[2] then return a[2] < b[2] end
    if a[3] ~= b[3] then return a[3] < b[3] end
    return a[4] < b[4]
end
-- the game's monsters of a level by id, looked for again every second (a script may make some during the game)
local units_of = setmetatable({}, {__mode = "k"})
local UNITS_EVERY = 100
local function level_units(mecLevel, L, tracker, ticks)
    local c = units_of[tracker]
    if c and ticks - c.tick < UNITS_EVERY and not L.dynamic then return c end
    c = c or {byid = {}, others = {}}
    c.tick, c.mid_of = ticks, nil
    if not c.claimed then
        -- (the monsters on closed paths and in rings: trackers.lua)
        c.claimed = {}
        for _, lp in ipairs(L.loops or {}) do if lp.mid then c.claimed[lp.mid] = true end end
        local w = SAI.WORLDS[L.id]
        for _, id in ipairs(w and w:circle_ids() or {}) do c.claimed[id] = true end
        -- (those that go from place to place: extras.lua)
        for _, h in ipairs(L.hoppers or {}) do c.claimed[h.id] = true end
        for id in pairs(L.wander and L.wander.mobs or {}) do c.claimed[id] = true end
        -- (those that carry the end of a portal, however far)
        c.carriers = {}
        for _, r in ipairs(L.pmovers and L.pmovers.rows or {}) do
            local id = math.floor(r[8])
            if not c.carriers[-id] then
                c.carriers[-id] = true
                c.carriers[#c.carriers + 1] = id
            end
        end
    end
    local byid, others, no = c.byid, {}, 0
    for _, m in pairs(mecLevel.monsters.data) do
        local id = m:getId()
        byid[id] = m
        -- (not a patrol of the level's data, or not paired with one yet: always looked at)
        local k
        if L.ids_known then k = L.index[id] else k = tracker.idx[id] end
        if not k or tracker.m[k].ignored or c.claimed[id] then
            no = no + 1
            others[no] = id
        end
    end
    table.sort(others)
    c.others = others
    units_of[tracker] = c
    return c
end
-- (what the engine reads from the game, in a table: tools/autotest.lua times them)
local parts = {}
SAI.GLUE_PARTS = parts

-- What only some maps have (extras.lua), nothing asked of the game on the other levels.
-- The shots of the casters: MEC keeps them with the spawners' monsters, in no spawner's group. {number, x, y, facing}
function parts.shots_of(mecLevel, near)
    local units, mine, out = SAI.inside("spawned") or {}, {}, {}
    for _, ms in pairs(mecLevel.monsterSpawns and mecLevel.monsterSpawns.data or {}) do
        if ms.monsters then ForGroup(ms.monsters, function() mine[GetHandleId(GetEnumUnit())] = true end) end
    end
    for number, u in pairs(units) do
        if u and not mine[GetHandleId(u)] then
            local x, y = GetUnitX(u), GetUnitY(u)
            if near(x, y) then out[#out + 1] = {number, x, y, GetUnitFacing(u)} end
        end
    end
    table.sort(out, by_first)                   -- (pairs(): another order on each computer)
    return out
end

-- The units of the map's own script that kill: of the types of the level's data, not made by MEC. Looked for every 0.25 s (they
-- come and go). {number, x, y, facing, type}; the number: ours, in the order the game lists them (the same on every computer)
local own = {at = -1000, units = {}, numbers = {}, n = 0}
function parts.killers_of(mecLevel, L, ticks, near)
    if own.level ~= L or ticks - own.at >= 25 or ticks < own.at then
        if own.level ~= L then
            own.level, own.types = L, {}
            for ty in pairs(L.killers.types) do own.types[FourCC(ty)] = ty end
        end
        own.at, own.mec, own.units = ticks, {}, {}
        for _, m in pairs(mecLevel.monsters and mecLevel.monsters.data or {}) do if m.u then own.mec[GetHandleId(m.u)] = true end end
        for _, u in pairs(SAI.inside("spawned") or {}) do if u then own.mec[GetHandleId(u)] = true end end
        if not own.group then
            own.group, own.world = CreateGroup(), GetWorldBounds()
            own.filter = Filter(function()
                local u = GetFilterUnit()
                local h = GetHandleId(u)
                if own.types[GetUnitTypeId(u)] and not own.mec[h] then
                    if not own.numbers[h] then own.n = own.n + 1 own.numbers[h] = own.n end
                    own.units[#own.units + 1] = u
                end
                return false
            end)
        end
        GroupEnumUnitsInRect(own.group, own.world, own.filter)
    end
    local out = {}
    for _, u in ipairs(own.units) do
        if IsUnitAliveBJ(u) and not IsUnitHidden(u) then
            local x, y = GetUnitX(u), GetUnitY(u)
            if near(x, y) then out[#out + 1] = {own.numbers[GetHandleId(u)], x, y, GetUnitFacing(u), own.types[GetUnitTypeId(u)]} end
        end
    end
    return out
end

-- What the gates are watched by (SAI.DATA.watches): the tile of a place (0, or its number in the list), a trigger switched on (1)
function parts.bits_of()
    local list = SAI.DATA and SAI.DATA.watches
    if not list then return nil end
    local out = {}
    for i, w in ipairs(list) do
        if type(w) == "table" then
            if not w.codes then
                w.codes = {}
                for n, ty in ipairs(w[3]) do w.codes[FourCC(ty)] = n end
            end
            out[i] = w.codes[GetTerrainType(w[1], w[2])] or 0
        else
            local t = _G[w]
            out[i] = (t and IsTriggerEnabled(t)) and 1 or 0
        end
    end
    return out
end

-- (the living heroes of the level, everybody's: they open the gates) flat x, y
function parts.present_of(mecLevel)
    local out, all = {}, MEC_core.getEscapers()
    for p = 0, 23 do
        local e = all:get(p)
        if e and e:getHero() and e:isAlive() and MEC_core.getLevels():getCurrentLevel(e).id == mecLevel.id then
            out[#out + 1], out[#out + 2] = hero_x(e), hero_y(e)
        end
    end
    return out
end
function parts.world_of(mecLevel, L, tracker, ticks, epoch, heroes_xy)
    local mons, spawned = {}, {}
    if mecLevel and mecLevel.monsters and mecLevel.monsters.data then
        local c = level_units(mecLevel, L, tracker, ticks)
        local nm = 0
        local function look(id, k)
            local m = c.byid[id]
            local u = m and m.u
            if u and GetUnitState(u, UNIT_STATE_LIFE) > 0 and not IsUnitHidden(u) then
                nm = nm + 1
                mons[nm] = {id, GetUnitX(u), GetUnitY(u), GetUnitFacing(u)}
                -- (a flying monster: its height as the game has it, piloter.load_state's line V)
                local fh = GetUnitFlyHeight and GetUnitFlyHeight(u)
                if fh and fh > 1 and k and L.mon_z then L.mon_z[k] = math.floor(fh + 0.5) end
            end
        end
        local mid_of = nil
        if not L.ids_known then
            -- (the game's ids of the monsters paired so far)
            mid_of = c.mid_of
            if not mid_of then
                mid_of = {}
                c.mid_of = mid_of
                for id in pairs(c.byid) do
                    local k = tracker.idx[id]
                    if k then mid_of[k] = id end
                end
            end
        end
        local watched = tracker:watch(heroes_xy)
        for _, k in ipairs(watched.list) do
            if not tracker.m[k].ignored then
                local id
                if mid_of then id = mid_of[k] else id = L.mons[k].id end
                if id then look(id, k) end
            end
        end
        for _, id in ipairs(c.others) do
            if L.ids_known then look(id, L.index[id]) else look(id, tracker.idx[id]) end
        end
        for _, id in ipairs(L.ids_known and c.carriers or {}) do
            local k = L.index[id]
            if k and not watched.near[k] and not tracker.m[k].ignored and not c.claimed[id] then look(id, k) end
        end
        -- (the order of pairs() is not the same on every computer: by id, so that every computer pairs alike)
        table.sort(mons, by_first)
    end
    pcall(function()
        local spawns = mecLevel and mecLevel.monsterSpawns and mecLevel.monsterSpawns.data
        if spawns then
            for _, ms in pairs(spawns) do
                if ms.monsters then
                    ForGroup(ms.monsters, function()
                        local u = GetEnumUnit()
                        local x, y = GetUnitX(u), GetUnitY(u)
                        for q = 1, #heroes_xy, 2 do
                            if math.abs(x - heroes_xy[q]) < MONSTER_RADIUS and math.abs(y - heroes_xy[q + 1]) < MONSTER_RADIUS then
                                spawned[#spawned + 1] = {GetHandleId(u), x, y, GetUnitFacing(u)}
                                break
                            end
                        end
                    end)
                end
            end
        end
    end)
    if #spawned > 1 then table.sort(spawned, by_place) end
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
    local world = {monsters = mons, spawned = spawned, impacts = impacts, impact_order = order, heroes = heroes_xy}
    if L.gates or L.casters or L.killers or L.lava then
        local function near(x, y)
            for q = 1, #heroes_xy, 2 do
                if math.abs(x - heroes_xy[q]) < MONSTER_RADIUS and math.abs(y - heroes_xy[q + 1]) < MONSTER_RADIUS then return true end
            end
            return false
        end
        -- (one that fails leaves the others)
        local function put(name, f, ...)
            local ok, v = pcall(f, ...)
            if ok then world[name] = v elseif SAI.TRACE and SAI.trace then SAI.trace("AI: " .. name .. " not read: " .. tostring(v)) end
        end
        if L.casters then put("shots", parts.shots_of, mecLevel, near) end
        if L.killers then put("killers", parts.killers_of, mecLevel, L, ticks, near) end
        if L.gates or L.lava then put("bits", parts.bits_of) end
        if L.gates then put("present", parts.present_of, mecLevel) end
    end
    return world
end

-- What a meteor level needs (piloter's lines B and I, and the meteors held): the monsters to bring down that are
-- alive (their ids in the level's data: on the maps whose data has no ids, paired by position, once), the meteors on
-- the ground, and the heroes of the level {n, x, y, has a meteor, is an AI, alive} (n: 0 the player, the AIs their
-- index). Made once a tick per level.
local goal_cache = {}

-- the other human players of the game that have a hero: {{player id, escaper}} (host: the host's player id; escs: {[escaper] = true},
-- the heroes already known)
local function other_humans(host, escs)
    local out = {}
    pcall(function()
        local escapers = MEC_core.getEscapers()
        local user = rawget(_G, "MAP_CONTROL_USER")
        for pid = 0, bj_MAX_PLAYERS - 1 do
            if pid ~= host and user ~= nil and GetPlayerController(Player(pid)) == user
                    and GetPlayerSlotState(Player(pid)) == PLAYER_SLOT_STATE_PLAYING then
                local e = escapers:get(pid)
                if e and e:getHero() and not escs[e] then out[#out + 1] = {pid, e} end
            end
        end
    end)
    return out
end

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
                    local x, y = m.x or GetUnitX(u), m.y or GetUnitY(u)      -- (where the level puts it: a meteor may have moved it since)
                    local best, bd = nil, 60.0
                    for _, b in ipairs(gl.home or {}) do
                        local d = math.sqrt((b.x - x) * (b.x - x) + (b.y - y) * (b.y - y))
                        if d <= bd then best, bd = b.id, d end
                    end
                    if best then gl.alias[id] = best end
                end
                id = gl.alias[id]
            end
            if id and not seen[id] and u and IsUnitAliveBJ(u) then
                seen[id] = true
                alive[#alive + 1] = id
                gl:place(id, GetUnitX(u), GetUnitY(u), ticks * 0.01)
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
    local escs = {}
    if me and me:getHero() then
        escs[me] = true
        local lv = MEC_core.getLevels():getCurrentLevel(me)
        if lv and lv.id == L.id then
            team[#team + 1] = {0, hero_x(me), hero_y(me), held(me), false, me:isAlive()}
        end
    end
    -- (the other human players carry meteors too)
    for _, o in ipairs(other_humans(me and me:getId() or -1, escs)) do
        local lv = MEC_core.getLevels():getCurrentLevel(o[2])
        if lv and lv.id == L.id then
            team[#team + 1] = {100 + o[1], hero_x(o[2]), hero_y(o[2]), held(o[2]), false, o[2]:isAlive()}
        end
    end
    for _, h in ipairs(heroes) do
        if h.index >= 1 then
            local esc = heroEscaper(h)
            if esc and esc:getHero() then
                local lv = MEC_core.getLevels():getCurrentLevel(esc)
                if lv and lv.id == L.id then
                    team[#team + 1] = {h.index, hero_x(esc), hero_y(esc), held(esc), true, esc:isAlive()}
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

-- heroes: commands.lua's heroes (index 0: the player's); heroEscaper(h); me: the player's escaper; currentLevel(esc)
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
            team[#team + 1] = {h.index, hero_x(esc), hero_y(esc), hero_facing(esc), esc:isSliding(),
                               esc:isAlive(), lv and lv.id or -1, held(esc), piloted(h.index),
                               profiles and profiles[h.index] or "best"}
        end
    end
    -- the other human players: followed, rescued, kept at a distance
    for _, o in ipairs(other_humans(ctl.host, escs)) do
        local e = o[2]
        local lv = currentLevel(e)
        team[#team + 1] = {100 + o[1], hero_x(e), hero_y(e), hero_facing(e), e:isSliding(),
                           e:isAlive(), lv and lv.id or -1, held(e), false, nil}
    end
    return team
end

-- how far the hero of AI k is from another one, along the level's course (in a straight line where it is not known)
function SAI.way_between(k, a, b)
    local ax, ay, bx, by = hero_x(a), hero_y(a), hero_x(b), hero_y(b)
    local straight = math.sqrt((ax - bx) * (ax - bx) + (ay - by) * (ay - by))
    local p = pilots[k]
    local L = p and p.L
    if L and L.goal and not L.loop and p.level == L.id then
        local da, db = SAI.dist_here(L.goal, ax, ay), SAI.dist_here(L.goal, bx, by)
        if da < math.huge and db < math.huge then return math.max(straight, math.abs(da - db)) end
    end
    return straight
end

local function n_levels()
    if SAI.N_LEVELS then return SAI.N_LEVELS end
    local n = 0
    for id in pairs((SAI.DATA and SAI.DATA.levels) or {}) do if id + 1 > n then n = id + 1 end end
    SAI.N_LEVELS = n
    return n
end

-- ctl (commands.lua's): {mode ("coop" / "versus"), demo (the host's hero played too), skill ({[AI] = 1 to 5}), follow and save
-- ({[AI] = player id}: whom it follows, whom it goes to rescue first), host (the host's player id)}
-- -sai trace: the last 60 steps of the engine written to a file at every step (Documents\Warcraft III\CustomMapData\slide_ai\
-- trace.txt), so that after a freeze its last line tells where the game stopped. Slow: for a diagnosis only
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

-- the team and the context of the support (support.lua), for the AIs that decide on this tick
function parts.context_of(heroes, heroEscaper, currentLevel, piloted, profiles, ctl)
    local ctx = {mode = ctl.mode, demo = ctl.demo, follow = ctl.follow or {}, save = ctl.save or {}, host_pid = ctl.host,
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
    return ctx
end

function SAI.engine_tick(heroes, heroEscaper, me, currentLevel, ticks, profiles, ctl)
    if SAI.TRACE then trace("tick " .. ticks .. " begin") end
    ctl = ctl or {mode = "coop"}
    local function piloted(index) return index >= 1 or (index == 0 and ctl.demo) end
    -- (each AI on its own ticks: their checks never fall on the same tick, and the background jobs of those alive take turns)
    local n_ai, turn, played = 0, {}, {}
    for _, h in ipairs(heroes) do
        local e = piloted(h.index) and heroEscaper(h)
        if e then played[h.index] = true end
        if e and e:getHero() and e:isAlive() then turn[h.index], n_ai = n_ai, n_ai + 1 end
    end
    for i in pairs(pilots) do if not played[i] then pilots[i] = nil end end       -- (taken away: its level is not kept for it)
    -- (made when an AI decides on this tick)
    local ctx, partner = nil, nil
    for _, h in ipairs(heroes) do
        if piloted(h.index) then
            local observe = ticks % 3 == 0         -- (the level's tracker is shared: the first AI on it looks)
            -- (9 ticks after its last decision, 3 when the way out of a danger is being worked out: planner.lua; the first
            -- one, or after a wait, on the AI's own ticks)
            local due = pilots[h.index] and pilots[h.index].decide_at
            local decide
            if due then decide = ticks >= due else decide = (ticks + 4 * (h.index - 1)) % 9 == 0 end
            local background = ticks % math.max(n_ai, 1) == turn[h.index]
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
                local c0 = perf.shown and clock and clock()
                if SAI.TRACE then
                    trace("AI " .. h.index .. " level " .. tostring(lid) .. " (engine: " .. tostring(p.level) .. "), alive "
                        .. tostring(esc:isAlive()))
                end
                if p.level ~= lid and esc:isAlive() then
                    if not p:enter_level(lid, ticks) then
                        p.tracker, p.planner = nil, nil          -- (the level is being prepared: the AI waits)
                        perf.builds = perf.builds + 0.01
                        if SAI.NOT_COVERED and SAI.NOT_COVERED[lid] and not perf.told[lid] then
                            perf.told[lid] = true
                            show(string.format("the AIs cannot play level %d yet: they wait.", lid))
                        end
                    end
                end
                local t = (ticks - (p.epoch or 0)) * 0.01
                -- (diagnosis, with -sai: a line for each death of an AI)
                local alive = esc:isAlive()
                if p.alive_seen and not alive and perf.shown then
                    show(string.format("AI %d (%s) died: level %d, %.1f s in it, at (%d, %d), %s, last decision: %s%s",
                        h.index, profiles and profiles[h.index] or "?", lid, t, math.floor(hero_x(esc)),
                        math.floor(hero_y(esc)), esc:isSliding() and "sliding" or "on foot",
                        p.planner and p.planner.last_kind or "none",
                        p.waiting and " (waiting for the player)" or "")
                        .. (p.speed_seen and string.format("; slide speed forced to %.0f", p.speed_seen) or ""))
                end
                p.alive_seen = alive
                if p.tracker and esc:isAlive() then
                    if SAI.TRACE then trace("AI " .. h.index .. " background") end
                    p:tick(background, decide)
                end
                if observe and p.tracker and p.tracker.seen_at ~= t then
                    -- (for all the AIs of the level at once)
                    local xy = {}
                    for _, h2 in ipairs(heroes) do
                        local e2 = piloted(h2.index) and heroEscaper(h2)
                        local l2 = e2 and e2:getHero() and currentLevel(e2)
                        if l2 and l2.id == lid then xy[#xy + 1], xy[#xy + 2] = hero_x(e2), hero_y(e2) end
                    end
                    if SAI.TRACE then trace("AI " .. h.index .. " observe") end
                    p:observe(t, parts.world_of(lv, p.L, p.tracker, ticks, p.epoch or 0, xy))
                end
                if not p.tracker or not esc:isAlive() then p.decide_at = nil end
                if decide and p.tracker then
                    local hero = {x = hero_x(esc), y = hero_y(esc), facing = hero_facing(esc),
                                  remaining = esc:getRemainingDegreesToTurn() or 0.0,
                                  turn_rate = esc:getSlideCurrentTurnPerPeriod() or 0.0, sliding = esc:isSliding(),
                                  alive = esc:isAlive(), level = lid, walk_angle = h.lastWalkAngle,
                                  profile = profiles and profiles[h.index] or "best",
                                  skill = ctl.skill and ctl.skill[h.index] or 5}
                    -- (a meteor level: the monsters to bring down, the meteors, the team)
                    if (p.goals or p.switches) and p.L then
                        local okw, wv = pcall(goal_world, lv, p.L, p.goals or p.switches, ticks, heroes, heroEscaper, me)
                        if okw then hero.world = wv end
                        pcall(function() hero.has_meteor = SAI.ctl and SAI.ctl.heldMeteor(esc:getHero()) ~= nil end)
                    end
                    -- (just revived by a circle, and protected for it: engine.lua's revival)
                    if esc.isCoopInvul then
                        local okg, guarded = pcall(function() return esc:isCoopInvul() end)
                        if okg then hero.guarded = guarded and true or false end
                    end
                    -- (a slide speed / rotation a command of MEC forces on this hero: -se, -ss)
                    pcall(function()
                        hero.speed_cmd = esc.slideSpeedCmd
                        hero.rotation_cmd = esc.rotationSpeedAbsolute and esc.rotationSpeed or nil
                    end)
                    -- (the lane carrying it: the start of its entry; its flight: MEC's slide)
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
                    if not ctx then
                        ctx = parts.context_of(heroes, heroEscaper, currentLevel, piloted, profiles, ctl)
                        if me and me:getHero() then
                            local ml = currentLevel(me)
                            partner = {x = hero_x(me), y = hero_y(me), alive = me:isAlive(), level = ml and ml.id or -1,
                                       facing = hero_facing(me), sliding = me:isSliding()}
                        end
                    end
                    hero.ctx = ctx
                    if SAI.TRACE then trace("AI " .. h.index .. " decision") end
                    local r = p:step(t, hero, h.index ~= 0 and partner or nil)
                    local at = ticks + 9
                    if p.planner and p.planner.danger then
                        at = ticks + SAI.Planner.DANGER_TICKS
                    else
                        -- (never on the tick of another AI: a tick sooner)
                        for i = 1, 3 do
                            for _, h2 in ipairs(heroes) do
                                local p2 = pilots[h2.index]
                                if p2 and p2 ~= p and p2.decide_at == at then at = at - 1 end
                            end
                        end
                    end
                    p.decide_at = at
                    if SAI.TRACE then trace("AI " .. h.index .. " decided " .. tostring(r)) end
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
    if SAI.TRACE then trace("tick " .. ticks .. " end") end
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

-- -sai: shows (or hides) what the engine costs, every 5 s (the test maps only: SAI.DEV)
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

