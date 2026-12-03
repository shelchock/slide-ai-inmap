-- slide_ai in the map: the planner (port of slide_ai_v2/slide_ai/fast_planner.FastPlanner with the settings of variant
-- G6h: 2 scenarios, fewer plans, horizon 16 steps of 0.09 s, a full search every 6 steps and the plan's steps between,
-- each checked first). Needs kernel.lua and mt.lua.
--
-- A plan set is {P = number of plans, H = steps, [i] = action} (flat, row major). Actions: 0..nd-1 a direction, nd STOP
-- (on foot), -1 follow the path, REL + k the path's direction turned by k steps of 22.5 degrees.
-- Random draws go through SAI.rand_int(lo, hi) and SAI.rand() (in the game: GetRandomInt / GetRandomReal, the same on
-- every computer; elsewhere math.random).

SAI = rawget(_G, "SAI") or {}
local huge, floor, abs, min, max, sqrt = math.huge, math.floor, math.abs, math.min, math.max, math.sqrt
local REL, FOLLOW = 100, -1
local function tr(m) if SAI.TRACE and SAI.trace then SAI.trace(m) end end    -- (-sai trace, glue.lua)

SAI.rand_int = SAI.rand_int or function(lo, hi) return math.random(lo, hi) end
SAI.rand = SAI.rand or function() return math.random() end
SAI.rand_choice = SAI.rand_choice or function(list) return list[SAI.rand_int(1, #list)] end

-- (n_random, n_relative_random: 16 and 8 in the Python planner; 0 here since 2026-12-03: the plans drawn at random were
-- chosen 2% / 1% of the time; without them, bench of 42 games: 33 deaths against 39, 8% less work)
SAI.G6H = {
    nd = 16, decision_ticks = 12, horizon = 16, hold_lengths = {2, 6, 22}, n_mutations = 12, n_random = 0,
    n_relative_random = 0, monster_margin = 4.0, wall_margin = 8.0, walk_margin = 56.0, smooth_cost = 6.0,
    clearance_weight = 0.75, clearance_cap = 40.0, end_weight = 0.3, scenarios = {{-0.04, 0.0}, {0.04, 0.03}},
    walk_rate = 1050.0, walk_free = 10.0, chain = true, lattice = true, dither = true, repair = true, walk_stop = true,
    orbits = true, replay = 6,
}

local P_ = {}
P_.__index = P_
SAI.Planner = P_

-- ------------------------------------------------------------------------------------------------------------ plan sets
local function new_set(H)
    return {P = 0, H = H}
end

local function add_row(set, row)                 -- row: table of H actions (1-based)
    local base = set.P * set.H
    for k = 1, set.H do set[base + k] = row[k] end
    set.P = set.P + 1
end

local function row_of(set, p)                     -- p: 1-based
    local r, base = {}, (p - 1) * set.H
    for k = 1, set.H do r[k] = set[base + k] end
    return r
end

local function concat(a, b)
    local out = new_set(a.H)
    for i = 1, a.P * a.H do out[i] = a[i] end
    local n = a.P * a.H
    for i = 1, b.P * b.H do out[n + i] = b[i] end
    out.P = a.P + b.P
    return out
end

local function filled(H, v)
    local r = {}
    for k = 1, H do r[k] = v end
    return r
end

-- ------------------------------------------------------------------------------------------------------------- creation
-- level: the data of the level (see SAI.level_from_* in pilot.lua / the harness): codes (k = 0) and the grown copies
-- safe (wall_margin), walk (walk_margin), narrow (24), wide (48) as strings; cw, ch, pad, ox, oy, res; the kind tables;
-- vmax; reach (per monster, hero radius included) and mon_z.
function SAI.new_planner(level, cfg)
    local self = setmetatable({}, P_)
    cfg = cfg or SAI.G6H
    self.cfg, self.lv = cfg, level
    self.nd, self.H = cfg.nd, cfg.horizon
    self.step_time = cfg.decision_ticks * SAI.SLIDE_PERIOD
    self.margin = cfg.monster_margin
    local H, nd = self.H, self.nd
    -- base plans: hold a for k, then follow the path; and (walk_stop) stand for k, then follow
    local base = new_set(H)
    for a = 0, nd - 1 do
        for _, k in ipairs(cfg.hold_lengths) do
            local r = filled(H, FOLLOW)
            for j = 1, min(k, H) do r[j] = a end
            add_row(base, r)
        end
    end
    if cfg.walk_stop then
        for _, k in ipairs({2, 4, 8, 14, 22}) do
            local r = filled(H, FOLLOW)
            for j = 1, min(k, H) do r[j] = nd end
            add_row(base, r)
        end
        self.go_stop = new_set(H)
        for _, k in ipairs({1, 2, 3, 4, 5, 6, 8, 10, 12, 14, 16, 18, 20}) do
            local r = filled(H, nd)
            for j = 1, min(k, H) do r[j] = FOLLOW end
            add_row(self.go_stop, r)
        end
        self.dir_stop = new_set(H)
        for d = 0, nd - 1 do
            for _, k in ipairs({1, 2, 3, 5}) do
                local r = filled(H, nd)
                for j = 1, min(k, H) do r[j] = d end
                add_row(self.dir_stop, r)
            end
        end
        self.forced = new_set(H)
        for d = 0, nd - 1 do
            for _, out in ipairs({1, 2, 4}) do
                for _, bk in ipairs({0, out}) do
                    local r = filled(H, nd)
                    for j = 1, min(out, H) do r[j] = d end
                    for j = out + 1, min(out + bk, H) do r[j] = (d + nd // 2) % nd end
                    add_row(self.forced, r)
                end
            end
        end
    end
    self.base = base
    -- the lattice (path-relative plans)
    if cfg.lattice then
        local lat = new_set(H)
        for _, o1 in ipairs(cfg.lattice_small and {-2, -1, 1, 2} or {-3, -2, -1, 1, 2, 3}) do
            for _, k1 in ipairs({3, 5}) do
                for _, ok in ipairs({{0, 0}, {-o1, k1}, {-o1, 2 * k1}}) do
                    local r = filled(H, FOLLOW)
                    for j = 1, min(k1, H) do r[j] = REL + o1 % nd end
                    if ok[2] > 0 then
                        for j = k1 + 1, min(k1 + ok[2], H) do r[j] = REL + ok[1] % nd end
                    end
                    add_row(lat, r)
                end
            end
        end
        for o = 1, (cfg.lattice_small and 2 or 4) do
            for _, k in ipairs({2, 4, 6}) do
                for _, sign in ipairs({1, -1}) do
                    local r = {}
                    for j = 0, H - 1 do
                        r[j + 1] = REL + (sign * o * (((j // k) % 2 == 0) and 1 or -1)) % nd
                    end
                    add_row(lat, r)
                end
            end
        end
        self.lattice = lat
    end
    if cfg.dither then
        local dit = new_set(H)
        for d = 0, nd - 1 do
            for _, pat in ipairs({"0001", "0101", "0111"}) do
                for _, hold in ipairs({8, 22}) do
                    local r = filled(H, FOLLOW)
                    for j = 0, min(hold, H) - 1 do
                        local c = string.sub(pat, j % 4 + 1, j % 4 + 1)
                        r[j + 1] = (c == "0") and d or (d + 1) % nd
                    end
                    add_row(dit, r)
                end
            end
        end
        self.dither = dit
    end
    self.prev_plan, self.prev_t = nil, nil
    self.stopped, self.stop_block, self.stop_anchor = 0, 0, nil
    self.used_margin = false
    self.walk_narrow = false
    self.pace, self.mates, self.stay_bonus, self.forbid = nil, nil, 0.0, nil
    self.goal, self.next = nil, nil
    return self
end

-- goal: {dist, pdir, dw, dh, gox, goy, cell, endr}; nxt: the same for the next goal, "survive" (after the finish the plan
-- has only to stay alive), or nil
function P_:set_goal(goal, nxt)
    if goal ~= self.goal then
        self.goal = goal
        self.prev_plan, self.prev_t = nil, nil
        if not P_.KEEP_ON_GOAL then
            self.rp = nil
        end
        -- (KEEP_ON_GOAL: the plan in progress is kept: a safe way to go for its steps while the search for the new goal
        -- runs; it used to be dropped here, and every death of the player made a quick decision towards the body)
    end
    if nxt == "survive" then
        if not (self.next and self.next.survive) then
            local flat, dirs = {}, {}
            for i = 1, goal.dw * goal.dh do
                flat[i] = 0.0
                dirs[2 * i - 1], dirs[2 * i] = 0.0, 0.0
            end
            self.next = {dist = flat, pdir = dirs, dw = goal.dw, dh = goal.dh, endr = {1e18, 1e18, -1e18, -1e18},
                         survive = true}
        end
    else
        self.next = nxt
    end
end

function P_:reset()
    self.prev_plan, self.prev_t = nil, nil
    self.rp = nil
end

-- ------------------------------------------------------------------------------------------------------------ candidates
function P_:candidates(t)
    local H, nd, cfg = self.H, self.nd, self.cfg
    local out = concat(self.base, new_set(H))
    local warm
    if self.prev_plan ~= nil and self.prev_t ~= nil then
        local shift = max(1, floor((t - self.prev_t) / self.step_time + 0.5))
        warm = filled(H, FOLLOW)
        if shift < H then
            for j = 1, H - shift do warm[j] = self.prev_plan[j + shift] end
        end
    else
        warm = row_of(self.base, SAI.rand_int(1, self.base.P))
    end
    add_row(out, warm)
    local any = SAI.rand_int(0, nd - 1)
    local resolved = {}
    for j = 1, H do resolved[j] = warm[j] >= 0 and warm[j] or any end
    local deltas = {-2, -1, 1, 2}
    for _ = 1, cfg.n_mutations do
        local r = {}
        for j = 1, H do r[j] = warm[j] end
        local p = SAI.rand_int(0, H - 1)
        local L = SAI.rand_int(1, 7)
        local b = resolved[p + 1]
        local v
        if SAI.rand() < 0.6 then
            v = (b + SAI.rand_choice(deltas)) % nd
        else
            v = SAI.rand_int(0, nd - 1)
        end
        for j = p + 1, min(p + L, H) do r[j] = v end
        add_row(out, r)
    end
    for _ = 1, cfg.n_random do
        local r = filled(H, FOLLOW)
        local pos = 0
        for _ = 1, SAI.rand_int(2, 3) do
            local L = SAI.rand_int(1, 9)
            local v = SAI.rand_int(0, nd - 1)
            for j = pos + 1, min(pos + L, H) do r[j] = v end
            pos = pos + L
            if pos >= H then break end
        end
        if SAI.rand() < 0.5 and pos < H then
            local v = SAI.rand_int(0, nd - 1)
            for j = pos + 1, H do r[j] = v end
        end
        add_row(out, r)
    end
    return out
end

local ORBITS = {{1, 1}, {2, 1}, {1, 2}, {3, 2}}

function P_:orbit_plans(env)
    local H, nd = self.H, self.nd
    local d0 = SAI.rint((env.facing % 360.0) / (360.0 / nd)) % nd
    local out = new_set(H)
    for _, o in ipairs(ORBITS) do
        for _, side in ipairs({1, -1}) do
            local r = {}
            for k = 1, H do r[k] = (d0 + side * o[1] * (k // o[2])) % nd end
            add_row(out, r)
        end
    end
    return out
end

function P_:relative_plans()
    local H, nd = self.H, self.nd
    local out = concat(self.lattice, new_set(H))
    for _ = 1, self.cfg.n_relative_random do
        local r = filled(H, FOLLOW)
        local pos = 0
        for _ = 1, SAI.rand_int(2, 5) do
            local L = SAI.rand_int(2, 6)
            local v = REL + SAI.rand_int(-4, 4) % nd
            for j = pos + 1, min(pos + L, H) do r[j] = v end
            pos = pos + L
            if pos >= H then break end
        end
        add_row(out, r)
    end
    return out
end

-- -------------------------------------------------------------------------------------------------------------- scores
local function held_heading(seq, H, nd)
    local out = {}
    for j = 1, H do
        local v = seq[j]
        if v == nd then v = -1 end
        if v < 0 and j > 1 then v = out[j - 1] end
        out[j] = v
    end
    return out
end

function P_:scores(env, R, plans, chained)
    local H, nd, cfg = plans.H, self.nd, self.cfg
    -- (foresight, -ai skill: a weak AI does not see the deaths beyond its first steps)
    local sight = H
    if self.foresight then sight = min(H, max(1, floor(self.foresight))) end
    local ex = R.executed
    local sc = {}
    local paced = self.pace ~= nil and env.best_dist < huge
    local smooth = cfg.smooth_cost
    if paced then smooth = cfg.smooth_cost * 0.5 end
    local nm = self.mates and #self.mates // 4 or 0
    for p = 1, plans.P do
        local best = R.best[p]
        local progress = best < huge and -best or -1e9
        if env.best_dist < huge then progress = progress + env.best_dist end
        if cfg.end_weight > 0.0 and not env.sliding then
            local e = R.endd[p]
            local away = (e < huge and best < huge) and max(e - best, 0.0) or 0.0
            progress = progress - cfg.end_weight * away
        end
        if paced then progress = -2.0 * R.dev[p] end
        if cfg.smooth_cost > 0 then
            local seq, base = {}, (p - 1) * H
            local off = 0
            if self.last_dir ~= nil then
                seq[1] = self.last_dir
                off = 1
            end
            for k = 1, H do seq[k + off] = ex[base + k] end
            local n = H + off
            local hh = held_heading(seq, n, nd)
            local total = 0
            for j = 2, n do
                local a, b = hh[j], hh[j - 1]
                local st = 0
                if a >= 0 and b >= 0 then
                    st = abs(a - b)
                    st = min(st, nd - st)
                end
                if j == 2 and self.last_dir ~= nil then st = st * 2 end
                total = total + st
            end
            progress = progress - smooth * total
        end
        local arrived
        if paced then
            arrived = progress
        elseif chained then
            arrived = 2e5 - (R.best2[p] < huge and R.best2[p] or 1e5)
        else
            arrived = 1e5 - R.won[p]
        end
        if nm > 0 then
            local crowd = 1.0 * max(120.0 - R.mate[p], 0.0)
            progress, arrived = progress - crowd, arrived - crowd
        end
        if cfg.clearance_weight > 0 then
            local bonus = cfg.clearance_weight * min(R.clear[p], cfg.clearance_cap)
            progress, arrived = progress + bonus, arrived + bonus
        end
        if self.stay_bonus > 0.0 then
            local still, base = 0, (p - 1) * H
            for k = 1, H do if ex[base + k] == nd then still = still + 1 end end
            local b = self.stay_bonus * still / H
            progress, arrived = progress + b, arrived + b
        end
        if R.death[p] <= sight then
            sc[p] = -1e7 + R.death[p] * 1e4
        elseif R.won[p] <= H then
            sc[p] = arrived
        else
            sc[p] = progress
        end
    end
    return sc
end

-- -------------------------------------------------------------------------------------------------------------- the run
-- env: x, y, facing, remaining, turn_rate, sliding, walk_angle (nan: none), slide_move, max_turn, inertia, walk_speed,
-- t, next_check, check_x, check_y, best_dist, walk_wait, freeze, invul, switch_left; the patrols (n, a, d: flat x, y;
-- travel, pause, cycle, phase), the straight-line monsters (lin: nil or n, p0, v, t0, t1, reach)
-- (env, besides: fly, speed_z, last_z, old_dz, zpair (relief); ss, ss_align (the lane carrying the hero, -1: none);
-- pcool (a portal's cooldown); the world's: switched_off {[k] = t: patrol k left out until t}, portals_off {[q] = t},
-- portal_phase {[monster id] = phase}, portal_lag, pad_free {pad -> time}, pad_track(times) -> {[pad] = {xs, ys}})
function P_:hero_vector(env)
    return {env.x, env.y, env.facing, env.remaining, env.turn_rate, env.sliding and 1.0 or 0.0, env.walk_angle,
            env.slide_move, env.max_turn, env.inertia, env.walk_speed, env.t, env.next_check, env.check_x, env.check_y,
            env.best_dist, env.fly or 0.0, env.speed_z or 0.0, env.last_z or 0.0, env.old_dz or 0.0, env.zpair or 0,
            env.walk_wait or 0.0, env.freeze or 0.0, env.invul or 0.0, env.ss or -1, env.ss_align and 1.0 or 0.0,
            max(env.pcool or 0.0, 0.0), env.switch_left or 0.0}
end

local EMPTY = {}

-- the times of the contact checks over n_ticks (and the last tick's): fast_planner._pad_rows / _portal_ends
local function check_times(env, n_ticks)
    local times = {}
    local t, nc = env.t, env.next_check
    for _ = 1, n_ticks do
        t = t + SAI.SLIDE_PERIOD
        if t >= nc then
            nc = nc + SAI.CHECK_PERIOD
            times[#times + 1] = t
        end
    end
    times[#times + 1] = t
    return times
end

-- portals.PortalMovers.position: a patrolling monster carrying a portal's end, at time t
local function mover_at(row, t, ph)
    local x1, y1, x2, y2, sp = row[3], row[4], row[5], row[6], row[7]
    local L = sqrt((x2 - x1) ^ 2 + (y2 - y1) ^ 2)
    local T = L / sp
    local u = (t + ph) % (2.0 * T)
    local s = (u < T and u or 2.0 * T - u) / T
    return x1 + s * (x2 - x1), y1 + s * (y2 - y1)
end
SAI.portal_mover_at = mover_at

-- calm: no monster (patrol, line, ghost) can come within reach of the hero over the horizon, no lane near: the
-- searches made less often (CALM_START); the plan played still checked at every step
function P_:calm(env)
    local H = self.H
    local R = H * self.step_time * max(self.lv.vmax or 0.0, 650.0) + 200.0
    local sl = self.lv.slides
    if sl and sl.n > 0 then
        if (env.ss or -1) >= 0 then return false end
        for q = 0, (sl.nbe or 0) - 1 do
            local b = 5 * q
            if sl.ent[b + 1] - R <= env.x and env.x <= sl.ent[b + 3] + R and sl.ent[b + 2] - R <= env.y
                    and env.y <= sl.ent[b + 4] + R then return false end
        end
    end
    local sel = self:monsters(env, self.margin, R)
    if #sel.travel > 0 then return false end
    local lin = env.lin
    if lin and lin.n > 0 then
        local t0, t1 = env.t, env.t + H * self.step_time
        for i = 1, lin.n do
            local a0, a1 = max(t0, lin.t0[i]), min(t1, lin.t1[i])
            if a0 <= a1 then
                local ax = lin.p0[2 * i - 1] + lin.v[2 * i - 1] * (a0 - lin.t0[i])
                local ay = lin.p0[2 * i] + lin.v[2 * i] * (a0 - lin.t0[i])
                local dx, dy = lin.v[2 * i - 1] * (a1 - a0), lin.v[2 * i] * (a1 - a0)
                local l2 = dx * dx + dy * dy
                local u = 0.0
                if l2 > 0 then u = min(max(((env.x - ax) * dx + (env.y - ay) * dy) / l2, 0.0), 1.0) end
                local qx, qy = ax + u * dx - env.x, ay + u * dy - env.y
                if qx * qx + qy * qy <= (R + lin.reach[i]) ^ 2 then return false end
            end
        end
    end
    return true
end

function P_:monsters(env, margin, R)
    local pt, lv = env.patrols, self.lv
    local sel = {a = {}, d = {}, travel = {}, pause = {}, cycle = {}, phase = {}, reach = {}, z = {}}
    local n = 0
    local x, y = env.x, env.y
    -- (fast_planner._with_lanes: all the monsters of a lane the hero may enter or is in, whatever their distance; the
    -- tracking's ghosts, after the real patrols (pt.nreal), are taken by distance only)
    local lanes = {}
    local sl = lv.slides
    if sl and sl.n > 0 then
        for k = 0, sl.n - 1 do
            local b = 4 * k
            if sl.box[b + 1] - R <= x and x <= sl.box[b + 3] + R and sl.box[b + 2] - R <= y and y <= sl.box[b + 4] + R then
                lanes[#lanes + 1] = b
            end
        end
    end
    local nreal = pt.nreal or pt.n
    local off = env.switched_off
    for i = 1, pt.n do
        local ax, ay = pt.a[2 * i - 1], pt.a[2 * i]
        local bx, by = ax + pt.d[2 * i - 1], ay + pt.d[2 * i]
        local r = (pt.reach and pt.reach[i] or lv.reach[i]) + margin
        local lox, hix = min(ax, bx) - r, max(ax, bx) + r
        local loy, hiy = min(ay, by) - r, max(ay, by) + r
        local take = x >= lox - R and x <= hix + R and y >= loy - R and y <= hiy + R
        if not take and i <= nreal then
            for _, b in ipairs(lanes) do
                if hix >= sl.box[b + 1] and lox <= sl.box[b + 3] and hiy >= sl.box[b + 2] and loy <= sl.box[b + 4] then
                    take = true
                    break
                end
            end
        end
        -- (a block of a switch that is on: out of the patrols until the switch ends: _run's `back`)
        if take and off and i <= nreal and off[i] and off[i] > env.t then take = false end
        if take then
            n = n + 1
            sel.a[2 * n - 1], sel.a[2 * n] = ax, ay
            sel.d[2 * n - 1], sel.d[2 * n] = pt.d[2 * i - 1], pt.d[2 * i]
            sel.travel[n], sel.pause[n], sel.cycle[n], sel.phase[n] = pt.travel[i], pt.pause[i], pt.cycle[i], pt.phase[i]
            sel.reach[n], sel.z[n] = r, (pt.z and pt.z[i]) or (lv.mon_z and lv.mon_z[i]) or 0.0
        end
    end
    return sel
end

-- the kernel's inputs of the level's features for this state (FastPlanner.__init__ / _pad_rows / _portal_ends / _run):
-- lv.relief {z, zw, zh, ox, oy, g, turn_air}; lv.pads {n, x, y, r, j}; lv.portals {n, ax, ay, bx, by, one, r, frz};
-- lv.pmovers {rows: {q, end, x1, y1, x2, y2, speed, id}}
local NONE_PAD = {0.0}
function P_:features(env, n_ticks)
    local lv = self.lv
    local f = {use_relief = false, zgrid = NONE_PAD, zw = 1, zh = 1, zox = 0.0, zoy = 0.0, zg = 0.0, turn_air = false,
               nq = 0, npr = 1, np = 0, npm = 1}
    local rl = lv.relief
    if rl then
        f.use_relief, f.zgrid, f.zw, f.zh, f.zox, f.zoy, f.zg, f.turn_air = true, rl.z, rl.zw, rl.zh, rl.ox, rl.oy, rl.g,
            rl.turn_air
    end
    local pads = lv.pads
    if pads and pads.n > 0 then
        local nq = pads.n
        f.nq, f.pad_r, f.pad_j = nq, pads.r, pads.j
        local free = env.pad_free
        f.pad_free = {}
        for q = 1, nq do f.pad_free[q] = (free and free[q]) or -1e18 end
        local moving = nil
        if env.pad_track then
            local times = check_times(env, n_ticks)
            moving = env.pad_track(times)
            if moving and next(moving) ~= nil then
                local C = #times
                local X, Y = {}, {}
                for c = 0, C - 1 do
                    for q = 1, nq do
                        local m = moving[q]
                        X[c * nq + q] = m and m[1][c + 1] or pads.x[q]
                        Y[c * nq + q] = m and m[2][c + 1] or pads.y[q]
                    end
                end
                f.npr, f.pad_x, f.pad_y = C, X, Y
            else
                moving = nil
            end
        end
        if not moving then
            f.npr, f.pad_x, f.pad_y = 1, pads.x, pads.y
        end
    end
    local po = lv.portals
    if po and po.n > 0 then
        local n = po.n
        f.np, f.p_one, f.p_frz = n, po.one, po.frz
        local lag = env.portal_lag or 0.0
        if lag > 0.0 then
            -- (the player's hero played by the companion: its teleports come later; fast_planner._run)
            f.p_r = {}
            for q = 1, n do f.p_r[q] = max(po.r[q] - lag, 1.0) end
        else
            f.p_r = po.r
        end
        f.p_off = {}
        for q = 1, n do f.p_off[q] = -1e18 end
        if env.portals_off then
            for q, t in pairs(env.portals_off) do
                if q >= 1 and q <= n then f.p_off[q] = t end
            end
        end
        local rows = lv.pmovers and lv.pmovers.rows
        local phases = env.portal_phase
        if rows and #rows > 0 and phases and next(phases) ~= nil then
            local times = check_times(env, n_ticks)
            local C = #times
            local out = {{}, {}, {}, {}}
            local src = {po.ax, po.ay, po.bx, po.by}
            for c = 0, C - 1 do
                for q = 1, n do
                    for k = 1, 4 do out[k][c * n + q] = src[k][q] end
                end
            end
            for _, row in ipairs(rows) do
                local ph = phases[row[8]]
                local q, e = row[1] + 1, row[2]
                if ph ~= nil and abs(po.ax[q]) < 1e8 then
                    for c = 0, C - 1 do
                        local x, y = mover_at(row, times[c + 1], ph)
                        out[2 * e + 1][c * n + q], out[2 * e + 2][c * n + q] = x, y
                    end
                end
            end
            f.npm, f.pm_ax, f.pm_ay, f.pm_bx, f.pm_by = C, out[1], out[2], out[3], out[4]
        else
            f.npm, f.pm_ax, f.pm_ay, f.pm_bx, f.pm_by = 1, po.ax, po.ay, po.bx, po.by
        end
        -- (the portals out of reach over the whole plan are left out: those near the hero, then those near where a portal
        -- kept lands, until none is added; the same results, much less work on a level of many portals)
        if not (lv.slides and lv.slides.n > 0) then
            local R = self.H * self.step_time * max(lv.vmax, 650.0) + 200.0
            local n, C = f.np, f.npm
            local keep, pts = {}, {{env.x, env.y}}
            local grown = true
            while grown do
                grown = false
                for q = 1, n do
                    if not keep[q] then
                        local hit = false
                        for c = 0, C - 1 do
                            local o = c * n + q
                            local ends = {{f.pm_ax[o], f.pm_ay[o]}}
                            if f.p_one[q] < 0.5 then ends[2] = {f.pm_bx[o], f.pm_by[o]} end
                            for _, e in ipairs(ends) do
                                for _, p in ipairs(pts) do
                                    if (e[1] - p[1]) ^ 2 + (e[2] - p[2]) ^ 2 <= (R + f.p_r[q]) ^ 2 then hit = true break end
                                end
                                if hit then break end
                            end
                            if hit then break end
                        end
                        if hit then
                            keep[q] = true
                            grown = true
                            for c = 0, C - 1 do
                                local o = c * n + q
                                pts[#pts + 1] = {f.pm_ax[o], f.pm_ay[o]}
                                pts[#pts + 1] = {f.pm_bx[o], f.pm_by[o]}
                            end
                        end
                    end
                end
            end
            local idx = {}
            for q = 1, n do if keep[q] then idx[#idx + 1] = q end end
            if #idx < n then
                local m = #idx
                local g = {np = m, npm = C, p_one = {}, p_r = {}, p_frz = {}, p_off = {}, pm_ax = {}, pm_ay = {}, pm_bx = {},
                           pm_by = {}}
                for k, q in ipairs(idx) do
                    g.p_one[k], g.p_r[k], g.p_frz[k], g.p_off[k] = f.p_one[q], f.p_r[q], f.p_frz[q], f.p_off[q]
                    for c = 0, C - 1 do
                        g.pm_ax[c * m + k], g.pm_ay[c * m + k] = f.pm_ax[c * n + q], f.pm_ay[c * n + q]
                        g.pm_bx[c * m + k], g.pm_by[c * m + k] = f.pm_bx[c * n + q], f.pm_by[c * n + q]
                    end
                end
                for key, v in pairs(g) do f[key] = v end
            end
        end
    end
    return f
end

-- scores and directions played of a plan set; raw: which plans survive to their end in every scenario
function P_:run(env, plans, margin, warm, raw, final)
    local cfg, lv, H = self.cfg, self.lv, plans.H
    -- (the monsters' tables of a smaller margin are those of the planner's margin, the sizes made smaller in the kernel
    -- (r_off): the same results, the tables made once; they cost more than the plans in a quick decision)
    local tmargin = margin
    if P_.SHARE_MT and margin < self.margin then tmargin = self.margin end
    local R0 = H * self.step_time * 650.0 + 100.0 + tmargin
    self.sel_cache = self.sel_cache or setmetatable({}, {__mode = "k"})
    local sc_env = self.sel_cache[env]
    if not sc_env then
        sc_env = {}
        self.sel_cache[env] = sc_env
    end
    local sel = sc_env[tmargin .. "|" .. H]
    if not sel then
        sel = self:monsters(env, tmargin, R0)
        sc_env[tmargin .. "|" .. H] = sel
    end
    local codes = (margin == 0.0) and lv.codes or lv.safe
    local wcodes = (margin == 0.0) and lv.codes or lv.walk
    if self.walk_narrow and margin ~= 0.0 then wcodes = lv.narrow end
    local nxt = cfg.chain and self.next or nil
    local g = self.goal
    local sl = lv.slides
    local ns = sl and sl.n or 0
    -- (no lane the hero can reach within the horizon, nor one it is in: no plan can be taken by one, the steps after the
    -- horizon would never be played; the monsters' table for them is left out: the same results, much less work)
    if ns > 0 and (env.ss or -1) < 0 then
        local R = H * self.step_time * max(lv.vmax, 650.0) + 200.0
        -- (a lane takes the hero only as it enters the lane's entry: an entry within reach)
        local near = false
        for q = 0, (sl.nbe or 0) - 1 do
            local b = 5 * q
            if sl.ent[b + 1] - R <= env.x and env.x <= sl.ent[b + 3] + R and sl.ent[b + 2] - R <= env.y
                    and env.y <= sl.ent[b + 4] + R then
                near = true
                break
            end
        end
        if not near then
            ns = 0
            sl = nil
        end
    end
    local n_ticks = (H + (ns > 0 and SAI.MAX_FORCED_STEPS or 0)) * cfg.decision_ticks
    local vmax = max(lv.vmax, env.slide_move / SAI.SLIDE_PERIOD, env.walk_speed)
    local lin = env.lin or {n = 0, p0 = EMPTY, v = EMPTY, t0 = EMPTY, t1 = EMPTY, reach = {}}
    -- the blocks of a switch that is on come back, still, when it ends (_run: rows added to the movers)
    if env.switched_off then
        local keys = {}
        for k, t in pairs(env.switched_off) do
            if t > env.t and t < huge then keys[#keys + 1] = k end
        end
        if #keys > 0 then
            table.sort(keys)
            local l2 = {n = lin.n, p0 = {}, v = {}, t0 = {}, t1 = {}, reach = {}}
            for i = 1, 2 * lin.n do l2.p0[i], l2.v[i] = lin.p0[i], lin.v[i] end
            for i = 1, lin.n do l2.t0[i], l2.t1[i], l2.reach[i] = lin.t0[i], lin.t1[i], lin.reach[i] end
            for _, k in ipairs(keys) do
                local pt = env.patrols
                local m = l2.n + 1
                l2.n = m
                l2.p0[2 * m - 1], l2.p0[2 * m] = pt.a[2 * k - 1], pt.a[2 * k]
                l2.v[2 * m - 1], l2.v[2 * m] = 0.0, 0.0
                l2.t0[m], l2.t1[m], l2.reach[m] = env.switched_off[k], 1e18, (pt.reach and pt.reach[k] or lv.reach[k])
            end
            lin = l2
        end
    end
    local lreach = {}
    for i = 1, lin.n do lreach[i] = lin.reach[i] + tmargin end
    local hero = self:hero_vector(env)
    -- relief, lanes, jump pads, portals: the kernel's inputs (none on a plain level)
    local feat = self.feat_cache and self.feat_cache[env]
    if not feat then
        feat = self:features(env, n_ticks)
        self.feat_cache = self.feat_cache or setmetatable({}, {__mode = "k"})
        self.feat_cache[env] = feat
    end
    local mates = self.mates or EMPTY
    local worst, executed, alive_all = nil, nil, nil
    -- (the monster tables of a state are kept while it is in use: a check, its spares and a quick decision of the same
    -- step, or the families of plans of a search, share them; same inputs, same tables)
    self.mt_cache = self.mt_cache or setmetatable({}, {__mode = "k"})
    local per_env = self.mt_cache[env]
    if not per_env then
        per_env = {}
        self.mt_cache[env] = per_env
    end
    local scens = self.scenarios or cfg.scenarios
    if final then scens = {scens[1]} end        -- (planner:project: one plan, the first scenario, its end state)
    local n_eval = nil                          -- (the plans the first scenario could simulate within the budget)
    for _, sc in ipairs(scens) do
        local ck = tmargin .. "|" .. sc[1] .. "|" .. H
        local tab = per_env[ck]
        if not tab then
            tab = {SAI.monster_table({
                t0 = env.t, next_check = env.next_check, n_ticks = n_ticks, t_shift = sc[1], hx = env.x, hy = env.y,
                vmax = vmax, slack = cfg.clearance_cap + 40.0, mon_a = sel.a, mon_d = sel.d, mon_travel = sel.travel,
                mon_pause = sel.pause, mon_cycle = sel.cycle, mon_phase = sel.phase, mon_reach = sel.reach,
                mon_z = sel.z, lin_p0 = lin.p0, lin_v = lin.v, lin_t0 = lin.t0, lin_t1 = lin.t1, lin_reach = lreach,
                first_ticks = H * cfg.decision_ticks})}
            per_env[ck] = tab
        end
        local m_start, m_x, m_y, m_r, m_z, l_start, l_x, l_y, l_r = tab[1], tab[2], tab[3], tab[4], tab[5], tab[6],
            tab[7], tab[8], tab[9]
        -- (a decision's work is bounded (DECISION_WORK, shared by its checks, spares and quick decision; each run gets at
        -- least DECISION_MIN): the plans after it are not simulated)
        local cap = self.work_cap
        if self.dec_left then cap = min(cap or huge, max(self.dec_left, P_.DECISION_MIN)) end
        -- (shared by the scenarios: the first gets its share, the others simulate the same plans, no more)
        local limit = nil
        if cap and cap < huge then
            if n_eval then
                cap, limit = nil, n_eval
            else
                cap = cap / #scens
            end
        end
        local R = SAI.simulate({
            plans = plans, P = plans.P, H = H, hero = hero, codes = codes, wcodes = wcodes, wide = lv.wide,
            cw = lv.cw, ch = lv.ch, pad = lv.pad, ox = lv.ox, oy = lv.oy, res = lv.res,
            kind_t = lv.kind_t, move_t = self.move_t or lv.move_t, turn_t = self.turn_t or lv.turn_t,
            inertia_t = lv.inertia_t, walk_t = lv.walk_t,
            dist = g.dist, pdir = g.pdir, dw = g.dw, dh = g.dh, gox = g.gox, goy = g.goy, cell = g.cell, endr = g.endr,
            dist2 = nxt and nxt.dist or g.dist, pdir2 = nxt and nxt.pdir or g.pdir, dw2 = nxt and nxt.dw or g.dw,
            dh2 = nxt and nxt.dh or g.dh, end2 = nxt and nxt.endr or g.endr, has_next = nxt ~= nil,
            m_start = m_start, m_x = m_x, m_y = m_y, m_r = m_r, m_z = m_z, l_start = l_start, l_x = l_x, l_y = l_y,
            l_r = l_r, mt_extend = tab[10], decision_ticks = cfg.decision_ticks, nd = self.nd, walk_delay = sc[2],
            clear_cap = cfg.clearance_cap, walk_free = cfg.walk_free, walk_rate = cfg.walk_rate,
            mates = mates, nmates = #mates // 4, mate_time = 1.0,
            pace_step = self.pace and max(self.pace, 0.0) / H or -1.0, yield_every = self.yield_every,
            use_relief = feat.use_relief, zgrid = feat.zgrid, zw = feat.zw, zh = feat.zh, zox = feat.zox, zoy = feat.zoy,
            zg = feat.zg, turn_air = feat.turn_air,
            ns = ns, s_ang = sl and sl.ang, s_mv = sl and sl.mv, s_cta = sl and sl.cta, s_box = sl and sl.box,
            nbe = sl and sl.nbe or 0, s_ent = sl and sl.ent, nbx = sl and sl.nbx or 0, s_ext = sl and sl.ext,
            nq = feat.nq, npr = feat.npr, pad_x = feat.pad_x, pad_y = feat.pad_y, pad_r = feat.pad_r,
            pad_j = feat.pad_j, pad_free = feat.pad_free,
            np = feat.np, p_one = feat.p_one, p_r = feat.p_r, p_frz = feat.p_frz, p_off = feat.p_off, npm = feat.npm,
            pm_ax = feat.pm_ax, pm_ay = feat.pm_ay, pm_bx = feat.pm_bx, pm_by = feat.pm_by, final = final,
            max_forced = self.max_forced, r_off = margin - tmargin, work_cap = cap, plan_limit = limit})
        if cap and not n_eval then n_eval = plans.P - (R.capped or 0) end
        self.last_work = (self.last_work or 0) + (R.work or 0)
        if self.dec_left then self.dec_left = self.dec_left - (R.work or 0) end
        if final then return R.final end
        if raw then
            alive_all = alive_all or {}
            for p = 1, plans.P do
                alive_all[p] = (alive_all[p] == nil or alive_all[p]) and R.death[p] > H
            end
        else
            local s = self:scores(env, R, plans, nxt ~= nil)
            for p = 1, plans.P do
                if R.off[p] and R.death[p] > H and not env.sliding and R.won[p] > H then
                    s[p] = s[p] - 400.0
                end
            end
            -- (the least clearance of the first plan over the scenarios: P_:act_async's comfort)
            local c1 = R.clear and R.clear[1] or 0.0
            if worst == nil or c1 < (self.run_clear or huge) then self.run_clear = c1 end
            if worst == nil then
                worst, executed = s, R.executed
            else
                for p = 1, plans.P do
                    if s[p] < worst[p] then worst[p] = s[p] end
                end
            end
        end
    end
    if raw then return alive_all end
    if warm and self.prev_plan ~= nil and plans.P > self.base.P then
        worst[self.base.P + 1] = worst[self.base.P + 1] + 1.0
    end
    return worst, executed
end

local function maxof(s, n)
    local m = -huge
    for p = 1, n do if s[p] > m then m = s[p] end end
    return m
end

function P_:evaluate(env, plans, warm)
    local scores, ex = self:run(env, plans, self.margin, warm)
    if maxof(scores, plans.P) > -1e6 then
        if not env.sliding and self.stay_bonus <= 0.0 and maxof(scores, plans.P) < 60.0 then
            self.walk_narrow = true
            local s2, e2 = self:run(env, plans, self.margin, warm)
            self.walk_narrow = false
            local g = self.goal
            local left = SAI.dist_to_end(env.x, env.y, g.dist, g.dw, g.dh, g.gox, g.goy, g.cell)
            local gain = left < huge and min(60.0, max(8.0, 0.5 * left)) or 60.0
            if maxof(s2, plans.P) > maxof(scores, plans.P) + gain then
                return s2, e2, true
            end
        end
        return scores, ex, true
    end
    scores, ex = self:run(env, plans, 0.0, warm)
    return scores, ex, false
end

-- (scores, executed) of b appended to those of a
local function merge(sa, ea, pa, sb, eb, pb, H)
    local s, e = {}, {}
    for i = 1, pa do s[i] = sa[i] end
    for i = 1, pb do s[pa + i] = sb[i] end
    for i = 1, pa * H do e[i] = ea[i] end
    for i = 1, pb * H do e[pa * H + i] = eb[i] end
    return s, e, pa + pb
end

function P_:free_run(env)
    return self.H * self.step_time * env.slide_move / SAI.SLIDE_PERIOD
end

function P_:repair_plans(scores, ex, n)
    local H, nd = self.H, self.nd
    local dead = {}
    for p = 1, n do
        if scores[p] < -1e6 and scores[p] > -5e7 then
            dead[#dead + 1] = {p = p, step = SAI.rint((scores[p] + 1e7) / 1e4), i = #dead}
        end
    end
    if #dead == 0 then return nil end
    table.sort(dead, function(a, b)
        if a.step ~= b.step then return a.step > b.step end
        return a.i < b.i
    end)
    local out = new_set(H)
    local deltas = {-3, -2, -1, 1, 2, 3}
    for i = 1, min(8, #dead) do
        local p, d = dead[i].p, dead[i].step
        if d >= 2 then
            local base = {}
            for k = 1, H do base[k] = min(ex[(p - 1) * H + k], nd - 1) end
            for _ = 1, 10 do
                local pivot = SAI.rand_int(max(0, d - 7), max(1, d - 1))
                local L = SAI.rand_int(2, 5)
                local r = {}
                for k = 1, H do r[k] = base[k] end
                local v = (base[pivot + 1] + SAI.rand_choice(deltas)) % nd
                for k = pivot + 1, min(pivot + L, H) do r[k] = v end
                if SAI.rand() < 0.5 then
                    for k = pivot + L + 1, H do r[k] = FOLLOW end
                end
                add_row(out, r)
            end
        end
    end
    return out.P > 0 and out or nil
end

-- ---------------------------------------------------------------------------------------------------------- a decision
function P_:action_values(env, last_dir)
    local cfg, H, nd = self.cfg, self.H, self.nd
    self.last_dir = last_dir
    local plans = self:candidates(env.t)
    -- (P_.FAM_STATS: which family the plan chosen comes from, counted)
    local fam = nil
    if P_.FAM_STATS then
        fam = {}
        local function lab(k, name) for _ = 1, k do fam[#fam + 1] = name end end
        lab(self.base.P, "base"); lab(1, "warm"); lab(cfg.n_mutations, "mutation")
        lab(plans.P - #fam, "random")
    end
    if env.sliding and cfg.orbits then
        local o = self:orbit_plans(env)
        plans = concat(plans, o)
        if fam then for _ = 1, o.P do fam[#fam + 1] = "orbit" end end
    end
    if cfg.walk_stop and not env.sliding and not P_.NO_STOP_PLANS then
        plans = concat(concat(plans, self.go_stop), self.dir_stop)
        if fam then
            for _ = 1, self.go_stop.P do fam[#fam + 1] = "go_stop" end
            for _ = 1, self.dir_stop.P do fam[#fam + 1] = "dir_stop" end
        end
    end
    local scores, ex, used = self:evaluate(env, plans, true)
    local n = plans.P
    self.used_margin = used
    local function take(s2, e2, n2, m2, labels)
        if m2 == self.used_margin then
            scores, ex, n = merge(scores, ex, n, s2, e2, n2, H)
            if fam then for q = 1, n2 do fam[#fam + 1] = labels(q) end end
        elseif m2 and not self.used_margin then
            scores, ex, n, self.used_margin = s2, e2, n2, true
            if fam then
                fam = {}
                for q = 1, n2 do fam[q] = labels(q) end
            end
        end
    end
    -- (_wants_relative: on the levels with relief, unless they fly only from their jump pads, the usual plans only)
    if cfg.lattice and (self.pace ~= nil or (env.sliding and (not self.lv.relief or self.lv.jumps_only))) then
        local rel = self:relative_plans()
        local s2, e2, m2 = self:evaluate(env, rel, false)
        take(s2, e2, rel.P, m2, function(q) return q <= self.lattice.P and "lattice" or "relrandom" end)
    end
    local free = self:free_run(env)
    if cfg.dither and env.sliding and self.pace == nil
            and ((not self.used_margin) or maxof(scores, n) < 0.35 * free) then
        local s3, e3, m3 = self:evaluate(env, self.dither, false)
        take(s3, e3, self.dither.P, m3, function() return "dither" end)
    end
    if cfg.repair and env.sliding and self.pace == nil and maxof(scores, n) < 0.35 * free then
        for _ = 1, 2 do
            local rp = self:repair_plans(scores, ex, n)
            if rp == nil then break end
            local s6, e6, m6 = self:evaluate(env, rp, false)
            take(s6, e6, rp.P, m6, function() return "repair" end)
            if not (maxof(scores, n) < 0.35 * free) then break end
        end
    end
    if self.forbid then
        local all_bad = true
        for p = 1, n do
            if not self.forbid[ex[(p - 1) * H + 1]] then all_bad = false break end
        end
        if not all_bad then
            for p = 1, n do
                if self.forbid[ex[(p - 1) * H + 1]] then scores[p] = -1e9 end
            end
        end
    end
    if cfg.walk_stop and (env.sliding or self.stop_block > 0) then
        for p = 1, n do
            if ex[(p - 1) * H + 1] == nd then scores[p] = -1e9 end
        end
    end
    if cfg.walk_stop and self.stop_block > 0 and not env.sliding then
        local s4, e4, m4 = self:evaluate(env, self.forced, false)
        local n4 = self.forced.P
        if self.forbid then
            local all_bad = true
            for p = 1, n4 do
                if not self.forbid[e4[(p - 1) * H + 1]] then all_bad = false break end
            end
            if not all_bad then
                for p = 1, n4 do
                    if self.forbid[e4[(p - 1) * H + 1]] then s4[p] = -1e9 end
                end
            end
        end
        take(s4, e4, n4, m4, function() return "forced" end)
        local sx, sy = env.x, env.y
        if self.stop_anchor then sx, sy = self.stop_anchor[1], self.stop_anchor[2] end
        local step_len = max(env.walk_speed * self.step_time, 1.0)
        local near_alive, near = false, {}
        for p = 1, n do
            local vx, vy = (env.x - sx) / step_len, (env.y - sy) / step_len
            for k = 1, H do
                local a = ex[(p - 1) * H + k]
                if a ~= nd then
                    vx = vx + math.cos(a * 2 * math.pi / nd)
                    vy = vy + math.sin(a * 2 * math.pi / nd)
                end
            end
            near[p] = sqrt(vx * vx + vy * vy) <= 3.0
            if near[p] and scores[p] > -1e6 then near_alive = true end
        end
        if near_alive then
            for p = 1, n do
                if not near[p] then scores[p] = scores[p] - 1e5 end
            end
        end
    end
    if (self.hold_first or 1) > 1 then
        -- slow hands (-ai skill): the plans that keep their first direction until the next decision, when one survives
        local nh = min(floor(self.hold_first), H)
        local held, any = {}, false
        for p = 1, n do
            local f = ex[(p - 1) * H + 1]
            local ok = true
            for k = 2, nh do if ex[(p - 1) * H + k] ~= f then ok = false break end end
            held[p] = ok
            if ok and scores[p] > -1e6 then any = true end
        end
        if any then
            for p = 1, n do if not held[p] then scores[p] = scores[p] - 3e7 end end
        end
    end
    local best, bs = 1, -huge
    for p = 1, n do
        if scores[p] > bs then best, bs = p, scores[p] end
    end
    self.last_bs = bs
    if P_.STRAIGHT_TIE and bs > -1e6 and bs < 5e4 then
        -- (experiment: among the plans within STRAIGHT_TIE of the best, the one that turns least)
        local function turns(p)
            local tot, prev = 0, self.last_dir
            for k = 1, H do
                local a = ex[(p - 1) * H + k]
                if a >= 0 and a < nd then
                    if prev ~= nil and prev >= 0 and prev < nd then
                        local d = abs(a - prev)
                        tot = tot + min(d, nd - d)
                    end
                    prev = a
                end
            end
            return tot
        end
        local bt = turns(best)
        for p = 1, n do
            if p ~= best and scores[p] >= bs - P_.STRAIGHT_TIE and scores[p] < 5e4 then
                local tp = turns(p)
                if tp < bt then best, bt = p, tp end
            end
        end
    end
    if fam then
        local QS = P_.FAM_STATS
        local k = fam[best] or "?"
        QS[k] = (QS[k] or 0) + 1
    end                         -- (the best plan's score: >= WON_SCORE, it reaches the goal)
    if (self.skill_tol or 0.0) > 0.0 and bs > -1e6 then
        -- loose aim (-ai skill): a first action within the tolerance of the best (FastPlanner.act), drawn by its weight
        local tol = self.skill_tol
        if bs > 5e4 and bs < 1.5e5 then tol = tol / 50.0 end
        local firsts, wsum = {}, 0.0
        local bestof = {}
        for p = 1, n do
            local f = ex[(p - 1) * H + 1]
            if scores[p] >= bs - tol and (bestof[f] == nil or scores[p] > scores[bestof[f]]) then bestof[f] = p end
        end
        local keys = {}
        for f in pairs(bestof) do keys[#keys + 1] = f end
        table.sort(keys)
        if #keys > 1 then
            for _, f in ipairs(keys) do
                local w = math.exp((scores[bestof[f]] - bs) / (tol / 2.0))
                firsts[#firsts + 1] = {bestof[f], w}
                wsum = wsum + w
            end
            local r = SAI.rand() * wsum
            for _, fw in ipairs(firsts) do
                r = r - fw[2]
                if r <= 0 then best = fw[1] break end
            end
        end
    end
    if cfg.walk_stop then
        if self.stop_block > 0 then
            self.stop_block = self.stop_block - 1
        elseif ex[(best - 1) * H + 1] == nd then
            self.stopped = self.stopped + 1
            if self.stopped >= 30 then
                self.stopped, self.stop_block = 0, 14
                self.stop_anchor = {env.x, env.y}
            end
        else
            self.stopped = 0
        end
    end
    local bp = {}
    for k = 1, H do bp[k] = ex[(best - 1) * H + k] end
    -- the next best plans that live (other first actions first): spares, when the plan played fails its check
    local order = {}
    for p = 1, n do
        if p ~= best and scores[p] > -1e6 then order[#order + 1] = p end
    end
    table.sort(order, function(a, b) return scores[a] > scores[b] end)
    local alts, firsts = {}, {[ex[(best - 1) * H + 1]] = true}
    for pass = 1, 2 do
        for _, p in ipairs(order) do
            if #alts >= P_.ALTS then break end
            local f = ex[(p - 1) * H + 1]
            if (pass == 1) == (not firsts[f]) then
                firsts[f] = true
                local r = {}
                for k = 1, H do r[k] = ex[(p - 1) * H + k] end
                alts[#alts + 1] = r
            end
        end
    end
    self.last_alts = alts
    self.best_plan = bp
    self.prev_plan, self.prev_t = bp, env.t
    local values = {}
    for a = 0, nd do values[a] = -huge end
    for p = 1, n do
        local a = ex[(p - 1) * H + 1]
        if scores[p] > values[a] then values[a] = scores[p] end
    end
    self.last_values = values
    return values
end

-- ------------------------------------------------------------------------------------------- a search spread over ticks
-- In the game a full search (some 300 plans, 50 to 60 ms in Warcraft's Lua) done at once freezes the game. It runs as a
-- coroutine instead: resume_search() goes on with it for SEARCH_CHUNK plans (one call a tick), always the same amount
-- (never by the clock: every computer of the game must compute the same). The search starts from where the hero will be
-- SEARCH_STEPS steps later, playing its current plan (planner:project, the kernel itself): its plan takes over then,
-- like the companion's commands that apply when they arrive. Meanwhile the current plan is played, each step checked
-- first; a step that fails its check (danger now) is decided at once by a small search (the base plans).
P_.SEARCH_CHUNK = 12            -- plans simulated per tick of the search (about 2 ms in Warcraft)
P_.SEARCH_STEPS = 4             -- steps (0.09 s) ahead of now the search plans from (it takes about 3 to 4 steps)
P_.SEARCH_STEPS_MAX = 10        -- (more when the searches of this level take longer: their last one's ticks / 9 + 1)
P_.QUICK_ONE = false            -- the quick decision on one scenario only (bench: 10 times the deaths: no)
P_.ALTS = 8                     -- spare plans kept from a search
P_.EXACT_RECHECK = true         -- a plan that fails its check with the margins is checked at the exact sizes
P_.ASYNC_QUICK = false          -- the quick decision in pieces, a step later (bench 2026-12-01: 116 deaths instead of 16: no)
P_.QUICK_SMALL = true           -- the quick decision on fewer plans (35 instead of 53, two scenarios still)
P_.QUICK_CHUNK = 24             -- plans a tick for the quick decision
P_.KEEP_ON_GOAL = true          -- a plan made for another goal is played on until the new search ends
P_.KEY_SLIDING = true           -- a change of ground (ice / on foot) makes the plan another one's
P_.RESTART_ON_CHANGE = false   -- a spare or quick plan played: the search under way (projected from the old one) dropped
P_.FAR_DEATH = 12               -- a plan whose death (with the margins) is that many steps away or more is played on
P_.CHECK_FORCED = nil           -- (24: the checks and spares follow a lane 24 steps only: they then put aside the plans
                                -- taking a lane, and the AI circled next to the lane to a body; 2026-12-02: no)
P_.CHECK_H = nil                -- the steps the plan played is checked over (nil: the horizon)
P_.CHECK_ONE = false            -- the checks of the plan played and its spares on one scenario
P_.REPLAY_FORCED = nil          -- (24 tried: rescues next to lanes slower or missed) the check of the plan played alone: a lane followed that many steps (nil: to its end)
P_.QUICK_FORCED = 12            -- the quick decision: steps a lane is followed after the horizon (searches: 80)
P_.SHARE_MT = true              -- the smaller margins' monster tables: the planner margin's (see run)
P_.PRE_ALTS = 6                 -- (and the next best plans of it, checked with it)
P_.STRAIGHT_TIE = 50            -- among the plans within this of the best, the one that turns least (2 campaigns: fewer
                                -- deaths, 4-6% fewer turns, 2% slower)
P_.SEARCH_ONE = true            -- the searches on one scenario (the later monsters) instead of two
P_.START_WAIT = true            -- no plan yet, on foot: stand while the first search is made
P_.PRE_EXTRA = 16.0             -- (its check: the margin and that much more)
P_.DECISION_WORK = 40000        -- a decision's work at most (kernel work units: ~0.3 to 0.6 us each in the reference Lua)
P_.DECISION_MIN = 8000          -- ... at least this for each of its runs
P_.QUICK_WORK = nil             -- the quick decision's work budget per run of its plans (kernel work_cap; nil: none)
P_.QUICK_LANE_DIRS = true       -- in a lane that turns a little: the quick decision's headings near its way only
P_.QUICK_HOLDS = nil            -- the quick decision's headings held that many steps (nil: 6 and the horizon)
P_.PRE_QUICK = false            -- the quick decision prepared during the step before (start_pre; tried: +15-20% work for little)
P_.LANE_WAKE = 2                -- ... until that many steps before the lane's end
P_.LANE_IDLE = true             -- in a lane that takes no order: no decision, the search made for its end
P_.WON_SCORE = 5e4              -- a plan's score from which it reaches its goal (scores: arrived 1e5 / 2e5 - ...)
P_.LOST_AIM = nil               -- (300: a plan that comes that much less near the goal than the search saw
P_.RESEARCH_LOST_WIN = true     -- a plan that reached its goal and no longer does: a new search at once
P_.CALM_START = 12              -- the plan played comfortable (its check: the margins and the clearance cap kept from every
                                -- monster): the next search when it is that many steps old (bench: 29 deaths against 37, -3%)
P_.SEARCH_START = 6             -- steps of the plan played before the next search starts

-- (used_margin: a search sets it at its start and reads it at its end; the steps played meanwhile set their own)
local CTX = {"goal", "next", "pace", "mates", "stay_bonus", "forbid", "walk_narrow", "last_dir", "used_margin",
             "scenarios"}

-- where the hero is after `steps` steps of the actions `acts` (from the state env): a new env (the same monsters)
function P_:project(env, acts, steps)
    local H = steps
    local set = new_set(H)
    local r = {}
    for j = 1, H do r[j] = acts[j] or FOLLOW end
    add_row(set, r)
    -- (the run of the searches themselves: the lanes, relief, jump pads and portals too; a lane the hero is in, or
    -- enters, is followed to its end)
    local f = self:run(env, set, 0.0, false, false, true)
    local g = self.goal
    local out = {}
    for k, v in pairs(env) do out[k] = v end
    for k, v in pairs(f) do out[k] = v end
    out.sliding = f.sliding
    out.best_dist = SAI.dist_to_end(f.x, f.y, g.dist, g.dw, g.dh, g.gox, g.goy, g.cell)
    return out, f.alive
end

function P_:start_quick(env, last_dir, key)
    local ctx = {}
    for _, k in ipairs(CTX) do ctx[k] = self[k] end
    ctx.walk_narrow = false
    ctx.last_dir = last_dir
    self.quick_job = {ctx = ctx, key = key, t = env.t, sliding = env.sliding,
                      co = SAI.cocreate(function() return {self:quick(env, last_dir)} end)}
end

-- one piece of the quick decision; when it ends its plan is the one played, from the moment it was made for (the next
-- step: act_async plays it then, checked like any plan)
function P_:take_quick()
    local job = self.quick_job
    if not job then return false end
    local saved = {}
    for _, k in ipairs(CTX) do
        saved[k] = self[k]
        self[k] = job.ctx[k]
    end
    self.yield_every = self.QUICK_CHUNK
    local ok, res = coroutine.resume(job.co)
    self.yield_every = nil
    for _, k in ipairs(CTX) do self[k] = saved[k] end
    if not ok then
        self.quick_job = nil
        error(res)
    end
    if coroutine.status(job.co) ~= "dead" then return false end
    self.quick_job = nil
    self.rp = {plan = res[1], t = job.t, key = job.key, margin = res[2], sliding = job.sliding}
    return true
end

function P_:start_search(env, last_dir, key)
    self.started = (self.started or 0) + 1
    local ctx = {}
    for _, k in ipairs(CTX) do ctx[k] = self[k] end
    ctx.walk_narrow = false
    ctx.last_dir = last_dir
    if P_.SEARCH_ONE then
        -- (one scenario of the monsters' timing, the later one: half the work of a search)
        local sc = self.scenarios or self.cfg.scenarios
        ctx.scenarios = {sc[#sc]}
    end
    self.search = {ctx = ctx, key = key, t = env.t, done = false, sliding = env.sliding, best_dist = env.best_dist,
                   co = SAI.cocreate(function() self:action_values(env, last_dir) end)}
end

-- one piece of the search; true when it ended (its plan is the next one, from the moment it was made for)
function P_:resume_search()
    local sr = self.search
    if not sr then return false end
    local saved = {}
    for _, k in ipairs(CTX) do
        saved[k] = self[k]
        self[k] = sr.ctx[k]
    end
    self.yield_every = self.SEARCH_CHUNK
    sr.pieces = (sr.pieces or 0) + 1
    local ok, err = coroutine.resume(sr.co)
    self.yield_every = nil
    for _, k in ipairs(CTX) do
        sr.ctx[k] = self[k]
        self[k] = saved[k]
    end
    if not ok then
        self.search = nil
        error(err)
    end
    if coroutine.status(sr.co) == "dead" then
        self.search = nil
        self.searches = (self.searches or 0) + 1
        self.last_pieces = sr.pieces          -- (how many ticks a search takes here: how far ahead the next one plans)
        self.rp_next = {plan = self.best_plan, t = sr.t, key = sr.key, margin = sr.ctx.used_margin, sliding = sr.sliding,
                        won = (self.last_bs or -huge) >= P_.WON_SCORE,
                        -- (how near the goal the plan was to come: its best distance, from its score)
                        aim = ((self.last_bs or -huge) > -1e6 and (self.last_bs or 0) < P_.WON_SCORE
                               and sr.best_dist and sr.best_dist < huge) and (sr.best_dist - self.last_bs) or nil,
                        alts = self.last_alts}
        return true
    end
    return false
end

-- The quick decision, when the plan played fails its check (danger now): decided at once, so lighter than a search:
-- one scenario, the base plans (each heading held 2, 6 or all the steps, then the path), the orbits on ice, on foot
-- walking the path then standing. About 60 plans of one scenario instead of 300 of two.
function P_:quick_plans(env)
    local key = env.sliding and "s" or "w"
    self.quick_sets = self.quick_sets or {}
    if self.quick_sets[key] then return self.quick_sets[key] end
    local H, nd = self.H, self.nd
    local set
    if P_.QUICK_SMALL then
        -- each heading held 6 steps or all of them, then the path; the path; on foot standing 2 or 8 steps, then the path
        set = new_set(H)
        add_row(set, filled(H, FOLLOW))
        for a = 0, nd - 1 do
            for _, k in ipairs(P_.QUICK_HOLDS or {6, H}) do
                local r = filled(H, FOLLOW)
                for j = 1, min(k, H) do r[j] = a end
                add_row(set, r)
            end
        end
        if self.cfg.walk_stop then
            for _, k in ipairs({2, 8}) do
                local r = filled(H, FOLLOW)
                for j = 1, k do r[j] = nd end
                add_row(set, r)
            end
        end
    else
        set = concat(self.base, new_set(H))                  -- (each heading held 2, 6 or all the steps, then the path)
    end
    if not env.sliding and self.cfg.walk_stop then
        set = concat(set, self.go_stop)                      -- (on foot: walk the path for a while, then stand)
    end
    self.quick_sets[key] = set
    return set
end

function P_:quick(env, last_dir)
    self.last_dir = last_dir
    local plans = self:quick_plans(env)
    if env.sliding and self.cfg.orbits then
        plans = concat(plans, self:orbit_plans(env))         -- (the orbits turn from the heading of the moment)
    end
    if P_.QUICK_REL and self.cfg.lattice and env.sliding then
        plans = concat(plans, self:relative_plans())         -- (experiment: the small turns off the path)
    end
    if P_.QUICK_WORK or P_.DECISION_WORK then
        -- (with a budget, the plans most likely good first: the path, then the headings nearest the hero's, both ways)
        local nd = self.nd
        local d0 = SAI.rint(((env.facing or 0.0) % 360.0) / (360.0 / nd)) % nd
        local idx = {}
        for p = 1, plans.P do
            local f = plans[(p - 1) * plans.H + 1]
            local dd = (f >= 0 and f < nd) and min((f - d0) % nd, (d0 - f) % nd) or 0
            idx[#idx + 1] = {dd, p}
        end
        table.sort(idx, function(x, y) if x[1] ~= y[1] then return x[1] < y[1] end return x[2] < y[2] end)
        local sorted = new_set(plans.H)
        for _, e in ipairs(idx) do add_row(sorted, row_of(plans, e[2])) end
        plans = sorted
    end
    local sl = self.lv.slides
    if P_.QUICK_LANE_DIRS and (env.ss or -1) >= 0 and sl and sl.cta[env.ss + 1] > 0.0 then
        -- (in a lane that turns only cta degrees off its way: the headings far from it all do the same; the plans that
        -- start with one of the near ones only (and the path). Every plan here goes the lane's length, among all its
        -- monsters: the quick decision cost 50 to 90 ms there)
        local nd = self.nd
        local d0 = SAI.rint((sl.ang[env.ss + 1] % 360.0) / (360.0 / nd)) % nd
        local w = math.ceil(sl.cta[env.ss + 1] / (360.0 / nd)) + 1
        local kept = new_set(self.H)
        local seen = {}
        for p = 1, plans.P do
            local r = row_of(plans, p)
            local f = r[1]
            local dd = (f >= 0 and f < nd) and min((f - d0) % nd, (d0 - f) % nd) or 0
            local key = table.concat(r, ",")
            if dd <= w and not seen[key] then
                seen[key] = true
                add_row(kept, r)
            end
        end
        if kept.P > 0 then plans = kept end
    end
    if P_.QUICK_WARM and self.prev_plan ~= nil and self.prev_t ~= nil then
        local shift = max(1, floor((env.t - self.prev_t) / self.step_time + 0.5))
        local w = filled(self.H, FOLLOW)
        for j = 1, self.H - shift do w[j] = self.prev_plan[j + shift] end
        local one = new_set(self.H)
        add_row(one, w)
        plans = concat(plans, one)
    end
    local cfg = self.cfg
    local saved, saved_self = cfg.scenarios, self.scenarios
    if P_.QUICK_ONE then
        -- (one scenario: the later monsters, the more careful of the two; self.scenarios (rusher) first)
        local sc = self.scenarios or saved
        cfg.scenarios = {sc[#sc]}
        self.scenarios = nil
    end
    self.max_forced = P_.QUICK_FORCED       -- (a lane entered: followed that many steps after the horizon, not to its end)
    self.work_cap = P_.QUICK_WORK          -- (and its work bounded: each run of the plans, see the kernel's work_cap)
    self.last_work = 0
    local ok, scores, ex, used = pcall(function()
        local s, e = self:run(env, plans, self.margin, false)
        local u = true
        if maxof(s, plans.P) <= -1e6 then
            s, e = self:run(env, plans, 0.0, false)
            u = false
        end
        return s, e, u
    end)
    cfg.scenarios, self.scenarios = saved, saved_self
    self.max_forced, self.work_cap = nil, nil
    if P_.QUICK_STATS2 then P_.QUICK_STATS2[#P_.QUICK_STATS2 + 1] = self.last_work end
    if not ok then error(scores) end
    local best, bs = 1, -huge
    for p = 1, plans.P do
        local first = ex[(p - 1) * self.H + 1]
        local s = scores[p]
        if env.sliding and first == self.nd then s = -1e9 end
        if self.forbid and self.forbid[first] then s = s - 1e8 end
        if s > bs then best, bs = p, s end
    end
    local bp = {}
    for k = 1, self.H do bp[k] = ex[(best - 1) * self.H + k] end
    self.quicks = (self.quicks or 0) + 1
    -- (the next best that live, other first steps first: the prepared quick decision keeps them, checked all at once)
    local alts = {}
    if P_.PRE_ALTS > 0 then
        local order = {}
        for p = 1, plans.P do
            local first = ex[(p - 1) * self.H + 1]
            local ok2 = scores[p] > -1e6 and p ~= best and not (env.sliding and first == self.nd)
                and not (self.forbid and self.forbid[first])
            if ok2 then order[#order + 1] = p end
        end
        table.sort(order, function(x, y) if scores[x] ~= scores[y] then return scores[x] > scores[y] end return x < y end)
        local seen = {[bp[1]] = true}
        for pass = 1, 2 do
            for _, p in ipairs(order) do
                if #alts >= P_.PRE_ALTS then break end
                local first = ex[(p - 1) * self.H + 1]
                if (pass == 1) == (not seen[first]) then
                    if pass == 1 then seen[first] = true end
                    local r = {}
                    for k = 1, self.H do r[k] = ex[(p - 1) * self.H + k] end
                    alts[#alts + 1] = r
                end
            end
        end
    end
    return bp, used, alts
end

-- what a plan is for: the goal, the next one, the pace, waiting, forbidden first directions. A plan made for another
-- goal is still a safe way to go for its steps: it is played (each step checked) until the search for the new goal ends.
local function key_of(self, env)
    local forbid_key = ""
    if self.forbid then
        local f = {}
        for a in pairs(self.forbid) do f[#f + 1] = a end
        table.sort(f)
        forbid_key = table.concat(f, ",")
    end
    return table.concat({tostring(self.goal), tostring(self.next), tostring(self.pace == nil),
                         tostring(self.stay_bonus), forbid_key, P_.KEY_SLIDING and tostring(env.sliding) or ""}, "|")
end

-- the action to play now (every step of 0.09 s)
function P_:act_async(env, last_dir)
    local a = self:act_async_(env, last_dir)
    self.dec_left = nil
    return a
end

function P_:act_async_(env, last_dir)
    local H, nd = self.H, self.nd
    local key = key_of(self, env)
    local sl = self.lv.slides
    tr("planner: lane check")
    local fut_lane, lane_alive = nil, false
    if P_.LANE_IDLE and (env.ss or -1) >= 0 and sl and sl.cta[env.ss + 1] <= 0.0 then
        fut_lane, lane_alive = self:project(env, {}, 1)
        -- (its end near (LANE_WAKE steps): decided as usual, the turn at the exit may be urgent; unless the plan made for
        -- the exit is there or being made: it takes over at its moment (the orders are not taken in the lane anyway))
        local waiting_next = (self.rp_next and self.rp_next.key == key) or (self.search and self.search.key == key)
        if fut_lane.t - env.t <= P_.LANE_WAKE * self.step_time and not waiting_next then fut_lane = nil end
    end
    if fut_lane then
        -- carried by a lane that takes no order: nothing to decide until it lets the hero out (every plan the same until
        -- then, each simulated to the lane's end: the lag in the lanes). The ride is simulated once, to its end, and the
        -- search starts from there: its plan is ready when the hero comes out
        self.last_kind = "lane"
        self.rp = nil
        if self.search and self.search.key ~= key then self.search = nil end
        if self.rp_next and self.rp_next.key ~= key then self.rp_next = nil end
        if not self.search and not self.rp_next and lane_alive and (fut_lane.ss or -1) < 0 then
            self:start_search(fut_lane, self.last_dir, key)
        end
        return nil
    end
    if self.search and self.search.key ~= key then
        self.search = nil                    -- (made for another goal: a new one starts below)
    end
    if self.rp_next and self.rp_next.key ~= key then
        self.rp_next = nil
    end
    local half = self.step_time * 0.5
    -- the plan of the last search takes over when its moment has come. The rescue gate (piloter.RESCUE_GATE): a plan for
    -- a new goal (towards a body) that lives only at the exact sizes is not taken while the gate is up (self.gate_until):
    -- the AI goes on with what it was doing, and searches again
    if self.rp_next and self.rp_next.t <= env.t + half then
        local new_goal = self.rp == nil or self.rp.key ~= self.rp_next.key
        if new_goal and not self.rp_next.margin and self.gate_until and env.t < self.gate_until and self.rp ~= nil then
            self.rp_next = nil
            self.gated = (self.gated or 0) + 1
        else
            self.rp, self.rp_next = self.rp_next, nil
            self.took_next = true
        end
    end
    self.took_next = false
    self.comfort = false
    self.dec_left = P_.DECISION_WORK
    local rp = self.rp
    tr("planner: start wait")
    if rp == nil and not env.sliding and P_.START_WAIT and self.cfg.walk_stop then
        -- (no plan yet, on foot: the start of a level mostly. The hero stands, if it is safe for a few steps, while the
        -- first search is made, instead of the quick decision: the AI ran into walls at the levels' starts)
        if not self.search and not self.rp_next then
            local fut, alive = self:project(env, {nd, nd, nd}, 3)
            if alive then self:start_search(fut, self.last_dir, key) end
        end
        if self.search or self.rp_next then
            self.last_kind = "wait (first plan)"
            self.best_plan = filled(H, nd)
            return nd
        end
    end
    local action, shift = nil, nil
    local far_fail, lost_win = false, false
    -- (the checks of the plan played and its spares: a lane they enter followed CHECK_FORCED steps, not to its end; the
    -- search that made them saw it to its end. The plan played alone: REPLAY_FORCED (one plan riding a lane among all
    -- its monsters was the worst ticks: 70 000 to 200 000 units))
    self.max_forced = P_.REPLAY_FORCED or P_.CHECK_FORCED
    -- (CHECK_ONE: the checks on one scenario, the later monsters, as the searches (SEARCH_ONE): they were half the
    -- engine's work, two monsters' tables and two runs at every decision)
    local check_saved = self.scenarios
    if P_.CHECK_ONE then
        local sc = self.scenarios or self.cfg.scenarios
        self.scenarios = {sc[#sc]}
    end
    if rp ~= nil and (P_.KEEP_ON_GOAL or rp.key == key) then
        shift = floor((env.t - rp.t) / self.step_time + 0.5)
        if shift >= 0 and shift < H then
            -- (CHECK_H: the check over that many steps only: a death later than FAR_DEATH steps is played on anyway)
            local HC = P_.CHECK_H and min(H, P_.CHECK_H) or H
            local row = new_set(HC)
            local r = filled(HC, FOLLOW)
            for j = 1, min(HC, H - shift) do r[j] = rp.plan[j + shift] end
            add_row(row, r)
            tr("planner: replay")
            self.run_clear = nil
            local sc, ex = self:run(env, row, rp.margin and self.margin or 0.0, false)
            local margin_ok = sc[1] > -1e6
            -- (comfort: the plan played lives with the margins and keeps the clearance's cap from every monster)
            self.comfort = margin_ok and rp.margin and (self.run_clear or 0.0) >= self.cfg.clearance_cap - 1e-6
            if not margin_ok and P_.FAR_DEATH and sc[1] >= -1e7 + P_.FAR_DEATH * 1e4
                    and not (self.forbid and self.forbid[ex[1]]) then
                -- (its danger is far, at the end of the horizon (mostly the steps the search did not see): it is played
                -- on for now, and a new search starts at once; it is ready long before that danger)
                action = ex[1]
                self.last_kind = "plan (far)"
                self.far = (self.far or 0) + 1
                far_fail = true
            end
            if not margin_ok and not far_fail and rp.margin and P_.EXACT_RECHECK then
                -- (it fails with the margins only: the hero a little off the plan; at the exact sizes it still lives, it is
                -- played on, and the search under way replaces it soon)
                sc, ex = self:run(env, row, 0.0, false)
            end
            if sc[1] > -1e6 and self.forbid and self.forbid[ex[1]] then
                sc[1] = -1e9                     -- (its step goes the way the hero could not walk: not played)
            end
            if far_fail then
                -- (played: see above)
            elseif sc[1] > -1e6 then
                if P_.LOST_AIM and rp.aim and sc[1] < P_.WON_SCORE and env.best_dist < huge and P_.RESEARCH_LOST_WIN
                        and env.best_dist - sc[1] > rp.aim + P_.LOST_AIM then
                    -- (the same for a plan that was to come much nearer the goal than it now does: a lane's entry
                    -- missed, the AI circled next to it)
                    lost_win = true
                    rp.aim = nil
                end
                if rp.won and sc[1] < P_.WON_SCORE and P_.RESEARCH_LOST_WIN then
                    -- (made to reach its goal (a body to touch, the finish), it no longer does from where the hero is:
                    -- played on while a new search starts at once; the targets are small, the hero a little off the
                    -- plan misses them: the AI went into a lane next to a body and was carried away, again and again)
                    lost_win = true
                    rp.won = false
                end
                action = ex[1]
                self.last_kind = margin_ok and "plan" or "plan (exact)"
                self.replays = (self.replays or 0) + 1
                self.used_margin = rp.margin and margin_ok
                if not margin_ok then self.exact = (self.exact or 0) + 1 end
            else
                self.failed = (self.failed or 0) + 1
                if P_.FAIL_STATS then
                    local d = floor((sc[1] + 1e7) / 1e4 + 0.5)
                    local FS = P_.FAIL_STATS
                    local k = (d > H - shift) and "tail" or "body"
                    FS[k] = (FS[k] or 0) + 1
                    FS["d" .. d .. "_s" .. shift] = (FS["d" .. d .. "_s" .. shift] or 0) + 1
                end
                -- the spares of the same search, all checked at once (one monster table for them all)
                local alts = rp.alts
                if alts and #alts > 0 then
                    local set = new_set(H)
                    for _, a in ipairs(alts) do
                        local r2 = filled(H, FOLLOW)
                        for j = 1, H - shift do r2[j] = a[j + shift] end
                        add_row(set, r2)
                    end
                    tr("planner: spares")
                    self.max_forced = P_.CHECK_FORCED
                    local sc2, ex2 = self:run(env, set, rp.margin and self.margin or 0.0, false)
                    local bi, bs = nil, -1e6
                    for p = 1, set.P do
                        if sc2[p] > bs then bi, bs = p, sc2[p] end
                    end
                    if bi then
                        local plan = alts[bi]
                        local rest = {}
                        for i, a in ipairs(alts) do if i ~= bi then rest[#rest + 1] = a end end
                        rp = {plan = plan, t = rp.t, key = rp.key, margin = rp.margin, sliding = rp.sliding, alts = rest}
                        self.rp = rp
                        action = ex2[(bi - 1) * H + 1]
                        self.last_kind = "spare"
                        self.spares = (self.spares or 0) + 1
                    end
                end
            end
        end
    end
    self.max_forced = nil
    self.scenarios = check_saved
    if action == nil then
        -- no plan that holds: a quick decision. In the game it is computed in pieces too (QUICK_CHUNK plans a tick,
        -- 3 to 6 ticks): the hero keeps its last command meanwhile, and the quick plan is played as soon as it is ready
        -- (take_quick). (The companion's commands arrived 0.15 to 0.25 s after the state they were made for.)
        if P_.ASYNC_QUICK then
            if self.quick_job then
                self.rp = nil
                return nil
            end
            -- planned from where the hero will be one step later keeping its command (like the companion's commands,
            -- made for the moment they apply), played from then on; if it would not live that long: at once
            local fut, alive = self:project(env, {self.last_dir or FOLLOW}, 1)
            if alive then
                self.rp = nil
                self:start_quick(fut, last_dir, key)
                return nil
            end
        end
        local bp, used
        local pre = self.pre
        if self.pre_job then self.pre_late = (self.pre_late or 0) + 1 end
        self.pre, self.pre_job = nil, nil
        if P_.PRE_QUICK and pre and pre.key == key and abs(pre.t - env.t) < half and pre.sliding == env.sliding then
            -- (prepared during the last step: checked from where the hero really is)
            local row = new_set(H)
            local cands = {pre.plan}
            for _, a2 in ipairs(pre.alts or {}) do cands[#cands + 1] = a2 end
            for _, c in ipairs(cands) do add_row(row, c) end
            local sc = self:run(env, row, pre.used and self.margin or 0.0, false)
            local bi, bsc = nil, -1e6
            for q = 1, row.P do
                local f = cands[q][1]
                if sc[q] > bsc and not (self.forbid and self.forbid[f]) and not (env.sliding and f == nd) then
                    bi, bsc = q, sc[q]
                end
            end
            if bi then
                bp, used = cands[bi], pre.used
                self.last_kind = "quick (ready)"
                self.pre_used = (self.pre_used or 0) + 1
            end
        end
        if not bp and P_.PRE_QUICK then
            self.pre_missed = (self.pre_missed or 0) + 1
            if pre then self.pre_failed = (self.pre_failed or 0) + 1
            elseif self.took_next then self.pre_newplan = (self.pre_newplan or 0) + 1
            elseif not self.pre_started then self.pre_none = (self.pre_none or 0) + 1 end
        end
        if bp then
            -- (done)
        elseif P_.FULL_FALLBACK then
            -- (experiment: a full search at once, as the synchronous pilot does)
            if P_.QUICK_STATS then
                local qb, qu = self:quick(env, last_dir)
                local QS = P_.QUICK_STATS
                QS.n = QS.n + 1
                if qu then QS.q_margin = QS.q_margin + 1 end
                P_._qb = qb
            end
            self:action_values(env, last_dir)
            bp, used = self.best_plan, self.used_margin
            if P_.QUICK_STATS then
                local QS = P_.QUICK_STATS
                if used then QS.f_margin = QS.f_margin + 1 end
                if P_._qb[1] == bp[1] then QS.same_first = QS.same_first + 1 end
            end
        else
            tr("planner: quick")
            bp, used = self:quick(env, last_dir)
        end
        if self.last_kind ~= "quick (ready)" then
            self.last_kind = used and "quick" or "quick (no plan with margins)"
        end
        rp = {plan = bp, t = env.t, key = key, margin = used, sliding = env.sliding}
        self.rp, shift, action = rp, 0, bp[1]
        self.used_margin = used
    end
    local changed = self.last_kind == "spare" or self.last_kind == "quick" or self.last_kind == "quick (no plan with margins)"
    if changed and P_.RESTART_ON_CHANGE then
        -- (the hero leaves the plan the search under way was projected from: that search plans from where it will not
        -- be; dropped, a new one starts below from the new plan)
        self.search, self.rp_next = nil, nil
    end
    local values = {}
    for a = 0, nd do values[a] = -huge end
    values[action] = 0.0
    self.last_values = values
    self.best_plan = {}
    for j = 1, H - shift do self.best_plan[j] = rp.plan[j + shift] end
    for j = H - shift + 1, H do self.best_plan[j] = FOLLOW end
    self.prev_plan, self.prev_t = self.best_plan, env.t
    -- the next search, from where the hero will be SEARCH_STEPS steps from now on this plan: when this plan gets old, or
    -- was made for another goal, or for the other ground (ice / on foot)
    local stale = rp.key ~= key or rp.sliding ~= env.sliding
        or shift >= ((P_.CALM_START and (self.comfort or (P_.CALM_STRICT and self:calm(env)))) and P_.CALM_START
                     or self.SEARCH_START)
        or (changed and P_.RESTART_ON_CHANGE) or far_fail or lost_win
    if stale and not self.search and not self.rp_next then
        -- (as far ahead as the last search took, a step more: its plan is ready when the hero is there)
        local n = self.SEARCH_STEPS
        if self.last_pieces then n = max(n, math.ceil(self.last_pieces / 9) + 1) end
        n = min(n, H - shift - 1, self.SEARCH_STEPS_MAX)
        local acts = {}
        for j = 1, n do acts[j] = rp.plan[shift + j] end
        local fut, alive = env, true
        tr("planner: next search")
        if n > 0 then fut, alive = self:project(env, acts, n) end
        if alive then
            self:start_search(fut, self.last_dir, key)
        end
    end
    if P_.PRE_QUICK then self:start_pre(env, rp, shift, action, key) end
    return action
end

-- ------------------------------------------------------------------------------------- the quick decision made beforehand
-- The quick decision (the plan played fails its check) cost 25 to 50 ms at once in Warcraft: the lag the player sees.
-- Between two decisions (8 ticks) the next one is prepared in the background: where the hero will be at the next step on
-- this plan (planner:project), whether the plan still holds there; if not, the quick decision from there, in pieces
-- (QUICK_CHUNK plans a tick). At the next step, a plan that fails its check takes that one (checked from the real state),
-- with no work at once.
function P_:start_pre(env, rp, shift, action, key)
    self.pre_job, self.pre = nil, nil
    self.pre_started = false
    if shift + 2 > self.H then return end
    self.pre_started = true
    local H = self.H
    local ctx = {}
    for _, k in ipairs(CTX) do ctx[k] = self[k] end
    ctx.walk_narrow = false
    ctx.last_dir = action
    local plan, margin = rp.plan, rp.margin
    self.pre_job = {ctx = ctx, key = key, co = SAI.cocreate(function()
        local fut, alive = self:project(env, {action}, 1)
        if not alive then return nil end
        local row = new_set(H)
        local r = filled(H, FOLLOW)
        for j = 1, H - shift - 1 do r[j] = plan[j + shift + 1] end
        add_row(row, r)
        -- (checked with a larger margin: a plan that only just holds there may fail from the real state)
        local sc = self:run(fut, row, (margin and self.margin or 0.0) + P_.PRE_EXTRA, false)
        if sc[1] > -1e6 then return nil end                        -- (it holds there: nothing to prepare)
        if P_.FAR_DEATH and sc[1] >= -1e7 + P_.FAR_DEATH * 1e4 then return nil end
        local bp, used, alts = self:quick(fut, action)
        return {plan = bp, used = used, alts = alts, t = fut.t, sliding = fut.sliding}
    end)}
end

-- one piece of it (every tick, before the search)
function P_:take_pre()
    local job = self.pre_job
    if not job then return false end
    local saved = {}
    for _, k in ipairs(CTX) do
        saved[k] = self[k]
        self[k] = job.ctx[k]
    end
    self.yield_every = self.QUICK_CHUNK
    local ok, res = coroutine.resume(job.co)
    self.yield_every = nil
    for _, k in ipairs(CTX) do self[k] = saved[k] end
    if not ok then
        self.pre_job = nil
        error(res)
    end
    if coroutine.status(job.co) ~= "dead" then return false end
    self.pre_job = nil
    if res then
        res.key = job.key
        self.pre = res
        self.pre_made = (self.pre_made or 0) + 1
    end
    return true
end

-- the action to play now: a full search every cfg.replay steps; in between the next step of the plan, once the rest of it
-- is checked from the current state (it must still survive; else a full search at once)
function P_:act(env, last_dir)
    local H, nd = self.H, self.nd
    local k = self.cfg.replay or 1
    local forbid_key = ""
    if self.forbid then
        local f = {}
        for a in pairs(self.forbid) do f[#f + 1] = a end
        table.sort(f)
        forbid_key = table.concat(f, ",")
    end
    local key = table.concat({tostring(self.goal), tostring(self.next), tostring(self.pace == nil),
                              tostring(self.stay_bonus), forbid_key, tostring(env.sliding)}, "|")
    local rp = self.rp
    if k > 1 and rp ~= nil and rp.key == key then
        local shift = floor((env.t - rp.t) / self.step_time + 0.5)
        if shift >= 1 and shift < k then
            local row = new_set(H)
            local r = filled(H, FOLLOW)
            for j = 1, H - shift do r[j] = rp.plan[j + shift] end
            add_row(row, r)
            local sc, ex = self:run(env, row, rp.margin and self.margin or 0.0, false)
            if sc[1] > -1e6 then
                local bp = {}
                for j = 1, H do bp[j] = ex[j] end
                self.best_plan = bp
                self.prev_plan, self.prev_t = bp, env.t
                local values = {}
                for a = 0, nd do values[a] = -huge end
                values[ex[1]] = sc[1]
                self.last_values = values
                self.used_margin = rp.margin
                self.replays = (self.replays or 0) + 1
                return ex[1]
            end
            self.failed = (self.failed or 0) + 1
        end
    end
    self:action_values(env, last_dir)
    self.searches = (self.searches or 0) + 1
    self.rp = {plan = self.best_plan, t = env.t, key = key, margin = self.used_margin}
    return self.best_plan[1]
end
