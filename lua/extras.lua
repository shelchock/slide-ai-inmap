-- extras.lua: what only some maps have (2026-12-23; the companion's triggers.py, mobs.py, killers.py): ground that comes and goes
-- (gates), shots of the casters, monsters that go from place to place, wanderers, units of the map's script that kill.
-- Made for a level that has them (trackers.lua: new_world), nothing otherwise. Each adds its rows to the straight-line monsters of the
-- planner: {x, y, vx, vy, t0, t1, reach}.

SAI = rawget(_G, "SAI") or {}

do
local floor, ceil, sqrt, abs, huge = math.floor, math.ceil, math.sqrt, math.abs, math.huge
local min, max = math.min, math.max
local DEG = math.pi / 180.0
local HORIZON = 3.0                     -- s ahead
local function hypot(a, b) return sqrt(a * a + b * b) end
local function wrap(a) return (a + 180.0) % 360.0 - 180.0 end

-- ------------------------------------------------------------------------------------------------------ casters (mobs.ShotTracker)
-- casters: {x, y, range, speed, load, reach, angles (the blind ones: the directions of a volley)}
local S_ = {}
S_.__index = S_
local OFF_LINE, PHASE_GAIN = 14.0, 0.2

local function new_shots(casters)
    return setmetatable({c = casters, shots = {}, seen = -1.0, now = {}, phase = {}}, S_)
end

-- the caster of a shot at (x, y) going towards `facing`, and how far it is from it: the nearest one behind it on its line
function S_:origin(x, y, facing)
    local ux, uy = SAI.cos(facing * DEG), SAI.sin(facing * DEG)
    local best, who, dist = huge, nil, 0.0
    for k, c in ipairs(self.c) do
        local dx, dy = x - c.x, y - c.y
        local s, off = dx * ux + dy * uy, abs(dx * uy - dy * ux)
        if s >= -OFF_LINE and s <= c.range + 60.0 and off < OFF_LINE + 0.02 * s and off + 0.001 * s < best then
            local near = c.angles == nil
            for _, a in ipairs(c.angles or {}) do near = near or abs(wrap(facing - a)) <= 3.0 end
            if near then best, who, dist = off + 0.001 * s, k, max(s, 0.0) end
        end
    end
    return who, dist
end

function S_:learn(c, born)
    local ref = self.phase[c.load]
    if ref == nil then
        self.phase[c.load] = born
        return
    end
    local off = (born - ref + 0.5 * c.load) % c.load - 0.5 * c.load
    local n = floor((born - ref - off) / c.load + 0.5)
    self.phase[c.load] = ref + n * c.load + (abs(off) > 0.1 and off or PHASE_GAIN * off)
end

-- seen: {{number, x, y, facing}}
function S_:update(t, seen)
    if t <= self.seen then return end
    self.seen = t
    local now, kept = {}, {}
    for _, o in ipairs(seen) do
        local n, x, y = o[1], o[2], o[3]
        local u = self.shots[n]
        if u then
            local c = self.c[u[1]]
            if abs(hypot(x - c.x, y - c.y) - (t - u[3]) * c.speed) > 80.0 then u = nil end      -- (the number of another shot)
        end
        if not u then
            local k, s = self:origin(x, y, o[4])
            if k then
                u = {k, o[4] * DEG, t - s / self.c[k].speed}
                if self.c[k].angles then self:learn(self.c[k], u[3]) end
            end
        end
        if u then
            local c = self.c[u[1]]
            local dx, dy = x - c.x, y - c.y
            local s = hypot(dx, dy)
            local a = s > 60.0 and SAI.atan(dy, dx) or u[2]                 -- (its line passes through its caster)
            kept[n] = {u[1], a, t - s / c.speed}
            now[#now + 1] = {x, y, c.speed * SAI.cos(a), c.speed * SAI.sin(a), t, t + max(c.range - s, 0.0) / c.speed + 0.02, c.reach}
        end
    end
    self.shots, self.now = kept, now
end

function S_:predict(rows, t, hx, hy)
    if t - self.seen < 0.5 then for _, r in ipairs(self.now) do rows[#rows + 1] = r end end
    for _, c in ipairs(self.c) do
        local ref = c.angles and self.phase[c.load]
        if ref and hypot(hx - c.x, hy - c.y) <= c.range + 600.0 * HORIZON then
            -- (a volley shot less than 0.12 s ago may not have been seen yet)
            local born = ref + ceil((t - 0.12 - ref) / c.load) * c.load
            while born <= t + HORIZON do
                for _, a in ipairs(c.angles) do
                    rows[#rows + 1] = {c.x, c.y, c.speed * SAI.cos(a * DEG), c.speed * SAI.sin(a * DEG), born, born + c.range / c.speed + 0.02, c.reach}
                end
                born = born + c.load
            end
        end
    end
end

-- ------------------------------------------------------------------------- monsters that go from place to place (mobs.HopperTracker)
-- hoppers: {id, period, places ({x, y} or false: hidden), reach}
local H_ = {}
H_.__index = H_
local EDGE = 0.04

local function new_hoppers(list)
    local h = {}
    for _, d in ipairs(list) do h[d.id] = d end
    return setmetatable({list = list, h = h, at = {}, hop = {}}, H_)
end

function H_:update(t, mons)
    for _, o in ipairs(mons) do
        local h = self.h[o[1]]
        local last = h and self.at[h.id]
        if h and not (last and t <= last[1]) then
            self.at[h.id] = {t, o[2], o[3]}
            if last and t - last[1] <= 0.5 * h.period and hypot(o[2] - last[2], o[3] - last[3]) >= 1.0 then
                local n = #h.places
                for k = 1, n do
                    local p, q = h.places[k], h.places[(k - 2) % n + 1]
                    if p and q and hypot(p[1] - o[2], p[2] - o[3]) < 3.0 and hypot(q[1] - last[2], q[2] - last[3]) < 3.0 then
                        local lo, hi = last[1], t
                        local old = self.hop[h.id]
                        if old then             -- (the window of the same beat narrows from one hop to the next)
                            local i = floor((0.5 * (lo + hi) - 0.5 * (old[2] + old[3])) / h.period + 0.5)
                            local lo2, hi2 = max(lo, old[2] + i * h.period - 0.002 * i), min(hi, old[3] + i * h.period + 0.002 * i)
                            if lo2 < hi2 then lo, hi = lo2, hi2 end
                        end
                        self.hop[h.id] = {k, lo, hi}
                        break
                    end
                end
            end
        end
    end
end

function H_:predict(rows, t)
    for _, h in ipairs(self.list) do
        local hop, n = self.hop[h.id], #h.places
        if not hop then                         -- (no hop seen yet: all its places)
            for _, p in ipairs(h.places) do if p then rows[#rows + 1] = {p[1], p[2], 0.0, 0.0, t, t + HORIZON, h.reach} end end
        else
            local at, wide = 0.5 * (hop[2] + hop[3]), 0.5 * (hop[3] - hop[2]) + EDGE
            for i = max(floor((t - at) / h.period), 0), floor((t + HORIZON - at) / h.period) do
                local p = h.places[(hop[1] - 1 + i) % n + 1]
                if p then
                    rows[#rows + 1] = {p[1], p[2], 0.0, 0.0, at + i * h.period - wide, at + (i + 1) * h.period + wide, h.reach}
                end
            end
        end
    end
end

-- --------------------------------------------------------------------------------------------------- wanderers (mobs.WanderTracker)
-- wander: {regions, mobs ({[id] = true}; empty: every monster the data do not know), speed, reach}
local R_ = {}
R_.__index = R_
local STILL, FORGET, WANDER_REACH = 0.25, 1.5, 2200.0

local function new_wander(d)
    local known = nil
    if next(d.mobs) == nil then
        known = {}
        for _, i in ipairs((SAI.DATA and SAI.DATA.known_ids) or {}) do known[i] = true end
    end
    return setmetatable({d = d, known = known, at = {}, ids = {}}, R_)
end

function R_:update(t, mons)
    local d, known = self.d, self.known
    for _, o in ipairs(mons) do
        local id, x, y = o[1], o[2], o[3]
        if d.mobs[id] or (known and not known[id]) then
            local u = self.at[id]
            if not u then self.ids[#self.ids + 1] = id end
            if not u or t - u[1] > 0.5 then
                self.at[id] = {t, x, y, 0.0, 0.0}
            elseif t > u[1] then
                local dx, dy = x - u[2], y - u[3]
                local l = hypot(dx, dy)
                local vx, vy = 0.0, 0.0
                if l / (t - u[1]) >= STILL * d.speed then
                    vx, vy = dx / l * d.speed, dy / l * d.speed
                    if u[4] ~= 0.0 or u[5] ~= 0.0 then vx, vy = 0.5 * (vx + u[4]), 0.5 * (vy + u[5]) end
                end
                self.at[id] = {t, x, y, vx, vy}
            end
        end
    end
end

-- one that moves goes on straight up to the edge of its region (where it stops is not known), one that stands stays
function R_:predict(rows, t, hx, hy)
    local d = self.d
    for _, id in ipairs(self.ids) do
        local u = self.at[id]
        local x, y, vx, vy = u[2], u[3], u[4], u[5]
        if abs(x - hx) <= WANDER_REACH and abs(y - hy) <= WANDER_REACH then
            if vx ~= 0.0 or vy ~= 0.0 then
                if t - u[1] <= FORGET then
                    local s = 0.0
                    for _, r in ipairs(d.regions) do
                        if r[1] - 20.0 <= x and x <= r[3] + 20.0 and r[2] - 20.0 <= y and y <= r[4] + 20.0 then
                            local tx = vx > 1.0 and (r[3] - x) / vx or vx < -1.0 and (r[1] - x) / vx or 9.0
                            local ty = vy > 1.0 and (r[4] - y) / vy or vy < -1.0 and (r[2] - y) / vy or 9.0
                            s = max(s, min(tx, ty))
                        end
                    end
                    s = min(max(s, 0.1), 3.0)
                    rows[#rows + 1] = {x, y, vx, vy, u[1], u[1] + s, d.reach}
                    rows[#rows + 1] = {x + vx * s, y + vy * s, 0.0, 0.0, u[1] + s, t + HORIZON, d.reach}
                end
            else
                rows[#rows + 1] = {x, y, 0.0, 0.0, u[1], t + HORIZON, d.reach}
            end
        end
    end
end

-- ------------------------------------------------------------------- units of the map's script that kill (killers.KillerTracker)
-- killers: {types ({[unit type] = reach}), standing ({x, y}: in the level's monsters), pulses ({period, rows {x, y, vx, vy, t0,
-- t1, reach}, spans})}
local K_ = {}
K_.__index = K_
local PULSE_SEEN, PULSE_NEAR, PULSE_EDGE = 1600.0, 2600.0, 0.06

local function new_killers(d)
    return setmetatable({d = d, at = {}, phase = {}, on = {}, none = {}, n = #d.pulses}, K_)
end

local function near_rows(rows, x, y, r)
    for _, w in ipairs(rows) do if hypot(w[1] - x, w[2] - y) < r then return true end end
    return false
end

function K_:of_pulse(x, y)
    for k, p in ipairs(self.d.pulses) do
        for _, r in ipairs(p.rows) do
            local span = r[6] - r[5]
            if span < p.period - 0.1 then
                local l = max(hypot(r[3], r[4]), 1e-9)
                local s = min(max(((x - r[1]) * r[3] + (y - r[2]) * r[4]) / (l * l), 0.0), span)
                if hypot(r[1] + r[3] * s - x, r[2] + r[4] * s - y) < 40.0 then return k end
            end
        end
    end
    return nil
end

-- seen: {{number, x, y, facing, unit type}}
function K_:update(t, seen, hx, hy)
    if self.t and t <= self.t then return end
    local before = self.t
    self.t = t
    local now, pulsing = {}, {}
    for _, o in ipairs(seen) do
        local reach, x, y = self.d.types[o[5]], o[2], o[3]
        for _, s in ipairs(reach and self.d.standing or {}) do
            if abs(x - s[1]) < 5.0 and abs(y - s[2]) < 5.0 then reach = nil break end
        end
        if reach then
            local k = self:of_pulse(x, y)
            if k then pulsing[k] = true end
            local vx, vy = 0.0, 0.0
            for _, u in ipairs(self.at) do
                if u.n == o[1] then
                    local dt = t - u[5]
                    if dt > 0.0 and dt < 0.5 and hypot(x - u[1], y - u[2]) < 1200.0 * dt then vx, vy = (x - u[1]) / dt, (y - u[2]) / dt end
                end
            end
            now[#now + 1] = {x, y, vx, vy, t, 0.0, reach, n = o[1], k = k}
        end
    end
    self.at = now
    for k, p in ipairs(self.d.pulses) do
        local close = near_rows(p.rows, hx, hy, PULSE_SEEN)
        local was, on = self.on[k], pulsing[k] or false
        self.on[k] = nil
        if close then self.on[k] = on end
        if not close or on then self.none[k] = nil
        elseif not self.none[k] then self.none[k] = t
        elseif t - self.none[k] > p.period + 0.3 then self.phase[k] = "off" end         -- (its timer does not run: another level's)
        if on and self.phase[k] == "off" then self.phase[k] = nil end
        if close and was ~= nil and was ~= on and before and t - before <= 0.5 and #p.spans == 1 then
            local edge = p.spans[1][on and 1 or 2]
            local lo, hi = before - edge, t - edge
            local old = self.phase[k]
            if old and old ~= "off" then
                local n = floor((0.5 * (lo + hi) - 0.5 * (old[1] + old[2])) / p.period + 0.5)
                local lo2 = max(lo, old[1] + n * p.period - 0.003 * abs(n))
                local hi2 = min(hi, old[2] + n * p.period + 0.003 * abs(n))
                if lo2 < hi2 then lo, hi = lo2, hi2 end
            end
            self.phase[k] = {lo, hi}
        end
    end
end

function K_:predict(rows, t, hx, hy)
    for _, u in ipairs(self.at) do
        local ph = u.k and self.phase[u.k]
        if not ph or ph == "off" then           -- (else its pulse says it better)
            u[6] = u[5] + (u.k and 0.5 or HORIZON)
            rows[#rows + 1] = u
        end
    end
    for k, p in ipairs(self.d.pulses) do
        local ph = self.phase[k]
        if ph ~= "off" and near_rows(p.rows, hx, hy, PULSE_NEAR) then
            if not ph then                      -- (not dated yet: kept away from)
                for _, r in ipairs(p.rows) do
                    local moves = r[3] ~= 0.0 or r[4] ~= 0.0
                    rows[#rows + 1] = {r[1], r[2], r[3], r[4], t, t + (moves and min(r[6] - r[5], HORIZON) or HORIZON), r[7]}
                end
            else
                local wide = 0.5 * (ph[2] - ph[1]) + PULSE_EDGE
                for n = floor((t - ph[2]) / p.period), floor((t + HORIZON - ph[1]) / p.period) + 1 do
                    local at = 0.5 * (ph[1] + ph[2]) + n * p.period
                    for _, r in ipairs(p.rows) do
                        local a, b = at + r[5] - wide, at + r[6] + wide
                        if b >= t and a <= t + HORIZON then
                            rows[#rows + 1] = {r[1] - r[3] * wide, r[2] - r[4] * wide, r[3], r[4], a, b, r[7]}
                        end
                    end
                end
            end
        end
    end
end

-- ------------------------------------------------------------------------------------------------------ gates (triggers.TriggerRun)
-- L.gates: {parts = {{x0, y0, x1, y1, watch or false}}, list = {the gates}, vals, units, groups: the ground they make together:
-- export_data.gates_lua}. The game says in which state each
-- one is (bits: {[watch] = digit}, glue.lua); without it the state is worked out from where the heroes went.
local G_ = {}
G_.__index = G_
SAI.Gates = G_
local NEAR, SPAN, GATE_EDGE = 1800.0, 9.0, 0.08

local function new_gates(L)
    local g = L.gates
    L.gates_shown = L.gates_shown or {}         -- (the value the ground of the level shows)
    local self = setmetatable({L = L, p = g.list, parts = g.parts, value = {}, since = {}, shown = L.gates_shown, want = {}, coming = {}, entered = {},
                               done = {}, inside = {}, started = false, watched = {}, fields = {}, used = {}, asks = 0, gen0 = L.terrain_gen or 0, box = {}, paints = 0, wanted_at = -1.0,
                               way = setmetatable({}, {__mode = "k"})}, G_)
    for k, p in ipairs(self.p) do
        self.value[k], self.coming[k] = p.start, {}
        self.shown[k] = self.shown[k] or p.shown
        self.want[k] = self.shown[k]
        if p.watch then self.watched[p.watch] = true end
        local d, b = p.discs, {huge, huge, -huge, -huge}
        for q = 1, #d, 3 do
            b[1], b[2], b[3], b[4] = min(b[1], d[q] - d[q + 2]), min(b[2], d[q + 1] - d[q + 2]), max(b[3], d[q] + d[q + 2]), max(b[4], d[q + 1] + d[q + 2])
        end
        self.box[k] = b
    end
    for _, r in ipairs(self.parts) do if r[5] then self.watched[r[5]] = true end end
    return self
end

-- at: flat x, y of the living heroes of the level
function G_:update(t, at, bits)
    local first = not self.started
    self.started = true
    local entered = self.entered
    for q, r in ipairs(self.parts) do
        local here = false
        for i = 1, #at, 2 do
            if r[1] <= at[i] and at[i] < r[3] and r[2] <= at[i + 1] and at[i + 1] < r[4] then here = true break end
        end
        local w = r[5]
        if w and bits and bits[w] then
            if bits[w] ~= 0 then entered[q] = nil
            elseif not entered[q] then entered[q] = (here or not first) and t or -huge end      -- (-huge: before this AI looked)
        elseif here and not self.inside[q] and not (w and entered[q]) then entered[q] = t end
        self.inside[q] = here
    end
    for k, p in ipairs(self.p) do
        local coming = self.coming[k]
        for _, c in ipairs(p.changes) do
            local at_ = -huge
            for _, key in ipairs(c.keys) do
                local full = #key > 0 and -huge or nil
                for _, q in ipairs(key) do full = full and entered[q] and max(full, entered[q]) or nil end
                if full and full > at_ then at_ = full end
            end
            local id = 100 * k + c.v
            if at_ > (self.done[id] or -huge) then
                self.done[id] = at_
                local l = {}
                for _, e in ipairs(coming) do if e[2] ~= c.v then l[#l + 1] = e end end
                l[#l + 1] = {at_ + c.delay, c.v}
                if c.back then l[#l + 1] = {at_ + c.delay + c.back, p.start} end
                table.sort(l, function(a, b) if a[1] ~= b[1] then return a[1] < b[1] end return a[2] < b[2] end)
                coming = l
            end
        end
        local old, bit = self.value[k], p.watch and bits and bits[p.watch]
        if bit then self.value[k] = bit end
        if #coming > 0 then
            local l = {}
            for _, e in ipairs(coming) do
                if bit then
                    if e[1] > t - 1.0 and not (e[2] == bit and e[1] <= t + 0.3) then l[#l + 1] = e end
                elseif e[1] <= t then self.value[k] = e[2]
                else l[#l + 1] = e end
            end
            coming = l
        end
        self.coming[k] = coming
        if self.value[k] ~= old then self.since[k] = t end
        self.want[k] = p.every and p.open[p.course] and p.course or self.value[k]
    end
    -- (the ground to make again: the gate that changed first)
    if not self.painting then
        local first_, at_ = nil, huge
        for k = 1, #self.p do
            if self.want[k] ~= self.shown[k] and (self.since[k] or -huge) < at_ then first_, at_ = k, self.since[k] or -huge end
        end
        if first_ then self:paint(first_) end
    end
end

-- the kind of ground of a unit (gates of the same tiles: the last one says it; kill triggers of the same region: closed (1) when any is)
function G_:kind_of(unit, k, v)
    local kind = 0
    for _, o in ipairs(unit) do
        local own = self.p[o].kind[o == k and v or self.shown[o]] or 0
        kind = unit.any and max(kind, own) or own
    end
    return kind
end

-- the ground of gate k as its value wants it, made in the background, one gate at a time (the first of the jobs): the cells that
-- change, as all the gates are (the edges of two tiles next to each other blend)
function G_:paint(k)
    local L, g, v = self.L, self.L.gates, self.want[k]
    local from, to, mine = {}, {}, nil
    for u, unit in ipairs(g.units) do
        from[u], to[u] = self:kind_of(unit), self:kind_of(unit, k, v)
        if from[u] ~= to[u] then mine = u end
    end
    if not mine then
        self.shown[k] = v
        return
    end
    self.painting = true
    self.paints = self.paints + 1
    SAI.field_job(L, "gate " .. self.paints, function()
        local ch, m = {}, 0
        for _, q in ipairs(g.groups) do
            local step, own, at = 1, nil, 1                 -- (the place in the patterns of the state shown)
            for i, u in ipairs(q.of) do
                if u == mine then own = step end
                at = at + step * from[u]
                step = step * q.n[i]
            end
            if own then
                local new = at + own * (to[mine] - from[mine])
                local code = {}                             -- (pattern: its new code, false: the same as before)
                for i, w in ipairs(q.pats) do
                    local a, b = string.byte(w, at), string.byte(w, new)
                    code[i] = a ~= b and g.vals[b - 64]
                end
                local r = q.runs
                for i = 1, #r, 4 do
                    local c = code[r[i + 3]]
                    if c then
                        for s = 0, r[i + 2] - 1 do
                            m = m + 1
                            ch[m] = {r[i + 1] + s, r[i], c}
                        end
                        SAI.job_spend(0.5 + 0.3 * r[i + 2])
                    elseif i % 64 == 1 then SAI.job_spend(1.0) end
                end
                SAI.job_spend(1.0 + 0.1 * #q.pats)
            end
        end
        SAI.repaint(L, ch)
        self.shown[k], self.painting = v, nil
        SAI.forget_rescues(L)
        return true
    end)
end

-- when gate k is closed, among the times that the ground does not show: {from, to, from, to...}
function G_:closings(k, t)
    local p = self.p[k]
    local shut, stop = not p.open[self.value[k]], t + SPAN
    if p.every and p.open[p.course] then
        local on, off, since = p.every[1], p.every[2], self.since[k]
        if not since then return shut and {t - 1.0, stop} or {} end
        local out, a = {}, shut and since or since + on
        while a < stop do
            out[#out + 1], out[#out + 2] = a - GATE_EDGE, a + off + GATE_EDGE
            a = a + on + off
        end
        return out
    end
    if shut then return self.shown[k] ~= self.want[k] and {t - 1.0, stop} or {} end       -- (its ground is being made)
    for _, e in ipairs(self.coming[k]) do
        if not p.open[e[2]] then return e[1] < stop and {e[1] - GATE_EDGE, stop} or {} end
    end
    return {}
end

function G_:predict(rows, t, hx, hy)
    for k, p in ipairs(self.p) do
        local b = self.box[k]
        if b[1] - NEAR <= hx and hx <= b[3] + NEAR and b[2] - NEAR <= hy and hy <= b[4] + NEAR then
            local c, d = self:closings(k, t), p.discs
            for i = 1, #c, 2 do
                for q = 1, #d, 3 do
                    if hypot(d[q] - hx, d[q + 1] - hy) < NEAR then
                        rows[#rows + 1] = {d[q], d[q + 1], 0.0, 0.0, c[i], c[i + 1], d[q + 2]}
                    end
                end
            end
        end
    end
end

-- is this place on or next to ground that comes and goes?
function G_:beside(x, y)
    for _, p in ipairs(self.p) do
        local d = p.discs
        for q = 1, #d, 3 do if hypot(d[q] - x, d[q + 1] - y) <= d[q + 2] + 48.0 then return true end end
    end
    return false
end

-- the gates that are closed, and stay so until a hero does something
function G_:shut()
    local out = {}
    for k, p in ipairs(self.p) do
        local opens = p.every ~= nil or p.open[self.value[k]] or false
        for _, e in ipairs(self.coming[k]) do opens = opens or p.open[e[2]] or false end
        if not opens then out[#out + 1] = k end
    end
    return out
end

-- the regions (numbers in L.gates.parts) to enter to open these gates
function G_:openers(gates)
    local out, has = {}, {}
    for _, k in ipairs(gates) do
        local best = nil
        for _, c in ipairs(self.p[k].changes) do
            if self.p[k].open[c.v] then
                for _, key in ipairs(c.keys) do
                    local left = {}
                    for _, q in ipairs(key) do if not self.entered[q] or not self.parts[q][5] then left[#left + 1] = q end end
                    if #left > 0 and (not best or #left < #best) then best = left end
                end
            end
        end
        for _, q in ipairs(best or {}) do
            if not has[q] then
                has[q] = true
                out[#out + 1] = q
            end
        end
    end
    return out
end

-- the regions a hero d from the finish has to enter for the gates the course goes through (a gate behind it may well close)
function G_:wanted(d)
    local l = {}
    self.wanted_at = -1.0
    for _, k in ipairs(self:shut()) do
        local at = self.p[k].at
        if at and at <= d + 200.0 then
            l[#l + 1] = k
            if at > self.wanted_at and #self:openers({k}) > 0 then self.wanted_at = at end
        end
    end
    return self:openers(l)
end

-- the closed gates that the way from (x, y) to this goal goes over (kept until a gate changes or the hero is 500 units away). The way
-- goes on beyond the portals: the closed gate of slideme6 level 4 is behind one, what opens it is before. without: {[gate] = true},
-- closed when the field was made (its way goes past them, not over).
-- The cells walked are kept with the gates from there to the goal, a list {gate, the others}: from another place, only the cells before
-- it comes onto a way already walked are (the whole of it each time: up to 10 ms at once, 2026-12-24)
function G_:on_the_way(g, x, y, without)
    local st = self:state()
    local key = st .. ":" .. floor(x / 500.0) .. ":" .. floor(y / 500.0)
    local w = self.way[g]
    if w and w[1] == key then return w[2] end
    local shut, found = self:shut(), {}
    local but = ""
    for k in ipairs(self.p) do if without and without[k] then but = but .. k .. "," end end
    local seen = w and w[3]
    if not (seen and seen.state == st and seen.but == but) then seen = {state = st, but = but} end
    if #shut > 0 then
        local i, j = floor((x - g.gox) / g.cell), floor((y - g.goy) / g.cell)
        local last, L = huge, self.L
        if not self.links then
            self.links = {}                                 -- (cell: where a lane or a portal leads from there)
            local lk = L.lane_links or {}
            for q = 1, #lk, 5 do
                local o = lk[q] * L.gx + lk[q + 1]
                self.links[o] = self.links[o] or {}
                table.insert(self.links[o], {lk[q + 2], lk[q + 3]})
            end
        end
        local links = g.cell == L.cell and g.gox == L.gox and g.goy == L.goy and self.links or {}
        local dist, dw, dh = g.dist, g.dw, g.dh
        local function read(a, b)
            if a < 0 or b < 0 or a >= dw or b >= dh then return huge end
            local o = b * dw + a
            return dist[o >> 10][(o & 1023) + 1]
        end
        local function at(a, b)                             -- (SAI.dist_here in the middle of the cell)
            local d = read(a, b)
            if d < huge then return d end
            return min(read(a + 1, b), read(a, b + 1), read(a + 1, b + 1))
        end
        local cells, list = {}, false
        while i > 0 and j > 0 and i < dw - 1 and j < dh - 1 do
            local best, bi, bj = huge, i, j
            for b = j - 1, j + 1 do
                for a = i - 1, i + 1 do
                    local d = at(a, b)
                    if d < best then best, bi, bj = d, a, b end
                end
            end
            for _, e in ipairs(links[j * L.gx + i] or {}) do
                local d = at(e[2], e[1])
                if d < best then best, bi, bj = d, e[2], e[1] end
            end
            if not (best < last) then break end
            last, i, j = best, bi, bj
            local o = j * dw + i
            if seen[o] ~= nil then list = seen[o] break end
            cells[#cells + 1] = o
        end
        local l = list
        while l do found[l[1]], l = true, l[2] end
        for q = #cells, 1, -1 do
            local o = cells[q]
            local px, py = g.gox + g.cell * (o % dw + 0.5), g.goy + g.cell * (o // dw + 0.5)
            for _, k in ipairs(shut) do
                local b, d = self.box[k], self.p[k].discs
                if not found[k] and not (without and without[k]) and b[1] <= px and px <= b[3] and b[2] <= py and py <= b[4] then
                    for r = 1, #d, 3 do
                        if hypot(d[r] - px, d[r + 1] - py) <= d[r + 2] then
                            found[k], list = true, {k, list}
                            break
                        end
                    end
                end
            end
            seen[o] = list
        end
    end
    local out = {}
    for _, k in ipairs(shut) do if found[k] then out[#out + 1] = k end end
    self.way[g] = {key, out, seen}
    return out
end

-- the gates as they are, those of a timer left out
function G_:state()
    local s = ""
    for k, p in ipairs(self.p) do if not p.every then s = s .. self.value[k] .. "," end end
    return s
end

function G_:signature()
    local n = 0
    for _ in pairs(self.entered) do n = n + 1 end
    return self:state() .. n
end

-- The field towards region q, made in the background: one at a time, at full speed while an AI asks for it (urgent). REGIONS_KEPT at
-- most are kept (up to 1.6 MB each).
local REGIONS_KEPT = 6
function G_:make(q, urgent)
    local L, gen = self.L, self.L.terrain_gen or 0
    if self.busy then
        if urgent and L.fjobs then L.fjobs.first[self.busy] = SAI.FJ_CALLS end
        return
    end
    local r, key = self.parts[q], "region " .. q .. " " .. gen
    self.busy = key
    -- (made beforehand, with the gates as the level starts; once that one was of no use: on the ground as it is)
    local made = L.gates.fields and L.gates.fields[q]
    if self.fields[q] then self.used[q] = true end
    if self.used[q] then made = nil end
    if L.fjobs then L.fjobs.done[key] = nil end                 -- (the fields are kept here: one given up is made again)
    local function closed()
        local c = {}
        for k, p in ipairs(self.p) do if not p.every and not p.open[made and p.shown or not made and self.shown[k]] then c[k] = true end end
        return c
    end
    SAI.field_job(L, key, function()
        local m, before = 0.5 * L.cell, closed()
        -- (thinner than a cell: the cells it touches)
        local function centre(a, b, o) return o + L.cell * (ceil((a - o) / L.cell - 0.5) + 0.5) <= b end
        if centre(r[1], r[3], L.ox) and centre(r[2], r[4], L.oy) then m = 0.0 end
        local f = made and L.made_field(made) or SAI.goal_field(L, function(cx, cy)
            return cx >= r[1] - m and cx <= r[3] + m and cy >= r[2] - m and cy <= r[4] + m
        end, nil)
        local after = closed()
        for k in pairs(before) do if not after[k] then before[k] = nil end end
        self.fields[q] = {gen = made and self.gen0 or gen, field = f, asked = self.asks, closed = before}
        local n, old = 0, nil                                   -- (never one of those the AIs ask for now)
        for k = 1, #self.parts do
            local e = self.fields[k]
            if e then
                n = n + 1
                if k ~= q and e.asked < self.asks and (not old or e.asked < self.fields[old].asked) then old = k end
            end
        end
        if n > REGIONS_KEPT and old then self.fields[old] = nil end
        self.busy = nil
        return true
    end)
    if urgent and L.fjobs and self.busy then L.fjobs.first[key] = SAI.FJ_CALLS end
end

-- how far region q is from here by its field, nil: no way there, or over a closed gate (a field made before the gate closed led against
-- it, for good: slideme6 level 4, 2026-12-23)
function G_:usable(q, x, y)
    local f = self.fields[q]
    local d = f and SAI.dist_here(f.field, x, y) or huge
    if d < huge and #self:on_the_way(f.field, x, y, f.closed) == 0 then return d end
end

-- the one of these regions to make first: the nearest one not made, else one of no use here made on the ground of before a gate changed
-- (not the others: 100 s of background work each on Slideme4 level 8, during which none of the new ones was made)
function G_:missing(regions, x, y)
    local gen, best, bd = self.L.terrain_gen or 0, nil, huge
    for _, q in ipairs(regions) do
        local f, r = self.fields[q], self.parts[q]
        if not f or f.gen ~= gen and not self:usable(q, x, y) then
            local d = hypot(0.5 * (r[1] + r[3]) - x, 0.5 * (r[2] + r[4]) - y) + (f and 1e6 or 0.0)
            if d < bd then best, bd = q, d end
        end
    end
    return best, bd >= 1e6
end

-- the field towards the nearest of these regions (nil: none is ready, or there is no way to those that are), which one, and is one of
-- them still to be made?
function G_:field(regions, x, y)
    local function near()
        local best, bd, bq
        self.asks = self.asks + 1
        for _, q in ipairs(regions) do
            local f = self.fields[q]
            if f then
                f.asked = self.asks
                local d = self:usable(q, x, y)
                if d and (not best or d < bd) then best, bd, bq = f.field, d, q end
            end
        end
        return best, bq
    end
    local todo = self:missing(regions, x, y)
    local best, bq = near()
    if todo then
        self:make(todo, best == nil)
        if not best and not self.busy then best, bq = near() end    -- (in the bench: made at once)
    end
    local unmade = false
    for _, q in ipairs(regions) do unmade = unmade or not self.fields[q] end
    return best, bq, unmade
end

-- ahead of time: the nearest regions that open a closed gate, two of them
function G_:prepare(x, y)
    if self.busy or not SAI.ASYNC then return end
    local on, n = self:openers(self:shut()), 0
    for _, q in ipairs(on) do if self.fields[q] then n = n + 1 end end
    if n < 2 then
        local new = {}
        for _, q in ipairs(on) do if not self.fields[q] then new[#new + 1] = q end end
        local q = self:missing(new, x, y)
        if q then self:make(q, false) end
    end
end

-- ------------------------------------------------------------------------------------------- ground that burns in waves (lava.py)
-- lava: {tick, burn, rest, old, ox, oy, watch, rows ({[row] = {[column] = tiles from the sources}}), reach (export_data.py, reach_lua)}.
-- A tile d tiles from the sources burns from tick d on, for `burn` ticks every burn + rest.
local FRONT, TAIL, TIGHT, SIDE, SURE = 0.5, 0.9, 0.06, 16.0, 0.45
local F_ = {}
F_.__index = F_

-- (LavaClock: when the fire was lit, from the tile next to a source; lit: huge while there is none)
local function new_fire(d)
    return setmetatable({d = d, lit = huge, period = d.tick * (d.burn + d.rest)}, F_)
end

function F_:start(t, bit)
    self.first, self.lit = t, bit and t - self.d.tick - self.d.old or t
end

function F_:off(at, bit)
    return (at - self.lit - self.d.tick * (bit and 1 or 1 + self.d.burn) + 0.5 * self.period) % self.period - 0.5 * self.period
end

local function burning(d, far, age)
    local k = floor(age / d.tick + 1e-6)
    return far > 0 and k >= far and (k - far) % (d.burn + d.rest) < d.burn
end

function F_:update(t, bit)
    bit = bit == 1
    local d = self.d
    if self.t == nil or t < self.t - 0.5 then self:start(t, bit)
    elseif t <= self.t then return
    elseif t - self.t > 0.5 or bit == self.bit then
        if self.lit < huge then
            if burning(d, 1, t - self.lit) ~= bit and min(abs(self:off(t, true)), abs(self:off(t, false))) > SURE then
                if bit then self:start(t, bit) else self.lit = huge end
            end
        elseif bit then self:start(t, bit) end
    else
        local at = 0.5 * (t + self.t)
        local off = self.lit < huge and self:off(at, bit) or huge
        if abs(off) < SURE then self.lit = self.lit + (abs(off) > 0.06 and off or 0.3 * off)
        elseif bit then self.lit = at - d.tick - (at - self.first > d.tick + 0.8 and d.old or 0.0)
        elseif self.lit < self.first - 0.5 * d.old then self.lit = at - d.tick * (1 + d.burn) - d.old
        else self.first, self.lit = t, huge end
    end
    self.t, self.bit = t, bit
end

-- the windows of layers when the goal is out of reach, of the cells of a row of a table (read at the first need)
local function windows(tab, j)
    local w = tab[4][j]
    if type(w) ~= "string" then return w end
    local out, n, i, len = {}, 0, 1, #w
    local byte = string.byte
    while i <= len do
        local c = byte(w, i)
        i = i + 1
        n = n + 1
        if c == 126 then out[n] = {0, tab[2]}
        elseif c == 35 then out[n] = false
        else
            local l = {}
            for q = 1, 2 * (c - 35) do l[q] = (byte(w, i) - 35) * 57 + byte(w, i + 1) - 35 i = i + 2 end
            out[n] = l
        end
    end
    tab[4][j] = out
    return out
end

-- is the goal of this table out of reach from (x, y), `age` s after the fire was lit? (nil: a place the table does not know)
local function late(r, tab, x, y, age)
    local j = floor((y - r.y) / 64.0)
    local runs = r.rows[j]
    if not runs then return nil end
    local i = floor((x - r.x) / 64.0)
    for q = 1, #runs, 3 do
        if runs[q] <= i and i <= runs[q + 1] then
            local l = windows(tab, j)[runs[q + 2] + i - runs[q] + 1]
            if l then
                local n = floor(age / tab[3]) % tab[2]
                for z = 1, #l, 2 do if l[z] <= n and n < l[z + 1] then return true end end
            end
            return false
        end
    end
    return nil
end

local function widest(r, x, y, age)
    for _, tab in ipairs(r.tables) do if not late(r, tab, x, y, age) then return tab end end
    return nil
end

-- the share of its full pace a hero sliding at (x, y) should keep not to run into the wave ahead
function SAI.fire_pace(r, x, y, age)
    if not r or not (age < huge and age > -huge) then return 1.0 end
    local tab = widest(r, x, y, age)
    return tab and tab[1] or r.tables[#r.tables][1]
end

-- (lava.margins)
local function margins_at(d, x, y, age)
    local row = d.rows[floor((y - d.oy) / 128.0 + 0.5)]
    local far = row and row[floor((x - d.ox) / 128.0 + 0.5)]
    if not far then return FRONT, TAIL end
    local since = age - d.tick * far
    if since < 0.0 then return min(FRONT, max(TIGHT, -0.8 * since)), TAIL end
    local period = d.tick * (d.burn + d.rest)
    since = since % period
    local out = since - d.tick * d.burn
    if out < 0.0 then return TIGHT, TIGHT end
    return min(FRONT, max(TIGHT, 0.8 * (period - since))), min(TAIL, max(TIGHT, 0.8 * out))
end

-- for each margin, what fast.lua asks SAI.on_fire about (fast_planner._lava_rows). r: the table of the goal, nil: none
function SAI.fire_rows(d, lit, r, x, y, t, margins)
    local out = {}
    for m, margin in ipairs(margins) do
        local before, after, tab = TIGHT, TIGHT, nil
        if margin > 0.0 then
            before, after = margins_at(d, x, y, t - lit)
            tab = r and widest(r, x, y, t - lit)
        end
        out[m] = {rows = d.rows, ox = d.ox, oy = d.oy, from = lit - before, tick = d.tick, period = d.tick * (d.burn + d.rest),
                  long = d.tick * d.burn + before + after, side = margin > 0.0 and SIDE or 0.0, lit = lit, r = r, tab = tab}
    end
    return out
end

local function hot(f, x, y, t)
    local row = f.rows[floor((y - f.oy) / 128.0 + 0.5)]
    local far = row and row[floor((x - f.ox) / 128.0 + 0.5)]
    if not far then return false end
    local age = t - f.from - f.tick * far
    return age >= 0.0 and age % f.period < f.long
end

function SAI.on_fire(f, x, y, t)
    if hot(f, x, y, t) then return true end
    local e = f.side
    if e > 0.0 and (hot(f, x - e, y, t) or hot(f, x + e, y, t) or hot(f, x, y - e, t) or hot(f, x, y + e, t)) then return true end
    return f.tab ~= nil and late(f.r, f.tab, x, y, t - f.lit) == true
end

-- --------------------------------------------------------------------------------------------------------------- all of them, a level
-- (nil: a level with none)
function SAI.new_extras(L)
    if not (L.gates or L.casters or L.hoppers or L.wander or L.killers or L.lava) then return nil end
    return {gates = L.gates and new_gates(L), shots = L.casters and new_shots(L.casters), hoppers = L.hoppers and new_hoppers(L.hoppers),
            wander = L.wander and new_wander(L.wander), killers = L.killers and new_killers(L.killers),
            fire = L.lava and new_fire(L.lava)}
end

-- seen: what the game shows (engine.lua, P_:observe): monsters, shots, killers, bits, present (flat x, y of the living heroes), heroes
function SAI.extras_observe(X, t, seen)
    if X.shots then X.shots:update(t, seen.shots or {}) end
    if X.hoppers then X.hoppers:update(t, seen.monsters) end
    if X.wander then X.wander:update(t, seen.monsters) end
    local h = seen.heroes
    if X.killers and h and h[1] then X.killers:update(t, seen.killers or {}, h[1], h[2]) end
    if X.gates then X.gates:update(t, seen.present or h or {}, seen.bits) end
    if X.fire and seen.bits then X.fire:update(t, seen.bits[X.fire.d.watch]) end
end

function SAI.extras_rows(X, rows, t, hx, hy)
    if X.shots then X.shots:predict(rows, t, hx, hy) end
    if X.hoppers then X.hoppers:predict(rows, t) end
    if X.wander then X.wander:predict(rows, t, hx, hy) end
    if X.killers then X.killers:predict(rows, t, hx, hy) end
    if X.gates then X.gates:predict(rows, t, hx, hy) end
end
end
