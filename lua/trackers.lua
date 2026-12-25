-- slide_ai in the map: the followers of the monsters that are not two-point patrols (ports of the project's
-- slide_ai/pathmobs.py, live.py, spawners.py, mortars.py). Each predicts straight pieces of the monsters' ways, rows
-- {x0, y0, vx, vy, t0, t1, reach} as the planner takes them (env.lin). Observations: {id, x, y, facing} (MEC ids).

SAI = rawget(_G, "SAI") or {}
local floor, sqrt, abs, min, max, cos, sin, huge = math.floor, math.sqrt, math.abs, math.min, math.max, SAI.cos,
    SAI.sin, math.huge
local DEG = math.pi / 180.0

-- ------------------------------------------------------------------------------------------------ pathmobs.py: loops
local HORIZON = 3.2         -- seconds predicted ahead of the latest observation
local MAX_AGE = 1.5         -- s: a monster not seen for this long is not predicted
local SNAP = 40.0           -- units: an observed position this far from the loop is not that monster
local OWN_HEADING = 20.0    -- degrees: a monster facing within this of its leg goes on from where it is

local Loop = {}
Loop.__index = Loop

-- v: the loop's points (flat x, y; the way back of a string already written out: pathmobs.loop_points)
function SAI.new_loop(v, speed, reach, mid)
    local self = setmetatable({mid = mid, speed = speed, reach = reach, v = v}, Loop)
    local n = #v // 2
    self.n = n
    self.seg, self.len, self.dir, self.cum = {}, {}, {}, {0.0}
    for k = 0, n - 1 do
        local k2 = (k + 1) % n
        local sx, sy = v[2 * k2 + 1] - v[2 * k + 1], v[2 * k2 + 2] - v[2 * k + 2]
        local L = sqrt(sx * sx + sy * sy)
        self.seg[2 * k + 1], self.seg[2 * k + 2] = sx, sy
        self.len[k + 1] = L
        local Lm = max(L, 1e-9)
        self.dir[2 * k + 1], self.dir[2 * k + 2] = sx / Lm, sy / Lm
        self.cum[k + 2] = self.cum[k + 1] + L
    end
    self.total = self.cum[n + 1]
    return self
end

-- np.searchsorted(cum, s, side="right") - 1, clamped to a leg
local function leg_of(self, s)
    local lo, hi = 1, self.n + 1                 -- cum[1..n+1]; the first index whose cum > s
    while lo < hi do
        local mid = (lo + hi) // 2
        if self.cum[mid] > s then hi = mid else lo = mid + 1 end
    end
    local k = lo - 2                             -- (0-based leg)
    return min(max(k, 0), self.n - 1)
end

-- the foot of (x, y) on each leg: t along it, d from it (0-based leg k -> [k + 1])
local function feet(self, x, y)
    local ts, ds = {}, {}
    for k = 0, self.n - 1 do
        local vx, vy = self.v[2 * k + 1], self.v[2 * k + 2]
        local dx, dy = self.dir[2 * k + 1], self.dir[2 * k + 2]
        local t = (x - vx) * dx + (y - vy) * dy
        if t < 0.0 then t = 0.0 elseif t > self.len[k + 1] then t = self.len[k + 1] end
        local fx, fy = x - (vx + dx * t), y - (vy + dy * t)
        ts[k + 1], ds[k + 1] = t, sqrt(fx * fx + fy * fy)
    end
    return ts, ds
end

function Loop:project(x, y, facing)
    local ts, ds = feet(self, x, y)
    local dmin = huge
    for k = 1, self.n do if ds[k] < dmin then dmin = ds[k] end end
    local lim = max(SNAP, dmin + 1.0)
    local a = facing * DEG
    local fx, fy = cos(a), sin(a)
    local best, bv = nil, -huge
    for k = 1, self.n do
        if ds[k] <= lim then
            local v = self.dir[2 * k - 1] * fx + self.dir[2 * k] * fy - 0.01 * ds[k]
            if v > bv then best, bv = k, v end            -- (np.argmax: the first of equal ones)
        end
    end
    if not best then return nil end
    if ds[best] <= SNAP then return self.cum[best] + ts[best] end
    return nil
end

function Loop:foot_distance(x, y)
    local _, ds = feet(self, x, y)
    local m = huge
    for k = 1, self.n do if ds[k] < m then m = ds[k] end end
    return m
end

function Loop:goes_along(x, y, facing, tol, near)
    tol, near = tol or 35.0, near or SNAP
    local _, ds = feet(self, x, y)
    local a = facing * DEG
    local fx, fy = cos(a), sin(a)
    local c = cos(tol * DEG)
    for k = 1, self.n do
        if ds[k] <= near and self.dir[2 * k - 1] * fx + self.dir[2 * k] * fy >= c then return true end
    end
    return false
end

function Loop:rows(s0, t0, duration)
    local out = {}
    local stop = t0 + duration
    if not (self.total > 1e-3) or not (self.speed > 1e-6) or not (s0 == s0) then
        -- (a way of no length (a monster seen with both its ends at one place: DynamicPatrols), or no speed: it stays
        -- where it is. Without this the loop below never ended (each leg 0 long, the time never going on): the game
        -- froze, 2026-12-03)
        if t0 < stop then out[1] = {self.v[1], self.v[2], 0.0, 0.0, t0, stop, self.reach} end
        return out
    end
    local s, t = s0 % self.total, t0
    local k = leg_of(self, s)
    local idle = 0                               -- (legs in a row that took no time: a whole round of them, stop)
    while t < stop do
        local left = self.cum[k + 2] - s
        if left > 1e-6 then
            local dt = min(left / self.speed, stop - t)
            local dx, dy = self.dir[2 * k + 1], self.dir[2 * k + 2]
            local x, y = self.v[2 * k + 1] + dx * (s - self.cum[k + 1]), self.v[2 * k + 2] + dy * (s - self.cum[k + 1])
            out[#out + 1] = {x, y, dx * self.speed, dy * self.speed, t, t + dt, self.reach}
            s = s + dt * self.speed
            local t2 = t + dt
            if t2 > t then idle = 0 else idle = idle + 1 end
            t = t2
        else
            idle = idle + 1
        end
        if idle > self.n + 1 then break end
        k = (k + 1) % self.n
        if k == 0 then s = 0.0 end
    end
    return out
end

-- ------------------------------------------------------------------------------------------- pathmobs.PathTracker
local PT = {}
PT.__index = PT
local SYNTHETIC = 50000000
local CONFIRM_TIME, MAX_MISSES, SPEED_TOL, CONFIRM_SEEN, RETRY = 0.8, 3, 70.0, 6, 1.0

-- loops: list of SAI.new_loop (in the level's order)
function SAI.new_path_tracker(loops)
    local self = setmetatable({loops = loops, index = {}, seen = {}, seen_order = {}, alias = {}, rejected = {},
                               cand = {}, free = {}, free_order = {}}, PT)
    for k, lp in ipairs(loops) do
        self.index[lp.mid] = k
        if lp.mid >= SYNTHETIC then
            self.free[lp.mid] = true
            self.free_order[#self.free_order + 1] = lp.mid
        end
    end
    return self
end

local function any_free(self)
    return next(self.free) ~= nil
end

function PT:pair(mid, t, x, y, facing)
    local best = nil
    for _, lid in ipairs(self.free_order) do
        if self.free[lid] then
            local lp = self.loops[self.index[lid]]
            if lp:project(x, y, facing) ~= nil and lp:goes_along(x, y, facing) then
                local d = lp:foot_distance(x, y)
                if best == nil or d < best[1] then best = {d, lid} end
            end
        end
    end
    local cand = self.cand[mid]
    local arc = best and self.loops[self.index[best[2]]]:project(x, y, facing)
    if cand == nil then
        if best == nil or arc == nil then
            self.rejected[mid] = t
        else
            self.cand[mid] = {best[2], t, 1, 0, t, arc}
        end
        return nil
    end
    if best == nil or best[2] ~= cand[1] or arc == nil then
        cand[4] = cand[4] + 1
        if cand[4] > MAX_MISSES then
            self.rejected[mid] = t
            self.cand[mid] = nil
        end
        return nil
    end
    local lp = self.loops[self.index[best[2]]]
    local moved = (arc - cand[6]) % lp.total
    if moved > 0.5 * lp.total then moved = moved - lp.total end
    local expected = lp.speed * (t - cand[5])
    if t - cand[5] > 0.05 and abs(abs(moved) - expected) > SPEED_TOL + 0.1 * expected then
        self.rejected[mid] = t
        self.cand[mid] = nil
        return nil
    end
    cand[5], cand[6] = t, arc
    cand[3] = cand[3] + 1
    cand[4] = 0
    if t - cand[2] < CONFIRM_TIME or cand[3] < CONFIRM_SEEN then return nil end
    self.free[best[2]] = nil
    self.cand[mid] = nil
    self.alias[mid] = best[2]
    return best[2]
end

function PT:update(t, obs)
    for _, o in ipairs(obs) do
        local mid, x, y, facing = o[1], o[2], o[3], o[4]
        local lid = self.alias[mid] or mid
        local go = true
        if lid == mid and self.index[mid] == nil then
            if not any_free(self) or t - (self.rejected[mid] or -huge) < RETRY then
                go = false
            else
                lid = self:pair(mid, t, x, y, facing)
                if lid == nil then go = false end
            end
        end
        if go then
            local k = self.index[lid]
            if k ~= nil then
                local old = self.seen[lid]
                if not (old ~= nil and t <= old[1]) then
                    local s = self.loops[k]:project(x, y, facing)
                    if s ~= nil then
                        if old == nil then self.seen_order[#self.seen_order + 1] = lid end
                        self.seen[lid] = {t, s, x, y, facing}
                    end
                end
            end
        end
    end
end

-- the observations of the monsters not followed here
function PT:others(obs)
    if next(self.alias) == nil and next(self.cand) == nil then return obs end
    local out = {}
    for _, o in ipairs(obs) do
        if self.alias[o[1]] == nil and self.cand[o[1]] == nil then out[#out + 1] = o end
    end
    return out
end

function PT:predict(t)
    local rows = {}
    for _, mid in ipairs(self.seen_order) do
        local sn = self.seen[mid]
        local ts, s, x, y, facing = sn[1], sn[2], sn[3], sn[4], sn[5]
        if t - ts <= MAX_AGE then
            local lp = self.loops[self.index[mid]]
            local out = lp:rows(s, ts, (t - ts) + HORIZON)
            if #out > 0 then
                local r = out[1]
                local a = facing * DEG
                local fx, fy = cos(a), sin(a)
                local v = sqrt(r[3] * r[3] + r[4] * r[4])
                if v > 1e-6 and (fx * r[3] + fy * r[4]) / v >= cos(OWN_HEADING * DEG) then
                    out[1] = {x, y, fx * v, fy * v, r[5], r[6], r[7]}
                end
            end
            for _, r in ipairs(out) do rows[#rows + 1] = r end
        end
    end
    return rows
end

-- -------------------------------------------------------------------------------- live.MoverTracker (spawned monsters)
-- An ordered table (the order of a Python dict): keys in the order first set, removed ones dropped.
local function odict()
    return {keys = {}, vals = {}}
end
local function oset(d, k, v)
    if d.vals[k] == nil then d.keys[#d.keys + 1] = k end
    d.vals[k] = v
end
local function odel(d, ks)
    local gone = {}
    for _, k in ipairs(ks) do gone[k] = true; d.vals[k] = nil end
    local keep = {}
    for _, k in ipairs(d.keys) do if not gone[k] then keep[#keep + 1] = k end end
    d.keys = keep
end
SAI.odict, SAI.oset, SAI.odel = odict, oset, odel

local FORGET, JUMP, KIND_SLACK, KIND_SPEED = 0.4, 120.0, 8.0, 0.15
local EXIT_SLACK = 24.0
SAI.EXIT_SLACK = EXIT_SLACK
local MT_ = {}
MT_.__index = MT_

-- regions: {{x1, y1, x2, y2}}; ways: the way each one's monsters go ({x, y}, a unit vector; false: not known); kinds: {{rect = {x1, y1, x2, y2}, speed = , reach = }} (spawners.spawn_kinds)
function SAI.new_mover_tracker(regions, speed, reach, kinds, ways)
    return setmetatable({regions = regions or {}, ways = ways or {}, speed = speed or 375.0, reach = reach or 40.0, kinds = kinds or {},
                         units = odict(), t = 0.0}, MT_)
end

function MT_:kind(x, y, v)
    local inside = {}
    local s = KIND_SLACK
    for _, k in ipairs(self.kinds) do
        local r = k.rect
        if r[1] - s <= x and x <= r[3] + s and r[2] - s <= y and y <= r[4] + s then inside[#inside + 1] = k end
    end
    if #inside == 0 then return self.speed, self.reach end
    if v ~= nil then
        local same = {}
        for _, k in ipairs(inside) do
            if abs(k.speed - v) <= KIND_SPEED * k.speed then same[#same + 1] = k end
        end
        if #same > 0 then inside = same end
    end
    local best = inside[1]
    for i = 2, #inside do
        if inside[i].reach > best.reach then best = inside[i] end        -- (max: the first of equal ones)
    end
    return best.speed, best.reach
end

-- obs: {handle, x, y, facing}
function MT_:update(t, obs)
    self.t = max(self.t, t)
    for _, o in ipairs(obs) do
        local hid, x, y, facing = o[1], o[2], o[3], o[4]
        local u = self.units.vals[hid]
        if not (u ~= nil and t <= u[1]) then
            if u == nil or t - u[1] > FORGET or sqrt((x - u[2]) * (x - u[2]) + (y - u[3]) * (y - u[3])) > JUMP then
                local a = facing * DEG
                local speed = self:kind(x, y)
                oset(self.units, hid, {t, x, y, speed * cos(a), speed * sin(a), false})
            else
                local dt = t - u[1]
                local vx, vy = (x - u[2]) / dt, (y - u[3]) / dt
                if u[6] then vx, vy = 0.5 * (vx + u[4]), 0.5 * (vy + u[5]) end
                oset(self.units, hid, {t, x, y, vx, vy, true})
            end
        end
    end
    local old = {}
    for _, h in ipairs(self.units.keys) do
        if self.t - self.units.vals[h][1] > FORGET then old[#old + 1] = h end
    end
    if #old > 0 then odel(self.units, old) end
end

-- When a monster vanishes: at the end of its own area (one whose monsters go its way; of several, the farthest end). Where two areas
-- overlap it was taken for gone at the end of the other one (Impossible Slide level 4: 4 of the 5 deaths on spawned monsters)
function MT_:exit_time(x, y, vx, vy)
    local first, own = 3.0, nil
    local main_x = abs(vx) >= abs(vy)
    local s, v8 = KIND_SLACK, 0.8 * sqrt(vx * vx + vy * vy)
    for i, r in ipairs(self.regions) do
        local x1, y1, x2, y2 = r[1], r[2], r[3], r[4]
        if x1 - s <= x and x <= x2 + s and y1 - s <= y and y <= y2 + s then
            local pos, v, lo, hi
            if main_x then pos, v, lo, hi = x, vx, x1, x2 else pos, v, lo, hi = y, vy, y1, y2 end
            local out = 3.0
            if v > 1e-6 then out = min(3.0, max((hi + EXIT_SLACK - pos) / v, 0.0))
            elseif v < -1e-6 then out = min(3.0, max((lo - EXIT_SLACK - pos) / v, 0.0)) end
            first = min(first, out)
            local w = self.ways[i]
            if w and w[1] * vx + w[2] * vy > v8 then own = max(own or 0.0, out) end
        end
    end
    return own or first
end

function MT_:predict()
    local rows = {}
    for _, h in ipairs(self.units.keys) do
        local u = self.units.vals[h]
        local t, x, y, vx, vy, measured = u[1], u[2], u[3], u[4], u[5], u[6]
        local _, reach = self:kind(x, y, measured and sqrt(vx * vx + vy * vy) or nil)
        rows[#rows + 1] = {x, y, vx, vy, t, t + self:exit_time(x, y, vx, vy), reach}
    end
    return rows
end

-- --------------------------------------------------------------------------------------------- spawners.Spawner
local LINE_INSET = 4.0
local SP_ = {}
SP_.__index = SP_

-- d: {rect = {x0, y0, x1, y1}, angle, period, amount, fixed (nil: random), speed, reach, tilted}
function SAI.new_spawner(d)
    local s = setmetatable({rect = d.rect, angle = d.angle, period = d.period, amount = d.amount, fixed = d.fixed,
                            speed = d.speed, reach = d.reach, tilted = d.tilted and true or false}, SP_)
    local x0, y0, x1, y1 = s.rect[1], s.rect[2], s.rect[3], s.rect[4]
    local a = s.angle * DEG
    s.horizontal = s.angle == 0.0 or s.angle == 180.0
    if s.tilted then
        s.frame = {0.5 * (x0 + x1), 0.5 * (y0 + y1), cos(a), sin(a), x1 - x0, y1 - y0}
        s.ux, s.uy = cos(a), sin(a)
        s.length = s.frame[5]
        local half = 0.5 * s.frame[6] - LINE_INSET
        if half > 0 then s.lo, s.hi = -half, half else s.lo, s.hi = 0.0, 0.0 end
    else
        local ux, uy = SAI.rint(cos(a)), SAI.rint(sin(a))
        s.frame = {0.5 * (x0 + x1), 0.5 * (y0 + y1), ux * 1.0, uy * 1.0, s.horizontal and (x1 - x0) or (y1 - y0),
                   s.horizontal and (y1 - y0) or (x1 - x0)}
        s.ux, s.uy = ux * 1.0, uy * 1.0
        s.length = s.horizontal and (x1 - x0) or (y1 - y0)
        local lo, hi
        if s.horizontal then lo, hi = y0 + LINE_INSET, y1 - LINE_INSET else lo, hi = x0 + LINE_INSET, x1 - LINE_INSET end
        if hi < lo then lo = (lo + hi) / 2.0; hi = lo end
        s.lo, s.hi = lo, hi
    end
    return s
end

function SP_:along_side(x, y)
    local f = self.frame
    local dx, dy = x - f[1], y - f[2]
    return dx * f[3] + dy * f[4] + 0.5 * f[5], -dx * f[4] + dy * f[3]
end

function SP_:start_point(side)
    if self.tilted then
        local f = self.frame
        local back = 0.5 * f[5] - LINE_INSET
        return f[1] - f[3] * back - f[4] * side, f[2] - f[4] * back + f[3] * side
    end
    local x0, y0, x1, y1 = self.rect[1], self.rect[2], self.rect[3], self.rect[4]
    if self.angle == 0.0 then return x0 + LINE_INSET, side end
    if self.angle == 180.0 then return x1 - LINE_INSET, side end
    if self.angle == 90.0 then return side, y0 + LINE_INSET end
    return side, y1 - LINE_INSET
end

function SP_:locate(x, y)
    if self.tilted then return self:along_side(x, y) end
    local x0, y0, x1, y1 = self.rect[1], self.rect[2], self.rect[3], self.rect[4]
    if self.angle == 0.0 then return x - x0, y end
    if self.angle == 180.0 then return x1 - x, y end
    if self.angle == 90.0 then return y - y0, x end
    return y1 - y, x
end

function SP_:contains(x, y, slack)
    slack = slack or 8.0
    if self.tilted then
        local a, b = self:along_side(x, y)
        return -slack <= a and a <= self.length + slack and abs(b) <= 0.5 * self.frame[6] + slack
    end
    local r = self.rect
    return r[1] - slack <= x and x <= r[3] + slack and r[2] - slack <= y and y <= r[4] + slack
end

function SP_:next_side(side, sign)
    sign = sign or 1.0
    local lo, hi = self.lo, self.hi
    local span = hi - lo
    if not (span > 1e-6) then return lo end
    local s = side + sign * self.fixed
    -- (a side not finite, or very far out: put back at once; the loops below then make at most a step or two)
    if not (s == s) or s == huge or s == -huge then return lo end
    if s > hi + 4 * span or s < lo - 4 * span then s = lo + (s - lo) % span end
    while s > hi + 1e-6 do s = s - span end
    while s < lo - 1e-6 do s = s + span end
    return s
end

function SP_:row(side, t0)
    local x, y = self:start_point(side)
    return {x, y, self.ux * self.speed, self.uy * self.speed, t0,
            t0 + (self.length - LINE_INSET + EXIT_SLACK) / self.speed, self.reach}
end

-- ---------------------------------------------------------------------------------------- spawners.SpawnerModel
local TOL = 6.0
local SM_ = {}
SM_.__index = SM_

-- spawners: list of SAI.new_spawner (the level's, in its order)
function SAI.new_spawner_model(spawners, horizon)
    local self = setmetatable({spawners = {}, horizon = horizon or 3.0, last = {}}, SM_)
    local narrow = {}
    for _, s in ipairs(spawners) do
        if s.fixed == nil and s.hi - s.lo <= 2.0 * TOL then
            narrow[#narrow + 1] = SAI.new_spawner({rect = s.rect, angle = s.angle, period = s.period, amount = s.amount,
                                                   fixed = 0.0, speed = s.speed, reach = s.reach, tilted = s.tilted})
        end
    end
    for _, s in ipairs(spawners) do
        if s.fixed ~= nil and s.period < huge then self.spawners[#self.spawners + 1] = s end
    end
    for _, s in ipairs(narrow) do
        if s.period < huge then self.spawners[#self.spawners + 1] = s end
    end
    return self
end

function SM_:same(s, a, b)
    local span = s.hi - s.lo
    if span <= 1e-6 then return abs(a - b) <= TOL end
    local d = abs(a - b) % span
    return min(d, span - d) <= TOL
end

function SM_:ordered(s, sides, sign)
    local n = s.amount
    for fi, first in ipairs(sides) do
        local seq, cur = {first}, first
        local left = {}
        for i, v in ipairs(sides) do if i ~= fi then left[#left + 1] = v end end
        while #seq < n do
            local nxt = s:next_side(cur, sign)
            local hit = nil
            for i, v in ipairs(left) do
                if self:same(s, v, nxt) then hit = i break end
            end
            if not hit then break end
            seq[#seq + 1] = left[hit]
            cur = left[hit]
            table.remove(left, hit)
        end
        if #seq == n then return seq end
    end
    return nil
end

-- units: the mover tracker's units (an ordered table: handle -> {t, x, y, vx, vy, measured})
function SM_:update(units)
    for k, s in ipairs(self.spawners) do
        local born = {}
        for _, h in ipairs(units.keys) do
            local u = units.vals[h]
            local t, x, y, vx, vy = u[1], u[2], u[3], u[4], u[5]
            if s:contains(x, y) and vx * s.ux + vy * s.uy > 0.5 * s.speed then
                local along, side = s:locate(x, y)
                born[#born + 1] = {t - (along - LINE_INSET) / s.speed, side}
            end
        end
        if #born >= 2 * s.amount then
            table.sort(born, function(a, b)
                if a[1] ~= b[1] then return a[1] < b[1] end
                return a[2] < b[2]
            end)
            local waves = {{born[1]}}
            for i = 2, #born do
                local b = born[i]
                local w = waves[#waves]
                if b[1] - w[1][1] < 0.35 * s.period then w[#w + 1] = b else waves[#waves + 1] = {b} end
            end
            if #waves >= 2 and #waves[#waves] >= s.amount and #waves[#waves - 1] >= s.amount then
                local function mean(w)
                    local m = 0.0
                    for _, b in ipairs(w) do m = m + b[1] end
                    return m / #w
                end
                local t_last, t_prev = mean(waves[#waves]), mean(waves[#waves - 1])
                if abs((t_last - t_prev) - s.period) <= 0.25 * s.period then
                    for _, sign in ipairs({1.0, -1.0}) do
                        local sides_new, sides_old = {}, {}
                        for _, b in ipairs(waves[#waves]) do sides_new[#sides_new + 1] = b[2] end
                        for _, b in ipairs(waves[#waves - 1]) do sides_old[#sides_old + 1] = b[2] end
                        local new = self:ordered(s, sides_new, sign)
                        local old = self:ordered(s, sides_old, sign)
                        if new and old and self:same(s, s:next_side(old[#old], sign), new[1]) then
                            self.last[k] = {t_last, new[#new], sign}
                            break
                        end
                    end
                end
            end
        end
    end
end

function SM_:predict(t)
    local rows = {}
    for k, s in ipairs(self.spawners) do
        local L = self.last[k]
        if L then
            local t_last, side, sign = L[1], L[2], L[3]
            if not (s.period > 1e-3) or t - t_last > 4.0 * s.period then
                -- (no period (a spawner's data): not predicted; the loop below would never end)
                self.last[k] = nil
            else
                local tw = t_last + s.period
                local rounds = 0
                while tw <= t + self.horizon and rounds < 1000 do
                    rounds = rounds + 1
                    local lo, hi = s.lo, s.hi
                    for _ = 1, s.amount do
                        side = s:next_side(side, sign)
                        local row = s:row(side, tw)
                        if row[6] > t then
                            rows[#rows + 1] = row
                            if hi - side < TOL then rows[#rows + 1] = s:row(side - (hi - lo), tw)
                            elseif side - lo < TOL then rows[#rows + 1] = s:row(side + (hi - lo), tw) end
                        end
                    end
                    tw = tw + s.period
                end
            end
        end
    end
    return rows
end

-- ------------------------------------------------------------------------------------------- live.CircleTracker
-- Rings of monsters turning round a (hidden) central monster; a ring may travel with its central monster (a path), or
-- be carried by a monster of another ring. The angle of each monster is fitted to its own sightings.
local SEG, C_HORIZON, NEAR = 0.25, 3.0, 2200.0
local MOVING_AHEAD, MOVING_STALE = 1.0, 0.4
local CENTRE_FIT_MIN, CENTRE_FIT_RADIUS, CENTRE_SMOOTH, CENTRE_SMOOTH_GAP = 3, 20.0, 0.3, 60.0
local TURN_CLEAR, REFIT_POINTS, REFIT_RADIUS = 60.0, 12, 30.0
local RAD = 180.0 / math.pi
local CT_ = {}
CT_.__index = CT_

-- least squares circle through points {{x, y}}: (x - a)^2 + (y - b)^2 = r^2 as A [a, b, k] = |p|^2 (np.linalg.lstsq);
-- returns its centre and its radius, or nil. (Counted from the first point: Warcraft's numbers have 32 bits, and the squares of the
-- map's own coordinates put the centre 4 units away, 15 at worst: 2026-12-24)
local function fit_circle(pts)
    local s = {0, 0, 0, 0, 0, 0, 0, 0, 0}         -- A^T A (3 x 3)
    local v = {0, 0, 0}                           -- A^T b
    local x0, y0 = pts[1][1], pts[1][2]
    for _, p in ipairs(pts) do
        local px, py = p[1] - x0, p[2] - y0
        local r = {2.0 * px, 2.0 * py, 1.0}
        local b = px * px + py * py
        for i = 1, 3 do
            v[i] = v[i] + r[i] * b
            for j = 1, 3 do s[3 * (i - 1) + j] = s[3 * (i - 1) + j] + r[i] * r[j] end
        end
    end
    -- Gauss elimination with partial pivoting
    local M = {{s[1], s[2], s[3], v[1]}, {s[4], s[5], s[6], v[2]}, {s[7], s[8], s[9], v[3]}}
    for c = 1, 3 do
        local piv = c
        for r = c + 1, 3 do if abs(M[r][c]) > abs(M[piv][c]) then piv = r end end
        if abs(M[piv][c]) < 1e-12 then return nil end
        M[c], M[piv] = M[piv], M[c]
        for r = c + 1, 3 do
            local f = M[r][c] / M[c][c]
            for k = c, 4 do M[r][k] = M[r][k] - f * M[c][k] end
        end
    end
    local x = {0, 0, 0}
    for r = 3, 1, -1 do
        local acc = M[r][4]
        for k = r + 1, 3 do acc = acc - M[r][k] * x[k] end
        x[r] = acc / M[r][r]
    end
    return x0 + x[1], y0 + x[2], sqrt(max(x[3] + x[1] * x[1] + x[2] * x[2], 0.0))
end
SAI.fit_circle = fit_circle

-- circles: {{cx, cy, radius, main, ids = {...}, omega, path = SAI.new_loop or nil}}; reach; moving: ids followed alone;
-- id_reach: {[id] = reach} (0: touches nobody)
function SAI.new_circle_tracker(circles, reach, moving, id_reach)
    local self = setmetatable({c = {}, reach = reach, index = {}, moving_ids = {}, moving_order = {}, mov = odict(),
                               id_reach = id_reach or {}}, CT_)
    for ci, c0 in ipairs(circles) do
        local c = {cx = c0.cx, cy = c0.cy, radius = c0.radius, main = c0.main, ids = c0.ids, omega = c0.omega,
                   path = c0.path, base0 = nil}
        c.spacing = 360.0 / max(1, #c.ids)
        self.c[ci] = c
        for j, mid in ipairs(c.ids) do self.index[mid] = {ci, j - 1} end
    end
    for ci, c in ipairs(self.c) do
        local parent = self.index[c.main]
        if parent ~= nil and parent[1] ~= ci then c.parent = parent end
    end
    local function alone(mid)
        if not self.moving_ids[mid] then
            self.moving_ids[mid] = true
            self.moving_order[#self.moving_order + 1] = mid
        end
    end
    for _, mid in ipairs(moving or {}) do alone(mid) end
    -- (one monster turning wide round a centre that goes along a path: nothing tells where the centre is)
    for _, c in ipairs(self.c) do if c.path and #c.ids == 1 and c.radius > CENTRE_FIT_RADIUS then alone(c.ids[1]) end end
    return self
end

function CT_:member_reach(mid)
    local r = self.id_reach[mid]
    if r == nil then return self.reach end
    return r
end

function CT_:placed(c, j)
    local ph = c.phase
    if not ph or ph[j] == nil then return false end
    if c.parent then return self:placed(self.c[c.parent[1]], c.parent[2]) end
    return c.path == nil or c.s0 ~= nil
end

local function moves(c) return c.path ~= nil or c.parent ~= nil end

function CT_:centre(c, t)
    local parent = c.parent
    if parent ~= nil then
        local pc = self.c[parent[1]]
        if not self:placed(pc, parent[2]) then return c.cx, c.cy end
        return self:position(pc, parent[2], t)
    end
    local path = c.path
    if path == nil or c.s0 == nil then return c.cx, c.cy end
    local s = c.s0 + (c.speed or path.speed) * (t - c.t0)
    s = s % path.total
    local k = 0
    do                                  -- Loop.at
        local lo, hi = 1, path.n + 1
        while lo < hi do
            local mid = (lo + hi) // 2
            if path.cum[mid] > s then hi = mid else lo = mid + 1 end
        end
        k = min(max(lo - 2, 0), path.n - 1)
    end
    return path.v[2 * k + 1] + path.dir[2 * k + 1] * (s - path.cum[k + 1]),
        path.v[2 * k + 2] + path.dir[2 * k + 2] * (s - path.cum[k + 1])
end

function CT_:clear_of_turns(path, x, y)
    local m = huge
    for k = 0, path.n - 1 do
        local d = sqrt((path.v[2 * k + 1] - x) * (path.v[2 * k + 1] - x) + (path.v[2 * k + 2] - y) * (path.v[2 * k + 2] - y))
        if d < m then m = d end
    end
    return m > TURN_CLEAR
end

-- the centre and the radius of a ring from its monsters seen together: the middle of two face to face, a monster that turns so near the
-- centre that it will do for it, else the circle through them
local function ring_centre(c, pts)
    if #c.ids == 2 and #pts == 2 then
        local dx, dy = 0.5 * (pts[2][1] - pts[1][1]), 0.5 * (pts[2][2] - pts[1][2])
        return pts[1][1] + dx, pts[1][2] + dy, sqrt(dx * dx + dy * dy)
    end
    if #c.ids == 1 and c.radius <= CENTRE_FIT_RADIUS then return pts[1][1], pts[1][2], c.radius end
    if #pts < CENTRE_FIT_MIN then return nil end
    return fit_circle(pts)
end

function CT_:fit_moving_centre(c, t, pts)
    local a, bb, r = ring_centre(c, pts)
    if a == nil or abs(r - c.radius) > CENTRE_FIT_RADIUS then return end
    local path = c.path
    local last = c.fit
    if last ~= nil and t - last[1] > 0.4 then last = nil end
    local facings
    if last ~= nil and t > last[1] and sqrt((a - last[2]) * (a - last[2]) + (bb - last[3]) * (bb - last[3])) > 1.0 then
        facings = {SAI.atan(bb - last[3], a - last[2]) * RAD}
    else
        local kb, db = 0, huge
        for q = 0, path.n - 1 do
            local d = sqrt((path.v[2 * q + 1] - a) * (path.v[2 * q + 1] - a) + (path.v[2 * q + 2] - bb) * (path.v[2 * q + 2] - bb))
            if d < db then kb, db = q, d end
        end
        local q = min(kb, path.n - 1)
        local f0 = SAI.atan(path.dir[2 * q + 2], path.dir[2 * q + 1]) * RAD
        facings = {f0, f0 + 180.0}
    end
    if last ~= nil and t - last[1] > 0.03 and t - last[1] < 0.4 and self:clear_of_turns(path, a, bb)
            and self:clear_of_turns(path, last[2], last[3]) then
        local v = sqrt((a - last[2]) * (a - last[2]) + (bb - last[3]) * (bb - last[3])) / (t - last[1])
        local v0 = c.speed or path.speed
        if 0.7 * path.speed < v and v < 1.3 * path.speed then c.speed = 0.9 * v0 + 0.1 * v end
    end
    local cands = {}
    for _, f in ipairs(facings) do
        local x = path:project(a, bb, f)
        if x ~= nil then cands[#cands + 1] = x end
    end
    c.fit = {t, a, bb}
    if #cands == 0 then return end
    local s_now = cands[1]
    if c.s0 ~= nil then
        local pred = (c.s0 + (c.speed or path.speed) * (t - c.t0)) % path.total
        local function gap(x)
            local d = (x - pred) % path.total
            if d > 0.5 * path.total then return d - path.total end
            return d
        end
        local bg = abs(gap(cands[1]))
        for i = 2, #cands do
            if abs(gap(cands[i])) < bg then s_now, bg = cands[i], abs(gap(cands[i])) end
        end
        local g = gap(s_now)
        if abs(g) < CENTRE_SMOOTH_GAP then s_now = (pred + CENTRE_SMOOTH * g) % path.total end
    end
    c.s0, c.t0 = s_now, t
    local cx, cy
    do
        local s = s_now % path.total
        local lo, hi = 1, path.n + 1
        while lo < hi do
            local mid = (lo + hi) // 2
            if path.cum[mid] > s then hi = mid else lo = mid + 1 end
        end
        local q = min(max(lo - 2, 0), path.n - 1)
        cx = path.v[2 * q + 1] + path.dir[2 * q + 1] * (s - path.cum[q + 1])
        cy = path.v[2 * q + 2] + path.dir[2 * q + 2] * (s - path.cum[q + 1])
    end
    c.cx, c.cy = cx, cy
end

function CT_:fit_carried_centre(c, t, pts)
    if #pts < CENTRE_FIT_MIN then return end
    local a, bb, r = fit_circle(pts)
    if a == nil or abs(r - c.radius) > CENTRE_FIT_RADIUS then return end
    local pci, pj = c.parent[1], c.parent[2]
    local pc = self.c[pci]
    local pcx, pcy = self:centre(pc, t)
    if abs(sqrt((a - pcx) * (a - pcx) + (bb - pcy) * (bb - pcy)) - pc.radius) > 60.0 then return end
    local ang = (SAI.atan(bb - pcy, a - pcx) * RAD - pc.omega * t) % 360.0
    pc.phase = pc.phase or {}
    local old = pc.phase[pj] or ang
    local diff = (ang - old + 180.0) % 360.0 - 180.0
    pc.phase[pj] = (old + 0.3 * diff) % 360.0
    pc.seen = true
end

function CT_:refit(c)
    local pts = c.off
    if #pts < REFIT_POINTS then return end
    local a, bb, r = fit_circle(pts)
    if a ~= nil then
        local res = {}
        for i, p in ipairs(pts) do res[i] = abs(sqrt((p[1] - a) * (p[1] - a) + (p[2] - bb) * (p[2] - bb)) - r) end
        table.sort(res)
        local n = #res
        local med = (n % 2 == 1) and res[(n + 1) // 2] or 0.5 * (res[n // 2] + res[n // 2 + 1])
        if abs(r - c.radius) <= REFIT_RADIUS and med < 5.0 then
            c.cx, c.cy = a, bb
            c.phase = nil
            c.refit = (c.refit or 0) + 1
        end
    end
    c.off = {}
end

function CT_:follow_moving(t, obs)
    for _, o in ipairs(obs) do
        local mid, x, y = o[1], o[2], o[3]
        if self.moving_ids[mid] then
            local u = self.mov.vals[mid]
            if u ~= nil and t - u[1] > 0.0 and t - u[1] < 0.5 and sqrt((x - u[2]) * (x - u[2]) + (y - u[3]) * (y - u[3])) < 120.0 then
                local dt = t - u[1]
                local vx, vy = (x - u[2]) / dt, (y - u[3]) / dt
                oset(self.mov, mid, {t, x, y, 0.5 * (vx + u[4]), 0.5 * (vy + u[5])})
            elseif u == nil or t > u[1] then
                oset(self.mov, mid, {t, x, y, 0.0, 0.0})
            end
        end
    end
end

function CT_:update(t, obs)
    if next(self.moving_ids) ~= nil then self:follow_moving(t, obs) end
    local moving_pts, order = {}, {}
    for _, o in ipairs(obs) do
        local v = self.index[o[1]]
        if v ~= nil and moves(self.c[v[1]]) then
            if not moving_pts[v[1]] then
                moving_pts[v[1]] = {}
                order[#order + 1] = v[1]
            end
            local l = moving_pts[v[1]]
            l[#l + 1] = {o[2], o[3]}
        end
    end
    for _, ci in ipairs(order) do
        if self.c[ci].path ~= nil then
            self:fit_moving_centre(self.c[ci], t, moving_pts[ci])
        else
            self:fit_carried_centre(self.c[ci], t, moving_pts[ci])
        end
    end
    for _, o in ipairs(obs) do
        local mid, x, y = o[1], o[2], o[3]
        local v = self.index[mid]
        if v ~= nil then
            local ci, j = v[1], v[2]
            local c = self.c[ci]
            if moves(c) then
                local skip = (c.path ~= nil and c.s0 == nil)
                    or (c.parent ~= nil and not self:placed(self.c[c.parent[1]], c.parent[2]))
                if not skip then
                    local cx, cy = self:centre(c, t)
                    if abs(sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)) - c.radius) <= 60 then
                        local ang = SAI.atan(y - cy, x - cx) * RAD
                        local b = (ang - c.omega * t) % 360.0
                        c.phase = c.phase or {}
                        local old = c.phase[j] or b
                        local diff = (b - old + 180.0) % 360.0 - 180.0
                        c.phase[j] = (old + 0.3 * diff) % 360.0
                        c.seen = true
                    end
                end
            elseif abs(sqrt((x - c.cx) * (x - c.cx) + (y - c.cy) * (y - c.cy)) - c.radius) > 60 then
                c.off = c.off or {}
                local off = c.off
                if #off == 0 or sqrt((x - off[#off][1]) * (x - off[#off][1]) + (y - off[#off][2]) * (y - off[#off][2])) > 40.0 then
                    off[#off + 1] = {x, y}
                    if #off >= REFIT_POINTS then self:refit(c) end
                end
            else
                local ang = SAI.atan(y - c.cy, x - c.cx) * RAD
                local b = (ang - c.omega * t) % 360.0
                c.phase = c.phase or {}
                if c.phase[j] == nil then
                    c.phase[j] = b
                else
                    local diff = (b - c.phase[j] + 180.0) % 360.0 - 180.0
                    c.phase[j] = (c.phase[j] + 0.3 * diff) % 360.0
                end
                c.seen = true
            end
        end
    end
end

-- j: 0-based place of the monster in its ring
function CT_:position(c, j, t)
    local ph = c.phase
    local p
    if ph and ph[j] ~= nil then p = ph[j] else p = (c.base0 or 0.0) + j * c.spacing end
    local a = (p + c.omega * t) * DEG
    local cx, cy = self:centre(c, t)
    return cx + c.radius * cos(a), cy + c.radius * sin(a)
end

-- {[k] = {xs, ys}} (k: 1-based index in pad_ids) of the jump pads that are monsters of a ring seen turning
function CT_:pad_positions(pad_ids, times)
    local out = {}
    local where = {}
    for _, c in ipairs(self.c) do
        if c.seen ~= nil then
            for j, mid in ipairs(c.ids) do where[mid] = {c, j - 1} end
        end
    end
    local any = false
    for k, mid in ipairs(pad_ids) do
        local cj = where[mid]
        if cj ~= nil then
            local c, j = cj[1], cj[2]
            if c.phase and c.phase[j] ~= nil then
                local xs, ys = {}, {}
                for i, t in ipairs(times) do xs[i], ys[i] = self:position(c, j, t) end
                out[k] = {xs, ys}
                any = true
            end
        end
    end
    return any and out or nil
end

function CT_:predict(t, hx, hy)
    local rows = {}
    if next(self.moving_ids) ~= nil then
        for _, mid in ipairs(self.mov.keys) do
            local u = self.mov.vals[mid]
            local r = self:member_reach(mid)
            if t - u[1] <= MOVING_STALE and r > 0.0 then
                rows[#rows + 1] = {u[2], u[3], u[4], u[5], u[1], u[1] + MOVING_AHEAD, r}
            end
        end
    end
    local n = SAI.rint(C_HORIZON / SEG)
    for _, c in ipairs(self.c) do
        if c.seen ~= nil then
            local cx, cy = self:centre(c, t)
            local far = hx ~= nil and sqrt((hx - cx) * (hx - cx) + (hy - cy) * (hy - cy)) > c.radius + NEAR
            local unplaced = c.parent ~= nil and not self:placed(self.c[c.parent[1]], c.parent[2])
            if not far and not unplaced then
                local ph = c.phase
                for j = 0, #c.ids - 1 do
                    if ph and ph[j] ~= nil then
                        local r = self:member_reach(c.ids[j + 1])
                        if r > 0.0 then
                            local p0x, p0y = self:position(c, j, t)
                            for k = 0, n - 1 do
                                local t0 = t + k * SEG
                                local p1x, p1y = self:position(c, j, t0 + SEG)
                                rows[#rows + 1] = {p0x, p0y, (p1x - p0x) / SEG, (p1y - p0y) / SEG, t0, t0 + SEG, r}
                                p0x, p0y = p1x, p1y
                            end
                        end
                    end
                end
            end
        end
    end
    return rows
end

-- -------------------------------------------------------------------------------------- pathmobs.DynamicPatrols
-- Patrols the map's script creates during the game (ids unknown to the data): followed from their sightings; a
-- reversal of their way gives an end.
local DYN_MAX_AGE, DYN_FAR, SAME_END = 1.5, 1800.0, 120.0
local DP_ = {}
DP_.__index = DP_

-- known: {[id] = true} of every monster of the map's data
function SAI.new_dynamic_patrols(known, reach, speed)
    return setmetatable({known = known, reach = reach, speed = speed, units = odict()}, DP_)
end

function DP_:update(t, obs)
    for _, o in ipairs(obs) do
        local mid, x, y, facing = o[1], o[2], o[3], o[4]
        if not self.known[mid] then
            local u = self.units.vals[mid]
            if u == nil then
                local a = facing * DEG
                oset(self.units, mid, {t = t, px = x, py = y, ux = cos(a), uy = sin(a), v = self.speed, ends = {},
                                       moved = false})
            else
                local dt = t - u.t
                if dt > 0 then
                    local sx, sy = x - u.px, y - u.py
                    local dist = sqrt(sx * sx + sy * sy)
                    if dt > DYN_MAX_AGE * 2 or dist > 1.6 * self.speed * dt + 150.0 then
                        u.t, u.px, u.py, u.ends, u.moved = t, x, y, {}, false
                    elseif dist < 1.5 then
                        u.t = t
                    else
                        local nx, ny = sx / dist, sy / dist
                        if u.moved and nx * u.ux + ny * u.uy < -0.4 then
                            local ex, ey = u.px, u.py
                            local found = false
                            for _, e in ipairs(u.ends) do
                                if sqrt((e[1] - ex) * (e[1] - ex) + (e[2] - ey) * (e[2] - ey)) < SAME_END then
                                    e[1], e[2] = ex, ey
                                    found = true
                                    break
                                end
                            end
                            if not found and #u.ends < 2 then u.ends[#u.ends + 1] = {ex, ey} end
                        end
                        if dt < 0.4 and dist > 0.5 * self.speed * dt then u.v = 0.9 * u.v + 0.1 * dist / dt end
                        u.t, u.px, u.py, u.ux, u.uy, u.moved = t, x, y, nx, ny, true
                    end
                end
            end
        end
    end
end

-- the way there and back (a pathmobs Loop of two points)
local function two_points(ax, ay, bx, by, speed, reach)
    return SAI.new_loop({ax, ay, bx, by}, speed, reach, -1)
end

function DP_:loop_of(u)
    local px, py, dx, dy = u.px, u.py, u.ux, u.uy
    local ends = u.ends
    local v = min(max(u.v, 0.5 * self.speed), 1.5 * self.speed)
    if #ends == 2 then
        return two_points(ends[1][1], ends[1][2], ends[2][1], ends[2][2], v, self.reach)
    elseif #ends == 1 then
        local e = ends[1]
        local along = (px - e[1]) * dx + (py - e[2]) * dy
        local fx, fy
        if along >= 0 then fx, fy = px + dx * DYN_FAR, py + dy * DYN_FAR else fx, fy = e[1] + dx * DYN_FAR, e[2] + dy * DYN_FAR end
        return two_points(e[1], e[2], fx, fy, v, self.reach)
    end
    return two_points(px - dx * 30.0, py - dy * 30.0, px + dx * DYN_FAR, py + dy * DYN_FAR, v, self.reach)
end

function DP_:predict(t)
    local rows = {}
    for _, mid in ipairs(self.units.keys) do
        local u = self.units.vals[mid]
        if not (t - u.t > DYN_MAX_AGE or not u.moved) then
            local lp = self:loop_of(u)
            local f = SAI.atan(u.uy, u.ux) * RAD
            local s = lp:project(u.px, u.py, f)
            if s == nil then
                lp = two_points(u.px - u.ux * 30.0, u.py - u.uy * 30.0, u.px + u.ux * DYN_FAR, u.py + u.uy * DYN_FAR,
                                u.v, self.reach)
                s = lp:project(u.px, u.py, f)
            end
            if s ~= nil then
                for _, r in ipairs(lp:rows(s, u.t, (t - u.t) + HORIZON)) do rows[#rows + 1] = r end
            end
        end
    end
    return rows
end

-- ------------------------------------------------------------------------------------------- mortars.MortarModel
local WINDOW = 0.10
local MM_ = {}
MM_.__index = MM_

-- table: {{id, x, y, period, reach, delay}} (mortars.mortar_table)
function SAI.new_mortar_model(tbl)
    local self = setmetatable({table = tbl, index = {}, last = odict()}, MM_)
    for k, r in ipairs(tbl) do self.index[r[1]] = k end
    return self
end

-- impacts: {[monster id] = game time of its last impact}
function MM_:observe(impacts, order)
    for _, mid in ipairs(order) do
        local k = self.index[mid]
        if k ~= nil then oset(self.last, k, impacts[mid]) end
    end
end

function MM_:rows(t, span, margin)
    margin = margin or 0.0
    local out = {}
    for _, k in ipairs(self.last.keys) do
        local t_last = self.last.vals[k]
        local r = self.table[k]
        local x, y, period, reach = r[2], r[3], r[4], r[5]
        -- (no period (a mortar's data): not predicted; the loop below would never end)
        local n = (period > 1e-3) and math.ceil((t - WINDOW - t_last) / period) or 0
        local ti = (period > 1e-3) and t_last + max(n, 1) * period or huge
        local rounds = 0
        while ti - WINDOW <= t + span and rounds < 1000 do
            rounds = rounds + 1
            out[#out + 1] = {x, y, 0.0, 0.0, ti - WINDOW, ti + WINDOW, reach + margin}
            ti = ti + period
        end
    end
    return out
end

-- ------------------------------------------------------------------------------------------------- a level's world
-- The followers of a level's monsters that are not two-point patrols (LevelBrain._make_trackers), shared by the AIs of
-- the level; observe() at each look at the monsters, lin() at each decision: the planner's straight-line monsters.
local MORTAR_SPAN = 4.0
local W_ = {}
W_.__index = W_

local KNOWN = nil
local function known_ids()
    if KNOWN then return KNOWN end
    KNOWN = {}
    for _, i in ipairs((SAI.DATA and SAI.DATA.known_ids) or {}) do KNOWN[i] = true end
    return KNOWN
end

local function loop_of(d) return SAI.new_loop(d.v, d.speed, d.reach, d.mid) end

-- L: the level's data (engine.lua), with the exported loops, movers, spawners, circles, dynamic, mortars
function SAI.new_world(L)
    local w = setmetatable({L = L}, W_)
    if L.loops and #L.loops > 0 then
        local loops = {}
        for i, d in ipairs(L.loops) do loops[i] = loop_of(d) end
        w.paths = SAI.new_path_tracker(loops)
    end
    local mv = L.movers or {}
    w.movers = SAI.new_mover_tracker(mv.regions or {}, mv.speed or 375.0, mv.reach or 40.0, mv.kinds or {}, mv.ways)
    local sp = {}
    for i, d in ipairs(L.spawners or {}) do sp[i] = SAI.new_spawner(d) end
    w.spawn_model = SAI.new_spawner_model(sp)
    local ct = L.circles
    if ct then
        local list = {}
        for i, c in ipairs(ct.list) do
            list[i] = {cx = c.cx, cy = c.cy, radius = c.radius, main = c.main, ids = c.ids, omega = c.omega,
                       path = c.path and loop_of(c.path) or nil}
        end
        w.circles = SAI.new_circle_tracker(list, ct.reach, ct.moving, ct.id_reach)
    end
    if L.dynamic and L.ids_known then
        w.dynamic = SAI.new_dynamic_patrols(known_ids(), L.dynamic.reach, L.dynamic.speed)
    end
    if L.mortars and #L.mortars > 0 then w.mortars = SAI.new_mortar_model(L.mortars) end
    w.extras = SAI.new_extras and SAI.new_extras(L) or nil          -- (what only some maps have: extras.lua)
    w.gates = w.extras and w.extras.gates
    return w
end

-- the ids the circles follow (taken out of the patrols: MEC stores those monsters standing elsewhere)
function W_:circle_ids()
    local out = {}
    if self.circles then
        for _, c in ipairs(self.circles.c) do
            for _, i in ipairs(c.ids) do out[#out + 1] = i end
            out[#out + 1] = c.main
        end
        for _, i in ipairs(self.circles.moving_order) do out[#out + 1] = i end
    end
    return out
end

-- mons: {id, x, y, facing} of the level's monsters seen; spawned: {handle, x, y, facing}; impacts: {[id] = time} and
-- their order. Returns the sightings that are the patrols' (LevelBrain.observe)
function W_:observe(t, mons, spawned, impacts, impact_order)
    local others = mons
    if self.paths then
        self.paths:update(t, mons)
        others = self.paths:others(mons)
    end
    self.movers:update(t, spawned or {})
    if self.circles then self.circles:update(t, others) end
    if self.dynamic then self.dynamic:update(t, mons) end
    if self.mortars and impacts and impact_order and #impact_order > 0 then
        self.mortars:observe(impacts, impact_order)
    end
    return others
end

-- the straight-line monsters for the planner at time t (piloter.load_state's env.movers): {n, p0, v, t0, t1, reach}
function W_:lin(t, hx, hy)
    local rows = self.movers:predict()
    local function add(list) for _, r in ipairs(list) do rows[#rows + 1] = r end end
    if #self.spawn_model.spawners > 0 then
        self.spawn_model:update(self.movers.units)
        add(self.spawn_model:predict(t))
    end
    if self.paths then add(self.paths:predict(t)) end
    if self.dynamic then add(self.dynamic:predict(t)) end
    if self.circles then add(self.circles:predict(t, hx, hy)) end
    if self.mortars then add(self.mortars:rows(t, MORTAR_SPAN)) end
    if self.extras then SAI.extras_rows(self.extras, rows, t, hx, hy) end
    local lin = {n = #rows, p0 = {}, v = {}, t0 = {}, t1 = {}, reach = {}}
    for i, r in ipairs(rows) do
        lin.p0[2 * i - 1], lin.p0[2 * i] = r[1], r[2]
        lin.v[2 * i - 1], lin.v[2 * i] = r[3], r[4]
        lin.t0[i], lin.t1[i], lin.reach[i] = r[5], r[6], r[7]
    end
    return lin
end

-- the jump pads carried by a ring: {[pad] = {xs, ys}} at `times` (planner's env.pad_track), or nil
function W_:pad_track(times)
    local pads = self.L.pads
    if not (self.circles and pads and pads.ids and #pads.ids == pads.n) then return nil end
    return self.circles:pad_positions(pads.ids, times)
end
