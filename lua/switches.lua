-- slide_ai in the map: the switches (MEC clearMobs: touching the trigger switches its blocks off for a while) and the
-- levers (Alpha Slide: a lever takes away, for good, the obstacle nearest to it). Port of the project's
-- slide_ai/switches.py SwitchGoals: when the blocks close every way to the finish, go and touch the switch whose blocks
-- open it, then pass while they are off. The fields (goals.lua SAI.goal_field, strict) are made when first needed: at
-- once in the bench (SAI.ASYNC false), else in the background, the last choice kept meanwhile.

SAI = rawget(_G, "SAI") or {}
local floor, sqrt, min, max, huge = math.floor, math.sqrt, math.min, math.max, math.huge
local GOAL_SWITCH, GOAL_PASS, GOAL_ROUND = "touch the switch", "pass the blocks (switch on)", "finish, round the blocks"
SAI.GOAL_SWITCH = GOAL_SWITCH
local NEVER = {1e18, 1e18, -1e18, -1e18}
local SWITCH_COST, AHEAD, RECENT = 300.0, 2500.0, 1.0
local S_ = {}
S_.__index = S_
SAI.Switches = S_
local MISSING = {}

-- L: the level (L.switches exported: n_clear, list, lever_ids, obstacles, blocks, obstacle_blocks)
function SAI.new_switches(L)
    local d = L.switches
    if not d or #d.list == 0 then return nil end
    local self = setmetatable({L = L, n_clear = d.n_clear, sw = d.list, lever_ids = d.lever_ids,
                               obstacles = d.obstacles, blocks = d.blocks, oblocks = d.obstacle_blocks,
                               removed = {}, used = {}, recent = {}, off_until = {}, touched_at = {}, ends = {},
                               touches = {}, last = nil, queue = {}}, S_)
    for i = 1, #self.sw do
        self.off_until[i] = -huge
        self.touched_at[i] = -huge
        self.blocks[i] = self.blocks[i] or {}
    end
    return self
end

-- (indices: the switches 1-based i here, the Python's i - 1; the obstacles are 0-based monster indices)
local function nearest_obstacle(self, i, remaining)
    local tx, ty = self.sw[i].x, self.sw[i].y
    local best, bd = nil, huge
    for _, k in ipairs(remaining) do
        local m = self.L.mons[k + 1]
        local d = sqrt((m.ax - tx) * (m.ax - tx) + (m.ay - ty) * (m.ay - ty))
        if d < bd then best, bd = k, d end
    end
    return best
end

function S_:lever_remaining(opened)
    local remaining = {}
    for _, k in ipairs(self.obstacles) do
        if not self.removed[k] then remaining[#remaining + 1] = k end
    end
    local ids = {}
    for i in pairs(opened or {}) do ids[#ids + 1] = i end
    table.sort(ids)
    for _, i in ipairs(ids) do
        if i > self.n_clear and not self.used[i] then
            local k = nearest_obstacle(self, i, remaining)
            if k ~= nil then
                for q, v in ipairs(remaining) do if v == k then table.remove(remaining, q) break end end
            end
        end
    end
    return remaining
end

function S_:walls(opened)
    local out = {}
    for i, bl in ipairs(self.blocks) do
        if not opened[i] and self.off_until[i] ~= huge then
            for _, b in ipairs(bl) do out[#out + 1] = b end
        end
    end
    for _, k in ipairs(self:lever_remaining(opened)) do out[#out + 1] = self.oblocks[k] end
    return out
end

function S_:key(opened)
    local k = {}
    for i in pairs(opened) do k[i] = true end
    for i = 1, self.n_clear do if self.off_until[i] == huge then k[i] = true end end
    return k
end

function S_:cache_key(key)
    local ids = {}
    for _, b in ipairs(self:walls(key)) do ids[#ids + 1] = b.id end
    table.sort(ids)
    return table.concat(ids, ",")
end

local function in_jobs() return SAI.yieldable and SAI.yieldable() end

function S_:end_level(opened, compute)
    local key = self:key(opened)
    local ck = self:cache_key(key)
    local f = self.ends[ck]
    if f then return f end
    if not compute then error(MISSING) end
    local e = self.L.goal.endr
    local fl = SAI.goal_field(self.L, function(cx, cy)
        return cx >= e[1] and cx <= e[3] and cy >= e[2] and cy <= e[4]
    end, self:walls(key), true)
    fl.endr = e
    self.ends[ck] = fl
    return fl
end

function S_:touch_level(i, opened, compute)
    local key = self:key(opened)
    local ck = i .. "|" .. self:cache_key(key)
    local f = self.touches[ck]
    if f then return f end
    if not compute then error(MISSING) end
    local s = self.sw[i]
    local reach = s.r + 10.0
    local tx, ty = s.x, s.y
    f = SAI.goal_field(self.L, function(cx, cy) return (cx - tx) * (cx - tx) + (cy - ty) * (cy - ty) <= reach * reach end,
                       self:walls(key), true)
    self.touches[ck] = f
    return f
end

function S_:touched(i, t)
    if i > self.n_clear then
        if self.used[i] then return end
        local k = nearest_obstacle(self, i, self:lever_remaining({}))
        self.used[i] = true
        self.recent["i" .. i] = t
        if k ~= nil then
            self.removed[k] = true
            self.recent["k" .. k] = t
        end
        return
    end
    self.touched_at[i] = t
    local dur = self.sw[i].dur
    self.off_until[i] = dur <= 0.0 and huge or t + dur
end

-- heroes seen at positions {{x, y}} at game time t: a switch they touch is on
function S_:watch(positions, t)
    for i, s in ipairs(self.sw) do
        for _, p in ipairs(positions) do
            if sqrt((p[1] - s.x) * (p[1] - s.x) + (p[2] - s.y) * (p[2] - s.y)) <= s.r + 8.0 then
                self:touched(i, t)
                break
            end
        end
    end
end

-- what the game says: the monsters of the level taken away (gone: {[id] = true}) and switched off (disabled)
function S_:sync(gone, disabled, t)
    local mons = self.L.mons
    for key, at in pairs(self.recent) do
        if t - at > RECENT or t < at then self.recent[key] = nil end
    end
    if self.n_clear < #self.sw then
        local removed, used = {}, {}
        for _, k in ipairs(self.obstacles) do if gone[mons[k + 1].id] then removed[k] = true end end
        for j, mid in ipairs(self.lever_ids) do if gone[mid] then used[self.n_clear + j] = true end end
        for key in pairs(self.recent) do
            local c, v = key:sub(1, 1), tonumber(key:sub(2))
            if c == "k" then removed[v] = true elseif c == "i" then used[v] = true end
        end
        self.removed, self.used = removed, used
    end
    for i = 1, self.n_clear do
        local idx = self.sw[i].idx
        -- (blocks that are portals, or units of the map's script (killers.FIRST_ID): not among the game's monsters)
        if #idx > 0 and mons[idx[1] + 1].id < 250000 then
            local all_gone, all_off = true, true
            for _, k in ipairs(idx) do
                local id = mons[k + 1].id
                if not gone[id] then all_gone = false end
                if not (disabled[id] or gone[id]) then all_off = false end
            end
            if all_gone then
                self.off_until[i] = huge
            elseif all_off then
                if self.off_until[i] <= t then
                    self.off_until[i] = t + self.sw[i].dur
                    self.touched_at[i] = t
                end
            elseif self.off_until[i] > t and t - self.touched_at[i] > RECENT then
                self.off_until[i] = -huge
            end
        end
    end
end

-- the blocks switched off now: {[monster index, 1-based] = time back}, {[portal row, 1-based] = time back}
function S_:off_blocks(t)
    local mons, rows = {}, {}
    for i, s in ipairs(self.sw) do
        if self.off_until[i] > t then
            for _, k in ipairs(s.idx) do mons[k + 1] = max(mons[k + 1] or -huge, self.off_until[i]) end
            for _, q in ipairs(s.rows) do rows[q + 1] = max(rows[q + 1] or -huge, self.off_until[i]) end
        end
    end
    for k in pairs(self.removed) do mons[k + 1] = huge end
    return mons, rows
end

function S_:from_switch(fl, i)
    local s = self.sw[i]
    local best = SAI.dist_here(fl, s.x, s.y)
    for a = 0, 330, 30 do
        for _, f in ipairs({0.5, 0.9}) do
            local d = SAI.dist_here(fl, s.x + f * s.r * SAI.cos(math.rad(a)), s.y + f * s.r * SAI.sin(math.rad(a)))
            if d < best then best = d end
        end
    end
    return best
end

-- how far from the finish the switch of this "touch" field is, on the level's course
function S_:place(touch)
    local best, bi = huge, nil
    for i = 1, #self.sw do
        local d = self:from_switch(touch, i)
        if d < best then best, bi = d, i end
    end
    return bi and self:from_switch(self.L.goal, bi) or huge
end

-- the field towards the switch to touch before going to the place of the field g (a throw zone), or nil: every cell of that place the
-- hero can go to lies in the disc of a block (slideme15 level 5: the only slab to throw the meteor from is taken by a deadly tree, which a
-- switch takes away for 15 s; the AI turned round the slab for good, 2026-12-23)
local PLACE_SPARE = 2.0         -- s: the blocks must stay off this long after the hero is there
function S_:for_place(g, x, y, t, compute)
    local far = SAI.dist_here(g, x, y)
    if not (far < huge) then return nil end
    self.places = self.places or {}
    local got = self.places[g]
    if not got then
        got = {}
        self.places[g] = got
        SAI.field_job(self.L, "place " .. tostring(self.n_places or 0), function()
            local w, h, d, seen, todo, n = g.dw, g.dh, g.dist, {}, {}, 0
            local i, j = floor((x - g.gox) / g.cell), floor((y - g.goy) / g.cell)
            todo[1], seen[j * w + i] = j * w + i, true
            local by, cells, free = {}, 0, false
            while #todo > 0 do
                local id = table.remove(todo)
                n = n + 1
                if n % 16 == 0 then SAI.job_spend(8.0) end
                local cj, ci = id // w, id % w
                if d[id >> 10][(id & 1023) + 1] <= 0.0 then
                    local px, py, hit = g.gox + g.cell * (ci + 0.5), g.goy + g.cell * (cj + 0.5), false
                    for k = 1, self.n_clear do
                        for _, b in ipairs(self.blocks[k]) do
                            if sqrt((px - b.x) * (px - b.x) + (py - b.y) * (py - b.y)) <= b.reach then hit, by[k] = true, true end
                        end
                    end
                    cells, free = cells + 1, free or not hit
                end
                for b = max(cj - 1, 0), min(cj + 1, h - 1) do
                    for a = max(ci - 1, 0), min(ci + 1, w - 1) do
                        local o = b * w + a
                        if not seen[o] and d[o >> 10][(o & 1023) + 1] < huge then
                            seen[o] = true
                            todo[#todo + 1] = o
                        end
                    end
                end
            end
            for k = 1, self.n_clear do if by[k] and not free and cells > 0 then got[#got + 1] = k end end
            return true
        end)
        self.n_places = (self.n_places or 0) + 1
    end
    local best, bd = nil, huge
    for _, k in ipairs(got) do
        if self.off_until[k] - t < far / max(self.L.vmax, 1.0) + PLACE_SPARE then
            local tl = self:touch_level(k, {}, compute)
            local dd = SAI.dist_here(tl, x, y)
            if dd < bd then best, bd = tl, dd end
        end
    end
    return best and {GOAL_SWITCH, best} or nil
end

-- does the course (or the field `along`), followed from (x, y) for AHEAD units, pass a block that is on?
function S_:course_blocked(x, y, t, along)
    local g = along or self.L.goal
    local live = {}
    for i, bl in ipairs(self.blocks) do
        if not (self.off_until[i] > t) then for _, b in ipairs(bl) do live[#live + 1] = b end end
    end
    for _, k in ipairs(self:lever_remaining({})) do live[#live + 1] = self.oblocks[k] end
    if #live == 0 then return false end
    local step = 16.0
    local e = g.endr
    for _ = 1, floor(AHEAD / step) do
        if e and x >= e[1] and x <= e[3] and y >= e[2] and y <= e[4] then return false end
        for _, b in ipairs(live) do
            if sqrt((b.x - x) * (b.x - x) + (b.y - y) * (b.y - y)) <= b.reach + 20.0 then return true end
        end
        local i, j = floor((x - g.gox) / g.cell), floor((y - g.goy) / g.cell)
        local dx, dy = 0.0, 0.0
        if i >= 0 and i < g.dw and j >= 0 and j < g.dh then
            local id = j * g.dw + i + 1
            dx, dy = g.pdir[2 * id - 1], g.pdir[2 * id]
        end
        local n = sqrt(dx * dx + dy * dy)
        if n < 1e-9 then return false end
        x, y = x + step * dx / n, y + step * dy / n
    end
    return false
end

local function union(a, i)
    local o = {}
    for k in pairs(a) do o[k] = true end
    if i then o[i] = true end
    return o
end

function S_:choose_now(x, y, t, compute)
    local n = #self.sw
    local on = {}
    for i = 1, n do if self.off_until[i] > t + 0.5 then on[i] = true end end
    local any_on = next(on) ~= nil
    local best, lever = nil, nil
    local fin = self:end_level(on, compute)
    local d = SAI.dist_here(fin, x, y)
    if d < huge then best = {d, any_on and GOAL_PASS or GOAL_ROUND, fin} end
    for i = 1, n do
        if not on[i] and not self.used[i] then
            local tl = self:touch_level(i, on, compute)
            local dt = SAI.dist_here(tl, x, y)
            if dt < huge then
                local on_i = union(on, i)
                local rest = self:from_switch(self:end_level(on_i, compute), i)
                for j = 1, n do
                    if not on_i[j] and not self.used[j] and not (j > self.n_clear and i > self.n_clear) then
                        local dj = self:from_switch(self:touch_level(j, on_i, compute), i)
                        if dj < huge then
                            rest = min(rest, dj + self:from_switch(self:end_level(union(on_i, j), compute), j)
                                + SWITCH_COST)
                        end
                    end
                end
                if not (rest < huge) then
                    if i > self.n_clear and (lever == nil or dt < lever[1]) then lever = {dt, tl} end
                else
                    local score = dt + rest + SWITCH_COST
                    if best == nil or score < best[1] then best = {score, GOAL_SWITCH, tl} end
                end
            end
        end
    end
    if best == nil and lever == nil then
        local allon = {}
        for i = 1, n do allon[i] = true end
        for i = 1, n do
            if not on[i] and not self.used[i] then
                local tl = self:touch_level(i, on, compute)
                local dt = SAI.dist_here(tl, x, y)
                if dt < huge then
                    local rest = self:from_switch(self:end_level(allon, compute), i)
                    if rest < huge and (best == nil or dt + rest < best[1]) then best = {dt + rest, GOAL_SWITCH, tl} end
                end
            end
        end
        if best ~= nil then return {best[2], best[3]} end
    end
    if best == nil and lever ~= nil then return {GOAL_SWITCH, lever[2]} end
    if best == nil then return nil end
    if best[2] == GOAL_ROUND and SAI.dist_here(self.L.goal, x, y) < huge and not self:course_blocked(x, y, t) then
        return nil
    end
    return {best[2], best[3]}
end

-- (goal name, field) when the blocks are in the way, else nil; the fields missing made in the background meanwhile
-- (the last choice kept), or at once in the bench
-- place: the field of a place to go to (for_place) instead of the finish
function S_:choose(x, y, t, place)
    local function now(me, compute)
        if place then return me:for_place(place, x, y, t, compute) end
        return me:choose_now(x, y, t, compute)
    end
    if not SAI.ASYNC then
        self.last = now(self, true)
        return self.last
    end
    local ok, r = pcall(now, self, false)
    if ok then
        self.last = r
    elseif r == MISSING then
        if not self.job then
            self.job = SAI.cocreate(function() now(self, true) end)
        end
    else
        error(r)
    end
    return self.last
end

function S_:work(us)
    if not self.job then return end
    local ok, e = SAI.job_resume(self.job, us)
    if not ok then
        self.job = nil
        error(e)
    end
    if coroutine.status(self.job) == "dead" then self.job = nil end
end
