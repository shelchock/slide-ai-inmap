-- slide_ai in the map: the distance fields of the goals other than the finish (port of the project's
-- slide_ai/goals.py LevelGoals._field and terrain.geodesic_field): to a meteor, to a monster's throw zone, to a place, the
-- discs of the monsters to bring down still alive being walls, the static monsters too at the widest margin that keeps
-- the goal reachable. Made in the game when asked (they depend on the monsters alive and the meteors on the ground),
-- in the background (a coroutine: the hand given back every so many cells), kept once made.
-- The level's prepared data (tools/export_data.py goals_lua): G = L.goals: gx, gy; guide (the deadly raster cells of
-- the codes without small blobs, rows of intervals), room (raster cells near the guide's deadly ground), pen (per grid
-- cell: edge penalty + the spawners' cost), links (start j, i, landing j, i, length), back (portals that send back:
-- discs), walls (static monsters at each margin of GOAL_WALL_MARGINS), probes, blockers, meteors, made (the fields of
-- every monster alive, made beforehand).

SAI = rawget(_G, "SAI") or {}
local floor, sqrt, abs, min, max, huge = math.floor, math.sqrt, math.abs, math.min, math.max, math.huge
local SQ2 = sqrt(2.0)
local SDJ = {-1, -1, -1, 0, 0, 1, 1, 1}
local SDI = {-1, 0, 1, -1, 1, -1, 0, 1}
local SC = {SQ2, 1.0, SQ2, 1.0, 1.0, SQ2, 1.0, SQ2}
local yieldable = SAI.yieldable or function() return false end
SAI.GOAL_WORK = SAI.GOAL_WORK or 1000       -- (2000: pieces up to 14 ms on Penguin 10)

-- rows of intervals "a,b,c,d/..." (base 36) -> list of flat lists (0-based first, last)
local function decode_intervals(text, ny)
    local rows, j = {}, 0
    for part in string.gmatch(text .. "/", "([^/]*)/") do
        local l = {}
        for v in string.gmatch(part, "[^,]+") do l[#l + 1] = tonumber(v, 36) end
        j = j + 1
        rows[j] = l
        if j >= ny then break end
    end
    for k = j + 1, ny do rows[k] = {} end
    return rows
end

local function in_intervals(l, i)
    for q = 1, #l, 2 do
        if l[q] > i then return false end
        if i <= l[q + 1] then return true end
    end
    return false
end

-- the level's goal data: the exported small data (L.goals: links, back, walls, probes, blockers, meteors) and what
-- SAI.goal_prepare makes in the game (kill, roomr, penv, gx, gy)
function SAI.goal_data(L)
    return SAI.goal_prepare(L)
end

-- a heap of {d, id}, ties by id (heapq's (d, j, i) tuples: the same order)
local function less(a, b) return a[1] < b[1] or (a[1] == b[1] and a[2] < b[2]) end
local function push(h, d, v)
    local n = #h + 1
    h[n] = {d, v}
    while n > 1 do
        local p = n // 2
        if not less(h[n], h[p]) then break end
        h[p], h[n] = h[n], h[p]
        n = p
    end
end
local function pop(h)
    local top = h[1]
    local last = table.remove(h)
    if #h > 0 then
        h[1] = last
        local n, size = 1, #h
        while true do
            local l, r, s = 2 * n, 2 * n + 1, n
            if l <= size and less(h[l], h[s]) then s = l end
            if r <= size and less(h[r], h[s]) then s = r end
            if s == n then break end
            h[s], h[n] = h[n], h[s]
            n = s
        end
    end
    return top
end

-- terrain.geodesic_field with a target: L the level (raster nx, ny, ox, oy, res), G its goal data; target(cx, cy, ci, cj)
-- -> is the cell a target; discs: {{x, y, r}} made deadly (the raster points within r); returns {dist, via}
local function geodesic(L, G, target, discs)
    local gx, gy, cell = G.gx, G.gy, L.cell
    local x0, y0, res, nx, ny = L.ox, L.oy, L.res, L.nx, L.ny
    local work, budget = 0, SAI.GOAL_WORK
    local can = yieldable()
    local function spend(n)
        work = work + n
        if work >= budget and can then work = 0; coroutine.yield() end
    end
    -- the raster point of each grid cell's centre, and whether it is deadly (guide, then the discs)
    local ci, cj = {}, {}
    for i = 0, gx - 1 do ci[i] = min(max(SAI.rint((cell * (i + 0.5)) / res), 0), nx - 1) end
    for j = 0, gy - 1 do cj[j] = min(max(SAI.rint((cell * (j + 0.5)) / res), 0), ny - 1) end
    local pass, in_end = {}, {}
    local per = 1 + (discs and #discs or 0) // 2       -- (each cell looks at every disc)
    for j = 0, gy - 1 do
        local row = G.kill[cj[j] + 1]
        local yr = y0 + res * cj[j]
        local cy = y0 + cell * (j + 0.5)
        for i = 0, gx - 1 do
            if i % 32 == 0 then spend(32 * per) end     -- (within the row: with many discs a row was 13-22 ms)
            local id = j * gx + i + 1
            local ok = not in_intervals(row, ci[i])
            if ok and discs then
                local xr = x0 + res * ci[i]
                for _, w in ipairs(discs) do
                    local dx, dy = xr - w[1], yr - w[2]
                    if dx * dx + dy * dy <= w[3] * w[3] then ok = false break end
                end
            end
            pass[id] = ok
            in_end[id] = ok and target(x0 + cell * (i + 0.5), cy, ci[i], cj[j]) or false
        end
    end
    -- the links (jumps, lanes, portals), by landing cell
    local rev = nil
    local lk = G.links
    if lk and #lk > 0 then
        rev = {}
        for q = 0, #lk // 5 - 1 do
            local sj, si, lj, li, len = lk[5 * q + 1], lk[5 * q + 2], lk[5 * q + 3], lk[5 * q + 4], lk[5 * q + 5]
            local land = lj * gx + li + 1
            rev[land] = rev[land] or {}
            local r = rev[land]
            r[#r + 1] = {sj * gx + si + 1, len}
        end
    end
    local pen = G.penv
    local dist, via = {}, {}
    local h = {}
    for id = 1, gx * gy do
        if id % 4096 == 0 then spend(256) end
        if in_end[id] then
            dist[id] = 0.0
            h[#h + 1] = {0.0, id}
        else
            dist[id] = huge
        end
    end
    -- (heapify: the starts all at 0, in the order of their ids: a valid heap already)
    local pops = 0
    while #h > 0 do
        pops = pops + 1
        if pops % 64 == 0 then spend(64) end
        local top = pop(h)
        local d, id = top[1], top[2]
        if d <= dist[id] then
            local j, i = (id - 1) // gx, (id - 1) % gx
            local from = rev and rev[id]
            if from then
                for _, l in ipairs(from) do
                    local s = l[1]
                    local nd = d + l[2] + pen[s]
                    if pass[s] and nd < dist[s] then
                        dist[s] = nd
                        via[s] = id
                        push(h, nd, s)
                    end
                end
            end
            for s = 1, 8 do
                local nj, ni = j + SDJ[s], i + SDI[s]
                if nj >= 0 and nj < gy and ni >= 0 and ni < gx then
                    local nid = nj * gx + ni + 1
                    if pass[nid] and (SDJ[s] == 0 or SDI[s] == 0 or (pass[j * gx + ni + 1] and pass[nj * gx + i + 1])) then
                        local nd = d + SC[s] * cell + pen[nid]
                        if nd < dist[nid] then
                            dist[nid] = nd
                            via[nid] = nil
                            push(h, nd, nid)
                        end
                    end
                end
            end
        end
    end
    return dist, via
end
SAI.goal_geodesic = geodesic

-- goals.LevelGoals._field: the field to the cells of `target` (target(cx, cy) -> bool, at the grid cells' centres), the
-- cells with some room around them if there are (roomy), the discs of `blockers` ({x, y, reach}) as walls (reach + 20),
-- the portals that send back too; then the static monsters as walls, at the widest margin that keeps the start and the
-- meteors connected as they are without them. Returns {dist, pdir, dw, dh, gox, goy, cell, endr}.
local NEVER = {1e18, 1e18, -1e18, -1e18}
-- strict (switches): if no margin keeps the goal as it was, the static monsters at margin 0 (not the switches' blocks)
-- are walls all the same
-- tcost: the work of one call of target (a throw zone's: about 40)
function SAI.goal_field(L, target, blockers, strict, tcost)
    local G = SAI.goal_data(L)
    local gx, gy, cell = G.gx, G.gy, L.cell
    -- the target cells, and those of them with room (not within TARGET_CLEAR of the guide's deadly ground)
    local mask, free, any_free = {}, {}, false
    local work, can = 0, yieldable()
    for j = 0, gy - 1 do
        local cy = L.oy + cell * (j + 0.5)
        local rj = min(max(SAI.rint((cy - L.oy) / L.res), 0), L.ny - 1)
        local room = G.roomr[rj + 1]
        for i = 0, gx - 1 do
            local cx = L.ox + cell * (i + 0.5)
            local id = j * gx + i + 1
            local m = target(cx, cy)
            work = work + (tcost or 4)
            if work >= SAI.GOAL_WORK and can then work = 0; coroutine.yield() end
            mask[id] = m
            if m then
                local ri = min(max(SAI.rint((cx - L.ox) / L.res), 0), L.nx - 1)
                if not in_intervals(room, ri) then
                    free[id] = true
                    any_free = true
                end
            end
        end
    end
    local chosen = any_free and free or mask
    local function tgt_of(cx, cy, ci, cj) return false end
    local function wanted(i, j) return chosen[j * gx + i + 1] == true end
    local base = {}
    local back = G.back or {}
    for q = 0, #back // 3 - 1 do base[#base + 1] = {back[3 * q + 1], back[3 * q + 2], back[3 * q + 3]} end
    for _, b in ipairs(blockers or {}) do base[#base + 1] = {b.x, b.y, b.reach + 20.0} end
    local function run(extra)
        local discs = {}
        for _, w in ipairs(base) do discs[#discs + 1] = w end
        for _, w in ipairs(extra or {}) do discs[#discs + 1] = w end
        local x0, cellv = L.ox, cell
        return geodesic(L, G, function(cx, cy, ci, cj)
            local i = floor((cx - x0) / cellv)
            local j = floor((cy - L.oy) / cellv)
            return wanted(i, j)
        end, discs)
    end
    local function finite_at(dist, x, y)
        return SAI.dist_to_end(x, y, dist, gx, gy, L.ox, L.oy, cell) < huge
    end
    local dist, via = run(nil)
    local probes = G.probes or {}
    local kept = false
    for _, ws in ipairs(G.walls or {}) do
        if #ws == 0 then break end
        local d2, v2 = run(ws)              -- (ws: {{x, y, r}, ...})
        local same = true
        for q = 0, #probes // 2 - 1 do
            local x, y = probes[2 * q + 1], probes[2 * q + 2]
            if finite_at(d2, x, y) ~= finite_at(dist, x, y) then same = false break end
        end
        if same then
            dist, via = d2, v2
            kept = true
            break
        end
    end
    if not kept and strict and G.walls_strict and #G.walls_strict > 0 then
        dist, via = run(G.walls_strict)
    end
    return {dist = dist, pdir = SAI.directions(dist, gx, gy, via), dw = gx, dh = gy, gox = L.ox, goy = L.oy,
            cell = cell, endr = NEVER}
end

-- ------------------------------------------------------------------------------------------ the goals' prepared data
-- goals.LevelGoals._warm, made in the game from the level's data (engine.lua keeps L.kill_rows, L.small_rows):
--   guide: terrain.without_small_kill: a small deadly blob's cell takes the ground of the nearest cell along the axes
--          that is not deadly, within reach; one with none stays deadly. G.kill: its deadly cells, rows of intervals;
--          G.fill: {[j] = {[i] = code}} of the filled cells (their code, for the weights);
--   room:  terrain._any_within(guide deadly, round(TARGET_CLEAR / res)): the square of half-side k;
--   pen:   terrain.edge_penalty(guide, weights) + the spawners' cost (spawners.spawn_cost) at the grid cells' centres.
local TARGET_CLEAR, SMALL_KILL = 36.0, 16.0
local EDGE_MARGIN, EDGE_STEP, EDGE_WEIGHT, EDGE_WEIGHT_ICE = 56.0, 8.0, 1.5, 0.5
local SPAWN_AVOID_COST, SPAWN_REACT = 40.0, 1.0

-- the union of flat intervals (start, end), sorted, the touching ones joined
local function merge_list(list)
    local m = #list // 2
    if m <= 1 then return list end
    local idx = {}
    for i = 1, m do idx[i] = 2 * i - 1 end
    table.sort(idx, function(a, b) return list[a] < list[b] end)
    local out, n = {}, 0
    for _, i in ipairs(idx) do
        local s, e = list[i], list[i + 1]
        if n > 0 and s <= out[n] + 1 then
            if e > out[n] then out[n] = e end
        else
            out[n + 1], out[n + 2] = s, e
            n = n + 2
        end
    end
    return out
end

function SAI.goal_prepare(L)
    local G = L.goals or {}
    L.goals = G
    if G.ready then return G end
    -- (being made by another job: wait for it, in this coroutine, rather than make it twice)
    if G.preparing and SAI.yieldable and SAI.yieldable() then
        while not G.ready do coroutine.yield() end
        return G
    end
    G.preparing = true
    local nx, ny, res, cell = L.nx, L.ny, L.res, L.cell
    G.gx = floor(((nx - 1) * res) // cell)
    G.gy = floor(((ny - 1) * res) // cell)
    local can = yieldable()
    local work = 0
    local function spend(n)
        work = work + n
        if work >= SAI.GOAL_WORK and can then work = 0; coroutine.yield() end
    end
    local function code_at(i, j) return L.code_unpadded(i, j) end
    -- the guide
    local reach = 2 * max(floor(SMALL_KILL / 2.0 / res), 1) + 2
    G.kill, G.fill = {}, {}
    for j = 1, ny do
        spend(1 + #L.kill_rows[j] // 2)
        local sm = L.small_rows[j]
        local stay, m = {}, 0
        for q = 1, #sm, 2 do
            for i = sm[q], sm[q + 1] do
                spend(reach)
                local code = 255
                for d = 1, reach do
                    -- (_fill_small_nb: left, right, below, above, the nearest first)
                    if i - d >= 0 and code_at(i - d, j - 1) ~= 255 then code = code_at(i - d, j - 1) break end
                    if i + d < nx and code_at(i + d, j - 1) ~= 255 then code = code_at(i + d, j - 1) break end
                    if j - 1 - d >= 0 and code_at(i, j - 1 - d) ~= 255 then code = code_at(i, j - 1 - d) break end
                    if j - 1 + d < ny and code_at(i, j - 1 + d) ~= 255 then code = code_at(i, j - 1 + d) break end
                end
                if code == 255 then
                    stay[m + 1], stay[m + 2] = i, i
                    m = m + 2
                else
                    G.fill[j] = G.fill[j] or {}
                    G.fill[j][i] = code
                end
            end
        end
        local l, n = {}, 0
        for _, src in ipairs({L.kill_rows[j], stay}) do
            for q = 1, #src do l[n + q] = src[q] end
            n = n + #src
        end
        G.kill[j] = merge_list(l)
    end
    -- the room: deadly guide cells within the square of half-side k
    local k = SAI.rint(TARGET_CLEAR / res)
    G.roomr = {}
    for j = 1, ny do
        local list, m = {}, 0
        for jj = max(1, j - k), min(ny, j + k) do
            local row = G.kill[jj]
            for q = 1, #row, 2 do
                list[m + 1], list[m + 2] = max(0, row[q] - k), min(nx - 1, row[q + 1] + k)
                m = m + 2
            end
        end
        spend(2 * k + 1 + 2 * m)            -- (the intervals gathered, then sorted and merged)
        G.roomr[j] = merge_list(list)
    end
    -- the penalty: walking ground pays EDGE_WEIGHT (ice EDGE_WEIGHT_ICE) per EDGE_STEP within EDGE_MARGIN of the
    -- guide's deadly ground (the Chebyshev distance in raster cells), plus the spawners' cost
    local kmax = floor(EDGE_MARGIN / EDGE_STEP)
    local reachk = {}
    for n = 1, kmax do reachk[n] = max(SAI.rint(n * EDGE_STEP / res), 1) end
    local far = reachk[kmax]
    local gx, gy = G.gx, G.gy
    local pen = {}
    local sp = {}
    for _, d in ipairs(L.spawners or {}) do
        if d.period < huge then sp[#sp + 1] = SAI.new_spawner(d) end
    end
    for j = 0, gy - 1 do
        local cy = L.oy + cell * (j + 0.5)
        local rj = min(max(SAI.rint((cell * (j + 0.5)) / res), 0), ny - 1)
        for i = 0, gx - 1 do
            local cx = L.ox + cell * (i + 0.5)
            local ri = min(max(SAI.rint((cell * (i + 0.5)) / res), 0), nx - 1)
            local code = (G.fill[rj + 1] and G.fill[rj + 1][ri]) or code_at(ri, rj)
            local kind = L.kind_t[code + 1]
            local w = 0.0
            if code ~= 255 then
                if kind == 2 or code == 254 then w = EDGE_WEIGHT elseif kind == 0 then w = EDGE_WEIGHT_ICE end
            end
            local p = 0.0
            spend(1 + #sp)
            if w > 0.0 then
                spend(2 * far + 1)
                local best = far + 1
                for dj = -far, far do
                    local jj = rj + dj
                    if jj >= 0 and jj < ny and abs(dj) < best then
                        local row = G.kill[jj + 1]
                        for q = 1, #row, 2 do
                            local s, e = row[q], row[q + 1]
                            local dx = (ri < s) and (s - ri) or ((ri > e) and (ri - e) or 0)
                            local dd = max(abs(dj), dx)
                            if dd < best then best = dd end
                            if s > ri + best then break end
                        end
                    end
                end
                for n = 1, kmax do
                    if best <= reachk[n] then p = p + EDGE_STEP end
                end
                p = w * p
            end
            -- spawners.spawn_cost
            local c = 0.0
            for _, s in ipairs(sp) do
                local a, b = s:along_side(cx, cy)
                local front = s.speed * SPAWN_REACT + s.reach
                local half = 0.5 * s.frame[6] + s.reach
                if a >= -s.reach and a <= front and abs(b) <= half then
                    local wv = SPAWN_AVOID_COST * min(max(1.0 - max(a, 0.0) / front, 0.0), 1.0)
                    if wv > c then c = wv end
                end
            end
            pen[j * gx + i + 1] = p + c
        end
    end
    G.penv = pen
    G.ready = true
    G.preparing = nil
    return G
end

-- ------------------------------------------------------------------------------------------------- goals.LevelGoals
-- The choice of the goal on a level with monsters to bring down (meteors). The fields are made when asked: at once
-- inside a job (a coroutine) or when the engine is not spread over the ticks (SAI.ASYNC false: the bench); else queued
-- and made in the background (G_:work, a few pieces a tick), the last field of the same kind (or the one made with every
-- monster alive) used meanwhile, as goals._dynamic does in real time.
local GOAL_END, GOAL_METEOR, GOAL_THROW = "finish", "meteor", "throw"
local GOAL_WAIT_THROW = "wait near the monster (a teammate has the meteor)"
SAI.GOAL_END, SAI.GOAL_METEOR, SAI.GOAL_THROW, SAI.GOAL_WAIT_THROW = GOAL_END, GOAL_METEOR, GOAL_THROW, GOAL_WAIT_THROW
local METEOR_REACH, THROW_RANGE, THROW_MARGIN, THROW_STAND = 94.0, 600.0, 15.0, 8.0
local PRESENT_TOL = 60.0
local NEAR_STEPS = {32.0, 64.0, 96.0, 128.0}
SAI.THROW_RANGE = THROW_RANGE
local G_ = {}
G_.__index = G_
SAI.Goals = G_

-- L: the level's data with L.goals (exported); nil if the level has no monster to bring down
function SAI.new_goals(L)
    local d = L.goals
    if not d or not d.blockers or #d.blockers == 0 or not d.meteors or #d.meteors == 0 then return nil end
    local self = setmetatable({L = L, blockers = d.blockers, meteors = {}, hits = {}, fields = {}, last = {}, queue = {},
                               queued = {}, ahead = {}, active = true, job = nil, present_xy = nil, present = nil},
                              G_)
    for q = 0, #d.meteors // 2 - 1 do self.meteors[q + 1] = {d.meteors[2 * q + 1], d.meteors[2 * q + 2]} end
    for _, b in ipairs(self.blockers) do self.hits[b.id] = b.hits or 1 end
    self.made = {}             -- the fields of every monster alive (goals.LevelGoals.levels), made first
    -- (made beforehand, when the data has them: no wait at the level's start)
    local gf = L.goal_fields
    if gf then
        if gf.meteor then
            self.fields["meteor|all"] = gf.meteor
            self.last["made"] = gf.meteor
        end
        for bid, fl in pairs(gf.throw) do self.fields["throw|" .. bid .. "|all"] = fl end
    end
    return self
end

local function sorted_ids(alive)
    local l = {}
    for _, b in ipairs(alive) do l[#l + 1] = b end
    table.sort(l)
    return l
end

local function ids_key(alive)
    if alive == nil then return "*" end
    return table.concat(sorted_ids(alive), ",")
end

local function pos_key(x, y) return SAI.rint(x / 8.0) .. ":" .. SAI.rint(y / 8.0) end

function G_:walls_of(alive)
    if alive == nil then return self.blockers end
    local set = {}
    for _, b in ipairs(alive) do set[b] = true end
    local out = {}
    for _, b in ipairs(self.blockers) do if set[b.id] then out[#out + 1] = b end end
    return out
end

function G_:all_alive(alive)
    return alive == nil or #alive == #self.blockers
end

-- goals._walkable at one point: walking ground (not ice), not deadly, within m units around (5 samples)
function G_:walkable(x, y, m)
    local L = self.L
    m = m or THROW_STAND
    for _, o in ipairs({{0, 0}, {m, 0}, {-m, 0}, {0, m}, {0, -m}}) do
        local i = min(max(SAI.rint((x + o[1] - L.ox) / L.res), 0), L.nx - 1)
        local j = min(max(SAI.rint((y + o[2] - L.oy) / L.res), 0), L.ny - 1)
        local c = L.code_unpadded(i, j)
        local k = L.kind_t[c + 1]
        if c == 255 or not (k == 2 or k == 3 or c == 254) then return false end
    end
    return true
end

local SUB = {{0.0, 0.0}, {10.0, 10.0}, {-10.0, 10.0}, {10.0, -10.0}, {-10.0, -10.0}, {14.0, 0.0}, {-14.0, 0.0},
             {0.0, 14.0}, {0.0, -14.0}}

function G_:throw_target(b)
    local lo, hi = b.reach + 40.0, THROW_RANGE - THROW_MARGIN
    local bx, by = b.x, b.y
    return function(cx, cy)
        for _, o in ipairs(SUB) do
            local x, y = cx + o[1], cy + o[2]
            local d = sqrt((x - bx) ^ 2 + (y - by) ^ 2)
            if d >= lo and d <= hi and self:walkable(x, y) then return true end
        end
        return false
    end
end

local function disc_target(points)
    local r2 = METEOR_REACH * METEOR_REACH
    return function(cx, cy)
        for _, p in ipairs(points) do
            local dx, dy = cx - p[1], cy - p[2]
            if dx * dx + dy * dy <= r2 then return true end
        end
        return false
    end
end

-- the field of `key`: made (at once in a job or in the bench), or queued for the background and the last of its family
-- (else `fallback`) given meanwhile
function G_:get(key, family, make, fallback)
    local f = self.fields[key]
    if f then return f end
    local in_job = SAI.yieldable and SAI.yieldable()
    if in_job or not SAI.ASYNC then
        f = make()
        self.fields[key] = f
        self.last[family] = f
        return f
    end
    if not self.queued[key] then
        self.queued[key] = true
        self.queue[#self.queue + 1] = {key = key, family = family, make = make}
    end
    return self.last[family] or fallback
end

-- the background work: the queued fields, then the "ahead" computations (one coroutine at a time)
function G_:work(pieces)
    for _ = 1, pieces do
        local jb = self.running
        if not jb then
            local q = table.remove(self.queue, 1)
            if not q then return end
            jb = {q = q, co = SAI.cocreate(function() return q.make() end)}
            self.running = jb
        end
        local c0 = SAI.PROFILE_JOBS and os.clock()
        local ok, res = coroutine.resume(jb.co)
        if c0 then
            local dt = os.clock() - c0
            if not SAI.GJ_WORST or dt > SAI.GJ_WORST[1] then
                SAI.GJ_WORST = {dt, tostring(jb.q.key), debug.traceback(jb.co, "", 0)}
            end
        end
        if not ok then
            self.running = nil
            error(res)
        end
        if coroutine.status(jb.co) == "dead" then
            self.running = nil
            if jb.q.key then
                self.fields[jb.q.key] = res
                self.last[jb.q.family] = res
                self.queued[jb.q.key] = nil
            end
        end
    end
end

-- the fields of every monster alive (made first: goals.LevelGoals.__init__ has them from its cache)
function G_:made_meteor()
    return self:get("meteor|all", "made", function()
        return SAI.goal_field(self.L, disc_target(self.meteors), self.blockers)
    end, nil)
end

function G_:made_throw(bid)
    local b = nil
    for _, x in ipairs(self.blockers) do if x.id == bid then b = x end end
    return self:get("throw|" .. bid .. "|all", "made", function()
        return SAI.goal_field(self.L, self:throw_target(b), self.blockers, nil, 40)
    end, nil)
end

function G_:set_present(positions)
    if positions == nil then
        self.present, self.present_xy = nil, nil
        return
    end
    self.present_xy = positions
    local pr = {}
    for k, m in ipairs(self.meteors) do
        for _, p in ipairs(positions) do
            if sqrt((m[1] - p[1]) ^ 2 + (m[2] - p[2]) ^ 2) <= PRESENT_TOL then pr[#pr + 1] = k break end
        end
    end
    self.present = pr
end

function G_:present_meteors()
    return self.present_xy or self.meteors
end

function G_:reaches(fld, x, y)
    if fld == nil then return false end
    if SAI.dist_here(fld, x, y) < huge then return true end
    for _, r in ipairs(NEAR_STEPS) do
        for k = 0, 7 do
            local a = k * math.pi / 4.0
            if SAI.dist_here(fld, x + r * math.cos(a), y + r * math.sin(a)) < huge then return true end
        end
    end
    return false
end

function G_:throw_level(bid, alive)
    if self:all_alive(alive) then return self:made_throw(bid) end
    local b = nil
    for _, x in ipairs(self.blockers) do if x.id == bid then b = x end end
    local walls = {}
    local set = {[bid] = true}
    for _, a in ipairs(alive) do set[a] = true end
    for _, x in ipairs(self.blockers) do if set[x.id] then walls[#walls + 1] = x end end
    return self:get("throw|" .. bid .. "|" .. ids_key(alive), "throw|" .. bid, function()
        return SAI.goal_field(self.L, self:throw_target(b), walls, nil, 40)
    end, self.fields["throw|" .. bid .. "|all"])
end

function G_:spot_field(xy, alive)
    local x, y = xy[1], xy[2]
    return self:get("spot|" .. pos_key(x, y) .. "|" .. ids_key(alive), "spot|" .. pos_key(x, y), function()
        return SAI.goal_field(self.L, disc_target({{x, y}}), self:walls_of(alive))
    end, nil)
end

function G_:one_meteor_field(xy, alive)
    local met = self:present_meteors()
    local near = false
    for _, m in ipairs(met) do
        if sqrt((m[1] - xy[1]) ^ 2 + (m[2] - xy[2]) ^ 2) <= PRESENT_TOL then near = true break end
    end
    if not near then return nil end
    local x, y = xy[1], xy[2]
    return self:get("meteor1|" .. pos_key(x, y) .. "|" .. ids_key(alive), "meteor1|" .. pos_key(x, y), function()
        return SAI.goal_field(self.L, disc_target({{x, y}}), self:walls_of(alive))
    end, nil)
end

-- goals._compute_ahead: {meteor key: worth fetching} (from it a monster can be shot, and once it has fallen another
-- meteor on the ground can still be reached, or it was the last one)
function G_:compute_ahead(alive, met)
    local good = {}
    for _, m in ipairs(met) do
        local ok = false
        for _, b in ipairs(alive) do
            if SAI.dist_here(self:throw_level(b, alive), m[1], m[2]) < huge then
                local rest = {}
                for _, a in ipairs(alive) do if a ~= b then rest[#rest + 1] = a end end
                if #rest == 0 then ok = true break end
                for _, m2 in ipairs(met) do
                    if not (m2[1] == m[1] and m2[2] == m[2]) then
                        if SAI.dist_here(self:spot_field(m2, rest), m[1], m[2]) < huge then ok = true break end
                    end
                end
                if ok then break end
            end
        end
        good[m[1] .. ":" .. m[2]] = ok
    end
    return good
end

function G_:good_meteors(alive, met)
    if #met < 2 or alive == nil or #alive < 2 then return met end
    local mk = {}
    for _, m in ipairs(met) do mk[#mk + 1] = m[1] .. ":" .. m[2] end
    table.sort(mk)
    local key = ids_key(alive) .. "|" .. table.concat(mk, ";")
    local good = self.ahead[key]
    if good == nil then
        -- (always in the background, as goals.good_meteors does in a thread: until it is known, every meteor; the AI
        -- goes for the nearest at first, as the Python one did)
        local in_job = SAI.yieldable and SAI.yieldable()
        if in_job then
            good = self:compute_ahead(alive, met)
            self.ahead[key] = good
        else
            if not self.queued[key] then
                self.queued[key] = true
                local a2, m2 = {}, {}
                for i, v in ipairs(alive) do a2[i] = v end
                for i, v in ipairs(met) do m2[i] = v end
                self.queue[#self.queue + 1] = {make = function()
                    self.ahead[key] = self:compute_ahead(a2, m2)
                    self.queued[key] = nil
                end}
            end
            return met
        end
    end
    local keep = {}
    for _, m in ipairs(met) do
        local g = good[m[1] .. ":" .. m[2]]
        if g == nil or g then keep[#keep + 1] = m end
    end
    return #keep > 0 and keep or met
end

function G_:meteor_field(alive)
    local met, every
    if self.present_xy == nil then
        met, every = self.meteors, true
    else
        met = self.present_xy
        every = #met == #self.meteors and #(self.present or {}) == #self.meteors
    end
    if #met == 0 then return nil end
    local kept = self:good_meteors(alive, met)
    if #kept < #met then met, every = kept, false end
    if every and self:all_alive(alive) then return self:made_meteor() end
    local pk = {}
    for _, m in ipairs(met) do pk[#pk + 1] = pos_key(m[1], m[2]) end
    table.sort(pk)
    local pts = {}
    for i, m in ipairs(met) do pts[i] = {m[1], m[2]} end
    return self:get("meteor|" .. table.concat(pk, ";") .. "|" .. ids_key(alive), "meteor", function()
        return SAI.goal_field(self.L, disc_target(pts), self:walls_of(alive))
    end, self.fields["meteor|all"])
end

-- goals.live_spots: the places of the meteors at the start whose monster (the one whose throw zone is nearest) is alive
function G_:live_spots(alive)
    if self.spot_monster == nil then
        local pair = {}
        local ready = true
        for k, m in ipairs(self.meteors) do
            local best, bd = nil, huge
            for _, b in ipairs(self.blockers) do
                local f = self.fields["throw|" .. b.id .. "|all"]
                if not f then ready = false else
                    local d = SAI.dist_here(f, m[1], m[2])
                    if d < bd or (d == bd and best ~= nil and b.id < best) then best, bd = b.id, d end
                end
            end
            pair[k] = best
        end
        if not ready then
            local out = {}
            for _, m in ipairs(self.meteors) do out[#out + 1] = m end
            return out
        end
        self.spot_monster = pair
    end
    local set = {}
    for _, a in ipairs(alive or {}) do set[a] = true end
    local out = {}
    for k, m in ipairs(self.meteors) do
        local b = self.spot_monster[k]
        if b == nil or set[b] then out[#out + 1] = m end
    end
    return out
end

function G_:good_throw_targets(alive)
    self:live_spots(alive)
    local spots = {}
    if self.spot_monster then
        for k, m in ipairs(self.meteors) do
            local b = self.spot_monster[k]
            if b ~= nil then spots[b] = m end
        end
    end
    local mine = {}
    for _, b in ipairs(alive) do if spots[b] then mine[#mine + 1] = spots[b] end end
    local good = {}
    local list = #mine >= 2 and self:good_meteors(alive, mine) or mine
    for _, m in ipairs(list) do good[m[1] .. ":" .. m[2]] = true end
    local out = {}
    for _, b in ipairs(alive) do
        if spots[b] == nil or good[spots[b][1] .. ":" .. spots[b][2]] then out[#out + 1] = b end
    end
    return out
end

-- goals.standing_point: the point nearest (x, y), within radius, in range of monster bid, on walking ground
function G_:standing_point(bid, x, y, radius)
    radius = radius or 96.0
    local b = nil
    for _, v in ipairs(self.blockers) do if v.id == bid then b = v end end
    if not b then return nil end
    local lo, hi = b.reach + 40.0, THROW_RANGE - THROW_MARGIN
    local pts = {}
    local ys = y - radius
    while ys <= y + radius + 1e-9 do
        local xs = x - radius
        while xs <= x + radius + 1e-9 do
            local d = sqrt((xs - b.x) ^ 2 + (ys - b.y) ^ 2)
            if d >= lo and d <= hi then pts[#pts + 1] = {xs, ys} end
            xs = xs + 4.0
        end
        ys = ys + 4.0
    end
    for _, m in ipairs({20.0, 14.0, 8.0}) do
        local best, bd = nil, huge
        for _, p in ipairs(pts) do
            if self:walkable(p[1], p[2], m) then
                local dd = sqrt((p[1] - x) ^ 2 + (p[2] - y) ^ 2)
                if dd < bd then best, bd = p, dd end
            end
        end
        if best then return best end
    end
    return nil
end

-- goals.LevelGoals.choose (the loops of the levels without a finish: not here). Returns the goal's name and its field
-- (nil: the course of the level)
-- st: this AI's own state ({job, on_meteor}: the goals are shared by the AIs of the level)
function G_:choose(has_meteor, alive, x, y, team_meteor, st)
    st = st or {}
    if not self.active or #alive == 0 then return GOAL_END, nil end
    if has_meteor then st.on_meteor = nil end
    if st.job ~= nil then
        local kind, arg = st.job[1], st.job[2]
        if kind == "meteor" and not has_meteor then
            local fld = self:one_meteor_field(arg, alive)
            if fld ~= nil then
                if self:reaches(fld, x, y) then
                    st.on_meteor = arg
                    return GOAL_METEOR, fld
                end
                if st.on_meteor == arg then return GOAL_METEOR, fld end
            end
        elseif kind == "goto" and not has_meteor then
            local fld = self:spot_field(arg, alive)
            if fld ~= nil and self:reaches(fld, x, y) then return GOAL_METEOR, fld end
        elseif kind == "throw" and has_meteor then
            for _, a in ipairs(alive) do
                if a == arg then return GOAL_THROW, self:throw_level(arg, alive) end
            end
        elseif kind == "wait" then
            team_meteor = true
        end
    end
    if not has_meteor and not team_meteor then
        local fld = self:meteor_field(alive)
        if fld ~= nil then
            if self:reaches(fld, x, y) then
                st.on_meteor = "any"
                return GOAL_METEOR, fld
            end
            if st.on_meteor == "any" then return GOAL_METEOR, fld end
        end
    end
    local cands = alive
    if has_meteor and #cands > 1 then
        local ok = self:good_throw_targets(alive)
        local reach = {}
        for _, b in ipairs(ok) do
            local f = self:throw_level(b, alive)
            if f and SAI.dist_here(f, x, y) < huge then reach[#reach + 1] = b end
        end
        if #reach > 0 then cands = reach end
    end
    local best, bd = nil, huge
    for _, b in ipairs(cands) do
        local f = self:throw_level(b, alive)
        local d = f and SAI.dist_here(f, x, y) or huge
        if best == nil or d < bd then best, bd = b, d end
    end
    if has_meteor then
        local any = false
        for _, b in ipairs(alive) do
            if self:reaches(self:throw_level(b, alive), x, y) then any = true break end
        end
        if not any then return GOAL_END, nil end
    end
    return has_meteor and GOAL_THROW or GOAL_WAIT_THROW, self:throw_level(best, alive)
end

-- piloter.share_meteor_work: who does what (co-op). heroes: {{n, x, y, has, ai}}; alive ids; meteors {{x, y}};
-- throw_dist(b, x, y); sticky: the last shares; counts(n); spots. Returns {[n] = {kind, arg}} for the AIs.
local SHARE_STICKY = 300.0
local function same_job(a, b)
    if a == nil or b == nil or a[1] ~= b[1] then return false end
    if type(a[2]) == "table" and type(b[2]) == "table" then return a[2][1] == b[2][1] and a[2][2] == b[2][2] end
    return a[2] == b[2]
end
function SAI.share_meteor_work(heroes, blockers, hits, meteors, throw_dist, sticky, counts, spots)
    sticky = sticky or {}
    local need = {}
    for _, b in ipairs(blockers) do need[b] = hits[b] or 1 end
    local jobs = {}
    local function by(a, b)
        if a[1] ~= b[1] then return a[1] < b[1] end
        if a[2] ~= b[2] then return a[2] < b[2] end
        return tostring(a[3]) < tostring(b[3])
    end
    local pairs_ = {}
    for _, h in ipairs(heroes) do
        if h[4] then
            for _, b in ipairs(blockers) do
                local d = throw_dist(b, h[2], h[3])
                if not (d < huge) then d = 1e8 end
                pairs_[#pairs_ + 1] = {d - (same_job(sticky[h[1]], {"throw", b}) and SHARE_STICKY or 0.0), h[1], b}
            end
        end
    end
    table.sort(pairs_, by)
    local taken = {}
    for _, p in ipairs(pairs_) do
        local n, b = p[2], p[3]
        if not taken[n] and need[b] > 0 then
            taken[n] = true
            if counts == nil or counts(n) then need[b] = need[b] - 1 end
            jobs[n] = {"throw", b}
        end
    end
    for _, p in ipairs(pairs_) do
        local n, b = p[2], p[3]
        if not taken[n] then
            taken[n] = true
            jobs[n] = {"throw", b}
        end
    end
    local left = 0
    for _, v in pairs(need) do if v > 0 then left = left + v end end
    local open_need = left
    pairs_ = {}
    for _, h in ipairs(heroes) do
        if h[5] and not h[4] then
            for mi, m in ipairs(meteors) do
                local st = sticky[h[1]]
                local bonus = (same_job(st, {"meteor", m}) or same_job(st, {"spare", m})) and SHARE_STICKY or 0.0
                pairs_[#pairs_ + 1] = {sqrt((m[1] - h[2]) ^ 2 + (m[2] - h[3]) ^ 2) - bonus, h[1], mi}
            end
        end
    end
    table.sort(pairs_, by)
    local used = {}
    for _, p in ipairs(pairs_) do
        local n, mi = p[2], p[3]
        if jobs[n] == nil and not used[mi] then
            used[mi] = true
            jobs[n] = {left > 0 and "meteor" or "spare", meteors[mi]}
            left = left - 1
        end
    end
    local spot_used = {}
    local hs = {}
    for _, h in ipairs(heroes) do hs[#hs + 1] = h end
    table.sort(hs, function(a, b) return a[1] < b[1] end)
    for _, h in ipairs(hs) do
        if h[5] and jobs[h[1]] == nil and open_need > 0 and #spots > 0 then
            local best, bu, bd = nil, huge, huge
            for _, sp in ipairs(spots) do
                local u = spot_used[sp[1] .. ":" .. sp[2]] or 0
                local d = sqrt((sp[1] - h[2]) ^ 2 + (sp[2] - h[3]) ^ 2)
                if u < bu or (u == bu and d < bd) then best, bu, bd = sp, u, d end
            end
            spot_used[best[1] .. ":" .. best[2]] = bu + 1
            jobs[h[1]] = {"goto", {best[1], best[2]}}
        end
    end
    for _, h in ipairs(heroes) do
        if h[5] and jobs[h[1]] == nil then jobs[h[1]] = {"wait", nil} end
    end
    local out = {}
    for _, h in ipairs(heroes) do
        if h[5] and jobs[h[1]] then out[h[1]] = jobs[h[1]] end
    end
    return out
end
