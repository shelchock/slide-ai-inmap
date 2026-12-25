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
local POP_WORK = 200                         -- (of 16 cells of geodesic below)
local WORK_US = 0.08                         -- (us of the reference Lua a unit of the work counted below: engine.lua SAI.job_spend)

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

-- terrain.geodesic_field with a target: L the level (raster nx, ny, ox, oy, res), G its goal data; target(cx, cy, ci, cj)
-- -> is the cell a target; discs: {{x, y, r}} made deadly (the raster points within r); returns {dist, via}
local function geodesic(L, G, target, discs)
    local gx, gy, cell = G.gx, G.gy, L.cell
    local x0, y0, res, nx, ny = L.ox, L.oy, L.res, L.nx, L.ny
    local work = 0
    local function spend(n)
        work = work + n
        if work >= 200 then
            local w = work
            work = 0
            SAI.job_spend(w * WORK_US)
        end
    end
    -- the raster point of each grid cell's centre, and whether it is deadly (guide, then the discs)
    local ci, cj = {}, {}
    for i = 0, gx - 1 do ci[i] = min(max(SAI.rint((cell * (i + 0.5)) / res), 0), nx - 1) end
    for j = 0, gy - 1 do cj[j] = min(max(SAI.rint((cell * (j + 0.5)) / res), 0), ny - 1) end
    -- the cells whose raster point is within a disc: from each disc, the cells around it (every cell looked at every disc:
    -- 15 s of work a field on Penguin 11, 1140 monsters)
    local shut = {}
    for _, w in ipairs(discs or {}) do
        local wx, wy, r = w[1], w[2], w[3]
        local reach = r + res
        local i0, i1 = max(floor((wx - reach - x0) / cell - 0.5), 0), min(floor((wx + reach - x0) / cell - 0.5) + 1, gx - 1)
        local j0, j1 = max(floor((wy - reach - y0) / cell - 0.5), 0), min(floor((wy + reach - y0) / cell - 0.5) + 1, gy - 1)
        for j = j0, j1 do
            local dy = y0 + res * cj[j] - wy
            for i = i0, i1 do
                local dx = x0 + res * ci[i] - wx
                if dx * dx + dy * dy <= r * r then shut[j * gx + i + 1] = true end
            end
        end
        spend(6 + 2 * max(i1 - i0 + 1, 0) * max(j1 - j0 + 1, 0))
    end
    -- (dist: in blocks, the cells that are not passable at -huge until SAI.field_done: engine.lua, "fields and directions")
    local dist, via = {}, {}
    local h = {}
    local blk, nb = {}, 0
    dist[0] = blk
    for j = 0, gy - 1 do
        local row = G.kill[cj[j] + 1]
        local cy = y0 + cell * (j + 0.5)
        local q, nr = 1, #row                           -- (the first interval that does not end before the cell)
        for i = 0, gx - 1 do
            if i % 32 == 0 then spend(32 * 6) end
            local id = j * gx + i + 1
            local c = ci[i]
            while q < nr and row[q + 1] < c do q = q + 2 end
            if nb == 1024 then
                blk, nb = {}, 0
                dist[#dist + 1] = blk
            end
            nb = nb + 1
            if (q < nr and row[q] <= c) or shut[id] then
                blk[nb] = -huge
            elseif target(x0 + cell * (i + 0.5), cy, ci[i], cj[j]) then
                blk[nb] = 0.0
                local m = #h
                h[m + 1], h[m + 2] = 0.0, id
            else
                blk[nb] = huge
            end
        end
    end
    local lk, first, after = G.links, G.link_first, G.link_after         -- (the jumps, lanes and portals, by landing cell: links_by_landing)
    -- From the nearest cells on. In lists by distance, one for each length of a cell, instead of a heap (2026-12-23: the same distances,
    -- twice as fast): a step between cells is at least that long, so the cells of a list do not change each other's distance; a link
    -- that is shorter puts its cell at the end of the list being read.
    local pen = G.penv
    local lists, far = {[0] = h}, 0
    local cost = {}
    for s = 1, 8 do cost[s] = SC[s] * cell end
    local pops, at = 0, 0
    while at <= far do
        local l = lists[at]
        local k0, n = 1, l and #l or 0
        while k0 <= n do
            pops = pops + 1
            if pops % 16 == 0 then spend(POP_WORK) end
            local d, id = l[k0], l[k0 + 1]
            k0 = k0 + 2
            if d <= dist[(id - 1) >> 10][((id - 1) & 1023) + 1] then
                local j, i = (id - 1) // gx, (id - 1) % gx
                local e = first and first[(id - 1) >> 10]
                e = e and e[((id - 1) & 1023) + 1] or 0
                while e > 0 do
                    local s = lk[5 * e - 4] * gx + lk[5 * e - 3] + 1
                    local q, k = (s - 1) >> 10, ((s - 1) & 1023) + 1
                    local nd = d + lk[5 * e] + pen[q][k]
                    if nd < dist[q][k] then
                        dist[q][k] = nd
                        via[s] = id
                        local to = max(nd // cell | 0, at)
                        local b = lists[to]
                        if not b then
                            b = {}
                            lists[to] = b
                            if to > far then far = to end
                        end
                        local m = #b
                        b[m + 1], b[m + 2] = nd, s
                        if to == at then n = m + 2 end
                    end
                    e = after[e]
                end
                for s = 1, 8 do
                    local nj, ni = j + SDJ[s], i + SDI[s]
                    if nj >= 0 and nj < gy and ni >= 0 and ni < gx then
                        local o = nj * gx + ni
                        local q, k = o >> 10, (o & 1023) + 1
                        local b, nd = dist[q], d + cost[s] + pen[q][k]
                        if nd < b[k] then
                            local e, f = j * gx + ni, nj * gx + i
                            if SDJ[s] == 0 or SDI[s] == 0 or (dist[e >> 10][(e & 1023) + 1] ~= -huge
                                    and dist[f >> 10][(f & 1023) + 1] ~= -huge) then
                                b[k] = nd
                                via[o + 1] = nil
                                local to = max(nd // cell | 0, at)
                                local c = lists[to]
                                if not c then
                                    c = {}
                                    lists[to] = c
                                    if to > far then far = to end
                                end
                                local m = #c
                                c[m + 1], c[m + 2] = nd, o + 1
                                if to == at then n = m + 2 end
                            end
                        end
                    end
                end
            end
        end
        lists[at] = nil
        at = at + 1
    end
    local made = SAI.field_done(dist)
    return made, via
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
-- wrong: the corridors that cost a lot, the lava's waves come up them (cells: first, last, ...; goals.LevelGoals._field)
local WRONG_WAY = 50.0
function SAI.goal_field(L, target, blockers, strict, tcost, wrong)
    local G = SAI.goal_data(L)
    if wrong then
        local pen = setmetatable({}, {__index = G.penv})
        for q = 1, #wrong, 2 do
            for id = wrong[q], wrong[q + 1] do
                local b = rawget(pen, id >> 10)
                if not b then
                    b = table.move(G.penv[id >> 10], 1, 1024, 1, {})
                    pen[id >> 10] = b
                end
                b[(id & 1023) + 1] = b[(id & 1023) + 1] + WRONG_WAY
            end
        end
        G = setmetatable({penv = pen}, {__index = G})
    end
    local gx, gy, cell = G.gx, G.gy, L.cell
    -- the target cells, and those of them with room (not within TARGET_CLEAR of the guide's deadly ground)
    -- ({[id >> 10] = {[id & 1023] = true: with room, false: without}}: only those cells)
    local mask, any_free = {}, false
    local work = 0
    for j = 0, gy - 1 do
        local cy = L.oy + cell * (j + 0.5)
        local rj = min(max(SAI.rint((cy - L.oy) / L.res), 0), L.ny - 1)
        local room = G.roomr[rj + 1]
        for i = 0, gx - 1 do
            local cx = L.ox + cell * (i + 0.5)
            local id = j * gx + i + 1
            local m = target(cx, cy)
            work = work + (tcost or 4)
            if work >= 200 then
            local w = work
            work = 0
            SAI.job_spend(w * WORK_US)
        end
            if m then
                local ri = min(max(SAI.rint((cx - L.ox) / L.res), 0), L.nx - 1)
                local free = not in_intervals(room, ri)
                local b = mask[id >> 10]
                if not b then
                    b = {}
                    mask[id >> 10] = b
                end
                b[id & 1023] = free
                any_free = any_free or free
            end
        end
    end
    local function tgt_of(cx, cy, ci, cj) return false end
    local function wanted(i, j)
        local id = j * gx + i + 1
        local b = mask[id >> 10]
        local v = b and b[id & 1023]
        return v or (v == false and not any_free)
    end
    local base, through_back = {}, nil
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
    local probes = G.probes or {}
    local function all_reached(d)
        for q = 0, #probes // 2 - 1 do if not finite_at(d, probes[2 * q + 1], probes[2 * q + 2]) then return false end end
        return true
    end
    -- (the field without these walls is made only when it is needed: with every probe reached, it could not say otherwise)
    local function made()
    local dist, via
    local kept = false
    for _, ws in ipairs(G.walls or {}) do
        if #ws == 0 then break end
        local d2, v2 = run(ws)              -- (ws: {{x, y, r}, ...})
        local same = all_reached(d2)
        if not same then
            if not dist then dist, via = run(nil) end
            same = true
            for q = 0, #probes // 2 - 1 do
                local x, y = probes[2 * q + 1], probes[2 * q + 2]
                if finite_at(d2, x, y) ~= finite_at(dist, x, y) then same = false break end
            end
        end
        if same then
            dist, via = d2, v2
            kept = true
            break
        end
    end
    if not dist then dist, via = run(nil) end
    if not kept and strict and G.walls_strict and #G.walls_strict > 0 then
        dist, via = run(G.walls_strict)
    end
    return dist, via
    end
    local dist, via = made()
    if #back > 0 and not strict and probes[1] and not finite_at(dist, probes[1], probes[2]) then
        -- (a portal that sends back on the way to the finish may be the way to a meteor: the start is cut off from it, then these
        -- portals are no walls: goals._plain_field)
        local with = base
        base = {}
        for q = #back // 3 + 1, #with do base[#base + 1] = with[q] end
        local d2, v2 = made()
        if finite_at(d2, probes[1], probes[2]) then dist, via, through_back = d2, v2, true end
    end
    return {dist = dist, pdir = SAI.directions(dist, gx, gy, via), dw = gx, dh = gy, gox = L.ox, goy = L.oy,
            cell = cell, endr = NEVER, through_back = through_back}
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

-- the union of a (sorted, joined) and of the intervals of row, each grown by k on both sides, within 0 .. last
local function join_grown(a, row, k, last)
    local out, n = {}, 0
    local p, q, na, nr = 1, 1, #a, #row
    while p < na or q < nr do
        local s, e
        if q >= nr or (p < na and a[p] <= max(0, row[q] - k)) then
            s, e = a[p], a[p + 1]
            p = p + 2
        else
            s, e = max(0, row[q] - k), min(last, row[q + 1] + k)
            q = q + 2
        end
        if n > 0 and s <= out[n] + 1 then
            if e > out[n] then out[n] = e end
        else
            out[n + 1], out[n + 2] = s, e
            n = n + 2
        end
    end
    return out
end

-- The links by landing cell: first[o >> 10][(o & 1023) + 1]: the number of the first link that lands on cell o (0-based), after[e]: the next
-- link of the same cell, 0 none. Made once a level: every field made its own, a small table a link, in one piece and not counted
-- (22,414 links on DS level 3: 5 to 10 ms, and 2 MB for the garbage collector, at each new way to a meteor; 2026-12-25)
local function links_by_landing(lk, gx, spend)
    local first, after = {}, {}
    for e = 1, #lk // 5 do
        after[e] = 0
        if e % 64 == 0 then spend(64) end
    end
    for e = #lk // 5, 1, -1 do
        local o = lk[5 * e - 2] * gx + lk[5 * e - 1]
        local b, k = first[o >> 10], (o & 1023) + 1
        if not b then
            b = {}
            first[o >> 10] = b
        end
        after[e], b[k] = b[k] or 0, e
        if e % 64 == 0 then spend(5 * 64) end
    end
    return first, after
end

-- L.goals.dirty = {j0, j1}: raster rows (1-based) whose ground has changed since (SAI.repaint): only what depends on them is made again.
function SAI.goal_prepare(L)
    local given = L.goals or {}
    L.goals = given
    while not (given.ready and not given.dirty) do
        if given.preparing and SAI.yieldable and SAI.yieldable() then
            -- (being made by another job: wait for it, in this coroutine, rather than make it twice)
            if L.fjobs then L.fjobs.first["goal data"] = SAI.FJ_CALLS or 0 end
            coroutine.yield()
        else
            given.preparing = true
            local old, dirty = given.ready and given, given.dirty
            given.dirty = nil
            SAI.goal_prepare_rows(L, given, old, dirty)
            given.ready, given.preparing = true, nil
        end
    end
    return given
end

-- (made in a table apart, given when whole: a field under way keeps the rows it started with). old: what is there already, all of it but
-- what the rows dirty[1] .. dirty[2] change.
function SAI.goal_prepare_rows(L, given, old, dirty)
    local G = {}
    local y0, y1 = 1, L.ny
    if old then y0, y1 = dirty[1], dirty[2] end
    local nx, ny, res, cell = L.nx, L.ny, L.res, L.cell
    G.gx = floor(((nx - 1) * res) // cell)
    G.gy = floor(((ny - 1) * res) // cell)
    local work = 0
    local function spend(n)
        work = work + n
        if work >= 200 then
            local w = work
            work = 0
            SAI.job_spend(w * WORK_US)
        end
    end
    local function code_at(i, j) return L.code_unpadded(i, j) end
    -- the guide
    local reach = 2 * max(floor(SMALL_KILL / 2.0 / res), 1) + 2
    G.kill, G.fill = {}, {}
    if old then
        for j = 1, ny do G.kill[j], G.fill[j] = old.kill[j], old.fill[j] end
        spend(ny // 4)
        y0, y1 = max(1, y0 - reach), min(ny, y1 + reach)
    end
    for j = y0, y1 do
        G.fill[j] = nil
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
        G.kill[j] = join_grown(join_grown({}, L.kill_rows[j], 0, nx - 1), stay, 0, nx - 1)
        spend(4 + #L.kill_rows[j] + #stay)
    end
    -- (deadly too: the lines of ground one or two samples wide across deadly ground, and what they made small: the data's `cracks`)
    local cracks, q = given.cracks or {}, 1
    while cracks[q] and cracks[q] < y0 do q = q + 3 end
    spend(q // 30)
    while cracks[q] and cracks[q] <= y1 do
        local j, run = cracks[q], {}
        while cracks[q] == j do
            run[#run + 1], run[#run + 2] = cracks[q + 1], cracks[q + 2]
            q = q + 3
        end
        G.kill[j] = join_grown(G.kill[j], run, 0, nx - 1)
        spend(4 + #run + #G.kill[j] // 2)
        local fill = G.fill[j]
        if fill then
            for r = 1, #run, 2 do for i = run[r], run[r + 1] do fill[i] = nil end end
        end
    end
    -- the room: deadly guide cells within the square of half-side k
    local k = SAI.rint(TARGET_CLEAR / res)
    G.roomr = {}
    if old then for j = 1, ny do G.roomr[j] = old.roomr[j] end end
    for j = old and max(1, y0 - k) or 1, old and min(ny, y1 + k) or ny do
        -- (row by row, the hand given back between two: sorting them all at once took up to 10 ms on Penguin 11)
        local list = {}
        for jj = max(1, j - k), min(ny, j + k) do
            list = join_grown(list, G.kill[jj], k, nx - 1)
            spend(2 + #list + #G.kill[jj] // 2)
        end
        G.roomr[j] = list
    end
    -- the penalty: walking ground pays EDGE_WEIGHT (ice EDGE_WEIGHT_ICE) per EDGE_STEP within EDGE_MARGIN of the
    -- guide's deadly ground (the Chebyshev distance in raster cells), plus the spawners' cost
    local kmax = floor(EDGE_MARGIN / EDGE_STEP)
    local reachk = {}
    for n = 1, kmax do reachk[n] = max(SAI.rint(n * EDGE_STEP / res), 1) end
    local far = reachk[kmax]
    local gx, gy = G.gx, G.gy
    local pen = {}
    if old then
        for b = 0, (gx * gy - 1) >> 10 do
            pen[b] = table.move(old.penv[b], 1, #old.penv[b], 1, {})
            spend(100)
        end
    end
    local sp = {}
    for _, d in ipairs(L.spawners or {}) do
        if d.period < huge then sp[#sp + 1] = SAI.new_spawner(d) end
    end
    for j = 0, gy - 1 do
        local cy = L.oy + cell * (j + 0.5)
        local rj = min(max(SAI.rint((cell * (j + 0.5)) / res), 0), ny - 1)
        if old and (rj + 1 < y0 - far or rj + 1 > y1 + far) then goto next_row end
        -- (the first interval of each raster row not too far on the left of the cell: it only moves right along the row.
        -- Every interval was gone through at every cell, and not counted: pieces of 19 ms on Penguin 11)
        do
        local from = {}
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
            spend(4 + 4 * #sp)
            if w > 0.0 then
                spend(5 * (2 * far + 1))
                local best = far + 1
                for dj = -far, far do
                    local jj = rj + dj
                    if jj >= 0 and jj < ny and abs(dj) < best then
                        local row = G.kill[jj + 1]
                        local n = #row
                        local q0 = from[dj] or 1
                        while q0 < n and row[q0 + 1] < ri - far do q0 = q0 + 2 end
                        from[dj] = q0
                        for q = q0, n, 2 do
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
            local o = j * gx + i
            local b = pen[o >> 10]
            if not b then
                b = {}
                pen[o >> 10] = b
            end
            b[(o & 1023) + 1] = p + c
        end
        end
        ::next_row::
    end
    G.penv = pen
    if given.links and #given.links > 0 and not given.link_first then given.link_first, given.link_after = links_by_landing(given.links, gx, spend) end
    given.gx, given.gy, given.kill, given.fill, given.roomr, given.penv = G.gx, G.gy, G.kill, G.fill, G.roomr, G.penv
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
-- A monster that survives a meteor goes about 95 units straight away from the thrower and stays there (measured in the companion's logs of
-- 23 and 24 December 2026): the goals follow it (G_:place) once it has stood within STOOD_TOL for STOOD_FOR s, MOVED_TOL from where they had it
local MOVED_TOL, STOOD_TOL, STOOD_FOR = 4.0, 1.0, 0.3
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
    self.home, self.moved, self.look = self.blockers, nil, {}      -- (where the level puts the monsters; what G_:place knows of the others)
    self.order, self.order_memo = d.order, {}          -- which meteor at which monster, when it matters (order.py)
    self.carriers, self.carried, self.carry_seen = 0, {}, nil
    self.turns, self.running = 0, nil                  -- (the background work: G_:work)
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

-- Where monster id stands at t (s). A monster that moved gets a new entry in a new list: the fields being made keep the one they began with
function G_:place(id, x, y, t)
    local at = self.look[id]
    if not at then
        at = {x, y, t}
        self.look[id] = at
    elseif max(abs(x - at[1]), abs(y - at[2])) > STOOD_TOL then
        at[1], at[2], at[3] = x, y, t
    end
    if t - at[3] < STOOD_FOR and t >= at[3] then return end
    for q, h in ipairs(self.home) do
        if h.id == id then
            local b = self.blockers[q]
            local back = max(abs(x - h.x), abs(y - h.y)) <= MOVED_TOL
            if h.rect or back and b == h or not back and max(abs(x - b.x), abs(y - b.y)) <= MOVED_TOL then return end
            local list, moved, any = {}, {}, false
            for k, v in ipairs(self.blockers) do list[k] = v end
            list[q] = back and h or {id = id, x = x, y = y, reach = h.reach, hits = h.hits}
            for k, v in ipairs(list) do
                if v ~= self.home[k] then moved[v.id], any = "@" .. v.id .. ":" .. SAI.rint(v.x) .. ":" .. SAI.rint(v.y), true end
            end
            self.blockers, self.moved = list, any and moved or nil
            return
        end
    end
end

-- ids_key, with the places of those that have moved: the key of a field
function G_:field_key(alive)
    local key = ids_key(alive)
    if self.moved then
        for _, b in ipairs(self:walls_of(alive)) do key = key .. (self.moved[b.id] or "") end
    end
    return key
end

function G_:walls_of(alive)
    if alive == nil then return self.blockers end
    local set = {}
    for _, b in ipairs(alive) do set[b] = true end
    local out = {}
    for _, b in ipairs(self.blockers) do if set[b.id] then out[#out + 1] = b end end
    return out
end

function G_:all_alive(alive)
    return self.moved == nil and (alive == nil or #alive == #self.blockers)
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
    local r = b.rect            -- (the meteor is carried into this region: killers.deliveries)
    if r then return function(cx, cy) return cx >= r[1] and cx <= r[3] and cy >= r[2] and cy <= r[4] end end
    return function(cx, cy)
        for _, o in ipairs(SUB) do
            local x, y = cx + o[1], cy + o[2]
            local d = sqrt((x - bx) * (x - bx) + (y - by) * (y - by))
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

-- The background work (G_:work): what an AI needs now first, then what it will need once the meteor it carries is thrown (prepare_next), then
-- what tells which meteor is worth fetching (good_meteors), then the ways to a monster that only take a fallen one out of the walls (the way
-- of before still leads there). What nobody asks for any more while the rest is asked for is given up. In the order they came, the way to
-- the next meteor waited behind ways of before the last monster fell: the AI stood for 40 s at the place of the meteor it had thrown
-- (DS level 3, 2026-12-24)
local BETTER, AHEAD, SOON, NOW = 1, 2, 3, 4
local ASKED_NOW, ASKED_OLD = 60, 300                   -- (turns of background work: about 0.01 s each)

function G_:ask(key, family, make, rank)
    local q = self.queued[key]
    if not q then
        q = {key = key, family = family, make = make}
        self.queued[key] = q
        self.queue[#self.queue + 1] = q
    end
    q.asked, q[rank] = self.turns, self.turns
end

function G_:next_job()
    if self.running and self.L.goals.preparing then return self.running end        -- (all would wait for what it prepares: goal_prepare)
    local newest = 0
    for _, q in ipairs(self.queue) do newest = max(newest, q.asked) end
    local best, top, k = nil, -1, 1
    while k <= #self.queue do
        local q = self.queue[k]
        if self.fields[q.key] or newest - q.asked > ASKED_OLD then
            table.remove(self.queue, k)
            self.queued[q.key] = nil
        else
            local r = 0
            for v = NOW, BETTER, -1 do if q[v] and newest - q[v] <= ASKED_NOW then r = v break end end
            if r > top then best, top = q, r end
            k = k + 1
        end
    end
    return best
end

-- the field of `key`: made (at once in a job or in the bench), or queued for the background and the last used of its family
-- (else `fallback`) given meanwhile (leads: it will do as long as it leads from where the hero is)
function G_:get(key, family, make, fallback, leads)
    local f = self.fields[key]
    if f then
        if not self.soon then self.last[family] = f end
        return f
    end
    local in_job = SAI.yieldable and SAI.yieldable()
    if in_job or not SAI.ASYNC then
        f = make()
        self.fields[key] = f
        self.last[family] = f
        return f
    end
    local meanwhile = self.last[family] or fallback
    local rank = self.soon and SOON or NOW
    if leads and meanwhile and self.x and SAI.dist_here(meanwhile, self.x, self.y) < huge then rank = BETTER end
    self:ask(key, family, make, rank)
    return meanwhile
end

-- a turn of background work (each job in its coroutine, kept while another one goes first)
function G_:work(us)
    self.turns = self.turns + 1
    local q = self:next_job()
    self.running = q
    if not q then return end
    q.co = q.co or SAI.cocreate(function() return q.make() end)
    local ok, res = SAI.job_resume(q.co, us)
    if ok and coroutine.status(q.co) ~= "dead" then return end
    self.running = nil
    for k, o in ipairs(self.queue) do if o == q then table.remove(self.queue, k) break end end
    if not ok then error(res) end                      -- (never tried again: still in self.queued)
    self.queued[q.key] = nil
    if q.family then
        self.fields[q.key] = res
        if q[NOW] or q[BETTER] then self.last[q.family] = res end       -- (asked for later only: no stand-in yet, its monster is still there)
    end
end

-- the fields of every monster alive (made first: goals.LevelGoals.__init__ has them from its cache)
function G_:made_meteor()
    return self:get("meteor|all", "made", function()
        return SAI.goal_field(self.L, disc_target(self.meteors), self.home)
    end, nil)
end

function G_:made_throw(bid)
    local b = nil
    for _, x in ipairs(self.home) do if x.id == bid then b = x end end
    return self:get("throw|" .. bid .. "|all", "made", function()
        return SAI.goal_field(self.L, self:throw_target(b), self.home, nil, 40)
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
            if sqrt((m[1] - p[1]) * (m[1] - p[1]) + (m[2] - p[2]) * (m[2] - p[2])) <= PRESENT_TOL then pr[#pr + 1] = k break end
        end
    end
    self.present = pr
end

-- goals.LevelGoals.carry: which meteor each hero carries: the one that left the ground next to it. team: {{n, x, y, has, ai, alive}}
function G_:carry(team)
    self.carriers = 0
    for _, h in ipairs(team) do if h[4] and h[6] then self.carriers = self.carriers + 1 end end
    if not self.order then return end
    local ground = {}
    for k = 1, #self.meteors do ground[k] = self.present == nil end
    for _, k in ipairs(self.present or {}) do ground[k] = true end
    local seen, had, now, used = self.carry_seen or ground, self.carried, {}, {}
    self.carry_seen = ground
    for _, h in ipairs(team) do
        local k = had[h[1]]
        if h[4] and h[6] and k and not ground[k] then now[h[1]], used[k] = k, true end
    end
    for _, h in ipairs(team) do
        if h[4] and h[6] and not now[h[1]] then
            local best, bd = nil, 500.0
            for k, m in ipairs(self.meteors) do
                if seen[k] and not ground[k] and not used[k] then
                    local d = sqrt((m[1] - h[2]) * (m[1] - h[2]) + (m[2] - h[3]) * (m[2] - h[3]))
                    if d < bd then best, bd = k, d end
                end
            end
            if best then now[h[1]], used[best] = best, true end
        end
    end
    self.carried = now
end

-- goals.LevelGoals.order_now: what order.py says now: {fetch = {[meteor] = true}, throw = {[monster] = true} (for hero n), any = is there
-- a monster to throw at, need = {[monster] = meteors it still takes}}, nil: nothing (the order does not matter, or the level can no
-- longer be finished that way: what the AI did before)
function G_:order_now(alive, n)
    if not self.order or alive == nil then return nil end
    local there, count = {}, 0
    if self.present == nil then
        for k = 1, #self.meteors do there[k] = true end
        count = #self.meteors
    else
        for _, k in ipairs(self.present) do there[k] = true end
        count = #self.present
        if #self.present_xy ~= count then return nil end          -- (a meteor lies somewhere else)
    end
    local mine = n and self.carried[n] or nil
    local names = {}
    for k = 1, #self.meteors do if there[k] then names[#names + 1] = k end end
    local key = ids_key(alive) .. "|" .. table.concat(names, ",") .. "|" .. self.carriers .. "|" .. (mine or 0)
    local got = self.order_memo[key]
    if got == nil then
        got = self:order_find(alive, there, count, mine) or false
        self.order_memo[key] = got
    end
    return got or nil
end

local function state_key(left, ground) return table.concat(left, ",") .. "|" .. table.concat(ground, ",") end

function G_:order_find(alive, there, count, mine)
    if not self.order_index then
        self.order_index = {}
        for _, s in ipairs(self.order) do self.order_index[state_key(s.left, s.ground)] = s end
    end
    local aset = {}
    for _, b in ipairs(alive) do aset[b] = true end
    -- (the meteors neither on the ground nor thrown: carried, or on their way back to their place: as few as can be)
    local fit, least = {}, huge
    for _, s in ipairs(self.order) do
        local ok = #s.ground - count >= self.carriers and #s.ground <= least
        for q, b in ipairs(self.blockers) do ok = ok and (s.left[q] > 0) == (aset[b.id] or false) end
        if ok then
            local c, m = 0, mine == nil
            for _, k in ipairs(s.ground) do
                if there[k] then c = c + 1 end
                m = m or k == mine
            end
            if c == count and m then
                if #s.ground < least then fit, least = {}, #s.ground end
                fit[#fit + 1] = s
            end
        end
    end
    if #fit == 0 then return nil end
    local out, todo, seen = {fetch = {}, throw = {}, any = false, need = {}}, {}, {}
    for _, s in ipairs(fit) do
        todo[#todo + 1] = state_key(s.left, s.ground)
        for q, b in ipairs(self.blockers) do
            if aset[b.id] then out.need[b.id] = max(out.need[b.id] or 0, s.left[q]) end
        end
    end
    while #todo > 0 do              -- (these states, and those once the meteors carried are thrown)
        local key = table.remove(todo)
        local s = self.order_index[key]
        if s and not seen[key] then
            seen[key] = true
            for _, k in ipairs(s.ground) do
                local good = s.good[k]
                if good and there[k] then
                    out.fetch[k] = true
                elseif good then
                    local rest = {}
                    for _, m in ipairs(s.ground) do if m ~= k then rest[#rest + 1] = m end end
                    for _, bid in ipairs(good) do
                        if (mine == nil or k == mine) and aset[bid] then out.throw[bid], out.any = true, true end
                        local left = {}
                        for q, b in ipairs(self.blockers) do left[q] = s.left[q] - (b.id == bid and 1 or 0) end
                        todo[#todo + 1] = state_key(left, rest)
                    end
                end
            end
        end
    end
    return out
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
            if SAI.dist_here(fld, x + r * SAI.cos(a), y + r * SAI.sin(a)) < huge then return true end
        end
    end
    return false
end

-- (ground that burns in waves: the table of the goal with every monster alive and every meteor there holds for the fields made
-- since: what is out of reach then is out of reach with a meteor less, and a monster less moves little: extras.lua, fire)
-- key: the corridors the waves come up on the way to this goal (export_data.py, wrong_lua)
function G_:burns(all, key, target, walls, cost)
    local wrong = self.L.goals and self.L.goals.wrong
    local f = SAI.goal_field(self.L, target, walls, nil, cost, wrong and wrong[key])
    if all then f.reach = all.reach end
    return f
end

function G_:meteor_groups(pts, alive)
    local near = self.L.goals and self.L.goals.wrong and self.L.goals.wrong.near
    if not near then return nil end
    local set, list = {}, {}
    for _, p in ipairs(pts) do
        local best, bd = nil, huge
        for k, m in ipairs(self.meteors) do
            local d = (m[1] - p[1]) * (m[1] - p[1]) + (m[2] - p[2]) * (m[2] - p[2])
            if d < bd then best, bd = near[k], d end
        end
        if best and not set[best] then
            set[best] = true
            list[#list + 1] = best
        end
    end
    table.sort(list)
    return "meteor|" .. table.concat(list, ",") .. "|" .. ids_key(alive)
end

function G_:throw_level(bid, alive)
    if self:all_alive(alive) then return self:made_throw(bid) end
    local b = nil
    for _, x in ipairs(self.blockers) do if x.id == bid then b = x end end
    local walls = {}
    local set = {[bid] = true}
    for _, a in ipairs(alive) do set[a] = true end
    for _, x in ipairs(self.blockers) do if set[x.id] then walls[#walls + 1] = x end end
    local moved = self.moved and self.moved[bid]
    return self:get("throw|" .. bid .. "|" .. self:field_key(alive), "throw|" .. bid, function()
        local first = self.fields["throw|" .. bid .. "|all"]
        local f = self:burns(first, "throw|" .. bid .. "|" .. ids_key(alive), self:throw_target(b), walls, 40)
        if not moved or not first then return f end
        -- (it went where no meteor's place leads within range of it any more, Slideme4 level 7: the hero waits where it was thrown at from
        -- before, it wandered on the ice with its meteor until it died)
        for _, m in ipairs(self.meteors) do if self:reaches(f, m[1], m[2]) then return f end end
        return first
    end, self.fields["throw|" .. bid .. "|all"], not moved)
end

function G_:spot_field(xy, alive)
    local x, y = xy[1], xy[2]
    local walls = self:walls_of(alive)
    return self:get("spot|" .. pos_key(x, y) .. "|" .. self:field_key(alive), "spot|" .. pos_key(x, y), function()
        return SAI.goal_field(self.L, disc_target({{x, y}}), walls)
    end, nil)
end

function G_:one_meteor_field(xy, alive)
    local met = self:present_meteors()
    local near = false
    for _, m in ipairs(met) do
        if sqrt((m[1] - xy[1]) * (m[1] - xy[1]) + (m[2] - xy[2]) * (m[2] - xy[2])) <= PRESENT_TOL then near = true break end
    end
    if not near then return nil end
    local x, y = xy[1], xy[2]
    local walls = self:walls_of(alive)
    return self:get("meteor1|" .. pos_key(x, y) .. "|" .. self:field_key(alive), "meteor1|" .. pos_key(x, y), function()
        return self:burns(self.fields["meteor|all"], self:meteor_groups({{x, y}}, alive), disc_target({{x, y}}), walls)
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
    local now = self:order_now(alive)
    if now then
        local keep = {}
        for _, m in ipairs(met) do
            for k, p in ipairs(self.meteors) do
                if now.fetch[k] and sqrt((m[1] - p[1]) * (m[1] - p[1]) + (m[2] - p[2]) * (m[2] - p[2])) <= PRESENT_TOL then
                    keep[#keep + 1] = m
                    break
                end
            end
        end
        return keep
    end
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
            local make = self.queued[key] and self.queued[key].make
            if not make then
                local a2, m2 = {}, {}
                for i, v in ipairs(alive) do a2[i] = v end
                for i, v in ipairs(met) do m2[i] = v end
                make = function() self.ahead[key] = self:compute_ahead(a2, m2) end
            end
            self:ask(key, nil, make, AHEAD)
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
    if #kept == 0 then return nil end
    if #kept < #met then met, every = kept, false end
    if every and self:all_alive(alive) then return self:made_meteor() end
    local pk = {}
    for _, m in ipairs(met) do pk[#pk + 1] = pos_key(m[1], m[2]) end
    table.sort(pk)
    local pts = {}
    for i, m in ipairs(met) do pts[i] = {m[1], m[2]} end
    local walls = self:walls_of(alive)
    return self:get("meteor|" .. table.concat(pk, ";") .. "|" .. self:field_key(alive), "meteor", function()
        return self:burns(self.fields["meteor|all"], self:meteor_groups(pts, alive), disc_target(pts), walls)
    end, self.fields["meteor|all"])
end

-- the way to the next meteor, made while this one is carried to monster bid
function G_:prepare_next(bid, alive)
    if not SAI.ASYNC then return end
    local rest, c = {}, self.carriers
    for _, a in ipairs(alive) do if a ~= bid or (self.hits[a] or 1) > 1 then rest[#rest + 1] = a end end
    if #rest == 0 then return end
    self.soon, self.carriers = true, max(c - 1, 0)
    self:meteor_field(rest)
    self.soon, self.carriers = nil, c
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

function G_:good_throw_targets(alive, n)
    local now = self:order_now(alive, n)
    if now and now.any then
        local out = {}
        for _, b in ipairs(alive) do if now.throw[b] then out[#out + 1] = b end end
        return out
    end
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
    if not b or b.rect then return nil end
    local lo, hi = b.reach + 40.0, THROW_RANGE - THROW_MARGIN
    local pts = {}
    local ys = y - radius
    while ys <= y + radius + 1e-9 do
        local xs = x - radius
        while xs <= x + radius + 1e-9 do
            local d = sqrt((xs - b.x) * (xs - b.x) + (ys - b.y) * (ys - b.y))
            if d >= lo and d <= hi then pts[#pts + 1] = {xs, ys} end
            xs = xs + 4.0
        end
        ys = ys + 4.0
    end
    for _, m in ipairs({20.0, 14.0, 8.0}) do
        local best, bd = nil, huge
        for _, p in ipairs(pts) do
            if self:walkable(p[1], p[2], m) then
                local dd = sqrt((p[1] - x) * (p[1] - x) + (p[2] - y) * (p[2] - y))
                if dd < bd then best, bd = p, dd end
            end
        end
        if best then return best end
    end
    return nil
end

-- goals.LevelGoals.choose (the loops of the levels without a finish: not here). Returns the goal's name and its field
-- (nil: the course of the level)
-- st: this AI's own state ({job, on_meteor, aim, flying}: the goals are shared by the AIs of the level)
function G_:choose(has_meteor, alive, x, y, team_meteor, st, n)
    st = st or {}
    self.x, self.y = x, y
    if not self.active or #alive == 0 then return GOAL_END, nil end
    if has_meteor then st.on_meteor = nil else st.aim = nil end
    if not has_meteor and self.moved and SAI.ASYNC then
        self.soon = true                -- (the way to the new place of a monster that moved, made while the next meteor is fetched)
        for _, b in ipairs(alive) do if self.moved[b] then self:throw_level(b, alive) end end
        self.soon = nil
    end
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
                if a == arg then
                    self:prepare_next(arg, alive)
                    return GOAL_THROW, self:throw_level(arg, alive)
                end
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
        local ok = self:good_throw_targets(alive, n)
        local now = self:order_now(alive, n)
        local reach = {}
        for _, b in ipairs(ok) do
            local f = self:throw_level(b, alive)
            if now and now.any or f and SAI.dist_here(f, x, y) < huge then reach[#reach + 1] = b end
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
        if not any then
            if st.flying and st.aim ~= nil then
                -- (in the air, over ground that leads nowhere: the goal of the take-off stays. It became the finish for the time of the
                -- jump, whose field may lead back to the ramp: Doodad Slide level 5, turned round in the air, 2026-12-25)
                for _, b in ipairs(alive) do
                    if b == st.aim then return GOAL_THROW, self:throw_level(b, alive) end
                end
            end
            st.aim = nil
            return GOAL_END, nil
        end
        st.aim = best
        self:prepare_next(best, alive)
    elseif not self:reaches(self:throw_level(best, alive), x, y) and self:reaches(self.L.goal, x, y) then
        -- (no meteor to fetch, nowhere to wait near a monster from here, but a way to the finish: Slideme15 level 4, the AI alone
        -- "waited for a teammate" 160 units from it)
        return GOAL_END, nil
    end
    return has_meteor and GOAL_THROW or GOAL_WAIT_THROW, self:throw_level(best, alive)
end

-- piloter.share_meteor_work: who does what (co-op). heroes: {{n, x, y, has, ai}}; alive ids; meteors {{x, y}};
-- throw_dist(b, x, y); sticky: the last shares; counts(n); spots. Returns {[n] = {kind, arg}} for the AIs.
-- (2000, was 300: the distances are straight lines. On God Slide v2 level 0 the two groups of meteors lie 600 units apart, each at
-- another end of the course: the way to one led away from it, the other looked nearer, the shares changed, the AI turned back, for ever)
local SHARE_STICKY = 2000.0
local function same_job(a, b)
    if a == nil or b == nil or a[1] ~= b[1] then return false end
    if type(a[2]) == "table" and type(b[2]) == "table" then return a[2][1] == b[2][1] and a[2][2] == b[2][2] end
    return a[2] == b[2]
end
function SAI.share_meteor_work(heroes, blockers, hits, meteors, throw_dist, sticky, counts, spots, can)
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
                if can == nil or can(h[1], b) then
                    local d = throw_dist(b, h[2], h[3])
                    if not (d < huge) then d = 1e8 end
                    pairs_[#pairs_ + 1] = {d - (same_job(sticky[h[1]], {"throw", b}) and SHARE_STICKY or 0.0), h[1], b}
                end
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
                pairs_[#pairs_ + 1] = {sqrt((m[1] - h[2]) * (m[1] - h[2]) + (m[2] - h[3]) * (m[2] - h[3])) - bonus, h[1], mi}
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
                local d = sqrt((sp[1] - h[2]) * (sp[1] - h[2]) + (sp[2] - h[3]) * (sp[2] - h[3]))
                    - (same_job(sticky[h[1]], {"goto", sp}) and SHARE_STICKY or 0.0)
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
