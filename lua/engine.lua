-- slide_ai in the map: the engine. Builds a level's data for the planner (ground and its margins, distance field and
-- direction of the path), follows the monsters (port of slide_ai_v2/slide_ai/live.MonsterTracker for patrols), computes
-- the rescue fields (port of terrain.geodesic_field), and pilots each AI hero: a decision every 0.09 s.
-- Needs kernel.lua, mt.lua, planner.lua and the data of the map (SAI.DATA, data_<map>.lua).

SAI = rawget(_G, "SAI") or {}
local floor, ceil, sqrt, abs, min, max, huge = math.floor, math.ceil, math.sqrt, math.abs, math.min, math.max, math.huge
local function tr(m) if SAI.TRACE and SAI.trace then SAI.trace(m) end end    -- (-sai trace, glue.lua)
local CODE_KILL, SMALL = 255, 253          -- (SMALL: a small deadly blob's cells; 254 is MEC's "no type")
local PAD = 2
local sub = string.sub
local B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+-"
local B64V = {}
for i = 1, 64 do B64V[string.byte(B64, i)] = i - 1 end

-- Long work (a level's data, a rescue field) is done as a job spread over the ticks when run inside a coroutine: each loop
-- counts what it does (spend, in us of the reference Lua, about: tools/prep_bench.py; Warcraft's Lua takes twice that)
-- and the hand is given back once the tick's share is spent: the same count on every computer, never the clock. Run
-- directly (tests, a level needed at once) it goes straight through.
-- (2026-12-21: before, each loop paused every so many items, whatever they cost: pieces of 5 us to 13 ms)
local yieldable = SAI.yieldable or function() return false end
local JOB_LEFT = 0.0
local function spend(us)
    JOB_LEFT = JOB_LEFT - us
    if JOB_LEFT <= 0.0 and yieldable() then coroutine.yield() end
end
SAI.job_spend = spend
-- goes on with a job for about `us` of work
function SAI.job_resume(co, us)
    JOB_LEFT = us
    return coroutine.resume(co)
end

-- ---------------------------------------------------------------------------------------------------------- the ground
-- rows of runs {value, length} (value: a code, SMALL for a small deadly blob)
-- (flat arrays everywhere, one per row: tens of thousands of small tables made Lua's garbage collector stop the game for
-- 15 to 20 ms once per level)
-- rows: per row a flat array of runs: value, length, value, length... (value: a code, SMALL for a small deadly blob)
local function decode_rows(d)
    local rows = {}
    local n = 0
    for rowtext in string.gmatch(d.rows, "[^/]+") do
        n = n + 1
        local runs, m = {}, 0
        for letter, len in string.gmatch(rowtext, "([A-Z])([0-9a-z]+)") do
            runs[m + 1], runs[m + 2] = d.vals[string.byte(letter) - 64], tonumber(len, 36)
            m = m + 2
        end
        spend(0.5 + 0.2 * m)
        rows[n] = runs
    end
    return rows
end

-- the intervals (0-based, inclusive) of a row where the value is, flat: start, end, start, end...
local function intervals(runs, value)
    local out, m, pos = {}, 0, 0
    for i = 1, #runs, 2 do
        local len = runs[i + 1]
        if runs[i] == value then
            out[m + 1], out[m + 2] = pos, pos + len - 1
            m = m + 2
        end
        pos = pos + len
    end
    return out
end

-- the union of intervals (flat), sorted
local SORT_KEYS = nil
local function by_start(a, b) return SORT_KEYS[a] < SORT_KEYS[b] end
local function merge(list)
    local m = #list // 2
    if m <= 1 then return list end
    local idx = {}
    for i = 1, m do idx[i] = 2 * i - 1 end
    SORT_KEYS = list
    table.sort(idx, by_start)
    SORT_KEYS = nil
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

-- the row's string (padded), its runs with the kill intervals (flat, sorted) laid over them
local KILLCH = string.char(CODE_KILL)
local CHARS = {}
for c = 0, 255 do CHARS[c] = string.char(c) end
local function render(runs, kills)
    local parts = {string.rep(KILLCH, PAD)}
    local np = 1
    local pos, ki = 0, 1
    local nk = #kills
    for i = 1, #runs, 2 do
        local v = runs[i]
        if v == SMALL then v = CODE_KILL end
        local s, e = pos, pos + runs[i + 1] - 1
        local ch = CHARS[v]
        local cur = s
        while cur <= e do
            while ki < nk and kills[ki + 1] < cur do ki = ki + 2 end
            local k0, k1 = kills[ki], kills[ki + 1]
            np = np + 1
            if ki < nk and k0 <= cur then
                local upto = min(e, k1)
                parts[np] = string.rep(KILLCH, upto - cur + 1)
                cur = upto + 1
            else
                local upto = e
                if ki < nk and k0 <= e then upto = k0 - 1 end
                parts[np] = string.rep(ch, upto - cur + 1)
                cur = upto + 1
            end
        end
        pos = e + 1
    end
    parts[np + 1] = string.rep(KILLCH, PAD)
    return table.concat(parts)
end

-- two merged lists of intervals (sorted, flat, as merge makes them) -> their union, merged by the same rule
local function union2(a, b)
    local na, nb = #a, #b
    if na == 0 then return b end
    if nb == 0 then return a end
    local out, n, i, j = {}, 0, 1, 1
    while i <= na or j <= nb do
        local s, e
        if j > nb or (i <= na and a[i] <= b[j]) then
            s, e = a[i], a[i + 1]
            i = i + 2
        else
            s, e = b[j], b[j + 1]
            j = j + 2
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

-- V[j]: the union of X[max(1, j - k) .. min(ny, j + k)] (van Herk / Gil-Werman: the unions within blocks of 2k + 1 rows,
-- from their start and from their end; then at most one union a row, whatever k)
local function window_union(X, ny, k)
    if k == 0 then return X end
    local W = 2 * k + 1
    local g, h = {}, {}
    local s = 1
    while s <= ny do
        local e = min(ny, s + W - 1)
        g[s] = X[s]
        for i = s + 1, e do
            g[i] = union2(g[i - 1], X[i])
            spend(0.6 + 0.12 * #g[i])
        end
        h[e] = X[e]
        for i = e - 1, s, -1 do
            h[i] = union2(X[i], h[i + 1])
            spend(0.6 + 0.12 * #h[i])
        end
        s = e + 1
    end
    local V = {}
    for j = 1, ny do
        local lo, hi = max(1, j - k), min(ny, j + k)
        local blo = ((lo - 1) // W) * W + 1
        if lo == blo then
            V[j] = g[hi]
        elseif hi <= min(ny, blo + W - 1) then
            V[j] = h[lo]
        else
            V[j] = union2(h[lo], g[hi])
            spend(0.6 + 0.12 * #V[j])
        end
    end
    return V
end

-- the padded codes, deadly ground grown by k cells (terrain._any_within: the square of half-side k), the small blobs
-- by min(k, ks) (fast_planner._grown); k = 0: the codes as they are. big, small: the rows' intervals of each kind.
-- A table of ny + 2 PAD strings, one a row (2026-12-21; one string of 1 to 2 million characters before: making it, and
-- making it again for each repainted disc, stopped the game for 5 to 15 ms)
local function grown_codes(rows, big, small, nx, ny, k, ks)
    local kk = min(k, ks)
    local out = {}
    local padrow = string.rep(KILLCH, nx + 2 * PAD)
    for i = 1, PAD do out[i] = padrow end
    local Vb, Vs = nil, nil
    if k > 0 then
        local Xb, Xs = {}, {}
        for j = 1, ny do
            local b, l = big[j], {}
            for i = 1, #b, 2 do l[i], l[i + 1] = max(0, b[i] - k), min(nx - 1, b[i + 1] + k) end
            Xb[j] = merge(l)
            local sm, l2 = small[j], {}
            for i = 1, #sm, 2 do l2[i], l2[i + 1] = max(0, sm[i] - kk), min(nx - 1, sm[i + 1] + kk) end
            Xs[j] = merge(l2)
            spend(1.0 + 0.5 * (#b + #sm))
        end
        Vb = window_union(Xb, ny, k)
        Vs = window_union(Xs, ny, kk)
    end
    local NONE = {}
    for j = 1, ny do
        local kills = NONE
        if k > 0 then kills = union2(Vb[j], Vs[j]) end
        out[PAD + j] = render(rows[j], kills)
        spend(2.0 + 0.004 * nx + 0.3 * #kills + 0.3 * #rows[j])          -- (a row's string: about nx characters)
    end
    for i = 1, PAD do out[PAD + ny + i] = padrow end
    return out
end

SAI.grown_codes = grown_codes

-- (the intervals b of row j, what lies in the finish ff left out)
local function outside(b, j, ff)
    if not ff or #b == 0 or j - 1 < ff.j0 or j - 1 > ff.j1 then return b end
    local out = {}
    for i = 1, #b, 2 do
        if b[i] < ff.i0 then out[#out + 1], out[#out + 2] = b[i], min(b[i + 1], ff.i0 - 1) end
        if b[i + 1] > ff.i1 then out[#out + 1], out[#out + 2] = max(b[i], ff.i1 + 1), b[i + 1] end
    end
    return out
end

-- One row of a grown copy (grown_codes for row j only). ff ({j0, j1, i0, i1}): a finish with nothing safe left of it once the deadly
-- ground is grown: the deadly ground inside it is not. A hero entering the finish has won: what lies behind its edge does not matter
-- (Slideme4official level 9: 16 units of safe ground in the finish, the AIs stood 40 units from it)
local function grown_row(rows, big, small, nx, ny, k, ks, j, ff)
    if k == 0 then return render(rows[j], {}) end
    local kk = min(k, ks)
    local kills, m = {}, 0
    for jj = max(1, j - k), min(ny, j + k) do
        local b = outside(big[jj], jj, ff)
        for i = 1, #b, 2 do
            kills[m + 1], kills[m + 2] = max(0, b[i] - k), min(nx - 1, b[i + 1] + k)
            m = m + 2
        end
    end
    for jj = max(1, j - kk), min(ny, j + kk) do
        local sm = outside(small[jj], jj, ff)
        for i = 1, #sm, 2 do
            kills[m + 1], kills[m + 2] = max(0, sm[i] - kk), min(nx - 1, sm[i + 1] + kk)
            m = m + 2
        end
    end
    return render(rows[j], merge(kills))
end

-- (the first interval of a flat sorted list that ends at i or after)
local function first_from(l, i)
    local a, b = 1, #l // 2 + 1
    while a < b do
        local m = (a + b) // 2
        if l[2 * m] < i then a = m + 1 else b = m end
    end
    return 2 * a - 1
end

-- The columns a..b (0-based) of a row of a grown copy, made again; base: the same row of the copy that is not grown (L.codes).
-- The whole row as grown_row makes it, but for the cost: Slideme4's rows have 7,000 cells, a tile that comes and goes 32
local function grown_part(old, base, big, small, nx, ny, k, ks, j, ff, a, b)
    local kills, m = {}, 0
    for pass = 1, 2 do
        local rows, r = big, k
        if pass == 2 then rows, r = small, min(k, ks) end
        for jj = max(1, j - r), min(ny, j + r) do
            local l = outside(rows[jj], jj, ff)
            for i = first_from(l, a - r), #l, 2 do
                if l[i] > b + r then break end
                kills[m + 1], kills[m + 2] = max(a, l[i] - r), min(b, l[i + 1] + r)
                m = m + 2
            end
        end
    end
    kills = merge(kills)
    local parts, np, pos = {sub(old, 1, PAD + a)}, 1, a
    for i = 1, #kills, 2 do
        local s, e = kills[i], kills[i + 1]
        if s > pos then
            np = np + 1
            parts[np] = sub(base, PAD + pos + 1, PAD + s)
        end
        np = np + 1
        parts[np] = string.rep(KILLCH, e - s + 1)
        pos = e + 1
    end
    if pos <= b then
        np = np + 1
        parts[np] = sub(base, PAD + pos + 1, PAD + b + 1)
    end
    parts[np + 1] = sub(old, PAD + b + 2)
    return table.concat(parts), m
end

-- the copies of a level's ground: as it is, and grown by the planner's margins (MARGINS)
local GROWN = {"codes", "safe", "narrow", "walk"}

-- (the work counted for a cell of a row made again: its string is little to make, but the garbage collector does as much for it as for
-- small tables: 90 rows of 8,161 cells a tick, not counted, stopped the game for 16 to 24 ms when a gate of DS level 6 opened, 2026-12-25)
local ROW_MADE = 0.012

-- Repaints cells of a level already built: changes {{i, j, code}} (0-based raster cells; 255: deadly): its rows, their
-- intervals, the part of the rows of every grown copy they reach, the grid cells one can stand on there
-- (fast_planner.paint_kill_disc, refresh_padded_window)
function SAI.repaint(L, changes)
    if #changes == 0 then return end
    local nx, ny, ks = L.nx, L.ny, L.ks
    local byrow = {}
    local i0, i1, j0, j1 = huge, -huge, huge, -huge
    for q, c in ipairs(changes) do
        if q % 64 == 0 then spend(20.0) end
        local i, j = c[1], c[2] + 1
        if i >= 0 and i < nx and j >= 1 and j <= ny then
            byrow[j] = byrow[j] or {}
            byrow[j][i] = c[3]
            if i < i0 then i0 = i end
            if i > i1 then i1 = i end
            if j < j0 then j0 = j end
            if j > j1 then j1 = j end
        end
    end
    if i1 < i0 then return end
    -- (the goals' data: these rows are to be made again, goals.lua goal_prepare)
    local G = L.goals
    if G and (G.ready or G.preparing) then
        local d = G.dirty
        G.dirty = {d and min(d[1], j0) or j0, d and max(d[2], j1) or j1}
    end
    for j = j0, j1 do
        local cells = byrow[j]
        if cells then
            -- the row's codes, changed, run-length again
            local runs = L.rows[j]
            local out, m, pos = {}, 0, 0
            for q = 1, #runs, 2 do
                local v, n = runs[q], runs[q + 1]
                local e = pos + n - 1
                if e < i0 or pos > i1 then
                    if m > 0 and out[m - 1] == v then out[m] = out[m] + n else
                        out[m + 1], out[m + 2] = v, n
                        m = m + 2
                    end
                else
                    for i = pos, e do
                        local c = cells[i] or v
                        if m > 0 and out[m - 1] == c then out[m] = out[m] + 1 else
                            out[m + 1], out[m + 2] = c, 1
                            m = m + 2
                        end
                    end
                    spend(0.03 * n)
                end
                pos = e + 1
            end
            spend(1.0 + 0.08 * #runs)
            L.rows[j] = out
            L.kill_rows[j] = intervals(out, CODE_KILL)
            L.small_rows[j] = intervals(out, SMALL)
        end
    end
    -- the grown copies: the rows and columns within their k of the change
    local done = {}
    for _, name in ipairs(GROWN) do
        local k, g = L.grown_k[name], L[name]
        if not done[g] then
            done[g] = true
            local ff = L.free_finish and L.free_finish.k[k] and L.free_finish
            local a, b = max(0, i0 - k), min(nx - 1, i1 + k)
            for j = max(1, j0 - k), min(ny, j1 + k) do
                if k == 0 then
                    if byrow[j] then
                        g[PAD + j] = render(L.rows[j], {})
                        spend(2.0 + ROW_MADE * nx + 0.3 * #L.rows[j])
                    end
                else
                    local row, m = grown_part(g[PAD + j], L.codes[PAD + j], L.kill_rows, L.small_rows, nx, ny, k, ks, j, ff, a, b)
                    g[PAD + j] = row
                    spend(1.5 + 0.6 * k + 0.15 * m + ROW_MADE * nx)
                end
            end
        end
    end
    -- the grid cells one can stand on (passable) around the change
    local cell, res = L.cell, L.res
    local ga = max(0, floor(((j0 - 1) * res) / cell) - 1)
    local gb = min(L.gy - 1, floor(((j1 - 1) * res) / cell) + 1)
    local ha, hb = max(0, floor((i0 * res + L.ox - L.gox) / cell) - 2), min(L.gx - 1, floor((i1 * res + L.ox - L.gox) / cell) + 2)
    for gj = ga, gb do
        spend(1.0 + 0.3 * (hb - ha + 1))
        local cj = min(max(SAI.rint((L.goy + cell * (gj + 0.5) - L.oy) / res), 0), ny - 1)
        for gi = ha, hb do
            local ci = min(max(SAI.rint((L.gox + cell * (gi + 0.5) - L.ox) / res), 0), nx - 1)
            local o = gj * L.gx + gi
            L.passable[o >> 10][(o & 1023) + 1] = L.code_unpadded(ci, cj) ~= CODE_KILL
        end
    end
    L.terrain_gen = (L.terrain_gen or 0) + 1
end

-- a disc made deadly (a place found deadly by the heroes: LevelBrain.sync_learned, paint_kill_disc)
function SAI.paint_kill_disc(L, x, y, r)
    local res = L.res
    local i0, i1 = max(floor((x - r - L.ox) / res), 0), min(floor((x + r - L.ox) / res) + 1, L.nx - 1)
    local j0, j1 = max(floor((y - r - L.oy) / res), 0), min(floor((y + r - L.oy) / res) + 1, L.ny - 1)
    local ch = {}
    for j = j0, j1 do
        for i = i0, i1 do
            local dx, dy = L.ox + res * i - x, L.oy + res * j - y
            if dx * dx + dy * dy <= r * r then ch[#ch + 1] = {i, j, CODE_KILL} end
        end
    end
    SAI.repaint(L, ch)
end

-- --------------------------------------------------------------------------------------------- fields and directions
-- A field has a value for each cell of the level's grid: up to 508,000 (Penguin 11). In one table each, it grew by doubling,
-- 4 to 16 MB at once, and Lua's garbage collector then did as much work in one go at the next object made: 66 and 94 ms in
-- Warcraft (2026-12-21), whose Lua has no collectgarbage to say otherwise. So:
--   * dist (and L.passable, the penalties) are in blocks of 1024 cells: value of cell o (0-based) = t[o >> 10][(o & 1023) + 1];
--   * the directions are worked out when a cell is first looked at (SAI.directions): no table;
--   * the fields' jobs work in the blocks of their result, with no other table of that size: a cell that is not passable is
--     at -huge meanwhile (no way there is shorter), then at huge (SAI.field_done).
function SAI.field_done(dist)
    for q = 0, #dist do
        local b = dist[q]
        for k = 1, #b do
            if b[k] == -huge then b[k] = huge end
        end
        spend(16.0)
    end
    return dist
end
-- a flat table (1-based) -> blocks
function SAI.blocks_of(t, n)
    local out, b, m = {}, {}, 0
    out[0] = b
    for i = 1, n or #t do
        if m == 1024 then
            spend(16.0)
            b, m = {}, 0
            out[#out + 1] = b
        end
        m = m + 1
        b[m] = t[i]
    end
    return out
end
-- blocks -> a table read as a flat one (the tools)
function SAI.flat(t)
    return setmetatable({}, {__index = function(_, i)
        local b = t[(i - 1) >> 10]
        return b and b[((i - 1) & 1023) + 1]
    end})
end

local function decode_field(text, n)
    -- (export_data.field: 2 characters a difference, "~" + 5 a value, "!!" unreachable; "*" + count unreachable cells,
    -- "#" + count + difference: that many cells with the same difference)
    local out, prev, i, pos = {}, 0, 1, 1
    local blk, m = {}, 0                    -- (the block being filled)
    out[0] = blk
    local function next_block()
        blk, m = {}, 0
        out[#out + 1] = blk
    end
    local function two(p) return B64V[string.byte(text, p)] * 64 + B64V[string.byte(text, p + 1)] end
    local reads, i0 = 0, 1
    while i <= n do
        reads = reads + 1
        if reads == 32 or i - i0 > 500 then
            spend(0.45 * reads + 0.03 * (i - i0))
            reads, i0 = 0, i
        end
        if m == 1024 then next_block() end
        local c = string.sub(text, pos, pos)
        if c == "!" then
            m = m + 1
            blk[m] = huge
            pos = pos + 2
            i = i + 1
        elseif c == "*" then
            local k = two(pos + 1)
            for _ = 1, k do
                if m == 1024 then next_block() end
                m = m + 1
                blk[m] = huge
            end
            i = i + k
            pos = pos + 3
        elseif c == "#" then
            local k, d = two(pos + 1), two(pos + 3) - 2048
            for _ = 1, k do
                if m == 1024 then next_block() end
                prev = prev + d
                m = m + 1
                blk[m] = prev / 10.0
            end
            i = i + k
            pos = pos + 5
        elseif c == "~" then
            local q = 0
            for k = 1, 5 do q = q * 64 + B64V[string.byte(text, pos + k)] end
            prev = q
            m = m + 1
            blk[m] = q / 10.0
            pos = pos + 6
            i = i + 1
        else
            prev = prev + two(pos) - 2048
            m = m + 1
            blk[m] = prev / 10.0
            pos = pos + 2
            i = i + 1
        end
    end
    return out
end
SAI.decode_field = decode_field

-- terrain._direction_nb: towards the neighbour nearest the finish, smoothed over 5 x 5 (wrapped edges)
local SDJ = {-1, -1, -1, 0, 0, 1, 1, 1}
local SDI = {-1, 0, 1, -1, 1, -1, 0, 1}
local SQ2 = sqrt(2.0)
local SC = {SQ2, 1.0, SQ2, 1.0, 1.0, SQ2, 1.0, SQ2}
local NEAR_X, NEAR_Y = {}, {}
for s = 1, 8 do NEAR_X[s], NEAR_Y[s] = SDI[s] / SC[s], SDJ[s] / SC[s] end
NEAR_X[9], NEAR_Y[9] = 0.0, 0.0
-- via: {[cell id] = landing cell id} of the starts of the links (jumps, lanes, portals): their direction is the link's
-- -> a table read as {[2 id - 1] = x, [2 id] = y} (id: 1-based), worked out when read (2 to 8 us; the
-- simulation keeps the directions it has read: fast.lua's dirs_of). What is written in it stays (pdir_fix). dist must not
-- change afterwards.
function SAI.directions(dist, gx, gy, via)
    -- (the nearest neighbour of a cell, 9: none; kept, in blocks too: two cells side by side share 20 of their 25)
    local near = {}
    local function toward(j, i)
        local o = j * gx + i
        local b = near[o >> 10]
        if not b then
            b = {}
            near[o >> 10] = b
        end
        local w = b[o & 1023]
        if w then return w end
        w = 9
        local best = dist[o >> 10][(o & 1023) + 1]
        if best < huge then
            for s = 1, 8 do
                local nj, ni = j + SDJ[s], i + SDI[s]
                if nj >= 0 and nj < gy and ni >= 0 and ni < gx then
                    local q = nj * gx + ni
                    local v = dist[q >> 10][(q & 1023) + 1]
                    if v < best then
                        best = v
                        w = s
                    end
                end
            end
        end
        b[o & 1023] = w
        return w
    end
    local function dir(id)
        local o = id - 1
        if not (dist[o >> 10][(o & 1023) + 1] < huge) then return 0.0, 0.0 end
        local j, i = o // gx, o % gx
        local v = via and via[id]
        if v then
            local vj, vi = (v - 1) // gx, (v - 1) % gx
            local lx, ly = vi - i, vj - j
            local ln = sqrt(lx * lx + ly * ly)
            if ln > 0 then return lx / ln, ly / ln end
        end
        local sx, sy = 0.0, 0.0
        for dj = -2, 2 do
            for di = -2, 2 do
                local w = toward((j - dj) % gy, (i - di) % gx)
                sx = sx + NEAR_X[w]
                sy = sy + NEAR_Y[w]
            end
        end
        local n = sqrt(sx * sx + sy * sy)
        if n > 1e-6 then return sx / max(n, 1e-9), sy / max(n, 1e-9) end
        return 0.0, 0.0
    end
    return setmetatable({}, {__index = function(_, k)
        if k < 1 or k > 2 * gx * gy then return nil end
        local x, y = dir((k + 1) // 2)
        if k % 2 == 1 then return x end
        return y
    end})
end

-- terrain.geodesic_field (no jumps, no penalty): distance to a rectangle avoiding deadly ground, on the grid of the level
local function heap_push(h, d, v)
    local n = #h + 1
    h[n] = {d, v}
    while n > 1 do
        local p = n // 2
        if h[p][1] <= h[n][1] then break end
        h[p], h[n] = h[n], h[p]
        n = p
    end
end

local function heap_pop(h)
    local top = h[1]
    local last = table.remove(h)
    if #h > 0 then
        h[1] = last
        local n, size = 1, #h
        while true do
            local l, r, s = 2 * n, 2 * n + 1, n
            if l <= size and h[l][1] < h[s][1] then s = l end
            if r <= size and h[r][1] < h[s][1] then s = r end
            if s == n then break end
            h[s], h[n] = h[n], h[s]
            n = s
        end
    end
    return top
end

-- The rescue's and the follow's fields keep clear of the walls and of the monsters that stand still, as the course's does
-- (goals.lua: edge_penalty): what a cell costs more, in L.passable itself (false: cannot be stood on; true: not worked out
-- yet, nothing more). A cell next to deadly ground WALL_NEAR, one further WALL_FAR; within a standing monster's reach
-- MON_IN, within MON_ROOM more MON_NEAR. A background job of the level, once (support.lua). Without it the way back to a
-- body went along the edges and through the monsters: the AI died there more often than on the way out (2026-12-22)
SAI.WALL_NEAR, SAI.WALL_FAR, SAI.MON_IN, SAI.MON_NEAR, SAI.MON_ROOM = 72.0, 18.0, 300.0, 60.0, 32.0
local RING1 = {-1, -1, -1, 0, -1, 1, 0, -1, 0, 1, 1, -1, 1, 0, 1, 1}
local RING2 = {-2, -2, -2, -1, -2, 0, -2, 1, -2, 2, -1, -2, -1, 2, 0, -2, 0, 2, 1, -2, 1, 2, 2, -2, 2, -1, 2, 0, 2, 1, 2, 2}
function SAI.wall_costs(L)
    local pas, gx, gy, cell = L.passable, L.gx, L.gy, L.cell
    local near, far = SAI.WALL_NEAR, SAI.WALL_FAR
    local function wall(ring, j, i)
        for q = 1, #ring, 2 do
            local nj, ni = j + ring[q], i + ring[q + 1]
            if nj >= 0 and nj < gy and ni >= 0 and ni < gx then
                local o = nj * gx + ni
                if pas[o >> 10][(o & 1023) + 1] == false then return true end
            end
        end
        return false
    end
    for j = 0, gy - 1 do
        for i = 0, gx - 1 do
            local o = j * gx + i
            local b, k = pas[o >> 10], (o & 1023) + 1
            if b[k] ~= false then
                b[k] = wall(RING1, j, i) and near or (wall(RING2, j, i) and far or 0.0)
                spend(1.6)
            elseif i % 16 == 0 then
                spend(1.0)
            end
        end
    end
    for n, m in ipairs(L.mons) do
        spend(0.2)
        if m.ax == m.bx and m.ay == m.by then
            local r = L.reach[n]
            local R = r + SAI.MON_ROOM
            local i0, i1 = max(floor((m.ax - R - L.gox) / cell), 0), min(floor((m.ax + R - L.gox) / cell), gx - 1)
            local j0, j1 = max(floor((m.ay - R - L.goy) / cell), 0), min(floor((m.ay + R - L.goy) / cell), gy - 1)
            spend(0.3 * max(i1 - i0 + 1, 0) * max(j1 - j0 + 1, 0))
            for j = j0, j1 do
                for i = i0, i1 do
                    local dx, dy = L.gox + cell * (i + 0.5) - m.ax, L.goy + cell * (j + 0.5) - m.ay
                    local d = sqrt(dx * dx + dy * dy)
                    local o = j * gx + i
                    local b, k = pas[o >> 10], (o & 1023) + 1
                    if d <= R and b[k] then
                        b[k] = max(b[k] == true and 0.0 or b[k], d <= r and SAI.MON_IN or SAI.MON_NEAR)
                    end
                end
            end
        end
    end
    return true
end

-- mask (refuges.py): the target cells instead of a rectangle ({[cell id] = true}), and no links
local NEVER_RECT = {1e18, 1e18, -1e18, -1e18}
-- disc {x, y, r} (a body): the target is the ground within r of it (MEC revives within COOP_REVIVE_DIST = 60 of the
-- body); rect then only the region counted as reached (the plans' arrival)
-- publish(dist, d, result): asked now and then until it answers true: the cells nearer than d are final, result() is the field
-- as it is (usable where it is final; the job goes on in the same tables, and gives the directions anew at its end)
local FAR_BLOCK = {}
for k = 1, 1024 do FAR_BLOCK[k] = huge end
function SAI.rescue_field(L, rect, mask, disc, publish)
    local gx, gy, cell = L.gx, L.gy, L.cell
    local x0, y0, res, nx, ny = L.ox, L.oy, L.res, L.nx, L.ny
    rect = rect or NEVER_RECT
    local ex0, ey0, ex1, ey1 = rect[1], rect[2], rect[3], rect[4]
    -- (a block of cells not reached yet: the same one for all, a table of its own at its first cell)
    local dist, pas = {}, L.passable
    for q = 0, #pas do dist[q] = FAR_BLOCK end
    local function put(o, v)
        local b = dist[o >> 10]
        if b == FAR_BLOCK then
            b = {}
            for k = 1, 1024 do b[k] = huge end
            dist[o >> 10] = b
            spend(20.0)
        end
        b[(o & 1023) + 1] = v
    end
    local h = {}
    -- (the cells that may be targets: around the disc or the rectangle)
    local i0, i1, j0, j1 = 0, gx - 1, 0, gy - 1
    if not mask then
        local bx0, by0, bx1, by1 = ex0, ey0, ex1, ey1
        if disc then bx0, by0, bx1, by1 = disc[1] - disc[3], disc[2] - disc[3], disc[1] + disc[3], disc[2] + disc[3] end
        if bx1 < bx0 then
            i1, j1 = -1, -1
        else
            i0, i1 = max(floor((bx0 - x0) / cell) - 2, 0), min(floor((bx1 - x0) / cell) + 2, gx - 1)
            j0, j1 = max(floor((by0 - y0) / cell) - 2, 0), min(floor((by1 - y0) / cell) + 2, gy - 1)
        end
    end
    for j = j0, j1 do
        spend(0.12 * max(i1 - i0 + 1, 0))
        local cy = y0 + cell * (j + 0.5)
        for i = i0, i1 do
            local cx = x0 + cell * (i + 0.5)
            local id = j * gx + i + 1
            if pas[(id - 1) >> 10][((id - 1) & 1023) + 1] then
                local px, py
                if mask then
                    if mask[id] then
                        put(id - 1, 0.0)
                        heap_push(h, 0.0, id)
                    end
                elseif disc then
                    local dx, dy = cx - disc[1], cy - disc[2]
                    local dd = sqrt(dx * dx + dy * dy)
                    if dd <= disc[3] + cell then
                        -- (the point of the cell nearest the body, within the disc: some ground there that does not kill)
                        local f = dd > disc[3] and disc[3] / dd or 1.0
                        px, py = disc[1] + dx * f, disc[2] + dy * f
                    end
                elseif cx >= ex0 - cell and cx <= ex1 + cell and cy >= ey0 - cell and cy <= ey1 + cell then
                    px, py = min(max(cx, ex0), ex1), min(max(cy, ey0), ey1)
                end
                if px then
                    local pi = min(max(SAI.rint((px - x0) / res), 0), nx - 1)
                    local pj = min(max(SAI.rint((py - y0) / res), 0), ny - 1)
                    if L.code_unpadded(pi, pj) ~= CODE_KILL then
                        put(id - 1, 0.0)
                        heap_push(h, 0.0, id)
                    end
                end
            end
        end
    end
    local steps = {{-1, -1, SQ2}, {-1, 0, 1.0}, {-1, 1, SQ2}, {0, -1, 1.0}, {0, 1, 1.0}, {1, -1, SQ2}, {1, 0, 1.0}, {1, 1, SQ2}}
    -- the lanes' and portals' links (level.lane_links): from a start cell to a landing cell, at their length
    local rev, via = nil, {}
    if L.lane_links and #L.lane_links > 0 and not mask then
        rev = {}
        local lk = L.lane_links
        for q = 0, #lk // 5 - 1 do
            local sj, si, lj, li, len = lk[5 * q + 1], lk[5 * q + 2], lk[5 * q + 3], lk[5 * q + 4], lk[5 * q + 5]
            if sj >= 0 and sj < gy and si >= 0 and si < gx and lj >= 0 and lj < gy and li >= 0 and li < gx then
                local land = lj * gx + li + 1
                rev[land] = rev[land] or {}
                local r = rev[land]
                r[#r + 1] = {sj * gx + si + 1, len}
            end
        end
    end
    local out = {dist = dist, dw = gx, dh = gy, gox = L.gox, goy = L.goy, cell = cell, endr = rect}
    local function result()
        out.pdir = SAI.directions(dist, gx, gy, via)
        return out
    end
    local pops = 0
    while #h > 0 do
        pops = pops + 1
        if pops % 16 == 0 then spend(38.0) end
        local top = heap_pop(h)
        local d, id = top[1], top[2]
        if publish and pops % 128 == 0 and publish(dist, d, result) then publish = nil end
        if d <= dist[(id - 1) >> 10][((id - 1) & 1023) + 1] then
            local j, i = (id - 1) // gx, (id - 1) % gx
            local from = rev and rev[id]
            if from then
                for _, l in ipairs(from) do
                    local nd = d + l[2]
                    local o = l[1] - 1
                    if pas[o >> 10][(o & 1023) + 1] and nd < dist[o >> 10][(o & 1023) + 1] then
                        put(o, nd)
                        via[l[1]] = id
                        heap_push(h, nd, l[1])
                    end
                end
            end
            for _, s in ipairs(steps) do
                local nj, ni = j + s[1], i + s[2]
                if nj >= 0 and nj < gy and ni >= 0 and ni < gx then
                    local o = nj * gx + ni
                    local p = pas[o >> 10][(o & 1023) + 1]
                    if p then
                        local nd = d + s[3] * cell
                        if p ~= true then nd = nd + p end
                        if nd < dist[o >> 10][(o & 1023) + 1] then
                            local ok = true
                            if s[1] ~= 0 and s[2] ~= 0 then
                                local e, f = j * gx + ni, nj * gx + i
                                ok = pas[e >> 10][(e & 1023) + 1] and pas[f >> 10][(f & 1023) + 1]
                            end
                            if ok then
                                put(o, nd)
                                via[o + 1] = nil
                                heap_push(h, nd, o + 1)
                            end
                        end
                    end
                end
            end
        end
    end
    return result()
end

-- --------------------------------------------------------------------------------------------------------- a level
local MARGINS = {safe = 8.0, walk = 56.0, narrow = 24.0}

-- A level's raw data (src): rows of runs (code, length; small deadly blobs as SMALL), nx, ny, ox, oy, res; tables
-- {[code] = {kind, slide move, max turn, inertia, walk speed}}; the course: gx, gy, gox, goy, cell, dist (flat), endr;
-- vmax; mons {{id, ax, ay, bx, by, speed, pause, reach, z}}; ids_known. From the map's data file (SAI.DATA, made by the
-- project's tools) or computed in the game (levelgen.lua: SAI.level_source_game).
function SAI.level_source(id)
    if SAI.LEVEL_FROM_GAME and SAI.level_source_game then
        return SAI.level_source_game(id)
    end
    local d = SAI.DATA and SAI.DATA.levels[id]
    if not d then return nil end
    local src = {rows = decode_rows(d), nx = d.nx, ny = d.ny, ox = d.ox, oy = d.oy, res = d.res, tables = d.tables,
                 gx = d.gx, gy = d.gy, gox = d.gox, goy = d.goy, cell = d.cell, endr = d.endr, vmax = d.vmax,
                 ids_known = d.ids_known ~= false, mons = {},
                 slides = d.slides, pads = d.pads, portals = d.portals, pmovers = d.pmovers,
                 relief = d.relief and SAI.map_relief() or nil, jumps_only = d.jumps_only,
                 loops = d.loops, movers = d.movers, spawners = d.spawners, circles = d.circles, dynamic = d.dynamic,
                 mortars = d.mortars, lane_links = d.lane_links, oneway = d.oneway, pdir_fix = d.pdir_fix, goals = d.goals,
                 switches = d.switches, haz = d.haz, hero_radius = d.hero_radius, path_length = d.path_length,
                 scripted = d.scripted, hold_at_end = d.hold_at_end, loop = d.loop, gates = d.gates, ways = d.ways, casters = d.casters,
                 hoppers = d.hoppers, wander = d.wander, killers = d.killers, free_finish = d.free_finish, lava = d.lava}
    src.dist = decode_field(d.dist, d.gx * d.gy)
    for rec in string.gmatch(d.mons, "[^;]+") do
        spend(5.0)
        local v = {}
        for x in string.gmatch(rec, "[^,]+") do v[#v + 1] = tonumber(x) end
        src.mons[#src.mons + 1] = {id = floor(v[1]), ax = v[2], ay = v[3], bx = v[4], by = v[5], speed = v[6],
                                   pause = v[7], reach = v[8], z = v[9]}
    end
    return src
end

-- does the map have this level (from its data file, or MEC's levels); not one the AIs cannot play yet
function SAI.level_exists(id)
    if SAI.NOT_COVERED and SAI.NOT_COVERED[id] then return false end
    if SAI.LEVEL_FROM_GAME then
        local ok, lv = pcall(function() return MEC_core.getLevels():get(id) end)
        return ok and lv ~= nil
    end
    return SAI.DATA ~= nil and SAI.DATA.levels[id] ~= nil
end

function SAI.build_level(id)
    local src = SAI.level_source(id)
    if not src then return nil end
    return SAI.level_from_source(id, src)
end

-- the map's heights (data: SAI.DATA.relief, z * 4 in base 36), decoded once: {z, zw, zh, ox, oy, g, turn_air}
function SAI.map_relief()
    if SAI.RELIEF then return SAI.RELIEF end
    local r = SAI.DATA and SAI.DATA.relief
    if not r then return nil end
    local z, n, top = {}, 0, -huge
    for v in string.gmatch(r.z, "[^,]+") do
        n = n + 1
        if n % 64 == 0 then spend(20.0) end
        z[n] = (tonumber(v, 36) + r.lo) / 4.0
        if z[n] > top then top = z[n] end
    end
    SAI.RELIEF = {z = z, zw = r.zw, zh = r.zh, ox = r.ox, oy = r.oy, g = r.g, turn_air = r.turn_air, zmax = top}
    return SAI.RELIEF
end

function SAI.level_from_source(id, d)
    local rows = d.rows
    local nx, ny, res = d.nx, d.ny, d.res
    local ks = ceil(8.0 / res)                           -- terrain.SMALL_KILL_MARGIN
    local L = {id = id, nx = nx, ny = ny, ox = d.ox, oy = d.oy, res = res, pad = PAD, cw = nx + 2 * PAD,
               ch = ny + 2 * PAD, vmax = d.vmax}
    local big, small = {}, {}
    for j = 1, ny do
        spend(1.0 + 0.15 * #rows[j])
        big[j] = intervals(rows[j], CODE_KILL)
        small[j] = intervals(rows[j], SMALL)
    end
    L.codes = grown_codes(rows, big, small, nx, ny, 0, ks)
    local cache = {[0] = L.codes}
    L.grown_k = {codes = 0}
    for i = 2, #GROWN do                                    -- (a fixed order: the same work on every computer)
        local name = GROWN[i]
        local k = ceil(MARGINS[name] / res)
        if not cache[k] then
            cache[k] = grown_codes(rows, big, small, nx, ny, k, ks)
            local ff = d.free_finish
            if ff and ff.k[k] then
                for j = max(1, ff.j0 + 1 - k), min(ny, ff.j1 + 1 + k) do
                    cache[k][PAD + j] = grown_row(rows, big, small, nx, ny, k, ks, j, ff)
                end
            end
        end
        L[name] = cache[k]
        L.grown_k[name] = k
    end
    L.free_finish = d.free_finish
    L.rows, L.ks = rows, ks             -- (repainted when needed: SAI.repaint)
    local function code_unpadded(i, j)
        local row = L.codes[j + PAD + 1]
        return row and string.byte(row, i + PAD + 1)
    end
    L.code_unpadded = code_unpadded
    L.kill_rows, L.small_rows = big, small     -- (the goals' guide: goals.lua)
    -- the code tables (256 entries, 1-based: code + 1); unknown codes are deadly ground
    L.kind_t, L.move_t, L.turn_t, L.inertia_t, L.walk_t = {}, {}, {}, {}, {}
    for c = 0, 255 do
        local t = d.tables[c]
        L.kind_t[c + 1] = t and t[1] or 1
        L.move_t[c + 1] = t and t[2] or 0.0
        L.turn_t[c + 1] = t and t[3] or 0.0
        L.inertia_t[c + 1] = t and t[4] or 0.0
        L.walk_t[c + 1] = t and t[5] or 0.0
    end
    -- the course to the finish
    L.gx, L.gy, L.gox, L.goy, L.cell = d.gx, d.gy, d.gox, d.goy, d.cell
    local dist = d.dist
    if dist[0] == nil then dist = SAI.blocks_of(dist, d.gx * d.gy) end          -- (levelgen.lua's, the tools')
    L.goal = {dist = dist, pdir = d.pdir or SAI.directions(dist, d.gx, d.gy), dw = d.gx, dh = d.gy, gox = d.gox,
              goy = d.goy, cell = d.cell, endr = d.endr}
    local fix = d.pdir_fix          -- (the starts of the course's links: towards their landing)
    if fix then
        local pd = L.goal.pdir
        for q = 0, #fix // 3 - 1 do
            local id = floor(fix[3 * q + 1]) + 1
            pd[2 * id - 1], pd[2 * id] = fix[3 * q + 2], fix[3 * q + 3]
        end
    end
    -- the grid cells one can stand on (geodesic_field's `passable`: the ground at the cell's centre)
    L.passable = {}
    for j = 0, d.gy - 1 do
        spend(0.4 * d.gx)
        local cj = min(max(SAI.rint((d.goy + d.cell * (j + 0.5) - d.oy) / res), 0), ny - 1)
        for i = 0, d.gx - 1 do
            local ci = min(max(SAI.rint((d.gox + d.cell * (i + 0.5) - d.ox) / res), 0), nx - 1)
            local o = j * d.gx + i
            local b = L.passable[o >> 10]
            if not b then
                b = {}
                L.passable[o >> 10] = b
            end
            b[(o & 1023) + 1] = code_unpadded(ci, cj) ~= CODE_KILL
        end
    end
    -- the monsters: index k -> MEC id, ends, speed, pause, reach, height
    L.mons, L.reach, L.mon_z, L.index = {}, {}, {}, {}
    for k, m in ipairs(d.mons) do
        L.mons[k] = {id = m.id, ax = m.ax, ay = m.ay, bx = m.bx, by = m.by, speed = m.speed, pause = m.pause}
        L.reach[k], L.mon_z[k] = m.reach, m.z or 0.0
        L.index[m.id] = k
    end
    L.ids_known = d.ids_known
    -- (T_:watch: each monster's box, x0, x1, y0, y1, reach included; the monsters of each lane)
    L.watch_box, L.lane_mons = {}, {}
    for k, m in ipairs(L.mons) do
        local r = L.reach[k]
        local b = 4 * k
        L.watch_box[b - 3], L.watch_box[b - 2] = min(m.ax, m.bx) - r, max(m.ax, m.bx) + r
        L.watch_box[b - 1], L.watch_box[b] = min(m.ay, m.by) - r, max(m.ay, m.by) + r
    end
    for i = 0, (d.slides and d.slides.n or 0) - 1 do
        spend(0.15 * #L.mons)
        local x0, y0, x1, y1 = d.slides.box[4 * i + 1], d.slides.box[4 * i + 2], d.slides.box[4 * i + 3], d.slides.box[4 * i + 4]
        local B, l = L.watch_box, {}
        for k = 1, #L.mons do
            local b = 4 * k
            if B[b - 3] <= x1 and B[b - 2] >= x0 and B[b - 1] <= y1 and B[b] >= y0 then l[#l + 1] = k end
        end
        L.lane_mons[i + 1] = l
    end
    -- the level's features (lanes, relief, jump pads, portals and their ends carried by monsters: planner.lua)
    L.slides, L.pads, L.portals, L.pmovers, L.relief, L.jumps_only = d.slides, d.pads, d.portals, d.pmovers, d.relief,
        d.jumps_only
    -- the monsters that are not two-point patrols (trackers.lua: SAI.new_world)
    L.loops, L.movers, L.spawners, L.circles, L.dynamic, L.mortars = d.loops, d.movers, d.spawners, d.circles,
        d.dynamic, d.mortars
    -- (what only some maps have: extras.lua; ways: the regions of the map's script that teleport a hero, P_:step)
    L.gates, L.ways, L.casters, L.hoppers, L.wander, L.killers = d.gates, d.ways, d.casters, d.hoppers, d.wander, d.killers
    L.lane_links = d.lane_links         -- (the rescue fields go through the lanes and portals: rescue_level)
    if d.oneway and not d.loop then     -- (the passages nobody comes back through: support.lua, share)
        L.oneway = {}
        local w = d.oneway
        for q = 1, #w, 5 do L.oneway[#L.oneway + 1] = {w[q], w[q + 1], w[q + 2], w[q + 3], w[q + 4], mid = 0.5 * (w[q] + w[q + 1])} end
    end
    -- (meteors, monsters to bring down: goals.lua. What is made for them in the game belongs to this level as it is now: the gates open
    -- and close, extras.lua)
    L.goals = d.goals and setmetatable({}, {__index = d.goals})
    -- (their fields with every monster alive, made beforehand (export_data goal_fields_lua): decoded here, in the
    -- level's preparation; goals.lua takes them as made)
    local gf = d.goals and d.goals.fields
    local function one(e)
        local dist = decode_field(e.dist, e.w * e.h)
        local pd = SAI.directions(dist, e.w, e.h)
        local fx = e.pdir_fix or {}
        for q = 0, #fx // 3 - 1 do
            local id = floor(fx[3 * q + 1]) + 1
            pd[2 * id - 1], pd[2 * id] = fx[3 * q + 2], fx[3 * q + 3]
        end
        return {dist = dist, pdir = pd, dw = e.w, dh = e.h, gox = d.gox, goy = d.goy, cell = d.cell,
                endr = {1e18, 1e18, -1e18, -1e18}, through_back = e.through_back}
    end
    L.made_field = one
    if gf then
        L.goal_fields = {throw = {}}
        if gf.meteor then L.goal_fields.meteor = one(gf.meteor) end
        for bid, e in pairs(gf.throw or {}) do L.goal_fields.throw[bid] = one(e) end
    end
    -- (from where, and when, each goal can still be reached: extras.lua)
    L.lava = d.lava
    if L.lava then
        L.goal.reach = L.lava.reach
        if gf then
            if gf.meteor then L.goal_fields.meteor.reach = gf.meteor.reach end
            for bid, e in pairs(gf.throw or {}) do L.goal_fields.throw[bid].reach = e.reach end
        end
    end
    L.switches = d.switches             -- (switches and levers: switches.lua)
    L.haz, L.hero_radius, L.path_length = d.haz, d.hero_radius, d.path_length   -- (support.lua)
    L.scripted, L.hold_at_end = d.scripted, d.hold_at_end
    -- (the level is computed after the triggers of the map's script: the terrain before them for those not fired yet,
    -- here, in the level's preparation)
    if L.scripted then
        L.scripted_on = {}
        local fired = SAI.SCRIPTED_FIRED or {}
        for _, tr in ipairs(L.scripted) do
            if fired[tr.name] then
                L.scripted_on[tr.name] = true
            else
                local ch = {}
                for q, c in ipairs(tr.cells) do
                    if q % 64 == 0 then spend(30.0) end
                    ch[q] = {c % nx, c // nx, tr.before[q]}
                end
                SAI.repaint(L, ch)
                L.scripted_on[tr.name] = false
            end
        end
    end
    -- a level without a finish: its targets in turn (goals.LOOPS), the fields decoded, the legs' lengths (LoopCourse)
    if d.loop then
        L.loop = {}
        for k, lp in ipairs(d.loop) do
            local dist = decode_field(lp.dist, d.gx * d.gy)
            local pd = SAI.directions(dist, d.gx, d.gy)
            local fx = lp.pdir_fix or {}
            for q = 0, #fx // 3 - 1 do
                local id = floor(fx[3 * q + 1]) + 1
                pd[2 * id - 1], pd[2 * id] = fx[3 * q + 2], fx[3 * q + 3]
            end
            L.loop[k] = {name = lp.name, field = {dist = dist, pdir = pd, dw = d.gx, dh = d.gy, gox = d.gox, goy = d.goy,
                                                  cell = d.cell, endr = lp.rect}}
        end
        local n = #L.loop
        L.loop_len, L.loop_lap = {}, 0.0
        for k = 1, n do
            local r = L.loop[(k - 2) % n + 1].field.endr
            local dd = SAI.dist_here(L.loop[k].field, (r[1] + r[3]) / 2.0, (r[2] + r[4]) / 2.0)
            L.loop_len[k] = dd < huge and dd or 0.0
            L.loop_lap = L.loop_lap + L.loop_len[k]
        end
    end
    if L.slides then
        -- (the lane a hero is in is told by the start of its entry: glue.lua, slides.StaticSlides.find)
        L.slides.find = {}
        for k = 0, L.slides.n - 1 do
            spend(1.0)
            L.slides.find[L.slides.key[2 * k + 1] .. "," .. L.slides.key[2 * k + 2]] = k
        end
    end
    L.sig = d.sig
    L.rescues = {}
    return L
end

-- relief.Relief.at: the ground's height (GetLocationZ) from the map's heights
function SAI.z_here(rl, x, y)
    return SAI.z_at(x, y, {rl.z, rl.zw, rl.zh, rl.ox, rl.oy})
end

-- the grid cells are laid from the raster's origin in geodesic_field (x0 + cell (i + 0.5)): the data's grid origin is
-- that same origin
function SAI.dist_here(goal, x, y)
    return SAI.dist_to_end(x, y, goal.dist, goal.dw, goal.dh, goal.gox, goal.goy, goal.cell)
end

-- ------------------------------------------------------------------------------------------------ following the monsters
-- port of live.MonsterTracker (patrols only): ends pulled in by END_PULL, fitted to what is seen, an end fixed when the
-- monster stands there, speed and U-turn time measured, the phase from the position and the way it goes; "ghosts"
-- (a U-turn sooner) while an end has not been seen
local STILL, END_KNOWN_DIST, END_PULL, EARLY = 1.0, 40.0, 10.0, 17.0
-- A U-turn lasts 0.150 or 0.180 s, always the same on a map (300,000 stops of 12 maps): the start value, until it is measured for
-- each monster (it was the data's 0.12)
local PAUSE = 0.165
local T_ = {}
T_.__index = T_

function SAI.new_tracker(L)
    local self = setmetatable({L = L, m = {}, idx = {}, paired = {}, unpaired = {}}, T_)
    for k, m in ipairs(L.mons) do
        local s = {ax = m.ax, ay = m.ay, bx = m.bx, by = m.by, speed = m.speed, pause = PAUSE, ka = false, kb = false,
                   static = math.sqrt((m.bx - m.ax) * (m.bx - m.ax) + (m.by - m.ay) * (m.by - m.ay)) < 1e-6, phase = 0.0}
        if not s.static then
            local dx, dy = s.bx - s.ax, s.by - s.ay
            local Ln = sqrt(dx * dx + dy * dy)
            if Ln > 4 * END_PULL then
                s.ax, s.ay = s.ax + dx / Ln * END_PULL, s.ay + dy / Ln * END_PULL
                s.bx, s.by = s.bx - dx / Ln * END_PULL, s.by - dy / Ln * END_PULL
            end
        end
        self.m[k] = s
    end
    return self
end

-- the monster k of the level a game id is (live.MonsterTracker._pair): the level's data may have no ids (Fullskill
-- Renewal): a game id seen the first time is the monster whose patrol line passes there (within PAIR_DIST), each
-- monster taking one id; nil: not a monster of this level
local PAIR_DIST = 45.0
function T_:index_of(mid, x, y)
    local L = self.L
    if L.ids_known then return L.index[mid] end
    local k = self.idx[mid]
    if k ~= nil or self.unpaired[mid] then return k end
    local best, bk = huge, nil
    for kk, m in ipairs(L.mons) do
        if not self.paired[kk] then
            local dx, dy = m.bx - m.ax, m.by - m.ay
            local L2 = max(dx * dx + dy * dy, 1e-9)
            local u = min(max(((x - m.ax) * dx + (y - m.ay) * dy) / L2, 0.0), 1.0)
            local qx, qy = m.ax + u * dx - x, m.ay + u * dy - y
            local dd = sqrt(qx * qx + qy * qy)
            if dd < best then best, bk = dd, kk end
        end
    end
    if bk == nil or best > PAIR_DIST then
        self.unpaired[mid] = true
        return nil
    end
    self.paired[bk] = true
    self.idx[mid] = bk
    return bk
end

local function apply(s)
    s.dx, s.dy = s.bx - s.ax, s.by - s.ay
    local len = sqrt(s.dx * s.dx + s.dy * s.dy)
    s.travel = max(len / max(s.speed, 1e-6), 1e-6)
    s.cycle = 2.0 * (s.travel + s.pause)
end

local function phase_of(ax, ay, dx, dy, T, P, cycle, stop, t, x, y, facing, toward_b)
    local phase_u
    if stop then
        local waited = min(max(t - stop[2], 0.0), P)
        phase_u = (stop[1] == 1) and (T + waited) or (2 * T + P + waited)
    else
        local L2 = dx * dx + dy * dy
        local s = ((x - ax) * dx + (y - ay) * dy) / max(L2, 1e-9)
        s = min(max(s, 0.0), 1.0)
        if toward_b == nil then
            toward_b = SAI.cos(math.rad(facing) - SAI.atan(dy, dx)) > 0
        end
        phase_u = toward_b and s * T or T + P + (1.0 - s) * T
    end
    return (phase_u - t) % cycle
end

function T_:recenter(s, x, y)
    local dx, dy = s.bx - s.ax, s.by - s.ay
    local Ln = sqrt(dx * dx + dy * dy)
    if Ln < 1e-6 then return end
    local nx_, ny_ = -dy / Ln, dx / Ln
    local r = (x - s.ax) * nx_ + (y - s.ay) * ny_
    if abs(r) < 0.5 then return end
    if not s.ka and not s.kb then
        s.ax, s.ay, s.bx, s.by = s.ax + r * nx_, s.ay + r * ny_, s.bx + r * nx_, s.by + r * ny_
    elseif s.ka and not s.kb then
        local vx, vy = x - s.ax, y - s.ay
        local n = sqrt(vx * vx + vy * vy)
        if n > END_KNOWN_DIST then s.bx, s.by = s.ax + vx / n * Ln, s.ay + vy / n * Ln end
    elseif s.kb and not s.ka then
        local vx, vy = x - s.bx, y - s.by
        local n = sqrt(vx * vx + vy * vy)
        if n > END_KNOWN_DIST then s.ax, s.ay = s.bx + vx / n * Ln, s.by + vy / n * Ln end
    end
end

-- portals.PortalMovers.update: the phase of a patrolling monster that carries a portal's end, from two sightings.
-- mons: all the game shows, {id, x, y}: the one that turns round another is no patrol (trackers.lua follows it: never seen here before
-- 2026-12-23, the AI took the portals of Slideme4 level 7 at any moment and landed on the wrong side), nor is it near the heroes
function T_:update_movers(t, mons)
    local rows = self.L.pmovers and self.L.pmovers.rows
    if not rows then return end
    self.portal_phase = self.portal_phase or {}
    self.mover_seen = self.mover_seen or {}
    local byid = self.mover_rows
    if not byid then
        byid = {}
        for _, r in ipairs(rows) do byid[floor(r[8])] = r end
        self.mover_rows = byid
    end
    for _, o in ipairs(mons) do
        local id = o[1]
        if not self.L.ids_known then
            local m = self.L.mons[self.idx[id] or 0]
            id = m and m.id
        end
        local r = id and byid[id]
        if r and r[7] == 0.0 then                   -- (turning round a still one: centre, radius, degrees per second)
            local dx, dy = o[2] - r[3], o[3] - r[4]
            if abs(sqrt(dx * dx + dy * dy) - r[5]) < 40.0 then          -- (else not carried yet: stored elsewhere)
                self.portal_phase[id] = (SAI.atan(dy, dx) * 180.0 / math.pi / r[6] - t) % abs(360.0 / r[6])
            end
        elseif r then
            local x1, y1, x2, y2, sp = r[3], r[4], r[5], r[6], r[7]
            local dx, dy = x2 - x1, y2 - y1
            local Ln = sqrt(dx * dx + dy * dy)
            local sv = min(max(((o[2] - x1) * dx + (o[3] - y1) * dy) / (Ln * Ln), 0.0), 1.0)
            local prev = self.mover_seen[id]
            self.mover_seen[id] = {t, sv}
            if prev and t - prev[1] > 0.0 and t - prev[1] <= 1.0 and abs(sv - prev[2]) >= 1e-4 then
                local T = Ln / sp
                local u = sv > prev[2] and sv * T or 2.0 * T - sv * T
                self.portal_phase[id] = (u - t) % (2.0 * T)
            end
        end
    end
end

-- obs: list of {k, x, y, facing}
-- a monster followed by another follower (a ring): out of the patrols for good (MonsterTracker.ignore)
function T_:ignore(k)
    local s = self.m[k]
    if s then s.dead, s.ignored = true, true end
end

function T_:update(t, obs)
    for _, o in ipairs(obs) do
        local s = self.m[o[1]]
        if s.ignored then goto next_obs end
        local x, y, facing = o[2], o[3], o[4]
        if s.static then
            s.ax, s.ay, s.bx, s.by = x, y, x, y
            apply(s)
        else
            local prev = s.prev
            if not (prev and t <= prev[1]) then
                s.prev = {t, x, y}
                local dt = prev and (t - prev[1]) or 0.0
                local disp = prev and sqrt((x - prev[2]) * (x - prev[2]) + (y - prev[3]) * (y - prev[3])) or huge
                local toward_b = nil
                if prev and dt > 0 and dt < 0.2 and disp < STILL * max(1.0, dt / 0.03) then
                    -- standing: an end
                    local dA = sqrt((x - s.ax) * (x - s.ax) + (y - s.ay) * (y - s.ay))
                    local dB = sqrt((x - s.bx) * (x - s.bx) + (y - s.by) * (y - s.by))
                    local side = dA < dB and 0 or 1
                    if side == 0 then s.ax, s.ay, s.ka = x, y, true else s.bx, s.by, s.kb = x, y, true end
                    if not s.stop or s.stop[1] ~= side then
                        -- (the first look at which it stands at the end is still a move from the look before: it is the last
                        -- "motion" noted, and the arrival was dated there, up to a look late: every U-turn was measured too short,
                        -- the monster expected 7 units too far on its way back, more than the plans' margin. The look before that
                        -- one, on its way to the end, dates the arrival (live.MonsterTracker, 2026-12-22))
                        local lm = s.last_moving
                        local lb = s.before_last
                        if lm and lb and abs(x - lm[2]) < STILL and abs(y - lm[3]) < STILL then lm = lb end
                        local arrival
                        if lm and t - lm[1] < 0.5 then
                            arrival = lm[1] + sqrt((x - lm[2]) * (x - lm[2]) + (y - lm[3]) * (y - lm[3])) / max(s.speed, 1e-6)
                            arrival = min(max(arrival, lm[1]), prev[1])
                        else
                            arrival = prev[1]
                        end
                        s.stop = {side, arrival}
                        local q = s.stops
                        if not q then
                            q = {0, 0.0, 0.0, 0, 0.0, 0.0}               -- (for each end: how many stops seen, the sum of their places)
                            s.stops = q
                        end
                        q[3 * side + 1], q[3 * side + 2], q[3 * side + 3] = q[3 * side + 1] + 1, q[3 * side + 2] + x, q[3 * side + 3] + y
                    end
                elseif dt > 0 or prev == nil then
                    local stopped = s.stop
                    -- moving
                    local lm = s.last_moving
                    s.before_last = lm and t - lm[1] > 0.0 and t - lm[1] < 0.2 and lm or nil
                    s.last_moving = {t, x, y}
                    local st = s.stop
                    s.stop = nil
                    if st then
                        local ex, ey = (st[1] == 0) and s.ax or s.bx, (st[1] == 0) and s.ay or s.by
                        local left_at = t - sqrt((x - ex) * (x - ex) + (y - ey) * (y - ey)) / max(s.speed, 1e-6)
                        local measured = left_at - st[2]
                        if measured > 0.02 and measured < 0.5 then s.pause = 0.7 * s.pause + 0.3 * measured end
                        -- (it stops within +-4 units of the same place, at random: the mean of the places seen is a better guess
                        -- of the next one than the last)
                        local q, n = s.stops, s.stops and s.stops[3 * st[1] + 1] or 0
                        if n > 1 then
                            local mx, my = q[3 * st[1] + 2] / n, q[3 * st[1] + 3] / n
                            if st[1] == 0 then s.ax, s.ay = mx, my else s.bx, s.by = mx, my end
                        end
                    elseif prev and dt > 0 and dt <= 0.1 then
                        local far = min(sqrt((x - s.ax) * (x - s.ax) + (y - s.ay) * (y - s.ay)), sqrt((x - s.bx) * (x - s.bx) + (y - s.by) * (y - s.by)),
                            sqrt((prev[2] - s.ax) * (prev[2] - s.ax) + (prev[3] - s.ay) * (prev[3] - s.ay)), sqrt((prev[2] - s.bx) * (prev[2] - s.bx) + (prev[3] - s.by) * (prev[3] - s.by)))
                        if far > 2 * disp + 10 then
                            local v = disp / dt
                            if v > 0.5 * s.speed and v < 1.5 * s.speed then s.speed = 0.9 * s.speed + 0.1 * v end
                        end
                    end
                    local dx, dy = s.bx - s.ax, s.by - s.ay
                    local L2 = dx * dx + dy * dy
                    local u = L2 > 0 and ((x - s.ax) * dx + (y - s.ay) * dy) / L2 or 0.0
                    if u > 1.0 then
                        if not s.kb then s.bx, s.by = x, y else s.bx, s.by = s.bx + dx * (u - 1.0), s.by + dy * (u - 1.0) end
                    elseif u < 0.0 then
                        if not s.ka then s.ax, s.ay = x, y else s.ax, s.ay = s.ax + dx * u, s.ay + dy * u end
                    else
                        self:recenter(s, x, y)
                    end
                    if stopped then
                        toward_b = stopped[1] == 0
                    elseif prev and dt < 0.2 and disp > 0.6 * s.speed * dt then
                        toward_b = (x - prev[2]) * (s.bx - s.ax) + (y - prev[3]) * (s.by - s.ay) > 0
                    end
                end
                apply(s)
                s.phase = phase_of(s.ax, s.ay, s.dx, s.dy, s.travel, s.pause, s.cycle, s.stop, t, x, y, facing, toward_b)
                -- the ghost
                local Ln = sqrt(s.dx * s.dx + s.dy * s.dy)
                if s.ka and s.kb or Ln < 4 * EARLY or Ln > 1e6 then
                    s.g = nil
                else
                    local ux, uy = s.dx / Ln, s.dy / Ln
                    local gax, gay = s.ax, s.ay
                    if not s.ka then gax, gay = s.ax + ux * EARLY, s.ay + uy * EARLY end
                    local gbx, gby = s.bx, s.by
                    if not s.kb then gbx, gby = s.bx - ux * EARLY, s.by - uy * EARLY end
                    local gdx, gdy = gbx - gax, gby - gay
                    local T = max(sqrt(gdx * gdx + gdy * gdy) / max(s.speed, 1e-6), 1e-6)
                    local C = 2.0 * (T + s.pause)
                    s.g = {ax = gax, ay = gay, dx = gdx, dy = gdy, travel = T, cycle = C,
                           phase = phase_of(gax, gay, gdx, gdy, T, s.pause, C, s.stop, t, x, y, facing, toward_b)}
                end
            end
        end
        ::next_obs::
    end
end

-- The monsters looked at (2026-12-21): those whose patrol passes near a hero, and all those of the lanes near one; the
-- plans never look further than 1040 (planner.lua run_all). The others are neither looked at nor handed to the planner:
-- on a level of 150 monsters the looks and the lists of all of them were a third of the AI's cost in the game.
-- heroes: flat x, y... of the heroes the AIs play on the level; made again when one has moved by WATCH_MOVE (at 650 a
-- second a monster comes in half a second before a plan can meet it: seen 15 times by then). The spots (P_:in_sight):
-- where a search will start from, when it is further away than that (the end of a lane or of a portal).
SAI.WATCH_R, SAI.WATCH_MOVE = 1700.0, 100.0
local WATCH_REACH, SPOT_LOOKS, SPOT_LIFE = 1050.0, 3, 1.0
local EMPTY_LIST = {}
function T_:watch(heroes)
    local w, nh = self.watched, #heroes
    if self.spots then
        local l = {}
        for i = 1, #heroes do l[i] = heroes[i] end
        for i = 1, #self.spots do
            local s = self.spots[i]
            s.looks = s.looks + 1
            l[#l + 1], l[#l + 2] = s.x, s.y
        end
        heroes = l
    end
    if w and #w.at == #heroes then
        local same = true
        for i = 1, #heroes do
            if abs(heroes[i] - w.at[i]) > SAI.WATCH_MOVE then
                same = false
                break
            end
        end
        if same then return w end
    end
    local L, R = self.L, SAI.WATCH_R
    local B, near, list = L.watch_box, {}, {}
    for q = 1, #heroes, 2 do
        local x, y = heroes[q], heroes[q + 1]
        local x0, x1, y0, y1 = x - R, x + R, y - R, y + R
        for k = 1, #self.m do
            local b = 4 * k
            if B[b - 3] <= x1 and B[b - 2] >= x0 and B[b - 1] <= y1 and B[b] >= y0 then near[k] = true end
        end
        local sl = L.slides
        for i = 0, (sl and sl.n or 0) - 1 do
            local b = 4 * i
            if sl.box[b + 1] <= x1 and sl.box[b + 3] >= x0 and sl.box[b + 2] <= y1 and sl.box[b + 4] >= y0 then
                for _, k in ipairs(L.lane_mons[i + 1] or EMPTY_LIST) do near[k] = true end
            end
        end
    end
    for k, s in ipairs(self.m) do
        if near[k] then
            list[#list + 1] = k
        elseif w and w.near[k] then
            -- (no longer looked at: what was seen last tells nothing the day it is seen again)
            s.prev, s.stop, s.last_moving, s.before_last = nil, nil, nil, nil
        end
    end
    local at = {}
    for i = 1, #heroes do at[i] = heroes[i] end
    self.watched = {at = at, near = near, list = list, nh = nh}
    return self.watched
end

-- are the monsters around (x, y) followed, for a search from there? If not they are from now on, for a while: true once
-- they have been seen SPOT_LOOKS times
function T_:in_sight(x, y)
    local w, t = self.watched, self.seen_at or 0.0
    if not w then return true end
    local spots, found, live = self.spots or {}, nil, {}
    for i = 1, #spots do
        local s = spots[i]
        if abs(s.x - x) <= SAI.WATCH_MOVE and abs(s.y - y) <= SAI.WATCH_MOVE then found, s.t = s, t end
        if t - s.t <= SPOT_LIFE then live[#live + 1] = s end
    end
    local R = SAI.WATCH_R - SAI.WATCH_MOVE - WATCH_REACH
    local near = false
    for i = 1, w.nh, 2 do
        if abs(w.at[i] - x) <= R and abs(w.at[i + 1] - y) <= R then near = true end
    end
    if not near and not found then live[#live + 1] = {x = x, y = y, t = t, looks = 0} end
    self.spots = #live > 0 and live or nil
    return near or (found ~= nil and found.looks >= SPOT_LOOKS)
end

-- the patrols for the planner (planner.lua env.patrols): every monster looked at, then the ghosts, each with its reach
-- and height; k: the monsters' indices in the level
function T_:patrols()
    local L = self.L
    local p = {n = 0, a = {}, d = {}, travel = {}, pause = {}, cycle = {}, phase = {}, reach = {}, z = {}, k = {}}
    local list = self.watched and self.watched.list
    if not list then
        list = {}
        for k = 1, #self.m do list[k] = k end
    end
    local function add(k, ax, ay, dx, dy, travel, pause, cycle, phase, reach, z)
        local n = p.n + 1
        p.n = n
        p.k[n] = k
        p.a[2 * n - 1], p.a[2 * n], p.d[2 * n - 1], p.d[2 * n] = ax, ay, dx, dy
        p.travel[n], p.pause[n], p.cycle[n], p.phase[n], p.reach[n], p.z[n] = travel, pause, cycle, phase, reach, z
    end
    for _, k in ipairs(list) do
        local s = self.m[k]
        if not s.travel then apply(s) end
        if s.dead then
            add(k, 1e7, 1e7, 0.0, 0.0, 1e-6, s.pause, 2.0 * (1e-6 + s.pause), 0.0, L.reach[k], L.mon_z[k])
        else
            add(k, s.ax, s.ay, s.dx, s.dy, s.travel, s.pause, s.cycle, s.phase, L.reach[k], L.mon_z[k])
        end
    end
    p.nreal = p.n                   -- (the ghosts after: planner.lua takes the monsters of a lane among the real ones only)
    for _, k in ipairs(list) do
        local s = self.m[k]
        if s.g and not s.dead then
            add(k, s.g.ax, s.g.ay, s.g.dx, s.g.dy, s.g.travel, s.pause, s.g.cycle, s.g.phase, L.reach[k], L.mon_z[k])
        end
    end
    return p
end

-- --------------------------------------------------------------------------------------------------------- the pilot
-- One AI hero. step(): its action for the next 0.09 s (an angle in degrees, or "stop"), or nil (nothing to do).
local END_SWITCH = 48.0
-- (the roles, best, guardian, rusher...: support.lua. They all play with the same planner)
local PACE_MIN, GUARD_PACE_FROM = 0.25, 0.5
local IMPACT_WAIT, ZONE_SLACK, FOLLOW_STICKY = 2.0, 10.0, 1.3   -- piloter.HeroPilot (meteor missions)
-- -ai skill (piloter.SKILL_*): the ability at the start of each level for each skill, the ramp over the level's par time
local SKILL_PAR_MIN = 15.0
local SKILL_SIGHT_WEAK, SKILL_EVERY_WEAK, SKILL_TOL_WEAK = 9, 4, 120.0
local DARE_AFTER, DARE_FOR, DARE_GAIN, DARE_AFTER_REVIVAL = 3.0, 15.0, 150.0, 3.0
local DARE_MARGIN, DARE_SCENARIOS = 2.0, {{-0.02, 0.0}, {0.02, 0.01}}
local DARE_RING_NEAR, DARE_RING_MARGIN, DARE_RING_SCENARIOS = 500.0, 0.01, {{0.0, 0.01}}
local RESCUE_GATE_TIME, RESCUE_GATE_AWAY = 1.5, 400.0   -- piloter.HeroPilot: the rescue put off at most this long...
-- piloter.HeroPilot: the game holds an AI's hero at the start of each level (it neither moves nor turns) 1.08 to 1.20 s,
-- sometimes longer (followed while the hero stays still, LEVEL_LOCK_MAX at most): the plans take it as frozen until then.
-- A walking hero that does not move under a move order (the engine stops it at the edge of the deadly ground) has its
-- direction and the two beside it forbidden for a while (_watch_blocked).
local LEVEL_LOCK, LEVEL_LOCK_MAX = 1.15, 3.0
local BLOCKED_AFTER, BLOCKED_FOR, BLOCKED_MOVE = 0.40, 2.5, 6.0
local REVIVE_FREEZE, REVIVE_INVUL_EXTRA = 1.4, 0.6
local P_ = {}
P_.__index = P_
SAI.Pilot = P_
-- (2026-12-22, asked: regular steps. The Python companion's (0.88, 0.77, 0.57, 0.18) gave here 0.4, 1.8, 3.1, 4.7 and 8.6 deaths a minute from
-- 5 to 1; these: about one more death a minute at each step down (tools/skill_bench.py, 21 levels of 5 maps))
P_.SKILL_START = {[5] = 1.0, [4] = 0.90, [3] = 0.82, [2] = 0.75, [1] = 0.64}
P_.SKILL_HOLD, P_.SKILL_FULL = 2.0, 6.0

function SAI.new_pilot()
    return setmetatable({level = nil, last_dir = nil, revived_at = nil, was_alive = true}, P_)
end

-- What the AIs share (one copy, whatever their number): each level's data (SAI.LEVELS: the level of the moment and the
-- next one, prepared in the background), each level's monster tracker and its clock (SAI.TRACKERS, SAI.EPOCHS: the
-- ticks when the level was first entered), the jobs preparing the next levels (SAI.LEVEL_JOBS).
SAI.LEVELS, SAI.TRACKERS, SAI.EPOCHS, SAI.WORLDS, SAI.GOALS = {}, {}, {}, {}, {}
SAI.SWITCHES = {}

-- The background work of a tick, in us of the reference Lua (spend above; Warcraft's Lua takes about twice that): the
-- same on every computer. A level is 0.3 to 1.5 s of it: 100 to 200 s at NEXT_WORK a tick, the rest while the AI has
-- nothing to do, or on arrival
SAI.FIRST_WORK = 4000.0          -- the first level the AIs play, when they start: the AI waits 1 to 4 s
SAI.URGENT_WORK = 1500.0         -- a level an AI waits for (a level reached early)
SAI.NEXT_WORK = 60.0             -- the next level while the AI plays (the user: at most 0.1 ms)
SAI.NEXT_WORK_IDLE = 1000.0      -- ... while the AI has nothing to do (dead, waiting, standing, carried by a lane)
SAI.FIELD_WORK = 400.0           -- the fields the AI asked for (goals, switches, rescue, refuges), each kind
SAI.FIELD_WORK_FREE = 900.0      -- ... on a tick without a piece of search
SAI.FIELD_WORK_URGENT = 1000.0   -- ... towards a body or a teammate to follow
SAI.FIELD_WORK_REST = 200.0      -- ... the rest of one that is in use already (support.lua: early)

-- the levels being prepared: one job for each that an AI waits for or needs next (a race: two AIs on two levels. There was a single one,
-- which each of them began again for its own level: neither was ever ready, 2026-12-24)
SAI.LEVEL_JOBS = {}
local function level_job(id)
    local job = SAI.LEVEL_JOBS[id]
    if not job then
        job = {id = id, co = SAI.cocreate(function() return SAI.build_level(id) end)}
        SAI.LEVEL_JOBS[id] = job
    end
    return job
end

function P_:enter_level(id, ticks)
    local L = SAI.LEVELS[id]
    if L and L.sig and not L.checked and SAI.terrain_changed then
        -- (made beforehand: the terrain may have been repainted since, at the level's start)
        L.checked = true
        if SAI.terrain_changed(L.sig) then
            SAI.LEVELS[id], SAI.TRACKERS[id] = nil, nil
            L = nil
        end
    end
    if not L then
        if not SAI.level_exists(id) then return false end
        if not SAI.ASYNC then
            L = SAI.build_level(id)
            self.built_now = (self.built_now or 0) + 1
        else
            -- not prepared yet: the AI waits where it is while the level is prepared, a few pieces a tick (1 to 2 s); the
            -- game never stops for it
            self.wants = id
            local job = level_job(id)
            if SAI.LEVEL_TICK ~= ticks then             -- (one level advances per tick)
                SAI.LEVEL_TICK = ticks
                local ok, res = SAI.job_resume(job.co, SAI.LEVELS_MADE and SAI.URGENT_WORK or SAI.FIRST_WORK)
                if not ok then
                    SAI.LEVEL_JOBS[id] = nil
                    error(res)
                end
                if coroutine.status(job.co) == "dead" then
                    SAI.LEVELS[id] = res
                    SAI.LEVEL_JOBS[id] = nil
                    SAI.LEVELS_MADE = true
                end
            end
            L = SAI.LEVELS[id]
            if not L then
                self.waiting_level = (self.waiting_level or 0) + 1
                return false
            end
        end
    end
    -- the levels kept: the ones an AI plays or waits for, this one, and the next one
    self.wants = nil
    local keep = {[id] = true, [id + 1] = true}
    for _, other in pairs(SAI.PILOTS or {}) do
        if other ~= self and other.level then keep[other.level], keep[other.level + 1] = true, true end
        if other ~= self and other.wants then keep[other.wants] = true end
    end
    for lid in pairs(SAI.LEVEL_JOBS) do if not keep[lid] then SAI.LEVEL_JOBS[lid] = nil end end
    for lid in pairs(SAI.LEVELS) do
        if not keep[lid] then
            SAI.LEVELS[lid], SAI.TRACKERS[lid], SAI.EPOCHS[lid], SAI.WORLDS[lid] = nil, nil, nil, nil
            SAI.GOALS[lid], SAI.SWITCHES[lid] = nil, nil
        end
    end
    SAI.LEVELS[id] = L
    if not SAI.TRACKERS[id] then
        SAI.TRACKERS[id] = SAI.new_tracker(L)
        SAI.EPOCHS[id] = ticks
        -- the followers of the other monsters (trackers.lua); the rings' monsters are theirs, not the patrols'
        local w = SAI.new_world and SAI.new_world(L) or nil
        SAI.WORLDS[id] = w
        -- the goals (meteors): the fields of every monster alive asked for at once (made in the background)
        local gl = SAI.new_goals and SAI.new_goals(L) or nil
        SAI.GOALS[id] = gl
        SAI.SWITCHES[id] = SAI.new_switches and SAI.new_switches(L) or nil
        if gl then
            gl:made_meteor()
            for _, b in ipairs(gl.blockers) do gl:made_throw(b.id) end
        end
        -- (what every field to a goal needs, made ahead: 1 to 4 s of work, that the first field asked for waited for)
        if SAI.ASYNC and SAI.field_job and L.goals and (gl or SAI.SWITCHES[id] or w and w.gates) then
            SAI.field_job(L, "goal data", function() return SAI.goal_data(L) end)
        end
        if w then
            for _, mid in ipairs(w:circle_ids()) do
                local k = L.index[mid]
                if k then SAI.TRACKERS[id]:ignore(k) end
            end
        end
    end
    self.rescue_job = nil
    self.L = L
    self.level = id
    self.epoch = SAI.EPOCHS[id]
    self.tracker = SAI.TRACKERS[id]
    self.world = SAI.WORLDS[id]
    self.goals = SAI.GOALS[id]
    self.switches = SAI.SWITCHES[id]
    self.loop_pos, self.legs = nil, {}
    self.safe_target, self.pack, self.dead_since = nil, nil, nil
    if self.refuge_level and SAI.USE_REFUGES then self:refuge_level() end      -- (where to wait on ice: unused)
    self.goal_state = {}
    -- (everything dated: the time starts again at each level, and a date kept from the level before was in the future on the
    -- new one. Penguin 11 then 6: held by a portal at 38 s, the AI believed itself held for 28 s more on the next level, and
    -- went straight on into the wall or the first monster, life after life (seen in Warcraft, 2026-12-21))
    self.revived_at, self.portal_freeze_end, self.pad_touch = nil, nil, nil
    self.switch_t, self.rev_seen, self.prev_hero = nil, nil, nil
    self.dare_saved, self.dare_prog, self.thrown_t = nil, nil, nil
    self.walk_ref, self.blocked, self.last_cmd = nil, {}, nil
    self.lock_level, self.lock_until, self.lock_ref = nil, nil, nil
    self.ice_code, self.ways_in, self.pend, self.gate_kept = nil, nil, nil, nil
    self.air_seen, self.ices = nil, nil
    self.skill_level, self.activity = nil, nil
    self.lprev, self.still, self.lost_slide = nil, nil, false       -- (support.lua's learning)
    self.planner = SAI.new_planner(L, SAI.G6H)
    self.planner:set_goal(L.goal, "survive")
    self.last_dir = nil
    return true
end

-- one piece of each job in progress (every tick): the search, the rescue field, the next level's data
local function run_job(job, us)
    local ok, res = SAI.job_resume(job.co, us)
    if not ok then error(res) end
    if coroutine.status(job.co) == "dead" then
        job.done, job.result = true, res
    end
end

-- background: this tick is this AI's turn for the slower jobs (the rescue field, the next level), when there are several;
-- decide: it decides on this tick too (the search and the next level wait)
function P_:tick(background, decide)
    local pl = self.planner
    local us = (pl and (pl.danger or pl.search)) and SAI.FIELD_WORK or SAI.FIELD_WORK_FREE
    if pl and pl.danger then
        -- (the way out of a danger seen ahead: it must be ready at the next decision; the search waits)
        pl:resume_danger()
    elseif pl and pl.pre_job then
        -- (the next quick decision, prepared beforehand: it must be ready at the next step; the search waits)
        pl:take_pre()
    elseif pl and pl.quick_job then
        -- (a quick decision in pieces (planner.ASYNC_QUICK): first, its plan is played as soon as it is ready)
        pl:take_quick()
    elseif pl and pl.search and not decide then
        pl:resume_search()
    end
    if background == false or decide then return end
    -- the goal fields asked for (goals.lua), made in the background
    if self.goals and SAI.ASYNC then self.goals:work(us) end
    if self.switches and SAI.ASYNC then self.switches:work(us) end
    if self.L and SAI.ASYNC and SAI.field_jobs_work then SAI.field_jobs_work(self.L, us) end
    local rj = self.rescue_job
    if rj and not rj.done then
        run_job(rj, SAI.FIELD_WORK_URGENT)
        if rj.done then
            self.L.rescues = {[rj.key] = rj.result}
        end
    end
    -- the next level, prepared in the background (no wait at its start): one job for all the AIs
    if self.L and SAI.ASYNC then
        local nid = self.level + 1
        if not SAI.LEVELS[nid] and SAI.level_exists(nid) then
            local nj = level_job(nid)
            run_job(nj, self.idle and SAI.NEXT_WORK_IDLE or SAI.NEXT_WORK)
            if nj.done then
                SAI.LEVELS[nid] = nj.result
                SAI.LEVEL_JOBS[nid] = nil
            end
        end
    end
end

-- monsters seen now: {k, x, y, facing} of the level's monsters whose unit is alive (world: the game's functions);
-- world.heroes: flat x, y of the heroes the AIs play on this level (T_:watch; nil: every monster is followed)
function P_:observe(t, world)
    if not self.tracker then return end
    if self.tracker.seen_at == t then return end      -- (the level's tracker is shared: once a moment)
    self.tracker.seen_at = t
    -- (world: {monsters = {{id, x, y, facing}}, spawned = {{handle, x, y, facing}}, impacts = {[id] = time},
    -- impact_order = {ids}}: what the game shows; LevelBrain.observe's order)
    local mons = world.monsters or {}
    -- (what kills near a death: support.lua's learning. Kept with the tracker: the other AIs of the level do not come here)
    self.tracker.seen = {mons, world.spawned or {}, world.shots or {}, world.killers or {}}
    if self.tracker.L.pmovers then self.tracker:update_movers(t, mons) end
    if self.world then
        if self.world.extras then SAI.extras_observe(self.world.extras, t, world) end
        mons = self.world:observe(t, mons, world.spawned, world.impacts, world.impact_order)
    end
    local obs = {}
    local near = world.heroes and self.tracker:watch(world.heroes).near
    for _, o in ipairs(mons) do
        local k = self.tracker:index_of(o[1], o[2], o[3])
        if k and (not near or near[k]) then obs[#obs + 1] = {k, o[2], o[3], o[4]} end
    end
    self.tracker:update(t, obs)
end

-- piloter.HeroPilot._meteor_team: does this AI follow a teammate who carries a meteor (team_meteor), and its share of
-- the work (the AIs work out the same shares from the same state). team: {{n, x, y, has, ai, alive}} of the heroes of
-- the level (n: 0 the player, the AIs their index, the other human players 100 + their id)
function P_:meteor_team(t, hero, gl, alive, team)
    local fm = gl:meteor_field(alive)
    local fts = {}
    for i, b in ipairs(alive) do fts[i] = gl:throw_level(b, alive) end
    local function d_throw(x, y)
        local m = huge
        for _, f in pairs(fts) do
            local d = SAI.dist_here(f, x, y)
            if d < m then m = d end
        end
        return m
    end
    local follow = false
    local past_half = {}
    local nf = 0
    for _ in pairs(fts) do nf = nf + 1 end
    if fm ~= nil and nf > 0 then
        for _, h in ipairs(team) do
            if h[4] and h[6] then
                local d_m = SAI.dist_here(fm, h[2], h[3])
                local d_t = d_throw(h[2], h[3])
                past_half[h[1]] = d_t < huge and d_t < (d_m < huge and d_m or 1e12)
                if h[1] ~= self.index and d_t < huge
                        and d_t < (self.follows and FOLLOW_STICKY or 1.0) * (d_m < huge and d_m or 1e12) then
                    follow = true
                end
            end
        end
    end
    self.follows = follow
    local heroes = {}
    for _, h in ipairs(team) do
        if h[6] then heroes[#heroes + 1] = {h[1], h[2], h[3], h[4], h[5]} end
    end
    local by_id = {}
    for i, b in ipairs(alive) do by_id[b] = fts[i] end
    gl.sticky = gl.sticky or {}
    local met = gl:good_meteors(alive, gl:present_meteors())
    local spots = gl:good_meteors(alive, gl:live_spots(alive))
    local now = gl:order_now(alive)
    local jobs = SAI.share_meteor_work(heroes, alive, now and now.need or gl.hits, met, function(b, x, y)
        local f = by_id[b]
        return f and SAI.dist_here(f, x, y) or huge
    end, gl.sticky, function(n) return past_half[n] or false end, spots, now and function(n, b)
        for _, g in ipairs(gl:good_throw_targets(alive, n)) do if g == b then return true end end
        return false
    end or nil)
    gl.sticky = jobs
    local job = jobs[self.index]
    if job ~= nil and job[1] == "spare" then
        job = follow and {"wait", nil} or {"meteor", job[2]}
    end
    self.goal_state = self.goal_state or {}
    self.goal_state.job = job
    if job ~= nil then return job[1] == "wait" end
    return follow
end

function P_:dare_end()
    local s = self.dare_saved
    if s then
        s[1].margin, s[1].scenarios = s[2], s[3]
        self.dare_saved = nil
    end
end

function P_:dare(t, hero, pl, goal, playing)
    if self.dare_saved and self.dare_saved[1] ~= pl then self:dare_end() end
    local d = hero.alive and SAI.dist_here(goal, hero.x, hero.y) or huge
    local prog = self.dare_prog
    local revived = self.revived_at and t < self.revived_at + REVIVE_FREEZE + DARE_AFTER_REVIVAL
    if not playing or not hero.alive or not hero.sliding or revived or not (d < huge) or prog == nil
            or prog[3] ~= goal then
        self.dare_prog = {t, d, goal}
        self:dare_end()
        return
    end
    if d < prog[2] - DARE_GAIN then
        self.dare_prog = {t, d, goal}
        self:dare_end()
        return
    end
    local ring = false
    local ct = self.world and self.world.circles
    if ct then
        for _, c in ipairs(ct.c) do
            if abs(sqrt((hero.x - c.cx) * (hero.x - c.cx) + (hero.y - c.cy) * (hero.y - c.cy)) - c.radius) < DARE_RING_NEAR then ring = true end
        end
    end
    local margin, scen = DARE_MARGIN, DARE_SCENARIOS
    if ring then margin, scen = DARE_RING_MARGIN, DARE_RING_SCENARIOS end
    if not self.dare_saved and t - prog[1] > DARE_AFTER and pl.margin > margin then
        self.dare_saved = {pl, pl.margin, pl.scenarios, t}
        pl.margin, pl.scenarios = margin, scen
    elseif self.dare_saved and t - self.dare_saved[4] > DARE_FOR then
        self:dare_end()
        self.dare_prog = {t, d, goal}
    end
end

-- hero: {x, y, facing, remaining, turn_rate, sliding, alive, level, walk_angle}; partner: the player {x, y, alive, level}
P_.FRESH_REVIVAL = true         -- a hero revived: its plans of before the death forgotten
-- The ice whose speed a hero in the air has: the last one it was seen on, unless the way it flies says otherwise. A hero that touches
-- a ramp and leaves it again between two states takes the speed of that ice, unseen: it flew at 750 and was thought to fly at 550,
-- so good jumps looked too short, and the AI turned back in the middle of them (Doodad Slide level 5, 2026-12-25)
function P_:ice_in_flight(hero, t)
    local code, seen, L = self.ice_code, self.air_seen, self.L
    local now = {t, hero.x, hero.y, 0.0, 0.0}               -- (the last state; the time and the way flown at one speed)
    self.air_seen = now
    if not seen or hero.speed_cmd or t - seen[1] < 0.03 or t - seen[1] > 0.25 then return code end
    local dt, dx, dy = t - seen[1], hero.x - seen[2], hero.y - seen[3]
    local way = sqrt(dx * dx + dy * dy)
    if seen[4] > 0.0 and abs(way / dt - seen[5] / seen[4]) <= 0.2 * way / dt then dt, way = dt + seen[4], way + seen[5] end
    now[4], now[5] = dt, way
    local move = way / dt * SAI.SLIDE_PERIOD
    if move < 1.0 then return code end                      -- (held)
    local off = (0.03 + SAI.SLIDE_PERIOD / dt) * move       -- (a state is taken up to a slide step early or late)
    if code and abs(abs(L.move_t[code + 1]) - move) <= off then return code end
    if not self.ices then
        self.ices = {}
        for _, c in ipairs(SAI.DATA.levels[L.id].vals) do
            if c < SMALL and L.kind_t[c + 1] == SAI.KIND_SLIDE then self.ices[#self.ices + 1] = c end
        end
    end
    local near, gap = code, off
    for _, c in ipairs(self.ices) do
        local g = abs(abs(L.move_t[c + 1]) - move)
        if g <= gap then near, gap = c, g end
    end
    return near
end

function P_:step(t, hero, partner)
    tr("step: learn")
    if self.learn and self.L and hero.level == self.level then self:learn(t, hero) end
    self.idle = not hero.alive          -- (nothing to do: the background work goes faster; set below too)
    if not hero.alive then
        self.was_alive = false
        return nil
    end
    if not self.was_alive then
        -- (revived by a circle: MEC holds the hero 1.4 s and protects it 0.6 s more (its isCoopInvul); revived at the
        -- level's start (race, -ne): neither. Taken for protected, the AI walked onto the ice at once and died there, again
        -- and again: Penguin 6 and 11 in race mode, 17 and 19 deaths in 40 s (2026-12-21))
        self.revived_at = hero.guarded ~= false and t or nil
        self.was_alive = true
        if P_.FRESH_REVIVAL and self.planner then
            -- (what was planned before the death is worth nothing where it is revived: a first plan, as at a level's start)
            local pl = self.planner
            pl.rp, pl.rp_next, pl.rp_out, pl.search, pl.danger = nil, nil, nil, nil, nil
        end
    end
    if hero.level ~= self.level then
        if not self:enter_level(hero.level, t) then return nil end
    end
    local L, pl = self.L, self.planner
    -- the hold at the start of the level: from the first state on it, followed while the hero stays still
    if self.lock_level ~= hero.level then
        self.lock_level = hero.level
        if not hero.sliding then
            self.lock_until = t + LEVEL_LOCK
            self.lock_ref = {t, hero.x, hero.y, hero.facing}
            self.walk_ref, self.blocked = nil, {}
        end
    elseif self.lock_ref then
        local r = self.lock_ref
        local df = ((hero.facing - r[4] + 180.0) % 360.0) - 180.0
        local still = not hero.sliding and sqrt((hero.x - r[2]) * (hero.x - r[2]) + (hero.y - r[3]) * (hero.y - r[3])) < 1.0 and abs(df) < 0.5
        if not still or t > r[1] + LEVEL_LOCK_MAX then
            self.lock_ref = nil
        elseif self.lock_until and t > self.lock_until - 0.1 then
            self.lock_until = t + 0.15
        end
    end
    -- the directions a walking hero could not take
    self.blocked = self.blocked or {}
    local cmd = self.last_cmd
    if (self.lock_until and t < self.lock_until + 0.3) or hero.sliding or cmd == nil or cmd == "stop" then
        self.walk_ref = nil
    else
        local ref = self.walk_ref
        if ref == nil or sqrt((hero.x - ref[2]) * (hero.x - ref[2]) + (hero.y - ref[3]) * (hero.y - ref[3])) > BLOCKED_MOVE then
            self.walk_ref = {t, hero.x, hero.y}
        elseif t - ref[1] >= BLOCKED_AFTER then
            local d = floor(cmd / 22.5 + 0.5) % 16
            for _, k in ipairs({d - 1, d, d + 1}) do self.blocked[k % 16] = t + BLOCKED_FOR end
            self.walk_ref = {t, hero.x, hero.y}
        end
    end
    local forbid = nil
    for k, u in pairs(self.blocked) do
        if u <= t then self.blocked[k] = nil elseif not hero.sliding then forbid = forbid or {} forbid[k] = true end
    end
    pl.forbid = forbid
    -- a slide speed / rotation forced on this hero by a command of MEC (-se, -ss): every ice at that speed (its sign kept:
    -- backward ice) and rotation (fast_planner._tables_for; Fullskill Renewal with -se 1: 800 on ice of 525)
    local ek = tostring(hero.speed_cmd) .. "|" .. tostring(hero.rotation_cmd)
    if hero.speed_cmd == nil and hero.rotation_cmd == nil then
        pl.move_t, pl.turn_t = nil, nil
    elseif pl.edit_key ~= ek then
        local move, turn = {}, {}
        for c = 1, 256 do
            local m, r = L.move_t[c], L.turn_t[c]
            if L.kind_t[c] == SAI.KIND_SLIDE then
                if hero.speed_cmd then m = (m < 0.0 and -1.0 or 1.0) * hero.speed_cmd * SAI.SLIDE_PERIOD end
                if hero.rotation_cmd and r > 0.0 then r = hero.rotation_cmd * SAI.SLIDE_PERIOD * 360.0 end
            end
            move[c], turn[c] = m, r
        end
        pl.move_t, pl.turn_t = move, turn
    end
    pl.edit_key = ek
    -- a level with monsters to bring down (meteors, goals.lua): the mission of this AI (piloter._meteor_team, _support)
    tr("step: mission")
    local mission, m_goal, m_fld = false, nil, nil
    local gl = self.goals
    local w = hero.world or {}
    if gl and gl.active then
        local alive = w.blockers_alive or {}
        -- (a monster fallen: out of the patrols; back when the level starts again: LevelBrain.blocker_dead / revived)
        local aset = {}
        for _, b in ipairs(alive) do aset[b] = true end
        for _, b in ipairs(gl.blockers) do
            local k = L.index[b.id]
            local s = k and self.tracker and self.tracker.m[k]
            if s then
                if not aset[b.id] and not s.ignored then
                    self.tracker:ignore(k)
                    s.by_meteor = true
                elseif aset[b.id] and s.by_meteor then
                    s.dead, s.ignored, s.by_meteor, s.stops = nil, nil, nil, nil
                end
            end
        end
        gl:set_present(w.meteors_present)
        gl:carry(w.team and #w.team > 1 and w.team or {{self.index, hero.x, hero.y, hero.has_meteor, true, true}})
        if not SAI.ASYNC then gl:work(1e9) end       -- (the bench: the background work at each decision)
        -- (the throw: the wait for its impact (support.lua) ends as soon as one of the monsters alive then has fallen)
        if self.had_meteor and not hero.has_meteor then self.thrown_t, self.thrown_at = t, alive end
        if self.thrown_t then
            for _, b in ipairs(self.thrown_at) do
                if not aset[b] then self.thrown_t = nil end
            end
        end
        self.had_meteor = hero.has_meteor
        if #alive > 0 then
            mission = true
            -- (alone on the level, no teammate: no sharing, as the Python pilot plays alone; nor in a race)
            local team = false
            if w.team and #w.team > 1 and not (hero.ctx and hero.ctx.mode == "versus") then
                team = self:meteor_team(t, hero, gl, alive, w.team)
            else
                self.goal_state.job = nil
            end
            self.goal_state.flying = hero.sliding and (hero.fly or 0.0) >= 1.0
            m_goal, m_fld = gl:choose(hero.has_meteor, alive, hero.x, hero.y, team, self.goal_state, self.index)
            self.m_goal = m_goal
        end
    end
    -- the switches (switches.lua): touched by the heroes, what the game says, the blocks off for the planner; the goal
    -- "touch the switch" / "pass" when the blocks close the way (LevelBrain.load_state)
    local sws = self.switches
    local sw_goal = nil
    self.sw_off, self.sw_poff = nil, nil
    if sws then
        local pos = {{hero.x, hero.y}}
        for _, h in ipairs(w.team or {}) do
            if h[6] and h[1] ~= self.index then pos[#pos + 1] = {h[2], h[3]} end
        end
        sws:watch(pos, t)
        if w.gone then sws:sync(w.gone, w.disabled or {}, t) end
        self.sw_off, self.sw_poff = sws:off_blocks(t)
        local goal = mission and m_goal or SAI.GOAL_END
        if goal == SAI.GOAL_END or goal == SAI.GOAL_METEOR then
            local sw = sws:choose(hero.x, hero.y, t)
            if sw and (goal == SAI.GOAL_END or sw[1] == SAI.GOAL_SWITCH) then sw_goal = sw end
        elseif goal == SAI.GOAL_THROW and m_fld then
            sw_goal = sws:choose(hero.x, hero.y, t, m_fld)          -- (a block stands where the meteor is thrown from)
        end
    end
    self.sw_name = sw_goal and sw_goal[1] or nil
    -- the goal of the level (the brain's: a switch, the mission, the course), and the last steps into a throw range
    local brain_goal, brain_next = L.goal, "survive"
    local stepping = false
    if sw_goal then
        brain_goal, brain_next = sw_goal[2], nil
    elseif mission and m_fld then
        brain_goal, brain_next = m_fld, nil
        if not hero.sliding and m_goal == SAI.GOAL_THROW and hero.has_meteor
                and SAI.dist_here(m_fld, hero.x, hero.y) <= ZONE_SLACK then
            -- in a cell of the throw zone but maybe not in range: the last steps to a point in range
            local alive = w.blockers_alive or {}
            local bb, bd = nil, huge
            for _, b in ipairs(gl.blockers) do
                for _, a in ipairs(alive) do
                    if a == b.id then
                        local d = sqrt((b.x - hero.x) * (b.x - hero.x) + (b.y - hero.y) * (b.y - hero.y))
                        if d < bd then bb, bd = b, d end
                    end
                end
            end
            if bb and bd > SAI.THROW_RANGE - 12.0 then
                local sp = gl:standing_point(bb.id, hero.x, hero.y)
                if sp then
                    brain_goal = {dist = m_fld.dist, pdir = m_fld.pdir, dw = m_fld.dw, dh = m_fld.dh, gox = m_fld.gox,
                                  goy = m_fld.goy, cell = m_fld.cell,
                                  endr = {sp[1] - 8.0, sp[2] - 8.0, sp[1] + 8.0, sp[2] + 8.0}}
                    stepping = true
                end
            end
        end
    end
    -- a level without a finish (goals.LOOPS): its targets in turn, the next one given to the planner
    if L.loop then
        self.loop_pos = self.loop_pos or {1, 0}
        local lp = self.loop_pos
        local e = L.loop[lp[1]].field.endr
        if hero.x >= e[1] and hero.x <= e[3] and hero.y >= e[2] and hero.y <= e[4] then
            lp[1] = lp[1] % #L.loop + 1
            if lp[1] == 1 then lp[2] = lp[2] + 1 end
        end
        if brain_goal == L.goal then
            brain_goal, brain_next = L.loop[lp[1]].field, L.loop[lp[1] % #L.loop + 1].field
        end
    end
    -- the triggers of the map's script (support.lua): the terrain before them until a hero enters their region; the
    -- goal "enter the trigger region" while the course needs one (LevelBrain.load_state: instead of the finish)
    self.lead_goal = nil
    if L.scripted then
        local pos = {{hero.x, hero.y}}
        for _, h in ipairs((hero.ctx and hero.ctx.team) or {}) do
            if h[6] and h[7] == hero.level then pos[#pos + 1] = {h[2], h[3]} end
        end
        local tf = self:sync_scripted(pos)
        if tf and brain_goal == L.goal then
            brain_goal, brain_next = tf, nil
            self.lead_goal = tf
        end
    end
    -- the gates (extras.lua): one that the course needs is closed, the goal is to enter what opens it (LevelBrain.load_state)
    local gates = self.world and self.world.gates
    if gates then
        local goal = sw_goal and sw_goal[1] or mission and m_goal or SAI.GOAL_END
        local asked, kept, gf, gq = goal .. "|" .. gates:signature(), self.gate_kept, nil, nil
        local want = gates:wanted(SAI.dist_here(L.goal, hero.x, hero.y))
        local to_make = true
        gates:prepare(hero.x, hero.y)
        if kept and kept[1] == asked and gates.fields[kept[3]] and gates.fields[kept[3]].field == kept[2]
                and gates:usable(kept[3], hero.x, hero.y) then
            -- (the way chosen is kept until a gate changes: chosen again from every place, the AI went back and forth)
            gf, gq = kept[2], kept[3]
            gates.fields[gq].asked = gates.asks + 1
        elseif goal == SAI.GOAL_END or goal == SAI.GOAL_SWITCH and #want > 0 and sws:place(brain_goal) < gates.wanted_at then
            if #want > 0 then gf, gq, to_make = gates:field(want, hero.x, hero.y) end      -- (a switch beyond a closed gate: the gate first)
        elseif goal == SAI.GOAL_METEOR or goal == SAI.GOAL_THROW then
            local on = gates:openers(gates:on_the_way(brain_goal, hero.x, hero.y))
            if #on > 0 then gf, gq, to_make = gates:field(on, hero.x, hero.y) end
        end
        if not gf and not to_make then
            -- (what opens the gate is itself behind other gates: any of those that can be opened from here)
            gf, gq = gates:field(gates:openers(gates:shut()), hero.x, hero.y)
        end
        self.gate_kept = gf and {asked, gf, gq} or nil
        if gf then
            brain_goal, brain_next = gf, nil
            self.lead_goal = gf
        end
    end
    -- what the AI does for its team (support.lua: piloter._support)
    local ctx = hero.ctx
    if not ctx then
        -- (no context given: the player as the only teammate, co-op)
        ctx = {mode = partner and "coop" or nil, team = {}}
        if partner then
            ctx.team[1] = {0, partner.x, partner.y, partner.facing or 0.0, partner.sliding or false, partner.alive,
                           partner.level, partner.has_meteor or false, false}
        end
        ctx.team[#ctx.team + 1] = {self.index or 1, hero.x, hero.y, hero.facing, hero.sliding, true, hero.level,
                                   hero.has_meteor or false, true}
    end
    tr("step: support")
    local sup = self:support(t, hero, ctx, mission and {goal = m_goal, fld = m_fld, stepping = stepping} or nil)
    pl.stay_bonus = 0.0
    pl.pace = nil
    self.support_name = type(sup) == "table" and sup[1] or sup
    -- (waiting for a teammate (standing, or going to and fro), holding: idle for the background work)
    if sup == "hold" or sup == "stay" or (type(sup) == "table" and tostring(sup[1]):sub(1, 7) == "waiting") then
        self.idle = true
    end
    if sup == "hold" then
        if not hero.sliding then
            self.last_cmd = "stop"
            return "stop"
        end
        sup = nil
    end
    if sup == "stay" then
        pl.stay_bonus = 5e5
        sup = nil
    end
    if type(sup) == "table" then
        local g = sup[2]
        if self.rescue_key then
            -- a new body: the rescue gate is up for RESCUE_GATE_TIME, or until the AI is RESCUE_GATE_AWAY further away
            local d = SAI.dist_here(g, hero.x, hero.y)
            if self.gate_key ~= self.rescue_key then
                self.gate_key, self.gate_d0 = self.rescue_key, d
                pl.gate_until = t + RESCUE_GATE_TIME
            elseif pl.gate_until and d > self.gate_d0 + RESCUE_GATE_AWAY then
                pl.gate_until = nil
            end
        end
        -- (an imposed goal: once reached, the plan goes on towards the level's goal)
        pl:set_goal(g, brain_goal)
        pl.to_throw = false
    else
        pl:set_goal(brain_goal, brain_next)
        pl.to_throw = mission and m_goal == SAI.GOAL_THROW and (brain_goal == m_fld or stepping) or false      -- (planner.lua: evaluate)
        -- the leash: a pace on ice (a share of the distance at full speed over the horizon)
        if self.pace_frac and hero.sliding and pl.stay_bonus == 0.0 then
            local code0 = self.ice_code or L.code_unpadded(floor((hero.x - L.ox) / L.res + 0.5), floor((hero.y - L.oy) / L.res + 0.5)) or CODE_KILL
            local speed = 0.0
            if code0 ~= CODE_KILL then speed = (pl.move_t or L.move_t)[code0 + 1] / SAI.SLIDE_PERIOD end
            pl.pace = max(self.pace_frac, PACE_MIN) * pl.H * pl.step_time * abs(speed)
        end
    end
    -- the ground that burns in waves: the pace that does not run into the wave ahead
    local fire = L.lava and self.world and self.world.extras and self.world.extras.fire
    pl.fire_lit = fire and fire.lit or nil
    if fire and hero.sliding then
        local slow = SAI.fire_pace(pl.goal.reach, hero.x, hero.y, t - fire.lit)
        if slow < 1.0 then
            local code0 = self.ice_code or L.code_unpadded(floor((hero.x - L.ox) / L.res + 0.5), floor((hero.y - L.oy) / L.res + 0.5)) or CODE_KILL
            local speed = code0 ~= CODE_KILL and (pl.move_t or L.move_t)[code0 + 1] / SAI.SLIDE_PERIOD or 0.0
            slow = slow * pl.H * pl.step_time * abs(speed)
            pl.pace = pl.pace and min(pl.pace, slow) or slow
        end
    end
    -- a walking hero standing on deadly ground: walk out, the nearest way (piloter: escape_angle)
    if not hero.sliding then
        local esc = self:escape_angle(hero.x, hero.y)
        if esc then
            local a = SAI.rint(esc / (360.0 / pl.nd)) % pl.nd
            self.last_dir = a
            self.last_cmd = a * 360.0 / pl.nd
            return self.last_cmd
        end
    end
    -- the heroes this AI keeps its distance from on the ice
    do
        local code0 = L.code_unpadded(floor((hero.x - L.ox) / L.res + 0.5), floor((hero.y - L.oy) / L.res + 0.5)) or CODE_KILL
        local speed = code0 ~= CODE_KILL and abs((pl.move_t or L.move_t)[code0 + 1] / SAI.SLIDE_PERIOD) or 0.0
        pl.mates = self:others_nearby(hero, ctx.team or {}, speed)
    end
    -- the state for the planner
    local code = L.code_unpadded(floor((hero.x - L.ox) / L.res + 0.5), floor((hero.y - L.oy) / L.res + 0.5)) or CODE_KILL
    -- (in the air the game does not look at the ground: the hero keeps the speed and the turn rate of the ice it took off from; read
    -- under it, the landing was expected up to a third too far over faster ice, Doodad Slide level 4)
    if hero.sliding and (hero.fly or 0.0) >= 1.0 then
        self.ice_code = self:ice_in_flight(hero, t)
        code = self.ice_code or code
    else
        self.air_seen = nil
        self.ice_code = hero.sliding and code ~= CODE_KILL and L.kind_t[code + 1] == SAI.KIND_SLIDE and code or nil
    end
    local slide_move, max_turn, inertia, walk_speed = 0.0, 0.0, 0.0, 0.0
    if code ~= CODE_KILL then
        slide_move, max_turn = (pl.move_t or L.move_t)[code + 1], (pl.turn_t or L.turn_t)[code + 1]
        inertia, walk_speed = L.inertia_t[code + 1], L.walk_t[code + 1]
    end
    local prev = self.prev_hero
    self.prev_hero = {t = t, x = hero.x, y = hero.y, alive = hero.alive, level = hero.level}
    if prev and prev.level ~= hero.level then prev = nil end
    if prev and prev.alive and sqrt((hero.x - prev.x) * (hero.x - prev.x) + (hero.y - prev.y) * (hero.y - prev.y)) > 400.0 then
        pl:reset()                  -- (moved by the game: the plan in progress was for the old place; HeroPilot.feedback)
    end
    -- carried by a portal: MEC holds the hero on the landing freezeDuration s, then 0.5 s before a portal takes it again
    local po = L.portals
    if po and prev and prev.alive and sqrt((hero.x - prev.x) * (hero.x - prev.x) + (hero.y - prev.y) * (hero.y - prev.y)) > 150.0 then
        for q = 1, po.n do
            local dx, dy = po.bx[q], po.by[q]
            local rows = L.pmovers and L.pmovers.rows
            if rows and self.tracker.portal_phase then
                for _, r in ipairs(rows) do
                    local ph = self.tracker.portal_phase[r[8]]
                    if r[1] + 1 == q and r[2] == 1 and ph then dx, dy = SAI.portal_mover_at(r, t, ph) end
                end
            end
            if sqrt((hero.x - dx) * (hero.x - dx) + (hero.y - dy) * (hero.y - dy)) < 40.0 and po.frz[q] > 0.0 then
                self.portal_freeze_end = t - 0.03 + po.frz[q]
                break
            end
        end
    end
    -- backward ice: the game turned the hero half a turn when it came onto it (or off it); for SWITCH_HOLD an order asking
    -- for the half turn back is ignored (piloter.load_state's _switch_t)
    local rev = hero.sliding and code ~= CODE_KILL and L.kind_t[code + 1] == SAI.KIND_SLIDE and L.move_t[code + 1] < 0.0
    local rs = self.rev_seen
    if rs and hero.sliding and rev ~= rs[2] and t - rs[1] > 0.0 and t - rs[1] < 0.5 then
        self.switch_t = 0.5 * (rs[1] + t)
    end
    self.rev_seen = {t, rev}
    -- jump pads: MEC touches a pad again only 1 s after the last contact (load_state's _pad_touch)
    local pads, pad_free = L.pads, nil
    if pads then
        local px, py = pads.x, pads.y
        local now = self.world and self.world:pad_track({t})
        if now then
            px, py = {}, {}
            for q = 1, pads.n do
                px[q] = now[q] and now[q][1][1] or pads.x[q]
                py[q] = now[q] and now[q][2][1] or pads.y[q]
            end
        end
        self.pad_touch = self.pad_touch or {}
        local low = (hero.fly or 0.0) < 100.0
        if prev and prev.alive and low and t - prev.t > 0.0 and t - prev.t < 0.3 then
            local fx, fy = prev.x, prev.y
            local sx, sy = hero.x - fx, hero.y - fy
            local l2 = sx * sx + sy * sy
            for q = 1, pads.n do
                local r = 0.0
                if l2 > 0 then r = min(max(((px[q] - fx) * sx + (py[q] - fy) * sy) / l2, 0.0), 1.0) end
                local hx, hy = fx + r * sx - px[q], fy + r * sy - py[q]
                if sqrt(hx * hx + hy * hy) <= pads.r[q] and t - (self.pad_touch[q] or -1e18) >= 1.0 then
                    self.pad_touch[q] = prev.t + (t - prev.t) * r
                end
            end
        end
        pad_free = {}
        for q = 1, pads.n do pad_free[q] = (self.pad_touch[q] or -1e18) + 1.0 end
    end
    -- the lane carrying the hero (static slide): told by the start of its entry
    local ss, ss_align = -1, false
    local sl = L.slides
    if sl and hero.sliding and hero.ss_x and hero.ss_x > -99998.0 then
        local k = sl.find[floor(hero.ss_x + 0.5) .. "," .. floor(hero.ss_y + 0.5)]
        if k then
            ss = k
            slide_move = sl.mv[k + 1]
            local da = ((sl.ang[k + 1] - hero.facing + 180.0) % 360.0) - 180.0
            ss_align = sl.cta[k + 1] > 0.0 and hero.remaining ~= 0.0 and abs(da) > 0.5
        end
    end
    -- flight (relief, jump pads): the hero's state of MEC's slide (Slide.ts); an older map: on the ground, the slope
    -- estimated in the hero's direction
    local fly, speed_z, last_z, old_dz = 0.0, 0.0, 0.0, 0.0
    if L.relief then
        if hero.fly ~= nil then
            fly, speed_z, last_z, old_dz = hero.fly, hero.speed_z, hero.last_z, hero.old_dz
        else
            local a = hero.facing * math.pi / 180.0
            local back = 2.0 * slide_move
            last_z = SAI.z_here(L.relief, hero.x, hero.y)
            old_dz = last_z - SAI.z_here(L.relief, hero.x - back * SAI.cos(a), hero.y - back * SAI.sin(a))
        end
    end
    local freeze, invul = 0.0, 0.0
    if self.revived_at then
        freeze = max(0.0, self.revived_at + REVIVE_FREEZE - t)
        invul = max(0.0, self.revived_at + REVIVE_FREEZE + REVIVE_INVUL_EXTRA - t)
    end
    local pcool = 0.0
    if self.portal_freeze_end then
        freeze = max(freeze, self.portal_freeze_end - t)
        pcool = max(0.0, self.portal_freeze_end + 0.5 - t)
    end
    if self.lock_until and self.lock_until > t and not hero.sliding then
        freeze = max(freeze, self.lock_until - t)      -- (held by the game: the plans do not move before the hold ends)
    end
    -- entered: a region of the map's script that teleports a while after (LevelBrain._pending)
    if L.ways then
        local now = {}
        for k, r in ipairs(L.ways) do
            if r[1] <= hero.x and hero.x < r[3] and r[2] <= hero.y and hero.y < r[4] then
                now[k] = true
                if r[7] > 0.0 and not (self.ways_in and self.ways_in[k]) then self.pend = {t + r[7], r[5], r[6]} end
            end
        end
        self.ways_in = now
        if self.pend and self.pend[1] <= t then self.pend = nil end
    end
    local pend = self.pend
    tr("step: env")
    local env = {x = hero.x, y = hero.y, facing = hero.facing, remaining = hero.remaining, turn_rate = hero.turn_rate,
                 sliding = hero.sliding, walk_angle = (not hero.sliding and hero.walk_angle) or (0 / 0),
                 slide_move = slide_move, max_turn = max_turn, inertia = inertia, walk_speed = walk_speed,
                 t = t, next_check = t + 0.02, check_x = hero.x, check_y = hero.y,
                 best_dist = SAI.dist_here(pl.goal, hero.x, hero.y), walk_wait = 0.0, freeze = freeze, invul = invul,
                 switch_left = max((self.switch_t or -1e9) + 0.5 - t, 0.0), patrols = self.tracker:patrols(),
                 fly = fly, speed_z = speed_z, last_z = last_z, old_dz = old_dz, zpair = 0, ss = ss, ss_align = ss_align,
                 pcool = pcool, pad_free = pad_free, portal_phase = self.tracker.portal_phase,
                 switched_off = self.sw_off, portals_off = self.sw_poff,
                 pend_t = pend and pend[1] - t, pend_x = pend and pend[2], pend_y = pend and pend[3]}
    self.last_env = env                 -- (the bench compares it with the Python pilot's)
    local w = self.world
    if w then
        tr("step: world lin")
        env.lin = w:lin(t, hero.x, hero.y)
        if L.pads and L.pads.ids and w.circles then env.pad_track = function(times) return w:pad_track(times) end end
    end
    -- -ai skill (piloter._ability): weak at the start of each level, better the longer it stays on it; slow hands (a
    -- decision every `every` steps), short sight, loose aim
    local ability = 1.0
    local sk = P_.SKILL_START[hero.skill or ctx.skill or 5] or 1.0
    if sk < 1.0 then
        if self.skill_level ~= hero.level then self.skill_level, self.skill_t0 = hero.level, t end
        local vmax = max(L.vmax or 0.0, 200.0)
        local par = (L.path_length and L.path_length < huge) and max(SKILL_PAR_MIN, L.path_length / vmax) or 60.0
        local r = (t - self.skill_t0 - P_.SKILL_HOLD * par) / ((P_.SKILL_FULL - P_.SKILL_HOLD) * par)
        ability = sk + (1.0 - sk) * min(max(r, 0.0), 1.0)
    end
    pl.skill_tol = SKILL_TOL_WEAK * (1.0 - ability)
    pl.foresight = ability < 1.0 and SAI.rint(SKILL_SIGHT_WEAK + (pl.H - SKILL_SIGHT_WEAK) * ability) or nil
    if ability < 1.0 then
        if (self.skip_left or 0) > 0 then
            self.skip_left = self.skip_left - 1
            return nil                          -- (slow hands: the command in force goes on)
        end
        local every = floor(1.0 + (SKILL_EVERY_WEAK - 1) * (1.0 - ability) * math.sqrt(1.0 - ability) + SAI.rand())
        self.skip_left = every - 1
        pl.hold_first = every
    else
        pl.hold_first = 1
    end
    -- dare (piloter._dare): no progress for DARE_AFTER s on ice, playing normally: smaller margins for a while (near a
    -- ring of monsters: the exact sizes and timing)
    tr("step: dare")
    if not SAI.NO_DARE then self:dare(t, hero, pl, brain_goal, type(sup) ~= "table" and pl.stay_bonus == 0.0) end
    local a
    if SAI.ASYNC then
        tr("step: planner")
        pl.tracker = self.tracker
        a = pl:act_async(env, self.last_dir)
        if pl.last_kind == "lane" or pl.last_kind == "wait (first plan)" then self.idle = true end
        if a == nil then return nil end
    else
        a = pl:act(env, self.last_dir)
    end
    if a == pl.nd then
        self.last_cmd = "stop"
        return "stop"
    end
    self.last_dir = a
    self.last_cmd = a * 360.0 / pl.nd
    return self.last_cmd
end
