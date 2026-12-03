-- slide_ai in the map: the engine. Builds a level's data for the planner (ground and its margins, distance field and
-- direction of the path), follows the monsters (port of slide_ai_v2/slide_ai/live.MonsterTracker for patrols), computes
-- the rescue fields (port of terrain.geodesic_field), and pilots each AI hero: a decision every 0.09 s.
-- Needs kernel.lua, mt.lua, planner.lua and the data of the map (SAI.DATA, data_<map>.lua).

SAI = rawget(_G, "SAI") or {}
local floor, ceil, sqrt, abs, min, max, huge = math.floor, math.ceil, math.sqrt, math.abs, math.min, math.max, math.huge
local function tr(m) if SAI.TRACE and SAI.trace then SAI.trace(m) end end    -- (-sai trace, glue.lua)
local CODE_KILL, SMALL = 255, 253          -- (SMALL: a small deadly blob's cells; 254 is MEC's "no type")
local PAD = 2
local B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+-"
local B64V = {}
for i = 1, 64 do B64V[string.byte(B64, i)] = i - 1 end

-- Long work (a level's data, a rescue field) is done as a job spread over the ticks when run inside a coroutine: every
-- so many units of work it gives the hand back (the same count on every computer: never by the clock); run directly
-- (tests, a level needed at once) it goes straight through.
local yieldable = SAI.yieldable or function() return false end
local function pace(counter, every)
    if counter % every == 0 and yieldable() then coroutine.yield() end
end
SAI.JOB = {rows = 8, values = 4000, pops = 1500, cells = 600}    -- units of work per piece of a job (2026-12-02: rows 24 -> 8,
                                                                  -- cells 2000 -> 600: pieces of 15-18 ms on Penguin 10)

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
        pace(n, SAI.JOB.rows * 8)
        local runs, m = {}, 0
        for letter, len in string.gmatch(rowtext, "([A-Z])([0-9a-z]+)") do
            runs[m + 1], runs[m + 2] = d.vals[string.byte(letter) - 64], tonumber(len, 36)
            m = m + 2
        end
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

-- the padded codes, deadly ground grown by k cells (terrain._any_within: the square of half-side k), the small blobs
-- by min(k, ks) (fast_planner._grown); k = 0: the codes as they are. big, small: the rows' intervals of each kind
function SAI.grown_codes_old(rows, big, small, nx, ny, k, ks)
    local kk = min(k, ks)
    local out = {}
    local padrow = string.rep(KILLCH, nx + 2 * PAD)
    for i = 1, PAD do out[i] = padrow end
    local NONE = {}
    -- (a row costs about 1 + 2k: the rows around it merged; the hand given back after JOB.rows * 3 of it)
    local work, budget = 0, SAI.JOB.rows * 3
    for j = 1, ny do
        work = work + 1 + 2 * k
        if work >= budget then work = 0; pace(0, 1) end
        local kills = NONE
        if k > 0 then
            kills = {}
            local m = 0
            for jj = max(1, j - k), min(ny, j + k) do
                local b = big[jj]
                for i = 1, #b, 2 do
                    kills[m + 1], kills[m + 2] = max(0, b[i] - k), min(nx - 1, b[i + 1] + k)
                    m = m + 2
                end
            end
            for jj = max(1, j - kk), min(ny, j + kk) do
                local sm = small[jj]
                for i = 1, #sm, 2 do
                    kills[m + 1], kills[m + 2] = max(0, sm[i] - kk), min(nx - 1, sm[i + 1] + kk)
                    m = m + 2
                end
            end
            work = work + m // 8                -- (and the intervals merged)
            kills = merge(kills)
        end
        out[PAD + j] = render(rows[j], kills)
    end
    for i = 1, PAD do out[PAD + ny + i] = padrow end
    return table.concat(out)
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
local function window_union(X, ny, k, spend)
    if k == 0 then return X end
    local W = 2 * k + 1
    local g, h = {}, {}
    local s = 1
    while s <= ny do
        local e = min(ny, s + W - 1)
        g[s] = X[s]
        for i = s + 1, e do
            g[i] = union2(g[i - 1], X[i])
            spend(1 + #g[i] // 4)
        end
        h[e] = X[e]
        for i = e - 1, s, -1 do
            h[i] = union2(X[i], h[i + 1])
            spend(1 + #h[i] // 4)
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
            spend(1 + #V[j] // 4)
        end
    end
    return V
end

local function grown_codes(rows, big, small, nx, ny, k, ks)
    if SAI.GROWN_OLD then return SAI.grown_codes_old(rows, big, small, nx, ny, k, ks) end
    local kk = min(k, ks)
    local out = {}
    local padrow = string.rep(KILLCH, nx + 2 * PAD)
    for i = 1, PAD do out[i] = padrow end
    -- (the work counted: a row's intervals widened, the unions; the hand given back after JOB.rows * 3 of it)
    local work, budget = 0, SAI.JOB.rows * 3
    local function spend(n)
        work = work + n
        if work >= budget then work = 0; pace(0, 1) end
    end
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
            spend(1 + (#b + #sm) // 2)
        end
        Vb = window_union(Xb, ny, k, spend)
        Vs = window_union(Xs, ny, kk, spend)
    end
    local NONE = {}
    for j = 1, ny do
        local kills = NONE
        if k > 0 then kills = union2(Vb[j], Vs[j]) end
        out[PAD + j] = render(rows[j], kills)
        spend(2 + nx // 128 + #kills // 4)        -- (a row's string: about nx characters)
    end
    for i = 1, PAD do out[PAD + ny + i] = padrow end
    return table.concat(out)
end

SAI.grown_codes = grown_codes

-- One row of a grown copy (grown_codes for row j only)
local function grown_row(rows, big, small, nx, ny, k, ks, j)
    if k == 0 then return render(rows[j], {}) end
    local kk = min(k, ks)
    local kills, m = {}, 0
    for jj = max(1, j - k), min(ny, j + k) do
        local b = big[jj]
        for i = 1, #b, 2 do
            kills[m + 1], kills[m + 2] = max(0, b[i] - k), min(nx - 1, b[i + 1] + k)
            m = m + 2
        end
    end
    for jj = max(1, j - kk), min(ny, j + kk) do
        local sm = small[jj]
        for i = 1, #sm, 2 do
            kills[m + 1], kills[m + 2] = max(0, sm[i] - kk), min(nx - 1, sm[i + 1] + kk)
            m = m + 2
        end
    end
    return render(rows[j], merge(kills))
end

-- Repaints cells of a level already built: changes {{i, j, code}} (0-based raster cells; 255: deadly): its rows, their
-- intervals, the rows of every grown copy they reach, the grid cells one can stand on there
-- (fast_planner.paint_kill_disc, refresh_padded_window)
function SAI.repaint(L, changes)
    if #changes == 0 then return end
    local nx, ny, ks, cw = L.nx, L.ny, L.ks, L.cw
    local byrow = {}
    local j0, j1 = huge, -huge
    for _, c in ipairs(changes) do
        local j = c[2] + 1
        byrow[j] = byrow[j] or {}
        byrow[j][c[1]] = c[3]
        if j < j0 then j0 = j end
        if j > j1 then j1 = j end
    end
    local nrow = 0
    for j, cells in pairs(byrow) do
        nrow = nrow + 1
        pace(nrow, 8)
        -- the row's codes, changed, run-length again
        local runs = L.rows[j]
        local codes, pos = {}, 0
        for q = 1, #runs, 2 do
            for _ = 1, runs[q + 1] do
                codes[pos] = runs[q]
                pos = pos + 1
            end
        end
        for i, code in pairs(cells) do if i >= 0 and i < nx then codes[i] = code end end
        local out, m = {}, 0
        local cur, len = codes[0], 0
        for i = 0, nx - 1 do
            if codes[i] == cur then len = len + 1 else
                out[m + 1], out[m + 2] = cur, len
                m = m + 2
                cur, len = codes[i], 1
            end
        end
        out[m + 1], out[m + 2] = cur, len
        L.rows[j] = out
        L.kill_rows[j] = intervals(out, CODE_KILL)
        L.small_rows[j] = intervals(out, SMALL)
    end
    -- the grown copies: the rows within their k of the change
    local done = {}
    for name, k in pairs(L.grown_k) do
        local str = L[name]
        if done[str] then
            L[name] = done[str]
        else
            local a, b = max(1, j0 - k), min(ny, j1 + k)
            local parts = {string.sub(str, 1, (PAD + a - 1) * cw)}
            for j = a, b do
                pace(j, 4 + 32 // (1 + k))
                parts[#parts + 1] = grown_row(L.rows, L.kill_rows, L.small_rows, nx, ny, k, ks, j)
            end
            parts[#parts + 1] = string.sub(str, (PAD + b) * cw + 1)
            local new = table.concat(parts)
            done[str] = new
            L[name] = new
        end
    end
    -- the grid cells one can stand on (passable) around the change
    local cell, res = L.cell, L.res
    local ga = max(0, floor(((j0 - 1) * res) / cell) - 1)
    local gb = min(L.gy - 1, floor(((j1 - 1) * res) / cell) + 1)
    for gj = ga, gb do
        local cj = min(max(SAI.rint((L.goy + cell * (gj + 0.5) - L.oy) / res), 0), ny - 1)
        for gi = 0, L.gx - 1 do
            local ci = min(max(SAI.rint((L.gox + cell * (gi + 0.5) - L.ox) / res), 0), nx - 1)
            L.passable[gj * L.gx + gi + 1] = L.code_unpadded(ci, cj) ~= CODE_KILL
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
local function decode_field(text, n)
    -- (export_data.field: 2 characters a difference, "~" + 5 a value, "!!" unreachable; "*" + count unreachable cells,
    -- "#" + count + difference: that many cells with the same difference)
    local out, prev, i, pos = {}, 0, 1, 1
    local function two(p) return B64V[string.byte(text, p)] * 64 + B64V[string.byte(text, p + 1)] end
    local next_pause = SAI.JOB.values
    while i <= n do
        if i >= next_pause then                 -- (by the cells made: a run is many cells)
            next_pause = i + SAI.JOB.values
            pace(0, 1)
        end
        local c = string.sub(text, pos, pos)
        if c == "!" then
            out[i] = huge
            pos = pos + 2
            i = i + 1
        elseif c == "*" then
            local k = two(pos + 1)
            for q = i, i + k - 1 do out[q] = huge end
            i = i + k
            pos = pos + 3
        elseif c == "#" then
            local k, d = two(pos + 1), two(pos + 3) - 2048
            for q = i, i + k - 1 do
                prev = prev + d
                out[q] = prev / 10.0
            end
            i = i + k
            pos = pos + 5
        elseif c == "~" then
            local q = 0
            for k = 1, 5 do q = q * 64 + B64V[string.byte(text, pos + k)] end
            prev = q
            out[i] = q / 10.0
            pos = pos + 6
            i = i + 1
        else
            prev = prev + two(pos) - 2048
            out[i] = prev / 10.0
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
-- via: {[cell id] = landing cell id} of the starts of the links (jumps, lanes, portals): their direction is the link's
function SAI.directions(dist, gx, gy, via)
    local vx, vy = {}, {}
    for j = 0, gy - 1 do
        for i = 0, gx - 1 do
            local id = j * gx + i + 1
            pace(id, SAI.JOB.cells * 4)
            vx[id], vy[id] = 0.0, 0.0
            local d = dist[id]
            if d < huge then
                local best, bx, by = d, 0.0, 0.0
                for s = 1, 8 do
                    local nj, ni = j + SDJ[s], i + SDI[s]
                    if nj >= 0 and nj < gy and ni >= 0 and ni < gx and dist[nj * gx + ni + 1] < best then
                        best = dist[nj * gx + ni + 1]
                        bx, by = SDI[s] / SC[s], SDJ[s] / SC[s]
                    end
                end
                vx[id], vy[id] = bx, by
            end
        end
    end
    local out = {}
    for j = 0, gy - 1 do
        for i = 0, gx - 1 do
            local id = j * gx + i + 1
            pace(id, SAI.JOB.cells)
            out[2 * id - 1], out[2 * id] = 0.0, 0.0
            if dist[id] < huge then
                local sx, sy = 0.0, 0.0
                for dj = -2, 2 do
                    for di = -2, 2 do
                        local jj, ii = (j - dj) % gy, (i - di) % gx
                        sx = sx + vx[jj * gx + ii + 1]
                        sy = sy + vy[jj * gx + ii + 1]
                    end
                end
                local n = sqrt(sx * sx + sy * sy)
                if n > 1e-6 then
                    out[2 * id - 1], out[2 * id] = sx / max(n, 1e-9), sy / max(n, 1e-9)
                end
                local v = via and via[id]
                if v then
                    local vj, vi = (v - 1) // gx, (v - 1) % gx
                    local lx, ly = vi - i, vj - j
                    local ln = sqrt(lx * lx + ly * ly)
                    if ln > 0 then out[2 * id - 1], out[2 * id] = lx / ln, ly / ln end
                end
            end
        end
    end
    return out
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

-- mask (refuges.py): the target cells instead of a rectangle ({[cell id] = true}), and no links
local NEVER_RECT = {1e18, 1e18, -1e18, -1e18}
-- disc {x, y, r} (a body): the target is the ground within r of it (MEC revives within COOP_REVIVE_DIST = 60 of the
-- body); rect then only the region counted as reached (the plans' arrival)
function SAI.rescue_field(L, rect, mask, disc)
    local gx, gy, cell = L.gx, L.gy, L.cell
    local pass = L.passable
    local x0, y0, res, nx, ny = L.ox, L.oy, L.res, L.nx, L.ny
    rect = rect or NEVER_RECT
    local ex0, ey0, ex1, ey1 = rect[1], rect[2], rect[3], rect[4]
    local dist = {}
    for i = 1, gx * gy do
        dist[i] = huge
        pace(i, 16000)
    end
    local h = {}
    for j = 0, gy - 1 do
        pace(j + 1, 8)
        local cy = y0 + cell * (j + 0.5)
        for i = 0, gx - 1 do
            local cx = x0 + cell * (i + 0.5)
            local id = j * gx + i + 1
            if mask then
                if pass[id] and mask[id] then
                    dist[id] = 0.0
                    heap_push(h, 0.0, id)
                end
            elseif disc and pass[id] then
                local dx, dy = cx - disc[1], cy - disc[2]
                local dd = sqrt(dx * dx + dy * dy)
                if dd <= disc[3] + cell then
                    -- (the point of the cell nearest the body, within the disc: some ground there that does not kill)
                    local k = dd > disc[3] and disc[3] / dd or 1.0
                    local px, py = disc[1] + dx * k, disc[2] + dy * k
                    local pi = min(max(SAI.rint((px - x0) / res), 0), nx - 1)
                    local pj = min(max(SAI.rint((py - y0) / res), 0), ny - 1)
                    if L.code_unpadded(pi, pj) ~= CODE_KILL then
                        dist[id] = 0.0
                        heap_push(h, 0.0, id)
                    end
                end
            elseif pass[id] and cx >= ex0 - cell and cx <= ex1 + cell and cy >= ey0 - cell and cy <= ey1 + cell then
                local px, py = min(max(cx, ex0), ex1), min(max(cy, ey0), ey1)
                local pi = min(max(SAI.rint((px - x0) / res), 0), nx - 1)
                local pj = min(max(SAI.rint((py - y0) / res), 0), ny - 1)
                if L.code_unpadded(pi, pj) ~= CODE_KILL then
                    dist[id] = 0.0
                    heap_push(h, 0.0, id)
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
    local pops = 0
    while #h > 0 do
        pops = pops + 1
        pace(pops, SAI.JOB.pops)
        local top = heap_pop(h)
        local d, id = top[1], top[2]
        if d <= dist[id] then
            local j, i = (id - 1) // gx, (id - 1) % gx
            local from = rev and rev[id]
            if from then
                for _, l in ipairs(from) do
                    local nd = d + l[2]
                    if pass[l[1]] and nd < dist[l[1]] then
                        dist[l[1]] = nd
                        via[l[1]] = id
                        heap_push(h, nd, l[1])
                    end
                end
            end
            for _, s in ipairs(steps) do
                local nj, ni = j + s[1], i + s[2]
                if nj >= 0 and nj < gy and ni >= 0 and ni < gx and pass[nj * gx + ni + 1] then
                    local ok = true
                    if s[1] ~= 0 and s[2] ~= 0 then
                        ok = pass[j * gx + ni + 1] and pass[nj * gx + i + 1]
                    end
                    if ok then
                        local nd = d + s[3] * cell
                        local nid = nj * gx + ni + 1
                        if nd < dist[nid] then
                            dist[nid] = nd
                            via[nid] = nil
                            heap_push(h, nd, nid)
                        end
                    end
                end
            end
        end
    end
    return {dist = dist, pdir = SAI.directions(dist, gx, gy, via), dw = gx, dh = gy, gox = L.gox, goy = L.goy, cell = cell,
            endr = rect}
end

-- --------------------------------------------------------------------------------------------------------- a level
local MARGINS = {safe = 8.0, walk = 56.0, narrow = 24.0, wide = 48.0}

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
                 mortars = d.mortars, lane_links = d.lane_links, pdir_fix = d.pdir_fix, goals = d.goals,
                 switches = d.switches, haz = d.haz, hero_radius = d.hero_radius, path_length = d.path_length,
                 scripted = d.scripted, hold_at_end = d.hold_at_end, loop = d.loop}
    src.dist = decode_field(d.dist, d.gx * d.gy)
    for rec in string.gmatch(d.mons, "[^;]+") do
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
    local z, n = {}, 0
    for v in string.gmatch(r.z, "[^,]+") do
        n = n + 1
        z[n] = (tonumber(v, 36) + r.lo) / 4.0
    end
    SAI.RELIEF = {z = z, zw = r.zw, zh = r.zh, ox = r.ox, oy = r.oy, g = r.g, turn_air = r.turn_air}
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
        big[j] = intervals(rows[j], CODE_KILL)
        small[j] = intervals(rows[j], SMALL)
    end
    L.codes = grown_codes(rows, big, small, nx, ny, 0, ks)
    local cache = {[0] = L.codes}
    L.grown_k = {codes = 0}
    for _, name in ipairs({"safe", "narrow", "wide", "walk"}) do     -- (a fixed order: the same work on every computer)
        local k = ceil(MARGINS[name] / res)
        cache[k] = cache[k] or grown_codes(rows, big, small, nx, ny, k, ks)
        L[name] = cache[k]
        L.grown_k[name] = k
    end
    L.rows, L.ks = rows, ks             -- (repainted when needed: SAI.repaint)
    local function code_unpadded(i, j)
        return string.byte(L.codes, (j + PAD) * L.cw + i + PAD + 1)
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
        pace(j + 1, SAI.JOB.rows)
        local cj = min(max(SAI.rint((d.goy + d.cell * (j + 0.5) - d.oy) / res), 0), ny - 1)
        for i = 0, d.gx - 1 do
            local ci = min(max(SAI.rint((d.gox + d.cell * (i + 0.5) - d.ox) / res), 0), nx - 1)
            L.passable[j * d.gx + i + 1] = code_unpadded(ci, cj) ~= CODE_KILL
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
    -- the level's features (lanes, relief, jump pads, portals and their ends carried by monsters: planner.lua)
    L.slides, L.pads, L.portals, L.pmovers, L.relief, L.jumps_only = d.slides, d.pads, d.portals, d.pmovers, d.relief,
        d.jumps_only
    -- the monsters that are not two-point patrols (trackers.lua: SAI.new_world)
    L.loops, L.movers, L.spawners, L.circles, L.dynamic, L.mortars = d.loops, d.movers, d.spawners, d.circles,
        d.dynamic, d.mortars
    L.lane_links = d.lane_links         -- (the rescue fields go through the lanes and portals: rescue_level)
    L.goals = d.goals                   -- (meteors, monsters to bring down: goals.lua)
    -- (their fields with every monster alive, made beforehand (export_data goal_fields_lua): decoded here, in the
    -- level's preparation; goals.lua takes them as made)
    local gf = d.goals and d.goals.fields
    if gf then
        local function one(e)
            local dist = decode_field(e.dist, e.w * e.h)
            local pd = SAI.directions(dist, e.w, e.h)
            local fx = e.pdir_fix or {}
            for q = 0, #fx // 3 - 1 do
                local id = floor(fx[3 * q + 1]) + 1
                pd[2 * id - 1], pd[2 * id] = fx[3 * q + 2], fx[3 * q + 3]
            end
            return {dist = dist, pdir = pd, dw = e.w, dh = e.h, gox = d.gox, goy = d.goy, cell = d.cell,
                    endr = {1e18, 1e18, -1e18, -1e18}}
        end
        L.goal_fields = {throw = {}}
        if gf.meteor then L.goal_fields.meteor = one(gf.meteor) end
        for bid, e in pairs(gf.throw or {}) do L.goal_fields.throw[bid] = one(e) end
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
                for q, c in ipairs(tr.cells) do ch[#ch + 1] = {c % nx, c // nx, tr.before[q]} end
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
        -- (the lane a hero is in is told by the start of its entry: control.lua's laneKey, slides.StaticSlides.find)
        L.slides.find = {}
        for k = 0, L.slides.n - 1 do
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
local T_ = {}
T_.__index = T_

function SAI.new_tracker(L)
    local self = setmetatable({L = L, m = {}, idx = {}, paired = {}, unpaired = {}}, T_)
    for k, m in ipairs(L.mons) do
        local s = {ax = m.ax, ay = m.ay, bx = m.bx, by = m.by, speed = m.speed, pause = m.pause, ka = false, kb = false,
                   static = math.sqrt((m.bx - m.ax) ^ 2 + (m.by - m.ay) ^ 2) < 1e-6, phase = 0.0}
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
            toward_b = math.cos(math.rad(facing) - math.atan(dy, dx)) > 0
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

-- portals.PortalMovers.update: the phase of a patrolling monster that carries a portal's end, from two sightings
function T_:update_movers(t, obs)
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
    for _, o in ipairs(obs) do
        local m = self.L.mons[o[1]]
        local r = m and byid[m.id]
        if r then
            local x1, y1, x2, y2, sp = r[3], r[4], r[5], r[6], r[7]
            local dx, dy = x2 - x1, y2 - y1
            local Ln = sqrt(dx * dx + dy * dy)
            local sv = min(max(((o[2] - x1) * dx + (o[3] - y1) * dy) / (Ln * Ln), 0.0), 1.0)
            local prev = self.mover_seen[m.id]
            self.mover_seen[m.id] = {t, sv}
            if prev and t - prev[1] > 0.0 and t - prev[1] <= 1.0 and abs(sv - prev[2]) >= 1e-4 then
                local T = Ln / sp
                local u = sv > prev[2] and sv * T or 2.0 * T - sv * T
                self.portal_phase[m.id] = (u - t) % (2.0 * T)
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
    if self.L.pmovers then self:update_movers(t, obs) end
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
                local disp = prev and sqrt((x - prev[2]) ^ 2 + (y - prev[3]) ^ 2) or huge
                local toward_b = nil
                if prev and dt > 0 and dt < 0.2 and disp < STILL * max(1.0, dt / 0.03) then
                    -- standing: an end
                    local dA = sqrt((x - s.ax) ^ 2 + (y - s.ay) ^ 2)
                    local dB = sqrt((x - s.bx) ^ 2 + (y - s.by) ^ 2)
                    local side = dA < dB and 0 or 1
                    if side == 0 then s.ax, s.ay, s.ka = x, y, true else s.bx, s.by, s.kb = x, y, true end
                    if not s.stop or s.stop[1] ~= side then
                        local lm = s.last_moving
                        local arrival
                        if lm and t - lm[1] < 0.5 then
                            arrival = lm[1] + sqrt((x - lm[2]) ^ 2 + (y - lm[3]) ^ 2) / max(s.speed, 1e-6)
                            arrival = min(max(arrival, lm[1]), prev[1])
                        else
                            arrival = prev[1]
                        end
                        s.stop = {side, arrival}
                    end
                elseif dt > 0 or prev == nil then
                    local stopped = s.stop
                    -- moving
                    s.last_moving = {t, x, y}
                    local st = s.stop
                    s.stop = nil
                    if st then
                        local ex, ey = (st[1] == 0) and s.ax or s.bx, (st[1] == 0) and s.ay or s.by
                        local left_at = t - sqrt((x - ex) ^ 2 + (y - ey) ^ 2) / max(s.speed, 1e-6)
                        local measured = left_at - st[2]
                        if measured > 0.02 and measured < 0.5 then s.pause = 0.7 * s.pause + 0.3 * measured end
                    elseif prev and dt > 0 and dt <= 0.1 then
                        local far = min(sqrt((x - s.ax) ^ 2 + (y - s.ay) ^ 2), sqrt((x - s.bx) ^ 2 + (y - s.by) ^ 2),
                            sqrt((prev[2] - s.ax) ^ 2 + (prev[3] - s.ay) ^ 2), sqrt((prev[2] - s.bx) ^ 2 + (prev[3] - s.by) ^ 2))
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

-- the patrols for the planner (planner.lua env.patrols): every monster, then the ghosts, each with its reach and height
function T_:patrols()
    local L = self.L
    local p = {n = 0, a = {}, d = {}, travel = {}, pause = {}, cycle = {}, phase = {}, reach = {}, z = {}}
    local function add(ax, ay, dx, dy, travel, pause, cycle, phase, reach, z)
        local n = p.n + 1
        p.n = n
        p.a[2 * n - 1], p.a[2 * n], p.d[2 * n - 1], p.d[2 * n] = ax, ay, dx, dy
        p.travel[n], p.pause[n], p.cycle[n], p.phase[n], p.reach[n], p.z[n] = travel, pause, cycle, phase, reach, z
    end
    for k, s in ipairs(self.m) do
        if not s.travel then apply(s) end
        if s.dead then
            add(1e7, 1e7, 0.0, 0.0, 1e-6, s.pause, 2.0 * (1e-6 + s.pause), 0.0, L.reach[k], L.mon_z[k])
        else
            add(s.ax, s.ay, s.dx, s.dy, s.travel, s.pause, s.cycle, s.phase, L.reach[k], L.mon_z[k])
        end
    end
    p.nreal = p.n                   -- (the ghosts after: planner.lua takes the monsters of a lane among the real ones only)
    for k, s in ipairs(self.m) do
        if s.g and not s.dead then
            add(s.g.ax, s.g.ay, s.g.dx, s.g.dy, s.g.travel, s.pause, s.g.cycle, s.g.phase, L.reach[k], L.mon_z[k])
        end
    end
    return p
end

-- --------------------------------------------------------------------------------------------------------- the pilot
-- One AI hero. step(): its action for the next 0.09 s (an angle in degrees, or "stop"), or nil (nothing to do).
local END_SWITCH = 48.0
-- The leash (slide_ai_v2/slide_ai/profiles.py and piloter.HeroPilot._support): lead = how far ahead of the player the AI
-- is along the course (path units). "ahead" profiles wait above `far` and go on below `go`, slowing down in between;
-- the guardian ("near") waits above `far` and goes on once the player has caught up, slowing down from half of `far`.
-- Waiting: standing on foot, hovering on ice (a pace of 0).
local PROFILES = {
    best = {anchor = "ahead", far = 2000.0, go = 1000.0},
    rusher = {anchor = "ahead", far = 2400.0, go = 1200.0},
    guardian = {anchor = "near", far = 1000.0, go = 0.0},
}
local PACE_MIN, GUARD_PACE_FROM = 0.25, 0.5
local IMPACT_WAIT, ZONE_SLACK, FOLLOW_STICKY = 2.0, 10.0, 1.3   -- piloter.HeroPilot (meteor missions)
-- -ai skill (piloter.SKILL_*): the ability at the start of each level for each skill, the ramp over the level's par time
local SKILL_START = {[5] = 1.0, [4] = 0.88, [3] = 0.77, [2] = 0.57, [1] = 0.18}
local SKILL_HOLD, SKILL_FULL, SKILL_PAR_MIN = 2.0, 6.0, 15.0
local SKILL_SIGHT_WEAK, SKILL_EVERY_WEAK, SKILL_TOL_WEAK = 9, 4, 120.0
local RUSH_SCENARIOS = {{-0.02, 0.0}, {0.02, 0.01}}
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

function SAI.new_pilot()
    return setmetatable({level = nil, last_dir = nil, revived_at = nil, was_alive = true}, P_)
end

-- What the AIs share (one copy, whatever their number): each level's data (SAI.LEVELS: the level of the moment and the
-- next one, prepared in the background), each level's monster tracker and its clock (SAI.TRACKERS, SAI.EPOCHS: the
-- ticks when the level was first entered), the job preparing the next level (SAI.NEXT_JOB).
SAI.LEVELS, SAI.TRACKERS, SAI.EPOCHS, SAI.WORLDS, SAI.GOALS = {}, {}, {}, {}, {}
SAI.SWITCHES = {}

-- (a piece: about 0.25 ms of reference Lua, 1 ms at most, GC aside; Warcraft's Lua about twice that)
-- (a level is some 25 000 pieces since they were made small (2026-12-02): at 1 a tick the next level was never ready, and
-- the AI waited at each level's start (31 s at 8 a tick). The piece counts are fixed: every computer the same)
SAI.URGENT_PIECES = 32           -- pieces a tick of a level an AI waits for (a level reached early): about 8 s
SAI.NEXT_PIECES = 2              -- pieces a tick of the next level while the AI plays: ~0.06 ms a tick (the user: at most
                                 -- 0.1 ms; was 8, 0.3 ms); the rest while it is idle, or on arrival
SAI.NEXT_PIECES_IDLE = 32        -- ... while the AI has nothing to do (dead, waiting, standing, carried by a lane)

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
            local job = SAI.NEXT_JOB
            if not job or job.id ~= id then
                job = {id = id, co = SAI.cocreate(function() return SAI.build_level(id) end)}
                SAI.NEXT_JOB = job
            end
            if job.tick ~= ticks then                   -- (one AI advances it per tick)
                job.tick = ticks
                for _ = 1, SAI.URGENT_PIECES do
                    local ok, res = coroutine.resume(job.co)
                    if not ok then
                        SAI.NEXT_JOB = nil
                        error(res)
                    end
                    if coroutine.status(job.co) == "dead" then
                        SAI.LEVELS[id] = res
                        SAI.NEXT_JOB = nil
                        break
                    end
                end
            end
            L = SAI.LEVELS[id]
            if not L then
                self.waiting_level = (self.waiting_level or 0) + 1
                return false
            end
        end
    end
    -- the levels kept: the ones an AI plays, this one, and the next one
    local keep = {[id] = true, [id + 1] = true}
    for _, other in pairs(SAI.PILOTS or {}) do
        if other ~= self and other.level then keep[other.level], keep[other.level + 1] = true, true end
    end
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
    self.planner = SAI.new_planner(L, SAI.G6H)
    self.rush_set = nil                 -- (a new planner: the rusher's settings set again on it)
    self.planner:set_goal(L.goal, "survive")
    self.last_dir = nil
    return true
end

-- one piece of each job in progress (every tick): the search, the rescue field, the next level's data
local function run_job(job)
    local c0 = SAI.PROFILE_JOBS and os.clock()
    local ok, res = coroutine.resume(job.co)
    if c0 then
        local dt = os.clock() - c0
        SAI.NJ_LIST = SAI.NJ_LIST or {}
        if dt > 0.004 then
            SAI.NJ_LIST[#SAI.NJ_LIST + 1] = {dt, debug.traceback(job.co, "", 0)}
        end
    end
    if not ok then error(res) end
    if coroutine.status(job.co) == "dead" then
        job.done, job.result = true, res
    end
end

-- background: this tick is this AI's turn for the slower jobs (the rescue field, the next level), when there are several
function P_:tick(background)
    local pl = self.planner
    if pl and pl.pre_job then
        -- (the next quick decision, prepared beforehand: it must be ready at the next step; the search waits)
        pl:take_pre()
    elseif pl and pl.quick_job then
        -- (a quick decision in pieces (planner.ASYNC_QUICK): first, its plan is played as soon as it is ready)
        pl:take_quick()
    elseif pl and pl.search then
        pl:resume_search()
    end
    if background == false then return end
    -- the goal fields asked for (goals.lua), made in the background
    if self.goals and SAI.ASYNC then self.goals:work(SAI.GOAL_PIECES or 1) end
    if self.switches and SAI.ASYNC then self.switches:work(SAI.GOAL_PIECES or 1) end
    if self.L and SAI.ASYNC and SAI.field_jobs_work then SAI.field_jobs_work(self.L, SAI.GOAL_PIECES or 1) end
    local rj = self.rescue_job
    if rj and not rj.done then
        run_job(rj)
        if rj.done then
            self.L.rescues = {[rj.key] = rj.result}
        end
    end
    -- the next level, prepared in the background (no wait at its start): one job for all the AIs
    if self.L and SAI.ASYNC then
        local nid = self.level + 1
        if not SAI.LEVELS[nid] and SAI.level_exists(nid) then
            local nj = SAI.NEXT_JOB
            if not nj or nj.id ~= nid then
                nj = {id = nid, co = SAI.cocreate(function() return SAI.build_level(nid) end)}
                SAI.NEXT_JOB = nj
            end
            for _ = 1, (self.idle and SAI.NEXT_PIECES_IDLE or SAI.NEXT_PIECES) do
                run_job(nj)
                if nj.done then break end
            end
            if nj.done then
                SAI.LEVELS[nid] = nj.result
                SAI.NEXT_JOB = nil
            end
        end
    end
end

-- monsters seen now: {k, x, y, facing} of the level's monsters whose unit is alive (world: the game's functions)
function P_:observe(t, world)
    if not self.tracker then return end
    if self.tracker.seen_at == t then return end      -- (the level's tracker is shared: once a moment)
    self.tracker.seen_at = t
    -- (world: {monsters = {{id, x, y, facing}}, spawned = {{handle, x, y, facing}}, impacts = {[id] = time},
    -- impact_order = {ids}}: what the game shows; LevelBrain.observe's order)
    local mons = world.monsters or {}
    self.seen_mons, self.seen_spawned = mons, world.spawned       -- (support.lua's learning: a monster near a death?)
    if self.world then
        mons = self.world:observe(t, mons, world.spawned, world.impacts, world.impact_order)
    end
    local obs = {}
    for _, o in ipairs(mons) do
        local k = self.tracker:index_of(o[1], o[2], o[3])
        if k then obs[#obs + 1] = {k, o[2], o[3], o[4]} end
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
    local jobs = SAI.share_meteor_work(heroes, alive, gl.hits, met, function(b, x, y)
        local f = by_id[b]
        return f and SAI.dist_here(f, x, y) or huge
    end, gl.sticky, function(n) return past_half[n] or false end, spots)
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
            if abs(sqrt((hero.x - c.cx) ^ 2 + (hero.y - c.cy) ^ 2) - c.radius) < DARE_RING_NEAR then ring = true end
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
function P_:step(t, hero, partner)
    tr("step: learn")
    if self.learn and self.L and hero.level == self.level then self:learn(t, hero) end
    self.idle = not hero.alive          -- (nothing to do: the background work goes faster; set below too)
    if not hero.alive then
        self.was_alive = false
        return nil
    end
    if not self.was_alive then
        self.revived_at = t
        self.was_alive = true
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
        local still = not hero.sliding and sqrt((hero.x - r[2]) ^ 2 + (hero.y - r[3]) ^ 2) < 1.0 and abs(df) < 0.5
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
        if ref == nil or sqrt((hero.x - ref[2]) ^ 2 + (hero.y - ref[3]) ^ 2) > BLOCKED_MOVE then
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
                    s.dead, s.ignored, s.by_meteor = nil, nil, nil
                end
            end
        end
        gl:set_present(w.meteors_present)
        if not SAI.ASYNC then gl:work(40) end       -- (the bench: the background work at each decision)
        if self.had_meteor and not hero.has_meteor then self.thrown_t = t end
        self.had_meteor = hero.has_meteor
        if #alive > 0 then
            mission = true
            -- (alone on the level, no teammate: no sharing, as the Python pilot plays alone)
            local team = false
            if w.team and #w.team > 1 then
                team = self:meteor_team(t, hero, gl, alive, w.team)
            else
                self.goal_state.job = nil
            end
            m_goal, m_fld = gl:choose(hero.has_meteor, alive, hero.x, hero.y, team, self.goal_state)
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
                        local d = sqrt((b.x - hero.x) ^ 2 + (b.y - hero.y) ^ 2)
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
    else
        pl:set_goal(brain_goal, brain_next)
        -- the leash: a pace on ice (a share of the distance at full speed over the horizon)
        if self.pace_frac and hero.sliding and pl.stay_bonus == 0.0 then
            local code0 = string.byte(L.codes, (floor((hero.y - L.oy) / L.res + 0.5) + PAD) * L.cw
                + floor((hero.x - L.ox) / L.res + 0.5) + PAD + 1) or CODE_KILL
            local speed = 0.0
            if code0 ~= CODE_KILL then speed = (pl.move_t or L.move_t)[code0 + 1] / SAI.SLIDE_PERIOD end
            pl.pace = max(self.pace_frac, PACE_MIN) * pl.H * pl.step_time * abs(speed)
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
        local code0 = string.byte(L.codes, (floor((hero.y - L.oy) / L.res + 0.5) + PAD) * L.cw
            + floor((hero.x - L.ox) / L.res + 0.5) + PAD + 1) or CODE_KILL
        local speed = code0 ~= CODE_KILL and abs((pl.move_t or L.move_t)[code0 + 1] / SAI.SLIDE_PERIOD) or 0.0
        pl.mates = self:others_nearby(hero, ctx.team or {}, speed)
    end
    -- the state for the planner
    local code = string.byte(L.codes, (floor((hero.y - L.oy) / L.res + 0.5) + PAD) * L.cw
        + floor((hero.x - L.ox) / L.res + 0.5) + PAD + 1) or CODE_KILL
    local slide_move, max_turn, inertia, walk_speed = 0.0, 0.0, 0.0, 0.0
    if code ~= CODE_KILL then
        slide_move, max_turn = (pl.move_t or L.move_t)[code + 1], (pl.turn_t or L.turn_t)[code + 1]
        inertia, walk_speed = L.inertia_t[code + 1], L.walk_t[code + 1]
    end
    local prev = self.prev_hero
    self.prev_hero = {t = t, x = hero.x, y = hero.y, alive = hero.alive, level = hero.level}
    if prev and prev.level ~= hero.level then prev = nil end
    if prev and prev.alive and sqrt((hero.x - prev.x) ^ 2 + (hero.y - prev.y) ^ 2) > 400.0 then
        pl:reset()                  -- (moved by the game: the plan in progress was for the old place; HeroPilot.feedback)
    end
    -- carried by a portal: MEC holds the hero on the landing freezeDuration s, then 0.5 s before a portal takes it again
    local po = L.portals
    if po and prev and prev.alive and sqrt((hero.x - prev.x) ^ 2 + (hero.y - prev.y) ^ 2) > 150.0 then
        for q = 1, po.n do
            local dx, dy = po.bx[q], po.by[q]
            local rows = L.pmovers and L.pmovers.rows
            if rows and self.tracker.portal_phase then
                for _, r in ipairs(rows) do
                    local ph = self.tracker.portal_phase[r[8]]
                    if r[1] + 1 == q and r[2] == 1 and ph then dx, dy = SAI.portal_mover_at(r, t, ph) end
                end
            end
            if sqrt((hero.x - dx) ^ 2 + (hero.y - dy) ^ 2) < 40.0 and po.frz[q] > 0.0 then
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
            old_dz = last_z - SAI.z_here(L.relief, hero.x - back * math.cos(a), hero.y - back * math.sin(a))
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
    tr("step: env")
    local env = {x = hero.x, y = hero.y, facing = hero.facing, remaining = hero.remaining, turn_rate = hero.turn_rate,
                 sliding = hero.sliding, walk_angle = (not hero.sliding and hero.walk_angle) or (0 / 0),
                 slide_move = slide_move, max_turn = max_turn, inertia = inertia, walk_speed = walk_speed,
                 t = t, next_check = t + 0.02, check_x = hero.x, check_y = hero.y,
                 best_dist = SAI.dist_here(pl.goal, hero.x, hero.y), walk_wait = 0.0, freeze = freeze, invul = invul,
                 switch_left = max((self.switch_t or -1e9) + 0.5 - t, 0.0), patrols = self.tracker:patrols(),
                 fly = fly, speed_z = speed_z, last_z = last_z, old_dz = old_dz, zpair = 0, ss = ss, ss_align = ss_align,
                 pcool = pcool, pad_free = pad_free, portal_phase = self.tracker.portal_phase,
                 switched_off = self.sw_off, portals_off = self.sw_poff}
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
    local sk = SKILL_START[ctx.skill or 5] or 1.0
    if sk < 1.0 then
        if self.skill_level ~= hero.level then self.skill_level, self.skill_t0 = hero.level, t end
        local vmax = max(L.vmax or 0.0, 200.0)
        local par = (L.path_length and L.path_length < huge) and max(SKILL_PAR_MIN, L.path_length / vmax) or 60.0
        local r = (t - self.skill_t0 - SKILL_HOLD * par) / ((SKILL_FULL - SKILL_HOLD) * par)
        ability = sk + (1.0 - sk) * min(max(r, 0.0), 1.0)
    end
    pl.skill_tol = SKILL_TOL_WEAK * (1.0 - ability)
    pl.foresight = ability < 1.0 and SAI.rint(SKILL_SIGHT_WEAK + (pl.H - SKILL_SIGHT_WEAK) * ability) or nil
    if ability < 1.0 then
        if (self.skip_left or 0) > 0 then
            self.skip_left = self.skip_left - 1
            return nil                          -- (slow hands: the command in force goes on)
        end
        local every = floor(1.0 + (SKILL_EVERY_WEAK - 1) * (1.0 - ability) ^ 1.5 + SAI.rand())
        self.skip_left = every - 1
        pl.hold_first = every
    else
        pl.hold_first = 1
    end
    -- the rusher's planner: smaller margins around the monsters (versions v18)
    -- (the profile may change during the game, -ai <profile>: the rusher's margins and scenarios set or taken back)
    local rush = hero.profile == "rusher"
    if rush ~= (self.rush_set or false) then
        self.rush_set = rush
        if rush then
            pl.margin, pl.scenarios = 2.0, RUSH_SCENARIOS
        else
            pl.margin, pl.scenarios = pl.cfg.monster_margin, nil
        end
    end
    -- dare (piloter._dare): no progress for DARE_AFTER s on ice, playing normally: smaller margins for a while (near a
    -- ring of monsters: the exact sizes and timing)
    tr("step: dare")
    if not SAI.NO_DARE then self:dare(t, hero, pl, brain_goal, type(sup) ~= "table" and pl.stay_bonus == 0.0) end
    local a
    if SAI.ASYNC then
        tr("step: planner")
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
