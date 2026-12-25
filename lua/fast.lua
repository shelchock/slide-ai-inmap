-- slide_ai in the map: the fast kernel (2026-12-21), used by planner.lua's run. The same simulation as kernel.lua (the port
-- of the Python kernel, kept as the reference: tools/kernel_check.lua compares the two), made to cost less at once:
--  * each plan's way is simulated once for all the monsters' timings (scenarios) and margins of a decision: they change
--    nothing to the hero's movement, only when the plan dies (up to 4 runs of the same plans before);
--  * the monsters: only those that may touch the hero where it is (cells of CELL units, blocks of 4 contact checks: lists
--    made when a plan first goes there, shared by all the plans of a state) instead of every monster within reach of the
--    whole horizon at every check. No table of the monsters any more (mt.lua);
--  * the constants of the turns, the course's direction of a cell: kept.
SAI = rawget(_G, "SAI") or {}

local floor, sqrt, abs, atan, huge = math.floor, math.sqrt, math.abs, SAI.atan, math.huge
local TC, TS, TK, TSTEP = SAI.TRIG_COS, SAI.TRIG_SIN, 4096 / 360.0, 2.0 * 3.14159265358979323846 / 4096      -- (kernel.lua)
local min, max = math.min, math.max
local byte = string.byte
local SLIDE_PERIOD, CHECK_PERIOD, REL, CODE_KILL, KIND_SLIDE = SAI.SLIDE_PERIOD, SAI.CHECK_PERIOD, SAI.REL, SAI.CODE_KILL,
    SAI.KIND_SLIDE
local ACC, BRK = 15.0, 50.0
local MAX_ORDER_TURN, SWITCH_HALF_TURN, SWITCH_HOLD, KEEP_ON_ANGLE = 165.0, 165.0, 0.5, 45.0
local WALK_FACE_RATE, WALK_FACE_K, WALK_FACE_RAMP = 330.0, 8.0, 0.08
local CONTACT_HEIGHT = 100.0
local SURVIVE_STEPS = 4
local PACE_BACK, PACE_BACK_FREE = 3.0, 40.0
local DEG = math.pi / 180.0
local PAD_REPEAT, PORTAL_START_GRACE = 1.0, 0.45
local TILE = 128.0
local CELL, CELL_HALF = 128.0, 90.6             -- (a cell of the monsters' lists; half its diagonal)
local AWAY = 1e9                                -- (where a straight-line monster is put when it is not there)
local z_at = SAI.z_at
-- past that many contact checks of a plan (0.6 s), the monsters are looked at every second one only, over the hero's way
-- since the last: the far part of the horizon, played seldom and planned again. It costs less, and the AI dies less:
-- Troll, 64 games each, 26 deaths with it, 44 and 42 without (2026-12-21); nil: at every check
SAI.THIN_FROM = 30

-- (the work done, in units of about the same time each (reference Lua: ~0.25 us): SAI.fwork())
local FW = 0
function SAI.fwork() return FW end
-- (FW when this tick's piece of a search began: the pieces of all its runs count together. Each run counted from its own
-- start: a tick that ended one and began another did up to twice the work asked)
local PIECE = 0
function SAI.begin_piece() PIECE = FW end

-- ------------------------------------------------------------------------------------------------ the monsters near a cell
-- The monsters of a state: sel (planner:monsters, margin 0), lin (the straight-line ones), scens {{shift, walk delay}},
-- t0, next_check, vmax (the hero's fastest), cap (the clearance looked at), mmax (the largest margin), tmax (the last
-- moment simulated).
function SAI.new_movers(m)
    local mv = {n = #m.sel.travel, sel = m.sel, lin = m.lin, times = {}, tc = 0, tt = m.t0, tnc = m.next_check, cells = {},
                lcells = {}, sc = {}, pad = CELL_HALF + (SAI.THIN_FROM and 0.0425 or 0.0225) * m.vmax + 1.0 + m.cap + m.mmax, near = m.cap + m.mmax,
                mmax = m.mmax, cap = m.cap, t0 = m.t0, tmax = m.tmax}
    for s, sc in ipairs(m.scens) do mv.sc[s] = {shift = sc[1], at = {}, pos = {}, lpos = {}} end
    return mv
end

local function extend_times(mv, c)
    local times, t, nc, C = mv.times, mv.tt, mv.tnc, mv.tc
    while C < c do
        t = t + SLIDE_PERIOD
        if t >= nc then
            nc = nc + CHECK_PERIOD
            C = C + 1
            times[C] = t
        end
    end
    mv.tt, mv.tnc, mv.tc = t, nc, C
end

local NO_CELL = {}

-- the list of the monsters that may be within the margins and the clearance of a hero in this cell, during this block of 4
-- checks: {positions at the 4 checks {x, y, x, y...}, reach, height, (reach + margin + clearance)^2, ...}; .lin: the same
-- for the straight-line ones {positions, reach, ...}
local function make_list(mv, sc, b, key, ix, iy)
    local cx, cy = (ix + 0.5) * CELL, (iy + 0.5) * CELL
    local pad = mv.pad
    local sel = mv.sel
    local n, a, d, reach = mv.n, sel.a, sel.d, sel.reach
    local st = mv.cells[key]
    if not st then
        -- (those whose way passes near the cell, whatever the moment)
        st = {}
        local q = 0
        for i = 1, n do
            local ax, ay, dx, dy = a[2 * i - 1] - cx, a[2 * i] - cy, d[2 * i - 1], d[2 * i]
            local l2 = dx * dx + dy * dy
            if l2 > 0 then
                local u = -(ax * dx + ay * dy) / l2
                if u > 0.0 then
                    if u > 1.0 then u = 1.0 end
                    ax, ay = ax + u * dx, ay + u * dy
                end
            end
            local r = reach[i] + pad
            if ax * ax + ay * ay <= r * r then
                q = q + 1
                st[q] = i
            end
        end
        mv.cells[key] = st
        FW = FW + n // 3
    end
    local at = sc.at[b]
    if not at then
        at = {}
        sc.at[b] = at
    end
    local L, q = nil, 0
    if #st > 0 then
        local times, shift, pos = mv.times, sc.shift, sc.pos
        local c0 = 4 * b
        if mv.tc < c0 + 4 then extend_times(mv, c0 + 4) end
        for e = 1, #st do
            local i = st[e]
            local pb = pos[b * n + i]
            if not pb then
                local tr, pa, cyc, ph = sel.travel[i], sel.pause[i], sel.cycle[i], sel.phase[i]
                local ax, ay, dx, dy = a[2 * i - 1], a[2 * i], d[2 * i - 1], d[2 * i]
                pb = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}
                for j = 1, 4 do
                    local u = (times[c0 + j] + shift + ph) % cyc
                    local sgm
                    if u < tr then sgm = u / tr
                    elseif u < tr + pa then sgm = 1.0
                    elseif u < 2 * tr + pa then sgm = 1.0 - (u - tr - pa) / tr
                    else sgm = 0.0 end
                    pb[2 * j - 1], pb[2 * j] = ax + dx * sgm, ay + dy * sgm
                end
                pos[b * n + i] = pb
                FW = FW + 3
            end
            local r = reach[i] + pad
            local r2 = r * r
            for j = 1, 8, 2 do
                local qx, qy = pb[j] - cx, pb[j + 1] - cy
                if qx * qx + qy * qy <= r2 then
                    L = L or {}
                    local w = reach[i] + mv.near
                    L[q + 1], L[q + 2], L[q + 3], L[q + 4] = pb, reach[i], sel.z[i], w * w
                    q = q + 4
                    break
                end
            end
        end
        FW = FW + #st
    end
    local lin = mv.lin
    if lin.n > 0 then
        local ls = mv.lcells[key]
        if not ls then
            ls = {}
            local t0, t1 = mv.t0 - 0.1, mv.tmax + 0.1
            for i = 1, lin.n do
                local ta, tb = max(t0, lin.t0[i]), min(t1, lin.t1[i])
                if ta <= tb then
                    local vx, vy = lin.v[2 * i - 1], lin.v[2 * i]
                    local ax = lin.p0[2 * i - 1] + vx * (ta - lin.t0[i]) - cx
                    local ay = lin.p0[2 * i] + vy * (ta - lin.t0[i]) - cy
                    local dx, dy = vx * (tb - ta), vy * (tb - ta)
                    local l2 = dx * dx + dy * dy
                    if l2 > 0 then
                        local u = min(max(-(ax * dx + ay * dy) / l2, 0.0), 1.0)
                        ax, ay = ax + u * dx, ay + u * dy
                    end
                    local r = lin.reach[i] + pad
                    if ax * ax + ay * ay <= r * r then ls[#ls + 1] = i end
                end
            end
            mv.lcells[key] = ls
            FW = FW + lin.n // 2
        end
        if #ls > 0 then
            local times, shift, lpos = mv.times, sc.shift, sc.lpos
            local c0 = 4 * b
            if mv.tc < c0 + 4 then extend_times(mv, c0 + 4) end
            local ll, lq = nil, 0
            local first, last = times[c0 + 1] + shift, times[c0 + 4] + shift
            for e = 1, #ls do
                local i = ls[e]
                -- (a line not run during these checks is nowhere: Troll 1, 2000 places worked out a decision, 2026-12-24)
                local out = last < lin.t0[i] or first > lin.t1[i]
                local pb = lpos[b * lin.n + i]
                if not pb and not out then
                    pb = {AWAY, AWAY, AWAY, AWAY, AWAY, AWAY, AWAY, AWAY}
                    for j = 1, 4 do
                        local tm = times[c0 + j] + shift
                        if not (tm < lin.t0[i] or tm > lin.t1[i]) then
                            pb[2 * j - 1] = lin.p0[2 * i - 1] + lin.v[2 * i - 1] * (tm - lin.t0[i])
                            pb[2 * j] = lin.p0[2 * i] + lin.v[2 * i] * (tm - lin.t0[i])
                        end
                    end
                    lpos[b * lin.n + i] = pb
                    FW = FW + 3
                end
                local r = lin.reach[i] + pad
                local r2 = r * r
                for j = 1, out and 0 or 8, 2 do
                    local qx, qy = pb[j] - cx, pb[j + 1] - cy
                    if qx * qx + qy * qy <= r2 then
                        ll = ll or {}
                        ll[lq + 1], ll[lq + 2] = pb, lin.reach[i]
                        lq = lq + 2
                        break
                    end
                end
            end
            FW = FW + #ls
            if ll then
                L = L or {}
                L.lin = ll
            end
        end
    end
    L = L or NO_CELL
    at[key] = L
    return L
end

-- ------------------------------------------------------------------------------------------------------------ the course
-- (kernel.lua's dist_to_end, the 4 corners one after the other)
local function dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
    local gx = (x - gox) / cell - 0.5
    local gy = (y - goy) / cell - 0.5
    local i0, j0 = floor(gx), floor(gy)
    if i0 >= 0 and j0 >= 0 and i0 + 1 < dw and j0 + 1 < dh then
        local fx, fy = gx - i0, gy - j0
        -- (dist: blocks of 1024 cells, engine.lua)
        local o = j0 * dw + i0
        local p, q, r = o + 1, o + dw, o + dw + 1
        local a, b = dist[o >> 10][(o & 1023) + 1], dist[p >> 10][(p & 1023) + 1]
        local c, d = dist[q >> 10][(q & 1023) + 1], dist[r >> 10][(r & 1023) + 1]
        if a < huge and b < huge and c < huge and d < huge then
            local w1, w2, w3, w4 = (1.0 - fx) * (1.0 - fy), fx * (1.0 - fy), (1.0 - fx) * fy, fx * fy
            return (a * w1 + b * w2 + c * w3 + d * w4) / (w1 + w2 + w3 + w4)
        end
    end
    return SAI.dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
end

-- (the course's direction in a cell of the goal's grid, worked out once: kernel.lua's follow_dir)
local DIRS = setmetatable({}, {__mode = "k"})
local function dirs_of(pdir, nd)
    local t = DIRS[pdir]
    if not t or t.nd ~= nd then
        t = {nd = nd}
        DIRS[pdir] = t
    end
    return t
end

local function wrap180(r)
    if r < -180.0 then r = r + 360.0 end
    if r > 180.0 then r = r - 360.0 end
    return r
end

local function gravity_pair(z_now, fly, speed_z, last_z, old_dz, g)
    local dz = z_now - last_z
    if fly > 1.0 then
        local new_speed = speed_z + g
        fly = fly + (speed_z - dz)
        if fly < 0.0 then fly = 0.0 end
        speed_z = new_speed
    elseif dz - old_dz < g then
        speed_z = old_dz + g
        fly = -dz + speed_z
        if fly < 0.0 then fly = 0.0 end
    end
    return fly, speed_z, z_now, dz
end

local function hypot(a, b) return sqrt(a * a + b * b) end

local ENT_BUCKET = 256.0
local ENT_BUCKETS = setmetatable({}, {__mode = "k"})
-- (the lanes' entries, or their exits, by buckets: kernel.lua's entries_in reads them all)
local function entry_buckets(s_ent, nbe)
    local ebk = ENT_BUCKETS[s_ent]
    if not ebk then
        ebk = {}
        for b = 0, nbe - 1 do
            local o = 5 * b
            for bj = floor(s_ent[o + 2] / ENT_BUCKET), floor(s_ent[o + 4] / ENT_BUCKET) do
                for bi = floor(s_ent[o + 1] / ENT_BUCKET), floor(s_ent[o + 3] / ENT_BUCKET) do
                    local key = bi * 65536 + bj
                    local l = ebk[key]
                    if not l then l = {} ebk[key] = l end
                    l[#l + 1] = o
                end
            end
        end
        FW = FW + 2 * nbe
        ENT_BUCKETS[s_ent] = ebk
    end
    return ebk
end

local function entries_in(x, y, ebk, s_ent)
    local l = ebk[floor(x / ENT_BUCKET) * 65536 + floor(y / ENT_BUCKET)]
    local bits = 0
    if l then
        for e = 1, #l do
            local o = l[e]
            if s_ent[o + 1] <= x and x <= s_ent[o + 3] and s_ent[o + 2] <= y and y <= s_ent[o + 4] and s_ent[o + 5] < 62 then
                bits = bits | (1 << floor(s_ent[o + 5]))
            end
        end
    end
    return bits
end

-- the portals near a place, by buckets of 256 units: {[bucket] = {q, ...}, all = every one}; those whose ends no monster carries (tables
-- kept with the level). A portal is in every bucket its ends may be touched from, PORTAL_FAR units further (what the hero goes between two
-- checks). Each check read them all: 94 on Slideme8 level 12, 25 000 units for one plan riding a lane (2026-12-24)
local PORTAL_FAR = 100.0
local PORTAL_BUCKETS = setmetatable({}, {__mode = "k"})
local function portal_buckets(ax, ay, bx, by, one, r, n)
    local bk = PORTAL_BUCKETS[ax]
    if bk then return bk end
    bk = {all = {}}
    for q = 0, n - 1 do
        bk.all[q + 1] = q
        local far = r[q + 1] + PORTAL_FAR
        for e = 0, one[q + 1] > 0.5 and 0 or 1 do
            local x, y = e == 0 and ax[q + 1] or bx[q + 1], e == 0 and ay[q + 1] or by[q + 1]
            if abs(x) < 1e8 and abs(y) < 1e8 then
                for bi = floor((x - far) / ENT_BUCKET), floor((x + far) / ENT_BUCKET) do
                    for bj = floor((y - far) / ENT_BUCKET), floor((y + far) / ENT_BUCKET) do
                        local l = bk[bi * 65536 + bj]
                        if not l then l = {} bk[bi * 65536 + bj] = l end
                        if l[#l] ~= q then l[#l + 1] = q end
                    end
                end
            end
        end
    end
    FW = FW + 4 * n
    PORTAL_BUCKETS[ax] = bk
    return bk
end
local NO_PORTAL = {}
-- (the portals of a run: .on, the hero stands on an end)
local function portals_of(a, n)
    local bk = a.p_still and portal_buckets(a.pm_ax, a.pm_ay, a.pm_bx, a.pm_by, a.p_one, a.p_r, n)
    local pz, x, y = {bk = bk}, a.hero[1], a.hero[2]
    local l = bk and (bk[floor(x / ENT_BUCKET) * 65536 + floor(y / ENT_BUCKET)] or NO_PORTAL)
    for u = 1, l and #l or n do
        local q = l and l[u] + 1 or u
        if a.p_frz[q] >= 0.0 and (hypot(x - a.pm_ax[q], y - a.pm_ay[q]) < a.p_r[q] + 5.0
                or (a.p_one[q] < 0.5 and hypot(x - a.pm_bx[q], y - a.pm_by[q]) < a.p_r[q] + 5.0)) then
            pz.on = true
            break
        end
    end
    return pz
end

-- (the rest of a plan's result)
local function close(R, p, dev, ndev, back, near_mate, sum_dd, n_dd, off)
    R.dev[p] = ndev > 0 and (dev / ndev + PACE_BACK * max(back - PACE_BACK_FREE, 0.0)) or 0.0
    R.mate[p], R.endd[p], R.off[p] = sqrt(near_mate), n_dd > 0 and sum_dd / n_dd or huge, off
end

-- Where the goal's field has no value and the ground is safe: an island, no cell near it has a way to the goal either (true), or a hole in the
-- field, the place of a still monster (false: the way is beside). Worked out once per field, for the cells asked for
local ISLANDS, ISLAND_CELLS = setmetatable({}, {__mode = "k"}), 400
local function ground(a, i, j)
    local ci = floor((a.gox + (i + 0.5) * a.cell - a.ox) / a.res + 0.5) + a.pad
    local cj = floor((a.goy + (j + 0.5) * a.cell - a.oy) / a.res + 0.5) + a.pad
    return ci >= 0 and ci < a.cw and cj >= 0 and cj < a.ch and byte(a.ground[cj + 1], ci + 1) ~= CODE_KILL
end
local function island(a, i0, j0)
    local dist, dw, dh = a.dist, a.dw, a.dh
    local known = ISLANDS[dist]
    if not known then known = {} ISLANDS[dist] = known end
    local first = j0 * dw + i0
    if known[first] ~= nil then return known[first] end
    local list, seen, n, q, alone = {first}, {[first] = true}, 1, 0, true
    while q < n and n < ISLAND_CELLS and alone do
        q = q + 1
        local i, j = list[q] % dw, list[q] // dw
        for v = max(j - 1, 0), min(j + 1, dh - 1) do
            for u = max(i - 1, 0), min(i + 1, dw - 1) do
                local k = v * dw + u
                if not seen[k] then
                    seen[k] = true
                    if dist[k >> 10][(k & 1023) + 1] < huge then alone = false
                    elseif ground(a, u, v) then n = n + 1 list[n] = k end
                end
            end
        end
    end
    FW = FW + 4 * q
    for k = 1, n do known[list[k]] = alone end
    return alone
end

-- (x, y), from which no cell around has a way to the goal: "lost" on an island, true elsewhere
local function no_way(a, x, y)
    local i0, j0 = floor((x - a.gox) / a.cell - 0.5), floor((y - a.goy) / a.cell - 0.5)
    local got = true
    for j = max(j0, 0), min(j0 + 1, a.dh - 1) do
        for i = max(i0, 0), min(i0 + 1, a.dw - 1) do
            if ground(a, i, j) then
                if not island(a, i, j) then return true end
                got = "lost"
            end
        end
    end
    return got
end

-- where the flight of a plan that ends in the air comes down: for each margin, the distance from there to the goal, or false (deadly
-- ground); nil: still in the air. The last one is kept: in the air without turning, every plan lands at the same place
local LAST, LAST_RUN = {}, setmetatable({}, {__mode = "v"})
local function landing(a, x, y, facing, smove, fly, speed_z, last_z, old_dz, Z, nm)
    local l = LAST
    if LAST_RUN[1] == a and l.x == x and l.y == y and l.facing == facing and l.fly == fly and l.speed_z == speed_z and l.nm >= nm then return l.got end
    LAST_RUN[1], l.x, l.y, l.facing, l.fly, l.speed_z, l.nm = a, x, y, facing, fly, speed_z, nm
    local r = facing * DEG
    local ux, uy = smove * SAI.cos(r), smove * SAI.sin(r)
    local lx, ly, n, flown = SAI.land(x, y, ux, uy, Z, fly, speed_z, last_z, old_dz, a.zg, a.zmax)
    FW = FW + 4 * flown + 8
    l.got = nil
    if lx then
        local got, room = {}, SAI.land_room(n, smove)
        local dd = dist_to_end(lx, ly, a.dist, a.dw, a.dh, a.gox, a.goy, a.cell)
        got.off = not (dd < huge) and no_way(a, lx, ly)
        for m = 1, nm do
            local rows = a.sets[m][1]
            local function deadly(k)
                local i = floor((lx + k * ux - a.ox) / a.res + 0.5) + a.pad
                local j = floor((ly + k * uy - a.oy) / a.res + 0.5) + a.pad
                return i < 0 or i >= a.cw or j < 0 or j >= a.ch or byte(rows[j + 1], i + 1) == CODE_KILL
            end
            if deadly(0.0) then got[m] = false
            else got[m] = (deadly(-room) or deadly(room)) and dd + SAI.LAND_TIGHT or dd end
        end
        l.got = got
    end
    return l.got
end

local function new_result()
    return {death = {}, won = {}, best = {}, best2 = {}, clear = {}, dev = {}, mate = {}, endd = {}, off = {}}
end

-- ------------------------------------------------------------------------------------------------------------ the kernel
-- a: as kernel.lua's simulate, but the monsters: a.mv (SAI.new_movers), a.scens ({{shift, walk delay}}), a.margins ({m} or
-- {m, 0.0}: the second one's results asked for only when no plan lives with the first), a.sets (for each margin {codes on
-- ice, codes on foot}). Returns {[margin] = {[scenario] = result}}, .executed (the first scenario's), .work, .capped,
-- .final; the second margin's results are complete only if .both is true.
function SAI.simulate_fast(a)
    local plans, P, H = a.plans, a.P, a.H
    local hero = a.hero
    local cw, ch, pad, ox, oy, res = a.cw, a.ch, a.pad, a.ox, a.oy, a.res
    local kind_t, move_t, turn_t, inertia_t, walk_t = a.kind_t, a.move_t, a.turn_t, a.inertia_t, a.walk_t
    local dist, dw, dh, gox, goy, cell = a.dist, a.dw, a.dh, a.gox, a.goy, a.cell
    local dist2, dw2, dh2 = a.dist2, a.dw2 or a.dw, a.dh2 or a.dh
    local ex0, ey0, ex1, ey1 = a.endr[1], a.endr[2], a.endr[3], a.endr[4]
    local ecx, ecy, er2 = a.endr[5], a.endr[6], a.endr[7]           -- (a body: the disc inside that rectangle)
    local has_next = a.has_next
    local decision_ticks, nd = a.decision_ticks, a.nd
    local clear_cap, walk_free, walk_rate = a.clear_cap, a.walk_free, a.walk_rate
    local nmates = a.nmates or 0
    local pace_step = a.pace_step or -1.0
    local mv, scens = a.mv, a.scens
    local nsc, nm = #scens, #a.margins
    local thin_from = SAI.THIN_FROM or huge
    local mar1, mar2 = a.margins[1], a.margins[2] or 0.0
    local ice1, foot1 = a.sets[1][1], a.sets[1][2]
    local ice2, foot2 = nil, nil
    if nm > 1 then ice2, foot2 = a.sets[2][1], a.sets[2][2] end
    local split = nsc > 1 and scens[1][2] ~= scens[2][2]
    local fire = a.fire
    -- relief, lanes, jump pads, portals
    local use_relief = a.use_relief and true or false
    local Z = use_relief and {a.zgrid, a.zw, a.zh, a.zox, a.zoy} or nil
    local zg, turn_air = a.zg, a.turn_air and true or false
    local ns, nbe, nbx = a.ns or 0, a.nbe or 0, a.nbx or 0
    local s_cta, s_ent = a.s_cta, a.s_ent
    local ebk = ns > 0 and entry_buckets(s_ent, nbe) or nil
    local s_ext = a.s_ext
    local xbk = ns > 0 and nbx > 0 and entry_buckets(s_ext, nbx) or nil
    local nq, npo = a.nq or 0, a.np or 0
    local pz = npo > 0 and portals_of(a, npo) or nil
    local RS = {{}, {}, both = nm > 1}
    for m = 1, nm do for s = 1, nsc do RS[m][s] = new_result() end end
    local executed = {}
    RS.executed = executed
    local t_begin = hero[12]
    local d_begin = dist_to_end(hero[1], hero[2], dist, dw, dh, gox, goy, cell)
    if not (d_begin < huge) then pace_step = -1.0 end
    local survive = has_next and a.end2[1] > a.end2[3]
    local extra = ns > 0 and (a.max_forced or SAI.MAX_FORCED_STEPS) or 0
    local step_budget = a.piece                     -- (in a search spread over the ticks: the hand given back so often)
    local work_cap = a.work_cap
    local w_start = FW                              -- (FW at the start of this run, or since its last yield)
    local spent = 0                                 -- (the work of this run before its last yield)
    -- the results still open of the plan simulated: [s] with the first margin, [2 + s] with the second; their clearances
    local open, clr = {false, false, false, false}, {0.0, 0.0, 0.0, 0.0}

    for p = 1, P do
        if (work_cap and spent + FW - w_start >= work_cap) then
            for m = 1, nm do
                for s = 1, nsc do
                    local R = RS[m][s]
                    for q = p, P do
                        R.death[q], R.won[q] = 1, H + 1
                        R.best[q], R.best2[q], R.clear[q], R.dev[q], R.mate[q] = huge, huge, 0.0, 0.0, huge
                        R.endd[q], R.off[q] = huge, false
                    end
                end
            end
            for q = (p - 1) * H + 1, P * H do executed[q] = plans[q] end
            RS.capped = P - p + 1
            break
        end
        if step_budget and FW - PIECE >= step_budget and SAI.yieldable() then
            spent = spent + FW - w_start
            coroutine.yield()
            w_start = FW
        end
        local base = (p - 1) * H
        local s0, s1 = 1, nsc
        for s = 1, 4 do open[s] = false end
        for m = 1, nm do for s = 1, nsc do open[2 * m - 2 + s] = true end end
        -- (a pass: every scenario together; a plan that walks where the scenarios' walking delays differ is played again,
        -- from its start, for the second one)
        while s0 do
            local redo = nil
            local walk_delay = scens[s0][2]
            local n1, n2 = 0, 0                     -- (the results open with the first margin, the second)
            for s = s0, s1 do
                if open[s] then n1 = n1 + 1 end
                if open[2 + s] then n2 = n2 + 1 end
                clr[s], clr[2 + s] = clear_cap, clear_cap
            end
            local x, y, facing, rem, cur = hero[1], hero[2], hero[3], hero[4], hero[5]
            local sliding = hero[6] > 0.5
            local walk = hero[7]                    -- nan: no walking order
            local smove, mt, inert, wspeed = hero[8], hero[9], hero[10], hero[11]
            local t, next_check, cx, cy = hero[12], hero[13], hero[14], hero[15]
            local best = hero[16]
            local fly, speed_z, last_z, old_dz, zpair = hero[17], hero[18], hero[19], hero[20], floor(hero[21])
            local wwait = hero[22]
            local wturn = 1.0
            local freeze, invul, pcool = hero[23], hero[24], hero[27]
            local sw_until = t + hero[28]
            local pfree = nil
            if nq > 0 then
                pfree = {}
                for q = 1, nq do pfree[q] = a.pad_free[q] end
            end
            -- (pend, px, py: a region of the map's script that teleports was entered (p_frz < 0): it carries the hero, which goes
            -- on meanwhile, to (px, py) in `pend` s)
            local ports = (npo > 0 or hero[29]) and {skip = -1, q = -1, t = -1e9, pend = hero[29] or 0.0, px = hero[30], py = hero[31]} or nil
            if pz and pz.on then pcool = max(pcool, PORTAL_START_GRACE + freeze) end
            local timers = freeze > 0.0 or invul > 0.0 or pcool > 0.0 or (hero[29] or 0.0) > 0.0
            local ss = floor(hero[25])
            if ss >= ns then ss = -1 end
            local lane_k = 0
            local align = hero[26] > 0.5
            local s_in = ns > 0 and entries_in(x, y, ebk, s_ent) or 0
            local act, ang = 0, 0.0
            local dirs, gw, gh, pdir = dirs_of(a.pdir, nd), dw, dh, a.pdir
            local phase2, won, best2, alive = false, H + 1, huge, true
            local ci = 0
            local near_mate = huge
            local dev, ndev, back, prev_dd = 0.0, 0, 0.0, d_begin
            local off = false
            local sum_dd, n_dd = 0.0, 0
            -- (the turns' constants of this ice, the direction's cosine and sine)
            local t_mt, t_in, amt, max_change, bc, rem_full = nil, nil, 0.0, 0.0, 0.0, 0.0
            local lf, cf, sf = nil, 0.0, 0.0
            local lix, liy, lb, L1, L2 = nil, nil, nil, nil, nil     -- (the cell and block of the lists at hand)
            local bx, by = cx, cy                   -- (where the hero was at the check before the last: thin_from)
            for k = 0, H + extra - 1 do
                if k >= H then
                    if ss < 0 or not alive then break end
                else
                    act = plans[base + k + 1]
                    back = (sliding and smove < 0.0) and nd // 2 or 0
                    if act == -1 or act >= REL then
                        local i, j = floor((x - gox) / cell), floor((y - goy) / cell)
                        local f = 0
                        if j >= 0 and j < gh and i >= 0 and i < gw then
                            local o = j * gw + i
                            f = dirs[o]
                            if not f then
                                FW = FW + 10            -- (worked out now: engine.lua's SAI.directions)
                                f = floor(SAI.rint(atan(pdir[2 * o + 2], pdir[2 * o + 1]) / DEG / (360.0 / nd))) % nd
                                dirs[o] = f
                            end
                        end
                        if act == -1 then act = (f + back) % nd else act = (f + act - REL + back) % nd end
                    end
                    if s0 == 1 then executed[base + k + 1] = act end
                end
                if alive then
                    if k < H then
                        ang = act * 360.0 / nd
                        if act == nd then
                            if not sliding then walk = 0 / 0 end
                        elseif sliding then
                            local do_order = true
                            if ss >= 0 then
                                local cta = s_cta[ss + 1]
                                if cta > 0.0 and not align then
                                    local rl = wrap180((ang % 360.0) - a.s_ang[ss + 1])
                                    if abs(rl) > cta then ang = a.s_ang[ss + 1] + (rl > 0.0 and cta or -cta) end
                                else
                                    do_order = false
                                end
                            end
                            if do_order and mt > 0 then
                                local r = (ang % 360.0) - (facing % 360.0)
                                if r < -180.0 then r = r + 360.0 end
                                if r > 180.0 then r = r - 360.0 end
                                if not (t < sw_until and abs(r) >= SWITCH_HALF_TURN) then
                                    if r > MAX_ORDER_TURN then r = MAX_ORDER_TURN
                                    elseif r < -MAX_ORDER_TURN then r = -MAX_ORDER_TURN end
                                    rem = (r < 0.01 and r > -0.01) and 0.0 or r
                                end
                            end
                        else
                            local fresh = walk ~= walk
                            local turned = 0.0
                            if walk_rate > 0.0 then
                                turned = (ang - (fresh and facing or walk)) % 360.0
                                if turned > 180.0 then turned = 360.0 - turned end
                            end
                            if fresh or turned > 0.5 then
                                if split and s1 > s0 then
                                    -- (the scenarios part here: the second one in a pass of its own)
                                    if open[s1] then n1 = n1 - 1 redo = s1 end
                                    if open[2 + s1] then n2 = n2 - 1 redo = s1 end
                                    s1 = s0
                                    if n1 + n2 == 0 then alive = false end
                                end
                                wwait = walk_delay
                                if walk_rate > 0.0 then
                                    wwait = walk_delay + max(turned - walk_free, 0.0) / walk_rate
                                    wturn = 0.0
                                end
                            end
                            walk = ang
                        end
                    end
                    for _ = 1, alive and decision_ticks or 0 do
                        t = t + SLIDE_PERIOD
                        if sliding then
                            local z_now = 0.0
                            if use_relief then z_now = z_at(x, y, Z) end
                            if rem ~= 0.0 and (fly < 1.0 or turn_air) and not (ss >= 0 and s_cta[ss + 1] <= 0.0) then
                                if mt ~= t_mt or inert ~= t_in then
                                    t_mt, t_in = mt, inert
                                    local ine = inert > 0 and inert or 1.0
                                    amt = abs(mt)
                                    max_change = mt * mt / (2.0 * ACC * ine)
                                    bc = mt * mt / (2.0 * BRK * ine)
                                    -- (past that angle left, the turn is not braked)
                                    rem_full = bc > 0.0 and (amt * amt + amt * bc) / (2.0 * bc) + 1e-6 or 0.0
                                end
                                local ar = rem < 0.0 and -rem or rem
                                local acap = ar < amt and ar or amt
                                if acap > 0.05 then
                                    local aimed = amt
                                    if ar < rem_full then
                                        local bt = -bc / 2.0 + sqrt(bc * bc / 4.0 + 2.0 * bc * ar)
                                        if bt < amt then aimed = bt end
                                    end
                                    local pos = rem * mt > 0
                                    if not pos then aimed = -aimed end
                                    local diff = aimed - cur
                                    local new
                                    if diff > max_change then new = cur + max_change
                                    elseif diff < -max_change then new = cur - max_change
                                    else new = aimed end
                                    if pos then
                                        if new > acap then new = acap end
                                    elseif new < -acap then new = -acap end
                                    cur = new
                                    local r2 = rem - new
                                    rem = (r2 < 0.01 and r2 > -0.01) and 0.0 or r2
                                    facing = (facing + new) % 360.0
                                end
                            end
                            if facing ~= lf then
                                lf = facing
                                local q = facing * TK                   -- (the cosine and sine of it: kernel.lua)
                                local a4 = (q + 0.5) // 1 | 0
                                local h = (q - a4) * TSTEP
                                a4 = a4 & 4095
                                local c, s, k = TC[a4], TS[a4], 1.0 - 0.5 * h * h
                                cf, sf = c * k - s * h, s * k + c * h
                            end
                            if timers then
                                if freeze > 0.0 then
                                    freeze = freeze - SLIDE_PERIOD
                                else
                                    x = x + smove * cf
                                    y = y + smove * sf
                                end
                                if invul > 0.0 then invul = invul - SLIDE_PERIOD end
                                if pcool > 0.0 then pcool = pcool - SLIDE_PERIOD end
                                timers = freeze > 0.0 or invul > 0.0 or pcool > 0.0
                                if ports and ports.pend > 0.0 then
                                    ports.pend = ports.pend - SLIDE_PERIOD
                                    if ports.pend <= 0.0 then
                                        x, y = ports.px, ports.py
                                        cx, cy = x, y
                                    else timers = true end
                                end
                            else
                                x = x + smove * cf
                                y = y + smove * sf
                            end
                            if ns > 0 then
                                local new_in = entries_in(x, y, ebk, s_ent)
                                local entered = new_in & ~s_in
                                s_in = new_in
                                if ss < 0 then
                                    if entered ~= 0 then
                                        for s = 0, min(ns, 62) - 1 do
                                            if (entered >> s) & 1 == 1 then
                                                ss = s
                                                lane_k = k
                                                if not SAI.LANE_KEEPS_BEST then best = huge end
                                                smove = a.s_mv[s + 1]
                                                if s_cta[s + 1] > 0.0 then
                                                    rem = wrap180(a.s_ang[s + 1] - (facing % 360.0))
                                                    align = true
                                                else
                                                    rem, cur = 0.0, 0.0
                                                    facing = a.s_ang[s + 1]
                                                    align = false
                                                end
                                                break
                                            end
                                        end
                                    end
                                else
                                    if align then
                                        local ra = wrap180(a.s_ang[ss + 1] - (facing % 360.0))
                                        if rem == 0.0 or abs(ra) <= 0.5 then align = false end
                                    end
                                    local o, s_box = 4 * ss, a.s_box
                                    if not (s_box[o + 1] <= x and x <= s_box[o + 3] and s_box[o + 2] <= y
                                            and y <= s_box[o + 4]) then
                                        -- (left the lane by its side)
                                        alive = false
                                        for s = s0, s1 do
                                            for m = 0, 2, 2 do
                                                if open[m + s] then
                                                    open[m + s] = false
                                                    local R = RS[m // 2 + 1][s]
                                                    R.death[p], R.won[p], R.best[p], R.best2[p] = min(lane_k, H), won, best, best2
                                                    R.clear[p] = clr[m + s]
                                                    close(R, p, dev, ndev, back, near_mate, sum_dd, n_dd, off)
                                                end
                                            end
                                        end
                                        n1, n2 = 0, 0
                                        break
                                    end
                                    -- (Garden 4: 14 ms a tick for 5000 units when every exit was read, 2026-12-22)
                                    local l = xbk and xbk[floor(x / ENT_BUCKET) * 65536 + floor(y / ENT_BUCKET)]
                                    if l then
                                        FW = FW + #l // 4
                                        for q = 1, #l do
                                            local e = l[q]
                                            if floor(s_ext[e + 5]) == ss and s_ext[e + 1] <= x and x <= s_ext[e + 3]
                                                    and s_ext[e + 2] <= y and y <= s_ext[e + 4] then
                                                ss = -1
                                                align = false
                                                break
                                            end
                                        end
                                    end
                                end
                            end
                            if use_relief then
                                zpair = zpair + 1
                                if zpair >= 2 then
                                    zpair = 0
                                    fly, speed_z, last_z, old_dz = gravity_pair(z_now, fly, speed_z, last_z, old_dz, zg)
                                end
                            end
                        else
                            local d, carried = 0.0, false
                            if walk == walk then
                                if walk_rate > 0.0 then
                                    local dr = (walk - facing) % 360.0
                                    if dr > 180.0 then dr = dr - 360.0 end
                                    local tr = min(WALK_FACE_RATE * min(1.0, wturn / WALK_FACE_RAMP), WALK_FACE_K * abs(dr))
                                        * SLIDE_PERIOD
                                    wturn = wturn + SLIDE_PERIOD
                                    if abs(dr) <= tr or abs(dr) < 0.3 then facing = walk
                                    else facing = (facing + (dr > 0.0 and tr or -tr)) % 360.0 end
                                else
                                    facing = walk
                                end
                                if wwait > 0.0 then wwait = wwait - SLIDE_PERIOD else d = wspeed * SLIDE_PERIOD end
                            end
                            if timers then
                                if freeze > 0.0 then
                                    freeze = freeze - SLIDE_PERIOD
                                    d = 0.0
                                end
                                if invul > 0.0 then invul = invul - SLIDE_PERIOD end
                                if pcool > 0.0 then pcool = pcool - SLIDE_PERIOD end
                                timers = freeze > 0.0 or invul > 0.0 or pcool > 0.0
                                if ports and ports.pend > 0.0 then
                                    ports.pend = ports.pend - SLIDE_PERIOD
                                    carried = ports.pend <= 0.0
                                    timers = timers or not carried
                                end
                            end
                            if d > 0.0 then
                                if walk ~= lf then
                                    lf = walk
                                    local q = walk * TK                   -- (the cosine and sine of it: kernel.lua)
                                    local a4 = (q + 0.5) // 1 | 0
                                    local h = (q - a4) * TSTEP
                                    a4 = a4 & 4095
                                    local c, s, k = TC[a4], TS[a4], 1.0 - 0.5 * h * h
                                    cf, sf = c * k - s * h, s * k + c * h
                                end
                                x = x + d * cf
                                y = y + d * sf
                            end
                            if carried then
                                x, y = ports.px, ports.py
                                cx, cy = x, y
                            end
                            if ns > 0 and d > 0.0 then s_in = entries_in(x, y, ebk, s_ent) end
                        end
                        if t >= next_check then
                            next_check = next_check + CHECK_PERIOD
                            if fly < 1.0 and ss < 0 then
                                local dead1, dead2 = false, false   -- (by the ground: with the first margin, the second)
                                local code = CODE_KILL
                                if x >= ox and y >= oy then
                                    local i = floor((x - ox) / res + 0.5) + pad
                                    local j = floor((y - oy) / res + 0.5) + pad
                                    if i >= 0 and i < cw and j >= 0 and j < ch then
                                        if n1 > 0 then
                                            code = byte((sliding and ice1 or foot1)[j + 1], i + 1)
                                            if code == CODE_KILL and n2 > 0 then
                                                dead1 = true
                                                code = byte((sliding and ice2 or foot2)[j + 1], i + 1)
                                            end
                                        else
                                            code = byte((sliding and ice2 or foot2)[j + 1], i + 1)
                                        end
                                    end
                                end
                                if fire and code ~= CODE_KILL then      -- (ground that burns in waves: extras.lua)
                                    FW = FW + 6
                                    dead2 = n2 > 0 and SAI.on_fire(fire[2], x, y, t)
                                    dead1 = dead1 or dead2 or n1 > 0 and SAI.on_fire(fire[1], x, y, t)
                                    if dead1 and (dead2 or n2 == 0) then code = CODE_KILL end
                                end
                                if code == CODE_KILL then
                                    dead1, dead2 = true, true
                                elseif kind_t[code + 1] == KIND_SLIDE then
                                    if (sliding and smove < 0.0) ~= (move_t[code + 1] < 0.0) then
                                        facing = (facing + 180.0) % 360.0
                                        sw_until = t + SWITCH_HOLD
                                    end
                                    smove, mt, inert = move_t[code + 1], turn_t[code + 1], inertia_t[code + 1]
                                    if not sliding then
                                        sliding = true
                                        rem, cur = 0.0, 0.0
                                        if use_relief then last_z = z_at(x, y, Z) + fly end
                                    end
                                else
                                    if sliding then
                                        sliding = false
                                        walk = 0 / 0
                                        if smove < 0.0 then
                                            facing = (facing + 180.0) % 360.0
                                        elseif act ~= nd and rem <= KEEP_ON_ANGLE and rem >= -KEEP_ON_ANGLE then
                                            -- (the last order is not STOP: commands.lua gives it to the hero again, it walks on)
                                            walk = (facing + rem) % 360.0
                                            if split and s1 > s0 then
                                                -- (the scenarios part here, as for a walking order)
                                                if open[s1] then n1 = n1 - 1 redo = s1 end
                                                if open[2 + s1] then n2 = n2 - 1 redo = s1 end
                                                s1 = s0
                                                if n1 + n2 == 0 then
                                                    alive = false
                                                    break
                                                end
                                            end
                                            wwait = walk_delay
                                            if walk_rate > 0.0 then
                                                wwait = walk_delay + max(abs(rem) - walk_free, 0.0) / walk_rate
                                                wturn = 0.0
                                            end
                                        end
                                        rem, cur = 0.0, 0.0
                                    end
                                    wspeed = walk_t[code + 1]
                                end
                            if dead1 then
                                -- (the results the ground ends)
                                for s = s0, s1 do
                                    for m = 0, 2, 2 do
                                        if open[m + s] and (m == 0 or dead2) then
                                            open[m + s] = false
                                            local R = RS[m // 2 + 1][s]
                                            local b = best
                                            if won <= H then
                                                local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                                                if dd < huge and (dd < b - 1.0 or not (b < huge)) then b = dd end
                                            end
                                            R.death[p], R.won[p], R.best[p], R.best2[p], R.clear[p] = min(k, H), won, b, best2, clr[m + s]
                                            close(R, p, dev, ndev, back, near_mate, sum_dd, n_dd, off)
                                            if m == 0 then n1 = n1 - 1 else n2 = n2 - 1 end
                                        end
                                    end
                                end
                                if n1 + n2 == 0 then
                                    alive = false
                                    break
                                end
                            end
                            end
                            local sx, sy = x - cx, y - cy
                            local l2 = sx * sx + sy * sy
                            if nq > 0 and fly < CONTACT_HEIGHT then
                                local pq = min(ci, (a.npr or 1) - 1)
                                local pad_x, pad_y, pad_r, pad_j = a.pad_x, a.pad_y, a.pad_r, a.pad_j
                                for q = 0, nq - 1 do
                                    local px, py = pad_x[pq * nq + q + 1], pad_y[pq * nq + q + 1]
                                    local rq = 0.0
                                    if l2 > 0 then
                                        rq = ((px - cx) * sx + (py - cy) * sy) / l2
                                        if rq < 0.0 then rq = 0.0 elseif rq > 1.0 then rq = 1.0 end
                                    end
                                    local qx, qy = cx + rq * sx - px, cy + rq * sy - py
                                    if qx * qx + qy * qy <= pad_r[q + 1] * pad_r[q + 1] and t >= pfree[q + 1] then
                                        pfree[q + 1] = t + PAD_REPEAT
                                        if pad_j[q + 1] > old_dz then old_dz = pad_j[q + 1] end
                                    end
                                end
                                FW = FW + nq // 2
                            end
                            FW = FW + (use_relief and 4 or 3)
                            if step_budget and FW - PIECE >= step_budget and SAI.yieldable() then
                                -- (a long plan, prolonged in a lane: the hand given back in its middle too)
                                spent = spent + FW - w_start
                                coroutine.yield()
                                w_start = FW
                            end
                            local hits = 0                          -- (bits: the results a monster ends)
                            local look = invul <= 0.0
                            if ci >= thin_from then
                                if (ci - thin_from) % 2 == 0 then
                                    look = false
                                else
                                    cx, cy = bx, by
                                    sx, sy = x - cx, y - cy
                                    l2 = sx * sx + sy * sy
                                end
                            end
                            if look then
                                local ix, iy = floor(x / CELL), floor(y / CELL)
                                local b = ci // 4
                                if ix ~= lix or iy ~= liy or b ~= lb then
                                    lix, liy, lb = ix, iy, b
                                    local key = ix * 65536 + iy
                                    L1, L2 = nil, nil
                                    if open[1] or open[3] then
                                        local sc = mv.sc[1]
                                        local at = sc.at[b]
                                        L1 = at and at[key] or make_list(mv, sc, b, key, ix, iy)
                                    end
                                    if open[2] or open[4] then
                                        local sc = mv.sc[2]
                                        local at = sc.at[b]
                                        L2 = at and at[key] or make_list(mv, sc, b, key, ix, iy)
                                    end
                                end
                                local j = 2 * (ci % 4) + 1
                                for s = s0, s1 do
                                    local L = s == 1 and L1 or L2
                                    if L ~= NO_CELL and L and (open[s] or open[2 + s]) then
                                        local n = #L
                                        FW = FW + n // 4
                                        for e = 1, n, 4 do
                                            local pb = L[e]
                                            local px, py = pb[j], pb[j + 1]
                                            local rr = 0.0
                                            if l2 > 0 then
                                                rr = ((px - cx) * sx + (py - cy) * sy) / l2
                                                if rr < 0.0 then rr = 0.0 elseif rr > 1.0 then rr = 1.0 end
                                            end
                                            local qx, qy = cx + rr * sx - px, cy + rr * sy - py
                                            local q2 = qx * qx + qy * qy
                                            if q2 < L[e + 3] and abs(fly - L[e + 2]) < CONTACT_HEIGHT then
                                                local g = sqrt(q2) - L[e + 1]       -- (the gap to its size)
                                                if open[s] then
                                                    local c = g - mar1
                                                    if c <= 0.0 then hits = hits | (1 << s)
                                                    elseif c < clr[s] then clr[s] = c end
                                                end
                                                if open[2 + s] then
                                                    local c = g - mar2
                                                    if c <= 0.0 then hits = hits | (4 << s)
                                                    elseif c < clr[2 + s] then clr[2 + s] = c end
                                                end
                                            end
                                        end
                                        local ll = L.lin
                                        if ll and fly < CONTACT_HEIGHT then
                                            FW = FW + #ll // 2
                                            for e = 1, #ll, 2 do
                                                local pb = ll[e]
                                                local px, py = pb[j], pb[j + 1]
                                                local rr = 0.0
                                                if l2 > 0 then
                                                    rr = ((px - cx) * sx + (py - cy) * sy) / l2
                                                    if rr < 0.0 then rr = 0.0 elseif rr > 1.0 then rr = 1.0 end
                                                end
                                                local qx, qy = cx + rr * sx - px, cy + rr * sy - py
                                                local g = qx * qx + qy * qy
                                                local m1, m2 = ll[e + 1] + mar1, ll[e + 1] + mar2
                                                if g <= m1 * m1 then hits = hits | (1 << s) end
                                                if g <= m2 * m2 then hits = hits | (4 << s) end
                                            end
                                        end
                                    end
                                end
                            end
                            ci = ci + 1
                            if nmates > 0 and near_mate == huge and t - t_begin >= a.mate_time then
                                local mates = a.mates
                                for e = 0, nmates - 1 do
                                    local qx = mates[4 * e + 1] + mates[4 * e + 3] * (t - t_begin) - x
                                    local qy = mates[4 * e + 2] + mates[4 * e + 4] * (t - t_begin) - y
                                    local q2 = qx * qx + qy * qy
                                    if q2 < near_mate then near_mate = q2 end
                                end
                            end
                            if hits ~= 0 and not (phase2 and survive) then
                                for s = s0, s1 do
                                    for m = 0, 2, 2 do
                                        if open[m + s] and hits & (1 << (m + s)) ~= 0 then
                                            open[m + s] = false
                                            local R = RS[m // 2 + 1][s]
                                            local b = best
                                            if won <= H and ss < 0 then
                                                local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                                                if dd < huge and (dd < b - 1.0 or not (b < huge)) then b = dd end
                                            end
                                            R.death[p] = min(ss >= 0 and lane_k or k, H)
                                            R.won[p], R.best[p], R.best2[p], R.clear[p] = won, b, best2, clr[m + s]
                                            close(R, p, dev, ndev, back, near_mate, sum_dd, n_dd, off)
                                            if m == 0 then n1 = n1 - 1 else n2 = n2 - 1 end
                                        end
                                    end
                                end
                                if n1 + n2 == 0 then
                                    alive = false
                                    break
                                end
                            end
                            if phase2 and survive and k >= won + SURVIVE_STEPS then
                                alive = false
                                break
                            end
                            if not phase2 and ex0 <= x and x <= ex1 and ey0 <= y and y <= ey1
                                    and (not er2 or (x - ecx) * (x - ecx) + (y - ecy) * (y - ecy) <= er2) then
                                won = min(k, H)
                                if has_next then
                                    phase2 = true
                                    dirs, gw, gh, pdir = dirs_of(a.pdir2, nd), dw2, dh2, a.pdir2
                                else
                                    alive = false
                                    break
                                end
                            end
                            if npo > 0 then
                                local pm_ax, pm_ay, pm_bx, pm_by = a.pm_ax, a.pm_ay, a.pm_bx, a.pm_by
                                local p_one, p_r, p_frz, p_off = a.p_one, a.p_r, a.p_frz, a.p_off
                                local pr = min(ci, (a.npm or 1) - 1)
                                local near = pz.bk
                                if near then
                                    if l2 > PORTAL_FAR * PORTAL_FAR then near = near.all
                                    else near = near[floor(x / ENT_BUCKET) * 65536 + floor(y / ENT_BUCKET)] or NO_PORTAL end
                                end
                                FW = FW + (near and #near or npo)
                                if ports.skip >= 0 then
                                    local o = pr * npo + ports.skip + 1
                                    if hypot(x - pm_ax[o], y - pm_ay[o]) > p_r[ports.skip + 1] + 20.0
                                            and hypot(x - pm_bx[o], y - pm_by[o]) > p_r[ports.skip + 1] + 20.0 then
                                        ports.skip = -1
                                    end
                                end
                                if fly < CONTACT_HEIGHT then
                                    local back_hit = false
                                    for u = 1, near and #near or npo do
                                        local q = near and near[u] or u - 1
                                        if not (q == ports.skip or (q == ports.q and t - ports.t < 1.0) or t < p_off[q + 1]) then
                                            local moved = false
                                            local o = pr * npo + q + 1
                                            for e = 0, 1 do
                                                if e == 1 and p_one[q + 1] > 0.5 then break end
                                                local pex = (e == 0) and pm_ax[o] or pm_bx[o]
                                                local pey = (e == 0) and pm_ay[o] or pm_by[o]
                                                local rq = 0.0
                                                if l2 > 0 then
                                                    rq = ((pex - cx) * sx + (pey - cy) * sy) / l2
                                                    if rq < 0.0 then rq = 0.0 elseif rq > 1.0 then rq = 1.0 end
                                                end
                                                local qx, qy = cx + rq * sx - pex, cy + rq * sy - pey
                                                if qx * qx + qy * qy <= p_r[q + 1] * p_r[q + 1] then
                                                    if p_frz[q + 1] < 0.0 then          -- (a region of the script: no cooldown)
                                                        if ports.pend <= 0.0 then
                                                            ports.pend, ports.px, ports.py = -p_frz[q + 1], pm_bx[o], pm_by[o]
                                                            timers = true
                                                        end
                                                        break
                                                    end
                                                    ports.q, ports.t = q, t
                                                    moved = true
                                                    if pcool > 0.0 then break end           -- (spent: no teleport)
                                                    if p_one[q + 1] > 1.5 then
                                                        back_hit = true     -- (a portal that sends back: as bad as a death)
                                                        break
                                                    end
                                                    ports.q = -1
                                                    if e == 0 then x, y = pm_bx[o], pm_by[o] else x, y = pm_ax[o], pm_ay[o] end
                                                    if p_frz[q + 1] > freeze then freeze = p_frz[q + 1] end
                                                    pcool = p_frz[q + 1] + 0.5
                                                    timers = true
                                                    cx, cy = x, y
                                                    ports.skip = q
                                                    break
                                                end
                                            end
                                            if moved then break end
                                        end
                                    end
                                    if back_hit then
                                        alive = false
                                        for s = s0, s1 do
                                            for m = 0, 2, 2 do
                                                if open[m + s] then
                                                    open[m + s] = false
                                                    local R = RS[m // 2 + 1][s]
                                                    R.death[p] = min(ss >= 0 and lane_k or k, H)
                                                    R.won[p], R.best[p], R.best2[p], R.clear[p] = won, best, best2, clr[m + s]
                                                    close(R, p, dev, ndev, back, near_mate, sum_dd, n_dd, off)
                                                end
                                            end
                                        end
                                        n1, n2 = 0, 0
                                        break
                                    end
                                end
                            end
                            bx, by, cx, cy = cx, cy, x, y
                        end
                    end
                    -- end of the step (nothing to measure when every result has ended)
                    if n1 + n2 == 0 or ss >= 0 then
                        -- (in a lane: the progress is measured at its exit)
                    elseif phase2 and alive then
                        local dd = dist_to_end(x, y, dist2, dw2, dh2, gox, goy, cell)
                        if dd < huge and dd < best2 then best2 = dd end
                    elseif won <= H then
                        local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                        if dd < huge and (dd < best - 1.0 or not (best < huge)) then best = dd end
                    else
                        local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                        off = not (dd < huge)
                        if dd < huge then
                            sum_dd = sum_dd + dd
                            n_dd = n_dd + 1
                            if pace_step >= 0.0 and k < H then
                                dev = dev + abs((d_begin - dd) - pace_step * (k + 1))
                                ndev = ndev + 1
                                if dd < prev_dd then prev_dd = dd elseif dd - prev_dd > back then back = dd - prev_dd end
                            end
                            if dd < best - 1.0 or not (best < huge) then best = dd end
                        end
                    end
                end
            end
            if a.final and p == 1 then
                RS.final = {x = x, y = y, facing = facing, remaining = rem, turn_rate = cur, sliding = sliding, walk_angle = walk,
                            slide_move = smove, max_turn = mt, inertia = inert, walk_speed = wspeed, t = t,
                            next_check = next_check, check_x = cx, check_y = cy, walk_wait = wwait, freeze = freeze,
                            invul = invul, switch_left = max(sw_until - t, 0.0), alive = alive, fly = fly, speed_z = speed_z,
                            last_z = last_z, old_dz = old_dz, zpair = zpair, ss = ss, ss_align = align, pcool = max(pcool, 0.0),
                            pend_t = ports and max(ports.pend, 0.0) or 0.0, pend_x = ports and ports.px or 0.0, pend_y = ports and ports.py or 0.0}
            end
            if n1 + n2 > 0 then
                if ss >= 0 and alive and not (best < huge) then
                    -- (still in a lane when its simulation stops: measured where it is)
                    local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                    if dd < huge then best = dd end
                end
                if off and alive and ss < 0 and won > H then off = no_way(a, x, y) end
                -- (a plan that ends in the air is judged on its landing: kernel.lua's SAI.land)
                local land = nil
                if use_relief and alive and sliding and fly >= 1.0 and ss < 0 and freeze <= 0.0 and not phase2 and won > H then
                    land = landing(a, x, y, facing + (turn_air and rem or 0.0), smove, fly, speed_z, last_z, old_dz, Z, nm)
                end
                for s = s0, s1 do
                    for m = 0, 2, 2 do
                        if open[m + s] then
                            open[m + s] = false
                            local R = RS[m // 2 + 1][s]
                            local dies, b, out = H + 1, best, off
                            if land then
                                local dd = land[m // 2 + 1]
                                if not dd then dies = H
                                else
                                    out = land.off
                                    if dd < huge and (dd < b - 1.0 or not (b < huge)) then b = dd end
                                end
                            end
                            R.death[p], R.won[p], R.best[p], R.best2[p], R.clear[p] = dies, won, b, best2, clr[m + s]
                            close(R, p, dev, ndev, back, near_mate, sum_dd, n_dd, out)
                        end
                    end
                end
            end
            s0, s1 = redo, redo
        end
        if nm > 1 then
            -- (a plan that lives with the first margin in every scenario: the second margin's results are not wanted)
            local lives = true
            for s = 1, nsc do if RS[1][s].death[p] <= H then lives = false end end
            if lives then
                nm = 1
                RS.both = false
            end
        end
    end
    RS.work = spent + FW - w_start
    return RS
end
