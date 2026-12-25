-- slide_ai : module for MEC, version 9 (made by tools/build_module.py from the files named below: change those, not this)
-- AI heroes for the slide maps. After MEC's own script in the map; the map's data (SAI.DATA) before or after this file.
-- Without data for the map it does nothing. License: public domain (Unlicense). See README.md.

do -- kernel.lua
-- slide_ai in the map: the planner's kernel (port of slide_ai_v2/slide_ai/fast_planner._simulate_py).
-- Simulates each plan of a decision: the hero's slide and walk tick by tick (7.5 ms), the ground and the monsters at each
-- contact check (20 ms, as MEC). Everything of the Python kernel: ground codes and their kinds, turn physics, walking
-- model, patrolling and straight-line monsters, arrival and next goal (or SURVIVE), distance to the goal, clearance,
-- regulated pace, distance to the other heroes, lanes (slides.py), relief and flight (relief.py), jump pads, portals.
-- Arrays are 1-based Lua tables, 2D ones flattened (row major); the terrain codes are strings, one byte a cell.

SAI = rawget(_G, "SAI") or {}

-- The engine's own coroutines (its jobs spread over the ticks). Warcraft runs the map's code inside its own coroutines:
-- coroutine.isyieldable() is true there too, and a yield from them is an error ("attempt to yield from blizzard
-- coroutine"): only the engine's coroutines may yield (SAI.yieldable), those made by SAI.cocreate.
if not SAI.cocreate then
    local ours = setmetatable({}, {__mode = "k"})
    SAI.cocreate = function(f)
        local co = coroutine.create(f)
        ours[co] = true
        return co
    end
    SAI.yieldable = function()
        local co = coroutine.running()
        return co ~= nil and ours[co] == true
    end
end

-- (the kernel's work since the start, in its units: a contact check of a plan, the monsters and lines it looks at)
local KW = 0
function SAI.kwork() return KW end

-- sin, cos, atan and exp made of + - * / only: the C library's may round the last bit otherwise on another system (Windows,
-- Mac) or processor, and in a game with several players one bit is enough: other plans on that computer, a
-- desynchronisation (tools/desync_test.py). x ^ 2 is the C library's too (pow): written as a product everywhere.
do
    local N = 4096
    local PI = 3.14159265358979323846
    local C, S = {}, {}                             -- the cosine and sine of i / N turns
    local function series(x)                        -- (|x| <= pi / 4)
        local q = x * x
        return 1.0 - q / 2.0 * (1.0 - q / 12.0 * (1.0 - q / 30.0 * (1.0 - q / 56.0 * (1.0 - q / 90.0 * (1.0 - q / 132.0))))),
            x * (1.0 - q / 6.0 * (1.0 - q / 20.0 * (1.0 - q / 42.0 * (1.0 - q / 72.0 * (1.0 - q / 110.0 * (1.0 - q / 156.0))))))
    end
    for i = 0, N - 1 do
        local quarter = (i + N // 8) // (N // 4)
        local c, s = series((i - quarter * (N // 4)) * (2.0 * PI / N))
        quarter = quarter % 4
        if quarter == 1 then c, s = -s, c elseif quarter == 2 then c, s = -c, -s elseif quarter == 3 then c, s = s, -c end
        C[i], S[i] = c, s
    end
    -- (fast.lua reads them in place: the nearest i, then the rotation by the rest h, h * h * h / 6 < 1e-10 left out)
    SAI.TRIG_COS, SAI.TRIG_SIN = C, S
    local K, STEP = N / (2.0 * PI), 2.0 * PI / N
    function SAI.cos(a)
        local q = a * K
        local i = (q + 0.5) // 1 | 0
        local h = (q - i) * STEP
        i = i & (N - 1)
        return C[i] * (1.0 - 0.5 * h * h) - S[i] * h
    end
    function SAI.sin(a)
        local q = a * K
        local i = (q + 0.5) // 1 | 0
        local h = (q - i) * STEP
        i = i & (N - 1)
        return S[i] * (1.0 - 0.5 * h * h) + C[i] * h
    end
    -- math.atan(y, x)
    function SAI.atan(y, x)
        local ax, ay = x < 0.0 and -x or x, y < 0.0 and -y or y
        if ax == 0.0 and ay == 0.0 then return 0.0 end
        local z, base = 0.0, 0.0
        local swap = ay > ax
        if swap then z = ax / ay else z = ay / ax end
        if z > 0.41421356237309503 then z, base = (z - 1.0) / (z + 1.0), PI / 4.0 end
        local q = z * z
        local r = 1.0 / 21.0
        for n = 19, 1, -2 do r = 1.0 / n - q * r end
        r = base + z * r
        if swap then r = PI / 2.0 - r end
        if x < 0.0 then r = PI - r end
        if y < 0.0 then r = -r end
        return r
    end
    function SAI.exp(x)
        x = x / 1024.0
        local r = 1.0 + x * (1.0 + x / 2.0 * (1.0 + x / 3.0 * (1.0 + x / 4.0)))
        for _ = 1, 10 do r = r * r end
        return r
    end
end
local floor, sqrt, abs, cos, sin, atan, huge = math.floor, math.sqrt, math.abs, SAI.cos, SAI.sin, SAI.atan, math.huge
local min, max = math.min, math.max
local byte = string.byte

local SLIDE_PERIOD = 0.0075
local CHECK_PERIOD = 0.02
local THIN_FROM, MCX, MCY = nil, 0.0, 0.0   -- (simulate()'s, out of its locals (Lua's limit of 200))
local ACC, BRK = 15.0, 50.0
local MAX_ORDER_TURN = 165.0
local SWITCH_HALF_TURN = 165.0
local SWITCH_HOLD = 0.5
local KEEP_ON_ANGLE = 45.0
local WALK_FACE_RATE, WALK_FACE_K, WALK_FACE_RAMP = 330.0, 8.0, 0.08
local CONTACT_HEIGHT = 100.0
local CODE_KILL = 255
local KIND_SLIDE = 0
local REL = 100
local SURVIVE_STEPS = 4
local PACE_BACK, PACE_BACK_FREE = 3.0, 40.0
local DEG = math.pi / 180.0
local MAX_FORCED_STEPS = 80         -- slides.MAX_FORCED_STEPS: steps simulated after the horizon while in a lane
local PAD_REPEAT = 1.0
local PORTAL_START_GRACE = 0.45
local TILE = 128.0
local function hypot(a, b) return sqrt(a * a + b * b) end
local ENT_BUCKET = 256.0
local ENT_BUCKETS = setmetatable({}, {__mode = "k"})
SAI.MAX_FORCED_STEPS = MAX_FORCED_STEPS
SAI.SLIDE_PERIOD, SAI.CHECK_PERIOD, SAI.REL, SAI.CODE_KILL, SAI.KIND_SLIDE = SLIDE_PERIOD, CHECK_PERIOD, REL, CODE_KILL,
    KIND_SLIDE

local function code_at(x, y, codes, w, h, pad, ox, oy, res)
    if x < ox or y < oy then
        return CODE_KILL
    end
    local i = floor((x - ox) / res + 0.5) + pad
    local j = floor((y - oy) / res + 0.5) + pad
    if i < 0 or i >= w or j < 0 or j >= h then
        return CODE_KILL
    end
    return byte(codes, j * w + i + 1)
end
SAI.code_at = code_at

local function dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
    local gx = (x - gox) / cell - 0.5
    local gy = (y - goy) / cell - 0.5
    local i0, j0 = floor(gx), floor(gy)
    local fx, fy = gx - i0, gy - j0
    local num, den, best = 0.0, 0.0, huge
    for k = 0, 3 do
        local dj, di = k // 2, k % 2
        local wgt = (di == 1 and fx or 1.0 - fx) * (dj == 1 and fy or 1.0 - fy)
        local j, i = j0 + dj, i0 + di
        local v = huge
        if j >= 0 and j < dh and i >= 0 and i < dw then
            local o = j * dw + i
            v = dist[o >> 10][(o & 1023) + 1]           -- (in blocks: engine.lua)
        end
        if v < huge then
            num = num + v * wgt
            den = den + wgt
        end
        if v < best then
            best = v
        end
    end
    if den >= 1e-6 then
        return num / max(den, 1e-12)
    end
    return best
end
SAI.dist_to_end = dist_to_end

local function rint(v)          -- numpy rint: round half to even
    local f = floor(v)
    local d = v - f
    if d > 0.5 then return f + 1 end
    if d < 0.5 then return f end
    return (f % 2 == 0) and f or f + 1
end
SAI.rint = rint

local function follow_dir(x, y, pdir, dw, dh, gox, goy, cell, nd)
    local i = floor((x - gox) / cell)
    local j = floor((y - goy) / cell)
    local dx, dy = 0.0, 0.0
    if j >= 0 and j < dh and i >= 0 and i < dw then
        local b = 2 * (j * dw + i)
        dx, dy = pdir[b + 1], pdir[b + 2]
    end
    local a = rint(atan(dy, dx) / DEG / (360.0 / nd))
    return floor(a) % nd
end
SAI.follow_dir = follow_dir

local function wrap180(r)
    if r < -180.0 then r = r + 360.0 end
    if r > 180.0 then r = r - 360.0 end
    return r
end

-- relief.z_at: GetLocationZ, bilinear between the 4 vertices (z: flat table, zw x zh)
local function z_at(x, y, Z)
    local z, zw, zh = Z[1], Z[2], Z[3]
    local fx, fy = (x - Z[4]) / TILE, (y - Z[5]) / TILE
    local i0, j0 = floor(fx), floor(fy)
    local tx, ty = fx - i0, fy - j0
    i0 = min(max(i0, 0), zw - 1)
    j0 = min(max(j0, 0), zh - 1)
    local i1, j1 = min(i0 + 1, zw - 1), min(j0 + 1, zh - 1)
    local a = z[j0 * zw + i0 + 1] * (1.0 - tx) + z[j0 * zw + i1 + 1] * tx
    local b = z[j1 * zw + i0 + 1] * (1.0 - tx) + z[j1 * zw + i1 + 1] * tx
    return a * (1.0 - ty) + b * ty
end
SAI.z_at = z_at

-- relief.gravity_pair: one update of Slide_Actions (every 2 steps)
local function gravity_pair(z_now, fly, speed_z, last_z, old_dz, g)
    local dz = z_now - last_z
    if fly > 1.0 then
        local new_speed = speed_z + g
        fly = fly + (speed_z - dz)
        if fly < 0.0 then fly = 0.0 end
        speed_z = new_speed
    else
        if dz - old_dz < g then
            speed_z = old_dz + g
            fly = -dz + speed_z
            if fly < 0.0 then fly = 0.0 end
        end
    end
    return fly, speed_z, z_now, dz
end

-- A plan that ends in the air: the flight goes on straight ahead, (ux, uy) a step, to its landing. A jump may last 5 s, three times
-- the horizon, and there is no distance over the void: the AI flew without knowing where it would come down.
-- zmax: the highest ground of the map (the part of the flight above it is skipped); nil: every step, as the companion does.
-- Returns the landing (x, y) and the pairs of steps flown, or nil (still in the air after LAND_PAIRS)
local LAND_PAIRS, LAND_ROOM, LAND_DRIFT, LAND_ROOM_MAX = 1500, 24.0, 0.06, 96.0
SAI.LAND_TIGHT = 1200.0         -- units: what a landing costs without good ground before and behind it (land_room)
function SAI.land(x, y, ux, uy, Z, fly, speed_z, last_z, old_dz, g, zmax)
    local n = 0
    if zmax and fly > 1.0 and g < 0.0 then
        local over, b = fly + last_z - zmax - 1.0, speed_z - 0.5 * g
        if over > 0.0 then
            local m = min(floor((-b - sqrt(b * b - 2.0 * g * over)) / g) - 1, LAND_PAIRS - 1)
            if m > 0 then
                local height = fly + last_z + m * speed_z + 0.5 * g * m * (m - 1)
                last_z = z_at(x + (2 * m - 1) * ux, y + (2 * m - 1) * uy, Z)
                x, y, fly, speed_z, n = x + 2 * m * ux, y + 2 * m * uy, height - last_z, speed_z + m * g, m
            end
        end
    end
    local flown = 0
    while n < LAND_PAIRS do
        n, flown = n + 1, flown + 1
        local z_now = z_at(x + ux, y + uy, Z)
        x, y = x + 2.0 * ux, y + 2.0 * uy
        fly, speed_z, last_z, old_dz = gravity_pair(z_now, fly, speed_z, last_z, old_dz, g)
        if fly < 1.0 then return x, y, n, flown end
    end
    return nil, nil, n, flown
end

-- the ground wanted before and behind a landing after n pairs of steps, in steps: more of it the longer the flight
function SAI.land_room(n, smove)
    return min(LAND_ROOM + LAND_DRIFT * n * 2.0 * abs(smove), LAND_ROOM_MAX) / max(abs(smove), 1e-9)
end

-- a: the decision's arguments (see planner.lua, run); returns a table of per-plan results:
-- death, won, best, best2, clear, executed (P x H flat), dev, mate, endd, off, slid, near
-- Optional (absent: none): relief (zgrid, zw, zh, zox, zoy, zg, turn_air, use_relief), lanes (ns, s_ang, s_mv, s_cta,
-- s_box: ns x 4, nbe, s_ent: nbe x 5, nbx, s_ext: nbx x 5), jump pads (nq, npr, pad_x, pad_y: npr x nq, pad_r, pad_j,
-- pad_free), portals (np, p_one, p_r, p_frz, p_off, npm, pm_ax, pm_ay, pm_bx, pm_by: npm x np).
-- Flat tables row major, 1-based.
function SAI.simulate(a)
    local plans, P, H = a.plans, a.P, a.H
    local hero = a.hero
    local codes, wcodes, wide = a.codes, a.wcodes, a.wide
    local cw, ch, pad, ox, oy, res = a.cw, a.ch, a.pad, a.ox, a.oy, a.res
    local kind_t, move_t, turn_t, inertia_t, walk_t = a.kind_t, a.move_t, a.turn_t, a.inertia_t, a.walk_t
    local dist, pdir, dw, dh, gox, goy, cell = a.dist, a.pdir, a.dw, a.dh, a.gox, a.goy, a.cell
    local dist2, pdir2, dw2, dh2 = a.dist2, a.pdir2, a.dw2 or a.dw, a.dh2 or a.dh
    local en = a.endr           -- (x0, y0, x1, y1; a body: and the disc inside, x, y, r2)
    local has_next = a.has_next
    local end2 = a.end2
    local m_start, m_x, m_y, m_r, m_z = a.m_start, a.m_x, a.m_y, a.m_r, a.m_z
    local l_start, l_x, l_y, l_r = a.l_start, a.l_x, a.l_y, a.l_r
    local decision_ticks, nd = a.decision_ticks, a.nd
    local walk_delay, clear_cap, walk_free, walk_rate = a.walk_delay, a.clear_cap, a.walk_free, a.walk_rate
    local mates, nmates, mate_time = a.mates or {}, a.nmates or 0, a.mate_time or 1.0
    local pace_step = a.pace_step or -1.0
    THIN_FROM = SAI.THIN_FROM                   -- (mt.lua: the far monsters looked at every SAI.THIN_EVERY checks)
    local r_off = a.r_off or 0.0                -- (the monsters' sizes: the tables' made smaller by that (planner SHARE_MT))
    -- relief
    local use_relief = a.use_relief and true or false
    local Z = use_relief and {a.zgrid, a.zw, a.zh, a.zox, a.zoy} or nil
    local zg = a.zg
    local turn_air = a.turn_air and true or false
    -- lanes
    local ns, nbe, nbx = a.ns or 0, a.nbe or 0, a.nbx or 0
    local s_ang, s_mv, s_cta = a.s_ang, a.s_mv, a.s_cta
    -- jump pads
    local nq, npr = a.nq or 0, a.npr or 1
    -- portals
    local npo, npm = a.np or 0, a.npm or 1
    local last_check = #m_start - 2
    local R = {death = {}, won = {}, best = {}, best2 = {}, clear = {}, executed = {}, dev = {}, mate = {}, endd = {},
               off = {}, slid = {}, near = {}}
    local death, won, executed = R.death, R.won, R.executed
    local t_begin = hero[12]
    local d_begin = dist_to_end(hero[1], hero[2], dist, dw, dh, gox, goy, cell)
    if not (d_begin < huge) then
        pace_step = -1.0
    end
    local survive0 = has_next and end2[1] > end2[3]
    local extra = ns > 0 and (a.max_forced or MAX_FORCED_STEPS) or 0     -- (a.max_forced: the quick decision's, shorter)
    local yield_every = a.yield_every            -- (in a search spread over the ticks: give the hand back so often)
    -- (by the work done: each contact check counts the monsters, portals and pads it looks at; yield_every is the
    -- number of plans of an ordinary level a piece holds: SAI.CHECK_WORK units each)
    local step_budget = yield_every and yield_every * (SAI.PLAN_WORK or 600) or nil
    -- (a.work_cap: the quick decision's budget, in the same units: the plans after it is spent are not simulated, they
    -- count as dead at once; the same work on every computer)
    local work_cap = a.work_cap
    -- (the work is counted when there is a budget or a cap; the hand is given back only with a budget, in the engine's
    -- own coroutines: no "infinite" budget (in Warcraft's Lua such a comparison made the kernel yield))
    local steps_done = 0
    -- the entries the point is inside (bit s: lane s)
    -- (the entries by buckets of ENT_BUCKET units: only those of the point's bucket are looked at; the same bits)
    local s_ent = a.s_ent
    local ebk = nil
    if nbe > 8 then
        ebk = ENT_BUCKETS[s_ent]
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
            ENT_BUCKETS[s_ent] = ebk
        end
    end
    local function entries_in(x, y)
        local bits = 0
        if ebk then
            local l = ebk[floor(x / ENT_BUCKET) * 65536 + floor(y / ENT_BUCKET)]
            if l then
                for _, o in ipairs(l) do
                    if s_ent[o + 1] <= x and x <= s_ent[o + 3] and s_ent[o + 2] <= y and y <= s_ent[o + 4]
                            and s_ent[o + 5] < 62 then
                        bits = bits | (1 << floor(s_ent[o + 5]))
                    end
                end
            end
            return bits
        end
        for b = 0, nbe - 1 do
            local o = 5 * b
            if s_ent[o + 1] <= x and x <= s_ent[o + 3] and s_ent[o + 2] <= y and y <= s_ent[o + 4] and s_ent[o + 5] < 62 then
                bits = bits | (1 << floor(s_ent[o + 5]))
            end
        end
        return bits
    end
    for p = 1, P do
        if (work_cap and steps_done >= work_cap) or (a.plan_limit and p > a.plan_limit) then
            for q = p, P do
                death[q], won[q] = 1, H + 1
                for k = 1, H do executed[(q - 1) * H + k] = plans[(q - 1) * H + k] end
                R.best[q], R.best2[q], R.clear[q], R.dev[q], R.mate[q] = huge, huge, 0.0, 0.0, huge
                R.endd[q], R.off[q], R.slid[q], R.near[q] = huge, false, false, 0.0
            end
            R.capped = P - p + 1
            break
        end
        if step_budget and steps_done >= step_budget and SAI.yieldable() then
            steps_done = 0
            coroutine.yield()
        end
        death[p], won[p] = H + 1, H + 1
        local x, y, facing, rem, cur = hero[1], hero[2], hero[3], hero[4], hero[5]
        local sliding = hero[6] > 0.5
        local walk = hero[7]                    -- nan: no walking order (nan ~= nan)
        local smove, mt, inert, wspeed = hero[8], hero[9], hero[10], hero[11]
        local t, next_check, cx, cy = hero[12], hero[13], hero[14], hero[15]
        MCX, MCY = cx, cy                       -- (the hero at the last check the monsters were looked at: THIN_FROM)
        local best = hero[16]
        local fly, speed_z, last_z, old_dz, zpair = hero[17], hero[18], hero[19], hero[20], floor(hero[21])
        local wwait = hero[22]
        local wturn = 1.0
        local freeze, invul = hero[23], hero[24]
        local pcool = hero[27]
        local sw_until = t + hero[28]
        local pfree = {}
        for q = 1, nq do pfree[q] = a.pad_free[q] end
        local p_skip = -1
        local c_q, c_t = -1, -1e9
        -- (a region of the map's script that teleports (p_frz < 0): -p_frz s after the hero entered it, which goes on
        -- meanwhile: {s left, x, y})
        local pend = {hero[29] or 0.0, hero[30] or 0.0, hero[31] or 0.0}
        for q = 0, npo - 1 do
            local pm_ax, pm_ay, pm_bx, pm_by, p_r, p_one = a.pm_ax, a.pm_ay, a.pm_bx, a.pm_by, a.p_r, a.p_one
            if a.p_frz[q + 1] >= 0.0 and (hypot(x - pm_ax[q + 1], y - pm_ay[q + 1]) < p_r[q + 1] + 5.0
                    or (p_one[q + 1] < 0.5 and hypot(x - pm_bx[q + 1], y - pm_by[q + 1]) < p_r[q + 1] + 5.0)) then
                pcool = max(pcool, PORTAL_START_GRACE + freeze)
            end
        end
        local ss = floor(hero[25])
        if ss >= ns then ss = -1 end                  -- (a lane of another level's data: none here)
        local lane_k = 0
        local align = hero[26] > 0.5
        local s_in = (ns > 0) and entries_in(x, y) or 0
        local act = 0
        local ang = 0.0
        local do_order = true
        local cur_dist, cur_dir, cdw, cdh = dist, pdir, dw, dh
        local phase2 = false
        local survive = survive0
        local best2 = huge
        local clear = clear_cap
        local alive = true
        local ci = 0
        local near_mate = huge
        local dev, ndev, back, prev_dd = 0.0, 0, 0.0, d_begin
        local near_n, n_checks = 0, 0
        local off, slid = false, false
        local sum_dd, n_dd = 0.0, 0
        local base = (p - 1) * H
        for k = 0, H + extra - 1 do
            if k >= H then
                if ss < 0 or not alive then break end       -- (after the horizon: only the end of a lane)
            else
                act = plans[base + k + 1]
                -- (one variable for the half turn of backward ice and the pace's retreat, as in the Python kernel: the
                -- retreat is reset at each step there too)
                back = (sliding and smove < 0.0) and nd // 2 or 0
                if act == -1 then
                    act = (follow_dir(x, y, cur_dir, cdw, cdh, gox, goy, cell, nd) + back) % nd
                elseif act >= REL then
                    act = (follow_dir(x, y, cur_dir, cdw, cdh, gox, goy, cell, nd) + act - REL + back) % nd
                end
                executed[base + k + 1] = act
            end
            if alive then
                if k < H then
                    ang = act * 360.0 / nd
                    if act == nd then
                        if not sliding then walk = 0 / 0 end
                    elseif sliding then
                        do_order = true
                        if ss >= 0 then                 -- in a lane: clicks ignored, unless the lane has a free angle
                            local cta = s_cta[ss + 1]
                            if cta > 0.0 and not align then
                                local rl = wrap180((ang % 360.0) - s_ang[ss + 1])
                                if abs(rl) > cta then
                                    ang = s_ang[ss + 1] + (rl > 0.0 and cta or -cta)
                                end
                            else
                                do_order = false
                            end
                        end
                        if do_order and mt > 0 then
                            local r = wrap180((ang % 360.0) - (facing % 360.0))
                            if not (t < sw_until and abs(r) >= SWITCH_HALF_TURN) then
                                if r > MAX_ORDER_TURN then r = MAX_ORDER_TURN elseif r < -MAX_ORDER_TURN then r = -MAX_ORDER_TURN end
                                rem = (abs(r) < 0.01) and 0.0 or r
                            end
                        end
                    else
                        if walk_rate > 0.0 then
                            local ref = (walk ~= walk) and facing or walk
                            local dr = (ang - ref) % 360.0
                            if dr > 180.0 then dr = 360.0 - dr end
                            if walk ~= walk or dr > 0.5 then
                                wwait = walk_delay + max(dr - walk_free, 0.0) / walk_rate
                                wturn = 0.0
                            end
                        elseif walk ~= walk then
                            wwait = walk_delay
                        end
                        walk = ang
                    end
                end
                for _ = 1, decision_ticks do
                    t = t + SLIDE_PERIOD
                    local z_now = 0.0
                    if use_relief and sliding then
                        z_now = z_at(x, y, Z)
                    end
                    local abs_cap = min(abs(rem), abs(mt))
                    if sliding and rem ~= 0.0 and abs_cap > 0.05 and (fly < 1.0 or turn_air)
                            and not (ss >= 0 and s_cta[ss + 1] <= 0.0) then
                        local ine = inert > 0 and inert or 1.0
                        local sens = (rem * mt > 0) and 1.0 or -1.0
                        local max_sq = mt * mt
                        local max_change = max_sq / (2.0 * ACC * ine)
                        local bc = max_sq / (2.0 * BRK * ine)
                        local brake_turn = -bc / 2.0 + sqrt(bc * bc / 4.0 + 2.0 * bc * abs(rem))
                        local aimed = sens * min(abs(mt), brake_turn)
                        local diff = aimed - cur
                        local new
                        if abs(diff) <= max_change then new = aimed
                        else new = cur + (diff > 0 and max_change or -max_change) end
                        local step
                        if sens > 0 then step = min(new, abs_cap) else step = max(new, -abs_cap) end
                        cur = step
                        local r2 = rem - step
                        rem = (abs(r2) < 0.01) and 0.0 or r2
                        facing = (facing + step) % 360.0
                    end
                    local walking = (not sliding) and walk == walk
                    local rad
                    if walking and walk_rate > 0.0 then
                        local dr = (walk - facing) % 360.0
                        if dr > 180.0 then dr = dr - 360.0 end
                        local tr = min(WALK_FACE_RATE * min(1.0, wturn / WALK_FACE_RAMP), WALK_FACE_K * abs(dr)) * SLIDE_PERIOD
                        wturn = wturn + SLIDE_PERIOD
                        if abs(dr) <= tr or abs(dr) < 0.3 then facing = walk
                        else facing = (facing + (dr > 0.0 and tr or -tr)) % 360.0 end
                        rad = walk * DEG
                    else
                        if walking then facing = walk end
                        rad = facing * DEG
                    end
                    local d = sliding and smove or (walking and wspeed * SLIDE_PERIOD or 0.0)
                    if walking and wwait > 0.0 then
                        wwait = wwait - SLIDE_PERIOD
                        d = 0.0
                    end
                    if freeze > 0.0 then
                        freeze = freeze - SLIDE_PERIOD
                        d = 0.0                         -- (FREEZE_ON_FOOT_FIX is off in the project)
                    end
                    if invul > 0.0 then invul = invul - SLIDE_PERIOD end
                    if pcool > 0.0 then pcool = pcool - SLIDE_PERIOD end
                    x = x + d * cos(rad)
                    y = y + d * sin(rad)
                    if pend[1] > 0.0 then
                        pend[1] = pend[1] - SLIDE_PERIOD
                        if pend[1] <= 0.0 then
                            x, y = pend[2], pend[3]
                            cx, cy = x, y
                        end
                    end
                    if ns > 0 and not sliding and d > 0.0 then
                        s_in = entries_in(x, y)         -- (walking into an entry: not taken, nor later)
                    end
                    if ns > 0 and sliding then
                        local new_in = entries_in(x, y)
                        local entered = new_in & ~s_in
                        s_in = new_in
                        if ss < 0 then
                            for s = 0, min(ns, 62) - 1 do
                                if (entered >> s) & 1 == 1 then
                                    ss = s
                                    lane_k = k
                                    -- (a lane is no way back: what the plan comes near before it counts no more, only
                                    -- where the lane lets it out and after; else a plan grazing a target, then carried
                                    -- far away by the lane, scored as well as one that stays: the AI went to and fro
                                    -- through a lane next to a body it could not quite reach)
                                    if not SAI.LANE_KEEPS_BEST then best = huge end
                                    smove = s_mv[s + 1]
                                    if s_cta[s + 1] > 0.0 then
                                        rem = wrap180(s_ang[s + 1] - (facing % 360.0))
                                        align = true
                                    else
                                        rem, cur = 0.0, 0.0
                                        facing = s_ang[s + 1]
                                        align = false
                                    end
                                    break
                                end
                            end
                        else
                            if align then
                                local ra = wrap180(s_ang[ss + 1] - (facing % 360.0))
                                if rem == 0.0 or abs(ra) <= 0.5 then align = false end
                            end
                            local o, s_box = 4 * ss, a.s_box
                            if not (s_box[o + 1] <= x and x <= s_box[o + 3] and s_box[o + 2] <= y and y <= s_box[o + 4]) then
                                alive = false               -- left the lane by its side
                                death[p] = min(lane_k, H)
                                break
                            end
                            local out_now = false
                            local s_ext = a.s_ext
                            for b = 0, nbx - 1 do
                                local e = 5 * b
                                if floor(s_ext[e + 5]) == ss and s_ext[e + 1] <= x and x <= s_ext[e + 3]
                                        and s_ext[e + 2] <= y and y <= s_ext[e + 4] then
                                    out_now = true
                                    break
                                end
                            end
                            if out_now then
                                ss = -1
                                align = false
                            end
                        end
                    end
                    if use_relief and sliding then
                        zpair = zpair + 1
                        if zpair >= 2 then
                            zpair = 0
                            fly, speed_z, last_z, old_dz = gravity_pair(z_now, fly, speed_z, last_z, old_dz, zg)
                        end
                    end
                    if t >= next_check then
                        next_check = next_check + CHECK_PERIOD
                        if fly < 1.0 and ss < 0 then
                            local code = code_at(x, y, sliding and codes or wcodes, cw, ch, pad, ox, oy, res)
                            if sliding then
                                n_checks = n_checks + 1
                                if code_at(x, y, wide, cw, ch, pad, ox, oy, res) == CODE_KILL then
                                    near_n = near_n + 1
                                end
                            end
                            if code == CODE_KILL then
                                alive = false
                                death[p] = min(k, H)
                                break
                            end
                            if kind_t[code + 1] == KIND_SLIDE then
                                if (sliding and smove < 0.0) ~= (move_t[code + 1] < 0.0) then
                                    facing = (facing + 180.0) % 360.0
                                    sw_until = t + SWITCH_HOLD
                                end
                                smove, mt, inert = move_t[code + 1], turn_t[code + 1], inertia_t[code + 1]
                                if not sliding then
                                    sliding = true
                                    rem, cur = 0.0, 0.0
                                    if use_relief then
                                        last_z = z_at(x, y, Z) + fly
                                    end
                                end
                            else
                                if sliding then
                                    sliding = false
                                    walk = 0 / 0
                                    if smove < 0.0 then
                                        facing = (facing + 180.0) % 360.0
                                    elseif act ~= nd and abs(rem) <= KEEP_ON_ANGLE then
                                        -- (the last order is not STOP: commands.lua gives it to the hero again, it walks on)
                                        walk = (facing + rem) % 360.0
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
                        end
                        local sx, sy = x - cx, y - cy
                        local l2 = sx * sx + sy * sy
                        -- jump pads: touched, oldDiffZ = their strength; the next gravity_pair takes off
                        if fly < CONTACT_HEIGHT and nq > 0 then
                            local pq = min(ci, npr - 1)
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
                        end
                        local hit = false
                        local cw = 4 + (m_start[min(ci, last_check) + 2] or 0)
                            - (m_start[min(ci, last_check) + 1] or 0) + (l_start[min(ci, last_check) + 2] or 0)
                            - (l_start[min(ci, last_check) + 1] or 0) + 3 * npo + nq
                        KW = KW + cw                    -- (the work done, counted: SAI.kwork())
                        if step_budget or work_cap then
                            steps_done = steps_done + cw
                            -- (a long plan, prolonged in a lane: the hand given back in its middle too; its state is
                            -- this coroutine's)
                            if step_budget and steps_done >= 2 * step_budget and not SAI.NO_MID_YIELD
                                    and SAI.yieldable() then
                                steps_done = 0
                                -- (MCX, MCY: the module's, kept for this plan across the other coroutines' runs)
                                R.mcx, R.mcy = MCX, MCY
                                coroutine.yield()
                                MCX, MCY = R.mcx, R.mcy
                            end
                        end
                        if ci > last_check and a.mt_extend then
                            -- (beyond the horizon, in a lane: the monsters' table made further, as far as needed)
                            a.mt_extend(ci + 1)
                            last_check = #m_start - 2
                        end
                        local cl = min(ci, last_check)
                        local e0, e1 = m_start[cl + 1], m_start[cl + 2]
                        local f0, f1 = l_start[cl + 1], l_start[cl + 2]
                        if ci > cl then e1, f1 = e0, f0 end
                        ci = ci + 1
                        -- (the monsters looked at every thin_every checks only past thin_from (mt.lua): the hero's
                        -- way since the last of them)
                        if THIN_FROM and ci > THIN_FROM then
                            if (ci - THIN_FROM) % (SAI.THIN_EVERY or 2) == 0 then
                                cx, cy = MCX, MCY
                                sx, sy = x - cx, y - cy
                                l2 = sx * sx + sy * sy
                                MCX, MCY = x, y
                            end
                        elseif THIN_FROM then
                            MCX, MCY = x, y
                        end
                        if invul > 0.0 then
                            e1, f1 = e0, f0
                        elseif fly >= CONTACT_HEIGHT then
                            f1 = f0
                        end
                        for e = e0 + 1, e1 do
                            if abs(fly - m_z[e]) < CONTACT_HEIGHT then
                                local px, py = m_x[e], m_y[e]
                                local rr = 0.0
                                if l2 > 0 then
                                    rr = ((px - cx) * sx + (py - cy) * sy) / l2
                                    if rr < 0.0 then rr = 0.0 elseif rr > 1.0 then rr = 1.0 end
                                end
                                local qx, qy = cx + rr * sx - px, cy + rr * sy - py
                                local q2 = qx * qx + qy * qy
                                local mr = m_r[e] + r_off
                                if q2 <= mr * mr then
                                    hit = true
                                    break
                                end
                                if clear_cap > 0.0 and q2 < (mr + clear_cap) * (mr + clear_cap) then
                                    local c = sqrt(q2) - mr
                                    if c < clear then clear = c end
                                end
                            end
                        end
                        if not hit then
                            for e = f0 + 1, f1 do
                                local px, py = l_x[e], l_y[e]
                                local rr = 0.0
                                if l2 > 0 then
                                    rr = ((px - cx) * sx + (py - cy) * sy) / l2
                                    if rr < 0.0 then rr = 0.0 elseif rr > 1.0 then rr = 1.0 end
                                end
                                local qx, qy = cx + rr * sx - px, cy + rr * sy - py
                                local lr = l_r[e] + r_off
                                if qx * qx + qy * qy <= lr * lr then
                                    hit = true
                                    break
                                end
                            end
                        end
                        if nmates > 0 and near_mate == huge and t - t_begin >= mate_time then
                            for e = 0, nmates - 1 do
                                local qx = mates[4 * e + 1] + mates[4 * e + 3] * (t - t_begin) - x
                                local qy = mates[4 * e + 2] + mates[4 * e + 4] * (t - t_begin) - y
                                local q2 = qx * qx + qy * qy
                                if q2 < near_mate then near_mate = q2 end
                            end
                        end
                        if hit and phase2 and survive then hit = false end
                        if hit then
                            alive = false
                            death[p] = min(ss >= 0 and lane_k or k, H)
                            break
                        end
                        if phase2 and survive and k >= won[p] + SURVIVE_STEPS then
                            alive = false
                            break
                        end
                        if not phase2 and en[1] <= x and x <= en[3] and en[2] <= y and y <= en[4]
                                and (not en[7] or (x - en[5]) * (x - en[5]) + (y - en[6]) * (y - en[6]) <= en[7]) then
                            won[p] = min(k, H)
                            if has_next then
                                phase2 = true
                                cur_dist, cur_dir, cdw, cdh = dist2, pdir2, dw2, dh2
                            else
                                alive = false
                                break
                            end
                        end
                        -- portals
                        if npo > 0 then
                        local pm_ax, pm_ay, pm_bx, pm_by = a.pm_ax, a.pm_ay, a.pm_bx, a.pm_by
                        local p_one, p_r, p_frz, p_off = a.p_one, a.p_r, a.p_frz, a.p_off
                        local pr = min(ci, npm - 1)
                        if p_skip >= 0 then
                            local o = pr * npo + p_skip + 1
                            if hypot(x - pm_ax[o], y - pm_ay[o]) > p_r[p_skip + 1] + 20.0
                                    and hypot(x - pm_bx[o], y - pm_by[o]) > p_r[p_skip + 1] + 20.0 then
                                p_skip = -1
                            end
                        end
                        if fly < CONTACT_HEIGHT and npo > 0 then
                            local back_hit = false
                            for q = 0, npo - 1 do
                                if not (q == p_skip or (q == c_q and t - c_t < 1.0) or t < p_off[q + 1]) then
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
                                                if pend[1] <= 0.0 then
                                                    pend[1], pend[2], pend[3] = -p_frz[q + 1], pm_bx[o], pm_by[o]
                                                end
                                                break
                                            end
                                            c_q, c_t = q, t
                                            if pcool > 0.0 then
                                                moved = true            -- (spent: no teleport)
                                                break
                                            end
                                            if p_one[q + 1] > 1.5 then
                                                back_hit = true         -- (a portal that sends back: as bad as a death)
                                                moved = true
                                                break
                                            end
                                            c_q = -1
                                            if e == 0 then x, y = pm_bx[o], pm_by[o] else x, y = pm_ax[o], pm_ay[o] end
                                            if p_frz[q + 1] > freeze then freeze = p_frz[q + 1] end
                                            pcool = p_frz[q + 1] + 0.5
                                            p_skip = q
                                            moved = true
                                            break
                                        end
                                    end
                                    if moved then break end
                                end
                            end
                            if back_hit then
                                alive = false
                                death[p] = min(ss >= 0 and lane_k or k, H)
                                break
                            end
                        end
                        end
                        cx, cy = x, y
                    end
                end
                -- end of the step
                if ss >= 0 then
                    -- (in a lane: the progress is measured at its exit)
                elseif phase2 and alive then
                    local dd = dist_to_end(x, y, dist2, dw2, dh2, gox, goy, cell)
                    if dd < huge and dd < best2 then best2 = dd end
                elseif death[p] <= H or won[p] <= H then
                    if won[p] <= H then
                        local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                        if dd < huge and (dd < best - 1.0 or not (best < huge)) then best = dd end
                    end
                else
                    if sliding then slid = true end
                    local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
                    off = not (dd < huge)
                    if dd < huge then
                        sum_dd = sum_dd + dd
                        n_dd = n_dd + 1
                    end
                    if pace_step >= 0.0 and dd < huge and k < H then
                        dev = dev + abs((d_begin - dd) - pace_step * (k + 1))
                        ndev = ndev + 1
                        if dd < prev_dd then
                            prev_dd = dd
                        elseif dd - prev_dd > back then
                            back = dd - prev_dd
                        end
                    end
                    if dd < huge and (dd < best - 1.0 or not (best < huge)) then best = dd end
                end
            end
        end
        if a.final and p == 1 then
            -- (planner:project: where the hero is at the end of this plan, to start a search from there)
            R.final = {x = x, y = y, facing = facing, remaining = rem, turn_rate = cur, sliding = sliding, walk_angle = walk,
                       slide_move = smove, max_turn = mt, inertia = inert, walk_speed = wspeed, t = t,
                       next_check = next_check, check_x = cx, check_y = cy, walk_wait = wwait, freeze = freeze,
                       invul = invul, switch_left = max(sw_until - t, 0.0), alive = alive, fly = fly, speed_z = speed_z,
                       last_z = last_z, old_dz = old_dz, zpair = zpair, ss = ss, ss_align = align, pcool = max(pcool, 0.0)}
        end
        if ss >= 0 and alive and not (best < huge) then
            -- (still in a lane when its simulation stops: measured where it is)
            local dd = dist_to_end(x, y, dist, dw, dh, gox, goy, cell)
            if dd < huge then best = dd end
        end
        if use_relief and alive and sliding and fly >= 1.0 and ss < 0 and freeze <= 0.0 and not phase2 and death[p] > H
                and won[p] > H then
            local r = (facing + (turn_air and rem or 0.0)) * DEG
            local ux, uy = smove * cos(r), smove * sin(r)
            local lx, ly, n = SAI.land(x, y, ux, uy, Z, fly, speed_z, last_z, old_dz, zg)
            if lx then
                local function deadly(k)
                    return code_at(lx + k * ux, ly + k * uy, a.codes, cw, ch, pad, ox, oy, res) == CODE_KILL
                end
                if deadly(0.0) then
                    death[p] = H
                else
                    local dd, room = dist_to_end(lx, ly, dist, dw, dh, gox, goy, cell), SAI.land_room(n, smove)
                    if deadly(-room) or deadly(room) then dd = dd + SAI.LAND_TIGHT end
                    off = not (dd < huge)
                    if dd < huge and (dd < best - 1.0 or not (best < huge)) then best = dd end
                end
            end
        end
        R.best[p], R.best2[p], R.clear[p] = best, best2, clear
        R.dev[p] = ndev > 0 and (dev / ndev + PACE_BACK * max(back - PACE_BACK_FREE, 0.0)) or 0.0
        R.mate[p] = sqrt(near_mate)
        R.endd[p] = n_dd > 0 and sum_dd / n_dd or huge
        R.off[p] = off
        R.slid[p] = slid
        R.near[p] = n_checks > 0 and near_n / n_checks or 0.0
    end
    R.work = steps_done
    return R
end
end

do -- fast.lua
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
end

do -- planner.lua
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
local NO_WAY = -5e5
local LOST = 2e5                -- cost of a plan that ends on ground from which there is no way to the goal, while there is one from here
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

local ZEROS = setmetatable({}, {__index = function() return 0.0 end, __newindex = function() error("ZEROS") end})
local ZERO_BLOCKS = setmetatable({}, {__index = function() return ZEROS end})           -- (a field: blocks, engine.lua)

-- goal: {dist, pdir, dw, dh, gox, goy, cell, endr}; nxt: the same for the next goal, "survive" (after the finish the plan
-- has only to stay alive), or nil
function P_:set_goal(goal, nxt)
    if goal ~= self.goal then
        if not self.goal or goal.dist ~= self.goal.dist then self.near_d = nil end              -- (watch_progress: from now on)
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
            -- (0 everywhere: a table of every cell was filled here, up to 30 ms at once on the big levels)
            self.next = {dist = ZERO_BLOCKS, pdir = ZEROS, dw = goal.dw, dh = goal.dh, endr = {1e18, 1e18, -1e18, -1e18},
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
    -- (on foot near the goal, turning back to it was worth more than the way left: the hero stood 65 units from it for the rest of the
    -- game, the lava version of Murloc Slide level 2, 2026-12-23)
    local before = self.last_dir
    if not paced and not chained and not env.sliding and self.stay_bonus <= 0.0 and env.best_dist < P_.WAIT_NEAR then before = nil end
    for p = 1, plans.P do
        local best = R.best[p]
        -- (no way to the goal from there: very bad, but better than the latest of the deaths, -1e7 + step * 1e4: it was -1e9, and
        -- the plan taken at a dead end died at once instead of living on: fast_planner.NO_WAY, 2026-12-22)
        local progress = best < huge and -best or NO_WAY
        -- (a passage nobody comes back through between the hero and somebody behind it (support.lua, gate_hold): the plan that comes near
        -- him, then goes through, is worth no more than one that has no way to him)
        -- (nor the plan that ends, or whose jump comes down, on an island the goal is out of reach of: Doodad Slide level 3, the platform
        -- from which the second meteor cannot be fetched: the AI was "nearer" to it there, and stayed for the rest of the game, 2026-12-24)
        if R.off[p] and self.this_side then progress = NO_WAY
        elseif R.off[p] == "lost" and env.best_dist < huge then progress = progress - LOST end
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
            if before ~= nil then
                seq[1] = before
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
                if j == 2 and before ~= nil then st = st * 2 end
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
        -- (a place near, on foot: a plan that stands, then goes there was worth one that goes at once, and as each search starts from
        -- where the plan played leads, the hero stood 170 units from a meteor for the rest of the game: DS level 3, 2026-12-23)
        if not paced and not chained and not env.sliding and self.stay_bonus <= 0.0 and env.best_dist < P_.WAIT_NEAR then
            local base, lead = (p - 1) * H, 0
            while lead < H and ex[base + lead + 1] == nd do lead = lead + 1 end
            progress = progress - P_.WAIT_COST * lead
        end
        -- (on foot, a plan that arrives 1.3 s from now was worth one that arrives at once: at the finish of Slide Is Magic level 6 the
        -- hero walked to and fro beside it, 2026-12-23)
        if chained and not paced and not env.sliding then arrived = arrived - P_.ARRIVE_EARLY * min(R.won[p], H) end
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
        if R.death[p] <= sight and self.trade and R.won[p] <= H then
            sc[p] = 6e4 - R.won[p]              -- (the body touched, then the AI dies: support.lua, TRADE_AFTER)
        elseif R.death[p] <= sight then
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
            max(env.pcool or 0.0, 0.0), env.switch_left or 0.0, env.pend_t or 0.0, env.pend_x or 0.0, env.pend_y or 0.0}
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
    if sp == 0.0 then               -- (turning round a still one: centre, radius, degrees per second)
        local a = y2 * (t + ph) * (3.14159265358979323846 / 180.0)
        return x1 + x2 * SAI.cos(a), y1 + x2 * SAI.sin(a)
    end
    local L = sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1))
    local T = L / sp
    local u = (t + ph) % (2.0 * T)
    local s = (u < T and u or 2.0 * T - u) / T
    return x1 + s * (x2 - x1), y1 + s * (y2 - y1)
end
SAI.portal_mover_at = mover_at

-- calm: no monster (patrol, line, ghost) can come within reach of the hero over the horizon, no lane near: the
-- searches made less often (CALM_START); the plan played still checked at every step
function P_:calm(env)
    if self.lv.lava then return false end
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
                if qx * qx + qy * qy <= (R + lin.reach[i]) * (R + lin.reach[i]) then return false end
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
        if take and off and i <= nreal and (off[pt.k[i]] or 0.0) > env.t then take = false end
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
        f.zmax = rl.zmax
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
        if self.goal and self.goal.through_back then      -- (the way to this goal goes through the portals that send back: no longer a death)
            if not po.open then
                po.open = {}
                for q = 1, n do po.open[q] = min(po.one[q], 1.0) end
            end
            f.p_one = po.open
        end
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
        -- the ends carried by monsters: where each is at every contact check (moved: {[portal] = {[end] = {xs, ys}}}, one table a monster)
        local rows, phases, moved, C = lv.pmovers and lv.pmovers.rows, env.portal_phase, {}, 1
        if not (rows and #rows > 0 and phases and next(phases) ~= nil) and f.p_r == po.r then
            -- (none moves: fast.lua finds those near the hero)
            f.npm, f.pm_ax, f.pm_ay, f.pm_bx, f.pm_by, f.p_still = 1, po.ax, po.ay, po.bx, po.by, true
            return f
        end
        if rows and #rows > 0 and phases and next(phases) ~= nil then
            local times, by = check_times(env, n_ticks), {}
            for _, row in ipairs(rows) do
                local ph = phases[row[8]]
                local q = row[1] + 1
                if ph ~= nil and abs(po.ax[q]) < 1e8 then
                    local w = by[row[8]]
                    if not w then
                        w = {{}, {}, box = {huge, huge, -huge, -huge}}
                        for c = 1, #times do
                            local x, y = mover_at(row, times[c], ph)
                            w[1][c], w[2][c] = x, y
                            w.box = {min(w.box[1], x), min(w.box[2], y), max(w.box[3], x), max(w.box[4], y)}
                        end
                        by[row[8]] = w
                    end
                    moved[q] = moved[q] or {}
                    moved[q][row[2]] = w
                end
            end
        end
        -- (the portals out of reach over the whole plan are left out: those near the hero, then those near where a portal
        -- kept lands, until none is added; the same results, much less work on a level of many portals. An end carried by a monster:
        -- the box of all its places. Each place by itself took 200 ms a decision on the 22 portals of Slideme4 level 7, 2026-12-23)
        local keep, idx = {}, {}
        local all = lv.slides and lv.slides.n > 0
        local R = self.H * self.step_time * max(lv.vmax, 650.0) + 200.0
        local spots, known = {{env.x, env.y, env.x, env.y}}, {}
        local function box_of(q, e)
            local w = moved[q] and moved[q][e]
            if w then return w.box, w end
            local x, y = e == 0 and po.ax[q] or po.bx[q], e == 0 and po.ay[q] or po.by[q]
            return {x, y, x, y}, x .. ":" .. y
        end
        local grown = not all
        while grown do
            grown = false
            for q = 1, n do
                if not keep[q] then
                    local reach, hit = R + f.p_r[q], false
                    for e = 0, po.one[q] < 0.5 and 1 or 0 do
                        local b = box_of(q, e)
                        for _, p in ipairs(spots) do
                            local dx, dy = max(b[1] - p[3], p[1] - b[3], 0.0), max(b[2] - p[4], p[2] - b[4], 0.0)
                            if dx * dx + dy * dy <= reach * reach then hit = true break end
                        end
                        if hit then break end
                    end
                    if hit then
                        keep[q], grown = true, true
                        for e = 0, 1 do
                            local b, key = box_of(q, e)
                            if not known[key] then
                                known[key] = true
                                spots[#spots + 1] = b
                            end
                        end
                    end
                end
            end
        end
        for q = 1, n do
            if all or keep[q] then
                idx[#idx + 1] = q
                if moved[q] then C = max(C, #(moved[q][0] or moved[q][1])[1]) end
            end
        end
        local m = #idx
        if m == n and C == 1 then
            f.npm, f.pm_ax, f.pm_ay, f.pm_bx, f.pm_by = 1, po.ax, po.ay, po.bx, po.by
        else
            local g = {np = m, npm = C, p_one = {}, p_r = {}, p_frz = {}, p_off = {}, pm_ax = {}, pm_ay = {}, pm_bx = {}, pm_by = {}}
            for k, q in ipairs(idx) do
                g.p_one[k], g.p_r[k], g.p_frz[k], g.p_off[k] = f.p_one[q], f.p_r[q], f.p_frz[q], f.p_off[q]
            end
            for c = 1, C do
                local o = (c - 1) * m
                for k, q in ipairs(idx) do
                    local w = moved[q]
                    local a, b = w and w[0], w and w[1]
                    g.pm_ax[o + k], g.pm_ay[o + k] = a and a[1][c] or po.ax[q], a and a[2][c] or po.ay[q]
                    g.pm_bx[o + k], g.pm_by[o + k] = b and b[1][c] or po.bx[q], b and b[2][c] or po.by[q]
                end
            end
            for key, v in pairs(g) do f[key] = v end
        end
    end
    return f
end

local function maxof(s, n)
    local m = -huge
    for p = 1, n do if s[p] > m then m = s[p] end end
    return m
end

-- the scores and the directions played of a plan set, with each margin of `margins` ({m} or {m, 0.0}), over the scenarios
-- (the worst of each plan): returns {{scores, directions}, {scores, directions} or nil}; the second margin's only when no
-- plan lives with the first. final: the state at the end of the only plan instead (planner:project)
function P_:run_all(env, plans, margins, warm, final)
    local cfg, lv, H = self.cfg, self.lv, plans.H
    local mmax = max(self.margin, margins[1])
    local cache = self.mv_cache
    if not cache then
        cache = setmetatable({}, {__mode = "k"})
        self.mv_cache = cache
    end
    local st = cache[env]
    if not st or st.mmax < mmax or st.H < H then
        -- (what the plans of a state share: the monsters around, the features of the level; a check, its spares and a quick
        -- decision of the same step, or the families of plans of a search, use the same)
        st = {mmax = mmax, H = H, mvs = {}}
        cache[env] = st
        st.sel = self:monsters(env, 0.0, H * self.step_time * 650.0 + 100.0 + mmax)
        local sl = lv.slides
        local ns = sl and sl.n or 0
        -- (no lane the hero can reach within the horizon, nor one it is in: no plan can be taken by one)
        if ns > 0 and (env.ss or -1) < 0 then
            local R = H * self.step_time * max(lv.vmax, 650.0) + 200.0
            local near = false
            for q = 0, (sl.nbe or 0) - 1 do
                local b = 5 * q
                if sl.ent[b + 1] - R <= env.x and env.x <= sl.ent[b + 3] + R and sl.ent[b + 2] - R <= env.y
                        and env.y <= sl.ent[b + 4] + R then
                    near = true
                    break
                end
            end
            if not near then ns = 0 end
        end
        st.ns, st.sl = ns, ns > 0 and sl or nil
        st.vmax = max(lv.vmax, env.slide_move / SAI.SLIDE_PERIOD, env.walk_speed)
        if ns > 0 then
            for k = 1, ns do st.vmax = max(st.vmax, abs(sl.mv[k]) / SAI.SLIDE_PERIOD) end
        end
        st.n_ticks = (H + (ns > 0 and SAI.MAX_FORCED_STEPS or 0)) * cfg.decision_ticks
        local lin = env.lin or {n = 0, p0 = EMPTY, v = EMPTY, t0 = EMPTY, t1 = EMPTY, reach = EMPTY}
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
                local pt, at = env.patrols, {}
                for i = 1, pt.nreal or pt.n do at[pt.k[i]] = i end
                for _, id in ipairs(keys) do
                    local k = at[id]
                    if not k then goto next_block end           -- (not among the monsters near the hero)
                    local m = l2.n + 1
                    l2.n = m
                    l2.p0[2 * m - 1], l2.p0[2 * m] = pt.a[2 * k - 1], pt.a[2 * k]
                    l2.v[2 * m - 1], l2.v[2 * m] = 0.0, 0.0
                    l2.t0[m], l2.t1[m], l2.reach[m] = env.switched_off[id], 1e18, (pt.reach and pt.reach[k] or lv.reach[id])
                    ::next_block::
                end
                lin = l2
            end
        end
        st.lin = lin
        st.feat = self:features(env, st.n_ticks)
        st.hero = self:hero_vector(env)
    end
    local nxt = cfg.chain and self.next or nil
    local g = self.goal
    local ns, sl, feat = st.ns, st.sl, st.feat
    local mates = self.mates or EMPTY
    local scens = self.scenarios or cfg.scenarios
    if final then scens = {scens[1]} end        -- (planner:project: one plan, the first scenario, its end state)
    local key = ""
    for _, sc in ipairs(scens) do key = key .. sc[1] .. "|" end
    local mv = st.mvs[key]
    if not mv then
        mv = SAI.new_movers({sel = st.sel, lin = st.lin, scens = scens, t0 = env.t, next_check = env.next_check,
                             vmax = st.vmax, cap = cfg.clearance_cap, mmax = mmax,
                             tmax = env.t + st.n_ticks * SAI.SLIDE_PERIOD})
        st.mvs[key] = mv
    end
    local sets = {}
    for i, m in ipairs(margins) do
        if m == 0.0 then sets[i] = {lv.codes, lv.codes}
        else sets[i] = {lv.safe, self.walk_narrow and lv.narrow or lv.walk} end
    end
    -- (a decision's work is bounded (DECISION_WORK, shared by its checks, spares and quick decision; each run gets at
    -- least DECISION_MIN): the plans after it are not simulated)
    local cap = nil
    if self.dec_left then cap = max(self.dec_left, P_.DECISION_MIN) end
    local fire = lv.lava and self.fire_lit and self.fire_lit < huge
        and SAI.fire_rows(lv.lava, self.fire_lit, g.reach, env.x, env.y, env.t, margins) or nil
    local RS = SAI.simulate_fast({fire = fire,
        plans = plans, P = plans.P, H = H, hero = st.hero, mv = mv, scens = scens, margins = margins, sets = sets, ground = lv.codes,
        cw = lv.cw, ch = lv.ch, pad = lv.pad, ox = lv.ox, oy = lv.oy, res = lv.res,
        kind_t = lv.kind_t, move_t = self.move_t or lv.move_t, turn_t = self.turn_t or lv.turn_t,
        inertia_t = lv.inertia_t, walk_t = lv.walk_t,
        dist = g.dist, pdir = g.pdir, dw = g.dw, dh = g.dh, gox = g.gox, goy = g.goy, cell = g.cell, endr = g.endr,
        dist2 = nxt and nxt.dist or g.dist, pdir2 = nxt and nxt.pdir or g.pdir, dw2 = nxt and nxt.dw or g.dw,
        dh2 = nxt and nxt.dh or g.dh, end2 = nxt and nxt.endr or g.endr, has_next = nxt ~= nil,
        decision_ticks = plans.ticks or cfg.decision_ticks, nd = self.nd,
        clear_cap = cfg.clearance_cap, walk_free = cfg.walk_free, walk_rate = cfg.walk_rate,
        mates = mates, nmates = #mates // 4, mate_time = 1.0,
        pace_step = self.pace and max(self.pace, 0.0) / H or -1.0, piece = self.yield_work,
        use_relief = feat.use_relief, zgrid = feat.zgrid, zw = feat.zw, zh = feat.zh, zox = feat.zox, zoy = feat.zoy,
        zg = feat.zg, turn_air = feat.turn_air, zmax = feat.zmax,
        ns = ns, s_ang = sl and sl.ang, s_mv = sl and sl.mv, s_cta = sl and sl.cta, s_box = sl and sl.box,
        nbe = sl and sl.nbe or 0, s_ent = sl and sl.ent, nbx = sl and sl.nbx or 0, s_ext = sl and sl.ext,
        nq = feat.nq, npr = feat.npr, pad_x = feat.pad_x, pad_y = feat.pad_y, pad_r = feat.pad_r,
        pad_j = feat.pad_j, pad_free = feat.pad_free,
        np = feat.np, p_one = feat.p_one, p_r = feat.p_r, p_frz = feat.p_frz, p_off = feat.p_off, npm = feat.npm,
        pm_ax = feat.pm_ax, pm_ay = feat.pm_ay, pm_bx = feat.pm_bx, pm_by = feat.pm_by, p_still = feat.p_still, final = final,
        max_forced = self.max_forced, work_cap = cap})
    if self.dec_left then self.dec_left = self.dec_left - RS.work end
    if final then return RS.final end
    local out = {}
    for m = 1, (RS.both and #margins or 1) do
        local worst = nil
        for s = 1, #scens do
            local R = RS[m][s]
            R.executed = RS.executed
            local sco = self:scores(env, R, plans, nxt ~= nil)
            for p = 1, plans.P do
                if R.off[p] and R.death[p] > H and not env.sliding and R.won[p] > H then
                    sco[p] = sco[p] - 400.0
                end
            end
            -- (the least clearance of the first plan over the scenarios: P_:act_async's comfort)
            if m == 1 then self.run_clear = s == 1 and R.clear[1] or min(self.run_clear, R.clear[1]) end
            if worst == nil then
                worst = sco
            else
                for p = 1, plans.P do
                    if sco[p] < worst[p] then worst[p] = sco[p] end
                end
            end
        end
        if warm and self.prev_plan ~= nil and plans.P > self.base.P then
            worst[self.base.P + 1] = worst[self.base.P + 1] + 1.0
        end
        out[m] = {worst, RS.executed}
    end
    if #margins > 1 and not out[2] and maxof(out[1][1], plans.P) <= -1e6 then
        -- (a plan lives, but none has a score (off the course): the exact sizes looked at apart)
        out[2] = self:run_all(env, plans, {margins[2]}, warm)[1]
    end
    return out
end

-- scores and directions played of a plan set with one margin
function P_:run(env, plans, margin, warm)
    local r = self:run_all(env, plans, {margin}, warm)[1]
    return r[1], r[2]
end

-- on foot, for how long the hero has come no nearer the goal than it ever was: self.still_for (s)
function P_:watch_progress(env)
    local d = env.best_dist
    if env.sliding or not self.near_d or env.t < self.near_t or d < self.near_d - 16.0 or d > self.near_d + 300.0 then
        self.near_d, self.near_t = d, env.t
    end
    self.still_for = env.t - self.near_t
end
-- (on the way to throw a meteor, no plan comes nearer (a score below STUCK_BELOW) for STUCK_FOR s: evaluate takes what does along the void.
-- For every goal: twice the deaths on lava level 1, 14 against 8 in 8 games, 2026-12-24)
P_.STUCK_BELOW, P_.STUCK_FOR = 40.0, 3.0

P_.ARRIVE_EARLY = 3.0           -- on foot, cost of each step (0.09 s) before the goal is reached
P_.WAIT_NEAR, P_.WAIT_COST = 300.0, 3.0         -- on foot, this near a goal that is not the finish: cost of each step stood before setting off
P_.WALK_LAST, P_.WALK_ARRIVES = 64.0, 1e4       -- this close to the goal on foot: no margin at all, for a plan that arrives (its score)
function P_:evaluate(env, plans, warm)
    local both = self:run_all(env, plans, {self.margin, 0.0}, warm)
    local scores, ex = both[1][1], both[1][2]
    if maxof(scores, plans.P) > -1e6 then
        local wide = maxof(scores, plans.P)
        if not env.sliding and self.stay_bonus <= 0.0 and wide < 60.0 then
            self.walk_narrow = true
            local s2, e2 = self:run(env, plans, self.margin, warm)
            self.walk_narrow = false
            local g = self.goal
            local left = SAI.dist_to_end(env.x, env.y, g.dist, g.dw, g.dh, g.gox, g.goy, g.cell)
            local gain = left < huge and min(60.0, max(8.0, 0.5 * left)) or 60.0
            -- (standing for STUCK_FOR s, nothing comes nearer with the wide margin: the last 40 units to where a meteor is thrown from,
            -- along the void, were refused for want of 10 units of gain, for the rest of the game: DS level 1, 2026-12-24)
            local stuck = self.to_throw and wide < P_.STUCK_BELOW and left < huge and (self.still_for or 0.0) >= P_.STUCK_FOR
            if stuck then gain = 8.0 end
            if maxof(s2, plans.P) > wide + gain then
                return s2, e2, true
            end
            if left < P_.WALK_LAST or stuck then
                -- (a goal one step away that lies along the void: a step is 47 units, the finish of Slide Is Magic level 6 a strip of 44)
                local s3, e3 = self:run(env, plans, 0.0, warm)
                if maxof(s3, plans.P) > (stuck and wide + gain or P_.WALK_ARRIVES) then return s3, e3, not stuck end
            end
        end
        return scores, ex, true
    end
    return both[2][1], both[2][2], false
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
                    vx = vx + SAI.cos(a * 2 * math.pi / nd)
                    vy = vy + SAI.sin(a * 2 * math.pi / nd)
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
    -- (not on foot near the goal: standing 75 units from it was worth nearly as much as going there, and turns less: the hero stood
    -- there for the rest of the game, the lava version of Murloc Slide level 2, 2026-12-23)
    if P_.STRAIGHT_TIE and bs > -1e6 and bs < 5e4 and (env.sliding or env.best_dist >= P_.WAIT_NEAR) then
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
                local w = SAI.exp((scores[bestof[f]] - bs) / (tol / 2.0))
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
    -- (equal ones by their number: table.sort leaves them in any order, drawn from the clock on some big lists: another plan
    -- on another computer)
    table.sort(order, function(a, b)
        local sa, sb = scores[a], scores[b]
        if sa ~= sb then return sa > sb end
        return a < b
    end)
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
P_.SEARCH_PIECE = 5000          -- the work of a tick of the search (fast.lua's units, ~0.33 us each in the reference Lua)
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
P_.START_ON_CHANGE = true       -- a spare, quick or danger plan just taken: the next search at once, if none is under way
                                -- (it waited SEARCH_START steps: Troll, 128 games, 78 deaths against 100)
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
P_.DECISION_WORK = 8000         -- a decision's work at most (fast.lua's units; 20000 until 2026-12-24: over the 150 heaviest games,
                                -- 293 ticks above 15000 -> 1; deaths 86 -> 96, one error 9)
P_.DECISION_MIN = 2000          -- ... at least this for each of its runs (8000)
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
P_.KEEP_LIVING = true           -- a search's plan that dies sooner than the plan played does not take its place

-- The danger decided in pieces (2026-12-21). The worst ticks were the quick decisions, made at once when the plan played
-- fails its check; nearly all of these see a death 2 steps (0.18 s) away or more. The plan's next step is then played for
-- DANGER_TICKS more, while the way out (the spares of its search, else the quick decision) is worked out in pieces from
-- where that takes the hero; the next decision comes then, 0.03 s later instead of 0.09. (Not the ASYNC_QUICK of
-- 2026-12-01, which kept the last command and waited for the next step.)
P_.DANGER_FROM = 2              -- a death (at the exact sizes) that many steps away or more: in pieces (nil: always at once)
P_.DANGER_TICKS = 3             -- the engine's ticks (0.01 s) it is worked out in: the caller decides again after them
P_.DANGER_RUN = 5               -- on foot, after that many in a row: the plan is played a step, and a search starts
P_.DANGER_PIECE = 6500          -- the work of a piece (fast.lua's units, ~0.33 us each in the reference Lua), one a tick
P_.DANGER_WORK = 15000          -- ... and in all, at most

-- (used_margin: a search sets it at its start and reads it at its end; the steps played meanwhile set their own)
local CTX = {"goal", "to_throw", "next", "pace", "mates", "stay_bonus", "forbid", "walk_narrow", "last_dir", "used_margin",
             "scenarios"}
local DANGER_CTX = {"goal", "to_throw", "next", "pace", "mates", "stay_bonus", "forbid", "walk_narrow", "last_dir", "used_margin",
                    "scenarios", "dec_left", "max_forced"}

-- where the hero is after `steps` steps of the actions `acts` (from the state env): a new env (the same monsters)
-- (ticks: the length of a step, in slide periods, when not a decision's)
function P_:project(env, acts, steps, ticks)
    local H = steps
    local set = new_set(H)
    set.ticks = ticks
    local r = {}
    for j = 1, H do r[j] = acts[j] or FOLLOW end
    add_row(set, r)
    -- (the run of the searches themselves: the lanes, relief, jump pads and portals too; a lane the hero is in, or
    -- enters, is followed to its end)
    local f = self:run_all(env, set, {0.0}, false, true)
    local g = self.goal
    local out = {}
    for k, v in pairs(env) do out[k] = v end
    for k, v in pairs(f) do out[k] = v end
    out.sliding = f.sliding
    out.best_dist = SAI.dist_to_end(f.x, f.y, g.dist, g.dw, g.dh, g.gox, g.goy, g.cell)
    return out, f.alive
end

-- (the plan `row`'s spares from the state env, `at` steps after the plan's start: the best one that lives, and the others)
function P_:live_spare(env, rp, at)
    local alts, H = rp.alts, self.H
    if not (alts and #alts > 0) or at >= H then return nil end
    local set = new_set(H)
    for _, a in ipairs(alts) do
        local r2 = filled(H, FOLLOW)
        for j = 1, H - at do r2[j] = a[j + at] end
        add_row(set, r2)
    end
    local sc, ex = self:run(env, set, rp.margin and self.margin or 0.0, false)
    local bi, bs = nil, -1e6
    for p = 1, set.P do
        if sc[p] > bs and not (self.forbid and self.forbid[ex[(p - 1) * H + 1]]) then bi, bs = p, sc[p] end
    end
    if not bi then return nil end
    local rest = {}
    for i, a in ipairs(alts) do if i ~= bi then rest[#rest + 1] = a end end
    return {plan = alts[bi], t = env.t - at * self.step_time, key = rp.key, margin = rp.margin, sliding = rp.sliding,
            alts = rest}
end

-- the way out of a danger seen some steps ahead, in pieces: from env, where the hero will be DANGER_TICKS later (`at`
-- steps of the plan `rp` played by then)
function P_:start_danger(env, rp, at, last_dir, key)
    local ctx = {}
    for _, k in ipairs(CTX) do ctx[k] = self[k] end
    ctx.walk_narrow, ctx.last_dir, ctx.dec_left, ctx.max_forced = false, last_dir, P_.DANGER_WORK, nil
    self.dangers = (self.dangers or 0) + 1
    self.danger = {ctx = ctx, t = env.t, co = SAI.cocreate(function()
        local spare = self:live_spare(env, rp, at)
        if spare then
            self.spares = (self.spares or 0) + 1
            return spare
        end
        local bp, used, alts = self:quick(env, last_dir)
        return {plan = bp, t = env.t, key = key, margin = used, sliding = env.sliding, alts = alts}
    end)}
end

-- one piece of it (all: to its end); true when it is over: its plan is the one played from the next decision on
function P_:resume_danger(all)
    local job = self.danger
    if not job then return false end
    local saved = {}
    for _, k in ipairs(DANGER_CTX) do
        saved[k] = self[k]
        self[k] = job.ctx[k]
    end
    self.yield_work = not all and P_.DANGER_PIECE or nil
    local ok, res
    repeat
        if SAI.begin_piece then SAI.begin_piece() end
        ok, res = coroutine.resume(job.co)
    until not ok or not all or coroutine.status(job.co) == "dead"
    self.yield_work = nil
    for _, k in ipairs(DANGER_CTX) do
        job.ctx[k] = self[k]
        self[k] = saved[k]
    end
    if not ok then
        self.danger = nil
        error(res)
    end
    if coroutine.status(job.co) ~= "dead" then return false end
    self.danger = nil
    self.rp_out = res
    return true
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
    self.yield_work = 2500
    if SAI.begin_piece then SAI.begin_piece() end
    local ok, res = coroutine.resume(job.co)
    self.yield_work = nil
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
    -- (the monsters there are not followed yet: asked for, the search starts at one of the next decisions)
    if self.tracker and not self.tracker:in_sight(env.x, env.y) then return end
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
    self.yield_work = P_.SEARCH_PIECE
    sr.pieces = (sr.pieces or 0) + 1
    if SAI.begin_piece then SAI.begin_piece() end
    local ok, err = coroutine.resume(sr.co)
    self.yield_work = nil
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
        local both = self:run_all(env, plans, {self.margin, 0.0}, false)
        if maxof(both[1][1], plans.P) > -1e6 then return both[1][1], both[1][2], true end
        return both[2][1], both[2][2], false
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
-- a number for each goal, given once (its address was used: free again when a goal is gone, it can be given to another one, on one
-- player's computer and not on another's)
local goal_numbers, n_goals = setmetatable({}, {__mode = "k"}), 0
local function goal_number(g)
    if type(g) ~= "table" then return tostring(g) end
    if not goal_numbers[g] then n_goals = n_goals + 1 goal_numbers[g] = n_goals end
    return goal_numbers[g]
end

local function key_of(self, env)
    local forbid_key = ""
    if self.forbid then
        local f = {}
        for a in pairs(self.forbid) do f[#f + 1] = a end
        table.sort(f)
        forbid_key = table.concat(f, ",")
    end
    return table.concat({goal_number(self.goal), goal_number(self.next), tostring(self.pace == nil),
                         tostring(self.stay_bonus), forbid_key, P_.KEY_SLIDING and tostring(env.sliding) or ""}, "|")
end

-- the step at which the plan q dies from the state env, at the exact sizes (H + 1: it lives)
function P_:life(env, q)
    local H = self.H
    local at = floor((env.t - q.t) / self.step_time + 0.5)
    if at < 0 or at >= H then return -1 end
    local row, r = new_set(H), filled(H, FOLLOW)
    for j = 1, H - at do r[j] = q.plan[j + at] end
    add_row(row, r)
    local v = self:run_all(env, row, {0.0}, false)[1][1][1]
    return v > -1e6 and H + 1 or floor((v + 1e7) / 1e4 + 0.5)
end

-- the action to play now (every step of 0.09 s)
function P_:act_async(env, last_dir)
    self:watch_progress(env)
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
    -- the way out of a danger, worked out since the last decision, takes over
    if self.danger then
        self.danger_late = (self.danger_late or 0) + 1
        self:resume_danger(true)                -- (not over: finished at once)
    end
    local out_taken = self.rp_out ~= nil
    if self.rp_out then self.rp, self.rp_out = self.rp_out, nil end
    -- the plan of the last search takes over when its moment has come. The rescue gate (piloter.RESCUE_GATE): a plan for
    -- a new goal (towards a body) that lives only at the exact sizes is not taken while the gate is up (self.gate_until):
    -- the AI goes on with what it was doing, and searches again
    if self.rp_next and self.rp_next.t <= env.t + half then
        local new_goal = self.rp == nil or self.rp.key ~= self.rp_next.key
        if new_goal and not self.rp_next.margin and self.gate_until and env.t < self.gate_until and self.rp ~= nil then
            self.rp_next = nil
            self.gated = (self.gated or 0) + 1
        else
            local old, n, lo = self.rp, nil, nil
            if P_.KEEP_LIVING and old then
                self.dec_left = P_.DECISION_WORK
                n = self:life(env, self.rp_next)
                if n < P_.FAR_DEATH then lo = self:life(env, old) end
            end
            if lo and lo > n then
                -- (the hero left the plan the search was projected from: from where it is, the search's plan dies sooner than the one
                -- it plays. That one is kept, and a search starts from it at once)
                self.rp_next = nil
                self.kept = (self.kept or 0) + 1
                out_taken = true
            else
                self.rp, self.rp_next = self.rp_next, nil
                self.took_next = true
            end
        end
    end
    self.took_next = false
    self.comfort = false
    self.dec_left = self.dec_left or P_.DECISION_WORK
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
            local both = self:run_all(env, row, rp.margin and {self.margin, 0.0} or {0.0}, false)
            local sc, ex = both[1][1], both[1][2]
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
                sc = both[2][1]
            end
            if sc[1] > -1e6 or far_fail then self.danger_run = 0 end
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
                local d = floor((sc[1] + 1e7) / 1e4 + 0.5)          -- (the step it dies at)
                local far = P_.DANGER_FROM and d >= P_.DANGER_FROM and d <= H and SAI.ASYNC and not (self.forbid and self.forbid[ex[1]])
                self.danger_run = (self.danger_run or 0) + 1
                if far and self.danger_run > P_.DANGER_RUN and not env.sliding then
                    -- (no way out was found DANGER_RUN times in a row: asked again it answers the same, and no search starts meanwhile:
                    -- the hero stood on a platform for the rest of the game, DS level 5, 2026-12-24)
                    action = ex[1]
                    self.last_kind = "plan (no way out yet)"
                    far_fail = true
                elseif far then
                    -- (a slide period: 0.0075 s)
                    local fut, alive = self:project(env, {ex[1]}, 1, floor(P_.DANGER_TICKS * 0.01 / SAI.SLIDE_PERIOD + 0.5))
                    if alive then
                        action = ex[1]
                        self.last_kind = "plan (danger)"
                        self:start_danger(fut, rp, shift, ex[1], key)
                    end
                end
                -- the spares of the same search, all checked at once (one monster table for them all)
                local alts = rp.alts
                if action == nil and alts and #alts > 0 then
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
        or (P_.START_ON_CHANGE and (changed or out_taken))
    if stale and not self.search and not self.rp_next and not self.danger then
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
    self.yield_work = 2500
    if SAI.begin_piece then SAI.begin_piece() end
    local ok, res = coroutine.resume(job.co)
    self.yield_work = nil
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
    self:watch_progress(env)
    local H, nd = self.H, self.nd
    local k = self.cfg.replay or 1
    local forbid_key = ""
    if self.forbid then
        local f = {}
        for a in pairs(self.forbid) do f[#f + 1] = a end
        table.sort(f)
        forbid_key = table.concat(f, ",")
    end
    local key = table.concat({goal_number(self.goal), goal_number(self.next), tostring(self.pace == nil),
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
end

do -- engine.lua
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
end

do -- trackers.lua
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
end

do -- extras.lua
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
end

do -- goals.lua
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
end

do -- switches.lua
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
end

do -- support.lua
-- slide_ai in the map: what an AI does for its team (port of the project's piloter.HeroPilot._support and the functions
-- it uses): the rescue of a dead teammate (the player, the other AIs, the other human players), the leash on the hero
-- it follows (the chain player -> AI 1 -> AI 2, the guardian around the player, the pack of several human players,
-- -ai follow), going back to a teammate far behind, waiting (standing on a safe spot, or circling in a refuge on ice),
-- not finishing before the player, the race (-ai race: rival and racer), the demo (the player's hero played too), the way
-- out of deadly ground on foot, and the meteor missions' waits.
-- The fields (rescue, follow, refuges) are made in the background, one at a time per level (a coroutine), or at once
-- when the engine is not spread over the ticks (SAI.ASYNC false: the bench).

SAI = rawget(_G, "SAI") or {}
local floor, sqrt, abs, min, max, huge, cos, sin = math.floor, math.sqrt, math.abs, math.min, math.max, math.huge,
    SAI.cos, SAI.sin
local P_ = SAI.Pilot
local CODE_KILL = 255
local END_SWITCH = 48.0
local CIRCLE_DELAY, JOIN_STAND, PASS_PATH, NEAR_RESCUE = 1.3, 220.0, 800.0, 1200.0
local BACK_FACTOR, BEHIND_BACK, GUARD_PACE_FROM = 1.5, 1500.0, 0.5
local IMPACT_WAIT, ZONE_SLACK = 2.0, 10.0
local REVIVE_REACH, UNREACHABLE_NEAR, CROWD_RANGE = 56.0, 600.0, 700.0
local TRADE_NEAR, TRADE_AFTER, TRADE_ASKED = 900.0, SAI.TRADE_AFTER or 20.0, 5.0     -- (TRADE_ASKED: after -ai save)
local REVIVE_TOUCH = SAI.TOUCH or 54.0            -- (6 less than MEC's: the hero a little off the plan)
local ACTIVE_MOVE, ACTIVE_WINDOW, NO_BACK_FROM, NO_BACK_SHARE, NO_BACK_LEAD = 100.0, 6.0, 0.5, 0.25, 1500.0
local EDGE, SAFE_RADIUS, SAFE_STEP, SAFE_RETRY, ESCAPE_REACH = 70.0, 500.0, 24.0, 1.0, 320.0
local FOLLOW_KEEP = 8
local NEVER = {1e18, 1e18, -1e18, -1e18}
SAI.SUPPORT_PROFILES = {
    -- (turn: what turning back costs it, SAI.share)
    best = {name = "best", anchor = "ahead", far = 2000.0, go = 1000.0, turn = 1.0},
    rusher = {name = "rusher", anchor = "ahead", far = 2400.0, go = 1200.0, turn = 1.0},
    guardian = {name = "guardian", anchor = "near", far = 1000.0, go = 0.0, turn = 0.5},
    rival = {name = "rival", anchor = "ahead", far = 2000.0, go = 1000.0, turn = 1.0},
    racer = {name = "racer", anchor = "ahead", far = 2000.0, go = 1000.0, turn = 1.0, race = true},
}
local PROFILES = SAI.SUPPORT_PROFILES

-- ------------------------------------------------------------------------------------------- the level's helpers
local function code_at(L, x, y)
    local i = floor((x - L.ox) / L.res + 0.5)
    local j = floor((y - L.oy) / L.res + 0.5)
    if i < 0 or j < 0 or i >= L.nx or j >= L.ny then return CODE_KILL end
    return L.code_unpadded(i, j)
end

-- distance from (px, py) to the nearest of the segments {ax, ay, bx, by, ...}
local function seg_dist(px, py, seg)
    local best = huge
    for q = 0, #seg // 4 - 1 do
        local ax, ay, bx, by = seg[4 * q + 1], seg[4 * q + 2], seg[4 * q + 3], seg[4 * q + 4]
        local dx, dy = bx - ax, by - ay
        local l2 = max(dx * dx + dy * dy, 1e-9)
        local t = ((px - ax) * dx + (py - ay) * dy) / l2
        if t < 0.0 then t = 0.0 elseif t > 1.0 then t = 1.0 end
        local qx, qy = px - ax - t * dx, py - ay - t * dy
        local d = sqrt(qx * qx + qy * qy)
        if d < best then best = d end
    end
    return best
end

-- the monsters' ways in buckets of BUCKET units, each segment in the buckets its box (grown by `grow`) touches: the
-- segments near a point. near_seg(L, x, y, d): is a segment within d of (x, y) (d <= the grow of the buckets)
local BUCKET = 512.0
local function seg_buckets(L, grow)
    local hz = L.haz
    if not hz then return nil end
    L.seg_buckets = L.seg_buckets or {}
    local key = floor(grow)
    if L.seg_buckets[key] then return L.seg_buckets[key] end
    local b = {}
    local seg = hz.seg
    for q = 0, #seg // 4 - 1 do
        local ax, ay, bx, by = seg[4 * q + 1], seg[4 * q + 2], seg[4 * q + 3], seg[4 * q + 4]
        local i0, i1 = floor((min(ax, bx) - grow) / BUCKET), floor((max(ax, bx) + grow) / BUCKET)
        local j0, j1 = floor((min(ay, by) - grow) / BUCKET), floor((max(ay, by) + grow) / BUCKET)
        for j = j0, j1 do
            for i = i0, i1 do
                local k = i .. ":" .. j
                local l = b[k]
                if not l then l = {} b[k] = l end
                l[#l + 1] = q
            end
        end
    end
    L.seg_buckets[key] = b
    return b
end

-- the distance to the nearest segment, if one lies within `limit` (else huge)
local function seg_near(L, x, y, limit)
    local b = seg_buckets(L, 1024.0)
    if not b then return huge end
    local l = b[floor(x / BUCKET) .. ":" .. floor(y / BUCKET)]
    if not l then return huge end
    local seg = L.haz.seg
    local best = huge
    SAI.SEG_WORK = (SAI.SEG_WORK or 0) + #l
    for _, q in ipairs(l) do
        local ax, ay, bx, by = seg[4 * q + 1], seg[4 * q + 2], seg[4 * q + 3], seg[4 * q + 4]
        local dx, dy = bx - ax, by - ay
        local l2 = max(dx * dx + dy * dy, 1e-9)
        local t = ((x - ax) * dx + (y - ay) * dy) / l2
        if t < 0.0 then t = 0.0 elseif t > 1.0 then t = 1.0 end
        local qx, qy = x - ax - t * dx, y - ay - t * dy
        local d = sqrt(qx * qx + qy * qy)
        if d < best then best = d end
    end
    if best > limit then return huge end
    return best
end

-- the background fields of a level: one coroutine at a time (rescue, follow, refuges); at once in the bench
local function field_job(L, key, make)
    L.fjobs = L.fjobs or {done = {}, queue = {}, queued = {}, paused = {}, kept = {}, first = {}}
    local J = L.fjobs
    local f = J.done[key]
    local q = J.queued[key]
    if f then
        if q then q.asked = SAI.FJ_CALLS or 0 end           -- (given early, still being made)
        for _, e in ipairs(J.kept) do if e.key == key then e.asked = SAI.FJ_CALLS or 0 end end
        return f
    end
    if not SAI.ASYNC then
        f = make()
        J.done[key] = f
        return f
    end
    if not q then
        q = {key = key, make = make, at = SAI.FJ_CALLS or 0}
        J.queued[key] = q
        J.queue[#J.queue + 1] = q
    end
    q.asked = SAI.FJ_CALLS or 0
    return nil
end

-- The order of the fields: the body of a player who asked for help first (-ai save: J.first), a rescue's (r<x>:<y>), then a follow's (f<x>:<y>), then the others (refuges: many seconds).
-- A more urgent one stops the one running, which goes on afterwards. A rescue's or a follow's that nobody has asked for
-- during STALE calls (the player has moved on, or is alive again) is dropped: they piled up while the AI waited for the
-- player, ten of them made one after the other before the way to the player's body: 10 s before the AI turned back
-- (2026-12-22)
local STALE = 40
local function rank(key, J)
    if key:sub(1, 5) == "gate " then return 0 end               -- (the ground a gate changed: extras.lua)
    if J and J.first[key] and SAI.FJ_CALLS - J.first[key] <= STALE then return 0.5 end
    if not key:match("^[rf][%-%d]") then return 3 end                       -- (not "refuges", "repaint")
    return key:sub(1, 1) == "r" and 1 or 2
end
local function stale(q) return rank(q.key) % 3 > 0 and SAI.FJ_CALLS - (q.asked or 0) > STALE end
-- (given up: a field given early was to be finished)
local function drop(L, q)
    local J = L.fjobs
    if L.seek then L.seek[q.key] = nil end
    J.queued[q.key] = nil
    J.done[q.key] = nil
end
-- The rescues' and follows' fields kept: the FIELDS_KEPT last asked for. (Up to 1.6 MB each; they were all kept until the
-- level's end, some 20 a minute with a player far behind)
local FIELDS_KEPT = 6
local function keep(J, key)
    if rank(key) % 3 == 0 then return end
    J.kept[#J.kept + 1] = {key = key, asked = SAI.FJ_CALLS}
    if #J.kept > FIELDS_KEPT then
        local old = 1
        for k, e in ipairs(J.kept) do if e.asked < J.kept[old].asked then old = k end end
        J.done[J.kept[old].key] = nil
        table.remove(J.kept, old)
    end
end

SAI.field_job = field_job
-- (the ground has changed: the rescues' and follows' fields made on the one before are forgotten)
function SAI.forget_rescues(L)
    local J = L.fjobs
    if not J then return end
    for _, e in ipairs(J.kept) do J.done[e.key] = nil end
    J.kept = {}
end

function SAI.field_jobs_work(L, us)
    SAI.FJ_CALLS = (SAI.FJ_CALLS or 0) + 1
    local J = L.fjobs
    if not J then return end
    -- the most urgent field of the queue (the first asked for among equals)
    local best, br
    local i = 1
    while i <= #J.queue do
        local q = J.queue[i]
        if stale(q) then
            table.remove(J.queue, i)
            drop(L, q)
        else
            local r = rank(q.key, J)
            if best == nil or r < br then best, br = i, r end
            i = i + 1
        end
    end
    i = 1
    while i <= #J.paused do
        local q = J.paused[i].q
        if stale(q) then
            table.remove(J.paused, i)
            drop(L, q)
        else
            i = i + 1
        end
    end
    local jb = J.running
    if jb and best and (br < rank(jb.q.key, J) or stale(jb.q)) then
        if stale(jb.q) then drop(L, jb.q) else table.insert(J.paused, 1, jb) end
        jb = nil
    end
    if not jb then
        -- (one stopped earlier goes on before a new one of its rank)
        local bp, pr
        for k, w in ipairs(J.paused) do
            local r = rank(w.q.key, J)
            if bp == nil or r < pr then bp, pr = k, r end
        end
        if bp and (best == nil or pr <= br) then
            jb = table.remove(J.paused, bp)
        elseif best then
            local q = table.remove(J.queue, best)
            jb = {q = q, co = SAI.cocreate(q.make)}
        end
        J.running = jb
        if not jb then return end
    end
    -- (more work this tick; one given already (early, below) is finished slowly: the AI is searching its way at that moment,
    -- both at full speed were the worst ticks)
    if rank(jb.q.key, J) < 3 then us = J.done[jb.q.key] and min(us, SAI.FIELD_WORK_REST) or SAI.FIELD_WORK_URGENT end
    local ok, res = SAI.job_resume(jb.co, us)
    if not ok then
        J.running = nil
        error(res)
    end
    if coroutine.status(jb.co) == "dead" then
        J.running = nil
        J.done[jb.q.key] = res
        J.queued[jb.q.key] = nil
        if L.seek then L.seek[jb.q.key] = nil end
        keep(J, jb.q.key)
        if SAI.FJ_LOG then
            print(string.format("FJ %s ready after %d calls (queue %d)", jb.q.key, SAI.FJ_CALLS - (jb.q.at or 0), #J.queue))
        end
    end
end

-- A rescue's or a follow's field is given as soon as it is final EARLY_ROOM further than every AI that asks for it (where
-- their plans can go), and goes on being made: half a second sooner on the big levels.
local EARLY_ROOM = SAI.EARLY_ROOM or 1500.0
local function early(L, key)
    return function(dist, d, result)
        local sk, some = L.seek[key], false
        for i = 0, L.seek_n do
            local s = sk and sk[i]
            if s then
                some = true
                local ci, cj = floor((s[1] - L.gox) / L.cell), floor((s[2] - L.goy) / L.cell)
                local best = huge
                for j = max(cj - 1, 0), min(cj + 1, L.gy - 1) do
                    for i2 = max(ci - 1, 0), min(ci + 1, L.gx - 1) do
                        local o = j * L.gx + i2
                        best = min(best, dist[o >> 10][(o & 1023) + 1])
                    end
                end
                if not (best + EARLY_ROOM <= d) then return false end
            end
        end
        if not some then return false end
        L.fjobs.done[key] = result()
        return true
    end
end
-- (who asks for a field not finished yet, from where: L.seek[key][AI] = {x, y})
local function seek(self, key)
    local L, h, n = self.L, self.here, self.index or 1
    L.seek, L.seek_n = L.seek or {}, max(L.seek_n or 0, n)
    local J = L.fjobs
    if not h or (J and J.done[key] and not J.queued[key]) then return end
    local sk = L.seek[key]
    if not sk then
        sk = {}
        L.seek[key] = sk
    end
    sk[n] = h
end

-- the same field, never "reached": to stay near
local function to_stay(f)
    local approach = f.approach
    if not approach then
        approach = {dist = f.dist, dw = f.dw, dh = f.dh, gox = f.gox, goy = f.goy, cell = f.cell, endr = NEVER}
        f.approach = approach
    end
    approach.pdir = f.pdir
    return approach
end

-- piloter.rescue_level: (rescue: touch the body, approach: get near it without the touch counting), or nil meanwhile
function P_:rescue_level(x, y, first)
    local L = self.L
    local key = "r" .. SAI.rint(x / 48.0) .. ":" .. SAI.rint(y / 48.0)
    -- (MEC revives a body within 60 of it (Constants.COOP_REVIVE_DIST): the field goes to the ground within REVIVE_REACH
    -- (56) of it, a body a little into deadly ground too; reached: the disc of REVIVE_TOUCH around it (it was the square
    -- of +-42: of a body just over an edge, only the 20 units of ice along that edge counted, not the 34 there are, and the
    -- AI turned around such a body for 20 to 30 s, until it died: 2026-12-22))
    local r = REVIVE_TOUCH
    local rect = {x - r, y - r, x + r, y + r, x, y, r * r}
    seek(self, key)
    if first and L.fjobs then L.fjobs.first[key] = SAI.FJ_CALLS or 0 end
    local f = field_job(L, key, function() return SAI.rescue_field(L, rect, nil, {x, y, REVIVE_REACH}, early(L, key)) end)
    if not f then return nil end
    -- (the same table each time: a new one was a new goal for the planner, which dropped its search at every decision: no
    -- way back was ready before the circle was there)
    return f, to_stay(f)
end

-- piloter.follow_level: the field to a teammate's place (computed again when it has moved 256 units)
function P_:follow_level(x, y)
    local L = self.L
    local key = "f" .. SAI.rint(x / 256.0) .. ":" .. SAI.rint(y / 256.0)
    local rect = {x - 150.0, y - 150.0, x + 150.0, y + 150.0}
    seek(self, key)
    return field_job(L, key, function() return SAI.rescue_field(L, rect, nil, nil, early(L, key)) end)
end

-- piloter.revivable (the first test): some ground that does not kill within REVIVE_REACH of the body
function P_:revivable(x, y)
    local L = self.L
    local res = L.res
    local k = floor(REVIVE_REACH / res)
    local i0, j0 = floor((x - L.ox) / res + 0.5), floor((y - L.oy) / res + 0.5)
    for dj = -k, k do
        for di = -k, k do
            if (dj * dj + di * di) * res * res <= REVIVE_REACH * REVIVE_REACH then
                local i, j = i0 + di, j0 + dj
                if i >= 0 and j >= 0 and i < L.nx and j < L.ny and L.code_unpadded(i, j) ~= CODE_KILL then return true end
            end
        end
    end
    return false
end

-- piloter.safe_spot: no deadly ground within EDGE (square), no monster's way within its reach + margin
function P_:safe_spot(x, y, margin)
    margin = margin or 100.0
    local L = self.L
    local res = L.res
    local k = floor(EDGE / res)
    local i0, j0 = floor((x - L.ox) / res + 0.5), floor((y - L.oy) / res + 0.5)
    -- (the deadly cells of the window, by the rows' intervals; outside the raster counts as nothing, as numpy's slice)
    local ia, ib = max(i0 - k, 0), min(i0 + k, L.nx - 1)
    for j = max(j0 - k, 0), min(j0 + k, L.ny - 1) do
        local row = L.kill_rows[j + 1]
        for q = 1, #row, 2 do
            if row[q] > ib then break end
            if row[q + 1] >= ia then return false end
        end
    end
    local hz = L.haz
    if not hz then return true end
    return seg_near(L, x, y, hz.reach + margin) > hz.reach + margin
end

-- piloter.escape_angle: a walking hero standing on deadly ground: the nearest way out (degrees), or nil
function P_:escape_angle(x, y)
    local L = self.L
    if code_at(L, x, y) ~= CODE_KILL then return nil end
    for r = 8, ESCAPE_REACH, 8 do
        local ok = {}
        for k = 0, 23 do
            local a = math.rad(k * 15.0)
            local c, s = cos(a), sin(a)
            if code_at(L, x + r * c, y + r * s) ~= CODE_KILL and code_at(L, x + (r + 24.0) * c, y + (r + 24.0) * s) ~= CODE_KILL then
                ok[#ok + 1] = k * 15.0
            end
        end
        if #ok > 0 then return ok[#ok // 2 + 1] end
    end
    return nil
end

-- piloter._safe_goal: the nearest place where this hero can stand still, reachable (kept while it stays valid)
function P_:safe_goal(t, hero)
    local L = self.L
    local tgt = self.safe_target
    if tgt and (tgt.level ~= hero.level or (tgt.x == nil and t - tgt.t > SAFE_RETRY)
                or (tgt.x ~= nil and (sqrt((tgt.x - hero.x) * (tgt.x - hero.x) + (tgt.y - hero.y) * (tgt.y - hero.y)) > 1.5 * SAFE_RADIUS
                                      or not self:safe_spot(tgt.x, tgt.y)))) then
        tgt = nil
    end
    if not tgt then
        local cands = {}
        local r, s = SAFE_RADIUS, SAFE_STEP
        local x = hero.x - r
        while x <= hero.x + r + 1.0 do
            local y = hero.y - r
            while y <= hero.y + r + 1.0 do
                local d = sqrt((x - hero.x) * (x - hero.x) + (y - hero.y) * (y - hero.y))
                if d <= r then cands[#cands + 1] = {x, y, d} end
                y = y + s
            end
            x = x + s
        end
        table.sort(cands, function(a, b)              -- (equal ones in a fixed order: planner.lua)
            if a[3] ~= b[3] then return a[3] < b[3] end
            if a[1] ~= b[1] then return a[1] < b[1] end
            return a[2] < b[2]
        end)
        local found, tried = nil, 0
        for _, c in ipairs(cands) do
            local code = code_at(L, c[1], c[2])
            if code ~= CODE_KILL and L.kind_t[code + 1] == 2 and self:safe_spot(c[1], c[2]) then
                local f = self:follow_level(c[1], c[2])
                if f == nil then break end                 -- (being made: looked at again later)
                if SAI.dist_here(f, hero.x, hero.y) < huge then
                    found = {level = hero.level, x = c[1], y = c[2], t = t}
                    break
                end
                tried = tried + 1
                if tried >= 6 then break end
            end
        end
        tgt = found or {level = hero.level, t = t}
        self.safe_target = tgt
    end
    if tgt.x == nil then return nil end
    local f = self:follow_level(tgt.x, tgt.y)
    if not f then return nil end
    return {"moving to a safe spot", f}
end

-- refuges.compute: where to wait on ice (circling round a centre with no deadly ground and no monster's way near) and
-- on foot; the field to them, circling counter-clockwise inside the zone
local function turning_radius(L)
    local r = 0.0
    for c = 0, 253 do
        if L.kind_t[c + 1] == 0 and L.turn_t[c + 1] > 0 then
            r = max(r, L.move_t[c + 1] / math.rad(L.turn_t[c + 1]))
        end
    end
    return r > 0 and r or 92.0
end

local function refuges(L)
    local R = turning_radius(L)
    local gx, gy, cell = L.gx, L.gy, L.cell
    local work = 0
    local function spend(n)
        work = work + n
        if work >= 200 then
            local w = work
            work = 0
            SAI.job_spend(w * 0.12)
        end
    end
    -- deadly raster cells within a square of half-side k of each grid centre (_any_within at the centres): the rows
    -- around grown by k, merged, once per grid row
    local function near_kill(k)
        local out = {}
        for j = 0, gy - 1 do
            local rj = min(max(SAI.rint((cell * (j + 0.5)) / L.res), 0), L.ny - 1)
            local list, m = {}, 0
            for jj = max(rj - k, 0), min(rj + k, L.ny - 1) do
                local row = L.kill_rows[jj + 1]
                spend(1 + #row // 2)
                for q = 1, #row, 2 do
                    list[m + 1], list[m + 2] = row[q] - k, row[q + 1] + k
                    m = m + 2
                end
            end
            -- (sorted by start; membership of each centre walked along)
            local idx = {}
            spend(m)
            for q = 1, m // 2 do idx[q] = 2 * q - 1 end
            table.sort(idx, function(a, b) return list[a] < list[b] end)
            local p, reach_end = 1, -huge
            for i = 0, gx - 1 do
                local ri = min(max(SAI.rint((cell * (i + 0.5)) / L.res), 0), L.nx - 1)
                while p <= #idx and list[idx[p]] <= ri do
                    if list[idx[p] + 1] > reach_end then reach_end = list[idx[p] + 1] end
                    p = p + 1
                end
                out[j * gx + i + 1] = ri <= reach_end
            end
            spend(gx // 8)
        end
        return out
    end
    local nk_disk = near_kill(math.ceil((R + 16.0) / L.res))
    local nk_walk = near_kill(math.ceil(40.0 / L.res))
    local hz = L.haz
    local reach = hz and hz.reach or 50.0
    local slide_c, walk_r = {}, {}
    for j = 0, gy - 1 do
        spend(1)
        local cy = L.oy + cell * (j + 0.5)
        local rj = min(max(SAI.rint((cell * (j + 0.5)) / L.res), 0), L.ny - 1)
        for i = 0, gx - 1 do
            local id = j * gx + i + 1
            local cx = L.ox + cell * (i + 0.5)
            local ri = min(max(SAI.rint((cell * (i + 0.5)) / L.res), 0), L.nx - 1)
            local code = L.code_unpadded(ri, rj)
            local kind = L.kind_t[code + 1]
            spend(1)
            local sc = kind == 0 and not nk_disk[id]
            local wr = kind == 2 and code ~= CODE_KILL and not nk_walk[id]
            if (sc or wr) and hz then
                SAI.SEG_WORK = 0
                local md = seg_near(L, cx, cy, R + reach + 24.0)
                spend(SAI.SEG_WORK // 2)
                sc = sc and md > R + reach + 24.0
                wr = wr and md > reach + 60.0
            end
            slide_c[id], walk_r[id] = sc, wr
        end
    end
    local k = math.ceil(R / cell)
    local zone, any = {}, false
    local centres = {}
    for j = 0, gy - 1 do
        spend(gx)
        local rj = min(max(SAI.rint((cell * (j + 0.5)) / L.res), 0), L.ny - 1)
        for i = 0, gx - 1 do
            local id = j * gx + i + 1
            if slide_c[id] then centres[#centres + 1] = id end
            local z = walk_r[id]
            if not z then
                spend((2 * k + 1) * (2 * k + 1) // 4)
                local ri = min(max(SAI.rint((cell * (i + 0.5)) / L.res), 0), L.nx - 1)
                local code = L.code_unpadded(ri, rj)
                if L.kind_t[code + 1] ~= 2 and code ~= CODE_KILL then
                    for jj = max(j - k, 0), min(j + k, gy - 1) do
                        for ii = max(i - k, 0), min(i + k, gx - 1) do
                            if slide_c[jj * gx + ii + 1] then z = true break end
                        end
                        if z then break end
                    end
                end
            end
            zone[id] = z or false
            if z then any = true end
        end
    end
    if not any then return nil end
    local f = SAI.rescue_field(L, nil, zone)
    -- in the zone (on ice): circle round the nearest centre (a centre lies within R + a cell of a zone cell: looked
    -- for in the square around it, then among all if none)
    local kc = k + 1
    for id = 1, gx * gy do
        if zone[id] and not walk_r[id] and #centres > 0 then
            spend((2 * kc + 1) * (2 * kc + 1) // 2)
            local j, i = (id - 1) // gx, (id - 1) % gx
            local px, py = L.ox + cell * (i + 0.5), L.oy + cell * (j + 0.5)
            local best, bd = nil, huge
            for jj = max(j - kc, 0), min(j + kc, gy - 1) do
                for ii = max(i - kc, 0), min(i + kc, gx - 1) do
                    if slide_c[jj * gx + ii + 1] then
                        local sx, sy = L.ox + cell * (ii + 0.5), L.oy + cell * (jj + 0.5)
                        local d2 = (px - sx) * (px - sx) + (py - sy) * (py - sy)
                        if d2 < bd or (d2 == bd and best and (jj * gx + ii) < best[3]) then
                            best, bd = {sx, sy, jj * gx + ii}, d2
                        end
                    end
                end
            end
            if not best then
                for _, c in ipairs(centres) do
                    local cj, ci = (c - 1) // gx, (c - 1) % gx
                    local sx, sy = L.ox + cell * (ci + 0.5), L.oy + cell * (cj + 0.5)
                    local d2 = (px - sx) * (px - sx) + (py - sy) * (py - sy)
                    if d2 < bd then best, bd = {sx, sy}, d2 end
                end
            end
            local vx, vy = -(py - best[2]), px - best[1]
            local n = sqrt(vx * vx + vy * vy)
            if n > 1e-6 then f.pdir[2 * id - 1], f.pdir[2 * id] = vx / n, vy / n end
        end
    end
    f.endr = NEVER
    return f
end

function P_:refuge_level()
    local L = self.L
    if L.refuge_none then return nil end
    local f = field_job(L, "refuges", function()
        local r = refuges(L)
        if r == nil then L.refuge_none = true end
        return r or false
    end)
    if f == false then return nil end
    return f
end

-- ------------------------------------------------------------------------------------------------ the teammates
-- team: {{n, x, y, facing, sliding, alive, level, has, ai, profile}} (n: 0 the host, the AIs their index, the other
-- human players 100 + their player id)
-- LoopCourse.progress: path units travelled along a loop level (leg, lap of the hero), nil off the course
local function loop_progress(L, leg, lap, x, y)
    local d = SAI.dist_here(L.loop[leg].field, x, y)
    if not (d < huge) then return nil end
    local s = lap * L.loop_lap
    for k = 1, leg - 1 do s = s + L.loop_len[k] end
    return s + L.loop_len[leg] - d
end

local function lead_over(self, other)
    local L = self.L
    if L.loop then
        local lp = self.loop_pos or {1, 0}
        local mine = loop_progress(L, lp[1], lp[2], self.hx, self.hy)
        local pos = self.legs and self.legs[other[1]] or {1, 0}
        local theirs = loop_progress(L, pos[1], pos[2], other[2], other[3])
        if mine and theirs then return mine - theirs end
        return nil
    end
    local g = self.lead_goal or L.goal         -- (a trigger of the script to enter first: progress towards it)
    local da = SAI.dist_here(g, self.hx, self.hy)
    local dp = SAI.dist_here(g, other[2], other[3])
    if da < huge and dp < huge then return dp - da end
    return nil
end

-- Who goes back for whom (2026-12-22, evening). Each AI used to choose alone: with a player dead behind, all of them turned back. Now the
-- AIs of a level share the bodies: one AI a body, the one it costs the least. The cost is the way to the body (the real one: the lanes, the
-- one-way passages) and, for an AI that accompanies players (a living one level with it or further on: GROUP), TURN times what it goes back and has to
-- do again: nothing for an AI that comes from behind, which picks him up as it goes by; twice the distance for one that turns back. An AI ahead of all the
-- living players accompanies nobody: it counts the way only. A body on the way to another is chained to the same AI. The one chosen keeps its body
-- unless another is much nearer (KEEP); when it takes too long, a second one comes (LATE). An AI with nobody to save also picks up a body lying on its
-- way (BY_WAY ahead of it at most), whoever it was given to.
-- Worked out from the team alone, which is the same on every computer, by each AI when it decides; the way before the body's field is there: the difference
-- of the distances to the finish (only the AI chosen has the field made)
local GROUP, TURN, KEEP, KEEP_ROOM = SAI.SHARE_GROUP or 1200.0, SAI.SHARE_TURN or 1.0, 0.75, 300.0
local MATE_COST, MATE_FAR, LATE, LATE_PACE, LOST = 1.5, 3000.0, 4.0, 350.0, 2.5
local BY_WAY, BY_BACK, AHEAD = 1500.0, 300.0, 1.5
local GATE_EARLY, GATE_NEAR, GATE_LATE, GATE_WAIT = 6000.0, SAI.GATE_NEAR or 300.0, SAI.GATE_LATE or 1500.0, SAI.GATE_WAIT or 5.0

-- the way back from `ga` to `gb` (distances to the finish) through the passages nobody comes back through (L.oneway: the start, the landing, the length
-- of the way back or 0), when it is not the way there: huge (none), a length, or nil
local function way_back(L, ga, gb)
    local far
    for _, w in ipairs(L.oneway or {}) do
        if gb > w.mid and ga < w.mid then
            if w[3] <= 0.0 then return huge end
            far = max(far or 0.0, w[3])
        end
    end
    return far
end

-- the way from (x, y) to a body, in units (huge: none), and whether it is known (else worked out from the course)
local function way_to(L, b, x, y, g, chained)
    local J = L.fjobs
    local f = J and J.done[b.key]
    local straight = sqrt((b.x - x) * (b.x - x) + (b.y - y) * (b.y - y))
    if f then
        local d = SAI.dist_here(f, x, y)
        if d < huge then return d end
        -- (a field given early goes on being made: not reached yet is not "no way")
        -- (chained: from another body, which may lie on ground that kills, where there is no field)
        if not J.queued[b.key] then
            if straight <= UNREACHABLE_NEAR then return 3.0 * straight end
            if not chained then return huge end
        end
    end
    if g < huge and b.g < huge then
        return way_back(L, g, b.g) or max(straight, abs(g - b.g))
    end
    return 1.5 * straight
end

-- {[AI] = {body (team's number), asked}}
function P_:share(t, team, ctx, level)
    local L = self.L
    local S = L.share
    if not S then
        S = {to = {}, since = {}, ok = {}, cur = {}}
        L.share = S
    end
    if S.t == t then return S.out end
    S.t = t
    local dead = false
    for _, h in ipairs(team) do if h[7] == level and not h[6] then dead = true end end
    if not dead then                                                                 -- (nothing to share: nearly always)
        if next(S.since) then S.to, S.since, S.ok, S.cur = {}, {}, {}, {} end
        S.out = {}
        return S.out
    end
    local ais, humans, bodies, seen = {}, {}, {}, {}
    local goal = not L.loop and (self.lead_goal or L.goal) or nil
    local function g_of(x, y) return goal and SAI.dist_here(goal, x, y) or huge end
    for _, h in ipairs(team) do
        if h[7] == level then
            if h[6] then
                if h[9] then
                    if h[1] >= 1 then
                        ais[#ais + 1] = {n = h[1], x = h[2], y = h[3], g = g_of(h[2], h[3]), load = 0.0, own = {}, met = h[8], turn = (PROFILES[h[10] or "best"] or PROFILES.best).turn}
                    end
                else
                    humans[#humans + 1] = g_of(h[2], h[3])
                end
            else
                seen[h[1]] = true
                S.since[h[1]] = S.since[h[1]] or t
                local key = "r" .. SAI.rint(h[2] / 48.0) .. ":" .. SAI.rint(h[3] / 48.0)
                if S.ok[h[1]] == nil or S.ok[h[1]][1] ~= key then S.ok[h[1]] = {key, self:revivable(h[2], h[3])} end
                if S.ok[h[1]][2] then
                    bodies[#bodies + 1] = {n = h[1], x = h[2], y = h[3], g = g_of(h[2], h[3]), key = key, mate = h[1] >= 1 and h[1] < 100}
                end
            end
        end
    end
    for n in pairs(S.since) do if not seen[n] then S.since[n], S.to[n], S.ok[n] = nil, nil, nil end end
    for _, a in ipairs(ais) do
        a.free, a.x0, a.y0, a.g0 = a.g < huge, a.x, a.y, a.g
        for _, g in ipairs(humans) do if g <= a.g + GROUP then a.free = false end end
    end
    local out, given = {}, {}
    local function cost(a, b)
        local d = way_to(L, b, a.x, a.y, a.g, a.load > 0.0)
        local old = S.to[b.n]
        local mine = old and old.k == a.n and a.load == 0.0 and S.cur[a.n] == b.n          -- (the one it is on its way to)
        if not (d < huge) then
            -- (carried by a lane: no field there for a moment)
            if mine and t - old.seen < LOST and way_back(L, a.g, b.g) ~= huge then return 0.0, 0.0 end
            return nil
        end
        if mine then old.seen = t end
        local again = (a.g < huge and b.g < huge) and max(d + b.g - a.g, 0.0) or d              -- (not known: all of it)
        if b.mate and not a.free and d > MATE_FAR then return nil end               -- (it stays with the players)
        local c = d + (a.free and 0.0 or TURN * a.turn * again) + (a.met and 2000.0 or 0.0)
        if b.mate then c = MATE_COST * c end
        if mine then c = KEEP * c - KEEP_ROOM end
        return a.load + c, d, again
    end
    -- (somebody else to save on this side of a passage nobody comes back through, b lying beyond it: those of this side first)
    local function too_soon(a, b, list)
        if not L.oneway or not (a.g < huge and b.g < huge) then return 0.0 end
        for _, w in ipairs(L.oneway) do
            if a.g > w.mid and b.g < w.mid then
                for _, o in ipairs(list) do if o ~= b and o.g > w.mid and o.g < huge and (list ~= bodies or not given[o.n]) then return 1e5 end end
            end
        end
        return 0.0
    end
    local function give(a, b, d, asked)
        given[b.n] = a.n
        local old = S.to[b.n]
        if not old or old.k ~= a.n then S.to[b.n] = {k = a.n, at = t, d0 = a.load + d, seen = t} end
        a.own[#a.own + 1] = b
        if asked then out[a.n] = {b.n, true} end
        a.load, a.x, a.y, a.g = a.load + d, b.x, b.y, b.g
    end
    -- (-ai save: the AI asked for goes to the player who asked, before all)
    for _, a in ipairs(ais) do
        local pid = ctx.save and ctx.save[a.n]
        if pid then
            local n = pid == ctx.host_pid and 0 or 100 + pid
            for _, b in ipairs(bodies) do
                if b.n == n and not given[n] then
                    local d = way_to(L, b, a.x, a.y, a.g)
                    if d < huge then give(a, b, d, true) end
                end
            end
        end
    end
    for _ = 1, #bodies do
        local best, ba, bb, bd
        for _, b in ipairs(bodies) do
            if not given[b.n] then
                for _, a in ipairs(ais) do
                    local c, d = cost(a, b)
                    if c then c = c + too_soon(a, b, bodies) end
                    if c and (best == nil or c < best) then best, ba, bb, bd = c, a, b, d end
                end
            end
        end
        if not best then break end
        give(ba, bb, bd)
    end
    for n in pairs(S.to) do if not given[n] then S.to[n] = nil end end
    -- several bodies for one AI: the nearest first, those behind it before those further on (AHEAD: it has to go that way afterwards anyway)
    for _, a in ipairs(ais) do
        a.load, a.x, a.y, a.g = #a.own > 0 and 1.0 or 0.0, a.x0, a.y0, a.g0
        if #a.own > 0 and not out[a.n] then
            local best, bn = huge, a.own[1].n
            for _, b in ipairs(a.own) do
                local d = way_to(L, b, a.x, a.y, a.g)
                if b.g < a.g then d = AHEAD * d end
                if S.cur[a.n] == b.n then d = KEEP * d - KEEP_ROOM end
                d = d + too_soon(a, b, a.own)
                if d < best then best, bn = d, b.n end
            end
            out[a.n] = {bn}
        end
    end
    for _, b in ipairs(bodies) do
        local o = S.to[b.n]
        if o then
            local late = not b.mate and t - max(o.at, S.since[b.n] + CIRCLE_DELAY) > LATE + o.d0 / LATE_PACE
            local best, ba
            for _, a in ipairs(ais) do
                if not out[a.n] then
                    local c, d, again = cost(a, b)
                    if c and d <= BY_WAY and again <= BY_BACK then
                        out[a.n] = {b.n}                                             -- (it lies on its way)
                    elseif c and (best == nil or c < best) then
                        best, ba = c, a
                    end
                end
            end
            if late and ba then out[ba.n] = {b.n} end                                -- (the second one)
        end
    end
    S.cur = {}
    for n, o in pairs(out) do S.cur[n] = o[1] end
    S.out = out
    return out
end

-- at the waiting place before a passage nobody comes back through (L.oneway; GATE_NEAR from that place): this AI must not go through yet. `body`: the teammate it goes to, lying on
-- this side (the way to him is being made: 2 to 6 s, in which it was through); else the last AI on this side waits for a living player close behind, who
-- could die there once it is through (GATE_LATE behind at most, GATE_WAIT s at most a passage). Returns the field to the waiting place (it
-- goes to and fro there), "slow" while that one is being made, or nil
function P_:gate_hold(t, hero, team, body)
    local L = self.L
    if not L.oneway or SAI.NO_GATE then return nil end
    local g = SAI.dist_here(L.goal, hero.x, hero.y)
    local gate, f
    for _, w in ipairs(L.oneway) do                                                  -- (from the start of the level to its finish)
        if w[4] then
            w.at = w.at or SAI.dist_here(L.goal, w[4], w[5])                         -- (its waiting place)
            if g > w.mid and g < w.at + GATE_EARLY then
                local h = self:follow_level(w[4], w[5])                              -- (asked for before it is needed)
                if not gate then gate, f = w, h end
            end
        end
    end
    if not gate then return nil end
    if body and self.planner and SAI.dist_here(L.goal, body[2], body[3]) > gate.mid then self.planner.this_side = true end
    f = f and to_stay(f)
    if g > gate.at + GATE_NEAR then return nil end
    if body then return SAI.dist_here(L.goal, body[2], body[3]) > gate.mid and (f or "slow") or nil end
    local late = false
    for _, h in ipairs(team) do
        if h[7] == hero.level and h[1] ~= self.index and h[6] then
            local gh = SAI.dist_here(L.goal, h[2], h[3])
            if gh < huge and gh > g then
                if h[1] >= 1 and h[1] < 100 then return nil end                      -- (another AI behind this one: it sees to them)
                if gh > g + 150.0 and gh < gate.at + GATE_LATE and self:active(t, h) then late = true end
            end
        end
    end
    if not late then return nil end
    if self.gate ~= gate then self.gate, self.gate_t = gate, t end
    if t - self.gate_t > GATE_WAIT then return nil end
    if self.planner then self.planner.this_side = true end
    return f or "slow"
end

-- the dead teammate this AI goes to {n, x, y...}, the time of its death, whether it asked for it (-ai save); or nil
function P_:rescue_target(t, hero, team, ctx, near_only)
    if not near_only then
        local mine = self:share(t, team, ctx, hero.level)[self.index]
        if not mine then return nil end
        for _, h in ipairs(team) do
            if h[1] == mine[1] then return h, self.L.share.since[h[1]], mine[2] end
        end
        return nil
    end
    self.dead_since = self.dead_since or {}
    for _, h in ipairs(team) do
        if h[6] or h[7] ~= hero.level then self.dead_since[h[1]] = nil elseif not self.dead_since[h[1]] then self.dead_since[h[1]] = t end
    end
    -- (its own hero in a demo: only an AI lying near it)
    local best, bd = nil, NEAR_RESCUE
    for _, h in ipairs(team) do
        if h[1] >= 1 and h[1] < 100 and h[1] ~= self.index and not h[6] and h[7] == hero.level and self:revivable(h[2], h[3]) then
            local r = self:rescue_level(h[2], h[3])
            local d = r and SAI.dist_here(r, hero.x, hero.y) or huge
            if d < bd then best, bd = h, d end
        end
    end
    return best, best and self.dead_since[best[1]]
end

-- piloter._active: is this player playing (on the ice, or moved ACTIVE_MOVE units within ACTIVE_WINDOW s)
function P_:active(t, h)
    self.activity = self.activity or {}
    local rec = self.activity[h[1]]
    if rec == nil or rec[4] ~= h[7] then
        rec = {-huge, h[2], h[3], h[7]}
        self.activity[h[1]] = rec
    end
    if h[5] or sqrt((h[2] - rec[2]) * (h[2] - rec[2]) + (h[3] - rec[3]) * (h[3] - rec[3])) > ACTIVE_MOVE then
        rec[1], rec[2], rec[3] = t, h[2], h[3]
    end
    return t - rec[1] <= ACTIVE_WINDOW
end

-- piloter._pack_target: the human player this AI follows; nil: the host, as before; "free": nobody (late starters only)
function P_:pack_target(t, hero, team, prof, ctx)
    local humans = {}
    local others = false
    for _, h in ipairs(team) do
        if (h[1] == 0 or h[1] >= 100) and h[7] == hero.level then humans[#humans + 1] = h end
        if h[1] >= 100 then others = true end
    end
    local fp = ctx.follow and ctx.follow[self.index]
    if fp ~= nil then
        for _, h in ipairs(humans) do
            if h[1] == 100 + fp or (h[1] == 0 and fp == ctx.host_pid) then return h end
        end
    end
    if #humans <= 1 and not others then return nil end
    if not self.pack or self.pack.level ~= hero.level then self.pack = {level = hero.level, members = {}, late = {}} end
    local members, late = self.pack.members, self.pack.late
    local Lp = self.L.path_length or 0.0
    local d_me = SAI.dist_here(self.L.goal, hero.x, hero.y)
    local done = (Lp > 0 and Lp < huge and d_me < huge) and (1.0 - d_me / Lp) or 0.0
    local playing = {}
    for _, h in ipairs(humans) do
        local act = self:active(t, h)
        if members[h[1]] then
            if h[6] and act then playing[h[1]] = true end
        elseif act then
            local lead = lead_over(self, h)
            if late[h[1]] then
                if lead ~= nil and lead <= prof.far then
                    late[h[1]] = nil
                    members[h[1]] = true
                    playing[h[1]] = true
                end
            elseif done > NO_BACK_FROM and lead ~= nil and lead > max(NO_BACK_LEAD, NO_BACK_SHARE * Lp) then
                late[h[1]] = true
            else
                members[h[1]] = true
                playing[h[1]] = true
            end
        end
    end
    local ranked = {}
    for _, h in ipairs(humans) do
        if playing[h[1]] then
            local lead = lead_over(self, h)
            if lead ~= nil then ranked[#ranked + 1] = {lead, h} end
        end
    end
    if #ranked == 0 then
        for _, h in ipairs(humans) do if late[h[1]] and h[6] then return "free" end end
        return nil
    end
    if #ranked == 1 and ranked[1][2][1] == 0 then return nil end
    table.sort(ranked, function(a, b) return a[1] < b[1] or (a[1] == b[1] and a[2][1] < b[2][1]) end)
    if prof.anchor == "near" then return ranked[#ranked][2] end
    if prof.name == "rusher" then return ranked[1][2] end
    return ranked[#ranked // 2 + 1][2]
end

-- piloter._others_nearby: the heroes this AI keeps its distance from on the ice (flat x, y, vx, vy), or nil
function P_:others_nearby(hero, team, speed)
    if not hero.sliding then return nil end
    local rows = {}
    for _, h in ipairs(team) do
        local mine = h[1] == self.index
        local keep = h[1] == 0 or h[1] >= 100 or (h[1] > 0 and h[1] < self.index)
        if not mine and keep and h[6] and h[7] == hero.level and abs(h[2] - hero.x) <= CROWD_RANGE
                and abs(h[3] - hero.y) <= CROWD_RANGE then
            local v = h[5] and speed or 0.0
            local a = math.rad(h[4])
            rows[#rows + 1] = h[2]
            rows[#rows + 1] = h[3]
            rows[#rows + 1] = v * cos(a)
            rows[#rows + 1] = v * sin(a)
        end
    end
    return #rows > 0 and rows or nil
end

-- ------------------------------------------------------------------------------------------------- the support
-- piloter.HeroPilot._support. ctx: {mode ("coop" / "versus"), demo, follow, host_pid, n_levels, team,
-- has_guardian}. Returns nil (play normally), "hold" (stand, on foot), "stay" (standing is worth much), or
-- {name, field} (a goal of its own: a rescue, going back, a refuge, a safe spot). Sets self.pace_frac (the leash).
function P_:support(t, hero, ctx, mission)
    local L = self.L
    local team = ctx.team or {}
    local prof = PROFILES[hero.profile or "best"] or PROFILES.best
    self.pace_frac = nil
    self.rescue_key = nil
    self.hx, self.hy = hero.x, hero.y
    if L.loop then
        -- (piloter._track_course: which leg each teammate is on, seen entering the targets one after the other)
        self.legs = self.legs or {}
        for _, h in ipairs(team) do
            if h[6] and h[7] == hero.level and h[1] ~= self.index then
                local pos = self.legs[h[1]] or {1, 0}
                self.legs[h[1]] = pos
                local e = L.loop[pos[1]].field.endr
                if h[2] >= e[1] and h[2] <= e[3] and h[3] >= e[2] and h[3] <= e[4] then
                    pos[1] = pos[1] % #L.loop + 1
                    if pos[1] == 1 then pos[2] = pos[2] + 1 end
                end
            end
        end
    end
    local p = nil                   -- the host's hero (the partner): nil when this pilot plays it (demo)
    local mates = {}
    for _, h in ipairs(team) do
        if h[1] == 0 and self.index ~= 0 then p = h end
        if h[1] > 0 and h[1] < 100 and h[1] ~= self.index then mates[#mates + 1] = h end
    end
    local mode = ctx.mode
    local lead_hero = p == nil
    local e0 = L.goal.endr
    local racing0 = mode == "versus" and prof.race and not (ctx.n_levels == nil or hero.level >= ctx.n_levels - 1)
    if L.hold_at_end and not SAI.NO_HOLD_AT_END and not racing0 and not hero.sliding and hero.x >= e0[1] - END_SWITCH and hero.x <= e0[3] + END_SWITCH
            and hero.y >= e0[2] - END_SWITCH and hero.y <= e0[4] + END_SWITCH then
        -- (the end island of these levels holds the trigger that ends the level: wait on touching it)
        return self:safe_spot(hero.x, hero.y) and "hold" or "stay"
    end
    if mode ~= "versus" and mode ~= "coop" then return nil end
    if lead_hero and not (mode == "coop" and #mates > 0) then return nil end
    -- (toward: the teammate waited for. On ice the hero cannot stand: it goes back toward that teammate until it is
    -- near enough (the leash's hysteresis, prof.go), then on again: to and fro between the leash's two distances, as the
    -- player saw it do. The refuges (circles in a safe place, a field of many seconds of work each level) are no longer
    -- used: SAI.USE_REFUGES)
    -- (slow: the way back is being worked out, 2 to 6 s. The AI went on at full speed meanwhile: 4300 units ahead of a player
    -- who had stopped, 1 time in 10, for a leash of 1000. Now it goes on as slowly as it can)
    local function slow()
        if hero.sliding and not SAI.NO_SLOW_WAIT then self.pace_frac = 0.0 end
    end
    local function wait(why, otherwise, toward)
        if not hero.sliding then
            if self:safe_spot(hero.x, hero.y) then return "hold" end
            local g = self:safe_goal(t, hero)
            if g then return g end
            return otherwise or "stay"
        end
        if toward and toward[7] == hero.level and toward[6] then
            local back = self:follow_level(toward[2], toward[3])
            if back then return {"waiting (" .. why .. "): back toward the teammate", back} end
            slow()
        end
        if SAI.USE_REFUGES then
            local r = self:refuge_level()
            if r then return {"waiting (" .. why .. ")", r} end
        end
        return otherwise
    end
    local e = L.goal.endr
    local near_end = hero.x >= e[1] - END_SWITCH and hero.x <= e[3] + END_SWITCH and hero.y >= e[2] - END_SWITCH
        and hero.y <= e[4] + END_SWITCH
    self.here = {hero.x, hero.y}
    if self.planner then self.planner.trade, self.planner.this_side = nil, nil end
    -- co-op: the rescue first
    if mode == "coop" then
        if not SAI.NO_WALL_COSTS then field_job(L, "walls", function() return SAI.wall_costs(L) end) end
        local tgt, since, asked = self:rescue_target(t, hero, team, ctx, lead_hero)
        if tgt then
            local rescue, approach = self:rescue_level(tgt[2], tgt[3], asked)
            local hold = self:gate_hold(t, hero, team, tgt)
            local to = L.share and L.share.to[tgt[1]]
            if hold == nil and to and to.k ~= self.index then
                -- (another AI sees to that one, beyond the passage: this one waits before it for a living player close behind, as below)
                local h = self:gate_hold(t, hero, team)
                if h and h ~= "slow" and hero.sliding then return {"waiting (no way back after this passage)", h} end
            end
            if rescue == nil then
                -- (being made: carry on; not into a passage nobody comes back from)
                if hold == "slow" then slow() elseif hold then return {"waiting (the way back is being made)", hold} end
                return nil
            end
            local sws = self.switches
            if sws and sws:course_blocked(hero.x, hero.y, t, rescue) then
                local sw = sws:choose(hero.x, hero.y, t)
                if sw and sw[1] == SAI.GOAL_SWITCH then return sw end
                return nil
            end
            if mission and mission.goal ~= SAI.GOAL_END and mission.fld then
                local dg = SAI.dist_here(mission.fld, hero.x, hero.y)
                if dg < huge and dg < SAI.dist_here(rescue, hero.x, hero.y) then return nil end
            end
            -- (too far to be there before the circle: the rescue at once, not a goal then another, each with its search)
            local left = CIRCLE_DELAY - (t - since)
            if left > 0.0 and SAI.dist_here(rescue, hero.x, hero.y) < 300.0 + 1200.0 * left then
                if not hero.sliding and sqrt((tgt[2] - hero.x) * (tgt[2] - hero.x) + (tgt[3] - hero.y) * (tgt[3] - hero.y)) < JOIN_STAND then
                    return self:safe_spot(hero.x, hero.y) and "hold" or "stay"
                end
                self.rescue_key = tgt[1] .. "|" .. since
                return {"join (waiting for the circle)", approach}
            end
            self.rescue_key = tgt[1] .. "|" .. since
            -- a player lying where the AI cannot come and leave alive (a dead end narrower than its turn): it went round and
            -- round there for 45 s, until its own death. After TRADE_AFTER s within TRADE_NEAR of the body, a plan that
            -- touches it is taken even if the AI dies next (a plan that lives always comes first)
            local human = tgt[1] == 0 or tgt[1] >= 100
            if self.near_key ~= self.rescue_key then self.near_key, self.near_t = self.rescue_key, nil end
            if self.near_t == nil and SAI.dist_here(rescue, hero.x, hero.y) < TRADE_NEAR then self.near_t = t end
            if human and self.near_t and t - self.near_t > (asked and TRADE_ASKED or TRADE_AFTER) and self.planner then self.planner.trade = true end
            return {"rescue", rescue}
        end
    end
    if lead_hero then return nil end
    -- the meteor mission replaces the leash (piloter._support's meteor level): stand where the AI waits
    if mode == "coop" and mission then
        self.waiting = false
        if not hero.sliding and (t - (self.thrown_t or -1e9) < IMPACT_WAIT or ((mission.goal == SAI.GOAL_THROW
                or mission.goal == SAI.GOAL_WAIT_THROW) and mission.fld
                and SAI.dist_here(mission.fld, hero.x, hero.y) <= ZONE_SLACK)) and not mission.stepping then
            return self:safe_spot(hero.x, hero.y) and "hold" or "stay"
        end
        return nil
    end
    local is_mission = hero.has_meteor and mission ~= nil
    if is_mission then self.waiting = false end
    local why = "too far ahead of the teammate"
    local followed = mode == "coop" and self:pack_target(t, hero, team, prof, ctx) or nil
    if mode == "coop" and not followed and not p[6] and p[7] == hero.level then
        -- (every player dead, another AI on its way to them: this one stays near, for the next one or if that AI dies)
        local S = L.share
        for _, h in ipairs(team) do
            if S and S.to[h[1]] and not h[6] and (h[1] == 0 or h[1] >= 100) then
                followed = {h[1], h[2], h[3], h[4], false, true, h[7], false, false}
                break
            end
        end
    end
    local free = followed == "free"
    local p_who = 0
    if free then
        followed = nil
        self.waiting = false
    elseif followed ~= nil then
        p = followed
        p_who = followed[1]
    end
    if mode == "coop" and prof.anchor == "near" and not is_mission and not free and p[6] and p[7] == hero.level then
        local ahead = lead_over(self, p)
        if ahead ~= nil then
            if ahead > BEHIND_BACK then
                self.waiting = true
                local back = self:follow_level(p[2], p[3])
                if back then return {"go back to the player", back} end
                slow()
                return wait("computing the path to the player")
            end
            if ahead > prof.far then self.waiting = true elseif ahead < prof.go then self.waiting = false end
            local soft = GUARD_PACE_FROM * prof.far
            if not self.waiting and ahead > soft then self.pace_frac = 1.0 - (ahead - soft) / (prof.far - soft) end
            why = "more than " .. floor(prof.far) .. " ahead of the player"
        end
    end
    if mode == "coop" and not is_mission then
        local hold = self:gate_hold(t, hero, team)
        if hold then
            if hold == "slow" then slow() elseif hero.sliding then return {"waiting (no way back after this passage)", hold}
            else return wait("no way back after this passage") end
        end
    end
    -- the chain: the hero just ahead (the player for AI 1, AI 1 for AI 2...), unless the pack decides
    local lead = p
    local leader = ctx.leader_of and ctx.leader_of[self.index]
    if leader ~= nil and leader ~= 0 then
        for _, h in ipairs(team) do if h[1] == leader and h[6] then lead = h end end
    end
    if followed ~= nil then lead = p end
    if mode == "coop" and p[6] and p[7] == hero.level then
        local over = lead_over(self, p)
        if over ~= nil and over <= 0 then
            lead = p
            if prof.anchor ~= "near" then self.waiting = false end
        end
    end
    if mode == "coop" and prof.anchor ~= "near" and not is_mission and not free and lead[7] == hero.level and lead[6] then
        local gap = lead_over(self, lead)
        if gap ~= nil then
            if gap > BACK_FACTOR * prof.far then
                self.waiting = true
                local back = self:follow_level(lead[2], lead[3])
                if back then return {"go back to the teammate", back} end
                slow()
                return wait("computing the path to the teammate")
            end
            if gap > prof.far then self.waiting = true
            elseif gap < prof.go then self.waiting = false
            elseif not self.waiting then self.pace_frac = 1.0 - (gap - prof.go) / (prof.far - prof.go) end
        end
    end
    local racing = mode == "versus" and prof.race and not (ctx.n_levels == nil or hero.level >= ctx.n_levels - 1)
    if near_end and not L.loop and p[7] <= hero.level and not racing and p[6] then
        return wait("finish: the player has not finished")
    end
    if mode ~= "coop" then return nil end
    if p[7] < hero.level then return wait("teammate on the previous level") end
    if p[7] > hero.level then return nil end
    if self.waiting then return wait(why, nil, lead) end
    return nil
end

-- ------------------------------------------------------------------------------- what the heroes learn of the terrain
-- piloter._learn: a hero that stood on foot and died with no monster near, or stopped sliding on "ice" and could not move
-- on, was standing on deadly ground: a disc deadly from now on, for every hero of the level (LEARNED, paint_kill_disc)
local STAND_DEATH, STAND_ON_ICE, LEARN_GAP, LEARN_RADIUS = 0.25, 0.6, 0.11, 32.0

local function ground_near(L, x, y, radius, kind)
    local res = L.res
    local k = floor(radius / res)
    local i0, j0 = floor((x - L.ox) / res + 0.5), floor((y - L.oy) / res + 0.5)
    for j = max(j0 - k, 0), min(j0 + k, L.ny - 1) do
        for i = max(i0 - k, 0), min(i0 + k, L.nx - 1) do
            local c = L.code_unpadded(i, j)
            if c ~= CODE_KILL and L.kind_t[c + 1] == kind then return true end
        end
    end
    return false
end

function P_:learn_deadly(x, y)
    local L = self.L
    L.learned = L.learned or {}
    for _, m in ipairs(L.learned) do
        if sqrt((x - m[1]) * (x - m[1]) + (y - m[2]) * (y - m[2])) < 0.5 * LEARN_RADIUS then return false end
    end
    L.learned[#L.learned + 1] = {x, y}
    -- (painted in the background, a few pieces: at once it stopped the game for 18 to 43 ms, reference Lua)
    field_job(L, "learned " .. #L.learned, function()
        SAI.paint_kill_disc(L, x, y, LEARN_RADIUS)
        return true
    end)
    return true
end

-- Something else than the ground may have killed a hero at (x, y): a monster, a shot or a unit of the map's script seen last ({id, x, y})
-- within 150 units, or a mortar's shell
local function killer_near(P, x, y)
    local function within(m, r) return (m[2] - x) * (m[2] - x) + (m[3] - y) * (m[3] - y) <= r * r end
    for _, lst in ipairs(P.tracker and P.tracker.seen or {}) do
        for _, m in ipairs(lst) do if within(m, 150.0) then return true end end
    end
    local mortars = P.world and P.world.mortars
    for _, m in ipairs(mortars and mortars.table or {}) do if within(m, m[5] + 40.0) then return true end end
    return false
end

function P_:learn(t, hero)
    local L = self.L
    if not L then return end
    local prev = self.lprev
    self.lprev = {t = t, x = hero.x, y = hero.y, alive = hero.alive, sliding = hero.sliding, level = hero.level}
    local still = self.still
    local dense = prev ~= nil and t - prev.t <= LEARN_GAP
    if dense and prev.alive and not hero.alive and still and not prev.sliding and prev.t - still[1] >= STAND_DEATH
            and prev.level == hero.level and prev.level == self.level then
        local gates = self.world and self.world.gates
        if code_at(L, prev.x, prev.y) ~= CODE_KILL and not (gates and gates:beside(prev.x, prev.y))
                and not self.L.lava and not killer_near(self, prev.x, prev.y) then
            self:learn_deadly(prev.x, prev.y)
        end
    end
    if not hero.alive or hero.sliding then
        self.still, self.lost_slide = nil, false
        return
    end
    if prev and prev.alive and prev.sliding then self.lost_slide = true end
    if still == nil or sqrt((hero.x - still[2]) * (hero.x - still[2]) + (hero.y - still[3]) * (hero.y - still[3])) > 8.0 then
        self.still = {t, hero.x, hero.y}
        if still ~= nil then self.lost_slide = false end
    elseif self.lost_slide and t - still[1] >= STAND_ON_ICE and dense then
        local c = code_at(L, hero.x, hero.y)
        if c ~= CODE_KILL and L.kind_t[c + 1] == 0 and not ground_near(L, hero.x, hero.y, 60.0, 2) then
            self:learn_deadly(hero.x, hero.y)
        end
        self.lost_slide = false
    end
end

-- ---------------------------------------------------------------------------- the triggers of the map's script
-- LevelBrain.sync_scripted: a hero inside the region of a trigger fires it (for the rest of the game); the level's
-- terrain is the one after it, else the one before; while a trigger the course needs is not fired, the goal is to enter
-- its region (the field made in the background, goals.lua)
SAI.SCRIPTED_FIRED = SAI.SCRIPTED_FIRED or {}
local function inside(r, x, y) return x >= r[1] and x <= r[3] and y >= r[2] and y <= r[4] end

function P_:sync_scripted(positions)
    local L = self.L
    local trigs = L.scripted
    if not trigs then return nil end
    local fired = SAI.SCRIPTED_FIRED
    for _, tr in ipairs(trigs) do
        if not fired[tr.name] then
            for _, p in ipairs(positions) do
                if inside(tr.rect, p[1], p[2]) then fired[tr.name] = true break end
            end
        end
    end
    L.scripted_on = L.scripted_on or {}
    for _, tr in ipairs(trigs) do
        local want = fired[tr.name] and true or false
        local on = L.scripted_on[tr.name]
        if on == nil then on = true end               -- (the level is built after the triggers)
        if on ~= want then
            -- repainted in the background (a few thousand cells: the rows of every grown copy around them)
            local me = self
            field_job(L, "repaint " .. tr.name .. tostring(want), function()
                local ch = {}
                local codes = want and tr.after or tr.before
                for q, c in ipairs(tr.cells) do ch[#ch + 1] = {c % L.nx, c // L.nx, codes[q]} end
                SAI.repaint(L, ch)
                L.scripted_on[tr.name] = want
                -- (the fields made on the old terrain: made again)
                if me.goals then me.goals.fields, me.goals.last, me.goals.ahead = {}, {}, {} end
                if me.switches then me.switches.ends, me.switches.touches = {}, {} end
                if L.fjobs then L.fjobs.done, L.fjobs.kept = {}, {} end
                return true
            end)
        end
    end
    for _, tr in ipairs(trigs) do
        if not fired[tr.name] and tr.needed then
            local x0, y0, x1, y1 = tr.rect[1], tr.rect[2], tr.rect[3], tr.rect[4]
            local m = 0.5 * L.cell
            local f = field_job(L, "trigger " .. tr.name .. " " .. (L.terrain_gen or 0), function()
                return SAI.goal_field(L, function(cx, cy)
                    return cx >= x0 - m and cx <= x1 + m and cy >= y0 - m and cy <= y1 + m
                end, nil)
            end)
            return f
        end
    end
    return nil
end
end

do -- mec_link.lua
-- slide_ai: all that the AI needs from MEC, in one place. The AI reads the game through MEC_core (its public table) and
-- the objects it gives (escapers, levels, monsters, terrain types): the names below must go on existing. SAI.missing()
-- looks for each of them at the start of the game: if one is not there any more, the AI stays off and says which.

SAI = rawget(_G, "SAI") or {}

-- The four things of MEC that MEC_core does not give: MEC_core.slideAi = {globals = ..., spawned = ..., setCoopModeActive = ...,
-- TurnOnSlide = ...} (README.md). Without it, the maps made by slide-ai-inmap export the `require` of MEC's bundle.
local INSIDE = {
    globals = {"globals", "globals"},
    spawned = {"globals", "udg_spawned_monster_units"},
    setCoopModeActive = {"src.core.08_GAME.Mode_coop.creation_dialogue", "setCoopModeActive"},
    TurnOnSlide = {"src.core.07_TRIGGERS.Slide_and_CheckTerrain_triggers.To_turn_on_slide", "TurnOnSlide"},
}
function SAI.inside(name)
    local given = MEC_core and MEC_core.slideAi
    if given and given[name] ~= nil then return given[name] end
    local req = rawget(_G, "SLIDE_AI_REQUIRE")
    if not req then return nil end
    local ok, m = pcall(req, INSIDE[name][1])
    return ok and type(m) == "table" and m[INSIDE[name][2]] or nil
end

-- The functions (and the fields, in FIELDS) used, by object
local FUNCTIONS = {
    MEC_core = {"getEscapers", "getLevels", "getMonstersAll", "getTerrainTypes"},
    escapers = {"get", "newAt", "destroyEscaper"},
    escaper = {"getId", "getHero", "isAlive", "isSliding", "createHeroAtStart", "removeHero", "moveHero", "enableSlide",
               "getHeroX", "getHeroY", "getHeroFacing", "setHeroFacing", "getRemainingDegreesToTurn",
               "setRemainingDegreesToTurn", "getSlideCurrentTurnPerPeriod", "setSlideLastAngleOrder", "getStaticSliding",
               "setLastTerrainType", "hasAutorevive", "setHasAutorevive", "isCoopInvul", "getHeroCollisionSize",
               "getHeroFlyHeight", "setHeroFlyHeight", "getSpeedZ", "setSpeedZ", "getLastZ", "setLastZ", "getOldDiffZ",
               "setOldDiffZ"},
    levels = {"get", "getCurrentLevel", "goToLevel", "goToNextLevel", "hasPlayersInLevel", "deactivateEmptyLevels",
              "getLevelProgression", "setLevelProgression", "setIsNoobEdit"},
    level = {"isActivated", "activate"},
    terrainType = {"getTerrainTypeId", "getKind"},
    monster = {"getId"},
    monsterType = {"isClickable"},
}
local FIELDS = {levels = {"levelProgressionState"}, level = {"id", "monsters", "monsterSpawns", "meteors"}}
-- With several players, these too (since MEC moves a sliding hero on its player's computer first): without them, the
-- computers of the players would not decide the same.
local ASYNC = {"getSyncedHeroX", "getSyncedHeroY", "getSyncedHeroFacing", "isSyncedStaticSliding", "setAsyncSlideEnabled"}
local ASYNC_FIELDS = {"isAsyncSlideEnabled"}
local ASYNC_ALSO = {"setSlideCurrentTurnPerPeriod"}         -- (an older MEC may have it without the ones above)

local function any(list)
    if type(list) ~= "table" then return nil end
    for i = 0, 200 do if list[i] ~= nil then return list[i] end end
    for _, v in pairs(list) do return v end
end

-- the names that are not there: {"escaper.getHero", ...}
function SAI.missing()
    local out = {}
    local function look(what, object, names, kind)
        if object == nil then return end                         -- (none in this map: a map without monsters)
        for _, n in ipairs(names) do
            local ok, v = pcall(function() return object[n] end)
            if not ok or v == nil or (kind and type(v) ~= kind) then out[#out + 1] = what .. "." .. n end
        end
    end
    look("MEC_core", MEC_core, FUNCTIONS.MEC_core, "function")
    if #out > 0 then return out end
    local ok, err = pcall(function()
        local escapers, levels = MEC_core.getEscapers(), MEC_core.getLevels()
        look("escapers", escapers, FUNCTIONS.escapers, "function")
        look("levels", levels, FUNCTIONS.levels, "function")
        look("levels", levels, FIELDS.levels)
        local e
        for p = 0, 23 do e = e or escapers:get(p) end
        look("escaper", e, FUNCTIONS.escaper, "function")
        local async = false
        for _, n in ipairs(ASYNC) do async = async or (e and e[n] ~= nil) end
        if async or (e and e.isAsyncSlideEnabled ~= nil) then
            look("escaper", e, ASYNC, "function")
            look("escaper", e, ASYNC_ALSO, "function")
            look("escaper", e, ASYNC_FIELDS)
        end
        local lv = levels:get(0) or levels:get(1)
        look("level", lv, FUNCTIONS.level, "function")
        look("level", lv, FIELDS.level)
        local m = lv and lv.monsters and any(lv.monsters.data)
        look("monster", m, FUNCTIONS.monster, "function")
        look("monsterType", m and m.mt, FUNCTIONS.monsterType, "function")
        local types = MEC_core.getTerrainTypes()
        look("terrainTypes", types, {"data"}, "table")
        look("terrainType", any(types and types.data), FUNCTIONS.terrainType, "function")
    end)
    if not ok then out[#out + 1] = tostring(err) end
    return out
end
end

do -- glue.lua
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
end

do -- commands.lua
-- slide_ai: the AIs' heroes in the game: the chat commands, the players' slots they take, the levels they go through, the
-- orders of the engine given to the heroes (glue.lua's SAI.engine_tick, called from the tick here). The same file in the maps of
-- slide-ai-inmap and in the module for MEC.
-- Modes (chat command -ai): coop (the AIs help the player), race (the player against the AIs, "solo" level progression:
-- everyone advances alone; fast death and respawn, endless lives) and demo (the AIs also play the player's hero). Each AI
-- hero belongs to a computer player, else to a free slot. Time is counted in ticks of 10 ms.
-- Every player of the game commands the AIs. The one who called them last (hero 0, "the host" below) is the one the levels, the
-- race and the demo go by.
-- Every computer of the game runs all this and must do exactly the same: no clock, no reading of a file, nothing that
-- depends on the local player but the texts shown.

SAI = rawget(_G, "SAI") or {}

do
    local PERIOD = 0.01
    local ticks = 0
    local failed = false
    local WALK_REORDER_ANGLE = 20
    -- Walk order towards a near point, renewed before reaching it: towards a point 1500 units away,
    -- the path Warcraft chose strayed from the straight line (120 deg instead of 135, death in the grass at
    -- the start of Back This); at 250 units, there is no path to search.
    local WALK_TARGET_DIST = 250
    local WALK_RENEW_DIST = 120
    local MOVE_ORDER = 851986             -- OrderId("move")
    -- Meteors: picked up when the hero walks over them, thrown at a "clickable" monster in range.
    local METEOR_NORMAL = FourCC("MND1")
    local METEOR_CHEAT = FourCC("MCD1")
    local PICKUP_RADIUS = 120
    local THROW_RANGE_DEFAULT = 600
    local pickRect = nil
    local meteorErrorShown = false
    -- the AIs' names: small text under each of their heroes
    local heroNames = {}                  -- hero index -> name
    -- mode chosen in the chat (-ai ...)
    local MAX_AI = 3
    -- the AIs' roles (support.lua; they all play with the same planner): the word typed in the game, the name shown above the hero
    -- versus only: a "racer" plays the whole map on its own (it passes the levels without waiting for the player, and
    -- waits at the end of the last one); a "rival" (and every other profile) waits for the player at the end of each
    -- level and starts again with the player when the player dies.
    local PROFILE_LABEL = {best = "Best", rusher = "Rusher", guardian = "Guardian", racer = "Racer", rival = "Rival"}
    local DEFAULT_PROFILES = {"best", "guardian", "rusher"}      -- AI 1, AI 2, AI 3 when none is asked
    local aiMode = "none"                 -- "none", "coop", "versus" (-ai race)
    local aiDemo = false                  -- -ai demo coop / race: the AI plays the host's hero too, under the same rules
    local aiCount = 0
    local aiProfiles = {}                 -- AI number k -> its role (best, rusher, guardian, racer, rival)
    local aiPaused = false
    local aiSkills = {}                   -- AI number k (0: the host's hero in demo) -> its strength, 1 to 5 (nil: 5, full)
    local nextLevelOrig = nil
    local HOLD_LOCK = 60                  -- 0.6 s: commands already on their way ignored after a stop at the finish
    local humanDead = false
    local nameTags, nameTagText = {}, {}
    local namesHidden = {}                -- -sn 0 / -sn 1 (like MEC's own -sn): player id -> does not see the names of the AIs
    local NAME_HEIGHT = 0.018             -- size of the text (~8 pt)

    -- State of each piloted hero (1: local player; 2+: the AI heroes)
    local function newHero(index)
        return {index = index, pending = {}, castLockUntil = 0, nextThrow = 0}
    end
    local heroes = {newHero(0)}           -- heroes[1]: local player; heroes[k + 1]: AI number k
    local aiEscs = {}                     -- AI number k -> its escaper
    local followOf = {}                   -- AI k -> player id it follows (-ai follow k p), nil: chosen by the AI
    local saves = {}                      -- -ai save: {player = id, ai = the AI asked for or nil, going = the AI on its way}, oldest first
    local saveOf = {}                     -- AI k -> player id it goes to rescue first
    local levelsPatched = false
    local REVIVE_AFTER = 600              -- 6 s: an AI hero still dead -> recreated at the start of its level

    -- The host: the player who called the AIs last (hero 0)
    local hostId = nil
    -- (in SAI: this function has as many locals as Lua allows. host_left: the host has just changed, the one before left)
    SAI.host_left = false
    function SAI.in_game(p)
        return GetPlayerController(Player(p)) == rawget(_G, "MAP_CONTROL_USER")
            and GetPlayerSlotState(Player(p)) == PLAYER_SLOT_STATE_PLAYING
    end
    local function hostPlayerId()
        if hostId == nil then
            -- before any -ai: the first human player of the game (the same on every computer)
            local ok, id = pcall(function()
                for p = 0, bj_MAX_PLAYERS - 1 do
                    if GetPlayerController(Player(p)) == rawget(_G, "MAP_CONTROL_USER")
                            and GetPlayerSlotState(Player(p)) == PLAYER_SLOT_STATE_PLAYING then
                        return p
                    end
                end
                return nil
            end)
            hostId = (ok and id) or 0
        elseif not SAI.in_game(hostId) then
            -- the host left the game: the next human player still there (the AIs waited for the hero that was left behind), one with a
            -- hero rather than one who only watches
            for _, watching in ipairs({false, true}) do
                for p = 0, bj_MAX_PLAYERS - 1 do
                    local e = SAI.in_game(p) and MEC_core and MEC_core.getEscapers():get(p)
                    if e and e:getHero() or watching and SAI.in_game(p) then
                        hostId, SAI.host_left = p, true
                        return hostId
                    end
                end
            end
        end
        return hostId
    end

    -- (the host's escaper, the same on every computer)
    local function localEscaper()
        local escapers = MEC_core and MEC_core.getEscapers()
        return escapers and escapers:get(hostPlayerId())
    end

    local function heroEscaper(h)
        if h.index == 0 then
            return localEscaper()
        end
        return aiEscs[h.index]
    end

    -- to everybody / to the player who typed the command
    local function say(text)
        DisplayTimedTextToPlayer(GetLocalPlayer(), 0, 0, 8, "|cff00ff00AI|r: " .. text)
    end
    local function tell(text)
        DisplayTimedTextToPlayer(GetTriggerPlayer() or GetLocalPlayer(), 0, 0, 12, "|cff00ff00AI|r: " .. text)
    end

    local function currentLevel(esc)
        local levels = MEC_core.getLevels()
        return levels and levels:getCurrentLevel(esc)
    end

    -- Monsters of the heroes' levels and of the next ones (getMonstersAll: the ~2500 monsters of the map,
    -- going through them 25 times a second cost the game).
    local function monsterLists(levelsOfHeroes)
        local lists, seen = {}, {}
        local ok = pcall(function()
            local levels = MEC_core.getLevels()
            for _, lv in ipairs(levelsOfHeroes) do
                for _, l in ipairs({lv, levels and levels.get and levels:get(lv.id + 1)}) do
                    if l and l.monsters and l.monsters.data and not seen[l] then
                        seen[l] = true
                        lists[#lists + 1] = l.monsters.data
                    end
                end
            end
        end)
        if not ok or not lists[1] then
            lists = {MEC_core.getMonstersAll()}
        end
        return lists
    end

    -- Clickable monsters of a level (the list is looked up again every 2 s: restarting a level makes new monsters)
    local clickables = {}
    local lastShell = {}                  -- mortar monster id -> tick of its last shell
    local shellTrig = nil
    local SENSOR_TYPE = FourCC("Ei01")    -- (Death/MortarSplash: SENSOR_TYPE_ID)
    local function setupShells()
        shellTrig = CreateTrigger()
        for i = 0, bj_MAX_PLAYER_SLOTS - 1 do
            TriggerRegisterPlayerUnitEvent(shellTrig, Player(i), EVENT_PLAYER_UNIT_DAMAGING, nil)
        end
        TriggerAddAction(shellTrig, function()
            local target = BlzGetEventDamageTarget()
            if target and GetUnitTypeId(target) == SENSOR_TYPE then
                lastShell[GetUnitUserData(target)] = ticks
            end
        end)
    end
    -- (the monsters a meteor carried to a region brings down, by unit type: SAI.DATA.delivered)
    local delivered = nil
    local function clickableMonsters(lv)
        if not delivered then
            delivered = {}
            for _, ty in ipairs(SAI and SAI.DATA and SAI.DATA.delivered or {}) do delivered[FourCC(ty)] = true end
        end
        local c = clickables[lv]
        if not c or ticks - c.at > 200 then
            c = {at = ticks, list = {}}
            if lv.monsters and lv.monsters.data then
                for _, m in pairs(lv.monsters.data) do
                    if m.mt and m.mt.isClickable and m.mt:isClickable() then
                        c.list[#c.list + 1] = m
                    elseif next(delivered) and m.u and (delivered[GetUnitTypeId(m.u)] or delivered[m]) then
                        delivered[m] = true         -- (once it is taken away its type is gone)
                        c.list[#c.list + 1] = m
                    end
                end
            end
            clickables[lv] = c
        end
        return c.list
    end

    local function heldMeteor(hero)
        local item = UnitItemInSlot(hero, 0)
        if item then
            local id = GetItemTypeId(item)
            if id == METEOR_NORMAL or id == METEOR_CHEAT then
                return item
            end
        end
        return nil
    end

    -- (for the engine: glue.lua)
    SAI.ctl = {lastShell = lastShell, clickableMonsters = clickableMonsters, heldMeteor = heldMeteor,
               ensureShells = function() end}

    local function handleMeteor(h, esc)
        local hero = esc:getHero()
        if not hero or not esc:isAlive() then
            return
        end
        local hx, hy = GetUnitX(hero), GetUnitY(hero)
        local item = heldMeteor(hero)
        if not item then
            if UnitItemInSlot(hero, 0) then
                return
            end
            -- made where the hero is, never around (0, 0) and moved: the game cuts a rect at the world's edge when it is
            -- made, and slideme14's world ends at y = 0 (a rect of no height: no meteor was ever picked up there)
            local x0, y0, x1, y1 = hx - PICKUP_RADIUS, hy - PICKUP_RADIUS, hx + PICKUP_RADIUS, hy + PICKUP_RADIUS
            if pickRect then
                SetRect(pickRect, x0, y0, x1, y1)
            else
                pickRect = Rect(x0, y0, x1, y1)
            end
            local found = nil
            EnumItemsInRect(pickRect, nil, function()
                local it = GetEnumItem()
                if not found and GetItemTypeId(it) == METEOR_NORMAL and GetWidgetLife(it) > 0 then
                    found = it
                end
            end)
            if found then
                UnitAddItem(hero, found)
            end
            return
        end
        if ticks < h.nextThrow or esc:isSliding() then
            return          -- a meteor can only be thrown while walking
        end
        local range = THROW_RANGE_DEFAULT
        local abil = BlzGetItemAbility(item, FourCC("A002"))
        if abil then
            local r = BlzGetAbilityRealLevelField(abil, ABILITY_RLF_CAST_RANGE, 0)
            if r and r > 0 then
                range = r
            end
        end
        local lv = currentLevel(esc)
        for _, list in ipairs(monsterLists({lv})) do
            for _, m in pairs(list) do
                local u = m.u
                if u and m.mt and m.mt.isClickable and m.mt:isClickable() and IsUnitAliveBJ(u) then
                    local dx, dy = GetUnitX(u) - hx, GetUnitY(u) - hy
                    if dx * dx + dy * dy <= (range - 10) * (range - 10) then
                        UnitUseItemTarget(hero, item, u)
                        h.nextThrow = ticks + 50
                        h.castLockUntil = ticks + 80
                        return
                    end
                end
            end
        end
    end

    local function anglesDiff(a, b)
        local d = (a % 360) - (b % 360)
        if d < -180 then d = d + 360 end
        if d > 180 then d = d - 360 end
        return d
    end

    -- Text under each living hero; hidden otherwise (what a player sees: only the visibility depends on the computer)
    local function updateNameTags()
        local seen = not namesHidden[GetPlayerId(GetLocalPlayer())]
        for _, h in ipairs(heroes) do
            local name = heroNames[h.index]
            local esc = heroEscaper(h)
            local tag = nameTags[h.index]
            if name and esc and esc:getHero() and esc:isAlive() then
                if not tag then
                    tag = CreateTextTag()
                    SetTextTagPermanent(tag, true)
                    nameTags[h.index] = tag
                end
                if nameTagText[h.index] ~= name then
                    SetTextTagText(tag, name, NAME_HEIGHT)
                    SetTextTagColor(tag, 255, 210, 60, 200)
                    nameTagText[h.index] = name
                end
                SetTextTagPos(tag, SAI.hero_x(esc) - 7 * string.len(name), SAI.hero_y(esc) - 90, 0)
                SetTextTagVisibility(tag, seen)
            elseif tag then
                SetTextTagVisibility(tag, false)
            end
        end
    end

    -- Lanes (static slides): MEC's own clicks go through turnSliderToDirection, which ignores them in a lane, or
    -- bounds them to +-canTurnAngle around the lane angle once the hero is aligned. This script turns the hero
    -- directly, so it applies the same rule (To_turn_on_slide.ts).
    local function mod360(a)
        return a - 360 * math.floor(a / 360)
    end

    local function laneAngle(esc, angle)
        local ok, res = pcall(function()
            local ss = esc:getStaticSliding()
            if not ss then
                return angle
            end
            local cta = ss.canTurnAngle
            if not cta or cta <= 0 or ss:isAligningHero(esc) then
                return nil                              -- the click is ignored
            end
            local lane = ss.angle
            local d = mod360(angle - lane)
            if d < cta or d > 360 - cta then
                return angle
            end
            if d < 180 or mod360(lane - angle) > 180 then
                return mod360(lane + cta)
            end
            return mod360(lane - cta)
        end)
        if ok then
            return res
        end
        return angle                                    -- no lane API (older map): normal click
    end

    -- Backward ice (MEC To_turn_on_slide.ts): when the slide turns the hero half a turn (onto ice that slides backwards, off
    -- it onto other ice, onto it from the ground), MEC ignores for 0.5 s a click asking for about that half turn back. This
    -- script turns the hero directly: it applies the same rule, or the AI's command sent a moment before the reversal undid it
    -- (The Slide Garden level 5, 2026-11-21: the hero turned back into the wall). The reversal times are MEC's own, taken
    -- from its markSlideDirectionSwitch; a map without it has no such rule.
    local SWITCH_HOLD_TICKS = 50
    local SWITCH_HALF_TURN = 165
    local KEEP_ON_ANGLE = 45              -- (MEC's: AutoContinueAfterSliding)
    local switchTicks = {}                -- escaper id -> ticks of the last half turn made by the slide
    SAI.switch_ticks = switchTicks
    local function hookSlideSwitch()
        pcall(function()
            local t = SAI.inside("TurnOnSlide")
            if not t or type(t.markSlideDirectionSwitch) ~= "function" or t.slideAiHooked then
                return
            end
            local orig = t.markSlideDirectionSwitch
            t.markSlideDirectionSwitch = function(escaper, ...)
                pcall(function() switchTicks[escaper:getId() + 1] = ticks end)
                return orig(escaper, ...)
            end
            t.slideAiHooked = true
        end)
    end

    local function applyCommand(h, esc, angle, stop)
        local hero = esc:getHero()
        if not hero or not esc:isAlive() then
            return
        end
        h.keepOn = not stop
        if stop then
            -- a walking hero stops where it is; nothing stops a sliding one, but it will stand where it leaves the ice
            h.lastWalkAngle, h.walkX, h.walkY = nil, nil, nil
            if not esc:isSliding() and ticks >= h.castLockUntil then          -- (not during the throw of a meteor)
                pcall(IssueImmediateOrder, hero, "stop")
            end
            return
        end
        if esc:isSliding() then
            angle = laneAngle(esc, angle)
            local sw = switchTicks[esc:getId() + 1]
            if angle ~= nil and sw and ticks - sw < SWITCH_HOLD_TICKS
                    and math.abs(anglesDiff(angle, SAI.hero_facing(esc))) >= SWITCH_HALF_TURN then
                angle = nil                             -- the half turn back, just after the reversal: ignored
            end
            if angle ~= nil then
                esc:setRemainingDegreesToTurn(anglesDiff(angle, SAI.hero_facing(esc)))
                esc:setSlideLastAngleOrder(angle)      -- like a click (used by terrains that reverse)
                h.lastWalkAngle = nil
            end
        else
            -- On grass: a move order, only if the direction changes clearly or if the
            -- hero has stopped (16 orders a second make it stamp on the spot).
            local moving = GetUnitCurrentOrder(hero) == MOVE_ORDER
            if ticks < h.castLockUntil then
                -- meteor throw in progress: do not interrupt it
            elseif h.lastWalkAngle == nil or not moving or math.abs(anglesDiff(angle, h.lastWalkAngle)) > WALK_REORDER_ANGLE
                    or (h.walkX and (SAI.hero_x(esc) - h.walkX) * (SAI.hero_x(esc) - h.walkX) + (SAI.hero_y(esc) - h.walkY) * (SAI.hero_y(esc) - h.walkY) < WALK_RENEW_DIST ^ 2) then
                local a = math.rad(angle)
                local x = SAI.hero_x(esc) + WALK_TARGET_DIST * SAI.cos(a)
                local y = SAI.hero_y(esc) + WALK_TARGET_DIST * SAI.sin(a)
                local area = bj_mapInitialPlayableArea
                x = math.max(GetRectMinX(area) + 64, math.min(GetRectMaxX(area) - 64, x))
                y = math.max(GetRectMinY(area) + 64, math.min(GetRectMaxY(area) - 64, y))
                IssuePointOrder(hero, "move", x, y)
                h.lastWalkAngle = angle
                h.walkX, h.walkY = x, y
            end
        end
    end

    -- The ground that kills (its tiles' ids), from MEC's terrain types
    local DEATH_TILES = {}
    local function findDeathTiles()
        for _, t in pairs(MEC_core.getTerrainTypes().data) do
            if t:getKind() == "death" then DEATH_TILES[t:getTerrainTypeId()] = true end
        end
    end

    local function onDeathTile(x, y)
        local ok, t = pcall(GetTerrainType, x, y)
        return ok and t ~= nil and DEATH_TILES[t] == true
    end

    -- MEC takes a hero revived by a circle out of the death terrain by looking for a non-death point at 60 units, every
    -- 5 degrees. A hero that died deeper than that (it slides on for ~0.1 s after touching the terrain) is revived where it
    -- is, and dies again 0.3 s later: 2026-11-09, the rusher died 5 times at the same point in 25 s. True if MEC cannot
    -- take it out.
    local function trappedInDeathTerrain(x, y)
        if not onDeathTile(x, y) then
            return false
        end
        for a = 0, 71 do
            local r = math.rad(a * 5)
            if not onDeathTile(x + 60 * SAI.cos(r), y + 60 * SAI.sin(r)) then
                return false
            end
        end
        return true
    end

    -- AIs. Each AI has its escaper: a computer player if there is
    -- one in the game, else the first free slot. Modes:
    --   coop   : the player plays, the AIs help (shared "all" progression, MEC revive circles);
    --   versus : race, the player against the AIs ("solo" progression: everyone advances alone);
    --   demo   : the AIs also play the player's hero (hero 0 piloted).
    -- In coop and in race, an AI never finishes a level before the player (it waits at the finish).
    local function aiIndexOf(escaper)
        for k, e in pairs(aiEscs) do
            if e == escaper then
                return k
            end
        end
        return nil
    end

    local function aiHero(k)
        return heroes[k + 1]
    end

    local function isRacer(k)
        return aiMode == "versus" and aiProfiles[k] == "racer"
    end

    local function patchLevels()
        if levelsPatched then
            return
        end
        local levels = MEC_core.getLevels()
        -- MEC switches a level off when no human player is left in it (hasPlayersInLevel): monsters removed, finish
        -- area inactive. The AI heroes count too.
        levelsPatched = true
        local original = levels.hasPlayersInLevel
        levels.hasPlayersInLevel = function(self, lvlId)
            for _, e in pairs(aiEscs) do
                if self.levelProgressionState[e:getId()] == lvlId then
                    return true
                end
            end
            return original(self, lvlId)
        end
        -- -gotl X (and restarting a level): in "solo" progression, MEC only moves the player who types the
        -- command; the AIs follow
        local goTo = levels.goToLevel
        if goTo then
            levels.goToLevel = function(self, escaper, finished, lvlId)
                local ok = goTo(self, escaper, finished, lvlId)
                local mine = localEscaper()
                if ok and (escaper == nil or (mine and escaper == mine)) then
                    for k, e in pairs(aiEscs) do
                        pcall(function()
                            self.levelProgressionState[e:getId()] = lvlId
                            if e:getHero() then
                                e:removeHero()
                            end
                            e:createHeroAtStart()
                            local h = aiHero(k)
                            if h then
                                h.pending, h.lastWalkAngle, h.deadSince = {}, nil, nil
                            end
                        end)
                    end
                    pcall(function() self:deactivateEmptyLevels() end)
                end
                return ok
            end
        end
        -- coop / race: an AI does not pass the level before the player (two levels loaded: lag; in coop, MEC
        -- would move the player along with it)
        nextLevelOrig = levels.goToNextLevel
        if nextLevelOrig then
            levels.goToNextLevel = function(self, escaper, finished)
                local k = escaper and aiIndexOf(escaper)
                if k and (aiMode == "coop" or aiMode == "versus") then
                    local mine = localEscaper()
                    local myLv, dLv = mine and currentLevel(mine), currentLevel(escaper)
                    if isRacer(k) and dLv and dLv.id < (self.lastInstanceId or dLv.id) then
                        -- a racer goes through every level but the last one (there it waits like a rival: finishing
                        -- the map is left to the player)
                        local h = aiHero(k)
                        if h then
                            h.pending, h.lastWalkAngle, h.walkX, h.walkY = {}, nil, nil, nil
                        end
                        local passed = nextLevelOrig(self, escaper, finished)
                        -- (MEC's level stays the player's: its -restartLevel took him to the AI's, and -gotl refused that one)
                        mine = localEscaper()
                        myLv = mine and currentLevel(mine)
                        if myLv and self.currentLevel ~= nil then
                            self.currentLevel = myLv.id
                        end
                        return passed
                    end
                    if myLv and dLv and dLv.id >= myLv.id and aiMode == "coop" and not mine:isAlive() then
                        -- the player is dead: it goes to save them and only passes over the trigger; no
                        -- stop (stopped 0.6 s at each pass, the rescue hesitated)
                        return true
                    end
                    if myLv and dLv and dLv.id >= myLv.id then
                        -- it stops on the trigger (stop order, commands on their way ignored for 0.6 s), and we
                        -- answer "done" without doing anything (answering "impossible": MEC thinks it is the last level,
                        -- "You have finished the game", and in coop it switches the finish off and restarts the game)
                        local h = aiHero(k)
                        if h then
                            h.waitEnd = true
                            h.pending, h.lastWalkAngle, h.walkX, h.walkY = {}, nil, nil, nil
                            h.hold, h.holdUntil = true, ticks + HOLD_LOCK
                            local hero = escaper:getHero()
                            if hero and not escaper:isSliding() then
                                pcall(IssueImmediateOrder, hero, "stop")
                            end
                        end
                        return true
                    end
                end
                return nextLevelOrig(self, escaper, finished)
            end
        end
    end

    -- an escaper for AI number k (1, 2, ...)
    -- The AIs' players: the ids of the escapers this script created. MEC lists every escaper on its leaderboard for good
    -- (removeHero leaves the player there): 3 more players at each -ai command, 11 after three (2026-11-09). An escaper
    -- already created and not in use is reused; the ones the AIs no longer need are destroyed (dropAiEscaper).
    local aiCreated = {}

    local function dropAiEscaper(e)
        pcall(function() e:removeHero() end)
        local escapers = MEC_core.getEscapers()
        for id in pairs(aiCreated) do
            if escapers:get(id) == e then
                pcall(function() escapers:destroyEscaper(id) end)
                aiCreated[id] = nil
            end
        end
    end

    local function newAiEscaper()
        local escapers = MEC_core.getEscapers()
        local me = localEscaper()
        local myId = me and me:getId() or 0
        for id in pairs(aiCreated) do
            local e = escapers:get(id)
            if not e then
                aiCreated[id] = nil
            else
                local used = false
                for _, u in pairs(aiEscs) do
                    if u == e then
                        used = true
                    end
                end
                if not used then
                    return e
                end
            end
        end
        local id = nil
        for p = 0, bj_MAX_PLAYERS - 1 do
            if p ~= myId and not escapers:get(p) and GetPlayerController(Player(p)) == MAP_CONTROL_COMPUTER
                    and GetPlayerSlotState(Player(p)) == PLAYER_SLOT_STATE_PLAYING then
                id = p
                break
            end
        end
        if not id then
            for p = 0, bj_MAX_PLAYERS - 1 do
                if p ~= myId and not escapers:get(p) then
                    id = p
                    break
                end
            end
        end
        if not id then
            return nil
        end
        escapers:newAt(id)
        aiCreated[id] = true
        for p = 0, bj_MAX_PLAYERS - 1 do
            SetPlayerAlliance(Player(id), Player(p), ALLIANCE_SHARED_VISION, true)
        end
        return escapers:get(id)
    end

    -- The revive circles exist only in MEC's co-op mode (chosen at the start of the game, or -enableCoop true), with
    -- coopCircles on. `-ai coop` used to leave a game started in solo mode without any circle (2026-11-09): it switches
    -- the game to co-op, as -enableCoop true would; if MEC's settings are not reachable, the player is told what to type.
    local raceNoobEdit = nil              -- -ai race: nil (not racing), true (the race switched -ne on), false (it was on)

    local function enableCoopCircles()
        local g = SAI.inside("globals")
        if type(g) ~= "table" then
            say("no revive circles? Type -enableCoop true")
            return
        end
        -- MEC's own switch (messages, hooks) first; whatever it does, the flags the death handler reads are set
        if not g.coopModeActive then
            pcall(function() SAI.inside("setCoopModeActive")(true) end)
        end
        g.coopModeActive = true
        g.coopCircles = true
    end

    -- co-op: no automatic respawn (-ne), for the players and the AIs: a hero that has it does not count as alive for MEC (a
    -- player's death looked like the last hero's: back to the start, no circle)
    local function noAutorevive()
        for _, e in pairs(aiEscs) do
            e:setHasAutorevive(false)
        end
        for p = 0, bj_MAX_PLAYERS - 1 do
            local e = SAI.in_game(p) and MEC_core.getEscapers():get(p)
            if e and e:hasAutorevive() then
                e:setHasAutorevive(false)
            end
        end
    end

    -- The players dead now: fn(escaper)
    local function forDeadPlayers(fn)
        for p = 0, bj_MAX_PLAYERS - 1 do
            local e = SAI.in_game(p) and MEC_core.getEscapers():get(p)
            if e and e:getHero() and not e:isAlive() then
                pcall(fn, e)
            end
        end
    end

    -- Everybody on one level ("all") or each on his own ("solo"), the player staying on the level he is on. For "all" MEC keeps the last level
    -- anybody went to: after a race, the level of the AI ahead.
    local function setProgression(how)
        local levels = MEC_core.getLevels()
        if levels:getLevelProgression() == how then
            return
        end
        local me = localEscaper()
        local lv = me and currentLevel(me)
        if lv and how == "all" then
            if levels.currentLevel ~= nil then
                levels.currentLevel = lv.id
            end
        elseif lv and levels:getLevelProgression() == "all" then
            for p = 0, bj_MAX_PLAYERS - 1 do
                if MEC_core.getEscapers():get(p) then
                    levels.levelProgressionState[p] = lv.id
                end
            end
        end
        levels:setLevelProgression(how)
    end

    -- MEC settings for the mode (also checked continuously in tick)
    local function applyMode()
        if aiMode ~= "versus" and raceNoobEdit ~= nil then
            if raceNoobEdit then
                pcall(function() MEC_core.getLevels():setIsNoobEdit(false) end)
            end
            raceNoobEdit = nil
        end
        pcall(function()
            local levels = MEC_core.getLevels()
            local me = localEscaper()
            if aiMode == "coop" then
                enableCoopCircles()
                setProgression("all")
                noAutorevive()
            elseif aiMode == "versus" then
                -- race: everyone for themselves. Nobody revives anybody (MEC's co-op circles off, they may be on from a game
                -- started in co-op or from an earlier -ai coop), and every hero comes back by itself (-ne 1), the player's too.
                setProgression("solo")
                pcall(function()
                    local g = SAI.inside("globals")
                    g.coopModeActive = false
                    g.coopCircles = false
                end)
                -- -ne 1, MEC's own "noob edit": back at the start 0.3 s after a death (instead of 4 s), endless lives, the
                -- death terrain kills in 0.3 s. Put back as it was when the race ends (unless the player had it on already).
                pcall(function()
                    if raceNoobEdit == nil then
                        local st = levels.modeState and levels.modeState.noobEdit
                        raceNoobEdit = not (st and st.active)          -- true: the race switched it on
                        if raceNoobEdit then
                            levels:setIsNoobEdit(true)
                        end
                    end
                end)
                for _, e in pairs(aiEscs) do
                    e:setHasAutorevive(true)
                end
                if me then
                    me:setHasAutorevive(true)
                end
            elseif aiMode == "demo" then
                setProgression("solo")
                for _, e in pairs(aiEscs) do
                    e:setHasAutorevive(me and me:hasAutorevive() or false)
                end
            else
                setProgression("all")                         -- (MEC's default)
            end
        end)
    end

    -- Holds the AI heroes still (even on ice: the slide is cut) / lets them go (MEC reads the ground again).
    -- A hero created by -ai slides on its own until the engine plays it.
    -- except: the AIs (by number) not touched.
    local function holdAiHeroes(on, except)
        for k, e in pairs(aiEscs) do
            local h = aiHero(k)
            if h then
                h.pending = {}
            end
            local hero = not (except and except[k]) and e:getHero()
            if hero then
                if on then
                    pcall(function() e:enableSlide(false) end)
                    pcall(IssueImmediateOrder, hero, "stop")
                    PauseUnit(hero, true)
                else
                    PauseUnit(hero, false)
                    pcall(function() e:setLastTerrainType(nil) end)    -- ice: the slide resumes
                end
            end
        end
    end

    -- (Re)starts the AIs: n heroes, mode. The new ones appear at the start of the player's level; the players, and the AIs alive on
    -- that level, stay where they are. A demo starts from the start of the level: the player who asks for it and all the AIs, no other
    -- player. (Until 2026-12-25 every command did; MEC's -restartLevel does it)
    local function startAi(mode, n, demo)
        local me = localEscaper()
        if not me then
            return
        end
        local levels = MEC_core.getLevels()
        patchLevels()
        -- n AIs beside you; demo: and your hero, played by the AI too (aiCount: the heroes the AI plays)
        local own = demo and 1 or 0
        local nAi = math.max(0, math.min(MAX_AI, n or 1))
        if nAi == 0 and own == 0 then
            nAi = 1
        end
        n = nAi + own
        local lv = currentLevel(me)
        local levelId = lv and lv.id or 0
        -- the AIs that stay where they are (not one waiting at the finish when a race starts or ends: it only passes as it steps on it)
        local stay, elsewhere = {}, false
        for k, e in pairs(aiEscs) do
            local l, h = currentLevel(e), aiHero(k)
            local here = l and l.id == levelId
            elsewhere = elsewhere or not here
            stay[k] = not demo and here and e:getHero() and e:isAlive() and not (h and h.waitEnd and (mode == "versus" or aiMode == "versus")) or false
        end
        -- AI escapers: create the missing ones, remove the extra ones
        for k = 1, MAX_AI do
            if k <= nAi and not aiEscs[k] then
                aiEscs[k] = newAiEscaper()
                if not aiEscs[k] then
                    nAi = k - 1
                    n = nAi + own
                    say("no free slot left.")
                    break
                end
            elseif k > nAi and aiEscs[k] then
                dropAiEscaper(aiEscs[k])
                aiEscs[k] = nil
            end
        end
        for k = 1, MAX_AI do
            heroes[k + 1] = (k <= nAi) and (heroes[k + 1] or newHero(k)) or nil
        end
        local wasPaused = aiPaused
        aiMode, aiCount, aiPaused, aiDemo = mode, n, false, demo and true or false
        heroNames = {}
        for k = 1, math.max(n, 1) do
            aiProfiles[k] = aiProfiles[k] or DEFAULT_PROFILES[k]
            if k <= nAi then
                heroNames[k] = PROFILE_LABEL[aiProfiles[k]] or ("AI " .. k)
            end
        end
        if demo then
            heroNames[0] = "AI 0"
        end
        applyMode()
        levels.levelProgressionState[me:getId()] = levelId
        local function atStart(e)
            if e:getHero() then
                SAI.forget_slide(e)
                e:removeHero()
            end
            e:createHeroAtStart()
        end
        for k = 1, nAi do
            levels.levelProgressionState[aiEscs[k]:getId()] = levelId
            if not stay[k] then
                pcall(atStart, aiEscs[k])
            end
        end
        if elsewhere then
            pcall(function() levels:deactivateEmptyLevels() end)
        end
        if demo or not me:getHero() then
            pcall(atStart, me)
        end
        -- A player who is dead: nobody would bring him back (he died before the circles, or his circle is no use in a race)
        forDeadPlayers(mode == "versus" and atStart or function(e) e:enableTrigCoopRevive() end)
        for i, h in ipairs(heroes) do
            h.pending = {}
            if not stay[i - 1] then
                h.lastWalkAngle, h.waitEnd, h.hold, h.deadSince = nil, nil, nil, nil
            end
        end
        if aiCount > 0 then holdAiHeroes(false, not wasPaused and stay or nil) end
        say((demo and "demo, " or "") .. (mode == "coop" and "co-op" or "race")
            .. (nAi > 0 and ": " .. table.concat(aiProfiles, ", ", 1, nAi) or ""))
    end

    local function removeAi()
        local me, elsewhere = localEscaper(), false
        local lv = me and currentLevel(me)
        for k, e in pairs(aiEscs) do
            local l = currentLevel(e)
            elsewhere = elsewhere or not (l and lv and l.id == lv.id)
            dropAiEscaper(e)
            aiEscs[k] = nil
        end
        for k = 1, MAX_AI do
            heroes[k + 1] = nil
        end
        aiMode, aiCount, aiPaused, aiDemo = "none", 0, false, false
        heroNames, followOf, aiSkills = {}, {}, {}
        for _, tag in pairs(nameTags) do
            SetTextTagVisibility(tag, false)
        end
        applyMode()
        if elsewhere then                    -- (a race: the level of the AI ahead)
            pcall(function() MEC_core.getLevels():deactivateEmptyLevels() end)
        end
    end

    -- Pause: the AI heroes stop (even on ice: slide cut); resume: MEC re-evaluates the ground
    local function pauseAi(on)
        if aiCount == 0 then
            return
        end
        aiPaused = on
        holdAiHeroes(on)
        if on then
            say("paused (-ai start)")
        end
    end

    -- -ai save: which AI goes to whom. The one on its way goes on; else the one asked for; else the nearest along the level. A
    -- request ends when its player is alive again, or somewhere the AIs are not.
    local function assignSaves()
        for k = 1, MAX_AI do
            saveOf[k] = nil
        end
        local kept = {}
        for _, s in ipairs(saves) do
            local body = SAI.in_game(s.player) and MEC_core.getEscapers():get(s.player)
            if aiMode == "coop" and body and body:getHero() and not body:isAlive() then
                local lv = currentLevel(body)
                local best, bestWay = nil, nil
                for k = 1, MAX_AI do
                    local e = aiEscs[k]
                    local l = e and e:getHero() and e:isAlive() and currentLevel(e)
                    if l and lv and l.id == lv.id and not saveOf[k] then
                        local way = SAI.way_between(k, e, body)
                        if k == s.going then
                            way = -2
                        elseif k == s.ai then
                            way = -1
                        end
                        if bestWay == nil or way < bestWay then
                            best, bestWay = k, way
                        end
                    end
                end
                s.going = best
                if best then
                    saveOf[best] = s.player
                end
                kept[#kept + 1] = s
            end
        end
        saves = kept
    end

    local HELP = {
        "|cffffcc00-ai coop [1-3]|r  the AIs play with you and revive you",
        "|cffffcc00-ai race [racers] [rivals]|r  you against the AIs",
        "|cffffcc00-ai demo [coop|race]|r  the AI plays your hero too",
        "|cffffcc00-ai save [AI]|r  you are dead: an AI comes to revive you",
        "|cffffcc00-ai best | guardian | rusher | racer | rival [AI]|r  the role of an AI",
        "|cffffcc00-ai skill 1-5 [AI]|r  the strength of the AIs, or of one (5: full)",
        "|cffffcc00-ai follow <AI> [player | auto]|r  whom an AI follows (you by default)",
        "|cffffcc00-ai stop | start | remove|r",
    }

    local function aiCommand(msg)
        local words = {}
        for w in string.gmatch(string.lower(msg), "%S+") do
            words[#words + 1] = w
        end
        if words[1] ~= "-ai" then
            return
        end
        local cmd = words[2]
        -- -ai demo [coop|race] ...: the same as -ai coop ... / -ai race ..., your hero played by the AI too
        local demo = cmd == "demo"
        if demo then
            cmd = (words[3] == "race") and "race" or "coop"
        end
        -- the AI a command names (from `first` on; 0: the host's hero, in demo): nil if there is no such AI
        local function aiNamed(word, first)
            local k = tonumber(word)
            k = k and math.floor(k)
            if k and k >= first and k <= MAX_AI and heroes[k + 1] then
                return k
            end
            tell("no AI " .. (word or "given") .. " (" .. words[1] .. " for the commands)")
            return nil
        end
        local typer = GetTriggerPlayer() and GetPlayerId(GetTriggerPlayer()) or hostPlayerId()
        if PROFILE_LABEL[cmd] and aiCount > 0 and not demo then
            -- -ai <role> [AI number]: that AI (1 by default) plays that role from now on
            local k = aiNamed(words[3] or "1", aiDemo and 0 or 1)
            if k then
                aiProfiles[k] = cmd
                if heroNames[k] then heroNames[k] = PROFILE_LABEL[cmd] end
                say(string.format("AI %d: %s", k, cmd))
            end
            return
        end
        local n, tokens, nums = nil, {}, {}
        for i = 3, #words do
            if tonumber(words[i]) then
                n = tonumber(words[i])
                nums[#nums + 1] = math.floor(n)
            elseif PROFILE_LABEL[words[i]] then
                tokens[#tokens + 1] = words[i]
            end
        end
        if demo and cmd == "coop" then
            -- -ai demo coop N: N heroes played in all, yours included (AI 0, AI 1, ...): "-ai demo coop 3" used to give your
            -- hero and 3 AIs, 4 heroes (2026-11-18). -ai demo: 3 heroes.
            n = math.max(1, (#nums > 0 and n) or (#tokens > 0 and #tokens + 1) or 1) - 1
        end
        if cmd == "race" and #tokens == 0 then
            -- -ai race [racers] [rivals]: so many racers, then so many rivals (none given: one of each)
            local racers, rivals = nums[1] or 1, nums[2] or 0
            if demo and #nums > 0 and racers + (nums[2] or 0) == 0 then
                rivals = 0                        -- -ai demo race 0 0: your hero alone, played by the AI
            end
            racers = math.max(0, math.min(MAX_AI, racers))
            rivals = math.max(0, math.min(MAX_AI - racers, rivals))
            if racers + rivals == 0 and not demo then
                racers = 1
            end
            for k = 1, racers do tokens[#tokens + 1] = "racer" end
            for k = 1, rivals do tokens[#tokens + 1] = "rival" end
            n = racers + rivals
        elseif cmd == "race" then
            n = #tokens
        end
        local starting = cmd == "coop" or cmd == "race" or (cmd == "start" and aiCount == 0)
        if starting then
            -- (the player who calls the AIs: theirs are the level, the race, the hero played in demo)
            if SAI.in_game(typer) and MEC_core.getEscapers():get(typer) then
                hostId = typer
            end
        end
        if starting then
            aiProfiles[0] = nil
        end
        if #tokens > 0 and starting then
            n = n or #tokens
            for k = 1, MAX_AI do
                aiProfiles[k] = tokens[k] or DEFAULT_PROFILES[k]
            end
        elseif starting then
            for k = 1, MAX_AI do
                aiProfiles[k] = (cmd == "race") and "racer" or ({"guardian", "best", "rusher"})[k]
            end
        end
        if cmd == "coop" or cmd == "race" then
            startAi(cmd == "race" and "versus" or cmd, n, demo)
        elseif cmd == "skill" then
            -- -ai skill <1-5> [AI number]: all the AIs, or that one
            local v = tonumber(words[3])
            v = v and math.floor(v)
            if not v or v < 1 or v > 5 then
                tell("-ai skill 1-5 [AI]")
            elseif words[4] == nil then
                for k = 0, MAX_AI do aiSkills[k] = v end
                say("skill " .. v .. "/5")
            else
                local k = aiNamed(words[4], aiDemo and 0 or 1)
                if k then
                    aiSkills[k] = v
                    say(string.format("AI %d: skill %d/5", k, v))
                end
            end
        elseif cmd == "save" then
            local mine = MEC_core.getEscapers():get(typer)
            if aiCount == 0 or aiMode ~= "coop" then
                tell("only in co-op (-ai coop)")
            elseif aiPaused then
                tell("paused (-ai start)")
            elseif not mine or not mine:getHero() or mine:isAlive() then
                tell("you are alive")
            else
                local k = nil
                if words[3] then
                    k = aiNamed(words[3], 1)
                    if not k then return end
                end
                for i = #saves, 1, -1 do
                    if saves[i].player == typer then table.remove(saves, i) end
                end
                local s = {player = typer, ai = k}
                saves[#saves + 1] = s
                assignSaves()
                tell(s.going and string.format("AI %d is coming", s.going) or "no AI is free: the first one that is will come")
            end
        elseif cmd == "stop" then
            pauseAi(true)
        elseif cmd == "start" then
            if aiCount == 0 then
                startAi("coop", n)
            else
                pauseAi(false)
            end
        elseif cmd == "remove" then
            removeAi()
        elseif cmd == "follow" then
            -- -ai follow <AI> [player number | auto]: that AI follows that player (the one who types it by default)
            local k = aiNamed(words[3], 1)
            local who = words[4] or tostring(typer + 1)
            local pn = tonumber(who)
            pn = pn and math.floor(pn)
            if not k then
                return
            elseif who == "auto" then
                followOf[k] = nil
                say(string.format("AI %d follows whom it chooses", k))
            elseif pn and pn >= 1 and pn <= bj_MAX_PLAYERS and SAI.in_game(pn - 1) then
                followOf[k] = pn - 1
                say(string.format("AI %d follows player %d", k, pn))
            else
                tell("no player " .. who)
            end
        else
            for _, line in ipairs(HELP) do
                tell(line)
            end
        end
    end

    local function chatOfAll(t, text, exact)
        for p = 0, bj_MAX_PLAYERS - 1 do
            TriggerRegisterPlayerChatEvent(t, Player(p), text, exact)
        end
    end

    local function setupAiCommands()
        local t = CreateTrigger()
        chatOfAll(t, "-ai", false)
        TriggerAddAction(t, function()
            local ok, err = pcall(aiCommand, GetEventPlayerChatString())
            if not ok then
                print("slide_ai: -ai: " .. tostring(err))
            end
        end)
        -- -sn 0 / -sn 1: names of the AIs (MEC's own -sn hides the names of the players, not ours)
        local t3 = CreateTrigger()
        chatOfAll(t3, "-sn", false)
        TriggerAddAction(t3, function()
            local id = GetTriggerPlayer() and GetPlayerId(GetTriggerPlayer()) or 0
            local arg = string.match(string.lower(GetEventPlayerChatString() or ""), "^%-sn%s+(%S+)")
            if arg == "0" or arg == "false" or arg == "off" then
                namesHidden[id] = true
            elseif arg == "1" or arg == "true" or arg == "on" then
                namesHidden[id] = nil
            end
            pcall(updateNameTags)
        end)
    end

    -- Race: the player has just respawned; the AI heroes restart with them (same level, same place,
    -- same facing). Dead ones are recreated first.
    local function syncAiToHuman(me, k, e)
        local levels = MEC_core.getLevels()
        local lv = currentLevel(me)
        if lv then
            levels.levelProgressionState[e:getId()] = lv.id
        end
        if not e:getHero() or not e:isAlive() then
            if e:getHero() then
                e:removeHero()
            end
            e:createHeroAtStart()
        end
        local hero = e:getHero()
        if not hero then
            return
        end
        pcall(function() e:enableSlide(false) end)            -- no slide going on, no flight
        pcall(function()
            e:setLastZ(0)
            e:setOldDiffZ(0)
            e:setSpeedZ(0)
            e:setHeroFlyHeight(0, 0)
        end)
        pcall(IssueImmediateOrder, hero, "stop")              -- (StopUnit is internal to MEC)
        e:moveHero(SAI.hero_x(me), SAI.hero_y(me))
        pcall(function() e:setHeroFacing(SAI.hero_facing(me)) end)
        local h = aiHero(k)
        if h then
            h.pending, h.lastWalkAngle, h.deadSince, h.walkX, h.walkY = {}, nil, nil, nil, nil
        end
    end

    -- MEC restarts the level when the last hero dies, but when two heroes die together each one sees the other still
    -- alive and nobody restarts it: 2026-11-10, Impossible Slide level 7, the player and the 3 AIs dead for minutes. After
    -- 6 s with everybody dead (no one left to revive anyone), the level is started again for all, as startAi does.
    local allDeadSince = nil

    local function restartIfAllDead(me)
        if aiMode ~= "coop" and aiMode ~= "demo" then
            allDeadSince = nil
            return
        end
        local dead = not me:isAlive()
        for _, e in pairs(aiEscs) do
            if e:getHero() and e:isAlive() then
                dead = false
            end
        end
        -- (the other players: one of them alive can revive the others. The level used to start again under their feet)
        local lv0 = currentLevel(me)
        local others = {}
        for p = 0, bj_MAX_PLAYERS - 1 do
            local e = p ~= hostPlayerId() and SAI.in_game(p) and MEC_core.getEscapers():get(p) or nil
            local l = e and e:getHero() and currentLevel(e)
            if l and lv0 and l.id == lv0.id then
                others[#others + 1] = e
                if e:isAlive() then
                    dead = false
                end
            end
        end
        if not dead then
            allDeadSince = nil
            return
        end
        allDeadSince = allDeadSince or ticks
        if ticks - allDeadSince < 600 then
            return
        end
        allDeadSince = nil
        local levels = MEC_core.getLevels()
        local lv = currentLevel(me)
        local levelId = lv and lv.id or 0
        local list = {me}
        for _, e in pairs(aiEscs) do
            list[#list + 1] = e
        end
        for _, e in ipairs(others) do
            list[#list + 1] = e
        end
        for _, e in ipairs(list) do
            pcall(function()
                levels.levelProgressionState[e:getId()] = levelId
                if e:getHero() then
                    SAI.forget_slide(e)
                    e:removeHero()
                end
                e:createHeroAtStart()
            end)
        end
    end

    local function tick()
        local me = localEscaper()
        if SAI.host_left then
            SAI.host_left = false
            if aiDemo then
                removeAi()                   -- (never play the hero of a player who did not ask for it)
            end
        end
        if not me or not me:getHero() then
            ticks = ticks + 1
            return
        end
        -- MEC's own commands (-el, -gotl...) are for the names the map's author chose: the first player has them too in these maps, as in the
        -- companion's copies. Nothing else of MEC's commands is touched. (Not in the module: its developers decide.)
        if SAI.GIVE_RIGHTS then
            SAI.GIVE_RIGHTS = false
            pcall(function() me:setIsTrueMaximaxou(true) end)
        end
        -- The AIs must never be "AFK" for MEC (20 s without click, order, mouse or camera). On ice, they
        -- turn without giving orders: AFK after 20 s. And if all living heroes are AFK while a hero
        -- is dead (the player), MEC kills the AFK ones 8 s later: everyone restarts from the start, a life lost. MEC
        -- counts a move of the player's mouse (escaper.mouseX, read every 0.1 s): we move it
        -- by one unit, on the hero, every second.
        if aiCount > 0 and ticks % 100 == 50 then
            for _, e in pairs(aiEscs) do
                pcall(function()
                    if e:getHero() and e:isAlive() then
                        e.mouseX = SAI.hero_x(e) + ((ticks // 100) % 2 == 0 and 1 or -1)
                        e.mouseY = SAI.hero_y(e)
                    end
                end)
            end
        end
        if aiCount > 0 and ticks % 50 == 25 then
            pcall(function()
                local levels = MEC_core.getLevels()
                if aiMode == "coop" then
                    -- (the heroes must count as alive for MEC, and the player must not respawn alone)
                    setProgression("all")
                    noAutorevive()
                end
                -- each AI's level switched on (MEC only counts human players)
                for _, e in pairs(aiEscs) do
                    local l = levels:get(levels.levelProgressionState[e:getId()])
                    if l and not l:isActivated() then
                        l:activate(true)
                    end
                end
            end)
        end
        if aiMode == "versus" and aiCount > 0 and ticks % 10 == 0 then
            -- race: a rival is always on the player's level. The player passed a level (or went to another one) while the
            -- rival was dead or still on its way: it is put at the start of the player's level, alive, at once (it used to
            -- follow only when it was waiting at the finish, or when the player came back to life)
            local myLv = currentLevel(me)
            for k, e in pairs(aiEscs) do
                local dLv = currentLevel(e)
                if not isRacer(k) and myLv and dLv and myLv.id ~= dLv.id then
                    pcall(function()
                        local levels = MEC_core.getLevels()
                        levels.levelProgressionState[e:getId()] = myLv.id
                        if e:getHero() then
                            e:removeHero()
                        end
                        e:createHeroAtStart()
                        local h = aiHero(k)
                        if h then
                            h.pending, h.lastWalkAngle, h.deadSince, h.waitEnd, h.walkX, h.walkY = {}, nil, nil, nil, nil, nil
                        end
                        levels:deactivateEmptyLevels()
                    end)
                end
            end
        end
        if aiCount > 0 and ticks % 10 == 0 then
            for k, e in pairs(aiEscs) do
                local h = aiHero(k)
                if h and h.waitEnd then
                    -- the AI was waiting at the finish: the player passed (race: it passes too; coop: MEC did it)
                    local myLv, dLv = currentLevel(me), currentLevel(e)
                    if not (myLv and dLv) or myLv.id ~= dLv.id then
                        h.waitEnd = false
                        if aiMode == "versus" and not isRacer(k) and myLv and dLv and myLv.id > dLv.id
                                and nextLevelOrig then
                            pcall(nextLevelOrig, MEC_core.getLevels(), e, true)
                        end
                    end
                end
            end
        end
        if ticks % 50 == 0 then
            pcall(restartIfAllDead, me)
            if #saves > 0 then
                assignSaves()
            end
        end
        if aiMode == "versus" and aiCount > 0 then
            local alive = me:isAlive()
            if humanDead and alive then
                for k, e in pairs(aiEscs) do
                    if not isRacer(k) then        -- (a racer runs its own game)
                        local ok, err = pcall(syncAiToHuman, me, k, e)
                        if not ok then
                            print("slide_ai: versus: " .. tostring(err))
                        end
                    end
                end
            end
            humanDead = not alive
        end
        pcall(SAI.demo_slide, aiDemo and aiMode ~= "none" and not aiPaused and me or nil)
        if aiMode ~= "none" and aiCount > 0 and not aiPaused then
            local okE, errE = pcall(SAI.engine_tick, heroes, heroEscaper, me, currentLevel, ticks, aiProfiles,
                {mode = aiMode, demo = aiDemo, skill = aiSkills, follow = followOf, save = saveOf, host = hostPlayerId()})
            if not okE then
                SAI.err_count = (SAI.err_count or 0) + 1
                SAI.last_err = tostring(errE)
                if not SAI.errorShown then
                    SAI.errorShown = true
                    print("slide_ai engine: " .. tostring(errE))
                end
            end
        end
        for _, h in ipairs(heroes) do
            local esc = heroEscaper(h)
            if esc and esc:getHero() then
                if not esc:isAlive() then
                    h.pending = {}             -- dead: commands decided for the previous life
                    if not h.deadSince and (h.index >= 1 or aiDemo) then
                        -- where it was alive 0.5 s before it died (on the ice, away from the wall that killed it)
                        h.safe = nil
                        for i = #(h.trail or {}), 1, -1 do
                            if h.trail[i][1] <= ticks - 50 then
                                h.safe = h.trail[i]
                                break
                            end
                        end
                    end
                    h.deadSince = h.deadSince or ticks
                    if h.index >= 1 and aiMode ~= "coop" and ticks - h.deadSince > REVIVE_AFTER then
                        -- MEC did not respawn it (it only counts human players); coop: the player
                        -- (or another AI) revives it
                        h.deadSince = nil
                        pcall(function()
                            esc:removeHero()
                            esc:createHeroAtStart()
                        end)
                    end
                else
                    if h.deadSince and (h.index >= 1 or aiDemo) and h.safe then
                        -- just revived (circle): trapped in death terrain -> back to where it was safe (demo: the
                        -- player's hero too, the AI plays it)
                        local ok, err = pcall(function()
                            if trappedInDeathTerrain(SAI.hero_x(esc), SAI.hero_y(esc)) then
                                esc:moveHero(h.safe[2], h.safe[3])
                                h.trail = {}
                            end
                        end)
                        if not ok then
                            print("slide_ai: revive: " .. tostring(err))
                        end
                    end
                    h.deadSince = nil
                    if (h.index >= 1 or aiDemo) and ticks % 10 == 0 and not SAI.in_lane(esc) then
                        h.trail = h.trail or {}
                        h.trail[#h.trail + 1] = {ticks, SAI.hero_x(esc), SAI.hero_y(esc)}
                        if #h.trail > 40 then
                            table.remove(h.trail, 1)
                        end
                    end
                end
                if aiPaused and h.index >= 1 then
                    h.pending = {}             -- AI paused: no command
                end
                while h.pending[1] and ticks >= h.pending[1].at do
                    local c = table.remove(h.pending, 1)
                    applyCommand(h, esc, c.angle, c.stop)
                end
                -- Off the ice, the game stops the hero (MEC sends a player's on to its last click: AutoContinueAfterSliding): it gets
                -- its last order again at once, unless that was "stop" or a sharp turn; it stood there until the next order
                -- otherwise, up to 0.09 s. (The planner counts on it: fast.lua, KEEP_ON_ANGLE.)
                if h.index >= 1 or aiDemo then
                    if not esc:isAlive() then
                        h.iceTurn = nil
                    elseif esc:isSliding() then
                        -- (ice that slides backwards: MEC turns the hero round as it leaves it, it stops there)
                        h.iceTurn = (not esc.getSlideSpeed or esc:getSlideSpeed() >= 0) and (esc:getRemainingDegreesToTurn() or 0) or nil
                    elseif h.iceTurn then
                        if h.keepOn and not aiPaused and h.lastWalkAngle == nil and math.abs(h.iceTurn) <= KEEP_ON_ANGLE then
                            applyCommand(h, esc, (SAI.hero_facing(esc) + h.iceTurn) % 360, false)
                        end
                        h.iceTurn = nil
                    end
                end
                if ticks % 3 == 1 and aiMode ~= "none" and not aiPaused and (h.index >= 1 or aiDemo) then
                    local ok, err = pcall(handleMeteor, h, esc)
                    if not ok and not meteorErrorShown then
                        meteorErrorShown = true
                        print("slide_ai: meteor: " .. tostring(err))
                    end
                end
            end
        end
        if ticks % 2 == 0 and aiCount > 0 then
            local ok, err = pcall(updateNameTags)
            if not ok then
                print("slide_ai: hero names: " .. tostring(err))
            end
        end
        ticks = ticks + 1
    end

    local function start()
        if not SAI.DATA and not SAI.level_source_game then
            -- MEC with the AI, in a map nobody made the data of
            local t = CreateTrigger()
            chatOfAll(t, "-ai", true)
            TriggerAddAction(t, function() tell("this map has no data for the AI") end)
            return
        end
        SAI.LEVEL_FROM_GAME = not SAI.DATA    -- (the data may come after this file in the map's script)
        local missing = SAI.missing()
        if #missing > 0 then
            say("off: this version of MEC no longer has " .. table.concat(missing, ", "))
            return
        end
        findDeathTiles()
        hookSlideSwitch()
        setupAiCommands()
        pcall(setupShells)
        TimerStart(CreateTimer(), PERIOD, true, function()
            if failed then
                return
            end
            local ok, err = pcall(tick)
            if not ok then
                failed = true
                print("slide_ai: error, piloting stopped: " .. tostring(err))
            end
        end)
        if SAI.DEV then
            pcall(SAI.setup_chat)             -- (-sai: the test maps only)
        end
        say("type -ai to play with the AIs")
    end

    -- Once the map is started: 0.6 s into the game (MEC has made its escapers and its levels)
    local function atStart()
        local t = CreateTrigger()
        TriggerRegisterTimerEvent(t, 0.6, false)
        TriggerAddAction(t, function()
            local ok, err = pcall(start)
            if not ok then
                print("slide_ai: cannot start: " .. tostring(err))
            end
        end)
    end
    if rawget(_G, "main") then
        -- (this script after the map's own)
        local mapMain = main
        function main()
            mapMain()
            atStart()
        end
    else
        -- (this script among the map's custom scripts, after MEC's: its Global Initialization)
        onInitialization(atStart)
    end
end
end

SAI.VERSION = "9"
