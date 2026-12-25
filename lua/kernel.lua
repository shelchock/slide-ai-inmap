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
