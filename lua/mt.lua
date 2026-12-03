SAI = rawget(_G, "SAI") or {}
-- Port to Lua 5.3 of slide_ai/fast_planner._monster_table: where every monster is at each contact check of the horizon.
-- m: arguments (1-based tables; 2D ones flattened). Returns m_start, m_x, m_y, m_r, m_z, l_start, l_x, l_y, l_r
-- (the "start" lists hold 0-based starts, like the Python ones, for lua_kernel.lua).
-- (The monsters whose whole way stays out of reach of the hero over the whole horizon are left out before the loop over
-- the checks: they would never pass its test; the same table, much less work with hundreds of monsters.)

local sqrt, max, min = math.sqrt, math.max, math.min
local MW = 0                -- (the monsters' tables made: a monster or a line looked at, at a check; SAI.mtwork())
function SAI.mtwork() return MW end

-- distance from (hx, hy) to the segment from (ax, ay) along (dx, dy)
local function seg_dist(hx, hy, ax, ay, dx, dy)
    local l2 = dx * dx + dy * dy
    local t = 0.0
    if l2 > 0 then
        t = ((hx - ax) * dx + (hy - ay) * dy) / l2
        if t < 0.0 then t = 0.0 elseif t > 1.0 then t = 1.0 end
    end
    local qx, qy = ax + t * dx - hx, ay + t * dy - hy
    return sqrt(qx * qx + qy * qy)
end

function SAI.monster_table(m)
    local SLIDE_PERIOD, CHECK_PERIOD = 0.0075, 0.02
    local t0, nc, n_ticks, t_shift, hx, hy, vmax, slack = m.t0, m.next_check, m.n_ticks, m.t_shift, m.hx, m.hy, m.vmax, m.slack
    local a, dd, travel, pause, cycle, phase, reach, mz = m.mon_a, m.mon_d, m.mon_travel, m.mon_pause, m.mon_cycle,
        m.mon_phase, m.mon_reach, m.mon_z
    local p0, v, lt0, lt1, lreach = m.lin_p0, m.lin_v, m.lin_t0, m.lin_t1, m.lin_reach
    local nm, nq = #travel, #lt0
    local times, C = {}, 0
    local t = t0
    for _ = 1, n_ticks do
        t = t + SLIDE_PERIOD
        if t >= nc then
            nc = nc + CHECK_PERIOD
            C = C + 1
            times[C] = t
        end
    end
    -- the monsters that may come within reach at some check
    local far_max = C > 0 and vmax * (times[C] - t0) + slack or slack
    local mons, lins = {}, {}
    -- (and from which check on: the reach of the hero, far, grows with the time: a monster whose way is at d is looked at
    -- from the first check where far + its reach >= d; the checks' list of monsters grows, in the order of the monsters)
    local from = {}
    for i = 1, nm do
        local d = seg_dist(hx, hy, a[2 * i - 1], a[2 * i], dd[2 * i - 1], dd[2 * i])
        if d <= far_max + reach[i] + 1e-6 then
            local c0 = 1
            local need = d - reach[i] - slack - 1e-6
            if need > 0 and vmax > 0 then
                local tneed = t0 + need / vmax
                while c0 < C and times[c0] < tneed do c0 = c0 + 1 end
            end
            from[c0] = from[c0] or {}
            local l = from[c0]
            l[#l + 1] = i
        end
    end
    local tlo = C > 0 and times[1] + t_shift or 0.0
    local thi = C > 0 and times[C] + t_shift or 0.0
    for i = 1, nq do
        if not (thi < lt0[i] or tlo > lt1[i]) then
            -- (its way over the checks it is there: from max(tlo, t0) to min(thi, t1))
            local ta, tb = max(tlo, lt0[i]), min(thi, lt1[i])
            local ax = p0[2 * i - 1] + v[2 * i - 1] * (ta - lt0[i])
            local ay = p0[2 * i] + v[2 * i] * (ta - lt0[i])
            if seg_dist(hx, hy, ax, ay, v[2 * i - 1] * (tb - ta), v[2 * i] * (tb - ta)) <= far_max + lreach[i] + 1e-6 then
                lins[#lins + 1] = i
            end
        end
    end
    local m_start, l_start = {0}, {0}
    local m_x, m_y, m_r, m_z, l_x, l_y, l_r = {}, {}, {}, {}, {}, {}, {}
    local n, nl = 0, 0
    -- (m.first_ticks: the checks of that many ticks first; the rest, the steps after the horizon a plan in a lane goes on
    -- with, made only if one does: extend())
    local C1 = C
    if m.first_ticks then
        local tl = t0 + m.first_ticks * SLIDE_PERIOD + 1e-9
        C1 = 0
        while C1 < C and times[C1 + 1] <= tl do C1 = C1 + 1 end
    end
    local function rows(ca, cb)
    for c = ca, cb do
        local tm = times[c] + t_shift
        local far = vmax * (times[c] - t0) + slack
        if from[c] then
            -- (the monsters that come within reach now join the list, kept in their order)
            for _, i in ipairs(from[c]) do
                local q = #mons
                mons[q + 1] = i
                while q >= 1 and mons[q] > i do
                    mons[q + 1], mons[q] = mons[q], i
                    q = q - 1
                end
            end
        end
        for _, i in ipairs(mons) do
            local u = (tm + phase[i]) % cycle[i]
            local tr, pa = travel[i], pause[i]
            local sgm
            if u < tr then sgm = u / tr
            elseif u < tr + pa then sgm = 1.0
            elseif u < 2 * tr + pa then sgm = 1.0 - (u - tr - pa) / tr
            else sgm = 0.0 end
            local px = a[2 * i - 1] + dd[2 * i - 1] * sgm
            local py = a[2 * i] + dd[2 * i] * sgm
            local lim = far + reach[i]
            if (px - hx) * (px - hx) + (py - hy) * (py - hy) <= lim * lim then
                n = n + 1
                m_x[n], m_y[n], m_r[n], m_z[n] = px, py, reach[i], mz[i]
            end
        end
        MW = MW + #mons + #lins
        m_start[c + 1] = n
        for _, i in ipairs(lins) do
            if not (tm < lt0[i] or tm > lt1[i]) then
                local px = p0[2 * i - 1] + v[2 * i - 1] * (tm - lt0[i])
                local py = p0[2 * i] + v[2 * i] * (tm - lt0[i])
                local lim = far + lreach[i]
                if (px - hx) * (px - hx) + (py - hy) * (py - hy) <= lim * lim then
                    nl = nl + 1
                    l_x[nl], l_y[nl], l_r[nl] = px, py, lreach[i]
                end
            end
        end
        l_start[c + 1] = nl
    end
    end
    rows(1, C1)
    local extend = nil
    if C1 < C then
        -- (need: the check the kernel is at (1-based row); the rows made up to it and EXTEND_CHUNK more, not to the end:
        -- a check of one plan, followed into a lane for a few steps, does not pay for the whole lane)
        extend = function(need)
            if C1 < C then
                local upto = C
                if need then upto = min(C, max(need, C1 + 1) + (SAI.EXTEND_CHUNK or 50)) end
                rows(C1 + 1, upto)
                C1 = upto
            end
        end
    end
    return m_start, m_x, m_y, m_r, m_z, l_start, l_x, l_y, l_r, extend
end
