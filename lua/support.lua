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
    math.cos, math.sin
local P_ = SAI.Pilot
local CODE_KILL = 255
local END_SWITCH = 48.0
local CIRCLE_DELAY, JOIN_STAND, PASS_PATH, NEAR_RESCUE = 1.3, 220.0, 800.0, 1200.0
local BACK_FACTOR, BEHIND_BACK, GUARD_PACE_FROM = 1.5, 1500.0, 0.5
local IMPACT_WAIT, ZONE_SLACK = 2.0, 10.0
local REVIVE_REACH, UNREACHABLE_NEAR, CROWD_RANGE = 56.0, 600.0, 700.0
local ACTIVE_MOVE, ACTIVE_WINDOW, NO_BACK_FROM, NO_BACK_SHARE, NO_BACK_LEAD = 100.0, 6.0, 0.5, 0.25, 1500.0
local EDGE, SAFE_RADIUS, SAFE_STEP, SAFE_RETRY, ESCAPE_REACH = 70.0, 500.0, 24.0, 1.0, 320.0
local FOLLOW_KEEP = 8
local NEVER = {1e18, 1e18, -1e18, -1e18}
SAI.SUPPORT_PROFILES = {
    best = {name = "best", anchor = "ahead", far = 2000.0, go = 1000.0, rescues = "passing"},
    rusher = {name = "rusher", anchor = "ahead", far = 2400.0, go = 1200.0, rescues = "passing"},
    guardian = {name = "guardian", anchor = "near", far = 1000.0, go = 0.0, rescues = "all"},
    rival = {name = "rival", anchor = "ahead", far = 2000.0, go = 1000.0, rescues = "passing"},
    racer = {name = "racer", anchor = "ahead", far = 2000.0, go = 1000.0, rescues = "passing", race = true},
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
    L.fjobs = L.fjobs or {done = {}, queue = {}, queued = {}}
    local J = L.fjobs
    local f = J.done[key]
    if f then return f end
    if not SAI.ASYNC then
        f = make()
        J.done[key] = f
        return f
    end
    if not J.queued[key] then
        J.queued[key] = true
        J.queue[#J.queue + 1] = {key = key, make = make, at = SAI.FJ_CALLS}
    end
    return nil
end

-- (a rescue's or a follow's field is urgent: made before the others, the one running (refuges: many seconds) paused
-- meanwhile; the AI went on its way 5 to 10 s after a teammate's death, its rescue field waiting behind the refuges)
local function urgent(key) return key:match("^[rf][%-%d]") ~= nil end      -- (r<x>:<y>, f<x>:<y>; not "refuges")
SAI.URGENT_FIELD_PIECES = 3

function SAI.field_jobs_work(L, pieces)
    SAI.FJ_CALLS = (SAI.FJ_CALLS or 0) + 1
    local J = L.fjobs
    if not J then return end
    -- (an urgent field queued or running: SAI.URGENT_FIELD_PIECES pieces this tick)
    local hurry = J.running and urgent(J.running.q.key)
    if not hurry then
        for _, q in ipairs(J.queue) do if urgent(q.key) then hurry = true break end end
    end
    if hurry then pieces = max(pieces, SAI.URGENT_FIELD_PIECES or 1) end
    for _ = 1, pieces do
        if J.running and not urgent(J.running.q.key) then
            for i, q in ipairs(J.queue) do
                if urgent(q.key) then
                    table.remove(J.queue, i)
                    J.paused = J.paused or {}
                    table.insert(J.paused, 1, J.running)
                    J.running = {q = q, co = SAI.cocreate(q.make)}
                    break
                end
            end
        end
        local jb = J.running
        if not jb then
            if J.paused and #J.paused > 0 then
                jb = table.remove(J.paused, 1)
            else
                local q = table.remove(J.queue, 1)
                if not q then return end
                jb = {q = q, co = SAI.cocreate(q.make)}
            end
            J.running = jb
        end
        local c0 = SAI.PROFILE_JOBS and os.clock()
        local ok, res = coroutine.resume(jb.co)
        if c0 then
            local dt = os.clock() - c0
            if not SAI.FJ_WORST or dt > SAI.FJ_WORST[1] then
                SAI.FJ_WORST = {dt, jb.q.key, debug.traceback(jb.co, "", 0)}
            end
        end
        if not ok then
            J.running = nil
            error(res)
        end
        if coroutine.status(jb.co) == "dead" then
            J.running = nil
            J.done[jb.q.key] = res
            J.queued[jb.q.key] = nil
            if SAI.FJ_LOG then
                print(string.format("FJ %s ready after %d calls (queue %d)", jb.q.key, SAI.FJ_CALLS - (jb.q.at or 0), #J.queue))
            end
        end
    end
end

-- piloter.rescue_level: (rescue: touch the body, approach: get near it without the touch counting), or nil meanwhile
function P_:rescue_level(x, y)
    local L = self.L
    local key = "r" .. SAI.rint(x / 48.0) .. ":" .. SAI.rint(y / 48.0)
    -- (MEC revives a body within 60 of it (Constants.COOP_REVIVE_DIST): the field goes to the ground within REVIVE_REACH
    -- (56) of it, a body a little into deadly ground too; reached: the square within 60 of it (+-42))
    local rect = {x - 42.0, y - 42.0, x + 42.0, y + 42.0}
    local f = field_job(L, key, function() return SAI.rescue_field(L, rect, nil, {x, y, REVIVE_REACH}) end)
    if not f then return nil end
    local approach = {dist = f.dist, pdir = f.pdir, dw = f.dw, dh = f.dh, gox = f.gox, goy = f.goy, cell = f.cell,
                      endr = NEVER}
    return f, approach
end

-- piloter.follow_level: the field to a teammate's place (computed again when it has moved 256 units)
function P_:follow_level(x, y)
    local L = self.L
    local key = "f" .. SAI.rint(x / 256.0) .. ":" .. SAI.rint(y / 256.0)
    local rect = {x - 150.0, y - 150.0, x + 150.0, y + 150.0}
    return field_job(L, key, function() return SAI.rescue_field(L, rect) end)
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
                or (tgt.x ~= nil and (sqrt((tgt.x - hero.x) ^ 2 + (tgt.y - hero.y) ^ 2) > 1.5 * SAFE_RADIUS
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
                local d = sqrt((x - hero.x) ^ 2 + (y - hero.y) ^ 2)
                if d <= r then cands[#cands + 1] = {x, y, d} end
                y = y + s
            end
            x = x + s
        end
        table.sort(cands, function(a, b) return a[3] < b[3] end)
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
    local can = SAI.yieldable and SAI.yieldable()
    local work = 0
    local function spend(n)
        work = work + n
        if work >= 4000 and can then work = 0; coroutine.yield() end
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
                        local d2 = (px - sx) ^ 2 + (py - sy) ^ 2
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
                    local d2 = (px - sx) ^ 2 + (py - sy) ^ 2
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

-- piloter._rescue_target: the dead teammate to go and rescue {n, hero state, time of its death}, or nil
function P_:rescue_target(t, hero, team, near_only, prof, has_guardian)
    self.dead_since = self.dead_since or {}
    local cands = {}
    for _, h in ipairs(team) do
        if h[1] ~= self.index and (not near_only or (h[1] > 0 and h[1] < 100)) then cands[#cands + 1] = h end
    end
    local seen = {}
    for _, h in ipairs(cands) do
        seen[h[1]] = true
        if h[6] or h[7] ~= hero.level then
            self.dead_since[h[1]] = nil
        elseif self.dead_since[h[1]] == nil then
            self.dead_since[h[1]] = t
        end
    end
    for k in pairs(self.dead_since) do if not seen[k] then self.dead_since[k] = nil end end
    local dist, dead = {}, {}
    for _, h in ipairs(cands) do
        if self.dead_since[h[1]] and self:revivable(h[2], h[3]) then
            local r = self:rescue_level(h[2], h[3])
            local d = r and SAI.dist_here(r, hero.x, hero.y) or huge
            local straight = sqrt((h[2] - hero.x) ^ 2 + (h[3] - hero.y) ^ 2)
            -- (carried by a lane: no field there; the rescue goes on, else the goal changed during the ride and the plan
            -- made for its end was dropped at the exit)
            local in_lane = hero.ss_x ~= nil and hero.ss_x > -99998.0 and hero.sliding
            if d < huge or straight <= UNREACHABLE_NEAR or in_lane then
                dist[h[1]] = d < huge and d or straight * 3.0
                dead[#dead + 1] = h
            end
        end
    end
    if #dead == 0 then return nil end
    local humans, mates = {}, {}
    for _, h in ipairs(dead) do
        if h[1] == 0 or h[1] >= 100 then humans[#humans + 1] = h else mates[#mates + 1] = h end
    end
    local by = function(a, b)
        if dist[a[1]] ~= dist[b[1]] then return dist[a[1]] < dist[b[1]] end
        return a[1] < b[1]
    end
    table.sort(humans, by)
    table.sort(mates, by)
    local player = humans[1]
    local d0 = player and dist[player[1]] or huge
    if near_only then
        if mates[1] and dist[mates[1][1]] < NEAR_RESCUE then return mates[1], self.dead_since[mates[1][1]] end
        return nil
    end
    local full = prof.rescues == "all" or not has_guardian
    local on_the_way = mates[1] ~= nil and dist[mates[1][1]] < PASS_PATH
    local take_mate
    if mates[1] and player then
        take_mate = (on_the_way and dist[mates[1][1]] < d0) or (full and dist[mates[1][1]] * 2.0 < d0)
    else
        take_mate = mates[1] ~= nil and (full or on_the_way)
    end
    if take_mate then return mates[1], self.dead_since[mates[1][1]] end
    if player then return player, self.dead_since[player[1]] end
    return nil
end

-- piloter._active: is this player playing (on the ice, or moved ACTIVE_MOVE units within ACTIVE_WINDOW s)
function P_:active(t, h)
    self.activity = self.activity or {}
    local rec = self.activity[h[1]]
    if rec == nil or rec[4] ~= h[7] then
        rec = {-huge, h[2], h[3], h[7]}
        self.activity[h[1]] = rec
    end
    if h[5] or sqrt((h[2] - rec[2]) ^ 2 + (h[3] - rec[3]) ^ 2) > ACTIVE_MOVE then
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
    -- co-op: the rescue first
    if mode == "coop" then
        local tgt, since = self:rescue_target(t, hero, team, lead_hero, prof, ctx.has_guardian)
        if tgt then
            local rescue, approach = self:rescue_level(tgt[2], tgt[3])
            if rescue == nil then return nil end          -- (being made: carry on)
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
            if t - since < CIRCLE_DELAY then
                if not hero.sliding and sqrt((tgt[2] - hero.x) ^ 2 + (tgt[3] - hero.y) ^ 2) < JOIN_STAND then
                    return self:safe_spot(hero.x, hero.y) and "hold" or "stay"
                end
                self.rescue_key = tgt[1] .. "|" .. since
                return {"join (waiting for the circle)", approach}
            end
            self.rescue_key = tgt[1] .. "|" .. since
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
                return wait("computing the path to the player")
            end
            if ahead > prof.far then self.waiting = true elseif ahead < prof.go then self.waiting = false end
            local soft = GUARD_PACE_FROM * prof.far
            if not self.waiting and ahead > soft then self.pace_frac = 1.0 - (ahead - soft) / (prof.far - soft) end
            why = "more than " .. floor(prof.far) .. " ahead of the player"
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
        if sqrt((x - m[1]) ^ 2 + (y - m[2]) ^ 2) < 0.5 * LEARN_RADIUS then return false end
    end
    L.learned[#L.learned + 1] = {x, y}
    SAI.paint_kill_disc(L, x, y, LEARN_RADIUS)
    return true
end

-- seen: the monsters' places seen last ({{id, x, y, facing}}), the spawned too
function P_:learn(t, hero)
    local L = self.L
    if not L then return end
    local prev = self.lprev
    self.lprev = {t = t, x = hero.x, y = hero.y, alive = hero.alive, sliding = hero.sliding, level = hero.level}
    local still = self.still
    local dense = prev ~= nil and t - prev.t <= LEARN_GAP
    if dense and prev.alive and not hero.alive and still and not prev.sliding and prev.t - still[1] >= STAND_DEATH
            and prev.level == hero.level and prev.level == self.level then
        local near = huge
        for _, lst in ipairs({self.seen_mons or {}, self.seen_spawned or {}}) do
            for _, m in ipairs(lst) do
                local d = sqrt((m[2] - prev.x) ^ 2 + (m[3] - prev.y) ^ 2)
                if d < near then near = d end
            end
        end
        if near > 150.0 and code_at(L, prev.x, prev.y) ~= CODE_KILL then self:learn_deadly(prev.x, prev.y) end
    end
    if not hero.alive or hero.sliding then
        self.still, self.lost_slide = nil, false
        return
    end
    if prev and prev.alive and prev.sliding then self.lost_slide = true end
    if still == nil or sqrt((hero.x - still[2]) ^ 2 + (hero.y - still[3]) ^ 2) > 8.0 then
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
                if L.goals then L.goals.ready = false end
                if me.goals then me.goals.fields, me.goals.last, me.goals.ahead = {}, {}, {} end
                if me.switches then me.switches.ends, me.switches.touches = {}, {} end
                if L.fjobs then L.fjobs.done = {} end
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
