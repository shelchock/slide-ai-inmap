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
