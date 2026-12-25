"""The level data of a map for the in-map AI (data_<scene>.lua), computed by the project's tools (the project imported,
not modified). Per level:
  - the ground (codes) at its resolution, unpadded: rows of runs "<value letter><length in base 36>", rows separated
    by "/"; letters index `vals` (the code of each letter); the small deadly blobs (terrain.small_kill_mask) are their
    own letter, code 253 (deadly, grown by less: engine.lua);
  - the code tables (kind, slide move, max turn, inertia, walk speed) of the codes used;
  - the distance field to the finish (grid gx x gy, cell), in tenths of a unit, base 64: 2 characters a cell, the
    difference to the previous finite value ("!!": unreachable; "~" + 5 characters: the value itself; runs: "*" + count
    unreachable cells, "#" + count + difference: that many cells with the same difference; see field());
  - the fields of the meteors and of each monster to bring down (meteor levels), the same way;
  - the finish region; the monsters: MEC id, ends A and B, speed, pause (as the Python tracker starts them), reach (hero
    radius included), flight height.

    python tools/export_data.py <short name | map file> [output file]

It needs the slide-ai project (github.com/shelchock/slide-ai: its Python with numpy and numba), found in
SLIDE_AI_PROJECT or in a folder slide-ai / slide_ai_v2 beside this one. make_maps.bat runs it when a map is a new
version of a map the AI knows."""
import os
import sys
import warnings

import numpy as np

warnings.simplefilter("ignore")
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# the slide-ai project (github.com/shelchock/slide-ai): SLIDE_AI_PROJECT, else a folder slide_ai_v2 or slide-ai beside
# this one
PROJECT = os.environ.get("SLIDE_AI_PROJECT") or next(
    (p for p in (os.path.join(os.path.dirname(HERE), n) for n in ("slide_ai_v2", "slide-ai")) if os.path.isdir(p)),
    os.path.join(os.path.dirname(HERE), "slide-ai"))
# (the files given are those of the folder it is run from, not of the project's)
ARGS = [os.path.abspath(a) if a.endswith(".lua") or os.path.isfile(a) else a for a in sys.argv[1:]]
sys.path.insert(0, PROJECT)
os.chdir(PROJECT)

import piloter                                          # noqa: E402
from slide_ai import MAP_NAMES, MAPS                    # noqa: E402
OUT_DIR = os.path.join(HERE, "data")                    # (the data files)
from slide_ai.terrain import CODE_KILL, small_kill_mask  # noqa: E402

B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+-"
LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
SMALL = 253
GATES_LOG = None                                        # (print: what GateGround finds)


def b36(n):
    s = "0123456789abcdefghijklmnopqrstuvwxyz"
    out = ""
    while True:
        out = s[n % 36] + out
        n //= 36
        if n == 0:
            return out


def ground(codes, res):
    c = codes.astype(np.int64).copy()
    c[small_kill_mask(codes, res)] = SMALL
    vals = sorted(set(np.unique(c).tolist()))
    letter = {v: LETTERS[i] for i, v in enumerate(vals)}
    rows = []
    for row in c:
        change = np.flatnonzero(np.diff(row)) + 1
        starts = np.r_[0, change]
        ends = np.r_[change, len(row)]
        rows.append("".join(letter[int(row[s])] + b36(int(e - s)) for s, e in zip(starts, ends)))
    return vals, "/".join(rows)


def field(dist):
    """A field's distances, row major, in 0.1 units: each cell the difference to the previous one in 2 characters
    ("~" + 5: the value itself when too far), "!!" unreachable; runs: "*" + count (2 characters) unreachable cells,
    "#" + count + difference: that many cells with the same difference (the fields were 60 to 80% of the data: 2026-12-02,
    Penguin 7.3 -> 0.8 MB)."""
    v = np.asarray(dist, dtype=np.float64).ravel()
    toks = []                      # ("i",) unreachable, ("d", diff), ("a", q)
    prev = 0
    for x in v:
        if not np.isfinite(x):
            toks.append(("i", 0))
            continue
        q = int(round(x * 10.0))
        d = q - prev
        toks.append(("d", d) if -2048 <= d < 2048 else ("a", q))
        prev = q

    def c2(u):
        return B64[u // 64] + B64[u % 64]
    out = []
    i, n = 0, len(toks)
    while i < n:
        j = i
        while j + 1 < n and toks[j + 1] == toks[i] and j + 1 - i < 4095:
            j += 1
        run = j - i + 1
        k, val = toks[i]
        if k == "i":
            out.append("*" + c2(run) if run > 1 else "!!")
        elif k == "a":
            u = val
            assert 0 <= u < 64 ** 5
            out.append(("~" + "".join(B64[(u // 64 ** e) % 64] for e in range(4, -1, -1))) * run)
        elif run >= 3:
            out.append("#" + c2(run) + c2(val + 2048))
        else:
            out.append(c2(val + 2048) * run)
        i = j + 1
    return "".join(out)


def f(v):
    return repr(float(v))


def flat(a):
    """A Lua list of numbers (exact: repr)."""
    return "{" + ",".join(f(v) for v in np.asarray(a, dtype=np.float64).ravel()) + "}"


def finish_of(brain):
    """The course to the finish the AI follows: the level's, or, where lava spreads, the one that goes round the corridors its waves
    come up (goals.LevelGoals.levels)."""
    g = brain.goals
    if getattr(brain.level, "lava", None) is None or g is None or not g.active:
        return brain.level
    from slide_ai.goals import GOAL_END
    return g.levels[GOAL_END]


def features_lua(pl, finish):
    """The level's features as planner.lua wants them (lv.slides, relief flag, pads, portals, pmovers); "" if none."""
    out = []
    ent, ext, ang, mv, cta, box = pl._slides
    sl = getattr(pl._lv, "slides", None)
    if len(ang):
        keys = ",".join("%d,%d" % (int(x), int(y)) for x, y in sl.key)
        out.append("slides = {n = %d, ang = %s, mv = %s, cta = %s, box = %s, nbe = %d, ent = %s, nbx = %d, ext = %s, "
                   "key = {%s}}" % (len(ang), flat(ang), flat(mv), flat(cta), flat(box), len(ent), flat(ent), len(ext),
                                    flat(ext), keys))
    if pl._relief[5]:
        out.append("relief = true, jumps_only = %s" % ("true" if pl._jumps_only else "false"))
    px, py, pr, pj = pl._pads
    if len(pr):
        ids = getattr(pl._lv, "jump_pad_ids", None) or []
        out.append("pads = {n = %d, x = %s, y = %s, r = %s, j = %s, ids = {%s}}" % (
            len(pr), flat(px), flat(py), flat(pr), flat(pj), ",".join(str(int(i)) for i in ids)))
    po = pl._portals
    if len(po[0]):
        out.append("portals = {n = %d, ax = %s, ay = %s, bx = %s, by = %s, one = %s, r = %s, frz = %s}" % (
            len(po[0]), *(flat(v) for v in po)))
    if pl._pmovers is not None and len(pl._pmovers):
        # (an end carried by a monster of a ring: speed 0, the four numbers its centre, radius and degrees per second)
        out.append("pmovers = {rows = {%s}}" % ",".join(flat([0.0 if v == "ring" else v for v in r]) for r in pl._pmovers.rows))
    # the course's directions at the starts of its links (jumps, lanes, portals: towards the landing), which engine.lua's
    # SAI.directions cannot know from the distances alone: (cell index, dx, dy) where they differ
    from slide_ai.terrain import _direction_nb
    d = np.asarray(finish.dist, dtype=np.float64)
    none = np.full(d.shape, -1, dtype=np.int64)
    plain = _direction_nb(d, none, none)
    want = np.asarray(finish.path_dir, dtype=np.float64).reshape(d.shape + (2,))
    diff = np.argwhere(np.any(np.abs(plain - want) > 1e-9, axis=2))
    if len(diff):
        out.append("pdir_fix = {%s}" % ",".join("%d,%s,%s" % (int(j) * d.shape[1] + int(i), f(want[j, i, 0]),
                                                                f(want[j, i, 1])) for j, i in diff))
    lv = pl._lv
    # the monsters' ways (patrols and polylines: level.haz_*) with the largest reach (safe spots, refuges), the hero's
    # radius, and the length of the course (the share of the level done: the pack)
    if len(lv.haz_a):
        seg = np.concatenate([np.asarray(lv.haz_a, dtype=np.float64), np.asarray(lv.haz_b, dtype=np.float64)], axis=1)
        out.append("haz = {reach = %s, seg = %s}" % (f(float(np.max(lv.haz_reach)) + float(lv.hero_radius)), flat(seg)))
    # the triggers of the map's script that repaint the level (scripted.py): the level is computed after them; their
    # cells (flat raster indices) with the codes before and after, the region, whether the course needs them
    trigs = getattr(lv, "scripted", None) or []
    if trigs:
        out.append("scripted = {%s}" % ",".join(
            "{name = %r, rect = %s, needed = %s, cells = {%s}, before = {%s}, after = {%s}}" % (
                t["name"], flat(t["rect"]), "true" if t.get("needed", True) else "false",
                ",".join(str(int(c)) for c in t["cells"]), ",".join(str(int(c)) for c in t["before"]),
                ",".join(str(int(c)) for c in t["after"])) for t in trigs))
    hold = (lv.map_name, lv.index) in __import__("slide_ai.level", fromlist=["HOLD_AT_END"]).HOLD_AT_END
    if hold:
        out.append("hold_at_end = true")
    out.append("hero_radius = %s, path_length = %s" % (f(lv.hero_radius), f(lv.path_length)
                                                        if np.isfinite(lv.path_length) else "math.huge"))
    ll = getattr(pl._lv, "lane_links", None) or []
    if len(ll):
        # (the lanes' and portals' links of the rescue fields: start cell, landing cell, length)
        out.append("lane_links = {%s}" % ",".join("%d,%d,%d,%d,%s" % (int(a[0]), int(a[1]), int(b[0]), int(b[1]), f(n))
                                                   for a, b, n in ll))
        from slide_ai.level import oneway_passages
        ow = oneway_passages(pl._lv)
        if ow:
            # (the passages nobody comes back through: distances to the finish of the start, of the landing, way back or 0, where to
            # wait before it: x, y or false)
            out.append("oneway = {%s}" % ",".join("false" if v is None else f(v) for w in ow for v in w))
    return (",\n  " + ",\n  ".join(out)) if out else ""


def trackers_lua(brain, md, index):
    """The followers of the monsters that are not two-point patrols, as LevelBrain._make_trackers makes them (trackers.lua):
    path loops, the spawners' rectangles and kinds, the spawners themselves (their waves), the rings, the script-made
    patrols' reach and speed, the mortars. "" if none."""
    from slide_ai.spawners import level_spawners
    out = []
    if brain.paths is not None:
        out.append("loops = {%s}" % ",".join("{v = %s, speed = %s, reach = %s, mid = %d}" % (
            flat(lp.v), f(lp.speed), f(lp.reach), int(lp.mid)) for lp in brain.paths.loops))
    mv = brain.movers
    if mv.regions or mv.kinds:
        out.append("movers = {regions = {%s}, ways = {%s}, speed = %s, reach = %s, kinds = {%s}}" % (
            ",".join(flat(r) for r in mv.regions), ",".join("false" if w is None else flat(w) for w in mv.ways), f(mv.speed), f(mv.reach),
            ",".join("{rect = %s, speed = %s, reach = %s}" % (flat(r), f(sp), f(rc)) for r, sp, rc in mv.kinds)))
    else:
        out.append("movers = {regions = {}, speed = %s, reach = %s, kinds = {}}" % (f(mv.speed), f(mv.reach)))
    sp = level_spawners(md.levels[index], md.monster_types(), brain.level.hero_radius)
    if sp:
        out.append("spawners = {%s}" % ",".join(
            "{rect = %s, angle = %s, period = %s, amount = %d, fixed = %s, speed = %s, reach = %s, tilted = %s}" % (
                flat(s.rect), f(s.angle), "math.huge" if not np.isfinite(s.period) else f(s.period), int(s.amount),
                "nil" if s.fixed is None else f(s.fixed), f(s.speed), f(s.reach), "true" if s.tilted else "false")
            for s in sp))
    ct = brain.circles
    if ct is not None:
        cs = []
        for c in ct.c:
            path = ""
            if "path" in c:
                p = c["path"]
                path = ", path = {v = %s, speed = %s, reach = %s, mid = %d}" % (flat(p.v), f(p.speed), f(p.reach),
                                                                                int(p.mid))
            cs.append("{cx = %s, cy = %s, radius = %s, main = %d, ids = {%s}, omega = %s%s}" % (
                f(c["cx"]), f(c["cy"]), f(c["radius"]), int(c["main"]), ",".join(str(int(i)) for i in c["ids"]),
                f(c["omega"]), path))
        out.append("circles = {list = {%s}, reach = %s, moving = {%s}, id_reach = {%s}}" % (
            ",".join(cs), f(ct.reach), ",".join(str(int(i)) for i in sorted(ct.moving_ids)),
            ",".join("[%d] = %s" % (int(k), f(v)) for k, v in sorted(ct.id_reach.items()))))
    if brain.dynamic is not None:
        out.append("dynamic = {reach = %s, speed = %s}" % (f(brain.dynamic.reach), f(brain.dynamic.speed)))
    if len(brain.mortars):
        out.append("mortars = {%s}" % ",".join(flat(r) for r in brain.mortars.table))
    return (",\n  " + ",\n  ".join(out)) if out else ""


def runs_rows(mask):
    """A boolean raster as rows of flat intervals (0-based first, last), base 36, rows separated by "/"."""
    out = []
    for row in np.asarray(mask, dtype=bool):
        r = np.r_[False, row, False].astype(np.int8)
        d = np.flatnonzero(np.diff(r))          # starts and ends (exclusive) of the runs of True, alternately
        d[1::2] -= 1
        out.append(",".join(b36(int(v)) for v in d))
    return "/".join(out)


def with_gates_open(brain, look):
    """What look() gives with every gate as the course goes through it (the ground is put back)."""
    lv, run = brain.level, brain.gates
    if run is None:
        return look()
    begin, shown = lv.codes.copy(), list(run.shown)
    run.shown = [p["course"] for p in run.patches]
    run._paint(range(len(shown)))
    try:
        return look()
    finally:
        run.shown = shown
        run._paint(range(len(shown)))
        lv.codes[:] = begin


def cracks_lua(brain):
    """The cells that terrain.without_small_kill makes deadly because of the lines of ground one or two samples wide across deadly ground
    (what goals.lua makes of the rows does not know them): row (1-based), first cell, last, ... Those that a gate opens are left out:
    they would stay deadly across the way once it is open."""
    from slide_ai import terrain as T
    lv = brain.level

    def look():
        codes, res = lv.codes, lv.raster_res
        small = small_kill_mask(codes, res)
        plain = T._fill_small_nb(codes, small, 2 * max(int(T.SMALL_KILL / 2.0 / res), 1) + 2) if small.any() else codes
        want = T.without_small_kill(codes, res)
        # (a small deadly part filled with the ground of a crack takes another ground's code: no matter)
        return (plain != want) & (want == CODE_KILL)

    diff = look()
    if diff.any() and brain.gates is not None:
        diff &= with_gates_open(brain, look)
    out = []
    for j in np.flatnonzero(diff.any(axis=1)):
        i = np.flatnonzero(diff[j])
        cut = np.flatnonzero(np.diff(i) > 1)
        for a, b in zip(np.r_[0, cut + 1], np.r_[cut, len(i) - 1]):
            out.append("%d,%d,%d" % (j + 1, i[a], i[b]))
    return ", cracks = {%s}" % ",".join(out) if out else ""


def goals_lua(brain):
    """What goals.LevelGoals._field needs besides what goals.lua makes in the game (the guide, the room, the penalty):
    the links (jumps, lanes, portals), the walls (portals that send back, static monsters at the goal margins), the
    probes, the blockers and the meteors. "" if the level has no goals."""
    g = brain.goals
    sw = brain.switches
    if g is None or not (g.active or sw is not None or getattr(brain.level, "scripted", None) or getattr(brain.level, "triggers", None)):
        return ""
    from slide_ai.goals import GOAL_WALL_MARGINS
    from slide_ai.level import static_walls
    g._warm()
    lv = brain.level
    md = g._md
    links = ",".join("%d,%d,%d,%d,%s" % (int(a[0]), int(a[1]), int(b[0]), int(b[1]), f(n)) for a, b, n in (g._links or []))
    walls = []
    for m in GOAL_WALL_MARGINS:
        w = static_walls(md.levels[g._level_index], md.monster_types(), md.hero_collision_size(), m)
        walls.append("{%s}" % ",".join(flat(r) for r in w))
    back = getattr(lv, "back_walls", None)
    back = back if back is not None else np.zeros((0, 3))
    strict = ""
    if sw is not None:
        # (goals._field strict: the static monsters at margin 0 are walls, but not the switches' blocks nor the levers')
        lj = md.levels[g._level_index]
        blocks = {int(b) for c in lj.get("clearMobs") or [] for b in c.get("blockMobsIds") or []}
        levers = getattr(lv, "levers", None) or []
        blocks |= {int(lv.mon_ids[k]) for lev in levers for k in lev[3]} | {int(lev[4]) for lev in levers}
        ws = static_walls(lj, md.monster_types(), md.hero_collision_size(), 0.0, skip=blocks)
        strict = ", walls_strict = {%s}" % ",".join(flat(r) for r in ws)
    return (",\n  goals = {links = {%s}, back = %s, walls = {%s}, probes = %s, blockers = {%s}, meteors = %s%s%s}") % (
        links, flat(back), ",".join(walls), flat([c for p in g._probes() for c in p]),
        # (rect: the meteor is carried into this region, not thrown at it: killers.deliveries)
        ",".join("{id = %d, x = %s, y = %s, reach = %s, hits = %d%s}" % (
            int(b[0]), f(b[1]), f(b[2]), f(b[3]), int(g.hits.get(b[0], 1)),
            ", rect = %s" % flat(g.deliveries[b[0]]) if b[0] in g.deliveries else "") for b in g.blockers),
        flat(g.meteors), strict, order_lua(g) + cracks_lua(brain) + goal_fields_lua(brain)) + switches_lua(brain)


def order_lua(g):
    """Which meteor at which monster (order.py), "" when it does not matter: each state {left = meteors each blocker still takes, ground =
    the meteors not thrown yet, good = {[meteor] = {ids}}}; the meteors counted from 1."""
    if not g.order:
        return ""
    return ", order = {%s}" % ", ".join("{left = {%s}, ground = {%s}, good = {%s}}" % (
        ",".join(map(str, left)), ",".join(str(k + 1) for k in ground),
        ",".join("[%d] = {%s}" % (k + 1, ",".join(str(int(b)) for b in row[k])) for k in sorted(row)))
        for (left, ground), row in g.order.items())


def one_field(dist, way):
    """A field to a goal: {w, h, dist, pdir_fix}, the directions only where they are not those of the distances."""
    from slide_ai.terrain import _direction_nb
    d = np.asarray(dist, dtype=np.float64)
    none = np.full(d.shape, -1, dtype=np.int64)
    plain = _direction_nb(d, none, none)
    want = np.asarray(way, dtype=np.float64).reshape(d.shape + (2,))
    diff = np.argwhere(np.any(np.abs(plain - want) > 1e-9, axis=2))
    fix = ",".join("%d,%s,%s" % (int(j) * d.shape[1] + int(i), f(want[j, i, 0]), f(want[j, i, 1])) for j, i in diff)
    return "{w = %d, h = %d, dist = \"%s\", pdir_fix = {%s}}" % (d.shape[1], d.shape[0], field(d), fix)


def lava_lua(brain, md):
    """The fire of the level (lava.LavaField), "" if none: its period, `dist` by row ([row] = {[column] = tiles from the sources}), the
    watch that tells its phase, `old` (LavaClock.old), and `reach`, the table of the finish."""
    lv = brain.level
    fire = getattr(lv, "lava", None)
    if fire is None:
        return ""
    from slide_ai.lava import LavaClock
    rows = ["[%d] = {%s}" % (j, ",".join("[%d]=%d" % (i, fire.dist[j, i]) for i in np.nonzero(fire.dist[j])[0].tolist()))
            for j in np.nonzero(fire.dist.any(axis=1))[0].tolist()]
    return ",\n  lava = {tick = %s, burn = %d, rest = %d, old = %s, ox = %s, oy = %s, watch = %d, rows = {%s}, reach = %s}" % (
        f(fire.tick), fire.burn, fire.rest, f(LavaClock(fire).old), f(lv.lava_origin[0]), f(lv.lava_origin[1]), lv.lava_watch[1] + 1,
        ",".join(rows), reach_lua(lv, finish_of(brain)))


def wrong_lua(brain):
    """The corridors the waves come up on the way to each goal the game may ask for (goals.LevelGoals._field's cost), for the fields made
    in the game: {near = {the group of each meteor}, ["meteor|groups there|monsters alive"] = {first cell, last, ...} (row major),
    ["throw|monster|monsters alive"] = ...}; none: not there. Meteors of a group: less than 400 units apart."""
    from itertools import combinations
    from slide_ai import goals as G
    g, got = brain.goals, []
    real = G.wrong_way

    def seen(level, goal_level):
        more = real(level, goal_level)
        if more is not None:
            got.append(more)
        return more

    def runs():
        cost = np.maximum.reduce(got).ravel()
        assert set(np.unique(cost).tolist()) <= {0.0, 50.0}
        ids = np.nonzero(cost)[0]
        cut = np.nonzero(np.diff(ids) > 1)[0]
        return "{%s}" % ",".join("%d,%d" % (ids[a], ids[b]) for a, b in zip(
            np.concatenate(([0], cut + 1)), np.concatenate((cut, [len(ids) - 1]))))
    group = []
    for k, (x, y) in enumerate(g.meteors):
        group.append(next((group[q] for q in range(k) if np.hypot(*(np.asarray(g.meteors[q]) - (x, y))) < 400.0), k + 1))
    subsets = lambda v: [c for n in range(1, len(v) + 1) for c in combinations(v, n)]
    out = ["near = {%s}" % ",".join(str(k) for k in group)]
    G.wrong_way = seen
    try:
        for alive in subsets(sorted(g.blockers, key=lambda q: q[0])):
            who = ",".join(str(int(q[0])) for q in alive)
            for there in subsets(sorted(set(group))):
                got.clear()
                met = [m for m, k in zip(g.meteors, group) if k in there]
                g._field(lambda cx, cy: np.min([np.hypot(cx - x, cy - y) for x, y in met], axis=0) <= G.METEOR_REACH, blockers=list(alive))
                if got:
                    out.append('["meteor|%s|%s"] = %s' % (",".join(map(str, there)), who, runs()))
            for bid, bx, by, reach in alive:
                got.clear()
                g._field(g._throw_cells(bx, by, reach + 40.0, G.THROW_RANGE - G.THROW_MARGIN, bid), blockers=list(alive))
                if got:
                    out.append('["throw|%d|%s"] = %s' % (bid, who, runs()))
    finally:
        G.wrong_way = real
    return ", wrong = {%s}" % ", ".join(out)


def reach_lua(level, goal_level):
    """lava.goal_table of a goal (from where, and when, can it still be reached?), for extras.lua: rows: the runs of cells of each row
    {first column, last, number of its first cell in the row}; tables {pace, layers, s per layer, {[row] = text}}: for each cell of the
    row the number of its windows of layers when the goal is out of reach (from "#": 0 never, 1 ...; "~" always), then each window's
    first layer and the one after its last, two characters each, base 57 from "#"."""
    from slide_ai.lava import goal_table
    tables = goal_table(level, goal_level)
    index, gx, gy = tables[0][1], tables[0][3], tables[0][4]
    two = lambda v: chr(35 + v // 57) + chr(35 + v % 57)
    rows, out = [], []
    for j in range(index.shape[0]):
        cells = np.nonzero(index[j] >= 0)[0]
        if len(cells):
            cut = np.nonzero(np.diff(cells) > 1)[0]
            first, last = np.concatenate(([0], cut + 1)), np.concatenate((cut, [len(cells) - 1]))
            rows.append("[%d] = {%s}" % (j, ",".join("%d,%d,%d" % (cells[a], cells[b], a) for a, b in zip(first, last))))
    for pace, idx, ok, _, _, dt in tables:
        assert np.array_equal(idx, index)
        n, texts = ok.shape[0], []
        for j in range(index.shape[0]):
            cells = index[j][index[j] >= 0]
            if not len(cells):
                continue
            text = ""
            for k in cells.tolist():
                col = np.concatenate(([1], ok[:, k], [1])).astype(np.int8)
                if not ok[:, k].any():
                    text += "~"
                    continue
                a, b = np.nonzero(np.diff(col) < 0)[0], np.nonzero(np.diff(col) > 0)[0]
                text += chr(35 + len(a)) + "".join(two(int(x)) + two(int(y)) for x, y in zip(a, b))
            assert "\\" not in text and '"' not in text
            texts.append('[%d]="%s"' % (j, text))
        out.append("{%s, %d, %s, {%s}}" % (f(pace), n, f(dt), ",".join(texts)))
    return "{x = %s, y = %s, rows = {%s}, tables = {%s}}" % (f(gx), f(gy), ",".join(rows), ",".join(out))


def goal_fields_lua(brain):
    """The goals' fields with every monster alive (goals.LevelGoals.levels: the meteors', each blocker's throw zone),
    made beforehand: the AI has them from the level's first second (in the game they took seconds of background work,
    the AI went its way meanwhile). Each {dist, pdir_fix} as the loops' fields."""
    g = brain.goals
    if g is None or not g.active:
        return ""
    from slide_ai.goals import GOAL_METEOR, GOAL_THROW

    def one(glv):
        text = one_field(glv.dist, glv.path_dir)
        if getattr(glv, "through_back", False):
            text = text[:-1] + ", through_back = true}"
        if getattr(brain.level, "lava", None) is not None:
            text = "%s, reach = %s}" % (text[:-1], reach_lua(brain.level, glv))
        return text
    out = []
    if GOAL_METEOR in g.levels:
        out.append("meteor = %s" % one(g.levels[GOAL_METEOR]))
    th = []
    for b in g.blockers:
        k = (GOAL_THROW, b[0])
        if k in g.levels:
            th.append("[%d] = %s" % (int(b[0]), one(g.levels[k])))
    out.append("throw = {%s}" % ",".join(th))
    return ", fields = {%s}" % ", ".join(out) + (wrong_lua(brain) if getattr(brain.level, "lava", None) is not None else "")


def switches_lua(brain):
    """The switches and levers of a level (switches.SwitchGoals): each {x, y, r, idx (monster indices, 0-based), rows
    (portal rows, 0-based), duration}, the lever ids, the obstacles (indices), the blocks of each switch (walls of the
    fields: id, x, y, reach + SQUEEZE - 20), the obstacles' blocks. "" if none."""
    sw = brain.switches
    if sw is None:
        return ""
    out = []
    for x, y, r, idx, rows, dur in sw.switches:
        out.append("{x = %s, y = %s, r = %s, idx = {%s}, rows = {%s}, dur = %s}" % (
            f(x), f(y), f(r), ",".join(str(int(k)) for k in idx), ",".join(str(int(q)) for q in rows), f(dur)))
    blocks = ",".join("{%s}" % ",".join("{id = %d, x = %s, y = %s, reach = %s}" % (int(b[0]), f(b[1]), f(b[2]), f(b[3]))
                                        for b in bl) for bl in sw.blocks)
    obst = []
    for k in sw.obstacles:
        b = sw._obstacle_block(k)
        obst.append("[%d] = {id = %d, x = %s, y = %s, reach = %s}" % (int(k), int(b[0]), f(b[1]), f(b[2]), f(b[3])))
    return (",\n  switches = {n_clear = %d, list = {%s}, lever_ids = {%s}, obstacles = {%s}, blocks = {%s},"
            " obstacle_blocks = {%s}}") % (sw.n_clear, ",".join(out), ",".join(str(i) for i in sw.lever_ids),
                                          ",".join(str(int(k)) for k in sw.obstacles), blocks, ",".join(obst))


def loop_lua(brain):
    """A level without a finish (goals.LOOPS, auto_loop): its targets visited in turn, each {name, rect, the field to it
    (distances; the directions at the starts of the links)}. "" if not a loop level."""
    g = brain.goals
    if g is None or not g.loop:
        return ""
    from slide_ai.terrain import _direction_nb
    out = []
    for name, glv in g.loop:
        d = np.asarray(glv.dist, dtype=np.float64)
        none = np.full(d.shape, -1, dtype=np.int64)
        plain = _direction_nb(d, none, none)
        want = np.asarray(glv.path_dir, dtype=np.float64).reshape(d.shape + (2,))
        diff = np.argwhere(np.any(np.abs(plain - want) > 1e-9, axis=2))
        fix = ",".join("%d,%s,%s" % (int(j) * d.shape[1] + int(i), f(want[j, i, 0]), f(want[j, i, 1])) for j, i in diff)
        out.append("{name = %r, rect = %s, dist = \"%s\", pdir_fix = {%s}}" % (name, flat(glv.end_region), field(d), fix))
    return ",\n  loop = {%s}" % ",".join(out)


def known_ids_lua(md):
    """Every monster id of the map's data (DynamicPatrols: the others are made by the map's script)."""
    ids = sorted({int(m["id"]) for l in md.levels for m in l["monsters"] if "id" in m})
    return "SAI.DATA.known_ids = {%s}" % ",".join(str(i) for i in ids)


def relief_lua(md):
    """The map's heights (relief.Relief), once: integers of z * 4 (the heights are multiples of 1/4) in base 36."""
    from slide_ai.relief import Relief
    rl = Relief(md)
    q = np.round(rl.z * 4.0).astype(np.int64)
    assert np.allclose(q / 4.0, rl.z)
    lo = int(q.min())
    return ("SAI.DATA.relief = {zw = %d, zh = %d, ox = %s, oy = %s, g = %s, turn_air = %s, lo = %d, z = \"%s\"}" % (
        rl.z.shape[1], rl.z.shape[0], f(rl.ox), f(rl.oy), f(rl.g), "true" if rl.turn_in_air else "false", lo,
        ",".join(b36(int(v) - lo) for v in q.ravel())))


class GateGround:
    """The ground of a level as its gates are (triggers.TriggerRun): what each cell of the raster is for every state of the gates it
    depends on. The ground of a gate cannot be told alone: between two tiles that open the edges blend, and a cell near both is
    ground only when both are open (Slideme4 level 9, 2026-12-23: each gate had its own ground, the way of 13 tiles kept deadly
    strips across it once they were all open, and the AI never took it)."""

    PAD, SEEN = 8, 6            # cells around a gate's window whose small deadly blobs may change; cells read around those
    WINDOW = 112.0              # units around the squares of a gate's tiles (triggers.WINDOW, 256, is three times as long to make)

    def __init__(self, brain):
        from slide_ai import triggers
        from slide_ai.triggers import _window
        self.wide, triggers.WINDOW = triggers.WINDOW, self.WINDOW
        self.lv, self.run = brain.level, brain.gates
        self.ps, lv = self.run.patches, self.lv
        ny, nx = lv.codes.shape
        # A unit: the gates of the same tiles, one for each region that opens them (in the game they have the same state, here the last one
        # says it), or the kill triggers of the same region (closed when one of them is). Its kinds of ground; for each one, the
        # values {gate: value}; {gate: {value: kind}}
        self.units, self.kinds, self.kind_of, self.windows = [], [], {}, []
        byplace = {}
        for k, p in enumerate(self.ps):
            byplace.setdefault(tuple(sorted(p["vertices"])) if "vertices" in p else tuple(p["rect"]), []).append(k)
        for ks in byplace.values():
            names, values = [], []
            for k in ks:
                p = self.ps[k]
                if "vertices" in p:
                    plain = tuple(int(lv.trigger_plain[j, i]) for j, i in sorted(p["vertices"]))
                    what = {v: plain if p["tiles"][v] is None else (int(p["tiles"][v]),) * len(plain)
                            for v in range(len(p["tiles"])) if v == 0 or p["tiles"][v] is not None}
                else:
                    what = {v: v not in p["open"] for v in (0, 1)}
                if p["every"] and p["course"] in p["open"]:         # (its ground stays open: extras.lua, want)
                    what = {p["course"]: what[p["course"]]}
                if "rect" in p:
                    names = names or [False]
                for v, n in what.items():
                    if n not in names:
                        names.append(n)
                self.kind_of[k] = {v: names.index(n) for v, n in what.items()}
            for m in range(len(names)):
                values.append({k: next((v for v, n in self.kind_of[k].items() if n == m), None) for k in ks})
            self.units.append(ks)
            self.kinds.append(values)
            if "vertices" in self.ps[ks[0]]:
                w = _window(lv, self.run.md, self.ps[ks[0]]["vertices"])
            else:
                r, res = self.ps[ks[0]]["rect"], lv.raster_res
                w = (int((r[0] - lv.raster_origin[0]) // res) - 60, int((r[1] - lv.raster_origin[1]) // res) - 60,
                     int((r[2] - lv.raster_origin[0]) // res) + 60, int((r[3] - lv.raster_origin[1]) // res) + 60)
            self.windows.append((max(w[0] - self.PAD, 0), max(w[1] - self.PAD, 0), min(w[2] + self.PAD, nx - 1), min(w[3] + self.PAD, ny - 1)))
        cells = set()
        for i0, j0, i1, j1 in self.windows:
            jj, ii = np.mgrid[j0:j1 + 1, i0:i1 + 1]
            cells.update((jj * nx + ii).ravel().tolist())
        self.cells = np.array(sorted(cells), dtype=np.int64)
        self.marked = lv.codes.copy()
        self.now = [None] * len(self.units)
        own = [set(self.ps[ks[0]].get("vertices") or ()) for ks in self.units]
        self.after = [[q for q in range(k, len(own)) if q == k or own[k] & own[q]] for k in range(len(own))]     # (some tiles in common)

    def end(self):
        from slide_ai import triggers
        triggers.WINDOW = self.wide

    def state(self, kinds):
        """The codes of self.cells (the small deadly blobs: SMALL) with each unit at its kind (a number in self.kinds)."""
        lv, changed = self.lv, [k for k, v in enumerate(kinds) if v != self.now[k]]
        for k in changed:
            for g, v in self.kinds[k][kinds[k]].items():
                if v is not None:
                    self.run.shown[g] = v
            self.now[k] = kinds[k]
        self.run._paint([self.units[q][-1] for q in sorted({q for k in changed for q in self.after[k]})])
        ny, nx = lv.codes.shape
        for k in changed:
            i0, j0, i1, j1 = self.windows[k]
            a, b, m = max(i0 - self.SEEN, 0), max(j0 - self.SEEN, 0), self.SEEN
            part = lv.codes[b:j1 + 1 + m, a:i1 + 1 + m]
            part = np.where(small_kill_mask(part, lv.raster_res), SMALL, part)
            self.marked[j0:j1 + 1, i0:i1 + 1] = part[j0 - b:j1 + 1 - b, i0 - a:i1 + 1 - a]
        return self.marked.ravel()[self.cells].copy()

    def depends(self, rng, on, rounds):
        """on[c]: the units (bits) cell c was seen to depend on; more of them, from `rounds` walks through random states."""
        many = [k for k in range(len(self.units)) if len(self.kinds[k]) > 1]
        for _ in range(rounds):
            at = [int(rng.integers(len(n))) for n in self.kinds]
            before = self.state(at)
            for k in rng.permutation(many).tolist():
                at[k] = (at[k] + 1 + int(rng.integers(len(self.kinds[k]) - 1))) % len(self.kinds[k])
                now = self.state(at)
                on[now != before] |= np.uint64(1 << k)
                before = now

    def tables(self, log=None):
        """[(units, how many kinds each has, cells, codes)]: the cells (numbers in self.cells) that depend on these units, their code for
        each state of them (the first one changes the fastest). Checked on random states."""
        assert len(self.units) <= 64
        rng, on = np.random.default_rng(7), np.zeros(len(self.cells), dtype=np.uint64)
        if all(len(n) < 2 for n in self.kinds):
            return []
        self.depends(rng, on, 6)
        for turn in range(30):
            out, sets = [], [int(v) for v in np.unique(on) if v]
            groups = {v: [k for k in range(len(self.units)) if v >> k & 1] for v in sets}
            # gates that are together somewhere take different colours: the states of the colours show every state of each group
            colour, near = {}, {}
            for g in groups.values():
                for k in g:
                    near.setdefault(k, set()).update(g)
            for k in sorted(near, key=lambda q: -len(near[q])):
                taken = {colour[q] for q in near[k] if q in colour}
                colour[k] = next(c for c in range(65) if c not in taken)
            sizes = [max(len(self.kinds[k]) for k in colour if colour[k] == c) for c in range(max(colour.values(), default=-1) + 1)]
            total = int(np.prod(sizes)) if sizes else 1
            assert total <= 20000, "too many states of the gates: %s" % sizes
            digits = [(s // int(np.prod(sizes[:c], dtype=np.int64)) % sizes[c]) if c < len(sizes) else 0 for s in range(total) for c in range(len(sizes))]
            digits = np.array(digits, dtype=np.int64).reshape(total, len(sizes))
            at_of = lambda d: [min(int(d[colour[k]]), len(self.kinds[k]) - 1) if k in colour else 0 for k in range(len(self.units))]
            seen = np.stack([self.state(at_of(d)) for d in digits]).astype(np.uint8)
            index = {tuple(d): s for s, d in enumerate(digits.tolist())}
            for v, g in groups.items():
                mine, rows = np.nonzero(on == np.uint64(v))[0], []
                ns = [len(self.kinds[k]) for k in g]
                for q in range(int(np.prod(ns))):
                    d = [0] * len(sizes)
                    for k, n in zip(g, ns):
                        d[colour[k]], q = q % n, q // n
                    rows.append(index[tuple(d)])
                out.append((g, ns, mine, seen[rows][:, mine]))
            # (does it give the ground of other states?)
            base, wrong = self.state([0] * len(self.units)), []
            for _ in range(24):
                at = [int(rng.integers(len(n))) for n in self.kinds]
                want = self.state(at)
                got = base.copy()
                for g, ns, mine, codes in out:
                    row, step = 0, 1
                    for k, n in zip(g, ns):
                        row, step = row + at[k] * step, step * n
                    got[mine] = codes[row]
                if (got != want).any():
                    wrong.append((int((got != want).sum()), at))
            if log:
                log("gates: %d groups, at most %d gates each, %d states looked at, %d cells wrong" % (len(out), max(len(g) for g in groups.values()) if groups else 0, total, sum(n for n, _ in wrong)))
            if not wrong:
                return out
            # (what these states show that the others did not: the units put back one after the other)
            for _, at in sorted(wrong, reverse=True)[:6]:
                at, before = list(at), self.state(at)
                for k in rng.permutation([k for k, v in enumerate(at) if v]).tolist():
                    at[k] = 0
                    now = self.state(at)
                    on[now != before] |= np.uint64(1 << k)
                    before = now
        raise AssertionError("the ground of the gates is not understood")

    def lua(self, log=None):
        nx, vals, text = self.lv.codes.shape[1], {}, []
        for g, ns, mine, codes in self.tables(log):
            pats, runs, q = {}, [], 0
            at = self.cells[mine]
            cols = [bytes(c) for c in codes.T]
            while q < len(at):
                e = q
                while e + 1 < len(at) and at[e + 1] == at[e] + 1 and at[e + 1] // nx == at[q] // nx and cols[e + 1] == cols[q]:
                    e += 1
                runs += [int(at[q]) // nx, int(at[q]) % nx, e - q + 1, pats.setdefault(cols[q], len(pats) + 1)]
                q = e + 1
            letters = lambda c: "".join(LETTERS[vals.setdefault(int(v), len(vals))] for v in c)
            text.append("{of = {%s}, n = {%s}, pats = {%s}, runs = {%s}}" % (
                ",".join(str(k + 1) for k in g), ",".join(str(n) for n in ns), ",".join('"%s"' % letters(c) for c in pats), ",".join(map(str, runs))))
        units = ["{any = %s, %s}" % ("true" if "rect" in self.ps[ks[0]] else "false", ",".join(str(k + 1) for k in ks)) for ks in self.units]
        return "vals = {%s}, units = {%s}, groups = {%s}" % (",".join(map(str, vals)), ", ".join(units), ",\n    ".join(text))


def gates_lua(brain, md):
    """The gates of the level (triggers.py): the regions that act on them ("parts": x0, y0, x1, y1, watch or false), and for each
    one its values and the kind of ground each stands for, what gives it a value, its timer, the discs that stand for it when it is
    about to close; the ground they make together (GateGround): units of gates with the same ground (of kill triggers: closed when
    any is), groups of cells that depend on the same units (of), for each cell a pattern: the code (a letter: vals) for each state of
    these units (n: how many kinds; the first one changes the fastest).
    The rows of the level (level_lua) are the ground with every gate at its first value ("shown")."""
    lv, run = brain.level, brain.gates
    if run is None:
        return ""
    ps, begin, shown = run.patches, lv.codes.copy(), list(run.shown)
    parts, out = {}, []

    def part(p):
        return parts.setdefault((tuple(float(v) for v in p[0]), p[1]), len(parts) + 1)

    gg = GateGround(brain)
    together = gg.lua(GATES_LOG)
    gg.end()
    for k, p in enumerate(ps):
        changes = ["{v = %d, delay = %s, back = %s, keys = {%s}}" % (
            v, f(delay), "nil" if back is None else f(back), ",".join("{%s}" % ",".join(str(part(x)) for x in key) for key in keys))
            for v, (keys, delay, back) in sorted(p["changes"].items())]
        out.append("{open = {%s}, course = %d, start = %d, shown = %d, watch = %s, every = %s, at = %s, kind = {%s}, "
                   "changes = {%s}, discs = %s}" % (
                       ",".join("[%d] = true" % v for v in sorted(p["open"])), p["course"], p["start"], shown[k],
                       "nil" if p["watch"] is None else str(p["watch"] + 1), "nil" if p["every"] is None else flat(p["every"]),
                       "nil" if p["at"] is None or not p["needed"] else f(p["at"]),
                       ",".join("[%d] = %d" % q for q in sorted(gg.kind_of[k].items())), ",".join(changes), flat(p["discs"])))
    run.shown = shown
    run._paint(range(len(ps)))
    lv.codes[:] = begin
    # (the fields towards the regions that open a gate, with the gates as the level starts: 50 s of background work in the game on the
    # 148000 units of The Slide Garden level 5)
    fields, sh = [], {"fields": {}, "busy": True}
    opens = {x for p in ps for v, (keys, _, _) in p["changes"].items() if v in p["open"] for key in keys for x in key}
    regions = [(k, x[0]) for x, k in parts.items() if any((tuple(float(v) for v in y[0]), y[1]) == x for y in opens)]
    brain._make_gate_fields(sh, [r for _, r in regions], 0)
    for k, r in regions:
        got = sh["fields"].get(r, (0, None))[1]
        if got is not None and np.isfinite(got[0]).any():
            fields.append("[%d] = %s" % (k, one_field(*got)))
    return ",\n  gates = {parts = {%s}, list = {%s}, %s, fields = {%s}}" % (
        ",".join("{%s,%s}" % (",".join(f(v) for v in r), "false" if w is None else w + 1) for r, w in parts), ",\n    ".join(out), together,
        ",\n    ".join(fields))


def extras_lua(brain, md):
    """What only some maps have (extras.lua): the regions that teleport, the casters, the monsters that go from place to place,
    the wanderers, the units of the map's script that kill. "" if none."""
    lv, out = brain.level, []
    ways = getattr(lv, "trigger_ways", None) or []
    if ways:
        out.append("ways = {%s}" % ",".join(flat(list(r) + [x, y, d]) for r, x, y, d in ways))
    casters = [c for c in getattr(lv, "casters", None) or [] if c.reach > 0.0]
    if casters:
        out.append("casters = {%s}" % ",".join("{x = %s, y = %s, range = %s, speed = %s, load = %s, reach = %s, angles = %s}" % (
            f(c.x), f(c.y), f(c.range), f(c.speed), f(c.load), f(c.reach), flat(c.angles) if c.blind else "nil") for c in casters))
    hoppers = getattr(lv, "hoppers", None) or []
    if hoppers:
        out.append("hoppers = {%s}" % ",".join("{id = %d, period = %s, reach = %s, places = {%s}}" % (
            h.id, f(h.period), f(h.reach), ",".join("false" if p is None else flat(p) for p in h.places)) for h in hoppers))
    w = getattr(lv, "wander", None)
    if w is not None:
        out.append("wander = {regions = {%s}, mobs = {%s}, speed = %s, reach = %s}" % (
            ",".join(flat(r) for r in w.regions), ",".join("[%d] = true" % i for i in sorted(w.mobs)), f(w.speed), f(w.reach)))
    model = getattr(lv, "killers", None) or {}
    if model.get("types"):
        pulses = ["{period = %s, rows = {%s}, spans = {%s}}" % (f(period), ",".join(flat(r) for r in rows), ",".join(flat(s) for s in spans))
                  for (period, rows), spans in zip(brain.killers.pulses, brain.killers.spans)]
        out.append("killers = {types = {%s}, standing = {%s}, pulses = {%s}}" % (
            ",".join("[%r] = %s" % (ty, f(r)) for ty, r in sorted(brain.killers.types.items())),
            ",".join(flat(p) for p in brain.killers.standing), ",".join(pulses)))
    from slide_ai.fast_planner import _finish_cells, _grown
    fin = _finish_cells(lv)
    if fin is not None:
        # (a finish with nothing safe left once the deadly ground is grown, its gates open: that inside it is not: engine.lua, free_finish)
        j0, j1, i0, i1 = fin

        def look():
            if not (lv.codes[j0:j1, i0:i1] != CODE_KILL).any():
                return []
            m = 40                                          # (more than the largest margin, in cells)
            a, b = max(j0 - m, 0), max(i0 - m, 0)
            part = lv.codes[a:j1 + m, b:i1 + m]
            return [k for k in sorted({int(np.ceil(q / lv.raster_res)) for q in (brain.planner.wall_margin, brain.planner.WALK_NARROW,
                                                                                 brain.planner.walk_margin_units)})
                    if k > 0 and not (_grown(part, k, lv.raster_res)[j0 - a:j1 - a, i0 - b:i1 - b] != CODE_KILL).any()]

        ks = with_gates_open(brain, look)
        if ks:
            out.append("free_finish = {j0 = %d, j1 = %d, i0 = %d, i1 = %d, k = {%s}}" % (
                j0, j1 - 1, i0, i1 - 1, ",".join("[%d] = true" % k for k in ks)))
    return (",\n  " + ",\n  ".join(out)) if out else ""


def watches_lua(md):
    """What the game is asked for the gates (triggers.watches): {x, y, {tiles}} or the name of a trigger."""
    from slide_ai.triggers import watches
    return "SAI.DATA.watches = {%s}" % ",".join(
        "{%d,%d,{%s}}" % (w[1], w[2], ",".join("%r" % t for t in w[3])) if w[0] == "tile" else '"gg_trg_%s"' % w[1] for w in watches(md))


def level_lua(brain, md=None, index=None):
    lv, pl = brain.level, brain.planner
    vals, rows = ground(lv.codes, float(lv.raster_res))
    kind, move, turn, inertia, walk = pl._tables
    used = [v for v in vals if v not in (CODE_KILL, SMALL)]
    tabs = ", ".join("[%d] = {%d, %s, %s, %s, %s}" % (v, int(kind[v]), f(move[v]), f(turn[v]), f(inertia[v]), f(walk[v]))
                     for v in used)
    d = np.asarray(finish_of(brain).dist, dtype=np.float64)
    mons = []
    p = brain.tracker.p
    for k, mid in enumerate(np.asarray(lv.mon_ids).tolist()):
        mons.append("%d,%s,%s,%s,%s,%s,%s,%s,%s" % (
            int(mid), f(lv.mon_a[k][0]), f(lv.mon_a[k][1]), f(lv.mon_b[k][0]), f(lv.mon_b[k][1]), f(p.speed[k]),
            f(p.pause[k]), f(pl.reach[k]), f(pl._mon_z()[k])))
    gox, goy = float(lv.grid_origin[0]), float(lv.grid_origin[1])
    text = ("{nx = %d, ny = %d, ox = %s, oy = %s, res = %s, vals = {%s}, rows = \"%s\",\n"
            "  tables = {%s},\n"
            "  gx = %d, gy = %d, gox = %s, goy = %s, cell = %s, dist = \"%s\",\n"
            "  endr = {%s}, vmax = %s, ids_known = %s, mons = \"%s\"}") % (
        lv.codes.shape[1], lv.codes.shape[0], f(lv.raster_origin[0]), f(lv.raster_origin[1]), f(lv.raster_res),
        ", ".join(str(v) for v in vals), rows, tabs, d.shape[1], d.shape[0], f(gox), f(goy), f(lv.grid_cell),
        field(d), ", ".join(f(v) for v in lv.end_region), f(pl._vmax),
        "true" if getattr(lv, "ids_known", True) else "false", ";".join(mons))
    return (text[:-1] + features_lua(pl, finish_of(brain)) + (trackers_lua(brain, md, index) if md is not None else "")
            + goals_lua(brain) + loop_lua(brain) + gates_lua(brain, md) + extras_lua(brain, md) + lava_lua(brain, md) + "}")


def export(map_path, out_path, log=print):
    """The data of one map (its file: an original, or the slide-ai companion's "... AI" copy) written to out_path."""
    from slide_ai.mapdata import load_map, content_signature
    from slide_ai.mpq import MPQArchive
    from slide_ai import CACHE_DIR
    md = load_map(map_path, CACHE_DIR)
    arc = MPQArchive(map_path)
    sig = content_signature(arc.read_file("war3map.lua"), arc.read_file("war3map.w3e"))
    parts = ["-- slide_ai in the map: the level data of %s (generated by tools/export_data.py)" % md.name,
             "SAI = rawget(_G, \"SAI\") or {}",
             "SAI.DATA = {name = %r, sig = %r, levels = {}}" % (md.name, sig)]
    any_relief = False
    for i in range(len(md.levels)):
        brain = piloter.LevelBrain(map_path, i, "v17")
        brain.verbose = False
        parts.append("SAI.DATA.levels[%d] = %s" % (i, level_lua(brain, md, i)))
        any_relief = any_relief or bool(brain.planner._relief[5])
        log("  level %d/%d" % (i + 1, len(md.levels)))
    if any_relief:
        parts.append(relief_lua(md))
    parts.append(known_ids_lua(md))
    if md.triggers:
        parts.append(watches_lua(md))
    if (md.killers or {}).get("deliveries"):
        parts.append("SAI.DATA.delivered = {%s}" % ",".join("%r" % t for t in sorted({d["type"] for d in md.killers["deliveries"]})))
    text = "\n".join(parts) + "\n"
    open(out_path, "w", encoding="utf8", newline="\n").write(text)
    return len(text)


def main():
    """python tools/export_data.py <short name | map file> [output file]"""
    if not ARGS:
        raise SystemExit(__doc__)
    arg = ARGS[0]
    if not os.path.isfile(arg) and arg not in MAP_NAMES:
        raise SystemExit("no such file, nor a map known by that name: " + arg)
    map_path = arg if os.path.isfile(arg) else MAPS[arg]
    out = ARGS[1] if len(ARGS) > 1 else os.path.join(OUT_DIR, "data_%s.lua" % os.path.splitext(os.path.basename(arg))[0])
    n = export(map_path, out)
    print("%s: %.0f KB" % (out, n / 1024))


if __name__ == "__main__":
    main()
