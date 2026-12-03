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
sys.path.insert(0, PROJECT)
os.chdir(PROJECT)

import piloter                                          # noqa: E402
from slide_ai import MAPS                               # noqa: E402
OUT_DIR = os.path.join(HERE, "data")                    # (the data files)
from slide_ai.terrain import CODE_KILL, small_kill_mask  # noqa: E402

B64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+-"
LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
SMALL = 253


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


def features_lua(pl):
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
        out.append("pmovers = {rows = {%s}}" % ",".join(flat(r) for r in pl._pmovers.rows))
    # the course's directions at the starts of its links (jumps, lanes, portals: towards the landing), which engine.lua's
    # SAI.directions cannot know from the distances alone: (cell index, dx, dy) where they differ
    from slide_ai.terrain import _direction_nb
    d = np.asarray(pl._lv.dist, dtype=np.float64)
    none = np.full(d.shape, -1, dtype=np.int64)
    plain = _direction_nb(d, none, none)
    want = np.asarray(pl._lv.path_dir, dtype=np.float64).reshape(d.shape + (2,))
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
        out.append("movers = {regions = {%s}, speed = %s, reach = %s, kinds = {%s}}" % (
            ",".join(flat(r) for r in mv.regions), f(mv.speed), f(mv.reach),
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


def goals_lua(brain):
    """What goals.LevelGoals._field needs besides what goals.lua makes in the game (the guide, the room, the penalty):
    the links (jumps, lanes, portals), the walls (portals that send back, static monsters at the goal margins), the
    probes, the blockers and the meteors. "" if the level has no goals."""
    g = brain.goals
    sw = brain.switches
    if g is None or not (g.active or sw is not None or getattr(brain.level, "scripted", None)):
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
        ",".join("{id = %d, x = %s, y = %s, reach = %s, hits = %d}" % (int(b[0]), f(b[1]), f(b[2]), f(b[3]),
                                                                       int(g.hits.get(b[0], 1))) for b in g.blockers),
        flat(g.meteors), strict, goal_fields_lua(brain)) + switches_lua(brain)


def goal_fields_lua(brain):
    """The goals' fields with every monster alive (goals.LevelGoals.levels: the meteors', each blocker's throw zone),
    made beforehand: the AI has them from the level's first second (in the game they took seconds of background work,
    the AI went its way meanwhile). Each {dist, pdir_fix} as the loops' fields."""
    g = brain.goals
    if g is None or not g.active:
        return ""
    from slide_ai.goals import GOAL_METEOR, GOAL_THROW
    from slide_ai.terrain import _direction_nb

    def one(glv):
        d = np.asarray(glv.dist, dtype=np.float64)
        none = np.full(d.shape, -1, dtype=np.int64)
        plain = _direction_nb(d, none, none)
        want = np.asarray(glv.path_dir, dtype=np.float64).reshape(d.shape + (2,))
        diff = np.argwhere(np.any(np.abs(plain - want) > 1e-9, axis=2))
        fix = ",".join("%d,%s,%s" % (int(j) * d.shape[1] + int(i), f(want[j, i, 0]), f(want[j, i, 1])) for j, i in diff)
        return "{w = %d, h = %d, dist = \"%s\", pdir_fix = {%s}}" % (d.shape[1], d.shape[0], field(d), fix)
    out = []
    if GOAL_METEOR in g.levels:
        out.append("meteor = %s" % one(g.levels[GOAL_METEOR]))
    th = []
    for b in g.blockers:
        k = (GOAL_THROW, b[0])
        if k in g.levels:
            th.append("[%d] = %s" % (int(b[0]), one(g.levels[k])))
    out.append("throw = {%s}" % ",".join(th))
    return ", fields = {%s}" % ", ".join(out)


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


def level_lua(brain, md=None, index=None):
    lv, pl = brain.level, brain.planner
    vals, rows = ground(lv.codes, float(lv.raster_res))
    kind, move, turn, inertia, walk = pl._tables
    used = [v for v in vals if v not in (CODE_KILL, SMALL)]
    tabs = ", ".join("[%d] = {%d, %s, %s, %s, %s}" % (v, int(kind[v]), f(move[v]), f(turn[v]), f(inertia[v]), f(walk[v]))
                     for v in used)
    d = np.asarray(lv.dist, dtype=np.float64)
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
    return (text[:-1] + features_lua(pl) + (trackers_lua(brain, md, index) if md is not None else "")
            + goals_lua(brain) + loop_lua(brain) + "}")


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
    text = "\n".join(parts) + "\n"
    open(out_path, "w", encoding="utf8", newline="\n").write(text)
    return len(text)


def main():
    """python tools/export_data.py <short name | map file> [output file]"""
    arg = sys.argv[1]
    map_path = arg if os.path.isfile(arg) else MAPS[arg]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(OUT_DIR, "data_%s.lua" % arg)
    n = export(map_path, out)
    print("%s: %.0f KB" % (out, n / 1024))


if __name__ == "__main__":
    main()
