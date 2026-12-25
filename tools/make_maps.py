"""Adds the AI to every map it knows in a folder: the one tool to run (make_maps.bat).

    python tools/make_maps.py [folder] [output folder]

No folder given: a window asks for it. Every .w3m / .w3x under the folder is looked at:
  - a map the AI knows, in the version its data were made for: its AI version is written at once;
  - a map the AI knows in another version (updated by its author): its data are made again first, with the slide-ai
    project (github.com/shelchock/slide-ai, beside this folder: its own Python does the computing, a few minutes a map),
    then its AI version is written;
  - any other map: left alone (named in the report).
The AI versions go to "<folder>\\slide-ai" (or the output folder given), named "... AI"; the originals
are never modified. A map is recognised by its content (MEC's game data and the terrain), not by its file name."""
import glob
import hashlib
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "tools"))
from make_map import OURS, build, game_data_text, original_stem  # noqa: E402
from mpq import MPQArchive  # noqa: E402

DATA_DIR = os.path.join(HERE, "data")
OUT_NAME = "slide-ai"


def signature(lua, w3e):
    """slide_ai.mapdata.content_signature: what the levels are computed from (MEC's game data, the terrain). The same
    for a map and for the slide-ai companion's "... AI python" copy of it."""
    h = hashlib.sha1()
    h.update(game_data_text(lua).encode("latin1"))
    h.update(b"|")
    h.update(w3e)
    return h.hexdigest()[:20]


def core_name(stem):
    """The map's name without its MEC export suffix ("_M2_20261002--v2.3.1") nor a copy's " AI python"."""
    core = re.sub(r"[_ ]M2(?:[_-].*)?$", "", original_stem(stem))
    return core.lower()


def known_data():
    """{signature: data file}, {core name: short name} of the data folder (each file's header)."""
    by_sig, by_core = {}, {}
    for path in sorted(glob.glob(os.path.join(DATA_DIR, "data_*.lua"))):
        with open(path, encoding="utf8") as f:
            head = "".join(f.readline() for _ in range(3))
        m = re.search(r"SAI\.DATA = \{name = '([^']*)', sig = '([0-9a-f]+)'", head) or \
            re.search(r'SAI\.DATA = \{name = "([^"]*)", sig = "([0-9a-f]+)"', head)
        if not m:
            continue
        name, sig = m.group(1), m.group(2)
        by_sig[sig] = path
        short = re.match(r"data_(.+?)(?:_[0-9a-f]{8})?\.lua$", os.path.basename(path)).group(1)
        by_core.setdefault(core_name(name), short)
    return by_sig, by_core


def slide_ai_python():
    """The slide-ai project and its Python, or (None, None)."""
    cands = [os.environ.get("SLIDE_AI_PROJECT")] + [os.path.join(os.path.dirname(HERE), n)
                                                    for n in ("slide-ai", "slide_ai_v2")]
    for proj in cands:
        if proj and os.path.isfile(os.path.join(proj, "piloter.py")):
            py = os.path.join(proj, "python", "python.exe")
            return proj, (py if os.path.isfile(py) else sys.executable)
    return None, None


def ask_folder():
    try:
        import tkinter
        from tkinter import filedialog
        root = tkinter.Tk()
        root.withdraw()
        d = filedialog.askdirectory(title="The folder of the maps to give the AI")
        root.destroy()
        return d or None
    except Exception:
        pass
    try:
        ps = ("Add-Type -AssemblyName System.Windows.Forms; $d = New-Object System.Windows.Forms.FolderBrowserDialog; "
              "$d.Description = 'The folder of the maps to give the AI'; if ($d.ShowDialog() -eq 'OK') { $d.SelectedPath }")
        out = subprocess.run(["powershell", "-NoProfile", "-Command", ps], capture_output=True, text=True).stdout.strip()
        return out or None
    except Exception:
        pass
    d = input("Folder of the maps: ").strip().strip('"')
    return d or None


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else ask_folder()
    if not folder or not os.path.isdir(folder):
        raise SystemExit("no folder chosen")
    out_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.join(folder, OUT_NAME)
    by_sig, by_core = known_data()
    print("%d maps known (data/); looking in %s" % (len(by_sig), folder))
    maps = []
    for ext in ("w3m", "w3x"):
        maps += glob.glob(os.path.join(folder, "**", "*." + ext), recursive=True)
    maps = [p for p in maps if os.path.abspath(os.path.dirname(p)) != os.path.abspath(out_dir)]
    # (an original first, then a companion's "... AI python" copy: the same content, made once)
    stem = lambda p: os.path.splitext(os.path.basename(p))[0]
    maps.sort(key=lambda p: (original_stem(stem(p)) != stem(p), p))
    done, made, updated, unknown, failed = set(), [], [], [], []
    proj, py = None, None
    for path in maps:
        name = os.path.basename(path)
        try:
            arc = MPQArchive(path)
            lua, w3e = arc.read_file("war3map.lua"), arc.read_file("war3map.w3e")
            if OURS in lua:
                continue                                       # (one of ours: it already has the AI)
            sig = signature(lua, w3e)
        except Exception as e:                                 # (not a MEC map, or unreadable)
            unknown.append("%s (%s)" % (name, str(e).split("\n")[0][:60]))
            continue
        if sig in done:
            continue
        data = by_sig.get(sig)
        if data is None:
            short = by_core.get(core_name(os.path.splitext(name)[0]))
            if short is None:
                unknown.append(name)
                continue
            # a new version of a map the AI knows: its data made again
            if proj is None:
                proj, py = slide_ai_python()
            if proj is None:
                failed.append("%s: a new version of %s; its data need the slide-ai project beside this folder "
                              "(github.com/shelchock/slide-ai)" % (name, short))
                continue
            data = os.path.join(DATA_DIR, "data_%s_%s.lua" % (short, sig[:8]))
            print("%s: a new version of %s, its data being made (a few minutes)..." % (name, short), flush=True)
            env = dict(os.environ, SLIDE_AI_PROJECT=proj)
            r = subprocess.run([py, os.path.join(HERE, "tools", "export_data.py"), os.path.abspath(path),
                                os.path.abspath(data)], env=env)
            if r.returncode != 0 or not os.path.isfile(data):
                failed.append("%s: its data could not be made" % name)
                continue
            by_sig[sig] = data
            updated.append(name)
        try:
            out = build(data, path, out_dir)
            made.append(os.path.basename(out))
            done.add(sig)
            print("  " + os.path.basename(out), flush=True)
        except SystemExit as e:
            failed.append("%s: %s" % (name, e))
        except Exception as e:
            failed.append("%s: %s" % (name, e))
    print("\n%d maps with the AI written to %s" % (len(made), out_dir))
    if updated:
        print("data made again for %d new versions: %s" % (len(updated), ", ".join(updated)))
    if unknown:
        print("%d maps the AI does not know, left alone: %s" % (len(unknown), ", ".join(unknown)))
    for f in failed:
        print("not done: " + f)


if __name__ == "__main__":
    main()
