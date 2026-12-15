#!/usr/bin/env python3
"""fsim_relpaths.py - fSim 0.40.4: moves a model's animations from fSim's old absolute paths to paths relative to the model's own node.

Flown with add-model, an fSim aircraft's model read its nodes under /<type>, e.g. /seafireIII/engines/engine[0]/rpm. Flown in a scenario
slot it is an AI object, and its model reads paths relative to its own node under /ai/models: engines/engine[0]/rpm. This takes the
"/<type>/" off every property path in the model file and in the XML files it includes (<path>, <include>) within the same folder tree,
and writes each changed file over the old, keeping the old as <file>.bak. Only paths that start with the type's own branch change.

Usage:  python3 fsim_relpaths.py path/to/model.xml /seafireIII [--dry]
"""
import re, sys, os, shutil

def files_of(model):
    seen = []; todo = [os.path.abspath(model)]
    while todo:
        f = todo.pop()
        if f in seen or not os.path.exists(f): continue
        seen.append(f)
        txt = open(f, encoding="utf-8", errors="replace").read()
        for m in re.finditer(r'<(?:path|include)>\s*([^<\s]+\.xml)\s*</', txt):
            p = m.group(1)
            q = os.path.normpath(os.path.join(os.path.dirname(f), p))
            if os.path.exists(q): todo.append(q)
    return seen

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]; dry = "--dry" in sys.argv
    if len(args) < 2: print(__doc__); sys.exit(1)
    model, typ = args[0], "/" + args[1].strip("/") + "/"
    pat = re.compile(r'(>\s*|["\'])' + re.escape(typ))
    for f in files_of(model):
        txt = open(f, encoding="utf-8", errors="replace").read()
        new, n = pat.subn(lambda m: m.group(1), txt)
        print("%-4d %s %s" % (n, "paths" if n != 1 else "path ", f))
        if n and not dry:
            shutil.copyfile(f, f + ".bak")
            open(f, "w", encoding="utf-8").write(new)

if __name__ == "__main__": main()
