#!/usr/bin/env python3
"""fsim_scenarios.py - fSim 0.40.4: writes the scenario slot files fsim_<type>_<k>.xml for every aircraft profile in fSim.nas.

Each profile's model is the first line `var modelPath = "...";` not commented out in its block, if (modelName == "/X") or
elsif (modelName == "/X"), as fSim itself reads the profiles (fsim_profiles). The path goes into the scenario as FlightGear resolves it
for an AI model, from its resource folders: "./" and "../" steps and a leading "FGData/" are taken off, so
"../FGData/AI/Aircraft/Ju87/Models/ju87.xml", from fSim.nas in Bombable/Nasal, becomes "AI/Aircraft/Ju87/Models/ju87.xml", found in
Bombable/FGData as the CL-415's is. A path already relative to a resource folder, "AI/Aircraft/F-15/Models/F-15.xml", is kept.

Usage:  python3 fsim_scenarios.py path/to/fSim.nas path/to/Scenarios [count]
        count, the files per type (3; fSim tries up to 9). A file already there is left alone unless --force is given; --dry lists only.
FlightGear lists the Scenarios folder at its start: restart it after adding files.
"""
import re, sys, os

def profiles(src):
    out = []; cur = None
    for line in src.split("\n"):
        s = line.lstrip()
        m = re.match(r'(?:\}\s*)?(?:if|elsif)\s*\(\s*modelName\s*==\s*"([^"]+)"', s)
        if m: cur = m.group(1); out.append([cur, None]); continue
        if cur is None or s.startswith("#"): continue
        m = re.match(r'var\s+modelPath\s*=\s*"([^"]+)"', s)
        if m and out[-1][1] is None: out[-1][1] = m.group(1)
    return [(n, p) for n, p in out if p]

def scenario_path(p):
    while p.startswith("./") or p.startswith("../"): p = p[p.index("/") + 1:]
    if p.startswith("FGData/"): p = p[len("FGData/"):]
    return p

TEMPLATE = """<?xml version="1.0"?>
<!-- {nm}: one {label} for fSim, aircraft slot {k}, written by fsim_scenarios.py from fSim.nas's modelPath
     "{orig}". Kept in the Scenarios folder of the fSim add-on, beside its Nasal folder, which FlightGear lists at its start. fSim loads it
     when it wants a {label} and unloads it when that aircraft goes. Where the entry is placed does not matter: fSim moves it at once.
     The model's animations read paths relative to its own node (engines/engine[0]/rpm, surface-positions/flap-pos-norm). -->
<PropertyList>
  <scenario>
    <name>fSim {label} {k}</name>
    <description>{label} number {k} for fSim</description>
    <entry>
      <type>static</type>
      <name>{nm}</name>
      <model>{model}</model>
      <latitude>0.0</latitude>
      <longitude>0.0</longitude>
      <altitude>-3000</altitude>
      <heading>0</heading>
    </entry>
  </scenario>
</PropertyList>
"""

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    force = "--force" in sys.argv; dry = "--dry" in sys.argv
    if len(args) < 2: print(__doc__); sys.exit(1)
    src = open(args[0], encoding="utf-8").read()
    folder = args[1]; count = int(args[2]) if len(args) > 2 else 3
    if not dry: os.makedirs(folder, exist_ok=True)
    for name, path in profiles(src):
        t = name.lstrip("/").lower(); label = name.lstrip("/"); model = scenario_path(path)
        for k in range(1, count + 1):
            nm = "fsim_%s_%d" % (t, k); f = os.path.join(folder, nm + ".xml")
            state = "kept, already there" if os.path.exists(f) and not force else ("would write" if dry else "written")
            if state == "written":
                open(f, "w", encoding="utf-8").write(TEMPLATE.format(nm=nm, label=label, k=k, orig=path, model=model))
            print("%-26s %-12s %s" % (nm + ".xml", state, model))

if __name__ == "__main__": main()
