# make_pylons.py - writes the fSim race pylon models, AC3D: a tapered cone 25 m tall, 5.0 m base diameter, 0.75 m tip diameter,
# in the pylon's colour with white bands at 15 m and at the tip marking the 15-25 m gate window. No logos or lettering.
# usage: python3 make_pylons.py <out dir>
import math, sys, os
H, RB, RT, N = 25.0, 2.5, 0.375, 24
COLOURS = {"blue": (0.05, 0.25, 0.85), "red": (0.85, 0.08, 0.08)}
SECTIONS = [(0.0, 14.75, "body"), (14.75, 15.25, "white"), (15.25, 24.5, "body"), (24.5, 25.0, "white")]

def r(h): return RB - (RB - RT) * h / H

def ring(h):
    # AC3D is y up; x east, z south: the model's origin at the base centre, on the ground
    return [(r(h) * math.cos(2 * math.pi * i / N), h, -r(h) * math.sin(2 * math.pi * i / N)) for i in range(N)]

def section(name, h0, h1, mat, cap):
    v = ring(h0) + ring(h1)
    surfs = []
    for i in range(N):
        j = (i + 1) % N
        surfs.append([i, j, N + j, N + i])          # counter-clockwise seen from outside
    if cap:
        v.append((0.0, h1, 0.0))
        c = len(v) - 1
        for i in range(N):
            surfs.append([N + i, N + (i + 1) % N, c])
    out = ["OBJECT poly", 'name "%s"' % name, "crease 30.0", "numvert %d" % len(v)]
    out += ["%.4f %.4f %.4f" % p for p in v]
    out.append("numsurf %d" % len(surfs))
    for s in surfs:
        out += ["SURF 0x10", "mat %d" % mat, "refs %d" % len(s)] + ["%d 0 0" % k for k in s]
    out.append("kids 0")
    return out

def write(path, colour):
    c = COLOURS[colour]
    lines = ["AC3Db",
             'MATERIAL "%s" rgb %.3f %.3f %.3f amb 0.4 0.4 0.4 emis 0 0 0 spec 0.2 0.2 0.2 shi 16 trans 0' % ((colour,) + c),
             'MATERIAL "white" rgb 0.95 0.95 0.95 amb 0.4 0.4 0.4 emis 0 0 0 spec 0.2 0.2 0.2 shi 16 trans 0',
             "OBJECT world", "kids %d" % len(SECTIONS)]
    for k, (h0, h1, kind) in enumerate(SECTIONS):
        lines += section("%s_%d" % (kind, k), h0, h1, 0 if kind == "body" else 1, cap=(k == len(SECTIONS) - 1))
    open(path, "w").write("\n".join(lines) + "\n")

out = sys.argv[1] if len(sys.argv) > 1 else "."
os.makedirs(out, exist_ok=True)
for col in COLOURS:
    write(os.path.join(out, "pylon_%s.ac" % col), col)
print("written", ", ".join("pylon_%s.ac" % c for c in COLOURS), "to", out)
