#!/usr/bin/env python3
"""Reject collision geoms with alpha < 0.995: they do not write depth. Follow MJCF includes."""
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

def geoms(path, seen=None):
    seen = seen or set()
    p = Path(path).resolve()
    if p in seen: return
    seen.add(p)
    root = ET.parse(p).getroot()
    for inc in root.iter("include"):
        yield from geoms(p.parent / inc.get("file"), seen)
    for g in root.iter("geom"):
        yield p.name, g

def alpha(g):
    rgba = (g.get("rgba") or "0.5 0.5 0.5 1").split()
    return float(rgba[3])

def collides(g):
    if g.get("contype") == "0" and g.get("conaffinity") == "0": return False
    return True

bad = [(f, g.get("name") or "?", alpha(g))
       for f, g in geoms(sys.argv[1]) if collides(g) and alpha(g) < 0.995]
for f, n, a in bad:
    print(f"LINT FAIL {f}: collision geom '{n}' alpha={a} < 0.995 (depth-invisible)")
print("scene lint: " + ("FAIL" if bad else "OK"))
sys.exit(1 if bad else 0)
