"""build_city.py — Overpass の JSON を、C++ が読む小さなテキスト（メートル座標）に焼く。
  python tools/build_city.py dl/shinkoiwa.json data/city.txt
座標: 原点は新小岩駅。x = 東へ m、z = 南へ m（Y を上にした右手系）。
行の種類:
  O lat lon                         原点
  N x z                             歩ける道のグラフの節（交差点・行き止まり）。0 から順に番号
  E a b kind width x,z x,z ...      節 a から b への道（折れ線。両端は節の位置）
  B height x,z x,z ...              建物（外周。閉じ点は書かない）
  A kind x,z ...                    面（water park grass rail school parking cemetery）
  L kind width x,z ...              歩けない線（rail river）
  P kind x z name                   目印（station sento conveni shop food park school ...）
"""
import sys, json, math, hashlib
from collections import defaultdict

src, dst = sys.argv[1:3]
d = json.load(open(src, encoding="utf-8"))
LAT0, LON0 = 35.716944, 139.858056   # 新小岩駅
KX = math.cos(math.radians(LAT0)) * 111320.0
KZ = 110950.0
def xy(lat, lon): return ((lon - LON0) * KX, -(lat - LAT0) * KZ)
def f1(v): return "%.1f" % v
def pts(seq): return " ".join("%s,%s" % (f1(x), f1(z)) for x, z in seq)

WALK = {"primary": 13, "primary_link": 8, "secondary": 11, "secondary_link": 7, "tertiary": 9, "tertiary_link": 6,
        "unclassified": 5.5, "residential": 5, "living_street": 4, "service": 4, "pedestrian": 5,
        "footway": 2.5, "path": 2.5, "cycleway": 2.5, "steps": 2.5, "track": 3.5, "road": 5}
KIND = {"primary": "major", "primary_link": "major", "secondary": "major", "secondary_link": "major",
        "tertiary": "mid", "tertiary_link": "mid", "unclassified": "minor", "residential": "minor", "living_street": "minor",
        "service": "minor", "road": "minor", "track": "minor", "pedestrian": "foot", "footway": "foot", "path": "foot",
        "cycleway": "foot", "steps": "foot"}

ways = [e for e in d["elements"] if e["type"] == "way" and "geometry" in e]
# ---- 歩ける道
roads = []
for w in ways:
    t = w.get("tags", {}); h = t.get("highway")
    if h not in WALK or t.get("area") == "yes" or t.get("access") == "private" and h == "service": continue
    width = WALK[h]
    try:
        if "width" in t: width = max(2.0, min(30.0, float(t["width"].split()[0])))
    except ValueError: pass
    roads.append((w["nodes"], [xy(g["lat"], g["lon"]) for g in w["geometry"]], KIND[h], width))
use = defaultdict(int)
for nodes, _, _, _ in roads:
    for k, n in enumerate(nodes): use[n] += 2 if k in (0, len(nodes) - 1) else 1
pos = {}
for nodes, geo, _, _ in roads:
    for n, p in zip(nodes, geo): pos[n] = p
# 節: 2 本以上の道が共有する点か端点。そこで道を切る
edges = []
for nodes, geo, kind, width in roads:
    cut = [0] + [k for k in range(1, len(nodes) - 1) if use[nodes[k]] >= 2] + [len(nodes) - 1]
    for a, b in zip(cut, cut[1:]):
        if nodes[a] != nodes[b]: edges.append((nodes[a], nodes[b], kind, width, geo[a:b + 1]))
# 範囲の外へ伸びた道は落とす（中点が範囲＋30 m の外）
S, W, N, E = d.get("bbox", [35.7068, 139.8448, 35.7268, 139.8712])
X0, Z1 = xy(S, W); X1, Z0 = xy(N, E)
def inside(p, m=30): return X0 - m <= p[0] <= X1 + m and Z0 - m <= p[1] <= Z1 + m
edges = [e for e in edges if inside(e[4][len(e[4]) // 2])]
# いちばん大きくつながった塊だけ残す
adj = defaultdict(list)
for i, (a, b, *_ ) in enumerate(edges): adj[a].append(b); adj[b].append(a)
seen, best = set(), []
for s in adj:
    if s in seen: continue
    comp, st = [], [s]; seen.add(s)
    while st:
        u = st.pop(); comp.append(u)
        for v in adj[u]:
            if v not in seen: seen.add(v); st.append(v)
    if len(comp) > len(best): best = comp
keep = set(best)
edges = [e for e in edges if e[0] in keep]
nid = {}
for a, b, *_ in edges:
    for n in (a, b):
        if n not in nid: nid[n] = len(nid)
out = ["O %f %f" % (LAT0, LON0)]
for n, i in sorted(nid.items(), key=lambda kv: kv[1]): out.append("N %s %s" % (f1(pos[n][0]), f1(pos[n][1])))
for a, b, kind, width, geo in edges: out.append("E %d %d %s %.1f %s" % (nid[a], nid[b], kind, width, pts(geo)))

# ---- 建物
def hval(s): return int(hashlib.md5(s.encode()).hexdigest()[:8], 16)
nb = 0
for w in ways:
    t = w.get("tags", {})
    if "building" not in t or len(w["geometry"]) < 4: continue
    ring = [xy(g["lat"], g["lon"]) for g in w["geometry"]]
    if ring[0] == ring[-1]: ring = ring[:-1]
    h = None
    try:
        if "height" in t: h = float(t["height"].replace("m", "").strip())
        elif "building:levels" in t: h = 3.0 * float(t["building:levels"]) + 0.5
    except ValueError: h = None
    if h is None:
        b = t["building"]; r = hval(str(w["id"]))
        lv = {"apartments": 4 + r % 5, "commercial": 3 + r % 4, "retail": 2 + r % 3, "office": 4 + r % 5,
              "school": 3 + r % 2, "industrial": 2, "shed": 1, "garage": 1, "roof": 1}.get(b, 2 + r % 2)
        h = 3.0 * lv + 0.5
    out.append("B %.1f %s" % (min(h, 120), pts(ring))); nb += 1

# ---- 面と線
na = nl = 0
def area_kind(t):
    if t.get("natural") == "water" or t.get("waterway") == "riverbank": return "water"
    if t.get("leisure") in ("park", "garden", "playground"): return "park"
    if t.get("leisure") == "pitch" or t.get("landuse") == "grass": return "grass"
    if t.get("landuse") == "railway": return "rail"
    if t.get("landuse") == "cemetery": return "cemetery"
    if t.get("amenity") == "school": return "school"
    if t.get("amenity") == "parking": return "parking"
    return None
for w in ways:
    t = w.get("tags", {})
    k = area_kind(t)
    g = [xy(p["lat"], p["lon"]) for p in w["geometry"]]
    if k and len(g) >= 4 and g[0] == g[-1] and "building" not in t:
        out.append("A %s %s" % (k, pts(g[:-1]))); na += 1
    elif t.get("railway") in ("rail", "subway", "light_rail") and t.get("tunnel") != "yes":
        out.append("L rail 3.5 %s" % pts(g)); nl += 1
    elif t.get("waterway") in ("river", "canal", "stream", "drain", "ditch"):
        out.append("L river %.1f %s" % ({"river": 30, "canal": 12}.get(t["waterway"], 4), pts(g))); nl += 1
for r in (e for e in d["elements"] if e["type"] == "relation"):
    for m in r.get("members", []):
        if m.get("role") == "outer" and "geometry" in m and len(m["geometry"]) >= 4:
            g = [xy(p["lat"], p["lon"]) for p in m["geometry"]]
            out.append("A water %s" % pts(g[:-1] if g[0] == g[-1] else g)); na += 1

# ---- 目印
def poi_kind(t):
    if t.get("railway") == "station": return "station"
    a, s = t.get("amenity", ""), t.get("shop", "")
    if a == "public_bath": return "sento"
    if s == "convenience": return "conveni"
    if a in ("restaurant", "cafe", "fast_food", "bar", "pub", "izakaya"): return "food"
    if a in ("bank", "post_office", "atm"): return "bank"
    if a in ("school", "kindergarten", "library"): return "school"
    if a in ("hospital", "clinic", "doctors", "dentist", "pharmacy") or s == "chemist": return "medical"
    if a == "place_of_worship": return "shrine"
    if t.get("leisure") in ("park", "playground"): return "park"
    if s: return "shop"
    return None
np_ = 0
for e in d["elements"]:
    if e["type"] != "node": continue
    t = e.get("tags", {}); k = poi_kind(t)
    if not k: continue
    name = (t.get("name") or t.get("brand") or "").replace("\t", " ").replace("\n", " ").strip()
    x, z = xy(e["lat"], e["lon"])
    out.append("P %s %s %s %s" % (k, f1(x), f1(z), name or "-")); np_ += 1
open(dst, "w", encoding="utf-8", newline="\n").write("\n".join(out) + "\n")
print("nodes %d edges %d buildings %d areas %d lines %d pois %d -> %s (%d KB)" %
      (len(nid), len(edges), nb, na, nl, np_, dst, sum(len(l) + 1 for l in out) // 1024))
