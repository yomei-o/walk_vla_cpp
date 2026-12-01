"""pbf_extract.py — Geofabrik の PBF から範囲を切り出し、Overpass の `out geom;` と同じ形の JSON にする。
（Overpass が混んでいて使えないときの代わり。build_city.py はどちらの JSON も読める）
  pip install osmium
  python tools/pbf_extract.py kanto.osm.pbf dl/shinkoiwa.json
"""
import sys, json, osmium

S, W, N, E = 35.7068, 139.8448, 35.7268, 139.8712
WAY_KEYS = ("highway", "building", "railway", "waterway", "natural", "leisure", "landuse", "amenity")
NODE_KEYS = ("amenity", "shop", "railway", "leisure", "tourism")

def inside(lat, lon): return S <= lat <= N and W <= lon <= E

class H(osmium.SimpleHandler):
    def __init__(self):
        super().__init__(); self.out = []
    def node(self, n):
        if not n.location.valid() or not inside(n.location.lat, n.location.lon): return
        t = {k.k: k.v for k in n.tags}
        if any(k in t for k in NODE_KEYS) and not (t.get("railway") and t.get("railway") != "station" and len(t) == 1):
            self.out.append({"type": "node", "id": n.id, "lat": n.location.lat, "lon": n.location.lon, "tags": t})
    def way(self, w):
        t = {k.k: k.v for k in w.tags}
        if not any(k in t for k in WAY_KEYS): return
        geo, ids, hit = [], [], False
        for nd in w.nodes:
            if not nd.location.valid(): return
            geo.append({"lat": nd.location.lat, "lon": nd.location.lon}); ids.append(nd.ref)
            hit = hit or inside(nd.location.lat, nd.location.lon)
        if hit: self.out.append({"type": "way", "id": w.id, "nodes": ids, "geometry": geo, "tags": t})
    def area(self, a):
        if a.from_way(): return  # 閉じた way は way() で拾っている
        t = {k.k: k.v for k in a.tags}
        if t.get("natural") != "water" and t.get("waterway") != "riverbank": return
        members, hit = [], False
        for ring in a.outer_rings():
            g = [{"lat": p.lat, "lon": p.lon} for p in ring]
            hit = hit or any(inside(p["lat"], p["lon"]) for p in g)
            members.append({"role": "outer", "geometry": g})
        if hit: self.out.append({"type": "relation", "id": a.orig_id(), "members": members, "tags": t})

h = H()
h.apply_file(sys.argv[1], locations=True, idx="flex_mem")
json.dump({"bbox": [S, W, N, E], "elements": h.out}, open(sys.argv[2], "w", encoding="utf-8"), ensure_ascii=False)
from collections import Counter
print(len(h.out), dict(Counter(e["type"] for e in h.out)))
