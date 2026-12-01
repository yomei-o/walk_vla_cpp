"""fetch_osm.py — 新小岩駅のまわり（約 2.2 km 四方）の OSM を Overpass から取る。
混んでいると大きな問い合わせが 502 になるので、範囲を 3x3 に分け、種類ごとに小分けにして取り、最後に 1 つにまとめる。
取れた分は dl/parts/ に残すので、途中で失敗してもやり直すと続きから取る。
  python tools/fetch_osm.py dl/shinkoiwa.json
"""
import sys, os, json, time, urllib.request, urllib.parse
S, W, N, E = 35.7068, 139.8448, 35.7268, 139.8712   # 南, 西, 北, 東
G = 3
SERVERS = ["https://overpass-api.de/api/interpreter", "https://overpass.private.coffee/api/interpreter",
           "https://overpass.kumi.systems/api/interpreter"]
KINDS = {
    "roads": 'way["highway"]({bb});',
    "bldg": 'way["building"]({bb});',
    "misc": '''way["railway"]({bb}); way["waterway"]({bb}); way["natural"="water"]({bb}); relation["natural"="water"]({bb});
               way["leisure"~"park|playground|pitch|garden"]({bb}); way["landuse"~"grass|railway|cemetery"]({bb});
               way["amenity"~"school|parking"]({bb});''',
    "poi": 'node["amenity"]({bb}); node["shop"]({bb}); node["railway"="station"]({bb}); node["leisure"]({bb}); node["tourism"]({bb});',
}

def query(q):
    for k in range(12):
        url = SERVERS[k % len(SERVERS)]
        try:
            req = urllib.request.Request(url, data=urllib.parse.urlencode({"data": q}).encode(), headers={"User-Agent": "osm-local-demo/1.0"})
            return json.loads(urllib.request.urlopen(req, timeout=120).read())
        except Exception as e:
            print("  ", url.split("/")[2], e, flush=True); time.sleep(5 + 5 * k)
    raise RuntimeError("overpass unavailable")

os.makedirs("dl/parts", exist_ok=True)
els = {}
for i in range(G):
    for j in range(G):
        s0, s1 = S + (N - S) * i / G, S + (N - S) * (i + 1) / G
        w0, w1 = W + (E - W) * j / G, W + (E - W) * (j + 1) / G
        bb = "%f,%f,%f,%f" % (s0, w0, s1, w1)
        for name, body in KINDS.items():
            path = "dl/parts/%s_%d_%d.json" % (name, i, j)
            if not os.path.exists(path):
                q = "[out:json][timeout:90];(" + body.format(bb=bb) + ");out geom;"
                d = query(q)
                json.dump(d, open(path, "w", encoding="utf-8"), ensure_ascii=False)
            d = json.load(open(path, encoding="utf-8"))
            for e in d["elements"]: els[(e["type"], e["id"])] = e
            print(path, len(d["elements"]), flush=True)
out = {"bbox": [S, W, N, E], "elements": list(els.values())}
json.dump(out, open(sys.argv[1], "w", encoding="utf-8"), ensure_ascii=False)
print("total", len(out["elements"]))
