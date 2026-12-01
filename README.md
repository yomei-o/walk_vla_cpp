# walk_vla_cpp — 新小岩の街を歩く人型ロボット（C++ VLA ＋ WebAssembly）

**デモ: https://yomei-o.github.io/walk_vla_cpp/**

OpenStreetMap の新小岩駅まわり（約 2.2 km 四方）を、人型ロボットが言葉の指示で歩きます。
描画も計算もすべて C++（WebAssembly）で、WebGL は使っていません（自作のソフトウェア描画）。

> 「VLA」を選ぶと、学習済みの VLA が画像（A なら地図、B なら目線の映像）と指示文だけで歩きます（模倣学習のあと DAgger 3 回）。
> 「お手本」は道のつながりと自分の位置を正確に知っているルールの歩き方で、VLA の先生役です。評価の数字はこのあと追記します。

## 見え方は 2 種類（画面で切り替え）

- **A 上から見た地図**: ロボットの向きが上になる地図。VLA には 40 m 四方を 64×64 で見せる
- **B ロボットの目線の 3D**: 建物は OSM の外形を押し出して立てる（高さは OSM の階数・高さ、なければ種類から推定）。VLA には 128×64 で見せる

## 指示と二段構え

VLA が受け取るのは短い指示だけです: 「まっすぐ進んで」「次の角を右に曲がって」「次の角を左に曲がって」「止まって」「引き返して」（言い換え・英語も）。
目的地を選ぶと、**経路計画**（ダイクストラ）が道順をこの短い指示に分けて出し、ロボットはその指示だけで歩きます。
「次の角を右」は、右に曲がれる最初の角で曲がる、という意味です。

## データ

`tools/build_city.py` が OSM（Overpass または Geofabrik / openstreetmap.fr の PBF を `tools/pbf_extract.py` で切り出したもの）から
`data/city.txt`（メートル座標の道のグラフ・建物・面・線・目印）を作ります。

地図データ © OpenStreetMap contributors（ODbL）。

## ビルド

```sh
g++ -O2 -std=c++17 -Icpp tools/walk_tool.cpp -o build/walk_tool.exe
./build/walk_tool.exe render data/city.txt out/test 3     # A・B・追跡視点の絵
./build/walk_tool.exe eval data/city.txt A expert 30 train # お手本の評価
sh build_web.sh                                            # ブラウザ版 → docs/
```
