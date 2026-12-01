#!/bin/sh
# ブラウザ版をビルドして docs/ に置く（GitHub Pages は docs/ を公開する）。
# 使い方: sh build_web.sh   （model/policy_A.bin, model/policy_B.bin があれば VLA として埋め込む）
set -e
EMSDK=${EMSDK:-C:/prog/emsdk/emsdk}
export EM_CONFIG=$EMSDK/.emscripten
EMXX="$EMSDK/upstream/emscripten/em++.bat"
[ -f "$EMXX" ] || EMXX="$EMSDK/upstream/emscripten/em++"
EXTRA=""
[ -f model/policy_A.bin ] && EXTRA="$EXTRA --embed-file model/policy_A.bin@/policy_A.bin"
[ -f model/policy_B.bin ] && EXTRA="$EXTRA --embed-file model/policy_B.bin@/policy_B.bin"
mkdir -p docs
"$EMXX" -O3 -msimd128 -std=c++17 -Icpp web/main.cpp -o docs/walk_vla.js \
  -sMODULARIZE=1 -sEXPORT_NAME=createWalk -sALLOW_MEMORY_GROWTH=1 -sENVIRONMENT=web \
  -sEXPORTED_FUNCTIONS=_main,_malloc,_free,_vd_init,_vd_set_text,_vd_set_driver,_vd_set_view,_vd_set_keys,_vd_zoom,_vd_reset,_vd_set_goal_xy,_vd_set_goal_poi,_vd_click,_vd_poi_json,_vd_step,_vd_render,_vd_fb,_vd_inset,_vd_state \
  -sEXPORTED_RUNTIME_METHODS=HEAPU8,lengthBytesUTF8,stringToUTF8,UTF8ToString \
  --embed-file data/city.txt@/city.txt $EXTRA
cp web/index.html docs/index.html
touch docs/.nojekyll
ls -la docs
