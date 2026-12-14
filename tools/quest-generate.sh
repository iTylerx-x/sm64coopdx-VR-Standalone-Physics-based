#!/usr/bin/env bash
# Generates the small set of files the Quest (Android) build reads from
# build/us_pc: Mario's animation table, demo data, level headers, game text,
# and the repo's custom textures converted from PNG to C.
#
# No ROM is needed. Run from anywhere:   bash tools/quest-generate.sh
# Works on Linux, macOS, and Windows (MSYS2 / Git Bash with make + python3).
set -euo pipefail
cd "$(dirname "$0")/.."

targets=(
    build/us_pc/assets/mario_anim_data.c
    build/us_pc/assets/demo_data.c
    build/us_pc/include/level_headers.h
    build/us_pc/text/us/define_text.inc.c
    build/us_pc/text/us/define_courses.inc.c
)
while IFS= read -r png; do
    targets+=("build/us_pc/${png%.png}.inc.c")
done < <(find actors levels textures -name '*.png' \
             ! -name '*.ci4.png' ! -name '*.ci8.png' | sort)

jobs=$(nproc 2>/dev/null || echo 2)
make -j"$jobs" "${targets[@]}"
echo "Generated ${#targets[@]} files under build/us_pc"
