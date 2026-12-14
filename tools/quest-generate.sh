#!/usr/bin/env bash
# Generates the small set of files the Quest (Android) build reads from
# build/us_pc: Mario's animation table, demo data, level headers, game text,
# the built-in sound banks and music, and the repo's custom textures
# converted from PNG to C.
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
    # Decompressed sound banks and music; turned into C arrays below.
    build/us_pc/sound/sound_data.ctl
    build/us_pc/sound/sound_data.tbl
    build/us_pc/sound/sequences.bin
    build/us_pc/sound/bank_sets
)
while IFS= read -r png; do
    targets+=("build/us_pc/${png%.png}.inc.c")
done < <(find actors levels textures -name '*.png' \
             ! -name '*.ci4.png' ! -name '*.ci8.png' | sort)

jobs=$(nproc 2>/dev/null || echo 2)
make -j"$jobs" "${targets[@]}"

# Byte arrays for sound/sound_data.c. Same output as the Makefile's hexdump
# rule, done in Python so it also works where hexdump isn't installed.
python3 - <<'PY'
for name in ("sound_data.ctl", "sound_data.tbl", "sequences.bin", "bank_sets"):
    path = "build/us_pc/sound/" + name
    with open(path, "rb") as source:
        data = source.read()
    with open(path + ".inc.c", "w") as output:
        output.write("".join("0x%X," % byte for byte in data))
        output.write("\n")
PY

echo "Generated ${#targets[@]} files under build/us_pc"
