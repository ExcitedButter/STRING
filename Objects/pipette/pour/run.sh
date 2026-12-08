#!/usr/bin/env bash
# pipette_pour: re-simulate, slow down, render and encode the pour (README.md).
#
#   bash Objects/pipette/pour/run.sh simulate slowmo render encode   # everything, about 2.5 h on one RTX 5090
#   bash Objects/pipette/pour/run.sh slowmo render encode            # from an existing run
#
# The settings are those of configs/slow030_v8.json. Outputs go under
# POUR_OUT (default $SW_OUT/pipette/pour). Overrides: RUN (the run to slow
# down, e.g. the published Objects/pipette/pour/run), ROOT and CLIP (the
# renderer's replay root and slow-motion folder), FRAMES, JOBS, BLENDER.
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)/String_World_Solver/extensions_env.sh"
HERE="$SW_REPO/Objects/pipette/pour"
OUT="${POUR_OUT:-$SW_OUT/pipette/pour}"
RUN="${RUN:-$OUT/run}"
ROOT="${ROOT:-$OUT/root}"
CLIP="${CLIP:-$OUT/slow030_v8}"
FRAMES="${FRAMES:-$OUT/slow030_v8/frames}"
JOBS="${JOBS:-12}"
BLENDER="${BLENDER:-blender}"

simulate() {
    "$SW_PY" "$HERE/run_pipette.py" --out "$RUN" --t-start 61 --t-end 83 --volume 3.901e-5 --save all \
        --surface-tension 0.072 --contact-angle 50 --tube-contact-angle 90
}

slowmo() {
    "$SW_PY" "$HERE/mesh_pipette.py" "$RUN" --root "$ROOT" --frames none
    "$SW_PY" "$HERE/slowmo_pipette.py" "$RUN" --root "$ROOT" --out "$CLIP" --start 726 --end 840 --speed 0.3 \
        --advect --water-smooth 1.0 --iso-smooth 6 --sigma 3.0 --wet 3.0,1.0 --film 3,1 \
        --settle-smooth 4,2200,2230 --accel-limit 2 --max-cells 140e6 --glass-on-collider --jobs "$JOBS"
}

render() {
    local preset
    mapfile -t preset < <("$SW_PY" -c 'import json, sys; print("\n".join(json.load(open(sys.argv[1]))["args"]))' \
        "$HERE/render_presets/closeup_16x9.json")
    "$BLENDER" -b --factory-startup -P "$SW_REPO/Rendering/pipette_pour/render_pipette_closeup.py" -- \
        --root "$ROOT" --timeline "$CLIP" --frames all "${preset[@]}" --output "$FRAMES"
}

encode() {
    ffmpeg -v error -y -framerate 30 -i "$FRAMES/%04d.png" -c:v libx264 -crf 16 -pix_fmt yuv420p \
        "$OUT/pipette_pour_16x9.mp4"
    ffmpeg -v error -y -framerate 30 -start_number 150 -i "$FRAMES/%04d.png" -frames:v 91 \
        -c:v libx264 -crf 16 -pix_fmt yuv420p "$OUT/pipette_pour_5s-8s.mp4"
}

[[ $# -gt 0 ]] || { sed -n '2,10p' "$0"; exit 2; }
for stage in "$@"; do
    case "$stage" in
        simulate|slowmo|render|encode) "$stage" ;;
        *) echo "unknown stage: $stage (simulate, slowmo, render, encode)" >&2; exit 2 ;;
    esac
done
