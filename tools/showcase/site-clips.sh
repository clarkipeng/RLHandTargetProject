#!/bin/bash
# Render the website's RL arm hover clip from scratch, resumably:
#   tools/showcase/site-clips.sh [hit strength, default 0.5] [--preview]
# 1. records each segment's take (a rollout of its policy at real gravity, ml/eval.py --take) unless TAKES already holds it,
# 2. replays each segment through its reel (Assets/Showcase/Reels), every one on the final take's stage,
# 3. crossfades the segments of each clip and encodes it for the site (1200x800, H.264, BT.709) into OUT.
# Every step skips work whose inputs are unchanged (a content hash of the policy, reel and showcase code), so a rerun redoes only what changed.
# --preview renders at quarter resolution with few sub-frames into OUT/preview, to check framing quickly.
# OUT defaults to renders/site and TAKES to OUT/takes. ml/results must hold the policies (see below).
# Run it through the machine queue: ~/.agentworld/bin/heavy --vram 2G --ram 6G -- tools/showcase/site-clips.sh
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
HIT=0.5
PREVIEW=()
for a in "$@"; do
  case "$a" in
    --preview) PREVIEW=(-scale 0.25 -subframes 4) ;;
    *) HIT="$a" ;;
  esac
done
OUT="$(mkdir -p "${OUT:-renders/site}" && cd "${OUT:-renders/site}" && pwd)"
TAKES="$(mkdir -p "${TAKES:-$OUT/takes}" && cd "${TAKES:-$OUT/takes}" && pwd)"
[[ ${#PREVIEW[@]} -gt 0 ]] && OUT="$OUT/preview"
mkdir -p "$OUT/logs"
UNITY=tools/unity.sh
[[ -x tools/win/unity.sh && -d /mnt/c ]] && UNITY=tools/win/unity.sh
SEED=1
FADE=0.25
CALM=0.5   # seconds the clip holds its first frame: the site wants a calm first half second

# Segment: reel name, take name, policy (an .onnx under ml/), take length in seconds, then any extra eval.py arguments.
# Every policy plays in the real-size scene (world_scale 1/27: an arm 0.77 m long, gravity_scale 1 = 9.81 m/s^2: docs/GRAVITY.md, "Size"):
# real_size's own configuration.yaml sets it (eval.py refuses a policy without one); the policies trained at the old scale
# are given it here (RS), so each one plays the same scene with the observations and held-out targets it knows in arm units.
# A take is the policy's rollout on the 24 held-out targets, one arena, deterministic, recorded by eval.py (which checks the
# take's gravity and that every hit ends its episode). A segment's reel (Assets/Showcase/Reels) names the episodes it shows.
RS="--set world_scale=0.037037037 --set gravity_scale=1 --set froude=1"
SEGMENTS="
real-early far_elbow results/far_elbow/Throw/Throw-8000035.onnx 60 $RS
real-mid gravity_real results/gravity_real/Throw/Throw-10000042.onnx 120 $RS
real-final real_size results/real_size/Throw/Throw-10000007.onnx 240
rl-01-throws real_size results/real_size/Throw/Throw-10000007.onnx 240
rl-02-throws real_size results/real_size/Throw/Throw-10000007.onnx 240
rl-03-throws real_size results/real_size/Throw/Throw-10000007.onnx 240
"
# Clip: site file name, then its segments in order, crossfaded.
# rl-learn: the arm that never trained at real gravity throws short, the first real-gravity run reaches the near targets
# and misses the farther ones, and the energy-penalised run hits both, holding on each impact.
# The renderer plays takes at real-gravity speed (ShotClock): at real gravity that is about the take's own speed.
# rl-01..03: three shots each of the final policy, every one ending on a hit.
CLIPS="
rl-learn real-early real-mid real-final
rl-01 rl-01-throws
rl-02 rl-02-throws
rl-03 rl-03-throws
"
ONLY="${ONLY:-}"   # ONLY="rl-01 rl-02" renders just those clips (and the segments they use)
[[ -n "$ONLY" ]] && CLIPS="$(grep -E "^(${ONLY// /|}) " <<< "$CLIPS")"
NEEDED=" $(awk '{$1=""; print}' <<< "$CLIPS" | tr '\n' ' ') "
STAGE="$TAKES/real_size-s$SEED.take"   # one stage for every segment, so the cuts match

# Each output keeps a .key file: the content hash of everything it was made from, so a change to a policy, a reel or the
# code redoes exactly what depends on it (file times would not: a fresh checkout makes every input look new). A take is
# made by the recorder and the training scene it runs; a clip by its take and all of the showcase code.
key() { cat "$@" | sha256sum | cut -c1-16; }
RECORD="$(key Assets/Showcase/Runtime/Take*.cs Assets/Showcase/Editor/RecordCommand.cs Assets/Training/Runtime/*.cs)"
CODE="$(key Assets/Showcase/Runtime/*.cs Assets/Showcase/Editor/*.cs)"

# 1. Record every take first: each segment renders on the stage take, so it must exist before any render.
while read -r reel name onnx seconds args; do
  [[ -z "$reel" || "$NEEDED" != *" $reel "* ]] && continue
  take="$TAKES/$name-s$SEED.take"
  want="$(key "ml/$onnx" ml/eval.py ml/take.py <(echo "$seconds $SEED $args $RECORD"))"
  [[ -f "$take" && "$(cat "$take.key" 2>/dev/null)" == "$want" ]] && continue
  echo "== record $name ($seconds s)"
  # eval.py exits non-zero if the take's gravity does not match its fall, or a hit is not at an episode's end
  (cd ml && uv run --frozen python eval.py "$onnx" --take "$take.part" --seconds "$seconds" --port 6520 $args </dev/null | tail -1)   # no stdin: the eval would read the rest of SEGMENTS
  mv "$take.part" "$take"; echo "$want" > "$take.key"
done <<< "$SEGMENTS"

# 2. Render each segment through its reel. The renderer fails before encoding if a shot runs into a vanished target.
while read -r reel name onnx seconds args; do
  [[ -z "$reel" || "$NEEDED" != *" $reel "* ]] && continue
  take="$TAKES/$name-s$SEED.take" clip="$OUT/$reel-hit$HIT.mp4" json="Assets/Showcase/Reels/$reel.json"
  want="$(key "$json" "$take.key" "$STAGE.key" <(echo "$HIT ${PREVIEW[*]:-} $CODE"))"
  [[ -s "$clip" && "$(cat "$clip.key" 2>/dev/null)" == "$want" ]] && continue
  echo "== render $reel (hit $HIT)"
  $UNITY --graphics -executeMethod Showcase.Editor.ReplayRenderer.RenderFromCommandLine \
    -take "$take" -stageTake "$STAGE" -look Art -hit "$HIT" -reel "$json" \
    -out "$clip.part.mp4" -stills "$OUT/stills/$reel-hit$HIT" ${PREVIEW[@]+"${PREVIEW[@]}"} -logFile "$OUT/logs/render-$reel-hit$HIT.log" </dev/null \
    || { rm -f "$clip.part.mp4"; grep -h "has no target" "$OUT/logs/render-$reel-hit$HIT.log" >&2; exit 1; }
  mv "$clip.part.mp4" "$clip"; echo "$want" > "$clip.key"
done <<< "$SEGMENTS"

while read -r name segs; do
  [[ -z "$name" ]] && continue
  inputs=(); graph=""; prev="[0:v]"; offset=0; i=0
  for seg in $segs; do
    f="$OUT/$seg-hit$HIT.mp4"; inputs+=(-i "$f")
    if (( i > 0 )); then
      graph+="$prev[$i:v]xfade=transition=fade:duration=$FADE:offset=$offset[x$i];"; prev="[x$i]"
    fi
    offset=$(echo "$offset + $(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f") - $FADE" | bc)
    i=$((i + 1))
  done
  echo "== encode $name"
  ffmpeg -nostdin -v error -y "${inputs[@]}" -filter_complex "${graph}${prev}tpad=start_duration=$CALM:start_mode=clone,scale=1200:800:flags=lanczos,fps=60,format=yuv420p,setparams=color_primaries=bt709:color_trc=bt709" \
    -an -c:v libx264 -profile:v high -preset slow -crf 23 -maxrate 2M -bufsize 4M \
    -colorspace bt709 -color_primaries bt709 -color_trc bt709 -color_range tv -movflags +faststart "$OUT/$name-hit$HIT.mp4"
  echo "$OUT/$name-hit$HIT.mp4"
done <<< "$CLIPS"
