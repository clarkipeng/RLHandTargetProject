#!/bin/bash
# Render the website's RL arm hover clip from scratch, resumably:
#   tools/showcase/site-clips.sh [hit strength, default 0.5] [--preview]
# 1. records each segment's take (seeded rollout of its policy) unless TAKES already holds it,
# 2. replays each segment through its reel (Assets/Showcase/Reels), every segment of a clip on the same stage take,
# 3. crossfades the segments of each clip and encodes it for the site (1200x800, H.264, BT.709) into OUT.
# Every step skips work whose inputs are unchanged (a content hash of the policy, reel and showcase code), so a rerun redoes only what changed.
# --preview renders at quarter resolution with few sub-frames into OUT/preview, to check framing quickly.
# OUT defaults to renders/site and TAKES to OUT/takes (TAKES=renders/l1 reuses takes recorded there).
# ONLY="rl-01 rl-02" renders just those clips (and the segments they use).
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

# Segment: reel name, policy (Assets/Trained Models/<policy>.onnx), take length in seconds, the policy whose take is the stage
# (every segment of a clip shares one, so its cuts match).
# rl-01..03 are throws of the no-squirt policy (docs/NATURAL.md): one 120 s take cycling the 24 held-out targets,
# 38 episodes, 23 of them hits. A take recorded earlier is trusted as it is (no .key file yet).
SEGMENTS="
l1-early Drecon-501180 450 Target18_2
l1-long Test11_throw 900 Target18_2
l1-mid Test11_throw 900 Target18_2
l1-final Target18_2 1800 Target18_2
rl-01-throws Throw-6000026 120 Throw-6000026
rl-02-throws Throw-6000026 120 Throw-6000026
rl-03-throws Throw-6000026 120 Throw-6000026
"
# Clip: site file name, then its segments in order, crossfaded.
# rl-learn: the untrained arm drops the ball, a mid run throws far over the target and then just over it,
# and the final policy grasps, winds up and hits, holding on the impact.
# The renderer plays takes at real-gravity speed (about 5.4x the take's own time, see ShotClock), where one throw lasts
# about half a second, so each segment's reel is a run of its policy's throws, one shot per episode.
CLIPS="
rl-learn l1-early l1-long l1-mid l1-final
rl-01 rl-01-throws
rl-02 rl-02-throws
rl-03 rl-03-throws
"
ONLY="${ONLY:-}"
[[ -n "$ONLY" ]] && CLIPS="$(grep -E "^(${ONLY// /|}) " <<< "$CLIPS")"
NEEDED=" $(awk '{$1=""; print}' <<< "$CLIPS" | tr '\n' ' ') "   # the segments of the clips wanted

# Each output keeps a .key file: the content hash of everything it was made from, so a change to a policy, a reel or the
# code redoes exactly what depends on it (file times would not: a fresh checkout makes every input look new). A take is
# made by the recorder and the training scene it runs; a clip by its take and all of the showcase code.
key() { cat "$@" | sha256sum | cut -c1-16; }
RECORD="$(key Assets/Showcase/Runtime/Take*.cs Assets/Showcase/Editor/RecordCommand.cs Assets/Training/Runtime/*.cs)"
CODE="$(key Assets/Showcase/Runtime/*.cs Assets/Showcase/Editor/*.cs)"

# 1. Record every take first: each segment renders on its stage take, so it must exist before any render.
while read -r reel policy seconds stage; do
  [[ -z "$reel" || "$NEEDED" != *" $reel "* ]] && continue
  take="$TAKES/$policy-s$SEED.take" model="Assets/Trained Models/$policy.onnx"
  want="$(key "$model" <(echo "$seconds $SEED $RECORD"))"
  [[ -f "$take" && "$(cat "$take.key" 2>/dev/null)" == "$want" ]] && continue
  # A take recorded before keys existed is trusted as-is (re-recording the final one takes most of an hour).
  [[ -f "$take" && ! -f "$take.key" ]] && { echo "$want" > "$take.key"; continue; }
  echo "== record $policy ($seconds s, seed $SEED)"
  $UNITY -executeMethod Showcase.Editor.RecordCommand.Run -showcaseTake "$take.part" -showcaseSeconds "$seconds" \
    -showcaseModel "$model" -showcasePolicy "$policy" -showcaseSeed "$SEED" \
    -logFile "$OUT/logs/record-$policy.log" </dev/null
  grep "\[showcase\] saved" "$OUT/logs/record-$policy.log"
  mv "$take.part" "$take"; echo "$want" > "$take.key"
done <<< "$SEGMENTS"

# 2. Render each segment through its reel. The renderer fails before encoding if a shot runs into a vanished target.
while read -r reel policy seconds stage; do
  [[ -z "$reel" || "$NEEDED" != *" $reel "* ]] && continue
  take="$TAKES/$policy-s$SEED.take" STAGE="$TAKES/$stage-s$SEED.take" clip="$OUT/$reel-hit$HIT.mp4" json="Assets/Showcase/Reels/$reel.json"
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
