# Agent notes

- Unity runs only in batchmode (`-batchmode -nographics` for builds and training, `-batchmode` with a render target for captures).
  Never open the Unity editor or any window on the PI's screen.
- Run Unity through the machine queue (`~/.agentworld/bin/heavy` on both machines): `tools/win/unity.sh` enters it itself, `tools/unity.sh` (Mac) runs under `heavy`; neither takes a lock of its own.
- Python side: `uv` environment in `ml/`, pinned.
  TensorBoard (`tools/train/board.sh`) and the showcase site (`tools/showcase/serve.sh`) are served on `$AGENTWORLD_AGENT_PORT`.
- Land work as PRs into `main` with clips or stills in the PR; rebase right before merging, then squash-merge.
  Never commit large binaries outside Git LFS.
- Site media: put `rl-01..03.mp4`, `rl-poster.jpg`, `rl-cover.jpg`, `rl-sheet.jpg`, `rl-clips.json` and `rl.md` in the hub's `~/.agentworld/gallery/site-media`.
  A launchd job on the Mac (`~/.agentworld/bin/site-media-sync.sh`) copies them into the website's `media-3x2` mockup folder; it adds and replaces files but never removes them, so move a dropped file out by hand on both machines.
  `tools/showcase/site-clips.sh [hit strength]` re-renders `rl-learn` and `rl-01..03` from scratch, resumably: it records real-gravity takes of the policies in `ml/results` (docs/GRAVITY.md) and renders the reels in `Assets/Showcase/Reels` (the episode numbers there are indices into those takes; keep only ones the renderer logs as `hit frozen`).
