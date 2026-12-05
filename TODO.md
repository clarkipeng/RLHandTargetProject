# TODO

One line per thing to do: the date asked, then what must be true when it is done. The agent removes a line in the PR that does it.

- 2026-11-24: (PI) "hmm maybe make objective further so it can learn better throwing motions this is good for now though but keep working": The objective is extended so the arm learns better throwing motions.
- 2026-11-30: (PI) "rl arm we need realistic gravity" / "we can anneal it to be harder over time" / "also use a curriculum": Training uses a curriculum from easy gravity up to real 9.81 m/s^2, shown in the gallery.
- 2026-12-04: The far_g05 background run's outcome is reported (finished or not), with the next run, what it proves and the PC time via heavy before any new run starts.
- undated: (PI) "oh lets scale it down to real size too and real gravity" / "Replace them with the real-size re-cut (recommended)": The sim runs the arm at real human size (about 0.72 m) with real gravity (9.81 m/s^2), retrained if needed, with a reply first on what changes, whether it retrains and the PC time estimate via heavy, then the site's rl-learn and rl-01..03 replaced by the real-size re-cut (PR #38) with a before/after in ~/.agentworld/gallery/site-desk/, keeping PR #22 unmerged until Clark approves.
