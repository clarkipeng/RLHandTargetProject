# TODO

One line per thing to do: the date asked, then what must be true when it is done. The agent removes a line in the PR that does it.

- 2026-11-24: (PI) "hmm maybe make objective further so it can learn better throwing motions this is good for now though but keep working": The objective is extended so the arm learns better throwing motions.
- 2026-11-30: (PI) "rl arm we need realistic gravity" / "we can anneal it to be harder over time" / "also use a curriculum": Training uses a curriculum from easy gravity up to real 9.81 m/s^2, shown in the gallery.
- 2026-11-30: (PI) "can we pause while im in game": Agent runs pause while the PI is in a game (the PC-wide pause in overworld/TODO.md covers it).
- 2026-12-02: (PI) "ideally without affecting performance": The optimization asked for is done without affecting performance.
- 2026-12-04: The far_g05 background run's outcome is reported (finished or not), and each shell or background job reports in one line what it waits on and when it last printed output, stopping any silent for over an hour, with no new heavy run until gaming-pc's queue frees memory (waiting on: the PC merge-check memory wait to clear), stating what it proves and the PC time via heavy first.
- undated: (PI) "oh lets scale it down to real size too and real gravity" / "Replace them with the real-size re-cut (recommended)": The sim runs the arm at real human size (about 0.72 m) with real gravity (9.81 m/s^2), retrained if needed, with a reply first on what changes, whether it retrains and the PC time estimate via heavy, then the site's rl-learn and rl-01..03 replaced by the real-size re-cut (PR #38) with a before/after in ~/.agentworld/gallery/site-desk/, keeping PR #22 unmerged until Clark approves.
