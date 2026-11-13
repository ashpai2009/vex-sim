# Code panel: edit, build, run and trace autonomous code in the window

Step 10 of the [quality plan](QUALITY_13_STEPS.md). The simulator window has a code
panel for one Saved Auton at a time: a team's PROS or VEXcode project (built through
the same cached builder as the Saved Autons list, see
[Team code runtime](TEAM_CODE_RUNTIME.md)) or a built-in routine JSON. Everything
happens without leaving the window: edit, build, see compiler errors at `file:line`,
run, stop, and read a timestamped execution trace.

## Opening it

- **F8** anywhere (except inside the F7 routine-step editor) opens the panel on the
  active Saved Auton, or the one highlighted in the list. F8 or Esc closes it.
- In the **Saved Autons** list (L, or the button in Auton Sim setup), **E** opens the
  highlighted entry in the panel.
- **Cmd+N** in the panel creates a new routine (`autons/new-routine.json` beside the
  profile, added to `autons.json`) and opens it. With no Saved Autons at all, F8
  opens an empty panel that says so.

The panel takes the left half of the window; the field keeps rendering on the right,
so a run is visible while its trace scrolls. While the panel is open the keyboard
types into it and never drives the robot (driver code sees a neutral controller).

## Keys

Cmd and Ctrl are interchangeable.

| Key | Action |
| --- | --- |
| typing, Enter, Backspace, Delete, Tab (4 spaces), arrows, Home/End, PgUp/PgDn | edit; Enter keeps the indentation |
| Cmd+Left/Right, Cmd+Up/Down | line start/end, file start/end |
| Cmd+[ and Cmd+] (or the `<` `>` buttons) | previous/next project file (`src/`, `include/`, `custom/`; `main.cpp` and auton files first) |
| Cmd+S | save: team code to its edit copy, a routine to its file (and check it) |
| Cmd+B | build team code, or check a routine against this robot |
| Cmd+R | save, build if anything changed, reset the field and run |
| Cmd+. | stop the run (or cancel a build) |
| Cmd+E / Cmd+Shift+E | next / previous problem: opens its file at its line and column; clicking a problem does the same |
| Cmd+T (or click the tab) | switch between Problems and Trace; the mouse wheel scrolls either |
| Cmd+K | write the trace to `build/traces/NAME-YYYYMMDD-HHMMSS.csv` |
| Cmd+D (twice) | discard this file's edits, back to the team's original |
| Cmd+Shift+S (twice) | **save to source**: copy this file's edit into the team checkout |
| Esc / F8 / Cmd+W | close the panel (unsaved text is saved to the edit copy first) |

## The team checkout is not touched

Edits to a code auton are written to an overlay folder beside its build cache
(`build/autons/<robot>-<auton>/team-program.edits/`). The builder lays the overlay
over its mirrored copy (`tools/build-pros-program.py --overlay`), so builds and runs
use the edited text while the team's own repository stays as it was. Saving text equal
to the original drops the overlay copy. The only ways to change the checkout are
Cmd+Shift+S pressed twice within four seconds (one file at a time) or editing it
outside the simulator. The header says "edit copy only; team checkout untouched" and
the file row marks "(edited copy)" or "(unsaved)".

A routine is the simulator's own file, not team source, so Cmd+S writes it directly.

## Problems

- **Compiler errors and warnings** come from the build log. Paths in the mirrored
  copy are reported as the project's own relative paths (`src/autons.cpp:12:3`), the
  same file the panel edits; each error line is tinted in the editor. A build failure
  with no parseable compiler line (a timeout, a link error, a missing toolchain) shows
  the builder's reason as a problem without a file.
- **Routine problems** (JSON syntax at line and column; unknown actions or invalid
  steps at the step's line; a routine that does not fit this robot) appear on every
  save and on Cmd+B.
- **Run failures** (a crashed team program with its signal, a program that stopped
  answering, a routine that did not start) are added as problems and as an `error`
  trace entry.

## Execution trace

Each Cmd+R clears the trace and records:

- `build` events: start, success with time and warnings, or failure with error count
  and log path;
- `start` with the start pose; every Cmd+R run begins from a fresh field (the
  profile start, or Auton Sim's chosen pose), so two runs of the same text give the
  same trace;
- `sample` every 0.1 s of **simulated** time, taken inside the 500 Hz physics loop at
  exact ticks (independent of the frame rate): pose, speed, wheel efforts or drive
  command, mechanism actions, whether a piece is held;
- `step` for each routine step (number, action, target, time limit);
- `finish` (autonomous() returned or the routine ended, with the final pose),
  `stop` (Cmd+.) or `error`. For team code, `finish` and `error` carry the time and pose
  of the physics tick at which the program ended, and sampling stops there; before
  that, the rest of the frame's physics batch could add a sample and shift the finish
  time, so two identical runs could differ (found by the `code-panel` test in the full
  suite). Routine runs are advanced once per rendered frame, so their step and finish
  times can vary by a frame between runs.

Team-program console output (`printf`, `std::cout`) is not captured in the trace yet;
it still goes to the terminal that started the simulator.

## Tests

- `code-workspace` (`tests/code_workspace_tests.cpp`, headless): text buffer editing,
  diagnostic parsing and path mapping, routine checks, overlay write/discard/save to
  source, builds using the overlay, failed builds, crashing runs, trace determinism.
- `code-panel` (`tests/code_panel_smoke.py`, real window, hidden): drives the panel
  through its keys in `vex-sim PROFILE --smoke-code=DIR` on a throwaway PROS project:
  types a compile error, builds, checks the error at `src/main.cpp:LINE`, jumps to it
  with Cmd+E, fixes it, builds, runs twice and requires identical trace signatures,
  stops a run with Cmd+., runs a `__builtin_trap()` and requires a "crashed" problem,
  checks that Cmd+S and a single Cmd+Shift+S leave the checkout unchanged and the
  second press writes it, then creates, breaks (line 1 error), fixes and runs a
  routine. It saves `code-edit`, `code-build-failed`, `code-run`, `code-run-failed`
  and `code-routine-error` frames for review, and exits 77 (skipped) without a
  window session.

## Limits

- One file is visible at a time; there is no search, undo, selection or clipboard yet.
- The font is MuJoCo's proportional UI font, ASCII only (other characters are kept in
  the file but drawn as spaces).
- Drawing the panel's text costs ~30 ms; the panel's interior is cached as a texture
  and redrawn only when it changes (see Step 12 in the quality plan for timings).
- A compile or run passing here is evidence about the simulator, not about the real
  robot ([Team code runtime](TEAM_CODE_RUNTIME.md)).
