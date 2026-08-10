# AGENTS.md

## Cursor Cloud specific instructions

### What this project is
This is a single **PROS** (Purdue Robotics OS, kernel `4.2.1`) firmware program for a **VEX V5** competition robot, written in C++ (`src/main.cpp`). It is cross-compiled with the bare-metal `arm-none-eabi` toolchain (driven by GNU Make / the PROS CLI) into binaries for the V5 Brain. There is no server, web UI, or database — the "app" is firmware.

### Build / lint / run
- Build from the repo root with `make` (default target) or `pros make`. Output binaries land in `bin/` (`cold.package.bin`, `hot.package.bin`, `*.elf`). See `Makefile` / `common.mk` for build rules.
- There is no separate lint tooling, automated test suite, or git hook in this repo. Treat compiler warnings from the build as the lint signal.
- "Running" the firmware requires flashing a physical VEX V5 Brain over USB (`pros upload` / `pros mu`); there is no local/simulator run path in the cloud VM, so a clean `make` build is the end-to-end verification.

### Non-obvious gotchas
- `include/` and `firmware/` are **not** committed. They are the PROS `kernel@4.2.1` template's system files (headers + `libpros.a`, linker scripts) and are populated by `pros c apply kernel@4.2.1 --force-apply`. The startup update script regenerates them if missing, so a fresh checkout builds. If `make` fails with missing `main.h` / `pros/*` headers, re-run that apply command.
- `pros c apply` rewrites `project.pros` (local template path + line endings) and touches `bin/`. Do not commit that churn — `git checkout -- project.pros bin/` after applying.
- The PROS CLI (`pros`/`prosv5`) is installed via pip to `~/.local/bin`, which is already on `PATH` via `~/.profile`.
- Building emits `pros::lcd` / LLEMU "deprecated" warnings because `liblvgl` is not installed. These are expected and harmless; the build still succeeds and produces valid binaries.
