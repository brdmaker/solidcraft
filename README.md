# solidcraft-cli build of 2026-12-01 (orphan branch)

No source here; this branch holds build outputs and a copy of the agent skills that apply when
using the CLI. Source is on `main`.

| Path | What |
|---|---|
| `linux-x86_64/solidcraft-cli.gz` | `solidcraft-cli` 0.53.0, release build, stripped, gzip -9 (unpacks to about 290 MB) |
| `linux-x86_64/SHA256SUMS` | hash of the .gz file |
| `skills/` | agent skills copied from `main` at the same commit (see below) |

Built from `main` commit 4b5bc3e2 with `cargo build --release -p solidcraft-cli` (Rust 1.99.1 from
`rust-toolchain.toml`, default features; `-j 2`, as four parallel jobs ran out of memory on a 15 GB
machine), then `strip` and `gzip -9 -n`.

Not included: `solidcraft-cli-bundle` (a launcher that starts the full app as the CLI, useless on
its own). The old-name alias `solvecraft-cli` that the previous build shipped no longer exists on `main`.

Use: `gunzip -k linux-x86_64/solidcraft-cli.gz && chmod +x linux-x86_64/solidcraft-cli`;
verify with `cd linux-x86_64 && sha256sum -c SHA256SUMS`. Checked: `--version` prints 0.53.0;
in the 3dassets repo, `eval` of `ballscrew-nuts-sfk/SFK1204/sfk1204.json` gives 13309.95 mm³ and of
`mpg-pendant-base/mpg_base.json` 55020.10 mm³, as with the previous build (0.40.0-rc.4).

## Skills

| Skill | Use it when |
|---|---|
| `solidcraft-modeling` | building a new part |
| `solidcraft-editing` | changing or fixing an existing design |
| `solidcraft-checking` | checking parameter ranges, comparing STEP exactly, designs in git, porting (has the `run.py`/`compare_step.py` scripts) |
| `solidcraft-mechanisms` | assemblies, joints, motion |
| `solidcraft-sheetmetal` | sheet metal parts, flat patterns, DXF |
| `solidcraft-reporting` | a crash or wrong result to report upstream |
| `solidcraft-agent-tools` | running SolidCraft, the CLI and the control channel (on `main` it now lives in `.agents/skills/`) |

The first five are the modelling skills SolidCraft also builds into its MCP server
(`skill_reference`). Their examples use MCP tool calls; the same commands go in a CLI script
(`solidcraft-cli run script.json`). `skills/README.upstream.md` is the upstream index; the
`solidcraft-plugins` skill (writing SolidCraft plugins) and the contributor skills are not copied here.
