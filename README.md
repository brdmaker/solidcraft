# solidcraft-cli build of 2026-12-25 (orphan branch)

No source here; this branch holds build outputs. The source is on branch `brdmaker`, commit
df6894798a (the same as `main` that day; our own changes, if any, go on `brdmaker`).

| Path | What |
|---|---|
| `linux-x86_64/solidcraft-cli.xz` | `solidcraft-cli` 0.72.0, release build, stripped (unpacks to 465 MB) |
| `linux-x86_64/SHA256SUMS` | hash of the .xz file |
| `skills/README.md` | pointer: the skills moved to `brdmaker/brdskills` |

Use: `cd linux-x86_64 && sha256sum -c SHA256SUMS && xz -dk solidcraft-cli.xz && chmod +x solidcraft-cli`
(unpacking needs about 260 MB of memory).

Built with `CARGO_PROFILE_RELEASE_DEBUG=false cargo build --release -p solidcraft-cli -j 2` (Rust 1.99.1
from `rust-toolchain.toml`, default features; three parallel jobs ran out of memory on a 15 GB machine),
then `strip` and `xz --x86 --lzma2=preset=9e,dict=256MiB`. Now xz: gzip gives 167 MB and plain
`xz -9e` 105.0 MB, both over GitHub's 100 MiB file limit; this file is 99.3 MB.

## Checked against 0.53.0 (`bin-cli-2026-12-01`)

All 215 scripts of brdmaker/3dassets: 206 run on both, and their 2,762 body volumes agree within 0.01 %.
Three fail on both (two need another design loaded first; the rack panel's emboss is refused).
Six run on 0.53.0 and fail here:

- **Five in `emco-compact5`** (`base_assembly`, `concrete_assembly`, `chuck80_lathe`, `z_drive_left`,
  `z_drive_under`): `no body ...`. Repeated parts of an opened STEP assembly have new names,
  `"Name"@occ[2/335/343]` instead of `Name (path:2)`. With the names translated all five run; the four
  that could be compared have the same volumes (`concrete_assembly` timed out on 0.53.0 this time).
- **`hinge-45-c-1.4009`**: cutting a 7.4 mm bore over a knuckle hole of the same size is refused
  (`result is not a closed solid`); 7.39 and 7.41 mm work.

The MPG base's two known limits are unchanged: the R 11.5 bottom round fails, and the shell after the
R 11 round is refused (now after about 1.5 minutes).
