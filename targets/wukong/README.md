# QMTech Wukong (Artix-7 XC7A100T, openXC7) -- SNAPSHOT COPY

**This is a copy, not the working tree.** Copied 2026-12-20 from `/workspace/openxc7-build`
(not a git repo) so the sources behind the `dispc_*` bitstreams in
`docs/netdisp_results.md` are in version control. Builds still run from
`/workspace/openxc7-build`, and nothing here has been adapted to run from this location.

| Here | Copied from (`/workspace/openxc7-build/...`) |
|---|---|
| `targets/wukong/wukong_openxc7.py`, `fasm_sing_fix.py`, `async_bist.py`, `bram_bist.py` | `builds/` |
| `targets/wukong/run.sh`, `Containerfile*`, `brams_xc4v.txt`, `openocd_xc7_ch347.cfg` | top level |
| `software/wukong/{lvgltest,lvnd,soakfw,fbtest}/` (sources and Makefiles only) | `builds/<same name>/` |
| `tools/wukong/` | `tools/`, plus `builds/floorplan_dump_xc7.py`, `fp_region_cpu.py`, `probe_types.py` |

Not copied: build outputs (`builds/<label>/`), binaries, `chipdb/`, `rv64/`, `scala-cache/`,
logs, `wukong_openxc7.py.bak-*` / `*.bak-*` / `*.v1` backups, `ter-u16b.bdf`.

## TODO: finish the move (not done yet)
Paths are still hard-coded for the old layout:
- `run.sh`: `B=$HOME/opt/openxc7-build`; mounts `$B/builds` as `/work`, and fpga-mcu's
  `gateware/` + `software/` read-only.
- `wukong_openxc7.py`: `sys.path.insert(0, "/workspace/vscode-linux/fpga-mcu")` for
  `gateware.dau` / `gateware.video_overlay`; looks for `fasm_sing_fix.py` next to itself.
- Firmware Makefiles: `BUILD_DIR?=/work/<build>`; LVGL from `fpga-mcu/software/lvgl`.
- `docs/netdisp_results.md` cites tools as "(openxc7-build)".

To finish: make this tree the source of truth (`run.sh` mounts the repo and keeps only outputs,
chipdb and caches under `/workspace/openxc7-build`), update the paths above, delete the
originals, and record the commit each bitstream was built from.
