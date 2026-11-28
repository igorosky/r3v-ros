# Experiments

Measurements of the experiment plan (`r3v-docs/plan_eksperymentow.typ`): voxelizer (V1-V7),
renderer (R1-R6) and the whole system (S1-S3). The scripts only collect raw data (per frame
timings, summaries, map dumps, meshes, logs); the analysis comes later.

Everything runs in docker. The host only gets the data directory (downloads, frame files,
recordings) and the results directory.

## Running

```bash
git submodule update --init --recursive
experiments/run.sh --quick            # about 15 min, checks that everything works
experiments/run.sh --performance      # everything, several hours; results/<host>-<date>/
experiments/run.sh --only V1,R3       # chosen stages
experiments/run.sh --resume results/<host>-<date> --only S1,S2,S3   # finish an interrupted run
experiments/run.sh --data data/rover-only --no-synthetic --only V1,S1   # one recording, no synthetic scenes
```

`--no-synthetic` skips the synthetic scenes and sweeps (`room`, `cone`, the terrain, R2's
update sweeps) and runs only on the frame files and recordings of the data directory. With a
data directory that holds one recording (hard links into `data/`), this measures just that
recording, e.g. on another machine than the earlier runs.

`run.sh --help` lists the options. The first run builds the image `r3v-experiments:humble`
(ROS humble, Rust, Mesa, OctoMap, ffmpeg) and, inside it, the tools and `r3v_ros` from this
checkout, into the docker volume `r3v-exp-cache`. The tools are built against the submodule
copies of the crates (`r3v_ros/r3v-*`), the ones the ROS package deploys.

Before measuring:

- Stop the rover stack (`docker compose down` in core): its containers use the CPU and the
  GPU. `run.sh` warns when it sees them.
- Laptop: `--performance` switches the power profile to performance for the run and back
  afterwards (results drift 20-30 % in power-saver).
- Jetson: `sudo nvpmodel -m 0 && sudo jetson_clocks`. `run.sh` logs `tegrastats` during the
  run.

## Data

`experiments/data/` (or `--data DIR`):

| Path | What | Made by |
|---|---|---|
| `bags/gazebo-erc2026/` | drive of the simulated rover on the ERC 2026 Mars Yard | `run.sh record-sim` (PC only, Gazebo's ROS bridge is amd64 only) |
| `reference/gazebo-erc2026/` | the world's terrain mesh and its pose: the reference map | `run.sh record-sim` |
| `bags/rover-*/` | recordings from the rover | `run.sh record-bag` on the Jetson |
| `downloads/oxford-keble-03/` | Oxford Spires, keble-college-03: vilens-slam undistorted clouds (620 MB) and `gt-tum.txt` | the `prepare` stage |
| `reference/oxford-keble-college/` | the TLS map (1.55 GB) | `--download-reference` |
| `frames/*.r3vf` | point clouds in the fixed frame, input of the benchmarks | the `prepare` stage (`scripts/convert.py`) |
| `robots/` | optional: `scorpio8/` (a copy of r3v-renderer's `assets`) and `description/` (core's description package) for R5 and S1 | copied by hand; without it `run.sh` mounts them from `../r3v-renderer/assets` and `~/s9_jetson/...` or `~/ros2_ws/src/core/description` when they exist |

A recording with `/sim/ground_truth/odom` gives two frame files: `<bag>` (poses from TF, as on
the rover) and `<bag>-gt` (ground truth poses, in the simulation's world frame, for the quality
measurements).

### Recording on the rover

With the rover stack running (LiDAR, Fast-LIO, self filter, robot_state_publisher):

```bash
experiments/run.sh record-bag --duration 300              # domain 3, as the rover stack
experiments/run.sh record-bag --duration 30 --zed         # optional: ZED point cloud
```

It records `/fast_lio/cloud_registered_body_filtered`, `/fast_lio/cloud_registered_body`, `/tf`,
`/tf_static`, `/robot_description` and `/joint_states` (MCAP, zstd chunks). Drive 3-5 minutes over varied
ground, let someone walk through the LiDAR's view, and come back to the start. For the ZED
cloud set `point_cloud_res: REDUCED` in core's `zed_common.yaml` first (full clouds are about
150 MB/s). Then stop the stack and run the measurements.

### On the Jetson

1. Get this checkout there (with the submodules), e.g. `rsync -a --exclude target --exclude
   experiments/data --exclude experiments/results r3v-ros/ jetson:r3v-ros/`, or commit and
   clone.
2. Copy the Gazebo recording and its reference: `rsync -a experiments/data/{bags,reference}
   jetson:r3v-ros/experiments/data/`. Oxford Spires downloads by itself (or copy
   `data/frames/oxford-keble-03.*`).
3. Copy r3v-renderer's `assets` (scorpio8 meshes, gitignored there) to
   `experiments/data/robots/scorpio8/` and core's `description` to
   `experiments/data/robots/description/` (`~/ros2_ws/src/core/description` is used when
   `data/robots` is missing).
4. `experiments/run.sh`

## Stages

| Stage | Runs | Tool |
|---|---|---|
| prepare | downloads Oxford Spires, converts recordings to frame files, makes the URDF variants | `convert.py`, `robot_variants.py` |
| V1 | `room`/`cone` x points 1e3-1e6 x range 16/64/256 x st/mt/wgpu; frame files x st/mt/wgpu at 0.1 m (r3v.yaml) and 0.02 m (rover) | `voxbench` |
| V2 | mt with 1..all threads, st as reference | `voxbench` |
| V3 | `compress` off/on | `voxbench` |
| V4 | wgpu hashmap sizes over whole recordings, every 50 frames compared with mt (dropped voxels, load) | `voxbench --checkpoint` |
| V5 | resolution 0.02/0.05/0.1/0.2 x mt/wgpu; map dumps of the recordings with a reference | `voxbench --dump` |
| V6 | one parameter at a time (target, hit, construct, destroy, max_value, noise): map dumps, `vanish` (how fast a removed obstacle disappears) | `voxbench` |
| V7 | OctoMap 0.05/0.1/0.2 m on 50 frames, 3 repetitions (about a second per frame), map dump of whole recordings | `octobench` |
| R1 | tesselation of whole maps, greedy/marching cubes, 1/all threads | `renderbench --task tesselate` |
| R2 | 10..1e5 changed blocks per frame (odd frames toggle back the voxels of the frame before, so the scene does not fill up with noise); the deltas of recordings replayed. Every frame is rendered after its updates (`render_ms`), as in the node: otherwise the queued GPU writes pile up | `renderbench --task updates/replay` |
| R3 | 640x360..1920x1080, render split into prepare/wait/copy/submit | `renderbench --task render` |
| R4 | frustum culling on/off x camera distance | `renderbench --task render` |
| R5 | robot meshes: full, `_simple`, `_convex`, `_collision` | `renderbench --robot` |
| R6 | meshes (greedy, marching cubes) of the maps with a reference, PLY | `renderbench --task export` |
| S1 | both nodes on the recordings with the rover's config (`config/rover.yaml`), 720x480 and 1280x720, greedy/MC; node debug logs, probe, CPU/RSS | `launch/system.launch.py`, `probe.py` |
| S2 | the voxelizer node alone, compression none/zstd 1/3/9/19 x rate 5/10/15/30; S1's images as H.264 (CRF 18/23/28, CBR 1.6 Mb/s) with PSNR/SSIM | `probe.py`, ffmpeg |
| S3 | delay from a cloud to the image showing it: from S1's data; `--role rover/station` for the renderer on another machine | `probe.py` |

Performance runs repeat `--reps` times (5), each as its own process, repetitions outermost.
Runs on frame files take the first `--max-frames` (300) frames; dumps and V4 take whole
recordings. A run that fails (e.g. a wgpu hashmap the GPU cannot hold) is logged and the rest
goes on. Expected failures: V4 at 0.02 m with 2^21 buckets needs a 2.3 GB buffer, more than
GPUs with a 2 GiB buffer limit (the laptop's Intel iGPU) allow.

`--resume DIR` adds to an earlier results directory (a run cut short, a stage run again): every
stage that runs moves its old results and log to `superseded/<stage>-<date>/` first, `status.csv`
and `run.log` go on, the new meta goes to `meta/resume-<date>/`.

## Results

```
results/<host>-<date>/
  meta/        system.txt, git.txt, diff.patch (uncommitted changes), console.log, tegrastats.log
  datasets.json
  V1..V7/      <run>-rep<N>.csv (per frame), <run>-rep<N>.json (summary), maps/*.ply.zst
  R1..R6/      the same, meshes/*.ply.zst
  S1..S3/      <run>/: messages.csv, processes.csv, nodes.log, play.log, config.yaml; S2/h264/
  logs/        status.csv (every step: ok/failed/skipped), run.log, <stage>.log, build.log
  superseded/  --resume: results of stages that ran again
```

- Times are in ms. Summaries hold the configuration, memory (`rss_hwm_kb`, `gpu_bytes` of the
  wgpu hashmap), the adapter and a digest of everything `add_points` returned (equal digests
  mean equal results, the `matches` of `benches/voxelizer.rs`).
- Dumps are PLY of voxel centers in ROS axes (z up), in the frame of the frame file
  (`datasets.json`). The voxelizer runs in the renderer's axes (`x, z, -y`), as the node.
- S1 `nodes.log`: `Point cloud 'lidar' stamped T ns: N points, add_points X ms`, `Publishing
  DELTA message ... stamped T ns: B bytes, E encoded`, `Frame: voxels X ms, robot Y ms, render
  and publish Z ms`, `Published the voxel map image stamped I ns, voxels stamped T ns`. With
  probe's arrival times this gives the delay from a cloud to its image (S3).

## S3 over two machines

Both on one network, clocks synced (chrony), the same `R3V_DOMAIN`:

```bash
R3V_DOMAIN=78 experiments/run.sh --only S3 --role station   # renderer + probe, first
R3V_DOMAIN=78 experiments/run.sh --only S3 --role rover     # voxelizer + recording + probe
```

`meta/system.txt` holds `chronyc tracking` of each side.

## Analysis

`analysis/` turns the result directories into the numbers and figures of the results section
of `r3v-docs` (`documentation.typ`, `sections/wyniki.typ`). Host Python with numpy, scipy and
matplotlib; the H.264 part runs in the `r3v-experiments:humble` image.

```bash
python3 analysis/voxelizer.py      # V1-V7 timings, V4 checkpoints: out/v*.csv, figures
python3 analysis/renderer.py       # R1-R5
python3 analysis/system.py         # S1-S3 (latency from the node logs), S2 bandwidth
analysis/h264.sh analysis/out/h264 VIDEO.mkv...   # H.264 again, quality compared frame by frame
python3 analysis/quality.py        # F1 of the V5/V6/V7 maps and R6 meshes (needs the references)
python3 analysis/quality_plots.py
python3 analysis/typst_rows.py s1 v6 v4   # table rows for the typst file
```

The result directories are set in `analysis/common.py` (`LAPTOP`, `JETSON`, the newest
`igor-Zenbook-202611[2-3]*` for the laptop runs on the rover recording). Figures go to
`../../r3v-docs/assets/wyniki/` (`R3V_FIGS` to change), PNG previews to `R3V_PREVIEW`.
Quality: precision/recall/F1 at 5 and 10 cm within 10 m of the sensor path; the Gazebo maps
are moved up 5 cm first (a constant offset between the ground truth pose and the sensor frame).
