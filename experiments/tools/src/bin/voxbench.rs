//! One voxelizer run: one implementation, one set of parameters, one input.
//! Writes the time of every `add_points` call and a summary of the run.
//! experiments/scripts/run_experiments.py calls it once per configuration and
//! repetition (V1-V6 of the experiment plan).

use std::{
    collections::HashSet,
    hash::Hash,
    panic::{self, AssertUnwindSafe},
    path::Path,
    time::{Duration, Instant},
};

use r3v_experiments::{
    Args, Csv, FrameReader, Json, PointFilter, Rng, bench, built_voxels, compare_maps, fail,
    fmt_ms, ms, page_words, proc_status_kb, voxelizer_input, write_voxel_ply,
};
use r3v_voxelizer::{
    Multipliers, Voxelizer, VoxelizerParams, WgpuAccelerated,
    geometry::{PointF, PointI},
};

const USAGE: &str = "\
Usage: voxbench --impl st|mt|wgpu --input INPUT [options]

INPUT is room, cone (the voxelizer benchmark workloads), vanish (an obstacle
that disappears) or a frame file (.r3vf) written by convert.py.

Implementation:
  --impl NAME          st, mt or wgpu
  --threads N          threads of mt [all CPUs]
  --entries N          hashmap entries of wgpu [262144]
  --max-probe N        entries of wgpu tried per page before it is dropped [128,
                       or --entries when smaller]
Parameters (defaults of r3v_ros/config/r3v.yaml):
  --resolution M       [0.1]
  --intensity-mult X   [1.0]
  --hit N              [1]
  --target N           [2]
  --destroy N          [0]
  --construct N        [2]
  --max-value N        [10]
  --compress on|off    [on]
Synthetic inputs (room, cone, vanish):
  --points N           points per frame [10000]
  --range N            distance to the walls in voxels [64]
  --frames N           timed frames [10]; vanish: frames after the obstacle left [150]
  --warmup N           frames before the timed ones [2]; vanish: frames with the obstacle [50]
Frame files:
  --max-frames N       at most N frames, 0 for all [0]
  --stride N           every Nth frame [1]
  --min-range M        drop points closer to the sensor [0]
  --max-range M        drop points further away, 0 keeps all [30]
Every input:
  --intensity X|data   intensity of every point, data keeps the input's [1.0]
  --noise M            Gaussian noise added to every coordinate [0]
  --seed N             of the noise [1]
Output:
  --csv PATH           time of every frame
  --summary PATH       JSON summary of the run
  --checkpoint N       every N frames compare the map with an mt reference run
                       on the same frames (wgpu: voxels dropped by a full hashmap)
  --checkpoint-csv PATH
  --dump PATH          built voxels at the end, PLY of voxel centers (ROS axes)
  --tag TEXT           copied into the summary
";

const OPTIONS: &[&str] = &[
    "impl",
    "threads",
    "entries",
    "max-probe",
    "input",
    "resolution",
    "intensity-mult",
    "hit",
    "target",
    "destroy",
    "construct",
    "max-value",
    "compress",
    "points",
    "range",
    "frames",
    "warmup",
    "max-frames",
    "stride",
    "min-range",
    "max-range",
    "intensity",
    "noise",
    "seed",
    "csv",
    "summary",
    "checkpoint",
    "checkpoint-csv",
    "dump",
    "tag",
];

/// One `add_points` call.
struct Input {
    stamp_ns: u64,
    sensor: PointF,
    points: Vec<PointF>,
    /// Voxels the rays march through (synthetic inputs only)
    steps: Option<u64>,
}

/// The obstacle of `vanish`: a box in voxels, present in the first frames.
const OBSTACLE: ([f32; 3], [f32; 3]) = ([20.0, -4.0, -4.0], [28.0, 4.0, 4.0]);

/// Frames of the vanish scene: a static sensor in a box room with a box in
/// front of it that is there for `present` frames and gone for `absent`.
fn vanish(points: usize, range: u32, present: usize, absent: usize, resolution: f32) -> Vec<Input> {
    let half = range as f32;
    let origin = [0.37, 0.61, 0.13];
    let mut rng = Rng::new(0x5EED);
    (0..present + absent)
        .map(|frame| {
            let points = (0..points)
                .map(|_| {
                    let z = 2.0 * rng.unit() - 1.0;
                    let angle = std::f32::consts::TAU * rng.unit();
                    let r = (1.0 - z * z).sqrt();
                    let dir = [r * angle.cos(), r * angle.sin(), z];
                    let mut dist = (0..3)
                        .filter(|&a| dir[a] != 0.0)
                        .map(|a| (half.copysign(dir[a]) - origin[a]) / dir[a])
                        .fold(f32::INFINITY, f32::min);
                    if frame < present
                        && let Some(hit) = ray_box(origin, dir, OBSTACLE)
                    {
                        // Just inside the face it hits
                        dist = dist.min(hit + 0.01);
                    }
                    let [x, y, z] = [0, 1, 2].map(|a| (origin[a] + dir[a] * dist) * resolution);
                    PointF { x, y, z, i: 1.0 }
                })
                .collect();
            let [x, y, z] = origin.map(|c| c * resolution);
            Input {
                stamp_ns: frame as u64 * 100_000_000,
                sensor: PointF { x, y, z, i: 1.0 },
                points,
                steps: None,
            }
        })
        .collect()
}

/// Distance along `dir` to the box, if the ray hits it.
fn ray_box(origin: [f32; 3], dir: [f32; 3], (lo, hi): ([f32; 3], [f32; 3])) -> Option<f32> {
    let mut near = 0.0f32;
    let mut far = f32::INFINITY;
    for a in 0..3 {
        if dir[a] == 0.0 {
            if origin[a] < lo[a] || origin[a] > hi[a] {
                return None;
            }
            continue;
        }
        let t0 = (lo[a] - origin[a]) / dir[a];
        let t1 = (hi[a] - origin[a]) / dir[a];
        near = near.max(t0.min(t1));
        far = far.min(t0.max(t1));
    }
    (near <= far).then_some(near)
}

fn synthetic(scenario: bench::Scenario, points: usize, range: u32, frames: usize) -> Vec<Input> {
    bench::workload(scenario, points, range, frames)
        .into_iter()
        .enumerate()
        .map(|(n, frame)| Input {
            stamp_ns: n as u64 * 100_000_000,
            sensor: frame.sensor,
            points: frame.points,
            steps: Some(frame.steps),
        })
        .collect()
}

/// Inputs come from memory (synthetic) or one at a time from a file.
enum Source {
    Memory(std::vec::IntoIter<Input>),
    File {
        reader: std::iter::Take<std::iter::StepBy<FrameReader>>,
        filter: PointFilter,
        rng: Rng,
    },
}

impl Iterator for Source {
    type Item = Input;

    fn next(&mut self) -> Option<Input> {
        match self {
            Source::Memory(inputs) => inputs.next(),
            Source::File {
                reader,
                filter,
                rng,
            } => {
                let frame = reader.next()?;
                let (sensor, points) = voxelizer_input(&frame, filter, rng);
                Some(Input {
                    stamp_ns: frame.stamp_ns,
                    sensor,
                    points,
                    steps: None,
                })
            }
        }
    }
}

/// Changes the intensity of every point and adds noise to synthetic inputs
/// (frame files get them when read).
fn adjust(input: &mut Input, intensity: Option<f32>, noise: f32, rng: &mut Rng) {
    for p in &mut input.points {
        if let Some(i) = intensity {
            p.i = i;
        }
        if noise > 0.0 {
            p.x += noise * rng.gaussian();
            p.y += noise * rng.gaussian();
            p.z += noise * rng.gaussian();
        }
    }
}

/// Voxels that are not 0 and the 4x4x4 pages holding them.
fn nonzero_pages(points: &[PointI]) -> (usize, usize) {
    let pages: HashSet<[i32; 3]> = points.iter().map(|p| [p.x >> 2, p.y >> 2, p.z >> 2]).collect();
    (points.len(), pages.len())
}

fn obstacle_voxels(voxels: &[[i32; 3]]) -> usize {
    let (lo, hi) = OBSTACLE;
    voxels
        .iter()
        .filter(|v| (0..3).all(|a| v[a] as f32 >= lo[a] && (v[a] as f32) < hi[a]))
        .count()
}

struct Run {
    setup: Duration,
    frames: usize,
    total: Duration,
    digest: u64,
    built_end: usize,
}

#[allow(clippy::too_many_arguments)]
fn run(
    args: &Args,
    name: &str,
    params: &VoxelizerParams,
    threads: usize,
    entries: u32,
    max_probe: u32,
    source: Source,
    warmup: usize,
    is_vanish: bool,
    resolution: f32,
) -> Result<Run, String> {
    let imps = bench::implementations(Some(&[name.to_owned()]), &[threads], entries, max_probe);
    let imp = imps.first().ok_or("implementation not built")?;
    let start = Instant::now();
    let mut voxelizer = (imp.create)(params.clone()).ok_or("creating the voxelizer failed")?;
    let setup = start.elapsed();

    let checkpoint: usize = args.get("checkpoint", 0);
    let mut reference: Option<Box<dyn Voxelizer>> = if checkpoint > 0 && name != "mt" {
        let refs = bench::implementations(
            Some(&["mt".to_owned()]),
            &[bench::cpus()],
            entries,
            max_probe,
        );
        Some((refs[0].create)(params.clone()).ok_or("creating the mt reference failed")?)
    } else {
        None
    };
    let mut checkpoints = args.path("checkpoint-csv").map(|path| {
        Csv::create(
            &path,
            "frame,built,ref_built,missing,extra,nonzero_voxels,pages,load",
        )
    });
    let mut csv = args.path("csv").map(|path| {
        Csv::create(
            &path,
            "frame,stamp_ns,warmup,points,steps,time_ms,changed,out_bytes,obstacle_built,built",
        )
    });
    let mut checkpoint_at = |frame: usize, voxelizer: &dyn Voxelizer, reference: Option<&dyn Voxelizer>| {
        let Some(csv) = checkpoints.as_mut() else {
            return;
        };
        let groups = voxelizer.get_all_points_compressed();
        let words = page_words(&groups);
        let built: u64 = words.values().map(|w| w.count_ones() as u64).sum();
        let (ref_built, missing, extra) = match reference {
            Some(reference) => {
                let ref_words = page_words(&reference.get_all_points_compressed());
                let ref_built: u64 = ref_words.values().map(|w| w.count_ones() as u64).sum();
                let (missing, extra) = compare_maps(&ref_words, &words);
                (ref_built.to_string(), missing.to_string(), extra.to_string())
            }
            None => Default::default(),
        };
        let (nonzero, pages) = nonzero_pages(&voxelizer.get_all_points());
        let load = if name == "wgpu" {
            format!("{:.6}", pages as f64 / entries as f64)
        } else {
            String::new()
        };
        csv.row(&[
            frame.to_string(),
            built.to_string(),
            ref_built,
            missing,
            extra,
            nonzero.to_string(),
            pages.to_string(),
            load,
        ]);
    };

    let mut hasher = bench::StableHasher::new();
    let mut total = Duration::ZERO;
    let mut frames = 0;
    let mut n = 0;
    for input in source {
        let start = Instant::now();
        let mut result = voxelizer.add_points(input.sensor.clone(), &input.points);
        let time = start.elapsed();
        let timed = n >= warmup;
        if timed {
            total += time;
            frames += 1;
        }
        let changed = result.len();
        result.sort_unstable();
        result.hash(&mut hasher);
        if let Some(reference) = reference.as_mut() {
            reference.add_points(input.sensor.clone(), &input.points);
        }
        let (obstacle, built) = if is_vanish {
            let voxels = built_voxels(&voxelizer.get_all_points_compressed());
            (obstacle_voxels(&voxels).to_string(), voxels.len().to_string())
        } else {
            Default::default()
        };
        if let Some(csv) = csv.as_mut() {
            csv.row(&[
                n.to_string(),
                input.stamp_ns.to_string(),
                (!timed).to_string(),
                input.points.len().to_string(),
                input.steps.map_or(String::new(), |s| s.to_string()),
                fmt_ms(time),
                changed.to_string(),
                (changed * size_of::<PointI>()).to_string(),
                obstacle,
                built,
            ]);
        }
        n += 1;
        if checkpoint > 0 && n % checkpoint == 0 {
            checkpoint_at(n, voxelizer.as_ref(), reference.as_deref());
        }
    }
    if checkpoint > 0 && n % checkpoint != 0 {
        checkpoint_at(n, voxelizer.as_ref(), reference.as_deref());
    }
    let voxels = built_voxels(&voxelizer.get_all_points_compressed());
    if let Some(path) = args.path("dump") {
        let comment = format!(
            "impl {} input {} frames {n}",
            imp.label(),
            args.opt("input").unwrap_or_default()
        );
        write_voxel_ply(&path, &voxels, resolution, &comment);
    }
    Ok(Run {
        setup,
        frames,
        total,
        digest: std::hash::Hasher::finish(&hasher),
        built_end: voxels.len(),
    })
}

fn main() {
    let args = Args::parse(USAGE, OPTIONS, &[]);
    let name = args.opt("impl").unwrap_or_else(|| fail("--impl is required"));
    if !["st", "mt", "wgpu"].contains(&name) {
        fail(&format!("unknown implementation {name}"));
    }
    let input = args.opt("input").unwrap_or_else(|| fail("--input is required"));
    let threads: usize = args.get("threads", bench::cpus());
    let entries: u32 = args.get("entries", bench::DEFAULT_ENTRIES);
    let max_probe = args.opt("max-probe").map(|_| args.get("max-probe", 0));
    let max_probe = bench::hashmap_max_probe(entries, max_probe);
    let resolution: f32 = args.get("resolution", 0.1);
    let params = VoxelizerParams {
        resolution,
        multipliers: Multipliers {
            intensity: args.get("intensity-mult", 1.0),
            hit: args.get("hit", 1),
            target: args.get("target", 2),
        },
        destroy_threshold: args.get("destroy", 0),
        construct_threshold: args.get("construct", 2),
        max_value: args.get("max-value", 10),
        compress: args.on_off("compress", true),
    };
    let intensity = match args.opt("intensity") {
        Some("data") => None,
        Some(value) => Some(
            value
                .parse::<f32>()
                .unwrap_or_else(|_| fail(&format!("invalid --intensity value: {value}"))),
        ),
        None => Some(1.0),
    };
    let noise: f32 = args.get("noise", 0.0);
    let mut rng = Rng::new(args.get("seed", 1));
    let points: usize = args.get("points", 10_000);
    let range: u32 = args.get("range", 64);

    let is_vanish = input == "vanish";
    let (source, warmup) = match input {
        "room" | "cone" => {
            let frames: usize = args.get("frames", 10);
            let warmup: usize = args.get("warmup", 2);
            let scenario = bench::Scenario::parse(input).unwrap();
            if (resolution - bench::RESOLUTION).abs() > 1e-6 {
                eprintln!(
                    "note: the {input} workload is laid out for {} m voxels",
                    bench::RESOLUTION
                );
            }
            let mut inputs = synthetic(scenario, points, range, warmup + frames);
            for input in &mut inputs {
                adjust(input, intensity, noise, &mut rng);
            }
            (Source::Memory(inputs.into_iter()), warmup)
        }
        "vanish" => {
            let present: usize = args.get("warmup", 50);
            let absent: usize = args.get("frames", 150);
            let mut inputs = vanish(points, range, present, absent, resolution);
            for input in &mut inputs {
                adjust(input, intensity, noise, &mut rng);
            }
            (Source::Memory(inputs.into_iter()), 0)
        }
        path => {
            let max: usize = args.get("max-frames", 0);
            let stride: usize = args.get("stride", 1);
            let reader = FrameReader::open(Path::new(path))
                .unwrap_or_else(|err| fail(&err.to_string()));
            let filter = PointFilter {
                min_range: args.get("min-range", 0.0),
                max_range: args.get("max-range", 30.0),
                intensity,
                noise,
            };
            let take = if max == 0 { usize::MAX } else { max };
            (
                Source::File {
                    reader: reader.step_by(stride.max(1)).take(take),
                    filter,
                    rng,
                },
                0,
            )
        }
    };

    let mut summary = Json::default();
    summary
        .str("tag", args.opt("tag").unwrap_or_default())
        .str("impl", name)
        .int("threads", if name == "mt" { threads } else { 1 })
        .int("entries", if name == "wgpu" { entries } else { 0 })
        .int("max_probe", if name == "wgpu" { max_probe } else { 0 })
        .str("input", input)
        .int("points", points)
        .int("range", range)
        .num("resolution", resolution)
        .num("intensity_mult", params.multipliers.intensity)
        .int("hit", params.multipliers.hit)
        .int("target", params.multipliers.target)
        .int("destroy", params.destroy_threshold)
        .int("construct", params.construct_threshold)
        .int("max_value", params.max_value)
        .bool("compress", params.compress)
        .str(
            "intensity",
            &intensity.map_or("data".to_owned(), |i| i.to_string()),
        )
        .num("noise", noise)
        .int("warmup", warmup)
        .int("cpus", bench::cpus());
    if name == "wgpu" {
        summary
            .int("gpu_bytes", WgpuAccelerated::memory_size(entries))
            .str("adapter", &r3v_experiments::adapter());
    }
    let rss_start = proc_status_kb("VmRSS").unwrap_or(0);

    let result = panic::catch_unwind(AssertUnwindSafe(|| {
        run(
            &args, name, &params, threads, entries, max_probe, source, warmup, is_vanish, resolution,
        )
    }));
    let code = match result {
        Ok(Ok(run)) => {
            summary
                .str("status", "ok")
                .num("setup_ms", ms(run.setup))
                .int("frames", run.frames)
                .num("total_ms", ms(run.total))
                .str("digest", &format!("{:016x}", run.digest))
                .int("built_end", run.built_end);
            0
        }
        Ok(Err(err)) => {
            summary.str("status", &format!("failed: {err}"));
            3
        }
        Err(panic) => {
            let message = panic
                .downcast_ref::<String>()
                .cloned()
                .or_else(|| panic.downcast_ref::<&str>().map(|s| s.to_string()))
                .unwrap_or_default();
            summary.str("status", &format!("panicked: {message}"));
            4
        }
    };
    summary
        .int("rss_start_kb", rss_start)
        .int("rss_end_kb", proc_status_kb("VmRSS").unwrap_or(0))
        .int("rss_hwm_kb", proc_status_kb("VmHWM").unwrap_or(0));
    if let Some(path) = args.path("summary") {
        summary.write(&path);
    }
    std::process::exit(code);
}
