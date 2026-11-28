//! One renderer run: tesselating a voxel map, applying changes to it,
//! rendering frames of it or exporting its mesh. Writes per frame timings and
//! a summary. experiments/scripts/run_experiments.py calls it once per
//! configuration and repetition (R1-R6 of the experiment plan).

use std::{
    collections::HashMap,
    fs::File,
    io::{self, BufReader, BufWriter, Read, Write},
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

use cgmath::{InnerSpace, Rotation3};
use r3v_experiments::{
    Args, Csv, FrameReader, Json, PointFilter, Rng, adapter, fail, fmt_ms, ms, proc_status_kb,
    voxelizer_input, write_mesh_ply,
};
use r3v_renderer::{
    Camera, Renderer, Robot, Tesselator,
    camera::OrbitCamera,
    geometry::{self, PointI, RealTwist, TriangleChunk, VoxelGroup},
    mesh,
    renderer::{
        DEFAULT_BACKGROUND_COLOR, DEFAULT_COLOR_DEPTH_RANGE, TerrainColoring, WgpuAccelerated,
        WgpuAcceleratedConfiguration,
    },
    robot::UrdfRobot,
    shapes,
    tesselator::{CpuTesselator, CpuTesselatorConfiguration, CpuTesselatorContext},
    urdf,
};
use r3v_voxelizer::{MultiThreaded, Multipliers, Voxelizer, VoxelizerParams};

const USAGE: &str = "\
Usage: renderbench --task TASK --scene SCENE [options]

TASK:
  tesselate   tesselate the whole map (replace_input_geometry) and upload it,
              then the same map again (a FULL message changing nothing)
  updates     after that, --update-frames frames each toggling one voxel in
              --updates random blocks (odd frames toggle back the frame
              before); every frame is rendered after its updates
  replay      feed the blocks add_points returns for every frame of a frame
              file to the tesselator, as the renderer node gets them, and
              render a frame (camera at the sensor) after each
  render      orbit the camera around the map, --frames frames
  export      write the mesh of the map as PLY (ROS axes)
SCENE is terrain (the frustum_culling benchmark, 512x64x512 voxels of 0.2 m)
or a frame file (.r3vf), voxelized by mt with the defaults of r3v.yaml.

  --mode greedy|mc      tesselation [greedy]
  --resolution M        voxel size of a frame file scene [0.1]
  --max-frames N        frames of a frame file, 0 for all [0]
  --stride N            every Nth frame [1]
  --max-range M         drop points further from the sensor [30]
  --scene-cache PATH    voxel groups of a frame file scene, made when missing
  --width N --height N  frame size [1280x720]
  --frames N            rendered frames [60]
  --warmup N            frames rendered before [5]
  --distance M          camera distance from the map's center [30]
  --pitch DEG           camera pitch [30]
  --culling on|off      frustum culling [on]
  --robot URDF          robot drawn at the map's center (mesh paths absolute or
                        relative to the URDF)
  --updates N           blocks changed per frame [100]
  --update-frames N     [50]
  --seed N              [1]
  --csv PATH            per frame results
  --summary PATH        JSON summary
  --export PATH         PLY of the mesh (export)
  --tag TEXT            copied into the summary
";

const OPTIONS: &[&str] = &[
    "task",
    "scene",
    "mode",
    "resolution",
    "max-frames",
    "stride",
    "max-range",
    "scene-cache",
    "width",
    "height",
    "frames",
    "warmup",
    "distance",
    "pitch",
    "culling",
    "robot",
    "updates",
    "update-frames",
    "seed",
    "csv",
    "summary",
    "export",
    "tag",
];

const ALL_CHUNKS: CpuTesselatorContext = CpuTesselatorContext {
    camera_frustum: None,
};

/// The parameters of r3v_ros/config/r3v.yaml.
fn params(resolution: f32) -> VoxelizerParams {
    VoxelizerParams {
        resolution,
        multipliers: Multipliers {
            intensity: 1.0,
            hit: 1,
            target: 2,
        },
        destroy_threshold: 0,
        construct_threshold: 2,
        max_value: 10,
        compress: true,
    }
}

// ---------------------------------------------------------------------------
// Scenes

const TERRAIN: [i32; 3] = [512, 64, 512];
const TERRAIN_VOXEL: f32 = 0.2;

/// The terrain of benches/frustum_culling.rs.
fn terrain_blocks() -> Vec<PointI> {
    let ground = |x: i32, z: i32| {
        let (x, z) = (x as f32, z as f32);
        let rolling = 8.0 * (x / 23.0).sin() * (z / 31.0).cos() + 4.0 * ((x + z) / 11.0).sin();
        24 + rolling as i32
    };
    let mut blocks = Vec::new();
    for bz in (0..TERRAIN[2]).step_by(2) {
        for by in (0..TERRAIN[1]).step_by(4) {
            for bx in (0..TERRAIN[0]).step_by(4) {
                let mut i = 0;
                for lz in 0..2 {
                    for ly in 0..4 {
                        for lx in 0..4 {
                            if by + ly <= ground(bx + lx, bz + lz) {
                                i |= 1 << (lx | ly << 2 | lz << 4);
                            }
                        }
                    }
                }
                if i != 0 {
                    blocks.push(PointI {
                        x: bx,
                        y: by,
                        z: bz,
                        i,
                    });
                }
            }
        }
    }
    blocks
}

/// 4x4x2 blocks to 64x64x64 voxel groups.
fn blocks_to_groups(blocks: &[PointI]) -> Vec<VoxelGroup> {
    let zorder = r3v_voxelizer::geometry::ZOrder::default();
    let mut groups: HashMap<[i32; 3], Box<[u64; 4096]>> = HashMap::new();
    for block in blocks {
        let mut bits = block.i;
        while bits != 0 {
            let bit = bits.trailing_zeros() as i32;
            bits &= bits - 1;
            let v = [
                block.x + (bit & 3),
                block.y + ((bit >> 2) & 3),
                block.z + (bit >> 4),
            ];
            let key = v.map(|c| c >> 6);
            let page = zorder.index_of(v.map(|c| ((c >> 2) & 15) as u16)) as usize;
            let local = (v[0] & 3) + 4 * (v[1] & 3) + 16 * (v[2] & 3);
            groups.entry(key).or_insert_with(|| Box::new([0; 4096]))[page] |= 1 << local;
        }
    }
    groups
        .into_iter()
        .map(|(key, values)| VoxelGroup {
            point: PointI {
                x: key[0],
                y: key[1],
                z: key[2],
                i: 0,
            },
            values,
        })
        .collect()
}

fn read_groups(path: &Path) -> io::Result<Vec<VoxelGroup>> {
    let mut reader = BufReader::new(File::open(path)?);
    let mut word = [0u8; 8];
    reader.read_exact(&mut word)?;
    let count = u64::from_le_bytes(word) as usize;
    let mut groups = Vec::with_capacity(count);
    let mut key = [0u8; 12];
    let mut values = vec![0u8; 4096 * 8];
    for _ in 0..count {
        reader.read_exact(&mut key)?;
        reader.read_exact(&mut values)?;
        let k = |i: usize| i32::from_le_bytes(key[i * 4..i * 4 + 4].try_into().unwrap());
        let mut words = Box::new([0u64; 4096]);
        for (w, bytes) in words.iter_mut().zip(values.chunks_exact(8)) {
            *w = u64::from_le_bytes(bytes.try_into().unwrap());
        }
        groups.push(VoxelGroup {
            point: PointI {
                x: k(0),
                y: k(1),
                z: k(2),
                i: 0,
            },
            values: words,
        });
    }
    Ok(groups)
}

fn write_groups(path: &Path, groups: &[VoxelGroup]) -> io::Result<()> {
    let mut out = BufWriter::new(File::create(path)?);
    out.write_all(&(groups.len() as u64).to_le_bytes())?;
    for group in groups {
        for c in [group.point.x, group.point.y, group.point.z] {
            out.write_all(&c.to_le_bytes())?;
        }
        for w in group.values.iter() {
            out.write_all(&w.to_le_bytes())?;
        }
    }
    out.flush()
}

/// Map of a frame file, voxelized by mt.
fn frames_groups(args: &Args, path: &Path, resolution: f32) -> Vec<VoxelGroup> {
    let cache = args.path("scene-cache");
    if let Some(cache) = &cache
        && cache.exists()
    {
        return read_groups(cache)
            .unwrap_or_else(|err| fail(&format!("reading {}: {err}", cache.display())));
    }
    let mut voxelizer = MultiThreaded::new(params(resolution), r3v_experiments::bench::cpus())
        .unwrap_or_else(|err| fail(&err.to_string()));
    let filter = filter(args);
    let mut rng = Rng::new(1);
    for frame in frames(args, path) {
        let (sensor, points) = voxelizer_input(&frame, &filter, &mut rng);
        voxelizer.add_points(sensor, &points);
    }
    let groups: Vec<VoxelGroup> = voxelizer
        .get_all_points_compressed()
        .into_iter()
        .map(|group| VoxelGroup {
            point: PointI {
                x: group.point.x,
                y: group.point.y,
                z: group.point.z,
                i: 0,
            },
            values: group.values,
        })
        .collect();
    if let Some(cache) = &cache {
        write_groups(cache, &groups)
            .unwrap_or_else(|err| fail(&format!("writing {}: {err}", cache.display())));
    }
    groups
}

fn filter(args: &Args) -> PointFilter {
    PointFilter {
        min_range: 0.0,
        max_range: args.get("max-range", 30.0),
        intensity: Some(1.0),
        noise: 0.0,
    }
}

fn frames(args: &Args, path: &Path) -> impl Iterator<Item = r3v_experiments::Frame> {
    let max: usize = args.get("max-frames", 0);
    let stride: usize = args.get("stride", 1);
    FrameReader::open(path)
        .unwrap_or_else(|err| fail(&err.to_string()))
        .step_by(stride.max(1))
        .take(if max == 0 { usize::MAX } else { max })
}

/// Lowest and highest voxel of the groups, in meters (renderer axes).
fn bounds(groups: &[VoxelGroup], voxel: f32) -> ([f32; 3], [f32; 3]) {
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for group in groups {
        let zorder = r3v_voxelizer::geometry::ZOrder::default();
        for (page, &word) in group.values.iter().enumerate() {
            if word == 0 {
                continue;
            }
            let p = zorder.coord_of(page as u64);
            let base = [group.point.x, group.point.y, group.point.z];
            for a in 0..3 {
                let c = ((base[a] << 6) + p[a] as i32 * 4) as f32 * voxel;
                lo[a] = lo[a].min(c);
                hi[a] = hi[a].max(c + 4.0 * voxel);
            }
        }
    }
    if lo[0] > hi[0] {
        return ([0.0; 3], [0.0; 3]);
    }
    (lo, hi)
}

// ---------------------------------------------------------------------------
// Robot

/// Uploads the visuals of `urdf_path` at their default joint positions,
/// turned from URDF's z up into the renderer's y up and moved to `at`.
/// Returns the triangles uploaded.
fn load_robot(renderer: &mut WgpuAccelerated, urdf_path: &Path, at: [f32; 3]) -> usize {
    let description =
        urdf::read_file(urdf_path).unwrap_or_else(|err| fail(&format!("robot: {err}")));
    let dir = urdf_path.parent().unwrap_or(Path::new("."));
    let mut robot = UrdfRobot::from_description(description.clone());
    let transforms = robot.feed_sensor_input(&HashMap::new());
    let rotation = cgmath::Quaternion::from_angle_x(cgmath::Deg(-90.0f32));
    let translation = cgmath::Vector3::new(at[0], at[1], at[2]);
    let mut triangles = 0;
    for link in &description.links {
        for (index, visual) in link.visuals.iter().enumerate() {
            let Some(twist) = transforms.visuals.get(&(link.name.clone(), index)) else {
                continue;
            };
            let mut mesh = match &visual.geometry {
                urdf::UrdfGeometry::Mesh(m) => {
                    let path = match m.filename.strip_prefix("file://") {
                        Some(path) => PathBuf::from(path),
                        None => dir.join(&m.filename),
                    };
                    let mut loaded = mesh::read_file(&path)
                        .unwrap_or_else(|err| fail(&format!("robot mesh: {err}")));
                    if let Some(s) = m.scale {
                        let mirrored = s.x * s.y * s.z < 0.0;
                        for t in &mut loaded.triangles {
                            for v in [&mut t.v0, &mut t.v1, &mut t.v2] {
                                v[0] *= s.x;
                                v[1] *= s.y;
                                v[2] *= s.z;
                            }
                            if mirrored {
                                *t = (*t).reverse();
                            }
                        }
                    }
                    loaded
                }
                primitive => shapes::tessellate(primitive).expect("a primitive shape"),
            };
            mesh.uvs = None;
            triangles += mesh.triangles.len();
            let ids = renderer.upload_asset(mesh, 1);
            let linear = translation
                + rotation
                    * cgmath::Vector3::new(twist.linear.x, twist.linear.y, twist.linear.z);
            let q = twist.rotational;
            let r = (rotation * cgmath::Quaternion::new(q.w, q.x, q.y, q.z)).normalize();
            renderer.set_asset_transform(
                ids[0],
                RealTwist {
                    linear: geometry::Vector3D {
                        x: linear.x,
                        y: linear.y,
                        z: linear.z,
                    },
                    rotational: geometry::Quaternion {
                        x: r.v.x,
                        y: r.v.y,
                        z: r.v.z,
                        w: r.s,
                    },
                },
            );
        }
    }
    triangles
}

// ---------------------------------------------------------------------------

struct Tesselated {
    deltas: Vec<Vec<TriangleChunk>>,
    triangles: usize,
    chunks: usize,
}

fn drain(tesselator: &mut CpuTesselator) -> Tesselated {
    let mut deltas = Vec::new();
    let mut triangles = 0;
    let mut chunks = 0;
    while let Some(delta) = tesselator.get_output_geometry_delta(&ALL_CHUNKS) {
        for chunk in &delta {
            triangles += chunk.triangles.len();
            chunks += usize::from(!chunk.triangles.is_empty());
        }
        deltas.push(delta);
    }
    Tesselated {
        deltas,
        triangles,
        chunks,
    }
}

fn new_renderer(width: u32, height: u32) -> WgpuAccelerated {
    let mut renderer = WgpuAccelerated::new().unwrap_or_else(|| fail("no GPU adapter"));
    renderer.configure(WgpuAcceleratedConfiguration {
        width,
        height,
        background_color: DEFAULT_BACKGROUND_COLOR,
        color_depth_range: DEFAULT_COLOR_DEPTH_RANGE,
        terrain_coloring: TerrainColoring::default(),
    });
    renderer
}

fn main() {
    let args = Args::parse(USAGE, OPTIONS, &[]);
    let task = args.opt("task").unwrap_or_else(|| fail("--task is required"));
    let scene = args.opt("scene").unwrap_or_else(|| fail("--scene is required"));
    let marching_cubes = match args.opt("mode").unwrap_or("greedy") {
        "greedy" => false,
        "mc" => true,
        mode => fail(&format!("unknown --mode {mode}")),
    };
    let width: u32 = args.get("width", 1280);
    let height: u32 = args.get("height", 720);
    let mut summary = Json::default();
    summary
        .str("tag", args.opt("tag").unwrap_or_default())
        .str("task", task)
        .str("scene", scene)
        .str("mode", if marching_cubes { "mc" } else { "greedy" })
        .str(
            "rayon_threads",
            &std::env::var("RAYON_NUM_THREADS").unwrap_or_default(),
        )
        .int("cpus", r3v_experiments::bench::cpus())
        .str("adapter", &adapter());

    let start = Instant::now();
    let (voxel, groups) = if scene == "terrain" {
        (TERRAIN_VOXEL, blocks_to_groups(&terrain_blocks()))
    } else if task == "replay" {
        (args.get("resolution", 0.1), Vec::new())
    } else {
        let resolution = args.get("resolution", 0.1);
        (resolution, frames_groups(&args, Path::new(scene), resolution))
    };
    summary
        .num("voxel", voxel)
        .int("groups", groups.len())
        .num("scene_ms", ms(start.elapsed()));

    let mut tesselator = CpuTesselator::new();
    tesselator.configure(CpuTesselatorConfiguration {
        voxel_size: voxel,
        marching_cubes_enabled: marching_cubes,
    });

    match task {
        "tesselate" | "updates" | "render" | "export" => {
            let start = Instant::now();
            tesselator.replace_input_geometry(&groups);
            let tesselated = drain(&mut tesselator);
            let tesselate = start.elapsed();
            summary
                .num("tesselate_ms", ms(tesselate))
                .int("triangles", tesselated.triangles)
                .int("chunks", tesselated.chunks);
            if task == "export" {
                let triangles: Vec<[[f32; 3]; 3]> = tesselated
                    .deltas
                    .iter()
                    .flatten()
                    .flat_map(|chunk| chunk.triangles.iter().map(|t| [t.v0, t.v1, t.v2]))
                    .collect();
                let path = args.path("export").unwrap_or_else(|| fail("--export is required"));
                write_mesh_ply(&path, &triangles, &format!("scene {scene} voxel {voxel}"));
                finish(&args, &mut summary);
            }
            let mut renderer = new_renderer(width, height);
            let start = Instant::now();
            for delta in tesselated.deltas {
                renderer.update_geometry(delta);
            }
            summary.num("upload_ms", ms(start.elapsed()));
            // A FULL message with the same map: only diffing, nothing changes
            let start = Instant::now();
            tesselator.replace_input_geometry(&groups);
            let again = drain(&mut tesselator);
            summary
                .num("resync_ms", ms(start.elapsed()))
                .int("resync_triangles", again.triangles);
            match task {
                "updates" => updates(&args, &groups, voxel, &mut tesselator, &mut renderer),
                "render" => render(&args, &groups, voxel, &mut renderer, &mut summary),
                _ => {}
            }
        }
        "replay" => replay(&args, Path::new(scene), voxel, &mut tesselator, &mut summary),
        task => fail(&format!("unknown --task {task}")),
    }
    finish(&args, &mut summary);
}

fn finish(args: &Args, summary: &mut Json) -> ! {
    summary
        .str("status", "ok")
        .int("rss_hwm_kb", proc_status_kb("VmHWM").unwrap_or(0));
    if let Some(path) = args.path("summary") {
        summary.write(&path);
    }
    std::process::exit(0)
}

/// Orbit camera around `target`, as the render task places it.
fn orbit_camera(target: [f32; 3], distance: f32, pitch: f32) -> OrbitCamera {
    OrbitCamera::new(
        cgmath::Point3::new(target[0], target[1], target[2]),
        distance,
        0.0,
        pitch,
    )
    .with_clip_planes(0.05, (distance * 4.0).max(400.0))
}

/// One rendered frame after the geometry updates of a frame, as the renderer
/// node does. Without it nothing submits the queued buffer writes and they pile
/// up in GPU memory over the frames.
fn render_after_update(
    renderer: &mut WgpuAccelerated,
    camera: &OrbitCamera,
    aspect: f32,
    output: &mut [u8],
) -> Duration {
    let state = camera.get_state(aspect);
    let start = Instant::now();
    renderer.render(&state, output);
    start.elapsed()
}

/// Frames toggling one voxel in each of `--updates` random blocks. Odd frames
/// toggle back the voxels of the frame before, so every frame changes the same
/// number of blocks and the scene stays the map plus at most `--updates` voxels.
fn updates(
    args: &Args,
    groups: &[VoxelGroup],
    voxel: f32,
    tesselator: &mut CpuTesselator,
    renderer: &mut WgpuAccelerated,
) {
    let mut blocks: Vec<PointI> = groups.iter().flat_map(VoxelGroup::blocks).collect();
    let count: usize = args.get("updates", 100);
    let frames: usize = args.get("update-frames", 50);
    let mut rng = Rng::new(args.get("seed", 1));
    let width: u32 = args.get("width", 1280);
    let height: u32 = args.get("height", 720);
    let (lo, hi) = bounds(groups, voxel);
    let center = [0, 1, 2].map(|a| (lo[a] + hi[a]) / 2.0);
    let target = [center[0], lo[1] + (hi[1] - lo[1]) / 4.0, center[2]];
    let camera = orbit_camera(target, args.get("distance", 30.0), args.get("pitch", 30.0));
    let aspect = width as f32 / height as f32;
    let mut output = vec![0u8; (width * height * 4) as usize];
    let mut csv = args.path("csv").map(|path| {
        Csv::create(
            &path,
            "frame,blocks,update_ms,delta_ms,upload_ms,delta_chunks,delta_triangles,render_ms",
        )
    });
    let mut toggled: Vec<(usize, u32)> = Vec::new();
    for frame in 0..frames {
        let toggles = if frame % 2 == 1 {
            std::mem::take(&mut toggled)
        } else {
            (0..count)
                .map(|_| (rng.below(blocks.len()), 1u32 << rng.below(32)))
                .collect()
        };
        let changed: Vec<PointI> = toggles
            .iter()
            .map(|&(index, bit)| {
                let block = &mut blocks[index];
                block.i ^= bit;
                block.clone()
            })
            .collect();
        if frame % 2 == 0 {
            toggled = toggles;
        }
        let t0 = Instant::now();
        tesselator.update_input_geometry(&changed);
        let t1 = Instant::now();
        let tesselated = drain(tesselator);
        let t2 = Instant::now();
        let chunks: usize = tesselated.deltas.iter().map(Vec::len).sum();
        for delta in tesselated.deltas {
            renderer.update_geometry(delta);
        }
        let t3 = Instant::now();
        let render = render_after_update(renderer, &camera, aspect, &mut output);
        if let Some(csv) = csv.as_mut() {
            csv.row(&[
                frame.to_string(),
                changed.len().to_string(),
                fmt_ms(t1 - t0),
                fmt_ms(t2 - t1),
                fmt_ms(t3 - t2),
                chunks.to_string(),
                tesselated.triangles.to_string(),
                fmt_ms(render),
            ]);
        }
    }
}

/// The blocks every frame of a frame file changes, through the tesselator
/// into the renderer.
fn replay(
    args: &Args,
    path: &Path,
    resolution: f32,
    tesselator: &mut CpuTesselator,
    summary: &mut Json,
) {
    let mut voxelizer = MultiThreaded::new(params(resolution), r3v_experiments::bench::cpus())
        .unwrap_or_else(|err| fail(&err.to_string()));
    let width: u32 = args.get("width", 1280);
    let height: u32 = args.get("height", 720);
    let mut renderer = new_renderer(width, height);
    let distance: f32 = args.get("distance", 30.0);
    let pitch: f32 = args.get("pitch", 30.0);
    let aspect = width as f32 / height as f32;
    let mut output = vec![0u8; (width * height * 4) as usize];
    let filter = filter(args);
    let mut rng = Rng::new(1);
    let mut csv = args.path("csv").map(|path| {
        Csv::create(
            &path,
            "frame,stamp_ns,blocks,update_ms,delta_ms,upload_ms,delta_chunks,delta_triangles,\
             render_ms",
        )
    });
    let mut total = Duration::ZERO;
    let mut count = 0;
    for (n, frame) in frames(args, path).enumerate() {
        let (sensor, points) = voxelizer_input(&frame, &filter, &mut rng);
        let eye = [sensor.x, sensor.y, sensor.z];
        let blocks: Vec<PointI> = voxelizer
            .add_points(sensor, &points)
            .into_iter()
            .map(|b| PointI {
                x: b.x,
                y: b.y,
                z: b.z,
                i: b.i,
            })
            .collect();
        let t0 = Instant::now();
        tesselator.update_input_geometry(&blocks);
        let t1 = Instant::now();
        let tesselated = drain(tesselator);
        let t2 = Instant::now();
        let chunks: usize = tesselated.deltas.iter().map(Vec::len).sum();
        for delta in tesselated.deltas {
            renderer.update_geometry(delta);
        }
        let t3 = Instant::now();
        total += t3 - t0;
        count += 1;
        // The camera follows the sensor
        let camera = orbit_camera(eye, distance, pitch);
        let render = render_after_update(&mut renderer, &camera, aspect, &mut output);
        if let Some(csv) = csv.as_mut() {
            csv.row(&[
                n.to_string(),
                frame.stamp_ns.to_string(),
                blocks.len().to_string(),
                fmt_ms(t1 - t0),
                fmt_ms(t2 - t1),
                fmt_ms(t3 - t2),
                chunks.to_string(),
                tesselated.triangles.to_string(),
                fmt_ms(render),
            ]);
        }
    }
    summary.int("frames", count).num("total_ms", ms(total));
}

/// Orbits the camera around the center of the map.
fn render(
    args: &Args,
    groups: &[VoxelGroup],
    voxel: f32,
    renderer: &mut WgpuAccelerated,
    summary: &mut Json,
) {
    let width: u32 = args.get("width", 1280);
    let height: u32 = args.get("height", 720);
    let frames: usize = args.get("frames", 60);
    let warmup: usize = args.get("warmup", 5);
    let distance: f32 = args.get("distance", 30.0);
    let pitch: f32 = args.get("pitch", 30.0);
    renderer.set_frustum_culling(args.on_off("culling", true));
    let (lo, hi) = bounds(groups, voxel);
    let center = [0, 1, 2].map(|a| (lo[a] + hi[a]) / 2.0);
    // On the ground: the lowest quarter of the map
    let target = [center[0], lo[1] + (hi[1] - lo[1]) / 4.0, center[2]];
    if let Some(robot) = args.path("robot") {
        let triangles = load_robot(renderer, &robot, target);
        summary
            .str("robot", &robot.display().to_string())
            .int("robot_triangles", triangles);
    }
    let mut camera = orbit_camera(target, distance, pitch);
    let aspect = width as f32 / height as f32;
    let mut output = vec![0u8; (width * height * 4) as usize];
    let mut csv = args.path("csv").map(|path| {
        Csv::create(
            &path,
            "frame,warmup,render_ms,prepare_ms,wait_ms,copy_ms,submit_ms,drawn_chunks,total_chunks",
        )
    });
    for frame in 0..warmup + frames {
        camera.rotate(std::f32::consts::TAU / frames as f32, 0.0);
        let state = camera.get_state(aspect);
        let start = Instant::now();
        renderer.render(&state, &mut output);
        let time = start.elapsed();
        let t = renderer.last_frame_timings();
        let (drawn, total) = renderer.drawn_chunks();
        if let Some(csv) = csv.as_mut() {
            csv.row(&[
                frame.to_string(),
                (frame < warmup).to_string(),
                fmt_ms(time),
                fmt_ms(t.prepare),
                fmt_ms(t.wait),
                fmt_ms(t.copy),
                fmt_ms(t.submit),
                drawn.to_string(),
                total.to_string(),
            ]);
        }
    }
    summary
        .int("width", width)
        .int("height", height)
        .num("distance", distance)
        .num("pitch", pitch)
        .bool("culling", renderer.frustum_culling())
        .str(
            "bounds",
            &format!("{lo:?}..{hi:?}").replace(',', " "),
        );
}
