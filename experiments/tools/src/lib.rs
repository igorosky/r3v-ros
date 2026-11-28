//! What voxbench and renderbench share: the frame files written by
//! experiments/scripts/convert.py, command line parsing and result files.

// The workloads and implementations of the voxelizer benchmarks, compiled in
// as they are so that the synthetic scenes stay the same.
#[path = "../../../r3v_ros/r3v-voxelizer/benches/common/mod.rs"]
pub mod bench;

use std::{
    collections::HashMap,
    fmt::Write as _,
    fs::{self, File},
    io::{self, BufReader, BufWriter, Read, Write},
    path::{Path, PathBuf},
    str::FromStr,
    time::Duration,
};

use r3v_voxelizer::{CompressedVoxelGroup, geometry::PointF};

// ---------------------------------------------------------------------------
// Frame files

const FRAMES_MAGIC: &[u8; 4] = b"R3VF";
const FRAMES_VERSION: u32 = 1;

/// One point cloud in the fixed frame (ROS axes, z up), as convert.py wrote
/// it.
pub struct Frame {
    pub stamp_ns: u64,
    pub sensor: [f32; 3],
    /// x, y, z, intensity
    pub points: Vec<[f32; 4]>,
}

/// Reads a frame file one frame at a time.
pub struct FrameReader {
    reader: BufReader<File>,
}

impl FrameReader {
    pub fn open(path: &Path) -> io::Result<Self> {
        let mut reader = BufReader::with_capacity(1 << 20, File::open(path)?);
        let mut header = [0u8; 12];
        reader.read_exact(&mut header)?;
        if &header[..4] != FRAMES_MAGIC {
            return Err(io::Error::other(format!(
                "{} is not a frame file",
                path.display()
            )));
        }
        let version = u32::from_le_bytes(header[4..8].try_into().unwrap());
        if version != FRAMES_VERSION {
            return Err(io::Error::other(format!(
                "{}: frame file version {version}, expected {FRAMES_VERSION}",
                path.display()
            )));
        }
        Ok(Self { reader })
    }

    fn read_frame(&mut self) -> io::Result<Option<Frame>> {
        let mut head = [0u8; 8];
        match self.reader.read_exact(&mut head) {
            Ok(()) => {}
            Err(err) if err.kind() == io::ErrorKind::UnexpectedEof => return Ok(None),
            Err(err) => return Err(err),
        }
        let stamp_ns = u64::from_le_bytes(head);
        let mut rest = [0u8; 16];
        self.reader.read_exact(&mut rest)?;
        let f = |i: usize| f32::from_le_bytes(rest[i * 4..i * 4 + 4].try_into().unwrap());
        let sensor = [f(0), f(1), f(2)];
        let count = u32::from_le_bytes(rest[12..16].try_into().unwrap()) as usize;
        let mut bytes = vec![0u8; count * 16];
        self.reader.read_exact(&mut bytes)?;
        let points = bytes
            .chunks_exact(16)
            .map(|p| {
                let c = |i: usize| f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap());
                [c(0), c(1), c(2), c(3)]
            })
            .collect();
        Ok(Some(Frame {
            stamp_ns,
            sensor,
            points,
        }))
    }
}

impl Iterator for FrameReader {
    type Item = Frame;

    fn next(&mut self) -> Option<Frame> {
        self.read_frame().unwrap_or_else(|err| fail(&format!("reading frames: {err}")))
    }
}

/// Every `stride`th frame, at most `max` of them (0: all).
pub fn read_frames(path: &Path, max: usize, stride: usize) -> Vec<Frame> {
    let reader = FrameReader::open(path).unwrap_or_else(|err| fail(&err.to_string()));
    let frames = reader.step_by(stride.max(1));
    if max == 0 {
        frames.collect()
    } else {
        frames.take(max).collect()
    }
}

/// How the points of a frame become voxelizer input, as r3v_voxelizer_node
/// does it.
#[derive(Debug, Clone)]
pub struct PointFilter {
    pub min_range: f32,
    pub max_range: f32,
    /// Every point gets this intensity (the node with an empty
    /// `intensity_field`), `None` keeps the file's.
    pub intensity: Option<f32>,
    /// Standard deviation of Gaussian noise added to every coordinate, meters
    pub noise: f32,
}

/// ROS axes (z up) to the renderer's (y up), as the node's `toRender`. The
/// voxelizer runs on these, so its voxel grid is the one of the system.
pub fn to_render([x, y, z]: [f32; 3]) -> [f32; 3] {
    [x, z, -y]
}

/// The renderer's axes back to ROS ones.
pub fn from_render([x, y, z]: [f32; 3]) -> [f32; 3] {
    [x, -z, y]
}

/// Sensor and points of a frame in renderer axes.
pub fn voxelizer_input(frame: &Frame, filter: &PointFilter, rng: &mut Rng) -> (PointF, Vec<PointF>) {
    let [sx, sy, sz] = frame.sensor;
    let points = frame
        .points
        .iter()
        .filter_map(|&[x, y, z, i]| {
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                return None;
            }
            let range = ((x - sx).powi(2) + (y - sy).powi(2) + (z - sz).powi(2)).sqrt();
            if range < filter.min_range || (filter.max_range > 0.0 && range > filter.max_range) {
                return None;
            }
            let mut p = [x, y, z];
            if filter.noise > 0.0 {
                for c in &mut p {
                    *c += filter.noise * rng.gaussian();
                }
            }
            let [x, y, z] = to_render(p);
            Some(PointF {
                x,
                y,
                z,
                i: filter.intensity.unwrap_or(i),
            })
        })
        .collect();
    let [x, y, z] = to_render(frame.sensor);
    (PointF { x, y, z, i: 1.0 }, points)
}

/// xorshift64*, enough for noise and picking blocks.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545F4914F6CDD1D)
    }

    /// Uniform in `0.0..1.0`.
    pub fn unit(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    pub fn below(&mut self, n: usize) -> usize {
        (self.next_u64() % n.max(1) as u64) as usize
    }

    /// Standard normal (Box-Muller).
    pub fn gaussian(&mut self) -> f32 {
        let u = self.unit().max(1e-7);
        let v = self.unit();
        (-2.0 * u.ln()).sqrt() * (std::f32::consts::TAU * v).cos()
    }
}

// ---------------------------------------------------------------------------
// Voxel groups

/// Built voxels of `get_all_points_compressed` as voxel indices.
pub fn built_voxels(groups: &[CompressedVoxelGroup]) -> Vec<[i32; 3]> {
    let zorder = r3v_voxelizer::geometry::ZOrder::default();
    let mut voxels = Vec::new();
    for group in groups {
        let base = [group.point.x, group.point.y, group.point.z].map(|c| c << 6);
        for (page, &word) in group.values.iter().enumerate() {
            if word == 0 {
                continue;
            }
            let [px, py, pz] = zorder.coord_of(page as u64).map(|c| c as i32 * 4);
            let mut bits = word;
            while bits != 0 {
                let bit = bits.trailing_zeros() as i32;
                bits &= bits - 1;
                voxels.push([
                    base[0] + px + (bit & 3),
                    base[1] + py + ((bit >> 2) & 3),
                    base[2] + pz + (bit >> 4),
                ]);
            }
        }
    }
    voxels
}

/// Built voxels as (group, page) -> word, to compare two maps.
pub fn page_words(groups: &[CompressedVoxelGroup]) -> HashMap<([i32; 3], usize), u64> {
    let mut words = HashMap::new();
    for group in groups {
        let key = [group.point.x, group.point.y, group.point.z];
        for (page, &word) in group.values.iter().enumerate() {
            if word != 0 {
                *words.entry((key, page)).or_insert(0) |= word;
            }
        }
    }
    words
}

/// Voxels set in `reference` but not in `other`, and the other way round.
pub fn compare_maps(
    reference: &HashMap<([i32; 3], usize), u64>,
    other: &HashMap<([i32; 3], usize), u64>,
) -> (u64, u64) {
    let missing = reference
        .iter()
        .map(|(key, &word)| (word & !other.get(key).copied().unwrap_or(0)).count_ones() as u64)
        .sum();
    let extra = other
        .iter()
        .map(|(key, &word)| (word & !reference.get(key).copied().unwrap_or(0)).count_ones() as u64)
        .sum();
    (missing, extra)
}

// ---------------------------------------------------------------------------
// Result files

/// Binary little endian PLY with the centers of `voxels` (renderer axes
/// indices) as points in ROS axes.
pub fn write_voxel_ply(path: &Path, voxels: &[[i32; 3]], resolution: f32, comment: &str) {
    let write = || -> io::Result<()> {
        let mut out = BufWriter::new(File::create(path)?);
        write!(
            out,
            "ply\nformat binary_little_endian 1.0\ncomment r3v voxel centers, ROS axes, \
             resolution {resolution}\ncomment {comment}\nelement vertex {}\n\
             property float x\nproperty float y\nproperty float z\nend_header\n",
            voxels.len()
        )?;
        for v in voxels {
            let center = v.map(|c| (c as f32 + 0.5) * resolution);
            for c in from_render(center) {
                out.write_all(&c.to_le_bytes())?;
            }
        }
        out.flush()
    };
    write().unwrap_or_else(|err| fail(&format!("writing {}: {err}", path.display())));
}

/// Binary little endian PLY of triangles in renderer axes, written in ROS
/// axes, every triangle with its own 3 vertices.
pub fn write_mesh_ply(path: &Path, triangles: &[[[f32; 3]; 3]], comment: &str) {
    let write = || -> io::Result<()> {
        let mut out = BufWriter::new(File::create(path)?);
        write!(
            out,
            "ply\nformat binary_little_endian 1.0\ncomment r3v mesh, ROS axes\ncomment {comment}\n\
             element vertex {}\nproperty float x\nproperty float y\nproperty float z\n\
             element face {}\nproperty list uchar int vertex_indices\nend_header\n",
            triangles.len() * 3,
            triangles.len()
        )?;
        for triangle in triangles {
            for vertex in triangle {
                for c in from_render(*vertex) {
                    out.write_all(&c.to_le_bytes())?;
                }
            }
        }
        for n in 0..triangles.len() as i32 {
            out.write_all(&[3])?;
            for i in 0..3 {
                out.write_all(&(n * 3 + i).to_le_bytes())?;
            }
        }
        out.flush()
    };
    write().unwrap_or_else(|err| fail(&format!("writing {}: {err}", path.display())));
}

/// A CSV file, created with its header.
pub struct Csv {
    out: BufWriter<File>,
}

impl Csv {
    pub fn create(path: &Path, header: &str) -> Self {
        let mut out = BufWriter::new(
            File::create(path)
                .unwrap_or_else(|err| fail(&format!("creating {}: {err}", path.display()))),
        );
        writeln!(out, "{header}").unwrap();
        Self { out }
    }

    pub fn row(&mut self, fields: &[String]) {
        writeln!(self.out, "{}", fields.join(",")).unwrap();
    }
}

impl Drop for Csv {
    fn drop(&mut self) {
        let _ = self.out.flush();
    }
}

/// One JSON object, values formatted on insertion.
#[derive(Default)]
pub struct Json(Vec<(String, String)>);

impl Json {
    pub fn str(&mut self, key: &str, value: &str) -> &mut Self {
        let mut quoted = String::from("\"");
        for c in value.chars() {
            match c {
                '"' => quoted.push_str("\\\""),
                '\\' => quoted.push_str("\\\\"),
                '\n' => quoted.push_str("\\n"),
                c if (c as u32) < 0x20 => write!(quoted, "\\u{:04x}", c as u32).unwrap(),
                c => quoted.push(c),
            }
        }
        quoted.push('"');
        self.0.push((key.to_owned(), quoted));
        self
    }

    pub fn num(&mut self, key: &str, value: impl Into<f64>) -> &mut Self {
        let value = value.into();
        let text = if value.is_finite() {
            format!("{value}")
        } else {
            "null".to_owned()
        };
        self.0.push((key.to_owned(), text));
        self
    }

    pub fn int(&mut self, key: &str, value: impl std::fmt::Display) -> &mut Self {
        self.0.push((key.to_owned(), value.to_string()));
        self
    }

    pub fn bool(&mut self, key: &str, value: bool) -> &mut Self {
        self.0.push((key.to_owned(), value.to_string()));
        self
    }

    pub fn write(&self, path: &Path) {
        let body: Vec<String> = self
            .0
            .iter()
            .map(|(key, value)| format!("\"{key}\": {value}"))
            .collect();
        fs::write(path, format!("{{{}}}\n", body.join(", ")))
            .unwrap_or_else(|err| fail(&format!("writing {}: {err}", path.display())));
    }
}

/// A field of /proc/self/status in KiB (VmRSS, VmHWM).
pub fn proc_status_kb(field: &str) -> Option<u64> {
    let status = fs::read_to_string("/proc/self/status").ok()?;
    status
        .lines()
        .find_map(|line| line.strip_prefix(field)?.strip_prefix(':'))
        .and_then(|rest| rest.trim().trim_end_matches("kB").trim().parse().ok())
}

pub fn ms(duration: Duration) -> f64 {
    duration.as_secs_f64() * 1e3
}

pub fn fmt_ms(duration: Duration) -> String {
    format!("{:.4}", ms(duration))
}

pub fn fail(message: &str) -> ! {
    eprintln!("error: {message}");
    std::process::exit(2)
}

// ---------------------------------------------------------------------------
// Command line

/// `--key value` options and `--flag`s, checked against the known ones.
pub struct Args {
    values: HashMap<String, String>,
    flags: Vec<String>,
}

impl Args {
    /// `options` take a value, `flags` do not.
    pub fn parse(usage: &str, options: &[&str], flags: &[&str]) -> Self {
        let mut values = HashMap::new();
        let mut set = Vec::new();
        let mut args = std::env::args().skip(1);
        while let Some(arg) = args.next() {
            if arg == "--help" || arg == "-h" {
                print!("{usage}");
                std::process::exit(0);
            }
            let Some(name) = arg.strip_prefix("--") else {
                fail(&format!("unexpected argument {arg}, see --help"));
            };
            if options.contains(&name) {
                let value = args
                    .next()
                    .unwrap_or_else(|| fail(&format!("{arg} needs a value")));
                values.insert(name.to_owned(), value);
            } else if flags.contains(&name) {
                set.push(name.to_owned());
            } else {
                fail(&format!("unknown option {arg}, see --help"));
            }
        }
        Self { values, flags: set }
    }

    pub fn flag(&self, name: &str) -> bool {
        self.flags.iter().any(|flag| flag == name)
    }

    pub fn opt(&self, name: &str) -> Option<&str> {
        self.values.get(name).map(String::as_str)
    }

    pub fn path(&self, name: &str) -> Option<PathBuf> {
        self.opt(name).map(PathBuf::from)
    }

    pub fn get<T: FromStr>(&self, name: &str, default: T) -> T {
        match self.opt(name) {
            Some(value) => value
                .parse()
                .unwrap_or_else(|_| fail(&format!("invalid --{name} value: {value}"))),
            None => default,
        }
    }

    pub fn on_off(&self, name: &str, default: bool) -> bool {
        match self.opt(name) {
            None => default,
            Some("on") => true,
            Some("off") => false,
            Some(value) => fail(&format!("--{name} takes on or off, not {value}")),
        }
    }
}

/// Name, backend and device type of the adapter wgpu picks by default (the
/// one the voxelizer and the renderer use).
pub fn adapter() -> String {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
    match pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default())) {
        Ok(adapter) => {
            let info = adapter.get_info();
            format!(
                "{} ({:?}, {:?}, driver {} {})",
                info.name, info.backend, info.device_type, info.driver, info.driver_info
            )
        }
        Err(err) => format!("none ({err})"),
    }
}
