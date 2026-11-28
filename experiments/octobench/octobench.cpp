// OctoMap on the frame files of experiments/scripts/convert.py, for comparison
// with the voxelizer (V7 of the experiment plan): the time of every
// insertPointCloud, memory, and the occupied voxels at the end.
//
//   octobench FRAMES.r3vf --resolution 0.1 [--max-range 30] [--max-frames 0]
//             [--csv PATH] [--summary PATH] [--dump PATH] [--tag TEXT]
//
// Points stay in ROS axes (z up), unlike the voxelizer, which runs in the
// renderer's axes. Default OctoMap probabilities (hit 0.7, miss 0.4, clamping
// 0.12 / 0.97, occupancy 0.5).

#include <octomap/octomap.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double ms(Clock::duration d) {
  return std::chrono::duration<double, std::milli>(d).count();
}

long statusKb(const char* field) {
  std::ifstream status("/proc/self/status");
  std::string line;
  const size_t length = std::strlen(field);
  while (std::getline(status, line)) {
    if (line.compare(0, length, field) == 0 && line.size() > length && line[length] == ':') {
      return std::stol(line.substr(length + 1));
    }
  }
  return 0;
}

struct Frame {
  uint64_t stamp_ns = 0;
  float sensor[3] = {0, 0, 0};
  std::vector<float> points;  // x, y, z, intensity
};

bool readFrame(std::ifstream& in, Frame& frame) {
  if (!in.read(reinterpret_cast<char*>(&frame.stamp_ns), 8)) {
    return false;
  }
  uint32_t count = 0;
  in.read(reinterpret_cast<char*>(frame.sensor), 12);
  in.read(reinterpret_cast<char*>(&count), 4);
  frame.points.resize(static_cast<size_t>(count) * 4);
  in.read(reinterpret_cast<char*>(frame.points.data()),
          static_cast<std::streamsize>(frame.points.size() * sizeof(float)));
  return static_cast<bool>(in);
}

}  // namespace

int main(int argc, char** argv) {
  std::map<std::string, std::string> opts;
  std::string input;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg.rfind("--", 0) == 0 && i + 1 < argc) {
      opts[arg.substr(2)] = argv[++i];
    } else {
      input = arg;
    }
  }
  if (input.empty()) {
    std::cerr << "usage: octobench FRAMES.r3vf --resolution M [--max-range M] [--max-frames N] "
                 "[--csv PATH] [--summary PATH] [--dump PATH] [--tag TEXT]\n";
    return 2;
  }
  auto get = [&](const std::string& key, double fallback) {
    auto it = opts.find(key);
    return it == opts.end() ? fallback : std::stod(it->second);
  };
  const double resolution = get("resolution", 0.1);
  const double max_range = get("max-range", 30.0);
  const long max_frames = static_cast<long>(get("max-frames", 0));

  std::ifstream in(input, std::ios::binary);
  char header[12];
  if (!in.read(header, 12) || std::memcmp(header, "R3VF", 4) != 0) {
    std::cerr << "error: " << input << " is not a frame file\n";
    return 2;
  }
  FILE* csv = nullptr;
  if (opts.count("csv")) {
    csv = std::fopen(opts["csv"].c_str(), "w");
    std::fprintf(csv, "frame,stamp_ns,points,time_ms\n");
  }

  octomap::OcTree tree(resolution);
  Frame frame;
  long frames = 0;
  double total = 0;
  const long rss_start = statusKb("VmRSS");
  while ((max_frames == 0 || frames < max_frames) && readFrame(in, frame)) {
    octomap::Pointcloud cloud;
    const size_t count = frame.points.size() / 4;
    cloud.reserve(count);
    for (size_t i = 0; i < count; ++i) {
      const float* p = &frame.points[i * 4];
      if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2])) {
        cloud.push_back(p[0], p[1], p[2]);
      }
    }
    const octomap::point3d origin(frame.sensor[0], frame.sensor[1], frame.sensor[2]);
    const auto start = Clock::now();
    tree.insertPointCloud(cloud, origin, max_range);
    const double time = ms(Clock::now() - start);
    total += time;
    if (csv) {
      std::fprintf(csv, "%ld,%llu,%zu,%.4f\n", frames,
                   static_cast<unsigned long long>(frame.stamp_ns), cloud.size(), time);
    }
    ++frames;
  }
  if (csv) {
    std::fclose(csv);
  }

  // Occupied leaves, pruned ones split back into voxels of `resolution`.
  std::vector<float> centers;
  for (auto it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
    if (!tree.isNodeOccupied(*it)) {
      continue;
    }
    const double size = it.getSize();
    const int n = static_cast<int>(std::lround(size / resolution));
    const octomap::point3d c = it.getCoordinate();
    for (int x = 0; x < n; ++x) {
      for (int y = 0; y < n; ++y) {
        for (int z = 0; z < n; ++z) {
          centers.push_back(static_cast<float>(c.x() - size / 2 + (x + 0.5) * resolution));
          centers.push_back(static_cast<float>(c.y() - size / 2 + (y + 0.5) * resolution));
          centers.push_back(static_cast<float>(c.z() - size / 2 + (z + 0.5) * resolution));
        }
      }
    }
  }
  if (opts.count("dump")) {
    std::ofstream out(opts["dump"], std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\ncomment octomap occupied voxel centers, "
           "ROS axes, resolution " << resolution << "\nelement vertex " << centers.size() / 3
        << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    out.write(reinterpret_cast<const char*>(centers.data()),
              static_cast<std::streamsize>(centers.size() * sizeof(float)));
  }
  if (opts.count("summary")) {
    std::ofstream out(opts["summary"]);
    out << "{\"tag\": \"" << opts["tag"] << "\", \"impl\": \"octomap\", \"input\": \"" << input
        << "\", \"resolution\": " << resolution << ", \"max_range\": " << max_range
        << ", \"status\": \"ok\", \"frames\": " << frames << ", \"total_ms\": " << total
        << ", \"built_end\": " << centers.size() / 3 << ", \"leaf_nodes\": "
        << tree.getNumLeafNodes() << ", \"tree_bytes\": " << tree.memoryUsage()
        << ", \"rss_start_kb\": " << rss_start << ", \"rss_end_kb\": " << statusKb("VmRSS")
        << ", \"rss_hwm_kb\": " << statusKb("VmHWM") << "}\n";
  }
  return 0;
}
