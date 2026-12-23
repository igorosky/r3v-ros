#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bitset>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64.hpp"

#include "r3v_ros/voxel_map.hpp"
#include "r3v_ros/voxel_stream.hpp"
#include "r3v_ros/voxelizer_node.hpp"

// The voxelizer node's recording stream: the whole map at full resolution,
// always zstd, with its own sequence, published only while someone follows it
// and at most `voxel_stream.recording_rate` times a second with blocks. Runs
// the single_threaded backend on point clouds published here, no GPU needed.

namespace r3v_ros {
namespace {

using msg::FullSyncRequest;
using msg::VoxelMapUpdate;
using Clock = std::chrono::steady_clock;

constexpr char kCloudTopic[] = "/test_recording_stream/cloud";
constexpr char kFullTopic[] = "/test_recording_stream/voxels";
constexpr char kRecordingTopic[] = "/test_recording_stream/voxels_recording";
constexpr char kRecordingRequestTopic[] = "/r3v_voxelizer/recording/request_full_sync";
constexpr char kFullRequestTopic[] = "/r3v_voxelizer/request_full_sync";
constexpr double kStreamRate = 15.0;

using Point = std::array<float, 3>;

// Whether `a` and `b` hold the same voxels (VoxelMap::groups() has no order).
bool sameMap(std::vector<WireGroup> a, std::vector<WireGroup> b) {
  const auto by_key = [](const WireGroup& l, const WireGroup& r) {
      return std::tie(l.key.x, l.key.y, l.key.z) < std::tie(r.key.x, r.key.y, r.key.z);
    };
  std::sort(a.begin(), a.end(), by_key);
  std::sort(b.begin(), b.end(), by_key);
  return a.size() == b.size() &&
         std::equal(
    a.begin(), a.end(), b.begin(), [](const WireGroup& l, const WireGroup& r) {
      return l.key.x == r.key.x && l.key.y == r.key.y && l.key.z == r.key.z &&
      std::memcmp(l.pages, r.pages, sizeof(l.pages)) == 0;
    });
}

// A point cloud of `points`, in the fixed frame.
sensor_msgs::msg::PointCloud2 cloudOf(const std::vector<Point>& points) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  for (const char* name : { "x", "y", "z" }) {
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.offset = static_cast<uint32_t>(cloud.fields.size() * sizeof(float));
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.point_step = 3 * sizeof(float);
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(points.size());
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.data.resize(points.size() * cloud.point_step);
  std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
  return cloud;
}

// A wall of points at x = `x` m, y in [-10, 10] m and z in [-5, 5] m, seen
// from the origin.
sensor_msgs::msg::PointCloud2 wall(float x) {
  std::vector<Point> points;
  for (int y = -10; y <= 10; ++y) {
    for (int z = -5; z <= 5; ++z) {
      points.push_back({ x + 0.5f, static_cast<float>(y) + 0.5f, static_cast<float>(z) + 0.5f });
    }
  }
  return cloudOf(points);
}

// One stream as a recorder follows it: every message it got, and the map they
// make.
class Follower
{
public:
  struct Message {
    uint64_t session;
    uint64_t sequence;
    uint8_t kind;
    uint8_t compression;
    double resolution;
    size_t decoded_bytes;
    std::vector<WireBlock> blocks;  // DELTA only
    std::vector<WireGroup> groups;  // FULL only
  };

  Follower(rclcpp::Node& node, const std::string& topic) {
    sub_ = node.create_subscription<VoxelMapUpdate>(
      topic, rclcpp::QoS(100).reliable(),
      [this](VoxelMapUpdate::ConstSharedPtr msg) { onMessage(*msg); });
  }

  std::vector<Message> messages() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return messages_;
  }

  std::vector<WireGroup> groups() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return map_.groups();
  }

  bool synced() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return synced_;
  }

  size_t count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return messages_.size();
  }

  // DELTA messages with blocks.
  std::vector<Message> blockDeltas() const {
    std::vector<Message> deltas;
    for (const Message& message : messages()) {
      if (message.kind == VoxelMapUpdate::DELTA && !message.blocks.empty()) {
        deltas.push_back(message);
      }
    }
    return deltas;
  }

  std::vector<Message> fulls() const {
    std::vector<Message> fulls;
    for (const Message& message : messages()) {
      if (message.kind == VoxelMapUpdate::FULL) {
        fulls.push_back(message);
      }
    }
    return fulls;
  }

private:
  void onMessage(const VoxelMapUpdate& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    Message message{ msg.session, msg.sequence, msg.kind, msg.compression, msg.resolution,
      decodedSize(msg), { }, { } };
    if (msg.kind == VoxelMapUpdate::FULL) {
      message.groups = decodePayload<WireGroup>(msg);
      map_.replace(message.groups);
      synced_ = true;
    } else {
      message.blocks = decodePayload<WireBlock>(msg);
      if (synced_) {
        map_.apply(message.blocks);
      }
    }
    messages_.push_back(std::move(message));
  }

  mutable std::mutex mutex_;
  std::vector<Message> messages_;
  VoxelMap map_;
  bool synced_ = false;
  rclcpp::Subscription<VoxelMapUpdate>::SharedPtr sub_;
};

class RecordingStreamTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  // A voxelizer at 1 m on clouds from kCloudTopic, with this test's stream
  // topics, plus `overrides`. One hit makes a voxel.
  void start(const std::vector<rclcpp::Parameter>& changes = { }) {
    // The later of two overrides of a parameter wins: `changes` come last.
    std::vector<rclcpp::Parameter> overrides;
    overrides.emplace_back("voxelizer.backend", "single_threaded");
    overrides.emplace_back("voxelizer.resolution", 1.0);
    overrides.emplace_back("voxel_stream.topic", kFullTopic);
    overrides.emplace_back("voxel_stream.downsampled_topic", "/test_recording_stream/downsampled");
    overrides.emplace_back("voxel_stream.throttled_topic", "/test_recording_stream/throttled");
    overrides.emplace_back("voxel_stream.recording_topic", kRecordingTopic);
    overrides.emplace_back("voxel_stream.rate", kStreamRate);
    overrides.emplace_back("point_clouds.names", std::vector<std::string>{ "test" });
    overrides.emplace_back("point_clouds.test.topic", kCloudTopic);
    overrides.emplace_back("point_clouds.test.qos", "reliable");
    overrides.emplace_back("point_clouds.test.max_range", 100.0);
    overrides.insert(overrides.end(), changes.begin(), changes.end());
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    voxelizer_ = std::make_shared<VoxelizerNode>(options);
    client_ = std::make_shared<rclcpp::Node>("test_recording_stream_client");
    cloud_pub_ =
      client_->create_publisher<sensor_msgs::msg::PointCloud2>(kCloudTopic, rclcpp::QoS(10));
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(voxelizer_);
    executor_->add_node(client_);
    spinner_ = std::thread([this]() { executor_->spin(); });
    EXPECT_TRUE(
      waitFor(
        [&]() { return cloud_pub_->get_subscription_count() > 0; }, std::chrono::seconds(10)));
  }

  void TearDown() override {
    if (executor_) {
      executor_->cancel();
    }
    if (spinner_.joinable()) {
      spinner_.join();
    }
  }

  // Waits up to `timeout` for `done`.
  static bool waitFor(const std::function<bool()>& done, std::chrono::duration<double> timeout) {
    const auto deadline = Clock::now() + timeout;
    while (!done()) {
      if (Clock::now() > deadline) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
  }

  static void sleepTicks(double ticks) {
    std::this_thread::sleep_for(std::chrono::duration<double>(ticks / kStreamRate));
  }

  // Publishes walls at `count` places, `period` apart.
  void publishWalls(int count, std::chrono::milliseconds period) {
    for (int i = 0; i < count; ++i) {
      cloud_pub_->publish(wall(10.0f + 4.0f * static_cast<float>(i)));
      std::this_thread::sleep_for(period);
    }
  }

  // Publisher of `topic` of the voxelizer, once the voxelizer listens.
  template<typename T>
  typename rclcpp::Publisher<T>::SharedPtr publisherFor(const std::string& topic) {
    auto pub = client_->create_publisher<T>(topic, rclcpp::QoS(10));
    EXPECT_TRUE(
      waitFor([&]() { return pub->get_subscription_count() > 0; }, std::chrono::seconds(10)));
    return pub;
  }

  std::shared_ptr<VoxelizerNode> voxelizer_;
  std::shared_ptr<rclcpp::Node> client_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spinner_;
};

TEST_F(RecordingStreamTest, PublishesNothingWithoutSubscribers) {
  start();
  publishWalls(5, std::chrono::milliseconds(50));
  sleepTicks(10);
  EXPECT_EQ(client_->count_subscribers(kRecordingTopic), 0u);
  EXPECT_EQ(voxelizer_->count_publishers(kRecordingTopic), 1u);

  // The map built meanwhile comes as a FULL message, not as a stale DELTA.
  Follower late(*client_, kRecordingTopic);
  ASSERT_TRUE(waitFor([&]() { return late.synced(); }, std::chrono::seconds(10)));
  const std::vector<Follower::Message> messages = late.messages();
  ASSERT_FALSE(messages.empty());
  EXPECT_EQ(messages.front().kind, VoxelMapUpdate::FULL);
  EXPECT_FALSE(messages.front().groups.empty());
}

TEST_F(RecordingStreamTest, FirstSubscriberGetsFullThenDeltas) {
  start();
  Follower recording(*client_, kRecordingTopic);
  ASSERT_TRUE(waitFor([&]() { return recording.synced(); }, std::chrono::seconds(10)));
  publishWalls(2, std::chrono::milliseconds(100));
  ASSERT_TRUE(waitFor([&]() { return recording.count() >= 2; }, std::chrono::seconds(10)));
  const std::vector<Follower::Message> messages = recording.messages();
  EXPECT_EQ(messages[0].kind, VoxelMapUpdate::FULL);
  EXPECT_EQ(messages[0].sequence, 0u);
  EXPECT_EQ(messages[0].compression, VoxelMapUpdate::COMPRESSION_ZSTD);
  EXPECT_EQ(messages[1].kind, VoxelMapUpdate::DELTA);
  EXPECT_EQ(messages[1].sequence, 1u);
  EXPECT_EQ(messages[1].session, messages[0].session);
}

TEST_F(RecordingStreamTest, FullHoldsTheWholeMapAtFullResolution) {
  start({ rclcpp::Parameter("voxelizer.resolution", 0.02) });
  Follower full(*client_, kFullTopic);
  Follower recording(*client_, kRecordingTopic);
  ASSERT_TRUE(
    waitFor([&]() { return full.synced() && recording.synced(); }, std::chrono::seconds(10)));
  publishWalls(3, std::chrono::milliseconds(100));
  ASSERT_TRUE(
    waitFor(
      [&]() {
        return !recording.groups().empty() && sameMap(full.groups(), recording.groups());
      }, std::chrono::seconds(10)));

  // Both streams send the map again on request.
  const auto full_last = full.messages().back();
  const auto recording_last = recording.messages().back();
  auto full_request = publisherFor<FullSyncRequest>(kFullRequestTopic);
  auto recording_request = publisherFor<FullSyncRequest>(kRecordingRequestTopic);
  FullSyncRequest request;
  request.session = full_last.session;
  request.since = full_last.sequence + 1;
  full_request->publish(request);
  request.since = recording_last.sequence + 1;
  recording_request->publish(request);
  ASSERT_TRUE(
    waitFor(
      [&]() { return full.fulls().size() >= 2 && recording.fulls().size() >= 2; },
      std::chrono::seconds(5)));
  const Follower::Message full_full = full.fulls().back();
  const Follower::Message recording_full = recording.fulls().back();
  EXPECT_FALSE(recording_full.groups.empty());
  EXPECT_TRUE(sameMap(full_full.groups, recording_full.groups));
  EXPECT_DOUBLE_EQ(recording_full.resolution, 0.02);
  EXPECT_DOUBLE_EQ(full_full.resolution, 0.02);
}

TEST_F(RecordingStreamTest, HasItsOwnSequence) {
  // A message every tick, whatever the map does.
  start({ rclcpp::Parameter("voxel_stream.heartbeat_period", 0.01) });
  Follower full(*client_, kFullTopic);
  ASSERT_TRUE(
    waitFor(
      [&]() {
        const auto messages = full.messages();
        return !messages.empty() && messages.back().sequence >= 50;
      }, std::chrono::seconds(20)));

  Follower recording(*client_, kRecordingTopic);
  ASSERT_TRUE(waitFor([&]() { return recording.synced(); }, std::chrono::seconds(10)));
  const std::vector<Follower::Message> messages = recording.messages();
  ASSERT_FALSE(messages.empty());
  EXPECT_EQ(messages.front().sequence, 0u);
  EXPECT_EQ(messages.front().kind, VoxelMapUpdate::FULL);
  EXPECT_EQ(messages.front().session, full.messages().front().session);
}

TEST_F(RecordingStreamTest, StaysZstdWhenFullStreamIsUncompressed) {
  start({ rclcpp::Parameter("voxel_stream.compression", "none") });
  Follower full(*client_, kFullTopic);
  Follower recording(*client_, kRecordingTopic);
  ASSERT_TRUE(
    waitFor([&]() { return full.synced() && recording.synced(); }, std::chrono::seconds(10)));
  EXPECT_EQ(full.messages().front().compression, VoxelMapUpdate::COMPRESSION_NONE);
  EXPECT_EQ(recording.messages().front().compression, VoxelMapUpdate::COMPRESSION_ZSTD);
}

TEST_F(RecordingStreamTest, RequestTopicAnswersWithFull) {
  start();
  Follower recording(*client_, kRecordingTopic);
  ASSERT_TRUE(waitFor([&]() { return recording.synced(); }, std::chrono::seconds(10)));
  auto request_pub = publisherFor<FullSyncRequest>(kRecordingRequestTopic);
  // Some messages, so that the last FULL is not the last message.
  ASSERT_TRUE(waitFor([&]() { return recording.count() >= 3; }, std::chrono::seconds(10)));
  const uint64_t session = recording.messages().front().session;
  const uint64_t last_full = recording.fulls().back().sequence;
  const size_t fulls = recording.fulls().size();

  // A FULL message from `since` on is on its way already.
  FullSyncRequest request;
  request.session = session;
  request.since = last_full;
  request_pub->publish(request);
  // Another session (of an earlier run) is not for this one to answer.
  request.session = session + 1;
  request.since = last_full + 1;
  request_pub->publish(request);
  sleepTicks(6);
  EXPECT_EQ(recording.fulls().size(), fulls);

  request.session = session;
  request_pub->publish(request);
  // The request is applied at the next tick and answered by it.
  EXPECT_TRUE(
    waitFor([&]() { return recording.fulls().size() == fulls + 1; }, std::chrono::seconds(2)));
  const std::vector<Follower::Message> after = recording.fulls();
  ASSERT_EQ(after.size(), fulls + 1);
  EXPECT_GE(after.back().sequence, request.since);
}

TEST_F(RecordingStreamTest, RateCapGathersBlocks) {
  start({ rclcpp::Parameter("voxel_stream.recording_rate", 2.0) });
  Follower recording(*client_, kRecordingTopic);
  Follower full(*client_, kFullTopic);
  ASSERT_TRUE(
    waitFor([&]() { return recording.synced() && full.synced(); }, std::chrono::seconds(10)));
  // Past the heartbeat after the FULL message, so that the first block message
  // is not held back by it.
  std::this_thread::sleep_for(std::chrono::milliseconds(1200));

  // Five points in the one block of 4x4x2 voxels (renderer axes: x, z, -y) at
  // x 12 to 16 m, y -2 to 0 m and z 0 to 4 m: each changes its mask.
  const std::vector<Point> points = {
    { 12.5f, -0.5f, 0.5f }, { 12.5f, -0.5f, 1.5f }, { 12.5f, -0.5f, 2.5f },
    { 12.5f, -0.5f, 3.5f }, { 13.5f, -1.5f, 1.5f } };
  const size_t before = recording.messages().size();
  const auto begin = Clock::now();
  for (const Point& point : points) {
    cloud_pub_->publish(cloudOf({ point }));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  std::this_thread::sleep_for(
    std::chrono::milliseconds(1000) - std::chrono::duration_cast<std::chrono::milliseconds>(
      Clock::now() - begin));
  const std::vector<Follower::Message> all = recording.messages();
  std::vector<Follower::Message> deltas;
  for (size_t i = before; i < all.size(); ++i) {
    if (all[i].kind == VoxelMapUpdate::DELTA && !all[i].blocks.empty()) {
      deltas.push_back(all[i]);
    }
  }
  // Without the cap every cloud would make its own message.
  ASSERT_GE(deltas.size(), 1u);
  EXPECT_LE(deltas.size(), 3u);
  EXPECT_LT(deltas.size(), points.size());
  std::set<std::tuple<int32_t, int32_t, int32_t>> keys;
  for (const Follower::Message& delta : deltas) {
    // The block once per message, with the whole of what changed.
    EXPECT_EQ(delta.blocks.size(), 1u);
    keys.insert({ delta.blocks[0].x, delta.blocks[0].y, delta.blocks[0].z });
  }
  EXPECT_EQ(keys.size(), 1u);
  // The last mask won: all five voxels, and what /r3v/voxels ends with.
  EXPECT_EQ(std::bitset<32>(deltas.back().blocks[0].mask).count(), points.size());
  EXPECT_TRUE(
    waitFor(
      [&]() { return sameMap(full.groups(), recording.groups()); }, std::chrono::seconds(2)));
}

TEST_F(RecordingStreamTest, ClearAndResolutionChangeSendFull) {
  start();
  Follower recording(*client_, kRecordingTopic);
  ASSERT_TRUE(waitFor([&]() { return recording.synced(); }, std::chrono::seconds(10)));
  publishWalls(2, std::chrono::milliseconds(100));
  ASSERT_TRUE(waitFor([&]() { return !recording.groups().empty(); }, std::chrono::seconds(5)));
  auto clear_pub = publisherFor<std_msgs::msg::Empty>("/r3v_voxelizer/clear_voxels");
  auto resolution_pub = publisherFor<std_msgs::msg::Float64>("/r3v_voxelizer/set_resolution");

  clear_pub->publish(std_msgs::msg::Empty());
  ASSERT_TRUE(waitFor([&]() { return recording.fulls().size() >= 2; }, std::chrono::seconds(5)));
  Follower::Message cleared = recording.fulls().back();
  EXPECT_EQ(cleared.decoded_bytes, 0u);
  EXPECT_TRUE(cleared.groups.empty());
  EXPECT_DOUBLE_EQ(cleared.resolution, 1.0);

  std_msgs::msg::Float64 resolution;
  resolution.data = 0.04;
  resolution_pub->publish(resolution);
  ASSERT_TRUE(waitFor([&]() { return recording.fulls().size() >= 3; }, std::chrono::seconds(5)));
  const Follower::Message finer = recording.fulls().back();
  EXPECT_DOUBLE_EQ(finer.resolution, 0.04);
  EXPECT_EQ(finer.decoded_bytes, 0u);

  // One sequence all along.
  const std::vector<Follower::Message> messages = recording.messages();
  for (size_t i = 0; i < messages.size(); ++i) {
    EXPECT_EQ(messages[i].sequence, i) << "message " << i;
  }
}

TEST_F(RecordingStreamTest, EmptyTopicParameterTurnsItOff) {
  start({ rclcpp::Parameter("voxel_stream.recording_topic", "") });
  Follower recording(*client_, kRecordingTopic);
  Follower full(*client_, kFullTopic);
  ASSERT_TRUE(waitFor([&]() { return full.synced(); }, std::chrono::seconds(10)));
  publishWalls(3, std::chrono::milliseconds(100));
  sleepTicks(10);

  // No publisher on any topic of this test's stream, nor a request topic.
  EXPECT_TRUE(client_->get_publishers_info_by_topic(kRecordingTopic).empty());
  EXPECT_EQ(client_->count_publishers(kRecordingTopic), 0u);
  EXPECT_EQ(client_->count_subscribers(kRecordingRequestTopic), 0u);
  EXPECT_EQ(recording.count(), 0u);
  // The others go on.
  EXPECT_EQ(client_->count_publishers(kFullTopic), 1u);
  EXPECT_EQ(client_->count_subscribers("/r3v_voxelizer/throttled/request_full_sync"), 1u);
  EXPECT_FALSE(full.groups().empty());
  EXPECT_EQ(full.messages().front().kind, VoxelMapUpdate::FULL);
}

TEST(RecordingStreamParameters, RejectsBadValues) {
  const auto options = [](std::vector<rclcpp::Parameter> overrides) {
      overrides.emplace_back("voxelizer.backend", "single_threaded");
      rclcpp::NodeOptions node_options;
      node_options.parameter_overrides(overrides);
      return node_options;
    };
  rclcpp::init(0, nullptr);
  const auto message_of = [&](std::vector<rclcpp::Parameter> overrides) {
      try {
        VoxelizerNode node(options(std::move(overrides)));
      } catch (const std::exception& e) {
        return std::string(e.what());
      }
      return std::string();
    };
  const std::string topics_message =
    "voxel_stream.recording_topic must differ from the other stream topics";
  for (const char* topic : { "/r3v/voxels", "/r3v/voxels_downsampled",
      "/r3v/voxels_downsampled_throttled" }) {
    EXPECT_NE(
      message_of({ rclcpp::Parameter("voxel_stream.recording_topic", topic) }).find(topics_message),
      std::string::npos) << topic;
  }
  // Other topics moved: the recording stream may not take their place.
  EXPECT_NE(
    message_of(
      { rclcpp::Parameter("voxel_stream.topic", "/test_recording_stream/own"),
        rclcpp::Parameter("voxel_stream.recording_topic", "/test_recording_stream/own") }).find(
      topics_message), std::string::npos);
  for (const double rate : { 0.0, -1.0 }) {
    EXPECT_NE(
      message_of({ rclcpp::Parameter("voxel_stream.recording_rate", rate) }).find(
        "voxel_stream.recording_rate must be positive"), std::string::npos) << rate;
  }
  EXPECT_NE(
    message_of({ rclcpp::Parameter("voxel_stream.recording_compression_level", 1000000) }).find(
      "voxel_stream.recording_compression_level is out of the range zstd takes"),
    std::string::npos);

  EXPECT_EQ(message_of({ }), "");
  EXPECT_EQ(message_of({ rclcpp::Parameter("voxel_stream.recording_topic", "") }), "");
  rclcpp::shutdown();
}

}  // namespace
}  // namespace r3v_ros
