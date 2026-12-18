// SPDX-License-Identifier: Apache-2.0
//
// turkey_node — the ROS 2 front door of Turkey SLAM (M9).
//
// TUTORIAL NOTE — why the core library is not a ROS node itself
// --------------------------------------------------------------
// Everything algorithmic lives in turkey_core, which knows nothing about ROS. This node is a
// thin adapter: it converts ROS messages into plain C++ types (conversions.hpp), calls
// turkey::SlamSystem, and converts the results back. The same SLAM code runs in unit tests, in
// the offline dataset runner (run_vio) and here, so "a bag replay gives exactly run_vio's
// trajectory" is a test (tools/ros_replay_check.py), not a hope.
//
// Threads, and why
// ----------------
//   * ROS callbacks only ENQUEUE (stereo pairs, IMU samples, masks, laser metadata); they never
//     block the executor on SLAM work.
//   * ONE worker thread owns the SlamSystem and processes frames strictly in time order. Before
//     each frame it delivers the IMU samples up to the frame time + 20 ms, exactly as run_vio
//     does, so the estimator sees the same inputs live, in replay and offline. Service requests
//     (save / load / reset) run as commands inside this thread, between frames.
//   * IMU-RATE ODOMETRY: Nav2's controllers want the pose at the IMU rate with low latency, not at
//     the frame rate after processing. After every frame the worker stores a snapshot of the
//     latest keyframe state and bias; the IMU callback integrates the samples since then (GTSAM
//     preintegration, as VisualInertialOdometry::predict does) and publishes /odom and TF
//     odom → base_link immediately. (`odom_source: frame` publishes at the frame rate instead,
//     which suits bag replays that run slower than real time.)
//
// Frames (REP-105): map → odom → base_link. Turkey's "body" is the IMU frame; base_link → IMU
// comes from TF (the robot's URDF, or a static transform for the camera mount) and is looked up
// once at start-up.

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sstream>
#include <string>
#include <thread>
#include <visualization_msgs/msg/marker_array.hpp>

#include "rclcpp/rclcpp.hpp"
#include "rosbag2_interfaces/srv/resume.hpp"
#include "turkey/common/logging.hpp"
#include "turkey/config.hpp"
#include "turkey/estimator/keyframe_covariance.hpp"
#include "turkey/imu/imu.hpp"
#include "turkey/io/trajectory_io.hpp"
#include "turkey/slam_system.hpp"
#include "turkey/version.hpp"
#include "turkey_interfaces/msg/status.hpp"
#include "turkey_interfaces/srv/load_map.hpp"
#include "turkey_interfaces/srv/reset_map.hpp"
#include "turkey_interfaces/srv/save_map.hpp"
#include "turkey_ros/conversions.hpp"
#include "turkey_ros/profile.hpp"

#ifdef TURKEY_WITH_ORBBEC
#include <nlohmann/json.hpp>
#include <orbbec_camera_msgs/msg/metadata.hpp>
#endif

namespace turkey_ros {

namespace fs = std::filesystem;
using sensor_msgs::msg::Image;
using SteadyClock = std::chrono::steady_clock;

class TurkeyNode : public rclcpp::Node {
 public:
  explicit TurkeyNode(const rclcpp::NodeOptions& options) : rclcpp::Node("turkey", options) {
    installLogSink();
    readParameters();
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    createPublishers();
    createServices();
    createSubscriptions();
    worker_ = std::thread([this] { workerLoop(); });
    if (covariance_period_s_ > 0) cov_thread_ = std::thread([this] { covarianceLoop(); });
    // Map topics are built on their own thread: a voxel snapshot waits for the voxel lock, which
    // the loop closer holds while it integrates or rebuilds (up to ~0.3 s on a laptop). On the
    // worker that stalled tracking and dropped frames (docs/ros.md §4).
    map_thread_ = std::thread([this] { mapLoop(); });
    // Replays: the player starts paused and is resumed only once this node sees it publishing
    // every input (checkStart). Neither side sends data into an undiscovered graph, and a
    // replay that gets no input fails with a message instead of waiting forever.
    if (!start_player_service_.empty()) {
      resume_client_ = create_client<rosbag2_interfaces::srv::Resume>(start_player_service_);
    }
    created_at_ = SteadyClock::now();
    if (resume_client_ || exit_after_idle_s_ > 0) {
      start_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this] { checkStart(); });
    }
    // Two publishers on an input topic corrupt a run (see MonotonicStamps): say so loudly.
    publisher_timer_ =
        create_wall_timer(std::chrono::seconds(2), [this] { checkInputPublishers(); });
    if (exit_after_idle_s_ > 0) {
      idle_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this] { checkIdle(); });
    }
    RCLCPP_INFO(get_logger(), "Turkey SLAM %s: config %s, calibration from %s%s", TURKEY_VERSION,
                config_file_.empty() ? "<defaults>" : config_file_.c_str(), calibration_.c_str(),
                deterministic_ ? ", deterministic (replay) mode" : "");
  }

  ~TurkeyNode() override {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stop_ = true;
    }
    queue_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    {
      std::lock_guard<std::mutex> lock(cov_mutex_);
      cov_stop_ = true;
    }
    cov_cv_.notify_all();
    if (cov_thread_.joinable()) cov_thread_.join();
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      map_stop_ = true;
    }
    map_cv_.notify_all();
    if (map_thread_.joinable()) map_thread_.join();
    turkey::setLogSink({});
  }

 private:
  // ------------------------------------------------------------------------------------------
  // Parameters
  // ------------------------------------------------------------------------------------------
  void readParameters() {
    config_file_ = declare_parameter<std::string>("config_file", "");
    calibration_ = declare_parameter<std::string>("calibration", "yaml");  // or "camera_info"
    left_topic_ = declare_parameter<std::string>("left_image", "/camera/left_ir/image_raw");
    right_topic_ = declare_parameter<std::string>("right_image", "/camera/right_ir/image_raw");
    left_info_topic_ = declare_parameter<std::string>("left_info", "/camera/left_ir/camera_info");
    right_info_topic_ =
        declare_parameter<std::string>("right_info", "/camera/right_ir/camera_info");
    imu_topic_ = declare_parameter<std::string>("imu", "/camera/gyro_accel/sample");
    mask_topic_ = declare_parameter<std::string>("mask", "");
    metadata_topic_ = declare_parameter<std::string>("laser_metadata", "");
    laser_key_ = declare_parameter<std::string>("laser_metadata_key", "frame_laser_power");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    odom_source_ = declare_parameter<std::string>("odom_source", "imu");  // or "frame"
    reliable_ = declare_parameter<bool>("reliable_input", true);
    transient_local_ = declare_parameter<bool>("transient_local_input", false);
    deterministic_ = declare_parameter<bool>("deterministic", false);
    max_queue_ = static_cast<int>(declare_parameter<int>("max_queue_frames", 10));
    imu_wait_s_ = declare_parameter<double>("imu_wait_s", -1.0);  // < 0: 0.02 replay, 0 live
    map_period_s_ = declare_parameter<double>("map_period_s", 2.0);
    load_map_ = declare_parameter<std::string>("load_map", "");
    localization_only_ = declare_parameter<bool>("localization_only", false);
    default_map_ = declare_parameter<std::string>("map_save_path", "/data/maps/turkey_map.yml.gz");
    save_map_on_exit_ = declare_parameter<bool>("save_map_on_exit", false);
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    exit_after_idle_s_ = declare_parameter<double>("exit_after_idle_s", 0.0);
    start_player_service_ = declare_parameter<std::string>("start_player_service", "");
    start_timeout_s_ = declare_parameter<double>("start_timeout_s", 30.0);
    covariance_period_s_ = declare_parameter<double>("covariance_period_s", 0.5);
    if (calibration_ != "yaml" && calibration_ != "camera_info") {
      throw std::invalid_argument("calibration must be 'yaml' or 'camera_info'");
    }
    if (odom_source_ != "imu" && odom_source_ != "frame") {
      throw std::invalid_argument("odom_source must be 'imu' or 'frame'");
    }
    try {
      config_ = config_file_.empty() ? turkey::Config{} : turkey::loadConfig(config_file_);
    } catch (const std::exception& e) {
      RCLCPP_FATAL(get_logger(), "%s", e.what());
      throw;
    }
    // Deterministic (replay): loop closure inline, as run_vio does, and no frame is ever dropped.
    // Live: loop closure in its own thread, so the odometry never waits for it.
    config_.loop_closure.synchronous = deterministic_;
    if (deterministic_) max_queue_ = 0;
    if (imu_wait_s_ < 0.0) imu_wait_s_ = deterministic_ ? 0.02 : 0.0;
    if (!load_map_.empty()) config_.mapping.map_path = load_map_;
    if (localization_only_) config_.mapping.localization_only = true;
    gyro_variance_ =
        config_.imu.gyro_noise_density * config_.imu.gyro_noise_density * config_.imu.rate_hz;
  }

  // ------------------------------------------------------------------------------------------
  // ROS interfaces
  // ------------------------------------------------------------------------------------------
  /// `may_be_transient`: false for topics not in config/replay_qos.yaml (a transient_local reader
  /// would not match their recorded, volatile, publisher).
  rclcpp::QoS inputQos(std::size_t depth, bool may_be_transient = true) const {
    // Replays and tests: reliable, so no message is lost. A live driver may publish best-effort:
    // set reliable_input:=false (a best-effort subscriber accepts both).
    // Replays add transient_local: the player keeps what it already sent for a late-matched reader
    // (config/replay_qos.yaml). Not live: a transient_local reader cannot match a volatile driver.
    if (!reliable_) return rclcpp::QoS(depth).best_effort();
    return transient_local_ && may_be_transient ? rclcpp::QoS(depth).reliable().transient_local()
                                                : rclcpp::QoS(depth).reliable();
  }

  void createPublishers() {
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("~/path", 1);
    landmarks_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/landmarks", 1);
    voxels_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/voxels", 1);
    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/map_points", 1);
    changes_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/changes", 10);
    graph_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/pose_graph", 1);
    status_pub_ = create_publisher<turkey_interfaces::msg::Status>("~/status", 10);
    // Nav2's map_server convention: latched, so a costmap started later still gets the map.
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).reliable().transient_local());
  }

  void createSubscriptions() {
    using Policy = message_filters::sync_policies::ApproximateTime<Image, Image>;
    left_sub_.subscribe(this, left_topic_, inputQos(100).get_rmw_qos_profile());
    right_sub_.subscribe(this, right_topic_, inputQos(100).get_rmw_qos_profile());
    sync_ =
        std::make_unique<message_filters::Synchronizer<Policy>>(Policy(30), left_sub_, right_sub_);
    sync_->registerCallback(&TurkeyNode::onStereo, this);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, inputQos(5000), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(m); });
    if (!mask_topic_.empty()) {
      mask_sub_ = create_subscription<Image>(mask_topic_, inputQos(50, false),
                                             [this](Image::ConstSharedPtr m) {
                                               cv::Mat mask = toMono8(*m);
                                               std::lock_guard<std::mutex> lock(queue_mutex_);
                                               masks_[stampNs(m->header.stamp)] = mask;
                                               while (masks_.size() > 100)
                                                 masks_.erase(masks_.begin());
                                             });
    }
    if (calibration_ == "camera_info") {
      auto info = [this](bool left) {
        return [this, left](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(queue_mutex_);
          (left ? left_info_ : right_info_) = m;
        };
      };
      left_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(left_info_topic_,
                                                                         inputQos(5), info(true));
      right_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(right_info_topic_,
                                                                          inputQos(5), info(false));
    }
    if (!metadata_topic_.empty()) {
#ifdef TURKEY_WITH_ORBBEC
      metadata_sub_ = create_subscription<orbbec_camera_msgs::msg::Metadata>(
          metadata_topic_, inputQos(100),
          [this](orbbec_camera_msgs::msg::Metadata::ConstSharedPtr m) { onMetadata(*m); });
#else
      RCLCPP_WARN(get_logger(), "built without orbbec_camera_msgs: laser_metadata is ignored");
      metadata_topic_.clear();
#endif
    }
  }

  void createServices() {
    using turkey_interfaces::srv::LoadMap;
    using turkey_interfaces::srv::ResetMap;
    using turkey_interfaces::srv::SaveMap;
    save_srv_ = create_service<SaveMap>("~/save_map", [this](const SaveMap::Request::SharedPtr req,
                                                             SaveMap::Response::SharedPtr res) {
      const std::string path = req->path.empty() ? default_map_ : req->path;
      runInWorker(
          [this, path, res] {
            if (!slam_) throw std::runtime_error("SLAM has not started yet");
            if (const auto dir = fs::path(path).parent_path(); !dir.empty()) {
              fs::create_directories(dir);
            }
            slam_->saveMap(path, "ros");
            res->saved_path = fs::absolute(path).string();
          },
          res->success, res->message);
    });
    load_srv_ = create_service<LoadMap>("~/load_map", [this](const LoadMap::Request::SharedPtr req,
                                                             LoadMap::Response::SharedPtr res) {
      // Loading starts a NEW session in the saved map: map → odom is published again only
      // after the robot relocalizes in it.
      runInWorker(
          [this, req] {
            if (!fs::exists(req->path)) throw std::runtime_error("no such file: " + req->path);
            config_.mapping.map_path = req->path;
            if (slam_) rebuildSystem();
          },
          res->success, res->message);
    });
    reset_srv_ = create_service<ResetMap>("~/reset", [this](const ResetMap::Request::SharedPtr req,
                                                            ResetMap::Response::SharedPtr res) {
      runInWorker(
          [this, req] {
            if (req->keep_map && slam_ && config_.mapping.localization_only &&
                !config_.mapping.map_path.empty()) {
              // Localization only: the map is frozen; the new session relocalizes in it again.
            } else if (req->keep_map && slam_) {
              // Keep the map: save it and start a new session in it (relocalization
              // re-attaches the new odometry to the map).
              const auto path = (fs::temp_directory_path() / "turkey_reset.yml.gz").string();
              slam_->saveMap(path, "before reset");
              config_.mapping.map_path = path;
            } else {
              config_.mapping.map_path.clear();
            }
            if (slam_) rebuildSystem();
          },
          res->success, res->message);
    });
  }

  /// Runs `fn` inside the worker thread (between frames) and waits for it.
  void runInWorker(std::function<void()> fn, bool& success, std::string& message) {
    auto done = std::make_shared<std::promise<std::string>>();
    auto result = done->get_future();
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      commands_.push_back([fn = std::move(fn), done] {
        try {
          fn();
          done->set_value("");
        } catch (const std::exception& e) {
          done->set_value(e.what());
        }
      });
    }
    queue_cv_.notify_all();
    message = result.get();
    success = message.empty();
    if (success) message = "ok";
    RCLCPP_INFO(get_logger(), "service request: %s", message.c_str());
  }

  // ------------------------------------------------------------------------------------------
  // Callbacks: only enqueue
  // ------------------------------------------------------------------------------------------
  struct Frame {
    int64_t ns = 0;
    cv::Mat left, right;
    SteadyClock::time_point received;
  };

  void onStereo(const Image::ConstSharedPtr& left, const Image::ConstSharedPtr& right) {
    Frame f{stampNs(left->header.stamp), toMono8(*left), toMono8(*right), SteadyClock::now()};
    if (f.left.empty() || f.right.empty()) {
      RCLCPP_WARN_ONCE(get_logger(), "unsupported image encoding '%s'", left->encoding.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      last_input_ = SteadyClock::now();
      if (!frame_stamps_.accept(f.ns)) {
        // Steady clock: in a mixed replay the simulated clock itself jumps back and forth.
        RCLCPP_WARN_THROTTLE(
            get_logger(), steady_clock_, 2000,
            "stereo frame %.3f is not newer than the previous one: dropped (%ld so "
            "far). Is a second publisher on the input topics (another replay, the "
            "live driver) on ROS domain %s?",
            static_cast<double>(f.ns) * 1e-9, frame_stamps_.rejected(), rosDomain().c_str());
        return;
      }
      frames_.push_back(std::move(f));
      ++frames_received_;
      // Live: never fall further behind than max_queue_frames; drop the OLDEST frames (the
      // newest are what the robot needs). Replay (deterministic): never drop.
      while (max_queue_ > 0 && static_cast<int>(frames_.size()) > max_queue_) {
        frames_.pop_front();
        ++dropped_frames_;
      }
      last_input_ = SteadyClock::now();
    }
    queue_cv_.notify_all();
  }

  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& m) {
    turkey::ImuSample s;
    s.t = static_cast<double>(stampNs(m->header.stamp)) * 1e-9;  // = the dataset reader's ns·1e-9
    s.gyr = Eigen::Vector3d(m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z);
    s.acc = Eigen::Vector3d(m->linear_acceleration.x, m->linear_acceleration.y,
                            m->linear_acceleration.z);
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      // Duplicates / out of order (a second publisher). Checked against the last ACCEPTED
      // sample, not the queue, which the worker empties.
      if (!imu_stamps_.accept(stampNs(m->header.stamp))) return;
      if (imu_frame_.empty()) imu_frame_ = m->header.frame_id;
      imu_.push_back(s);
      ++imu_received_;
      last_input_ = SteadyClock::now();
    }
    queue_cv_.notify_all();
    if (odom_source_ == "imu") publishImuRateOdometry(s, m->header.stamp);
  }

#ifdef TURKEY_WITH_ORBBEC
  void onMetadata(const orbbec_camera_msgs::msg::Metadata& m) {
    // Interleave mode alternates laser-on / laser-off frames; the driver's per-frame metadata
    // (JSON, e.g. "frame_laser_power") says which. The projector's dots are fixed to the camera,
    // so tracking them would report zero motion: laser-on frames are skipped by the odometry.
    bool on = false;
    try {
      const auto j = nlohmann::json::parse(m.json_data);
      if (j.contains(laser_key_)) {
        const auto& v = j.at(laser_key_);
        on = v.is_number() ? v.get<double>() != 0.0 : (v.is_boolean() && v.get<bool>());
      } else if (!warned_laser_key_) {
        warned_laser_key_ = true;
        RCLCPP_WARN(get_logger(), "laser metadata has no '%s' field: %s", laser_key_.c_str(),
                    m.json_data.substr(0, 300).c_str());
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN_ONCE(get_logger(), "cannot parse laser metadata: %s", e.what());
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    laser_on_[stampNs(m.header.stamp)] = on;
    while (laser_on_.size() > 300) laser_on_.erase(laser_on_.begin());
  }
#endif

  // ------------------------------------------------------------------------------------------
  // Worker: the only thread touching the SlamSystem
  // ------------------------------------------------------------------------------------------
  void workerLoop() {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    for (;;) {
      queue_cv_.wait_for(lock, std::chrono::milliseconds(20),
                         [this] { return stop_ || !commands_.empty() || frameReady(); });
      while (!commands_.empty()) {
        auto cmd = std::move(commands_.front());
        commands_.pop_front();
        lock.unlock();
        collectSafely();  // a pipelined frame first: commands see a finished state
        cmd();
        lock.lock();
      }
      if (!slam_) {
        if (stop_) break;
        if (!calibrationReady()) continue;
        lock.unlock();
        try {
          buildSystem();
        } catch (const std::exception& e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cannot start yet: %s", e.what());
        }
        lock.lock();
        continue;
      }
      // Live, pipelined: nothing to track, so take the running frame's result now instead of
      // after the next frame (replays keep the fixed order, for identical results).
      if (!deterministic_ && slam_->started() && !frameReady()) {
        lock.unlock();
        collectSafely();
        lock.lock();
        continue;
      }
      if (frames_.empty()) {
        if (stop_) break;
        continue;
      }
      if (!frameReady() && !stop_ && !inputStalled()) continue;
      Frame frame = std::move(frames_.front());
      frames_.pop_front();
      const double t = static_cast<double>(frame.ns) * 1e-9;
      std::vector<turkey::ImuSample> imu;
      while (!imu_.empty() && imu_.front().t <= t + 0.02) {
        imu.push_back(imu_.front());
        imu_.pop_front();
      }
      cv::Mat mask;
      if (const auto it = masks_.find(frame.ns); it != masks_.end()) mask = it->second;
      bool laser = false;
      if (const auto it = laser_on_.find(frame.ns); it != laser_on_.end()) laser = it->second;
      const int queued = static_cast<int>(frames_.size());
      busy_ = true;
      lock.unlock();
      try {
        process(frame, imu, mask, laser, queued);
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "frame %.3f: %s", t, e.what());
      }
      lock.lock();
      busy_ = false;
    }
    lock.unlock();
    finishRun();
  }

  /// The IMU covers the oldest frame (+ imu_wait_s) and, with laser filtering, its metadata has
  /// arrived (or 200 ms have passed). The estimator needs the IMU only up to the frame time; the
  /// extra 20 ms in replays reproduce run_vio's delivery exactly (results do not depend on it,
  /// but a replay must not depend on luck either).
  bool frameReady() const {
    if (frames_.empty() || imu_.empty()) return false;
    const Frame& f = frames_.front();
    if (imu_.back().t < static_cast<double>(f.ns) * 1e-9 + imu_wait_s_) return false;
    if (!metadata_topic_.empty() && !laser_on_.count(f.ns) &&
        SteadyClock::now() - f.received < std::chrono::milliseconds(200)) {
      return false;
    }
    return true;
  }

  /// No input for a second (end of a bag, unplugged camera): process what is queued anyway.
  bool inputStalled() const { return SteadyClock::now() - last_input_ > std::chrono::seconds(1); }

  bool calibrationReady() const {
    if (imu_frame_.empty() || frames_.empty()) return false;
    return calibration_ == "yaml" || (left_info_ && right_info_);
  }

  void buildSystem() {
    std::string imu_frame;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr l, r;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      imu_frame = imu_frame_;
      l = left_info_;
      r = right_info_;
    }
    if (calibration_ == "camera_info") {
      const auto T_imu_left = lookup(imu_frame, l->header.frame_id);
      const auto T_imu_right = lookup(imu_frame, r->header.frame_id);
      if (!T_imu_left || !T_imu_right) throw std::runtime_error("waiting for the camera ↔ IMU TF");
      config_.camera = cameraFromInfo(*l, *r, *T_imu_left, *T_imu_right, config_.camera);
      RCLCPP_INFO(get_logger(), "calibration from camera_info + TF (%s, %s ← %s), %s %dx%d",
                  l->header.frame_id.c_str(), r->header.frame_id.c_str(), imu_frame.c_str(),
                  config_.camera.model.c_str(), config_.camera.width, config_.camera.height);
    }
    // base_link → IMU (Turkey's body): from TF if the robot publishes it, else identity.
    if (!base_frame_.empty() && base_frame_ != imu_frame) {
      if (const auto T = lookup(base_frame_, imu_frame)) {
        T_base_body_ = *T;
      } else {
        RCLCPP_WARN(get_logger(), "no TF %s ← %s: using identity (base_link = IMU)",
                    base_frame_.c_str(), imu_frame.c_str());
      }
    }
    rebuildSystem();
  }

  void collectSafely() {
    try {
      collectPending();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "frame: %s", e.what());
    }
  }

  void rebuildSystem() {
    pending_.clear();
    std::lock_guard<std::mutex> slam_lock(slam_mutex_);  // the map thread may be using slam_
    slam_.reset();                                       // joins the old loop-closure thread
    {
      std::lock_guard<std::mutex> lock(prediction_mutex_);
      prediction_.reset();
      imu_params_ = turkey::makeImuParams(config_.imu);
    }
    trajectory_.clear();
    trajectory_map_.clear();
    keyframes_ = 0;
    slam_ = std::make_unique<turkey::SlamSystem>(config_);
    RCLCPP_INFO(get_logger(), "SLAM started%s%s",
                config_.mapping.map_path.empty() ? "" : " in map ",
                config_.mapping.map_path.c_str());
  }

  void process(const Frame& frame, const std::vector<turkey::ImuSample>& imu, const cv::Mat& mask,
               bool laser, int queued) {
    const double t = static_cast<double>(frame.ns) * 1e-9;
    for (const auto& s : imu) slam_->addImu(s);
    if (laser) {  // laser-on frame (interleave mode): its IMU is kept, its image skipped
      ++laser_skipped_;
      publishStatus(t, nullptr, 0.0, frame, queued, true);
      return;
    }
    const auto t_busy = SteadyClock::now();
    struct Busy {  // adds the worker's time on this frame however the function returns
      double& sum;
      SteadyClock::time_point t0;
      ~Busy() { sum += std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count(); }
    } busy{worker_busy_ms_, t_busy};
    // Sequential: track, estimate, result. Pipelined (estimator.pipelined): this frame is
    // tracked while the previous one's estimator finishes; then that result, then this start.
    // A failure of the previous frame must not keep this one from being started.
    if (!slam_->track(t, frame.left, frame.right, mask)) return;
    if (slam_->started()) {
      try {
        collectResult();
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "frame: %s", e.what());
      }
    }
    pending_.push_back(Pending{frame, queued});
    slam_->start();
    if (!slam_->pipelined()) collectResult();
  }

  /// The frame passed to the SlamSystem whose result is still to come (oldest first).
  struct Pending {
    Frame frame;
    int queued = 0;
  };

  /// Pipelined: the started frame's result, if any (before commands, at the end, and live when
  /// no frame is waiting, so that results are not held back for the next frame).
  void collectPending() {
    if (!slam_ || !slam_->started()) return;
    const auto t0 = SteadyClock::now();
    collectResult();
    worker_busy_ms_ += std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count();
  }

  /// Takes the started frame's result and publishes it. The frame leaves pending_ first, so a
  /// failed estimator (collect() rethrows) does not shift later results onto the wrong frames.
  void collectResult() {
    if (pending_.empty()) throw std::logic_error("a started frame is missing from pending_");
    const Pending pending = std::move(pending_.front());
    pending_.pop_front();
    handleResult(pending, slam_->collect());
  }

  void handleResult(const Pending& pending, const std::optional<turkey::SlamSystem::Output>& out) {
    const auto t0 = SteadyClock::now();
    const auto since = [](SteadyClock::time_point from) {
      return std::chrono::duration<double, std::milli>(SteadyClock::now() - from).count();
    };
    if (!out) return;
    const Frame& frame = pending.frame;
    const int queued = pending.queued;
    const double t = out->t;
    // Compute time of the frame: front end + estimator + loop closure (all of it in replays).
    const double ms = out->track_ms + out->estimate_ms + out->loop_ms;
    frame_ms_.push_back(ms);
    turkey_ros::FrameTiming timing;
    timing.t = t;
    timing.queued = queued;
    timing.slam = ms;
    const auto& fs = out->frame.stats;
    timing.preprocess = fs.ms_preprocess;
    timing.track = fs.ms_track;
    timing.detect = fs.ms_detect;
    timing.stereo = fs.ms_stereo;
    timing.frontend = fs.ms_total;
    struct Record {  // stores the timing however this function returns
      std::vector<turkey_ros::FrameTiming>& rows;
      turkey_ros::FrameTiming& timing;
      SteadyClock::time_point t0;  // handling (publishing) starts
      double slam = 0.0;
      ~Record() {
        timing.total =
            slam + std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count();
        rows.push_back(timing);
      }
    } record{frame_timings_, timing, t0, ms};
    const auto& odo = out->odometry;
    timing.keyframe = odo.is_keyframe;
    timing.solve = odo.solve_ms;
    timing.estimator = out->estimate_ms;
    const auto t_publish = SteadyClock::now();
    if (odo.initialized) {
      trajectory_.emplace_back(t, odo.state.pose());
      if (out->localized) trajectory_map_.emplace_back(t, out->T_map_body);
      const auto& est = slam_->odometry().estimator();
      if (est.hasKeyframe()) {
        std::lock_guard<std::mutex> lock(prediction_mutex_);
        prediction_ =
            Prediction{est.keyframeTime(), est.keyframeState(), est.bias(), odo.standstill};
      }
      if (odo.is_keyframe) requestCovariance(t);
      if (rclcpp::ok()) publishFrame(t, *out);
    }
    publishStatus(t, &*out, ms, frame, queued, false);
    timing.publish = since(t_publish);
    if (odo.is_keyframe && t - last_map_publish_ >= map_period_s_ && rclcpp::ok()) {
      last_map_publish_ = t;
      {
        std::lock_guard<std::mutex> lock(map_mutex_);
        map_request_ = t;  // a newer request replaces one not yet served
      }
      map_cv_.notify_one();
    }
  }

  /// Map thread: publishes the map topics when the worker asks (every map_period_s, on keyframes).
  void mapLoop() {
    for (;;) {
      double t = 0.0;
      {
        std::unique_lock<std::mutex> lock(map_mutex_);
        map_cv_.wait(lock, [this] { return map_stop_ || map_request_.has_value(); });
        if (map_stop_) return;
        t = *map_request_;
        map_request_.reset();
      }
      const auto t0 = SteadyClock::now();
      {
        std::lock_guard<std::mutex> slam_lock(slam_mutex_);
        if (!slam_ || !rclcpp::ok()) continue;
        try {
          publishMap(t);
        } catch (const std::exception& e) {
          RCLCPP_WARN(get_logger(), "map publish: %s", e.what());
        }
      }
      const double ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count();
      std::lock_guard<std::mutex> lock(map_mutex_);
      map_publish_ms_.push_back(ms);
    }
  }

  // ------------------------------------------------------------------------------------------
  // Outputs
  // ------------------------------------------------------------------------------------------
  struct Prediction {
    double t;
    gtsam::NavState state;
    gtsam::imuBias::ConstantBias bias;
    bool still = false;  ///< the estimator holds a standstill: publish the held pose
  };

  void publishImuRateOdometry(const turkey::ImuSample& s,
                              const builtin_interfaces::msg::Time& stamp) {
    std::optional<Prediction> p;
    std::vector<turkey::ImuSample> samples;
    turkey::ImuParamsPtr params;
    {
      std::lock_guard<std::mutex> lock(prediction_mutex_);
      pred_imu_.push_back(s);
      const double keep_from = prediction_ ? prediction_->t - 0.05 : s.t - 1.0;
      while (!pred_imu_.empty() && pred_imu_.front().t < keep_from) pred_imu_.pop_front();
      if (!prediction_ || !imu_params_) return;
      if (prediction_->still) {
        // Standstill: keyframes come only every second; the pose is held, velocity zero.
        p = prediction_;
      } else {
        // Predicting further than half a second past the last keyframe is not odometry any
        // more (the worker is behind, e.g. a replay faster than real time): publish nothing.
        if (s.t <= prediction_->t || s.t - prediction_->t > 0.5) return;
        p = prediction_;
      }
      params = imu_params_;
      samples.assign(pred_imu_.begin(), pred_imu_.end());
    }
    if (p->still) {
      const auto kc = latestCovariance();
      publishOdometry(stamp, gtsam::NavState(p->state.pose(), gtsam::Vector3::Zero()),
                      gtsam::Vector3::Zero(),
                      kc ? std::optional<gtsam::Matrix>(kc->nav()) : std::nullopt);
      return;
    }
    gtsam::PreintegratedCombinedMeasurements pim(params, p->bias);
    if (turkey::integrateImu(samples, p->t, s.t, &pim) <= 0) return;
    gtsam::Matrix99 H1;
    gtsam::Matrix96 H2;
    const gtsam::NavState now = pim.predict(p->state, p->bias, H1, H2);
    // Uncertainty: the latest keyframe covariance (computed off-thread, at most
    // covariance_period_s old) propagated through the same prediction, first order:
    // Σ = H1 Σ_kf H1ᵀ + H2 Σ_bias H2ᵀ + Q_preintegration.
    std::optional<gtsam::Matrix> cov;
    if (const auto kc = latestCovariance()) {
      cov = H1 * kc->nav() * H1.transpose() + H2 * kc->bias() * H2.transpose() +
            pim.preintMeasCov().topLeftCorner(9, 9);
    }
    publishOdometry(stamp, now, s.gyr - p->bias.gyroscope(), cov);
  }

  /// Hands a snapshot of the VIO window to the covariance thread (at most every
  /// covariance_period_s; skipped while the previous one is still being computed).
  void requestCovariance(double t) {
    if (covariance_period_s_ <= 0 || t - last_cov_request_t_ < covariance_period_s_) return;
    {
      std::lock_guard<std::mutex> lock(cov_mutex_);
      if (cov_job_) return;
    }
    auto input = slam_->odometry().estimator().covarianceInput();
    if (!input) return;
    last_cov_request_t_ = t;
    {
      std::lock_guard<std::mutex> lock(cov_mutex_);
      cov_job_ = std::move(input);
    }
    cov_cv_.notify_all();
  }

  void covarianceLoop() {
    for (;;) {
      std::optional<turkey::VioEstimator::CovarianceInput> job;
      {
        std::unique_lock<std::mutex> lock(cov_mutex_);
        cov_cv_.wait(lock, [this] { return cov_stop_ || cov_job_.has_value(); });
        if (cov_stop_) return;
        job = std::move(cov_job_);
      }
      auto result = turkey::computeKeyframeCovariance(*job);
      {
        std::lock_guard<std::mutex> lock(prediction_mutex_);
        if (result) latest_cov_ = std::move(result);
      }
      std::lock_guard<std::mutex> lock(cov_mutex_);
      cov_job_.reset();
    }
  }

  std::optional<turkey::KeyframeCovariance> latestCovariance() {
    std::lock_guard<std::mutex> lock(prediction_mutex_);
    return latest_cov_;
  }

  /// `nav_cov`: 9×9 NavState covariance [rotation, position, velocity] in the body frame.
  void publishOdometry(const builtin_interfaces::msg::Time& stamp, const gtsam::NavState& state,
                       const gtsam::Vector3& w_body,
                       const std::optional<gtsam::Matrix>& nav_cov = std::nullopt) {
    if (!rclcpp::ok()) return;
    const gtsam::Pose3 T_odom_base = state.pose() * T_base_body_.inverse();
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose = toPoseMsg(T_odom_base);
    // Twist in the child (base) frame, as nav_msgs/Odometry specifies. The base moves rigidly
    // with the body: v_base = R_base_body · (v_body + ω × p_body_base).
    const gtsam::Rot3& R_bb = T_base_body_.rotation();
    const gtsam::Vector3 v_body = state.attitude().unrotate(state.velocity());
    const gtsam::Vector3 p_body_base = T_base_body_.inverse().translation();
    const gtsam::Vector3 v_base = R_bb.rotate(v_body + w_body.cross(p_body_base));
    const gtsam::Vector3 w_base = R_bb.rotate(w_body);
    odom.twist.twist.linear.x = v_base.x();
    odom.twist.twist.linear.y = v_base.y();
    odom.twist.twist.linear.z = v_base.z();
    odom.twist.twist.angular.x = w_base.x();
    odom.twist.twist.angular.y = w_base.y();
    odom.twist.twist.angular.z = w_base.z();
    if (nav_cov) {
      odom.pose.covariance =
          poseCovarianceToRos(nav_cov->topLeftCorner(6, 6), state.pose(), T_base_body_);
      // Angular rate: one gyro sample's white noise (σ_g²·rate); the bias uncertainty is
      // already part of the propagated attitude.
      odom.twist.covariance =
          twistCovarianceToRos(nav_cov->bottomRightCorner(3, 3),
                               gtsam::Matrix3::Identity() * gyro_variance_, T_base_body_);
    } else {
      // Unknown (before the first covariance): ROS convention, −1 in the first element.
      odom.pose.covariance[0] = -1.0;
      odom.twist.covariance[0] = -1.0;
    }
    odom_pub_->publish(odom);
    tf_broadcaster_->sendTransform(toTransform(stamp, odom_frame_, base_frame_, T_odom_base));
  }

  void publishFrame(double t, const turkey::SlamSystem::Output& out) {
    const auto stamp = toStamp(t);
    if (odom_source_ == "frame") {
      // Frame-rate odometry (replays): angular velocity from the bias-corrected gyro is not
      // kept per frame, so the twist carries the linear velocity only.
      const auto kc = latestCovariance();
      publishOdometry(stamp, out.odometry.state, gtsam::Vector3::Zero(),
                      kc ? std::optional<gtsam::Matrix>(kc->nav()) : std::nullopt);
    }
    if (out.localized) {
      tf_broadcaster_->sendTransform(toTransform(stamp, map_frame_, odom_frame_, out.T_map_odom));
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = stamp;
      pose.header.frame_id = map_frame_;
      pose.pose = toPoseMsg(out.T_map_body * T_base_body_.inverse());
      pose_pub_->publish(pose);
    }
    if (out.odometry.is_keyframe && landmarks_pub_->get_subscription_count() > 0) {
      std::vector<std::pair<gtsam::Point3, float>> pts;
      for (const auto& [id, p] : slam_->odometry().estimator().landmarksInWindow()) {
        pts.emplace_back(p, 1.0f);
      }
      landmarks_pub_->publish(toCloud(stamp, odom_frame_, pts, "intensity"));
    }
  }

  void publishMap(double t) {
    auto* lc = const_cast<turkey::LoopCloser*>(slam_->loopCloser());
    if (!lc) return;
    const auto stamp = toStamp(t);
    // Corrected keyframe path and the pose graph (map frame).
    nav_msgs::msg::Path path;
    path.header.stamp = stamp;
    path.header.frame_id = map_frame_;
    std::map<int, gtsam::Point3> centres;
    for (const auto& [id, kt, pose] : lc->keyframePoses()) {
      geometry_msgs::msg::PoseStamped p;
      p.header.stamp = toStamp(kt);
      p.header.frame_id = map_frame_;
      p.pose = toPoseMsg(pose);
      path.poses.push_back(p);
      centres[id] = pose.translation();
    }
    path_pub_->publish(path);
    graph_pub_->publish(poseGraphMarkers(stamp, map_frame_, centres, lc->loops()));
    int alive = 0, pruned = 0;
    lc->pointCounts(&alive, &pruned);
    points_alive_ = alive;
    points_pruned_ = pruned;
    if (points_pub_->get_subscription_count() > 0) {
      std::vector<std::pair<gtsam::Point3, float>> pts;
      for (const auto& mp : lc->mapPoints()) pts.emplace_back(mp.p, mp.persistence);
      points_pub_->publish(toCloud(stamp, map_frame_, pts, "persistence"));
    }
    if (!lc->hasVoxels()) return;
    const auto snap = lc->voxelSnapshot();
    occupied_voxels_ = static_cast<int>(snap.occupied.size());
    changes_appeared_ = snap.appeared;
    changes_disappeared_ = snap.disappeared;
    if (snap.grid.width > 0) grid_pub_->publish(toGrid(stamp, map_frame_, snap.grid));
    if (!snap.events.empty()) {
      changes_pub_->publish(
          changeMarkers(stamp, map_frame_, snap.events, snap.voxel_size, change_id_));
    }
    if (voxels_pub_->get_subscription_count() > 0) {
      std::vector<std::pair<gtsam::Point3, float>> v;
      v.reserve(snap.occupied.size());
      for (const auto& p : snap.occupied) {
        v.emplace_back(p, static_cast<float>(p.z() - snap.grid.floor_z));
      }
      voxels_pub_->publish(toCloud(stamp, map_frame_, v, "height"));
    }
  }

  void publishStatus(double t, const turkey::SlamSystem::Output* out, double ms, const Frame& frame,
                     int queued, bool laser) {
    if (!rclcpp::ok()) return;
    turkey_interfaces::msg::Status s;
    s.header.stamp = toStamp(t);
    s.header.frame_id = map_frame_;
    s.laser_frame_skipped = laser;
    s.queue_frames = queued;
    s.dropped_frames = dropped_frames_;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      s.stale_frames = static_cast<int32_t>(frame_stamps_.rejected());
      s.input_publishers = max_input_publishers_;
    }
    s.frame_ms = ms;
    if (out) {
      s.frontend_ms = out->track_ms;
      s.estimator_ms = out->estimate_ms;
    }
    // From the frame's arrival at this node to its result (queueing + processing). Wall clock, so
    // it is meaningful in replays with simulated time too; driver/transport delay not included.
    s.latency_ms =
        std::chrono::duration<double, std::milli>(SteadyClock::now() - frame.received).count();
    if (out) {
      s.initialized = out->odometry.initialized;
      s.localized = out->localized;
      s.localization_only = config_.mapping.localization_only && !config_.mapping.map_path.empty();
      s.keyframe = out->odometry.is_keyframe;
      s.reset = out->odometry.reset;
      s.standstill = out->odometry.standstill;
      s.landmarks_in_window = out->odometry.landmarks_in_window;
      s.outliers = static_cast<int>(out->odometry.outlier_ids.size());
      s.solve_ms = out->odometry.solve_ms;
      s.tracked_features = static_cast<int>(out->frame.features.size());
      keyframes_ += out->odometry.is_keyframe ? 1 : 0;
    }
    s.keyframes = keyframes_;
    if (const auto* lc = slam_->loopCloser()) s.loops = static_cast<int>(lc->loops().size());
    s.occupied_voxels = occupied_voxels_;
    s.changes_appeared = changes_appeared_;
    s.changes_disappeared = changes_disappeared_;
    s.map_points_alive = points_alive_;
    s.map_points_pruned = points_pruned_;
    if (const auto kc = latestCovariance()) {
      // World-axis view of the keyframe covariance: tilt (x/y), yaw (z), position.
      const gtsam::Matrix3 R = kc->state.attitude().matrix();
      const gtsam::Matrix3 Cr = R * kc->full.topLeftCorner<3, 3>() * R.transpose();
      const gtsam::Matrix3 Cp = R * kc->full.block<3, 3>(3, 3) * R.transpose();
      s.position_sigma_m = std::sqrt(Cp.trace());
      s.yaw_sigma_deg = std::sqrt(Cr(2, 2)) * 180.0 / M_PI;
      s.tilt_sigma_deg = std::sqrt(std::max(Cr(0, 0), Cr(1, 1))) * 180.0 / M_PI;
      s.covariance_ms = kc->compute_ms;
    }
    status_pub_->publish(s);
  }

  /// Writes frame_timing.csv and keyframe_timing.csv to `dir`; returns the JSON summary
  /// ({"frame": {stage: spread}, "keyframe": {...}}) for node_stats.json.
  std::string writeTimings(const fs::path& dir) const {
    const auto& rows = frame_timings_;
    std::ofstream f(dir / "frame_timing.csv");
    f << "t,keyframe,queued,preprocess,track,detect,stereo,frontend,solve,estimator,slam,publish,"
         "total\n";
    f << std::fixed << std::setprecision(3);
    for (const auto& r : rows) {
      f << std::setprecision(9) << r.t << std::setprecision(3) << ',' << r.keyframe << ','
        << r.queued << ',' << r.preprocess << ',' << r.track << ',' << r.detect << ',' << r.stereo
        << ',' << r.frontend << ',' << r.solve << ',' << r.estimator << ',' << r.slam << ','
        << r.publish << ',' << r.total << '\n';
    }
    const auto column = [&rows](auto field, bool keyframes_only) {
      std::vector<double> v;
      for (const auto& r : rows) {
        if (!keyframes_only || r.keyframe) v.push_back(field(r));
      }
      return v;
    };
    using FT = turkey_ros::FrameTiming;
    // The SLAM time not spent in the front end or the smoother: keyframe bookkeeping and, in
    // replays (synchronous loop closure), the whole loop closer.
    const auto rest = [](const FT& r) { return r.slam - r.frontend - r.estimator; };
    std::vector<std::pair<std::string, std::vector<double>>> frame = {
        {"total", column([](const FT& r) { return r.total; }, false)},
        {"frontend", column([](const FT& r) { return r.frontend; }, false)},
        {"preprocess", column([](const FT& r) { return r.preprocess; }, false)},
        {"track", column([](const FT& r) { return r.track; }, false)},
        {"detect", column([](const FT& r) { return r.detect; }, false)},
        {"stereo", column([](const FT& r) { return r.stereo; }, false)},
        {"estimator", column([](const FT& r) { return r.estimator; }, false)},
        {"publish", column([](const FT& r) { return r.publish; }, false)},
        {"keyframe_solve", column([](const FT& r) { return r.solve; }, true)},
        {"keyframe_rest", column(rest, true)},
        {"keyframe_total", column([](const FT& r) { return r.total; }, true)}};
    std::vector<turkey::LoopCloser::KeyframeTiming> kfs;
    if (const auto* lc = slam_->loopCloser()) kfs = lc->keyframeTimings();
    std::ofstream k(dir / "keyframe_timing.csv");
    k << "t,describe,graph,detect,disparity,persistence,voxels,rebuild,map_points,total\n";
    for (const auto& r : kfs) {
      k << std::fixed << std::setprecision(9) << r.t << std::setprecision(3) << ',' << r.describe
        << ',' << r.graph << ',' << r.detect << ',' << r.disparity << ',' << r.persistence << ','
        << r.voxels << ',' << r.rebuild << ',' << r.map_points << ',' << r.total << '\n';
    }
    using KT = turkey::LoopCloser::KeyframeTiming;
    const auto kcol = [&kfs](auto field) {
      std::vector<double> v;
      for (const auto& r : kfs) v.push_back(field(r));
      return v;
    };
    std::vector<std::pair<std::string, std::vector<double>>> loop = {
        {"total", kcol([](const KT& r) { return r.total; })},
        {"describe", kcol([](const KT& r) { return r.describe; })},
        {"graph", kcol([](const KT& r) { return r.graph; })},
        {"detect", kcol([](const KT& r) { return r.detect; })},
        {"disparity", kcol([](const KT& r) { return r.disparity; })},
        {"persistence", kcol([](const KT& r) { return r.persistence; })},
        {"voxels", kcol([](const KT& r) { return r.voxels; })},
        {"rebuild", kcol([](const KT& r) { return r.rebuild; })},
        {"map_points", kcol([](const KT& r) { return r.map_points; })}};
    // The worker thread's real load: its busy time (tracking, waiting for the estimator, loop
    // closure in replays, publishing) per processed frame. With estimator.pipelined it is less
    // than the stage times added up; live, it must stay under the frame period.
    const double busy_per_frame = rows.empty() ? 0.0 : worker_busy_ms_ / rows.size();
    const auto* lc = slam_->loopCloser();
    const double idle_rebuild_s = lc ? lc->voxelIdleRebuildSeconds() : 0.0;
    return "{\n    \"frames\": " + std::to_string(rows.size()) +
           ", \"keyframes\": " + std::to_string(kfs.size()) +
           ", \"worker_busy_per_frame\": " + std::to_string(busy_per_frame) +
           ", \"voxel_idle_rebuild_s\": " + std::to_string(idle_rebuild_s) +
           ",\n    \"voxel_integration\": " + (lc ? lc->voxelTimingJson() : std::string("{}")) +
           ",\n    \"frame\": " + turkey_ros::spreadJson(frame, "    ") +
           ",\n    \"loop_closer_keyframe\": " + turkey_ros::spreadJson(loop, "    ") +
           ",\n    \"map_thread\": " +
           turkey_ros::spreadJson({{"publish", mapPublishMs()}}, "    ") + "\n  }";
  }

  std::vector<double> mapPublishMs() const {
    std::lock_guard<std::mutex> lock(map_mutex_);
    return map_publish_ms_;
  }

  /// End of the run (shutdown): let loop closure finish, then write the same files as run_vio.
  void finishRun() {
    if (!slam_) return;
    collectSafely();
    slam_->finish();
    if (!output_dir_.empty()) {
      const fs::path dir(output_dir_);
      fs::create_directories(dir);
      turkey::writeTumFile((dir / "estimate.tum").string(), trajectory_);
      turkey::writeTumFile((dir / "estimate_map.tum").string(), trajectory_map_);
      if (auto* lc = const_cast<turkey::LoopCloser*>(slam_->loopCloser())) {
        std::vector<std::pair<double, gtsam::Pose3>> kfs;
        for (const auto& [id, kt, pose] : lc->keyframePoses()) kfs.emplace_back(kt, pose);
        turkey::writeTumFile((dir / "keyframes_map.tum").string(), kfs);
        turkey::writeLoops((dir / "loops.txt").string(), lc->loops());
        if (lc->hasVoxels()) {
          turkey::saveMapServerGrid(lc->voxelSnapshot().grid, (dir / "grid").string());
        }
      }
      long stale_frames = 0, stale_imu = 0;
      int publishers = 0;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stale_frames = frame_stamps_.rejected();
        stale_imu = imu_stamps_.rejected();
        publishers = max_input_publishers_;
      }
      std::vector<double> ms = frame_ms_;
      std::sort(ms.begin(), ms.end());
      auto pct = [&ms](double p) {
        return ms.empty() ? 0.0 : ms[static_cast<std::size_t>(p * (ms.size() - 1))];
      };
      // The calibration actually used (from YAML or camera_info + TF), for checking.
      const auto& cam = config_.camera;
      auto list = [](const auto& values) {
        std::ostringstream s;
        s << std::setprecision(17) << '[';
        for (std::size_t i = 0; i < values.size(); ++i) s << (i ? ", " : "") << values[i];
        return s.str() + "]";
      };
      auto intrinsics = [&list](const turkey::CameraIntrinsics& c) {
        return list(std::vector<double>{c.fx, c.fy, c.cx, c.cy}) +
               ", \"distortion\": " + list(c.distortion);
      };
      auto matrix = [&list](const Eigen::Matrix4d& T) {
        std::vector<double> v;
        for (int r = 0; r < 4; ++r) {
          for (int c = 0; c < 4; ++c) v.push_back(T(r, c));
        }
        return list(v);
      };
      std::ofstream(dir / "node_stats.json")
          << "{\n  \"frames\": " << frame_ms_.size()
          << ",\n  \"frames_received\": " << frames_received_
          << ",\n  \"imu_received\": " << imu_received_
          << ",\n  \"dropped_frames\": " << dropped_frames_ << ",\n  \"keyframes\": " << keyframes_
          << ",\n  \"map_keyframes\": " << keyframes_ - (slam_ ? slam_->skippedKeyframes() : 0)
          << ",\n  \"stale_frames\": " << stale_frames << ",\n  \"stale_imu\": " << stale_imu
          << ",\n  \"max_input_publishers\": " << publishers
          << ",\n  \"laser_frames_skipped\": " << laser_skipped_
          << ",\n  \"frame_ms_median\": " << pct(0.5) << ",\n  \"frame_ms_p95\": " << pct(0.95)
          << ",\n  \"timing_ms\": " << writeTimings(dir) << ",\n  \"camera\": {\"model\": \""
          << cam.model << "\", \"width\": " << cam.width << ", \"height\": " << cam.height
          << ",\n    \"left\": {\"fx_fy_cx_cy\": " << intrinsics(cam.left)
          << "},\n    \"right\": {\"fx_fy_cx_cy\": " << intrinsics(cam.right)
          << "},\n    \"T_imu_left\": " << matrix(cam.T_imu_left)
          << ",\n    \"T_imu_right\": " << matrix(cam.T_imu_right) << "}\n}\n";
      TLOG_INFO("results written to " << output_dir_);
    }
    if (save_map_on_exit_ && config_.mapping.localization_only &&
        !config_.mapping.map_path.empty()) {
      TLOG_WARN("localization only: the map is frozen, not saved on exit");
    } else if (save_map_on_exit_) {
      try {
        if (const auto d = fs::path(default_map_).parent_path(); !d.empty()) {
          fs::create_directories(d);
        }
        slam_->saveMap(default_map_, "ros");
        TLOG_INFO("map saved to " << default_map_);
      } catch (const std::exception& e) {
        TLOG_ERROR("saving the map failed: " << e.what());
      }
    }
  }

  static std::string rosDomain() {
    const char* d = std::getenv("ROS_DOMAIN_ID");
    return d && *d ? d : "0";
  }

  /// Warns when an input topic (or /clock in simulated time) has more than one publisher.
  void checkInputPublishers() {
    std::vector<std::string> topics{left_topic_, right_topic_, imu_topic_};
    if (get_parameter("use_sim_time").as_bool()) topics.push_back("/clock");
    int most = 0;
    for (const auto& topic : topics) {
      const auto infos = get_publishers_info_by_topic(topic);
      most = std::max(most, static_cast<int>(infos.size()));
      if (infos.size() <= 1) continue;
      std::string who;
      for (const auto& i : infos) {
        who += (who.empty() ? "" : ", ") + i.node_namespace() +
               (i.node_namespace() == "/" ? "" : "/") + i.node_name();
      }
      RCLCPP_WARN(get_logger(),
                  "%zu publishers on %s (%s) on ROS domain %s: the input is mixed. Stop the "
                  "other one, or replay on a private domain (the default for `slam --bag`).",
                  infos.size(), topic.c_str(), who.c_str(), rosDomain().c_str());
    }
    std::lock_guard<std::mutex> lock(queue_mutex_);
    max_input_publishers_ = std::max(max_input_publishers_, most);
  }

  /// Inputs this node needs before a replay may start.
  std::vector<std::string> inputTopics() const {
    std::vector<std::string> topics{left_topic_, right_topic_, imu_topic_};
    if (calibration_ == "camera_info") {
      topics.push_back(left_info_topic_);
      topics.push_back(right_info_topic_);
    }
    return topics;
  }

  /// Start gate (replays): resume the paused player once it is discovered, and fail loudly when
  /// it never is or when no input arrives after it started.
  void checkStart() {
    const auto since = [](SteadyClock::time_point t) {
      return std::chrono::duration<double>(SteadyClock::now() - t).count();
    };
    if (resume_client_ && !playback_requested_) {
      std::string missing;
      if (!resume_client_->service_is_ready()) missing = start_player_service_;
      for (const auto& topic : inputTopics()) {
        if (count_publishers(topic) == 0) missing += (missing.empty() ? "" : ", ") + topic;
      }
      if (missing.empty()) {
        resume_client_->async_send_request(
            std::make_shared<rosbag2_interfaces::srv::Resume::Request>());
        playback_requested_ = true;
        playback_requested_at_ = SteadyClock::now();
        RCLCPP_INFO(get_logger(), "player and inputs discovered after %.1f s: starting playback",
                    since(created_at_));
      } else if (since(created_at_) > start_timeout_s_) {
        failStart("the bag player was not discovered within " +
                  std::to_string(static_cast<int>(start_timeout_s_)) + " s (missing: " + missing +
                  "); is it on the same ROS domain, and does the bag have these topics");
      }
      return;
    }
    bool received = false;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      received = last_input_ != SteadyClock::time_point{};
    }
    if (received) {
      start_timer_->cancel();  // running: from here on exit_after_idle_s ends the run
    } else if (since(playback_requested_ ? playback_requested_at_ : created_at_) >
               start_timeout_s_) {
      failStart("no input received within " + std::to_string(static_cast<int>(start_timeout_s_)) +
                " s" + (playback_requested_ ? " of starting playback" : "") +
                ": check the topic names and the ROS domain");
    }
  }

  void failStart(const std::string& why) {
    RCLCPP_ERROR(get_logger(), "%s. Giving up, no results written.", why.c_str());
    start_timer_->cancel();
    rclcpp::shutdown();
  }

  void checkIdle() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (last_input_ == SteadyClock::time_point{} || !frames_.empty() || busy_) return;
    if (SteadyClock::now() - last_input_ > std::chrono::duration<double>(exit_after_idle_s_)) {
      RCLCPP_INFO(get_logger(), "no input for %.1f s: shutting down", exit_after_idle_s_);
      idle_timer_->cancel();
      rclcpp::shutdown();
    }
  }

  std::optional<gtsam::Pose3> lookup(const std::string& target, const std::string& source) {
    try {
      const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero,
                                                  tf2::durationFromSec(2.0));
      return fromTransformMsg(tf.transform);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN(get_logger(), "TF %s ← %s: %s", target.c_str(), source.c_str(), e.what());
      return std::nullopt;
    }
  }

  void installLogSink() {
    const rclcpp::Logger logger = get_logger().get_child("core");
    turkey::setLogSink([logger](turkey::LogLevel level, const char*, int, const std::string& msg) {
      switch (level) {
        case turkey::LogLevel::kDebug:
          RCLCPP_DEBUG(logger, "%s", msg.c_str());
          break;
        case turkey::LogLevel::kInfo:
          RCLCPP_INFO(logger, "%s", msg.c_str());
          break;
        case turkey::LogLevel::kWarn:
          RCLCPP_WARN(logger, "%s", msg.c_str());
          break;
        case turkey::LogLevel::kError:
          RCLCPP_ERROR(logger, "%s", msg.c_str());
          break;
      }
    });
  }

  // Parameters
  std::string config_file_, calibration_, left_topic_, right_topic_, left_info_topic_,
      right_info_topic_, imu_topic_, mask_topic_, metadata_topic_, laser_key_, map_frame_,
      odom_frame_, base_frame_, odom_source_, load_map_, default_map_, output_dir_;
  bool reliable_ = true, transient_local_ = false, deterministic_ = false,
       save_map_on_exit_ = false, localization_only_ = false;
  int max_queue_ = 10;
  double map_period_s_ = 2.0, exit_after_idle_s_ = 0.0, imu_wait_s_ = 0.02;
  turkey::Config config_;

  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  message_filters::Subscriber<Image> left_sub_, right_sub_;
  std::unique_ptr<
      message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<Image, Image>>>
      sync_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Image>::SharedPtr mask_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_sub_, right_info_sub_;
#ifdef TURKEY_WITH_ORBBEC
  rclcpp::Subscription<orbbec_camera_msgs::msg::Metadata>::SharedPtr metadata_sub_;
  bool warned_laser_key_ = false;
#endif
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr landmarks_pub_, voxels_pub_,
      points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr changes_pub_, graph_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<turkey_interfaces::msg::Status>::SharedPtr status_pub_;
  rclcpp::Service<turkey_interfaces::srv::SaveMap>::SharedPtr save_srv_;
  rclcpp::Service<turkey_interfaces::srv::LoadMap>::SharedPtr load_srv_;
  rclcpp::Service<turkey_interfaces::srv::ResetMap>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr idle_timer_, publisher_timer_, start_timer_;
  rclcpp::Client<rosbag2_interfaces::srv::Resume>::SharedPtr resume_client_;
  std::string start_player_service_;
  double start_timeout_s_ = 30.0;
  bool playback_requested_ = false;
  SteadyClock::time_point created_at_{}, playback_requested_at_{};

  // Input queues (guarded by queue_mutex_)
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<Frame> frames_;
  std::deque<turkey::ImuSample> imu_;
  std::map<int64_t, cv::Mat> masks_;
  std::map<int64_t, bool> laser_on_;
  std::deque<std::function<void()>> commands_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr left_info_, right_info_;
  std::string imu_frame_;
  SteadyClock::time_point last_input_{};
  int dropped_frames_ = 0, max_input_publishers_ = 0;
  MonotonicStamps frame_stamps_, imu_stamps_;    ///< reject repeated / older input stamps
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};  ///< for log throttling (sim time may jump)
  long frames_received_ = 0, imu_received_ = 0;
  bool stop_ = false, busy_ = false;
  std::thread worker_;

  // Worker state
  std::unique_ptr<turkey::SlamSystem> slam_;
  gtsam::Pose3 T_base_body_;
  std::vector<std::pair<double, gtsam::Pose3>> trajectory_, trajectory_map_;
  std::vector<double> frame_ms_;
  std::deque<Pending> pending_;  ///< worker thread only
  double worker_busy_ms_ = 0.0;  ///< worker thread only: time spent on frames
  std::vector<turkey_ros::FrameTiming> frame_timings_;  ///< worker thread only
  double last_map_publish_ = -1e18;
  int keyframes_ = 0;
  // Written by the map thread, read by the worker (status).
  std::atomic<int> occupied_voxels_{0}, changes_appeared_{0}, changes_disappeared_{0};
  std::atomic<int> points_alive_{0}, points_pruned_{0};
  // Map thread (mapLoop): requests from the worker, guarded by map_mutex_.
  std::thread map_thread_;
  mutable std::mutex map_mutex_;
  std::condition_variable map_cv_;
  std::optional<double> map_request_;
  bool map_stop_ = false;
  std::vector<double> map_publish_ms_;  ///< guarded by map_mutex_
  /// Held by the map thread while it uses slam_, and by rebuildSystem while it replaces slam_.
  std::mutex slam_mutex_;
  int laser_skipped_ = 0;
  uint64_t change_id_ = 0;

  // IMU-rate prediction (guarded by prediction_mutex_)
  std::mutex prediction_mutex_;
  std::optional<Prediction> prediction_;
  std::optional<turkey::KeyframeCovariance> latest_cov_;

  // Covariance thread (guarded by cov_mutex_)
  std::mutex cov_mutex_;
  std::condition_variable cov_cv_;
  std::optional<turkey::VioEstimator::CovarianceInput> cov_job_;
  bool cov_stop_ = false;
  std::thread cov_thread_;
  double covariance_period_s_ = 0.5, last_cov_request_t_ = -1e18;
  double gyro_variance_ = 0.0;  ///< one gyro sample's white-noise variance [rad²/s²]
  std::deque<turkey::ImuSample> pred_imu_;
  turkey::ImuParamsPtr imu_params_;
};

}  // namespace turkey_ros

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(turkey_ros::TurkeyNode)
