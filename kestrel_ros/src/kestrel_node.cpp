// SPDX-License-Identifier: Apache-2.0
//
// kestrel_node — the ROS 2 front door of Kestrel SLAM (M9).
//
// TUTORIAL NOTE — why the core library is not a ROS node itself
// --------------------------------------------------------------
// Everything algorithmic lives in kestrel_core, which knows nothing about ROS. This node is a
// thin adapter: it converts ROS messages into plain C++ types, calls kestrel::SlamSystem, and
// converts the results back. The identical SLAM code runs in unit tests, the offline dataset
// runner (run_vio) and here, so "bag replay gives exactly run_vio's trajectory" is a test, not a
// hope (tools/ros_replay_check.py).
//
// Threads, and why
// ----------------
//   * ROS callbacks only ENQUEUE (stereo pairs, IMU samples, masks, laser metadata): they never
//     block the executor.
//   * ONE worker thread owns the SlamSystem and processes frames strictly in time order. Before a
//     frame it delivers the IMU samples up to the frame time + 20 ms — exactly what run_vio does —
//     so the estimator sees the same inputs live, in replay and offline. Service requests (save /
//     load / reset) run as commands inside this thread, between frames.
//   * IMU-RATE ODOMETRY: Nav2's controllers want the pose at the IMU rate with low latency, not
//     at the frame rate after processing. After every frame the worker publishes a snapshot of
//     the latest keyframe state and bias; the IMU callback integrates the samples since then
//     (GTSAM preintegration, as VisualInertialOdometry::predict does) and publishes /odom and
//     TF odom → base_link immediately.
//
// Frames (REP-105): map → odom → base_link. Kestrel's "body" is the IMU frame; base_link → IMU
// comes from TF (the robot's URDF or the camera driver) and is looked up once.

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iomanip>
#include <map>
#include <memory>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <mutex>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <thread>
#include <visualization_msgs/msg/marker_array.hpp>

#include "kestrel/common/logging.hpp"
#include "kestrel/config.hpp"
#include "kestrel/imu/imu.hpp"
#include "kestrel/slam_system.hpp"
#include "kestrel/version.hpp"
#include "kestrel_interfaces/msg/status.hpp"
#include "kestrel_interfaces/srv/load_map.hpp"
#include "kestrel_interfaces/srv/reset_map.hpp"
#include "kestrel_interfaces/srv/save_map.hpp"
#include "kestrel_ros/conversions.hpp"
#include "rclcpp/rclcpp.hpp"

#ifdef KESTREL_WITH_ORBBEC
#include <nlohmann/json.hpp>
#include <orbbec_camera_msgs/msg/metadata.hpp>
#endif

namespace kestrel_ros {

namespace fs = std::filesystem;
using sensor_msgs::msg::Image;

class KestrelNode : public rclcpp::Node {
 public:
  explicit KestrelNode(const rclcpp::NodeOptions& options) : rclcpp::Node("kestrel", options) {
    installLogSink();
    readParameters();
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    createPublishers();
    createServices();
    createSubscriptions();
    worker_ = std::thread([this] { workerLoop(); });
    if (exit_after_idle_s_ > 0) {
      idle_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { checkIdle(); });
    }
    RCLCPP_INFO(get_logger(), "Kestrel SLAM %s — config %s, calibration from %s", KESTREL_VERSION,
                config_file_.empty() ? "<defaults>" : config_file_.c_str(), calibration_.c_str());
  }

  ~KestrelNode() override {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stop_ = true;
    }
    queue_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    kestrel::setLogSink({});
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
    laser_key_ = declare_parameter<std::string>("laser_metadata_key", "laser_status");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "");  // "": from the IMU messages
    reliable_ = declare_parameter<bool>("reliable_input", true);
    deterministic_ = declare_parameter<bool>("deterministic", false);
    map_period_s_ = declare_parameter<double>("map_period_s", 2.0);
    load_map_ = declare_parameter<std::string>("load_map", "");
    save_map_on_exit_ = declare_parameter<std::string>("save_map_on_exit", "");
    trajectory_dir_ = declare_parameter<std::string>("trajectory_dir", "");
    exit_after_idle_s_ = declare_parameter<double>("exit_after_idle_s", 0.0);
    try {
      config_ = config_file_.empty() ? kestrel::Config{} : kestrel::loadConfig(config_file_);
    } catch (const kestrel::ConfigError& e) {
      RCLCPP_FATAL(get_logger(), "%s", e.what());
      throw;
    }
    // Deterministic: loop closure inline, as run_vio does (bag replay = offline runner). Live:
    // its own thread, so the odometry never waits for it.
    config_.loop_closure.synchronous = deterministic_;
    if (!load_map_.empty()) config_.mapping.map_path = load_map_;
    if (calibration_ != "yaml" && calibration_ != "camera_info") {
      throw std::invalid_argument("calibration must be 'yaml' or 'camera_info'");
    }
  }

  // ------------------------------------------------------------------------------------------
  // ROS interfaces
  // ------------------------------------------------------------------------------------------
  rclcpp::QoS inputQos(std::size_t depth) const {
    // Replay and tests: reliable, so no frame is lost. A live driver may publish best-effort:
    // set reliable_input:=false (a best-effort subscriber accepts both).
    return reliable_ ? rclcpp::QoS(depth).reliable() : rclcpp::QoS(depth).best_effort();
  }

  void createPublishers() {
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 50);
    pose_map_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("~/path", 1);
    landmarks_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/landmarks", 1);
    voxels_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/voxels", 1);
    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/map_points", 1);
    changes_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/changes", 10);
    graph_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/pose_graph", 1);
    status_pub_ = create_publisher<kestrel_interfaces::msg::Status>("~/status", 10);
    // Nav2's map_server convention: latched, so a costmap started later still gets the map.
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        "map", rclcpp::QoS(1).reliable().transient_local());
  }

  void createSubscriptions() {
    using Policy = message_filters::sync_policies::ApproximateTime<Image, Image>;
    left_sub_.subscribe(this, left_topic_, inputQos(100).get_rmw_qos_profile());
    right_sub_.subscribe(this, right_topic_, inputQos(100).get_rmw_qos_profile());
    sync_ = std::make_unique<message_filters::Synchronizer<Policy>>(Policy(30), left_sub_,
                                                                     right_sub_);
    sync_->registerCallback(&KestrelNode::onStereo, this);
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, inputQos(2000), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(m); });
    if (!mask_topic_.empty()) {
      mask_sub_ = create_subscription<Image>(mask_topic_, inputQos(50), [this](Image::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        masks_[stampNs(m->header.stamp)] = toMono8(*m);
        while (masks_.size() > 100) masks_.erase(masks_.begin());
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
      right_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
          right_info_topic_, inputQos(5), info(false));
    }
#ifdef KESTREL_WITH_ORBBEC
    if (!metadata_topic_.empty()) {
      metadata_sub_ = create_subscription<orbbec_camera_msgs::msg::Metadata>(
          metadata_topic_, inputQos(100),
          [this](orbbec_camera_msgs::msg::Metadata::ConstSharedPtr m) { onMetadata(*m); });
    }
#else
    if (!metadata_topic_.empty()) {
      RCLCPP_WARN(get_logger(), "built without orbbec_camera_msgs: laser_metadata ignored");
    }
#endif
  }

  void createServices() {
    using namespace kestrel_interfaces::srv;
    save_srv_ = create_service<SaveMap>("~/save_map", [this](const SaveMap::Request::SharedPtr req,
                                                             SaveMap::Response::SharedPtr res) {
      const std::string path = req->path.empty() ? defaultMapPath() : req->path;
      runInWorker([&] {
        slam_->saveMap(path, "ros");
        res->saved_path = path;
      }, res->success, res->message);
    });
    load_srv_ = create_service<LoadMap>("~/load_map", [this](const LoadMap::Request::SharedPtr req,
                                                             LoadMap::Response::SharedPtr res) {
      // Loading starts a NEW session in the saved map (it relocalizes before map → odom is
      // published again): the system is rebuilt around the loaded map.
      runInWorker([&] {
        config_.mapping.map_path = req->path;
        rebuildSystem();
      }, res->success, res->message);
    });
    reset_srv_ = create_service<ResetMap>("~/reset", [this](const ResetMap::Request::SharedPtr req,
                                                            ResetMap::Response::SharedPtr res) {
      runInWorker([&] {
        if (req->keep_map && slam_) {
          // Keep the map: save it, start a new session in it (relocalization re-attaches it).
          const std::string path = (fs::temp_directory_path() / "kestrel_reset_map.yml.gz").string();
          slam_->saveMap(path, "before reset");
          config_.mapping.map_path = path;
        } else {
          config_.mapping.map_path.clear();
        }
        rebuildSystem();
      }, res->success, res->message);
    });
  }

  std::string defaultMapPath() const {
    return save_map_on_exit_.empty() ? std::string("/data/maps/kestrel_map.yml.gz")
                                     : save_map_on_exit_;
  }

  /// Runs `fn` inside the worker thread (between frames) and waits for it.
  void runInWorker(const std::function<void()>& fn, bool& success, std::string& message) {
    auto done = std::make_shared<std::promise<std::string>>();
    auto result = done->get_future();
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      commands_.push_back([fn, done] {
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
  }

  // ------------------------------------------------------------------------------------------
  // Callbacks: only enqueue
  // ------------------------------------------------------------------------------------------
  struct Frame {
    int64_t ns;
    cv::Mat left, right;
    rclcpp::Time received;
  };

  void onStereo(const Image::ConstSharedPtr& left, const Image::ConstSharedPtr& right) {
    Frame f{stampNs(left->header.stamp), toMono8(*left), toMono8(*right), now()};
    if (f.left.empty() || f.right.empty()) return;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      frames_.push_back(std::move(f));
      last_input_ = std::chrono::steady_clock::now();
      if (camera_frame_.empty()) camera_frame_ = left->header.frame_id;
    }
    queue_cv_.notify_all();
  }

  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& m) {
    kestrel::ImuSample s;
    s.t = static_cast<double>(stampNs(m->header.stamp)) * 1e-9;  // = run_vio's ns * 1e-9
    s.gyr = Eigen::Vector3d(m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z);
    s.acc = Eigen::Vector3d(m->linear_acceleration.x, m->linear_acceleration.y,
                            m->linear_acceleration.z);
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (imu_frame_.empty()) imu_frame_ = m->header.frame_id;
      imu_.push_back(s);
      last_input_ = std::chrono::steady_clock::now();
    }
    queue_cv_.notify_all();
    publishImuRateOdometry(s, m->header.stamp);
  }

#ifdef KESTREL_WITH_ORBBEC
  void onMetadata(const orbbec_camera_msgs::msg::Metadata& m) {
    // Interleave mode alternates laser-on / laser-off frames; the driver's per-frame metadata
    // (JSON) says which. The projector's dots are fixed to the camera, so tracking on them would
    // report zero motion: those frames are skipped (their depth is what the voxel map wants).
    bool on = false;
    try {
      const auto j = nlohmann::json::parse(m.json_data);
      if (j.contains(laser_key_)) {
        const auto& v = j.at(laser_key_);
        on = v.is_number() ? v.get<double>() != 0.0
                           : (v.is_boolean() ? v.get<bool>() : v.dump().find("on") != std::string::npos);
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
    while (laser_on_.size() > 200) laser_on_.erase(laser_on_.begin());
  }
#endif

  // ------------------------------------------------------------------------------------------
  // Worker: the only thread touching the SlamSystem
  // ------------------------------------------------------------------------------------------
  void workerLoop() {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    for (;;) {
      queue_cv_.wait_for(lock, std::chrono::milliseconds(50), [this] {
        return stop_ || !commands_.empty() || readyToProcess();
      });
      while (!commands_.empty()) {
        auto cmd = std::move(commands_.front());
        commands_.pop_front();
        lock.unlock();
        cmd();
        lock.lock();
      }
      if (!slam_) {
        if (!calibrationReady()) {
          if (stop_) break;
          continue;
        }
        lock.unlock();
        try {
          buildSystem();
        } catch (const std::exception& e) {
          RCLCPP_ERROR(get_logger(), "cannot start Kestrel: %s", e.what());
          lock.lock();
          if (stop_) break;
          continue;
        }
        lock.lock();
      }
      if (frames_.empty()) {
        if (stop_) break;
        continue;
      }
      // Wait until the IMU covers the frame (+20 ms, like run_vio) — unless shutting down, or
      // the IMU has been silent for a second (then process with what there is).
      const Frame& f = frames_.front();
      const double t = static_cast<double>(f.ns) * 1e-9;
      const bool covered = !imu_.empty() && imu_.back().t >= t + 0.02;
      const bool stalled = std::chrono::steady_clock::now() - last_input_ > std::chrono::seconds(1);
      if (!covered && !stop_ && !stalled) continue;
      Frame frame = std::move(frames_.front());
      frames_.pop_front();
      std::vector<kestrel::ImuSample> imu;
      while (!imu_.empty() && imu_.front().t <= t + 0.02) {
        imu.push_back(imu_.front());
        imu_.pop_front();
      }
      cv::Mat mask;
      if (const auto it = masks_.find(frame.ns); it != masks_.end()) mask = it->second;
      bool laser = false;
      if (const auto it = laser_on_.find(frame.ns); it != laser_on_.end()) laser = it->second;
      const int queued = static_cast<int>(frames_.size());
      lock.unlock();
      process(frame, imu, mask, laser, queued);
      lock.lock();
    }
    lock.unlock();
    finishRun();
  }

  bool readyToProcess() const {
    return !frames_.empty() && !imu_.empty() &&
           imu_.back().t >= static_cast<double>(frames_.front().ns) * 1e-9 + 0.02;
  }

  bool calibrationReady() {
    if (calibration_ == "yaml") return !imu_frame_.empty() || !frames_.empty();
    return left_info_ && right_info_ && !imu_frame_.empty();
  }

  void buildSystem() {
    if (calibration_ == "camera_info") {
      sensor_msgs::msg::CameraInfo::ConstSharedPtr l, r;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        l = left_info_;
        r = right_info_;
      }
      const auto T_imu_left = lookup(imu_frame_, l->header.frame_id);
      const auto T_imu_right = lookup(imu_frame_, r->header.frame_id);
      if (!T_imu_left || !T_imu_right) throw std::runtime_error("waiting for camera ↔ IMU TF");
      config_.camera = cameraFromInfo(*l, *r, *T_imu_left, *T_imu_right, config_.camera);
      RCLCPP_INFO(get_logger(), "calibration from camera_info + TF (%s ↔ %s, %s)",
                  imu_frame_.c_str(), l->header.frame_id.c_str(), r->header.frame_id.c_str());
    }
    // base_link → IMU (body): from TF if the robot publishes it, else identity.
    if (!base_frame_.empty() && !imu_frame_.empty() && base_frame_ != imu_frame_) {
      if (const auto T = lookup(base_frame_, imu_frame_)) T_base_body_ = *T;
    }
    rebuildSystem();
  }

  void rebuildSystem() {
    slam_.reset();
    slam_ = std::make_unique<kestrel::SlamSystem>(config_);
    imu_params_ = kestrel::makeImuParams(config_.imu);
    RCLCPP_INFO(get_logger(), "SLAM started%s", config_.mapping.map_path.empty()
                                                     ? ""
                                                     : (" in map " + config_.mapping.map_path).c_str());
  }

  void process(const Frame& frame, const std::vector<kestrel::ImuSample>& imu, const cv::Mat& mask,
               bool laser, int queued) {
    const double t = static_cast<double>(frame.ns) * 1e-9;
    for (const auto& s : imu) slam_->addImu(s);
    if (laser) {  // laser-on frame in interleave mode: keep its IMU, skip its image
      publishStatus(t, nullptr, 0, queued, true);
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    const auto out = slam_->addStereo(t, frame.left, frame.right, mask);
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (!out) return;
    const auto& odo = out->odometry;
    if (odo.initialized) {
      trajectory_.push_back({t, odo.state.pose()});
      if (out->localized) trajectory_map_.push_back({t, out->T_map_body});
      // Snapshot for IMU-rate odometry.
      const auto& est = slam_->odometry().estimator();
      if (est.hasKeyframe()) {
        std::lock_guard<std::mutex> lock(prediction_mutex_);
        prediction_ = Prediction{est.keyframeTime(), est.keyframeState(), est.bias()};
      }
      publishFrame(t, *out);
    }
    publishStatus(t, &*out, ms, queued, false);
    if (odo.is_keyframe && t - last_map_publish_ >= map_period_s_) {
      last_map_publish_ = t;
      publishMap(t);
    }
  }

  // ------------------------------------------------------------------------------------------
  // Outputs
  // ------------------------------------------------------------------------------------------
  struct Prediction {
    double t;
    gtsam::NavState state;
    gtsam::imuBias::ConstantBias bias;
  };

  void publishImuRateOdometry(const kestrel::ImuSample& s, const builtin_interfaces::msg::Time& stamp) {
    std::optional<Prediction> p;
    {
      std::lock_guard<std::mutex> lock(prediction_mutex_);
      p = prediction_;
      pred_imu_.push_back(s);
      while (!pred_imu_.empty() && p && pred_imu_.front().t < p->t - 0.05) pred_imu_.pop_front();
      if (!p || !imu_params_) return;
    }
    gtsam::PreintegratedCombinedMeasurements pim(imu_params_, p->bias);
    std::vector<kestrel::ImuSample> samples;
    {
      std::lock_guard<std::mutex> lock(prediction_mutex_);
      samples.assign(pred_imu_.begin(), pred_imu_.end());
    }
    if (s.t <= p->t || kestrel::integrateImu(samples, p->t, s.t, &pim) <= 0) return;
    const gtsam::NavState now_state = pim.predict(p->state, p->bias);
    const gtsam::Pose3 T_odom_base = now_state.pose() * T_base_body_.inverse();
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose = toPoseMsg(T_odom_base);
    // Velocity in the child (base) frame, as nav_msgs/Odometry specifies.
    const gtsam::Vector3 v_body = now_state.attitude().unrotate(now_state.velocity());
    const gtsam::Vector3 v_base = T_base_body_.rotation().rotate(v_body);
    odom.twist.twist.linear.x = v_base.x();
    odom.twist.twist.linear.y = v_base.y();
    odom.twist.twist.linear.z = v_base.z();
    const gtsam::Vector3 w_base = T_base_body_.rotation().rotate(
        gtsam::Vector3(s.gyr - p->bias.gyroscope()));
    odom.twist.twist.angular.x = w_base.x();
    odom.twist.twist.angular.y = w_base.y();
    odom.twist.twist.angular.z = w_base.z();
    odom_pub_->publish(odom);
    tf_broadcaster_->sendTransform(toTransform(stamp, odom_frame_, base_frame_, T_odom_base));
  }

  void publishFrame(double t, const kestrel::SlamSystem::Output& out) {
    const auto stamp = toStamp(t);
    if (out.localized) {
      tf_broadcaster_->sendTransform(toTransform(stamp, map_frame_, odom_frame_, out.T_map_odom));
      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = stamp;
      pose.header.frame_id = map_frame_;
      pose.pose = toPoseMsg(out.T_map_body * T_base_body_.inverse());
      pose_map_pub_->publish(pose);
    }
    if (out.odometry.is_keyframe && landmarks_pub_->get_subscription_count() > 0) {
      std::vector<std::pair<gtsam::Point3, float>> pts;
      for (const auto& [id, p] : slam_->odometry().estimator().landmarksInWindow()) pts.emplace_back(p, 1.0f);
      landmarks_pub_->publish(toCloud(stamp, odom_frame_, pts, "intensity"));
    }
  }

  void publishMap(double t) {
    const auto stamp = toStamp(t);
    auto* lc = const_cast<kestrel::LoopCloser*>(slam_->loopCloser());
    if (!lc) return;
    // Keyframe path and pose graph (map frame).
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
    if (graph_pub_->get_subscription_count() > 0) {
      graph_pub_->publish(poseGraphMarkers(stamp, map_frame_, centres, lc->loops()));
    }
    if (!lc->hasVoxels()) return;
    const auto snap = lc->voxelSnapshot();
    changes_appeared_ = snap.appeared;
    changes_disappeared_ = snap.disappeared;
    occupied_voxels_ = static_cast<int>(snap.occupied.size());
    grid_pub_->publish(toGrid(stamp, map_frame_, snap.grid));
    if (!snap.events.empty()) changes_pub_->publish(changeMarkers(stamp, map_frame_, snap.events, snap.voxel_size, change_id_));
    if (voxels_pub_->get_subscription_count() > 0) {
      std::vector<std::pair<gtsam::Point3, float>> v;
      v.reserve(snap.occupied.size());
      for (const auto& p : snap.occupied) v.emplace_back(p, static_cast<float>(p.z() - snap.grid.floor_z));
      voxels_pub_->publish(toCloud(stamp, map_frame_, v, "height"));
    }
    if (points_pub_->get_subscription_count() > 0) {
      std::vector<std::pair<gtsam::Point3, float>> pts;
      for (const auto& mp : lc->mapPoints()) pts.emplace_back(mp.p, mp.persistence);
      points_pub_->publish(toCloud(stamp, map_frame_, pts, "persistence"));
    }
    lc->pointCounts(&points_alive_, &points_pruned_);
  }

  void publishStatus(double t, const kestrel::SlamSystem::Output* out, double ms, int queued,
                     bool laser) {
    kestrel_interfaces::msg::Status s;
    s.header.stamp = toStamp(t);
    s.header.frame_id = map_frame_;
    s.laser_frame_skipped = laser;
    s.queue_frames = queued;
    s.frame_ms = ms;
    s.latency_ms = (now() - rclcpp::Time(s.header.stamp, get_clock()->get_clock_type())).seconds() * 1e3;
    if (out) {
      s.initialized = out->odometry.initialized;
      s.localized = out->localized;
      s.keyframe = out->odometry.is_keyframe;
      s.reset = out->odometry.reset;
      s.landmarks_in_window = out->odometry.landmarks_in_window;
      s.outliers = static_cast<int>(out->odometry.outlier_ids.size());
      s.solve_ms = out->odometry.solve_ms;
      s.tracked_features = static_cast<int>(slam_->odometry().lastFrame().features.size());
      keyframes_ += out->odometry.is_keyframe;
    }
    s.keyframes = keyframes_;
    if (const auto* lc = slam_ ? slam_->loopCloser() : nullptr) s.loops = static_cast<int>(lc->loops().size());
    s.occupied_voxels = occupied_voxels_;
    s.changes_appeared = changes_appeared_;
    s.changes_disappeared = changes_disappeared_;
    s.map_points_alive = points_alive_;
    s.map_points_pruned = points_pruned_;
    status_pub_->publish(s);
  }

  /// End of the run (shutdown): wait for loop closure, write trajectories / the map if asked.
  void finishRun() {
    if (!slam_) return;
    slam_->finish();
    if (!trajectory_dir_.empty()) {
      fs::create_directories(trajectory_dir_);
      writeTum(fs::path(trajectory_dir_) / "estimate.tum", trajectory_);
      writeTum(fs::path(trajectory_dir_) / "estimate_map.tum", trajectory_map_);
      std::vector<std::pair<double, gtsam::Pose3>> kfs;
      if (const auto* lc = slam_->loopCloser()) {
        for (const auto& [id, kt, pose] : lc->keyframePoses()) kfs.emplace_back(kt, pose);
      }
      writeTum(fs::path(trajectory_dir_) / "keyframes_map.tum", kfs);
      RCLCPP_INFO(get_logger(), "trajectories written to %s", trajectory_dir_.c_str());
    }
    if (!save_map_on_exit_.empty()) {
      try {
        slam_->saveMap(save_map_on_exit_, "ros");
        RCLCPP_INFO(get_logger(), "map saved to %s", save_map_on_exit_.c_str());
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "saving the map failed: %s", e.what());
      }
    }
  }

  void checkIdle() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (last_input_.time_since_epoch().count() == 0 || !frames_.empty()) return;
    if (std::chrono::steady_clock::now() - last_input_ > std::chrono::duration<double>(exit_after_idle_s_)) {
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
      RCLCPP_WARN(get_logger(), "TF %s → %s: %s", target.c_str(), source.c_str(), e.what());
      return std::nullopt;
    }
  }

  void installLogSink() {
    const rclcpp::Logger logger = get_logger().get_child("core");
    kestrel::setLogSink([logger](kestrel::LogLevel level, const char*, int, const std::string& msg) {
      switch (level) {
        case kestrel::LogLevel::kDebug:
          RCLCPP_DEBUG(logger, "%s", msg.c_str());
          break;
        case kestrel::LogLevel::kInfo:
          RCLCPP_INFO(logger, "%s", msg.c_str());
          break;
        case kestrel::LogLevel::kWarn:
          RCLCPP_WARN(logger, "%s", msg.c_str());
          break;
        case kestrel::LogLevel::kError:
          RCLCPP_ERROR(logger, "%s", msg.c_str());
          break;
      }
    });
  }

  // Parameters
  std::string config_file_, calibration_, left_topic_, right_topic_, left_info_topic_,
      right_info_topic_, imu_topic_, mask_topic_, metadata_topic_, laser_key_, map_frame_,
      odom_frame_, base_frame_, imu_frame_, load_map_, save_map_on_exit_, trajectory_dir_;
  bool reliable_ = true, deterministic_ = false;
  double map_period_s_ = 2.0, exit_after_idle_s_ = 0.0;
  kestrel::Config config_;

  // ROS
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  message_filters::Subscriber<Image> left_sub_, right_sub_;
  std::unique_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<Image, Image>>> sync_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Image>::SharedPtr mask_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_sub_, right_info_sub_;
#ifdef KESTREL_WITH_ORBBEC
  rclcpp::Subscription<orbbec_camera_msgs::msg::Metadata>::SharedPtr metadata_sub_;
  bool warned_laser_key_ = false;
#endif
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr landmarks_pub_, voxels_pub_, points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr changes_pub_, graph_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<kestrel_interfaces::msg::Status>::SharedPtr status_pub_;
  rclcpp::Service<kestrel_interfaces::srv::SaveMap>::SharedPtr save_srv_;
  rclcpp::Service<kestrel_interfaces::srv::LoadMap>::SharedPtr load_srv_;
  rclcpp::Service<kestrel_interfaces::srv::ResetMap>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr idle_timer_;

  // Input queues (guarded by queue_mutex_)
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<Frame> frames_;
  std::deque<kestrel::ImuSample> imu_;
  std::map<int64_t, cv::Mat> masks_;
  std::map<int64_t, bool> laser_on_;
  std::deque<std::function<void()>> commands_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr left_info_, right_info_;
  std::string camera_frame_;
  std::chrono::steady_clock::time_point last_input_{};
  bool stop_ = false;
  std::thread worker_;

  // Worker state
  std::unique_ptr<kestrel::SlamSystem> slam_;
  gtsam::Pose3 T_base_body_;
  std::vector<std::pair<double, gtsam::Pose3>> trajectory_, trajectory_map_;
  double last_map_publish_ = -1e18;
  int keyframes_ = 0, occupied_voxels_ = 0, changes_appeared_ = 0, changes_disappeared_ = 0;
  int points_alive_ = 0, points_pruned_ = 0;
  uint64_t change_id_ = 0;

  // IMU-rate prediction (guarded by prediction_mutex_)
  std::mutex prediction_mutex_;
  std::optional<Prediction> prediction_;
  std::deque<kestrel::ImuSample> pred_imu_;
  kestrel::ImuParamsPtr imu_params_;
};

}  // namespace kestrel_ros

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(kestrel_ros::KestrelNode)
