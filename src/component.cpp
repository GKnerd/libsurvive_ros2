// Copyright 2022 Andrew Symington
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// C++ system
#include <chrono>
#include <cinttypes>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// Other
#include "libsurvive_ros2/component.hpp"
#include "rclcpp_components/register_node_macro.hpp"


// Scale factor to move from G to m/s^2.
constexpr double SI_GRAVITY = 9.80665;

// IMU samples held for publishing, about 0.3 s at 14 trackers. The oldest are dropped beyond it.
constexpr size_t IMU_QUEUE_SIZE = 1000;

// Delay before checking the reference base station, to let the base stations be seen.
constexpr double REFERENCE_CHECK_DELAY = 15.0;

// We can only ever load one version of the driver, so we store a pointer to the instance of the
// driver here, so the IMU callback can push data to it.
libsurvive_ros2::Component * _singleton = nullptr;

// Routes libsurvive's own logging into the ROS logger, so it is not split across two sinks.
static void log_func(
  SurviveSimpleContext * /*actx*/, SurviveLogLevel level, const char * msg)
{
  if (_singleton == nullptr) {
    return;
  }
  switch (level) {
    case SURVIVE_LOG_LEVEL_ERROR:
      RCLCPP_ERROR(_singleton->get_logger(), "%s", msg);
      break;
    case SURVIVE_LOG_LEVEL_WARNING:
      RCLCPP_WARN(_singleton->get_logger(), "%s", msg);
      break;
    default:
      RCLCPP_INFO(_singleton->get_logger(), "%s", msg);
      break;
  }
}

static void imu_func(
  SurviveObject * so, int mask, const FLT * accelgyromag, uint32_t rawtime, int id)
{
  if (_singleton) {
    survive_default_imu_process(so, mask, accelgyromag, rawtime, id);
    FLT timecode = SurviveSensorActivations_runtime(
      &so->activations, so->activations.last_imu) / FLT(1e6);
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.frame_id = std::string(so->serial_number) + "_imu";
    imu_msg.header.stamp = _singleton->get_ros_time("inertial", timecode);
    imu_msg.angular_velocity.x = accelgyromag[3];
    imu_msg.angular_velocity.y = accelgyromag[4];
    imu_msg.angular_velocity.z = accelgyromag[5];
    imu_msg.linear_acceleration.x = accelgyromag[0] * SI_GRAVITY;
    imu_msg.linear_acceleration.y = accelgyromag[1] * SI_GRAVITY;
    imu_msg.linear_acceleration.z = accelgyromag[2] * SI_GRAVITY;
    _singleton->publish_imu(imu_msg);
  }
}

static void ros_from_pose(
  geometry_msgs::msg::Transform * const tx, const SurvivePose & pose)
{
  tx->translation.x = pose.Pos[0];
  tx->translation.y = pose.Pos[1];
  tx->translation.z = pose.Pos[2];
  tx->rotation.w = pose.Rot[0];
  tx->rotation.x = pose.Rot[1];
  tx->rotation.y = pose.Rot[2];
  tx->rotation.z = pose.Rot[3];
}

namespace libsurvive_ros2
{

Component::Component(const rclcpp::NodeOptions & options)
: Node("libsurvive_ros2", options),
  actx_(nullptr),
  tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this)),
  tf_static_broadcaster_(std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this))
{
  // Store the instance globally to be used by a C callback.
  _singleton = this;

  // Global parameters
  this->declare_parameter("tracking_frame", "libsurvive_frame");
  this->get_parameter("tracking_frame", tracking_frame_);
  this->declare_parameter("lighthouse_period", 4.0);
  this->get_parameter("lighthouse_period", lighthouse_period_);

  // Setup topic for IMU.
  std::string imu_topic;
  this->declare_parameter("imu_topic", "imu");
  this->get_parameter("imu_topic", imu_topic);
  // Best-effort, so a slow subscriber never backs up the IMU thread.
  imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
    imu_topic, rclcpp::SensorDataQoS());
  imu_thread_ = std::thread(&Component::publish_imu_loop, this);

  // Setup topic for joystick.
  std::string joy_topic;
  this->declare_parameter("joy_topic", "joy");
  this->get_parameter("joy_topic", joy_topic);
  joy_publisher_ = this->create_publisher<sensor_msgs::msg::Joy>(joy_topic, 10);

  // Setup topic for configuration.
  std::string cfg_topic;
  this->declare_parameter("cfg_topic", "cfg");
  this->get_parameter("cfg_topic", cfg_topic);
  cfg_publisher_ = this->create_publisher<diagnostic_msgs::msg::KeyValue>(cfg_topic, 10);

  // Setup driver parameters.
  std::string driver_args;
  this->declare_parameter("driver_args", "");
  this->get_parameter("driver_args", driver_args);
  RCLCPP_INFO(this->get_logger(), "Driver arguments: '%s'", driver_args.c_str());

  // libsurvive parses from argv[1], so a program name is prepended or the first token is lost.
  // The tokens are owned by the node because libsurvive retains pointers into the argv it is
  // given, and the pointers are only taken once the vector has stopped growing.
  driver_tokens_.emplace_back("libsurvive_ros2");
  std::stringstream driver_ss(driver_args);
  std::string token;
  while (getline(driver_ss, token, ' ')) {
    if (!token.empty()) {
      driver_tokens_.emplace_back(token);
    }
  }
  std::vector<const char *> args;
  args.reserve(driver_tokens_.size());
  for (const std::string & driver_token : driver_tokens_) {
    args.emplace_back(driver_token.c_str());
  }

  // Try and initialize survive with the arguments supplied.
  actx_ = survive_simple_init_with_logger(
    args.size(), const_cast<char **>(args.data()), log_func);
  if (actx_ == nullptr) {
    RCLCPP_FATAL(this->get_logger(), "Could not initialize the libsurvive context");
    return;
  }

  // libsurvive silently ignores a reference base station it cannot see, so check it once the
  // base stations have had a chance to be seen.
  reference_check_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(REFERENCE_CHECK_DELAY),
    std::bind(&Component::check_reference_basestation, this));

  // Setup callback for reading IMU data.
  SurviveContext * ctx = survive_simple_get_ctx(actx_);
  survive_install_imu_fn(ctx, imu_func);

  // Initialize the survive thread.
  survive_simple_start_thread(actx_);

  // Start the work thread
  worker_thread_ = std::thread(&Component::work, this);
}

Component::~Component()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up.");
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }

  RCLCPP_INFO(this->get_logger(), "Shutting down libsurvive driver");
  if (actx_) {
    survive_simple_close(actx_);
  }

  // libsurvive is closed, so imu_func can no longer enqueue samples.
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_running_ = false;
  }
  imu_cv_.notify_one();
  if (imu_thread_.joinable()) {
    imu_thread_.join();
  }

  RCLCPP_INFO(this->get_logger(), "Clearing singleton instance");
  _singleton = nullptr;
}

// Returns stamp, or now if stamp lies after now.
static rclcpp::Time clamp_to_now(const rclcpp::Time & stamp, const rclcpp::Time & now)
{
  // Compared as nanoseconds, since stamp and now carry different clock types.
  return stamp.nanoseconds() > now.nanoseconds() ? now : stamp;
}

rclcpp::Time Component::get_ros_time(const std::string & /*str*/, FLT timecode)
{
  rclcpp::Time stamp =
    rclcpp::Time() + rclcpp::Duration(std::chrono::duration<double>(timecode));
  rclcpp::Time now = this->get_clock()->now();
  rclcpp::Time clamped = clamp_to_now(stamp, now);
  if (clamped.nanoseconds() != stamp.nanoseconds()) {
    uint64_t count = ++clamped_stamps_;
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "%" PRIu64 " stamps were later than the node clock and set to it, latest by %.3f ms",
      count, (stamp.nanoseconds() - now.nanoseconds()) * 1e-6);
  }
  return clamped;
}

void Component::check_reference_basestation()
{
  reference_check_timer_->cancel();
  SurviveContext * ctx = survive_simple_get_ctx(actx_);
  uint32_t reference = survive_configi(ctx, "reference-basestation", SC_GET, 0);
  if (reference == 0) {
    return;
  }
  for (int lh = 0; lh < ctx->activeLighthouses; lh++) {
    if (ctx->bsd[lh].OOTXSet && ctx->bsd[lh].BaseStationID == reference) {
      return;
    }
  }
  RCLCPP_ERROR(
    this->get_logger(),
    "reference-basestation %u (0x%08x) is not visible, so %s is anchored to an arbitrary base "
    "station and will not reproduce across runs", reference, reference, tracking_frame_.c_str());
}

void Component::publish_imu(const sensor_msgs::msg::Imu & msg)
{
  // Called by libsurvive while it holds its context lock, so only enqueue here.
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_queue_.push_back(msg);
    if (imu_queue_.size() > IMU_QUEUE_SIZE) {
      imu_queue_.pop_front();
    }
  }
  imu_cv_.notify_one();
}

void Component::publish_imu_loop()
{
  std::deque<sensor_msgs::msg::Imu> batch;
  std::unique_lock<std::mutex> lock(imu_mutex_);
  while (imu_running_) {
    imu_cv_.wait(lock, [this] {return !imu_queue_.empty() || !imu_running_;});
    batch.swap(imu_queue_);
    lock.unlock();
    for (const sensor_msgs::msg::Imu & msg : batch) {
      imu_publisher_->publish(msg);
    }
    batch.clear();
    lock.lock();
  }
}

void Component::work()
{
  RCLCPP_INFO(this->get_logger(), "Start listening for events..");

  // Poll for events. libsurvive keeps only the newest pose per tracker, so every pending event is
  // handled before waiting again, and the poses collected meanwhile go out as one TF message.
  struct SurviveSimpleEvent event = {};
  std::vector<geometry_msgs::msg::TransformStamped> poses;
  while (rclcpp::ok()) {
    if (survive_simple_next_event(actx_, &event) == SurviveSimpleEventType_None) {
      if (!poses.empty()) {
        tf_broadcaster_->sendTransform(poses);
        poses.clear();
      }
      if (!survive_simple_wait_for_update(actx_)) {
        break;
      }
    } else if (event.event_type == SurviveSimpleEventType_Shutdown) {
      break;
    }

    // Business logic depends on the event type
    switch (event.event_type) {
      // TYPE: Pose update (limit to non-lighthouses only)
      case SurviveSimpleEventType_PoseUpdateEvent: {
          const struct SurviveSimplePoseUpdatedEvent * pose_event =
            survive_simple_get_pose_updated_event(&event);
          if (survive_simple_object_get_type(pose_event->object) !=
            SurviveSimpleObject_LIGHTHOUSE)
          {
            SurvivePose pose = {};
            auto timecode = survive_simple_object_get_latest_pose(pose_event->object, &pose);
            if (timecode > 0) {
              geometry_msgs::msg::TransformStamped pose_msg;
              pose_msg.header.stamp = this->get_ros_time("tracker", timecode);
              pose_msg.header.frame_id = tracking_frame_;
              pose_msg.child_frame_id = survive_simple_serial_number(pose_event->object);
              ros_from_pose(&pose_msg.transform, pose);
              poses.push_back(pose_msg);
            }
          }
          break;
        }

      // TYPE: Button update
      case SurviveSimpleEventType_ButtonEvent: {
          const struct SurviveSimpleButtonEvent * button_event = survive_simple_get_button_event(
            &event);
          auto obj = button_event->object;
          sensor_msgs::msg::Joy joy_msg;
          joy_msg.header.frame_id = survive_simple_serial_number(button_event->object);
          joy_msg.header.stamp = this->get_ros_time("button", button_event->time);
          joy_msg.axes.resize(SURVIVE_MAX_AXIS_COUNT * 2);
          joy_msg.buttons.resize(SURVIVE_BUTTON_MAX * 2);
          int64_t mask = survive_simple_object_get_button_mask(obj);
          mask |= (survive_simple_object_get_touch_mask(obj) << SURVIVE_BUTTON_MAX);
          for (int i = 0; i < SURVIVE_MAX_AXIS_COUNT * 2; i++) {
            joy_msg.axes[i] =
              static_cast<float>(survive_simple_object_get_input_axis(obj, (enum SurviveAxis)i));
          }
          for (int i = 0; i < mask && i < static_cast<int>(joy_msg.buttons.size()); i++) {
            joy_msg.buttons[i] = (mask >> i) & 1;
          }
          joy_publisher_->publish(joy_msg);
          break;
        }

      // TYPE: Configuration update
      case SurviveSimpleEventType_ConfigEvent: {
          const struct SurviveSimpleConfigEvent * config_event = survive_simple_get_config_event(
            &event);
          diagnostic_msgs::msg::KeyValue cfg_msg;
          cfg_msg.key = survive_simple_serial_number(config_event->object);
          cfg_msg.value = config_event->cfg;
          cfg_publisher_->publish(cfg_msg);
          break;
        }

      // TYPE: Device add event
      case SurviveSimpleEventType_DeviceAdded: {
          const struct SurviveSimpleObjectEvent * object_event = survive_simple_get_object_event(
            &event);
          RCLCPP_INFO(
            this->get_logger(), "A new device %s was added at time %lf",
            survive_simple_serial_number(object_event->object),
            this->get_ros_time("connect", object_event->time).seconds()
          );
          break;
        }

      // TYPE: no-op
      case SurviveSimpleEventType_None: {
          break;
        }

      // We should never get here.
      default:
        RCLCPP_WARN(this->get_logger(), "Unknown event");
        break;
    }

    // Always update the base stations
    auto time_now = this->get_clock()->now();
    if (time_now.seconds() - last_base_station_update_.seconds() > lighthouse_period_) {
      last_base_station_update_ = time_now;
      for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != 0;
        it = survive_simple_get_next_object(actx_, it))
      {
        if (survive_simple_object_get_type(it) == SurviveSimpleObject_LIGHTHOUSE) {
          SurvivePose pose = {};
          auto timecode = survive_simple_object_get_latest_pose(it, &pose);
          if (timecode > 0) {
            geometry_msgs::msg::TransformStamped pose_msg;
            pose_msg.header.stamp = this->get_ros_time("lighthouse", timecode);
            pose_msg.header.frame_id = tracking_frame_;
            pose_msg.child_frame_id = survive_simple_serial_number(it);
            ros_from_pose(&pose_msg.transform, pose);
            // /tf_static is latched, so only write when the pose actually changes.
            auto published = published_lighthouses_.find(pose_msg.child_frame_id);
            if (published == published_lighthouses_.end() ||
              published->second != pose_msg.transform)
            {
              tf_static_broadcaster_->sendTransform(pose_msg);
              published_lighthouses_[pose_msg.child_frame_id] = pose_msg.transform;
            }
          }
        }
      }
    }
  }
}

}  // namespace libsurvive_ros2

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(libsurvive_ros2::Component)
