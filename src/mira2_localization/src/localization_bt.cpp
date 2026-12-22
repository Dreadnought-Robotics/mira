#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/int16.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <chrono>
#include <thread>

// Pole ids used in the XML and on /activate_pole_approacher:
// 0 = approacher off, 1 = yellow, 2 = blue, 3 = red
static int pole_id(const std::string& cls)
{
  if (cls == "yellow_pole") return 1;
  if (cls == "blue_pole")   return 2;
  if (cls == "red_pole")    return 3;
  return 0;                                   // not a pole
}

static const char* pole_name(int id)
{
  switch (id) {
    case 1: return "yellow";
    case 2: return "blue";
    case 3: return "red";
    default: return "none";
  }
}

// PickSeenPole: boxes below this score only count if no pole reached it
static constexpr double MIN_SCORE = 0.5;

static constexpr int PWM_NEUTRAL = 1500;

// What the detection callback remembers about each pole (index 1..3; 0 unused).
struct PoleState
{
  double last_seen[4]  = { -1e9, -1e9, -1e9, -1e9 };  // seconds, last time seen
  double last_width[4] = { 0, 0, 0, 0 };              // box width (fraction) at that time

  // memory of the current/last search (reset when a SearchYaw starts)
  double search_start   = 0.0;
  double best_width_hi[4]  = { 0, 0, 0, 0 };  // widest box with score >= MIN_SCORE
  double best_width_any[4] = { 0, 0, 0, 0 };  // widest box, any score

  void reset_search(double now)
  {
    search_start = now;
    for (int i = 0; i < 4; ++i) { best_width_hi[i] = 0; best_width_any[i] = 0; }
  }
};

static void publish_int16(const rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr& pub, int v)
{
  std_msgs::msg::Int16 m;
  m.data = static_cast<int16_t>(v);
  pub->publish(m);
}

// ---------------------------------------------------------------------------
// Dive: same as the navigation task. Ask control_node to sink to 'depth' metres
// (/cmd/dive_to), stay RUNNING until /dive_done (true -> SUCCESS, false -> FAILURE).
class DiveToNode : public BT::StatefulActionNode
{
public:
  DiveToNode(const std::string& name, const BT::NodeConfig& config,
             rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub, int& result,
             rclcpp::Logger logger)
    : BT::StatefulActionNode(name, config), pub_(pub), result_(result), logger_(logger) {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<double>("depth", "metres below the surface") };
  }

  BT::NodeStatus onStart() override
  {
    double depth = 0.0;
    if (!getInput("depth", depth)) {
      RCLCPP_ERROR(logger_, "DiveTo: missing 'depth' port");
      return BT::NodeStatus::FAILURE;
    }
    result_ = -1;                       // forget any old answer
    std_msgs::msg::Float32 m;
    m.data = static_cast<float>(depth);
    pub_->publish(m);
    RCLCPP_INFO(logger_, "diving to %.2f m", depth);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (result_ == 1) { RCLCPP_INFO(logger_, "dive done");  return BT::NodeStatus::SUCCESS; }
    if (result_ == 0) { RCLCPP_ERROR(logger_, "dive failed"); return BT::NodeStatus::FAILURE; }
    return BT::NodeStatus::RUNNING;     // still sinking
  }

  void onHalted() override {}

private:
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_;
  int& result_;                         // -1 = no answer yet, 1 = done, 0 = failed
  rclcpp::Logger logger_;
};

// ---------------------------------------------------------------------------
// SearchYaw: yaw at 'yaw' PWM until 'target' is seen (SUCCESS) or 'seconds'
// pass (FAILURE). Yaw goes back to 1500 either way. While it runs, the detection
// callback records the widest box of every pole (used by PickSeenPole).
class SearchYawNode : public BT::StatefulActionNode
{
public:
  SearchYawNode(const std::string& name, const BT::NodeConfig& config,
                rclcpp::Node::SharedPtr node,
                rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr yaw_pub, PoleState& poles)
    : BT::StatefulActionNode(name, config), node_(node), yaw_pub_(yaw_pub), poles_(poles) {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("target", "pole id 1-3"),
             BT::InputPort<int>("yaw", 1560, "yaw PWM while searching (>1500 = right)"),
             BT::InputPort<double>("seconds", 15.0, "give up after this long") };
  }

  BT::NodeStatus onStart() override
  {
    if (!getInput("target", target_) || target_ < 1 || target_ > 3) {
      RCLCPP_ERROR(node_->get_logger(), "SearchYaw: 'target' must be 1, 2 or 3");
      return BT::NodeStatus::FAILURE;
    }
    int yaw = 1560;
    getInput("yaw", yaw);
    getInput("seconds", seconds_);

    poles_.reset_search(node_->now().seconds());
    publish_int16(yaw_pub_, yaw);
    RCLCPP_INFO(node_->get_logger(), "searching for %s pole: yaw %d for up to %.1f s",
                pole_name(target_), yaw, seconds_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    // seen since this search started?
    if (poles_.last_seen[target_] >= poles_.search_start) {
      publish_int16(yaw_pub_, PWM_NEUTRAL);
      RCLCPP_INFO(node_->get_logger(), "found %s pole, yaw 1500", pole_name(target_));
      return BT::NodeStatus::SUCCESS;
    }
    if (node_->now().seconds() - poles_.search_start > seconds_) {
      publish_int16(yaw_pub_, PWM_NEUTRAL);
      RCLCPP_INFO(node_->get_logger(), "%s pole not found in %.1f s, yaw 1500",
                  pole_name(target_), seconds_);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;     // keep yawing
  }

  void onHalted() override { publish_int16(yaw_pub_, PWM_NEUTRAL); }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr yaw_pub_;
  PoleState& poles_;
  int target_ = 0;
  double seconds_ = 15.0;
};

// ---------------------------------------------------------------------------
// ApproachPole: switch pole_approacher on for 'target' (it yaw-centres, then
// surges). SUCCESS once the target's box width reaches 'close_width'.
// Switches the approacher off (0) on success and when halted (target lost).
class ApproachPoleNode : public BT::StatefulActionNode
{
public:
  ApproachPoleNode(const std::string& name, const BT::NodeConfig& config,
                   rclcpp::Node::SharedPtr node,
                   rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr act_pub, PoleState& poles)
    : BT::StatefulActionNode(name, config), node_(node), act_pub_(act_pub), poles_(poles) {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("target", "pole id 1-3"),
             BT::InputPort<double>("close_width", 0.7,
                                   "SUCCESS when box width / image width reaches this") };
  }

  BT::NodeStatus onStart() override
  {
    if (!getInput("target", target_) || target_ < 1 || target_ > 3) {
      RCLCPP_ERROR(node_->get_logger(), "ApproachPole: 'target' must be 1, 2 or 3");
      return BT::NodeStatus::FAILURE;
    }
    getInput("close_width", close_width_);
    activate(target_);
    RCLCPP_INFO(node_->get_logger(), "approaching %s pole until width %.2f",
                pole_name(target_), close_width_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (poles_.last_width[target_] >= close_width_) {
      activate(0);
      RCLCPP_INFO(node_->get_logger(), "%s pole close (width %.2f), approacher off",
                  pole_name(target_), poles_.last_width[target_]);
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    activate(0);
    RCLCPP_INFO(node_->get_logger(), "approach of %s pole stopped, approacher off",
                pole_name(target_));
  }

private:
  void activate(int id)
  {
    std_msgs::msg::Int8 m;
    m.data = static_cast<int8_t>(id);
    act_pub_->publish(m);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr act_pub_;
  PoleState& poles_;
  int target_ = 0;
  double close_width_ = 0.7;
};

// ---------------------------------------------------------------------------
// ForwardFor / SwayFor: send 'value' on one channel for 'seconds', then 1500.
class TimedCommandNode : public BT::StatefulActionNode
{
public:
  TimedCommandNode(const std::string& name, const BT::NodeConfig& config,
                   rclcpp::Node::SharedPtr node,
                   rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr pub, std::string channel)
    : BT::StatefulActionNode(name, config), node_(node), pub_(pub), channel_(std::move(channel)) {}

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<int>("value", "PWM to send"),
             BT::InputPort<double>("seconds", "then back to 1500") };
  }

  BT::NodeStatus onStart() override
  {
    int value = PWM_NEUTRAL;
    if (!getInput("value", value) || !getInput("seconds", seconds_)) {
      RCLCPP_ERROR(node_->get_logger(), "%s: needs 'value' and 'seconds'", name().c_str());
      return BT::NodeStatus::FAILURE;
    }
    start_ = node_->now().seconds();
    publish_int16(pub_, value);
    RCLCPP_INFO(node_->get_logger(), "%s %d for %.1f s", channel_.c_str(), value, seconds_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (node_->now().seconds() - start_ >= seconds_) {
      publish_int16(pub_, PWM_NEUTRAL);
      RCLCPP_INFO(node_->get_logger(), "%s back to 1500", channel_.c_str());
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { publish_int16(pub_, PWM_NEUTRAL); }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr pub_;
  std::string channel_;
  double seconds_ = 0.0;
  double start_ = 0.0;
};

// ---------------------------------------------------------------------------
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("localization_bt");

  auto arm_pub      = node->create_publisher<std_msgs::msg::Bool>("/cmd/arm", 10);
  auto dive_to_pub  = node->create_publisher<std_msgs::msg::Float32>("/cmd/dive_to", 10);
  auto forward_pub  = node->create_publisher<std_msgs::msg::Int16>("/cmd/forward", 10);
  auto sway_pub     = node->create_publisher<std_msgs::msg::Int16>("/cmd/sway", 10);
  auto yaw_pub      = node->create_publisher<std_msgs::msg::Int16>("/cmd/yaw", 10);
  auto approach_pub = node->create_publisher<std_msgs::msg::Int8>("/activate_pole_approacher", 10);

  // ---- detection state (updated from /vision/detections) --------------------
  // For each pole colour in a message, only its highest-score box is used.
  PoleState poles;

  auto det_sub = node->create_subscription<vision_msgs::msg::Detection2DArray>(
    "/vision/detections", 10,
    [&](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
      double now = node->now().seconds();
      double best_score[4] = { -1, -1, -1, -1 };
      double best_width[4] = { 0, 0, 0, 0 };
      for (const auto& det : msg->detections) {
        if (det.results.empty()) continue;
        int id = pole_id(det.results[0].hypothesis.class_id);
        if (id == 0) continue;
        double score = det.results[0].hypothesis.score;
        if (score > best_score[id]) {
          best_score[id] = score;
          best_width[id] = det.bbox.size_x;    // fraction of the image width
        }
      }
      for (int id = 1; id <= 3; ++id) {
        if (best_score[id] < 0) continue;      // this colour not in the message
        poles.last_seen[id]  = now;
        poles.last_width[id] = best_width[id];
        // search memory: widest box of each pole (overall, and with a good score)
        poles.best_width_any[id] = std::max(poles.best_width_any[id], best_width[id]);
        if (best_score[id] >= MIN_SCORE)
          poles.best_width_hi[id] = std::max(poles.best_width_hi[id], best_width[id]);
      }
    });

  // ---- dive answer from control_node (-1 none yet, 1 done, 0 failed) --------
  int dive_result = -1;
  auto dive_done_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/dive_done", 10,
    [&](const std_msgs::msg::Bool::SharedPtr msg) { dive_result = msg->data ? 1 : 0; });

  auto publish_bool = [&](rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub, bool v) {
    std_msgs::msg::Bool m;
    m.data = v;
    pub->publish(m);
  };

  BT::BehaviorTreeFactory factory;

  // ---- start / end ------------------------------------------------------------
  factory.registerSimpleAction("Arm", [&](BT::TreeNode&) {
    publish_bool(arm_pub, true);
    RCLCPP_INFO(node->get_logger(), "armed");
    return BT::NodeStatus::SUCCESS;
  });

  factory.registerSimpleAction("Disarm", [&](BT::TreeNode&) {
    publish_bool(arm_pub, false);
    RCLCPP_INFO(node->get_logger(), "all poles done: DISARMED");
    return BT::NodeStatus::SUCCESS;
  });

  factory.registerBuilder<DiveToNode>("DiveTo",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<DiveToNode>(name, config, dive_to_pub, dive_result,
                                          node->get_logger());
    });

  // ---- search -----------------------------------------------------------------
  factory.registerBuilder<SearchYawNode>("SearchYaw",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<SearchYawNode>(name, config, node, yaw_pub, poles);
    });

  // PickSeenPole: widest pole seen during the last search. Boxes with score
  // < MIN_SCORE only count if no pole reached MIN_SCORE. FAILURE if none seen.
  factory.registerSimpleAction("PickSeenPole",
    [&](BT::TreeNode& self) {
      bool any_good = false;
      for (int id = 1; id <= 3; ++id) if (poles.best_width_hi[id] > 0) any_good = true;
      const double* widths = any_good ? poles.best_width_hi : poles.best_width_any;

      int pick = 0;
      for (int id = 1; id <= 3; ++id)
        if (widths[id] > 0 && (pick == 0 || widths[id] > widths[pick])) pick = id;

      if (pick == 0) {
        RCLCPP_INFO(node->get_logger(), "no pole seen during the search");
        return BT::NodeStatus::FAILURE;
      }
      self.setOutput("pole", pick);
      RCLCPP_INFO(node->get_logger(), "going near the %s pole (widest seen, %.2f)",
                  pole_name(pick), widths[pick]);
      return BT::NodeStatus::SUCCESS;
    },
    { BT::OutputPort<int>("pole", "id of the widest pole seen during the last search") });

  // ---- approach ---------------------------------------------------------------
  factory.registerSimpleCondition("IsPoleSeen",
    [&](BT::TreeNode& self) {
      int target = 0;
      double lost_timeout = 1.0;
      self.getInput("target", target);
      self.getInput("lost_timeout", lost_timeout);
      if (target < 1 || target > 3) return BT::NodeStatus::FAILURE;
      bool seen = (node->now().seconds() - poles.last_seen[target]) < lost_timeout;
      return seen ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    },
    { BT::InputPort<int>("target", "pole id 1-3"),
      BT::InputPort<double>("lost_timeout", 1.0, "seen within this many seconds") });

  factory.registerBuilder<ApproachPoleNode>("ApproachPole",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<ApproachPoleNode>(name, config, node, approach_pub, poles);
    });

  // ---- timed moves --------------------------------------------------------------
  factory.registerBuilder<TimedCommandNode>("ForwardFor",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<TimedCommandNode>(name, config, node, forward_pub, "forward");
    });

  factory.registerBuilder<TimedCommandNode>("SwayFor",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<TimedCommandNode>(name, config, node, sway_pub, "sway");
    });

  std::string xml_path = ament_index_cpp::get_package_share_directory("mira2_localization")
                         + "/bt_xml/localization.xml";
  RCLCPP_INFO(node->get_logger(), "tree file: %s", xml_path.c_str());

  while (rclcpp::ok() && (arm_pub->get_subscription_count() == 0 ||
                          dive_to_pub->get_subscription_count() == 0 ||
                          forward_pub->get_subscription_count() == 0 ||
                          yaw_pub->get_subscription_count() == 0))
  {
    RCLCPP_INFO_ONCE(node->get_logger(), "waiting for control node (needs /cmd/yaw)...");
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  auto tree = factory.createTreeFromFile(xml_path);

  // Manual tick loop: spin first so detection callbacks update the state,
  // then tick the tree once. (tickWhileRunning would never process callbacks.)
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    exec.spin_some();
    status = tree.tickOnce();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  rclcpp::shutdown();
  return 0;
}
