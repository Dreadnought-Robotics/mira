#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int16.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <chrono>
#include <thread>

// A detection of a class counts as "present" if it was seen within this many
// seconds. Debounces single-frame YOLO dropouts so modes don't thrash.
static constexpr double DETECT_TIMEOUT = 1.0;

// After a flare disappears, gate mode is blocked until the flare has been gone
// this long (so we sit idle re-checking for the flare first).
static constexpr double FLARE_CLEAR_TIME = 5.0;

// which behaviour is currently switched on (kept in the leaf's memory so the
// Enter* actions publish only on a transition, not every tick)
enum class Mode { NONE, FLARE, GATE, IDLE };

// A mode-switch leaf that legally returns RUNNING (a SyncAction cannot).
// It runs a user-supplied action (which publishes only on a real transition)
// and then holds RUNNING so its ReactiveSequence branch stays active while the
// condition above it keeps succeeding.
class EnterModeNode : public BT::StatefulActionNode
{
public:
  EnterModeNode(const std::string& name, const BT::NodeConfig& config,
                std::function<void()> action)
    : BT::StatefulActionNode(name, config), action_(std::move(action)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus onStart() override { action_(); return BT::NodeStatus::RUNNING; }
  BT::NodeStatus onRunning() override { action_(); return BT::NodeStatus::RUNNING; }
  void onHalted() override {}

private:
  std::function<void()> action_;
};

// Dive: ask control_node to sink to 'depth' metres (/cmd/dive_to), then stay
// RUNNING until it answers on /dive_done (true -> SUCCESS, false -> FAILURE).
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

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("navigation_bt");

  auto arm_pub            = node->create_publisher<std_msgs::msg::Bool>("/cmd/arm", 10);
  auto dive_to_pub        = node->create_publisher<std_msgs::msg::Float32>("/cmd/dive_to", 10);
  auto forward_pub        = node->create_publisher<std_msgs::msg::Int16>("/cmd/forward", 10);
  auto flare_pub          = node->create_publisher<std_msgs::msg::Bool>("/activate_flare_avoider", 10);
  auto gate_pub           = node->create_publisher<std_msgs::msg::Bool>("/activate_gate_approacher", 10);
  auto sway_pub           = node->create_publisher<std_msgs::msg::Int16>("/cmd/sway", 10);

  // ---- detection state (updated from /detections) --------------------------
  double last_flare = -1e9;   // seconds; last time an orange_flare was seen
  double last_gate  = -1e9;   // seconds; last time a gate was seen

  auto det_sub = node->create_subscription<vision_msgs::msg::Detection2DArray>(
    "/vision/detections", 10,
    [&](const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
      double now = node->now().seconds();
      for (const auto& det : msg->detections) {
        if (det.results.empty()) continue;
        const std::string& cls = det.results[0].hypothesis.class_id;
        if (cls == "orange_flare") last_flare = now;
        else if (cls == "gate") last_gate = now;
      }
    });

  // ---- dive answer from control_node (-1 none yet, 1 done, 0 failed) --------
  int dive_result = -1;
  auto dive_done_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/dive_done", 10,
    [&](const std_msgs::msg::Bool::SharedPtr msg) { dive_result = msg->data ? 1 : 0; });

  auto flare_present = [&]() { return (node->now().seconds() - last_flare) < DETECT_TIMEOUT; };
  auto gate_present  = [&]() { return (node->now().seconds() - last_gate)  < DETECT_TIMEOUT; };

  // shared "which mode am I in" memory for the Enter* leaves
  Mode mode = Mode::NONE;

  auto publish_bool = [&](rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub, bool v) {
    std_msgs::msg::Bool m;
    m.data = v;
    pub->publish(m);
  };

  BT::BehaviorTreeFactory factory;

  // ---- startup / one-shot actions ------------------------------------------
  factory.registerSimpleAction("Arm", [&](BT::TreeNode&) {
    publish_bool(arm_pub, true);
    RCLCPP_INFO(node->get_logger(), "armed");
    return BT::NodeStatus::SUCCESS;
  });

  factory.registerBuilder<DiveToNode>("DiveTo",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<DiveToNode>(name, config, dive_to_pub, dive_result,
                                          node->get_logger());
    });

  factory.registerSimpleAction("SetForward",
    [&](BT::TreeNode& self) {
      int v = 0;
      if (!self.getInput("value", v)) {
        RCLCPP_ERROR(node->get_logger(), "SetForward: missing 'value' port");
        return BT::NodeStatus::FAILURE;
      }
      std_msgs::msg::Int16 msg;
      msg.data = static_cast<int16_t>(v);
      forward_pub->publish(msg);
      RCLCPP_INFO(node->get_logger(), "forward %d", v);
      return BT::NodeStatus::SUCCESS;
    },
    { BT::InputPort<int>("value") });

  factory.registerSimpleAction("Disarm", [&](BT::TreeNode&) {
    publish_bool(arm_pub, false);
    RCLCPP_INFO(node->get_logger(), "DISARMED (nothing detected for 5s)");
    return BT::NodeStatus::SUCCESS;
  });

  // ---- perception conditions -----------------------------------------------
  factory.registerSimpleCondition("IsFlareDetected", [&](BT::TreeNode&) {
    return flare_present() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });

  factory.registerSimpleCondition("IsGateDetected", [&](BT::TreeNode&) {
    return gate_present() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  });

  // SUCCESS only once the flare has been absent for 'seconds' seconds
  // (default FLARE_CLEAR_TIME, overridable from the XML).
  factory.registerSimpleCondition("IsFlareGoneFor5s",
    [&](BT::TreeNode& self) {
      double seconds = FLARE_CLEAR_TIME;
      self.getInput("seconds", seconds);
      double gone = node->now().seconds() - last_flare;
      return (gone >= seconds) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    },
    { BT::InputPort<double>("seconds", FLARE_CLEAR_TIME, "seconds the flare must stay gone") });

  // ---- mode switches (publish only on transition, then hold RUNNING) --------
  factory.registerBuilder<EnterModeNode>("EnterFlareMode",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<EnterModeNode>(name, config, [&]() {
        if (mode != Mode::FLARE) {
          publish_bool(flare_pub, true);
          publish_bool(gate_pub, false);
          mode = Mode::FLARE;
          RCLCPP_INFO(node->get_logger(), "-> FLARE mode (flare avoider on, gate off)");
        }
      });
    });

  factory.registerBuilder<EnterModeNode>("EnterGateMode",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<EnterModeNode>(name, config, [&]() {
        if (mode != Mode::GATE) {
          publish_bool(flare_pub, false);
          publish_bool(gate_pub, true);
          mode = Mode::GATE;
          RCLCPP_INFO(node->get_logger(), "-> GATE mode (gate approacher on, flare off)");
        }
      });
    });

  // Idle: nothing seen. Turn both behaviours off, stop any leftover sway, and
  // hold RUNNING so the tree keeps checking (never returns SUCCESS -> never exits/disarms).
  factory.registerBuilder<EnterModeNode>("EnterIdle",
    [&](const std::string& name, const BT::NodeConfig& config) {
      return std::make_unique<EnterModeNode>(name, config, [&]() {
        if (mode != Mode::IDLE) {
          publish_bool(flare_pub, false);
          publish_bool(gate_pub, false);
          std_msgs::msg::Int16 sway;
          sway.data = 1500;
          sway_pub->publish(sway);
          mode = Mode::IDLE;
          RCLCPP_INFO(node->get_logger(), "-> IDLE (both off, sway 1500)");
        }
      });
    });

  // default: the tree installed with this package (works on any machine);
  // optional first argument: a different tree file, e.g. a small test tree
  std::string xml_path = ament_index_cpp::get_package_share_directory("mira2_navigation")
                         + "/bt_xml/navigation.xml";
  if (argc >= 2) xml_path = argv[1];
  RCLCPP_INFO(node->get_logger(), "tree file: %s", xml_path.c_str());

  while (rclcpp::ok() && (arm_pub->get_subscription_count() == 0 ||
                          dive_to_pub->get_subscription_count() == 0 ||
                          forward_pub->get_subscription_count() == 0))
  {
    RCLCPP_INFO_ONCE(node->get_logger(), "waiting for control node...");
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  auto tree = factory.createTreeFromFile(xml_path);

  // Manual tick loop: spin first so detection callbacks update the flags,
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
