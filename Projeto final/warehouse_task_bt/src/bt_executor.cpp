#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/loggers/bt_cout_logger.h"
#include "behaviortree_cpp_v3/loggers/bt_zmq_publisher.h"
#include "rclcpp/rclcpp.hpp"
#include "warehouse_task_bt/srv/bt_step.hpp"

using namespace std::chrono_literals;
using BtStep = warehouse_task_bt::srv::BtStep;

namespace {

BT::NodeStatus to_bt_status(uint8_t code) {
  if (code == 1) {
    return BT::NodeStatus::SUCCESS;
  }
  if (code == 2) {
    return BT::NodeStatus::RUNNING;
  }
  return BT::NodeStatus::FAILURE;
}

class RosBtBridge {
public:
  explicit RosBtBridge(const rclcpp::Node::SharedPtr& node) : node_(node) {
    client_ = node_->create_client<BtStep>("/warehouse_bt/step");
  }

  bool wait_ready() {
    while (rclcpp::ok() && !client_->wait_for_service(500ms)) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 3000,
        "Aguardando servico /warehouse_bt/step do planejador...");
    }
    return rclcpp::ok();
  }

  BT::NodeStatus call(const std::string& name, const std::string& action) {
    if (!rclcpp::ok() || !client_->service_is_ready()) {
      return BT::NodeStatus::FAILURE;
    }
    auto req = std::make_shared<BtStep::Request>();
    req->name = name;
    req->action = action;
    auto future = client_->async_send_request(req);
    auto rc = rclcpp::spin_until_future_complete(node_, future, 5000ms);
    if (rc != rclcpp::FutureReturnCode::SUCCESS) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "Timeout chamando /warehouse_bt/step (%s:%s)", name.c_str(), action.c_str());
      return BT::NodeStatus::FAILURE;
    }
    return to_bt_status(future.get()->status);
  }

  rclcpp::Node::SharedPtr node() const { return node_; }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<BtStep>::SharedPtr client_;
};

class RemoteConditionNode : public BT::ConditionNode {
public:
  RemoteConditionNode(const std::string& name, const BT::NodeConfiguration& cfg,
                      std::shared_ptr<RosBtBridge> bridge, std::string skill_id)
    : BT::ConditionNode(name, cfg),
      bridge_(std::move(bridge)),
      skill_id_(std::move(skill_id)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override {
    return bridge_->call(skill_id_, "tick");
  }

private:
  std::shared_ptr<RosBtBridge> bridge_;
  std::string skill_id_;
};

class RemoteActionNode : public BT::StatefulActionNode {
public:
  RemoteActionNode(const std::string& name, const BT::NodeConfiguration& cfg,
                   std::shared_ptr<RosBtBridge> bridge, std::string skill_id)
    : BT::StatefulActionNode(name, cfg),
      bridge_(std::move(bridge)),
      skill_id_(std::move(skill_id)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus onStart() override {
    return bridge_->call(skill_id_, "start");
  }

  BT::NodeStatus onRunning() override {
    return bridge_->call(skill_id_, "tick");
  }

  void onHalted() override {
    (void)bridge_->call(skill_id_, "halt");
  }

private:
  std::shared_ptr<RosBtBridge> bridge_;
  std::string skill_id_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("warehouse_bt_executor");

  std::string default_xml =
    ament_index_cpp::get_package_share_directory("robot_control") +
    "/behavior_trees/task_planner.xml";
  node->declare_parameter<std::string>("bt_xml", default_xml);
  node->declare_parameter<bool>("groot", true);
  node->declare_parameter<int>("groot_pub_port", 1666);
  node->declare_parameter<int>("groot_srv_port", 1667);
  node->declare_parameter<double>("tick_hz", 5.0);

  const std::string bt_xml = node->get_parameter("bt_xml").as_string();
  const bool enable_groot = node->get_parameter("groot").as_bool();
  const int pub_port = node->get_parameter("groot_pub_port").as_int();
  const int srv_port = node->get_parameter("groot_srv_port").as_int();
  const double tick_hz = std::max(2.0, node->get_parameter("tick_hz").as_double());

  auto bridge = std::make_shared<RosBtBridge>(node);
  if (!bridge->wait_ready()) {
    rclcpp::shutdown();
    return 0;
  }

  BT::BehaviorTreeFactory factory;
  const std::vector<std::string> conditions = {
    "IsRestartRequested",
    "IsChallengeFinished",
    "IsPlanUpToDate",
    "IsAlreadyAtStation",
  };
  for (const auto& cid : conditions) {
    factory.registerBuilder<RemoteConditionNode>(
      cid, [bridge, cid](const std::string& n, const BT::NodeConfiguration& c) {
        return std::make_unique<RemoteConditionNode>(n, c, bridge, cid);
      });
  }

  const std::vector<std::string> actions = {
    "PerformRestart",
    "WaitMissionAndNav",
    "StartChallenge",
    "FetchAndSubmitPlan",
    "ConfirmReplanIfDynamic",
    "SelectNextTask",
    "RequestStationNav",
    "NavigateToStation",
    "WaitEvaluatorArrived",
    "CompleteCurrentTask",
  };
  for (const auto& aid : actions) {
    factory.registerBuilder<RemoteActionNode>(
      aid, [bridge, aid](const std::string& n, const BT::NodeConfiguration& c) {
        return std::make_unique<RemoteActionNode>(n, c, bridge, aid);
      });
  }

  BT::Tree tree = factory.createTreeFromFile(bt_xml);
  BT::StdCoutLogger cout_logger(tree);
  cout_logger.setEnabled(false);

  std::unique_ptr<BT::PublisherZMQ> zmq_pub;
  if (enable_groot) {
    try {
      zmq_pub = std::make_unique<BT::PublisherZMQ>(
        tree, 25, static_cast<unsigned>(pub_port), static_cast<unsigned>(srv_port));
      RCLCPP_INFO(node->get_logger(),
                  "Groot ZMQ ativo nas portas %d/%d para monitorar a BT ao vivo.",
                  pub_port, srv_port);
    } catch (const std::exception& exc) {
      RCLCPP_WARN(node->get_logger(),
                  "Groot ZMQ indisponivel (%s); seguindo execucao da BT sem ZMQ.",
                  exc.what());
    }
  }

  RCLCPP_INFO(node->get_logger(),
              "Behavior Tree carregada (%s) e rodando a %.1f Hz.",
              bt_xml.c_str(), tick_hz);

  rclcpp::Rate rate(tick_hz);
  while (rclcpp::ok()) {
    tree.tickRoot();
    rclcpp::spin_some(node);
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}
