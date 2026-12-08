#include <iostream>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <behaviortree_cpp/bt_factory.h>


static const char* kHotelBehaviorTreeXml = R"(
<root BTCPP_format="4" main_tree_to_execute="HotelRoomCleaning">
  <BehaviorTree ID="HotelRoomCleaning">
    <Sequence name="MainCleaningWorkflow">
      <!-- 1. Перевірка подушок та простирадл -->
      <CheckBedding name="VerifyPillowsAndSheets" bedding_ok="{bedding_present}"/>

      <!-- 2. Перевірка плям та очищення (до 3 спроб) -->
      <Fallback name="StainHandlingFallback">
        <IsBedClean name="CheckStains" remaining_hardness="{stain_hardness}"/>
        <RetryUntilSuccessful num_attempts="3" name="ScrubStainMax3Times">
          <CleanStainAttempt name="ScrubStain" remaining_hardness="{stain_hardness}"/>
        </RetryUntilSuccessful>
      </Fallback>

      <!-- 3. Заміна білизни -->
      <ReplaceLinens name="PutFreshSheets"/>

      <!-- 4. Заміна ковдри залежно від сезону -->
      <Fallback name="SeasonalBlanketFallback">
        <Sequence name="WinterRoutine">
          <IsWinterSeason name="CheckIfWinter" season="{season}"/>
          <PutWinterDuvet name="PlaceWinterDuvet"/>
        </Sequence>
        <PutSummerBlanket name="PlaceSummerBlanket"/>
      </Fallback>
    </Sequence>
  </BehaviorTree>
</root>
)";

// --- Вузол перевірки наявності подушок/простирадл ---
class CheckBedding : public BT::ConditionNode {
public:
  CheckBedding(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<bool>("bedding_ok")};
  }

  BT::NodeStatus tick() override {
    bool ok = false;
    getInput("bedding_ok", ok);
    RCLCPP_INFO(rclcpp::get_logger("BT"), "[CheckBedding] Наявність подушок/простирадл: %s",
                ok ? "ТАК" : "НІ");
    return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// --- Вузол перевірки чистоти ліжка ---
class IsBedClean : public BT::ConditionNode {
public:
  IsBedClean(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<int>("remaining_hardness")};
  }

  BT::NodeStatus tick() override {
    int hardness = 0;
    getInput("remaining_hardness", hardness);
    if (hardness <= 0) {
      RCLCPP_INFO(rclcpp::get_logger("BT"), "[IsBedClean] Ліжко чисте.");
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(rclcpp::get_logger("BT"), "[IsBedClean] Виявлено пляму (складність=%d).", hardness);
    return BT::NodeStatus::FAILURE;
  }
};

// --- Дія: одна спроба очищення плями ---
class CleanStainAttempt : public BT::SyncActionNode {
public:
  CleanStainAttempt(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {BT::BidirectionalPort<int>("remaining_hardness")};
  }

  BT::NodeStatus tick() override {
    int hardness = 0;
    getInput("remaining_hardness", hardness);
    attempt_++;
    hardness--;
    setOutput("remaining_hardness", hardness);

    if (hardness <= 0) {
      RCLCPP_INFO(rclcpp::get_logger("BT"),
                  "[CleanStainAttempt] Спроба %d: пляму успішно очищено!", attempt_);
      return BT::NodeStatus::SUCCESS;
    }
    RCLCPP_WARN(rclcpp::get_logger("BT"),
                "[CleanStainAttempt] Спроба %d: пляма залишилась (залишок=%d).", attempt_, hardness);
    return BT::NodeStatus::FAILURE;
  }

private:
  int attempt_{0};
};

// --- Дія: заміна білизни ---
class ReplaceLinens : public BT::SyncActionNode {
public:
  ReplaceLinens(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override {
    RCLCPP_INFO(rclcpp::get_logger("BT"), "[ReplaceLinens] Застеляння чистих простирадл та наволочок.");
    return BT::NodeStatus::SUCCESS;
  }
};

// --- Умова перевірки зимового сезону ---
class IsWinterSeason : public BT::ConditionNode {
public:
  IsWinterSeason(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts() {
    return {BT::InputPort<std::string>("season")};
  }

  BT::NodeStatus tick() override {
    std::string season;
    getInput("season", season);
    return (season == "winter") ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// --- Дії вибору ковдри ---
class PutWinterDuvet : public BT::SyncActionNode {
public:
  PutWinterDuvet(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config) {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override {
    RCLCPP_INFO(rclcpp::get_logger("BT"), "[PutWinterDuvet] Розміщено теплу зимову ковдру.");
    return BT::NodeStatus::SUCCESS;
  }
};

class PutSummerBlanket : public BT::SyncActionNode {
public:
  PutSummerBlanket(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config) {}
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override {
    RCLCPP_INFO(rclcpp::get_logger("BT"), "[PutSummerBlanket] Розміщено легку літню ковдру.");
    return BT::NodeStatus::SUCCESS;
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hotel_bt_node");

  bool bedding_present = node->declare_parameter<bool>("bedding_present", true);
  int stain_hardness = node->declare_parameter<int>("stain_hardness", 2);
  std::string season = node->declare_parameter<std::string>("season", "winter");

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<CheckBedding>("CheckBedding");
  factory.registerNodeType<IsBedClean>("IsBedClean");
  factory.registerNodeType<CleanStainAttempt>("CleanStainAttempt");
  factory.registerNodeType<ReplaceLinens>("ReplaceLinens");
  factory.registerNodeType<IsWinterSeason>("IsWinterSeason");
  factory.registerNodeType<PutWinterDuvet>("PutWinterDuvet");
  factory.registerNodeType<PutSummerBlanket>("PutSummerBlanket");

  auto blackboard = BT::Blackboard::create();
  blackboard->set("bedding_present", bedding_present);
  blackboard->set("stain_hardness", stain_hardness);
  blackboard->set("season", season);

  auto tree = factory.createTreeFromText(kHotelBehaviorTreeXml, blackboard);

  RCLCPP_INFO(node->get_logger(), "=== Запуск Behavior Tree прибирання номера ===");
  BT::NodeStatus status = tree.tickWhileRunning();

  if (status == BT::NodeStatus::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "=== Результат BT: SUCCESS (Номер прибрано) ===");
  } else {
    RCLCPP_ERROR(node->get_logger(), "=== Результат BT: FAILURE (Потрібне втручання персоналу) ===");
  }

  rclcpp::shutdown();
  return 0;
}