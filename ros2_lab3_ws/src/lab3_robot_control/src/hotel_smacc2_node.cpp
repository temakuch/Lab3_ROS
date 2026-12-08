#include <rclcpp/rclcpp.hpp>
#include "lab3_robot_control/smacc2_compat.hpp"

// --- Події скінченного автомата (Events) ---
struct EvBeddingOk : smacc2::SmaccEvent<EvBeddingOk> {};
struct EvBeddingMissing : smacc2::SmaccEvent<EvBeddingMissing> {};
struct EvBedClean : smacc2::SmaccEvent<EvBedClean> {};
struct EvStainDetected : smacc2::SmaccEvent<EvStainDetected> {};
struct EvStainRemoved : smacc2::SmaccEvent<EvStainRemoved> {};
struct EvCleanRetry : smacc2::SmaccEvent<EvCleanRetry> {};
struct EvCleanFailed : smacc2::SmaccEvent<EvCleanFailed> {};
struct EvLinensReplaced : smacc2::SmaccEvent<EvLinensReplaced> {};
struct EvSeasonWinter : smacc2::SmaccEvent<EvSeasonWinter> {};
struct EvSeasonSummer : smacc2::SmaccEvent<EvSeasonSummer> {};

// Попередні оголошення станів (States)
struct StCheckBedding;
struct StCheckStains;
struct StCleanStain;
struct StReplaceLinens;
struct StSelectSeason;
struct StPutWinterDuvet;
struct StPutSummerBlanket;
struct StCompleted;
struct StEscalateSupervisor;

// --- Контекст ортогоналі прибирання (Orthogonal / Blackboard data) ---
class SmHotelCleaning : public smacc2::SmaccStateMachineBase {
public:
  bool pillows_and_sheets_present{true};
  int stain_hardness{2};      
  int current_attempt{0};
  std::string season{"winter"};

  explicit SmHotelCleaning(rclcpp::Node::SharedPtr node)
      : SmaccStateMachineBase(node) {
    pillows_and_sheets_present = node->declare_parameter<bool>("bedding_present", true);
    stain_hardness = node->declare_parameter<int>("stain_hardness", 2);
    season = node->declare_parameter<std::string>("season", "winter");
  }

  void start() { transitionTo<StCheckBedding>(); }
};

// --- Визначення станів (States) та таблиць переходів ---
struct StCheckBedding : smacc2::SmaccState<StCheckBedding, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvBeddingOk, StCheckStains>();
    addTransition<EvBeddingMissing, StEscalateSupervisor>();
  }

  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StCheckBedding] Перевірка наявності подушок та простирадл...");
    if (context().pillows_and_sheets_present) {
      RCLCPP_INFO(getLogger(), "[SMACC2][StCheckBedding] Подушки та простирадла на місці.");
      postEvent<EvBeddingOk>();
    } else {
      RCLCPP_ERROR(getLogger(), "[SMACC2][StCheckBedding] Відсутня білизна або подушки!");
      postEvent<EvBeddingMissing>();
    }
  }
};

struct StCheckStains : smacc2::SmaccState<StCheckStains, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvBedClean, StReplaceLinens>();
    addTransition<EvStainDetected, StCleanStain>();
  }

  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StCheckStains] Сканування ліжка камерою на наявність плям...");
    if (context().stain_hardness <= 0) {
      RCLCPP_INFO(getLogger(), "[SMACC2][StCheckStains] Плям не виявлено.");
      postEvent<EvBedClean>();
    } else {
      RCLCPP_WARN(getLogger(), "[SMACC2][StCheckStains] Виявлено пляму (складність: %d).",
                  context().stain_hardness);
      context().current_attempt = 0;
      postEvent<EvStainDetected>();
    }
  }
};

struct StCleanStain : smacc2::SmaccState<StCleanStain, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvStainRemoved, StReplaceLinens>();
    addTransition<EvCleanRetry, StCleanStain>();
    addTransition<EvCleanFailed, StEscalateSupervisor>();
  }

  void onEntry() override {
    context().current_attempt++;
    RCLCPP_INFO(getLogger(), "[SMACC2][StCleanStain] Спроба очищення плями %d з 3...",
                context().current_attempt);

    if (context().current_attempt >= context().stain_hardness) {
      RCLCPP_INFO(getLogger(), "[SMACC2][StCleanStain] Пляму успішно видалено на спробі %d!",
                  context().current_attempt);
      postEvent<EvStainRemoved>();
    } else if (context().current_attempt < 3) {
      RCLCPP_WARN(getLogger(), "[SMACC2][StCleanStain] Пляма ще видима, повторна спроба...");
      postEvent<EvCleanRetry>();
    } else {
      RCLCPP_ERROR(getLogger(), "[SMACC2][StCleanStain] Перевищено ліміт 3 спроб! Пляма не виводиться.");
      postEvent<EvCleanFailed>();
    }
  }
};

struct StReplaceLinens : smacc2::SmaccState<StReplaceLinens, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvLinensReplaced, StSelectSeason>();
  }

  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StReplaceLinens] Заміна простирадл та наволочок на свіжі...");
    postEvent<EvLinensReplaced>();
  }
};

struct StSelectSeason : smacc2::SmaccState<StSelectSeason, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvSeasonWinter, StPutWinterDuvet>();
    addTransition<EvSeasonSummer, StPutSummerBlanket>();
  }

  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StSelectSeason] Перевірка сезону: '%s'.",
                context().season.c_str());
    if (context().season == "winter") {
      postEvent<EvSeasonWinter>();
    } else {
      postEvent<EvSeasonSummer>();
    }
  }
};

struct StPutWinterDuvet : smacc2::SmaccState<StPutWinterDuvet, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvLinensReplaced, StCompleted>();
  }

  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StPutWinterDuvet] Застеляння теплої зимової ковдри.");
    postEvent<EvLinensReplaced>();
  }
};

struct StPutSummerBlanket : smacc2::SmaccState<StPutSummerBlanket, SmHotelCleaning> {
  void configureTransitions() override {
    addTransition<EvLinensReplaced, StCompleted>();
  }

  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StPutSummerBlanket] Застеляння легкої літньої ковдри.");
    postEvent<EvLinensReplaced>();
  }
};

struct StCompleted : smacc2::SmaccState<StCompleted, SmHotelCleaning> {
  void configureTransitions() override {}
  void onEntry() override {
    RCLCPP_INFO(getLogger(), "[SMACC2][StCompleted] Прибирання номера успішно завершено!");
    context().setFinished(true);
  }
};

struct StEscalateSupervisor : smacc2::SmaccState<StEscalateSupervisor, SmHotelCleaning> {
  void configureTransitions() override {}
  void onEntry() override {
    RCLCPP_ERROR(getLogger(), "[SMACC2][StEscalateSupervisor] КРИТИЧНИЙ СТАН: Виклик адміністратора номера!");
    context().setFinished(true);
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("hotel_smacc2_node");
  SmHotelCleaning sm(node);
  sm.start();

  rclcpp::Rate rate(10);
  while (rclcpp::ok() && !sm.isFinished()) {
    sm.processEvents();
    rclcpp::spin_some(node);
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}