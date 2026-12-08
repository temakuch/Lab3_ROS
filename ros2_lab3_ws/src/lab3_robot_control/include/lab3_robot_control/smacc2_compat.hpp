#pragma once
#include <functional>
#include <iostream>
#include <memory>
#include <queue>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <rclcpp/rclcpp.hpp>

namespace smacc2 {

struct SmaccEventBase {
  virtual ~SmaccEventBase() = default;
  virtual std::string name() const = 0;
};

template <typename Derived>
struct SmaccEvent : SmaccEventBase {
  std::string name() const override { return typeid(Derived).name(); }
};

class SmaccStateMachineBase {
public:
  explicit SmaccStateMachineBase(rclcpp::Node::SharedPtr node) : node_(node) {}
  virtual ~SmaccStateMachineBase() = default;

  rclcpp::Node::SharedPtr getNode() const { return node_; }

  template <typename TEvent>
  void postEvent() {
    event_queue_.push(std::make_shared<TEvent>());
  }

  void processEvents() {
    while (!event_queue_.empty()) {
      auto ev = event_queue_.front();
      event_queue_.pop();
      auto it = transitions_.find(std::type_index(typeid(*ev)));
      if (it != transitions_.end()) {
        it->second();
      }
    }
  }

  template <typename TState>
  void transitionTo() {
    transitions_.clear();
    current_state_ = std::make_shared<TState>();
    current_state_->bind(this);
    current_state_->configureTransitions();
    current_state_->onEntry();
  }

  template <typename TEvent, typename TDestState>
  void registerTransition() {
    transitions_[std::type_index(typeid(TEvent))] = [this]() {
      this->transitionTo<TDestState>();
    };
  }

  bool isFinished() const { return finished_; }
  void setFinished(bool val) { finished_ = val; }

public:
  struct StateBase {
    virtual ~StateBase() = default;
    virtual void bind(SmaccStateMachineBase* sm) = 0;
    virtual void configureTransitions() = 0;
    virtual void onEntry() = 0;
  };

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<StateBase> current_state_;
  std::unordered_map<std::type_index, std::function<void()>> transitions_;
  std::queue<std::shared_ptr<SmaccEventBase>> event_queue_;
  bool finished_{false};
};

template <typename TDerived, typename TMachine>
class SmaccState : public SmaccStateMachineBase::StateBase {
public:
  void bind(SmaccStateMachineBase* sm) override {
    sm_ = static_cast<TMachine*>(sm);
  }

  TMachine& context() { return *sm_; }
  rclcpp::Logger getLogger() { return sm_->getNode()->get_logger(); }

  template <typename TEvent>
  void postEvent() {
    sm_->template postEvent<TEvent>();
  }

  template <typename TEvent, typename TDestState>
  void addTransition() {
    sm_->template registerTransition<TEvent, TDestState>();
  }

private:
  TMachine* sm_{nullptr};
};

}  // namespace smacc2