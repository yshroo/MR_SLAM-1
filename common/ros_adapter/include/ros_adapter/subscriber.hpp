#pragma once

#include <memory>
#include <string>
#include <functional>

namespace mr_slam {
namespace ros_adapter {

/**
 * @brief Type-erased subscriber interface
 */
class SubscriberBase {
public:
    virtual ~SubscriberBase() = default;
    virtual std::string getTopic() const = 0;
    virtual size_t getNumPublishers() const = 0;
    virtual void shutdown() = 0;
};

/**
 * @brief Typed subscriber wrapper
 */
template<typename MsgT>
class Subscriber {
public:
    using Callback = std::function<void(const MsgT&)>;

    Subscriber() = default;
    Subscriber(std::shared_ptr<SubscriberBase> impl) : impl_(impl) {}

    std::string getTopic() const {
        return impl_ ? impl_->getTopic() : "";
    }

    size_t getNumPublishers() const {
        return impl_ ? impl_->getNumPublishers() : 0;
    }

    void shutdown() {
        if (impl_) {
            impl_->shutdown();
        }
    }

    operator bool() const { return impl_ != nullptr; }

private:
    std::shared_ptr<SubscriberBase> impl_;
};

/**
 * @brief Subscriber implementation details
 */
template<typename MsgT>
class SubscriberImpl : public SubscriberBase {
public:
    using Callback = std::function<void(const MsgT&)>;

    SubscriberImpl(const std::string& topic, Callback callback)
        : topic_(topic), callback_(callback), active_(true) {}

    std::string getTopic() const override { return topic_; }
    size_t getNumPublishers() const override { return num_publishers_; }

    void shutdown() override {
        active_ = false;
    }

    void invokeCallback(const MsgT& msg) {
        if (active_ && callback_) {
            callback_(msg);
        }
    }

    void setNumPublishers(size_t n) { num_publishers_ = n; }
    bool isActive() const { return active_; }

private:
    std::string topic_;
    Callback callback_;
    size_t num_publishers_ = 0;
    bool active_ = true;
};

}  // namespace ros_adapter
}  // namespace mr_slam
