#pragma once

#include <memory>
#include <string>
#include <functional>

namespace mr_slam {
namespace ros_adapter {

/**
 * @brief Type-erased publisher interface
 */
class PublisherBase {
public:
    virtual ~PublisherBase() = default;
    virtual std::string getTopic() const = 0;
    virtual size_t getNumSubscribers() const = 0;
};

/**
 * @brief Typed publisher wrapper
 */
template<typename MsgT>
class Publisher {
public:
    Publisher() = default;
    Publisher(std::shared_ptr<PublisherBase> impl) : impl_(impl) {}

    void publish(const MsgT& msg);

    std::string getTopic() const {
        return impl_ ? impl_->getTopic() : "";
    }

    size_t getNumSubscribers() const {
        return impl_ ? impl_->getNumSubscribers() : 0;
    }

    operator bool() const { return impl_ != nullptr; }

private:
    std::shared_ptr<PublisherBase> impl_;
};

/**
 * @brief Publisher implementation details (hidden from user)
 */
template<typename MsgT>
class PublisherImpl : public PublisherBase {
public:
    using PublishFunc = std::function<void(const MsgT&)>;

    PublisherImpl(const std::string& topic, PublishFunc func)
        : topic_(topic), publish_func_(func) {}

    std::string getTopic() const override { return topic_; }
    size_t getNumSubscribers() const override { return num_subscribers_; }

    void publish(const MsgT& msg) {
        if (publish_func_) {
            publish_func_(msg);
        }
    }

    void setNumSubscribers(size_t n) { num_subscribers_ = n; }

private:
    std::string topic_;
    PublishFunc publish_func_;
    size_t num_subscribers_ = 0;
};

// Template implementation
template<typename MsgT>
void Publisher<MsgT>::publish(const MsgT& msg) {
    if (auto pub = std::dynamic_pointer_cast<PublisherImpl<MsgT>>(impl_)) {
        pub->publish(msg);
    }
}

}  // namespace ros_adapter
}  // namespace mr_slam
