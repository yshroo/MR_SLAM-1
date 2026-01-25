#pragma once

#include <memory>
#include <string>
#include <functional>

#include "ros_adapter/publisher.hpp"
#include "ros_adapter/subscriber.hpp"
#include "ros_adapter/time.hpp"
#include "ros_adapter/message_types.hpp"

namespace mr_slam {
namespace ros_adapter {

// Forward declaration
class NodeImpl;

/**
 * @brief ROS-agnostic Node interface
 *
 * This class provides a unified interface for ROS 1 and ROS 2 nodes.
 * The actual implementation is selected at compile time based on
 * MR_SLAM_ROS1 or MR_SLAM_ROS2 definitions.
 */
class Node {
public:
    /**
     * @brief Construct a new Node
     * @param name Node name
     * @param argc Command line argument count (for ROS init)
     * @param argv Command line arguments (for ROS init)
     */
    Node(const std::string& name, int argc = 0, char** argv = nullptr);

    /**
     * @brief Destructor
     */
    ~Node();

    // Non-copyable
    Node(const Node&) = delete;
    Node& operator=(const Node&) = delete;

    // Movable
    Node(Node&&) noexcept;
    Node& operator=(Node&&) noexcept;

    /**
     * @brief Create a publisher
     * @tparam MsgT Message type
     * @param topic Topic name
     * @param queue_size Publisher queue size
     * @return Publisher object
     */
    template<typename MsgT>
    Publisher<MsgT> advertise(const std::string& topic, int queue_size);

    /**
     * @brief Create a subscriber
     * @tparam MsgT Message type
     * @param topic Topic name
     * @param queue_size Subscriber queue size
     * @param callback Callback function
     * @return Subscriber object
     */
    template<typename MsgT>
    Subscriber<MsgT> subscribe(const std::string& topic, int queue_size,
                               std::function<void(const MsgT&)> callback);

    /**
     * @brief Get a parameter value
     * @tparam T Parameter type
     * @param name Parameter name
     * @param default_value Default value if parameter not found
     * @return Parameter value
     */
    template<typename T>
    T getParam(const std::string& name, const T& default_value);

    /**
     * @brief Set a parameter value
     * @tparam T Parameter type
     * @param name Parameter name
     * @param value Parameter value
     */
    template<typename T>
    void setParam(const std::string& name, const T& value);

    /**
     * @brief Check if a parameter exists
     * @param name Parameter name
     * @return true if parameter exists
     */
    bool hasParam(const std::string& name);

    /**
     * @brief Get current time
     * @return Current ROS time
     */
    Time now() const;

    /**
     * @brief Spin once (process callbacks)
     */
    void spinOnce();

    /**
     * @brief Spin (block and process callbacks)
     */
    void spin();

    /**
     * @brief Check if node is still running
     * @return true if node should continue running
     */
    bool ok() const;

    /**
     * @brief Shutdown the node
     */
    void shutdown();

    /**
     * @brief Get node name
     * @return Node name
     */
    std::string getName() const;

    /**
     * @brief Get node namespace
     * @return Node namespace
     */
    std::string getNamespace() const;

    /**
     * @brief Log an info message
     * @param message Message to log
     */
    void logInfo(const std::string& message);

    /**
     * @brief Log a warning message
     * @param message Message to log
     */
    void logWarn(const std::string& message);

    /**
     * @brief Log an error message
     * @param message Message to log
     */
    void logError(const std::string& message);

    /**
     * @brief Log a debug message
     * @param message Message to log
     */
    void logDebug(const std::string& message);

    /**
     * @brief Send a transform via TF2
     * @param transform Transform to broadcast
     */
    void sendTransform(const TransformStamped& transform);

    /**
     * @brief Send a static transform via TF2
     * @param transform Static transform to broadcast
     */
    void sendStaticTransform(const TransformStamped& transform);

    /**
     * @brief Lookup a transform via TF2
     * @param target_frame Target frame
     * @param source_frame Source frame
     * @param time Time for transform lookup
     * @param transform Output transform
     * @return true if lookup succeeded
     */
    bool lookupTransform(const std::string& target_frame, const std::string& source_frame,
                         const Time& time, TransformStamped& transform);

private:
    std::unique_ptr<NodeImpl> impl_;
};

/**
 * @brief Initialize ROS (call once at program start)
 * @param argc Command line argument count
 * @param argv Command line arguments
 * @param name Default node name
 */
void init(int argc, char** argv, const std::string& name = "mr_slam_node");

/**
 * @brief Check if ROS is initialized
 * @return true if ROS is initialized
 */
bool isInitialized();

/**
 * @brief Shutdown ROS
 */
void shutdown();

/**
 * @brief Create a node (convenience function)
 * @param name Node name
 * @return Unique pointer to Node
 */
std::unique_ptr<Node> createNode(const std::string& name);

}  // namespace ros_adapter
}  // namespace mr_slam
