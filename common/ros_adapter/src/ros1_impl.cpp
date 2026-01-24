#include "ros_adapter/node.hpp"

#ifdef MR_SLAM_ROS1

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>

#include <thread>
#include <chrono>

namespace mr_slam {
namespace ros_adapter {

// Global initialization state
static bool g_initialized = false;
static std::string g_default_name;

//-----------------------------------------------------------------------------
// Time implementation for ROS 1
//-----------------------------------------------------------------------------

Time Time::now() {
    ros::Time t = ros::Time::now();
    return Time(t.sec, t.nsec);
}

Time Time::fromSec(double t) {
    int64_t sec = static_cast<int64_t>(t);
    uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
    return Time(sec, nsec);
}

void Duration::sleep() const {
    ros::Duration(static_cast<int32_t>(sec_), static_cast<int32_t>(nsec_)).sleep();
}

Rate::Rate(double frequency)
    : period_(Duration::fromSec(1.0 / frequency))
    , last_time_(Time::now()) {}

void Rate::sleep() {
    Time now = Time::now();
    Time expected = last_time_ + Time(period_.sec(), period_.nsec());

    if (now < expected) {
        Duration sleep_time = Duration(
            (expected - now).sec(),
            (expected - now).nsec()
        );
        sleep_time.sleep();
    }
    last_time_ = Time::now();
}

Time Rate::expectedCycleTime() const {
    return Time(period_.sec(), period_.nsec());
}

//-----------------------------------------------------------------------------
// Message conversion helpers
//-----------------------------------------------------------------------------

namespace {

// Convert our PointCloud2 to ROS
sensor_msgs::PointCloud2 toRosPointCloud2(const PointCloud2& msg) {
    sensor_msgs::PointCloud2 ros_msg;
    ros_msg.header.stamp.sec = msg.header.stamp.sec();
    ros_msg.header.stamp.nsec = msg.header.stamp.nsec();
    ros_msg.header.frame_id = msg.header.frame_id;
    ros_msg.header.seq = msg.header.seq;
    ros_msg.height = msg.height;
    ros_msg.width = msg.width;
    ros_msg.is_bigendian = msg.is_bigendian;
    ros_msg.point_step = msg.point_step;
    ros_msg.row_step = msg.row_step;
    ros_msg.data = msg.data;
    ros_msg.is_dense = msg.is_dense;

    for (const auto& f : msg.fields) {
        sensor_msgs::PointField field;
        field.name = f.name;
        field.offset = f.offset;
        field.datatype = f.datatype;
        field.count = f.count;
        ros_msg.fields.push_back(field);
    }

    return ros_msg;
}

// Convert ROS PointCloud2 to ours
PointCloud2 fromRosPointCloud2(const sensor_msgs::PointCloud2& ros_msg) {
    PointCloud2 msg;
    msg.header.stamp = Time(ros_msg.header.stamp.sec, ros_msg.header.stamp.nsec);
    msg.header.frame_id = ros_msg.header.frame_id;
    msg.header.seq = ros_msg.header.seq;
    msg.height = ros_msg.height;
    msg.width = ros_msg.width;
    msg.is_bigendian = ros_msg.is_bigendian;
    msg.point_step = ros_msg.point_step;
    msg.row_step = ros_msg.row_step;
    msg.data = ros_msg.data;
    msg.is_dense = ros_msg.is_dense;

    for (const auto& f : ros_msg.fields) {
        PointField field;
        field.name = f.name;
        field.offset = f.offset;
        field.datatype = f.datatype;
        field.count = f.count;
        msg.fields.push_back(field);
    }

    return msg;
}

// Convert our Odometry to ROS
nav_msgs::Odometry toRosOdometry(const Odometry& msg) {
    nav_msgs::Odometry ros_msg;
    ros_msg.header.stamp.sec = msg.header.stamp.sec();
    ros_msg.header.stamp.nsec = msg.header.stamp.nsec();
    ros_msg.header.frame_id = msg.header.frame_id;
    ros_msg.child_frame_id = msg.child_frame_id;

    ros_msg.pose.pose.position.x = msg.pose.pose.position.x;
    ros_msg.pose.pose.position.y = msg.pose.pose.position.y;
    ros_msg.pose.pose.position.z = msg.pose.pose.position.z;
    ros_msg.pose.pose.orientation.x = msg.pose.pose.orientation.x;
    ros_msg.pose.pose.orientation.y = msg.pose.pose.orientation.y;
    ros_msg.pose.pose.orientation.z = msg.pose.pose.orientation.z;
    ros_msg.pose.pose.orientation.w = msg.pose.pose.orientation.w;

    for (size_t i = 0; i < 36; ++i) {
        ros_msg.pose.covariance[i] = msg.pose.covariance[i];
    }

    ros_msg.twist.twist.linear.x = msg.twist.twist.linear.x;
    ros_msg.twist.twist.linear.y = msg.twist.twist.linear.y;
    ros_msg.twist.twist.linear.z = msg.twist.twist.linear.z;
    ros_msg.twist.twist.angular.x = msg.twist.twist.angular.x;
    ros_msg.twist.twist.angular.y = msg.twist.twist.angular.y;
    ros_msg.twist.twist.angular.z = msg.twist.twist.angular.z;

    for (size_t i = 0; i < 36; ++i) {
        ros_msg.twist.covariance[i] = msg.twist.covariance[i];
    }

    return ros_msg;
}

// Convert ROS Odometry to ours
Odometry fromRosOdometry(const nav_msgs::Odometry& ros_msg) {
    Odometry msg;
    msg.header.stamp = Time(ros_msg.header.stamp.sec, ros_msg.header.stamp.nsec);
    msg.header.frame_id = ros_msg.header.frame_id;
    msg.child_frame_id = ros_msg.child_frame_id;

    msg.pose.pose.position.x = ros_msg.pose.pose.position.x;
    msg.pose.pose.position.y = ros_msg.pose.pose.position.y;
    msg.pose.pose.position.z = ros_msg.pose.pose.position.z;
    msg.pose.pose.orientation.x = ros_msg.pose.pose.orientation.x;
    msg.pose.pose.orientation.y = ros_msg.pose.pose.orientation.y;
    msg.pose.pose.orientation.z = ros_msg.pose.pose.orientation.z;
    msg.pose.pose.orientation.w = ros_msg.pose.pose.orientation.w;

    for (size_t i = 0; i < 36; ++i) {
        msg.pose.covariance[i] = ros_msg.pose.covariance[i];
    }

    msg.twist.twist.linear.x = ros_msg.twist.twist.linear.x;
    msg.twist.twist.linear.y = ros_msg.twist.twist.linear.y;
    msg.twist.twist.linear.z = ros_msg.twist.twist.linear.z;
    msg.twist.twist.angular.x = ros_msg.twist.twist.angular.x;
    msg.twist.twist.angular.y = ros_msg.twist.twist.angular.y;
    msg.twist.twist.angular.z = ros_msg.twist.twist.angular.z;

    for (size_t i = 0; i < 36; ++i) {
        msg.twist.covariance[i] = ros_msg.twist.covariance[i];
    }

    return msg;
}

// Convert our PoseStamped to ROS
geometry_msgs::PoseStamped toRosPoseStamped(const PoseStamped& msg) {
    geometry_msgs::PoseStamped ros_msg;
    ros_msg.header.stamp.sec = msg.header.stamp.sec();
    ros_msg.header.stamp.nsec = msg.header.stamp.nsec();
    ros_msg.header.frame_id = msg.header.frame_id;
    ros_msg.pose.position.x = msg.pose.position.x;
    ros_msg.pose.position.y = msg.pose.position.y;
    ros_msg.pose.position.z = msg.pose.position.z;
    ros_msg.pose.orientation.x = msg.pose.orientation.x;
    ros_msg.pose.orientation.y = msg.pose.orientation.y;
    ros_msg.pose.orientation.z = msg.pose.orientation.z;
    ros_msg.pose.orientation.w = msg.pose.orientation.w;
    return ros_msg;
}

// Convert ROS PoseStamped to ours
PoseStamped fromRosPoseStamped(const geometry_msgs::PoseStamped& ros_msg) {
    PoseStamped msg;
    msg.header.stamp = Time(ros_msg.header.stamp.sec, ros_msg.header.stamp.nsec);
    msg.header.frame_id = ros_msg.header.frame_id;
    msg.pose.position.x = ros_msg.pose.position.x;
    msg.pose.position.y = ros_msg.pose.position.y;
    msg.pose.position.z = ros_msg.pose.position.z;
    msg.pose.orientation.x = ros_msg.pose.orientation.x;
    msg.pose.orientation.y = ros_msg.pose.orientation.y;
    msg.pose.orientation.z = ros_msg.pose.orientation.z;
    msg.pose.orientation.w = ros_msg.pose.orientation.w;
    return msg;
}

}  // namespace

//-----------------------------------------------------------------------------
// Node Implementation for ROS 1
//-----------------------------------------------------------------------------

class NodeImpl {
public:
    NodeImpl(const std::string& name, int argc, char** argv)
        : name_(name) {
        if (!g_initialized) {
            ros::init(argc, argv, name);
            g_initialized = true;
        }
        nh_ = std::make_unique<ros::NodeHandle>("~");
    }

    ~NodeImpl() = default;

    // Publishers for different message types
    template<typename MsgT>
    std::shared_ptr<PublisherBase> createPublisher(const std::string& topic, int queue_size);

    // Subscribers for different message types
    template<typename MsgT>
    std::shared_ptr<SubscriberBase> createSubscriber(
        const std::string& topic,
        int queue_size,
        std::function<void(const MsgT&)> callback);

    // Parameters
    template<typename T>
    T getParam(const std::string& name, const T& default_value) {
        T value;
        if (!nh_->getParam(name, value)) {
            return default_value;
        }
        return value;
    }

    template<typename T>
    void setParam(const std::string& name, const T& value) {
        nh_->setParam(name, value);
    }

    bool hasParam(const std::string& name) {
        return nh_->hasParam(name);
    }

    Time now() const {
        ros::Time t = ros::Time::now();
        return Time(t.sec, t.nsec);
    }

    void spinOnce() {
        ros::spinOnce();
    }

    void spin() {
        ros::spin();
    }

    bool ok() const {
        return ros::ok();
    }

    void shutdown() {
        ros::shutdown();
    }

    std::string getName() const { return name_; }
    std::string getNamespace() const { return nh_->getNamespace(); }

    void logInfo(const std::string& msg) { ROS_INFO_STREAM(msg); }
    void logWarn(const std::string& msg) { ROS_WARN_STREAM(msg); }
    void logError(const std::string& msg) { ROS_ERROR_STREAM(msg); }
    void logDebug(const std::string& msg) { ROS_DEBUG_STREAM(msg); }

private:
    std::string name_;
    std::unique_ptr<ros::NodeHandle> nh_;
    std::vector<ros::Publisher> ros_publishers_;
    std::vector<ros::Subscriber> ros_subscribers_;
};

// Template specializations for PointCloud2
template<>
std::shared_ptr<PublisherBase> NodeImpl::createPublisher<PointCloud2>(
    const std::string& topic, int queue_size)
{
    ros::Publisher pub = nh_->advertise<sensor_msgs::PointCloud2>(topic, queue_size);
    ros_publishers_.push_back(pub);

    auto impl = std::make_shared<PublisherImpl<PointCloud2>>(
        topic,
        [pub](const PointCloud2& msg) mutable {
            pub.publish(toRosPointCloud2(msg));
        }
    );
    return impl;
}

template<>
std::shared_ptr<SubscriberBase> NodeImpl::createSubscriber<PointCloud2>(
    const std::string& topic,
    int queue_size,
    std::function<void(const PointCloud2&)> callback)
{
    auto impl = std::make_shared<SubscriberImpl<PointCloud2>>(topic, callback);

    ros::Subscriber sub = nh_->subscribe<sensor_msgs::PointCloud2>(
        topic, queue_size,
        [impl](const sensor_msgs::PointCloud2::ConstPtr& msg) {
            impl->invokeCallback(fromRosPointCloud2(*msg));
        }
    );
    ros_subscribers_.push_back(sub);

    return impl;
}

// Template specializations for Odometry
template<>
std::shared_ptr<PublisherBase> NodeImpl::createPublisher<Odometry>(
    const std::string& topic, int queue_size)
{
    ros::Publisher pub = nh_->advertise<nav_msgs::Odometry>(topic, queue_size);
    ros_publishers_.push_back(pub);

    auto impl = std::make_shared<PublisherImpl<Odometry>>(
        topic,
        [pub](const Odometry& msg) mutable {
            pub.publish(toRosOdometry(msg));
        }
    );
    return impl;
}

template<>
std::shared_ptr<SubscriberBase> NodeImpl::createSubscriber<Odometry>(
    const std::string& topic,
    int queue_size,
    std::function<void(const Odometry&)> callback)
{
    auto impl = std::make_shared<SubscriberImpl<Odometry>>(topic, callback);

    ros::Subscriber sub = nh_->subscribe<nav_msgs::Odometry>(
        topic, queue_size,
        [impl](const nav_msgs::Odometry::ConstPtr& msg) {
            impl->invokeCallback(fromRosOdometry(*msg));
        }
    );
    ros_subscribers_.push_back(sub);

    return impl;
}

// Template specializations for PoseStamped
template<>
std::shared_ptr<PublisherBase> NodeImpl::createPublisher<PoseStamped>(
    const std::string& topic, int queue_size)
{
    ros::Publisher pub = nh_->advertise<geometry_msgs::PoseStamped>(topic, queue_size);
    ros_publishers_.push_back(pub);

    auto impl = std::make_shared<PublisherImpl<PoseStamped>>(
        topic,
        [pub](const PoseStamped& msg) mutable {
            pub.publish(toRosPoseStamped(msg));
        }
    );
    return impl;
}

template<>
std::shared_ptr<SubscriberBase> NodeImpl::createSubscriber<PoseStamped>(
    const std::string& topic,
    int queue_size,
    std::function<void(const PoseStamped&)> callback)
{
    auto impl = std::make_shared<SubscriberImpl<PoseStamped>>(topic, callback);

    ros::Subscriber sub = nh_->subscribe<geometry_msgs::PoseStamped>(
        topic, queue_size,
        [impl](const geometry_msgs::PoseStamped::ConstPtr& msg) {
            impl->invokeCallback(fromRosPoseStamped(*msg));
        }
    );
    ros_subscribers_.push_back(sub);

    return impl;
}

//-----------------------------------------------------------------------------
// Node class implementation
//-----------------------------------------------------------------------------

Node::Node(const std::string& name, int argc, char** argv)
    : impl_(std::make_unique<NodeImpl>(name, argc, argv)) {}

Node::~Node() = default;

Node::Node(Node&&) noexcept = default;
Node& Node::operator=(Node&&) noexcept = default;

template<>
Publisher<PointCloud2> Node::advertise<PointCloud2>(const std::string& topic, int queue_size) {
    return Publisher<PointCloud2>(impl_->createPublisher<PointCloud2>(topic, queue_size));
}

template<>
Publisher<Odometry> Node::advertise<Odometry>(const std::string& topic, int queue_size) {
    return Publisher<Odometry>(impl_->createPublisher<Odometry>(topic, queue_size));
}

template<>
Publisher<PoseStamped> Node::advertise<PoseStamped>(const std::string& topic, int queue_size) {
    return Publisher<PoseStamped>(impl_->createPublisher<PoseStamped>(topic, queue_size));
}

template<>
Subscriber<PointCloud2> Node::subscribe<PointCloud2>(
    const std::string& topic, int queue_size,
    std::function<void(const PointCloud2&)> callback)
{
    return Subscriber<PointCloud2>(impl_->createSubscriber<PointCloud2>(topic, queue_size, callback));
}

template<>
Subscriber<Odometry> Node::subscribe<Odometry>(
    const std::string& topic, int queue_size,
    std::function<void(const Odometry&)> callback)
{
    return Subscriber<Odometry>(impl_->createSubscriber<Odometry>(topic, queue_size, callback));
}

template<>
Subscriber<PoseStamped> Node::subscribe<PoseStamped>(
    const std::string& topic, int queue_size,
    std::function<void(const PoseStamped&)> callback)
{
    return Subscriber<PoseStamped>(impl_->createSubscriber<PoseStamped>(topic, queue_size, callback));
}

template<>
int Node::getParam<int>(const std::string& name, const int& default_value) {
    return impl_->getParam<int>(name, default_value);
}

template<>
double Node::getParam<double>(const std::string& name, const double& default_value) {
    return impl_->getParam<double>(name, default_value);
}

template<>
std::string Node::getParam<std::string>(const std::string& name, const std::string& default_value) {
    return impl_->getParam<std::string>(name, default_value);
}

template<>
bool Node::getParam<bool>(const std::string& name, const bool& default_value) {
    return impl_->getParam<bool>(name, default_value);
}

template<>
void Node::setParam<int>(const std::string& name, const int& value) {
    impl_->setParam<int>(name, value);
}

template<>
void Node::setParam<double>(const std::string& name, const double& value) {
    impl_->setParam<double>(name, value);
}

template<>
void Node::setParam<std::string>(const std::string& name, const std::string& value) {
    impl_->setParam<std::string>(name, value);
}

template<>
void Node::setParam<bool>(const std::string& name, const bool& value) {
    impl_->setParam<bool>(name, value);
}

bool Node::hasParam(const std::string& name) { return impl_->hasParam(name); }
Time Node::now() const { return impl_->now(); }
void Node::spinOnce() { impl_->spinOnce(); }
void Node::spin() { impl_->spin(); }
bool Node::ok() const { return impl_->ok(); }
void Node::shutdown() { impl_->shutdown(); }
std::string Node::getName() const { return impl_->getName(); }
std::string Node::getNamespace() const { return impl_->getNamespace(); }
void Node::logInfo(const std::string& msg) { impl_->logInfo(msg); }
void Node::logWarn(const std::string& msg) { impl_->logWarn(msg); }
void Node::logError(const std::string& msg) { impl_->logError(msg); }
void Node::logDebug(const std::string& msg) { impl_->logDebug(msg); }

//-----------------------------------------------------------------------------
// Global functions
//-----------------------------------------------------------------------------

void init(int argc, char** argv, const std::string& name) {
    if (!g_initialized) {
        ros::init(argc, argv, name);
        g_initialized = true;
        g_default_name = name;
    }
}

bool isInitialized() {
    return g_initialized;
}

void shutdown() {
    ros::shutdown();
}

std::unique_ptr<Node> createNode(const std::string& name) {
    return std::make_unique<Node>(name);
}

}  // namespace ros_adapter
}  // namespace mr_slam

#endif  // MR_SLAM_ROS1
