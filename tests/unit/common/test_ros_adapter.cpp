/**
 * @file test_ros_adapter.cpp
 * @brief Unit tests for ROS adapter layer
 *
 * These tests verify the ROS 1/2 abstraction layer works correctly.
 * Tests are designed to work without an actual ROS installation by
 * testing the message conversion and utility functions.
 */

#include <gtest/gtest.h>
#include "ros_adapter/message_types.hpp"
#include "ros_adapter/time.hpp"

namespace mr_slam::ros_adapter::test {

//-----------------------------------------------------------------------------
// Time tests
//-----------------------------------------------------------------------------

TEST(TimeTest, DefaultConstruction) {
    Time t;
    EXPECT_EQ(t.sec(), 0);
    EXPECT_EQ(t.nsec(), 0);
}

TEST(TimeTest, ParameterizedConstruction) {
    Time t(123, 456789);
    EXPECT_EQ(t.sec(), 123);
    EXPECT_EQ(t.nsec(), 456789);
}

TEST(TimeTest, ToSec) {
    Time t(10, 500000000);  // 10.5 seconds
    EXPECT_DOUBLE_EQ(t.toSec(), 10.5);
}

TEST(TimeTest, Comparison) {
    Time t1(10, 0);
    Time t2(10, 500000000);
    Time t3(11, 0);

    EXPECT_TRUE(t1 < t2);
    EXPECT_TRUE(t2 < t3);
    EXPECT_FALSE(t2 < t1);
}

TEST(TimeTest, Addition) {
    Time t1(10, 500000000);
    Time t2(1, 600000000);  // Will overflow nanoseconds
    Time result = t1 + t2;

    EXPECT_EQ(result.sec(), 12);
    EXPECT_EQ(result.nsec(), 100000000);
}

TEST(TimeTest, Subtraction) {
    Time t1(10, 200000000);
    Time t2(3, 800000000);  // Will borrow
    Time result = t1 - t2;

    EXPECT_EQ(result.sec(), 6);
    EXPECT_EQ(result.nsec(), 400000000);
}

//-----------------------------------------------------------------------------
// Duration tests
//-----------------------------------------------------------------------------

TEST(DurationTest, DefaultConstruction) {
    Duration d;
    EXPECT_EQ(d.sec(), 0);
    EXPECT_EQ(d.nsec(), 0);
}

TEST(DurationTest, FromSec) {
    Duration d = Duration::fromSec(2.5);
    EXPECT_EQ(d.sec(), 2);
    EXPECT_EQ(d.nsec(), 500000000);
}

//-----------------------------------------------------------------------------
// Message type tests
//-----------------------------------------------------------------------------

TEST(Vector3Test, DefaultConstruction) {
    Vector3 v;
    EXPECT_DOUBLE_EQ(v.x, 0.0);
    EXPECT_DOUBLE_EQ(v.y, 0.0);
    EXPECT_DOUBLE_EQ(v.z, 0.0);
}

TEST(Vector3Test, ParameterizedConstruction) {
    Vector3 v(1.0, 2.0, 3.0);
    EXPECT_DOUBLE_EQ(v.x, 1.0);
    EXPECT_DOUBLE_EQ(v.y, 2.0);
    EXPECT_DOUBLE_EQ(v.z, 3.0);
}

TEST(Vector3Test, EigenConversion) {
    Vector3 v(1.0, 2.0, 3.0);
    Eigen::Vector3d eigen_v = v.toEigen();

    EXPECT_DOUBLE_EQ(eigen_v.x(), 1.0);
    EXPECT_DOUBLE_EQ(eigen_v.y(), 2.0);
    EXPECT_DOUBLE_EQ(eigen_v.z(), 3.0);

    Vector3 v2 = Vector3::fromEigen(eigen_v);
    EXPECT_DOUBLE_EQ(v2.x, 1.0);
    EXPECT_DOUBLE_EQ(v2.y, 2.0);
    EXPECT_DOUBLE_EQ(v2.z, 3.0);
}

TEST(QuaternionTest, DefaultConstruction) {
    Quaternion q;
    EXPECT_DOUBLE_EQ(q.x, 0.0);
    EXPECT_DOUBLE_EQ(q.y, 0.0);
    EXPECT_DOUBLE_EQ(q.z, 0.0);
    EXPECT_DOUBLE_EQ(q.w, 1.0);  // Identity quaternion
}

TEST(QuaternionTest, EigenConversion) {
    // Create a quaternion representing 90 degree rotation around Z
    Eigen::Quaterniond eigen_q(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
    Quaternion q = Quaternion::fromEigen(eigen_q);

    Eigen::Quaterniond eigen_q2 = q.toEigen();

    // Check that the quaternions are equivalent
    EXPECT_NEAR(eigen_q.x(), eigen_q2.x(), 1e-9);
    EXPECT_NEAR(eigen_q.y(), eigen_q2.y(), 1e-9);
    EXPECT_NEAR(eigen_q.z(), eigen_q2.z(), 1e-9);
    EXPECT_NEAR(eigen_q.w(), eigen_q2.w(), 1e-9);
}

TEST(PoseTest, EigenConversion) {
    Pose pose;
    pose.position = Point(1.0, 2.0, 3.0);
    pose.orientation = Quaternion(0.0, 0.0, 0.0, 1.0);

    Eigen::Isometry3d iso = pose.toEigen();
    EXPECT_DOUBLE_EQ(iso.translation().x(), 1.0);
    EXPECT_DOUBLE_EQ(iso.translation().y(), 2.0);
    EXPECT_DOUBLE_EQ(iso.translation().z(), 3.0);

    Pose pose2 = Pose::fromEigen(iso);
    EXPECT_DOUBLE_EQ(pose2.position.x, 1.0);
    EXPECT_DOUBLE_EQ(pose2.position.y, 2.0);
    EXPECT_DOUBLE_EQ(pose2.position.z, 3.0);
}

TEST(TransformTest, EigenConversion) {
    Transform t;
    t.translation = Vector3(1.0, 2.0, 3.0);
    t.rotation = Quaternion(0.0, 0.0, 0.0, 1.0);

    Eigen::Isometry3d iso = t.toEigen();
    EXPECT_DOUBLE_EQ(iso.translation().x(), 1.0);
    EXPECT_DOUBLE_EQ(iso.translation().y(), 2.0);
    EXPECT_DOUBLE_EQ(iso.translation().z(), 3.0);

    Transform t2 = Transform::fromEigen(iso);
    EXPECT_DOUBLE_EQ(t2.translation.x, 1.0);
    EXPECT_DOUBLE_EQ(t2.translation.y, 2.0);
    EXPECT_DOUBLE_EQ(t2.translation.z, 3.0);
}

TEST(HeaderTest, Construction) {
    Time t(100, 123456);
    Header h(t, "map");

    EXPECT_EQ(h.stamp.sec(), 100);
    EXPECT_EQ(h.stamp.nsec(), 123456);
    EXPECT_EQ(h.frame_id, "map");
}

TEST(PointCloud2Test, Size) {
    PointCloud2 cloud;
    cloud.width = 100;
    cloud.height = 10;

    EXPECT_EQ(cloud.size(), 1000);
}

TEST(PointFieldTest, DataTypeConstants) {
    EXPECT_EQ(PointField::INT8, 1);
    EXPECT_EQ(PointField::UINT8, 2);
    EXPECT_EQ(PointField::INT16, 3);
    EXPECT_EQ(PointField::UINT16, 4);
    EXPECT_EQ(PointField::INT32, 5);
    EXPECT_EQ(PointField::UINT32, 6);
    EXPECT_EQ(PointField::FLOAT32, 7);
    EXPECT_EQ(PointField::FLOAT64, 8);
}

//-----------------------------------------------------------------------------
// Transform Stamped tests
//-----------------------------------------------------------------------------

TEST(TransformStampedTest, Construction) {
    TransformStamped tf;
    tf.header.stamp = Time(100, 0);
    tf.header.frame_id = "world";
    tf.child_frame_id = "robot";
    tf.transform.translation = Vector3(1.0, 2.0, 3.0);
    tf.transform.rotation = Quaternion(0.0, 0.0, 0.0, 1.0);

    EXPECT_EQ(tf.header.frame_id, "world");
    EXPECT_EQ(tf.child_frame_id, "robot");
    EXPECT_DOUBLE_EQ(tf.transform.translation.x, 1.0);
}

}  // namespace mr_slam::ros_adapter::test
