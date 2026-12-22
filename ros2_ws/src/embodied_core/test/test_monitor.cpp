#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include "state_checks.hpp"

using namespace embodied;

namespace
{
Snapshot robot()
{
  Snapshot s;
  s.axes["wheel"].group = "wheels";
  s.axes["elbow"] = Axis{"arm", -1, 1};
  s.axes["finger"] = Axis{"gripper", 0, 0.04};
  s.axes["follower"] = Axis{"gripper", 0, 0.04, "finger"};
  return s;
}

Joints sample()
{
  Joints msg;
  msg.header.stamp.sec = 2;
  msg.name = {"finger", "elbow", "wheel"};
  msg.position = {0.02, 0.6, 123.4};
  return msg;
}
}  // namespace

TEST(Monitor, NamesOptionalAndContinuous)
{
  auto s = robot();
  auto msg = sample();
  s.joints(msg, 2, 10);
  EXPECT_DOUBLE_EQ(s.axes.at("elbow").position, 0.6);
  EXPECT_FALSE(s.axes.at("wheel").velocity);
  EXPECT_TRUE(s.axes.at("wheel").valid(2.1, 0.5));
  EXPECT_TRUE(s.axes.at("finger").valid(2.1, 0.5));
  EXPECT_FALSE(s.axes.at("follower").stamp);
  msg.header.stamp.sec++;
  msg.velocity = {0, NAN, 2};
  msg.effort = {NAN, NAN, NAN};
  s.joints(msg, 3, 11);
  EXPECT_FALSE(s.axes.at("elbow").velocity);
  EXPECT_FALSE(s.axes.at("finger").effort);
  EXPECT_EQ(s.axes.at("wheel").velocity, 2.);
}

TEST(Monitor, InvalidStructureNeverRefreshes)
{
  auto s = robot();
  s.joints(sample(), 2, 10);
  for (int i = 0; i < 7; ++i) {
    auto msg = sample();
    msg.header.stamp.sec = 3;
    switch (i) {
      case 0: msg.name[0] = ""; break;
      case 1: msg.name[0] = "wheel"; break;
      case 2: msg.position.clear(); break;
      case 3: msg.position.push_back(0); break;
      case 4: msg.velocity = {1.}; break;
      case 5: msg.effort = {1.}; break;
      case 6: msg.name[0] = "unknown"; break;
    }
    s.joints(msg, 3, 11);
    EXPECT_FALSE(s.structure_error.empty());
    EXPECT_EQ(s.axes.at("wheel").stamp, 2.);
    EXPECT_EQ(s.axes.at("wheel").accepted, 10.);
  }
}

TEST(Monitor, PartialInvalidAndLimits)
{
  auto s = robot();
  auto msg = sample();
  s.joints(msg, 2, 10);
  msg.header.stamp.sec = 3;
  msg.position = {0.041, INFINITY, -90};
  s.joints(msg, 3, 11);
  EXPECT_EQ(s.axes.at("elbow").stamp, 2.);
  EXPECT_NE(s.axes.at("elbow").reason.find("position"), std::string::npos);
  EXPECT_NE(s.axes.at("finger").reason.find("limit"), std::string::npos);
  EXPECT_NEAR(s.axes.at("finger").excess, 0.001, 1e-9);
  msg.name = {"wheel"};
  msg.position = {90};
  msg.header.stamp.sec = 4;
  s.joints(msg, 4, 12);
  EXPECT_FALSE(s.axes.at("elbow").valid(4, 0.5));
  EXPECT_TRUE(s.axes.at("wheel").valid(4, 0.5));
  s.reset();
  EXPECT_FALSE(s.axes.at("wheel").stamp);
  EXPECT_EQ(s.axes.at("finger").upper, 0.04);
}

TEST(Monitor, TimeAndOdom)
{
  Snapshot s;
  Odom o;
  o.header.stamp.sec = 2;
  o.header.frame_id = "odom";
  o.child_frame_id = "base_footprint";
  o.pose.pose.orientation.w = 1.;
  s.odometry(o, 2, 10);
  EXPECT_TRUE(s.base.valid(2.2, 0.5));
  s.odometry(o, 2.3, 10.3);
  EXPECT_EQ(s.base.accepted, 10.);
  EXPECT_EQ(s.base.reason, "duplicate");
  EXPECT_FALSE(s.base.valid(2.6, 0.5));
  for (int i = 0; i < 9; ++i) {
    auto invalid = o;
    invalid.header.stamp.sec = 3;
    double now = 3;
    switch (i) {
      case 0: invalid.header.frame_id = "map"; break;
      case 1: invalid.child_frame_id = "base_link"; break;
      case 2: invalid.pose.pose.position.z = NAN; break;
      case 3: invalid.pose.pose.orientation.w = 0.; break;
      case 4: invalid.twist.twist.angular.y = INFINITY; break;
      case 5: now = 2.8; break;
      case 6: now = 3.8; break;
      case 7: invalid.header.stamp.sec = 1; now = 1.1; break;
      case 8: invalid.pose.pose.orientation.x = NAN; break;
    }
    s.odometry(invalid, now, 12);
    EXPECT_FALSE(s.base.reason.empty());
    EXPECT_EQ(s.base.stamp, 2.);
    EXPECT_EQ(s.base.accepted, 10.);
  }
}

TEST(Monitor, ApplicationUsesOnlyCompleteFrames)
{
  Snapshot s = robot();
  auto frame = sample();
  frame.header.frame_id = "base_link";
  s.joints(frame, 2., 9.);
  EXPECT_TRUE(s.complete_valid(2.2));
  EXPECT_EQ(s.complete.header.frame_id, "base_link");
  EXPECT_FALSE(s.complete_valid(2.6));
  frame.header.stamp.nanosec = 200000000;
  frame.name = {"wheel"};
  frame.position = {128.};
  s.joints(frame, 2.2, 9.2);
  EXPECT_FALSE(s.complete_valid(2.2));
  EXPECT_EQ(s.complete.header.stamp.nanosec, 0u);
  s.reset();
  EXPECT_TRUE(s.complete.name.empty());
  frame = sample();
  frame.position[1] = NAN;
  s.joints(frame, 2., 10.);
  EXPECT_FALSE(s.complete_valid(2.));
}

TEST(Monitor, PartialThenDuplicateCannotInjectPosition)
{
  Snapshot s = robot();
  auto frame = sample();
  auto partial = frame;
  partial.name = {"elbow"};
  partial.position = {0.6};
  s.joints(partial, 2., 1.);
  frame.position[1] = NAN;
  s.joints(frame, 2., 1.1);
  EXPECT_FALSE(s.complete_valid(2.));
  EXPECT_TRUE(s.complete.name.empty());
}
