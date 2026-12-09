/* 
 * Copyright (c) 2018, Houston Mechatronics Inc., JD Yamokoski
 * Copyright (c) 2012, Clearpath Robotics, Inc., Alex Bencz
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without 
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, 
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright 
 *    notice, this list of conditions and the following disclaimer in the 
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holder nor the names of its 
 *    contributors may be used to endorse or promote products derived from 
 *    this software without specific prior written permission. 
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE 
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE 
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE 
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR 
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF 
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS 
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN 
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE 
 * POSSIBILITY OF SUCH DAMAGE.
 */
#include <mocap_optitrack/rigid_body_publisher.h>
// TODO: [Lyrical] tf2 removed the .h headers (.hpp since Jazzy); keep .h for the Humble Radxas
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/utils.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>
#endif

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.h>
#include <vector>
#include <algorithm>

namespace mocap_optitrack
{

namespace utilities
{
geometry_msgs::msg::PoseStamped getRosPose(RigidBody const& body, const Version& coordinatesVersion)
{
  geometry_msgs::msg::PoseStamped poseStampedMsg;
  if (coordinatesVersion < Version("2.0") && coordinatesVersion >= Version("1.7"))
  {
    // Motive 1.7+ and < Motive 2.0 coordinate system
    poseStampedMsg.pose.position.x = -body.pose.position.x;
    poseStampedMsg.pose.position.y = body.pose.position.z;
    poseStampedMsg.pose.position.z = body.pose.position.y;

    poseStampedMsg.pose.orientation.x = -body.pose.orientation.x;
    poseStampedMsg.pose.orientation.y = body.pose.orientation.z;
    poseStampedMsg.pose.orientation.z = body.pose.orientation.y;
    poseStampedMsg.pose.orientation.w = body.pose.orientation.w;
  }
  else
  {
    // y & z axes are swapped in the Optitrack coordinate system
    // Also compatible with versions > Motive 2.0
    poseStampedMsg.pose.position.x = body.pose.position.x;
    poseStampedMsg.pose.position.y = -body.pose.position.z;
    poseStampedMsg.pose.position.z = body.pose.position.y;

    poseStampedMsg.pose.orientation.x = body.pose.orientation.x;
    poseStampedMsg.pose.orientation.y = -body.pose.orientation.z;
    poseStampedMsg.pose.orientation.z = body.pose.orientation.y;
    poseStampedMsg.pose.orientation.w = body.pose.orientation.w;
  }
  return poseStampedMsg;
}


nav_msgs::msg::Odometry getRosOdom(RigidBody const& body, const Version& coordinatesVersion)
{
  nav_msgs::msg::Odometry OdometryMsg;
  if (coordinatesVersion < Version("2.0") && coordinatesVersion >= Version("1.7"))
  {
    // Motive 1.7+ and < Motive 2.0 coordinate system
    OdometryMsg.pose.pose.position.x = -body.pose.position.x;
    OdometryMsg.pose.pose.position.y = body.pose.position.z;
    OdometryMsg.pose.pose.position.z = body.pose.position.y;

    OdometryMsg.pose.pose.orientation.x = -body.pose.orientation.x;
    OdometryMsg.pose.pose.orientation.y = body.pose.orientation.z;
    OdometryMsg.pose.pose.orientation.z = body.pose.orientation.y;
    OdometryMsg.pose.pose.orientation.w = body.pose.orientation.w;
  }
  else
  {
    // y & z axes are swapped in the Optitrack coordinate system
    // Also compatible with versions > Motive 2.0
    OdometryMsg.pose.pose.position.x = body.pose.position.x;
    OdometryMsg.pose.pose.position.y = -body.pose.position.z;
    OdometryMsg.pose.pose.position.z = body.pose.position.y;

    OdometryMsg.pose.pose.orientation.x = body.pose.orientation.x;
    OdometryMsg.pose.pose.orientation.y = -body.pose.orientation.z;
    OdometryMsg.pose.pose.orientation.z = body.pose.orientation.y;
    OdometryMsg.pose.pose.orientation.w = body.pose.orientation.w;
  }
  return OdometryMsg;
}
}  // namespace utilities

RigidBodyPublisher::RigidBodyPublisher(rclcpp::Node::SharedPtr &node,
  Version const& natNetVersion,
  PublisherConfiguration const& config) :
    config(config), tfPublisher(node)
{
  if (config.publishPose)
    posePublisher = node->create_publisher<geometry_msgs::msg::PoseStamped>(config.poseTopicName, 1000);

#ifdef MOCAP_OPTITRACK_HAS_POSE2D
  if (config.publishPose2d)
    pose2dPublisher = node->create_publisher<geometry_msgs::msg::Pose2D>(config.pose2dTopicName, 1000);
#else
  // TODO: [Lyrical] no geometry_msgs/Pose2D, use the pose topic instead
  if (config.publishPose2d)
    RCLCPP_WARN(node->get_logger(), "pose2d topic '%s' ignored: geometry_msgs/Pose2D does not exist in this "
      "ROS distribution, use the pose topic instead", config.pose2dTopicName.c_str());
#endif

  if (config.publishOdom)
    odomPublisher = node->create_publisher<nav_msgs::msg::Odometry>(config.odomTopicName, 1000);

  if (config.publishHealth)
    healthPublisher = node->create_publisher<mocap_optitrack::msg::RigidBodyHealth>(config.healthTopicName, 1000);

  // Motive 1.7+ uses a new coordinate system
  // natNetVersion = (natNetVersion >= Version("1.7"));
  coordinatesVersion = natNetVersion;
}

RigidBodyPublisher::~RigidBodyPublisher()
{
}

void RigidBodyPublisher::publish(rclcpp::Time const& time, RigidBody const& body, rclcpp::Logger logger)
{
  // don't do anything if no new data was provided
  if (!body.hasValidData())
  {
    return;
  }

  // NaN?
  if (body.pose.position.x != body.pose.position.x)
  {
    return;
  }

  geometry_msgs::msg::PoseStamped pose = utilities::getRosPose(body, coordinatesVersion);
  nav_msgs::msg::Odometry odom =  utilities::getRosOdom(body, coordinatesVersion);

  auto corrected_time = syncedStamp(time, body, &logger);
  pose.header.stamp = corrected_time;
  odom.header.stamp = corrected_time;

  if (config.publishPose)
  {
    pose.header.frame_id = config.parentFrameId;
    posePublisher->publish(pose);
  }

  tf2::Quaternion q(pose.pose.orientation.x,
                   pose.pose.orientation.y,
                   pose.pose.orientation.z,
                   pose.pose.orientation.w);

  if (config.publishOdom)
  {
    odom.header.frame_id = config.parentFrameId;
    odom.child_frame_id = config.childFrameId;
    odomPublisher->publish(odom);
  }
  // publish 2D pose
#ifdef MOCAP_OPTITRACK_HAS_POSE2D
  if (config.publishPose2d)
  {
    geometry_msgs::msg::Pose2D pose2d;
    pose2d.x = pose.pose.position.x;
    pose2d.y = pose.pose.position.y;
    pose2d.theta = tf2::getYaw(q);
    pose2dPublisher->publish(pose2d);
  }
#endif

  if (config.publishTf)
  {
    geometry_msgs::msg::TransformStamped transformStamped;
    transformStamped.header.frame_id = config.parentFrameId;
    transformStamped.header.stamp = time;
    transformStamped.child_frame_id = config.childFrameId;
    transformStamped.transform.rotation.x = q.x();
    transformStamped.transform.rotation.y = q.y();
    transformStamped.transform.rotation.z = q.z();
    transformStamped.transform.rotation.w = q.w();
    transformStamped.transform.translation.x = pose.pose.position.x;
    transformStamped.transform.translation.y = pose.pose.position.y;
    transformStamped.transform.translation.z = pose.pose.position.z;

    tfPublisher.sendTransform(transformStamped);
  }
}


rclcpp::Time RigidBodyPublisher::syncedStamp(rclcpp::Time const& time, RigidBody const& body,
                                              rclcpp::Logger* logger)
{
  double curTimeDifference = time.seconds() - body.trackTimestamp;

  // If timeDifference is 0 it has not yet been set
  if (timeDifference == 0){
    if (logger) RCLCPP_INFO(*logger, "Initial clock sync: %.0f seconds", curTimeDifference);
    timeDifference = curTimeDifference;
  }

  // Clock sync can be improved if the current timeDifference is the lowest seen
  if (curTimeDifference < timeDifference){
    if (logger) RCLCPP_INFO(*logger, "Improving clock sync by %.5f seconds", timeDifference - curTimeDifference);
    timeDifference = curTimeDifference;
  }

  // Calculate correct timestamp using time difference
  double corStamp = body.trackTimestamp + timeDifference;
  return rclcpp::Time((int)corStamp, (corStamp-floor(corStamp)) * 1000000000 );
}

void RigidBodyPublisher::publishHealth(rclcpp::Time const& time, RigidBody const& body,
                                       std::vector<LabeledMarker> const& markers, int frameNumber)
{
  framesSinceLost = body.isTrackingValid ? framesSinceLost + 1 : 0;
  if (!config.publishHealth)
  {
    return;
  }

  mocap_optitrack::msg::RigidBodyHealth msg;
  // ponytail: only syncs the clock, logging stays with the pose path to avoid duplicate messages
  msg.header.stamp = syncedStamp(time, body, nullptr);
  msg.header.frame_id = config.parentFrameId;
  msg.body_id = body.bodyId;
  msg.frame_number = frameNumber;
  msg.tracking_valid = body.isTrackingValid;
  msg.markers_expected = config.healthExpectedMarkers;
  msg.mean_error = body.meanMarkerError;
  msg.frames_since_lost = framesSinceLost;

  int seen = 0;
  float maxResidual = 0;
  for (auto const& m : markers)
  {
    if (m.modelId == body.bodyId && !m.bOccluded)
    {
      seen++;
      maxResidual = std::max(maxResidual, m.residual);
    }
  }
  msg.markers_seen = seen;
  msg.max_residual = maxResidual;

  msg.healthy = body.isTrackingValid
    && body.meanMarkerError <= config.healthMaxMeanError
    && seen >= config.healthMinMarkers
    && maxResidual <= config.healthMaxResidual
    && framesSinceLost >= (uint32_t)config.healthMinFramesSinceLost;

  healthPublisher->publish(msg);
}


RigidBodyPublishDispatcher::RigidBodyPublishDispatcher(
  rclcpp::Node::SharedPtr &node, 
  Version const& natNetVersion,
  PublisherConfigurations const& configs)
{
  for (auto const& config : configs)
  {
    rigidBodyPublisherMap[config.rigidBodyId] = 
      RigidBodyPublisherPtr(new RigidBodyPublisher(node, natNetVersion, config));
  }
}

void RigidBodyPublishDispatcher::publish(
  rclcpp::Time const& time,
  std::vector<RigidBody> const& rigidBodies,
  std::vector<LabeledMarker> const& labeledMarkers,
  int frameNumber,
  rclcpp::Logger logger)
{
  for (auto const& rigidBody : rigidBodies)
  {
    auto const& iter = rigidBodyPublisherMap.find(rigidBody.bodyId);

    if (iter != rigidBodyPublisherMap.end())
    {
      (*iter->second).publish(time, rigidBody, logger);
      (*iter->second).publishHealth(time, rigidBody, labeledMarkers, frameNumber);
    }
  }
}

}  // namespace mocap_optitrack

