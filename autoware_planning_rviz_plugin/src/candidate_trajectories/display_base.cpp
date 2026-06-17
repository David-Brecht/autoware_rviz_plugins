// Copyright 2025 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware_planning_rviz_plugin/candidate_trajectories/display_base.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/parse_color.hpp>
#include <rviz_common/validate_floats.hpp>
#include <tf2/utils.hpp>

#include <OgreManualObject.h>
#include <OgreMaterialManager.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#define EIGEN_MPL2_ONLY
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace rviz_plugins
{

template <typename MessageType>
CandidateTrajectoriesDisplayBase<MessageType>::CandidateTrajectoriesDisplayBase()
: property_topic_{"Topic", "", "", "", this},
  property_path_view_{"View Path", true, "", this},
  property_path_width_view_{"Constant Width", false, "", &property_path_view_},
  property_path_width_{"Width", 2.0, "", &property_path_view_},
  property_path_alpha_{"Alpha", 1.0, "", &property_path_view_},
  property_coloring_mode_{"Coloring Mode", 0, "", &property_path_view_},
  property_fade_out_distance_{"Fade Out Distance [m]", 0.0, "", &property_path_view_},
  property_velocity_color_min_{
    "Min Velocity Color", QColor("#3F2EE3"), "", &property_coloring_mode_},
  property_velocity_color_mid_{
    "Mid Velocity Color", QColor("#208AAE"), "", &property_coloring_mode_},
  property_velocity_color_max_{
    "Max Velocity Color", QColor("#00E678"), "", &property_coloring_mode_},
  property_vel_max_{"Vel Max [m/s]", 3.0, "", &property_coloring_mode_},
  property_velocity_view_{"View Velocity", true, "", this},
  property_velocity_alpha_{"Alpha", 1.0, "", &property_velocity_view_},
  property_velocity_scale_{"Scale", 0.3, "", &property_velocity_view_},
  property_velocity_color_view_{"Constant Color", false, "", &property_velocity_view_},
  property_velocity_color_{"Color", Qt::black, "", &property_velocity_view_},
  property_footprint_view_{"View Footprint", false, "", this},
  property_footprint_alpha_{"Alpha", 1.0, "", &property_footprint_view_},
  property_footprint_color_{"Color", QColor(230, 230, 50), "", &property_footprint_view_},
  property_vehicle_length_{"Vehicle Length", 4.77, "", &property_footprint_view_},
  property_vehicle_width_{"Vehicle Width", 1.83, "", &property_footprint_view_},
  property_rear_overhang_{"Rear Overhang", 1.03, "", &property_footprint_view_},
  property_offset_{"Offset from BaseLink", 0.0, "", &property_footprint_view_},
  property_point_view_{"View Point", false, "", this},
  property_point_alpha_{"Alpha", 1.0, "", &property_point_view_},
  property_point_color_{"Color", QColor(0, 60, 255), "", &property_point_view_},
  property_point_radius_{"Radius", 0.1, "", &property_point_view_},
  property_point_offset_{"Offset", 0.0, "", &property_point_view_},
  property_generator_text_view_{"View Generator Names", true, "", this},
  property_generator_text_scale_{"Generator Text Scale", 0.5, "", &property_generator_text_view_}
{
  // Initialize property constraints only - signal connections must be done in derived classes
  initializePropertyConstraints();
}

template <typename MessageType>
CandidateTrajectoriesDisplayBase<MessageType>::~CandidateTrajectoriesDisplayBase()
{
  if (this->initialized()) {
    for (auto * obj : path_manual_objects_) {
      this->scene_manager_->destroyManualObject(obj);
    }
    for (auto * obj : velocity_manual_objects_) {
      this->scene_manager_->destroyManualObject(obj);
    }
    for (auto * obj : footprint_manual_objects_) {
      this->scene_manager_->destroyManualObject(obj);
    }
    for (auto * obj : point_manual_objects_) {
      this->scene_manager_->destroyManualObject(obj);
    }
    for (auto * text : generator_texts_) {
      delete text;
    }
    for (auto * node : generator_text_nodes_) {
      node->removeAndDestroyAllChildren();
      node->detachAllObjects();
      this->scene_manager_->destroySceneNode(node);
    }
  }
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::onInitialize()
{
  Display::onInitialize();
  property_topic_.initialize(this->context_->getRosNodeAbstraction());
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::onEnable()
{
  subscribe();
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::onDisable()
{
  unsubscribe();
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::reset()
{
  Display::reset();
  for (auto * obj : path_manual_objects_) {
    obj->clear();
  }
  for (auto * obj : velocity_manual_objects_) {
    obj->clear();
  }
  for (auto * obj : footprint_manual_objects_) {
    obj->clear();
  }
  for (auto * obj : point_manual_objects_) {
    obj->clear();
  }
  for (auto * text : generator_texts_) {
    text->setVisible(false);
  }
}

template <typename MessageType>
std::unique_ptr<Ogre::ColourValue>
CandidateTrajectoriesDisplayBase<MessageType>::setColorDependsOnVelocity(const double velocity)
{
  const double vel_max = property_vel_max_.getFloat();
  const double ratio = std::min(std::max(velocity / vel_max, 0.0), 1.0);

  if (ratio < 0.5) {
    return gradation(
      property_velocity_color_min_.getColor(), property_velocity_color_mid_.getColor(),
      ratio * 2.0);
  } else {
    return gradation(
      property_velocity_color_mid_.getColor(), property_velocity_color_max_.getColor(),
      (ratio - 0.5) * 2.0);
  }
}

template <typename MessageType>
std::unique_ptr<Ogre::ColourValue> CandidateTrajectoriesDisplayBase<MessageType>::gradation(
  const QColor & color_min, const QColor & color_max, const double ratio)
{
  std::unique_ptr<Ogre::ColourValue> color_ptr(new Ogre::ColourValue);
  color_ptr->g =
    static_cast<float>(color_max.greenF() * ratio + color_min.greenF() * (1.0 - ratio));
  color_ptr->r = static_cast<float>(color_max.redF() * ratio + color_min.redF() * (1.0 - ratio));
  color_ptr->b = static_cast<float>(color_max.blueF() * ratio + color_min.blueF() * (1.0 - ratio));
  color_ptr->a = 1.0f;
  return color_ptr;
}

template <typename MessageType>
bool CandidateTrajectoriesDisplayBase<MessageType>::validateFloats(
  const typename MessageType::ConstSharedPtr & /* msg_ptr */)
{
  // This will be specialized for each message type
  return true;
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::subscribe()
{
  if (!this->isEnabled()) {
    return;
  }

  if (subscription_) {
    unsubscribe();
  }

  try {
    auto node = this->context_->getRosNodeAbstraction().lock()->get_raw_node();
    const auto topic_name = property_topic_.getTopicStd();
    if (topic_name.empty()) {
      return;
    }

    subscription_ = node->template create_subscription<MessageType>(
      topic_name, 10, [this](const typename MessageType::SharedPtr msg) {
        this->last_msg_ptr_ = msg;
        processMessage(msg);
      });
    this->setStatus(rviz_common::properties::StatusProperty::Ok, "Topic", "OK");
  } catch (const std::exception & e) {
    this->setStatus(
      rviz_common::properties::StatusProperty::Error, "Topic",
      QString("Error subscribing: ") + e.what());
  }
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::unsubscribe()
{
  subscription_.reset();
}

// Helper method implementations

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::initializePropertyConstraints()
{
  // Set property value ranges
  property_path_width_.setMin(0.0);
  property_path_alpha_.setMin(0.0);
  property_path_alpha_.setMax(1.0);
  property_vel_max_.setMin(0.1);
  property_fade_out_distance_.setMin(0.0);
  property_velocity_alpha_.setMin(0.0);
  property_velocity_alpha_.setMax(1.0);
  property_velocity_scale_.setMin(0.1);
  property_velocity_scale_.setMax(10.0);
  property_footprint_alpha_.setMin(0.0);
  property_footprint_alpha_.setMax(1.0);
  property_vehicle_length_.setMin(0.0);
  property_vehicle_width_.setMin(0.0);
  property_rear_overhang_.setMin(0.0);
  property_point_alpha_.setMin(0.0);
  property_point_alpha_.setMax(1.0);
  property_point_radius_.setMin(0.0);
  property_generator_text_scale_.setMin(0.1);
  property_generator_text_scale_.setMax(10.0);
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::resizeManualObjects(size_t num_trajectories)
{
  // Add objects if we need more
  while (path_manual_objects_.size() < num_trajectories) {
    auto * path_obj = this->scene_manager_->createManualObject();
    auto * vel_obj = this->scene_manager_->createManualObject();
    auto * footprint_obj = this->scene_manager_->createManualObject();
    auto * point_obj = this->scene_manager_->createManualObject();
    path_obj->setDynamic(true);
    vel_obj->setDynamic(true);
    footprint_obj->setDynamic(true);
    point_obj->setDynamic(true);
    this->scene_node_->attachObject(path_obj);
    this->scene_node_->attachObject(vel_obj);
    this->scene_node_->attachObject(footprint_obj);
    this->scene_node_->attachObject(point_obj);
    path_manual_objects_.push_back(path_obj);
    velocity_manual_objects_.push_back(vel_obj);
    footprint_manual_objects_.push_back(footprint_obj);
    point_manual_objects_.push_back(point_obj);
  }

  // Remove excess objects
  while (path_manual_objects_.size() > num_trajectories) {
    auto * path_obj = path_manual_objects_.back();
    auto * vel_obj = velocity_manual_objects_.back();
    auto * footprint_obj = footprint_manual_objects_.back();
    auto * point_obj = point_manual_objects_.back();
    this->scene_manager_->destroyManualObject(path_obj);
    this->scene_manager_->destroyManualObject(vel_obj);
    this->scene_manager_->destroyManualObject(footprint_obj);
    this->scene_manager_->destroyManualObject(point_obj);
    path_manual_objects_.pop_back();
    velocity_manual_objects_.pop_back();
    footprint_manual_objects_.pop_back();
    point_manual_objects_.pop_back();
  }
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::clearManualObjects()
{
  for (auto * obj : path_manual_objects_) {
    obj->clear();
  }
  for (auto * obj : velocity_manual_objects_) {
    obj->clear();
  }
  for (auto * obj : footprint_manual_objects_) {
    obj->clear();
  }
  for (auto * obj : point_manual_objects_) {
    obj->clear();
  }
}

template <typename MessageType>
void CandidateTrajectoriesDisplayBase<MessageType>::visualizeFootprintAndPoint(
  const autoware_internal_planning_msgs::msg::CandidateTrajectory & trajectory,
  const size_t traj_idx)
{
  if (trajectory.points.empty()) {
    return;
  }

  auto * footprint_obj = footprint_manual_objects_[traj_idx];
  auto * point_obj = point_manual_objects_[traj_idx];

  footprint_obj->estimateVertexCount(trajectory.points.size() * 4 * 2);
  footprint_obj->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_LINE_LIST);
  point_obj->estimateVertexCount(trajectory.points.size() * 3 * 8);
  point_obj->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_TRIANGLE_LIST);

  const float offset_from_baselink = property_offset_.getFloat();
  const float top =
    property_vehicle_length_.getFloat() - property_rear_overhang_.getFloat() - offset_from_baselink;
  const float bottom = -property_rear_overhang_.getFloat() + offset_from_baselink;
  const float left = -property_vehicle_width_.getFloat() / 2.0f;
  const float right = property_vehicle_width_.getFloat() / 2.0f;

  for (const auto & point : trajectory.points) {
    const auto & pose = point.pose;

    if (property_footprint_view_.getBool()) {
      Ogre::ColourValue color =
        rviz_common::properties::qtToOgre(property_footprint_color_.getColor());
      color.a = property_footprint_alpha_.getFloat();

      const std::array<float, 4> lon_offset_vec{top, top, bottom, bottom};
      const std::array<float, 4> lat_offset_vec{left, right, right, left};
      const Eigen::Quaternionf quat(
        static_cast<float>(pose.orientation.w), static_cast<float>(pose.orientation.x),
        static_cast<float>(pose.orientation.y), static_cast<float>(pose.orientation.z));

      for (int f_idx = 0; f_idx < 4; ++f_idx) {
        {
          const Eigen::Vector3f offset_vec{
            lon_offset_vec.at(f_idx), lat_offset_vec.at(f_idx), 0.0f};
          const auto offset_to_edge = quat * offset_vec;
          footprint_obj->position(
            pose.position.x + offset_to_edge.x(), pose.position.y + offset_to_edge.y(),
            pose.position.z);
          footprint_obj->colour(color);
        }
        {
          const Eigen::Vector3f offset_vec{
            lon_offset_vec.at((f_idx + 1) % 4), lat_offset_vec.at((f_idx + 1) % 4), 0.0f};
          const auto offset_to_edge = quat * offset_vec;
          footprint_obj->position(
            pose.position.x + offset_to_edge.x(), pose.position.y + offset_to_edge.y(),
            pose.position.z);
          footprint_obj->colour(color);
        }
      }
    }

    if (property_point_view_.getBool()) {
      Ogre::ColourValue color = rviz_common::properties::qtToOgre(property_point_color_.getColor());
      color.a = property_point_alpha_.getFloat();

      const double offset = property_point_offset_.getFloat();
      const double yaw = tf2::getYaw(pose.orientation);
      const double base_x = pose.position.x + offset * std::cos(yaw);
      const double base_y = pose.position.y + offset * std::sin(yaw);
      const double base_z = pose.position.z;
      const double radius = property_point_radius_.getFloat();

      for (size_t s_idx = 0; s_idx < 8; ++s_idx) {
        const double current_angle = static_cast<double>(s_idx) / 8.0 * 2.0 * M_PI;
        const double next_angle = static_cast<double>(s_idx + 1) / 8.0 * 2.0 * M_PI;
        point_obj->position(
          base_x + radius * std::cos(current_angle), base_y + radius * std::sin(current_angle),
          base_z);
        point_obj->colour(color);
        point_obj->position(
          base_x + radius * std::cos(next_angle), base_y + radius * std::sin(next_angle), base_z);
        point_obj->colour(color);
        point_obj->position(base_x, base_y, base_z);
        point_obj->colour(color);
      }
    }
  }

  footprint_obj->end();
  point_obj->end();
}

// Slot implementations moved to derived classes for proper Qt MOC support

// Explicit instantiation for the message types we support
template class CandidateTrajectoriesDisplayBase<
  autoware_internal_planning_msgs::msg::CandidateTrajectories>;
template class CandidateTrajectoriesDisplayBase<
  autoware_internal_planning_msgs::msg::ScoredCandidateTrajectories>;

}  // namespace rviz_plugins
