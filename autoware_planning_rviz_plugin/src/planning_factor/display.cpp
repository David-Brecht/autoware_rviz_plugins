// Copyright 2024 TIER IV, Inc.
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

#include "autoware_planning_rviz_plugin/planning_factor/display.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/parse_color.hpp>

#include <OgreMaterialManager.h>
#include <OgreResourceGroupManager.h>

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace rviz_plugins
{

namespace
{
// Fixed Z-offset between stacked text rows (in meters, world space)
constexpr float kTextRowHeight = 0.5f;
}  // namespace

AutowarePlanningFactorDisplay::~AutowarePlanningFactorDisplay()
{
  if (initialized()) {
    scene_manager_->destroyManualObject(point_manual_object_);
    clearTextNodes(velocity_texts_, velocity_text_nodes_);
    clearTextNodes(shift_length_texts_, shift_length_text_nodes_);
    clearTextNodes(distance_texts_, distance_text_nodes_);
    clearTextNodes(module_texts_, module_text_nodes_);
  }
}

void AutowarePlanningFactorDisplay::onInitialize()
{
  MFDClass::onInitialize();
  point_manual_object_ = scene_manager_->createManualObject();
  point_manual_object_->setDynamic(true);
  scene_node_->attachObject(point_manual_object_);
}

void AutowarePlanningFactorDisplay::reset()
{
  MFDClass::reset();
  point_manual_object_->clear();
  clearTextNodes(velocity_texts_, velocity_text_nodes_);
  clearTextNodes(shift_length_texts_, shift_length_text_nodes_);
  clearTextNodes(distance_texts_, distance_text_nodes_);
  clearTextNodes(module_texts_, module_text_nodes_);
}

void AutowarePlanningFactorDisplay::resizeTextNodes(
  const size_t required, std::vector<rviz_rendering::MovableText *> & texts,
  std::vector<Ogre::SceneNode *> & nodes)
{
  while (texts.size() < required) {
    Ogre::SceneNode * node = scene_node_->createChildSceneNode();
    auto * text = new rviz_rendering::MovableText("not initialized", "Liberation Sans", 0.1);
    text->setVisible(false);
    text->setTextAlignment(
      rviz_rendering::MovableText::H_CENTER, rviz_rendering::MovableText::V_ABOVE);
    node->attachObject(text);
    texts.push_back(text);
    nodes.push_back(node);
  }
  while (texts.size() > required) {
    const size_t idx = texts.size() - 1;
    Ogre::SceneNode * node = nodes[idx];
    node->detachAllObjects();
    node->removeAndDestroyAllChildren();
    scene_manager_->destroySceneNode(node);
    delete texts[idx];
    texts.pop_back();
    nodes.pop_back();
  }
}

void AutowarePlanningFactorDisplay::clearTextNodes(
  std::vector<rviz_rendering::MovableText *> & texts, std::vector<Ogre::SceneNode *> & nodes)
{
  for (size_t i = 0; i < texts.size(); ++i) {
    Ogre::SceneNode * node = nodes[i];
    node->detachAllObjects();
    node->removeAndDestroyAllChildren();
    scene_manager_->destroySceneNode(node);
    delete texts[i];
  }
  texts.clear();
  nodes.clear();
}

void AutowarePlanningFactorDisplay::processMessage(
  const autoware_internal_planning_msgs::msg::PlanningFactorArray::ConstSharedPtr msg)
{
  using ControlPoint = autoware_internal_planning_msgs::msg::ControlPoint;

  // Flatten all control points, preserving their factor context
  struct ControlPointInfo
  {
    const ControlPoint * cp;
    std::string module;
    std::string detail;
  };

  std::vector<ControlPointInfo> all_points;
  all_points.reserve(msg->factors.size() * 2);
  for (const auto & factor : msg->factors) {
    for (const auto & cp : factor.control_points) {
      all_points.push_back({&cp, factor.module, factor.detail});
    }
  }
  const size_t num_points = all_points.size();

  // Apply frame transform (identity when fixed_frame == msg frame)
  Ogre::Vector3 frame_position;
  Ogre::Quaternion frame_orientation;
  if (!context_->getFrameManager()->getTransform(
        msg->header, frame_position, frame_orientation)) {
    RCLCPP_DEBUG(
      rclcpp::get_logger("AutowarePlanningFactorDisplay"),
      "Error transforming from frame '%s' to frame '%s'", msg->header.frame_id.c_str(),
      qPrintable(fixed_frame_));
  }
  scene_node_->setPosition(frame_position);
  scene_node_->setOrientation(frame_orientation);

  // --- Render dots ---
  point_manual_object_->clear();
  if (property_point_view_.getBool() && num_points > 0) {
    Ogre::MaterialPtr material = Ogre::MaterialManager::getSingleton().getByName(
      "BaseWhiteNoLighting", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
    material->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
    material->setDepthWriteEnabled(false);

    Ogre::ColourValue color =
      rviz_common::properties::qtToOgre(property_point_color_.getColor());
    color.a = property_point_alpha_.getFloat();
    const double radius = property_point_radius_.getFloat();

    point_manual_object_->estimateVertexCount(num_points * 3 * 8);
    point_manual_object_->begin("BaseWhiteNoLighting", Ogre::RenderOperation::OT_TRIANGLE_LIST);

    for (const auto & info : all_points) {
      const double px = info.cp->pose.position.x;
      const double py = info.cp->pose.position.y;
      const double pz = info.cp->pose.position.z;
      for (size_t s = 0; s < 8; ++s) {
        const double curr = static_cast<double>(s) / 8.0 * 2.0 * M_PI;
        const double next = static_cast<double>(s + 1) / 8.0 * 2.0 * M_PI;
        point_manual_object_->position(
          px + radius * std::cos(curr), py + radius * std::sin(curr), pz);
        point_manual_object_->colour(color);
        point_manual_object_->position(
          px + radius * std::cos(next), py + radius * std::sin(next), pz);
        point_manual_object_->colour(color);
        point_manual_object_->position(px, py, pz);
        point_manual_object_->colour(color);
      }
    }
    point_manual_object_->end();
  }

  // --- Resize text node arrays ---
  resizeTextNodes(num_points, velocity_texts_, velocity_text_nodes_);
  resizeTextNodes(num_points, shift_length_texts_, shift_length_text_nodes_);
  resizeTextNodes(num_points, distance_texts_, distance_text_nodes_);
  resizeTextNodes(num_points, module_texts_, module_text_nodes_);

  // --- Render text labels ---
  for (size_t i = 0; i < num_points; ++i) {
    const auto & info = all_points[i];
    const float px = static_cast<float>(info.cp->pose.position.x);
    const float py = static_cast<float>(info.cp->pose.position.y);
    const float pz = static_cast<float>(info.cp->pose.position.z);

    // Row 0: velocity
    {
      auto * node = velocity_text_nodes_[i];
      auto * text = velocity_texts_[i];
      if (property_velocity_text_view_.getBool()) {
        node->setPosition(Ogre::Vector3(px, py, pz));
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(2) << info.cp->velocity << " m/s";
        text->setCaption(ss.str());
        text->setCharacterHeight(property_velocity_text_scale_.getFloat());
        text->setVisible(true);
      } else {
        text->setVisible(false);
      }
    }

    // Row 1: shift length
    {
      auto * node = shift_length_text_nodes_[i];
      auto * text = shift_length_texts_[i];
      if (property_shift_length_text_view_.getBool()) {
        node->setPosition(Ogre::Vector3(px, py, pz + kTextRowHeight));
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(2) << info.cp->shift_length << " m";
        text->setCaption(ss.str());
        text->setCharacterHeight(property_shift_length_text_scale_.getFloat());
        text->setVisible(true);
      } else {
        text->setVisible(false);
      }
    }

    // Row 2: distance
    {
      auto * node = distance_text_nodes_[i];
      auto * text = distance_texts_[i];
      if (property_distance_text_view_.getBool()) {
        node->setPosition(Ogre::Vector3(px, py, pz + 2.0f * kTextRowHeight));
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(2) << info.cp->distance << " m";
        text->setCaption(ss.str());
        text->setCharacterHeight(property_distance_text_scale_.getFloat());
        text->setVisible(true);
      } else {
        text->setVisible(false);
      }
    }

    // Row 3: module name (and detail if non-empty)
    {
      auto * node = module_text_nodes_[i];
      auto * text = module_texts_[i];
      if (property_module_text_view_.getBool()) {
        node->setPosition(Ogre::Vector3(px, py, pz + 3.0f * kTextRowHeight));
        std::string caption = info.module;
        if (!info.detail.empty()) {
          caption += "\n" + info.detail;
        }
        text->setCaption(caption);
        text->setCharacterHeight(property_module_text_scale_.getFloat());
        text->setVisible(true);
      } else {
        text->setVisible(false);
      }
    }
  }
}

}  // namespace rviz_plugins

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(rviz_plugins::AutowarePlanningFactorDisplay, rviz_common::Display)
