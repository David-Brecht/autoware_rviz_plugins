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

#ifndef AUTOWARE_PLANNING_RVIZ_PLUGIN__PLANNING_FACTOR__DISPLAY_HPP_
#define AUTOWARE_PLANNING_RVIZ_PLUGIN__PLANNING_FACTOR__DISPLAY_HPP_

#include <rviz_common/message_filter_display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_rendering/objects/movable_text.hpp>

#include <autoware_internal_planning_msgs/msg/planning_factor_array.hpp>

#include <OgreManualObject.h>
#include <OgreSceneNode.h>

#include <vector>

namespace rviz_plugins
{

class AutowarePlanningFactorDisplay
: public rviz_common::MessageFilterDisplay<
    autoware_internal_planning_msgs::msg::PlanningFactorArray>
{
  Q_OBJECT

public:
  AutowarePlanningFactorDisplay()
  : // points
    property_point_view_{"View Points", true, "", this},
    property_point_color_{"Color", QColor(0, 60, 255), "", &property_point_view_},
    property_point_alpha_{"Alpha", 1.0, "", &property_point_view_},
    property_point_radius_{"Radius", 0.3, "[m]", &property_point_view_},
    // velocity text
    property_velocity_text_view_{"View Velocity", false, "", this},
    property_velocity_text_scale_{"Scale", 0.3, "", &property_velocity_text_view_},
    // shift length text
    property_shift_length_text_view_{"View Shift Length", false, "", this},
    property_shift_length_text_scale_{"Scale", 0.3, "", &property_shift_length_text_view_},
    // distance text
    property_distance_text_view_{"View Distance", false, "", this},
    property_distance_text_scale_{"Scale", 0.3, "", &property_distance_text_view_},
    // module name text
    property_module_text_view_{"View Module Name", false, "", this},
    property_module_text_scale_{"Scale", 0.3, "", &property_module_text_view_}
  {
    property_point_alpha_.setMin(0.0);
    property_point_alpha_.setMax(1.0);
    property_point_radius_.setMin(0.01);
  }

  ~AutowarePlanningFactorDisplay() override;
  void onInitialize() override;
  void reset() override;

private:
  void processMessage(
    const autoware_internal_planning_msgs::msg::PlanningFactorArray::ConstSharedPtr msg) override;

  void resizeTextNodes(
    size_t required, std::vector<rviz_rendering::MovableText *> & texts,
    std::vector<Ogre::SceneNode *> & nodes);

  void clearTextNodes(
    std::vector<rviz_rendering::MovableText *> & texts,
    std::vector<Ogre::SceneNode *> & nodes);

  Ogre::ManualObject * point_manual_object_{nullptr};

  std::vector<rviz_rendering::MovableText *> velocity_texts_;
  std::vector<Ogre::SceneNode *> velocity_text_nodes_;

  std::vector<rviz_rendering::MovableText *> shift_length_texts_;
  std::vector<Ogre::SceneNode *> shift_length_text_nodes_;

  std::vector<rviz_rendering::MovableText *> distance_texts_;
  std::vector<Ogre::SceneNode *> distance_text_nodes_;

  std::vector<rviz_rendering::MovableText *> module_texts_;
  std::vector<Ogre::SceneNode *> module_text_nodes_;

  rviz_common::properties::BoolProperty property_point_view_;
  rviz_common::properties::ColorProperty property_point_color_;
  rviz_common::properties::FloatProperty property_point_alpha_;
  rviz_common::properties::FloatProperty property_point_radius_;

  rviz_common::properties::BoolProperty property_velocity_text_view_;
  rviz_common::properties::FloatProperty property_velocity_text_scale_;

  rviz_common::properties::BoolProperty property_shift_length_text_view_;
  rviz_common::properties::FloatProperty property_shift_length_text_scale_;

  rviz_common::properties::BoolProperty property_distance_text_view_;
  rviz_common::properties::FloatProperty property_distance_text_scale_;

  rviz_common::properties::BoolProperty property_module_text_view_;
  rviz_common::properties::FloatProperty property_module_text_scale_;
};

}  // namespace rviz_plugins

#endif  // AUTOWARE_PLANNING_RVIZ_PLUGIN__PLANNING_FACTOR__DISPLAY_HPP_
