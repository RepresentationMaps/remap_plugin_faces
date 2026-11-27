// Copyright 2025 PAL Robotics, S.L.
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

#ifndef REMAP_PLUGIN_FACES__PLUGIN_FACES_HPP_
#define REMAP_PLUGIN_FACES__PLUGIN_FACES_HPP_

#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <remap_plugin_base/plugin_base.hpp>
#include <remap_plugin_base/semantic_plugin.hpp>

#include <hri/hri.hpp>

namespace remap
{
namespace plugins
{
class PluginFaces : public SemanticPlugin
{
private:
  // A human agent, as seen this cycle. `id` is the ROS4HRI person id when the
  // face is associated with a tracked person, the face id otherwise; the
  // regions are named after it: face_<id> (head sphere), gaze_<id> (cone).
  struct Agent
  {
    std::string id;
    openvdb::Vec3d head;
    bool has_gaze = false;
    openvdb::Vec3d eye;
    openvdb::Vec3d axis;   // unit
  };

  rclcpp::Executor::SharedPtr hri_executor_;
  rclcpp::Node::SharedPtr hri_node_;
  std::shared_ptr<hri::HRIListener> hri_listener_;

  // regions inserted in the last run(), removed at the next one
  std::vector<std::string> old_regions_;
  std::map<std::string, Agent> agents_;

  // the robot's camera (gaze_<robot>'s apex), to tell when a human sees it
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  bool robot_params_read_ = false;
  std::string robot_name_;
  std::string robot_gaze_frame_;
  std::optional<openvdb::Vec3d> robot_camera_;

  std::set<std::string> facts_;          // currently asserted (sees/looksAt)
  std::set<std::string> typed_agents_;   // `<id> rdf:type oro:Human` asserted

  void representGaze(
    const geometry_msgs::msg::TransformStamped & gaze_transform,
    const std::string & gaze_id);

  void readRobotParameters();

public:
  PluginFaces();
  PluginFaces(
    std::shared_ptr<map_handler::SemanticMapHandler> & semantic_map,
    std::shared_ptr<remap::regions_register::RegionsRegister> & regions_register);
  ~PluginFaces();
  void run() override;
  void initialize() override;
  void storeEntitiesRelationships(
    std::map<std::string, std::map<std::string, std::string>> relationships_matrix) override;

  double gaze_length_ = 2.0;
  double gaze_aperture_ = 0.7;
  double attention_aperture_ = 0.25;
};
}    // namespace plugins
}  // namespace remap
#endif  // REMAP_PLUGIN_FACES__PLUGIN_FACES_HPP_
