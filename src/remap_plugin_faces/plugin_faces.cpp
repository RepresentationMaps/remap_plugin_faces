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

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include "remap_plugin_faces/plugin_faces.hpp"

namespace remap
{
namespace plugins
{
PluginFaces::PluginFaces()
: SemanticPlugin() {}

PluginFaces::PluginFaces(
  std::shared_ptr<map_handler::SemanticMapHandler> & semantic_map,
  std::shared_ptr<remap::regions_register::RegionsRegister> & regions_register)
: SemanticPlugin(semantic_map, regions_register) {}

PluginFaces::~PluginFaces()
{
  semantic_map_.reset();
  regions_register_.reset();
}

void PluginFaces::representGaze(
  const geometry_msgs::msg::TransformStamped & gaze_transform,
  const std::string & gaze_id)
{
  auto gaze_translation = gaze_transform.transform.translation;
  auto gaze_rotation = gaze_transform.transform.rotation;

  tf2::Quaternion q_A_to_B(
    gaze_rotation.x,
    gaze_rotation.y,
    gaze_rotation.z,
    gaze_rotation.w);
  q_A_to_B.normalize();

  tf2::Vector3 axis_in_B(0.0, 0.0, 1.0);
  auto axis_in_A = tf2::quatRotate(q_A_to_B, axis_in_B);

  openvdb::Vec3d gaze_direction(
    axis_in_A.getX(),
    axis_in_A.getY(),
    axis_in_A.getZ());
  openvdb::Vec3d gaze_origin(
    gaze_translation.x,
    gaze_translation.y,
    gaze_translation.z);
  semantic_map_->insertSemanticCone(
    gaze_aperture_,
    gaze_length_,
    gaze_direction,
    std::string("gaze_") + gaze_id,
    *regions_register_,
    gaze_origin);
}

void PluginFaces::initialize()
{
  RCLCPP_INFO(node_ptr_->get_logger(), "PluginFaces initializing");

  // The gaze cone is rebuilt every cycle: its volume (~ length^3) dominates
  // the grid at fine voxel sizes, so size it to the scene.
  auto descriptor = rcl_interfaces::msg::ParameterDescriptor{};
  descriptor.description = "Length of people's gaze cones (m)";
  node_ptr_->declare_parameter("plugin/faces/gaze_length", 2.0, descriptor);
  descriptor.description = "Aperture of people's gaze cones (rad, full angle): "
    "what they see (oro:sees)";
  node_ptr_->declare_parameter("plugin/faces/gaze_aperture", 0.7, descriptor);
  descriptor.description = "Aperture of people's focus of attention (rad, full angle, "
    "around the gaze axis): what they look at (oro:looksAt)";
  node_ptr_->declare_parameter("plugin/faces/attention_aperture", 0.25, descriptor);
  gaze_length_ = node_ptr_->get_parameter("plugin/faces/gaze_length").as_double();
  gaze_aperture_ = node_ptr_->get_parameter("plugin/faces/gaze_aperture").as_double();
  attention_aperture_ = node_ptr_->get_parameter("plugin/faces/attention_aperture").as_double();

  hri_executor_ = rclcpp::executors::MultiThreadedExecutor::make_shared();
  hri_node_ = rclcpp::Node::make_shared("hri_node_remap_plugin_faces");
  hri_executor_->add_node(hri_node_);
  hri_listener_ = hri::HRIListener::create(hri_node_);
  hri_listener_->setReferenceFrame(semantic_map_->getFixedFrame());

  // spun by hri_executor_, with the HRI listener
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(hri_node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, hri_node_, false);
}

void PluginFaces::readRobotParameters()
{
  // declared by remap_plugin_robot, if loaded (possibly after this plugin)
  if (robot_params_read_) {
    return;
  }
  if (node_ptr_->has_parameter("plugin/robot/robot_name") &&
    node_ptr_->has_parameter("plugin/robot/gaze_frame"))
  {
    robot_name_ = node_ptr_->get_parameter("plugin/robot/robot_name").as_string();
    robot_gaze_frame_ = node_ptr_->get_parameter("plugin/robot/gaze_frame").as_string();
    robot_params_read_ = true;
    RCLCPP_INFO(
      node_ptr_->get_logger(), "PluginFaces: robot '%s', camera frame '%s'",
      robot_name_.c_str(), robot_gaze_frame_.c_str());
  }
}

void PluginFaces::run()
{
  hri_executor_->spin_all(std::chrono::milliseconds(50));
  readRobotParameters();

  for (const auto & region : old_regions_) {
    semantic_map_->removeRegion(region, *regions_register_);
  }
  old_regions_.clear();
  agents_.clear();

  // face id -> person id, for the faces associated with a tracked person
  std::map<std::string, std::string> person_of_face;
  for (const auto & person : hri_listener_->getTrackedPersons()) {
    auto face = person.second->face();
    if (face) {
      person_of_face[face->id()] = person.first;
    }
  }

  for (const auto & face : hri_listener_->getFaces()) {
    if (!face.second->valid()) {
      continue;
    }
    auto person = person_of_face.find(face.first);
    Agent agent;
    agent.id = (person != person_of_face.end()) ? person->second : face.first;

    auto face_transform = face.second->transform();
    if (!face_transform) {
      RCLCPP_WARN(
        node_ptr_->get_logger(),
        "Face transform for face %s is not valid", face.first.c_str());
      continue;
    }
    auto t = face_transform->transform.translation;
    agent.head = openvdb::Vec3d(t.x, t.y, t.z);
    semantic_map_->insertSemanticSphere(
      0.2, "face_" + agent.id, *regions_register_, agent.head);
    old_regions_.push_back("face_" + agent.id);

    auto gaze_transform = face.second->gazeTransform();
    if (gaze_transform) {
      auto g = gaze_transform->transform;
      tf2::Quaternion q(g.rotation.x, g.rotation.y, g.rotation.z, g.rotation.w);
      q.normalize();
      auto axis = tf2::quatRotate(q, tf2::Vector3(0.0, 0.0, 1.0));
      agent.has_gaze = true;
      agent.eye = openvdb::Vec3d(g.translation.x, g.translation.y, g.translation.z);
      agent.axis = openvdb::Vec3d(axis.getX(), axis.getY(), axis.getZ());
      agent.axis.normalize();
      representGaze(*gaze_transform, agent.id);
      old_regions_.push_back("gaze_" + agent.id);
    }
    agents_[agent.id] = agent;
  }

  robot_camera_.reset();
  if (!robot_gaze_frame_.empty()) {
    try {
      auto t = tf_buffer_->lookupTransform(
        semantic_map_->getFixedFrame(), robot_gaze_frame_,
        tf2::TimePointZero).transform.translation;
      robot_camera_ = openvdb::Vec3d(t.x, t.y, t.z);
    } catch (tf2::TransformException &) {
      // no robot camera (yet): a human sees the robot only via its presence voxel
    }
  }
}

namespace
{
// a head, for the attention test (the face_<id> region is a larger, 0.2 m sphere)
constexpr double kHeadRadius = 0.1;

// How far an entity is from a gaze axis: its angular offset (rad) and, for
// ties, its range (m), so that among the entities the axis passes through
// (offset 0) the nearest one wins: it occludes the others.
struct AxisOffset
{
  double angle = std::numeric_limits<double>::infinity();
  double range = std::numeric_limits<double>::infinity();
  bool operator<(const AxisOffset & o) const
  {
    return angle < o.angle || (angle == o.angle && range < o.range);
  }
};

// Offset of a sphere (centre, radius) from the axis.
AxisOffset sphereOffset(
  const openvdb::Vec3d & origin, const openvdb::Vec3d & axis,
  const openvdb::Vec3d & centre, double radius)
{
  AxisOffset off;
  openvdb::Vec3d v = centre - origin;
  off.range = v.length();
  if (off.range <= radius) {
    off.angle = 0.0;
    return off;
  }
  double angle = std::acos(std::clamp(axis.dot(v) / off.range, -1.0, 1.0));
  off.angle = std::max(0.0, angle - std::asin(radius / off.range));
  return off;
}

// Read-only probe of the map in a narrow cone around a gaze axis (half-angle
// `half`, from `start` to `length` m): for every area id met, the smallest
// offset of its voxels from the axis (each voxel counted as a small sphere).
// A few thousand voxel reads, nothing inserted in the map (no new region:
// those cost remap_manager a full cone insertion per cycle). `origin_id`
// gets the area id at the origin (-1 if none): its entities (e.g. a room the
// agent is in) are not looked *at*.
std::map<int, AxisOffset> probeAttentionCone(
  const openvdb::Int32Grid & grid, double voxel,
  const openvdb::Vec3d & origin, const openvdb::Vec3d & axis,
  double half, double start, double length, int & origin_id)
{
  std::map<int, AxisOffset> hits;
  auto accessor = grid.getConstAccessor();
  const auto & transform = grid.transform();

  if (!accessor.probeValue(transform.worldToIndexCellCentered(origin), origin_id)) {
    origin_id = -1;
  }

  // orthonormal basis around the axis
  openvdb::Vec3d ref = std::abs(axis[2]) < 0.9 ?
    openvdb::Vec3d(0.0, 0.0, 1.0) : openvdb::Vec3d(1.0, 0.0, 0.0);
  openvdb::Vec3d e1 = axis.cross(ref);
  e1.normalize();
  openvdb::Vec3d e2 = axis.cross(e1);

  const double voxel_radius = voxel * 0.87;   // half a voxel diagonal
  const double tan_half = std::tan(half);
  for (double s = std::max(start, voxel); s <= length; s += voxel) {
    double r = s * tan_half + voxel;
    int n = static_cast<int>(std::ceil(r / voxel));
    for (int i = -n; i <= n; ++i) {
      for (int j = -n; j <= n; ++j) {
        if ((i * i + j * j) * voxel * voxel > r * r) {
          continue;
        }
        openvdb::Vec3d p = origin + axis * s + e1 * (i * voxel) + e2 * (j * voxel);
        openvdb::Coord ijk = transform.worldToIndexCellCentered(p);
        int id;
        if (!accessor.probeValue(ijk, id)) {
          continue;
        }
        AxisOffset off = sphereOffset(origin, axis, grid.indexToWorld(ijk), voxel_radius);
        if (off.angle > half) {
          continue;
        }
        auto it = hits.find(id);
        if (it == hits.end() || off < it->second) {
          hits[id] = off;
        }
      }
    }
  }
  return hits;
}

// The probe's hits, per entity (best offset of its voxels), leaving out the
// entities at the origin.
std::map<std::string, AxisOffset> entityOffsets(
  const std::map<int, AxisOffset> & hits, int origin_id,
  const remap::regions_register::RegionsRegister & regions_register)
{
  std::vector<std::string> at_origin;
  if (origin_id >= 0) {
    at_origin = regions_register.findRegionsById(origin_id);
  }
  std::map<std::string, AxisOffset> offsets;
  for (const auto & hit : hits) {
    for (const auto & entity : regions_register.findRegionsById(hit.first)) {
      if (std::find(at_origin.begin(), at_origin.end(), entity) != at_origin.end()) {
        continue;
      }
      auto it = offsets.find(entity);
      if (it == offsets.end() || hit.second < it->second) {
        offsets[entity] = hit.second;
      }
    }
  }
  return offsets;
}

bool startsWith(const std::string & s, const std::string & prefix)
{
  return s.compare(0, prefix.size(), prefix) == 0;
}
}  // namespace

void PluginFaces::storeEntitiesRelationships(
  std::map<std::string, std::map<std::string, std::string>> relationships_matrix)
{
  (void) relationships_matrix;

  std::set<std::string> facts;
  std::vector<std::string> new_facts;

  for (const auto & a : agents_) {
    const Agent & agent = a.second;
    if (typed_agents_.insert(agent.id).second) {
      new_facts.push_back(agent.id + " rdf:type oro:Human");
    }
    if (!agent.has_gaze) {
      continue;
    }

    // What the agent sees: the entities sharing voxels with its gaze cone.
    // Region-only entities are not things: other cones (gaze_*: people's,
    // the robot's camera frustum) are dropped, a head sphere face_<other>
    // stands for that agent, the robot's presence voxel for the robot.
    std::set<std::string> seen;
    for (const auto & entity : regions_register_->getCoexistentEntities("gaze_" + agent.id)) {
      if (startsWith(entity, "gaze_")) {
        continue;
      }
      std::string object = entity;
      if (startsWith(entity, "face_")) {
        object = entity.substr(5);
        if (agents_.find(object) == agents_.end()) {
          continue;
        }
      }
      if (object != agent.id) {
        seen.insert(object);
      }
    }
    // ... and the robot's camera (gaze_<robot>'s apex) within the gaze cone
    std::optional<AxisOffset> robot_offset;
    if (robot_camera_ && robot_name_ != agent.id) {
      robot_offset = sphereOffset(agent.eye, agent.axis, *robot_camera_, kHeadRadius);
      openvdb::Vec3d v = *robot_camera_ - agent.eye;
      double angle = std::acos(std::clamp(agent.axis.dot(v) / v.length(), -1.0, 1.0));
      if (angle <= gaze_aperture_ / 2.0 && v.length() <= gaze_length_) {
        seen.insert(robot_name_);
      }
    }

    // Focus of attention: the one seen entity nearest the gaze axis, within
    // attention_aperture. Objects: their voxels, probed in that narrow cone;
    // agents: their head (and the robot's camera), as a sphere.
    const double half = attention_aperture_ / 2.0;
    std::string looked_at;
    AxisOffset best;
    auto consider = [&](const std::string & object, const AxisOffset & off) {
        if (off.angle <= half && seen.count(object) && off < best) {
          best = off;
          looked_at = object;
        }
      };
    int origin_id;
    auto hits = probeAttentionCone(
      *semantic_map_->getGridPtr(), semantic_map_->getVoxelSize(),
      agent.eye, agent.axis, half, 0.0, gaze_length_, origin_id);
    for (const auto & e : entityOffsets(hits, origin_id, *regions_register_)) {
      if (!startsWith(e.first, "gaze_") && !startsWith(e.first, "face_") &&
        e.first != robot_name_)
      {
        consider(e.first, e.second);
      }
    }
    for (const auto & other : agents_) {
      if (other.first != agent.id) {
        consider(other.first, sphereOffset(agent.eye, agent.axis, other.second.head, kHeadRadius));
      }
    }
    if (robot_offset) {
      consider(robot_name_, *robot_offset);
    }

    for (const auto & object : seen) {
      facts.insert(agent.id + " oro:sees " + object);
    }
    if (!looked_at.empty()) {
      facts.insert(agent.id + " oro:looksAt " + looked_at);
    }
  }

  // incremental update: retract what stopped holding (the very strings that
  // were asserted), then assert what is new
  std::vector<std::string> old_facts;
  std::set_difference(
    facts_.begin(), facts_.end(), facts.begin(), facts.end(), std::back_inserter(old_facts));
  std::set_difference(
    facts.begin(), facts.end(), facts_.begin(), facts_.end(), std::back_inserter(new_facts));
  facts_ = std::move(facts);

  if (old_facts.size() > 0) {
    this->reviseRemoveFacts(old_facts);
  }
  if (new_facts.size() > 0) {
    this->revisePushFacts(new_facts);
  }
}
}  // namespace plugins
}  // namespace remap

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(remap::plugins::PluginFaces, remap::plugins::PluginBase)
