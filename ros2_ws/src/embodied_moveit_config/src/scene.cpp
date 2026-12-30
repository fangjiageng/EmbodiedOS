// 没有 ROS 节点和控制接口。每个实例只拥有调用者传入的场景副本。
#include <algorithm>
#include <cmath>
#include <set>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/utils/logger.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/contexts/default_context.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

namespace py = pybind11;
namespace cd = collision_detection;
using Scene = moveit_msgs::msg::PlanningScene;

class Snapshot
{
public:
  Snapshot(const std::string& xml, const std::string& semantic)
  {
    auto urdf = urdf::parseURDF(xml);
    auto srdf = std::make_shared<srdf::Model>();
    if (!urdf || !srdf->initString(*urdf, semantic))
      throw std::invalid_argument("INVALID_MODEL");
    scene_ = std::make_unique<planning_scene::PlanningScene>(
        std::make_shared<moveit::core::RobotModel>(urdf, srdf));
  }

  // 通过 ROS CDR 保留完整几何、ACM、附着关系。完整读回替换旧副本，diff 只用于隔离实验。
  void apply(const std::string& bytes)
  {
    rclcpp::SerializedMessage data(bytes.size());
    auto& buffer = data.get_rcl_serialized_message();
    std::memcpy(buffer.buffer, bytes.data(), bytes.size());
    buffer.buffer_length = bytes.size();
    Scene msg;
    codec_.deserialize_message(&data, &msg);
    if (!scene_->usePlanningSceneMsg(msg))
      throw std::invalid_argument("SCENE_IMPORT_FAILED");
  }

  py::bytes read()
  {
    Scene msg;
    scene_->getPlanningSceneMsg(msg);
    rclcpp::SerializedMessage data;
    codec_.serialize_message(&msg, &data);
    const auto& buffer = data.get_rcl_serialized_message();
    return py::bytes(reinterpret_cast<const char*>(buffer.buffer), buffer.buffer_length);
  }

  py::dict check(const std::vector<std::string>& names, const std::vector<std::vector<double>>& rows,
                 bool distance)
  {
    auto state = scene_->getCurrentState();
    const auto& model = scene_->getRobotModel();
    if (rows.empty() || names.size() != model->getVariableCount() ||
        std::set<std::string>(names.begin(), names.end()).size() != names.size())
      throw std::invalid_argument("INCOMPLETE_STATE");
    for (const auto& name : names)
      model->getVariableIndex(name);
    cd::CollisionRequest req;
    req.contacts = true;
    req.max_contacts = 32;
    cd::DistanceRequest query;
    query.acm = &scene_->getAllowedCollisionMatrix();
    py::dict report;
    for (size_t i = 0; i < rows.size(); ++i)
    {
      if (rows[i].size() != names.size() || !std::all_of(rows[i].begin(), rows[i].end(),
          [](double v) { return std::isfinite(v); }))
        throw std::invalid_argument("INVALID_STATE");
      state.setVariablePositions(names, rows[i]);
      state.update();
      cd::CollisionResult result;
      // group_name 留空，检查整机的自碰撞、环境及附着体。
      scene_->checkCollision(req, result, state);
      if (result.collision)
      {
        py::list pairs;
        for (const auto& entry : result.contacts)
          pairs.append(entry.first);
        report["index"] = i;
        report["pairs"] = pairs;
        break;
      }
      if (distance)
      {
        cd::DistanceResult res;
        scene_->getCollisionEnv()->distanceRobot(query, res, state);
        const auto& best = res.minimum_distance;
        if (best.distance < query.distance_threshold)
        {
          query.distance_threshold = best.distance;
          report["gap_m"] = best.distance;
          report["nearest"] = py::make_tuple(best.link_names[0], best.link_names[1]);
          report["gap_index"] = i;
        }
      }
    }
    return report;
  }

private:
  rclcpp::Serialization<Scene> codec_;
  std::unique_ptr<planning_scene::PlanningScene> scene_;
};

PYBIND11_MODULE(embodied_scene, m)
{
  // MoveIt 的日志设施需要 C++ 上下文。复用已有上下文，不接管 rclpy 的信号。
  auto context = rclcpp::contexts::get_global_default_context();
  if (!context->is_valid())
  {
    context->init(0, nullptr);
    py::module_::import("atexit").attr("register")(
        py::cpp_function([context]() { context->shutdown("snapshot exit"); }));
  }
  moveit::setNodeLoggerName("embodied_scene");
  py::class_<Snapshot>(m, "Snapshot")
      .def(py::init<const std::string&, const std::string&>())
      .def("apply", &Snapshot::apply)
      .def("read", &Snapshot::read)
      .def("check", &Snapshot::check);
}
