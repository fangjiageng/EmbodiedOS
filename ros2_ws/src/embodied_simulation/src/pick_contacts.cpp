// Gazebo 的标准 Contact 话题只发布正接触。这里按物理步读取同一组件，
// 每 10 ms 即使没有接触也发布。没有力、位置、实体创建或关节命令接口。
#include <chrono>
#include <string>
#include <gz/msgs/int32.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

namespace embodied
{
class PickContacts final : public gz::sim::System, public gz::sim::ISystemPostUpdate
{
  gz::transport::Node node_;
  gz::transport::Node::Publisher pub_ = node_.Advertise<gz::msgs::Int32>("/pick/contacts");
  int bits_ = 0;
  bool interrupted_ = false;

public:
  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused) return;
    namespace c = gz::sim::components;
    // bit 0/1 左右指接触方块，2 托盘底接触方块，3 非预期接触。
    // 每个窗口必须存在两指和底板的采样组件，缺失时单独报告故障。
    int present = 0, step = 0;
    ecm.Each<c::Name, c::ContactSensorData>(
      [&](const gz::sim::Entity &id, const c::Name *name, const c::ContactSensorData *data) {
        const auto &s = name->Data();
        const int bit = s == "left_finger_link_collision" ? 1 :
                        s == "right_finger_link_collision" ? 2 :
                        s == "bottom_collision" ? 4 : 0;
        present |= bit;
        for (const auto &pair : data->Data().contact())
        {
          const auto other = pair.collision1().id() == id ? pair.collision2().id() :
                                                           pair.collision1().id();
          const auto *n = ecm.Component<c::Name>(other);
          if (!n) { bits_ |= 16; continue; }
          const auto &key = n->Data();
          if (bit && key == "cube_body_collision")
            step |= bit;
          else if ((bit && key.find("finger_link_collision") == std::string::npos) ||
                   (s != "floor_collision" && s != "cube_body_collision" &&
                    key.find("cube_body_collision") != std::string::npos && s != "top_collision") ||
                   (s == "top_collision" && key != "cube_body_collision" && key != "cylinder_body_collision"))
            bits_ |= 8;
        }
        return true;
      });
    // 窗口内的并集不能证明连续夹持。哪怕只有一个物理步缺一侧，
    // 也要标记 bit 5，让上层中断持续窗口。零接触仍保持原来的 0。
    interrupted_ |= (step & 3) != 3;
    bits_ |= step;
    if (present != 7) bits_ |= 16;
    if (info.iterations % 10) return;
    gz::msgs::Int32 msg;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    auto *stamp = msg.mutable_header()->mutable_stamp();
    stamp->set_sec(ns / 1000000000);
    stamp->set_nsec(ns % 1000000000);
    if (interrupted_ && (bits_ & 3) == 3) bits_ |= 32;
    msg.set_data(bits_);
    pub_.Publish(msg);
    bits_ = 0;
    interrupted_ = false;
  }
};
}
GZ_ADD_PLUGIN(embodied::PickContacts, gz::sim::System, gz::sim::ISystemPostUpdate)
