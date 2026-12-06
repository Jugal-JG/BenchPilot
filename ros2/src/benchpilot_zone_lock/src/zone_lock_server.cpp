// zone_lock_server: the OT-2 zone lock as a ROS 2 service (C++, rclcpp).
//
//   service  /benchpilot/zone_lock    benchpilot_interfaces/srv/ZoneLock
//   topic    /benchpilot/zone_state   benchpilot_interfaces/msg/ZoneState  (latched: transient local)
//
// The arm must take the zone through this service before it reaches into the
// OT-2, and the OT-2 holds it for its whole protocol run. Every change is
// published, so anything (a logger, a dashboard, rosbag) can follow who holds it.
#include <memory>
#include <string>

#include "benchpilot_interfaces/msg/zone_state.hpp"
#include "benchpilot_interfaces/srv/zone_lock.hpp"
#include "benchpilot_zone_lock/zone_table.hpp"
#include "rclcpp/rclcpp.hpp"

using benchpilot_interfaces::msg::ZoneState;
using benchpilot_interfaces::srv::ZoneLock;

namespace benchpilot_zone_lock
{

class ZoneLockServer : public rclcpp::Node
{
public:
  ZoneLockServer()
  : Node("zone_lock_server")
  {
    default_zone_ = declare_parameter<std::string>("zone", "ot2_zone");
    // Depth 1: someone who starts listening late gets who holds the zone now, not the history.
    auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    state_pub_ = create_publisher<ZoneState>("/benchpilot/zone_state", latched);
    service_ = create_service<ZoneLock>(
      "/benchpilot/zone_lock",
      [this](const std::shared_ptr<ZoneLock::Request> req, std::shared_ptr<ZoneLock::Response> res) {
        handle(*req, *res);
      });
    publish(default_zone_, table_.query(default_zone_));
    RCLCPP_INFO(get_logger(), "zone lock ready (zone '%s' is free)", default_zone_.c_str());
  }

private:
  void handle(const ZoneLock::Request & req, ZoneLock::Response & res)
  {
    const std::string zone = req.zone.empty() ? default_zone_ : req.zone;
    ZoneAnswer a{};
    switch (req.op) {
      case ZoneLock::Request::ACQUIRE:
        a = table_.acquire(zone, req.owner);
        if (a.granted) {
          if (a.changed) {
            RCLCPP_INFO(get_logger(), "%s took %s", req.owner.c_str(), zone.c_str());
          }
        } else {
          RCLCPP_WARN(
            get_logger(), "%s refused %s: %s holds it", req.owner.c_str(), zone.c_str(),
            a.holder.c_str());
        }
        break;
      case ZoneLock::Request::RELEASE:
        a = table_.release(zone, req.owner);
        if (a.changed) {
          RCLCPP_INFO(get_logger(), "%s gave back %s", req.owner.c_str(), zone.c_str());
        }
        break;
      case ZoneLock::Request::QUERY:
        a = table_.query(zone);
        break;
      default:
        RCLCPP_ERROR(get_logger(), "unknown op %u from %s", req.op, req.owner.c_str());
        a = table_.query(zone);
        a.granted = false;
    }
    res.granted = a.granted;
    res.holder = a.holder;
    res.seq = a.seq;
    if (a.changed) {
      publish(zone, a);
    }
  }

  void publish(const std::string & zone, const ZoneAnswer & a)
  {
    ZoneState msg;
    msg.zone = zone;
    msg.holder = a.holder;
    msg.seq = a.seq;
    state_pub_->publish(msg);
  }

  std::string default_zone_;
  ZoneTable table_;
  rclcpp::Publisher<ZoneState>::SharedPtr state_pub_;
  rclcpp::Service<ZoneLock>::SharedPtr service_;
};

}  // namespace benchpilot_zone_lock

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<benchpilot_zone_lock::ZoneLockServer>());
  rclcpp::shutdown();
  return 0;
}
