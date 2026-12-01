#include <cmath>
#include <memory>
#include "controller.hpp"
#include "floorfetch_control/srv/refine_parking.hpp"
#include "rclcpp/rclcpp.hpp"

using Refine = floorfetch_control::srv::RefineParking;

class ApproachServer final : public rclcpp::Node {
public:
    ApproachServer() : Node("floorfetch_approach") {
        service_ = create_service<Refine>("/floorfetch/refine_parking",
            [this](const Refine::Request::SharedPtr req, Refine::Response::SharedPtr res) {
                refine(*req, *res);
            });
    }

private:
    rclcpp::Service<Refine>::SharedPtr service_;
    void refine(const Refine::Request& req, Refine::Response& res) {
        const auto& base = req.base_pose;
        const auto& target = req.target_in_base;
        if (base.header.frame_id != "map" || target.header.frame_id != "base_link") {
            res.diagnostic = "Expected map and base_link frames";
            return;
        }
        const auto t = rclcpp::Time(target.header.stamp, get_clock()->get_clock_type());
        const auto bt = rclcpp::Time(base.header.stamp, get_clock()->get_clock_type());
        const double age = (now() - t).seconds();
        if (age < -0.05 || age > 1.0 || std::abs((t-bt).seconds()) > 0.05) {
            res.diagnostic = "Stale or unsynchronized measurement";
            return;
        }
        const auto& q = base.pose.orientation;
        if (!(std::abs(q.x) < 1e-5 && std::abs(q.y) < 1e-5 &&
              std::abs(std::hypot(q.z,q.w)-1.0) < 1e-4)) {
            res.diagnostic = "Expected a planar unit quaternion";
            return;
        }
        const double yaw = 2*std::atan2(q.z,q.w);
        double goal[2]{};
        res.accepted = parking_goal(base.pose.position.x, base.pose.position.y, yaw,
                                    target.point.x, target.point.y, req.gripper_reach_m, goal);
        if (!res.accepted) {
            res.diagnostic = "Observation outside correction envelope";
            return;
        }
        res.parking_pose = base;
        res.parking_pose.pose.position.x = goal[0];
        res.parking_pose.pose.position.y = goal[1];
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ApproachServer>());
    rclcpp::shutdown();
}
