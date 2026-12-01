// ABI shared by the standalone mission and the ROS navigation adapter.
#include "controller.hpp"
#include <algorithm>
#include <cmath>

namespace {
constexpr double pi = 3.14159265358979323846;
double wrap(double a) { return std::remainder(a, 2.0 * pi); }
}

extern "C" int drive(double x, double y, double yaw, double gx, double gy,
                     double heading, double tolerance, double* cmd) {
    cmd[0] = cmd[1] = 0.0;
    if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw) &&
          std::isfinite(gx) && std::isfinite(gy) && std::isfinite(heading) &&
          std::isfinite(tolerance) && tolerance > 0)) return -1;
    const double dx = gx - x, dy = gy - y;
    const double distance = std::hypot(dx, dy);
    const bool parked = distance <= tolerance;
    const double error = wrap((parked ? heading : std::atan2(dy, dx)) - yaw);
    if (parked && std::abs(error) <= 0.018) return 1;
    cmd[1] = std::clamp(3.6 * error, -1.8, 1.8);
    if (!parked && std::abs(error) < 0.35)
        cmd[0] = std::min(0.48, 2.2 * distance) * std::cos(error);
    return 0;
}

// Convert a measured target in base_link into a world-frame parking goal.
extern "C" int parking_goal(double x, double y, double yaw, double tx, double ty,
                            double reach, double* goal) {
    const double dx = tx - reach;
    if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw) &&
          std::isfinite(tx) && std::isfinite(ty) && reach > 0 &&
          std::hypot(dx, ty) <= 0.20)) return 0;
    goal[0] = x + std::cos(yaw) * dx - std::sin(yaw) * ty;
    goal[1] = y + std::sin(yaw) * dx + std::cos(yaw) * ty;
    return 1;
}
