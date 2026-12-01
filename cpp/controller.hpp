#pragma once

extern "C" int drive(double x, double y, double yaw, double gx, double gy,
                     double heading, double tolerance, double* command);
extern "C" int parking_goal(double x, double y, double yaw, double target_x,
                            double target_y, double reach, double* goal);
