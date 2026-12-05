// May trang thai & xu ly tung thu thach. Chi goi tu robot_core.cpp va unit test.
#pragma once
#include "robot_core.h"

namespace fsm {

void startRun(RobotContext& ctx);
void resumeFollow(RobotContext& ctx, bool keepSpeed);
void setInverted(RobotContext& ctx, bool inv);
void decideJunction(RobotContext& ctx);

// Xu ly cac state dang chay (FOLLOW..FINISH). dt (s), ds: quang duong vua di (mm).
MotorCommand step(RobotContext& ctx, const SensorInput& in, float dt, float ds);

}  // namespace fsm
