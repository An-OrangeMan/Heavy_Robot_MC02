#pragma once
#include "robot.h"
bool_t robot_config_valid(void);
fp32 joint_angle(const feedback_t *f, unsigned motor);
