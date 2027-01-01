#pragma once
#include "robot.h"
void lift_feedback(chassis_move_t *c, const feedback_t *f);
void lift_control(chassis_move_t *c, const feedback_t *f);
