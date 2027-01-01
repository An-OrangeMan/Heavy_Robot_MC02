#pragma once
#include "robot.h"
void chassis_behaviour_mode_set(chassis_move_t *c, const feedback_t *f);
bool_t sticks_centered(const feedback_t *f);
