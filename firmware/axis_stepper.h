/* axis_stepper — can_node-u step motor nüvəsinə (stepper_ctrl) bağlayır. */
#ifndef AXIS_STEPPER_H
#define AXIS_STEPPER_H

#include "can_node.h"
#include "stepper_ctrl.h"

void axis_stepper_bind(cn_axis_t *ax, sc_t *s);

#endif
