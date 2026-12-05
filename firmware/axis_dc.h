/* axis_dc — can_node-u DC motor nüvəsinə (motor_ctrl) bağlayır. */
#ifndef AXIS_DC_H
#define AXIS_DC_H

#include "can_node.h"
#include "motor_ctrl.h"

void axis_dc_bind(cn_axis_t *ax, mc_t *m);

#endif
