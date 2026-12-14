#ifndef CONTROLLER_VR_H
#define CONTROLLER_VR_H

#include <stdbool.h>

#include "controller_api.h"

#define VK_BASE_VR 0x2000

extern struct ControllerAPI controller_vr;

// Live numbers from the body-movement detector, for the optional HUD readout.
struct VrBodyMotionReadout {
    int swingCmPerSecond;   // arm-swing speed (relative to the body)
    int alternation;        // 0..100: how opposite the arms move
    int turnDegPerSecond;   // upper-body turning being filtered out
    bool running;           // arm swing currently counts as running
    int jumpPeakCmPerSecond;// fastest recent upward head speed
};
bool controller_vr_get_body_motion_readout(struct VrBodyMotionReadout* out);

#endif
