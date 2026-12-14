#ifndef VR_BODY_MOTION_H
#define VR_BODY_MOTION_H

// Body-motion locomotion for first-person VR:
//   - arm-swing running (swing both arms like you're jogging)
//   - physical jumping (jump in real life; hop height sets jump height)
//   - breaststroke swimming (sweep both arms back while underwater)
//
// This file has no game dependencies so it can be unit-tested on a PC.
// controller_vr.c gathers tracking data and game state each frame, calls
// vr_body_motion_update(), and turns the output into N64 pad input.
//
// Coordinates follow the port's recentered OpenXR space: meters, +X right,
// +Y up, -Z forward. Quaternions are (x, y, z, w).

#include <stdbool.h>
#include <stdint.h>

struct VrBodyMotionSettings {
    bool armSwingEnabled;
    float armSwingSensitivity;   // 1.0 = default; higher = less effort to run
    bool steerWithHands;         // true = run the way your arms swing (body
                                 // direction); false = where you look
    bool jumpEnabled;
    float jumpSensitivity;       // 1.0 = default; higher = smaller hops count
    bool swimStrokesEnabled;
    bool turnFilterEnabled;      // ignore hand motion from turning to look
};

struct VrBodyMotionInput {
    float dt;                    // seconds since the previous update

    bool headValid;
    float headPosition[3];
    float facingRotation[4];     // the port's facing source (headset or hand)

    bool handValid[2];           // grip pose + linear velocity both valid
    float handPosition[2][3];
    float handVelocity[2][3];
    bool handAngularValid[2];
    float handAngularVelocity[2][3]; // rad/s; [1] is yaw rate (fallback only)
    bool handAimValid[2];
    float handAimRotation[2][4];

    uint32_t trackingGeneration; // changes on recenter

    bool crouchActive;           // the port's physical crouch is holding Z
    bool marioAirborne;          // Mario is in an airborne action
    bool marioSwimming;          // Mario is in a swimming action
    bool locomotionAllowed;      // false on poles, ledges, climbs, flying...
    bool jumpAllowed;            // false in menus, cutscenes, etc.
    float thumbstick[2];         // movement stick, -1..1, for steering blend
};

struct VrBodyMotionOutput {
    bool stickActive;            // arm swing wants to drive the stick
    float stick[2];              // x = right, y = forward, magnitude 0..1
    bool pressA;                 // hold A this frame
    bool holdCrouch;             // keep Z held (squat-jump in progress)
    // Diagnostics (handy for an on-screen readout or tests):
    float swingSpeed;            // RMS hand speed relative to head, m/s
    float swingCorrelation;      // -1 = perfect alternating swing
    float swingAmount;           // 0..1 running speed
    bool swingRunning;           // arm swing currently counts as running
    float bodyTurnRate;          // rad/s of turning being filtered out
    float headVerticalSpeed;     // m/s, + = up
    bool jumpTriggered;          // a physical jump started this frame
    bool bufferedJumpFired;      // a jump buffered mid-air fired on landing
    bool strokeTriggered;        // a swim stroke started this frame
};

struct VrYawTracker {
    float yaw;
    bool valid;
    float rate;
    bool rateValid;
};

struct VrBodyMotionState {
    bool initialized;
    uint32_t trackingGeneration;
    float time;

    // head tracking
    float lastHeadPosition[3];
    float headVelocity[3];
    float headVerticalSpeed;
    float baselineY;

    // arm swing
    float powerLeft;
    float powerRight;
    float crossPower;            // power of the hands' opposite motion
    float togetherPower;         // power of the motion they share
    float swingEnvelope;         // smoothed running speed, 0..1
    bool swingRunning;
    float swingStoppedTime;      // when running last stopped
    float stopRampLeft;          // easing the stick down after a stop
    float startTime;             // how long a fresh start has held
    bool wasMidStroke;
    float lastSwingStrokeTime;
    float strokeHalfPeriod;      // time between strokes (half a swing)
    float pauseTime;             // how long since the hands were mid-stroke
    struct VrYawTracker handYaw[2]; // controllers' sideways-axis yaw
    float bodyYawRate;           // upper-body turning both hands agree on,
                                 // rad/s about +Y
    float axisXX;                // swing-line covariance (steering)
    float axisXZ;
    float axisZZ;
    float aimAverage[2];         // where the controllers point, on average
    float steerDirection[2];     // body-forward unit vector (x, z)
    bool steerValid;

    // jumping
    float risingTime;
    float crouchMemory;
    bool jumpFromCrouch;
    bool jumpArmed;
    bool holdingJumpA;
    float jumpHoldTime;
    float lastJumpTime;
    bool jumpBuffered;
    float jumpBufferExpires;
    bool lastPressA;
    bool bufferedPressActive;
    float bufferedPressTime;

    // swimming
    bool strokeArmed;
    float strokeHoldTime;
    bool holdingStrokeA;
    float lastStrokeTime;
};

void vr_body_motion_reset(struct VrBodyMotionState* state);

void vr_body_motion_update(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    struct VrBodyMotionOutput* output
);

// Shared helper: horizontal forward direction of a pose (x, z), normalized.
// Returns false if the pose points nearly straight up or down.
bool vr_body_motion_forward_xz(const float rotation[4], float out[2]);

#endif
