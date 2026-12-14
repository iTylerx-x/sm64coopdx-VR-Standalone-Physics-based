#include <math.h>
#include <string.h>

#include "vr_body_motion.h"

// ---------------------------------------------------------------------------
// Tuning. Speeds are in meters per second, times in seconds. The two
// sensitivity sliders divide the speed thresholds, so 150% means 2/3 of the
// effort below.
// ---------------------------------------------------------------------------

// Arm swing: hand motion is measured relative to the body. The head's own
// movement is subtracted, and so is any turn of the whole upper body (read
// from the controllers' yaw rate), so looking around isn't mistaken for a
// swing. What's left has to be both arms moving opposite each other.
#define SWING_WINDOW_TAU           0.18f  // averaging window for speed/phase
#define SWING_MIN_RMS              0.38f  // swing needed to start running
#define SWING_KEEP_RMS             0.25f  // speed floor that still counts
#define SWING_FULL_RMS             1.60f  // at/above this, full run speed
#define SWING_MIN_DOMINANCE        0.60f  // opposite-moving power must be at least
                                          //   60% of the moving-together power
#define SWING_MIN_POWER_BALANCE    0.12f  // weaker arm >= ~35% of the stronger
#define SWING_SPEED_TAU            0.25f  // smoothing of running speed
// Stopping is judged by stroke rhythm: every swing slows near its ends, so a
// pause only means "stopped" once it outlasts that natural pause at your
// current tempo. Fast running stops quickly; a slow walk doesn't flicker.
#define SWING_STROKE_LEVEL         0.45f  // "mid-stroke" = above 45% of the
                                          //   recent average hand speed
#define SWING_START_CONFIRM        0.10f  // a fresh start must hold this long
#define SWING_RESUME_WINDOW        0.60f  // quick restart after a missed beat
#define SWING_STOP_RAMP            0.15f  // ease the stick down over this long:
                                          //   SM64 skids if the stick snaps
                                          //   to zero at speed, and a stroke
                                          //   that arrives meanwhile resumes
                                          //   without ever touching zero
#define SWING_STOP_HALF_PERIODS    0.70f  // pause longer than 70% of a stroke
#define SWING_STOP_MIN             0.15f  // seconds
#define SWING_STOP_MAX             0.45f
#define SWING_HALF_PERIOD_DEFAULT  0.40f
#define SWING_STICK_MIN            0.45f  // stick magnitude at a gentle swing
// Steering by arm swing: the line your arms swing along is the way your
// body faces. Averaged over about two swings.
#define SWING_AXIS_TAU             0.50f
#define SWING_AXIS_MIN_SHAPE       0.35f  // how line-like the swing must be
#define SWING_STEER_LIMIT          1.536f // radians (88 deg); past ~95 deg the
                                          // port switches to walking backward
#define THUMBSTICK_STEER_DEADZONE  0.25f

// Jumping: triggered by the head rising fast, not by height, so it fires at
// push-off (low latency) and a slow stand-up never counts.
#define HEAD_VELOCITY_TAU          0.03f
#define JUMP_RISE_SPEED            1.10f  // head speed that counts as a jump
#define JUMP_CROUCHED_FACTOR       1.50f  // rising out of a squat needs more
#define JUMP_CROUCH_MEMORY         0.50f  // ...for this long after being low
#define JUMP_CROUCH_DEPTH          0.25f  // below baseline = treat as crouched
#define JUMP_CONFIRM_TIME          0.045f // must stay above speed this long
#define JUMP_MIN_HOLD              0.10f
#define JUMP_CROUCH_HOLD           0.15f  // keep Z down this long into a squat-jump
#define JUMP_HOLD_WHILE_RISING     0.20f  // keep A down while head rises > this
#define JUMP_MAX_HOLD              0.45f
#define JUMP_REARM_TIME            0.20f
#define JUMP_BUFFER_TIME           0.60f  // mid-air jump waits for landing
#define JUMP_BUFFERED_HOLD         0.25f
#define BASELINE_TAU               3.00f
#define BASELINE_QUIET_SPEED       0.12f
#define BASELINE_QUIET_RANGE       0.08f

// Swimming: both hands sweep backward together.
#define STROKE_HAND_SPEED          0.60f
#define STROKE_MEAN_SPEED          0.90f
#define STROKE_REARM_SPEED         0.30f
#define STROKE_HOLD                0.12f
#define STROKE_MIN_INTERVAL        0.30f

#define VR_BODY_PI 3.14159265358979f
#define MIN_DT 0.002f
#define MAX_DT 0.100f

static float clampf(float value, float minimum, float maximum) {
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float smoothing(float dt, float tau) {
    if (tau <= 0.0f) return 1.0f;
    return 1.0f - expf(-dt / tau);
}

static float wrap_angle(float angle) {
    while (angle > VR_BODY_PI) angle -= 2.0f * VR_BODY_PI;
    while (angle < -VR_BODY_PI) angle += 2.0f * VR_BODY_PI;
    return angle;
}

// Yaw of a horizontal direction: 0 = -Z (forward), positive = toward +X.
static float yaw_of(const float direction[2]) {
    return atan2f(direction[0], -direction[1]);
}

bool vr_body_motion_forward_xz(const float rotation[4], float out[2]) {
    const float x = rotation[0];
    const float y = rotation[1];
    const float z = rotation[2];
    const float w = rotation[3];
    // OpenXR forward (0, 0, -1) rotated by the quaternion.
    const float fx = -2.0f * (w * y + x * z);
    const float fz = -1.0f + 2.0f * (x * x + y * y);
    const float length = sqrtf(fx * fx + fz * fz);
    if (length < 0.2f) {
        return false;
    }
    out[0] = fx / length;
    out[1] = fz / length;
    return true;
}

void vr_body_motion_reset(struct VrBodyMotionState* state) {
    memset(state, 0, sizeof(*state));
    state->jumpArmed = true;
    state->strokeArmed = true;
    state->lastJumpTime = -10.0f;
    state->lastStrokeTime = -10.0f;
}

static void reset_tracking(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionInput* input
) {
    const float time = state->time;
    vr_body_motion_reset(state);
    state->time = time;
    state->initialized = true;
    state->trackingGeneration = input->trackingGeneration;
    memcpy(state->lastHeadPosition, input->headPosition,
           sizeof(state->lastHeadPosition));
    state->baselineY = input->headPosition[1];
}

// ---------------------------------------------------------------------------
// Head
// ---------------------------------------------------------------------------

static void update_head(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionInput* input,
    float dt
) {
    const float alpha = smoothing(dt, HEAD_VELOCITY_TAU);
    for (int axis = 0; axis < 3; axis++) {
        const float raw = (input->headPosition[axis] -
                           state->lastHeadPosition[axis]) / dt;
        state->headVelocity[axis] += alpha * (raw - state->headVelocity[axis]);
        state->lastHeadPosition[axis] = input->headPosition[axis];
    }
    state->headVerticalSpeed = state->headVelocity[1];

    // Slowly follow the standing height so posture drift over a long session
    // doesn't make squat detection stricter or looser.
    const float y = input->headPosition[1];
    if (fabsf(state->headVerticalSpeed) < BASELINE_QUIET_SPEED &&
        fabsf(y - state->baselineY) < BASELINE_QUIET_RANGE) {
        state->baselineY += smoothing(dt, BASELINE_TAU) * (y - state->baselineY);
    }
}

// ---------------------------------------------------------------------------
// Arm swing
// ---------------------------------------------------------------------------

// Hand velocity with the head's motion and the upper body's turning removed.
// If your whole torso twists (looking around), both controllers yaw with it,
// so subtracting that rotation leaves nothing. Turning only your head leaves
// the controllers still, so there's no rotation to subtract and the hands
// read as motionless relative to each other.
static void body_relative_hand_velocity_xz(
    const struct VrBodyMotionState* state,
    const struct VrBodyMotionInput* input,
    int hand,
    float bodyYawRate,
    float out[2]
) {
    const float rx = input->handPosition[hand][0] - input->headPosition[0];
    const float rz = input->handPosition[hand][2] - input->headPosition[2];
    // (0, w, 0) x (rx, 0, rz) = (w * rz, 0, -w * rx)
    out[0] = input->handVelocity[hand][0] - state->headVelocity[0] -
             bodyYawRate * rz;
    out[1] = input->handVelocity[hand][2] - state->headVelocity[2] +
             bodyYawRate * rx;
}

// Yaw (right-positive) of a pose's horizontal direction, from its sideways
// (+X) axis or its forward (-Z) axis. Returns false when that axis points
// too close to straight up or down to tell.
static bool axis_yaw(const float q[4], bool sideways, float* yaw) {
    float a; // sin(yaw)
    float b; // cos(yaw)
    if (sideways) {
        // +X rotated by q is (cos yaw, sin yaw) in (x, z)
        b = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
        a = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    } else {
        // -Z rotated by q is (sin yaw, -cos yaw) in (x, z)
        a = -2.0f * (q[3] * q[1] + q[0] * q[2]);
        b = 1.0f - 2.0f * (q[0] * q[0] + q[1] * q[1]);
    }
    if (a * a + b * b < 0.25f) {
        return false;
    }
    *yaw = atan2f(a, b);
    return true;
}

// Turn rate (rad/s, right-positive) of one tracked axis, from the change in
// its yaw since the last frame. A frame-to-frame difference describes the
// middle of the frame, so it's projected half a frame forward to line up
// with the instantaneous hand velocities.
static bool tracked_turn_rate(
    struct VrYawTracker* tracker,
    bool valid,
    float yaw,
    float dt,
    float* rate
) {
    bool haveRate = false;
    if (valid && tracker->valid) {
        const float raw = wrap_angle(yaw - tracker->yaw) / dt;
        const float previous = tracker->rateValid ? tracker->rate : raw;
        *rate = 1.5f * raw - 0.5f * previous;
        tracker->rate = raw;
        tracker->rateValid = true;
        haveRate = true;
    } else {
        tracker->rateValid = false;
    }
    tracker->valid = valid;
    if (valid) {
        tracker->yaw = yaw;
    }
    return haveRate;
}

// How fast the upper body is turning, as rad/s about +Y (positive = turning
// left). Looking around turns your whole upper body, and both controllers
// turn with it, so that rotation is removed from the hand motion and isn't
// mistaken for a swing. Only turning both controllers agree on counts: a
// wrist twisting on one side, or the two wrists twisting opposite ways
// during a swing, is ignored. (Measured from the controllers' sideways axis,
// which an arm swing pitches but doesn't turn; orientation is used rather
// than the runtime's angular velocity to avoid depending on its sign
// conventions.)
static void update_body_yaw_rate(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    float dt
) {
    float rates[2] = { 0.0f, 0.0f };
    bool have[2] = { false, false };
    for (int hand = 0; hand < 2; hand++) {
        float yaw = 0.0f;
        const bool valid = input->handAimValid[hand] &&
            axis_yaw(input->handAimRotation[hand], true, &yaw);
        have[hand] = tracked_turn_rate(&state->handYaw[hand], valid, yaw, dt,
                                       &rates[hand]);
        if (!have[hand] && input->handAngularValid[hand]) {
            // Fallback: the runtime's angular velocity (OpenXR: base space,
            // +Y up, so turning right is negative).
            rates[hand] = -input->handAngularVelocity[hand][1];
            have[hand] = true;
        }
    }

    float shared = 0.0f;
    if (settings->turnFilterEnabled && have[0] && have[1] &&
        rates[0] * rates[1] > 0.0f) {
        shared = rates[0] > 0.0f
            ? fminf(rates[0], rates[1])
            : fmaxf(rates[0], rates[1]);
    }
    state->bodyYawRate = -shared;
}

static void update_swing_axis(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionInput* input,
    const float opposite[2],
    bool swinging,
    float dt
) {
    // Running average of where the controllers point, weighted by how level
    // they are. Only used to tell forward from backward along the swing line.
    const float alphaAxis = smoothing(dt, SWING_AXIS_TAU);
    float aimSum[2] = { 0.0f, 0.0f };
    for (int hand = 0; hand < 2; hand++) {
        if (!input->handAimValid[hand]) continue;
        const float* q = input->handAimRotation[hand];
        // OpenXR forward (0, 0, -1) rotated by the pose, unnormalized: a
        // controller pointing at the floor contributes almost nothing.
        aimSum[0] += -2.0f * (q[3] * q[1] + q[0] * q[2]);
        aimSum[1] += -1.0f + 2.0f * (q[0] * q[0] + q[1] * q[1]);
    }
    state->aimAverage[0] += alphaAxis * (aimSum[0] - state->aimAverage[0]);
    state->aimAverage[1] += alphaAxis * (aimSum[1] - state->aimAverage[1]);

    if (!swinging) {
        return;
    }

    // Covariance of the hands' opposite motion: its main axis is the swing
    // line, even when the arms swing at an angle toward the middle.
    const float xx = opposite[0] * opposite[0];
    const float xz = opposite[0] * opposite[1];
    const float zz = opposite[1] * opposite[1];
    state->axisXX += alphaAxis * (xx - state->axisXX);
    state->axisXZ += alphaAxis * (xz - state->axisXZ);
    state->axisZZ += alphaAxis * (zz - state->axisZZ);

    const float trace = state->axisXX + state->axisZZ;
    const float difference = state->axisXX - state->axisZZ;
    const float spread = sqrtf(difference * difference +
                               4.0f * state->axisXZ * state->axisXZ);
    if (trace < 1e-4f || spread / trace < SWING_AXIS_MIN_SHAPE) {
        return; // motion isn't line-like yet; keep the previous direction
    }
    const float angle = 0.5f * atan2f(2.0f * state->axisXZ, difference);
    float axis[2] = { cosf(angle), sinf(angle) };

    // Pick the end of the line that's forward: toward where the controllers
    // point on average, or toward where you're looking if that's unclear.
    float reference[2] = { state->aimAverage[0], state->aimAverage[1] };
    if (reference[0] * reference[0] + reference[1] * reference[1] < 0.04f) {
        if (!vr_body_motion_forward_xz(input->facingRotation, reference)) {
            return;
        }
    }
    if (axis[0] * reference[0] + axis[1] * reference[1] < 0.0f) {
        axis[0] = -axis[0];
        axis[1] = -axis[1];
    }
    state->steerDirection[0] = axis[0];
    state->steerDirection[1] = axis[1];
    state->steerValid = true;
}

static void update_arm_swing(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    float dt,
    struct VrBodyMotionOutput* output
) {
    const bool bothHands = input->handValid[0] && input->handValid[1];
    const float alpha = smoothing(dt, SWING_WINDOW_TAU);
    // Split the two hands' horizontal motion into the part where they move
    // opposite each other (an arm swing) and the part they share (stepping,
    // swaying, bouncing, drifting, or both arms angling toward the middle).
    // Anything shared cancels out of the opposite part by construction, so
    // head nods and body sway can't blur the swing, and the head isn't used.
    float opposite[2] = { 0.0f, 0.0f };
    float together[2] = { 0.0f, 0.0f };

    if (bothHands) {
        const float* left = input->handVelocity[0];
        const float* right = input->handVelocity[1];
        opposite[0] = 0.5f * (left[0] - right[0]);
        opposite[1] = 0.5f * (left[2] - right[2]);

        // Turning the whole upper body also moves the hands opposite ways
        // (around you). Remove the part of their motion that matches the
        // turning both controllers agree on, but never more than the hands
        // actually moved that way: a correction can only take motion away,
        // never invent it (say, from wrists twisting while the arms rest).
        const float w = state->bodyYawRate;
        const float apartX = input->handPosition[0][0] - input->handPosition[1][0];
        const float apartZ = input->handPosition[0][2] - input->handPosition[1][2];
        // Hand motion a turn produces: (0, w, 0) x r = (w * r.z, 0, -w * r.x),
        // so the opposite part is half of that across the hands' separation.
        const float turnX = 0.5f * w * apartZ;
        const float turnZ = -0.5f * w * apartX;
        const float turnSpeed = sqrtf(turnX * turnX + turnZ * turnZ);
        if (turnSpeed > 1e-4f) {
            const float ux = turnX / turnSpeed;
            const float uz = turnZ / turnSpeed;
            const float along = opposite[0] * ux + opposite[1] * uz;
            const float removed = clampf(along, 0.0f, turnSpeed);
            opposite[0] -= removed * ux;
            opposite[1] -= removed * uz;
        }
        together[0] = 0.5f * (left[0] + right[0]);
        together[1] = 0.5f * (left[2] + right[2]);

        state->crossPower += alpha *
            (opposite[0] * opposite[0] + opposite[1] * opposite[1] - state->crossPower);
        state->togetherPower += alpha *
            (together[0] * together[0] + together[1] * together[1] - state->togetherPower);
        state->powerLeft += alpha *
            (left[0] * left[0] + left[2] * left[2] - state->powerLeft);
        state->powerRight += alpha *
            (right[0] * right[0] + right[2] * right[2] - state->powerRight);
    } else {
        // Lost a controller: let the averages fade so running stops.
        state->powerLeft -= alpha * state->powerLeft;
        state->powerRight -= alpha * state->powerRight;
        state->crossPower -= alpha * state->crossPower;
        state->togetherPower -= alpha * state->togetherPower;
    }

    // Swing speed = how fast the hands move opposite each other.
    const float rms = sqrtf(state->crossPower);
    const float totalPower = state->crossPower + state->togetherPower;
    // -1 = purely opposite, +1 = purely together (shown in the readout)
    const float correlation = totalPower > 1e-6f
        ? (state->togetherPower - state->crossPower) / totalPower
        : 0.0f;
    const float strongest = fmaxf(state->powerLeft, state->powerRight);
    const float balance = strongest > 1e-6f
        ? fminf(state->powerLeft, state->powerRight) / strongest
        : 0.0f;

    output->swingSpeed = rms;
    output->swingCorrelation = correlation;

    // Grips are deliberately ignored: people clench the controllers while
    // swinging hard. Climbing, poles, ledges and Bowser are excluded by the
    // caller through locomotionAllowed instead.
    const bool allowed = settings->armSwingEnabled && input->locomotionAllowed;
    const bool alternating = bothHands &&
        state->crossPower >= SWING_MIN_DOMINANCE * state->togetherPower &&
        balance >= SWING_MIN_POWER_BALANCE;
    const float sensitivity = clampf(settings->armSwingSensitivity, 0.25f, 4.0f);

    // Stroke rhythm from the instantaneous hand speed, compared with the
    // recent average so one weaker swing doesn't read as stopping.
    const float speedNow = sqrtf(opposite[0] * opposite[0] +
                                 opposite[1] * opposite[1]);
    const float strokeLevel = fmaxf(SWING_KEEP_RMS / sensitivity,
                                    SWING_STROKE_LEVEL * rms);
    const bool midStroke = speedNow > strokeLevel;
    if (midStroke && !state->wasMidStroke) {
        // Rising into a new stroke: the time since the last one is half a
        // swing (each arm passes the middle twice per full swing).
        const float interval = state->time - state->lastSwingStrokeTime;
        if (state->lastSwingStrokeTime > 0.0f && interval > 0.12f && interval < 1.2f) {
            state->strokeHalfPeriod += 0.3f * (interval - state->strokeHalfPeriod);
        }
        state->lastSwingStrokeTime = state->time;
    }
    state->wasMidStroke = midStroke;
    state->pauseTime = midStroke ? 0.0f : state->pauseTime + dt;
    if (state->strokeHalfPeriod <= 0.0f) {
        state->strokeHalfPeriod = SWING_HALF_PERIOD_DEFAULT;
    }

    if (state->swingRunning) {
        state->startTime = 0.0f;
    }
    if (!allowed || !alternating) {
        state->swingRunning = false;
        state->startTime = 0.0f;
    } else if (!state->swingRunning) {
        // Starting needs a clear swing; picking back up right after a stop
        // (a missed beat) only needs the keep-going level.
        const bool recentlyRunning =
            state->time - state->swingStoppedTime < SWING_RESUME_WINDOW;
        const float start = recentlyRunning ? SWING_KEEP_RMS : SWING_MIN_RMS;
        if (rms >= start / sensitivity) {
            state->startTime += dt;
        } else {
            state->startTime = 0.0f;
        }
        // A fresh start must hold briefly, so one jerky motion isn't a step.
        state->swingRunning = midStroke &&
            (recentlyRunning || state->startTime >= SWING_START_CONFIRM);
        state->pauseTime = 0.0f;
    } else {
        const float allowedPause = clampf(
            SWING_STOP_HALF_PERIODS * state->strokeHalfPeriod,
            SWING_STOP_MIN, SWING_STOP_MAX);
        if (state->pauseTime > allowedPause) {
            state->swingRunning = false;
            state->swingStoppedTime = state->time;
            state->stopRampLeft = SWING_STOP_RAMP;
        }
    }

    // Running speed: smoothed, so the natural slowdown at the ends of each
    // swing doesn't make Mario surge and slow.
    const float drive = clampf(
        (rms - SWING_KEEP_RMS / sensitivity) /
        ((SWING_FULL_RMS - SWING_KEEP_RMS) / sensitivity), 0.0f, 1.0f);
    float ramp = 1.0f;
    if (state->swingRunning) {
        state->stopRampLeft = 0.0f;
        state->swingEnvelope += smoothing(dt, SWING_SPEED_TAU) *
                                (drive - state->swingEnvelope);
    } else if (allowed && state->stopRampLeft > 0.0f) {
        state->stopRampLeft -= dt;
        ramp = clampf(state->stopRampLeft / SWING_STOP_RAMP, 0.0f, 1.0f);
    } else {
        state->stopRampLeft = 0.0f;
        state->swingEnvelope = 0.0f;
    }
    output->swingAmount = state->swingEnvelope;
    output->swingRunning = state->swingRunning;
    output->bodyTurnRate = state->bodyYawRate;

    update_swing_axis(state, input, opposite, state->swingRunning, dt);

    if (!state->swingRunning && (!allowed || state->stopRampLeft <= 0.0f)) {
        state->stopRampLeft = 0.0f;
        state->swingEnvelope = 0.0f;
        output->stickActive = false;
        output->stick[0] = 0.0f;
        output->stick[1] = 0.0f;
        return;
    }

    // SM64 squares stick magnitude, so start at a brisk walk rather than a
    // tiptoe and reach a full run at a vigorous swing.
    float magnitude = (SWING_STICK_MIN +
        (1.0f - SWING_STICK_MIN) * state->swingEnvelope) * ramp;
    float relativeYaw = 0.0f;

    const float thumbMagnitude = sqrtf(
        input->thumbstick[0] * input->thumbstick[0] +
        input->thumbstick[1] * input->thumbstick[1]);
    if (thumbMagnitude > THUMBSTICK_STEER_DEADZONE) {
        // Thumbstick picks the direction; arms supply the effort.
        relativeYaw = atan2f(input->thumbstick[0], input->thumbstick[1]);
        magnitude = fmaxf(magnitude, clampf(thumbMagnitude, 0.0f, 1.0f));
    } else if (settings->steerWithHands && state->steerValid) {
        // The game moves Mario relative to the facing source (normally your
        // headset), so express the body direction relative to it. The head
        // cancels out: Mario goes where your body faces while you look around.
        float facing[2];
        if (vr_body_motion_forward_xz(input->facingRotation, facing)) {
            relativeYaw = wrap_angle(yaw_of(state->steerDirection) -
                                     yaw_of(facing));
            relativeYaw = clampf(relativeYaw, -SWING_STEER_LIMIT, SWING_STEER_LIMIT);
        }
    }

    output->stickActive = true;
    output->stick[0] = sinf(relativeYaw) * magnitude;
    output->stick[1] = cosf(relativeYaw) * magnitude;
}

// ---------------------------------------------------------------------------
// Jumping
// ---------------------------------------------------------------------------

static void update_jump(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    float dt,
    struct VrBodyMotionOutput* output
) {
    const float now = state->time;
    const float vy = state->headVerticalSpeed;
    output->headVerticalSpeed = vy;

    if (!settings->jumpEnabled || !input->jumpAllowed) {
        state->risingTime = 0.0f;
        state->holdingJumpA = false;
        state->jumpBuffered = false;
        state->bufferedPressActive = false;
        state->jumpArmed = true;
        return;
    }

    const float sensitivity = clampf(settings->jumpSensitivity, 0.25f, 4.0f);
    // Standing up briskly from a squat is fast too, so for a moment after
    // being low the head has to rise faster before it counts as a jump.
    if (input->crouchActive ||
        input->headPosition[1] < state->baselineY - JUMP_CROUCH_DEPTH) {
        state->crouchMemory = JUMP_CROUCH_MEMORY;
    } else if (state->crouchMemory > 0.0f) {
        state->crouchMemory -= dt;
    }
    const bool crouched = state->crouchMemory > 0.0f;
    const float threshold = JUMP_RISE_SPEED / sensitivity *
        (crouched ? JUMP_CROUCHED_FACTOR : 1.0f);

    // Detect push-off: head moving up fast for a short, sustained moment
    // (time-based so it behaves the same at 30 Hz and 120 Hz polling).
    if (vy > threshold) {
        state->risingTime += dt;
    } else {
        state->risingTime = 0.0f;
    }
    const bool confirmed = state->risingTime >= JUMP_CONFIRM_TIME;

    if (!state->jumpArmed &&
        !state->holdingJumpA &&
        now - state->lastJumpTime >= JUMP_REARM_TIME &&
        vy < threshold * 0.5f) {
        state->jumpArmed = true;
    }

    if (state->jumpArmed && confirmed) {
        state->jumpArmed = false;
        state->holdingJumpA = true;
        state->jumpHoldTime = 0.0f;
        state->lastJumpTime = now;
        state->jumpFromCrouch = crouched;
        output->jumpTriggered = true;
        if (input->marioAirborne) {
            // Your feet are back on the ground but Mario is still in the
            // air (his jumps last longer than yours). Press now in case
            // it's a wall kick, and again the moment Mario lands so double
            // and triple jumps chain.
            state->jumpBuffered = true;
            state->jumpBufferExpires = now + JUMP_BUFFER_TIME;
        }
    }

    // Rising fast out of a squat: keep the crouch (Z) held until the jump
    // has registered, so Mario sees crouch + jump together. Standing still
    // that's a backflip; mid crouch-slide it's a long jump.
    if (crouched && (vy > threshold ||
                     (state->holdingJumpA && state->jumpFromCrouch &&
                      state->jumpHoldTime < JUMP_CROUCH_HOLD))) {
        output->holdCrouch = true;
    }

    bool pressA = false;
    if (state->holdingJumpA) {
        state->jumpHoldTime += dt;
        // Holding A longer makes Mario jump higher, so keep it down while
        // your head is still rising: a small hop is a small jump.
        const bool keep =
            state->jumpHoldTime < JUMP_MIN_HOLD ||
            (vy > JUMP_HOLD_WHILE_RISING && state->jumpHoldTime < JUMP_MAX_HOLD);
        if (keep) {
            pressA = true;
        } else {
            state->holdingJumpA = false;
        }
    }

    // Landing: fire a buffered jump. A must be up for at least one frame
    // first, otherwise the game sees it as still held rather than pressed.
    if (state->jumpBuffered) {
        if (now > state->jumpBufferExpires) {
            state->jumpBuffered = false;
        } else if (!input->marioAirborne) {
            if (state->lastPressA || state->holdingJumpA) {
                state->holdingJumpA = false;
                pressA = false;
            } else {
                state->jumpBuffered = false;
                state->bufferedPressActive = true;
                state->bufferedPressTime = 0.0f;
                output->bufferedJumpFired = true;
            }
        }
    }

    if (state->bufferedPressActive) {
        if (state->bufferedPressTime < JUMP_BUFFERED_HOLD) {
            pressA = true;
            state->bufferedPressTime += dt;
        } else {
            state->bufferedPressActive = false;
        }
    }

    output->pressA = output->pressA || pressA;
}

// ---------------------------------------------------------------------------
// Swimming
// ---------------------------------------------------------------------------

static void update_swim(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    float dt,
    struct VrBodyMotionOutput* output
) {
    const float now = state->time;

    if (state->holdingStrokeA) {
        state->strokeHoldTime += dt;
        if (state->strokeHoldTime < STROKE_HOLD) {
            output->pressA = true;
        } else {
            state->holdingStrokeA = false;
        }
    }

    float facing[2];
    if (!settings->swimStrokesEnabled ||
        !input->marioSwimming ||
        !input->handValid[0] ||
        !input->handValid[1] ||
        !vr_body_motion_forward_xz(input->facingRotation, facing)) {
        state->strokeArmed = true;
        return;
    }

    const float sensitivity = clampf(settings->armSwingSensitivity, 0.25f, 4.0f);
    float backward[2];
    float hand[2];
    for (int index = 0; index < 2; index++) {
        body_relative_hand_velocity_xz(state, input, index,
                                       state->bodyYawRate, hand);
        // Backward = opposite of facing; include downward sweep too, since
        // a breaststroke pulls back and slightly down.
        backward[index] = -(hand[0] * facing[0] + hand[1] * facing[1]) +
            0.5f * fmaxf(0.0f, -(input->handVelocity[index][1] -
                                 state->headVelocity[1]));
    }
    const float mean = 0.5f * (backward[0] + backward[1]);

    if (!state->strokeArmed && mean < STROKE_REARM_SPEED / sensitivity) {
        state->strokeArmed = true;
    }

    if (state->strokeArmed &&
        now - state->lastStrokeTime >= STROKE_MIN_INTERVAL &&
        backward[0] > STROKE_HAND_SPEED / sensitivity &&
        backward[1] > STROKE_HAND_SPEED / sensitivity &&
        mean > STROKE_MEAN_SPEED / sensitivity) {
        state->strokeArmed = false;
        state->lastStrokeTime = now;
        state->holdingStrokeA = true;
        state->strokeHoldTime = 0.0f;
        output->strokeTriggered = true;
        output->pressA = true;
    }
}

// ---------------------------------------------------------------------------

void vr_body_motion_update(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    struct VrBodyMotionOutput* output
) {
    memset(output, 0, sizeof(*output));

    if (!input->headValid) {
        // Tracking lost: drop everything rather than guess.
        const float time = state->time;
        vr_body_motion_reset(state);
        state->time = time;
        return;
    }

    if (!state->initialized ||
        state->trackingGeneration != input->trackingGeneration) {
        reset_tracking(state, input);
        return;
    }

    const float dt = clampf(input->dt, MIN_DT, MAX_DT);
    state->time += dt;

    update_head(state, input, dt);
    update_body_yaw_rate(state, settings, input, dt);
    update_arm_swing(state, settings, input, dt, output);
    update_jump(state, settings, input, dt, output);
    update_swim(state, settings, input, dt, output);
    state->lastPressA = output->pressA;
}
