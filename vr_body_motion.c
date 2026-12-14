#include <math.h>
#include <string.h>

#include "vr_body_motion.h"

// ---------------------------------------------------------------------------
// Tuning. Speeds are in meters per second, times in seconds. The two
// sensitivity sliders divide the speed thresholds, so 150% means 2/3 of the
// effort below.
// ---------------------------------------------------------------------------

// Arm swing: hands are measured relative to the head so jogging in place,
// leaning, or walking around the play space does not count as swinging.
#define SWING_WINDOW_TAU           0.25f  // averaging window for speed/phase
#define SWING_MIN_RMS              0.30f  // below this, arms are "still"
#define SWING_FULL_RMS             1.50f  // at/above this, full run speed
#define SWING_MAX_CORRELATION     -0.25f  // arms must move opposite each other
#define SWING_MIN_POWER_BALANCE    0.12f  // weaker arm >= ~35% of the stronger
#define SWING_ATTACK_TAU           0.10f  // how fast running ramps up
#define SWING_RELEASE_TAU          0.20f  // how long you coast after stopping
#define SWING_ACTIVE_ENVELOPE      0.03f
#define SWING_STICK_MIN            0.45f  // stick magnitude at a gentle swing
#define SWING_STEER_TAU            0.25f
#define SWING_STEER_LIMIT          1.40f  // radians (~80 deg), avoids backpedal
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

static void relative_hand_velocity_xz(
    const struct VrBodyMotionState* state,
    const struct VrBodyMotionInput* input,
    int hand,
    float out[2]
) {
    out[0] = input->handVelocity[hand][0] - state->headVelocity[0];
    out[1] = input->handVelocity[hand][2] - state->headVelocity[2];
}

static void update_arm_swing(
    struct VrBodyMotionState* state,
    const struct VrBodyMotionSettings* settings,
    const struct VrBodyMotionInput* input,
    float dt,
    struct VrBodyMotionOutput* output
) {
    const bool bothHands = input->handValid[0] && input->handValid[1];
    float drive = 0.0f;

    if (bothHands) {
        float left[2];
        float right[2];
        relative_hand_velocity_xz(state, input, 0, left);
        relative_hand_velocity_xz(state, input, 1, right);

        const float alpha = smoothing(dt, SWING_WINDOW_TAU);
        state->powerLeft += alpha *
            (left[0] * left[0] + left[1] * left[1] - state->powerLeft);
        state->powerRight += alpha *
            (right[0] * right[0] + right[1] * right[1] - state->powerRight);
        state->crossPower += alpha *
            (left[0] * right[0] + left[1] * right[1] - state->crossPower);
    } else {
        // Lost a controller: let the averages fade so running stops.
        const float alpha = smoothing(dt, SWING_WINDOW_TAU);
        state->powerLeft -= alpha * state->powerLeft;
        state->powerRight -= alpha * state->powerRight;
        state->crossPower -= alpha * state->crossPower;
    }

    const float rms = sqrtf(0.5f * (state->powerLeft + state->powerRight));
    const float product = state->powerLeft * state->powerRight;
    const float correlation = product > 1e-6f
        ? state->crossPower / sqrtf(product)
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
    if (settings->armSwingEnabled &&
        input->locomotionAllowed &&
        bothHands &&
        correlation <= SWING_MAX_CORRELATION &&
        balance >= SWING_MIN_POWER_BALANCE) {
        const float sensitivity = clampf(settings->armSwingSensitivity, 0.25f, 4.0f);
        const float minimum = SWING_MIN_RMS / sensitivity;
        const float full = SWING_FULL_RMS / sensitivity;
        drive = clampf((rms - minimum) / (full - minimum), 0.0f, 1.0f);
    }

    const float tau = drive > state->swingEnvelope
        ? SWING_ATTACK_TAU
        : SWING_RELEASE_TAU;
    state->swingEnvelope += smoothing(dt, tau) * (drive - state->swingEnvelope);
    if (!settings->armSwingEnabled || !input->locomotionAllowed) {
        state->swingEnvelope = 0.0f;
    }
    output->swingAmount = state->swingEnvelope;

    // Steering direction from where the controllers point, averaged over
    // both hands and smoothed so the swing itself doesn't wobble it.
    float handsDirection[2] = { 0.0f, 0.0f };
    int directions = 0;
    for (int hand = 0; hand < 2; hand++) {
        float forward[2];
        if (input->handAimValid[hand] &&
            vr_body_motion_forward_xz(input->handAimRotation[hand], forward)) {
            handsDirection[0] += forward[0];
            handsDirection[1] += forward[1];
            directions++;
        }
    }
    if (directions > 0) {
        const float length = sqrtf(handsDirection[0] * handsDirection[0] +
                                   handsDirection[1] * handsDirection[1]);
        if (length > 0.1f) {
            handsDirection[0] /= length;
            handsDirection[1] /= length;
            if (!state->steerValid) {
                state->steerDirection[0] = handsDirection[0];
                state->steerDirection[1] = handsDirection[1];
                state->steerValid = true;
            } else {
                const float alpha = smoothing(dt, SWING_STEER_TAU);
                state->steerDirection[0] +=
                    alpha * (handsDirection[0] - state->steerDirection[0]);
                state->steerDirection[1] +=
                    alpha * (handsDirection[1] - state->steerDirection[1]);
                const float steerLength = sqrtf(
                    state->steerDirection[0] * state->steerDirection[0] +
                    state->steerDirection[1] * state->steerDirection[1]);
                if (steerLength > 1e-4f) {
                    state->steerDirection[0] /= steerLength;
                    state->steerDirection[1] /= steerLength;
                }
            }
        }
    }

    if (state->swingEnvelope < SWING_ACTIVE_ENVELOPE) {
        output->stickActive = false;
        output->stick[0] = 0.0f;
        output->stick[1] = 0.0f;
        return;
    }

    // SM64 squares stick magnitude, so start at a brisk walk rather than a
    // tiptoe and reach a full run at a vigorous swing.
    float magnitude = SWING_STICK_MIN +
        (1.0f - SWING_STICK_MIN) * state->swingEnvelope;
    float relativeYaw = 0.0f;

    const float thumbMagnitude = sqrtf(
        input->thumbstick[0] * input->thumbstick[0] +
        input->thumbstick[1] * input->thumbstick[1]);
    if (thumbMagnitude > THUMBSTICK_STEER_DEADZONE) {
        // Thumbstick picks the direction; arms supply the effort.
        relativeYaw = atan2f(input->thumbstick[0], input->thumbstick[1]);
        magnitude = fmaxf(magnitude, clampf(thumbMagnitude, 0.0f, 1.0f));
    } else if (settings->steerWithHands && state->steerValid) {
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
        relative_hand_velocity_xz(state, input, index, hand);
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
    update_arm_swing(state, settings, input, dt, output);
    update_jump(state, settings, input, dt, output);
    update_swim(state, settings, input, dt, output);
    state->lastPressA = output->pressA;
}
