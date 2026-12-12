// SPDX-License-Identifier: MIT
// Copyright (c) 2018-2023 The Pybricks Authors

// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2020-2023 LEGO System A/S

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include <pbdrv/clock.h>
#include <pbdrv/counter.h>

#include <pbio/angle.h>
#include <pbio/int_math.h>
#include <pbio/observer.h>
#include <pbio/parent.h>
#include <pbio/servo.h>

#if PBIO_CONFIG_SERVO

// Servo motor objects
static pbio_servo_t servos[PBIO_CONFIG_SERVO_NUM_DEV];


/**
 * Initializes servo state structure.
 *
 * @param [in]  index        The index of the servo.
 * @param [in]  port         The port instance.
 * @param [in]  dcmotor      The DC motor instance.
 */
pbio_servo_t *pbio_servo_init_instance(uint8_t index, pbio_port_t *port, pbio_dcmotor_t *dcmotor) {
    if (index >= PBIO_CONFIG_SERVO_NUM_DEV) {
        return NULL;
    }
    pbio_servo_t *srv = &servos[index];
    srv->dcmotor = dcmotor;
    srv->tacho.port = port;
    return srv;
}


static void pbio_servo_update_loop_set_state(pbio_servo_t *srv, bool update) {
    srv->run_update_loop = update;
}

/**
 * Gets the state of the servo update loop.
 *
 * This becomes true after a successful call to pbio_servo_setup and becomes
 * false when there is an error. Such as when the cable is unplugged.
 *
 * @param [in]  srv         The servo instance
 * @return                  True if up and running, false if not.
 */
bool pbio_servo_update_loop_is_running(pbio_servo_t *srv) {

    // Servo must be the parent of its dc motor.
    if (!pbio_parent_equals(&srv->dcmotor->parent, srv)) {
        pbio_servo_update_loop_set_state(srv, false);
    }

    return srv->run_update_loop;
}

// Allow one count at each end of the speed window on a slow cruise.
static int32_t profile_speed_limit(int32_t speed) {
    int32_t margin = 2000000 / (PBIO_CONFIG_DIFFERENTIATOR_WINDOW_SIZE * PBIO_CONFIG_CONTROL_LOOP_TIME_MS);
    return pbio_int_math_max(PBIO_CONTROL_PROFILE_SPEED, pbio_int_math_abs(speed) + margin);
}

int32_t pbio_servo_profile_ceiling(const pbio_observer_t *observer, int32_t speed) {
    return pbio_int_math_min(observer->model->speed_friction, profile_speed_limit(speed));
}

// A stepped encoder may only advance once in several samples.
// Correct half the position residual and 14% of its one-period
// speed, limited to 8 deg/s. Use 10% when also reading recent
// travel or near a gently slowing reference, where
// a full correction can drive the shaft past the end of the ramp.
// Leave breakaway and slip to the model.
void pbio_servo_correct_speed(pbio_servo_t *srv, pbio_control_state_t *state, bool reduced_gain) {
    pbio_observer_t *o = &srv->observer;
    if (!o->slipping && !o->stuck && pbio_int_math_abs(o->speed) < o->model->speed_friction) {
        int32_t error = pbio_angle_diff_mdeg(&state->position, &o->angle);
        if (pbio_int_math_abs(error) < 1500) {
            pbio_angle_add_mdeg(&o->angle, error / 2);
            o->speed += pbio_int_math_clamp(error * (reduced_gain ? 20 : 28), 8000);
            state->speed_estimate = o->speed;
        }
    }
}

// A motor static friction holds still cannot move while it is driven
// under that friction, so a reading within its flicker of the one it
// stood at is the reading's flicker, and control reads the motor
// where it stood. Read as it came, each flicker of a count turned the
// proportional term over, and a hold whose terms summed near zero
// turned its drive over 6 to 19 times a second. Driven past static
// friction, the motor may have broken away, and its first count is
// the first sign of it, so control reads it as it comes: held then, a
// stream's half-degree step slid on and stuck 1.1 degrees past it.
// The observer and every reader of the state keep the reading.
void pbio_servo_filter_still(pbio_servo_t *srv, pbio_control_state_t *state) {
    if (srv->observer.stuck &&
        pbio_int_math_abs(pbio_angle_diff_mdeg(&state->position, &srv->observer.stuck_angle)) <= srv->observer.model->angle_flicker) {
        pbio_dcmotor_actuation_t driven_by;
        int32_t driven;
        pbio_dcmotor_get_state(srv->dcmotor, &driven_by, &driven);
        if (pbio_int_math_abs(driven) <= pbio_observer_torque_to_voltage(srv->observer.model, srv->observer.model->torque_friction_static)) {
            state->position = srv->observer.stuck_angle;
        }
    }
}

// A 6 deg/s reference can see a 2-degree slide in 50 ms after a
// pause. The 100 ms speed average is late. Below one count per
// window, check for a lead beyond encoder flicker and travel of
// more than twice the flicker in the last four samples.
static bool pbio_servo_sliding_ahead(pbio_observer_t *o, const pbio_control_state_t *state, const pbio_trajectory_reference_t *ref) {
    int32_t direction = pbio_int_math_sign(ref->speed);
    int32_t flicker = o->model->angle_flicker;
    const int32_t recent_ms = 4 * PBIO_CONFIG_CONTROL_LOOP_TIME_MS;
    int32_t recent;
    return pbio_int_math_abs(ref->speed) < 1000000 / (PBIO_CONFIG_DIFFERENTIATOR_WINDOW_SIZE * PBIO_CONFIG_CONTROL_LOOP_TIME_MS) &&
        direction * pbio_angle_diff_mdeg(&state->position, &ref->position) > flicker &&
        pbio_differentiator_get_speed(&o->differentiator, recent_ms, &recent) == PBIO_SUCCESS &&
        direction * recent > 2 * flicker * 1000 / recent_ms;
}

static bool stopping_short(pbio_observer_t *o, const pbio_control_state_t *state, const pbio_trajectory_reference_t *ref) {
    const int32_t window = 5 * PBIO_CONFIG_CONTROL_LOOP_TIME_MS;
    int32_t recent;
    return !o->slipping && o->stuck_periods >= 4 &&
        pbio_int_math_abs(ref->speed) < o->model->angle_flicker * 1000 / window &&
        pbio_int_math_sign(ref->speed) * pbio_angle_diff_mdeg(&ref->position, &state->position) > 0 &&
        pbio_differentiator_get_speed(&o->differentiator, window, &recent) == PBIO_SUCCESS && recent == 0;
}

int32_t pbio_servo_blend_speed(pbio_observer_t *o, int32_t estimate, int32_t ceiling) {
    // At 10 deg/s the model went on predicting 10 to 16 deg/s
    // through 150 ms with the shaft still. Blend in one fifth of
    // the last five ticks' speed. A 0.4 deg step in 25 ms
    // then contributes about 3 deg/s. Correct only this feedback
    // sample, keeping the observer and push checks intact.
    int32_t recent;
    if (!o->slipping && !o->stuck &&
        pbio_differentiator_get_speed(&o->differentiator, PBIO_SERVO_SHORT_WINDOW_MS, &recent) == PBIO_SUCCESS &&
        pbio_int_math_abs(recent) < ceiling) {
        estimate += (recent - estimate) / 5;
    }
    return estimate;
}

static pbio_error_t pbio_servo_update(pbio_servo_t *srv) {

    // Get current time
    uint32_t time_now = pbio_control_get_time_ticks();

    // Read the physical and estimated state
    pbio_control_state_t state;
    pbio_error_t err = pbio_servo_get_state_control(srv, &state);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Trajectory reference point
    pbio_trajectory_reference_t ref;

    // Control action to be calculated
    int32_t feedback_torque = 0;
    int32_t feedforward_torque = 0;

    // The drive base runs before its two observers. Retain the profile
    // it chose for this tick only while it owns the motor.
    if (!pbio_parent_exists(&srv->parent) || pbio_control_is_active(&srv->control)) {
        srv->observer.profile = false;
    }

    // Check if a control update is needed
    if (pbio_control_is_active(&srv->control)) {

        // Calculate feedback control signal
        pbio_dcmotor_actuation_t requested_actuation;
        bool external_pause = false;

        pbio_observer_t *o = &srv->observer;
        int32_t predicted = state.speed_estimate;
        bool decel = srv->control.status & PBIO_CONTROL_STATUS_DECEL;
        bool target = srv->control.status & PBIO_CONTROL_STATUS_TARGET;
        bool slow = false;
        bool cruising = false;
        bool short_window = false;
        if ((srv->control.status & PBIO_CONTROL_STATUS_PROFILE) && o->model->angle_flicker) {
            pbio_control_get_reference(&srv->control, time_now, &state, &ref);
            o->profile = ref.speed && pbio_int_math_abs(ref.speed) < o->model->speed_friction;
            // On the curved approach to a target, allow up to 5 deg/s
            // change per tick. A cruise allows 1. Keep full damping
            // during a rapid start or a large position error.
            int32_t gap = pbio_int_math_abs(pbio_angle_diff_mdeg(&ref.position, &state.position));
            slow = o->profile &&
                pbio_int_math_abs(ref.acceleration) <= (target ? 5000000 : 1000000) / PBIO_CONFIG_CONTROL_LOOP_TIME_MS &&
                gap <= 2000;
            if (slow) {
                bool near_stop = decel && gap <= 1000 && pbio_int_math_abs(ref.speed) < PBIO_CONTROL_PROFILE_SPEED;
                // Use the slow pair's feedback when the reference
                // travels at least a degree in the full speed window
                // but at most one encoder step in five ticks. Only
                // do this on plans that can regain speed that quickly.
                // Trajectory acceleration is in deg/s², speed in mdeg/s.
                cruising = pbio_control_type_is_time(&srv->control) && !ref.acceleration;
                int32_t speed = pbio_int_math_abs(ref.speed);
                short_window = cruising && speed <= PBIO_SERVO_SHORT_WINDOW_SPEED &&
                    speed >= 1000000 / (PBIO_CONFIG_DIFFERENTIATOR_WINDOW_SIZE * PBIO_CONFIG_CONTROL_LOOP_TIME_MS) &&
                    speed <= pbio_int_math_abs(srv->control.trajectory.a0) * PBIO_SERVO_SHORT_WINDOW_MS;
                // With less than one step per short window, keep the
                // full position correction until the long measurement
                // shows forward travel. Otherwise an unmoving shaft
                // can look like a moving one for over 100 ms.
                bool unresolved = speed < PBIO_SERVO_SHORT_WINDOW_SPEED && pbio_int_math_sign(ref.speed) * state.speed <= 0;
                pbio_servo_correct_speed(srv, &state, near_stop || (short_window && !unresolved));
                // At 70-100 deg/s the encoder can step almost every
                // tick. A correction of up to 8 deg/s in one tick can
                // reverse the bridge. Keep the full correction in the
                // observer for the next prediction. Use the prediction
                // for damping on this tick of a constant-speed run.
                if (cruising && pbio_int_math_abs(ref.speed) >= PBIO_CONTROL_PROFILE_SPEED) {
                    state.speed_estimate = predicted;
                }
            }
        }

        pbio_control_state_t state_read = state;
        pbio_servo_filter_still(srv, &state_read);
        // A motor the observer took up from standstill on its reading is read
        // at its reference's speed while the model has it faster than that,
        // the way the reference goes. The model takes it up at its reading's
        // average speed from the last reading within its flicker, 135 to 140
        // deg/s on a slip of the bench's 88013 whose shaft went 89, and the
        // derivative of that drove the motor at its limit against the motion
        // for a period: the shaft turned back 0.5 to 1.2 degrees while its
        // command went on. Read at the reference's speed, the derivative lets
        // the slip be until the model has slowed to the reference, and the
        // position error alone acts on a shaft the slip took past it. On the
        // virtual Technic and City hubs (2026-12-09) the jitter check's
        // motions turned the true shaft back 0.3 degrees 10 times without it
        // and none with it, and its varied plants 121 times and 3. Read so
        // only while the shaft was not past its reference by more than 0 to
        // 2.5 degrees, they did 1 to 13 times and 45 to 115: a slip's shaft
        // is mostly past it when the model takes it up. It is read so for at
        // most a quarter of a second (observer.c). Only a model with a flicker
        // is taken up from standstill, so Pybricks' own run as before.
        if (srv->observer.slipping) {
            srv->observer.slipping--;
            pbio_trajectory_reference_t ref_now;
            pbio_control_get_reference(&srv->control, time_now, &state, &ref_now);
            int32_t way = pbio_int_math_sign(ref_now.speed);
            if (!way || srv->observer.speed * way <= ref_now.speed * way) {
                srv->observer.slipping = 0;
            } else {
                state_read.speed_estimate = ref_now.speed;
            }
        }
        // On a steady run or a move to a hold, position and encoder
        // speed can both say the shaft is behind while the model says
        // it is too fast. Halve the derivative's opposing correction.
        // Keep full damping for a passive landing: the servo cannot
        // correct the position after it releases the motor.
        if (slow && !ref.acceleration && (cruising || (srv->control.status & PBIO_CONTROL_STATUS_CRUISE))) {
            int32_t way = pbio_int_math_sign(ref.speed);
            if (way * pbio_angle_diff_mdeg(&ref.position, &state.position) > 2 * o->model->angle_flicker &&
                way * state.speed < way * ref.speed && way * state_read.speed_estimate > way * ref.speed) {
                state_read.speed_estimate = (state_read.speed_estimate + ref.speed) / 2;
            }
        }
        // A hand pushing a running motor ahead can also make the
        // observer predict underspeed as the controller cuts drive.
        // When position and measured speed agree on overspeed, do not
        // let that prediction command more drive against the correction.
        if (o->profile && pbio_control_type_is_time(&srv->control)) {
            int32_t way = pbio_int_math_sign(ref.speed);
            if (way * pbio_angle_diff_mdeg(&state.position, &ref.position) > 2000 &&
                way * state.speed > way * ref.speed && way * state_read.speed_estimate < way * ref.speed) {
                state_read.speed_estimate = ref.speed;
            }
        }
        // A numeric derivative spans 100 ms. Check the current model too,
        // so a sudden push need not wait for the full window.
        // At 60 deg/s one extra encoder count in that window reads as
        // 70, cutting drive for a tick. For a slow cruise allow one count
        // of variation at each end of the window. Use the command speed
        // so a faster plan passing through this range keeps its damping.
        int32_t ceiling = PBIO_CONTROL_PROFILE_SPEED;
        int32_t estimate = state.speed_estimate;
        if (slow && (target || cruising || pbio_trajectory_get_abs_command_speed(&srv->control.trajectory) < ceiling)) {
            // A count correction took a 62 deg/s prediction over 70
            // while measured speed was below 50. Judge overspeed by
            // the prediction and measurement independently.
            estimate = predicted;
            // On a stop from 99 deg/s the measured average can still
            // read 100. Keep both counts of margin through deceleration
            // while the reference itself stays inside the friction fit.
            ceiling = decel ? profile_speed_limit(ref.speed) : pbio_servo_profile_ceiling(o, ref.speed);
        }
        // A target slows continuously. The measured average can still
        // include the peak from 100 ms ago. Allow it up to the edge of
        // the friction fit. Keep the tighter check on current prediction.
        int32_t measured_limit = (srv->control.status & PBIO_CONTROL_STATUS_TAPER) ? o->model->speed_friction : ceiling;
        bool limit_d = slow && pbio_int_math_abs(state.speed) < measured_limit &&
            pbio_int_math_abs(estimate) < ceiling;
        if (limit_d) {
            feedforward_torque = pbio_observer_get_feedforward_torque(o, ref.speed, ref.acceleration);
            if (short_window) {
                state_read.speed_estimate = pbio_servo_blend_speed(o, state_read.speed_estimate, ceiling);
            }
            // A slow descent can stall just below breakaway. When
            // the shaft is behind with a quiet encoder, cover half
            // the friction gap if the model still predicts overspeed
            // and the derivative could keep it stopped. Otherwise
            // retain the smaller push to avoid a late rollback.
            if (decel && stopping_short(o, &state, &ref)) {
                int32_t gap = o->model->torque_friction_static - o->model->torque_friction_slow;
                bool overspeed = pbio_int_math_abs(state.speed_estimate) > pbio_int_math_abs(ref.speed);
                feedforward_torque += pbio_int_math_sign(ref.speed) * gap / (overspeed ? 2 : 4);
            }
        }
        // A count sampled once per control period can be almost a tick
        // old. At 400 deg/s that is 2 degrees. Predict half a period
        // from the observer, capped by the reference. The encoder's
        // longer speed window confirms motion but lags acceleration.
        // Require all three above the friction range in the same
        // direction. Leave the observer and reported angle alone.
        if ((srv->control.status & PBIO_CONTROL_STATUS_SAMPLE_LEAD) && !o->slipping && !o->stuck) {
            pbio_control_get_reference(&srv->control, time_now, &state, &ref);
            int32_t way = pbio_int_math_sign(ref.speed);
            int32_t speed = pbio_int_math_min(pbio_int_math_abs(ref.speed), way * predicted);
            if (speed > o->model->speed_friction && way * state.speed > o->model->speed_friction) {
                int32_t lead = speed * PBIO_CONFIG_CONTROL_LOOP_TIME_MS / 2000;
                pbio_angle_add_mdeg(&state_read.position, way * lead);
            }
        }

        pbio_control_update(&srv->control, time_now, &state_read, &ref, &requested_actuation, &feedback_torque,
            &external_pause, feedforward_torque, limit_d && target && pbio_servo_sliding_ahead(o, &state, &ref));

        if (!limit_d) {
            // A moving position plan can reach its peak and start
            // braking inside its first tick. Applying the initial
            // acceleration for the whole tick sends a circular ease
            // past its target. If the plan is already slower at the
            // next tick and stays above the low-speed friction range,
            // omit just the acceleration feedforward for this tick.
            // Keep speed compensation and the full position loop.
            pbio_trajectory_t *trj = &srv->control.trajectory;
            const int32_t period = PBIO_CONFIG_CONTROL_LOOP_TIME_MS * PBIO_TRAJECTORY_TICKS_PER_MS;
            int32_t accel = ref.acceleration;
            if (o->model->angle_flicker && pbio_control_type_is_position(&srv->control) &&
                ref.time == trj->start.time && trj->t1 > 0 && trj->t2 < period && trj->t3 > period &&
                pbio_int_math_sign(ref.speed) * accel > 0) {
                pbio_trajectory_reference_t next;
                pbio_trajectory_get_reference(trj, ref.time + period, &next);
                int32_t speed = pbio_int_math_abs(next.speed);
                if (speed < pbio_int_math_abs(ref.speed) && speed >= o->model->speed_friction) {
                    accel = 0;
                }
            }
            feedforward_torque = pbio_observer_get_feedforward_torque(o, ref.speed, accel);
        }

        // HACK: Constrain total torque to respect temporary duty_cycle limit.
        // See https://github.com/pybricks/support/issues/1069.
        // The feedback torque is already constrained by the temporary limit,
        // and this would be enough in a run_until_overload-like scenario. But
        // for now we must limit the feedforward torque also, or it would never
        // get into the stall state at high speeds.
        int32_t total_torque = pbio_int_math_clamp(feedback_torque + feedforward_torque, srv->control.settings.actuation_max_temporary);

        // Actuate the servo. For torque control, the torque payload is passed along. Otherwise payload is ignored.
        err = pbio_servo_actuate(srv, requested_actuation, total_torque);
        if (err != PBIO_SUCCESS) {
            return err;
        }
    }
    // Whether or not there is control, get the ongoing actuation state so we can log it and update observer.
    pbio_dcmotor_actuation_t applied_actuation;
    int32_t voltage;
    pbio_dcmotor_get_state(srv->dcmotor, &applied_actuation, &voltage);

    // Optionally log servo state.
    if (pbio_logger_is_active(&srv->log)) {

        // Get stall state
        bool stalled;
        uint32_t stall_duration;
        pbio_servo_is_stalled(srv, &stalled, &stall_duration);

        int32_t log_data[] = {
            // Column 0: Log time (added by logger).
            // Column 1: Current time.
            time_now,
            // Column 2: Motor angle in degrees.
            pbio_control_settings_ctl_to_app_long(&srv->control.settings, &state.position),
            // Column 3: Motor speed in degrees/second.
            pbio_control_settings_ctl_to_app(&srv->control.settings, state.speed),
            // Column 4: Actuation type (LSB 0--1), stall state (LSB 2).
            applied_actuation | ((int32_t)stalled << 2),
            // Column 5: Actuation voltage.
            voltage,
            // Column 6: Estimated position in degrees.
            pbio_control_settings_ctl_to_app_long(&srv->control.settings, &state.position_estimate),
            // Column 7: Estimated speed in degrees/second.
            pbio_control_settings_ctl_to_app(&srv->control.settings, state.speed_estimate),
            // Column 8: Feedback torque (uNm).
            feedback_torque,
            // Column 9: Feedforward torque (uNm).
            feedforward_torque,
            // Column 10: Observer error feedback voltage torque (mV).
            pbio_observer_get_feedback_voltage(&srv->observer, &state.position),
        };
        pbio_logger_add_row(&srv->log, log_data);
    }

    // Update the state observer, which a drive base drives while this servo's
    // own control is off (observer.c).
    srv->observer.driven = pbio_parent_exists(&srv->parent) && !pbio_control_is_active(&srv->control);
    pbio_observer_update(&srv->observer, time_now, &state.position, applied_actuation, voltage);

    srv->observer.profile = false;

    // A slip the model took up while this servo's control was off, the motor
    // coasting under a hand or driven by a drive base, is not read at the
    // reference of a command that starts after it.
    if (!pbio_control_is_active(&srv->control)) {
        srv->observer.slipping = 0;
    }

    return PBIO_SUCCESS;
}

/**
 * Updates the servo state and controller.
 *
 * This gets called once on every control loop.
 */
void pbio_servo_update_all(void) {
    pbio_error_t err;

    // Go through all motors.
    for (uint8_t i = 0; i < PBIO_CONFIG_SERVO_NUM_DEV; i++) {
        pbio_servo_t *srv = &servos[i];

        // Run update loop only if registered.
        if (srv->run_update_loop) {
            err = pbio_servo_update(srv);
            if (err != PBIO_SUCCESS) {
                // If the update failed, don't update it anymore.
                pbio_servo_update_loop_set_state(srv, false);

                // Coast the motor, letting errors pass.
                pbio_dcmotor_coast(srv->dcmotor);

                // Stop the control state.
                pbio_control_reset(&srv->control);

                // Stop higher level controls, such as drive bases.
                pbio_parent_stop(&srv->parent, false);
            }
        }
    }
}

// This function is attached to a dcmotor object, so it is able to
// stop the servo if the dcmotor needs to execute a new command.
static pbio_error_t pbio_servo_stop_from_dcmotor(void *servo, bool clear_parent) {

    // Specify pointer type.
    pbio_servo_t *srv = servo;

    // If the dcmotor is being released, this servo can no longer use it, so
    // stop the update loop. It is enabled again by pbio_servo_setup.
    if (clear_parent) {
        pbio_servo_update_loop_set_state(srv, false);
    }

    // This external stop is triggered by a lower level peripheral,
    // i.e. the dc motor. So it has already has been stopped or changed state
    // electrically. All we have to do here is stop the control loop,
    // so it won't override the dcmotor to do something else.
    if (pbio_control_is_active(&srv->control)) {
        pbio_control_reset(&srv->control);

        // If we're not clearing the parent, we are done here. We don't want
        // to keep calling the drive base stop over and over.
        if (!clear_parent) {
            return PBIO_SUCCESS;
        }
    }

    // If servo control wasn't active, it's still possible that a higher
    // level abstraction is using this device. So call its stop as well.
    return pbio_parent_stop(&srv->parent, clear_parent);
}

#define DEG_TO_MDEG(deg) ((deg) * 1000)

/**
 * Loads all parameters of a servo to make it ready for use.
 *
 * @param [in]    srv                The servo instance.
 * @param [in]    type               The type of motor.
 * @param [in]    gear_ratio         Ratio that converts control units (mdeg) to user-defined output units (e.g. deg).
 * @param [in]    precision_profile  Position tolerance around target in degrees. Set to 0 to load default profile for this motor.
 * @return                           Error code.
 */
static pbio_error_t pbio_servo_initialize_settings(pbio_servo_t *srv, lego_device_type_id_t type, int32_t gear_ratio, int32_t precision_profile) {

    // Gear ratio must be strictly positive.
    if (gear_ratio < 1) {
        return PBIO_ERROR_INVALID_ARG;
    }

    // Get the minimal set of defaults for this servo type.
    const pbio_servo_settings_reduced_t *settings_reduced = pbio_servo_get_reduced_settings(type);
    if (!settings_reduced) {
        return PBIO_ERROR_NOT_SUPPORTED;
    }

    // If precision not given (if 0), use default value for this motor.
    if (precision_profile == 0) {
        precision_profile = settings_reduced->precision_profile;
    }

    // The tighter the tolerances, the higher the feedback values. This enforces
    // an upper limit on the feedback gains.
    if (precision_profile < 5) {
        return PBIO_ERROR_INVALID_ARG;
    }

    // Save reference to motor model.
    srv->observer.model = settings_reduced->model;

    // Initialize maximum torque as the stall torque for maximum voltage.
    // In practice, the nominal voltage is a bit lower than the 9V values.
    // REVISIT: Select nominal voltage based on battery type instead of 7500.
    int32_t max_voltage = pbio_servo_get_max_voltage(type);
    int32_t nominal_voltage = pbio_int_math_min(max_voltage, 7500);
    int32_t nominal_torque = pbio_observer_voltage_to_torque(srv->observer.model, nominal_voltage);

    // Set all control settings.
    srv->control.settings = (pbio_control_settings_t) {
        // For a servo, counts per output unit is counts per degree at the gear train output
        .ctl_steps_per_app_step = gear_ratio,
        .stall_speed_limit = DEG_TO_MDEG(20),
        .stall_time = pbio_control_time_ms_to_ticks(200),
        .speed_max = DEG_TO_MDEG(settings_reduced->rated_max_speed),
        // The default speed is not used for servos currently (an explicit speed
        // is given for all run commands), so we initialize it to the maximum.
        .speed_default = DEG_TO_MDEG(settings_reduced->rated_max_speed),
        .speed_tolerance = DEG_TO_MDEG(50),
        .position_tolerance = DEG_TO_MDEG(precision_profile),
        .acceleration = DEG_TO_MDEG(2000),
        .deceleration = DEG_TO_MDEG(2000),
        .actuation_max = pbio_observer_voltage_to_torque(srv->observer.model, max_voltage),
        .actuation_max_temporary = pbio_observer_voltage_to_torque(srv->observer.model, max_voltage),
        // The nominal voltage is an indication for the nominal torque limit. To
        // ensure proportional control can always get the motor to within the
        // configured tolerance, we select pid_kp such that proportional feedback
        // just exceeds the nominal torque at the tolerance boundary.
        .pid_kp = nominal_torque / precision_profile,
        // Initialize ki such that integral control saturates in about two seconds
        // if the motor were stuck at the position tolerance.
        .pid_ki = nominal_torque / precision_profile / 2,
        // By default, the kd value is the same ratio of kp on all motors to
        // get a comparable step response. This value is not reduced along with
        // the user given precision profile like kp, so we use the default
        // value from the reduced settings.
        .pid_kd = nominal_torque / settings_reduced->precision_profile / 8,
        .pid_kp_low_pct = 50,
        .pid_kp_low_error_threshold = DEG_TO_MDEG(5),
        .pid_kp_low_speed_threshold = DEG_TO_MDEG(settings_reduced->pid_kp_low_speed_threshold),
        .integral_deadzone = DEG_TO_MDEG(8),
        .integral_change_max = DEG_TO_MDEG(15),
        .smart_passive_hold_time = pbio_control_time_ms_to_ticks(100),
    };

    // Initialize all observer settings.
    srv->observer.settings = (pbio_observer_settings_t) {
        .stall_speed_limit = srv->control.settings.stall_speed_limit,
        .stall_time = srv->control.settings.stall_time,
        .feedback_voltage_negligible = pbio_observer_torque_to_voltage(srv->observer.model, srv->observer.model->torque_friction) * 5 / 2,
        .feedback_voltage_stall_ratio = 75,
        .feedback_gain_low = settings_reduced->feedback_gain_low,
        .feedback_gain_high = settings_reduced->feedback_gain_low * 7,
        .feedback_gain_threshold = DEG_TO_MDEG(20),
        .coulomb_friction_speed_cutoff = 500,
    };

    pbio_servo_override_settings(&srv->control.settings, type);

    return PBIO_SUCCESS;
}

/**
 * Sets up the servo instance to be used in an application.
 *
 * @param [in]  srv               The servo instance.
 * @param [in]  type              The type of motor.
 * @param [in]  direction         The direction of positive rotation.
 * @param [in]  gear_ratio        The ratio between motor rotation (millidegrees) and the gear train output (degrees).
 * @param [in]  reset_angle       If true, reset the current angle to the current absolute position if supported or 0.
 * @param [in]  precision_profile Position tolerance around target in degrees. Set to 0 to load default profile for this motor.
 * @return                        Error code.
 */
pbio_error_t pbio_servo_setup(pbio_servo_t *srv, lego_device_type_id_t type, pbio_direction_t direction, int32_t gear_ratio, bool reset_angle, int32_t precision_profile) {
    pbio_error_t err;

    // Unregister this servo from control loop updates.
    pbio_servo_update_loop_set_state(srv, false);

    // Configure tacho.
    err = pbio_tacho_setup(&srv->tacho, direction, reset_angle);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Coast and configure dcmotors, and stop its parents, if any.
    err = pbio_dcmotor_setup(srv->dcmotor, type, direction);
    if (err != PBIO_SUCCESS) {
        return err;
    }
    // This servo will be the parent of this dcmotor
    pbio_parent_set(&srv->dcmotor->parent, srv, pbio_servo_stop_from_dcmotor);

    // Reset state
    pbio_control_reset(&srv->control);

    // Load default settings for this device type.
    err = pbio_servo_initialize_settings(srv, type, gear_ratio, precision_profile);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Get current angle.
    pbio_angle_t angle;
    err = pbio_tacho_get_angle(&srv->tacho, &angle);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Reset observer to current angle.
    pbio_observer_reset(&srv->observer, &angle);

    // Now that all checks have succeeded, we know that this motor is ready.
    // So we register this servo from control loop updates.
    pbio_servo_update_loop_set_state(srv, true);

    return PBIO_SUCCESS;
}

/**
 * Resets the servo angle to a given value.
 *
 * @param [in]  srv          The servo instance.
 * @param [in]  reset_angle  Angle that servo should now report in degrees.
 * @param [in]  reset_to_abs If true, ignores reset_angle and resets to absolute angle marked on shaft instead.
 * @return                   Error code.
 */
pbio_error_t pbio_servo_reset_angle(pbio_servo_t *srv, int32_t reset_angle, bool reset_to_abs) {

    // If we were busy moving or holding position, that means the reset was
    // called while a controller was running in the background. To avoid
    // confusion as to where the motor must go after the reset, we'll make it
    // stop and apply the configured stop mode right away.
    bool apply_stop = pbio_control_is_active(&srv->control);
    pbio_control_on_completion_t on_completion = srv->control.on_completion;

    // Get the current state so we can restore it after resetting if needed.
    pbio_dcmotor_actuation_t actuation;
    int32_t voltage;
    pbio_dcmotor_get_state(srv->dcmotor, &actuation, &voltage);

    // Stop servo and parents, if any.
    pbio_error_t err = pbio_servo_stop(srv, PBIO_CONTROL_ON_COMPLETION_COAST);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Reset control state, including persistent on completion type.
    pbio_control_reset(&srv->control);

    // Get new angle in state units.
    pbio_angle_t new_angle;
    pbio_control_settings_app_to_ctl_long(&srv->control.settings, reset_angle, &new_angle);

    // Reset the tacho to the new angle. If reset_to_abs is true, the
    // new_angle will be an output, representing the angle it was set to.
    // This lets us use it again to reset the observer below.
    err = pbio_tacho_reset_angle(&srv->tacho, &new_angle, reset_to_abs);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Reset observer to new angle.
    pbio_observer_reset(&srv->observer, &new_angle);

    // Apply user selected completion mode on stop if control was active during reset.
    if (apply_stop) {
        return pbio_servo_stop(srv, on_completion);
    }

    // Otherwise, restore brake or passive voltage.
    if (actuation == PBIO_DCMOTOR_ACTUATION_VOLTAGE) {
        return pbio_dcmotor_set_voltage(srv->dcmotor, voltage);
    }

    // Otherwise, we were coasting, so keep doing that.
    return PBIO_SUCCESS;
}

/**
 * Gets the servo state in units of control. This means millidegrees at the
 * motor output shaft, before any external gearing.
 *
 * @param [in]  srv         The servo instance.
 * @param [out] state       The system state object in units of control.
 * @return                  Error code.
 */
pbio_error_t pbio_servo_get_state_control(pbio_servo_t *srv, pbio_control_state_t *state) {

    pbio_error_t err;

    // Read physical angle.
    err = pbio_tacho_get_angle(&srv->tacho, &state->position);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Get estimated state
    pbio_observer_get_estimated_state(&srv->observer, &state->speed, &state->position_estimate, &state->speed_estimate);

    return PBIO_SUCCESS;
}

/**
 * Gets the servo state in units of degrees at the output.
 *
 * @param [in]  srv         The servo instance.
 * @param [out] angle       Angle in degrees.
 * @param [out] speed       Angular velocity in degrees per second.
 * @return                  Error code.
 */
pbio_error_t pbio_servo_get_state_user(pbio_servo_t *srv, int32_t *angle, int32_t *speed) {

    // Don't allow user command if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        return PBIO_ERROR_NO_DEV;
    }

    // Get servo state.
    pbio_control_state_t state;
    pbio_error_t err = pbio_servo_get_state_control(srv, &state);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Scale by gear ratio to whole degrees.
    *angle = pbio_control_settings_ctl_to_app_long(&srv->control.settings, &state.position);
    *speed = pbio_control_settings_ctl_to_app(&srv->control.settings, state.speed);
    return PBIO_SUCCESS;
}

/**
 * Gets the servo speed in units of degrees per second at the output, with
 * a given window size to control how smooth the speed differentiation is.
 *
 * @param [in]  srv         The servo instance.
 * @param [in]  window      Window size in milliseconds.
 * @param [out] speed       Calculated speed in degrees per second.
 * @return                  Error code.
 */
pbio_error_t pbio_servo_get_speed_user(pbio_servo_t *srv, uint32_t window, int32_t *speed) {
    pbio_error_t err = pbio_differentiator_get_speed(&srv->observer.differentiator, window, speed);
    if (err != PBIO_SUCCESS) {
        return err;
    }
    *speed = pbio_control_settings_ctl_to_app(&srv->control.settings, *speed);
    return PBIO_SUCCESS;
}

/**
 * Actuates the servo with a given control type and payload.
 *
 * This is an internal function used after servo or drive base control updates
 * and should not be called directly from external code.
 *
 * @param [in]  srv             The servo instance.
 * @param [in]  actuation_type  The type of actuation to apply.
 * @param [in]  payload         The control payload, such as the amount of torque.
 * @return                      Error code.
 */
pbio_error_t pbio_servo_actuate(pbio_servo_t *srv, pbio_dcmotor_actuation_t actuation_type, int32_t payload) {

    // Apply the calculated actuation, by type.
    switch (actuation_type) {
        case PBIO_DCMOTOR_ACTUATION_COAST:
            return pbio_dcmotor_coast(srv->dcmotor);
        case PBIO_DCMOTOR_ACTUATION_BRAKE:
            return pbio_dcmotor_set_voltage(srv->dcmotor, 0);
        case PBIO_DCMOTOR_ACTUATION_VOLTAGE:
            return pbio_dcmotor_set_voltage(srv->dcmotor, payload);
        case PBIO_DCMOTOR_ACTUATION_TORQUE:
            return pbio_dcmotor_set_voltage(srv->dcmotor, pbio_observer_torque_to_voltage(srv->observer.model, payload));
        default:
            return PBIO_ERROR_INVALID_ARG;
    }
}

/**
 * Stops ongoing controlled motion to coast, brake, or hold the servo.
 *
 * @param [in]  srv           The servo instance.
 * @param [in]  on_completion Coast, brake, or hold after stopping the controller.
 * @return                    Error code.
 */
pbio_error_t pbio_servo_stop(pbio_servo_t *srv, pbio_control_on_completion_t on_completion) {

    // Don't allow new user command if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        return PBIO_ERROR_NO_DEV;
    }

    // Stop parent object that uses this motor, if any.
    pbio_error_t err = pbio_parent_stop(&srv->parent, false);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Handle HOLD case. Also enforce hold if the stop type was CONTINUE since
    // this function needs to make it stop in all cases.
    if (on_completion == PBIO_CONTROL_ON_COMPLETION_HOLD ||
        on_completion == PBIO_CONTROL_ON_COMPLETION_CONTINUE) {

        // Get current physical and estimated state.
        pbio_control_state_t state;
        err = pbio_servo_get_state_control(srv, &state);
        if (err != PBIO_SUCCESS) {
            return err;
        }

        // To hold, we first have to figure out which angle to hold.
        const pbio_angle_t *hold_target;
        pbio_trajectory_reference_t ref;
        if (pbio_control_is_active(&srv->control)) {
            // If control is active, hold at current target, so get it.
            uint32_t time = pbio_control_get_time_ticks();
            pbio_control_get_reference(&srv->control, time, &state, &ref);
            hold_target = &ref.position;
        } else {
            // If no control is ongoing, just hold measured state.
            hold_target = &state.position;
        }
        // Track the hold angle.
        return pbio_servo_track_target(srv, pbio_control_settings_ctl_to_app_long(&srv->control.settings, hold_target));
    }

    // All other stop modes are passive, so stop control and actuate accordingly.
    pbio_control_stop(&srv->control);
    return pbio_servo_actuate(srv, pbio_control_passive_completion_to_actuation_type(on_completion), 0);
}

// One step of encoder flicker over the speed window reads as 4 deg/s.
// A shaft still turning after a brief coast can give the same reading.
static bool pbio_servo_idle(pbio_servo_t *srv, const pbio_control_state_t *state) {
    pbio_observer_t *obs = &srv->observer;
    const int32_t window = PBIO_CONFIG_DIFFERENTIATOR_WINDOW_SIZE * PBIO_CONFIG_CONTROL_LOOP_TIME_MS;
    int32_t flicker = obs->model->angle_flicker;
    if (srv->dcmotor->voltage_now || pbio_int_math_abs(state->speed) > flicker * 1000 / window ||
        pbio_int_math_abs(pbio_angle_diff_mdeg(&state->position, &obs->differentiator.prev_angle)) > flicker) {
        return false;
    }

    // After a full window without power the previous run can still
    // be in the longer history. Trust the observer if it agrees.
    bool unpowered = obs->idle_samples >= PBIO_CONFIG_DIFFERENTIATOR_WINDOW_SIZE;
    bool still = obs->stuck && !state->speed_estimate;
    if (!unpowered && !still) {
        return false;
    }
    if (unpowered && still) {
        return true;
    }

    // Otherwise check for sustained travel. At rest the readings at
    // the two ends can flicker on opposite sides of the shaft angle.
    const int32_t history = (PBIO_CONFIG_DIFFERENTIATOR_BUFFER_SIZE - 1) * PBIO_CONFIG_CONTROL_LOOP_TIME_MS;
    int32_t speed_long;
    return pbio_differentiator_get_speed(&obs->differentiator, history, &speed_long) == PBIO_SUCCESS &&
        pbio_int_math_abs(speed_long) <= 2 * flicker * 1000 / history;
}

/**
 * Runs the servo at a given speed and stops after a given duration or runs forever.
 *
 * @param [in]  srv            The servo instance.
 * @param [in]  speed          Angular velocity in degrees per second.
 * @param [in]  duration       Duration (ms) from start to becoming stationary again.
 * @param [in]  on_completion  What to do when the duration completes.
 * @return                     Error code.
 */
static pbio_error_t pbio_servo_run_time_common(pbio_servo_t *srv, int32_t speed, uint32_t duration, pbio_control_on_completion_t on_completion) {

    // Don't allow new user command if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        return PBIO_ERROR_NO_DEV;
    }

    // Stop parent object that uses this motor, if any.
    pbio_error_t err = pbio_parent_stop(&srv->parent, false);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Get current time
    uint32_t time_now = pbio_control_get_time_ticks();

    // Read the physical and estimated state
    pbio_control_state_t state;
    err = pbio_servo_get_state_control(srv, &state);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // At 200 deg/s^2 a spurious -4 deg/s starts a forward run
    // with 20 ms in reverse. Active plans use their reference.
    if (!pbio_control_is_active(&srv->control) && state.speed && pbio_servo_idle(srv, &state)) {
        state.speed = 0;
        // When even the whole acceleration ramp (v²/2a) fits
        // within one encoder step, avoid anchoring the cruise to
        // the same flicker that gave the false speed. Leave live
        // feedback and the observer's state unchanged.
        int32_t v = pbio_control_settings_app_to_ctl(&srv->control.settings, speed);
        int32_t flicker = srv->observer.model->angle_flicker;
        if ((int64_t)v * v <= 2LL * flicker * srv->control.settings.acceleration &&
            srv->observer.stuck && !state.speed_estimate &&
            pbio_int_math_abs(pbio_angle_diff_mdeg(&state.position, &state.position_estimate)) <= flicker) {
            state.position = state.position_estimate;
        }
    }

    // Start a timed maneuver.
    return pbio_control_start_timed_control(&srv->control, time_now, &state, duration, speed, on_completion);
}

/**
 * Starts running the servo at a given speed.
 *
 * @param [in]  srv             The servo instance.
 * @param [in]  speed           Angular velocity in degrees per second.
 * @return                      Error code.
 */
pbio_error_t pbio_servo_run_forever(pbio_servo_t *srv, int32_t speed) {
    // Start a timed maneuver and restart it when it is done, thus running forever.
    return pbio_servo_run_time_common(srv, speed, PBIO_TRAJECTORY_DURATION_FOREVER_MS, PBIO_CONTROL_ON_COMPLETION_CONTINUE);
}

/**
 * Runs the servo at a given speed and stops after a given duration.
 *
 * @param [in]  srv            The servo instance.
 * @param [in]  speed          Angular velocity in degrees per second.
 * @param [in]  duration       Duration (ms) from start to becoming stationary again.
 * @param [in]  on_completion  What to do when the duration completes.
 * @return                     Error code.
 */
pbio_error_t pbio_servo_run_time(pbio_servo_t *srv, int32_t speed, uint32_t duration, pbio_control_on_completion_t on_completion) {
    // Start a timed maneuver, duration specified by user.
    return pbio_servo_run_time_common(srv, speed, duration, on_completion);
}

/**
 * Runs the servo at a given speed until it stalls, then stops there.
 *
 * @param [in]  srv                 The servo instance.
 * @param [in]  speed               Angular velocity in degrees per second.
 * @param [in]  torque_limit        Maximum torque to use.
 * @param [in]  on_completion       What to do once stalled.
 * @return                          Error code.
 */
pbio_error_t pbio_servo_run_until_stalled(pbio_servo_t *srv, int32_t speed, int32_t torque_limit, pbio_control_on_completion_t on_completion) {

    if (on_completion == PBIO_CONTROL_ON_COMPLETION_CONTINUE) {
        // Can't continue after stall.
        return PBIO_ERROR_INVALID_ARG;
    }

    // Start an infinite maneuver.
    pbio_error_t err = pbio_servo_run_forever(srv, speed);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Infinite maneuvers continue on completion, but here we want to set the
    // user specified on_completion behavior.
    srv->control.on_completion = on_completion;

    // We add the objective of stopping on stall.
    srv->control.type |= PBIO_CONTROL_TYPE_FLAG_OBJECTIVE_IS_STALL;

    // Set the temporary torque limit used during this maneuver.
    srv->control.settings.actuation_max_temporary = torque_limit;

    return PBIO_SUCCESS;
}

/**
 * Runs the servo at a given speed to a given target angle and stops there.
 *
 * The speed sign is ignored. It always goes in the direction needed to
 * read the @p target angle.
 *
 * @param [in]  srv            The control instance.
 * @param [in]  speed          Top angular velocity in degrees per second. If zero, servo is stopped.
 * @param [in]  target         Angle to run to.
 * @param [in]  on_completion  What to do after becoming stationary at the target angle.
 * @return                     Error code.
 */
pbio_error_t pbio_servo_run_target(pbio_servo_t *srv, int32_t speed, int32_t target, pbio_control_on_completion_t on_completion) {

    // Don't allow new user command if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        return PBIO_ERROR_NO_DEV;
    }

    // Stop parent object that uses this motor, if any.
    pbio_error_t err = pbio_parent_stop(&srv->parent, false);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Get current time
    uint32_t time_now = pbio_control_get_time_ticks();

    // Read the physical and estimated state
    pbio_control_state_t state;
    err = pbio_servo_get_state_control(srv, &state);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // If the speed is zero, we can't do anything meaningful, but most users
    // find it confusing if we return an error. To make sure it won't block
    // forever, we run by a relative angle to zero, which is immediately done.
    if (speed == 0) {
        return pbio_servo_run_angle(srv, speed, 0, on_completion);
    }


    return pbio_control_start_position_control(&srv->control, time_now, &state, target, speed, on_completion);
}

/**
 * Runs the servo at a given speed by a given angle and stops there.
 *
 * The following convention is used for speed and angle signs:
 *
 *    Speed (+) with angle (+) gives forward (+)
 *    Speed (+) with angle (-) gives backward (-)
 *    Speed (-) with angle (+) gives backward (-)
 *    Speed (-) with angle (-) gives forward (+)
 *
 * @param [in]  srv            The control instance.
 * @param [in]  speed          Top angular velocity in degrees per second. If zero, servo is stopped.
 * @param [in]  angle          Angle to run by.
 * @param [in]  on_completion  What to do after becoming stationary at the final angle.
 * @return                     Error code.
 */
pbio_error_t pbio_servo_run_angle(pbio_servo_t *srv, int32_t speed, int32_t angle, pbio_control_on_completion_t on_completion) {

    // Don't allow new user command if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        return PBIO_ERROR_NO_DEV;
    }

    // Stop parent object that uses this motor, if any.
    pbio_error_t err = pbio_parent_stop(&srv->parent, false);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Get current time.
    uint32_t time_now = pbio_control_get_time_ticks();

    // Read the physical and estimated state.
    pbio_control_state_t state;
    err = pbio_servo_get_state_control(srv, &state);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // If the speed is zero, we can't do anything meaningful, but most users
    // find it confusing if we return an error. To make sure it won't block
    // forever, we set the angle to zero instead, so we're "done" right away.
    if (speed == 0) {
        angle = 0;
    }

    // Start the relative angle control
    return pbio_control_start_position_control_relative(&srv->control, time_now, &state, angle, speed, on_completion, true);
}

/**
 * Steers the servo to the given target and holds it there.
 *
 * This is similar to pbio_servo_run_target when using hold on completion,
 * but it skips the smooth speed curve and immediately sets the reference
 * angle to the new target.
 *
 * @param [in]  srv            The control instance.
 * @param [in]  target         Angle to run to and keep tracking.
 * @return                     Error code.
 */
pbio_error_t pbio_servo_track_target(pbio_servo_t *srv, int32_t target) {

    // Don't allow new user command if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        return PBIO_ERROR_NO_DEV;
    }

    // Stop parent object that uses this motor, if any.
    pbio_error_t err = pbio_parent_stop(&srv->parent, false);
    if (err != PBIO_SUCCESS) {
        return err;
    }

    // Start hold command.
    return pbio_control_start_position_control_hold(&srv->control, pbio_control_get_time_ticks(), target);
}

/**
 * Checks whether servo is stalled. If the servo is actively controlled,
 * it is stalled when the controller cannot maintain the target speed or
 * position while using maximum allowed torque. If control is not active,
 * it uses the observer to estimate whether it is stalled.
 *
 * @param [in]  srv             The servo instance.
 * @param [out] stalled         True if servo is stalled, false if not.
 * @param [out] stall_duration  For how long it has been stalled (ms).
 * @return                      Error code.
 */
pbio_error_t pbio_servo_is_stalled(pbio_servo_t *srv, bool *stalled, uint32_t *stall_duration) {

    // Don't allow access if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        *stalled = false;
        *stall_duration = 0;
        return PBIO_ERROR_NO_DEV;
    }

    // If control is active, this provides the most accurate stall detection.
    if (pbio_control_is_active(&srv->control)) {
        *stalled = pbio_control_is_stalled(&srv->control, stall_duration);
        *stall_duration = pbio_control_time_ticks_to_ms(*stall_duration);
        return PBIO_SUCCESS;
    }

    // If we're coasting, we're not stalled.
    pbio_dcmotor_actuation_t actuation;
    int32_t voltage;
    pbio_dcmotor_get_state(srv->dcmotor, &actuation, &voltage);
    if (actuation == PBIO_DCMOTOR_ACTUATION_COAST) {
        *stall_duration = 0;
        *stalled = false;
        return PBIO_SUCCESS;
    }

    // If we're here, the user has set their own voltage or duty cycle value.
    // In this case, the best we can do is ask the observer if we're stuck.
    *stalled = pbio_observer_is_stalled(&srv->observer, pbio_control_get_time_ticks(), stall_duration);
    *stall_duration = pbio_control_time_ticks_to_ms(*stall_duration);

    return PBIO_SUCCESS;
}

/**
 * Gets estimated external load experienced by the servo.
 *
 * @param [in]  srv     The servo instance.
 * @param [out] load    Estimated load (mNm).
 * @return              Error code.
 */
pbio_error_t pbio_servo_get_load(pbio_servo_t *srv, int32_t *load) {

    // Don't allow access if update loop not registered.
    if (!pbio_servo_update_loop_is_running(srv)) {
        *load = 0;
        return PBIO_ERROR_NO_DEV;
    }

    // Get passive actuation type.
    pbio_dcmotor_actuation_t applied_actuation;
    int32_t voltage;
    pbio_dcmotor_get_state(srv->dcmotor, &applied_actuation, &voltage);

    // Get best estimate based on control and physyical state.
    if (applied_actuation == PBIO_DCMOTOR_ACTUATION_COAST) {
        // Can't estimate load on coast.
        *load = 0;
    } else if (pbio_control_is_active(&srv->control)) {
        // The experienced load is the opposite sign of what the PID is
        // trying to overcome.
        *load = -srv->control.pid_average;
    } else {
        // Read the angle.
        pbio_angle_t angle;
        pbio_error_t err = pbio_tacho_get_angle(&srv->tacho, &angle);
        if (err != PBIO_SUCCESS) {
            return err;
        }
        // Use observer error as a measure of torque.
        int32_t feedback_voltage = pbio_observer_get_feedback_voltage(&srv->observer, &angle);
        *load = pbio_observer_voltage_to_torque(srv->observer.model, feedback_voltage);
    }

    // Convert to user torque units (mNm).
    *load = pbio_control_settings_actuation_ctl_to_app(*load);

    return PBIO_SUCCESS;
}

#endif // PBIO_CONFIG_SERVO
