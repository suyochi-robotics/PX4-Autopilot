#include "foldableArmCheck.hpp"

namespace
{

// Arduino is expected to produce approximately 50 Hz PWM.
static constexpr uint32_t PWM_PERIOD_MIN_US = 15000;
static constexpr uint32_t PWM_PERIOD_MAX_US = 25000;

// Accept only normal RC-style PWM values.
static constexpr uint32_t PWM_WIDTH_MIN_US = 750;
static constexpr uint32_t PWM_WIDTH_MAX_US = 2250;

// Individual arm-state encoding used on the single PWM input wire.
// Masks 0..14 use 800 us + mask * 40 us. Mask 15 (all deployed) uses
// the configurable safe pulse width, 1500 us by default, for backwards
// compatibility with the original aggregate-safe Arduino firmware.
static constexpr int32_t ARM_CODE_BASE_US = 800;
static constexpr int32_t ARM_CODE_STEP_US = 40;
static constexpr uint8_t LAST_UNSAFE_ARM_MASK = 14;
static constexpr uint8_t ALL_ARMS_DEPLOYED_MASK = foldable_arm_status_s::ALL_ARMS;

}

FoldableArmCheck::InputEvaluation FoldableArmCheck::evaluateInput()
{
	InputEvaluation evaluation{};
	pwm_input_s pwm_input{};

	if (!_pwm_input_sub.copy(&pwm_input) || pwm_input.timestamp == 0) {
		return evaluation;
	}

	evaluation.source_timestamp = pwm_input.timestamp;

	const float timeout_seconds = _param_com_arm_fold_t.get();

	if (timeout_seconds <= 0.f) {
		evaluation.state = InputState::Invalid;
		return evaluation;
	}

	const hrt_abstime timeout_us =
		static_cast<hrt_abstime>(timeout_seconds * 1_s);

	if (hrt_elapsed_time(&pwm_input.timestamp) > timeout_us) {
		evaluation.state = InputState::Stale;
		return evaluation;
	}

	if (pwm_input.period < PWM_PERIOD_MIN_US
	    || pwm_input.period > PWM_PERIOD_MAX_US) {
		evaluation.state = InputState::Invalid;
		return evaluation;
	}

	if (pwm_input.pulse_width < PWM_WIDTH_MIN_US
	    || pwm_input.pulse_width > PWM_WIDTH_MAX_US
	    || pwm_input.pulse_width >= pwm_input.period) {
		evaluation.state = InputState::Invalid;
		return evaluation;
	}

	const int32_t safe_pulse_width = _param_com_arm_fold_pw.get();
	const int32_t pulse_tolerance = _param_com_arm_fold_tol.get();

	if (safe_pulse_width <= 0 || pulse_tolerance < 0
	    || pulse_tolerance >= ARM_CODE_STEP_US / 2) {
		evaluation.state = InputState::Invalid;
		return evaluation;
	}

	for (uint8_t arm_mask = 0; arm_mask <= LAST_UNSAFE_ARM_MASK; ++arm_mask) {
		const int32_t encoded_pulse_width = ARM_CODE_BASE_US + arm_mask * ARM_CODE_STEP_US;
		const int32_t code_separation =
			(safe_pulse_width >= encoded_pulse_width)
			? safe_pulse_width - encoded_pulse_width
			: encoded_pulse_width - safe_pulse_width;

		if (code_separation <= 2 * pulse_tolerance) {
			evaluation.state = InputState::Invalid;
			return evaluation;
		}
	}

	const int32_t measured_pulse_width =
		static_cast<int32_t>(pwm_input.pulse_width);

	const int32_t safe_pulse_difference =
		(measured_pulse_width >= safe_pulse_width)
		? measured_pulse_width - safe_pulse_width
		: safe_pulse_width - measured_pulse_width;

	if (safe_pulse_difference <= pulse_tolerance) {
		evaluation.state = InputState::Safe;
		evaluation.deployed_mask = ALL_ARMS_DEPLOYED_MASK;
		return evaluation;
	}

	for (uint8_t arm_mask = 0; arm_mask <= LAST_UNSAFE_ARM_MASK; ++arm_mask) {
		const int32_t encoded_pulse_width = ARM_CODE_BASE_US + arm_mask * ARM_CODE_STEP_US;
		const int32_t code_difference =
			(measured_pulse_width >= encoded_pulse_width)
			? measured_pulse_width - encoded_pulse_width
			: encoded_pulse_width - measured_pulse_width;

		if (code_difference <= pulse_tolerance) {
			evaluation.state = InputState::Unsafe;
			evaluation.deployed_mask = arm_mask;
			return evaluation;
		}
	}

	evaluation.state = InputState::Invalid;
	return evaluation;
}

void FoldableArmCheck::publishStatus(const InputEvaluation &evaluation)
{
	foldable_arm_status_s status{};
	status.timestamp = hrt_absolute_time();
	status.source_timestamp = evaluation.source_timestamp;
	status.sequence = _status_sequence++;
	status.deployed_mask = evaluation.deployed_mask;

	switch (evaluation.state) {
	case InputState::NoData:
		status.input_state = foldable_arm_status_s::INPUT_STATE_NO_DATA;
		break;

	case InputState::Stale:
		status.input_state = foldable_arm_status_s::INPUT_STATE_STALE;
		break;

	case InputState::Invalid:
		status.input_state = foldable_arm_status_s::INPUT_STATE_INVALID;
		break;

	case InputState::Unsafe:
	case InputState::Safe:
		status.input_state = foldable_arm_status_s::INPUT_STATE_VALID;
		status.valid_mask = foldable_arm_status_s::ALL_ARMS;
		break;
	}

	_foldable_arm_status_pub.publish(status);
}

void FoldableArmCheck::checkAndReport(
	const Context &context,
	Report &reporter)
{
	if (!_param_com_arm_fold_en.get()) {
		_in_flight_warning_active = false;
		return;
	}

	const InputEvaluation evaluation = evaluateInput();
	publishStatus(evaluation);

	const InputState input_state = evaluation.state;
	const bool input_safe = input_state == InputState::Safe;

	const bool vehicle_armed =
		context.status().arming_state
		== vehicle_status_s::ARMING_STATE_ARMED;

	/*
	 * Never request disarming because an arm sensor changes state in flight.
	 * Generate a transition warning instead.
	 */
	if (vehicle_armed) {
		if (!input_safe && !_in_flight_warning_active) {
			events::send(events::ID("foldable_arm_unsafe_in_flight"), events::Log::Warning,
                	     "Foldable arm safety input became unsafe");
		}

		if (input_safe && _in_flight_warning_active) {
			events::send(events::ID("foldable_arm_safe_in_flight"), events::Log::Info,
	                     "Foldable arm safety input recovered");
		}

		_in_flight_warning_active = !input_safe;
		return;
	}

	_in_flight_warning_active = false;

	switch (input_state) {
case InputState::Safe:
	// This check passes. Other PX4 arming checks still apply.
	break;

case InputState::NoData:
	/* EVENT
	 * @description
	 * The foldable-arm controller has not provided a PWM signal.
	 */
	reporter.armingCheckFailure(NavModes::All, health_component_t::system,
				    events::ID("check_foldable_arm_no_data"),
				    events::Log::Error,
				    "Foldable arm safety signal missing");
	break;

case InputState::Stale:
	/* EVENT
	 * @description
	 * The foldable-arm PWM signal stopped updating.
	 */
	reporter.armingCheckFailure(NavModes::All, health_component_t::system,
				    events::ID("check_foldable_arm_stale"),
				    events::Log::Error,
				    "Foldable arm safety signal stale");
	break;

case InputState::Invalid:
	/* EVENT
	 * @description
	 * The foldable-arm PWM period or pulse width is invalid.
	 */
	reporter.armingCheckFailure(NavModes::All, health_component_t::system,
				    events::ID("check_foldable_arm_invalid"),
				    events::Log::Error,
				    "Foldable arm safety PWM invalid");
	break;

case InputState::Unsafe:
	/* EVENT
	 * @description
	 * One or more foldable arms are not confirmed as fully deployed.
	 */
	reporter.armingCheckFailure(NavModes::All, health_component_t::system,
				    events::ID("check_foldable_arm_unsafe"),
				    events::Log::Error,
				    "Foldable arms not fully deployed");
	break;
        }
}
