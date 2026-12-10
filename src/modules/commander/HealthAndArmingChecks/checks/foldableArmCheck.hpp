#pragma once

#include "../Common.hpp"

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/foldable_arm_status.h>
#include <uORB/topics/pwm_input.h>

class FoldableArmCheck : public HealthAndArmingCheckBase
{
public:
	FoldableArmCheck() = default;
	~FoldableArmCheck() = default;

	void checkAndReport(const Context &context, Report &reporter) override;

private:
	enum class InputState {
		NoData,
		Stale,
		Invalid,
		Unsafe,
		Safe
	};

	struct InputEvaluation {
		InputState state{InputState::NoData};
		uint8_t deployed_mask{0};
		hrt_abstime source_timestamp{0};
	};

	InputEvaluation evaluateInput();
	void publishStatus(const InputEvaluation &evaluation);

	uORB::Subscription _pwm_input_sub{ORB_ID(pwm_input)};
	uORB::Publication<foldable_arm_status_s> _foldable_arm_status_pub{ORB_ID(foldable_arm_status)};

	bool _in_flight_warning_active{false};
	uint32_t _status_sequence{0};

	DEFINE_PARAMETERS_CUSTOM_PARENT(
		HealthAndArmingCheckBase,
		(ParamBool<px4::params::COM_ARM_FOLD_EN>) _param_com_arm_fold_en,
		(ParamFloat<px4::params::COM_ARM_FOLD_T>) _param_com_arm_fold_t,
		(ParamInt<px4::params::COM_ARM_FOLD_PW>) _param_com_arm_fold_pw,
		(ParamInt<px4::params::COM_ARM_FOLD_TOL>) _param_com_arm_fold_tol
	)
};
