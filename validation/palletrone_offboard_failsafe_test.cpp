// SPDX-License-Identifier: BSD-3-Clause
// Host parameter adapter follows the existing failsafe/emscripten.cpp harness.
// Compile the production failsafe implementation and action framework directly.
#define PARAM_IMPLEMENTATION
#include <parameters/param.h>
#include <modules/commander/failsafe/failsafe.h>
#include <uORB/topics/vehicle_status.h>
#include <gtest/gtest.h>
#include <cstring>
#include <map>

static int32_t loss_action = 0;
static std::map<param_t, param_value_u> parameter_values;

int param_get(param_t param, void *value)
{
	if (param == static_cast<param_t>(px4::params::COM_OBL_RC_ACT)) {
		std::memcpy(value, &loss_action, sizeof(loss_action));
	} else if (parameter_values.count(param)) {
		std::memcpy(value, &parameter_values[param], sizeof(param_value_u));
	} else {
		std::memcpy(value, &px4::parameters[param].val, sizeof(px4::parameters[param].val));
	}
	return 0;
}
void param_set_used(param_t) {}
param_type_t param_type(param_t param) { return px4::parameters_type[param]; }
const char *param_name(param_t param) { return px4::parameters[param].name; }
void param_control_autosave(bool) {}
int param_set(param_t param, const void *value)
{
	std::memcpy(&parameter_values[param], value, sizeof(param_value_u));
	return 0;
}

TEST(OffboardFailsafe, RecoveryRequiresExplicitModeRequestForEachLossAction)
{
	using Action = FailsafeBase::Action;
	const Action actions[] = {Action::FallbackPosCtrl, Action::FallbackAltCtrl, Action::FallbackStab,
				  Action::RTL, Action::Land, Action::Hold};
	for (int action = 0; action < 6; ++action) {
		loss_action = action;
		Failsafe failsafe(nullptr);
		FailsafeBase::State state{};
		state.armed = true;
		state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
		failsafe_flags_s flags{};
		flags.mode_req_offboard_signal = 1u << vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
		failsafe.update(10000000, state, true, false, flags);
		EXPECT_EQ(failsafe.selectedAction(), Action::None);
		flags.offboard_control_signal_lost = true;
		failsafe.update(12000000, state, false, false, flags);
		EXPECT_EQ(failsafe.selectedAction(), actions[action]);
		flags.offboard_control_signal_lost = false;
		failsafe.update(13000000, state, false, false, flags);
		EXPECT_EQ(failsafe.selectedAction(), actions[action]); // heartbeat alone cannot undo fallback
		failsafe.update(14000000, state, true, false, flags);
		EXPECT_EQ(failsafe.selectedAction(), Action::None); // explicit operator mode request
	}
}

TEST(OffboardFailsafe, ModeRequestDoesNotBypassAnActiveHeartbeatLoss)
{
	for (int action = 0; action < 6; ++action) {
		loss_action = action;
		Failsafe failsafe(nullptr);
		FailsafeBase::State state{};
		state.armed = true;
		state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
		failsafe_flags_s flags{};
		flags.mode_req_offboard_signal = 1u << vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
		flags.offboard_control_signal_lost = true;
		failsafe.update(10000000, state, false, false, flags);
		failsafe.update(12000000, state, true, false, flags);
		EXPECT_NE(failsafe.selectedAction(), FailsafeBase::Action::None);
	}
}

TEST(OffboardFailsafe, LandRequestAndDisarmClearRecoveryLatch)
{
	loss_action = 0;
	Failsafe failsafe(nullptr);
	FailsafeBase::State state{};
	state.armed = true;
	state.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	failsafe_flags_s flags{};
	flags.mode_req_offboard_signal = 1u << vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	failsafe.update(10000000, state, true, false, flags);
	flags.offboard_control_signal_lost = true;
	failsafe.update(12000000, state, false, false, flags);
	state.user_intended_mode = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
	failsafe.update(13000000, state, true, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
	state.armed = false;
	flags.offboard_control_signal_lost = false;
	failsafe.update(15000000, state, false, false, flags);
	EXPECT_EQ(failsafe.selectedAction(), FailsafeBase::Action::None);
}
