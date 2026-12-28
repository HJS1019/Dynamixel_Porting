// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include "palletrone_flight_task_test_support.hpp"
#include <modules/flight_mode_manager/FlightModeManager.hpp>
#include <array>
#include <functional>

namespace
{
std::array<unsigned, 5> reset_calls{}; // xy, vxy, z, vz, heading
unsigned activations{0};
float heading_before_reset{NAN}, heading_after_reset{NAN};
std::function<void()> after_activation;

// Observe handlers without replacing their implementation. In particular,
// yaw limiting and landing target generation remain FlightTaskAuto code.
class ObservedAuto : public FlightTaskAuto
{
public:
	bool activate(const trajectory_setpoint_s &previous) override
	{
		const bool result = FlightTaskAuto::activate(previous);
		++activations;
		if (after_activation) { after_activation(); }
		return result;
	}
	void _ekfResetHandlerPositionXY(const matrix::Vector2f &delta) override
	{
		++reset_calls[0]; FlightTaskAuto::_ekfResetHandlerPositionXY(delta);
	}
	void _ekfResetHandlerVelocityXY(const matrix::Vector2f &delta) override
	{
		++reset_calls[1]; FlightTaskAuto::_ekfResetHandlerVelocityXY(delta);
	}
	void _ekfResetHandlerPositionZ(float delta) override
	{
		++reset_calls[2]; FlightTaskAuto::_ekfResetHandlerPositionZ(delta);
	}
	void _ekfResetHandlerVelocityZ(float delta) override
	{
		++reset_calls[3]; FlightTaskAuto::_ekfResetHandlerVelocityZ(delta);
	}
	void _ekfResetHandlerHeading(float delta) override
	{
		++reset_calls[4]; heading_before_reset = _yaw_sp_prev;
		FlightTaskAuto::_ekfResetHandlerHeading(delta);
		heading_after_reset = _yaw_sp_prev;
	}
};
static_assert(sizeof(ObservedAuto) == sizeof(FlightTaskAuto), "observer must fit task storage");
}

// Only task construction is restricted in this host harness. switchTask(),
// start_flight_task(), Run(), FlightTask and FlightTaskAuto are production code.
int FlightModeManager::_initTask(FlightTaskIndex index)
{
	if (_current_task.task) {
		_current_task.task->~FlightTask();
		_current_task.task = nullptr;
	}
	_current_task.index = FlightTaskIndex::None;
	if (index == FlightTaskIndex::Auto) {
		_current_task.task = new (&_task_union.Auto) ObservedAuto();
	} else if (index == FlightTaskIndex::Failsafe) {
		_current_task.task = new (&_task_union.Failsafe) FlightTaskFailsafe();
	} else if (index != FlightTaskIndex::None) {
		return 1;
	}
	_current_task.index = index;
	return 0;
}

class LandYawTest : public ::testing::Test
{
protected:
	std::unique_ptr<FlightModeManager> manager;
	vehicle_local_position_s lpos{};
	position_setpoint_triplet_s triplet{};
	vehicle_status_s status{};
	vehicle_control_mode_s flags{};
	void SetUp() override
	{
		flight_task_test::clear();
		reset_calls.fill(0); activations = 0; after_activation = nullptr;
		heading_before_reset = heading_after_reset = NAN;
		const float rate = 45.f;
		const int32_t disabled = 0;
		param_set(static_cast<param_t>(px4::params::MPC_YAWRAUTO_MAX), &rate);
		param_set(static_cast<param_t>(px4::params::MPC_LAND_RC_HELP), &disabled);
		lpos.xy_valid = lpos.z_valid = lpos.v_xy_valid = lpos.v_z_valid = true;
		lpos.heading_good_for_control = true;
		lpos.x = 4.f; lpos.y = -3.f; lpos.z = -2.f;
		lpos.heading = math::radians(100.f);
		lpos.dist_bottom = NAN;
		triplet.current.valid = true;
		triplet.current.type = position_setpoint_s::SETPOINT_TYPE_LAND;
		triplet.current.lat = triplet.current.lon = NAN;
		triplet.current.alt = 0.f;
		triplet.current.yaw = NAN; // Navigator::set_land_item() leaves yaw unspecified
		triplet.current.cruising_speed = NAN;
		triplet.current.acceptance_radius = 1.f;
		status.nav_state = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
		status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		flags.flag_armed = true;
		takeoff_status_s takeoff{};
		takeoff.takeoff_state = takeoff_status_s::TAKEOFF_STATE_FLIGHT;
		flight_task_test::publish(ORB_ID(takeoff_status), &takeoff);
		publishInputs();
		manager.reset(new FlightModeManager());
	}
	void TearDown() override { manager.reset(); }
	void publishInputs()
	{
		lpos.timestamp = lpos.timestamp_sample = flight_task_test::now;
		triplet.timestamp = triplet.current.timestamp = flight_task_test::now;
		flight_task_test::publish(ORB_ID(vehicle_local_position), &lpos);
		flight_task_test::publish(ORB_ID(position_setpoint_triplet), &triplet);
		flight_task_test::publish(ORB_ID(vehicle_status), &status);
		flight_task_test::publish(ORB_ID(vehicle_control_mode), &flags);
	}
	trajectory_setpoint_s step()
	{
		flight_task_test::now += 20000;
		publishInputs();
		manager->Run();
		trajectory_setpoint_s output = FlightTask::empty_trajectory_setpoint;
		flight_task_test::copy(ORB_ID(trajectory_setpoint), &output);
		return output;
	}
	trajectory_setpoint_s enterLand()
	{
		step();
		EXPECT_FALSE(manager->isAnyTaskActive());
		status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
		flags.flag_control_auto_enabled = true;
		return step();
	}
	static float angleError(float actual, float expected)
	{
		return math::degrees(matrix::wrap_pi(actual - expected));
	}
	FlightTaskAuto &autoTask() { return *static_cast<FlightTaskAuto *>(manager->_current_task.task); }
	void expectNoResets() { for (unsigned calls : reset_calls) { EXPECT_EQ(calls, 0u); } }
	void expectCountersMatch()
	{
		const auto counters = manager->_current_task.task->getResetCounters();
		EXPECT_EQ(counters.xy, lpos.xy_reset_counter);
		EXPECT_EQ(counters.vxy, lpos.vxy_reset_counter);
		EXPECT_EQ(counters.z, lpos.z_reset_counter);
		EXPECT_EQ(counters.vz, lpos.vz_reset_counter);
		EXPECT_EQ(counters.heading, lpos.heading_reset_counter);
	}
	void expectShortBoundaryTransition(float old_degrees, float new_degrees)
	{
		lpos.heading = math::radians(old_degrees);
		publishInputs();
		ASSERT_EQ(manager->switchTask(FlightTaskIndex::Failsafe), FlightTaskError::NoError);
		lpos.heading = math::radians(new_degrees);
		status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
		flags.flag_control_auto_enabled = true;
		float previous = math::radians(old_degrees);
		for (int i = 0; i < 20; ++i) {
			const auto sp = step();
			EXPECT_LE(fabsf(angleError(sp.yaw, previous)), 0.901f);
			EXPECT_LE(fabsf(angleError(sp.yaw, lpos.heading)), 2.01f);
			previous = sp.yaw;
		}
		EXPECT_NEAR(angleError(previous, lpos.heading), 0.f, 0.01f);
	}
};

TEST_F(LandYawTest, NoPreviousTaskCounterZeroStartsAtCurrentHeading)
{
	const auto sp = enterLand();
	EXPECT_NEAR(angleError(sp.yaw, lpos.heading), 0.f, 0.01f);
	expectNoResets();
}

TEST_F(LandYawTest, PastHeadingResetMustNotBeReappliedOnOffboardToLand)
{
	lpos.heading_reset_counter = 1;
	lpos.delta_heading = math::radians(100.f);
	const auto sp = enterLand();
	std::printf("entry heading=%.3f deg, first AUTO yaw=%.3f deg, delta=%.3f deg\n",
		(double)math::degrees(lpos.heading), (double)math::degrees(sp.yaw), (double)angleError(sp.yaw, lpos.heading));
	EXPECT_NEAR(angleError(sp.yaw, lpos.heading), 0.f, 0.01f);
	EXPECT_NEAR(angleError(autoTask()._yaw_sp_prev, lpos.heading), 0.f, 0.01f);
	EXPECT_NEAR(angleError(autoTask()._land_heading, lpos.heading), 0.f, 0.01f);
	for (int i = 0; i < 150; ++i) { EXPECT_NEAR(angleError(step().yaw, lpos.heading), 0.f, 0.01f); }
	expectNoResets();
}

TEST_F(LandYawTest, AllFiveCountersUseCurrentSampleWithoutReplayingOldDeltas)
{
	lpos.xy_reset_counter = 2; lpos.vxy_reset_counter = 3;
	lpos.z_reset_counter = 4; lpos.vz_reset_counter = 5; lpos.heading_reset_counter = 6;
	lpos.delta_xy[0] = 30.f; lpos.delta_vxy[0] = 5.f;
	lpos.delta_z = 10.f; lpos.delta_vz = 3.f; lpos.delta_heading = math::radians(100.f);
	const auto sp = enterLand();
	EXPECT_NEAR(sp.position[0], lpos.x, 1e-5f);
	EXPECT_NEAR(sp.position[1], lpos.y, 1e-5f);
	EXPECT_NEAR(angleError(sp.yaw, lpos.heading), 0.f, 0.01f);
	expectCountersMatch(); expectNoResets();
}

TEST_F(LandYawTest, RealResetAfterActivationIsAppliedOnceBeforeYawLimiting)
{
	lpos.heading_reset_counter = 1; lpos.delta_heading = math::radians(100.f);
	enterLand(); expectNoResets();
	const float previous = autoTask()._yaw_sp_prev;
	lpos.heading_reset_counter = 2;
	lpos.delta_heading = math::radians(7.f); lpos.heading += lpos.delta_heading;
	step();
	EXPECT_EQ(reset_calls[4], 1u);
	EXPECT_NEAR(angleError(heading_before_reset, previous), 0.f, 0.01f);
	EXPECT_NEAR(angleError(heading_after_reset, previous), 7.f, 0.01f);
	for (int i = 0; i < 10; ++i) { step(); }
	EXPECT_EQ(reset_calls[4], 1u);
	expectCountersMatch();
}

TEST_F(LandYawTest, NewSampleBetweenActivationAndFirstUpdateIsNotSwallowed)
{
	lpos.xy_reset_counter = lpos.vxy_reset_counter = lpos.z_reset_counter = lpos.vz_reset_counter = 1;
	lpos.heading_reset_counter = 1;
	publishInputs();
	after_activation = [&]() {
		// Simulate the estimator publishing after the task's input snapshot.
		lpos.xy_reset_counter = lpos.vxy_reset_counter = lpos.z_reset_counter = lpos.vz_reset_counter = 2;
		lpos.heading_reset_counter = 2;
		lpos.delta_heading = math::radians(5.f); lpos.heading += lpos.delta_heading;
		lpos.x += 2.f; lpos.z += 1.f; lpos.vx += 0.1f; lpos.vz += 0.1f;
		publishInputs();
	};
	ASSERT_EQ(manager->switchTask(FlightTaskIndex::Auto), FlightTaskError::NoError);
	const auto baseline = autoTask().getResetCounters();
	EXPECT_EQ(baseline.xy, 1); EXPECT_EQ(baseline.vxy, 1); EXPECT_EQ(baseline.z, 1);
	EXPECT_EQ(baseline.vz, 1); EXPECT_EQ(baseline.heading, 1);
	EXPECT_NEAR(math::degrees(autoTask()._yaw_sp_prev), 100.f, 0.01f);
	after_activation = nullptr;
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
	flags.flag_control_auto_enabled = true;
	step();
	for (unsigned calls : reset_calls) { EXPECT_EQ(calls, 1u); }
	EXPECT_NEAR(angleError(heading_after_reset, heading_before_reset), 5.f, 0.01f);
	expectCountersMatch();
	step();
	for (unsigned calls : reset_calls) { EXPECT_EQ(calls, 1u); }
}

TEST_F(LandYawTest, ActiveTaskHandoverPreservesTargetsAndPendingResetFrame)
{
	lpos.heading_reset_counter = 1;
	publishInputs();
	ASSERT_EQ(manager->switchTask(FlightTaskIndex::Failsafe), FlightTaskError::NoError);
	ASSERT_TRUE(manager->_current_task.task->updateInitialize());
	ASSERT_TRUE(manager->_current_task.task->update());
	const auto previous = manager->_current_task.task->getTrajectorySetpoint();
	// A real reset is pending when the previous task hands over its old-frame goal.
	lpos.heading += math::radians(5.f); lpos.heading_reset_counter = 2;
	lpos.delta_heading = math::radians(5.f); lpos.x += 2.f; lpos.xy_reset_counter = 1;
	publishInputs();
	ASSERT_EQ(manager->switchTask(FlightTaskIndex::Auto), FlightTaskError::NoError);
	EXPECT_EQ(autoTask().getResetCounters().heading, 1);
	EXPECT_EQ(autoTask().getResetCounters().xy, 0);
	EXPECT_FLOAT_EQ(autoTask()._yaw_sp_prev, previous.yaw);
	EXPECT_FLOAT_EQ(autoTask()._position_smoothing.getCurrentPositionX(), previous.position[0]);
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
	flags.flag_control_auto_enabled = true;
	step();
	EXPECT_EQ(reset_calls[0], 1u); EXPECT_EQ(reset_calls[4], 1u);
	EXPECT_NEAR(angleError(heading_after_reset, previous.yaw), 5.f, 0.01f);
	step();
	EXPECT_EQ(reset_calls[0], 1u); EXPECT_EQ(reset_calls[4], 1u);
	expectCountersMatch();
}

TEST_F(LandYawTest, PositivePiBoundaryUsesShortestYawChange)
{
	expectShortBoundaryTransition(179.f, -179.f);
}

TEST_F(LandYawTest, NegativePiBoundaryUsesShortestYawChange)
{
	expectShortBoundaryTransition(-179.f, 179.f);
}

TEST_F(LandYawTest, RepeatedLandCommandsDoNotReactivateOrRelatchHeading)
{
	lpos.heading_reset_counter = 1; lpos.delta_heading = math::radians(100.f);
	const auto entry = enterLand();
	const auto *task = manager->_current_task.task;
	lpos.heading += math::radians(20.f); // disturbance, not an estimator reset
	for (int i = 0; i < 20; ++i) {
		vehicle_command_s command{};
		command.timestamp = flight_task_test::now;
		command.command = vehicle_command_s::VEHICLE_CMD_NAV_LAND;
		flight_task_test::publish(ORB_ID(vehicle_command), &command);
		const auto sp = step();
		EXPECT_EQ(manager->_current_task.task, task);
		EXPECT_NEAR(angleError(sp.yaw, entry.yaw), 0.f, 0.01f);
	}
	EXPECT_EQ(activations, 1u); expectNoResets();
}

TEST_F(LandYawTest, CounterWrapStillDetectsOneNewReset)
{
	lpos.heading_reset_counter = 255;
	lpos.delta_heading = math::radians(100.f);
	enterLand(); expectNoResets();
	lpos.heading_reset_counter = 0; lpos.delta_heading = math::radians(-3.f);
	lpos.heading += lpos.delta_heading;
	step(); step();
	EXPECT_EQ(reset_calls[4], 1u);
	EXPECT_NEAR(angleError(heading_after_reset, heading_before_reset), -3.f, 0.01f);
}

TEST_F(LandYawTest, ReactivationUsesItsCachedStateAndDoesNotMaskNextReset)
{
	lpos.heading_reset_counter = 1;
	enterLand();
	autoTask().reActivate();
	EXPECT_EQ(autoTask().getResetCounters().heading, 1);
	lpos.heading_reset_counter = 2; lpos.delta_heading = math::radians(2.f);
	lpos.heading += lpos.delta_heading;
	step(); step();
	EXPECT_EQ(reset_calls[4], 1u);
}
