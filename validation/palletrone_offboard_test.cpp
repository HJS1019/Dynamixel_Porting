// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include <modules/mc_pos_control/OffboardPositionReference.hpp>
#include <modules/mc_pos_control/ManualPositionReference.hpp>
#include <modules/mc_pos_control/PositionControl/PositionControl.hpp>
#include <modules/mc_pos_control/Takeoff/Takeoff.hpp>
#include <modules/commander/ModeUtil/control_mode.hpp>
#include <uORB/topics/vehicle_status.h>

using matrix::Vector4f;
using Result = palletrone::OffboardResult;

class OffboardTest : public ::testing::Test
{
protected:
	OffboardPositionReference ref;
	uint64_t now{10000000};
	bool offboard{false}, armed{true};
	Vector4f current{4.f, -3.f, -2.f, 0.6f};
	offboard_control_mode_s heartbeat{};
	trajectory_setpoint_s goal{};

	void SetUp() override
	{
		heartbeat.position = true;
		goal.position[0] = 7.f; goal.position[1] = -8.f; goal.position[2] = -3.f;
		goal.yaw = NAN; goal.yawspeed = NAN;
		for (int i = 0; i < 3; ++i) { goal.velocity[i] = goal.acceleration[i] = goal.jerk[i] = NAN; }
	}
	void tick(bool send_goal = false, bool send_heartbeat = true)
	{
		now += 20000;
		if (send_heartbeat) { heartbeat.timestamp = now; }
		if (send_goal) { goal.timestamp = now; }
		ref.update(now, offboard, armed, current, heartbeat, 1000000, send_goal ? &goal : nullptr);
	}
	void enter()
	{
		tick(true); // prestream, outside Offboard
		offboard = true;
		tick();
		ASSERT_TRUE(ref.accepted());
	}
};

TEST_F(OffboardTest, AbsoluteNedGoalReplacesRcAndCustomOffsetsAndHasZeroFeedforward)
{
	goal.yaw = -0.3f;
	enter();
	Vector4f final_pose{100.f, 200.f, 300.f, 2.f}, final_ff{8.f, 9.f, 10.f, 11.f};
	ASSERT_TRUE(ref.getSetpoint(final_pose, final_ff));
	EXPECT_FLOAT_EQ(final_pose(0), 7.f);
	EXPECT_FLOAT_EQ(final_pose(1), -8.f);
	EXPECT_FLOAT_EQ(final_pose(2), -3.f);
	EXPECT_FLOAT_EQ(final_pose(3), -0.3f);
	EXPECT_FLOAT_EQ(final_ff.norm(), 0.f);

	PositionControl control;
	control.setPositionGains({1.f, 1.f, 1.f}, {});
	control.setVelocityGains({1.f, 1.f, 1.f}, {}, {});
	control.setVelocityLimits(10.f, 0.7f, 0.5f);
	control.setAccelerationLimits(10.f, 80.f);
	control.setThrustLimits(0.1f, 0.9f);
	control.setHoverThrust(0.5f);
	control.updateAttitude(matrix::Dcmf{});
	PositionControlStates states{};
	states.position = {4.f, -3.f, -2.f};
	control.setState(states);
	control.setInputSetpoint(final_pose);
	control.setVelocityFeedforward(final_ff);
	offboard_control_mode_s mode{}; mode.position = true;
	vehicle_control_mode_s flags{};
	mode_util::getVehicleControlMode(vehicle_status_s::NAVIGATION_STATE_OFFBOARD,
					vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, mode, flags);
	ASSERT_TRUE(flags.flag_control_position_enabled);
	ASSERT_TRUE(flags.flag_control_offboard_enabled);
	ASSERT_TRUE(control.update(0.02f, true, flags.flag_control_position_enabled));
	vehicle_local_position_setpoint_s output{};
	control.getLocalPositionSetpoint(output);
	EXPECT_FLOAT_EQ(output.x, 7.f); EXPECT_FLOAT_EQ(output.y, -8.f); EXPECT_FLOAT_EQ(output.z, -3.f);
	EXPECT_GT(control.getThrustSetpoint()(0), 0.f); // XY not masked in position Offboard
	EXPECT_LT(control.getThrustSetpoint()(2), 0.f);
}

TEST_F(OffboardTest, OnePositionMessageAndContinuingHeartbeatHoldIndefinitely)
{
	enter();
	for (int i = 0; i < 3000; ++i) {
		current(0) += 0.001f; current(3) -= 0.0001f;
		tick();
	}
	EXPECT_TRUE(ref.accepted());
	EXPECT_FLOAT_EQ(ref.pose()(0), 7.f);
	EXPECT_FLOAT_EQ(ref.pose()(3), 0.6f);
}

TEST_F(OffboardTest, NanYawLatchesOnceAndFiniteYawUpdatesIt)
{
	enter();
	current(3) = 1.4f;
	goal.position[0] = 8.f; tick(true);
	EXPECT_FLOAT_EQ(ref.pose()(3), 0.6f);
	EXPECT_FLOAT_EQ(ref.pose()(2), -3.f);
	goal.yaw = -0.7f; tick(true);
	goal.yaw = NAN; tick(true);
	EXPECT_FLOAT_EQ(ref.pose()(3), -0.7f);
}

TEST_F(OffboardTest, InvalidXyzHoldsCurrentOnceWithoutZeroOriginOrOldForce)
{
	enter();
	goal.position[0] = NAN; tick(true);
	EXPECT_EQ(ref.result(), Result::InvalidPosition);
	EXPECT_FALSE(ref.accepted());
	EXPECT_FLOAT_EQ(ref.pose()(0), 4.f);
	EXPECT_FLOAT_EQ(ref.pose()(2), -2.f);
	current(0) = 10.f;
	goal.position[0] = INFINITY; tick(true);
	EXPECT_FLOAT_EQ(ref.pose()(0), 4.f); // repeated error does not chase current pose
	goal.position[0] = 12.f; tick(true);
	EXPECT_TRUE(ref.accepted());
	EXPECT_FLOAT_EQ(ref.pose()(0), 12.f);
}

TEST_F(OffboardTest, UnsupportedFieldsAndInfiniteYawAreRejected)
{
	enter();
	goal.velocity[0] = 0.1f; tick(true);
	EXPECT_EQ(ref.result(), Result::UnsupportedFeedforward);
	goal.velocity[0] = 0.f; goal.acceleration[2] = -0.1f; tick(true);
	EXPECT_EQ(ref.result(), Result::UnsupportedFeedforward);
	goal.acceleration[2] = NAN; goal.yawspeed = 0.1f; tick(true);
	EXPECT_EQ(ref.result(), Result::UnsupportedFeedforward);
	goal.yawspeed = 0.f; goal.yaw = INFINITY; tick(true);
	EXPECT_EQ(ref.result(), Result::InvalidYaw);
	goal.yaw = 0.f; goal.jerk[0] = INFINITY; tick(true);
	EXPECT_EQ(ref.result(), Result::UnsupportedFeedforward);
	goal.jerk[0] = 0.f; tick(true);
	EXPECT_TRUE(ref.accepted()); // zero unused fields are allowed
}

TEST_F(OffboardTest, HeartbeatLossLatchesUntilActualModeExitAndExplicitReentry)
{
	enter();
	now += 1000000; tick(false, false);
	EXPECT_EQ(ref.result(), Result::HeartbeatLost);
	EXPECT_FALSE(ref.accepted());
	EXPECT_FLOAT_EQ(ref.pose()(0), current(0));
	tick(true, true);
	EXPECT_EQ(ref.result(), Result::ReentryRequired);
	EXPECT_FALSE(ref.accepted());
	offboard = false; tick(); // commander failsafe/explicit POSCTL
	offboard = true; tick();
	EXPECT_FALSE(ref.accepted()); // no old cached goal
	tick(true);
	EXPECT_TRUE(ref.accepted());
}

TEST_F(OffboardTest, UnsupportedHeartbeatDoesNotBecomeVelocityOrAttitudeControl)
{
	enter();
	heartbeat.velocity = true; tick();
	EXPECT_EQ(ref.result(), Result::UnsupportedMode);
	EXPECT_FALSE(ref.accepted());
	heartbeat.velocity = false; tick();
	EXPECT_EQ(ref.result(), Result::ReentryRequired);
	for (int bit = 0; bit < 6; ++bit) {
		offboard_control_mode_s m{};
		bool *flags[] = {&m.velocity, &m.acceleration, &m.attitude, &m.body_rate, &m.thrust_and_torque, &m.direct_actuator};
		*flags[bit] = true;
		EXPECT_FALSE(palletrone::positionMode(m));
		m.position = true;
		EXPECT_FALSE(palletrone::positionMode(m));
	}
}

TEST_F(OffboardTest, EntryRejectsOldSharedModeAndOldCachedGoals)
{
	tick(true);
	now += 2000000;
	offboard = true; tick();
	EXPECT_FALSE(ref.accepted());
	EXPECT_EQ(ref.result(), Result::StaleGoal);
	EXPECT_FLOAT_EQ(ref.pose()(0), current(0));
}

TEST_F(OffboardTest, LeaveForLandIgnoresContinuingPublisherAndReentryRequiresFreshGoal)
{
	enter();
	offboard = false;
	tick();
	Vector4f auto_pose{20.f, 30.f, 0.f, 0.f}, auto_ff{0.f, 0.f, 0.2f, 0.f};
	for (int i = 0; i < 100; ++i) {
		tick(true);
		EXPECT_FALSE(ref.getSetpoint(auto_pose, auto_ff));
	}
	EXPECT_FLOAT_EQ(auto_pose(0), 20.f);
	EXPECT_FLOAT_EQ(auto_ff(2), 0.2f);
	now += 2000000; offboard = true; tick();
	EXPECT_FALSE(ref.accepted());
	tick(true); EXPECT_TRUE(ref.accepted());
}

TEST_F(OffboardTest, PosctlReentryStartsAtCurrentStateWithResidualVelocity)
{
	enter();
	ManualPositionReference rc;
	ManualPositionReference::Input input;
	ManualPositionReference::Config config;
	input.armed = true; input.enabled = false; input.landed = false;
	input.position = {4.f, -3.f, -2.f}; input.velocity = {0.8f, 0.f, 0.f};
	rc.update(0.02f, input, config);
	offboard = false; tick();
	input.enabled = true;
	rc.update(0.02f, input, config);
	EXPECT_EQ(rc.xyPhase(), ManualPositionReference::Phase::Brake);
	EXPECT_NEAR(rc.position()(0), 4.f, 0.02f);
	EXPECT_FLOAT_EQ(rc.position()(2), -2.f);
}

TEST_F(OffboardTest, DisarmInvalidatesPreviousFlightAndAllowsNewPrearmStream)
{
	enter(); armed = false; tick();
	armed = true; tick();
	EXPECT_FALSE(ref.accepted());
	EXPECT_FLOAT_EQ(ref.pose()(0), current(0));
	armed = false; tick();
	tick(true); // new command after disarm
	armed = true; tick();
	EXPECT_TRUE(ref.accepted());
}

TEST_F(OffboardTest, EkfResetShiftsStoredGoalOnceAndNewCommandUsesNewFrame)
{
	enter();
	now += 20000;
	ref.reset(now, {10.f, -5.f, 2.f}, 0.2f);
	current += Vector4f{10.f, -5.f, 2.f, 0.2f};
	tick();
	EXPECT_FLOAT_EQ(ref.pose()(0), 17.f);
	EXPECT_FLOAT_EQ(ref.pose()(1), -13.f);
	EXPECT_FLOAT_EQ(ref.pose()(2), -1.f);
	EXPECT_NEAR(ref.pose()(3), 0.8f, 1e-6f);
	goal.position[0] = 19.f; goal.position[1] = -12.f; goal.position[2] = -1.f;
	tick(true);
	EXPECT_FLOAT_EQ(ref.pose()(0), 19.f); // no second addition of +10
	EXPECT_FLOAT_EQ(ref.pose()(2), -1.f);
	EXPECT_NEAR(ref.pose()(3), 0.8f, 1e-6f);
}

TEST_F(OffboardTest, TimestampOrderAndResetBarrierRejectDelayedCommands)
{
	enter();
	goal.timestamp -= 100;
	ref.update(now, true, true, current, heartbeat, 1000000, &goal);
	EXPECT_EQ(ref.result(), Result::OutOfOrder);
	now += 100;
	ref.reset(now, {}, 0.f);
	ref.update(now, true, true, current, heartbeat, 1000000, &goal);
	EXPECT_EQ(ref.result(), Result::StaleGoal);
	goal.timestamp = 0;
	ref.update(now, true, true, current, heartbeat, 1000000, &goal);
	EXPECT_EQ(ref.result(), Result::StaleGoal);
	goal.timestamp = now + 1000000;
	ref.update(now, true, true, current, heartbeat, 1000000, &goal);
	EXPECT_EQ(ref.result(), Result::StaleGoal);
}

TEST_F(OffboardTest, InvalidStateNeverCreatesAnOriginGoal)
{
	current(0) = NAN;
	offboard = true; tick(true);
	EXPECT_FALSE(ref.ready());
	EXPECT_EQ(ref.result(), Result::InvalidState);
	current(0) = 4.f; tick();
	EXPECT_TRUE(ref.accepted());
	ref.reset(now, {NAN, 0.f, 0.f}, 0.f);
	tick();
	EXPECT_FALSE(ref.accepted());
	EXPECT_FLOAT_EQ(ref.pose()(0), 4.f);
}

TEST_F(OffboardTest, OnlyAnAcceptedUpwardGoalStartsTakeoffRamp)
{
	offboard = true; tick();
	EXPECT_FALSE(ref.wantsTakeoff(current(2)));
	goal.position[2] = current(2); tick(true);
	EXPECT_FALSE(ref.wantsTakeoff(current(2)));
	TakeoffHandling takeoff;
	takeoff.setSpoolupTime(0.f); takeoff.setTakeoffRampTime(1.f); takeoff.setInitialRampValue(0.f);
	takeoff.updateTakeoffState(true, true, ref.wantsTakeoff(current(2)), 0.7f, false, now);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::ready_for_takeoff);
	EXPECT_FLOAT_EQ(takeoff.updateRamp(0.02f, 0.7f), 0.f);
	goal.position[2] = current(2) - 0.5f; tick(true);
	ASSERT_TRUE(ref.wantsTakeoff(current(2)));
	takeoff.updateTakeoffState(true, true, ref.wantsTakeoff(current(2)), 0.7f, false, now);
	EXPECT_EQ(takeoff.getTakeoffState(), TakeoffState::rampup);
	EXPECT_GT(takeoff.updateRamp(0.02f, 0.7f), 0.f);
	goal.position[2] = NAN; tick(true);
	EXPECT_FALSE(ref.wantsTakeoff(current(2)));
}

TEST(OffboardPolicy, DdsTimestampConversionDoesNotReviveInvalidSamples)
{
	EXPECT_EQ(palletrone::translateTimestamp(0, 100), 0u);
	EXPECT_EQ(palletrone::translateTimestamp(90, 100), 0u);
	EXPECT_EQ(palletrone::translateTimestamp(1100, 1000), 100u);
	EXPECT_EQ(palletrone::translateTimestamp(100, -1000), 1100u);
	EXPECT_EQ(palletrone::translateTimestamp(UINT64_MAX, -1000), 0u);
	EXPECT_FALSE(palletrone::recent(0, 1000000, 1000000));
	EXPECT_FALSE(palletrone::recent(1, 1000001, 1000000));
	EXPECT_FALSE(palletrone::recent(2000000, 1000000, 1000000));
	EXPECT_TRUE(palletrone::recent(1020000, 1000000, 1000000));
}
