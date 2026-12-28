/****************************************************************************
 *
 *   Copyright (c) 2018 - 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "PositionControl.hpp"

#include <gtest/gtest.h>

#include <limits>

using namespace matrix;

class PositionControlTest : public ::testing::Test
{
protected:
	void configureController(const bool set_valid_attitude = true)
	{
		_control.setPositionGains(Vector3f{1.f, 1.f, 1.f}, Vector3f{0.f, 0.f, 0.f});
		_control.setVelocityGains(Vector3f{1.f, 1.f, 1.f}, Vector3f{0.f, 0.f, 0.f},
					  Vector3f{0.f, 0.f, 0.f});
		_control.setVelocityLimits(10.f, 10.f, 10.f);
		_control.setAccelerationLimits(10.f, 10.f);
		_control.setThrustLimits(0.1f, 0.9f);
		_control.setHorizontalThrustMargin(0.3f);
		_control.setTiltLimit(1.f);
		_control.setHoverThrust(0.5f);
		_control.setManualAccelerationLimits(1000.f, 1000.f, 1000.f);

		PositionControlStates state{};
		_control.setState(state);
		_control.setInputSetpoint(Vector4f{0.f, 0.f, 0.f, 0.f});
		_control.setVelocityFeedforward(Vector4f{0.f, 0.f, 0.f, 0.f});

		if (set_valid_attitude) {
			ASSERT_TRUE(_control.updateAttitude(Dcmf{}));
		}
	}

	PositionControl _control;
};

TEST_F(PositionControlTest, DisarmedOutputIsFiniteAndZero)
{
	configureController(false);

	EXPECT_TRUE(_control.update(0.01f, false, true));
	EXPECT_TRUE(_control.getVelocitySetpoint().isAllFinite());
	EXPECT_TRUE(_control.getAccelerationSetpoint().isAllFinite());
	EXPECT_TRUE(_control.getThrustSetpoint().isAllFinite());
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(0), 0.f);
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(1), 0.f);
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(2), 0.f);
}

TEST_F(PositionControlTest, ArmedUpdateRequiresValidAttitude)
{
	configureController(false);

	Dcmf invalid_attitude{};
	invalid_attitude(0, 0) = std::numeric_limits<float>::quiet_NaN();
	EXPECT_FALSE(_control.updateAttitude(invalid_attitude));
	EXPECT_FALSE(_control.hasValidAttitude());
	EXPECT_FALSE(_control.update(0.01f, true, true));
	EXPECT_TRUE(_control.getThrustSetpoint().isAllFinite());

	EXPECT_TRUE(_control.updateAttitude(Dcmf{}));
	EXPECT_TRUE(_control.hasValidAttitude());
	EXPECT_TRUE(_control.update(0.01f, true, true));
}

TEST_F(PositionControlTest, ZeroErrorHasNoGravityCompensation)
{
	configureController();

	ASSERT_TRUE(_control.update(0.01f, true, true));
	EXPECT_FLOAT_EQ(_control.getAccelerationSetpoint()(0), 0.f);
	EXPECT_FLOAT_EQ(_control.getAccelerationSetpoint()(1), 0.f);
	EXPECT_FLOAT_EQ(_control.getAccelerationSetpoint()(2), 0.f);
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(0), 0.f);
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(1), 0.f);
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(2), 0.f);
}

TEST_F(PositionControlTest, ManualXYBrakingPreservesAltitudeCorrection)
{
	configureController();
	PositionControlStates state{};
	state.velocity = {2.f, 0.f, 0.f};
	_control.setState(state);
	_control.setInputSetpoint(Vector4f{-3.f, 0.f, -0.5f, 0.f});
	_control.setManualPositionMode(true, true, false);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(0), 0.f);
	EXPECT_LT(_control.getThrustSetpoint()(0), 0.f); // brake actual forward motion
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(2), -0.5f);
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(2), -4.f); // Z hold still commands force

	_control.setManualPositionMode(true, false, false);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_LT(_control.getVelocitySetpoint()(0), 0.f); // hold restores position feedback
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(2), -4.f);
}

TEST_F(PositionControlTest, ManualZBrakingDoesNotChaseOldHeightOrDisableVerticalForce)
{
	configureController();
	PositionControlStates state{};
	state.velocity = {0.f, 0.f, -0.4f};
	_control.setState(state);
	_control.setInputSetpoint(Vector4f{1.f, 0.f, -1.5f, 0.f});
	_control.setManualPositionMode(true, false, true);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(0), 1.f);
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(2), 0.f);
	EXPECT_GT(_control.getThrustSetpoint()(2), 0.f); // decelerate the upward velocity
}

TEST_F(PositionControlTest, ReturningToAutoRestoresExistingPositionAndLimitBehavior)
{
	configureController();
	_control.setVelocityLimits(2.f, 10.f, 10.f);
	_control.setInputSetpoint(Vector4f{8.f, 8.f, -1.f, 0.f});
	_control.setManualPositionMode(true, true, true);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint().norm(), 0.f);
	_control.setManualPositionMode(false, true, true);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(0), 2.f);
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(1), 2.f);
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(2), -1.f);
}

TEST_F(PositionControlTest, ManualVelocityIncludingPositionCorrectionHasVectorLimit)
{
	configureController();
	_control.setVelocityLimits(2.f, 10.f, 10.f);
	_control.setInputSetpoint(Vector4f{8.f, 8.f, 0.f, 0.f});
	_control.setManualPositionMode(true, false, false);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_NEAR(Vector2f(_control.getVelocitySetpoint().xy()).norm(), 2.f, 1e-6f);
}

TEST_F(PositionControlTest, ManualFinalVelocityRemainsSlewLimitedAcrossBrakeAndHold)
{
	configureController();
	_control.setManualAccelerationLimits(1.f, 0.4f, 0.6f);
	_control.setInputSetpoint(Vector4f{2.f, 2.f, -0.5f, 0.f});
	_control.setManualPositionMode(true, false, false);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_NEAR(Vector2f(_control.getVelocitySetpoint().xy()).norm(), 0.02f, 1e-6f);
	EXPECT_NEAR(_control.getVelocitySetpoint()(2), -0.008f, 1e-6f);
	Vector3f previous = _control.getVelocitySetpoint();
	_control.setManualPositionMode(true, true, true);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_LE(Vector2f((_control.getVelocitySetpoint() - previous).xy()).norm(), 0.020001f);
	EXPECT_LE(_control.getVelocitySetpoint()(2) - previous(2), 0.012001f);
	previous = _control.getVelocitySetpoint();
	_control.setManualPositionMode(true, false, false);
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_LE(Vector2f((_control.getVelocitySetpoint() - previous).xy()).norm(), 0.020001f);
}

TEST_F(PositionControlTest, BodyForceZCanChangeWithPitchAtUnchangedNedHeight)
{
	configureController();
	_control.setVelocityFeedforward(Vector4f{1.f, 0.f, 0.f, 0.f});
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(2), 0.f);
	ASSERT_TRUE(_control.updateAttitude(Dcmf{Eulerf{0.f, 0.2f, 0.f}}));
	ASSERT_TRUE(_control.update(0.02f, true, true));
	EXPECT_FLOAT_EQ(_control.getVelocitySetpoint()(2), 0.f);
	EXPECT_NEAR(_control.getThrustSetpoint()(2), 8.f * sinf(0.2f), 1e-5f);
}

TEST_F(PositionControlTest, UpwardVelocityLimitProducesNegativeNedForce)
{
	configureController();
	_control.setVelocityLimits(10.f, 0.4f, 10.f);
	_control.setInputSetpoint(Vector4f{0.f, 0.f, -10.f, 0.f});

	ASSERT_TRUE(_control.update(0.01f, true, true));
	EXPECT_NEAR(_control.getVelocitySetpoint()(2), -0.4f, 1e-6f);
	EXPECT_NEAR(_control.getAccelerationSetpoint()(2), -0.4f, 1e-6f);
	EXPECT_NEAR(_control.getThrustSetpoint()(2), -3.2f, 1e-5f);
}

TEST_F(PositionControlTest, ArmTransitionResetsVelocityIntegrator)
{
	configureController();
	_control.setVelocityGains(Vector3f{}, Vector3f{0.f, 0.f, 1.f}, Vector3f{});
	_control.setInputSetpoint(Vector4f{0.f, 0.f, -1.f, 0.f});

	ASSERT_TRUE(_control.update(0.5f, true, true));
	EXPECT_NEAR(_control.getThrustSetpoint()(2), -4.f, 1e-5f);

	ASSERT_TRUE(_control.update(0.5f, false, true));
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint()(2), 0.f);

	ASSERT_TRUE(_control.update(0.5f, true, true));
	EXPECT_NEAR(_control.getThrustSetpoint()(2), -4.f, 1e-5f);
}

TEST_F(PositionControlTest, NonFiniteStateIsRejectedBeforeForceCalculation)
{
	configureController();
	_control.setInputSetpoint(Vector4f{1.f, 0.f, -1.f, 0.f});
	ASSERT_TRUE(_control.update(0.01f, true, true));
	ASSERT_GT(_control.getThrustSetpoint().norm(), 1.f);

	PositionControlStates invalid_state{};
	invalid_state.velocity(2) = std::numeric_limits<float>::quiet_NaN();
	_control.setState(invalid_state);

	EXPECT_FALSE(_control.update(0.01f, true, true));
	EXPECT_TRUE(_control.getVelocitySetpoint().isAllFinite());
	EXPECT_TRUE(_control.getAccelerationSetpoint().isAllFinite());
	EXPECT_TRUE(_control.getThrustSetpoint().isAllFinite());
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint().norm(), 0.f); // never replay the previous force on failure
}

TEST_F(PositionControlTest, InvalidGoalCannotReplayLastForce)
{
	configureController();
	_control.setInputSetpoint(Vector4f{1.f, 0.f, -1.f, 0.f});
	ASSERT_TRUE(_control.update(0.01f, true, true));
	ASSERT_GT(_control.getThrustSetpoint().norm(), 1.f);
	_control.setInputSetpoint(Vector4f{NAN, 0.f, -1.f, 0.f});
	EXPECT_FALSE(_control.update(0.01f, true, true));
	EXPECT_FLOAT_EQ(_control.getThrustSetpoint().norm(), 0.f);
	EXPECT_FLOAT_EQ(_control.getAccelerationSetpoint().norm(), 0.f);
}

TEST_F(PositionControlTest, AttitudeSetpointCarriesCurrentForceInterface)
{
	configureController();
	_control.setVelocityLimits(10.f, 0.4f, 10.f);
	_control.setInputSetpoint(Vector4f{0.f, 0.f, -10.f, 0.f});
	ASSERT_TRUE(_control.update(0.01f, true, true));

	vehicle_attitude_setpoint_s attitude_setpoint{};
	bool position_control_enabled = true;
	Vector4f manual_input{};
	_control.getAttitudeSetpoint(attitude_setpoint, position_control_enabled, manual_input);

	EXPECT_TRUE(PX4_ISFINITE(attitude_setpoint.thrust_body[0]));
	EXPECT_TRUE(PX4_ISFINITE(attitude_setpoint.thrust_body[1]));
	EXPECT_TRUE(PX4_ISFINITE(attitude_setpoint.thrust_body[2]));
	EXPECT_NEAR(attitude_setpoint.thrust_body[2], -3.2f, 1e-5f);
}
