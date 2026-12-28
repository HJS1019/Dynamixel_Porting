// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include <modules/commander/ModeUtil/control_mode.hpp>
#include <uORB/topics/vehicle_status.h>

TEST(PalletroneModes, PositionAndAltitudeSelectDifferentHorizontalControl)
{
	vehicle_control_mode_s position{}, altitude{};
	offboard_control_mode_s offboard{};
	mode_util::getVehicleControlMode(vehicle_status_s::NAVIGATION_STATE_POSCTL,
					vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, offboard, position);
	mode_util::getVehicleControlMode(vehicle_status_s::NAVIGATION_STATE_ALTCTL,
					vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, offboard, altitude);
	EXPECT_TRUE(position.flag_control_manual_enabled);
	EXPECT_TRUE(position.flag_control_position_enabled);
	EXPECT_TRUE(position.flag_control_altitude_enabled);
	EXPECT_TRUE(altitude.flag_control_manual_enabled);
	EXPECT_FALSE(altitude.flag_control_position_enabled);
	EXPECT_TRUE(altitude.flag_control_altitude_enabled);
}

TEST(PalletroneModes, AutoMissionTakeoffHoldLandRemainNonManual)
{
	const uint8_t modes[] = {vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION,
				vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF,
				vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER,
				vehicle_status_s::NAVIGATION_STATE_AUTO_LAND};
	for (uint8_t mode : modes) {
		vehicle_control_mode_s control{};
		offboard_control_mode_s offboard{};
		mode_util::getVehicleControlMode(mode, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, offboard, control);
		EXPECT_FALSE(control.flag_control_manual_enabled);
		EXPECT_TRUE(control.flag_control_auto_enabled);
		EXPECT_TRUE(control.flag_control_position_enabled);
		EXPECT_TRUE(control.flag_control_altitude_enabled);
	}
}
