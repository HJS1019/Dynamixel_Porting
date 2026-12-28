// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/trajectory_setpoint.h>

namespace palletrone
{
// No change to wire message layouts. This is the supported Palletrone subset.
inline bool positionMode(const offboard_control_mode_s &mode)
{
	return mode.position && !mode.velocity && !mode.acceleration && !mode.attitude
	       && !mode.body_rate && !mode.thrust_and_torque && !mode.direct_actuator;
}

inline bool recent(uint64_t stamp, uint64_t now, uint64_t timeout)
{
	// Allow 50 ms of clock-sync jitter, but never revive a zero/ancient timestamp.
	return stamp != 0 && timeout != 0 && (stamp > now ? stamp - now <= 50000 : now - stamp < timeout);
}

inline uint64_t translateTimestamp(uint64_t remote, int64_t offset)
{
	if (remote == 0) { return 0; }
	if (offset >= 0) { return remote > uint64_t(offset) ? remote - uint64_t(offset) : 0; }
	const uint64_t magnitude = uint64_t(-(offset + 1)) + 1;
	return UINT64_MAX - remote >= magnitude ? remote + magnitude : 0;
}

enum class OffboardResult : uint8_t {
	Inactive, Disarmed, WaitingForGoal, Active, HeartbeatLost, UnsupportedMode,
	InvalidPosition, InvalidYaw, UnsupportedFeedforward, StaleGoal, OutOfOrder,
	InvalidState, ReentryRequired
};

inline bool unused(float value) { return std::isnan(value) || (value >= 0.f && value <= 0.f); }

inline OffboardResult validate(const trajectory_setpoint_s &goal)
{
	for (int axis = 0; axis < 3; ++axis) {
		if (!std::isfinite(goal.position[axis])) { return OffboardResult::InvalidPosition; }
	}

	if (!std::isfinite(goal.yaw) && !std::isnan(goal.yaw)) { return OffboardResult::InvalidYaw; }

	for (int axis = 0; axis < 3; ++axis) {
		if (!unused(goal.velocity[axis]) || !unused(goal.acceleration[axis]) || !unused(goal.jerk[axis])) {
			return OffboardResult::UnsupportedFeedforward;
		}
	}

	return unused(goal.yawspeed) ? OffboardResult::Active : OffboardResult::UnsupportedFeedforward;
}

inline const char *resultName(OffboardResult result)
{
	switch (result) {
	case OffboardResult::Inactive: return "inactive";
	case OffboardResult::Disarmed: return "disarmed";
	case OffboardResult::WaitingForGoal: return "waiting for fresh DDS position";
	case OffboardResult::Active: return "position active";
	case OffboardResult::HeartbeatLost: return "heartbeat lost";
	case OffboardResult::UnsupportedMode: return "unsupported control mode";
	case OffboardResult::InvalidPosition: return "invalid XYZ";
	case OffboardResult::InvalidYaw: return "invalid yaw";
	case OffboardResult::UnsupportedFeedforward: return "unsupported feedforward";
	case OffboardResult::StaleGoal: return "stale/future/zero timestamp";
	case OffboardResult::OutOfOrder: return "out of order goal";
	case OffboardResult::InvalidState: return "invalid current pose/reset";
	case OffboardResult::ReentryRequired: return "explicit mode exit/reentry required";
	}

	return "unknown";
}
}
