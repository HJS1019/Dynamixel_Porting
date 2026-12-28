// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <lib/palletrone/OffboardPositionPolicy.hpp>
#include <matrix/matrix/math.hpp>

/** DDS-only absolute local NED reference, independent of RC/AUTO producers.
 * No goal-stream watchdog after acceptance: OffboardControlMode is the heartbeat.
 */
class OffboardPositionReference
{
public:
	using Result = palletrone::OffboardResult;
	static constexpr uint64_t GOAL_ACCEPT_TIMEOUT = 1000000; // entry/new messages only

	void update(uint64_t now, bool offboard, bool armed, const matrix::Vector4f &current_pose,
		    const offboard_control_mode_s &heartbeat, uint64_t heartbeat_timeout,
		    const trajectory_setpoint_s *new_goal = nullptr)
	{
		const bool entering = offboard && !_was_offboard;
		const bool leaving = !offboard && _was_offboard;
		const bool disarming = !armed && _was_armed;
		const bool arming = armed && !_was_armed;
		_was_offboard = offboard;
		_was_armed = armed;

		if (leaving || disarming) {
			_min_timestamp = now;
			_cached = false;
			_accepted = false;
			_ready = false;
			_hold = false;
			_locked = false;
		}

		if (entering || arming) {
			_ready = false;
			_accepted = false;
			_hold = false;
			_applied_timestamp = 0;
			_result = Result::WaitingForGoal;
		}

		Result received = Result::Inactive;

		if (new_goal) {
			received = palletrone::validate(*new_goal);

			if (!palletrone::recent(new_goal->timestamp, now, GOAL_ACCEPT_TIMEOUT)
			    || new_goal->timestamp <= _min_timestamp) {
				received = Result::StaleGoal;

			} else if (new_goal->timestamp <= _received_timestamp) {
				received = Result::OutOfOrder;
			}

			if (received == Result::Active) {
				_candidate = *new_goal;
				_cached = true;
				_received_timestamp = new_goal->timestamp;

			} else {
				_cached = false;
				++_rejected;
			}
		}

		if (!offboard) {
			_result = Result::Inactive;
			_ready = _accepted = false;
			return;
		}

		if (!armed) {
			_result = Result::Disarmed;
			_ready = current_pose.isAllFinite();
			if (_ready) { _pose = current_pose; }
			_accepted = false;
			return;
		}

		// A finite entry heading is required even for a NaN-yaw first command.
		if (!_ready) {
			if (!current_pose.isAllFinite()) {
				_result = Result::InvalidState;
				return;
			}

			_pose = current_pose;
			_ready = true;
			_hold = true;
		}

		const bool supported = palletrone::positionMode(heartbeat);
		const bool alive = palletrone::recent(heartbeat.timestamp, now, heartbeat_timeout);

		if (!supported || !alive) {
			hold(current_pose);
			_locked = true;
			_cached = false;
			_result = supported ? Result::HeartbeatLost : Result::UnsupportedMode;
			return;
		}

		if (_locked) {
			_result = Result::ReentryRequired;
			return;
		}

		if (new_goal && received != Result::Active) {
			hold(current_pose);
			_result = received;
			return;
		}

		if (_cached && _candidate.timestamp > _applied_timestamp) {
			if (!palletrone::recent(_candidate.timestamp, now, GOAL_ACCEPT_TIMEOUT)) {
				_cached = false;
				_result = Result::StaleGoal;
				return;
			}

			for (int axis = 0; axis < 3; ++axis) { _pose(axis) = _candidate.position[axis]; }
			if (std::isfinite(_candidate.yaw)) { _pose(3) = _candidate.yaw; }
			_applied_timestamp = _candidate.timestamp;
			_accepted = true;
			_hold = false;
			_result = Result::Active;
		}
	}

	void reset(uint64_t reset_time, const matrix::Vector3f &delta_position, float delta_heading)
	{
		// Stored goals move once with the estimator; a new post-reset command
		// is already in the new frame and is never shifted a second time.
		_min_timestamp = reset_time > _min_timestamp ? reset_time : _min_timestamp;
		_cached = false;

		if (!delta_position.isAllFinite() || !std::isfinite(delta_heading)) {
			_ready = _accepted = _hold = false;
			_result = Result::InvalidState;
			return;
		}

		if (_ready) {
			for (int axis = 0; axis < 3; ++axis) { _pose(axis) += delta_position(axis); }
			_pose(3) = matrix::wrap_pi(_pose(3) + delta_heading);
		}
	}

	bool ready() const { return _ready; }
	bool accepted() const { return _accepted; }
	bool getSetpoint(matrix::Vector4f &pose, matrix::Vector4f &velocity_ff) const
	{
		if (!_ready) { return false; }
		pose = _pose;
		velocity_ff.zero();
		return true;
	}
	bool wantsTakeoff(float current_z) const
	{
		return _accepted && std::isfinite(current_z) && _pose(2) < current_z - 0.05f;
	}
	const matrix::Vector4f &pose() const { return _pose; }
	Result result() const { return _result; }
	uint32_t rejected() const { return _rejected; }
	uint64_t goalTimestamp() const { return _applied_timestamp; }

private:
	void hold(const matrix::Vector4f &current)
	{
		if (!current.isAllFinite()) {
			_ready = _accepted = _hold = false;
			return;
		}

		// Do not chase current position on repeated bad packets. Keep the last
		// valid yaw, and latch XYZ once on the transition into error hold.
		if (!_hold && current.isAllFinite()) {
			for (int axis = 0; axis < 3; ++axis) { _pose(axis) = current(axis); }
			_hold = true;
		}
		_accepted = false;
	}

	matrix::Vector4f _pose{};
	trajectory_setpoint_s _candidate{};
	bool _cached{false}, _ready{false}, _accepted{false}, _hold{false}, _locked{false};
	bool _was_offboard{false}, _was_armed{false};
	uint64_t _min_timestamp{0}, _received_timestamp{0}, _applied_timestamp{0};
	uint32_t _rejected{0};
	Result _result{Result::Inactive};
};
