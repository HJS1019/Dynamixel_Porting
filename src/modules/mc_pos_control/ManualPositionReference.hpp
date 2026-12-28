// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <matrix/matrix/math.hpp>
#include <mathlib/math/Functions.hpp>
#include <cmath>
#include <cstdint>

/** Palletrone manual reference generator. All stored states are local NED.
 * No uORB, clock, actuator or parameter dependencies: also used by the host tests.
 */
class ManualPositionReference
{
public:

	enum class Phase : uint8_t { Disabled, Move, Brake, Hold };

	struct Config {
		float speed_xy{2.f}, speed_back{2.f}, speed_side{2.f};
		float speed_up{0.2f}, speed_down{0.2f};
		float accel_xy{15.f}, accel_up{15.f}, accel_down{15.f};
		float deadzone{0.2f}, expo_xy{0.6f}, error_xy{2.f}, height{1.5f}, stop_speed{0.05f};
	};

	struct Input {
		matrix::Vector3f position{}, velocity{};
		float yaw{0.f};
		float pitch{0.f}, roll{0.f}, throttle{0.f};
		bool armed{false}, enabled{false}, landed{true}, rc_valid{false};
	};

	static bool fresh(bool valid, uint64_t sample, uint64_t now, float timeout_s)
	{
		return valid && sample != 0 && now >= sample && std::isfinite(timeout_s)
		       && timeout_s > 0.f && double(now - sample) < double(timeout_s) * 1e6;
	}

	static float stick(float value, float deadzone, float expo = 0.f)
	{
		if (!std::isfinite(value) || !std::isfinite(deadzone) || !std::isfinite(expo) || deadzone >= 1.f) { return 0.f; }

		value = clamp(value, -1.f, 1.f);
		deadzone = clamp(deadzone, 0.f, 1.f);
		const float normalized = fabsf(value) <= deadzone ? 0.f
					 : copysignf((fabsf(value) - deadzone) / (1.f - deadzone), value);
		// Same linear/cubic blend as PX4 Sticks. Z remains linear outside the
		// deadzone; only XY requests the MPC_XY_MAN_EXPO shaping.
		return math::expo(normalized, expo);
	}

	void update(float dt, const Input &in, const Config &c)
	{
		// Capture the arm-height reference even if arming in another mode.
		if (!in.armed || !_was_armed) { _origin_z = NAN; }
		_was_armed = in.armed;

		if (std::isfinite(in.position(2)) && !std::isfinite(_origin_z)) { _origin_z = in.position(2); }

		const bool enabled = in.armed && in.enabled && std::isfinite(dt) && dt > 0.f && dt <= MAX_DT;
		const bool valid_xy = matrix::Vector2f(in.position.xy()).isAllFinite() && matrix::Vector2f(in.velocity.xy()).isAllFinite()
				     && std::isfinite(in.yaw);
		const bool valid_z = std::isfinite(in.position(2)) && std::isfinite(in.velocity(2));

		if (enabled && valid_xy) {
			updateXY(dt, in, c);

		} else {
			_xy = Phase::Disabled;
			_velocity(0) = _velocity(1) = 0.f;
		}

		if (enabled && valid_z) {
			updateZ(dt, in, c);

		} else {
			_z = Phase::Disabled;
			_velocity(2) = 0.f;
		}
	}

	void resetXY(const matrix::Vector2f &delta)
	{
		if (delta.isAllFinite()) { _position.xy() += delta; }
		else { _xy = Phase::Disabled; }
	}

	void resetZ(float delta)
	{
		if (std::isfinite(delta)) {
			_position(2) += delta;
			_origin_z += delta;
			_ceiling_z += delta;
			_floor_z += delta;

		} else {
			_z = Phase::Disabled;
			_origin_z = NAN;
		}
	}

	// Velocity resets are estimator corrections, not vehicle accelerations. The
	// reference velocity is already expressed in local NED and must not jump.
	const matrix::Vector3f &position() const { return _position; }
	const matrix::Vector3f &velocity() const { return _velocity; }
	Phase xyPhase() const { return _xy; }
	Phase zPhase() const { return _z; }
	float originZ() const { return _origin_z; }

private:

	static float clamp(float x, float low, float high) { return fminf(fmaxf(x, low), high); }
	static float positive(float x) { return fmaxf(x, 0.f); }
	static matrix::Vector2f limit(matrix::Vector2f v, float magnitude)
	{
		const float norm = v.norm();
		return norm > magnitude && norm > 0.f ? v * (magnitude / norm) : v;
	}

	// Conservative discrete stopping-distance limit, including one full update
	// before deceleration. Avoids reaching a boundary with nonzero feedforward.
	static constexpr float MAX_DT = 0.1f;
	static float approachSpeed(float distance, float accel)
	{
		// Reserve the longest accepted step, not the current step: the next
		// estimator update can arrive later and still must brake before the edge.
		const float adt = accel * MAX_DT;
		return positive(sqrtf(adt * adt + 2.f * accel * positive(distance)) - adt);
	}

	void updateXY(float dt, const Input &in, const Config &c)
	{
		matrix::Vector2f command{};

		if (in.rc_valid && !in.landed) {
			command = limit({stick(in.pitch, c.deadzone, c.expo_xy), stick(in.roll, c.deadzone, c.expo_xy)}, 1.f);
		}

		const bool moving = command.norm_squared() > 0.f;

		if (_xy == Phase::Disabled) {
			_position.xy() = in.position.xy();
			_velocity.xy() = in.velocity.xy();
			_xy = Phase::Brake;
			_xy_settled = 0.f;
		}

		if (moving && _xy == Phase::Brake) {
			// Discard the old braking trajectory on re-engagement, once only.
			_position.xy() = in.position.xy();
		}

		if (moving) { _xy = Phase::Move; }
		else if (_xy == Phase::Move) { _xy = Phase::Brake; }

		if (_xy == Phase::Hold) { return; }

		command(0) *= positive(command(0) < 0.f ? c.speed_back : c.speed_xy);
		command(1) *= positive(c.speed_side);
		const float cy = cosf(in.yaw), sy = sinf(in.yaw);
		matrix::Vector2f target{cy * command(0) - sy * command(1), sy * command(0) + cy * command(1)};
		target = limit(target, positive(c.speed_xy));
		const float accel = fmaxf(c.accel_xy, 0.01f);

		if (moving) {
			const matrix::Vector2f error = matrix::Vector2f(_position.xy()) - matrix::Vector2f(in.position.xy());

			if (error.dot(target) > 0.f) {
				target = limit(target, approachSpeed(positive(c.error_xy) - error.norm(), accel));
			}
		}

		const matrix::Vector2f old = _velocity.xy();
		_velocity.xy() = old + limit(target - old, accel * dt);
		_position.xy() += (old + matrix::Vector2f(_velocity.xy())) * (0.5f * dt);

		if (_xy == Phase::Brake && matrix::Vector2f(_velocity.xy()).norm() < 1e-4f
		    && matrix::Vector2f(in.velocity.xy()).norm() <= positive(c.stop_speed)) {
			_xy_settled += dt;

			if (_xy_settled >= 0.3f) {
				_position.xy() = in.position.xy();
				_velocity(0) = _velocity(1) = 0.f;
				_xy = Phase::Hold;
			}

		} else { _xy_settled = 0.f; }
	}

	void updateZ(float dt, const Input &in, const Config &c)
	{
		float command = in.rc_valid ? -stick(in.throttle, c.deadzone) : 0.f;

		if (in.landed && command > 0.f) { command = 0.f; }

		const bool moving = fabsf(command) > 0.f;

		if (_z == Phase::Disabled) {
			_position(2) = in.position(2);
			_velocity(2) = in.velocity(2);
			// Entering outside the envelope must not command a jump back into it.
			_ceiling_z = fminf(_origin_z - positive(c.height), in.position(2));
			_floor_z = fmaxf(_origin_z, in.position(2));
			_z = Phase::Brake;
			_z_settled = 0.f;
		}

		if (moving && _z == Phase::Brake) { _position(2) = in.position(2); }

		if (moving) { _z = Phase::Move; }
		else if (_z == Phase::Move) { _z = Phase::Brake; }

		if (_z == Phase::Hold) { return; }

		float target = command * positive(command < 0.f ? c.speed_up : c.speed_down);
		const float up = fmaxf(c.accel_up, 0.01f), down = fmaxf(c.accel_down, 0.01f);

		if (moving) {
			// Retain the existing 0.5 m Z tracking-error envelope. Slow the
			// trajectory before its edge, rather than clipping position alone.
			if (target < 0.f) {
				const float distance = fminf(_position(2) - _ceiling_z, _position(2) - in.position(2) + 0.5f);
				target = fmaxf(target, -approachSpeed(distance, down));

			} else if (target > 0.f) {
				const float distance = fminf(_floor_z - _position(2), in.position(2) + 0.5f - _position(2));
				target = fminf(target, approachSpeed(distance, up));
			}
		}

		const float old = _velocity(2);
		_velocity(2) += clamp(target - old, -up * dt, down * dt);
		_position(2) += (old + _velocity(2)) * (0.5f * dt);

		if (_z == Phase::Brake && fabsf(_velocity(2)) < 1e-4f && fabsf(in.velocity(2)) <= positive(c.stop_speed)) {
			_z_settled += dt;

			if (_z_settled >= 0.3f) {
				_position(2) = in.position(2);
				_velocity(2) = 0.f;
				_z = Phase::Hold;
			}

		} else { _z_settled = 0.f; }
	}

	matrix::Vector3f _position{}, _velocity{};
	Phase _xy{Phase::Disabled}, _z{Phase::Disabled};
	float _origin_z{NAN}, _ceiling_z{NAN}, _floor_z{NAN};
	float _xy_settled{0.f}, _z_settled{0.f};
	bool _was_armed{false};
};
