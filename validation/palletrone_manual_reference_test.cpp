// SPDX-License-Identifier: BSD-3-Clause
#include "src/modules/mc_pos_control/ManualPositionReference.hpp"
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

using Reference = ManualPositionReference;
using Phase = Reference::Phase;
using matrix::Vector2f;
using matrix::Vector3f;

#define CHECK(expression) do { if (!(expression)) { \
	std::fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #expression); std::exit(1); } } while (0)

static bool near(float a, float b, float tolerance = 1e-4f) { return fabsf(a - b) <= tolerance; }

struct Rig {
	Reference ref;
	Reference::Input in;
	Reference::Config c;
	static constexpr float dt = 0.02f;
	Rig()
	{
		in.armed = in.enabled = in.rc_valid = true;
		in.landed = false;
		c.speed_xy = c.speed_back = c.speed_side = 2.f;
		c.accel_xy = 1.f;
		c.accel_up = c.accel_down = 0.4f;
	}
	void tick(int n = 1) { for (int i = 0; i < n; ++i) { ref.update(dt, in, c); } }
	void follow(int n)
	{
		for (int i = 0; i < n; ++i) {
			tick();
			in.velocity = ref.velocity();
			in.position = ref.position();
		}
	}
};

static void wider_center_deadzone()
{
	// All XYZ axes tolerate centered-stick noise, including the exact edge.
	for (float input : {-0.2f, -0.15f, 0.f, 0.15f, 0.2f}) {
		Rig r;
		r.in.position = {4.f, -3.f, -0.5f};
		r.in.pitch = r.in.roll = r.in.throttle = input;
		r.tick(100);
		CHECK(r.ref.xyPhase() == Phase::Hold && r.ref.zPhase() == Phase::Hold);
		CHECK((r.ref.position() - r.in.position).norm() == 0.f);
		CHECK(r.ref.velocity().norm() == 0.f);
	}
	Rig r;
	r.in.pitch = 0.201f;
	r.follow(100);
	CHECK(r.ref.xyPhase() == Phase::Move);
	CHECK(r.ref.velocity()(0) > 0.f && r.ref.velocity()(0) < 0.002f);
	CHECK(r.ref.zPhase() == Phase::Hold);
}

static void gentle_partial_stick_and_full_travel()
{
	// Expected steady speeds for the documented default response, measured
	// at the output of the actual reference generator (including its ramps).
	const float inputs[] = {0.2f, 0.25f, 0.5f, 0.8f, 1.f, 1.2f};
	const float speeds[] = {0.f, 0.05029297f, 0.36328125f, 1.10625f, 2.f, 2.f};
	for (unsigned i = 0; i < sizeof(inputs) / sizeof(inputs[0]); ++i) {
		for (int axis = 0; axis < 2; ++axis) {
			for (float sign : {-1.f, 1.f}) {
				Rig r;
				r.in.pitch = axis == 0 ? sign * inputs[i] : 0.f;
				r.in.roll = axis == 1 ? sign * inputs[i] : 0.f;
				r.follow(150);
				CHECK(near(r.ref.velocity()(axis), sign * speeds[i]));
				CHECK(near(r.ref.velocity()(1 - axis), 0.f));
				CHECK(near(r.ref.position()(2), 0.f));
			}
		}
	}
	// Existing independent smaller directional limits are still meaningful.
	Rig backward, sideways;
	backward.c.speed_back = 0.8f; backward.in.pitch = -1.f;
	sideways.c.speed_side = 1.2f; sideways.in.roll = 1.f;
	backward.follow(150); sideways.follow(150);
	CHECK(near(backward.ref.velocity()(0), -0.8f));
	CHECK(near(sideways.ref.velocity()(1), 1.2f));
}

static void expo_configuration_and_invalid_inputs()
{
	Rig linear, cubic;
	linear.c.expo_xy = 0.f; cubic.c.expo_xy = 1.f;
	linear.in.pitch = cubic.in.pitch = 0.5f;
	linear.follow(150); cubic.follow(150);
	CHECK(near(linear.ref.velocity()(0), 0.75f));
	CHECK(near(cubic.ref.velocity()(0), 0.10546875f));
	float previous = 0.f;
	for (int i = 0; i <= 100; ++i) {
		const float input = i * 0.01f;
		const float output = Reference::stick(input, 0.2f, 0.6f);
		CHECK(output >= previous && output <= 1.f);
		CHECK(near(Reference::stick(-input, 0.2f, 0.6f), -output));
		previous = output;
	}
	CHECK(Reference::stick(NAN, 0.2f, 0.6f) == 0.f);
	CHECK(Reference::stick(INFINITY, 0.2f, 0.6f) == 0.f);
	CHECK(Reference::stick(1.f, NAN, 0.6f) == 0.f);
	CHECK(Reference::stick(1.f, 1.f, 0.6f) == 0.f);
	CHECK(Reference::stick(1.f, 0.2f, NAN) == 0.f);
	// Invalid shaping configuration brakes an already moving XY reference.
	linear.c.expo_xy = NAN;
	linear.tick();
	CHECK(linear.ref.xyPhase() == Phase::Brake);
	CHECK(linear.ref.velocity().isAllFinite());
}

static void directions()
{
	const float yaw[] = {0.f, float(M_PI / 6), float(M_PI / 2)};
	const float forward[][2] = {{2.f, 0.f}, {1.7320508f, 1.f}, {0.f, 2.f}};
	const float right[][2] = {{0.f, 2.f}, {-1.f, 1.7320508f}, {-2.f, 0.f}};
	for (int angle = 0; angle < 3; ++angle) {
		for (int axis = 0; axis < 2; ++axis) {
			Rig r;
			r.in.yaw = yaw[angle];
			r.in.pitch = axis == 0 ? 1.f : 0.f;
			r.in.roll = axis == 1 ? 1.f : 0.f;
			r.follow(150);
			CHECK(near(r.ref.velocity()(0), axis == 0 ? forward[angle][0] : right[angle][0]));
			CHECK(near(r.ref.velocity()(1), axis == 0 ? forward[angle][1] : right[angle][1]));
			CHECK(near(r.ref.position()(2), 0.f));
		}
	}
}

static void continuous_motion_and_yaw()
{
	Rig r;
	r.in.pitch = 1.f;
	r.follow(150);
	const float before = r.ref.position()(0);
	r.follow(100);
	CHECK(near(r.ref.position()(0) - before, 4.f, 0.001f));
	const Vector3f position = r.ref.position();
	r.in.yaw = float(M_PI / 2);
	r.tick();
	CHECK((r.ref.position() - position).norm() < 0.05f); // no rotation of stored position
	CHECK(r.ref.velocity()(1) > 0.f);
}

static void acceleration_diagonal_and_release()
{
	Rig r;
	r.in.pitch = r.in.roll = 1.f;
	Vector3f old_velocity{}, old_position{};
	for (int i = 0; i < 300; ++i) {
		if (i == 150) { r.in.pitch = r.in.roll = 0.f; }
		r.tick();
		CHECK(Vector2f(r.ref.velocity().xy()).norm() <= 2.f + 1e-5f);
		CHECK(Vector2f((r.ref.velocity() - old_velocity).xy()).norm() <= 0.02001f);
		// Reference displacement is the integral of its ramped feedforward.
		if (r.ref.xyPhase() != Phase::Hold) {
			CHECK((r.ref.position() - old_position - (old_velocity + r.ref.velocity()) * 0.01f).norm() < 1e-5f);
		}
		old_velocity = r.ref.velocity(); old_position = r.ref.position();
		r.in.velocity = r.ref.velocity(); r.in.position = r.ref.position();
	}
	CHECK(r.ref.xyPhase() == Phase::Hold);
}

static void residual_velocity_and_disturbance()
{
	Rig r;
	r.in.pitch = 1.f;
	r.follow(150);
	// A release with centering error must brake as well as an exact zero.
	r.in.pitch = 0.15f;
	r.in.roll = -0.15f;
	const float release = r.in.position(0);
	// Deliberately lag the reference: the real vehicle is still travelling
	// after the reference ramp reaches zero. Hold must not capture yet.
	for (int i = 0; i < 130; ++i) {
		r.in.velocity(0) = 1.f;
		r.in.position(0) += 0.02f;
		r.tick();
		CHECK(r.ref.xyPhase() == Phase::Brake);
	}
	CHECK(near(r.ref.velocity()(0), 0.f));
	r.in.velocity.zero();
	r.tick(20);
	CHECK(r.ref.xyPhase() == Phase::Hold);
	CHECK(near(r.ref.position()(0), r.in.position(0)));
	CHECK(r.ref.position()(0) > release + 2.f);
	const Vector3f held = r.ref.position();
	r.in.position(0) += 3.f;
	r.in.position(2) -= 0.3f;
	r.in.velocity(0) = 0.7f;
	r.tick(100);
	CHECK((r.ref.position() - held).norm() < 1e-6f); // hold must resist an external disturbance
}

static void xy_z_independence()
{
	Rig a, b;
	a.in.throttle = b.in.throttle = 0.15f; // widened deadzone, including during XY motion
	for (int i = 0; i < 800; ++i) {
		b.in.pitch = i < 200 ? 1.f : 0.f;
		b.in.roll = i >= 100 && i < 400 ? -1.f : 0.f;
		b.in.velocity(0) = i < 500 ? 0.7f : 0.f;
		b.in.position(0) += b.in.velocity(0) * Rig::dt;
		a.tick(); b.tick();
		CHECK(near(a.ref.position()(2), b.ref.position()(2)));
		CHECK(near(a.ref.velocity()(2), b.ref.velocity()(2)));
		CHECK(a.ref.zPhase() == b.ref.zPhase());
	}
	// Both axes move; releasing XY cannot relatch the still-moving Z.
	a.in.throttle = b.in.throttle = 1.f;
	b.in.pitch = 1.f;
	for (int i = 0; i < 150; ++i) {
		if (i == 60) { b.in.pitch = 0.f; }
		a.follow(1); b.follow(1);
		CHECK(near(a.ref.position()(2), b.ref.position()(2)));
		CHECK(near(a.ref.velocity()(2), b.ref.velocity()(2)));
	}
	CHECK(b.ref.zPhase() == Phase::Move);
}

static void vertical_release_before_ceiling()
{
	Rig r;
	r.in.throttle = 1.f;
	r.follow(120);
	CHECK(r.ref.position()(2) < -0.3f && r.ref.position()(2) > -0.6f);
	r.in.pitch = 1.f; // Z release while XY remains active
	r.in.throttle = 0.f;
	const float release = r.in.position(2);
	for (int i = 0; i < 60; ++i) {
		r.in.velocity(2) = -0.15f;
		r.in.position(2) -= 0.003f;
		r.tick();
		CHECK(r.ref.zPhase() == Phase::Brake);
	}
	CHECK(near(r.ref.velocity()(2), 0.f));
	CHECK(r.ref.position()(2) > release - 0.06f); // only finite braking distance, not 1.5 m destination
	r.in.velocity(2) = 0.f;
	r.tick(20);
	CHECK(r.ref.zPhase() == Phase::Hold);
	CHECK(r.ref.xyPhase() == Phase::Move);
	const float hold = r.ref.position()(2);
	r.tick(500);
	CHECK(near(r.ref.position()(2), hold));
	CHECK(hold > -1.f);
}

static void height_and_tracking_envelopes()
{
	Rig r;
	r.in.throttle = 1.f;
	for (int i = 0; i < 1500; ++i) {
		r.follow(1);
		CHECK(r.ref.position()(2) >= -1.5001f);
	}
	CHECK(near(r.ref.position()(2), -1.5f, 0.002f));
	CHECK(near(r.ref.velocity()(2), 0.f));
	r.in.throttle = -1.f;
	for (int i = 0; i < 1500; ++i) {
		r.follow(1);
		CHECK(r.ref.position()(2) <= 0.0001f);
	}
	CHECK(near(r.ref.position()(2), 0.f, 0.002f));
	Rig stuck;
	stuck.in.pitch = stuck.in.throttle = 1.f;
	stuck.tick(1500);
	CHECK(stuck.ref.position()(0) <= 2.001f);
	CHECK(stuck.ref.position()(2) >= -0.501f);
	CHECK(stuck.ref.velocity().norm() < 0.002f);
}

static void arm_mode_and_land_transitions()
{
	Rig r;
	r.in.armed = false; r.in.pitch = r.in.throttle = 1.f;
	r.tick(300);
	CHECK(r.ref.xyPhase() == Phase::Disabled && r.ref.zPhase() == Phase::Disabled);
	CHECK(r.ref.velocity().norm() == 0.f);
	r.in.position = {4.f, 5.f, -2.f}; r.in.armed = true;
	r.tick();
	CHECK(near(r.ref.originZ(), -2.f));
	CHECK(r.ref.position()(0) >= 4.f && r.ref.position()(2) <= -2.f);
	r.follow(100);
	r.in.enabled = false; r.tick(100); // AUTO or Altitude owns the output now
	CHECK(r.ref.xyPhase() == Phase::Disabled);
	r.in.position = {20.f, 30.f, -4.f}; r.in.velocity.zero();
	r.in.pitch = r.in.throttle = 0.f; r.in.enabled = true; r.tick(20);
	CHECK(near(r.ref.position()(0), 20.f));
	CHECK(near(r.ref.position()(2), -4.f)); // entry above ceiling causes no descent
	CHECK(near(r.ref.originZ(), -2.f));
	r.in.landed = true; r.in.position(2) -= 0.2f; r.tick(20);
	CHECK(near(r.ref.position()(2), -4.f)); // landed alone cannot relatch Z
	r.in.landed = false; r.tick(20);
	CHECK(near(r.ref.position()(2), -4.f));
	r.in.armed = false; r.tick(); r.in.position(2) = -8.f;
	r.in.armed = true; r.tick();
	CHECK(near(r.ref.originZ(), -8.f));
	CHECK(near(r.ref.position()(2), -8.f));
}

static void rc_loss_recovery_and_invalid_states()
{
	CHECK(Reference::fresh(true, 100, 499999, 0.5f));
	CHECK(!Reference::fresh(true, 100, 500100, 0.5f));
	CHECK(!Reference::fresh(false, 100, 101, 0.5f));
	CHECK(!Reference::fresh(true, 0, 101, 0.5f));
	CHECK(!Reference::fresh(true, 102, 101, 0.5f));
	CHECK(Reference::stick(0.05f, 0.1f) == 0.f);
	CHECK(Reference::stick(NAN, 0.1f) == 0.f);
	Rig r;
	r.in.pitch = r.in.throttle = 1.f; r.follow(100);
	r.in.rc_valid = false; r.tick();
	CHECK(r.ref.xyPhase() == Phase::Brake && r.ref.zPhase() == Phase::Brake);
	r.in.rc_valid = true; r.tick();
	CHECK(r.ref.xyPhase() == Phase::Move && r.ref.zPhase() == Phase::Move);
	r.in.velocity(0) = NAN; r.in.throttle = 0.f; r.tick();
	CHECK(r.ref.xyPhase() == Phase::Disabled);
	CHECK(r.ref.zPhase() == Phase::Brake);
	r.in.velocity(0) = 0.f; r.in.position(0) = 25.f; r.tick();
	CHECK(r.ref.position()(0) >= 25.f);
	r.in.position(2) = NAN; r.tick();
	CHECK(r.ref.zPhase() == Phase::Disabled);
	CHECK(r.ref.xyPhase() == Phase::Move);
	r.in.position(2) = -0.5f; r.tick();
	CHECK(std::isfinite(r.ref.position()(2)));
	const Vector3f held = r.ref.position();
	r.ref.update(NAN, r.in, r.c);
	CHECK(r.ref.xyPhase() == Phase::Disabled && r.ref.zPhase() == Phase::Disabled);
	CHECK((r.ref.position() - held).norm() == 0.f);
	r.in.yaw = NAN; r.tick();
	CHECK(r.ref.xyPhase() == Phase::Disabled);
	CHECK(r.ref.zPhase() != Phase::Disabled);
}

static void variable_period_reversal_and_ground()
{
	Rig r;
	r.in.landed = true;
	r.in.pitch = r.in.roll = r.in.throttle = 1.f;
	r.tick(20);
	CHECK(r.ref.xyPhase() == Phase::Hold);
	CHECK(r.ref.zPhase() == Phase::Move); // landed must still allow an upward request
	r.in.landed = false;
	Vector3f previous = r.ref.velocity();
	for (int i = 0; i < 1000; ++i) {
		const float dt = i % 2 ? 0.002f : 0.04f;
		if (i == 400) { r.in.pitch = r.in.roll = r.in.throttle = -1.f; }
		r.ref.update(dt, r.in, r.c);
		CHECK(Vector2f((r.ref.velocity() - previous).xy()).norm() <= r.c.accel_xy * dt + 1e-5f);
		CHECK(fabsf(r.ref.velocity()(2) - previous(2)) <= 0.4f * dt + 1e-5f);
		CHECK(Vector2f(r.ref.velocity().xy()).norm() <= 2.0001f);
		CHECK(r.ref.position()(2) >= -1.5001f && r.ref.position()(2) <= 0.0001f);
		previous = r.ref.velocity(); r.in.velocity = previous; r.in.position = r.ref.position();
	}
}

static void estimator_reset()
{
	Rig r;
	r.in.pitch = r.in.throttle = 1.f; r.follow(100);
	const Vector3f before = r.ref.position();
	const Vector3f velocity = r.ref.velocity();
	r.ref.resetXY({12.f, -7.f}); r.ref.resetZ(3.f);
	r.in.position += Vector3f{12.f, -7.f, 3.f};
	CHECK((r.ref.position() - before - Vector3f{12.f, -7.f, 3.f}).norm() < 1e-5f);
	CHECK((r.ref.velocity() - velocity).norm() == 0.f);
	CHECK(near(r.ref.originZ(), 3.f));
	r.follow(1500);
	CHECK(near(r.ref.position()(2), 1.5f, 0.002f)); // shifted height ceiling
	r.ref.resetXY({NAN, 0.f}); r.ref.resetZ(NAN);
	r.in.pitch = r.in.throttle = 0.f; r.in.velocity.zero(); r.tick();
	CHECK(r.ref.position().isAllFinite());
}

int main()
{
	struct Test { const char *name; void (*run)(); } tests[] = {
		{"wider XYZ center deadzone and continuous edge", wider_center_deadzone},
		{"gentle partial XY sticks and full travel speed", gentle_partial_stick_and_full_travel},
		{"configurable expo and invalid input braking", expo_configuration_and_invalid_inputs},
		{"yaw 0/30/90 and forward/right", directions},
		{"continuous motion and yaw changes", continuous_motion_and_yaw},
		{"acceleration, diagonal speed and release", acceleration_diagonal_and_release},
		{"residual velocity, brake/hold and disturbances", residual_velocity_and_disturbance},
		{"independent XY/Z motion and release", xy_z_independence},
		{"Z release before the height ceiling", vertical_release_before_ceiling},
		{"height and tracking envelopes", height_and_tracking_envelopes},
		{"arm, modes, rearm and landed", arm_mode_and_land_transitions},
		{"RC loss/recovery and invalid states", rc_loss_recovery_and_invalid_states},
		{"EKF translations and invalid resets", estimator_reset},
		{"variable dt, reversals and ground takeoff input", variable_period_reversal_and_ground},
	};
	for (const auto &test : tests) { test.run(); std::printf("PASS %s\n", test.name); }
}
