/****************************************************************************
 *
 *   Copyright (C) 2019 PX4 Development Team. All rights reserved.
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

/**
 * @file ControlAllocationPseudoInverseTest.cpp
 *
 * Tests for Control Allocation Algorithms
 *
 * @author Julien Lecoeur <julien.lecoeur@gmail.com>
 */

#include <gtest/gtest.h>
#include <ControlAllocationPseudoInverse.hpp>

using namespace matrix;

TEST(ControlAllocationTest, AllZeroCase)
{
	ControlAllocationPseudoInverse method;

	matrix::Vector<float, 6> control_sp;
	matrix::Vector<float, 6> control_allocated;
	matrix::Vector<float, 6> control_allocated_expected;
	matrix::Matrix<float, 6, 16> effectiveness;
	matrix::Vector<float, 16> actuator_sp;
	matrix::Vector<float, 16> actuator_trim;
	matrix::Vector<float, 16> linearization_point;
	matrix::Vector<float, 16> actuator_sp_expected;

	method.setEffectivenessMatrix(effectiveness, actuator_trim, linearization_point, 16, false);
	method.setControlSetpoint(control_sp);
	method.allocate();
	method.clipActuatorSetpoint();
	actuator_sp = method.getActuatorSetpoint();
	control_allocated_expected = method.getAllocatedControl();

	EXPECT_EQ(actuator_sp, actuator_sp_expected);
	EXPECT_EQ(control_allocated, control_allocated_expected);
}

TEST(ControlAllocationMetricTest, AllZeroCase)
{
	ControlAllocationPseudoInverse method;

	matrix::Vector<float, 6> control_sp;
	matrix::Vector<float, 6> control_allocated;
	matrix::Vector<float, 6> control_allocated_expected;
	matrix::Matrix<float, 6, 16> effectiveness;
	matrix::Vector<float, 16> actuator_sp;
	matrix::Vector<float, 16> actuator_trim;
	matrix::Vector<float, 16> linearization_point;
	matrix::Vector<float, 16> actuator_sp_expected;

	method.setMetricAllocation(true);
	method.setEffectivenessMatrix(effectiveness, actuator_trim, linearization_point, 16, false);
	method.setControlSetpoint(control_sp);
	method.allocate();
	actuator_sp = method.getActuatorSetpoint();
	control_allocated_expected = method.getAllocatedControl();

	EXPECT_EQ(actuator_sp, actuator_sp_expected);
	EXPECT_EQ(control_allocated, control_allocated_expected);
}

namespace
{

// Surveyed hexarotor; rows roll/pitch/yaw/thrust xyz, one column per rotor
constexpr float kSurveyedHexarotor[6][6] = {
	{-5.947500f,  5.934500f,  2.964000f, -2.853500f, -2.990000f,  2.840500f},
	{ 0.071500f,  0.071500f,  5.063500f, -4.972500f,  5.063500f, -4.972500f},
	{-0.325000f,  0.325000f, -0.325000f,  0.325000f,  0.325000f, -0.325000f},
	{ 0.f,        0.f,        0.f,        0.f,        0.f,        0.f},
	{ 0.f,        0.f,        0.f,        0.f,        0.f,        0.f},
	{-6.500000f, -6.500000f, -6.500000f, -6.500000f, -6.500000f, -6.500000f}
};

Matrix<float, 6, 16> surveyedHexarotor(uint16_t stopped_mask)
{
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();

	for (int i = 0; i < 6; i++) {
		if (stopped_mask & (1u << i)) {
			continue;
		}

		for (int axis = 0; axis < 6; axis++) {
			effectiveness(axis, i) = kSurveyedHexarotor[axis][i];
		}
	}

	return effectiveness;
}

struct Rotor {
	float px;
	float py;
	float km;
};

// upward rotors as in ActuatorEffectivenessRotors
Matrix<float, 6, 16> planarRotors(const Rotor *rotors, int count, uint16_t stopped_mask = 0)
{
	constexpr float ct = 6.5f;
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();

	for (int i = 0; i < count; i++) {
		if (stopped_mask & (1u << i)) {
			continue;
		}

		effectiveness(0, i) = -ct * rotors[i].py;
		effectiveness(1, i) = ct * rotors[i].px;
		effectiveness(2, i) = ct * rotors[i].km;
		effectiveness(5, i) = -ct;
	}

	return effectiveness;
}

// In-tree geometries 4001_quad_x, 6001_hexa_x, 8001_octo_x
constexpr Rotor kQuadX[] = {{1.f, 1.f, 0.05f}, {-1.f, -1.f, 0.05f}, {1.f, -1.f, -0.05f}, {-1.f, 1.f, -0.05f}};
constexpr Rotor kHexaX[] = {{0.f, 0.5f, -0.05f}, {0.f, -0.5f, 0.05f}, {0.43f, -0.25f, -0.05f},
	{-0.43f, 0.25f, 0.05f}, {0.43f, 0.25f, 0.05f}, {-0.43f, -0.25f, -0.05f}
};
constexpr Rotor kOctoX[] = {{0.46f, 0.19f, -0.05f}, {-0.46f, -0.19f, -0.05f}, {0.19f, 0.46f, 0.05f},
	{-0.46f, 0.19f, 0.05f}, {0.46f, -0.19f, 0.05f}, {-0.19f, -0.46f, 0.05f}, {0.19f, -0.46f, -0.05f},
	{-0.19f, 0.46f, -0.05f}
};

// rotors with declared axes (ax, ay, -1) normalized, as in ActuatorEffectivenessRotors; moment = ct * (p x a) - ct * km * a
Matrix<float, 6, 16> tiltedRotors(const Rotor *rotors, const float (*tilt_xy)[2], int count, uint16_t stopped_mask = 0)
{
	constexpr float ct = 6.5f;
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();

	for (int i = 0; i < count; i++) {
		if (stopped_mask & (1u << i)) {
			continue;
		}

		const Vector3f axis = Vector3f(tilt_xy[i][0], tilt_xy[i][1], -1.f).normalized();
		const Vector3f position(rotors[i].px, rotors[i].py, 0.f);
		const Vector3f moment = ct * position.cross(axis) - ct * rotors[i].km * axis;

		for (int j = 0; j < 3; j++) {
			effectiveness(j, i) = moment(j);
			effectiveness(3 + j, i) = ct * axis(j);
		}
	}

	// ControlAllocator::update_effectiveness_matrix_if_needed() clears every row whose entries are all <= 0.05 before the allocation sees it,
	// so only matrices that survive this step are ones flight code can produce
	for (int axis = 0; axis < 6; axis++) {
		bool all_entries_small = true;

		for (int i = 0; i < 16; i++) {
			if (fabsf(effectiveness(axis, i)) > 0.05f) {
				all_entries_small = false;
			}
		}

		if (all_entries_small) {
			effectiveness.row(axis) = 0.f;
		}
	}

	return effectiveness;
}

// rotors canted by cant_deg about the line from the center to the rotor, to the side that adds to the yaw torque of the
// rotor drag (as an intentional design)
Matrix<float, 6, 16> tiltedCant(const Rotor *rotors, int count, float cant_deg)
{
	float tilt_xy[8][2];

	for (int i = 0; i < count; i++) {
		const float r = sqrtf(rotors[i].px * rotors[i].px + rotors[i].py * rotors[i].py);
		const float sign = (rotors[i].km > 0.f) ? 1.f : -1.f;
		const float t = tanf(cant_deg * static_cast<float>(M_PI) / 180.f) * sign;
		// perpendicular to the arm
		tilt_xy[i][0] = -rotors[i].py / r * t;
		tilt_xy[i][1] = rotors[i].px / r * t;
	}

	return tiltedRotors(rotors, tilt_xy, count);
}

// declared axes tilted by about 0.8 to 1.2 deg in different directions (mounting errors, not a design); with a thrust
// coefficient of 6.5 a row survives the 0.05 step of the control allocator from about 0.44 deg
constexpr float kMountingError[8][2] = {
	{0.0175f, -0.010f}, {-0.0075f, 0.015f}, {0.0125f, 0.0125f}, {-0.015f, -0.005f},
	{0.005f, 0.0175f}, {-0.0125f, 0.0075f}, {0.010f, -0.015f}, {-0.0175f, -0.0125f}
};

void setRotor(Matrix<float, 6, 16> &effectiveness, int i, const Vector3f &position, const Vector3f &axis_direction, float thrust,
	      float km)
{
	const Vector3f axis = axis_direction.normalized();
	const Vector3f moment = thrust * position.cross(axis) - thrust * km * axis;

	for (int j = 0; j < 3; j++) {
		effectiveness(j, i) = moment(j);
		effectiveness(3 + j, i) = thrust * axis(j);
	}
}

} // namespace

TEST(ControlAllocationPseudoInverseTest, DropDependentAxesKeepsIndependentGeometries)
{
	const Matrix<float, 6, 16> independent[] = {
		planarRotors(kQuadX, 4),
		planarRotors(kHexaX, 6),
		planarRotors(kOctoX, 8),
		surveyedHexarotor(0),
		surveyedHexarotor(1u << 0),		// one motor removed: still rank 4
		planarRotors(kHexaX, 6, 1u << 2),
		planarRotors(kOctoX, 8, (1u << 0) | (1u << 1)),
	};

	for (const auto &original : independent) {
		Matrix<float, 6, 16> effectiveness = original;
		EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness), 0);
		EXPECT_EQ(effectiveness, original);
	}
}

TEST(ControlAllocationPseudoInverseTest, DropDependentAxesDropsYawCollinearWithRoll)
{
	// motor and its opposite stopped: roll and yaw collinear, yaw must go, never roll
	const Matrix<float, 6, 16> reduced[] = {
		surveyedHexarotor((1u << 0) | (1u << 1)),
		surveyedHexarotor((1u << 2) | (1u << 3)),
		surveyedHexarotor((1u << 4) | (1u << 5)),
		planarRotors(kHexaX, 6, (1u << 0) | (1u << 1)),
		planarRotors(kHexaX, 6, (1u << 2) | (1u << 3)),
	};

	for (const auto &original : reduced) {
		Matrix<float, 6, 16> effectiveness = original;
		const uint8_t dropped = ControlAllocationPseudoInverse::dropDependentAxes(effectiveness);
		EXPECT_EQ(dropped, 1u << ControlAllocation::YAW);

		for (int axis = 0; axis < 6; axis++) {
			for (int i = 0; i < 16; i++) {
				const float expected = (axis == ControlAllocation::YAW) ? 0.f : original(axis, i);
				EXPECT_FLOAT_EQ(effectiveness(axis, i), expected);
			}
		}
	}
}

TEST(ControlAllocationPseudoInverseTest, DroppedAxisIsUnallocatedOthersExact)
{
	ControlAllocationPseudoInverse method;
	Vector<float, 16> actuator_trim;
	Vector<float, 16> linearization_point;

	method.setEffectivenessMatrix(surveyedHexarotor((1u << 0) | (1u << 1)), actuator_trim, linearization_point,
				      16, false);
	EXPECT_EQ(method.getDroppedAxes(), 1u << ControlAllocation::YAW);

	// yaw demand has nothing to act on
	Vector<float, 6> control_sp;
	control_sp(ControlAllocation::YAW) = 1.f;
	method.setControlSetpoint(control_sp);
	method.allocate();
	const Vector<float, 16> no_actuation;
	EXPECT_EQ(method.getActuatorSetpoint(), no_actuation);
	EXPECT_FLOAT_EQ(method.getAllocatedControl()(ControlAllocation::YAW), 0.f);

	// remaining axes allocated exactly
	control_sp.setZero();
	control_sp(ControlAllocation::ROLL) = 0.01f;
	control_sp(ControlAllocation::PITCH) = 0.024f;
	control_sp(ControlAllocation::THRUST_Z) = -0.001f;
	method.setControlSetpoint(control_sp);
	method.allocate();

	const Vector<float, 6> allocated = method.getAllocatedControl();
	EXPECT_NEAR(allocated(ControlAllocation::ROLL), 0.01f, 1e-4f);
	EXPECT_NEAR(allocated(ControlAllocation::PITCH), 0.024f, 1e-4f);
	EXPECT_NEAR(allocated(ControlAllocation::THRUST_Z), -0.001f, 1e-4f);
	EXPECT_FLOAT_EQ(allocated(ControlAllocation::YAW), 0.f);

	for (int i = 0; i < 16; i++) {
		EXPECT_LT(fabsf(method.getActuatorSetpoint()(i)), 0.01f) << "actuator " << i;
	}
}

TEST(ControlAllocationPseudoInverseTest, AllocatedControlAccountsForEffectivenessScale)
{
	ControlAllocationPseudoInverse method;
	matrix::Matrix<float, 6, 16> effectiveness;
	effectiveness(ControlAllocation::ROLL, 0) = 1.f;
	Vector<float, 16> actuator_trim;
	actuator_trim(0) = 0.1f;
	const Vector<float, 16> linearization_point;
	method.setEffectivenessMatrix(effectiveness, actuator_trim, linearization_point, 1, false);

	// the surface is half as effective as configured, so its deflection about trim is doubled
	Vector<float, 16> effectiveness_scale = matrix::ones<float, 16, 1>();
	effectiveness_scale(0) = 0.5f;
	method.setActuatorEffectivenessScale(effectiveness_scale);

	Vector<float, 16> actuator_sp;
	actuator_sp(0) = 0.1f + 2.f * 0.2f;
	method.setActuatorSetpoint(actuator_sp);

	EXPECT_FLOAT_EQ(method.getAllocatedControl()(ControlAllocation::ROLL), 0.2f);
}

TEST(ControlAllocationPseudoInverseTest, MountingErrorOfQuadrotorKeepsYaw)
{
	// four rotors, rank 4: thrust z, roll, pitch and yaw are all controllable. The lateral rows are about 1% of the thrust
	// row, not an axis the vehicle can use, and must not take the place of yaw
	Matrix<float, 6, 16> effectiveness = tiltedRotors(kQuadX, kMountingError, 4);
	const uint8_t dropped = ControlAllocationPseudoInverse::dropDependentAxes(effectiveness);

	// exactly the two lateral axes go, nothing else
	EXPECT_EQ(dropped, (1u << ControlAllocation::THRUST_X) | (1u << ControlAllocation::THRUST_Y));
	EXPECT_NE(effectiveness.row(ControlAllocation::YAW).norm_squared(), 0.f);
}

TEST(ControlAllocationPseudoInverseTest, CantedQuadrotorWithUnevenArmsKeepsYaw)
{
	// a design without any mounting error: rotors canted to add yaw torque, front arms wider than the rear ones. Thrust y
	// is independent of thrust z, roll and pitch on this frame, but weak, and must not take the place of yaw
	constexpr Rotor uneven_quad[] = {{0.15f, 0.30f, 0.016f}, {-0.25f, -0.22f, 0.016f}, {0.15f, -0.30f, -0.016f},
		{-0.25f, 0.22f, -0.016f}
	};

	for (const float cant_deg : {3.f, 5.f, 8.f, 12.f}) {
		Matrix<float, 6, 16> effectiveness = tiltedCant(uneven_quad, 4, cant_deg);
		EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness),
			  (1u << ControlAllocation::THRUST_X) | (1u << ControlAllocation::THRUST_Y)) << "cant " << cant_deg;
	}
}

TEST(ControlAllocationPseudoInverseTest, MountingErrorOfHexarotorWithOneMotorOutKeepsYaw)
{
	for (int stopped = 0; stopped < 6; stopped++) {
		Matrix<float, 6, 16> effectiveness = tiltedRotors(kHexaX, kMountingError, 6, 1u << stopped);
		const uint8_t dropped = ControlAllocationPseudoInverse::dropDependentAxes(effectiveness);
		EXPECT_EQ(dropped & (1u << ControlAllocation::YAW), 0) << "motor " << stopped << " stopped";
	}
}

TEST(ControlAllocationPseudoInverseTest, MountingErrorDoesNotChangeMixOfQuadrotor)
{
	// the mix of the tilted quad must stay close to the mix of the vertical quad (thrust z, roll, pitch columns;
	// yaw is left out, its effectiveness really changes by the tilt of rotors on 1 m arms)
	Vector<float, 16> actuator_trim;
	Vector<float, 16> linearization_point;
	ControlAllocationPseudoInverse vertical;
	vertical.setEffectivenessMatrix(planarRotors(kQuadX, 4), actuator_trim, linearization_point, 4, false);
	ControlAllocationPseudoInverse tilted;
	tilted.setEffectivenessMatrix(tiltedRotors(kQuadX, kMountingError, 4), actuator_trim, linearization_point, 4,
				      false);

	const int axes[] = {ControlAllocation::ROLL, ControlAllocation::PITCH, ControlAllocation::THRUST_Z};

	for (const int axis : axes) {
		Vector<float, 6> control_sp;
		control_sp(axis) = (axis == ControlAllocation::THRUST_Z) ? -1.f : 1.f;
		vertical.setControlSetpoint(control_sp);
		tilted.setControlSetpoint(control_sp);
		vertical.allocate();
		tilted.allocate();

		for (int i = 0; i < 4; i++) {
			EXPECT_NEAR(tilted.getActuatorSetpoint()(i), vertical.getActuatorSetpoint()(i),
				    0.1f * fabsf(vertical.getActuatorSetpoint()(i)) + 1e-3f) << "axis " << axis << " actuator " << i;
		}
	}
}

TEST(ControlAllocationPseudoInverseTest, MountingErrorOfHealthyHexarotorKeepsGains)
{
	// six rotors tilted in different directions are formally six-axis, but the lateral force is about 1% of the thrust:
	// the lateral rows must not be kept as axes and the thrust z, roll and pitch columns must stay close to the ones
	// of vertical rotors (neither many times larger nor collapsed or of the wrong sign), with and without normalization
	Matrix<float, 6, 16> tilted_effectiveness = tiltedRotors(kHexaX, kMountingError, 6);
	Matrix<float, 6, 16> copy = tilted_effectiveness;
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(copy),
		  (1u << ControlAllocation::THRUST_X) | (1u << ControlAllocation::THRUST_Y));

	Vector<float, 16> actuator_trim;
	Vector<float, 16> linearization_point;

	for (const bool normalize : {false, true}) {
		ControlAllocationPseudoInverse vertical;
		vertical.setEffectivenessMatrix(planarRotors(kHexaX, 6), actuator_trim, linearization_point, 6, normalize);
		ControlAllocationPseudoInverse tilted;
		tilted.setEffectivenessMatrix(tilted_effectiveness, actuator_trim, linearization_point, 6, normalize);

		const int axes[] = {ControlAllocation::ROLL, ControlAllocation::PITCH, ControlAllocation::THRUST_Z};

		for (const int axis : axes) {
			Vector<float, 6> control_sp;
			control_sp(axis) = (axis == ControlAllocation::THRUST_Z) ? -1.f : 1.f;
			vertical.setControlSetpoint(control_sp);
			tilted.setControlSetpoint(control_sp);
			vertical.allocate();
			tilted.allocate();

			for (int i = 0; i < 6; i++) {
				EXPECT_NEAR(tilted.getActuatorSetpoint()(i), vertical.getActuatorSetpoint()(i),
					    0.2f * vertical.getActuatorSetpoint().abs().max() + 1e-3f)
						<< "axis " << axis << " actuator " << i << " normalize " << normalize;
			}
		}
	}
}

TEST(ControlAllocationPseudoInverseTest, CantOfFourDegreesOnHexarotorDropsLateralAxes)
{
	// behaviour change, stated in the pull request: rotors canted by 4 deg make about 7% of lateral
	// thrust per rotor; before this change both lateral axes were kept (formally six-axis), now they are not
	Matrix<float, 6, 16> effectiveness = tiltedCant(kHexaX, 6, 4.f);
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness),
		  (1u << ControlAllocation::THRUST_X) | (1u << ControlAllocation::THRUST_Y));
}

TEST(ControlAllocationPseudoInverseTest, CantOfThirtyDegreesOnHexarotorKeepsLateralAxes)
{
	// a strong cant is a real six-axis design: unchanged (as from a cant of about 7 deg)
	Matrix<float, 6, 16> effectiveness = tiltedCant(kHexaX, 6, 30.f);
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness), 0);
}

TEST(ControlAllocationPseudoInverseTest, SixAxisVehicleKeepsLateralThrust)
{
	// lateral thrust that is a real part of the vehicle: two rotors along x, two along y, four along -z
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();
	const float axes[8][3] = {{1.f, 0.f, 0.f}, {-1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, -1.f, 0.f},
		{0.f, 0.f, -1.f}, {0.f, 0.f, -1.f}, {0.f, 0.f, -1.f}, {0.f, 0.f, -1.f}
	};
	const float pos[8][3] = {{0.f, 0.f, 0.2f}, {0.f, 0.f, -0.2f}, {0.f, 0.f, 0.2f}, {0.f, 0.f, -0.2f},
		{0.3f, 0.3f, 0.f}, {-0.3f, -0.3f, 0.f}, {0.3f, -0.3f, 0.f}, {-0.3f, 0.3f, 0.f}
	};
	const float km[8] = {0.05f, -0.05f, 0.05f, -0.05f, 0.05f, 0.05f, -0.05f, -0.05f};

	for (int i = 0; i < 8; i++) {
		const Vector3f a(axes[i][0], axes[i][1], axes[i][2]);
		const Vector3f p(pos[i][0], pos[i][1], pos[i][2]);
		const Vector3f moment = 6.5f * p.cross(a) - 6.5f * km[i] * a;

		for (int j = 0; j < 3; j++) {
			effectiveness(j, i) = moment(j);
			effectiveness(3 + j, i) = 6.5f * a(j);
		}
	}

	const Matrix<float, 6, 16> original = effectiveness;
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness), 0);
	EXPECT_EQ(effectiveness, original);
}

TEST(ControlAllocationPseudoInverseTest, LateralThrustOnlyVehicleIsUnchanged)
{
	// no thrust z, roll or pitch: yaw and lateral thrust are the vehicle's axes, nothing is a compromise term
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();
	const float yaw[4] = {0.3f, -0.3f, 0.3f, -0.3f};
	const float fx[4] = {1.f, 1.f, 0.f, 0.f};
	const float fy[4] = {0.f, 0.f, 1.f, 1.f};

	for (int i = 0; i < 4; i++) {
		effectiveness(ControlAllocation::YAW, i) = yaw[i];
		effectiveness(ControlAllocation::THRUST_X, i) = 6.5f * fx[i] * 0.1f;
		effectiveness(ControlAllocation::THRUST_Y, i) = 6.5f * fy[i] * 0.1f;
	}

	const Matrix<float, 6, 16> original = effectiveness;
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness), 0);
	EXPECT_EQ(effectiveness, original);
}

TEST(ControlAllocationPseudoInverseTest, WeakPusherIsKept)
{
	// a pusher that is only 2.5% of the thrust of a lift rotor still is the only source of forward thrust:
	// thrust x must stay an axis, with yaw and the lift axes
	Matrix<float, 6, 16> effectiveness = planarRotors(kQuadX, 4);
	effectiveness(ControlAllocation::THRUST_X, 4) = -0.025f * 6.5f;
	const Matrix<float, 6, 16> original = effectiveness;
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness), 0);
	EXPECT_EQ(effectiveness, original);
}

TEST(ControlAllocationPseudoInverseTest, WeakRotorsDoNotMakeLateralThrustAnAxis)
{
	// two strong rotors tilted by 0.6 deg and two weak untilted ones far out: the lateral rows are 1% of the thrust
	// of the rotors that make them, and must not take the place of yaw
	const float tilt = 0.0105f;
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();
	setRotor(effectiveness, 0, Vector3f(0.183f, 0.185f, 0.f), Vector3f(tilt, -tilt, -1.f), 20.f, 0.016f);
	setRotor(effectiveness, 1, Vector3f(0.009f, -0.129f, 0.f), Vector3f(-tilt, tilt, -1.f), 20.f, -0.016f);
	setRotor(effectiveness, 2, Vector3f(-2.23f, -0.583f, 0.f), Vector3f(0.f, 0.f, -1.f), 0.25f, 0.016f);
	setRotor(effectiveness, 3, Vector3f(-0.458f, -2.274f, 0.f), Vector3f(0.f, 0.f, -1.f), 0.25f, -0.016f);

	const uint8_t dropped = ControlAllocationPseudoInverse::dropDependentAxes(effectiveness);
	EXPECT_EQ(dropped & (1u << ControlAllocation::YAW), 0);
	EXPECT_EQ(dropped & (1u << ControlAllocation::ROLL), 0);
	EXPECT_EQ(dropped & (1u << ControlAllocation::PITCH), 0);
	EXPECT_EQ(dropped & (1u << ControlAllocation::THRUST_Z), 0);
}

TEST(ControlAllocationPseudoInverseTest, FullStrengthPusherWithLongArmIsKept)
{
	// lift rotors on 0.2 m arms and a 20 N pusher 3.5 m above the center of mass: its pitch moment is large,
	// but its force is all lateral thrust x, which only the pusher makes
	Matrix<float, 6, 16> effectiveness;
	effectiveness.setZero();
	setRotor(effectiveness, 0, Vector3f(0.2f, 0.2f, 0.f), Vector3f(0.f, 0.f, -1.f), 20.f, 0.016f);
	setRotor(effectiveness, 1, Vector3f(-0.2f, -0.2f, 0.f), Vector3f(0.f, 0.f, -1.f), 20.f, 0.016f);
	setRotor(effectiveness, 2, Vector3f(0.2f, -0.2f, 0.f), Vector3f(0.f, 0.f, -1.f), 20.f, -0.016f);
	setRotor(effectiveness, 3, Vector3f(-0.2f, 0.2f, 0.f), Vector3f(0.f, 0.f, -1.f), 20.f, -0.016f);
	setRotor(effectiveness, 4, Vector3f(0.f, 0.f, -3.5f), Vector3f(1.f, 0.f, 0.f), 20.f, 0.f);

	const Matrix<float, 6, 16> original = effectiveness;
	EXPECT_EQ(ControlAllocationPseudoInverse::dropDependentAxes(effectiveness), 0);
	EXPECT_EQ(effectiveness, original);
}

TEST(ControlAllocationPseudoInverseTest, StandardVtolWithLiftRotorMountingErrorKeepsYawAndPusher)
{
	// quad lift rotors with a mounting error of about 1 deg and a pusher that makes 1% of the thrust of a lift rotor:
	// forward thrust is the pusher's, it stays an axis; the lateral y row is only the mounting error and goes
	Matrix<float, 6, 16> effectiveness = tiltedRotors(kQuadX, kMountingError, 4);
	effectiveness(ControlAllocation::THRUST_X, 4) = -0.065f;
	const uint8_t dropped = ControlAllocationPseudoInverse::dropDependentAxes(effectiveness);

	EXPECT_EQ(dropped & (1u << ControlAllocation::YAW), 0);
	EXPECT_EQ(dropped & (1u << ControlAllocation::THRUST_X), 0);
}
