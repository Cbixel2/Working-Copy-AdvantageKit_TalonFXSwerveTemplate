// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// Adapted from Mechanical Advantage's 2026 KitBot SuperstructureIOSim.
// Modified for FRC Team 6964 (BearBots), November 2026.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * BEARBOTS SUBSYSTEM IO SIMULATION TEMPLATE
 *
 * <p>This class simulates two motors without requiring a physical robot.
 *
 * <p>It implements the same IntakeIO interface used by the real hardware implementation.
 *
 * <p>STUDENTS: Rename this class for your subsystem. For example, IntakeIOSim or ShooterIOSim.
 *
 * <p>Change the simulated motor models, gear reductions, and moments of inertia to match your
 * mechanism.
 */

// *******************************************************************

public class IntakeIOSim implements IntakeIO {

  // SIMULATION CONFIGURATION
  //
  // These are EXAMPLE values, not actual robot settings.
  // They must be adjusted to accurately model your mechanism.
  //
  // DCMotor.getCIM(1) models one CIM motor, as used in
  // the original Mechanical Advantage example.
  // Replace it when simulating a different motor.

  private static final double intakePivotMotorReduction = 1.0;
  private static final double intakeRollerMotorReduction = 1.0;

  // Example moments of inertia in kg * m^2
  private static final double intakePivotMotorMomentOfInertia = 0.004;
  private static final double intakeRollerMotorMomentOfInertia = 0.004;

  // MOTOR 1 SIMULATOR

  private final DCMotorSim intakePivotMotorSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              DCMotor.getCIM(1), intakePivotMotorMomentOfInertia, intakePivotMotorReduction),
          DCMotor.getCIM(1));

  // MOTOR 2 SIMULATOR

  private final DCMotorSim intakeRollerMotorSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(
              DCMotor.getCIM(1), intakeRollerMotorMomentOfInertia, intakeRollerMotorReduction),
          DCMotor.getCIM(1));

  // Store the voltage requested for each simulated motor.
  private double intakePivotMotorAppliedVolts = 0.0;
  private double intakeRollerMotorAppliedVolts = 0.0;

  /**
   * UPDATE INPUTS
   *
   * <p>Advances both motor simulations by 20 milliseconds.
   *
   * <p>Then copies the simulated measurements into the inputs object for AdvantageKit logging.
   */
  @Override
  public void updateInputs(IntakeIOInputs inputs) {

    // Advance both simulated motors.
    intakePivotMotorSim.setInputVoltage(intakePivotMotorAppliedVolts);
    intakePivotMotorSim.update(0.02);

    intakeRollerMotorSim.setInputVoltage(intakeRollerMotorAppliedVolts);
    intakeRollerMotorSim.update(0.02);

    // MOTOR 1 MEASUREMENTS
    inputs.intakePivotMotorPositionRad = intakePivotMotorSim.getAngularPositionRad();
    inputs.intakePivotMotorVelocityRadPerSec = intakePivotMotorSim.getAngularVelocityRadPerSec();
    inputs.intakePivotMotorAppliedVolts = intakePivotMotorAppliedVolts;
    inputs.intakePivotMotorSupplyCurrentAmps = intakePivotMotorSim.getCurrentDrawAmps();

    // MOTOR 2 MEASUREMENTS
    inputs.intakeRollerMotorPositionRad = intakeRollerMotorSim.getAngularPositionRad();
    inputs.intakeRollerMotorVelocityRadPerSec = intakeRollerMotorSim.getAngularVelocityRadPerSec();
    inputs.intakeRollerMotorAppliedVolts = intakeRollerMotorAppliedVolts;
    inputs.intakeRollerMotorSupplyCurrentAmps = intakeRollerMotorSim.getCurrentDrawAmps();
  }

  // *******************************************************************

  /**
   * MOTOR CONTROL METHODS
   *
   * <p>Store the voltage requested by the subsystem.
   *
   * <p>MathUtil.clamp limits the requested voltage to the range -12.0 to +12.0 volts.
   *
   * <p>These methods control simulated motors only.
   */
  @Override
  public void setIntakePivotMotorVoltage(double volts) {
    intakePivotMotorAppliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
  }

  @Override
  public void setIntakeRollerMotorVoltage(double volts) {
    intakeRollerMotorAppliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
  }
}
