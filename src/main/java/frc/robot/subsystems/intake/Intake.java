// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

// Adapted from Mechanical Advantage's 2026 KitBot Superstructure.
// Modified for FRC Team 6964 (BearBots), November 2026.

package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.intake.IntakeConstants.IntakeArmPosition;
import frc.robot.subsystems.intake.IntakeConstants.RollerAction;
import org.littletonrobotics.junction.Logger;

/**
 * BEARBOTS SUBSYSTEM TEMPLATE
 *
 * <p>This file defines the behavior of a robot subsystem.
 *
 * <p>A subsystem might control an intake, shooter, elevator, conveyor, climber, or another robot
 * mechanism.
 *
 * <p>The subsystem decides WHAT the mechanism should do. The IO classes handle HOW motors and
 * sensors are accessed.
 *
 * <p>STUDENTS: Use this file as a starting point for your subsystem. Rename the class and customize
 * its commands.
 */

// *****************************************************************************

public class Intake extends SubsystemBase {

  // HARDWARE INTERFACE
  //
  // "io" is a reference to an object that communicates
  // with either real hardware or simulated hardware.
  private final IntakeIO io;

  // SENSOR INPUTS
  //
  // AdvantageKit generates this class automatically
  // from the @AutoLog inputs class in IntakeIO.java.
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
  private RollerAction rollerActionTarget;
  private IntakeArmPosition pivotArmPositionTarget;
  private boolean rollersEnabled = false;

  /**
   * CONSTRUCTOR
   *
   * <p>Called when this subsystem object is created. Receives the hardware interface and stores its
   * reference.
   */
  public Intake(IntakeIO io) {
    this.io = io;
  }

  /**
   * PERIODIC METHOD
   *
   * <p>WPILib calls this method approximately every 20 milliseconds.
   *
   * <p>First, we update our sensor readings. Then, AdvantageKit logs those readings.
   *
   * <p>Most subsystems should retain this basic structure.
   */
  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);

    if (pivotArmPositionTarget != null) {

      io.setIntakePivotArmAngle(pivotArmPositionTarget.definedAngle);

      switch (pivotArmPositionTarget) {
        case RETRACTED:
          rollerActionTarget = RollerAction.STOPPED;
          break;

        case TILTED:
          rollerActionTarget = RollerAction.INTAKINGSLOW;
          break;

        case EXTENDED:
          rollerActionTarget = RollerAction.INTAKINGFULL;
          break;

        default:
          break;
      }
    }

    if (!rollersEnabled) {
      rollerActionTarget = RollerAction.STOPPED;
    }

    if (rollerActionTarget != null) {
      io.setIntakeRollerMotorAngularVelocity(rollerActionTarget.chosenAngularVelocity);
    }
  }

  // *******************************************************************************

  /**
   * EXAMPLE TWO-MOTOR COMMAND
   *
   * <p>Runs two motors at independently selected voltages.
   *
   * <p>While this command is scheduled: Apply motor1Volts to motor 1. Apply motor2Volts to motor 2.
   *
   * <p>When the command ends or is interrupted: Set BOTH motor voltages to zero.
   *
   * <p>STUDENTS: Replace or expand this example to implement your subsystem's actual behavior.
   *
   * <p>This is ONE command controlling both motors. It requires this subsystem while running.
   */
  public Command runMotors(IntakeArmPosition requestedArmPosition) {
    return runEnd(
        () -> {
          pivotArmPositionTarget = requestedArmPosition;
          rollersEnabled = true;
        },
        () -> {
          rollersEnabled = false;
        });
  }
}
