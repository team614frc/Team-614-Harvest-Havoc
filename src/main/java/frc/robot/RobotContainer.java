package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Swerve;
import swervelib.SwerveDrive;
import swervelib.SwerveInputStream;

import edu.wpi.first.math.controller.PIDController;
import frc.robot.lib.BLine.FollowPath;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.lib.BLine.Path;

public class RobotContainer {

  private final Swerve drivebase = new Swerve();
  private final SwerveDrive swerveDrive = drivebase.getSwerveDrive();

FollowPath.Builder pathBuilder = new FollowPath.Builder(
    drivebase,
    swerveDrive::getPose,
    swerveDrive::getRobotVelocity,
    swerveDrive::drive,
    new PIDController(2.0, 0.0, 0.0),
    new PIDController(1.0, 0.0, 0.0),
    new PIDController(0.2, 0.0, 0.0)
).withDefaultShouldFlip()
 .withTRatioBasedTranslationHandoffs(true);


Path firstStraight = new Path("first-straight");
Command firstAuto = pathBuilder
    .withPoseReset(drivebase.getSwerveDrive()::resetOdometry)
    .build(firstStraight);
    


  private final CommandXboxController driverXbox =
      new CommandXboxController(OperatorConstants.DRIVER_CONTROLLER_PORT);

  /** Field-relative drive, rotation controlled by the right stick. */
  private final SwerveInputStream driveAngularVelocity =
      SwerveInputStream.of(
              drivebase.getSwerveDrive(),
              () -> -driverXbox.getLeftY(),
              () -> -driverXbox.getLeftX())
          .withControllerRotationAxis(() -> -driverXbox.getRightX())
          .deadband(OperatorConstants.DEADBAND)
          .scaleTranslation(0.8)
          .allianceRelativeControl(true);

  /** Right stick sets the direction the robot faces instead of the turn rate. */
  private final SwerveInputStream driveDirectAngle =
      driveAngularVelocity
          .copy()
          .withControllerHeadingAxis(driverXbox::getRightX, driverXbox::getRightY)
          .headingWhile(true);

  public RobotContainer() {
    configureBindings();

    
// Builder options persist. Clear this before building any later path command.
pathBuilder.withPoseReset(ignored -> {});
  }

  private void configureBindings() {
    // Default command: drive with the sticks
    drivebase.setDefaultCommand(drivebase.driveFieldOriented(driveAngularVelocity));

    // Start = zero gyro
    driverXbox.start().onTrue(Commands.runOnce(drivebase::zeroGyro));

    // X held = lock wheels in an X pattern
    driverXbox.x().whileTrue(drivebase.run(drivebase::lockWheels));

    // B held = point-to-direction drive mode (optional, remove if you don't want it)
    driverXbox.b().whileTrue(drivebase.driveFieldOriented(driveDirectAngle));
  }

  public Command getAutonomousCommand() {
    return Commands.none();
  }
}
