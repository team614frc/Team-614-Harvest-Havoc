package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Meter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DrivebaseConstants;
import java.io.File;
import java.util.function.Supplier;
import swervelib.SwerveDrive;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

public class Swerve extends SubsystemBase {

  private final File directory = new File(Filesystem.getDeployDirectory(), "swerve");
  private final SwerveDrive swerveDrive;

  public Swerve() {
    // MUST be set BEFORE createSwerveDrive(). This is what publishes the absolute encoder
    // values (and everything else) to NetworkTables so Elastic can display them.
    // Drop to INFO or LOW for competition to save bandwidth/CPU.
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

    try {
      swerveDrive =
          new SwerveParser(directory)
              .createSwerveDrive(
                  DrivebaseConstants.MAX_SPEED,
                  new Pose2d(
                      new Translation2d(Meter.of(1), Meter.of(1)), Rotation2d.fromDegrees(0)));
    } catch (Exception e) {
      throw new RuntimeException(e);
    }

    swerveDrive.setCosineCompensator(false);
    // Corrects skew that gets worse as angular velocity increases. Start with 0.1.
    swerveDrive.setAngularVelocityCompensation(true, true, 0.1);
    swerveDrive.setChassisDiscretization(true, 0.015);
  }

  public SwerveDrive getSwerveDrive() {
    return swerveDrive;
  }

  /** Drive field-oriented using a supplier of speeds (like a SwerveInputStream). */
  public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
    return run(() -> swerveDrive.driveFieldOriented(velocity.get()));
  }

  /** Drive robot-oriented. */
  public void drive(ChassisSpeeds velocity) {
    swerveDrive.drive(velocity);
  }

  public void zeroGyro() {
    swerveDrive.zeroGyro();
  }

  public void lockWheels() {
    swerveDrive.lockPose();
  }

  /** True for brake mode, false for coast (handy for pushing the robot around in the pits). */
  public void setMotorBrake(boolean brake) {
    swerveDrive.setMotorIdleMode(brake);
  }

  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }

  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotVelocity();
  }
}
