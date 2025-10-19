// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.swervedrive;

import static edu.wpi.first.units.Units.Meter;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;
import swervelib.SwerveDrive;
import swervelib.SwerveDriveTest;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import swervelib.telemetry.SwerveDriveTelemetry.TelemetryVerbosity;

import java.io.File;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Minimal, bring-up friendly SwerveSubsystem for YAGSL (swervelib).
 * - Uses SwerveParser to load your JSONs (IDs, offsets, dimensions).
 * - Adds strong deadbands on rotation to kill stick-induced spin.
 * - Provides a straight, robot-relative test with omega = 0.
 * - Keeps PathPlanner AutoBuilder hooks if you’re using them.
 */
public class SwerveSubsystem extends SubsystemBase {

  private final SwerveDrive swerveDrive;

  /** Build from your /deploy/swerve folder (YAGSL JSONs). */
  public SwerveSubsystem(File directory) {
    // Verbose for first bring-up; set to LOW later.
    SwerveDriveTelemetry.verbosity = TelemetryVerbosity.HIGH;

    // Choose a sane starting pose (doesn’t affect JSON).
    boolean blue = true;
    Pose2d startingPose = blue
        ? new Pose2d(new Translation2d(Meter.of(1),  Meter.of(4)), Rotation2d.fromDegrees(0))
        : new Pose2d(new Translation2d(Meter.of(16), Meter.of(4)), Rotation2d.fromDegrees(180));

    try {
      // Loads: motor IDs, CANcoder IDs, absoluteEncoderOffset (radians), wheelbase/track, etc.
      swerveDrive = new SwerveParser(directory).createSwerveDrive(Constants.MAX_SPEED, startingPose);
    } catch (Exception e) {
      throw new RuntimeException("Failed to parse YAGSL swerve configs.", e);
    }

    // Bring-up friendly defaults
    swerveDrive.setHeadingCorrection(false);     // don’t fight heading while we’re debugging
    swerveDrive.setCosineCompensator(false);     // avoid sim quirks; re-enable later if desired
    swerveDrive.setAngularVelocityCompensation(true, true, 0.10); // skew compensation
    swerveDrive.setModuleEncoderAutoSynchronize(false, 1);        // we already calibrated abs encoders

    // PathPlanner hooks (safe to keep; used only if you call them)
    setupPathPlanner();

    // Warm up PathPlanner pathfinding cache
    PathfindingCommand.warmupCommand().schedule();
  }

  /* =========================
     ===== Drive Methods =====
     ========================= */

  /** Primary teleop drive (field-relative) with solid deadbands to prevent spin on enable. */
  public Command driveCommand(DoubleSupplier xSup, DoubleSupplier ySup, DoubleSupplier rotSup) {
    return run(() -> {
      // Read raw sticks
      double x  = xSup.getAsDouble();
      double y  = ySup.getAsDouble();
      double rx = rotSup.getAsDouble();

      // Strong deadbands first (prevents “mystery spin”)
      x  = deadband(x,  0.08);
      y  = deadband(y,  0.08);
      rx = deadband(rx, 0.08);

      // Cube for finesse
      x  = Math.copySign(x * x * x,  x);
      y  = Math.copySign(y * y * y,  y);
      rx = Math.copySign(rx* rx* rx, rx);

      // Scale to real units
      Translation2d transl = SwerveMath.scaleTranslation(
          new Translation2d(x * swerveDrive.getMaximumChassisVelocity(),
                            y * swerveDrive.getMaximumChassisVelocity()),
          0.85 // overall throttle; bump later
      );
      double omegaCmd = rx * swerveDrive.getMaximumChassisAngularVelocity();

      // Field-relative closed-loop velocity
      swerveDrive.drive(transl, omegaCmd, true, false);
    });
  }

  /** TEMP: robot-relative forward with omega=0 for bring-up. Hold a button to run. */
  public Command straightNoRotate(double mps) {
    return run(() -> swerveDrive.drive(new ChassisSpeeds(mps, 0.0, 0.0)));
  }

  /** Direct field-relative drive from already-built chassis speeds (optional helper). */
  public void driveFieldOriented(ChassisSpeeds fieldRelative) {
    swerveDrive.driveFieldOriented(fieldRelative);
  }

  /** Robot-relative drive (rarely used directly; handy for tests). */
  public void drive(ChassisSpeeds robotRelative) {
    swerveDrive.drive(robotRelative);
  }

  public void zeroGyro() {
    swerveDrive.zeroGyro();
  }

  public Pose2d getPose() {
    return swerveDrive.getPose();
  }

  public Rotation2d getHeading() {
    return getPose().getRotation(); // YAGSL already fuses/zeros internally
  }

  public void resetOdometry(Pose2d pose) {
    swerveDrive.resetOdometry(pose);
  }

  /* =========================
     ===== PathPlanner =======
     ========================= */

  private void setupPathPlanner() {
    try {
      RobotConfig cfg = RobotConfig.fromGUISettings();

      AutoBuilder.configure(
          this::getPose,
          this::resetOdometry,
          this::getRobotVelocity,               // MUST be robot-relative speeds
          (speedsRobotRelative, moduleFFs) -> { // command drive with optional per-module FFs
            swerveDrive.drive(
                speedsRobotRelative,
                swerveDrive.kinematics.toSwerveModuleStates(speedsRobotRelative),
                moduleFFs.linearForces()
            );
          },
          new PPHolonomicDriveController(
              new PIDConstants(5.0, 0.0, 0.0),  // translation
              new PIDConstants(5.0, 0.0, 0.0)   // rotation
          ),
          cfg,
          () -> DriverStation.getAlliance().isPresent()
             && DriverStation.getAlliance().get() == DriverStation.Alliance.Red,
          this
      );
    } catch (Exception e) {
      DriverStation.reportError("PathPlanner AutoBuilder config failed: " + e, true);
    }
  }

  public Command pathfindToPose(Pose2d pose) {
    PathConstraints constraints = new PathConstraints(
        swerveDrive.getMaximumChassisVelocity(), 4.0,
        swerveDrive.getMaximumChassisAngularVelocity(), Units.degreesToRadians(720));
    return AutoBuilder.pathfindToPose(pose, constraints, edu.wpi.first.units.Units.MetersPerSecond.of(0));
  }

  /* =========================
     ===== Telemetry/Util ====
     ========================= */

  @Override
  public void periodic() {
    // If you later enable “visionDriveTest”, you’d call swerveDrive.updateOdometry() here.
    // For now, YAGSL’s thread handles it.
  }

  public ChassisSpeeds getFieldVelocity() {
    return swerveDrive.getFieldVelocity();
  }


  // Drive straight for a distance (meters) at a given speed (m/s), then stop.
public edu.wpi.first.wpilibj2.command.Command driveToDistanceCommand(double distanceMeters, double speedMps) {
  var start = getPose().getTranslation(); // current XY
  return run(() -> {
      // robot-relative forward, no rotation
      drive(new edu.wpi.first.math.kinematics.ChassisSpeeds(speedMps, 0.0, 0.0));
    })
    .until(() -> getPose().getTranslation().getDistance(start) > distanceMeters)
    .finallyDo(interrupted -> drive(new edu.wpi.first.math.kinematics.ChassisSpeeds(0.0, 0.0, 0.0)));
}


  public ChassisSpeeds getRobotVelocity() {
    return swerveDrive.getRobotVelocity();
  }

  public void lock() {
    swerveDrive.lockPose(); // X-lock for defense/bring-up checks
  }

  private static double deadband(double v, double db) {
    return Math.abs(v) < db ? 0.0 : v;
  }

  // Returns the robot's pitch (tilt forward/back) as a Rotation2d
public edu.wpi.first.math.geometry.Rotation2d getPitch() {
  return swerveDrive.getPitch();
}

// Allows calling drive with translation + rotation + fieldRelative flag
public void drive(Translation2d translation, double rotation, boolean fieldRelative) {
  swerveDrive.drive(translation, rotation, fieldRelative, false);
}

// Expose the underlying swervelib drive so commands like AbsoluteDrive can use it.
public swervelib.SwerveDrive getSwerveDrive() {
  return swerveDrive;
}

// Calculates desired chassis speeds from joystick inputs and a target heading
public edu.wpi.first.math.kinematics.ChassisSpeeds getTargetSpeeds(
    double xInput,
    double yInput,
    double headingX,
    double headingY) {

    // Scale joystick inputs (cubic for finer control)
    edu.wpi.first.math.geometry.Translation2d scaledInputs =
        swervelib.math.SwerveMath.cubeTranslation(
            new edu.wpi.first.math.geometry.Translation2d(xInput, yInput));

    return swerveDrive.swerveController.getTargetSpeeds(
        scaledInputs.getX(),
        scaledInputs.getY(),
        headingX,
        headingY,
        getHeading().getRadians(),
        frc.robot.Constants.MAX_SPEED);
}
public Command getAutonomousCommand(String pathName) {
  return new PathPlannerAuto(pathName);
}
// Expose the YAGSL drive configuration (wheelbase, trackwidth, modules, etc.)
public swervelib.parser.SwerveDriveConfiguration getSwerveDriveConfiguration() {
  return swerveDrive.swerveDriveConfiguration;
}
// Overload for AbsoluteFieldDrive: uses joystick X/Y and a Rotation2d target angle
public edu.wpi.first.math.kinematics.ChassisSpeeds getTargetSpeeds(
    double xInput,
    double yInput,
    edu.wpi.first.math.geometry.Rotation2d angle) {

    edu.wpi.first.math.geometry.Translation2d scaledInputs =
        swervelib.math.SwerveMath.cubeTranslation(
            new edu.wpi.first.math.geometry.Translation2d(xInput, yInput));

    return swerveDrive.swerveController.getTargetSpeeds(
        scaledInputs.getX(),
        scaledInputs.getY(),
        angle.getRadians(),
        getHeading().getRadians(),
        frc.robot.Constants.MAX_SPEED);
}


}
