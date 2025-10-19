package frc.robot.commands.swervedrive.drivebase;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;
import java.util.List;
import java.util.function.DoubleSupplier;
import swervelib.SwerveController;
import swervelib.math.SwerveMath;

public class AbsoluteFieldDrive extends Command
{
  private final SwerveSubsystem swerve;
  private final DoubleSupplier vX, vY, heading;

  // Treat heading supplier as [-1..1] mapped to [-π..+π]
  private static final double HEADING_DEADBAND = 0.05; // 5% deadband

  public AbsoluteFieldDrive(SwerveSubsystem swerve,
                            DoubleSupplier vX,
                            DoubleSupplier vY,
                            DoubleSupplier heading)
  {
    this.swerve = swerve;
    this.vX = vX;
    this.vY = vY;
    this.heading = heading;
    addRequirements(swerve);
  }

  @Override
  public void initialize()
  {
    // Enable YAGSL heading correction for smooth pointing/holding
    swerve.getSwerveDrive().setHeadingCorrection(true);
  }

  @Override
  public void execute()
  {
    // Map input to radians in [-π, π]; deadband tiny values
    double raw = heading.getAsDouble();
    double hNorm = (Math.abs(raw) < HEADING_DEADBAND) ? 0.0 : raw;
    Rotation2d targetAngle;

    if (hNorm == 0.0) {
      // No heading command -> hold current heading
      targetAngle = swerve.getHeading();
    } else {
      // Heading command present -> interpret as fraction of π
      // (if you feed radians directly, replace with Rotation2d.fromRadians(raw))
      targetAngle = new Rotation2d(hNorm * Math.PI);
    }

    // Build desired chassis speeds using absolute target angle (field-relative)
    ChassisSpeeds desired = swerve.getTargetSpeeds(
        vX.getAsDouble(),
        vY.getAsDouble(),
        targetAngle
    );

    // Limit translation to reduce tipping
    Translation2d translation = SwerveController.getTranslation2d(desired);
    translation = SwerveMath.limitVelocity(
        translation,
        swerve.getFieldVelocity(),
        swerve.getPose(),
        Constants.LOOP_TIME,
        Constants.ROBOT_MASS,
        List.of(Constants.CHASSIS),
        swerve.getSwerveDriveConfiguration()
    );

    // Clamp omega to robot max angular velocity
    double maxOmega = swerve.getSwerveDrive().getMaximumChassisAngularVelocity();
    double omega = MathUtil.clamp(desired.omegaRadiansPerSecond, -maxOmega, maxOmega);

    SmartDashboard.putNumber("AFD/LimitedTranslationX", translation.getX());
    SmartDashboard.putNumber("AFD/OmegaCmd", omega);

    // Field-relative drive
    swerve.drive(translation, omega, true);
  }

  @Override
  public void end(boolean interrupted)
  {
    swerve.getSwerveDrive().setHeadingCorrection(false);
  }

  @Override
  public boolean isFinished()
  {
    return false;
  }
}
