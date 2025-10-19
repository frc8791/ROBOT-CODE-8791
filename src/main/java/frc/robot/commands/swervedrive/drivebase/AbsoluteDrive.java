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

public class AbsoluteDrive extends Command
{
  private final SwerveSubsystem swerve;
  private final DoubleSupplier  vX, vY;
  private final DoubleSupplier headingHorizontal, headingVertical;
  private boolean initRotation = false;

  public AbsoluteDrive(SwerveSubsystem swerve,
                       DoubleSupplier vX,
                       DoubleSupplier vY,
                       DoubleSupplier headingHorizontal,
                       DoubleSupplier headingVertical)
  {
    this.swerve = swerve;
    this.vX = vX;
    this.vY = vY;
    this.headingHorizontal = headingHorizontal;
    this.headingVertical = headingVertical;

    addRequirements(swerve);
  }

  @Override
  public void initialize()
  {
    initRotation = true;
    // Enable heading correction while this command runs (helps hold/point to heading cleanly)
    swerve.getSwerveDrive().setHeadingCorrection(true);
  }

  @Override
  public void execute()
  {
    // Deadband the heading stick to avoid tiny jitter causing rotation "hunt"
    double hx = dz(headingHorizontal.getAsDouble(), 0.05);
    double hy = dz(headingVertical.getAsDouble(), 0.05);

    // Desired chassis speeds from 2-stick absolute heading control
    ChassisSpeeds desiredSpeeds = swerve.getTargetSpeeds(
        vX.getAsDouble(),
        vY.getAsDouble(),
        hx,
        hy
    );

    // Prevent movement after auto: if first loop and right stick is centered, hold current heading
    if (initRotation)
    {
      if (hx == 0.0 && hy == 0.0)
      {
        Rotation2d firstLoopHeading = swerve.getHeading();
        desiredSpeeds = swerve.getTargetSpeeds(
            0, 0,
            firstLoopHeading.getSin(),
            firstLoopHeading.getCos()
        );
      }
      initRotation = false;
    }

    // Limit translation to reduce tipping
    Translation2d translation = SwerveController.getTranslation2d(desiredSpeeds);
    translation = SwerveMath.limitVelocity(
        translation,
        swerve.getFieldVelocity(),
        swerve.getPose(),
        Constants.LOOP_TIME,
        Constants.ROBOT_MASS,
        List.of(Constants.CHASSIS),
        swerve.getSwerveDriveConfiguration()
    );

    // (Optional) Clamp omega to robot max angular velocity
    double omega = MathUtil.clamp(
        desiredSpeeds.omegaRadiansPerSecond,
        -swerve.getSwerveDrive().getMaximumChassisAngularVelocity(),
        swerve.getSwerveDrive().getMaximumChassisAngularVelocity()
    );

    SmartDashboard.putNumber("LimitedTranslationX", translation.getX());
    SmartDashboard.putString("Translation", translation.toString());

    // Field-relative drive (unchanged from your original)
    swerve.drive(translation, omega, true);
  }

  @Override
  public void end(boolean interrupted)
  {
    // Turn off heading correction when we stop using this command
    swerve.getSwerveDrive().setHeadingCorrection(false);
  }

  @Override
  public boolean isFinished()
  {
    return false;
  }

  // ===== helpers =====
  private static double dz(double v, double deadband)
  {
    return (Math.abs(v) < deadband) ? 0.0 : v;
  }
}
