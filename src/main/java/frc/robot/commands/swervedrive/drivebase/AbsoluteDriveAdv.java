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
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import swervelib.SwerveController;
import swervelib.math.SwerveMath;

public class AbsoluteDriveAdv extends Command
{
  private final SwerveSubsystem swerve;
  private final DoubleSupplier  vX, vY;
  private final DoubleSupplier  headingAdjust;
  private final BooleanSupplier lookAway, lookTowards, lookLeft, lookRight;
  private boolean resetHeading = false;

  // Deadband & limits
  private static final double HEADING_ADJ_DEADBAND = 0.05; // 5% twist deadband
  private static final double MAX_OMEGA_SCALE = 1.0;       // 100% of max angular vel

  public AbsoluteDriveAdv(SwerveSubsystem swerve,
                          DoubleSupplier vX,
                          DoubleSupplier vY,
                          DoubleSupplier headingAdjust,
                          BooleanSupplier lookAway,
                          BooleanSupplier lookTowards,
                          BooleanSupplier lookLeft,
                          BooleanSupplier lookRight)
  {
    this.swerve = swerve;
    this.vX = vX;
    this.vY = vY;
    this.headingAdjust = headingAdjust;
    this.lookAway = lookAway;
    this.lookTowards = lookTowards;
    this.lookLeft = lookLeft;
    this.lookRight = lookRight;

    addRequirements(swerve);
  }

  @Override
  public void initialize()
  {
    resetHeading = true;
    // Enable heading correction while we run this absolute-heading mode
    swerve.getSwerveDrive().setHeadingCorrection(true);
  }

  @Override
  public void execute()
  {
    double headingX = 0.0;
    double headingY = 0.0;

    // Allow combinations (e.g., away+right -> 45°)
    if (lookAway.getAsBoolean())    headingY = -1.0;
    if (lookTowards.getAsBoolean()) headingY =  1.0;
    if (lookRight.getAsBoolean())   headingX =  1.0;
    if (lookLeft.getAsBoolean())    headingX = -1.0;

    // Prevent movement after auto: first loop, if no heading intent, hold current heading
    if (resetHeading)
    {
      if (headingX == 0.0 && headingY == 0.0 && Math.abs(headingAdjust.getAsDouble()) <= HEADING_ADJ_DEADBAND)
      {
        Rotation2d currentHeading = swerve.getHeading();
        headingX = currentHeading.getSin();
        headingY = currentHeading.getCos();
      }
      resetHeading = false;
    }

    // Build desired speeds from the absolute heading vectors
    ChassisSpeeds desiredSpeeds =
        swerve.getTargetSpeeds(vX.getAsDouble(), vY.getAsDouble(), headingX, headingY);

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

    SmartDashboard.putNumber("LimitedTranslationX", translation.getX());
    SmartDashboard.putString("Translation", translation.toString());

    // If no directional buttons are pressed, allow fine heading adjust (twist)
    double adj = headingAdjust.getAsDouble();
    boolean usingAdjust = (Math.abs(adj) > HEADING_ADJ_DEADBAND) && (headingX == 0.0 && headingY == 0.0);

    if (usingAdjust)
    {
      // Re-enable bootstrap next time buttons are released to re-capture heading
      resetHeading = true;

      double maxOmega = swerve.getSwerveDrive().getMaximumChassisAngularVelocity() * MAX_OMEGA_SCALE;
      double omega = MathUtil.clamp(-adj * Constants.OperatorConstants.TURN_CONSTANT, -maxOmega, maxOmega);

      swerve.drive(translation, omega, /*fieldRelative=*/true);
    }
    else
    {
      // Use omega from the absolute-heading controller
      double maxOmega = swerve.getSwerveDrive().getMaximumChassisAngularVelocity();
      double omega = MathUtil.clamp(desiredSpeeds.omegaRadiansPerSecond, -maxOmega, maxOmega);

      swerve.drive(translation, omega, /*fieldRelative=*/true);
    }
  }

  @Override
  public void end(boolean interrupted)
  {
    // Turn off heading correction when this command ends
    swerve.getSwerveDrive().setHeadingCorrection(false);
  }

  @Override
  public boolean isFinished()
  {
    return false;
  }
}
