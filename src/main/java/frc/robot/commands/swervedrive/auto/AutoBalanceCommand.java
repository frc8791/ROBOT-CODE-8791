package frc.robot.commands.swervedrive.auto;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

public class AutoBalanceCommand extends Command {

  private final SwerveSubsystem swerve;
  private final PIDController pid = new PIDController(1.0, 0.0, 0.0); // tune P as needed
  private final double maxSpeed = 0.5;     // m/s cap while balancing
  private final double tolDeg   = 1.0;     // degrees
  private final double settleSec = 0.3;    // time inside tolerance to finish
  private final double kS = 0.05;          // small static to overcome stiction (tune)

  private final Timer settleTimer = new Timer();

  public AutoBalanceCommand(SwerveSubsystem swerve) {
    this.swerve = swerve;
    pid.setSetpoint(0.0);
    pid.setTolerance(tolDeg);
    addRequirements(swerve);
  }

  @Override
  public void initialize() {
    settleTimer.stop();
    settleTimer.reset();
  }

  @Override
  public void execute() {
    // If your ramp uses roll instead, switch to swerve.getPitch()/getRoll() accordingly
    double pitchDeg = swerve.getPitch().getDegrees();

    double out = pid.calculate(pitchDeg, 0.0);

    // Add a tiny static when output is nonzero to overcome stiction
    if (Math.abs(out) > 1e-3) {
      out += Math.copySign(kS, out);
    }

    double translationVal = MathUtil.clamp(out, -maxSpeed, maxSpeed);

    // ROBOT-relative = false fieldRelative flag
    swerve.drive(new Translation2d(translationVal, 0.0), 0.0, /*fieldRelative=*/false);

    boolean at = pid.atSetpoint();
    SmartDashboard.putBoolean("AutoBalance/AtTolerance", at);
    SmartDashboard.putNumber("AutoBalance/PitchDeg", pitchDeg);
    SmartDashboard.putNumber("AutoBalance/Cmd", translationVal);

    if (at) {
      if (!settleTimer.isRunning()) settleTimer.start();
    } else {
      settleTimer.stop();
      settleTimer.reset();
    }
  }

  @Override
  public boolean isFinished() {
    return settleTimer.hasElapsed(settleSec);
  }

  @Override
  public void end(boolean interrupted) {
    // Option A: X-lock to hold
    swerve.lock();

    // Option B (alternative): stop modules without locking
    // swerve.drive(new Translation2d(0,0), 0.0, false);
  }
}
