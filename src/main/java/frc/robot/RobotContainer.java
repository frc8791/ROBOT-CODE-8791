package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.swervedrive.SwerveSubsystem;

import java.io.File;

public class RobotContainer {

  // Xbox on USB port 0
  private final CommandXboxController driver = new CommandXboxController(0);

  // Your swerve (points at deploy/swerve/neo – change folder name if yours is different)
  private final SwerveSubsystem drivebase =
      new SwerveSubsystem(new File(Filesystem.getDeployDirectory(), "swerve/neo"));

  public RobotContainer() {
    configureBindings();
    DriverStation.silenceJoystickConnectionWarning(true);
  }

  private void configureBindings() {
    // DEFAULT TELEOP DRIVE (field-relative). No extras.
    drivebase.setDefaultCommand(
        drivebase.driveCommand(
            () -> -driver.getLeftY(),   // forward/back
            () -> -driver.getLeftX(),   // strafe
            () -> -driver.getRightX()   // rotate
        )
    );

    // A button: zero gyro while robot faces upfield
    driver.a().onTrue(Commands.runOnce(drivebase::zeroGyro));
  }

  // If you need an auto later, return Commands.none() for now
  public Command getAutonomousCommand() {
    return drivebase.getAutonomousCommand("New Auto");
  }
}
