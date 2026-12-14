package frc.robot.commands.Vision;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.math.trajectory.TrajectoryConfig;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandBase;
import org.wpilib.command2.SwerveControllerCommand;
import frc.lib.util.LimelightTrajectory;
import frc.robot.Constants;
import frc.robot.RobotContainer;

public class FollowTagTrajectory extends CommandBase {

  LimelightTrajectory limelight = new LimelightTrajectory(); 
  TrajectoryConfig config;

  public FollowTagTrajectory() {
    addRequirements(RobotContainer.s_Swerve);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {
     config = new TrajectoryConfig(
      Constants.AutoConstants.kMaxSpeedMetersPerSecond,
      Constants.AutoConstants.kMaxAccelerationMetersPerSecondSquared)
      .setKinematics(Constants.Swerve.swerveKinematics);
    
    
      loadCommand(limelight.generateTargetTrajectory(config));
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    return false;
  }

  private Command loadCommand(Trajectory trajectory) {
    var thetaController = new ProfiledPIDController(Constants.AutoConstants.kPThetaController, 0, 0, Constants.AutoConstants.kThetaControllerConstraints);
    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    SwerveControllerCommand swerveControllerCommand =
    new SwerveControllerCommand(
      trajectory,
      RobotContainer.s_Swerve::getPose,
      Constants.Swerve.swerveKinematics,
      new PIDController(Constants.AutoConstants.kPController, Constants.AutoConstants.kIController, Constants.AutoConstants.kDController),
      new PIDController(Constants.AutoConstants.kPController, Constants.AutoConstants.kIController, Constants.AutoConstants.kDController),
      thetaController,
      RobotContainer.s_Swerve::setModuleStates,
      RobotContainer.s_Swerve);
        
      return swerveControllerCommand;
  }
}
