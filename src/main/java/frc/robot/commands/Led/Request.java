package frc.robot.commands.Led;

import org.wpilib.command2.CommandBase;
import frc.robot.RobotContainer;
import frc.lib.util.LEDColor;

public class Request extends CommandBase {

    private LEDColor color;

    public Request(LEDColor color) {
        this.color = color;

        addRequirements(RobotContainer.s_Led);
    }

    @Override
    public void initialize() {
        RobotContainer.s_Led.setColor(color);
    }

    @Override
    public void execute() {
        
    }

    @Override
    public boolean isFinished() {
        return RobotContainer.s_Claw.isClosed(); // isClosed() and !beam.get()
    }

    @Override
    public void end(boolean interrupted) {
        
    }
}