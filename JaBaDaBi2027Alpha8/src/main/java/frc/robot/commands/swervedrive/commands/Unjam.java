package frc.robot.commands.swervedrive.commands;

import org.wpilib.command2.ParallelCommandGroup;
import org.wpilib.command2.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.subsystems.Conveyor;
import frc.robot.subsystems.Loader;
import frc.robot.subsystems.Deploy;
import frc.robot.subsystems.Intake;

public class Unjam extends ParallelCommandGroup {
    public Unjam(Deploy deploy, Intake intake, Loader loader, Conveyor conveyor) {
       // addRequirements(deploy, intake, loader, conveyor);
        addCommands(
                        deploy.setDeploy(() -> Constants.Deploy.COLLECT_SET_POINT),
                        loader.runLoader(() -> -0.7),
                        conveyor.unloadFuel(() -> true));
    }
}
