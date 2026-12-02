package frc.robot.commands.swervedrive.commands;

import org.wpilib.command2.ParallelCommandGroup;
import org.wpilib.command2.SequentialCommandGroup;
import frc.robot.subsystems.Loader;
import frc.robot.subsystems.Deploy;
import frc.robot.Constants;

public class Deploying extends ParallelCommandGroup {
    Deploy deploy;
    Loader loader;

    public Deploying(Deploy deploy, Loader loader) {
        this.deploy = deploy;
        this.loader = loader;
        //addRequirements(deploy, loader);
        addCommands(
            deploy.setDeploy(() -> Constants.Deploy.COLLECT_SET_POINT),
            loader.runLoader(() -> -0.8)
        );
    }
}
