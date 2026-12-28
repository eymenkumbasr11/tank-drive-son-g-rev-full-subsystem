package frc.robot;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.ArmSubsystem.ArmState;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.GripperSubsystem;
import frc.robot.subsystems.GripperSubsystem.GripperState;

public class RobotContainer {
    private final DriveSubsystem drive = new DriveSubsystem();
    private final ArmSubsystem arm = new ArmSubsystem();
    private final GripperSubsystem gripper = new GripperSubsystem();

    private final CommandXboxController driver = new CommandXboxController(0);
    private final CommandXboxController operator = new CommandXboxController(1);

    public RobotContainer() {
        drive.setDefaultCommand(
            Commands.run(
                () -> drive.arcadeDrive(-driver.getLeftY(), -driver.getRightX()),
                drive
            )
        );
        configureBindings();
    }

    private void configureBindings() {
        driver.start().onTrue(Commands.runOnce(drive::zeroHeading, drive));

        operator.a().onTrue(Commands.runOnce(() -> arm.goTo(ArmState.BOTTOM), arm));
        operator.x().onTrue(Commands.runOnce(() -> arm.goTo(ArmState.MID), arm));
        operator.y().onTrue(Commands.runOnce(() -> arm.goTo(ArmState.TOP), arm));
        operator.back().onTrue(arm.resetPositionsTo(0, 0));

        operator.rightBumper().onTrue(Commands.runOnce(() -> gripper.goTo(GripperState.INTAKE), gripper));
        operator.leftBumper().onTrue(Commands.runOnce(() -> gripper.goTo(GripperState.RELEASE), gripper));
        operator.b().onTrue(Commands.runOnce(() -> gripper.goTo(GripperState.STOP), gripper));
    }
}
