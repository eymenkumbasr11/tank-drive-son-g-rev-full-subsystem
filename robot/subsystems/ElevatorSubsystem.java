package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ElevatorSubsystem extends SubsystemBase {
    public enum ElevatorState {
        BOTTOM(5, ClosedLoopSlot.kSlot1),
        MID(85, ClosedLoopSlot.kSlot0),
        TOP(170, ClosedLoopSlot.kSlot0);

        public final double position;
        public final ClosedLoopSlot slot;

        ElevatorState(double position, ClosedLoopSlot slot) {
            this.position = position;
            this.slot = slot;
        }
    }

    private final SparkMax firstneo = new SparkMax(9, MotorType.kBrushless);
    private final SparkMax secondneo = new SparkMax(31, MotorType.kBrushless);
    private final SparkClosedLoopController neoPID = firstneo.getClosedLoopController();

    private final double GEAR_RATIO = 6;
    private ElevatorState currentState = ElevatorState.BOTTOM;

    public ElevatorSubsystem() {
        SparkMaxConfig neoConfig = new SparkMaxConfig();
        neoConfig.closedLoop
            .p(0.014, ClosedLoopSlot.kSlot0)
            .i(0, ClosedLoopSlot.kSlot0)
            .d(0.0056, ClosedLoopSlot.kSlot0)
            .outputRange(-1, 1, ClosedLoopSlot.kSlot0)
            .p(0.014, ClosedLoopSlot.kSlot1)
            .i(0, ClosedLoopSlot.kSlot1)
            .d(0.0056, ClosedLoopSlot.kSlot1)
            .outputRange(-0.3, 0.3, ClosedLoopSlot.kSlot1);

        neoConfig.closedLoop.feedForward
            .kG(0.48, ClosedLoopSlot.kSlot0)
            .kG(0.48, ClosedLoopSlot.kSlot1);

        neoConfig.inverted(true);
        neoConfig.idleMode(IdleMode.kBrake);
        neoConfig.encoder.positionConversionFactor(GEAR_RATIO).velocityConversionFactor(GEAR_RATIO);

        SparkMaxConfig secondneoconfig = new SparkMaxConfig();
        secondneoconfig.idleMode(IdleMode.kBrake);
        secondneoconfig.follow(9);

        firstneo.configure(neoConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        secondneo.configure(secondneoconfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public void goTo(ElevatorState state) {
        currentState = state;
        neoPID.setSetpoint(state.position, ControlType.kPosition, state.slot);
    }

    public ElevatorState getState() {
        return currentState;
    }

    public Command resetPositionTo(double position) {
        return runOnce(() -> {
            firstneo.stopMotor();
            firstneo.getEncoder().setPosition(position);
        }).ignoringDisable(true);
    }
}
