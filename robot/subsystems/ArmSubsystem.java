package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ArmSubsystem extends SubsystemBase {
    public enum ArmState {
        BOTTOM(10, 15, ClosedLoopSlot.kSlot1),
        MID(55, 80, ClosedLoopSlot.kSlot0),
        TOP(95, 135, ClosedLoopSlot.kSlot0);

        public final double shoulderRotations;
        public final double elbowRotations;
        public final ClosedLoopSlot slot;

        ArmState(double shoulderDeg, double elbowDeg, ClosedLoopSlot slot) {
            this.shoulderRotations = (shoulderDeg / 360.0) * 133.0;
            this.elbowRotations = (elbowDeg / 360.0) * 138.0;
            this.slot = slot;
        }
    }

    private final SparkMax shoulderNeo = new SparkMax(9, MotorType.kBrushless);
    private final SparkMax elbowNeo = new SparkMax(31, MotorType.kBrushless);
    private final SparkClosedLoopController shoulderPID = shoulderNeo.getClosedLoopController();
    private final SparkClosedLoopController elbowPID = elbowNeo.getClosedLoopController();

    private ArmState currentState = ArmState.BOTTOM;

    public ArmSubsystem() {
        SparkMaxConfig shoulderConfig = new SparkMaxConfig();
        shoulderConfig.closedLoop
            .p(0.02, ClosedLoopSlot.kSlot0)
            .i(0, ClosedLoopSlot.kSlot0)
            .d(0.004, ClosedLoopSlot.kSlot0)
            .outputRange(-1, 1, ClosedLoopSlot.kSlot0)
            .p(0.02, ClosedLoopSlot.kSlot1)
            .i(0, ClosedLoopSlot.kSlot1)
            .d(0.004, ClosedLoopSlot.kSlot1)
            .outputRange(-0.3, 0.3, ClosedLoopSlot.kSlot1);

        shoulderConfig.inverted(true);
        shoulderConfig.idleMode(IdleMode.kBrake);

        SparkMaxConfig elbowConfig = new SparkMaxConfig();
        elbowConfig.closedLoop
            .p(0.02, ClosedLoopSlot.kSlot0)
            .i(0, ClosedLoopSlot.kSlot0)
            .d(0.004, ClosedLoopSlot.kSlot0)
            .outputRange(-1, 1, ClosedLoopSlot.kSlot0)
            .p(0.02, ClosedLoopSlot.kSlot1)
            .i(0, ClosedLoopSlot.kSlot1)
            .d(0.004, ClosedLoopSlot.kSlot1)
            .outputRange(-0.3, 0.3, ClosedLoopSlot.kSlot1);

        elbowConfig.idleMode(IdleMode.kBrake);

        shoulderNeo.configure(shoulderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        elbowNeo.configure(elbowConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public void goTo(ArmState state) {
        currentState = state;
        shoulderPID.setSetpoint(state.shoulderRotations, ControlType.kPosition, state.slot);
        elbowPID.setSetpoint(state.elbowRotations, ControlType.kPosition, state.slot);
    }

    public ArmState getState() {
        return currentState;
    }

    public Command resetPositionsTo(double shoulderDeg, double elbowDeg) {
        return runOnce(() -> {
            shoulderNeo.stopMotor();
            elbowNeo.stopMotor();
            shoulderNeo.getEncoder().setPosition((shoulderDeg / 360.0) * 133.0);
            elbowNeo.getEncoder().setPosition((elbowDeg / 360.0) * 138.0);
        }).ignoringDisable(true);
    }
}
