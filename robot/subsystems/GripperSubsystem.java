package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class GripperSubsystem extends SubsystemBase {
    public enum GripperState {
        STOP(0.0),
        INTAKE(0.6),
        RELEASE(-0.5);

        public final double output;

        GripperState(double output) {
            this.output = output;
        }
    }

    private final SparkMax gripperNeo = new SparkMax(5, MotorType.kBrushless);
    private GripperState currentState = GripperState.STOP;

    public GripperSubsystem() {
        SparkMaxConfig gripperConfig = new SparkMaxConfig();
        gripperNeo.configure(gripperConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public void goTo(GripperState state) {
        currentState = state;
        gripperNeo.set(state.output);
    }

    public GripperState getState() {
        return currentState;
    }

}
