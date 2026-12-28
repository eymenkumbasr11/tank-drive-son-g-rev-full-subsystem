package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {
    private final SparkMax leftLeader = new SparkMax(1, MotorType.kBrushless);
    private final SparkMax leftFollower = new SparkMax(2, MotorType.kBrushless);
    private final SparkMax rightLeader = new SparkMax(3, MotorType.kBrushless);
    private final SparkMax rightFollower = new SparkMax(4, MotorType.kBrushless);

    private final DifferentialDrive drive = new DifferentialDrive(leftLeader, rightLeader);
    private final AHRS navx = new AHRS(NavXComType.kMXP_SPI);

    public DriveSubsystem() {
        SparkMaxConfig leftConfig = new SparkMaxConfig();
        leftConfig.idleMode(IdleMode.kBrake);

        SparkMaxConfig leftFollowConfig = new SparkMaxConfig();
        leftFollowConfig.idleMode(IdleMode.kBrake);
        leftFollowConfig.follow(1);

        SparkMaxConfig rightConfig = new SparkMaxConfig();
        rightConfig.inverted(true).idleMode(IdleMode.kBrake);

        SparkMaxConfig rightFollowConfig = new SparkMaxConfig();
        rightFollowConfig.idleMode(IdleMode.kBrake);
        rightFollowConfig.follow(3);

        leftLeader.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        leftFollower.configure(leftFollowConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightLeader.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightFollower.configure(rightFollowConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public void arcadeDrive(double speed, double rotation) {
        drive.arcadeDrive(speed, rotation);
    }

    public Rotation2d getHeading() {
        return navx.getRotation2d();
    }

    public void zeroHeading() {
        navx.reset();
    }
}
