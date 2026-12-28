package frc.robot;

public final class Constants {
    public static final class CanIDS {
        public static final int LeftLeader = 1;
        public static final int LeftFollower = 2;
        public static final int RightLeader = 3;
        public static final int RightFollower = 4;
        public static final int GripperMotor = 5;
        public static final int ShoulderMotor = 9;
        public static final int ElbowMotor = 31;
        public static final int ElevatorMotor = 9;
    }

    public static final class CurrentLimits {
        public static final int DriveAmps = 40;
        public static final int GripperAmps = 20;
        public static final int ShoulderAmps = 60;
        public static final int ElbowAmps = 40;
        public static final int ElevatorAmps = 60;
    }

    public static final class PID {
        public static final double P = 0.02;
        public static final double I = 0.0;
        public static final double D = 0.004;
    }

    public static final class FeedForward {
        public static final double kS = 0.0;
        public static final double kG = 0.48;
        public static final double kV = 0.0;
        public static final double kA = 0.0;
    }

    public static final class Limits {
        public static final double ElevatorMinMeters = 0.0;
        public static final double ElevatorMaxMeters = 1.2;
    }

    public static final class MeasureMents {
        public static final double ElevatorSpoolDiameterMeters = 0.04;
        public static final double ElevatorGearRatio = 6.0;
        public static final double ElevatorStageMultipier = 1.0;
    }

    public static final class Setpoints {
        public static final double ElevatorBottomMeters = 0.05;
        public static final double ElevatorFirstMiddleMeters = 0.45;
        public static final double ElevatorSecondMiddleMeters = 0.85;
        public static final double ElevatorTopMeters = 1.15;
    }
}
