package frc.robot.subsystems.swerve.mod;

import static edu.wpi.first.units.Units.Meters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import org.junit.jupiter.api.Test;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants;
import frc.robot.util.constants.CANcoderConstants;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.TalonFXConstants;

class SwerveModuleCouplingTest {

    /** IO that reports whatever the test sets and records the last commands. */
    private static final class FakeIO implements SwerveModuleIO {
        double[] driveRad = new double[0];
        Rotation2d[] angle = new Rotation2d[0];
        double angleVelocity = 0.0;
        Rotation2d currentAngle = Rotation2d.kZero;

        double commandedDriveRadPerSec;
        Rotation2d commandedAngle = Rotation2d.kZero;
        double commandedSteerVelocity;

        @Override
        public void updateInputs(SwerveModuleInputs inputs) {
            inputs.odometryDrivePositionsRad = driveRad;
            inputs.odometryAnglePositions = angle;
            // No velocities/timestamps: latency compensation falls back to raw values.
            inputs.odometryDriveVelocityRadsPerSec = new double[0];
            inputs.odometryDriveTimestamps = new double[0];
            inputs.odometryAngleVelocityRadsPerSec = new double[0];
            inputs.odometryAngleTimestamps = new double[0];
            inputs.angleVelocityRadPerSec = angleVelocity;
            inputs.anglePosition = currentAngle;
        }

        @Override
        public void runDriveOpenLoop(double output) {}

        @Override
        public void runAngleOpenLoop(double output) {}

        @Override
        public void runDriveVelocity(double velocityRadPerSec, double feedforward) {
            commandedDriveRadPerSec = velocityRadPerSec;
        }

        @Override
        public void runAnglePosition(Rotation2d rotation, double velocityRadPerSec) {
            commandedAngle = rotation;
            commandedSteerVelocity = velocityRadPerSec;
        }

        @Override
        public void applyDriveConstants(TalonFXConstants motor, PIDConstants pid) {}

        @Override
        public void applyAngleConstants(TalonFXConstants motor, PIDConstants pid) {}

        @Override
        public void applyEncoderConstants(CANcoderConstants encoder) {}

        @Override
        public void setDriveBrakeMode(boolean enabled) {}

        @Override
        public void setAngleBrakeMode(boolean enabled) {}
    }

    private static double couplingPerSteer() {
        var kind = Constants.Swerve.modulesConstants[0].kind;
        return kind.couplingRatio / kind.driveGearRatio;
    }

    @Test
    void steeringInPlaceDoesNotMoveOdometry() {
        FakeIO io = new FakeIO();
        SwerveModule module = new SwerveModule(0, io);
        double k = couplingPerSteer();

        // Spin the module 2.5 turns in place (wheel not rolling). The drive encoder moves by
        // k per steer radian; the angle is reported wrapped, as Rotation2d does.
        int samples = 5;
        double steer = 0.0;
        double firstDistance = Double.NaN;
        for (int loop = 0; loop < 40; loop++) {
            io.driveRad = new double[samples];
            io.angle = new Rotation2d[samples];
            for (int i = 0; i < samples; i++) {
                steer += 2.5 * 2 * Math.PI / (40 * samples);
                io.driveRad[i] = 3.0 + steer * k; // 3.0: arbitrary starting drive position
                io.angle[i] = Rotation2d.fromRadians(MathUtil.angleModulus(steer));
            }
            module.updateInputs();
            module.periodic(new double[samples]);
            for (int i = 0; i < samples; i++) {
                double d = module.getOdometryPosition(i).distanceMeters;
                if (Double.isNaN(firstDistance)) {
                    firstDistance = d;
                }
                assertEquals(firstDistance, d, 1e-9, "distance changed while steering in place");
            }
        }
    }

    @Test
    void rollingWhileSteeringKeepsRolledDistance() {
        FakeIO io = new FakeIO();
        SwerveModule module = new SwerveModule(0, io);
        double k = couplingPerSteer();
        double r = Constants.Swerve.wheelRadius.in(Meters);

        // Wheel rolls 10 rad while the module steers 1 rad: encoder sees 10 + k.
        io.driveRad = new double[] {0.0, 10.0 + k};
        io.angle = new Rotation2d[] {Rotation2d.kZero, Rotation2d.fromRadians(1.0)};
        module.updateInputs();
        module.periodic(new double[2]);
        double rolled = module.getOdometryPosition(1).distanceMeters
            - module.getOdometryPosition(0).distanceMeters;
        assertEquals(10.0 * r, rolled, 1e-9);
    }

    @Test
    void setDesiredStateAddsCouplingAndCosineCompensation() {
        FakeIO io = new FakeIO();
        SwerveModule module = new SwerveModule(0, io);
        double k = couplingPerSteer();
        double r = Constants.Swerve.wheelRadius.in(Meters);

        // Steering steadily at 3 rad/s long enough for the 50 ms filter to settle.
        io.angleVelocity = 3.0;
        io.currentAngle = Rotation2d.fromDegrees(30);
        for (int i = 0; i < 100; i++) {
            module.updateInputs();
            module.periodic(new double[0]);
        }

        // Target 30 degrees from the current angle: speed scaled by cos(30 deg).
        module.setDesiredState(new SwerveModuleState(2.0, Rotation2d.fromDegrees(60)));
        double expected = 2.0 * Math.cos(Math.toRadians(30)) / r + 3.0 * k;
        assertEquals(expected, io.commandedDriveRadPerSec, 1e-6);
        assertEquals(60.0, io.commandedAngle.getDegrees(), 1e-9);

        // Target more than 90 degrees away: optimized to the opposite direction, reversed.
        module.setDesiredState(new SwerveModuleState(2.0, Rotation2d.fromDegrees(-150)));
        assertEquals(30.0, io.commandedAngle.getDegrees(), 1e-9);
        assertEquals(-2.0 / r + 3.0 * k, io.commandedDriveRadPerSec, 1e-6);
    }

    @Test
    void mathHelpers() {
        assertEquals(0.0, SwerveModuleMath.cosineScale(1.0, Math.PI, 0.0), 0.0);
        assertEquals(0.5, SwerveModuleMath.cosineScale(1.0, Math.PI / 3, 0.0), 1e-12);
        // Wraps across +-pi: 179 deg -> -179 deg is +2 deg.
        assertEquals(Math.toRadians(2) / 0.02, SwerveModuleMath.steerVelocityFeedforward(
            Math.toRadians(179), Math.toRadians(-179), 0.02), 1e-9);
        assertEquals(Math.toRadians(2) * 0.5, SwerveModuleMath.couplingDelta(
            Math.toRadians(179), Math.toRadians(-179), 0.5), 1e-12);
        // CTRE's coefficient at 250 Hz corresponds to a 50 ms time constant.
        assertEquals(0.07688365361336424, SwerveModuleMath.lowPassAlpha(0.004, 0.05), 1e-12);
    }
}
