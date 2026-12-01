package frc.robot.subsystems.vision;

import org.frc5572.robotools.annotations.typestate.AltMethod;
import org.frc5572.robotools.annotations.typestate.OptionalField;
import org.frc5572.robotools.annotations.typestate.RequiredField;
import org.frc5572.robotools.annotations.typestate.TypeStateBuilder;
import org.jspecify.annotations.NullMarked;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Time;

/** Constants for a camera */
@NullMarked
public class CameraConstants {

    public final String name;
    public final int height;
    public final int width;
    public final Rotation2d horizontalFieldOfView;
    public final Frequency simFps;
    public final Time simLatency;
    public final Time latencyStdDev;
    public final double calibrationErrorMean;
    public final double calibrationErrorStdDev;
    public final Transform3d robotToCamera;
    public final double translationError;
    public final double rotationError;
    public final double singleTagError;

    /** Constants for a camera */
    @TypeStateBuilder(value = "CameraConstantsBuilder", linear = true)
    public CameraConstants(@RequiredField String name, @RequiredField int height,
        @RequiredField int width,
        @RequiredField(alt = @AltMethod(type = double.class, parameter_name = "degrees",
            value = "edu.wpi.first.math.geometry.Rotation2d.fromDegrees(degrees)")) Rotation2d horizontalFieldOfView,
        @RequiredField(alt = @AltMethod(type = double.class, parameter_name = "hz",
            value = "edu.wpi.first.units.Units.Hertz.of(hz)")) Frequency simFps,
        @RequiredField(alt = @AltMethod(type = double.class, parameter_name = "seconds",
            value = "edu.wpi.first.units.Units.Seconds.of(seconds)")) Time simLatency,
        @RequiredField(alt = @AltMethod(type = double.class, parameter_name = "seconds",
            value = "edu.wpi.first.units.Units.Seconds.of(seconds)")) Time latencyStdDev,
        @RequiredField double calibrationErrorMean, @RequiredField double calibrationErrorStdDev,
        @RequiredField Transform3d robotToCamera, @OptionalField("0.3") double translationError,
        @OptionalField("edu.wpi.first.math.util.Units.degreesToRadians(3)") double rotationError,
        @OptionalField("0.2") double singleTagError) {
        this.name = name;
        this.height = height;
        this.width = width;
        this.horizontalFieldOfView = horizontalFieldOfView;
        this.simFps = simFps;
        this.simLatency = simLatency;
        this.latencyStdDev = latencyStdDev;
        this.calibrationErrorMean = calibrationErrorMean;
        this.calibrationErrorStdDev = calibrationErrorStdDev;
        this.robotToCamera = robotToCamera;
        this.translationError = translationError;
        this.rotationError = rotationError;
        this.singleTagError = singleTagError;
    }



}
