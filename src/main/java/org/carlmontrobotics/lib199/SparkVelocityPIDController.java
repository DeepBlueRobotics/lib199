package org.carlmontrobotics.lib199;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.config.ClosedLoopConfig;
import org.wpilib.tunable.Tunables;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;


public class SparkVelocityPIDController implements TelemetryLoggable {

    private final SparkBase spark;
    private final SparkClosedLoopController pidController;
    private final RelativeEncoder encoder;
    private final String name;
    private final String prefix;
    private double targetSpeed, tolerance;
    private double currentP, currentI, currentD, kS, kV;

    /**
     * Controls the velocity of a REV Spark motor controller using PID and feedforward.
     */
    public SparkVelocityPIDController(String name, SparkBase spark, double defaultP, double defaultI, double defaultD, double kS, double kV, double targetSpeed, double tolerance) {
        this.spark = spark;
        this.pidController = spark.getClosedLoopController();
        this.encoder = spark.getEncoder();
        this.name = name;
        this.prefix = "SparkVelocityPIDController/" + name + "/" + spark.getDeviceId();
        this.targetSpeed = targetSpeed;
        this.tolerance = tolerance;

        spark.configure(MotorControllerType.getMotorControllerType(spark).createConfig().apply(
            new ClosedLoopConfig().pid(
                this.currentP = defaultP,
                this.currentI = defaultI,
                this.currentD = defaultD
            )),
            ResetMode.kNoResetSafeParameters,//we only want to change pid params
            PersistMode.kNoPersistParameters);
        this.kS = kS;
        this.kV = kV;

        pidController.setSetpoint(targetSpeed, ControlType.kVelocity, ClosedLoopSlot.kSlot0, calculateFF(targetSpeed));
        initTunables();
        TelemetryTable defaultTable = Telemetry.getTable(prefix);
        Lib199Subsystem.registerPeriodic(() -> logTo(defaultTable));

    }

    public RelativeEncoder getEncoder() {
        return encoder;
    }

    public boolean isAtTargetSpeed() {
        return Math.abs(encoder.getVelocity().get() - targetSpeed) <= tolerance;
    }

    public String getName() {
        return name;
    }

    public double getTargetSpeed() {
        return targetSpeed;
    }

    public void setTargetSpeed(double targetSpeed) {
        if(targetSpeed == this.targetSpeed) return;
        this.targetSpeed = targetSpeed;
        pidController.setSetpoint(targetSpeed, ControlType.kVelocity, ClosedLoopSlot.kSlot0, calculateFF(targetSpeed));
    }

    public double getTolerance() {
        return tolerance;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    public double calculateFF(double velocity) {
        return kS * Math.signum(velocity) + kV * velocity;
    }

    private void instantClosedLoopConfig(ClosedLoopConfig clConfig) {
        spark.configure(MotorControllerType.getMotorControllerType(spark).createConfig().apply(clConfig), ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void logTo(TelemetryTable table) {
        table.setType("SparkVelocityPIDController");
        table.log("Current Speed", encoder.getVelocity());
        table.log("Target Speed", targetSpeed);
        table.log("Tolerance", tolerance);
    }

    public void initTunables() {
        Tunables.publishDouble(prefix + "/P",
            () -> currentP,
            p -> {
                currentP = p;
                instantClosedLoopConfig(new ClosedLoopConfig().p(p));
        });
        Tunables.publishDouble(prefix + "/I",
            () -> currentI,
            i -> {
                currentI = i;
                instantClosedLoopConfig(new ClosedLoopConfig().i(i));
        });
        Tunables.publishDouble(prefix + "/D",
            () -> currentD,
            d -> {
                currentD = d;
                instantClosedLoopConfig(new ClosedLoopConfig().d(d));
        });

        Tunables.publishDouble(prefix + "/Target Speed",
        this::getTargetSpeed,
        this::setTargetSpeed);

        Tunables.publishDouble(prefix + "/Tolerance",
        this::getTolerance,
        this::setTolerance);
    }
}