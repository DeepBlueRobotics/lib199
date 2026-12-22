package org.carlmontrobotics.lib199.swerve;


import static org.wpilib.units.Units.Kilogram;
import static org.wpilib.units.Units.Pounds;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkBaseConfigAccessor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Mass;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.tunable.Selectable;
import org.carlmontrobotics.lib199.MotorControllerFactory;
import org.carlmontrobotics.lib199.MotorControllerType;

/**
 * A class that stores all the variables and methods applicaple to a single swerve module,
 * such as moving, getting encoder values, or configuring PID.
 */
public class SwerveModule implements TelemetryLoggable {
    public enum ModuleType {FL, FR, BL, BR};

    private SwerveConfig config;

    private ModuleType type;
    private String moduleString;
    private SparkBase drive, turn;
    private CANcoder turnEncoder;
    private PIDController drivePIDController;
    private ProfiledPIDController turnPIDController;
    private TrapezoidProfile.Constraints turnConstraints;
    private double driveModifier, turnZeroDeg;
    private Supplier<Float> pitchDegSupplier, rollDegSupplier;
    private boolean reversed;
    private Timer timer;
    private SimpleMotorFeedforward forwardSimpleMotorFF, backwardSimpleMotorFF, turnSimpleMotorFeedforward;
    private double maxControllableAccerlationRps2;
    private double desiredSpeed, lastAngle, maxAchievableTurnVelocityRps, maxAchievableTurnAccelerationRps2, drivetoleranceMPerS, turnToleranceRot, angleDiffRot;

    private double turnSpeedCorrectionVolts, turnFFVolts, turnVolts;
    private double maxTurnVelocityWithoutTippingRps;

    MotorControllerType driveMotorType;
    MotorControllerType turnMotorType;

    SparkBaseConfigAccessor driveConfigAccessor;
    SparkBaseConfigAccessor turnConfigAccessor;

    public SwerveModule(SwerveConfig config, ModuleType type, SparkBase drive, SparkBase turn, CANcoder turnEncoder,
                        int arrIndex, Supplier<Float> pitchDegSupplier, Supplier<Float> rollDegSupplier) {
        driveMotorType = MotorControllerType.getMotorControllerType(drive);
        turnMotorType = MotorControllerType.getMotorControllerType(turn);
        SparkBaseConfig driveConfig = driveMotorType.createConfig();
        SparkBaseConfig turnConfig = turnMotorType.createConfig();
        driveConfigAccessor = MotorControllerFactory.getConfigAccessor(drive);
        turnConfigAccessor = MotorControllerFactory.getConfigAccessor(turn);
        //Telemetry.log("Target Angle (deg)", 0.0);
        this.moduleString = type.toString();
        this.timer = new Timer();
        timer.start();
        // Telemetry.log("num periods",1);
        // Telemetry.log("maxOverShootDegree",1);
        this.config = config;
        this.type = type;
        this.drive = drive;

        driveConfig.inverted(config.driveInversion[arrIndex]);
        turnConfig.inverted(config.turnInversion[arrIndex]);

        double drivePositionFactor = config.wheelDiameterMeters * Math.PI / config.driveGearing;
        final double driveVelocityFactor = drivePositionFactor / 60;
        driveConfig.encoder
            .positionConversionFactor(drivePositionFactor)
            .velocityConversionFactor(driveVelocityFactor);

        maxControllableAccerlationRps2 = 0;
        final double normalForceNewtons = 83.2 /* lbf */ * 4.4482 /* N/lbf */ / 4 /* numModules */;
        double wheelTorqueLimitNewtonMeters = normalForceNewtons * config.mu * config.wheelDiameterMeters / 2;
        double motorTorqueLimitNewtonMeters = wheelTorqueLimitNewtonMeters / config.driveGearing;

        final double neoStallTorqueNewtonMeters = 2.6; //Empirical
        final double neoFreeCurrentAmps = 1.8; //Empirical
        final double neoStallCurrentAmps = 105; //Empirical

        final double vortexStallTorqueNewtonMeters = 3.6; //theoretical?
        final double vortexFreeCurrentAmps = 3.6; //theoretical?
        final double vortexStallCurrentAmps = 211; //theoretical?

        double currentLimitAmps = driveMotorType == MotorControllerType.SPARK_FLEX ? //Assumes that drive motor is either a NEO or NEO Vortex, will need a code struture change when we start using NEO 2.0 potentially for drive
        vortexFreeCurrentAmps + 2*motorTorqueLimitNewtonMeters / vortexStallTorqueNewtonMeters * (vortexStallCurrentAmps-vortexFreeCurrentAmps) : 
        neoFreeCurrentAmps + 2*motorTorqueLimitNewtonMeters / neoStallTorqueNewtonMeters * (neoStallCurrentAmps-neoFreeCurrentAmps);

        driveConfig.smartCurrentLimit(Math.min(50, (int)currentLimitAmps));

        this.forwardSimpleMotorFF = new SimpleMotorFeedforward(config.kForwardVolts[arrIndex],
                                                                config.kForwardVels[arrIndex],
                                                                config.kForwardAccels[arrIndex]);
        this.backwardSimpleMotorFF = new SimpleMotorFeedforward(config.kBackwardVolts[arrIndex],
                                                                config.kBackwardVels[arrIndex],
                                                                config.kBackwardAccels[arrIndex]);

        drivePIDController = new PIDController(config.drivekP[arrIndex],
                                               config.drivekI[arrIndex],
                                               config.drivekD[arrIndex]);

        /* offset for 1 relative encoder count */
        drivetoleranceMPerS = (1.0 
            / (double)(driveConfigAccessor.encoder.getCountsPerRevolution()) * drivePositionFactor) 
            / UnitConversions.millisecondsToSeconds(driveConfigAccessor.encoder.getUvwMeasurementPeriod()* driveConfigAccessor.encoder.getUvwAverageDepth());
        drivePIDController.setTolerance(drivetoleranceMPerS);

        //System.out.println("Velocity Constant: " + (positionConstant / 60));

        this.turn = turn;

        this.turnSimpleMotorFeedforward = new SimpleMotorFeedforward(config.turnkS[arrIndex],
                                                                     config.turnkV[arrIndex],
                                                                     config.turnkA[arrIndex]);

        // Voltage = kS + kV * velocity + kA * acceleration
        // Assume cruising at maximum velocity --> 12 = kS + kV * max velocity + kA * 0 --> max velocity = (12 - kS) / kV
        // Limit the velocity by a factor of 0.5
        maxAchievableTurnVelocityRps = 0.5 * turnSimpleMotorFeedforward.maxAchievableVelocity(12.0, 0);
        maxTurnVelocityWithoutTippingRps = maxAchievableTurnVelocityRps;
        // Assume accelerating while at limited speed --> 12 = kS + kV * limited speed + kA * acceleration
        // acceleration = (12 - kS - kV * limiedSpeed) / kA
        turnToleranceRot = UnitConversions.degreesToRotations(3 * 360/4096.0); /* degree offset for 3 CANCoder counts */
        maxAchievableTurnAccelerationRps2 = 0.5 * turnSimpleMotorFeedforward.maxAchievableAcceleration(12.0, maxAchievableTurnVelocityRps);

        turnConstraints = new TrapezoidProfile.Constraints(maxAchievableTurnVelocityRps, maxAchievableTurnAccelerationRps2);
        lastAngle = 0.0;
        turnPIDController = new ProfiledPIDController(
            config.turnkP[arrIndex],
            config.turnkI[arrIndex],
            config.turnkD[arrIndex],
            turnConstraints);
        turnPIDController.enableContinuousInput(-.5, .5);
        turnPIDController.setTolerance(turnToleranceRot);

        this.driveModifier = config.driveModifier;
        this.reversed = config.reversed[arrIndex];
        this.turnZeroDeg = config.turnZeroDeg[arrIndex];

        CANcoderConfiguration CANconfig = new CANcoderConfiguration();
        CANconfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = .5;
        this.turnEncoder = turnEncoder;
        // CANconfig.MagnetSensor.MagnetOffset=-turnZeroDeg; //done in getModuleAngle.
        this.turnEncoder.getConfigurator().apply(CANconfig);

        turnPIDController.reset(getModuleAngle());

        this.rollDegSupplier = rollDegSupplier;
        this.pitchDegSupplier = pitchDegSupplier;

        SendableRegistry.addLW(this, "SwerveModule", type.toString());

        //do stuff here
        drive.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
        turn.configure(turnConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    }

    public ModuleType getType() {
        return type;
    }

    private double prevTurnVelocity = 0;
    public void periodic() {
        drivePeriodic();
        // updateSmartDashboard();
        turnPeriodic();
    }

    public void drivePeriodic() {
        double actualSpeed = getCurrentSpeed();
        double extraAccel = calculateAntiGravitationalA(pitchDegSupplier.get(), rollDegSupplier.get());
        double targetVoltage = (actualSpeed >= 0 ? forwardSimpleMotorFF : backwardSimpleMotorFF)
            .calculateWithVelocities(
                actualSpeed,
                desiredSpeed + extraAccel * TimedRobot.kDefaultPeriod  //m/s + ( m/s^2 * s )
            );
        // Use robot characterization as a simple physical model to account for internal resistance, frcition, etc.
        // Add a PID adjustment for error correction (also "drives" the actual speed to the desired speed)
        double pidVolts = drivePIDController.calculate(actualSpeed, desiredSpeed);
        // Telemetry.log(moduleString + "Actual Speed", actualSpeed);
        // Telemetry.log(moduleString + "Desired Speed", desiredSpeed);
        if (drivePIDController.atSetpoint()) {
            pidVolts = 0;
        }
        targetVoltage += pidVolts;
        // Telemetry.log(moduleString + " is within drive tolerance", drivePIDController.atSetpoint());
        // Telemetry.log(moduleString + " pidVolts", pidVolts);
        double appliedVoltage = Math.clamp(targetVoltage, -12, 12);
        // Telemetry.log(moduleString + " appliedVoltage", appliedVoltage);

        drive.setVoltage(appliedVoltage);
    }

    public void turnPeriodic() {
        // Turn Control
        {
            double measuredAngleRots = UnitConversions.degreesToRotations(getModuleAngle());
            TrapezoidProfile.State goal = turnPIDController.getGoal();
            // Telemetry.log(moduleString + " goaltrap.position", goal.position);
            // Telemetry.log(moduleString + " goaltrap.velocity", goal.velocity);
            goal = new TrapezoidProfile.State(goal.position, goal.velocity);

            double period = turnPIDController.getPeriod();
            double optimalTurnVelocityRps = Math.abs(MathUtil.inputModulus(goal.position-measuredAngleRots, -.5, .5))/period;

            double maxOverShootDegree = 1;
            // maxOverShootDegree = SmartDashboard.getNumber("maxOverShootDegree",maxOverShootDegree);
            int numPeriods = 1;
            // numPeriods =(int) SmartDashboard.getNumber("num periods",numPeriods);
            maxControllableAccerlationRps2 = (2*(maxOverShootDegree/360))/Math.pow(period*numPeriods,2);
            setMaxTurnVelocity(Math.min(Math.min(maxAchievableTurnVelocityRps, optimalTurnVelocityRps), maxTurnVelocityWithoutTippingRps));
            // Telemetry.log("maxTurnVelocityWithoutTippingRps", maxTurnVelocityWithoutTippingRps);
            // Telemetry.log("maxAcheivableTurnVelcoityRPS", maxAchievableTurnVelocityRps);
            // Telemetry.log("optimalTurnVelocityRPS", optimalTurnVelocityRps);

            turnSpeedCorrectionVolts = turnPIDController.calculate(measuredAngleRots);
            TrapezoidProfile.State state = turnPIDController.getSetpoint();

            // Telemetry.log("previous turn Velocity", prevTurnVelocity);
            // Telemetry.log("state velocity",state.velocity);
            turnFFVolts = turnSimpleMotorFeedforward.calculate(state.velocity);//(state.velocity-prevTurnVelocity) / period);
            turnVolts = turnFFVolts + turnSpeedCorrectionVolts;
            if (!turnPIDController.atGoal()) {
                turn.setVoltage(Math.clamp(turnVolts, -12.0, 12.0));
            } else {
                turn.setVoltage(turnSimpleMotorFeedforward.calculate(goal.velocity));
            }
            prevTurnVelocity = state.velocity;
        }
    }

    /**
     * Move the module to a specified ang
     * le and drive at a specified speed.
     * @param speedMps   The desired speed in m/s.
     * @param angle   The desired angle in degrees.
     */
    public void move(double speedMps, double angle) {
        setSpeed(speedMps);
        if(speedMps != 0.0) {
            //Telemetry.log(moduleString + " Target Angle (deg)", angle);
            angle = MathUtil.inputModulus(UnitConversions.degreesToRotations(angle), -0.5, 0.5);
            setAngle(angle);
        }
    }

    /**
     * Calculates the amount of additional forward accelration needed to combat gravity
     * @param gyroPitchDeg Pitch of gyro in degrees
     * @param gyroRollDeg  Roll of gyro in degrees
     * @return the amount of additional forward accelration needed to combat gravity in m/s^2
     */
    private double calculateAntiGravitationalA(Float gyroPitchDeg, Float gyroRollDeg)
    {
        double moduleAngle = getModuleAngle() * Math.PI / 180; // In Radians
        double moduleRollComponent = Math.sin(moduleAngle);
        double modulePitchComponent = Math.cos(moduleAngle);
        double g = 9.81; //meters per second squared
        // gravitationalA is estimated to work for small angles, not 100% accurate at large angles
        double antiGravitationalA = g * (modulePitchComponent * Math.sin(Math.PI * gyroPitchDeg / 180) - moduleRollComponent * Math.sin(Math.PI * gyroRollDeg / 180));
        // Telemetry.log("AntiGravitational acceleration", antiGravitationalA);
        return antiGravitationalA;
    }

    /**
     * Sets the speed for the drive motor controller.
     * @param speedMps     The desired speed in meters per second.
     */
    private void setSpeed(double speedMps) {
        desiredSpeed = speedMps * driveModifier;
    }

    /**
     * Sets the angle for the turn motor controller.
     * @param angle     The desired angle, between -1/2 rotations clockwise and 1/2 rotations counterclockwise.
     */
    private void setAngle(double angle) {
        double deltaTime = timer.get();
        // Telemetry.log("config.autoCentripetalAccel", config.autoCentripetalAccel);
        timer.reset();
        timer.start();
        double maxDeltaTheta = Math.atan2(deltaTime*config.autoCentripetalAccel,(Math.abs(getCurrentSpeed())));
        maxTurnVelocityWithoutTippingRps = UnitConversions.degreesToRotations(maxDeltaTheta*180/Math.PI)/deltaTime;
        //Telemetry.log(moduleString + "Target Angle:", 360 * angle * (reversed ? -1 : 1));

        // Find the minimum distance to travel from lastAngle to angle and determine the
        // correct direction to trvel the minimum distance. This is used in order to accurately
        // calculate the goal velocity.
        angleDiffRot = MathUtil.inputModulus(angle - lastAngle, -1/2, 1/2);
        // Telemetry.log(moduleString + " angleDiff (deg)", angleDiff);

        turnPIDController.setGoal(new TrapezoidProfile.State(angle * (reversed ? -1 : 1), 0));
        lastAngle = angle;
    }

    /**
     * Gets the current angle of the module
     * @return module angle in degrees
     */
    public double getModuleAngle() {
        return MathUtil.inputModulus(UnitConversions.rotationsToDegrees(turnEncoder.getAbsolutePosition().getValueAsDouble()) - turnZeroDeg, -180, 180);
    }

    /**
     * Gets the current state (speed and angle) of this module.
     * @return A SwerveModuleVelocity object representing the speed and angle of the module.
     */
    public SwerveModuleVelocity getCurrentState() {
        return new SwerveModuleVelocity(getCurrentSpeed(), Rotation2d.fromDegrees(getModuleAngle()));
    }

    /**
     * Gets the current position (distance and angle) of this module.
     * @return A SwerveModulePosition object representing the distance and angle of the module.
     */
    public SwerveModulePosition getCurrentPosition() {
        return new SwerveModulePosition(getCurrentDistance(), Rotation2d.fromDegrees(getModuleAngle()));
    }

    public double getCurrentDistance() {
        return drive.getEncoder().getPosition();
    }

    public double getCurrentSpeed() {
        return drive.getEncoder().getVelocity();
    }

    /**
     * Updates SmartDashboard with information about this module.
     *
     * @deprecated Put this Sendable to SmartDashboard instead
     */
    @Deprecated
    public void updateSmartDashboard() {
        // Display the position of the quadrature encoder.
        Telemetry.log(moduleString + " Incremental Position", turnEncoder.getPosition().getValueAsDouble());
        // Display the position of the analog encoder.
        Telemetry.log(moduleString + " Absolute Angle (deg)", UnitConversions.rotationsToDegrees(turnEncoder.getAbsolutePosition().getValueAsDouble()));
        // Display the module angle as calculated using the absolute encoder.
        Telemetry.log(moduleString + " Turn Measured Pos (deg)", getModuleAngle());
        Telemetry.log(moduleString + " QuadratureEncoder Position", drive.getEncoder().getPosition());
        // Display the speed that the robot thinks it is travelling at.
        Telemetry.log(moduleString + " Current Speed", getCurrentSpeed());
        Telemetry.log(moduleString + " Drive is at Goal", drivePIDController.atSetpoint());
        Telemetry.log(moduleString + " Turn Setpoint Pos (deg)", turnPIDController.getSetpoint().position);
        Telemetry.log(moduleString + " Turn Setpoint Vel (dps)", turnPIDController.getSetpoint().velocity);
        Telemetry.log(moduleString + " Turn Goal Pos (deg)", turnPIDController.getGoal().position);
        Telemetry.log(moduleString + " Turn Goal Vel (dps)", turnPIDController.getGoal().velocity);
        //Telemetry.log("Gyro Pitch", pitchDegSupplier.get());
        //Telemetry.log("Gyro Roll", rollDegSupplier.get());
        Telemetry.log(moduleString + "Antigravitational Acceleration", calculateAntiGravitationalA(pitchDegSupplier.get(), rollDegSupplier.get()));
        Telemetry.log(moduleString + " Turn is at Goal", turnPIDController.atGoal());

        Telemetry.log(moduleString + "Turn PID Output (Volts)", turnSpeedCorrectionVolts);
        Telemetry.log(moduleString + "Turn FF Output (Volts)", turnFFVolts);
        Telemetry.log(moduleString + "Turn Total Output (Volts)", turnVolts);
    }
        // tuning PID + FF values
        TunableDouble drivekPTunable = Tunables.addDouble(moduleString + "Drive kP", drivePIDController.getP());
        double drivekP = drivekPTunable.get();
        if (drivePIDController.getP() != drivekP) {
            drivePIDController.setP(drivekP);
        }
        TunableDouble drivekDTunable = Tunables.addDouble(moduleString + "Drive kD", drivePIDController.getD());
        double drivekD = drivekDTunable.get();
        if (drivePIDController.getD() != drivekD) {
            drivePIDController.setD(drivekD);
        }
        TunableDouble driveToleranceTunable = Tunables.addDouble(moduleString + " Drive Tolerance", drivePIDController.getErrorTolerance());
        double driveTolerance = driveToleranceTunable.get();
        if (drivePIDController.getErrorTolerance() != driveTolerance) {
            drivePIDController.setTolerance(driveTolerance);
        }
        TunableDouble drivekSTunable = Tunables.addDouble(moduleString + " Drive kS", forwardSimpleMotorFF.getKs());
        double drivekS = drivekSTunable.get();
        TunableDouble drivekVTunable = Tunables.addDouble(moduleString + " Drive kV", forwardSimpleMotorFF.getKv());
        double drivekV = drivekVTunable.get();
        TunableDouble drivekATunable = Tunables.addDouble(moduleString + " Drive kA", forwardSimpleMotorFF.getKa());
        double drivekA = drivekATunable.get();
        if (forwardSimpleMotorFF.getKs() != drivekS || forwardSimpleMotorFF.getKv() != drivekV || forwardSimpleMotorFF.getKa() != drivekA.get()) {
            forwardSimpleMotorFF = new SimpleMotorFeedforward(drivekS, drivekV, drivekA);
            backwardSimpleMotorFF = new SimpleMotorFeedforward(drivekS, drivekV, drivekA);
        }

        TunableDouble kPtunable = Tunables.addDouble(moduleString + " Swerve kP", turnPIDController.getP());
        double kP = kPtunable.get();
        if (turnPIDController.getP() != kP) {
            turnPIDController.setP(kP);
        }
        TunableDouble kDTunable = Tunables.addDouble(moduleString + "Swerve kD", turnPIDController.getD());
        double kD = kDTunable.get();
            turnPIDController.setD(kD);

        TunableDouble turnToleranceTunable = Tunables.addDouble(moduleString + "Swerve Turn Tolerance", turnToleranceRot);
        double turnTolerance = turnToleranceTunable.get();
        if (turnPIDController.getPositionTolerance() != turnTolerance) {
            turnPIDController.setTolerance(turnTolerance);
        }
        TunableDouble kSTunable = Tunables.addDouble(moduleString + "Swerve kS", turnSimpleMotorFeedforward.getKs());
        double kS = kSTunable.get();
        TunableDouble kVTunable = Tunables.addDouble(moduleString + "Swerve kV", turnSimpleMotorFeedforward.getKa());
        double kV = kVTunable.get();
        TunableDouble kATunable = Tunables.addDouble(moduleString + "Swerve kA", turnSimpleMotorFeedforward.getKa());
        double kA = kATunable.get();
        if (turnSimpleMotorFeedforward.getKs() != kS || turnSimpleMotorFeedforward.getKv() != kV || turnSimpleMotorFeedforward.getKa() != kA) {
            turnSimpleMotorFeedforward = new SimpleMotorFeedforward(kS, kV, kA);
            maxAchievableTurnVelocityRps = 0.5 * turnSimpleMotorFeedforward.maxAchievableVelocity(12.0, 0);
            maxAchievableTurnAccelerationRps2 = 0.5 * turnSimpleMotorFeedforward.maxAchievableAcceleration(12.0, maxAchievableTurnVelocityRps);
        }
    }

    public void toggleMode() {
        if (driveConfigAccessor.getIdleMode() == IdleMode.kBrake && turnConfigAccessor.getIdleMode() == IdleMode.kBrake) coast();
        else brake();
    }

    public void brake() {
        SparkBaseConfig config = driveMotorType.createConfig().idleMode(IdleMode.kBrake);
        drive.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        config = turnMotorType.createConfig().idleMode(IdleMode.kBrake);
        turn.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    public void coast() {
        SparkBaseConfig config = driveMotorType.createConfig().idleMode(IdleMode.kCoast);

        drive.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
        config = turnMotorType.createConfig().idleMode(IdleMode.kCoast);
        turn.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    /**
     *
     * @param maxVel velocity in rot/s
     */
    public void setMaxTurnVelocity(double maxVel) {
        turnConstraints = new TrapezoidProfile.Constraints(maxVel, Math.min(maxControllableAccerlationRps2,maxAchievableTurnAccelerationRps2));
        Telemetry.log("trap.maxvel", maxVel);
        Telemetry.log("trap.maxAccel", turnConstraints.maxAcceleration);
        turnPIDController.setConstraints(turnConstraints);
    }

    @Override
    public void logTo(TelemetryTable table){
        
        table.setType("SwerveModule");
        table.log("Incremental Position", turnEncoder.getPosition().getValueAsDouble());
        table.log("Absolute Angle (deg)", UnitConversions.rotationsToDegrees(turnEncoder.getAbosluteposition().getValueAsDouble()));
        table.log("Turn Measured Pos (deg)", getModuleAngle());
        table.log("QuadratureEncoder Position", drive.getEncoder().getPosition());
        //display speed robot thinks it's driving at
        table.log("Current Speed", getCurrentSpeed());
        table.log("Turn Setpoint Pos (deg)", turnPIDController.getSetpoint().position);
        table.log("Turn Setpoint Vel (dps)", turnPIDController.getSetpoint().velocity);
        table.log("Turn Goal Pos (deg)", turnPIDController.getGoal().position);
        table.log("Turn Goal Vel (dps)", turnPIDController.getGoal().velocity);
        table.log("Antigravitational Acceleration", calculateAntiGravitationalA(pitchDegSupplier.get(), rollDegSupplier.get()));
        table.log("Turn is at Goal", turnPIDController.atGoal());
        table.log("Error (deg)", turnPIDController.getPositionError());
        table.log("Desired Speed (mps)", drivePIDController.getSetpoint());
        table.log("Angle Diff (deg)", angleDiffRot);
        
        table.log("Turn PID Output", turnSpeedCorrectionVolts);
        table.log("Turn FF Output", turnFFVolts);
        table.log("Turn Total Output", turnVolts);
    }

    public void initSendable(SendableBuilder builder) {
        builder.setActuator(true);
        builder.setSafeState(() -> setSpeed(0));
    }
    /**
     * Create and return a SwerveModuleSim that simulates the physics of this swerve module.
     *
     * @param massOnWheel the mass on the wheel of this module (typically the mass of the robot divided by the number of modules)
     * @param turnGearing the gearing reduction between the turn motor and the module
     * @param turnMoiKgM2 the moment of inertia of the part of the module turned by the turn motor (in kg m^2)
     * @return a SwerveModuleSim that simulates the physics of this swerve module.
     */
    public SwerveModuleSim createSim(Mass massOnWheel, double turnGearing, double turnMoiKgM2) {
        double driveMoiKgM2 =  massOnWheel.in(Kilogram) * Math.pow(config.wheelDiameterMeters/2, 2);
        return new SwerveModuleSim(drive.getDeviceId(), config.driveGearing, driveMoiKgM2,
            turn.getDeviceId(), turnEncoder.getDeviceID(), turnGearing, turnMoiKgM2);
    }

    /**
     *
     * @return a SwerveModuleSim that simulates this swerve module assuming it is one of 4 MK4i modules on our 114 lb 2024 robot.
     */
    public SwerveModuleSim createSim() {
        return createSim(Pounds.of(114.0/4), 150.0/7, 0.0313);
    }
