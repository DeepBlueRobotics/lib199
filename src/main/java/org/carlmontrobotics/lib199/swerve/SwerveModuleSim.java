package org.carlmontrobotics.lib199.swerve;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Timer;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.SimDeviceSim;

public class SwerveModuleSim {
    private SimDeviceSim driveMotorSim, driveEncoderSim, turnMotorSim, turnEncoderSim;
    private DCMotorSim drivePhysicsSim, turnPhysicsSim;
    private double driveGearing;
    private Timer timer = new Timer();

    /**
     * Constructs a SwerveModuleSim that simulates the physics of a swerve module.
     *
     * @param drivePortNum the port of the SparkMax drive motor
     * @param driveGearing the gearing reduction between the drive motor and the wheel
     * @param driveMoiKgM2 the effective moment of inertia around the wheel axle (typciall the mass of the robot divided the number of modules times the square of the wheel radius)
     * @param turnMotorPortNum the port of the SparkMax turn motor
     * @param turnEncoderPortNum the port of the CANCoder measuring the module's angle
     * @param turnGearing the gearing reduction between the turn motor and the module
     * @param turnMoiKgM2 the moment of inertia of the part of the module turned by the turn motor (in kg m^2)
     */
    public SwerveModuleSim(int drivePortNum, double driveGearing, double driveMoiKgM2,
                            int turnMotorPortNum, int turnEncoderPortNum, double turnGearing, double turnMoiKgM2) {
        driveMotorSim = new SimDeviceSim("CANMotor:CANSparkMax", drivePortNum);
        driveEncoderSim = new SimDeviceSim("CANEncoder:CANSparkMax", drivePortNum);
        DCMotor dcmotor = DCMotor.getNeo(1);
        drivePhysicsSim = new DCMotorSim(Models.angularPositionFromPhysicalConstants(dcmotor, driveMoiKgM2, driveGearing),  dcmotor);//FIXME WHAT DO WE WANT THE MEASUREMENT STDDEVS TO BE? (LAST ARG)
        this.driveGearing = driveGearing;

        turnMotorSim = new SimDeviceSim("CANMotor:CANSparkMax", turnMotorPortNum);
        turnEncoderSim = new SimDeviceSim("CANDutyCycle:CANCoder", turnEncoderPortNum);
        turnPhysicsSim = new DCMotorSim(
            Models.angularPositionFromPhysicalConstants(dcmotor, turnMoiKgM2, turnGearing),
            dcmotor);
    }

    /**
     * Steps the simulation forward by dtSecs seconds.
     * @param dtSecs seconds to step the simulation forward.
     */
    public void update(double dtSecs) {
        drivePhysicsSim.setInputVoltage(RobotState.isEnabled() ? driveMotorSim.getDouble("percentOutput").get()*12.0 : 0.0);
        drivePhysicsSim.update(dtSecs);
        driveEncoderSim.getDouble("position").set(drivePhysicsSim.getAngularPosition()*driveGearing);
        driveEncoderSim.getDouble("velocity").set(drivePhysicsSim.getAngularVelocityRPM()/60.0*driveGearing);

        turnPhysicsSim.setInputVoltage(RobotState.isEnabled() ? turnMotorSim.getDouble("percentOutput").get()*12.0 : 0.0);
        turnPhysicsSim.update(dtSecs);
        // The -1.0 below is to account for the fact that the CANCoder is mounted such that turning the wheel CCW (as viewed from above) causes
        // the encoder value to decrease. However the turnPhysicsSim's angular position will *increase* under those circumstances.
        turnEncoderSim.getDouble("position").set(MathUtil.inputModulus(-1.0 * turnPhysicsSim.getAngularPosition(), -0.5, 0.5));
    }

    /**
     * Steps the simulation forward by the amount of time that has elapsed since this method was last called.
     */
    public void update() {
        double dtSecs = timer.get();
        timer.restart();
        update(dtSecs);
    }
}
