package org.carlmontrobotics.lib199;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import com.ctre.phoenix.ErrorCode;
import com.revrobotics.REVLibError;
import com.revrobotics.sim.SparkSimFaultManager;
import com.revrobotics.spark.SparkBase.Faults;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.util.Signal;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.networktables.NetworkTableInstance;
import org.carlmontrobotics.lib199.testUtils.ErrStreamTest;
import org.junit.Test;

public class MotorErrorsTest extends ErrStreamTest {
        public static interface TemperatureSparkMax {

        public void setTemperature(double temperature);
        public int getSmartCurrentLimit();
        public Signal<Double> getMotorTemperature();

        public REVLibError setSmartCurrentLimit(int limit);

        public static class Instance {

            private int smartCurrentLimit = MotorConfig.NEO.currentLimitAmps;
            private double temperature = 30;
            private final int id;

            public Instance(int id) {
                this.id = id;
            }

            public void setTemperature(double temperature) {
                this.temperature = temperature;
            }

            public int getSmartCurrentLimit() {
                return smartCurrentLimit;
            }

            public Signal<Double> getMotorTemperature() {
                return Signal.of(temperature, 0L);
}

            public REVLibError setSmartCurrentLimit(int limit) {
                smartCurrentLimit = limit;
    		    return REVLibError.kOk;
            }

            public int getDeviceId() {
                return id;
            }
        }

    }

    @Test
    public void testOkErrors() {
        errStream.reset();
        // Null Status
        MotorErrors.reportError((ErrorCode)null);
        assertEquals(0, errStream.toByteArray().length);
        MotorErrors.reportError((REVLibError)null);
        assertEquals(0, errStream.toByteArray().length);
        MotorErrors.reportErrors((ErrorCode)null, null);
        assertEquals(0, errStream.toByteArray().length);
        MotorErrors.reportErrors((REVLibError)null, null);
        assertEquals(0, errStream.toByteArray().length);

        // Ok Status
        MotorErrors.reportError(ErrorCode.OK);
        assertEquals(0, errStream.toByteArray().length);
        MotorErrors.reportError(REVLibError.kOk);
        assertEquals(0, errStream.toByteArray().length);
        MotorErrors.reportErrors(ErrorCode.OK, ErrorCode.OK);
        assertEquals(0, errStream.toByteArray().length);
        MotorErrors.reportErrors(REVLibError.kOk, REVLibError.kOk);
        assertEquals(0, errStream.toByteArray().length);
    }

    @Test
    public void testOtherErrors() {
        errStream.reset();
        for(ErrorCode code: ErrorCode.values()) {
            if(code != ErrorCode.OK) {
                MotorErrors.reportError(code);
                assertNotEquals(0, errStream.toByteArray().length);
                errStream.reset();
                MotorErrors.reportErrors(ErrorCode.OK, code);
                assertNotEquals(0, errStream.toByteArray().length);
                errStream.reset();
            }
        }
        for(REVLibError code: REVLibError.values()) {
            if(code != REVLibError.kOk) {
                MotorErrors.reportError(code);
                assertNotEquals(0, errStream.toByteArray().length);
                errStream.reset();
                MotorErrors.reportErrors(REVLibError.kOk, code);
                assertNotEquals(0, errStream.toByteArray().length);
                errStream.reset();
            }
        }
    }

    @Test
    public void testFaultReporting() {
        Faults sensorFault = new Faults(4);
        SparkMax sensorFaultSparkMax = MotorControllerFactory.createSparkMax(CANPort.CAN_S0, 1, MotorConfig.NEO);
        SparkSimFaultManager sparkSimFaultManager = new SparkSimFaultManager(sensorFaultSparkMax);
        sparkSimFaultManager.setFaults(sensorFault);
        errStream.reset();
        MotorErrors.checkSparkErrors(sensorFaultSparkMax);
        assertNotEquals(0, errStream.toByteArray().length);
        errStream.reset();
        MotorErrors.checkSparkErrors(sensorFaultSparkMax);
        assertEquals(0, errStream.toByteArray().length);
    }

    @Test
    public void testStickyFaultReporting() {
        Faults sensorFault = new Faults(4);
        SparkMax stickySensorFaultSparkMax =  MotorControllerFactory.createSparkMax(CANPort.CAN_S0, 1, MotorConfig.NEO);
        SparkSimFaultManager sparkSimFaultManager = new SparkSimFaultManager(stickySensorFaultSparkMax);
        sparkSimFaultManager.setStickyFaults(sensorFault);
        errStream.reset();
        MotorErrors.checkSparkErrors(stickySensorFaultSparkMax);
        assertNotEquals(0, errStream.toByteArray().length);
        errStream.reset();
        MotorErrors.checkSparkErrors(stickySensorFaultSparkMax);
        assertEquals(0, errStream.toByteArray().length);
    }

    @Test
    public void testReportSparkMaxTemp() {
        assertTrue(MotorErrors.kOverheatTripCount > 0);

        doTestReportSparkMaxTemp(0);
        doTestReportSparkMaxTemp(1);
        doTestReportSparkMaxTemp(2);
    }

    private void doTestReportSparkMaxTemp(int id) {
        TemperatureSparkMax spark = (TemperatureSparkMax)Mocks.createMock(SparkMax.class, new TemperatureSparkMax.Instance(id), TemperatureSparkMax.class);
        String telemetryKey = "Port " + id + " Spark Max Temp";
        MotorErrors.reportSparkTemp((SparkMax)spark, 40);

        spark.setTemperature(20);
        spark.setSmartCurrentLimit(50);
        MotorErrors.doReportSparkTemp();
        assertEquals(20, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0), 0.01);

        assertEquals(50, spark.getSmartCurrentLimit());

        spark.setTemperature(20);
        spark.setSmartCurrentLimit(50);
        MotorErrors.doReportSparkTemp();
        assertEquals(20, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0)
, 0.01);
        assertEquals(50, spark.getSmartCurrentLimit());

        if(MotorErrors.kOverheatTripCount > 1) {
            spark.setTemperature(51);
            spark.setSmartCurrentLimit(50);
            MotorErrors.doReportSparkTemp();
            assertEquals(51, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0)
, 0.01);
            assertEquals(50, spark.getSmartCurrentLimit());

            spark.setTemperature(20);
            spark.setSmartCurrentLimit(50);
            MotorErrors.doReportSparkTemp();
            assertEquals(20, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0)
, 0.01);
            assertEquals(50, spark.getSmartCurrentLimit());
        }

        assertEquals(0, errStream.size());

        for(int i = 0; i < MotorErrors.kOverheatTripCount; i++) {
            assertEquals(50, spark.getSmartCurrentLimit());
            assertEquals(0, errStream.size());

            spark.setTemperature(51);
            spark.setSmartCurrentLimit(50);
            MotorErrors.doReportSparkTemp();
            assertEquals(51, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0)
, 0.01);
        }

        assertNotEquals(0, errStream.size());
        errStream.reset();

        spark.setTemperature(51);
        spark.setSmartCurrentLimit(50);
        MotorErrors.doReportSparkTemp();
        assertEquals(51, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0)
, 0.01);
        assertEquals(1, spark.getSmartCurrentLimit());

        spark.setTemperature(20);
        spark.setSmartCurrentLimit(50);
        MotorErrors.doReportSparkTemp();
        assertEquals(20, NetworkTableInstance.getDefault().getEntry("/Telemetry/" + telemetryKey).getDouble(0)
, 0.01);
        assertEquals(1, spark.getSmartCurrentLimit());

        assertEquals(0, errStream.size());
    }
}
