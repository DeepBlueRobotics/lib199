package org.carlmontrobotics.lib199.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import org.wpilib.hardware.hal.SimDouble;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.simulation.SimDeviceSim;
import org.carlmontrobotics.lib199.sim.MockSparkBase.NEOType;
import org.carlmontrobotics.lib199.testUtils.TestRules;
import org.junit.ClassRule;
import org.junit.Rule;
import org.junit.Test;

public class MockSparkMaxTest {
    @ClassRule
    public static TestRules.InitializeHAL simClassRule = new TestRules.InitializeHAL();
    @Rule
    public TestRules.ResetSimDeviceSimData simTestRule = new TestRules.ResetSimDeviceSimData();

    @Test
    public void testHasEncoder() {
        var mockSpark = new MockSparkMax(CANPort.CAN_S0, 0, MotorType.kBrushless, NEOType.NEO);
        SimDeviceSim simSpark = new SimDeviceSim("CANMotor:CANSparkMax", 0);
        assertNotNull(simSpark);
        SimDeviceSim simEncoder = new SimDeviceSim("CANEncoder:CANSparkMax", 0);
        assertNotNull(simEncoder);
        SimDouble simPosition = simEncoder.getDouble("position");
        assertNotNull(simPosition);
    }

    @Test
    public void testCanRecreateIfClosed() {
        for (int i = 0; i < 2; i++) {
            try (var mockSpark = new MockSparkMax(CANPort.CAN_S0, 0, MotorType.kBrushless, NEOType.NEO)) {
                SimDeviceSim simSpark =
                        new SimDeviceSim("CANMotor:CANSparkMax", 0);
                assertNotNull(simSpark);
                SimDeviceSim simEncoder =
                        new SimDeviceSim("CANEncoder:CANSparkMax", 0);
                assertNotNull(simEncoder);
                SimDouble simPosition = simEncoder.getDouble("position");
                assertNotNull(simPosition);
            }
        }
    }

    @Test
    public void testGetOutputCurrent() {
        var mockSpark = new MockSparkMax(CANPort.CAN_S0, 0, MotorType.kBrushless, NEOType.NEO);
        SimDeviceSim simSpark = new SimDeviceSim("CANMotor:CANSparkMax", 0);
        assertNotNull(simSpark);
        SimDouble simCurrent = simSpark.getDouble("motorCurrent");
        assertNotNull(simCurrent);
        simCurrent.set(42.0);
        assertEquals(42, mockSpark.getOutputCurrent().get(), 1e-6);
    }
}
