package org.carlmontrobotics.lib199;

import static org.junit.Assert.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;

import org.carlmontrobotics.lib199.testUtils.ErrStreamTest;
import org.carlmontrobotics.lib199.testUtils.TestRules;
import org.junit.ClassRule;
import org.junit.Rule;
import org.junit.Test;
import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;

public class MotorControllerFactoryTest extends ErrStreamTest {

    @ClassRule
    public static TestRules.InitializeHAL simClassRule = new TestRules.InitializeHAL();
    @Rule
    public TestRules.ResetSimDeviceSimData simTestRule = new TestRules.ResetSimDeviceSimData();

    @Test
    // AutoClosable.close() throws Exception
    public void testCreateNoErrors() throws Exception {
        // Call close to free PWM ports
        ((AutoCloseable)MotorControllerFactory.createTalon(0)).close();

        MotorControllerFactory.createSparkMax(CANPort.CAN_S0, 2, MotorConfig.NEO);
        MotorControllerFactory.createSparkMax(CANPort.CAN_S0, 3, MotorConfig.NEO, MotorControllerFactory.sparkConfig(MotorConfig.NEO));

        MotorControllerFactory.createSparkFlex(CANPort.CAN_S0, 10, MotorConfig.NEO_VORTEX);
        MotorControllerFactory.createSparkFlex(CANPort.CAN_S0, 10, MotorConfig.NEO_VORTEX, MotorControllerFactory.sparkConfig(MotorConfig.NEO_VORTEX));

        assertInstanceOf(SparkMax.class, MotorControllerFactory.createSpark(CANPort.CAN_S0, 20, MotorConfig.NEO));
        assertInstanceOf(SparkMax.class, MotorControllerFactory.createSpark(CANPort.CAN_S0, 21, MotorConfig.NEO_2));
        assertInstanceOf(SparkFlex.class, MotorControllerFactory.createSpark(CANPort.CAN_S0, 22, MotorConfig.NEO_VORTEX));
        assertInstanceOf(SparkMax.class, MotorControllerFactory.createSpark(CANPort.CAN_S0, 23, MotorConfig.NEO, MotorControllerFactory.sparkConfig(MotorConfig.NEO)));
        assertInstanceOf(SparkMax.class, MotorControllerFactory.createSpark(CANPort.CAN_S0, 24, MotorConfig.NEO_2, MotorControllerFactory.sparkConfig(MotorConfig.NEO_2)));
        assertInstanceOf(SparkFlex.class, MotorControllerFactory.createSpark(CANPort.CAN_S0, 25, MotorConfig.NEO_VORTEX, MotorControllerFactory.sparkConfig(MotorConfig.NEO_VORTEX)));

        assertEquals(0, errStream.toByteArray().length);
    }

}
