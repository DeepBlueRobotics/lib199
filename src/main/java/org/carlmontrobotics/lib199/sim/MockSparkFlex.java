package org.carlmontrobotics.lib199.sim;

import org.carlmontrobotics.lib199.Mocks;
import org.carlmontrobotics.lib199.REVLibErrorAnswer;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkFlex;
import org.wpilib.hardware.bus.CANPort;

public class MockSparkFlex extends MockSparkBase {

    public MockSparkFlex(CANPort canPort, int port, MotorType type) {
        super(canPort, port, type, "CANSparkFlex", 7168, NEOType.VORTEX);
    }

    public static SparkFlex createMockSparkFlex(CANPort canPort, int port, MotorType type) {
        return Mocks.createMock(SparkFlex.class, new MockSparkFlex(canPort, port, type), new REVLibErrorAnswer());
    }
}
