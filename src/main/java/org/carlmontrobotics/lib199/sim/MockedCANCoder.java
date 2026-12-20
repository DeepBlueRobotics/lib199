package org.carlmontrobotics.lib199.sim;

import java.util.HashMap;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.sim.CANcoderSimState;
import org.wpilib.hardware.hal.HALValue;
import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.hal.SimDevice.Direction;
import org.wpilib.hardware.hal.SimDouble;
import org.wpilib.hardware.hal.simulation.SimValueCallback;
import org.wpilib.simulation.SimDeviceSim;

public class MockedCANCoder {

    private static final HashMap<Integer, MockedCANCoder> sims = new HashMap<>();

    private int port;
    private SimDevice device;
    private SimDeviceSim deviceSim;
    private SimDouble position; // Rotations - Continuous
    private CANcoderSimState sim;

    public MockedCANCoder(CANcoder canCoder) {
        port = canCoder.getDeviceID();
        device = SimDevice.create("CANDutyCycle:CANCoder", port);
        position = device.createDouble("position", Direction.kInput, 0);
        sim = canCoder.getSimState();
        deviceSim = new SimDeviceSim("CANDutyCycle:CANCoder", port);
        deviceSim.registerValueChangedCallback(position, new SimValueCallback() {
            @Override
            public void callback(String name, int handle, int direction, HALValue value) {
                sim.setRawPosition(value.getDouble());
            }
        }, true);
        sims.put(port, this);
    }
}
