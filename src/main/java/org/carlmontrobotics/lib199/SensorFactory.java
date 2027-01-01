package org.carlmontrobotics.lib199;

import org.carlmontrobotics.lib199.sim.MockedCANCoder;
import org.carlmontrobotics.lib199.sim.MockedPlayingWithFusionTimeOfFlight;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.CANcoder;
import com.playingwithfusion.TimeOfFlight;

import org.wpilib.vision.stream.CameraServer;
import org.wpilib.vision.camera.UsbCamera;
import org.wpilib.vision.camera.VideoSource.ConnectionStrategy;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;

/**
 * A class containing methods to create and configure sensors.
 */
public class SensorFactory {

    /**
     * Creates a CANCoder object, linking it to the simulator if necessary
     *
     * @param port The CAN ID of the CANCoder
     * @param canPort The CANPort to use for the CANCoder
     * @return The CANCoder object
     */
    public static CANcoder createCANCoder(int port, CANPort canPort) {
        CANcoder canCoder = new CANcoder(port, new CANBus(canPort)); //this creates a canbus object to the corresponding canPort, note that this means we can't create a CANBus for anything except the systemcore
        if (RobotBase.isSimulation())
            new MockedCANCoder(canCoder);
        return canCoder;
    }

    /**
     * Configures a USB Camera.
     * See {@link CameraServer#startAutomaticCapture} for more details.
     * This MUST be called AFTER AHRS initialization or the code will be unable to
     * connect to the gyro.
     *
     * @return The configured camera
     */
    public static UsbCamera configureCamera() {
        UsbCamera camera = CameraServer.startAutomaticCapture();
        camera.setConnectionStrategy(ConnectionStrategy.KEEP_OPEN);
        return camera;
    }

    /**
     * This method is equivalent to calling {@link #configureCamera()}
     * {@code numCameras} times.
     * The last camera will be set as the primary Camera feed.
     * To change it, call {@code CameraServer.getServer().setSource()}.
     *
     * @param numCameras The number of cameras to configure
     * @return The configured cameras.
     */
    public static UsbCamera[] configureCameras(int numCameras) {
        UsbCamera[] cameras = new UsbCamera[numCameras];
        for (int i = 0; i < numCameras; i++)
            cameras[i] = configureCamera();
        return cameras;
    }

    public static TimeOfFlight createPlayingWithFusionTimeOfFlight(int portNumber) {
        TimeOfFlight tof;
        if (RobotBase.isReal()) {
            tof = new TimeOfFlight(portNumber);
        } else {
            tof = MockedPlayingWithFusionTimeOfFlight.createMock(portNumber);
        }
        return tof;
    }
}
