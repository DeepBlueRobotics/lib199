package org.carlmontrobotics.lib199;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.concurrent.atomic.AtomicInteger;

import org.junit.Test;

import org.wpilib.framework.RobotBase;
import org.wpilib.command2.CommandScheduler;

public class Lib199SubsystemTest {

    @Test
    public void utilityPeriodic() {
        AtomicInteger counter = new AtomicInteger(0);
        Lib199Subsystem.registerPeriodic(() -> counter.addAndGet(1));
        assertEquals("Periodic method called before CommandScheduler.run", 0, counter.get());
        CommandScheduler.getInstance().run();
        assertEquals("Periodic method called more than once or not at all", 1, counter.get());
    }

    @Test
    public void testSimulationPeriodic() {
        assumeTrue(RobotBase.isSimulation());
        AtomicInteger counter = new AtomicInteger(0);
        Lib199Subsystem.registerSimulationPeriodic(() -> counter.addAndGet(1));
        assertEquals("Simulation periodic method called before CommandScheduler.run", 0, counter.get());
        CommandScheduler.getInstance().run();
        assertEquals("Simulation periodic method called more than once or not at all", 1, counter.get());
    }

}
