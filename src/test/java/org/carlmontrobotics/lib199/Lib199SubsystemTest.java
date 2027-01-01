package org.carlmontrobotics.lib199;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

import java.util.concurrent.atomic.AtomicInteger;

import org.junit.Test;

import org.wpilib.framework.RobotBase;
import org.wpilib.command3.Scheduler;

public class Lib199SubsystemTest {

    @Test
    public void testPeriodic() {
        AtomicInteger counter = new AtomicInteger(0);
        Lib199Subsystem.registerPeriodic(() -> counter.addAndGet(1));
        assertEquals("Periodic method called before Scheduler.run", 0, counter.get());
        Scheduler.getDefault().run();
        assertEquals("Periodic method called more than once or not at all", 1, counter.get());
    }

    @Test
    public void testSimulationPeriodic() {
        assumeTrue(RobotBase.isSimulation());
        AtomicInteger counter = new AtomicInteger(0);
        Lib199Subsystem.registerSimulationPeriodic(() -> counter.addAndGet(1));
        assertEquals("Simulation periodic method called before Scheduler.getDefault().run()", 0, counter.get());
        Scheduler.getDefault().run();
        assertEquals("Simulation periodic method called more than once or not at all", 1, counter.get());
    }

}
