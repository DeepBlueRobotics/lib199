package org.carlmontrobotics.lib199.safeMode;

import static org.junit.Assert.assertEquals;

import org.junit.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

public class EndBlockingCommandTest {

    @Test
    public void testEndBlockingCommand() {
        Scheduler scheduler = Scheduler.createIndependentScheduler();
        LoggingCommand loggingCommand = new LoggingCommand();
        Command command = EndBlockingCommand.wrap(loggingCommand);
        loggingCommand.reset();

        scheduler.schedule(command);
        scheduler.run();

        scheduler.cancel(command);
        scheduler.run();
        assertEquals(1, loggingCommand.getEndCount());

        scheduler.cancel(command);
        scheduler.run();
        assertEquals(1, loggingCommand.getEndCount());
    }
}
