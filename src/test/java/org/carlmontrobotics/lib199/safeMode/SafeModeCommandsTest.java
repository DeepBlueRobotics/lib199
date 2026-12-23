package org.carlmontrobotics.lib199.safeMode;

import static org.junit.Assert.*;

import java.util.function.Function;

import org.carlmontrobotics.lib199.testUtils.TestRules;
import org.junit.ClassRule;
import org.junit.Test;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

public class SafeModeCommandsTest {

    @ClassRule
    public static TestRules.InitializeHAL classRule = new TestRules.InitializeHAL(); 

    @Test
    public void testSafeCommand() {
        testCommand(SafeCommand::wrap, true, false);
    }

    @Test
    public void testSafeBlockingCommand() {
        testCommand(SafeExecuteBlockingCommand::wrap, true, true);
    }

    @Test
    public void testUnsafeCommand() {
        testCommand(UnsafeCommand::wrap, false, false);
    }

    @Test
    public void testUnsafeExecuteBlockingCommand() {
        testCommand(UnsafeExecuteBlockingCommand::wrap, false, true);
    }

    public void testCommand(Function<Command, Command> constructor, boolean isSafe, boolean staysEnabled) {
        LoggingCommand loggingCommand = new LoggingCommand();
        Command command = constructor.apply(loggingCommand);

        loggingCommand.reset();

        SafeMode.enable();
        Scheduler.getDefault().schedule(command);
        Scheduler.getDefault().run();
        if (isSafe || staysEnabled)
            assertTrue(Scheduler.getDefault().isScheduledOrRunning(command));
        else
            assertFalse(Scheduler.getDefault().isScheduledOrRunning(command));
        if (!staysEnabled) {
            assertEquals(isSafe ? 1 : 0, loggingCommand.getInitializedCount());
            assertEquals(0, loggingCommand.getEndCount());
        }
        assertEquals(isSafe ? 1 : 0, loggingCommand.getExecuteCount());

        SafeMode.disable();
        Scheduler.getDefault().schedule(command);
        Scheduler.getDefault().run();
        if (!isSafe || staysEnabled)
            assertTrue(Scheduler.getDefault().isScheduledOrRunning(command));
        else
            assertFalse(Scheduler.getDefault().isScheduledOrRunning(command));
        if (!staysEnabled) {
            assertEquals(1, loggingCommand.getInitializedCount());
            if(isSafe)
                assertEquals(1, loggingCommand.getEndCount());
            else
                assertEquals(0, loggingCommand.getEndCount());
        }
        assertEquals(1, loggingCommand.getExecuteCount());

        if(!staysEnabled && !isSafe) {
            SafeMode.enable();
            Scheduler.getDefault().run();
            assertEquals(1, loggingCommand.getEndCount());
        }
    }

}
