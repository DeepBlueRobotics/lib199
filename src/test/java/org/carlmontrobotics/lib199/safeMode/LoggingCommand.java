package org.carlmontrobotics.lib199.safeMode;

import java.util.Set;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

/**
 * A {@link Command} that counts how many times it has been initialized, executed, and ended for the purposes of testing safe mode functionality.
 *
 * @see SafeModeCommandsTest
 */
public class LoggingCommand implements Command {

    private int initializedCount = 0, executeCount = 0, endCount = 0;

    @Override
    public void run(Coroutine coroutine) {
        initializedCount++;
        try {
            while (true) {
                executeCount++;
                coroutine.yield();
            }
        } finally {
            endCount++;
        }
    }

    /**
    * Resets the initialized, execute, and end counts to zero.
    */
    public void reset() {
        initializedCount = executeCount = endCount = 0;
    }

    /**
     * @return The number of times this command has been initialized.
     */
    public int getInitializedCount() {
        return initializedCount;
    }

    /**
     * @return The number of times this command has been executed.
     */
    public int getExecuteCount() {
        return executeCount;
    }

    /**
     * @return The number of times this command has been ended.
     */
    public int getEndCount() {
        return endCount;
    }

    @Override
    public Set<Mechanism> requirements() {
        return Set.of();
    }

    @Override
    public String name() {
        return "LoggingCommand";
    }
}
