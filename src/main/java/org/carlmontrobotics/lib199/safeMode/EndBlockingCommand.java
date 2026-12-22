package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;

/**
 * A command that awaits another command.
 */
public class EndBlockingCommand { 

    /**
     * Creates a new EndBlockingCommand
     * @param command The command to run
     * @return A command that awaits the wrapped command
     */

    public static Command wrap(Command command) {
        return Command.noRequirements(coroutine -> {
            coroutine.await(command);
        }).named("EndBlocking(" + command.name() + ")");
    }

}
