package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

/**
 * A command that only runs when safe-mode is enabled and finishes immediately otherwise. 
 * If safe-mode is disabled, the wrapped command will be canceled.
 */

public final class SafeCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private SafeCommand() {}

    public static Command wrap(Command command) {
        return Command.noRequirements(coroutine -> {
            if (!SafeMode.isEnabled()) {
                return;
            }
            Command wrappedCommand = EndBlockingCommand.wrap(command);
            coroutine.fork(wrappedCommand);
            while (Scheduler.getDefault().isScheduledOrRunning(wrappedCommand) && SafeMode.isEnabled()) {
                coroutine.yield();
            }
        }).named("Safe(" + command.name() + ")");
    }
}
