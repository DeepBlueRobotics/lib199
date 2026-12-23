package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

/**
 * A command that only runs when safe-mode is disabled and finishes immediately otherwise.
 * If safe-mode is enabled, the wrapped command will be canceled.
 */
public class UnsafeCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private UnsafeCommand() {}

    public static Command wrap(Command command) {
        return Command.noRequirements(coroutine -> {
            if (SafeMode.isEnabled()) {
                return;
            }
            Command wrappedCommand = EndBlockingCommand.wrap(command);
            coroutine.fork(wrappedCommand);
            while (Scheduler.getDefault().isScheduledOrRunning(wrappedCommand) && !SafeMode.isEnabled()) {
                coroutine.yield();
            }
        }).named("Unsafe(" + command.name() + ")");
    }
}
