package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

/**
 * A command that only runs the wrapped command when safe-mode is enabled, and continues running as long as the underlying command is not finished.
 * If safe-mode is disabled, the wrapped command will be canceled and restarted when safe-mode is re-enabled.
 */
public class SafeExecuteBlockingCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private SafeExecuteBlockingCommand() {}

    public static Command wrap(Command command) {
        return Command.noRequirements(coroutine -> {
            while (true) {
                while (!SafeMode.isEnabled()) {
                    coroutine.yield();
                }
                Command wrappedCommand = EndBlockingCommand.wrap(command);
                coroutine.fork(wrappedCommand);
                while (Scheduler.getDefault().isScheduledOrRunning(wrappedCommand) && SafeMode.isEnabled()) {
                    coroutine.yield();
                }
                if (SafeMode.isEnabled()) {
                    return;
                }
                coroutine.yield();
            }
        }).named("SafeExecuteBlocking(" + command.name() + ")");
    }

}
