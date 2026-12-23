package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

/**
 * A command that only runs the wrapped command while safe-mode is disabled, and continues running as long as the underlying command is not finished.
 * If safe-mode is enabled, the wrapped command is canceled and restarted when safe-mode is disabled again.
 */
public class UnsafeExecuteBlockingCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private UnsafeExecuteBlockingCommand() {}

    public static Command wrap(Command command) {
        return Command.noRequirements(coroutine -> {
            while (true) {
                while (SafeMode.isEnabled()) {
                    coroutine.yield();
                }
                Command wrappedCommand = EndBlockingCommand.wrap(command);
                coroutine.fork(wrappedCommand);
                while (Scheduler.getDefault().isScheduledOrRunning(wrappedCommand) && !SafeMode.isEnabled()) {
                    coroutine.yield();
                }
                if (!SafeMode.isEnabled()) {
                    return;
                }
                coroutine.yield();
            }
        }).named("UnsafeExecuteBlocking(" + command.name() + ")");
    }
}
