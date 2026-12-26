package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;

/**
 * A command that only runs when safe-mode is enabled, 
 * and continues running as long as the underlying command is not finished.
 * 
 * @param command The command to wrap
 * @return A blocking safe-mode {@link Command}
 */
public final class SafeExecuteBlockingCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private SafeExecuteBlockingCommand() {}

    public static Command wrap(Command command) {
        Command safeCommand = SafeCommand.wrap(command);
        return Command.requiring(command.requirements())
            .executing(coroutine -> {
                while (true) {
                    coroutine.waitUntil(SafeMode::isEnabled);
                    if (!SafeMode.isEnabled()) {
                        continue;
                    }
                    coroutine.await(safeCommand);
                    if (SafeMode.isEnabled()) {
                        return;
                    }
                    coroutine.yield();
                }
            })
            .withPriority(command.priority())
            .named("SafeExecuteBlocking(" + command.name() + ")");
    }
}
