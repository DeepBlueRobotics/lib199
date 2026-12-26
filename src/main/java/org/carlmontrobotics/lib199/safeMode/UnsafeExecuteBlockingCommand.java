package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;

/**
 * A command that only runs when safe-mode is disabled, 
 * and continues running as long as the underlying command is not finished.
 * 
 * @param command The command to wrap
 * @return A blocking unsafe-mode {@link Command}
 */
public final class UnsafeExecuteBlockingCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private UnsafeExecuteBlockingCommand() {}

    public static Command wrap(Command command) {
        Command unsafeCommand = UnsafeCommand.wrap(command);
        return Command.requiring(command.requirements())
            .executing(coroutine -> {
                while (true) {
                    coroutine.waitUntil(() -> !SafeMode.isEnabled());
                    if (SafeMode.isEnabled()) {
                        continue;
                    }
                    coroutine.await(unsafeCommand);
                    if (!SafeMode.isEnabled()) {
                        return;
                    }
                    coroutine.yield();
                }
            })
            .withPriority(command.priority())
            .named("UnsafeExecuteBlocking(" + command.name() + ")");
    }
}