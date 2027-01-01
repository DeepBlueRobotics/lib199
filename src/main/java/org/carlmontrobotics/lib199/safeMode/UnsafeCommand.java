package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

/**
 * A command that only runs when safe-mode is disabled and finishes immediately otherwise.
 * If safe-mode is enabled while running, the wrapped command will be canceled.
 * 
 * @param command The command to wrap
 * @return An unsafe-mode-guarded {@link Command}
 */
public final class UnsafeCommand {

    static {
        SafeMode.ensureInitialized();
    }

    private UnsafeCommand() {}

    public static Command wrap(Command command) {
        return Command.requiring(command.requirements())
            .executing(coroutine -> {
                if (SafeMode.isEnabled()) {
                    return;
                }
                Scheduler scheduler = coroutine.scheduler();
                Command self = scheduler.currentCommand();
                Runnable cancelOnEnable = () -> scheduler.cancel(self);
                SafeMode.onEnabled(cancelOnEnable);
                try {
                    if (SafeMode.isEnabled()) {
                        return;
                    }
                    coroutine.await(command);
                } finally {
                    SafeMode.removeOnEnabled(cancelOnEnable);
                }
            })
            .withPriority(command.priority())
            .named("Unsafe(" + command.name() + ")");
    }
}
