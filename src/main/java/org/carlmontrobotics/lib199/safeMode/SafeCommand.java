package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
/**
 * A command that only runs when safe-mode is enabled and finishes immediately otherwise. 
 * If safe-mode is disabled while running, the wrapped command will be canceled.
 * 
 * @param command The command to wrap
 * @return A safe-mode-guarded {@link Command}
 */
public final class SafeCommand {

    static {
        SafeMode.ensureInitialized();
    }
    
    private SafeCommand() {}

    public static Command wrap(Command command) {
        return Command.requiring(command.requirements())
            .executing(coroutine -> {
                if (!SafeMode.isEnabled()) {
                    return;
                }
                Scheduler scheduler = coroutine.scheduler();
                Command self = scheduler.currentCommand();
                Runnable cancelOnDisable = () -> scheduler.cancel(self);
                SafeMode.onDisabled(cancelOnDisable);
                try {
                    if (!SafeMode.isEnabled()) {
                        return;
                    }
                    coroutine.await(command);
                } finally {
                    SafeMode.removeOnDisabled(cancelOnDisable);
                }
            })
            .withPriority(command.priority())
            .named("Safe(" + command.name() + ")");
    }
}
