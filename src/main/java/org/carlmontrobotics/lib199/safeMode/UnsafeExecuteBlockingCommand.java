package org.carlmontrobotics.lib199.safeMode;

import org.wpilib.command2.Command;
import org.wpilib.command2.WrapperCommand;

/**
 * A command that only runs its {@link #execute()} method when safe-mode is disabled, and continues running as long as the underlying command is not finished.
 *
 * Keep in mind that this does not block calls to {@link #initialize()} or {@link #end(boolean)}, so it is not appropriate for wrapping commands such as {@link org.wpilib.command2.InstantCommand}.
 * It is intended for cases where the command should keep running such as a default command where {@link #isFinished()} must always return {@code false}
 */
public class UnsafeExecuteBlockingCommand extends WrapperCommand {

    static {
        SafeMode.ensureInitialized();
    }

    public UnsafeExecuteBlockingCommand(Command command) {
        super(command);
    }

    @Override
    public void execute() {
        if (!SafeMode.isEnabled()) super.execute();
    }

}
