package org.carlmontrobotics.lib199.safeMode;

import static org.junit.Assert.*;

import org.carlmontrobotics.lib199.testUtils.TestRules;
import org.junit.ClassRule;
import org.junit.Test;

import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.POVDirection;

import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

public class SafeJoystickTest {

    @ClassRule
    public static TestRules.InitializeHAL classRule = new TestRules.InitializeHAL();

    @Test
    public void testSafeJoystick() {
        GenericHID normalJoystick = createDummyJoystick(0);
        GenericHID unsafeJoystick1 = createDummyJoystick(1);
        GenericHID unsafeJoystick2 = createDummyJoystick(2);

        GenericHID safeJoystick1 = SafeMode.makeSafe(unsafeJoystick1);

        SafeMode.disableButton(1, 0);
        SafeMode.disableAxis(1, 0);
        SafeMode.scaleAxis(1, 1, 0.5);
        SafeMode.disablePOV(1, POVDirection.UP);
        SafeMode.disablePOV(1, 1, POVDirection.UP);

        SafeMode.disableButton(2, 0);
        SafeMode.disableAxis(2, 0);
        SafeMode.scaleAxis(2, 1, 0.5);
        SafeMode.disablePOV(2, POVDirection.UP);
        SafeMode.disablePOV(2, 1, POVDirection.UP);

        GenericHID safeJoystick2 = SafeMode.makeSafe(unsafeJoystick2);

        SafeMode.disable();

        assertTrue(normalJoystick.getRawButton(0));
        assertTrue(normalJoystick.getRawButtonPressed(0));
        assertTrue(normalJoystick.getRawButtonReleased(0));
        assertTrue(normalJoystick.getRawButton(1));
        assertTrue(normalJoystick.getRawButtonPressed(1));
        assertTrue(normalJoystick.getRawButtonReleased(1));
        assertEquals(1.0, normalJoystick.getRawAxis(0), 0.01);
        assertEquals(1.0, normalJoystick.getRawAxis(1), 0.01);
        assertEquals(1.0, normalJoystick.getRawAxis(2), 0.01);
        assertEquals(POVDirection.UP, normalJoystick.getPOV(0));
        assertEquals(POVDirection.RIGHT, normalJoystick.getPOV(1));

        assertTrue(safeJoystick1.getRawButton(0));
        assertTrue(safeJoystick1.getRawButtonPressed(0));
        assertTrue(safeJoystick1.getRawButtonReleased(0));
        assertTrue(safeJoystick1.getRawButton(1));
        assertTrue(safeJoystick1.getRawButtonPressed(1));
        assertTrue(safeJoystick1.getRawButtonReleased(1));
        assertEquals(1.0, safeJoystick1.getRawAxis(0), 0.01);
        assertEquals(1.0, safeJoystick1.getRawAxis(1), 0.01);
        assertEquals(1.0, safeJoystick1.getRawAxis(2), 0.01);
        assertEquals(POVDirection.UP, safeJoystick1.getPOV(0));
        assertEquals(POVDirection.RIGHT, safeJoystick1.getPOV(1));

        assertTrue(safeJoystick2.getRawButton(0));
        assertTrue(safeJoystick2.getRawButtonPressed(0));
        assertTrue(safeJoystick2.getRawButtonReleased(0));
        assertTrue(safeJoystick2.getRawButton(1));
        assertTrue(safeJoystick2.getRawButtonPressed(1));
        assertTrue(safeJoystick2.getRawButtonReleased(1));
        assertEquals(1.0, safeJoystick2.getRawAxis(0), 0.01);
        assertEquals(1.0, safeJoystick2.getRawAxis(1), 0.01);
        assertEquals(1.0, safeJoystick2.getRawAxis(2), 0.01);
        assertEquals(POVDirection.UP, safeJoystick2.getPOV(0));
        assertEquals(POVDirection.RIGHT, safeJoystick2.getPOV(1));

        SafeMode.enable();

        assertTrue(normalJoystick.getRawButton(0));
        assertTrue(normalJoystick.getRawButtonPressed(0));
        assertTrue(normalJoystick.getRawButtonReleased(0));
        assertTrue(normalJoystick.getRawButton(1));
        assertTrue(normalJoystick.getRawButtonPressed(1));
        assertTrue(normalJoystick.getRawButtonReleased(1));
        assertEquals(1.0, normalJoystick.getRawAxis(0), 0.01);
        assertEquals(1.0, normalJoystick.getRawAxis(1), 0.01);
        assertEquals(1.0, normalJoystick.getRawAxis(2), 0.01);
        assertEquals(POVDirection.UP, normalJoystick.getPOV(0));
        assertEquals(POVDirection.RIGHT, normalJoystick.getPOV(1));

        assertFalse(safeJoystick1.getRawButton(0));
        assertFalse(safeJoystick1.getRawButtonPressed(0));
        assertFalse(safeJoystick1.getRawButtonReleased(0));
        assertTrue(safeJoystick1.getRawButton(1));
        assertTrue(safeJoystick1.getRawButtonPressed(1));
        assertTrue(safeJoystick1.getRawButtonReleased(1));
        assertEquals(0.0, safeJoystick1.getRawAxis(0), 0.01);
        assertEquals(0.5, safeJoystick1.getRawAxis(1), 0.01);
        assertEquals(1.0, safeJoystick1.getRawAxis(2), 0.01);
        assertEquals(POVDirection.CENTER, safeJoystick1.getPOV(0));
        assertEquals(POVDirection.RIGHT, safeJoystick1.getPOV(1));

        assertFalse(safeJoystick2.getRawButton(0));
        assertFalse(safeJoystick2.getRawButtonPressed(0));
        assertFalse(safeJoystick2.getRawButtonReleased(0));
        assertTrue(safeJoystick2.getRawButton(1));
        assertTrue(safeJoystick2.getRawButtonPressed(1));
        assertTrue(safeJoystick2.getRawButtonReleased(1));
        assertEquals(0.0, safeJoystick2.getRawAxis(0), 0.01);
        assertEquals(0.5, safeJoystick2.getRawAxis(1), 0.01);
        assertEquals(1.0, safeJoystick2.getRawAxis(2), 0.01);
        assertEquals(POVDirection.CENTER, safeJoystick2.getPOV(0));
        assertEquals(POVDirection.RIGHT, safeJoystick2.getPOV(1));
    }

    private static GenericHID createDummyJoystick(int port) {
        GenericHID hid = mock(GenericHID.class);
        when(hid.getPort()).thenReturn(port);
        when(hid.getRawButton(anyInt())).thenReturn(true);
        when(hid.getRawButtonPressed(anyInt())).thenReturn(true);
        when(hid.getRawButtonReleased(anyInt())).thenReturn(true);
        when(hid.getRawAxis(anyInt())).thenReturn(1.0);
        when(hid.getPOV(0)).thenReturn(POVDirection.UP);
        when(hid.getPOV(1)).thenReturn(POVDirection.RIGHT);
        return hid;
    }

}
