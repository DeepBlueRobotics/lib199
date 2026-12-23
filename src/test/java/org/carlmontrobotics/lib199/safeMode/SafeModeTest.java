package org.carlmontrobotics.lib199.safeMode;

import static org.junit.Assert.*;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

import org.carlmontrobotics.lib199.testUtils.TestRules;
import org.junit.ClassRule;
import org.junit.Test;

import org.wpilib.command3.Scheduler;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;

public class SafeModeTest {

    @ClassRule
    public static TestRules.InitializeHAL classRule = new TestRules.InitializeHAL(); 
    // Test SafeMode.java using JUnit

    @Test
    public void testSafeModeEnableDisable() {
        BooleanEntry safeModeEntry = NetworkTableInstance.getDefault().getBooleanTopic("/Safe Mode").getEntry(false);

        SafeMode.enable();
        assertTrue(SafeMode.isEnabled());
        assertTrue(safeModeEntry.get(false));

        SafeMode.disable();
        assertFalse(SafeMode.isEnabled());
        assertFalse(safeModeEntry.get(true));

        safeModeEntry.set(false);
        assertFalse(SafeMode.isEnabled());
        assertFalse(safeModeEntry.get(true));

        safeModeEntry.set(true);
        assertTrue(SafeMode.isEnabled());
        assertTrue(safeModeEntry.get(false));
    }

    @Test
    public void testCallbacks() {
        AtomicInteger enabledCounter = new AtomicInteger(0);
        AtomicInteger disabledCounter = new AtomicInteger(0);

        SafeMode.disable(); // The callbacks only get called when the state changes, so we need to start in a known state
        Scheduler.getDefault().run();

        SafeMode.onEnabled(() -> enabledCounter.incrementAndGet());
        SafeMode.onDisabled(() -> disabledCounter.incrementAndGet());

        SafeMode.enable();
        Scheduler.getDefault().run();
        assertEquals(1, enabledCounter.get());
        assertEquals(0, disabledCounter.get());

        SafeMode.disable();
        Scheduler.getDefault().run();
        assertEquals(1, enabledCounter.get());
        assertEquals(1, disabledCounter.get());
    }

    @Test
    public void testSafeConstants() {
        Supplier<String> safeString = SafeMode.constant("normal", "safe");
        BooleanSupplier safeBoolean = SafeMode.constant(false, true);
        DoubleSupplier safeDouble = SafeMode.constant(1.0, 2.0);
        IntSupplier safeInt = SafeMode.constant(1, 2);
        LongSupplier safeLong = SafeMode.constant(1L, 2L);

        SafeMode.disable();
        assertEquals("normal", safeString.get());
        assertEquals(false, safeBoolean.getAsBoolean());
        assertEquals(1.0, safeDouble.getAsDouble(), 0.0);
        assertEquals(1, safeInt.getAsInt());
        assertEquals(1L, safeLong.getAsLong());

        SafeMode.enable();
        assertEquals("safe", safeString.get());
        assertEquals(true, safeBoolean.getAsBoolean());
        assertEquals(2.0, safeDouble.getAsDouble(), 0.0);
        assertEquals(2, safeInt.getAsInt());
        assertEquals(2L, safeLong.getAsLong());
    }
}
