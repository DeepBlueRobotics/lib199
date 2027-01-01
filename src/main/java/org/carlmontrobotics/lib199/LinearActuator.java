package org.carlmontrobotics.lib199;

import org.wpilib.hardware.discrete.PWM;

public class LinearActuator extends PWM {

    private final int minLength, maxLength;

    private static final int MIN_PULSE = 1000;
    private static final int MAX_PULSE = 2000;

    public LinearActuator(int channel, int minLength, int maxLength) {
        super(channel);
        this.minLength = minLength;
        this.maxLength = maxLength;
    }

    public void set(double value) {
        value = Math.clamp(value, 0.0, 1.0);

        setPulseTimeMicroseconds((int) Math.round(
            MIN_PULSE + value * (MAX_PULSE - MIN_PULSE)
        ));
    }

    public void setLength(double length) {
        set((length - minLength) / (maxLength - minLength));
    }

    public double getLength() {
        return get() * (maxLength - minLength) + minLength;
    }

    public double get() {
        return Math.clamp((double) (getPulseTimeMicroseconds() - MIN_PULSE) / (MAX_PULSE - MIN_PULSE), 0.0, 1.0);
    }
}