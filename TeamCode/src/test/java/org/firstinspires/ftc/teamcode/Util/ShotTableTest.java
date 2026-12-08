package org.firstinspires.ftc.teamcode.Util;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** Laptop tests for the shot table's interpolation. Uses its own small table, not the real one. */
public class ShotTableTest {

    private static final double[] D   = { 20,   40,   60 };
    private static final double[] TPS = { 1000, 1400, 1600 };

    @Test
    public void exactTablePoints() {
        assertEquals(1000, ShotTable.interpolate(D, TPS, 20), 1e-9);
        assertEquals(1400, ShotTable.interpolate(D, TPS, 40), 1e-9);
        assertEquals(1600, ShotTable.interpolate(D, TPS, 60), 1e-9);
    }

    @Test
    public void halfwayBetweenPoints() {
        assertEquals(1200, ShotTable.interpolate(D, TPS, 30), 1e-9);
        assertEquals(1500, ShotTable.interpolate(D, TPS, 50), 1e-9);
    }

    @Test
    public void quarterWay() {
        assertEquals(1100, ShotTable.interpolate(D, TPS, 25), 1e-9);
    }

    @Test
    public void clampsBelowAndAbove() {
        assertEquals(1000, ShotTable.interpolate(D, TPS, 5), 1e-9);
        assertEquals(1600, ShotTable.interpolate(D, TPS, 999), 1e-9);
    }

    @Test(expected = IllegalArgumentException.class)
    public void mismatchedArraysAreRejected() {
        ShotTable.interpolate(new double[] { 1, 2 }, new double[] { 1 }, 1.5);
    }
}