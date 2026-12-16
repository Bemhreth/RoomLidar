// SPDX-License-Identifier: Apache-2.0
package com.roomlidar.app;

import android.annotation.SuppressLint;
import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.location.GnssClock;
import android.location.GnssMeasurement;
import android.location.GnssMeasurementsEvent;
import android.location.Location;
import android.location.LocationManager;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.PowerManager;
import android.os.SystemClock;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/** Records raw satellite and motion readings, so a walk can be improved later on a computer. */
final class RawLog implements SensorEventListener {
    private final LocationManager gps;
    private final SensorManager sensors;
    private HandlerThread thread;
    private BufferedWriter gnss, motion;

    RawLog(Context c) {
        gps = c.getSystemService(LocationManager.class);
        sensors = c.getSystemService(SensorManager.class);
    }

    static int heat(Context c) {
        return Build.VERSION.SDK_INT < 29 ? 0 : c.getSystemService(PowerManager.class).getCurrentThermalStatus();
    }
    static float verticalError(Location l) {
        return l.hasVerticalAccuracy() ? l.getVerticalAccuracyMeters() : 0;
    }

    private final GnssMeasurementsEvent.Callback measurements = new GnssMeasurementsEvent.Callback() {
        @Override public void onGnssMeasurementsReceived(GnssMeasurementsEvent e) {
            GnssClock c = e.getClock();
            try {
                for (GnssMeasurement m : e.getMeasurements())
                    gnss.write(String.format(Locale.US, "Raw,%d,%d,%s,%s,%s,%s,%s,%s,%s,%d,%d,%f,%d,%d,%d,%f,%f,%f,%d,%f,%f,%s,%d,%d\n",
                            SystemClock.elapsedRealtime(), c.getTimeNanos(),
                            c.hasLeapSecond() ? c.getLeapSecond() : "",
                            c.hasTimeUncertaintyNanos() ? c.getTimeUncertaintyNanos() : "",
                            c.hasFullBiasNanos() ? c.getFullBiasNanos() : "",
                            c.hasBiasNanos() ? c.getBiasNanos() : "",
                            c.hasBiasUncertaintyNanos() ? c.getBiasUncertaintyNanos() : "",
                            c.hasDriftNanosPerSecond() ? c.getDriftNanosPerSecond() : "",
                            c.hasDriftUncertaintyNanosPerSecond() ? c.getDriftUncertaintyNanosPerSecond() : "",
                            c.getHardwareClockDiscontinuityCount(), m.getSvid(), m.getTimeOffsetNanos(), m.getState(),
                            m.getReceivedSvTimeNanos(), m.getReceivedSvTimeUncertaintyNanos(), m.getCn0DbHz(),
                            m.getPseudorangeRateMetersPerSecond(), m.getPseudorangeRateUncertaintyMetersPerSecond(),
                            m.getAccumulatedDeltaRangeState(), m.getAccumulatedDeltaRangeMeters(),
                            m.getAccumulatedDeltaRangeUncertaintyMeters(),
                            m.hasCarrierFrequencyHz() ? m.getCarrierFrequencyHz() : "",
                            m.getMultipathIndicator(), m.getConstellationType()));
            } catch (IOException ignored) { }  // storage full: the walk itself goes on
        }
    };

    @SuppressLint("MissingPermission")
    void start(File folder) {
        stop();
        try {
            gnss = new BufferedWriter(new FileWriter(new File(folder, "gnss_raw.csv"), true), 1 << 16);
            motion = new BufferedWriter(new FileWriter(new File(folder, "motion.csv"), true), 1 << 16);
            gnss.write("# Raw,elapsedRealtimeMillis,TimeNanos,LeapSecond,TimeUncertaintyNanos,FullBiasNanos,BiasNanos,"
                    + "BiasUncertaintyNanos,DriftNanosPerSecond,DriftUncertaintyNanosPerSecond,"
                    + "HardwareClockDiscontinuityCount,Svid,TimeOffsetNanos,State,ReceivedSvTimeNanos,"
                    + "ReceivedSvTimeUncertaintyNanos,Cn0DbHz,PseudorangeRateMetersPerSecond,"
                    + "PseudorangeRateUncertaintyMetersPerSecond,AccumulatedDeltaRangeState,AccumulatedDeltaRangeMeters,"
                    + "AccumulatedDeltaRangeUncertaintyMeters,CarrierFrequencyHz,MultipathIndicator,ConstellationType\n");
            motion.write("# sensor (a = acceleration m/s2, g = rotation rad/s),timestamp ns,x,y,z\n# started at unix ms "
                    + System.currentTimeMillis() + ", elapsedRealtimeNanos " + SystemClock.elapsedRealtimeNanos() + "\n");
        } catch (IOException e) {
            stop();
            return;
        }
        thread = new HandlerThread("raw");
        thread.start();
        Handler h = new Handler(thread.getLooper());
        try {
            gps.registerGnssMeasurementsCallback(measurements, h);
        } catch (SecurityException ignored) { }
        for (int type : new int[] {Sensor.TYPE_ACCELEROMETER, Sensor.TYPE_GYROSCOPE}) {
            Sensor s = sensors.getDefaultSensor(type);
            if (s != null) sensors.registerListener(this, s, 10000, h);  // 100 times a second
        }
    }

    void stop() {
        gps.unregisterGnssMeasurementsCallback(measurements);
        sensors.unregisterListener(this);
        if (thread != null) {
            thread.quitSafely();
            try { thread.join(1000); } catch (InterruptedException ignored) { }
            thread = null;
        }
        try {
            if (gnss != null) gnss.close();
            if (motion != null) motion.close();
        } catch (IOException ignored) { }
        gnss = motion = null;
    }

    @Override public void onSensorChanged(SensorEvent e) {
        try {
            motion.write((e.sensor.getType() == Sensor.TYPE_GYROSCOPE ? "g," : "a,") + e.timestamp + ","
                    + e.values[0] + "," + e.values[1] + "," + e.values[2] + "\n");
        } catch (IOException ignored) { }
    }
    @Override public void onAccuracyChanged(Sensor s, int accuracy) { }
}
