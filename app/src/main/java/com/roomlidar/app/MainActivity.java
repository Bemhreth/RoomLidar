// SPDX-License-Identifier: Apache-2.0
package com.roomlidar.app;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.hardware.GeomagneticField;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.location.Location;
import android.location.LocationManager;
import android.net.Uri;
import android.opengl.GLSurfaceView;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.ParcelFileDescriptor;
import android.text.InputFilter;
import android.util.Log;
import android.view.GestureDetector;
import android.view.Gravity;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;
import android.widget.Toast;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

/** Thin shell: permissions, buttons and touch. Everything else happens in C++. */
public class MainActivity extends Activity implements GLSurfaceView.Renderer, WalkTools.Host {
    private static final int ASK_START = 1, ASK_MIC = 2, PICK_FILE = 3, ASK_PLACE = 4, ASK_WALK = 5;
    private static final int SCAN = 0, VIEW = 1, CAMERA = 2, COLOUR = 3, LIGHT = 4, UNDO = 5, FORGET_HERE = 6,
            FORGET_ALL = 7, AUTO = 8, SOUND = 9, MARK = 10;

    private final Handler handler = new Handler(Looper.getMainLooper());
    private GLSurfaceView gl;
    private TextView status;
    private Button scan, view, auto;
    private LinearLayout roomBar;
    private WalkTools walk;
    private SensorManager sensors;
    private float declination;
    private long lastCompass;
    private boolean asking, scanning = true, orbit, autoOn = true, running, askedCamera;

    private final Runnable poll = new Runnable() {
        @Override public void run() {
            status.setText(Native.status());
            int q = Native.question();
            if (q != 0 && !asking) ask(q);
            walk.poll();
            roomBar.setVisibility(Native.walkState() == 0 ? View.VISIBLE : View.GONE);
            handler.postDelayed(this, 200);
        }
    };

    @Override protected void onCreate(Bundle state) {
        super.onCreate(state);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        gl = new GLSurfaceView(this);
        gl.setEGLContextClientVersion(3);
        gl.setEGLConfigChooser(8, 8, 8, 8, 24, 0);
        gl.setPreserveEGLContextOnPause(true);
        gl.setRenderer(this);

        final FrameLayout root = new FrameLayout(this);
        root.addView(gl);
        status = new TextView(this);
        status.setTextColor(Color.WHITE);
        status.setTextSize(15);
        status.setBackgroundColor(0x99000000);
        int pad = dp(12);
        status.setPadding(pad, pad, pad, pad);
        root.addView(status, new FrameLayout.LayoutParams(-1, -2, Gravity.TOP));

        LinearLayout bar = new LinearLayout(this);
        bar.setOrientation(LinearLayout.VERTICAL);
        LinearLayout a = row(bar), b = row(bar), c = row(bar);
        scan = button(a, "Pause", () -> {
            scanning = !scanning;
            scan.setText(scanning ? "Pause" : "Scan");
            send(SCAN);
        });
        view = button(a, "3D view", () -> {
            orbit = !orbit;
            view.setText(orbit ? "Live" : "3D view");
            send(VIEW);
        });
        auto = button(a, "Auto: on", () -> { send(AUTO); setAuto(!autoOn); });
        button(a, "Save", this::pickFile);
        button(b, "Light", () -> { send(LIGHT); setAuto(false); });
        button(b, "Sound", this::toggleSound);
        button(b, "Colour", () -> send(COLOUR));
        button(b, "Picture", () -> send(CAMERA));
        button(c, "Undo", () -> send(UNDO));
        button(c, "Name room", this::nameRoom);
        button(c, "Mark", () -> send(MARK));
        button(c, "Forget", this::forget);
        LinearLayout d = row(bar);
        button(d, "Walk outside", () -> walk.start());
        button(d, "My walks", () -> walk.list());
        roomBar = bar;
        root.addView(bar, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));
        walk = new WalkTools(this, this);
        LinearLayout e = new LinearLayout(this);
        e.setOrientation(LinearLayout.VERTICAL);
        walk.fill(row(e), row(e));
        e.setVisibility(View.GONE);
        walk.bar = e;
        root.addView(e, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));
        // Keep the text and buttons clear of the system bars.
        root.setOnApplyWindowInsetsListener((v, in) -> {
            status.setPadding(pad, pad + in.getSystemWindowInsetTop(), pad, pad);
            bar.setPadding(0, 0, 0, in.getSystemWindowInsetBottom());
            e.setPadding(0, 0, 0, in.getSystemWindowInsetBottom());
            return in;
        });
        setContentView(root);
        setUpTouch();
        sensors = getSystemService(SensorManager.class);
        loadModel();
    }

    /** The object model is optional: without it, names come from the 3D shape alone. */
    private void loadModel() {
        new Thread(() -> {
            try (InputStream in = getAssets().open("objects.tflite")) {
                ByteArrayOutputStream out = new ByteArrayOutputStream();
                byte[] buffer = new byte[65536];
                for (int n; (n = in.read(buffer)) > 0; ) out.write(buffer, 0, n);
                final byte[] data = out.toByteArray();
                gl.queueEvent(() -> Native.loadModel(data));
            } catch (Exception e) {
                Log.e("RoomLidar", "object model", e);
            }
        }).start();
    }

    private final SensorEventListener compass = new SensorEventListener() {
        @Override public void onSensorChanged(SensorEvent e) {
            if (e.timestamp - lastCompass < 200_000_000L || e.values.length < 4) return;
            lastCompass = e.timestamp;
            final float x = e.values[0], y = e.values[1], z = e.values[2], w = e.values[3], d = declination;
            gl.queueEvent(() -> Native.compass(x, y, z, w, d));
        }
        @Override public void onAccuracyChanged(Sensor s, int accuracy) {}
    };

    /** A rough location is enough to know where the sun stands. It never leaves the phone. */
    private void findPlace() {
        if (!allowed(Manifest.permission.ACCESS_COARSE_LOCATION)) return;
        LocationManager manager = getSystemService(LocationManager.class);
        Location best = null;
        for (String p : manager.getProviders(true)) {
            try {
                Location l = manager.getLastKnownLocation(p);
                if (l != null && (best == null || l.getTime() > best.getTime())) best = l;
            } catch (SecurityException ignored) { }  // needs precise location: skip this source
        }
        if (best == null) return;
        final double lat = best.getLatitude(), lon = best.getLongitude();
        declination = (float) Math.toRadians(new GeomagneticField((float) lat, (float) lon,
                (float) best.getAltitude(), System.currentTimeMillis()).getDeclination());
        gl.queueEvent(() -> Native.place(lat, lon));
    }

    private void ask(final int id) {
        asking = true;
        final String[] names = {"Door or open gap", "Window or glass", "Mirror", "Solid (TV, picture, metal)"};
        new AlertDialog.Builder(this)
                .setTitle(id < 0 ? "What did you mark?" : "I am not sure about this opening. What is it?")
                .setItems(names, (d, which) -> reply(id, which + 1))
                .setNegativeButton(id < 0 ? "Cancel" : "Don't know", (d, w) -> reply(id, -1))
                .setOnCancelListener(d -> reply(id, -1))
                .show();
    }
    private void reply(int id, int kind) {
        gl.queueEvent(() -> {
            Native.answer(id, kind);
            runOnUiThread(() -> asking = false);
        });
    }

    private int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }
    private void send(int id) { gl.queueEvent(() -> Native.command(id)); }

    private LinearLayout row(LinearLayout parent) {
        LinearLayout r = new LinearLayout(this);
        parent.addView(r, new LinearLayout.LayoutParams(-1, -2));
        return r;
    }
    @Override public Button button(LinearLayout row, String text, Runnable action) {
        Button b = new Button(this);
        b.setText(text);
        b.setAllCaps(false);
        b.setTextSize(13);
        b.setPadding(0, 0, 0, 0);
        b.setAlpha(0.85f);
        b.setOnClickListener(v -> action.run());
        row.addView(b, new LinearLayout.LayoutParams(0, dp(48), 1));
        return b;
    }

    private void setUpTouch() {
        final ScaleGestureDetector pinch = new ScaleGestureDetector(this,
                new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector d) {
                final float f = d.getScaleFactor();
                if (orbit) gl.queueEvent(() -> Native.zoom(f));
                return true;
            }
        });
        final GestureDetector touch = new GestureDetector(this,
                new GestureDetector.SimpleOnGestureListener() {
            @Override public boolean onDown(MotionEvent e) { return true; }
            @Override public boolean onSingleTapUp(MotionEvent e) {
                final float x = e.getX(), y = e.getY();
                gl.queueEvent(() -> Native.tap(x, y));
                return true;
            }
            @Override public boolean onScroll(MotionEvent a, MotionEvent b, float dx, float dy) {
                if (orbit && b.getPointerCount() == 1) gl.queueEvent(() -> Native.drag(-dx, -dy));
                return true;
            }
        });
        gl.setOnTouchListener((v, e) -> {
            pinch.onTouchEvent(e);
            touch.onTouchEvent(e);
            return true;
        });
    }

    private void setAuto(boolean on) {
        autoOn = on;
        auto.setText(on ? "Auto: on" : "Auto: off");
    }
    @Override public void queue(Runnable r) { gl.queueEvent(r); }
    @Override public void toggleView() { view.performClick(); }
    @Override public boolean preciseLocation() {
        if (allowed(Manifest.permission.ACCESS_FINE_LOCATION)) return true;
        requestPermissions(new String[] {Manifest.permission.ACCESS_FINE_LOCATION,
                Manifest.permission.ACCESS_COARSE_LOCATION}, ASK_WALK);
        return false;
    }

    private boolean allowed(String permission) {
        return checkSelfPermission(permission) == PackageManager.PERMISSION_GRANTED;
    }
    private void toggleSound() {
        if (!allowed(Manifest.permission.RECORD_AUDIO)) {
            requestPermissions(new String[] {Manifest.permission.RECORD_AUDIO}, ASK_MIC);
            return;
        }
        send(SOUND);
        setAuto(false);
    }
    private void nameRoom() {
        final EditText box = new EditText(this);
        box.setSingleLine(true);
        box.setFilters(new InputFilter[] {new InputFilter.LengthFilter(30)});
        new AlertDialog.Builder(this).setTitle("Name the room you are in").setView(box)
                .setPositiveButton("OK", (d, w) -> {
                    final String name = box.getText().toString().trim();
                    gl.queueEvent(() -> Native.nameRoom(name));
                })
                .setNegativeButton("Cancel", null).show();
    }
    private void forget() {
        new AlertDialog.Builder(this).setTitle("Forget scans?")
                .setMessage("This deletes them from the phone and cannot be undone.")
                .setPositiveButton("This place", (d, w) -> send(FORGET_HERE))
                .setNeutralButton("All places", (d, w) -> send(FORGET_ALL))
                .setNegativeButton("Cancel", null).show();
    }

    private void pickFile() {
        startActivityForResult(new Intent(Intent.ACTION_CREATE_DOCUMENT)
                .addCategory(Intent.CATEGORY_OPENABLE)
                .setType("application/octet-stream")
                .putExtra(Intent.EXTRA_TITLE, "room.ply"), PICK_FILE);
    }
    @Override protected void onActivityResult(int request, int result, Intent data) {
        if (walk.onResult(request, result, data)) return;
        if (request != PICK_FILE || result != RESULT_OK || data == null) return;
        final Uri uri = data.getData();
        gl.queueEvent(() -> {
            boolean ok = false;
            try {
                ParcelFileDescriptor fd = getContentResolver().openFileDescriptor(uri, "w");
                ok = fd != null && Native.save(fd.detachFd());  // C++ closes it
            } catch (Exception ignored) { }
            final String msg = ok ? "Scan saved" : "Could not save the scan";
            runOnUiThread(() -> Toast.makeText(this, msg, Toast.LENGTH_LONG).show());
        });
    }

    @Override protected void onResume() {
        super.onResume();
        if (!allowed(Manifest.permission.CAMERA)) {
            if (!askedCamera) {
                askedCamera = true;
                requestPermissions(new String[] {Manifest.permission.CAMERA,
                        Manifest.permission.RECORD_AUDIO,
                        Manifest.permission.ACCESS_COARSE_LOCATION}, ASK_START);
            } else {
                status.setText("Camera access is needed. Allow it in Settings > Apps > Room Lidar.");
            }
            return;
        }
        // Updated from an older version: ask for the rough location once.
        SharedPreferences memory = getPreferences(MODE_PRIVATE);
        if (!allowed(Manifest.permission.ACCESS_COARSE_LOCATION) && !askedCamera
                && !memory.getBoolean("askedPlace", false)) {
            memory.edit().putBoolean("askedPlace", true).apply();
            requestPermissions(new String[] {Manifest.permission.ACCESS_COARSE_LOCATION}, ASK_PLACE);
            return;
        }
        Native.micAllowed(allowed(Manifest.permission.RECORD_AUDIO));
        int r = Native.resume(getApplicationContext(), this, getFilesDir().getAbsolutePath());
        if (r == Native.READY) {
            running = true;
            gl.onResume();
            findPlace();
            walk.resume();
            Sensor s = sensors.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
            if (s != null) sensors.registerListener(compass, s, SensorManager.SENSOR_DELAY_UI);
        }
        if (r != Native.INSTALLING) handler.post(poll);
    }
    @Override protected void onPause() {
        super.onPause();
        handler.removeCallbacks(poll);
        sensors.unregisterListener(compass);
        walk.pause();
        gl.onPause();  // stops the GL thread first, so C++ is never used from two threads
        if (running) Native.pause();
        running = false;
    }
    @Override public void onRequestPermissionsResult(int request, String[] names, int[] results) {
        boolean ok = results.length > 0 && results[0] == PackageManager.PERMISSION_GRANTED;
        if (request == ASK_WALK && !ok) Toast.makeText(this,
                "Walking mode needs precise location to place things on the map", Toast.LENGTH_LONG).show();
        if (request == ASK_MIC && ok) toggleSound();  // after the others, onResume runs by itself
    }

    @Override public void onSurfaceCreated(GL10 unused, EGLConfig config) { Native.surfaceCreated(); }
    @Override public void onSurfaceChanged(GL10 unused, int w, int h) {
        Native.surfaceChanged(getWindowManager().getDefaultDisplay().getRotation(), w, h);
    }
    @Override public void onDrawFrame(GL10 unused) { Native.drawFrame(); }
}
