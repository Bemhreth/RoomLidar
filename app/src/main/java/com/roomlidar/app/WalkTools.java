// SPDX-License-Identifier: Apache-2.0
package com.roomlidar.app;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.Intent;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.net.Uri;
import android.os.Bundle;
import android.os.SystemClock;
import android.text.InputFilter;
import android.text.InputType;
import android.view.View;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.Toast;
import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Collections;
import java.util.Date;
import java.util.Locale;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

/** The screen side of walking mode: buttons, questions, GPS and export. */
final class WalkTools implements LocationListener {
    interface Host {
        Button button(LinearLayout row, String text, Runnable action);
        void queue(Runnable r);
        void toggleView();
        boolean preciseLocation();
    }

    private static final int PICK_ZIP = 20;
    /** Keep in step with TagKind in survey.h. */
    private static final String[] TAGS = {"Speed bump", "Pothole", "Road width (tap both edges)", "Crossing", "Junction",
            "Traffic light", "Traffic sign", "Street light", "Drain", "Barrier or gate", "Bus or taxi stop", "Sidewalk",
            "Building entrance", "Shop or business", "Something else", "Known point (measured position)"};
    private static final String[] SURFACES = {"Unknown", "Asphalt", "Cobblestone", "Concrete", "Gravel", "Dirt", "Under construction"};

    LinearLayout bar;
    private final Activity a;
    private final Host host;
    private final RawLog raw;
    private Button tag;
    private File folder, exporting;
    private int state;
    private long nextHeat;
    private boolean asking;

    WalkTools(Activity a, Host host) {
        this.a = a;
        this.host = host;
        raw = new RawLog(a);
    }

    void fill(LinearLayout one, LinearLayout two) {
        tag = host.button(one, "Tag: off", this::chooseTag);
        host.button(one, "Surface", this::chooseSurface);
        host.button(one, "Photo", () -> host.queue(Native::photoNow));
        host.button(one, "Undo tag", () -> host.queue(Native::undoTag));
        host.button(two, "3D / Live", host::toggleView);
        host.button(two, "Picture", () -> host.queue(() -> Native.command(2)));
        host.button(two, "Finish", () -> new AlertDialog.Builder(a).setTitle("Finish this walk?")
                .setPositiveButton("Finish", (d, w) -> host.queue(Native::stopWalk))
                .setNegativeButton("Keep walking", null).show());
    }

    private File root() { return new File(a.getFilesDir(), "walks"); }

    void start() {
        if (!host.preciseLocation()) return;
        LocationManager m = a.getSystemService(LocationManager.class);
        if (!m.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
            Toast.makeText(a, "Turn on location first", Toast.LENGTH_LONG).show();
            return;
        }
        new AlertDialog.Builder(a).setTitle("Walk outside")
                .setMessage("Hold the phone upright and point it at the side of the road. Walk normally, and finish where "
                        + "you started.\n\nWatch the road, not the screen: stop before you tap anything.\n\nFaces and vehicles "
                        + "are hidden in photos automatically, but some can be missed. Check photos before you share them.")
                .setPositiveButton("Start", (d, w) -> begin()).setNegativeButton("Cancel", null).show();
    }

    private void begin() {
        final File f = new File(root(), new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date()));
        if (!new File(f, "photos").mkdirs()) {
            Toast.makeText(a, "Could not create the walk: is the storage full?", Toast.LENGTH_LONG).show();
            return;
        }
        host.queue(() -> {
            final boolean ok = Native.startWalk(f.getAbsolutePath(), System.currentTimeMillis() / 1000.0);
            a.runOnUiThread(() -> {
                if (!ok) {
                    Toast.makeText(a, "The camera is not ready yet. Try again in a moment", Toast.LENGTH_LONG).show();
                    return;
                }
                folder = f;
                state = 1;
                tag.setText("Tag: off");
                listen();
            });
        });
    }

    private void listen() {
        if (folder == null) return;
        try {
            a.getSystemService(LocationManager.class).requestLocationUpdates(LocationManager.GPS_PROVIDER, 500, 0, this);
        } catch (SecurityException ignored) { }
        raw.start(folder);
    }
    private void silence() {
        a.getSystemService(LocationManager.class).removeUpdates(this);
        raw.stop();
    }
    void resume() { if (state == 1) listen(); }
    void pause() { if (state == 1) silence(); }

    /** Called several times a second on the UI thread. */
    void poll() {
        int now = Native.walkState();
        bar.setVisibility(now == 1 ? View.VISIBLE : View.GONE);
        if (state == 1 && now != 1) silence();
        if (state != 0 && now == 0 && folder != null) {
            final File f = folder;
            folder = null;
            new AlertDialog.Builder(a).setTitle("Walk saved").setMessage("Export it now as one ZIP file?")
                    .setPositiveButton("Export", (d, w) -> export(f)).setNegativeButton("Later", null).show();
        }
        state = folder == null ? 0 : now;
        if (now != 1) return;
        if (SystemClock.elapsedRealtime() > nextHeat) {
            nextHeat = SystemClock.elapsedRealtime() + 5000;
            final int level = RawLog.heat(a);
            host.queue(() -> Native.heat(level));
        }
        if (asking) return;
        int n = Native.nameFor();
        if (n > 0) askName(n - 1);
        if (n < 0) askPosition(-n - 1);
    }

    @Override public void onLocationChanged(Location l) {
        if (!l.hasAccuracy()) return;
        final double age = (SystemClock.elapsedRealtimeNanos() - l.getElapsedRealtimeNanos()) * 1e-9;
        final boolean external = l.isFromMockProvider();  // an RTK receiver's app passes positions on this way
        final float v = RawLog.verticalError(l);
        final double alt = l.hasAltitude() ? l.getAltitude() : 0;
        final float vertical = l.hasAltitude() ? v : 1000;
        host.queue(() -> Native.gps(l.getLatitude(), l.getLongitude(), alt, l.getAccuracy(), vertical, external, age));
    }
    // Empty, but Android 9 and 10 fail without them.
    @Override public void onStatusChanged(String p, int s, Bundle b) { }
    @Override public void onProviderEnabled(String p) { }
    @Override public void onProviderDisabled(String p) { }

    private void chooseTag() {
        new AlertDialog.Builder(a).setTitle("What will you tap?").setItems(TAGS, (d, i) -> {
            host.queue(() -> Native.tagKind(i));
            tag.setText(i == 2 ? "Tag: width" : "Tag: " + TAGS[i].split(" \\(")[0]);
        }).setNegativeButton("Off", (d, w) -> {
            host.queue(() -> Native.tagKind(-1));
            tag.setText("Tag: off");
        }).show();
    }
    private void chooseSurface() {
        new AlertDialog.Builder(a).setTitle("Road surface from here on")
                .setItems(SURFACES, (d, i) -> host.queue(() -> Native.surface(i))).show();
    }

    private void askName(final int index) {
        asking = true;
        final EditText box = new EditText(a);
        box.setSingleLine(true);
        box.setFilters(new InputFilter[] {new InputFilter.LengthFilter(80)});
        new AlertDialog.Builder(a).setTitle("Name or text (optional)").setView(box)
                .setPositiveButton("Save", (d, w) -> {
                    // Emoji are dropped: they would not survive the way into the map file.
                    final String name = box.getText().toString().replaceAll("[\\ud800-\\udfff]", "").trim();
                    host.queue(() -> Native.nameTag(index, name));
                })
                .setNegativeButton("Skip", null).setOnDismissListener(d -> asking = false).show();
    }

    private EditText number(LinearLayout to, String hint) {
        EditText e = new EditText(a);
        e.setHint(hint);
        e.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL | InputType.TYPE_NUMBER_FLAG_SIGNED);
        to.addView(e);
        return e;
    }
    private void askPosition(final int index) {
        asking = true;
        LinearLayout v = new LinearLayout(a);
        v.setOrientation(LinearLayout.VERTICAL);
        int pad = Math.round(20 * a.getResources().getDisplayMetrics().density);
        v.setPadding(pad, 0, pad, 0);
        final EditText lat = number(v, "Latitude, e.g. 9.01234567"), lon = number(v, "Longitude, e.g. 38.76543210"),
                alt = number(v, "Height above the ellipsoid in m (optional)");
        final CheckBox check = new CheckBox(a);
        check.setText("Only check the result, do not correct with it");
        v.addView(check);
        new AlertDialog.Builder(a).setTitle("Measured position of this point").setView(v)
                .setPositiveButton("Save", (d, w) -> {
                    try {
                        final double x = Double.parseDouble(lat.getText().toString()), y = Double.parseDouble(lon.getText().toString());
                        final String h = alt.getText().toString().trim();
                        final double z = h.isEmpty() ? 0 : Double.parseDouble(h);
                        final boolean use = !check.isChecked();
                        if (Math.abs(x) > 90 || Math.abs(y) > 180) throw new NumberFormatException();
                        host.queue(() -> Native.knownPoint(index, x, y, z, !h.isEmpty(), use));
                    } catch (NumberFormatException e) {
                        host.queue(Native::undoTag);
                        Toast.makeText(a, "That is not a position. Tap the point again", Toast.LENGTH_LONG).show();
                    }
                })
                .setNegativeButton("Cancel", (d, w) -> host.queue(Native::undoTag))
                .setOnDismissListener(d -> asking = false).setCancelable(false).show();
    }

    // ------------------------------------------------------------ saved walks
    void list() {
        final File[] all = root().listFiles(File::isDirectory);
        if (all == null || all.length == 0) {
            Toast.makeText(a, "No walks yet", Toast.LENGTH_SHORT).show();
            return;
        }
        Arrays.sort(all, Collections.reverseOrder());
        String[] names = new String[all.length];
        for (int i = 0; i < all.length; i++) {
            File[] p = new File(all[i], "photos").listFiles();
            names[i] = all[i].getName().replace('_', ' ') + "  (" + (p == null ? 0 : p.length) + " photos)";
        }
        new AlertDialog.Builder(a).setTitle("My walks").setItems(names, (d, i) ->
                new AlertDialog.Builder(a).setTitle(names[i])
                        .setPositiveButton("Export", (e, w) -> export(all[i]))
                        .setNeutralButton("Delete", (e, w) -> new AlertDialog.Builder(a).setTitle("Delete this walk?")
                                .setMessage("It is removed from the phone and cannot be recovered.")
                                .setPositiveButton("Delete", (g, h) -> new Thread(() -> remove(all[i])).start())
                                .setNegativeButton("Cancel", null).show())
                        .setNegativeButton("Cancel", null).show()).show();
    }
    private static void remove(File f) {
        File[] in = f.listFiles();
        if (in != null) for (File g : in) remove(g);
        f.delete();
    }

    private void export(File f) {
        exporting = f;
        a.startActivityForResult(new Intent(Intent.ACTION_CREATE_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE)
                .setType("application/zip").putExtra(Intent.EXTRA_TITLE, "walk_" + f.getName() + ".zip"), PICK_ZIP);
    }
    boolean onResult(int request, int result, Intent data) {
        if (request != PICK_ZIP) return false;
        if (result != Activity.RESULT_OK || data == null || exporting == null) return true;
        final File f = exporting;
        final Uri to = data.getData();
        Toast.makeText(a, "Exporting...", Toast.LENGTH_SHORT).show();
        new Thread(() -> {
            boolean ok = false;
            try (OutputStream o = a.getContentResolver().openOutputStream(to);
                 ZipOutputStream zip = new ZipOutputStream(new BufferedOutputStream(o, 1 << 16))) {
                zip.setLevel(1);
                pack(zip, f, f.getName() + "/");
                ok = true;
            } catch (Exception ignored) { }
            final String text = ok ? "Walk exported" : "Export failed: is there enough space?";
            a.runOnUiThread(() -> Toast.makeText(a, text, Toast.LENGTH_LONG).show());
        }).start();
        return true;
    }
    private static void pack(ZipOutputStream zip, File folder, String path) throws java.io.IOException {
        File[] in = folder.listFiles();
        if (in == null) return;
        byte[] buffer = new byte[1 << 16];
        for (File f : in) {
            if (f.isDirectory()) { pack(zip, f, path + f.getName() + "/"); continue; }
            if (f.getName().endsWith(".tmp")) continue;
            zip.putNextEntry(new ZipEntry(path + f.getName()));
            try (InputStream s = new BufferedInputStream(new FileInputStream(f))) {
                for (int n; (n = s.read(buffer)) > 0; ) zip.write(buffer, 0, n);
            }
            zip.closeEntry();
        }
    }
}
