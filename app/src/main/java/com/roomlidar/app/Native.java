// SPDX-License-Identifier: Apache-2.0
package com.roomlidar.app;

import android.app.Activity;
import android.content.Context;

/** Entry points of the C++ code in jni.cpp. */
final class Native {
    static { System.loadLibrary("roomlidar"); }

    static final int READY = 0, INSTALLING = 1, FAILED = 2;

    static native int resume(Context context, Activity activity, String folder);
    static native void pause();
    static native void surfaceCreated();
    static native void surfaceChanged(int rotation, int width, int height);
    static native void drawFrame();
    static native void command(int id);
    static native void nameRoom(String name);
    static native void micAllowed(boolean ok);
    static native void tap(float x, float y);
    static native void drag(float dx, float dy);
    static native void zoom(float factor);
    static native boolean save(int fd);
    static native String status();
    /** 0 = nothing to ask, -1 = kind of the area just marked, otherwise an opening's id. */
    static native int question();
    static native void answer(int id, int kind);
    static native void place(double latitude, double longitude);
    static native void compass(float x, float y, float z, float w, float declination);
    static native boolean loadModel(byte[] data);

    // Walking mode
    static native boolean startWalk(String folder, double unixSeconds);
    static native void stopWalk();
    /** 0 = rooms, 1 = walking, 2 = writing files. */
    static native int walkState();
    /** A tag that needs a name (index + 1), a known point (-(index + 1)), or 0. */
    static native int nameFor();
    static native void gps(double lat, double lon, double alt, float h, float v, boolean external, double age);
    static native void tagKind(int kind);
    static native void surface(int kind);
    static native void undoTag();
    static native void photoNow();
    static native void nameTag(int index, String name);
    static native void knownPoint(int index, double lat, double lon, double alt, boolean hasHeight, boolean use);
    static native void heat(int level);

    private Native() {}
}
