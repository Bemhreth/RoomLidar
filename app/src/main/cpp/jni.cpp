#include "app.h"

static App& app() { static App a; return a; }

#define JNI(ret, name) extern "C" JNIEXPORT ret JNICALL Java_com_roomlidar_app_Native_##name

JNI(jint, resume)(JNIEnv* e, jclass, jobject context, jobject activity) {
  return app().resume(e, context, activity);
}
JNI(void, pause)(JNIEnv*, jclass) { app().pause(); }
JNI(void, surfaceCreated)(JNIEnv*, jclass) { app().surfaceCreated(); }
JNI(void, surfaceChanged)(JNIEnv*, jclass, jint r, jint w, jint h) { app().surfaceChanged(r, w, h); }
JNI(void, drawFrame)(JNIEnv*, jclass) { app().drawFrame(); }
JNI(void, command)(JNIEnv*, jclass, jint id) { app().command(id); }
JNI(void, setSound)(JNIEnv*, jclass, jboolean on) { app().setSound(on); }
JNI(void, tap)(JNIEnv*, jclass, jfloat x, jfloat y) { app().scene.tap(x, y); }
JNI(void, drag)(JNIEnv*, jclass, jfloat dx, jfloat dy) { app().scene.drag(dx, dy); }
JNI(void, zoom)(JNIEnv*, jclass, jfloat f) { app().scene.zoom(f); }
JNI(jboolean, save)(JNIEnv*, jclass, jint fd) { return app().save(fd); }
JNI(jstring, status)(JNIEnv* e, jclass) { return e->NewStringUTF(app().status().c_str()); }
