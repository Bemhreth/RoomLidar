#include "app.h"

static App& app() { static App a; return a; }

#define JNI(ret, name) extern "C" JNIEXPORT ret JNICALL Java_com_roomlidar_app_Native_##name

static std::string text(JNIEnv* e, jstring s) {
  const char* c = e->GetStringUTFChars(s, nullptr);
  std::string r = c ? c : "";
  if (c) e->ReleaseStringUTFChars(s, c);
  return r;
}

JNI(jint, resume)(JNIEnv* e, jclass, jobject context, jobject activity, jstring folder) {
  return app().resume(e, context, activity, text(e, folder));
}
JNI(void, nameRoom)(JNIEnv* e, jclass, jstring name) { app().mapper.renameRoom(text(e, name)); }
JNI(void, micAllowed)(JNIEnv*, jclass, jboolean ok) { app().setMicAllowed(ok); }
JNI(void, pause)(JNIEnv*, jclass) { app().pause(); }
JNI(void, surfaceCreated)(JNIEnv*, jclass) { app().surfaceCreated(); }
JNI(void, surfaceChanged)(JNIEnv*, jclass, jint r, jint w, jint h) { app().surfaceChanged(r, w, h); }
JNI(void, drawFrame)(JNIEnv*, jclass) { app().drawFrame(); }
JNI(void, command)(JNIEnv*, jclass, jint id) { app().command(id); }
JNI(void, tap)(JNIEnv*, jclass, jfloat x, jfloat y) { app().scene.tap(x, y); }
JNI(void, drag)(JNIEnv*, jclass, jfloat dx, jfloat dy) { app().scene.drag(dx, dy); }
JNI(void, zoom)(JNIEnv*, jclass, jfloat f) { app().scene.zoom(f); }
JNI(jboolean, save)(JNIEnv*, jclass, jint fd) { return app().save(fd); }
JNI(jstring, status)(JNIEnv* e, jclass) { return e->NewStringUTF(app().status().c_str()); }
