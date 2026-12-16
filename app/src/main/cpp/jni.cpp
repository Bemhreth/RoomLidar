// SPDX-License-Identifier: Apache-2.0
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
JNI(void, tap)(JNIEnv*, jclass, jfloat x, jfloat y) { app().tap(x, y); }
JNI(void, drag)(JNIEnv*, jclass, jfloat dx, jfloat dy) { app().scene.drag(dx, dy); }
JNI(void, zoom)(JNIEnv*, jclass, jfloat f) { app().scene.zoom(f); }
JNI(jboolean, save)(JNIEnv*, jclass, jint fd) { return app().save(fd); }
JNI(jstring, status)(JNIEnv* e, jclass) { return e->NewStringUTF(app().status().c_str()); }
JNI(jint, question)(JNIEnv*, jclass) { return app().question(); }
JNI(void, answer)(JNIEnv*, jclass, jint id, jint kind) { app().answer(id, kind); }
JNI(void, place)(JNIEnv*, jclass, jdouble lat, jdouble lon) { app().setPlace(lat, lon); }
JNI(void, compass)(JNIEnv*, jclass, jfloat x, jfloat y, jfloat z, jfloat w, jfloat declination) {
  float q[4] = {x, y, z, w};
  app().compass(q, declination);
}
JNI(jboolean, loadModel)(JNIEnv* e, jclass, jbyteArray data) {
  jsize n = e->GetArrayLength(data);
  jbyte* p = e->GetByteArrayElements(data, nullptr);
  bool ok = p && app().loadModel(p, size_t(n));
  if (p) e->ReleaseByteArrayElements(data, p, JNI_ABORT);
  return ok;
}

// Walking mode
JNI(jboolean, startWalk)(JNIEnv* e, jclass, jstring folder, jdouble unixTime) { return app().startWalk(text(e, folder), unixTime); }
JNI(void, stopWalk)(JNIEnv*, jclass) { app().stopWalk(); }
JNI(jint, walkState)(JNIEnv*, jclass) { return app().walkState(); }
JNI(jint, nameFor)(JNIEnv*, jclass) { return app().nameFor(); }
JNI(void, gps)(JNIEnv*, jclass, jdouble lat, jdouble lon, jdouble alt, jfloat h, jfloat v, jboolean external, jdouble age) {
  app().gps({lat, lon, alt}, h, v, external, age);
}
JNI(void, tagKind)(JNIEnv*, jclass, jint kind) { app().setTagKind(kind); }
JNI(void, surface)(JNIEnv*, jclass, jint kind) { app().setSurface(kind); }
JNI(void, undoTag)(JNIEnv*, jclass) { app().undoTag(); }
JNI(void, photoNow)(JNIEnv*, jclass) { app().photoNow(); }
JNI(void, nameTag)(JNIEnv* e, jclass, jint i, jstring name) { app().nameTag(i, text(e, name)); }
JNI(void, knownPoint)(JNIEnv*, jclass, jint i, jdouble lat, jdouble lon, jdouble alt, jboolean hasHeight, jboolean use) {
  app().knownPoint(i, {lat, lon, alt}, hasHeight, use);
}
JNI(void, heat)(JNIEnv*, jclass, jint level) { app().setHeat(level); }
