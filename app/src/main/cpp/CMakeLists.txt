cmake_minimum_required(VERSION 3.22.1)
project(roomlidar CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(arcore SHARED IMPORTED)
set_target_properties(arcore PROPERTIES IMPORTED_LOCATION
    ${ARCORE_LIBPATH}/${ANDROID_ABI}/libarcore_sdk_c.so)

add_library(tflite SHARED IMPORTED)
set_target_properties(tflite PROPERTIES IMPORTED_LOCATION
    ${ARCORE_LIBPATH}/${ANDROID_ABI}/libtensorflowlite_jni.so)

add_library(roomlidar SHARED geo.cpp jpeg.cpp track.cpp far.cpp survey.cpp walk.cpp light.cpp surfaces.cpp objects.cpp prepare.cpp detector.cpp app.cpp fusion.cpp jni.cpp recon.cpp places.cpp mapper.cpp autopilot.cpp scene.cpp sonar.cpp sonar_io.cpp)
target_include_directories(roomlidar PRIVATE ${ARCORE_LIBPATH}/../include)
# Optimise debug builds too: the depth and sound loops are heavy.
target_compile_options(roomlidar PRIVATE -O3 -Wall)
target_link_libraries(roomlidar arcore tflite GLESv3 aaudio log android)
