# Room Lidar

Scans a room with an Android phone and rebuilds it as a coloured 3D point cloud with
distances. It is written in C++17 on the NDK with OpenGL ES 3, ARCore's C API and AAudio. Android
needs a little Java for permissions and buttons; that is `MainActivity.java`.

## Build and install

**Android Studio:** use a current version, choose *Open*, pick this folder, accept the SDK/NDK
downloads, plug in the phone with USB debugging on, and press Run.

**No Android Studio:** push this folder to a GitHub repository. The included workflow builds the
app; download `RoomLidar-apk` from the finished run under *Actions*.

The phone needs Android 9 or newer and ARCore. Dense scanning also needs ARCore's Depth API; check
your model at https://developers.google.com/ar/devices. Without it you only get sparse points.

## Use

1. Move the phone slowly **sideways**, not just turning on the spot: depth comes from movement.
2. Sweep walls, floor, corners and ceiling. The crosshair shows the distance straight ahead.
3. Tap two points to measure between them.
4. **3D view** shows the room with its length, width and height. Drag to turn, pinch to zoom.

| Button | Does |
|---|---|
| Pause / Scan | Stops or continues adding points |
| Sound | Checks distances with echoes (below) |
| Light | Flashlight, for dark rooms |
| Colour | Colour by distance or by height |
| Picture | Camera picture behind the points, or black |
| Undo / Clear | Removes the last measurement / the whole scan |
| Save | Writes a `.ply` file for MeshLab, CloudCompare or Blender |

### Sound

Turn the media volume up and press **Sound**; the phone chirps five times a second. Hold it still,
straight at a bare wall, for a few seconds at about 0.7 m, then 1.5 m, then 2.5 m. Sound then either
confirms the camera's distances or corrects all displayed and saved lengths. It is one
number for the whole scan: sound spreads too widely to add detail to the 3D shape. Curtains, sofas
and noise weaken the echo. Use the phone's own speaker, not headphones.

## Files (`app/src/main/cpp`)

| File | Job |
|---|---|
| `recon.cpp` | Depth image to 3D points, noise removal, room size, tap picking, PLY |
| `sonar.cpp` | Chirp, echo detection, scale correction |
| `sonar_io.cpp` | Speaker and microphone (AAudio) |
| `scene.cpp` | OpenGL ES shaders, labels, 3D viewer |
| `app.cpp` | ARCore session, camera pose, depth images |

Settings to tune (voxel size, range, confidence) are at the top of `ReconMap` in `recon.h`.

## Tests on a Linux PC

    sudo apt install g++ libgles-dev libegl-dev libgl1-mesa-dri
    S=app/src/main/cpp
    g++ -std=c++17 -O2 -I$S tests/host_sim.cpp $S/recon.cpp $S/scene.cpp -lEGL -lGLESv2 -o sim && ./sim
    g++ -std=c++17 -O2 -I$S tests/sonar_sim.cpp $S/sonar.cpp -o sonar && ./sonar

`arcore_c_api.h` is Google's, under the Apache 2.0 licence.
