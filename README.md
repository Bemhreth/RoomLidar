# Room Lidar

[![Build APK](https://github.com/Bemhreth/RoomLidar/actions/workflows/build.yml/badge.svg)](https://github.com/Bemhreth/RoomLidar/actions/workflows/build.yml)
[![License: Apache 2.0](https://img.shields.io/badge/license-Apache%202.0-blue.svg)](LICENSE)

An Android app that measures the world with an ordinary phone, no lidar sensor needed. It has two modes:

- **Rooms:** rebuilds a room as a solid surface in real colours, works out room sizes, recognises places it has seen,
  and finds doors, windows, mirrors and furniture.
- **Walk outside:** collects street data for maps: long-range 3D points, GPS-tagged photos, and tagged
  road features, exported as GeoJSON and LAS.

The engine is plain C++17 with no Android in it, so you can change and test most of it **on a Linux PC
without a phone**.

**Version 5.0** · [Download](https://github.com/Bemhreth/RoomLidar/releases) · [User guide](docs/USER_GUIDE.md) · [How to contribute](CONTRIBUTING.md)

> **Status: experimental.** Accuracy has only been measured in simulation. Comparisons with a tape
> measure, laser meter or surveyed points are the most useful thing you can contribute.

## Start in five minutes

```sh
sudo apt install g++ python3
git clone https://github.com/Bemhreth/RoomLidar.git
cd RoomLidar
tests/run.sh
```

This scans a simulated house and walks a simulated street, then checks the results against the truth.
It takes two to three minutes; `tests/run.sh sonar` is a quick first try.

**To build the app:** open the folder in a current Android Studio, accept the SDK and NDK downloads,
and press Run with a phone connected. Or push to your fork and download `RoomLidar-apk` from the
finished run under *Actions*. On a fork, enable Actions first.

The phone needs Android 9 or newer and [ARCore](https://developers.google.com/ar/devices). Dense room
scanning also needs ARCore's Depth API.

## How it fits together

```mermaid
flowchart TD
  UI["Java: buttons, permissions, GPS"] --> JNI[jni.cpp] --> APP["app.cpp: ARCore session, one call per frame"]
  APP --> MAP["mapper.cpp: rooms mode"]
  APP --> WALK["walk.cpp: walking mode"]
  MAP --> FUSION["fusion.cpp: solid surface"]
  MAP --> RECON["recon.cpp: point map"]
  MAP --> PLACES["places.cpp: recognition, rooms"]
  MAP --> SURF["surfaces.cpp, light.cpp: walls, glass, mirrors"]
  WALK --> SURVEY["survey.cpp: tags, files"]
  SURVEY --> TRACK["track.cpp: path correction"]
  WALK --> FAR["far.cpp: long-range points"]
  APP --> SCENE["scene.cpp: OpenGL ES"]
```

**Threads:** everything runs on the OpenGL thread, except the object model (`detector.cpp`), the
walking mode's worker (`walk.cpp`), audio callbacks (`sonar_io.cpp`) and Java's own threads. Java
reaches C++ through `queueEvent`. The exceptions are `resume` and `pause`, called while the OpenGL
thread is stopped, and small thread-safe reads such as `status`.

**Coordinates:** metres, Y up, right-handed.

| Frame | Meaning |
|---|---|
| Camera | +X picture right, +Y picture up, looking along -Z |
| Session | ARCore's world; starts anew with each camera session |
| Map | A saved place. `Mapper::toMap` converts session to map |
| Earth | Walking mode: x east, y up, z south, around the first GPS position |

### Engine: no Android, tested on a PC

| File | Job | Test |
|---|---|---|
| `fusion.cpp` | The surface you see: lines pictures up, averages them, builds triangles, colours | `surface`, `draw` |
| `recon.cpp` | Depth to points, noise removal, scan memory, tap picking, PLY | `house`, `draw` |
| `places.cpp` | Recognising views, finding rooms and separate objects | `house` |
| `mapper.cpp` | Saved places, position, joining maps, questions to the user | `house`, `light` |
| `surfaces.cpp` | Filling plain walls; telling doors, windows and mirrors apart | `light` |
| `light.cpp` | Sun position, sunlight patches, lamp reflections | `light` |
| `objects.cpp` | Names for objects, from 3D shape and camera model | `light` |
| `autopilot.cpp` | Auto mode: when to use light, sound and sparse points | `house` |
| `sonar.cpp` | Chirp, echo detection, scale correction | `sonar` |
| `track.cpp` | Path correction with GPS, loops and known points | `walk_sim` |
| `far.cpp` | Points beyond the depth camera's reach | `walk_sim` |
| `survey.cpp` | Walk data, tags, GeoJSON, LAS, report | `walk_sim` |
| `walk.cpp` | When to take photos, background work, hiding people | `walk_run` |
| `geo.cpp` | Latitude/longitude, local metres, UTM | `walk_sim` |
| `jpeg.cpp` | JPEG writer with GPS tags | `walk_run` |
| `prepare.cpp` | Turns camera pictures upright for the object model | `light` |

### Phone layer

| File | Job |
|---|---|
| `app.cpp` | ARCore session, camera, depth, switching modes. Builds only for Android |
| `scene.cpp` | Shaders, labels, 3D view. Test: `draw` |
| `sonar_io.cpp` | Speaker and microphone (AAudio) |
| `detector.cpp` | Runs the object model (TensorFlow Lite) |
| `jni.cpp` | Functions Java can call |
| `Native.java` | The same functions, seen from Java |
| `MainActivity.java` | Rooms screen, permissions, touch |
| `WalkTools.java` | Walking screen, tags, GPS, ZIP export |
| `RawLog.java` | Raw satellite and motion logs, phone temperature |

C++ is in `app/src/main/cpp`, Java in `app/src/main/java/com/roomlidar/app`.

### Tests

| File | Simulates |
|---|---|
| `surface_sim.cpp` | Realistically bad depth and drifting tracking: how exact is the surface? |
| `house_sim.cpp` | Two-room house: recognition, rooms, scan memory, moved furniture, joining places |
| `light_sim.cpp` | Mirror, sunlit window, door, plain wall, table and chair |
| `walk_sim.cpp` | Path correction, long-range points, export files |
| `walk_run.cpp` | A walk through the real controller, with its background thread |
| `sonar_sim.cpp` | Wall echoes in noise |
| `host_sim.cpp` | Drawing and measuring. Needs `libegl-dev libgles-dev libgl1-mesa-dri`; run `tests/run.sh draw` |

### Two maps of the same room

`Fusion` holds the **surface** that is shown, measured and exported. Each depth picture is first lined
up with it (shift, turn, depth scale), then averaged into a signed distance field with 4 cm cells.
`ReconMap` holds **dots**, which the room, object and opening detection work on. Deleting something, such
as a mirror's reflection, must be done in both.

In `surface_sim`, with 2.5 % scale errors, waves, smeared edges and 8 cm of drift, the surface is 1.6 cm
off on average; the dots are 3.8 cm off.

## Where to change things

| You want to | Start at |
|---|---|
| Tune surface detail, smoothing or memory | Constants in `Fusion` in `fusion.h`, weights in `cleanDepth` |
| Tune range or confidence for points | Constants at the top of `ReconMap` in `recon.h` |
| Add a road tag | `TagKind` in `survey.h`, `kKeys` in `survey.cpp`, `TAGS` in `WalkTools.java`, all in the same order. Ground-level tags also go into `flat` in `App::placeTag` |
| Change how mirrors and windows are decided | `Opening::judge` in `surfaces.cpp` |
| Teach it another object shape | `shapeScores` in `objects.cpp` |
| Add an export format | `Survey::write` in `survey.cpp` |
| Add a button | `MainActivity.java`, `App::command` in `app.cpp` |
| Call new C++ from Java | `jni.cpp` and `Native.java` |
| Publish a release | Steps in [CONTRIBUTING.md](CONTRIBUTING.md) |
| Update ARCore | Version, header address and checksum in `app/build.gradle` |

## Where help is needed

**Measuring on real phones** (no programming needed)
- Scan a room, measure it with a tape or laser, and report both with your phone model.
- Walk a block with surveyed known points and share `report.txt`.
- Try mirrors, windows and sound ranging. Their limits are guesses until tested.

**Known gaps**
- The distance between an RTK antenna and the phone is not corrected.
- Only the path and tags are saved during a walk; 3D points are lost if the app closes before *Finish*.
- People and vehicles in photos can be missed, and number plates have no detector of their own.
- If the object model cannot load, walking photos are stored unblurred and only marked `no` in
  `photos.csv`. They should not be stored at all.
- Lamp reflections in glass, sun glare and sunlight bounced off mirrors have no passing test yet.
- Heat and battery use have not been measured. Surface fusion adds work for every depth picture.
- Joining a scan with a remembered place takes a moment and can make the picture stutter once.
- Details smaller than about 4 cm, such as chair legs and cables, are lost or rounded.
- Places saved before version 5 only have dots until they are scanned again.
- Walking mode still shows and exports points, not a surface.

**Planned:** a drive mode that records in the car and calculates afterwards.

**Ideas:** correcting scale with laser meter readings, floor plans as PDF or DXF, a dataset of scans
with measured dimensions.

## Privacy

Room Lidar has no server and uploads nothing itself. Scans hold homes, streets and faces, so never
attach raw scans, photos or exact home locations to an issue. The ARCore and TensorFlow Lite libraries
come from Google; ARCore has its own [terms](https://developers.google.com/ar/develop/terms).

## Licence

[Apache License 2.0](LICENSE), copyright 2026 Bemhreth Gezahegn. You may use, change and sell it if you
keep the notices. Contributions are accepted under the same licence.

Third-party parts are listed in [NOTICE](NOTICE). The ARCore SDK is **not** covered by this licence: the
build downloads it from Google under Google's terms.

`app/test.keystore` is a public test key, so anyone can sign an app with it. The current pre-releases use
it; a stable release needs a private key, kept in GitHub's secrets.
