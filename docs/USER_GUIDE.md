# Using Room Lidar

The phone needs Android 9 or newer and ARCore. Dense scanning and room recognition also need ARCore's
Depth API; check your model at https://developers.google.com/ar/devices.

## Scanning rooms

1. Move the phone slowly **sideways**, not just turning on the spot: depth comes from movement.
2. Show it all four walls, the floor and the ceiling. It then knows the room and its size.
3. Walk through the door and carry on: the next room is added to the same place.
   A light blue film covers everything already scanned. Fill the gaps, and look at furniture from
   several sides, including the floor below you.
4. Tap two points to measure between them. **3D view** shows rooms (R1, R2...) and objects.
5. Close the app when you are done; the place is saved on the phone by itself.

| Button | Does |
|---|---|
| Pause / Scan | Stops or continues adding points |
| 3D view / Live | Free 3D view of the map, or through the camera |
| Auto | The app chooses light, sound and depth source (below) |
| Save | Writes the surface as a coloured `.ply` model for MeshLab, CloudCompare or Blender |
| Light, Sound | Switch them by hand; this turns Auto off |
| Look | Solid surface in real colours; dots by distance; dots by height |
| Picture | Camera picture behind the scan, or black |
| Undo | Removes the last measurement |
| Name room | Names the room you are in |
| Mark | Tap four corners of a mirror, window or door, then say what it is |
| Forget | Deletes this place, or all places, from the phone |

### Auto

| Situation | Choice |
|---|---|
| Dark | Light on; off again in strong light |
| Held still, square to a wall, distances not checked yet | Sound check |
| Dense depth is mostly empty | Adds ARCore's sparse tracking points |
| Surface already scanned | Skipped |
| Possible window, mirror or blank wall ahead | Blinks the light and compares two pictures |
| Standing in front of a possible window or mirror | Listens for an echo |

### Places, rooms and objects

The app remembers patterns seen by the camera together with their 3D positions. On the next visit it
compares what it sees with every saved place. Two matching views that agree on the position are
needed before it says "I know this place". It needs texture for this: pictures, shelves, furniture.
Bare white rooms and rooms that look identical are hard to tell apart.

- A surface that was scanned well is not scanned again. Far-away surfaces count less, so going
  closer still improves them.
- If the camera sees through something it remembers, such as a moved chair, that part is forgotten.
- If two places saved separately turn out to be connected, they are joined.
- Objects are separate things standing in a room. Objects that touch count as one.
- Scans stay in the app's private storage. Nothing is uploaded. Uninstalling deletes them.

### Plain walls

Depth on most phones comes from texture, so a plain wall gives none. If the wall around a blank area
was measured, and ARCore's planes, its smoothed depth or the glow of the light agree, the area is
filled in. Filled areas are **grey-violet**: they are estimated, not measured. Those the surface
itself fills are exported in grey; the extra dots are not exported.

### Doors, windows and mirrors

An opening is a part of a wall the camera sees through. These clues decide what it is:

| Clue | Points to |
|---|---|
| You walked through it, or it reaches the floor | Door |
| Things behind it are a flipped copy of the room | Mirror |
| Strong reflection of the phone's light | Mirror |
| Weak reflection of the phone's light, or sun glare | Glass |
| Echo from the wall's distance although the camera sees farther | Glass or mirror |
| A patch of sunlight on the floor traces back to it | Window |
| The camera model sees a TV there | Solid |

Reflections and things outside are removed from the map. If the clues disagree, the app asks once.
**Mark** always wins over automatic detection.

The sun's position is calculated on the phone from the time and your rough location. The compass only
gives a first guess: the shape of a sunlight patch corrects it. Never point the camera at the sun.

### Object names

Two independent guesses are combined: the 3D shape (table, chair, sofa, bed, cupboard) and a small
camera model that runs on the phone (also TV, fridge, toilet, plant, sink, oven). A name only appears
from 60 % certainty; otherwise the object stays unnamed.

## Walking mode (map data)

**Walk outside** records a walk for mapping. It works without the Depth API too, but still needs ARCore.

1. Start under open sky and wait until the app shows a map position.
2. Point the phone at the side of the road and walk normally. Far points come from comparing pictures
   1 to 6 m apart, so they need sideways movement; pointing straight ahead gives few.
3. **Tag**: choose what you are marking once, then tap each one on the screen. Road width takes two
   taps. **Surface** applies from where you stand until you change it.
4. Finish where you started, looking the same way, so the loop can be closed. Press **Finish** before
   leaving the app: until then only the path and tags are saved regularly, not the 3D points.

**Known points** are places whose position was measured by surveying equipment. Tap one and type its
position: it either corrects the walk or, with the tick box, only checks it. `report.txt` then shows
the real error. Without known points all errors are estimates.

**RTK receiver**: let the receiver's app (for example SW Maps or Lefebure NTRIP Client) provide its
position as Android's mock location. Mount the antenna directly above the phone. The distance between
antenna and phone is not corrected.

| File in the ZIP | Content |
|---|---|
| `walk.geojson` | Path by surface, tags, road widths, each with `accuracy_m` |
| `points.las` | 3D points in WGS84 / UTM, with colour, ground class, and range error in cm as "user data" |
| `photos/`, `photos.csv` | Photos with corrected GPS tags, direction, lens values and camera pose |
| `report.txt` | Distances, GPS quality, loops, checks against known points |
| `gnss_raw.csv`, `motion.csv` | Raw satellite and motion readings for later processing |

Heads and vehicles found by the object model are blocked out before a photo is stored. The model
misses some, mostly small and distant ones, so check photos before publishing. If the model is not
available, photos are kept unblurred and marked `no` in `photos.csv`.

### Sound

Turn the media volume up. With Auto on, the phone chirps when you hold it still and square to a wall. Hold it still,
straight at a bare wall, for a few seconds at about 0.7 m, then 1.5 m, then 2.5 m. Sound then either
confirms the camera's distances or corrects all displayed and saved lengths. It is one
number for the whole scan: sound spreads too widely to add detail to the 3D shape. Curtains, sofas
and noise weaken the echo. Use the phone's own speaker, not headphones.
