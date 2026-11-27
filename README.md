remap_plugin_faces
==================

A reMap plugin for the people around the robot (ROS4HRI): where their heads
are, what they see and what they look at (perspective taking).

Agents
------

Each tracked face (`hri::HRIListener`) is an agent, named:

- the ROS4HRI **person id**, when the face is associated with a tracked person;
- the **face id** otherwise.

Ids are used bare, e.g. `alice`, as `grounding_with_remap`'s `world_memory`
does. If a face becomes associated with a person, the agent is renamed (its
facts are retracted and asserted again under the person id).

Regions
-------

Rebuilt every cycle, named after the agent:

- `face_<agent>`: a 0.2 m sphere at the face;
- `gaze_<agent>`: the gaze cone, from the `gaze_<face id>` frame along its z
  axis (`plugin/faces/gaze_aperture`, `plugin/faces/gaze_length`).

These are *region-only* entities: they are never written as things in the
knowledge base.

Facts
-----

- `<agent> rdf:type oro:Human`, once, when the agent first appears (never
  retracted).
- `<agent> oro:sees <X>` (X is in the agent's field of view), for each entity X
  sharing voxels with `gaze_<agent>`, where:
  - another cone (`gaze_*`, other people's or the robot's camera frustum) is
    skipped;
  - `face_<other>` stands for the agent `<other>`: `alice oro:sees bob`;
  - the robot's presence voxel (`plugin/robot/robot_name`, from
    `remap_plugin_robot`), or the robot's camera (the apex of
    `gaze_<robot>`, looked up in TF with `plugin/robot/gaze_frame`) in the
    cone, stands for the robot: `alice oro:sees reachy`;
  - the agent itself is skipped.
- `<agent> oro:looksAt <X>` (X is the agent's focus of attention): at most
  one X, among the entities the agent sees, the one nearest the gaze axis
  within `plugin/faces/attention_aperture`.

Facts are revised incrementally (`/kb/revise`): each cycle, what stopped
holding is retracted, with the very strings that were asserted, then what is
new is asserted.

### The attention test

The angular offset of an entity from the gaze axis is the angle between the
axis and the entity's nearest point:

- objects: their voxels, read from the map in a narrow cone around the axis
  (half-angle `attention_aperture / 2`, up to `gaze_length`). It is a read-only
  probe (a few thousand voxel reads per person); it inserts no region, which
  would cost `remap_manager` a full cone insertion every cycle;
- people: their head, a 0.1 m sphere at the face;
- the robot: a 0.1 m sphere at its camera.

The smallest offset wins. Among the entities the axis goes through (offset 0),
the nearest one wins: it occludes the others (an apple on the table, not the
table under it). Entities at the eye (e.g. a room the person is in) are not
looked at. A single entity is chosen: one fixates one thing at a time, and
a single `looksAt` is what "what is she looking at?" needs. When the axis
misses everything by more than half the attention aperture, there is no
`looksAt` fact.

Note that the gaze direction is usually the head orientation, not the eyes':
widen `attention_aperture` if it is noisy.

Parameters
----------

| Parameter | Default | |
|---|---|---|
| `plugin/faces/gaze_length` | 2.0 | length of the gaze cones (m) |
| `plugin/faces/gaze_aperture` | 0.7 | full aperture of the gaze cones (rad): `oro:sees` |
| `plugin/faces/attention_aperture` | 0.25 | full aperture of the focus of attention, around the gaze axis (rad): `oro:looksAt` |

Read from `remap_plugin_robot`, if loaded: `plugin/robot/robot_name`,
`plugin/robot/gaze_frame`.
