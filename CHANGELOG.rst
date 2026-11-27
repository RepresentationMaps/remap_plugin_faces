^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package remap_plugin_faces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.6.0 (2026-11-27)
------------------
* faces: perspective taking with oro:sees / oro:looksAt between agents
  - `<agent> oro:sees <X>` for what shares voxels with the agent's gaze cone,
  instead of `<X> isInFoV gaze\_<face id>` (not an oro property, reversed,
  with a region as object).
  - `<agent> oro:looksAt <X>`: the one seen entity nearest the gaze axis within
  the new plugin/faces/attention_aperture (default 0.25 rad full angle). A
  read-only probe of the map's voxels in that narrow cone (no new region,
  a few thousand voxel reads per person); people's heads and the robot's
  camera as 0.1 m spheres; among entities the axis goes through, the
  nearest (occluding) one.
  - Agents are named after the ROS4HRI person id when the face is associated
  with a tracked person, the face id otherwise (bare, as world_memory);
  regions too: face\_<agent>, gaze\_<agent>. `<agent> rdf:type oro:Human`
  once.
  - face\_<bob> in alice's cone -> `alice oro:sees bob`; the robot's presence
  voxel or camera (gaze\_<robot>'s apex, TF of plugin/robot/gaze_frame) in it
  -> `alice oro:sees reachy`. Region-only entities (gaze\_*, face\_*) are never
  objects; an agent never sees itself.
  - Incremental revision on the fact strings themselves (retract first), so
  retractions are exactly the asserted strings.
  - Fix: the regions of past cycles were never forgotten (old_faces\_ and
  old_gazes\_ grew every cycle, all removed again every cycle).
  - README (facts, attention test, parameters), CHANGELOG.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

* faces: perspective-taking facts in the ontology's terms
  - `<agent> oro:sees <X>` for what is in the agent's gaze cone, instead of
    `<X> isInFoV gaze_<face id>` (not an oro property, reversed, with a region
    as its object);
  - `<agent> oro:looksAt <X>`: the one seen entity nearest the gaze axis,
    within the new `plugin/faces/attention_aperture` (0.25 rad full angle).
    A read-only probe of the map's voxels in that narrow cone (no new region);
    among entities the axis goes through, the nearest (occluding) one;
  - `<agent> rdf:type oro:Human`, once;
  - agents are named after the ROS4HRI person id when the face is associated
    with a tracked person, the face id otherwise; the regions too
    (`face_<agent>`, `gaze_<agent>`);
  - agent-to-agent facts: `face_<bob>` in alice's cone -> `alice oro:sees bob`;
    the robot's presence voxel, or its camera (gaze_<robot>'s apex, from
    `plugin/robot/robot_name`/`gaze_frame`), in it -> `alice oro:sees reachy`;
  - region-only entities (`gaze_*`, `face_*`) are never objects; an agent
    never sees itself;
  - incremental revision on the fact strings themselves: retractions are
    exactly the asserted strings.
* faces: fix the regions of the last cycle never being forgotten
  (`old_faces_`/`old_gazes_` grew by one entry per face every cycle, each
  removed again every cycle).
* README

0.5.0 (2026-11-27)
------------------
* faces: gaze cone length/aperture parameters (plugin/faces/gaze_length, gaze_aperture)
  The cone was hard-coded at 2 m: rebuilt every cycle, its volume (~ length^3)
  dominates the grid at fine voxel sizes (a table-top at 2 cm voxels: hundreds
  of thousands of voxels per person). Defaults unchanged (2.0 m, 0.7 rad).
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Séverin Lemaignan

0.4.2 (2026-08-27)
------------------
* compat lyrical
* Contributors: Séverin Lemaignan

0.4.1 (2025-10-13)
------------------
* Fix ament_auto warning about headers install destination
* Contributors: Noel Jimenez

0.4.0 (2025-06-26)
------------------
* using spin all to process all tf transforms
* Contributors: lorenzoferrini

0.3.0 (2025-06-26)
------------------
* removed unused tf listener
* using correct reference frame for HRIListener
* fix bug always removing gazes
* Contributors: Lorenzo Ferrini

0.2.0 (2025-04-07)
------------------
* removed robot + facts + pleasing linters
* renaming hri listener node
* supporting robot fov
* Contributors: Lorenzo Ferrini

0.1.0 (2025-02-24)
------------------
* first commit
* Initial commit
* Contributors: Lorenzo Ferrini, lorenzoferrini
