^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package remap_plugin_faces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
