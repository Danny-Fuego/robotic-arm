# D435i camera mount

A printed bracket that bolts the Intel RealSense D435i to the arm's shoulder
link, so the camera moves with the arm and looks down at the table when the
arm leans forward (the D435i's minimum depth is about 0.16 m, and this height
keeps objects on the table inside its working range).

## Design

- U-shaped bracket: two 2 mm side arms slide over the shoulder bracket's side
  plates (44 mm inside gap for 43 mm plates, 0.5 mm clearance per side) and are
  held by 4 × M2 screws into the plates' existing holes (15 mm pitch).
- A narrow 16 mm tab under the camera, 5 mm thick, with a round 7 mm hole.
  The camera's back sits flat against the front bar and one 1/4-20 screw
  goes up into the camera's tripod thread (11.5 mm in front of the camera's back).
- Earlier versions: v1 held the camera by its two rear M3 holes, but at 45 mm
  apart they landed inside the side arms; v2 used a full tray with a slotted
  hole, which worked but looked bulky and let the camera slide.

## Hardware

- 1 × 1/4-20 × 1/2" round-head machine screw + 1/4" flat washer
- 4 × M2 screws (the arm's existing ones)

## Printing

PETG, tab face down, 4 walls, 40% infill, supports under the two side arms.

## Files

- `camera_mount_print.stl`: the bracket, ready to slice and print.
- `camera_mount_assembly_preview.stl`: the bracket shown on the arm and camera stand-ins (for viewing only, not for printing).

The model is written in Partdown, the text CAD format used by Claude's 3D Builds:
`camera_mount.part` is the bracket; `main.asm` places it on stand-ins for the
arm (`upper_arm.part`, `shoulder_base.part`) and the camera (`camera.part`)
to check fit and clearance through the shoulder's range. Export STL, STEP or
3MF from the 3D Builds page.
