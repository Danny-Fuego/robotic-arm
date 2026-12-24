partdown 2
assembly "Arm camera mount" {
  use base = part("shoulder_base.part")
  use upper = part("upper_arm.part")
  use mount = part("camera_mount.part")
  use camera = part("camera.part")

  // The shoulder tilts the upper arm, and the camera with it
  joint shoulder = revolute(base.pivot, upper.pivot, same_way: true, limit: -40..60 deg, at: 0 deg)
  joint mount_on = fixed(upper.seat, mount.seat, same_way: true)
  joint camera_on = fixed(mount.cam_face, camera.back)
  pose look_up = [shoulder: -30 deg]
  pose look_down = [shoulder: 45 deg]
}
