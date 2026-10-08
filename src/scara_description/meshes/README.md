# Robot meshes (not included)

The detailed meshes of the Epson T6-602S come from Epson's vendor CAD (`T6-602S.SLDASM`) and are not
redistributed here. Without them the model uses simple shapes with the **same kinematics** (default
`use_meshes:=false`), which is all the safety logic needs.

To use the real geometry:

1. Download the T6-602S CAD from Epson and export binary STL in metres, Z up, one file per moving part,
   each with its origin on the corresponding joint frame of `urdf/scara_t6.urdf.xacro`:

   | file | part | origin |
   |---|---|---|
   | `visual/base_link.stl`, `collision/base_link.stl` | base | J1 axis, floor level |
   | `visual/link1.stl`, `collision/link1.stl` | arm 1 | J1 frame (0.2095 m above the floor) |
   | `visual/cable_duct.stl` | cable duct (visual only) | 0.2535 m above the J1 frame |
   | `visual/link2.stl`, `collision/link2.stl` | arm 2 | J2 frame |
   | `visual/link4.stl`, `collision/link4.stl` | quill / spline shaft | quill frame at J3 = 0 |

   Collision meshes can be convex hulls of the visual ones.
2. Rebuild and launch with `use_meshes:=true`.
