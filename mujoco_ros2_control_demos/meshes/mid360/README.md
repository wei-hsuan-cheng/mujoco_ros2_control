# Livox Mid-360 visual meshes

The housing of the lidar demo (`mujoco_models/test_lidar.xml`, `urdf/test_lidar.xacro.urdf`), tessellated from Livox's "Mid-360 3D Model" (`mid-360-asm.stp`, 2023-01-10, https://www.livoxtech.com/mid-360/downloads) by `scripts/convert_mid360_step.py`.

| file | part | color |
| --- | --- | --- |
| `housing.stl` | the finned body, its bottom plate and the four inserts | 0.17 0.18 0.19 |
| `ring.stl` | the band under the dome | 0.40 0.41 0.43 |
| `window.stl` | the optical dome | 0.03 0.03 0.05 |
| `connector.stl` | the M12 receptacle | 0.70 0.71 0.73 |

Binary STL in metres, in the point cloud frame O-XYZ of the Livox Mid-360 User Manual (v1.2, "Coordinates" and "Dimensions"): the origin O 47 mm above the bottom (mounting) face on the dome's axis, z up through the dome, +x away from the connector. Put the lidar's site at O and the meshes need no offset; the bottom face is at z = -0.047 m, the housing is 65 x 65 x 60 mm.
