# Public vehicle model and course modifications

Source: CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1, version 10.
Publisher: OpenRobotics / Gazebo Fuel; the source description credits CSIRO-Data61 and the BIA5 OzBot ATR platform.
URL: https://fuel.gazebosim.org/1.0/OpenRobotics/models/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1
License: Creative Commons Attribution 4.0 International, https://creativecommons.org/licenses/by/4.0/

The final `meshes/ozbot_chassis.dae` is byte-identical to the original `Titan_Visual.dae`. Xacro applies uniform scale and a mounting translation; it does not deform the original chassis proportions. `track.stl` derives from `Track_Assembly.STL` with its orientation corrected, centered coordinates and normalized bounding dimensions for the simplified continuous-track visual. Original source meshes, metadata and authorship remain in `third_party/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1`. `docs/mesh_processing.json` documents the earlier STL conversion; its chassis.stl is inactive in the final vehicle.

The sealed flotation body, propulsion layout, collision approximations, individual animated grousers, wheel spokes and sensor supports are course modifications. Track motion uses the official Gazebo TrackedVehicle and TrackController systems with contact-surface dynamics. Visible pads follow actual per-side limited travel; no individual chain-joint or soil deformation solve is claimed.

This simulation does not claim the original OzBot ATR is a certified amphibious vehicle. No endorsement by CSIRO-Data61, BIA5, OpenRobotics or upstream authors is implied. No LAV2 source or mesh is incorporated.
