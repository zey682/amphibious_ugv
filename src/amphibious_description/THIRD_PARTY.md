# Imported vehicle mesh

Source: CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1, version 10.
Publisher: OpenRobotics / Gazebo Fuel. Model description credits CSIRO-Data61 and the BIA5 OzBot ATR platform.
URL: https://fuel.gazebosim.org/1.0/OpenRobotics/models/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1
License: Creative Commons Attribution 4.0 International, https://creativecommons.org/licenses/by/4.0/

Derived meshes: chassis.stl from Titan_Visual.dae; track.stl from Track_Assembly.STL.
Changes: applied source track orientation, centered geometry, normalized bounding dimensions for Xacro scaling, converted to STL. Original files remain in third_party. Processing parameters and hashes are in docs/mesh_processing.json.

The sealed flotation body, propulsion layout, collision approximations and sensor mounts are course modifications. This simulation does not claim the original OzBot ATR is a certified amphibious vehicle. No endorsement by the original authors is implied.

Gazebo TrackedVehicle and TrackController are upstream Apache-2.0 systems. Their source reference commit is recorded in the evidence directory. No LAV2 source or mesh is incorporated at this stage.
