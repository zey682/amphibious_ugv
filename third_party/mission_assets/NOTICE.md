# Riverside city reconnaissance scenery

Urban road layout: OSRF citysim, https://github.com/osrf/citysim,
commit 3928b08e2598f5ead2e9b24640fe1bde262a136d. Apache License 2.0;
the unmodified repository and its LICENSE are retained in ../citysim.
The Classic simulation plugins are not loaded. A reduced street-grid section
and original building coordinates are translated into the connected world.

Urban meshes: OpenRobotics models on Gazebo Fuel. Every downloaded model's
source_metadata.json records its exact name, version, author-facing description,
license and source publisher. All 18 selected Fuel assets report Creative
Commons Zero v1.0 Universal. See manifest.json for complete file hashes and
source_file_tree.json in each model directory for the server file list.
Original model.config author credits are preserved. Derived files with local
texture paths are generated in src/amphibious_gazebo/assets/mission.

Brown Mud 02 and Forrest Ground 01: Poly Haven, authors and original download
URLs recorded in polyhaven/*_info.json and *_download.json. CC0;
https://polyhaven.com/license. Brown Mud 02 photographs and its OpenGL normal
map texture the generated ground. The river surface uses locally generated short-wave normal and depth-color
maps. A Poly Haven CC0 sky HDRI is retained as an evaluated, inactive
environment-map option. Trees and bark use the previously credited Oak tree
and Pine Tree models in ../scene_assets.

The river banks, broken bridge geometry, floating log geometry and continuous
terrain mesh are course-project additions. Static terrain collision represents
rigid ground and does not simulate deformable mud. Small visible water ripples
are geometry/material effects; floating-body dynamics are supplied separately.
