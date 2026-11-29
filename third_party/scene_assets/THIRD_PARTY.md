# Scene assets and modifications

The city/off-road/harbor course uses pinned, publicly distributed Gazebo Fuel assets. The original files are preserved in subdirectories here. Model metadata, source URLs, versions and SHA-256 hashes are recorded in `manifest.json`.

| Fuel model | Publisher | Version | License |
|---|---|---:|---|
| [Office Building](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Office%20Building) | OpenRobotics | 3 | [Creative Commons Zero v1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/) |
| [Apartment](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Apartment) | OpenRobotics | 3 | [Creative Commons Zero v1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/) |
| [Pine Tree](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Pine%20Tree) | OpenRobotics | 6 | [Creative Commons Zero v1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/) |
| [Oak tree](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak%20tree) | OpenRobotics | 7 | [Creative Commons Zero v1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/) |
| [VRC Driving Terrain](https://fuel.gazebosim.org/1.0/OpenRobotics/models/VRC%20Driving%20Terrain) | OpenRobotics | 3 | [Creative Commons Zero v1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/) |
| [Dock](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Dock) | OpenRobotics | 6 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |
| [Coast Water](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Coast%20Water) | OpenRobotics | 3 | [Creative Commons Attribution 4.0 International](http://creativecommons.org/licenses/by/4.0/) |

## Adaptations

- Office Building and Apartment: original visual mesh/materials, resized to a compact teaching course; mesh collision replaced by matching simple box geometry. The Apartment DAE has bare texture filenames repaired to local paths in a generated derivative, with the original preserved.
- Pine Tree and Oak tree: original visuals and PBR maps; resized instances; trunk-cylinder collisions replace full tree triangle collisions.
- VRC Driving Terrain: the CC0 heightmap was normalized, compacted to 24 x 14 m, tapered at the boundary and given a lower central driving corridor; static collision/visual mesh contains 12,288 triangles. See `src/amphibious_gazebo/assets/terrain_processing.json`. The original 500 m model is not loaded wholesale.
- Dock: original visual meshes and PBR textures, scaled to 15%; local support boxes give conservative collision geometry. The imported visual is scenery east of the buoyancy test area.
- Coast Water: original flat water mesh plus normal map, resized to the finite 10 x 8 m pool; the shader was not transplanted and no water collision is created. The custom water-force plugin remains the sole water physics source.
- Streets, guidance line, route signs, asphalt/gravel/concrete textures, benches, lampposts, bollards and rock primitives are course-created. Textures use deterministic procedural noise; no generated imagery is presented as photographs.

Fuel models and their licenses are separate from the Apache-2.0 course code. No endorsement by OpenRobotics or the original asset authors is implied. The project does not claim that the original downloaded models constitute a prebuilt city/off-road/water world; the combined layout is our composition.
