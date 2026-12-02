# Third-party sources

Same convention as `src/drivers/VENDORED.md`: what was copied, from where, under which license.

No source files, meshes or world assets were copied from other repositories.
The Gazebo system plugin, the model xacro and the world generator are written for this repository.
`ros_gz`, `gz-sim`, and `nav2_map_server` are used as installed packages.

The package layout (four packages, environment hooks, a `ros_gz_bridge` YAML file) follows the
structure of https://github.com/robotverseny/robotverseny_gazebo24 (Apache-2.0, commit
b7fd10b8d75e16c72dd170d7f3859483961422f6), which derives from the OSRF `ros_gz_project_template`;
only the structure was taken, not files.
