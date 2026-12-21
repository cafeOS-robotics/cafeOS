# Third-party components

- Doosan Robotics doosan-robot2 jazzy: MoveIt config files derived from dsr_moveit_config_e0509. Arm geometry and vendor driver are loaded from the installed upstream workspace. The driver extension applies to a local copy, never edits the installed vendor source.
- ROBOTIS OpenManipulator description: RH-P12-RN(A) Xacro and five STL meshes reused from the locally available open_manipulator_description package. The Xacro's mesh directory parameter was adapted for a portable project layout.

Both local upstream repositories provide Apache 2.0 license files, preserved alongside this notice. Refer to the upstream source and applicable hardware documentation before publication.

Sources:
- https://github.com/DoosanRobotics/doosan-robot2/tree/jazzy
- https://github.com/ROBOTIS-GIT/open_manipulator
- https://emanual.robotis.com/docs/en/platform/rh_p12_rna/

- User-supplied e0509_gripper_description-main.zip (package.xml states Apache-2.0) is kept in ignored local references/archives. Its README and Modbus implementation informed the Jazzy adaptation; official ROBOTIS register mapping and response validation are used in the project.
- User-supplied doosan-robot2-humble.zip fork includes the FlangeSerial service definitions and DRFL open/close/read/write callbacks. The current Jazzy driver extension takes the corresponding interface behavior as a reference, uses the local Jazzy SDK types, and preserves the unmodified archive under references/archives.
