"""Guidance, navigation and control for the solent-usv boat, in pure Python.

No ROS imports: everything here is plain functions and small classes, unit
tested with pytest. The ROS 2 node only converts messages and calls into this
package.

Conventions (requirement R2.1 in docs/sysml/verification.sysml):
- Inside this package positions are NED (north, east, down) in metres and
  angles are nautical: measured from north, clockwise, in radians.
- ROS and Gazebo use ENU with yaw measured anticlockwise from east (REP 103).
  Converting between the two happens only in gnc.angles, called at the ROS
  boundary.
"""
