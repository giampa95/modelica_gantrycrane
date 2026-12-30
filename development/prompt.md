# Gantry Crane Model: Description and Requirements

This project provides a Modelica model of a gantry crane for testing control algorithms.

The project is inspired by [this post](https://lnkd.in/p/d5RxSerG). A picture from the original post is also attached.

## Requirements

- The rope should be modeled as extensible, meaning that it can stretch, as in real systems.
- The crane can be connected to its foundations using mechanical pins, with one pin per crane foot.
- For each control algorithm, the test benches must verify:
  - whether the target is reached within a specified time;
  - whether the swing angle remains within a specified band; and
  - whether the measured load force (*) exceeds a specified limit.

## Additional Requirements

- Modelica schematic diagrams.
- 3D animations of the Modelica model.

## Planned Additions

- (*) Investigate which force should be monitored in this system, based on common practice in real systems: the force exerted by the actuator during container movement or the force measured for load monitoring.
- A load cell model to measure the force exerted by the actuator during container movement. Investigate whether real systems use this sensor.
- A semaphore model that indicates whether the measured actuator force during container movement exceeds the specified limit.
- A position sensor model to measure the crane's displacement along its rail.
- A model for reeling in or paying out the rope under an applied force.
  - In test benches for container movement, the rope is neither reeled in nor paid out.
- A load cell model to measure the load force. Investigate whether real systems use this sensor.
- A semaphore model that indicates whether the load force measured by the load cell exceeds the specified limit.
- A two-wheel assembly model that can be connected to a crane foot.
  - A crane model fitted with two of these assemblies can move.
  - In test benches for container movement, the crane feet are fixed to the floor.
- Two semaphore models: one to indicate that the container has reached its target, and one to indicate that it is not oscillating.
- The rope should be modeled as a series of damped springs.
