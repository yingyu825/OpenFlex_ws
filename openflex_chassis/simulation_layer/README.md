# Simulation Adapter Layer

This repository currently keeps only a simulation adapter layer directory. The older Gazebo package remains in a separate workspace:

```text
/home/openarmx/MID_360_nav/4D_4W_gazebo/src/swerve_gazebo
```

That package can be used as a reference for simulation assets and launch flows, but the drive wheels and drive algorithm have been replaced in the current chassis project. Current real-robot model, controller parameters, and drive constraints are authoritative.

## External Simulation Package

- `launch`: Gazebo room, mapping, navigation, and tuning launch files.
- `config`: Gazebo controller and LIO simulation configuration.
- `models`, `worlds`, `xacro`: simulation models, worlds, and Gazebo control description.
- `scripts`: TF waiting, clock waiting, SDF export, and controller-check helpers.

If simulation is moved back into this repository, new simulation packages should live in this layer and follow the current project algorithms.

