# physics-lab
A modular 2D physics engine built in modern C++, featuring particle‑based fluids, rigid‑body dynamics, and a flexible architecture designed for future GPU acceleration.

## Current Capabilities
* Cross‑platform build system using **CMake**
* Automated **Linux + Windows CI** using GitHub Actions
* Integrated **SDL3** rendering layer within clean, modular architecture
* Vendored **Eigen** library for linear algebra foundations
* Data‑driven initialization through a **JSON** scene input file defining particle properties and initial state
  * Includes support for compact particle generation using `xrange` syntax
* Basic particle simulation with screen‑edge collision response using per-particle restitution and friction values
* **Impulse‑based particle–particle collision detection and resolution**, including positional correction and stability safeguards
* Rigid‑body system, including:
  * `RigidBody` superclass and `RigidCircle` subclass
  * CPU rigid‑body integrator, accounting for translational and angular motion
  * Mixed particle–rigid collision detection and impulse resolution (normal impulses, Coulomb friction, and penetration correction)

## Future Features
* GPU acceleration of physics calculations using custom CUDA kernels
* Additional rigid‑body shapes and constraints
* Continuous delivery of build artifacts (Linux + Windows)

## Current Demo

https://github.com/user-attachments/assets/990b4de3-d359-424b-ae91-f78be5cef720
