# Electric Fields Simulation in Rust using kiss3d

A basic simulation that shows fields line (only from positive to negative) and potentials. Uses Euler's method for integration to identify where to draw the field arrows.
The field itself is calculated using the negative gradient of the potential. The potential at a point is calculated as the sum of potentials based on k*q1/r. This is all just using the Coulomb equation and similar equations.

<img width="780" height="511" alt="image" src="https://github.com/user-attachments/assets/3b46e145-1044-4075-91ad-c3ddf510e7a0" />
<img width="691" height="386" alt="image" src="https://github.com/user-attachments/assets/ce5505ac-3636-45b9-a9b0-0ab54dff53d3" />
