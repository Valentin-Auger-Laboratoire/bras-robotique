# Three-axis robot arm

**Try the tool:** https://valentin-auger-laboratoire.github.io/portfolio/outils/bras-robotique/

## What the tool does
Simulation of a planar robot arm with three joints (shoulder, elbow, wrist), seen from the side. It is written in plain HTML / CSS / JavaScript, with no library.

**Driving the arm**
- **Joint by joint** (forward kinematics): one slider per motor.
- **By tool position** (inverse kinematics): click or drag in the area, and the arm computes its angles.
  - **Exact formula**: the wrist is placed first, then the shoulder-elbow-wrist triangle is solved with the law of cosines. Both solutions, elbow up and elbow down, are drawn.
  - **Numerical method**: damped least squares (Levenberg-Marquardt) on the Jacobian, respecting the joint limits, with a convergence curve.
- Workspace, joint limits, out-of-reach targets flagged.
- **Manipulability** w = √det(J·Jᵀ) and its ellipse at the end of the arm. Warning near singularities (arm stretched out or folded).

**Trajectories**
- **Joint** mode: each motor reaches its final angle, synchronised on the slowest one, and the tool follows a curve.
- **Cartesian** mode: the tool follows a straight line, and the angles are recomputed at every instant.
- **Trapezoidal** velocity profile (or triangular for short moves), with adjustable speed and acceleration.
- Paths: pick and place, straight line, circle, square, zigzag suture.
- Plots of the motor angles and speeds. Impossible paths (out of reach, joint limits) are refused.

**Torques and accuracy**
- Static torque at each motor, from the masses of the links, the motors and the payload.
- Worst case (arm stretched horizontally) and torque to plan for with a safety factor.
- Shoulder torque as a function of its angle.
- **Accuracy at the end of the arm** from the encoder resolution (n bits), to first order: |J|·Δq.

## Files
| File | Purpose |
|---|---|
| `robot.js` | Engine: forward and inverse kinematics, Jacobian, manipulability, workspace, trapezoidal profile, planning, torques (testable with Node) |
| `index.html` | Interface and animation, French / English |
| `tests/test.js` | Engine tests |

## Running the tests
```bash
node tests/test.js
```
About 32,000 checks:
- forward kinematics on hand-computed cases;
- **exact inverse kinematics on 5,000 random poses**, recovered to within 10⁻¹², the starting pose always being one of the two solutions;
- Jacobian compared with finite differences;
- zero manipulability at singularities and maximum with the elbow at 90°;
- numerical method: over 95 % convergence from a nearby start, failure reported for an unreachable target;
- trapezoidal profile (duration, symmetry, speed never exceeded);
- straight Cartesian trajectory, deviation of the joint trajectory;
- torques compared with hand calculation.

## Limitations
- **Planar** three-axis arm: no base rotation and no 3D kinematics.
- **Static** torques: forces due to acceleration (dynamics) are not computed.
- The numerical method is **local**: starting from a distant position, it can stop on a joint limit or a local minimum (about 60 % success from an arbitrary position). This is why the arm starts from its current position.
- No collision detection of the arm with itself or with the table.

## Running locally
Open `index.html` in a browser.

---

← [Portfolio](https://valentin-auger-laboratoire.github.io/portfolio/#projets)
