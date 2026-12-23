# yaphe-engine

**A 2D and 3D rigid-body physics engine written in [Omogiscript](https://github.com/omogiscript/omogiscript), built for robots first.** It is designed around the things a robot simulation needs: wheels with real sideways grip, powered joints with motors and servos, wheel encoders with timestamped pulses, and a raycast range sensor, all in one small, dependency-free package.

- **Robots are first-class.** Differential drive, a top-down tyre model (grip and drive force at the contact point, so cars turn and skid believably), revolute joints with motor and servo control, encoders that report when inside a step each pulse happened, and a distance sensor. `RobotSim2D` wraps a whole robot in one object that a circuit simulator can drive each millisecond.
- **2D and 3D from one foundation.** Shared handles, math and API shape. The 2D world has box and circle collision with friction; the 3D world has quaternion bodies and a full inertia tensor, with sphere-sphere, sphere-plane and box-plane contacts so far (box-box, joints and wheels are next).
- **Safe by design.** Bodies, wheels and joints are generation-checked handles, so a stale reference is detected instead of crashing. Values are passed by value, SI units throughout (metres, kilograms, seconds, radians), and the step is a fixed timestep.
- **One source, native and WebAssembly.** The aim is the same code compiled through LLVM for native targets and for the browser. Precision is chosen in one place (`type Real = f32`).
- **Built to get fast.** The roadmap is about speed: structure-of-arrays storage, a grid or tree broad phase, islands and sleeping, warm starting, SIMD-friendly loops. Today's code is a clear baseline with fixed capacities and no benchmarks yet, so no speed claims are made.
- **Status.** v0.0.x: the 2D world, joints, encoders, `RobotSim2D` and the 3D foundation compile and the three examples run. Physics constants are untuned and the wasm build is untested.
- **Used for real.** It is the physics behind the robot work in [cerqts](https://github.com/omogiscript/cerqts), where an Arduino sketch will drive simulated motors.

## Layout

```
src/
  mod.oms            facade (one module alias per area)
  core/Handle.oms    index + generation handles
  math/              Math (Real = f32), Vec (Vec2/3/4, Mat4), Rot2, Transform2D, Mat2, Quat, Mat3
  world2d/           World2D: bodies, circle/box collision, solver, wheels, raycast
  world3d/           World3D: bodies, sphere/box vs plane, sphere-sphere, solver
  robotics/          Robot2D: differential drive, distance sensor, encoders; RobotSim2D: all of it in one object
examples/            car2d.oms, fall3d.oms, servo2d.oms (smoke runs, `os examples/car2d.oms` from the repo root)
```

`Math.oms` and `Vec.oms` are vendored copies of the standard-library drafts (Vec's import points at the
local `Math.oms`). Delete them when the standard library has the same functions. Precision is chosen in
one place: `type Real = f32` in `math/Math.oms`.

## 2D quick start

```
let world: W.World2D* = W.createTopDownWorld2D();      // or createWorld2D() for gravity (0, -9.81)
world.createStaticBox(3.0, 0.0, 0.1, 2.0, 0.0);        // x, y, half-width, half-height, angle
let car = world.createBox(0.0, 0.0, 0.15, 0.075, 0.0, 30.0);   // ..., density kg/m^2
let drive = R.createDiffDrive2D(world, car, 0.0, 0.12, 0.03, 2.0, 1.5, 20.0);
R.setDiffDrive2D(world, drive, 1.0, 1.0);              // left, right in -1..1
world.step(0.004);                                     // fixed step
let pose = world.getTransform(car);
let range = R.senseDistance2D(world, car, 0.15, 0.0, 0.0, 5.0);
```

A range ray that starts inside a shape (a sensor touching a wall) reports distance 0.

Body +x is forward; left wheel is +y. Wheels model sideways grip and drive force at the contact
point, which is what makes a top-down car turn and skid believably. Encoders: `wheelAngle`, `wheelSpeed`.

## Joints and encoders (v0.0.2)

```
let j = world.createRevolute(baseHandle, armHandle, wx, wy);   // hinge at a world point
world.setJointServo(j, 1.0, 8.0, 3.0, 5.0);   // hold 1 rad: target, kp, max rad/s, max N*m
world.setJointMotor(j, 2.0, 5.0);             // or spin at 2 rad/s, max 5 N*m
world.jointAngle(j);                          // radians, b relative to a
let enc = R.createEncoder2D(drive.left, 20);  // 20 pulses per wheel turn
let pulses = R.pollEncoder2D(world, &enc);    // after each step; enc.edgeFraction = when in the step
```
Bodies joined by a hinge do not collide with each other. Use a static body as `a` to mount a part.

## RobotSim2D: the object a cerqts part drives (v0.0.3)

```
let sim = S.createRobotSim2D(0.15, 0.075, 0.12, 0.03, 2.0, 1.5, 20.0, 20, 0.004);
sim.addWall(3.0, 0.0, 0.1, 2.0, 0.0);
sim.setDrive(leftDuty, rightDuty);   // -1..1, from the PWM / direction pins
sim.advance(sliceSeconds);           // any elapsed time; whole 4 ms steps run inside, remainder carries over
// sim.edges[0 .. sim.edgeCount): { time (absolute sim seconds), wheel 0/1, dir +1/-1 }, then sim.clearEdges()
let d = sim.range(0.15, 0.0, 0.0, 2.0);   // ultrasonic or IR distance, metres
```

## Limits of this draft (deliberate)

- Fixed capacities: 256 bodies, 1024 contacts, 64 wheels, 64 joints, 16 planes (consts at the top of each world).
- One shape per body. Broad phase is a bounding-circle test over all pairs (O(n^2)).
- Contacts are rebuilt every step: no warm starting, no sleeping, no continuous collision.
- Body records are an array of structs behind handles; the plan's structure-of-arrays layout is a later
  speed pass (R3) and will not change the API.
- 3D: sphere-sphere, sphere-plane, box-plane only. No box-box, joints, or raycasts yet.
- `try`/`catch`, `Console` and OS modules are not used by the engine; examples use `Console`.

## Integrating with cerqts (adapter, not in this repo)

cerqts 1 ms slice, engine step 4 ms: call `world.step(0.004)` every 4th slice; turn H-bridge pin
voltages into `setDiffDrive2D` commands before it; convert cerqts millimetres to metres.
Encoders: a wheel's `wheelAngle` crosses a pulse threshold inside a step, so schedule the edge by its
computed time rather than at the step boundary.

## Roadmap

v0.0.2 encoders, servo joint (done); RobotSim2D (done); sleeping next | v0.0.3 3D boxes and manifolds | v0.0.4 3D joints and wheels |
v0.1.0 solver and speed pass (islands, colouring, SoA, grid broad phase).
