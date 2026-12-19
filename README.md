# yaphe-engine

A 2D and 3D rigid-body physics engine written in OmogiScript (`.oms`), first customer: cerqts.
SI units (metres, kilograms, seconds, radians). Everything is returned by value; bodies and wheels
are referred to by generation-checked `Handle`s, never pointers. **Status: v0.0.1 draft, not yet compiled.**

## Layout

```
src/
  mod.oms            facade (one module alias per area)
  core/Handle.oms    index + generation handles
  math/              Math (Real = f32), Vec (Vec2/3/4, Mat4), Rot2, Transform2D, Mat2, Quat, Mat3
  world2d/           World2D: bodies, circle/box collision, solver, wheels, raycast
  world3d/           World3D: bodies, sphere/box vs plane, sphere-sphere, solver
  robotics/          Robot2D: differential drive, distance sensor (encoders: World2D.wheelAngle)
examples/            car2d.oms, fall3d.oms (smoke runs, `os examples/car2d.oms` from the repo root)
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

Body +x is forward; left wheel is +y. Wheels model sideways grip and drive force at the contact
point, which is what makes a top-down car turn and skid believably. Encoders: `wheelAngle`, `wheelSpeed`.

## Limits of this draft (deliberate)

- Fixed capacities: 256 bodies, 1024 contacts, 64 wheels, 16 planes (consts at the top of each world).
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

v0.0.2 encoders, servo joint, sleeping | v0.0.3 3D boxes and manifolds | v0.0.4 3D joints and wheels |
v0.1.0 solver and speed pass (islands, colouring, SoA, grid broad phase).
