# BIOBUZZ Auto Studio

A 3D simulator for FTC autonomous routines built with Pedro Pathing. Open an auto's Java files or a Pedro Visualizer path and see how long it takes, where it drives and what it hits.

![BIOBUZZ Auto Studio](docs/screenshot.png)

## Run it

You need [Node.js](https://nodejs.org).

```
npm install
npm run build
npx vite preview --port 4180
```

Then open http://localhost:4180. On Windows you can double-click the .bat file instead.

## Notes

Double-click `Start BIOBUZZ Studio.bat`. It opens http://localhost:4180 and runs only on this computer.

- `src/core`: simulation with no graphics (Pedro 3.0.1 Foresight port, drivetrain, sensors, collisions, importers, calibration)
- `src/worker.ts`: runs the simulation in the background
- `src/ui`: 3D view and panels
- `public/field`: field cut from the official CAD by `scripts/extract_field.py` and `scripts/build-glb.mjs`
- `npm test`: checks for the core. `node e2e/smoke.mjs <url>`: drives the built app in Chrome.
- After changing code, run `npm run build`.

Coordinates: Pedro inches, (0,0) to (144,144), center (72,72), x right, y away from the audience, 0 degrees along +x, counter-clockwise. The real walls are at 1.415 and 142.585.

Not simulated: pollen and nectar physics, a tipping HIVE, other robots, shooter and intake.
