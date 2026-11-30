# Nano-Labyrinth simulator v0.2 — continuous differential drive

This version preserves the v0.1 chessboard simulator in `baseline_v01.py` and adds continuous differential-drive movement, a first-order wheel speed model, geometric range sensors and full rectangular footprint collision checking. The unknown 8x8 maze and search/return/speed-run sequence are retained.

## Run

Python 3.9+ with Tkinter is sufficient, no pip dependencies. Extract the ZIP, open the extracted folder in VS Code, then run:

```bash
python3 simulator.py
```

On Windows use `python simulator.py` if appropriate. On Linux, install your distribution's Tkinter package (e.g. `sudo apt install python3-tk`) if missing. On macOS use a Python distribution with Tk support.

## Controls

- Seed: choose an integer to reproduce a maze, then Reset.
- Run / pause: autonomous search, return and speed run.
- Step 0.1 s: advance ten physics updates.
- Reveal: display hidden walls (does not change planner information).
- Points: toggle the projected range points.
- Animation multiplier: speed up playback, not the robot's physical speed.
- Manual sandbox: resets the robot, reveals the maze, and lets you set left and right wheel speed (m/s). Press Run or Step to drive. Brake sets both targets to zero, the simulated motors decelerate. Reset before returning to autonomous navigation.
- A collision ends the run. The simulated time budget is six minutes, reserving one minute for calibration.

## Files

- `simulator.py`: world geometry, navigation, feedback motion primitives, simulation loop, GUI and tests.
- `physics.py`: wheel response, exact constant-twist pose integration, rectangular collision checking, raycasting and sensor mounting geometry.
- `config.py`: provisional dimensions, wheel speed, timestep and motor response parameters. Units are metres, seconds and radians.
- `baseline_v01.py`: unchanged previous simulator, also supplies maze generation and grid utilities.
- `test_results.txt`: headless test output for this release.

## Model and algorithms

Coordinates: x increases east, y increases south, and positive headings rotate clockwise. Wheel commands are signed tangential speeds. With this screen-coordinate convention, yaw rate is (left - right)/track: a faster left wheel turns the robot clockwise (right).

The robot rotates to a target heading, then drives towards the adjacent cell centre using proportional longitudinal, heading and lateral feedback. It observes the walls at the end of each movement, not while turning. Three range sensors are modelled as geometric rays from the body. The planner uses only its observed wall map, a discrete cell index and ideal pose-based movement feedback. Frontier search stops on detecting a goal cell; the return and speed run use heading-weighted Dijkstra over confirmed open passages. Costs are approximate, speed-run movements still stop at every cell. The visible score includes an assumed 60 seconds of calibration.

## Tests

```bash
cd python_sims
python3 simulator.py --test --count 50
python3 baseline_v01.py --test
```


