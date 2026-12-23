# Contributing

Bug reports, numerical checks, accessibility improvements and documentation fixes
are welcome. Open an issue or a pull request in this repository.

## Run locally

Use Node.js 22 or later and Python 3. No npm installation is needed.

```sh
npm test
python3 -m http.server 8000
```

Open http://localhost:8000. The demo needs internet access for Three.js. The
same files are published at https://precsion51.github.io/robot-arm-ik/, so you
can compare a change against the live demo.

## Before opening a pull request

- Explain the problem, expected behavior and your change.
- For solver bugs, include the target, initial joint angles and solver options.
- Run `npm test` and include any changed verification results.
- Keep units in metres and radians in `ik.js`.
- For UI changes, check mouse and touch controls and include a screenshot.

The deterministic benchmark tests both solvers on the same 2,000 targets. It
checks finite outputs, reported residuals and joint limits; additional checks
cover an unreachable target and positional singularity. It is not a hardware
safety assessment or proof that either solver always converges.

## Useful next contributions

- Independent checks of the numerical position Jacobian.
- Keyboard access to target positioning and controls.
- Tests with additional fixed seeds and alternative initial poses.
- Orientation-aware inverse kinematics, with explicit residual tests.

State any external sources or AI tools used when they help reviewers understand
the change. Contributors must be able to explain and verify the submitted work.
