# Changelog

## Unreleased

- Corrected the Y component of the CCD cross product used to choose rotation direction.
- Made the solver benchmark use identical target sets for both methods.
- Measured joint-limit violations for both solvers instead of printing an assumed CCD value.
- Added failing checks for non-finite output, incorrect residuals, limit violations,
  unreachable-target convergence, and a DLS solve rate below 95% on the fixed sample.
- Updated the comparison results and removed an unsupported 100% convergence claim.
- Added the live demo link to the README and a "Run the checks" section describing the CI workflow.

These results describe the bundled synthetic arm and benchmark, not physical robot validation.
