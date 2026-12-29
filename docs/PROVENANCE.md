# Provenance and independent implementation review

This experimental branch is based on `avigail-alignment-fix` at commit
`0cda2d30733de09f5671dda86162249f012c286e`. It does not modify that earlier branch.

## Historical dependency

The prior v2 detector explicitly acknowledged the scanline and dash/rail geometry
of [Autonomous-RC](https://github.com/MevPlatzky/Autonomous-RC). A comparison
at the reviewed revisions found multiple substantial identical code blocks in the
two detector files, not merely shared API names. The original adapter also
loaded that project's simulator and track photographs. Exact origins and
permissions of all earlier code cannot be established from a text comparison.
The historical Git commits and attribution are intentionally retained.

## Changes on this branch

- The lane detector is replaced with a separate implementation using the project's
  earlier image-space prototype approach, connected components, a short forward
  perspective window, two-observed-rail fallback and bounded missing-observation handling.
- The external simulator adapter is replaced with a locally generated stadium-board
  environment; no third-party track images or external simulator packages are needed.
- The inherited motor response curve is replaced with a simple hypothetical linear
  model. This is not a calibrated physical speed curve.
- Prior external-simulator results and prior physical-race results are no longer
  counted as acceptance evidence for this replacement detector.
- The existing project protocol, PID framework, recorders and safety mechanisms
  are retained; the starter communication repository remains credited in README.

This is an AI-assisted replacement developed after reviewing past implementations,
not a certified clean-room reimplementation or a legal determination of ownership.
The assignment's collaboration/attribution rules and permissions must be checked
with the instructor if uncertain.

## Known limitation

The previous detector reported tracking from one visible outer rail in a hairpin.
The replacement does not invent a verified center from one rail. It enters
bounded HOLDING and ultimately LOST; the regression test was explicitly changed
to require that behavior. This can reduce physical corner completion.
A real raw-video regression and new supervised physical run are required before
making claims about hardware performance.
