# Read this with warehouse_eval.md

The tables in `warehouse_eval.md` come from the FINAL code (after the fixes below): `full` = 0.3 ± 0.6 contact episodes / 0.1 s per run,
`nosafety` = 5.0 ± 1.7 / 7.8 s.

The prose under "Interpretation" and "Residual contacts" in that file was written against the PREVIOUS run (1.3 episodes / 1.4 s, 18 episodes in 9 runs).
Those traces identified three causes; fixes applied afterwards:
1. Forklift rotating in place into a waiting robot -> `src/warehouse/fleet/agent.js`: an agent no longer rotates (move or `face`) while the robot is inside its swept circle.
2. Planner margin (0.5 m) smaller than the robot radius (0.55 m) -> warehouse layout sets `meta.inflations = [0.6, 0.5, 0.4]`, passed through `src/mapping/Mapper.js`.
3. Static-classed forklift that starts moving as the robot passes -> NOT fixed (Safety.js still skips `static` tracks outside the 0.25 m stop zone); the remaining rare contacts (1 episode in 9 runs, strategy `large`) are of this type.
