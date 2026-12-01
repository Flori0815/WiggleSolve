# Solver comparison

WiggleSolve solves a mechanism with its **solving sequence**: loops of
`align_node` (CCD) and `close_loops` (Levenberg–Marquardt) steps, in the order
the definition gives. To check those results, the core ships an independent
**reference solver** (`core-js/src/solver/tree/`) that uses none of the
sequence — only the geometry, the joints and what has to meet — and the web
app can run it next to every solve.

## Reference solver

The algorithm follows the assembly joint solver of
[SolidCraft](https://github.com/tangency-labs/solidcraft)
(`crates/doc/src/joints.rs`, MIT OR Apache-2.0; see
[third-party-notices.md](third-party-notices.md)):

1. **Joint graph.** Every joint use of the definition (actuator, actuator
   output, solver step) is one degree of freedom acting about its pivot frame
   on a set of bodies. Uses moving the same bodies form one joint; each joint
   hangs below the joint whose body set is the smallest strict superset of its
   own. This yields a spanning tree out from the fixed bodies.
2. **Placement.** Bodies are placed along the tree for given values (forward
   kinematics in double precision; WiggleSolve's matrices are single
   precision).
3. **Closures.** The node pairs of the definition's loop conditions must meet.
   Closures that share no free value form separate groups (SolidCraft's
   *loop groups*); each group is solved by **bounded Levenberg–Marquardt** over
   all its free values at once — Jacobian by central differences, Marquardt
   scaling λ·(1 + JᵀJₚₚ), λ ÷ 3 on success and × 4 on failure, values held at
   their joint limits and released again, stop after three stalled steps.
   This part is a direct port (`leastSquares.ts`).
4. **Continuation.** Large drive moves are followed in steps of ≤ 5 % of the
   travel, warm-started from the previous solution, like WiggleSolve.
5. **Uniqueness.** At the solution the rank of each group's closure Jacobian
   gives its remaining *mobility* (free values − rank). Above 0, several poses
   satisfy the closures.
6. **Amplification.** For uniquely determined groups, the largest row sum of
   |J_nodes (JᵀJ)⁻¹ Jᵀ| (J: closure Jacobian) says how far a closure gap moves
   any node. Two correct solutions whose gaps are within a tolerance t differ
   by at most about 2 · t · amplification.

What is not ported: SolidCraft's document model (occurrences, snaps to faces
and edges, joint kinds such as cylindrical or planar, motion links, cams,
degree-of-freedom analysis of open chains). The port reads WiggleSolve
definitions instead.

## Comparison

`SolverComparator` (`compare.ts`) is created from a mechanism, takes the
current joint and actuator values as its start, and after every solve
compares the position of every node in both solutions:

| Verdict | Meaning |
|---|---|
| agree | both closed all loops, the pose is unique, and they are no further apart than the loop tolerance allows: 2 · tolerance · amplification, at least 0.1 mm (single-precision rounding) |
| differ | both closed, the pose is unique, but they are further apart — a solver problem |
| not unique | both closed, but the loops keep mobility (e.g. a redundant arm reaching a point): both poses are valid |
| convergence | only one solver closed the loops |
| both failed | neither did (e.g. a target out of reach) |

Results on the bundled demos: the dropped-hinge flap and the widebody wing
agree to a few micrometres (wing: < 0.1 mm, the single-precision limit);
target-reaching demos agree within what their 1 cm loop tolerance allows
(e.g. periscope: 2.1 cm apart, 7.8 cm allowed at amplification 3.9) or are
flagged not unique; every demo gets the same converged / not converged
verdict from both solvers, and none is flagged `differ`.

## In the web app

In Simulate mode, the *Solver* control selects **WiggleSolve**, **Reference**
(the viewport shows the reference solver's pose) or **Both** (WiggleSolve
solid, the reference pose overlaid in cyan: meshes as wireframes, other
bodies as rods, nodes as dots and a line from each node to its reference
position, plus the comparison table: both results, verdict, maximum / RMS /
allowed deviation and the worst bodies). The reference solver is built from
the reference pose when the simulation starts, so it never starts from
WiggleSolve's solution. It costs a second solve per change (a few to a few
hundred milliseconds for the wing).
