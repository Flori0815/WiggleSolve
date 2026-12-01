# Third-party notices

## SolidCraft

Parts of `crates/wigglesolve/src/reference/least_squares.rs` and its
TypeScript counterpart `core-js/src/solver/tree/leastSquares.ts` (bounded
Levenberg–Marquardt: `jacobian`, `least_squares`, `bounded_step`) are
adapted from `crates/doc/src/joints.rs` of SolidCraft,
https://github.com/tangency-labs/solidcraft, commit
`3076c9e04f8b317e12c4100e7cc1867662670a10`. The spanning-tree placement and
loop grouping in `reference/tree.rs` / `TreeSolver.ts` follow the same file's design. SolidCraft's
code is dual-licensed MIT OR Apache-2.0; it is used here under the MIT
License. No SolidCraft brand material is used.

```
MIT License

Copyright (c) 2026 SolidCraft contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
