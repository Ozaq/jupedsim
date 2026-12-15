A wall that lies exactly on a multiple of 4 m (a line of the segment grid) loses one grid cell if it is long enough. `no_geometry_between()` and `agents_in_range()` then see through 4 m of it.

| Standard library | Gaps from a wall length of |
|---|---|
| GNU (Linux) | 60 m |
| MSVC (Windows) | 124 m |
| libc++ (macOS) | 508 m |

**Cause:** for such a wall, `cells_from_line_segment()` computes 0/0 and adds a point with a NaN coordinate to the intersections. `std::sort` may move it between two of them, and the cell between these two is never added.

**Effects**
- Agents see each other through an obstacle if both of its faces are on grid lines, so it is at least 4 m thick.
- A way that ends inside a wall counts as free. One face on a grid line is enough for that. The warp driver checks its detour steps this way: in a constructed case (520 m wall, `dt` 0.1, 6 m/s), `iterate()` fails with "path hit a wall".
- `walls_in_range()` and the movement itself do not use these cells and are not affected.

**Fix:** skip the grid lines parallel to the segment, so there is no division by zero.

**Tests:** the new test covers a vertical and a horizontal wall of 600 m and fails without the fix. On macOS, all 415 C++ tests and the 1407 regular Python tests pass, and the cases above are gone. This branch was not built on Linux or Windows before opening the PR.

The calculation is also in v1.4.3. I have not checked whether it has an effect there.

🤖 Generated with [Claude Code](https://claude.com/claude-code)
