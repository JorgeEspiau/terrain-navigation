"""Interpolate the same surface triangles used by the Gazebo mesh."""

import math


def surface_height(z, row, col):
    """Return altitude at fractional vertex indices, or NaN outside the mesh."""
    rows, cols = z.shape
    if not (0 <= row <= rows - 1 and 0 <= col <= cols - 1):
        return math.nan
    i, j = min(int(row), rows - 2), min(int(col), cols - 2)
    a, b = row - i, col - j
    nw, ne = z[i, j:j + 2]
    sw, se = z[i + 1, j:j + 2]
    # The OBJ splits each cell along its north-east to south-west diagonal.
    if a + b <= 1:
        return float(nw + a * (sw - nw) + b * (ne - nw))
    return float(se + (1 - a) * (ne - se) + (1 - b) * (sw - se))
