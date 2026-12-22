# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Small helpers for closed loops of (x, y) points. numpy only: the car's node uses them too."""

import numpy as np


def roll(p, k):
    """The points k further along."""
    return np.roll(p, -k, axis=0)


def curvature(p):
    """Signed curvature (1/m, + = left) of the closed loop at each point."""
    a, b = p - roll(p, -1), roll(p, 1) - p
    turn = np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1))
    return 2.0 * turn / (np.hypot(*a.T) + np.hypot(*b.T))


def normals(p):
    """Unit left normals of the direction of travel."""
    t = roll(p, 1) - roll(p, -1)
    t = t / np.hypot(*t.T)[:, None]
    return np.column_stack([-t[:, 1], t[:, 0]])
