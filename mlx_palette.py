"""Colormaps for the thermal viewer.

Everything is a matplotlib colormap so the colorbar comes for free. The only
custom entry is ``ironbow``, the black-purple-red-orange-white ramp that
commercial thermal cameras use — matplotlib's ``inferno`` is close but starts too
blue and washes out the top end.

Every map returned by :func:`get_cmap` has ``set_bad`` pointed at a flat dark
grey so masked (sentinel) pixels read as "no data" rather than as cold.
"""

from __future__ import annotations

import matplotlib
from matplotlib.colors import LinearSegmentedColormap

BAD_COLOR = "#202020"

_IRONBOW_STOPS = [
    (0.00, "#000000"),
    (0.15, "#1b0a4a"),
    (0.30, "#4b0a6e"),
    (0.45, "#8c1163"),
    (0.60, "#c73a34"),
    (0.75, "#ee7b06"),
    (0.90, "#fbd914"),
    (1.00, "#ffffff"),
]

_ARCTIC_STOPS = [
    (0.00, "#000814"),
    (0.25, "#003566"),
    (0.50, "#0077b6"),
    (0.70, "#48cae4"),
    (0.85, "#ade8f4"),
    (1.00, "#ffffff"),
]

_CUSTOM = {
    "ironbow": _IRONBOW_STOPS,
    "arctic": _ARCTIC_STOPS,
}

# order matters: this is the order of the viewer's dropdown
COLORMAP_NAMES = [
    "ironbow",
    "inferno",
    "magma",
    "plasma",
    "viridis",
    "turbo",
    "hot",
    "jet",
    "coolwarm",
    "arctic",
    "gray",
]

_cache: dict[str, matplotlib.colors.Colormap] = {}


def get_cmap(name: str) -> matplotlib.colors.Colormap:
    """Return a colormap with the masked-pixel colour set, cached by name."""
    if name in _cache:
        return _cache[name]

    if name in _CUSTOM:
        cmap = LinearSegmentedColormap.from_list(name, _CUSTOM[name], N=256)
    else:
        try:
            cmap = matplotlib.colormaps[name].copy()
        except KeyError:
            cmap = matplotlib.colormaps["inferno"].copy()

    cmap.set_bad(BAD_COLOR)
    _cache[name] = cmap
    return cmap
