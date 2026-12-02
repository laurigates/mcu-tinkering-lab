"""Surface textures for the head camera's render (ADR-041 section 3).

Every function here is element-wise over numpy arrays: no matrix product, no
reduction, no trigonometry, so :meth:`robocar_sim.plant.Plant.render` stays
bit-identical across machines and the trace viewer can bake the same texels
the plant renders (``robocar_sim.trace_view``).

Patterns are anchored to the surface, not to the camera: the floor to the
arena's origin, a wall to its ``from`` end and the floor line. The noise comes
from an integer hash of the cell a point falls in, so a texture needs no
generator and draws no random number.
"""

from __future__ import annotations

import numpy as np

from .arena import Rgb, Surfaces

# Grain: one value per square cell of this side (cm), on every channel alike.
GRAIN_CM = 0.5
# Floor joints: plank seams and tile grout (cm).
JOINT_CM = 0.6
# Brick: a 24 x 7.5 cm module, a 23 x 6.5 cm brick and a 1 cm mortar joint,
# each course shifted by half a brick.
BRICK_CM = 24.0
COURSE_CM = 7.5
MORTAR_CM = 1.0
MORTAR_RGB: Rgb = (196, 190, 180)

# Salts keep the hashes of one surface apart from another's.
SALT_FLOOR_GRAIN = 1
SALT_PLANK_ROW = 2
SALT_PLANK_TONE = 3
SALT_TILE_TONE = 4
SALT_FACE = 100

_M32 = np.uint64(0xFFFFFFFF)


def _mix(h: np.ndarray, key: np.ndarray) -> np.ndarray:
    """One step of an FNV-style combine, kept to 32 bits."""
    k = np.asarray(key).astype(np.int64).astype(np.uint64) & _M32
    return ((h ^ k) * np.uint64(0x01000193)) & _M32


def unit_hash(*keys: np.ndarray | int) -> np.ndarray:
    """A value in [0, 1] for each element of the integer-valued ``keys``.

    The keys broadcast together. The same keys give the same value on every
    machine: the arithmetic is unsigned 32-bit, finished with MurmurHash3's
    fmix32.
    """
    arrays = [np.asarray(k, dtype=np.float64) for k in keys]
    shape = np.broadcast_shapes(*(a.shape for a in arrays))
    h = np.full(shape, 0x811C9DC5, dtype=np.uint64)
    for a in arrays:
        h = _mix(h, np.broadcast_to(a, shape))
    h ^= h >> np.uint64(16)
    h = (h * np.uint64(0x85EBCA6B)) & _M32
    h ^= h >> np.uint64(13)
    h = (h * np.uint64(0xC2B2AE35)) & _M32
    h ^= h >> np.uint64(16)
    return h.astype(np.float64) / 4294967295.0


def _grain(amount: int, salt: int, *coords: np.ndarray) -> np.ndarray:
    cells = [np.floor(c / GRAIN_CM) for c in coords]
    return (unit_hash(salt, *cells) - 0.5) * float(amount)


def _rgb(base: Rgb) -> np.ndarray:
    return np.array(base, dtype=np.float64)


def floor_colour(
    surfaces: Surfaces, base: Rgb, x: np.ndarray, y: np.ndarray
) -> np.ndarray:
    """The floor's colour at arena points ``x``, ``y`` (cm): shape ``x.shape + (3,)``.

    ``checker`` alternates ``tile_cm`` squares at plus and minus half of
    ``tile_contrast``. ``planks`` runs boards ``tile_cm`` wide and
    ``plank_cm`` long along x, each row shifted by its own offset and each
    board toned within ``tile_contrast``, with dark seams. ``tiles`` lays
    ``tile_cm`` squares, each toned within ``tile_contrast``, with light
    grout. ``grain`` adds noise per half-centimetre cell of that range.
    """
    s = surfaces
    floor = _rgb(base)
    pattern = s.floor_pattern
    tile = s.tile_cm
    half = s.tile_contrast / 2.0
    if pattern == "checker":
        odd = np.mod(np.floor(x / tile) + np.floor(y / tile), 2.0) != 0.0
        colour = np.where(odd[..., np.newaxis], floor + half, floor - half)
    elif pattern == "planks":
        row = np.floor(y / tile)
        along = x + unit_hash(SALT_PLANK_ROW, row) * s.plank_cm
        board = np.floor(along / s.plank_cm)
        tone = (unit_hash(SALT_PLANK_TONE, row, board) - 0.5) * float(s.tile_contrast)
        seam = (y - row * tile < JOINT_CM) | (along - board * s.plank_cm < JOINT_CM)
        level = np.where(seam, -float(s.tile_contrast), tone)
        colour = floor + level[..., np.newaxis]
    elif pattern == "tiles":
        col, row = np.floor(x / tile), np.floor(y / tile)
        tone = (unit_hash(SALT_TILE_TONE, col, row) - 0.5) * float(s.tile_contrast)
        grout = (x - col * tile < JOINT_CM) | (y - row * tile < JOINT_CM)
        level = np.where(grout, float(s.tile_contrast), tone)
        colour = floor + level[..., np.newaxis]
    else:  # parse_arena refuses any other name
        raise ValueError(f"unknown floor pattern {pattern!r}")
    if s.floor_grain:
        colour = colour + _grain(s.floor_grain, SALT_FLOOR_GRAIN, x, y)[..., np.newaxis]
    return colour


def face_colour(
    base: Rgb,
    pattern: str,
    contrast: int,
    grain: int,
    salt: int,
    s_cm: np.ndarray,
    z_cm: np.ndarray,
) -> np.ndarray:
    """A wall or box face's colour at ``s_cm`` along it and ``z_cm`` above the floor.

    ``plain`` is the colour itself. ``brick`` lays staggered courses of
    bricks toned within ``contrast`` in ``MORTAR_RGB`` joints. ``grain``
    adds noise per half-centimetre cell of that range. ``salt`` keeps one face's
    tones and grain apart from another's.
    """
    colour = np.broadcast_to(_rgb(base), (*np.shape(s_cm), 3))
    if pattern == "brick":
        course = np.floor(z_cm / COURSE_CM)
        along = s_cm + np.mod(course, 2.0) * (BRICK_CM / 2.0)
        brick = np.floor(along / BRICK_CM)
        tone = (unit_hash(SALT_FACE + 1, salt, course, brick) - 0.5) * float(contrast)
        mortar = (z_cm - course * COURSE_CM < MORTAR_CM) | (
            along - brick * BRICK_CM < MORTAR_CM
        )
        colour = np.where(
            mortar[..., np.newaxis], _rgb(MORTAR_RGB), colour + tone[..., np.newaxis]
        )
    elif pattern != "plain":  # parse_arena refuses any other name
        raise ValueError(f"unknown face pattern {pattern!r}")
    if grain:
        colour = colour + _grain(grain, SALT_FACE + salt, s_cm, z_cm)[..., np.newaxis]
    return colour


def solid_colour(base: Rgb, grain: int, salt: int, *coords: np.ndarray) -> np.ndarray:
    """A plain surface with grain over the cells of ``coords`` (a cylinder's x, y, z)."""
    colour = np.broadcast_to(_rgb(base), (*np.shape(coords[0]), 3))
    if grain:
        colour = colour + _grain(grain, SALT_FACE + salt, *coords)[..., np.newaxis]
    return colour
