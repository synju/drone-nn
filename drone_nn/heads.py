"""The droid heads a drone can wear in the preview, from the asset library. Only for show: they
weigh nothing, nothing bumps into them, and the drones being trained have none.

heads/NAME.glb is the full one, heads/far/NAME.glb a simple one for a drone among many.
"""

from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np

from .rooms import LIBRARY

HEADS = Path(LIBRARY) / "heads"
SEAT = 0.0170                       # m above the drone's middle: its top board
TYPES = {5123: "<u2", 5125: "<u4", 5126: "<f4"}
WIDE = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def names():
    return sorted(path.stem for path in (HEADS / "far").glob("*.glb") if (HEADS / path.name).exists())


def read(name, simple=False):
    """(solid, glass, pictures): corners as (n, 8), place, normal and where on its pictures, in
    the drone's own frame; the pictures as files: what glows, its colours, and its gloss and metal."""
    whole, solid, glass = HEADS / f"{name}.glb", [], []
    about, data = _open(HEADS / "far" / f"{name}.glb" if simple else whole)
    for part in (part for mesh in about["meshes"] for part in mesh["primitives"]):
        own = part["attributes"]
        place, normal = (_take(about, data, own[key]) for key in ("POSITION", "NORMAL"))
        skin = _take(about, data, own["TEXCOORD_0"]) if "TEXCOORD_0" in own else np.zeros((len(place), 2), np.float32)
        place, normal = (v[:, (0, 2, 1)] * (1, -1, 1) for v in (place, normal))     # there y is up
        corners = np.concatenate((place + (0, 0, SEAT), normal, skin), axis=1).astype(np.float32)
        clear = about["materials"][part["material"]].get("alphaMode") == "BLEND"
        (glass if clear else solid).append(corners[_take(about, data, part["indices"]).ravel()])
    if simple:
        about, data = _open(whole)
    look = next(m for m in about["materials"] if m.get("alphaMode") != "BLEND")
    pictures = [_piece(about, data, about["images"][about["textures"][one["index"]]["source"]]["bufferView"])
                for one in (look["emissiveTexture"], look["pbrMetallicRoughness"]["baseColorTexture"],
                            look["pbrMetallicRoughness"]["metallicRoughnessTexture"])]
    return np.concatenate(solid), np.concatenate(glass) if glass else np.zeros((0, 8), np.float32), pictures


def _open(path):
    raw = path.read_bytes()
    size = struct.unpack_from("<I", raw, 12)[0]
    return json.loads(raw[20:20 + size]), raw[28 + size:]


def _piece(about, data, number):
    view = about["bufferViews"][number]
    start = view.get("byteOffset", 0)
    return data[start:start + view["byteLength"]]


def _take(about, data, number):
    one = about["accessors"][number]
    start, many = one.get("byteOffset", 0), one["count"] * WIDE[one["type"]]
    return np.frombuffer(_piece(about, data, one["bufferView"]), TYPES[one["componentType"]], many, start).reshape(one["count"], -1)
