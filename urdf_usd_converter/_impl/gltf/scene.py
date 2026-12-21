# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
"""
Scene and node hierarchy.

Only local transforms are stored. World-matrix baking belongs to conversion_gltf.py.
The instances of EXT_mesh_gpu_instancing are stored as one transform each. The converter places them as copies.
"""

from dataclasses import dataclass

import numpy as np

from .binary import BYTE, FLOAT, SHORT, read_accessor
from .errors import GltfError, warn_once

__all__ = ["Node", "Scene", "local_matrix", "parse_nodes", "parse_scenes"]

INSTANCING_EXTENSION = "EXT_mesh_gpu_instancing"

# The accessor type and the allowed componentTypes of each instancing attribute. An integer rotation must be normalized.
_INSTANCE_ATTRIBUTES = {
    "TRANSLATION": ("VEC3", (FLOAT,)),
    "ROTATION": ("VEC4", (FLOAT, BYTE, SHORT)),
    "SCALE": ("VEC3", (FLOAT,)),
}


@dataclass
class Node:
    """
    One node. An explicit `matrix` replaces TRS.

    `instances` holds the EXT_mesh_gpu_instancing transforms as (N, 4, 4) matrices, or None when the node is not instanced.
    """

    name: str | None
    children: list[int]
    mesh: int | None
    matrix: np.ndarray | None
    translation: np.ndarray
    rotation: np.ndarray
    scale: np.ndarray
    instances: np.ndarray | None = None


@dataclass
class Scene:
    """One scene. `nodes` holds root-node indices."""

    name: str | None
    nodes: list[int]


def parse_nodes(document: dict, buffers: list[bytes], warnings: list[str]) -> list[Node]:
    nodes: list[Node] = []
    for raw in document.get("nodes", []):
        matrix = raw.get("matrix")
        mesh = None if raw.get("mesh") is None else int(raw["mesh"])
        nodes.append(
            Node(
                name=None if raw.get("name") is None else str(raw["name"]),
                children=[int(index) for index in raw.get("children", [])],
                mesh=mesh,
                # glTF stores 16 column-major floats. order="F" makes the array
                # ready for column-vector math (matrix @ point) without another transpose.
                matrix=None if matrix is None else np.array(matrix, dtype=np.float64).reshape((4, 4), order="F"),
                translation=np.array(raw.get("translation", [0.0, 0.0, 0.0]), dtype=np.float64),
                rotation=np.array(raw.get("rotation", [0.0, 0.0, 0.0, 1.0]), dtype=np.float64),
                scale=np.array(raw.get("scale", [1.0, 1.0, 1.0]), dtype=np.float64),
                instances=_parse_node_instances(raw, mesh, document, buffers, warnings),
            )
        )
    return nodes


def parse_scenes(document: dict) -> tuple[list[Scene], int | None]:
    scenes = [
        Scene(
            name=None if raw.get("name") is None else str(raw["name"]),
            nodes=[int(index) for index in raw.get("nodes", [])],
        )
        for raw in document.get("scenes", [])
    ]
    scene = document.get("scene")
    if scene is None and scenes:
        scene = 0
    return scenes, None if scene is None else int(scene)


def local_matrix(node: Node) -> np.ndarray:
    """
    Return the local 4x4 matrix for column-vector math (`matrix @ point`).

    Args:
        node: The glTF node.

    Returns:
        The explicit `matrix` of the node, or the matrix composed from its translation, rotation, and scale.
    """
    if node.matrix is not None:
        return node.matrix
    return _trs_matrix(node.translation, node.rotation, node.scale)


def _parse_node_instances(
    raw: dict,
    mesh: int | None,
    document: dict,
    buffers: list[bytes],
    warnings: list[str],
) -> np.ndarray | None:
    """
    Return the instance transforms of EXT_mesh_gpu_instancing, or None when the node is not instanced.
    """
    extension = raw.get("extensions", {}).get(INSTANCING_EXTENSION)
    if extension is None:
        return None
    if mesh is None:
        # The extension applies to mesh nodes only, so there is nothing to place.
        warn_once(warnings, f"{INSTANCING_EXTENSION} is ignored on a node without a mesh.")
        return None

    attributes = extension.get("attributes", {})
    arrays = {name: _read_instance_attribute(document, buffers, name, int(attributes[name])) for name in _INSTANCE_ATTRIBUTES if name in attributes}
    if not arrays:
        # No instance attribute is given, so the node is drawn once, as a node without the extension.
        return None
    counts = {len(array) for array in arrays.values()}
    if len(counts) != 1:
        raise GltfError(f"{INSTANCING_EXTENSION} attributes must all have the same count")
    count = counts.pop()

    # An attribute that is not given keeps its default: no translation, no rotation, and a scale of 1.
    translations = arrays.get("TRANSLATION", np.zeros((count, 3)))
    rotations = arrays.get("ROTATION", np.tile([0.0, 0.0, 0.0, 1.0], (count, 1)))
    scales = arrays.get("SCALE", np.ones((count, 3)))
    norms = np.linalg.norm(rotations, axis=1)
    if np.any(norms == 0.0):
        raise GltfError(f"{INSTANCING_EXTENSION} ROTATION has a zero quaternion")
    rotations = rotations.astype(np.float64) / norms[:, np.newaxis]

    instances = np.zeros((count, 4, 4), dtype=np.float64)
    for index in range(count):
        instances[index] = _trs_matrix(translations[index], rotations[index], scales[index])
    return instances


def _read_instance_attribute(document: dict, buffers: list[bytes], name: str, accessor_index: int) -> np.ndarray:
    """
    Validate and read one EXT_mesh_gpu_instancing attribute accessor.

    Checks that the accessor has the expected type and componentType (and is normalized when using an integer type),
    then decodes the buffer into a NumPy array.
    """
    accessor = document["accessors"][accessor_index]
    expected_type, component_types = _INSTANCE_ATTRIBUTES[name]
    if accessor["type"] != expected_type:
        raise GltfError(f"{INSTANCING_EXTENSION} {name} must use an accessor of type {expected_type}")
    component_type = int(accessor["componentType"])
    if component_type not in component_types:
        raise GltfError(f"{INSTANCING_EXTENSION} {name} has an unsupported componentType: {component_type}")
    if component_type != FLOAT and not accessor.get("normalized", False):
        raise GltfError(f"{INSTANCING_EXTENSION} {name} must be normalized when it is an integer")
    return read_accessor(document, buffers, accessor_index, vertex_attribute=True)


def _trs_matrix(translation: np.ndarray, rotation: np.ndarray, scale: np.ndarray) -> np.ndarray:
    """
    Compose translation * rotation * scale as a 4x4 matrix for column-vector math. The rotation is a quaternion (x, y, z, w).
    """
    translation_matrix = np.eye(4, dtype=np.float64)
    translation_matrix[:3, 3] = translation
    scale_matrix = np.diag([scale[0], scale[1], scale[2], 1.0])
    return translation_matrix @ _rotation_matrix(rotation) @ scale_matrix


def _rotation_matrix(quaternion: np.ndarray) -> np.ndarray:
    """Build a rotation matrix from a quaternion stored as (x, y, z, w)."""
    x, y, z, w = (float(value) for value in quaternion)
    matrix = np.eye(4, dtype=np.float64)
    matrix[0, 0] = 1.0 - 2.0 * (y * y + z * z)
    matrix[0, 1] = 2.0 * (x * y - z * w)
    matrix[0, 2] = 2.0 * (x * z + y * w)
    matrix[1, 0] = 2.0 * (x * y + z * w)
    matrix[1, 1] = 1.0 - 2.0 * (x * x + z * z)
    matrix[1, 2] = 2.0 * (y * z - x * w)
    matrix[2, 0] = 2.0 * (x * z - y * w)
    matrix[2, 1] = 2.0 * (y * z + x * w)
    matrix[2, 2] = 1.0 - 2.0 * (x * x + y * y)
    return matrix
