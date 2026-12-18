# SPDX-FileCopyrightText: Copyright (c) 2026 The Newton Developers
# SPDX-License-Identifier: Apache-2.0
import base64

import numpy as np
from pxr import Tf

POSITIONS = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype=np.float32)

# accessor.componentType of the arrays that gltf_document writes, and accessor.type by the number of components.
COMPONENT_TYPES = {np.dtype(np.float32): 5126, np.dtype(np.uint8): 5121, np.dtype(np.uint16): 5123}
ACCESSOR_TYPES = {1: "SCALAR", 2: "VEC2", 3: "VEC3", 4: "VEC4"}


def warning(pattern: str) -> tuple:
    return (Tf.TF_DIAGNOSTIC_WARNING_TYPE, pattern)


def gltf_document(primitives: list[dict] | None = None, **sections) -> dict:
    """
    A glTF with one node and one mesh of the primitives. The sections replace the default ones. The default primitive is a triangle.

    A primitive is a dict of numpy arrays: its attributes ("POSITION", "NORMAL", "TEXCOORD_0", "COLOR_0", ...) and optionally "indices".
    The integers "mode" and "material" are written as they are. An attribute of an integer type is normalized.
    """
    buffer = bytearray()
    buffer_views = []
    accessors = []

    def add_accessor(array: np.ndarray, normalized: bool = False) -> int:
        buffer.extend(b"\x00" * (-len(buffer) % 4))
        buffer_views.append({"buffer": 0, "byteOffset": len(buffer), "byteLength": array.nbytes})
        buffer.extend(array.tobytes())
        accessor = {
            "bufferView": len(buffer_views) - 1,
            "componentType": COMPONENT_TYPES[array.dtype],
            "count": len(array),
            "type": ACCESSOR_TYPES[array.shape[1] if array.ndim == 2 else 1],
        }
        if normalized:
            accessor["normalized"] = True
        accessors.append(accessor)
        return len(accessors) - 1

    mesh_primitives = []
    for spec in [{"POSITION": POSITIONS}] if primitives is None else primitives:
        attributes = dict(spec)
        primitive = {key: attributes.pop(key) for key in ("mode", "material") if key in attributes}
        if "indices" in attributes:
            primitive["indices"] = add_accessor(attributes.pop("indices"))
        primitive["attributes"] = {name: add_accessor(array, normalized=array.dtype.kind == "u") for name, array in attributes.items()}
        mesh_primitives.append(primitive)

    document = {
        "asset": {"version": "2.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0}],
        "meshes": [{"primitives": mesh_primitives}],
        "accessors": accessors,
        "bufferViews": buffer_views,
        "buffers": [{"uri": "data:application/octet-stream;base64," + base64.b64encode(bytes(buffer)).decode(), "byteLength": len(buffer)}],
    }
    document.update(sections)
    return document
