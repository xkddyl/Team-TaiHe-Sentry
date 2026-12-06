"""Offline validation of rigid transforms and version-bound evidence."""
import math
import re
import numpy as np

def validate_se3(value, tolerance=1e-6):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError("transform must be a finite 4x4 matrix")
    if not np.allclose(matrix[3], [0, 0, 0, 1], atol=tolerance, rtol=0):
        raise ValueError("invalid homogeneous last row")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=tolerance, rtol=0):
        raise ValueError("rotation is not orthonormal")
    if abs(np.linalg.det(rotation) - 1.) > tolerance:
        raise ValueError("rotation determinant must be +1")
    return matrix

def finite_measurement(value):
    """Missing or nonfinite measurements are invalid, never substituted with zero."""
    if value is None or isinstance(value, bool):
        return {"valid": False, "value": None}
    try:
        number = float(value)
    except (ValueError, TypeError):
        return {"valid": False, "value": None}
    return {"valid": math.isfinite(number), "value": number if math.isfinite(number) else None}

def verify_delivery_binding(target_sha, asset_digest, evidence, review):
    if not re.fullmatch(r"[0-9a-f]{40}", target_sha):
        raise ValueError("target must be a complete commit SHA")
    if not re.fullmatch(r"[0-9a-f]{64}", asset_digest):
        raise ValueError("asset manifest must have SHA256 identity")
    for name, record in [("evidence", evidence), ("review", review)]:
        if record.get("source_sha") != target_sha:
            raise ValueError(name + " source version mismatch")
        if record.get("asset_manifest_sha256") != asset_digest:
            raise ValueError(name + " asset version mismatch")
    if evidence.get("status") != "PASS" or review.get("approved") is not True:
        raise ValueError("evidence or review not accepted")
    return {"version_binding": "PASS", "release_authorization": "NOT_GRANTED_BY_THIS_TOOL"}
