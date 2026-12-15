"""Column-vector conventions; NumPy point batches are stored as rows."""

from dataclasses import dataclass
import numpy as np


def rigid(matrix, *, parity=1):
    a = np.asarray(matrix, dtype=np.float64)
    if (a.shape != (4, 4) or not np.isfinite(a).all()
            or not np.allclose(a[3], [0, 0, 0, 1], atol=1e-8, rtol=0)):
        raise ValueError("Expected finite affine 4x4 with last row [0,0,0,1]")
    r = a[:3, :3]
    if (not np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0)
            or not np.isclose(np.linalg.det(r), parity, atol=1e-6, rtol=0)):
        raise ValueError("Rotation/basis is not orthogonal or has incorrect handedness")
    return a


def axes_matrix(axes, handedness):
    """Columns give native axes expressed in the canonical output basis."""
    if not isinstance(axes, list) or len(axes) != 3 or handedness not in ("right", "left"):
        raise ValueError("Explicit native XYZ axes and handedness required")
    out = np.eye(4)
    for j, symbol in enumerate(axes):
        if symbol not in ("+x", "-x", "+y", "-y", "+z", "-z"):
            raise ValueError(f"Invalid signed axis: {symbol}")
        out[:3, j] = np.eye(3)["xyz".index(symbol[1])] * (1 if symbol[0] == "+" else -1)
    return rigid(out, parity=1 if handedness == "right" else -1)


def world_from_camera(values, pose, camera_basis, world_basis):
    rep = pose["representation"]
    if rep == "matrix":
        a = np.asarray(values, dtype=np.float64)
        if a.shape != (16,) or pose["storage"] not in ("row_major", "column_major"):
            raise ValueError("Need 16 matrix entries and explicit row_major/column_major storage")
        t = a.reshape(4, 4, order="C" if pose["storage"] == "row_major" else "F").copy()
        if pose["vectors"] == "row":
            t = t.T.copy()
        elif pose["vectors"] != "column":
            raise ValueError("Specify row or column vector algebra")
    elif rep == "euler_translation":
        # Explicit mathematical RH rotations. Sign maps each source angle to
        # that rule. Product order is as written, not inferred from engine names.
        position, angles = values
        axes, signs = pose["rotation_product"], pose["angle_signs"]
        if (not isinstance(axes, str) or sorted(axes) != list("xyz")
                or len(signs) != 3 or any(s not in (-1, 1) for s in signs)
                or pose["angle_unit"] not in ("degrees", "radians")):
            raise ValueError("Specify Euler product, per-angle signs and angle units")
        angles = np.asarray(angles, dtype=float) * signs
        if pose["angle_unit"] == "degrees":
            angles = np.deg2rad(angles)
        t = np.eye(4)
        t[:3, 3] = position  # translation part of the declared mapping
        for axis, angle in zip(axes, angles, strict=True):
            i, j = {"x": (1, 2), "y": (2, 0), "z": (0, 1)}[axis]
            r = np.eye(3)
            r[i, i] = r[j, j] = np.cos(angle)
            r[i, j], r[j, i] = -np.sin(angle), np.sin(angle)
            t[:3, :3] = t[:3, :3] @ r
    else:
        raise ValueError(f"Unsupported pose representation: {rep}")
    scale = float(pose["translation_to_m"])
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Positive finite native-translation-to-metres factor required")
    t[:3, 3] *= scale
    native_parity = round(np.linalg.det(camera_basis[:3, :3]) * np.linalg.det(world_basis[:3, :3]))
    rigid(t, parity=native_parity)
    if pose["direction"] == "world_to_camera":
        t = np.linalg.inv(t)
    elif pose["direction"] != "camera_to_world":
        raise ValueError("Explicit pose direction required")
    return rigid(world_basis @ t @ camera_basis.T)


def transform_points(points, transform):
    return points @ transform[:3, :3].T + transform[:3, 3]


@dataclass
class Projection:
    points: np.ndarray
    u: np.ndarray
    v: np.ndarray
    stats: dict


def unproject(z, valid, K, *, center, z_min=0.0, z_max=None, stride=1, allow_empty=False):
    z, valid, K = np.asarray(z), np.asarray(valid), np.asarray(K, dtype=np.float64)
    if z.ndim != 2 or valid.shape != z.shape or valid.dtype != np.bool_:
        raise ValueError("Expected depth raster and matching bool mask")
    if (K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0
            or not np.allclose(K[2], [0, 0, 1], rtol=0, atol=1e-10) or K[1, 0] != 0):
        raise ValueError("Expected pinhole K for the depth raster (skew supported)")
    if (center not in (0.0, 0.5) or type(stride) is not int or stride < 1 or not np.isfinite(z_min)
            or z_min < 0 or (z_max is not None and (not np.isfinite(z_max) or z_max <= z_min))):
        raise ValueError("Invalid pixel center, stride, or depth range")
    finite = valid & np.isfinite(z)
    positive = finite & (z > 0)
    use = positive & (z >= z_min)
    if z_max is not None:
        use &= z <= z_max
    v, u = np.nonzero(use[::stride, ::stride])
    u, v = u * stride, v * stride
    if not len(u) and not allow_empty:
        raise ValueError("No positive, finite depth pixels survive mask/range/stride")
    depths = z[v, u].astype(np.float64)
    y = (v + center - K[1, 2]) / K[1, 1]
    x = (u + center - K[0, 2] - K[0, 1] * y) / K[0, 0]
    points = np.column_stack((x * depths, y * depths, depths))
    if not np.isfinite(points).all():
        raise ValueError("Nonfinite result of backprojection")
    stats = dict(pixels=z.size, masked=int(z.size - valid.sum()), nonfinite=int(valid.sum() - finite.sum()),
                 nonpositive=int(finite.sum() - positive.sum()), outside_range=int(positive.sum() - use.sum()),
                 skipped_stride=int(use.sum() - len(u)), vertices=len(u))
    return Projection(points, u, v, stats)


def sample_registered(image, projection, depth_hw, mapping):
    if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise ValueError("Expected encoded RGB24 image")
    h, w = depth_hw
    ih, iw = image.shape[:2]
    if mapping == "same_raster" and (h, w) == (ih, iw):
        return image[projection.v, projection.u]
    if mapping == "coextensive_pixel_edges":
        u = np.floor((projection.u + 0.5) * iw / w).astype(int)
        v = np.floor((projection.v + 0.5) * ih / h).astype(int)
        return image[v, u]
    raise ValueError("Unsupported registration or mismatched raster; no implicit resize")


def map_normals(codes, spec, T, camera_basis, world_basis):
    if spec["encoding"] != "rgb8_unorm":
        raise ValueError("Normal decoder supports only explicitly declared RGB8 UNORM")
    out = codes.astype(np.float64) * (2 / 255) - 1
    # Signed channel axes describe how encoded RGB maps to native XYZ.
    channels = axes_matrix(spec["channel_axes"], spec["channel_handedness"])
    native = out @ channels[:3, :3].T
    length = np.linalg.norm(native, axis=1)
    ok = length > 0.01  # includes quantized zero-vectors near (127.5,127.5,127.5)
    for code in spec["invalid_rgb"]:
        if not isinstance(code, list) or len(code) != 3 or any(type(i) != int or not 0 <= i <= 255 for i in code):
            raise ValueError("Invalid normal sentinel in profile")
        ok &= ~np.all(codes == code, axis=1)
    if not ok.all():
        # A PLY vertex normal property is all-or-none; never invent normals or drop geometry.
        return None, None, int((~ok).sum())
    native /= length[:, None]
    if spec["space"] == "native_world":
        world = native @ world_basis[:3, :3].T
        return world @ T[:3, :3], world, 0
    if spec["space"] == "native_camera":
        camera = native @ camera_basis[:3, :3].T
        return camera, camera @ T[:3, :3].T, 0
    raise ValueError("Unknown normal space")
