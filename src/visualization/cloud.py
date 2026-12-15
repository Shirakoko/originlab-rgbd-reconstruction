"""Open3D PLY and 3-D inspection; native RGB/depth and reproducible orthographic QC."""

from pathlib import Path
import cv2
import numpy as np
import open3d as o3d

from src.reconstruction.geometry import transform_points
from src.visualization.preview import write_png


def as_cloud(points, colors, normals):
    result = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.ascontiguousarray(points)))
    if colors is not None:
        result.colors = o3d.utility.Vector3dVector(colors.astype(np.float64) / 255)
    if normals is not None:
        result.normals = o3d.utility.Vector3dVector(np.ascontiguousarray(normals))
    return result


def geometry_pair(frame):
    return (as_cloud(frame.camera, frame.colors, frame.normal_camera),
            as_cloud(frame.world, frame.colors, frame.normal_world))


def depth_color(frame):
    lo, hi = frame.report["retained_z_range_m"]
    z = frame.z
    good = np.isfinite(z) & (z > 0)
    code = np.zeros(z.shape, np.uint8)
    code[good] = (255 * np.clip((z[good] - lo) / (hi - lo or 1.), 0, 1)).astype(np.uint8)
    image = cv2.cvtColor(cv2.applyColorMap(code, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
    image[~good] = 0
    return image


def _views(frame, clouds):
    if frame.rgb is not None:
        yield "01  Original RGB", [o3d.geometry.Image(np.ascontiguousarray(frame.rgb))], None
    yield "02  Axial depth (metres, false colour)", [o3d.geometry.Image(depth_color(frame))], None
    for i, (cloud, T) in enumerate(zip(clouds, (np.eye(4), frame.transform))):
        axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=float(np.median(frame.camera[:, 2])) * .18)
        axis.transform(T)
        r = T[:3, :3]
        # Camera: look from above/left of the optical axis; world: show ENU up.
        front = r @ [-.48, -.18, -1.] if i == 0 else np.array([1., -.67, .36])
        up = r @ [0., -1., 0.] if i == 0 else np.array([0., 0., 1.])
        front /= np.linalg.norm(front)
        up -= front * (up @ front)
        up /= np.linalg.norm(up)
        title = ("03  Camera | RDF" if i == 0 else "04  World | ENU") + "  (RGB axes = camera X/Y/Z)"
        yield title, [cloud, axis], dict(front=front, up=up, lookat=cloud.get_center(), zoom=.70)


def view_interactive(frame, clouds):
    """Four Open3D views in sequence; close each window to advance."""
    for title, objects, view in _views(frame, clouds):
        o3d.visualization.draw_geometries(objects, window_name=title, width=1000, height=720, **(view or {}))


def capture_views(frame, clouds, dest):
    """Actual Open3D framebuffer capture; graphics context required (separate from QC plot)."""
    viewer = o3d.visualization.Visualizer()
    if not viewer.create_window(window_name="RGB-D frame review", width=800, height=540, visible=False):
        raise RuntimeError("Open3D capture needs an available graphics context")
    try:
        opt = viewer.get_render_option()
        opt.background_color = np.array([.08, .10, .13])
        opt.point_size = 3.
        opt.light_on = False
        for title, objects, view in _views(frame, clouds):
            viewer.clear_geometries()
            for obj in objects:
                if not viewer.add_geometry(obj):
                    raise RuntimeError(f"Open3D could not add geometry for {title}")
            if view:
                ctrl = viewer.get_view_control()
                for key, val in view.items():
                    getattr(ctrl, f"set_{key}")(val)
            viewer.poll_events()
            viewer.update_renderer()
            rgb = np.asarray(viewer.capture_screen_float_buffer(do_render=True))
            if not np.isfinite(rgb).all() or (view and not np.any(np.ptp(rgb, axis=(0, 1)) > .05)):
                raise RuntimeError(f"Open3D returned an empty or invalid capture for {title}")
            write_png(dest / f"open3d_{title[:2]}.png", cv2.cvtColor(np.rint(rgb * 255).astype(np.uint8),
                                                                       cv2.COLOR_RGB2BGR))
    finally:
        viewer.destroy_window()


def _text(img, text, xy, scale=.54, color=(222, 230, 237)):
    cv2.putText(img, text, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def _panel_image(canvas, rgb):
    if rgb is None:
        _text(canvas, "RGB unavailable", (25, 90))
        return
    h, w = rgb.shape[:2]
    ratio = min(495 / w, 260 / h)
    w, h = max(1, round(w * ratio)), max(1, round(h * ratio))
    tile = cv2.resize(rgb, (w, h), interpolation=cv2.INTER_NEAREST if ratio >= 1 else cv2.INTER_AREA)
    x, y = (canvas.shape[1] - w) // 2, 55 + (260 - h) // 2
    canvas[y:y+h, x:x+w] = cv2.cvtColor(tile, cv2.COLOR_RGB2BGR)


def _project_panel(canvas, points, colors, T, right, down, *, near_view):
    """Equal-scale orthographic projection; axes anchored at the optical center."""
    basis = np.array([right, down], dtype=float)
    origin = T[:3, 3]
    length = np.median(np.linalg.norm(points - origin, axis=1)) * .16
    axes = np.vstack((origin, transform_points(np.eye(3) * length, T)))
    xy, axis_xy = points @ basis.T, axes @ basis.T
    bounds = np.vstack((xy, axis_xy))
    lo, hi = bounds.min(axis=0), bounds.max(axis=0)
    scale = min(439 / max(hi[0] - lo[0], 1e-9), 214 / max(hi[1] - lo[1], 1e-9))
    def pix(coords):
        return np.rint((coords - (lo + hi) * .5) * scale + [264, 186]).astype(np.int32)
    uv, a = pix(xy), pix(axis_xy)
    order = np.argsort(points @ np.asarray(near_view))  # nearer points drawn last
    # A vectorized z-order raster, no reconstruction, interpolation or meshing.
    canvas[uv[order, 1], uv[order, 0]] = colors[order, ::-1] if colors is not None else [180, 190, 205]
    for j, (name, color) in enumerate(zip("XYZ", [(55, 75, 245), (82, 214, 103), (255, 156, 65)])):
        cv2.arrowedLine(canvas, a[0], a[j+1], color, 2, cv2.LINE_AA, tipLength=.24)
        _text(canvas, name, a[j+1] + [3, -3], .42, color)
    _text(canvas, f"1 m = {scale:.1f} px   |   RGB axes at camera", (16, 322), .43)


def review_image(frame, path: Path):
    panels = [np.full((334, 528, 3), (29, 25, 21), np.uint8) for _ in range(4)]
    titles = ["01   Original RGB", "02   Depth / metres", "03   Camera cloud / RDF", "04   World cloud / ENU"]
    lo, hi = frame.report["retained_z_range_m"]
    notes = ["Native video frame", f"{lo:.3f} to {hi:.3f} m  |  black = invalid or zero",
             "Orthographic oblique; +X right, +Y down, +Z forward",
             "Elevation from east; horizontal = north, vertical = up"]
    for p, name, note in zip(panels, titles, notes):
        _text(p, name, (16, 24), .65)
        _text(p, note, (16, 45), .43, (163, 178, 189))
    _panel_image(panels[0], frame.rgb)
    _panel_image(panels[1], depth_color(frame))
    angle = np.deg2rad(24)
    c, s = np.cos(angle), np.sin(angle)
    _project_panel(panels[2], frame.camera, frame.colors, np.eye(4), [c, 0, s], [0, 1, 0], near_view=[s, 0, -c])
    _project_panel(panels[3], frame.world, frame.colors, frame.transform, [0, 1, 0], [0, 0, -1], near_view=[1, 0, 0])
    header = np.full((52, 1056, 3), (40, 33, 27), np.uint8)
    src = "SYNTHETIC CALIBRATION" if frame.report["synthetic"] else "ORIGIN LAB  /  INTERNAL EVALUATION"
    _text(header, f"{src}   |   FRAME {frame.report['frame']}   |   {len(frame.camera):,} vertices", (17, 34), .68)
    write_png(path, np.vstack((header, np.hstack(panels[:2]), np.hstack(panels[2:]))))
