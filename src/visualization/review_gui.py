"""Open3D desktop viewer for a reconstruction result."""

import json

import numpy as np
import open3d as o3d
from open3d.visualization import gui, rendering

from src.dataset.session import CONTRACT, DEPTH_META, FRAME_TABLE, SESSION, VIDEO, SessionReader
from src.reconstruction.pipeline import REPORT_VERSION
from src.reconstruction.quality import ray_scene, sha256
from src.reconstruction.session_cloud import verify_profile
from src.visualization.review_frames import TITLES, load_poses, local_rays, panels


def _lines(points, edges, color):
    lines = o3d.geometry.LineSet(o3d.utility.Vector3dVector(points), o3d.utility.Vector2iVector(edges))
    return lines.paint_uniform_color(color)


def _material(shader, size=1.):
    material = rendering.MaterialRecord()
    material.shader = shader
    material.point_size = size
    material.line_width = size
    return material


class ReviewWindow:
    def __init__(self, reader, root, report, index, frame):
        self.reader, self.root = reader, root
        self.start, self.stop = report["frame_range_half_open"]
        self.variants = report["variants"]
        self.tolerance = report["gt_tolerance_m"]
        intr = self.intr = reader.get_camera_intrinsics()
        self.directions = local_rays(intr, report["pixel_center_offset"])
        self.center = report["pixel_center_offset"]
        self.window = gui.Application.instance.create_window(f"RGB-D review | {report['session']['name']}", 1360, 790)
        self.widget = gui.SceneWidget()
        self.widget.scene = rendering.Open3DScene(self.window.renderer)
        self.scene = self.widget.scene
        self.scene.set_background([.043, .058, .078, 1])
        self.line_mat = _material("unlitLine", 3.)
        self.point_mat = _material("defaultUnlit", 3.)
        self.mesh_mat = _material("defaultLit")
        self.mode = "mesh"
        self.variant = self.frame = None
        self.track_visible = True

        em = self.window.theme.font_size
        self.controls = gui.Vert(.32 * em)
        self.combo, self.mode_combo = gui.Combobox(), gui.Combobox()
        for entry in self.variants:
            self.combo.add_item(entry["id"])
        for name in ("TSDF surface", "Fused cloud"):
            self.mode_combo.add_item(name)
        self.combo.selected_index = index
        self.mode_combo.selected_index = 0
        self.slider = gui.Slider(gui.Slider.INT)
        self.slider.set_limits(self.start, max(self.start+1, self.stop-1))
        self.slider.enabled = self.stop-self.start > 1
        self.slider.int_value = frame
        self.status = gui.Label("")
        self.legend = gui.Label("")
        self.track = gui.Checkbox("Camera path + current frustum")
        self.track.checked = True
        self.prev, self.next, self.follow = gui.Button("< Frame"), gui.Button("Frame >"), gui.Button("Camera view")
        buttons = gui.Horiz(.35 * em)
        for child in (self.prev, self.next, self.follow):
            buttons.add_child(child)
        for child in (gui.Label("Reconstruction parameters"), self.combo, self.mode_combo, self.track,
                      self.slider, buttons, self.status, self.legend,
                      gui.Label("Blue: closer    Orange: farther    Purple: no mesh hit"),
                      gui.Label("Residual includes moving objects in the source video.")):
            self.controls.add_child(child)
        self.labels = [gui.Label(name) for name in TITLES]
        self.images = [gui.ImageWidget() for _ in TITLES]
        for child in (self.widget, self.controls, *self.labels, *self.images):
            self.window.add_child(child)
        self.window.set_on_layout(self.layout)

        self.set_variant(index, frame=frame)
        bounds = self.scene.bounding_box
        center = bounds.get_center()
        self.widget.setup_camera(52., bounds, center)
        # ENU up, with an oblique view that shows the surfaces and the camera path.
        extent = max(float(bounds.get_max_extent()), .1)
        eye = center + np.array([.65, -.87, .62]) * extent
        self.widget.look_at(center, eye, [0., 0., 1.])
        self.combo.set_on_selection_changed(lambda _, i: self.guard(self.set_variant, i))
        self.mode_combo.set_on_selection_changed(lambda _, i: self.set_mode(i))
        self.track.set_on_checked(self.show_track)
        self.slider.set_on_value_changed(lambda i: self.guard(self.set_frame, int(i)))
        self.prev.set_on_clicked(lambda: self.guard(self.set_frame, self.frame-1))
        self.next.set_on_clicked(lambda: self.guard(self.set_frame, self.frame+1))
        self.follow.set_on_clicked(self.camera_view)

    def guard(self, func, *args):
        try:
            func(*args)
        except (OSError, ValueError, RuntimeError, IndexError) as exc:
            self.window.show_message_box("Cannot update view", str(exc))

    def layout(self, context):
        rect, em = self.window.content_rect, self.window.theme.font_size
        width = max(1, min(int(32*em), int(rect.width*.51)))
        gap = int(.60*em)
        x, y = rect.get_right()-width, rect.y + gap
        self.widget.frame = gui.Rect(rect.x, rect.y, max(1, rect.width-width-gap), rect.height)
        pref = self.controls.calc_preferred_size(context, gui.Widget.Constraints())
        controls_h = min(pref.height, max(1, rect.height - gap))
        self.controls.frame = gui.Rect(x, y, max(1, width-gap), controls_h)
        top = y + controls_h + gap
        col_width = max(1, (width-2*gap)//2)
        row_height = max(1, (rect.get_bottom()-top-gap)//2)
        title_h = int(1.4*em)
        for i, (label, image) in enumerate(zip(self.labels, self.images)):
            left, upper = x+(i%2)*(col_width+gap), top+(i//2)*row_height
            label.frame = gui.Rect(left, upper, col_width, title_h)
            image.frame = gui.Rect(left, upper+title_h, col_width, max(1, row_height-title_h-gap))

    def set_mode(self, index):
        self.mode = ("mesh", "cloud")[index]
        for key in ("mesh", "cloud"):
            self.scene.show_geometry(key, key == self.mode)
        self.widget.force_redraw()

    def show_track(self, visible):
        self.track_visible = visible
        for name in ("path", "frustum"):
            if self.scene.has_geometry(name):
                self.scene.show_geometry(name, visible)
        self.widget.force_redraw()

    def set_variant(self, index, *, frame=None):
        entry = self.variants[index]
        files = entry["files"]
        mesh = o3d.io.read_triangle_mesh(str(self.root / files["mesh_ply"]))
        cloud = o3d.io.read_point_cloud(str(self.root / files["cloud_ply"]))
        poses = load_poses(self.root / files["trajectory"], self.start, self.stop)
        if (len(mesh.triangles) != entry["mesh"]["triangles"] or len(mesh.vertices) != entry["mesh"]["vertices"]
                or len(cloud.points) != entry["point_cloud"]["points"]):
            raise ValueError("Review PLY geometry count differs from quality.json")
        self.cast = ray_scene(mesh)
        self.poses = poses
        opt = entry["settings"]
        self.limits = (opt["min_depth"], opt["max_depth"])
        self.legend.text = f"Z: {self.limits[0]:g}-{self.limits[1]:g} m    |    Delta: +/-{self.tolerance:g} m"
        for name in ("mesh", "cloud", "path", "frustum"):
            if self.scene.has_geometry(name):
                self.scene.remove_geometry(name)
        self.scene.add_geometry("mesh", mesh, self.mesh_mat)
        self.scene.add_geometry("cloud", cloud, self.point_mat)
        if len(poses) > 1:
            edges = np.column_stack([np.arange(len(poses)-1), np.arange(1, len(poses))])
            path = _lines(poses[:, :3, 3], edges, [1., .72, .22])
            self.scene.add_geometry("path", path, self.line_mat)
        self.variant = index
        self.extent = max(mesh.get_axis_aligned_bounding_box().get_max_extent(), .1)
        self.set_mode(int(self.mode == "cloud"))
        self.set_frame(self.frame if frame is None else frame, force=True)

    def set_frame(self, index, *, force=False):
        index = min(max(self.start, index), self.stop-1)
        if index == self.frame and not force:
            return
        pose = self.poses[index-self.start]
        tiles, pts = panels(self.reader, index, pose, self.directions, self.cast, self.limits, self.tolerance)
        corners = self.directions[[0, 0, -1, -1], [0, -1, -1, 0]]
        vertices = np.vstack([[0, 0, 0], corners * (.10*self.extent)]) @ pose[:3, :3].T + pose[:3, 3]
        edges = [[0, 1], [0, 2], [0, 3], [0, 4], [1, 2], [2, 3], [3, 4], [4, 1]]
        frustum = _lines(vertices, edges, [.25, .89, 1.])
        if self.scene.has_geometry("frustum"):
            self.scene.remove_geometry("frustum")
        self.scene.add_geometry("frustum", frustum, self.line_mat)
        self.show_track(self.track_visible)
        for widget, tile in zip(self.images, tiles):
            widget.update_image(o3d.geometry.Image(np.ascontiguousarray(tile)))
        self.frame = index
        self.slider.int_value = index
        stamp = f"RGB PTS {pts:.3f} s" if pts is not None else "RGB PTS unavailable"
        self.status.text = f"Frame {index} / {self.stop-1}   |   {float(index / self.reader.fps):.3f} s nominal   |   {stamp}"
        self.prev.enabled, self.next.enabled = index > self.start, index < self.stop-1
        self.window.post_redraw()

    def camera_view(self):
        pose = self.poses[self.frame-self.start]
        k = self.intr.K.copy()
        k[:2, 2] -= self.center
        self.widget.setup_camera(k, np.linalg.inv(pose), self.intr.width, self.intr.height, self.scene.bounding_box)
        self.widget.force_redraw()


def open_review(path, variant=None, frame=None):
    root = path.parent
    report = json.loads(path.read_text(encoding="utf-8"))
    if report["format_version"] != REPORT_VERSION:
        raise ValueError("Unsupported result format; reconstruct the session with the current 'run' command")
    ids = [v["id"] for v in report["variants"]]
    if variant is not None and variant not in ids:
        raise ValueError(f"Unknown variant {variant!r}; choose from {', '.join(ids)}")
    start, stop = report["frame_range_half_open"]
    frame = start if frame is None else frame
    if not start <= frame < stop:
        raise ValueError(f"Frame must be in the report's [{start}, {stop}) interval")
    info = report["session"]
    session, schema = root / info["path"], root / info["schema"]
    if sha256(schema) != info["schema_sha256"]:
        raise ValueError("The schema changed; rebuild the review package")
    for name in (SESSION, CONTRACT, FRAME_TABLE, DEPTH_META, VIDEO["rgb"], VIDEO["depth"]):
        file = session / name
        if (sha256(file) if file.is_file() else None) != info["source_sha256"].get(name):
            raise ValueError(f"Synchronized source changed: {name}; rebuild the review package")
    with SessionReader(session, schema=schema) as reader:
        profile = verify_profile(reader)
        intr = reader.get_camera_intrinsics()
        if (not np.allclose(intr.K, report["depth_K"]) or [intr.width, intr.height] != report["depth_size_wh"]
                or profile["pixel_center_offset"] != report["pixel_center_offset"] or str(reader.fps) != info["fps"]):
            raise ValueError("Local session calibration or FPS differs from the review report")
        app = gui.Application.instance
        app.initialize()
        viewer = ReviewWindow(reader, root, report, ids.index(variant) if variant is not None else 0, frame)
        app.run()
        del viewer
