"""Scalable Open3D TSDF integration and surface extraction."""

import numpy as np
import open3d as o3d


def pinhole(intr, center):
    k = intr.K
    # Legacy Open3D's integrator uses fx,fy,cx,cy only and indexes pixel centres at integers.
    if k[0, 1] != 0 or k[1, 0] != 0 or not np.array_equal(k[2], [0., 0., 1.]):
        raise ValueError("Open3D TSDF requires a rectified zero-skew pinhole; rectify the depth grid first")
    return o3d.camera.PinholeCameraIntrinsic(intr.width, intr.height, k[0, 0], k[1, 1],
                                             k[0, 2] - center, k[1, 2] - center)


def make_rgbd(frame, shape, clip):
    depth = np.zeros(shape, np.float32)
    depth[frame.v, frame.u] = frame.z
    rgb = np.zeros((*shape, 3), np.uint8)
    if frame.rgb is not None:
        rgb[frame.v, frame.u] = frame.rgb
    return o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d.geometry.Image(rgb), o3d.geometry.Image(depth), depth_scale=1., depth_trunc=clip,
        convert_rgb_to_intensity=False)


def clean(mesh):
    mesh.remove_duplicated_vertices()
    mesh.remove_duplicated_triangles()
    mesh.remove_degenerate_triangles()
    # Open3D's degenerate check removes repeated indices, not distinct collinear vertices.
    xyz = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)]
    area_vec = np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0])
    mesh.remove_triangles_by_mask(~np.any(area_vec != 0, axis=1))
    mesh.remove_unreferenced_vertices()
    return mesh


def finish_mesh(mesh, opt):
    counts = {}

    def record(name):
        counts[name] = dict(vertices=len(mesh.vertices), triangles=len(mesh.triangles))
        if not len(mesh.triangles):
            raise ValueError(f"No triangles at {name}; check depth, masks, voxel length or component threshold")

    record("marching_cubes")
    clean(mesh)
    record("cleaned")
    if opt.min_component_triangles > 1:
        labels, component_sizes, _ = mesh.cluster_connected_triangles()
        mesh.remove_triangles_by_mask(np.asarray(component_sizes)[np.asarray(labels)] < opt.min_component_triangles)
        mesh.remove_unreferenced_vertices()
    record("after_components")
    if 0 < opt.target_triangles < len(mesh.triangles):
        mesh = clean(mesh.simplify_quadric_decimation(opt.target_triangles))
    mesh.compute_vertex_normals(normalized=True)
    record("exported")
    return mesh, counts


def collect_probes(frame):
    # Bound measurement memory independently of input size. Rays have camera-axis Z = 1
    # before rotation, so t_hit is axial Z (not Euclidean range).
    sample = slice(None, None, max(1, (len(frame.z) + 8191) // 8192))
    z = frame.z[sample]
    origins = np.broadcast_to(frame.pose[:3, 3], (len(z), 3))
    dirs = (frame.world[sample] - origins) / z[:, None]
    return frame.index, np.column_stack((origins, dirs)).astype(np.float32), z


def input_agreement(scene, probes):
    agreed = hits = total = 0
    for _, rays, z in probes:
        if len(z):
            dist = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
            hits += int(np.isfinite(dist).sum())
            agreed += int((np.abs(dist-z) <= .08).sum())
            total += len(z)
    return dict(frame_ids=[i for i, _, _ in probes], samples=total, ray_hits=hits,
                axial_tolerance_m=.08, agreeing=agreed, fraction=agreed / total if total else None,
                scope="first-hit depth vs admitted static observations in up to 7 evenly spaced input views; "
                      "at most 8192 samples/view, includes misses in denominator; not unseen/held-out coverage")


class TSDF:
    def __init__(self, seq, opt):
        self.opt = opt
        self.intrinsics = pinhole(seq.intr, seq.center)
        self.shape = (seq.intr.height, seq.intr.width)
        integration = o3d.pipelines.integration
        color = integration.TSDFVolumeColorType.RGB8 if seq.color else integration.TSDFVolumeColorType.NoColor
        self.volume = integration.ScalableTSDFVolume(opt.voxel_m, opt.sdf_trunc_m, color,
                                                      volume_unit_resolution=16, depth_sampling_stride=1)
        # Range selection is inclusive; Open3D rejects z >= depth_trunc.
        self.clip = float(np.nextafter(np.float32(opt.max_depth), np.float32(np.inf)))

    def add(self, frame):
        if len(frame.z):
            rgbd = make_rgbd(frame, self.shape, self.clip)
            self.volume.integrate(rgbd, self.intrinsics, np.linalg.inv(frame.pose))

    def finish(self):
        mesh = self.volume.extract_triangle_mesh()
        self.volume = None
        return finish_mesh(mesh, self.opt)
