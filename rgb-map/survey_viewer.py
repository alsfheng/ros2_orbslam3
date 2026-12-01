"""Publish color meshes in the bundled comparison viewer."""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import html
import json
import webbrowser

import numpy as np
import open3d as o3d


MODELS = (
    ('handheld-tsdf', 'RTAB-Map + bundle adjustment + TSDF', 'rtabmap.log'),
    ('rtab-tsdf', 'RTAB-Map + TSDF', 'rtab-tsdf.log'),
    ('orb-tsdf', 'ORB-SLAM3 + TSDF', 'orb-tsdf.log'),
)


def publish(output):
    template = (Path(__file__).resolve().parents[1] / 'benchmark/demo/ba-tsdf/index.html').read_text()
    template = template.replace('WebGL is unavailable. The 2D floor map is still available.', 'WebGL is unavailable.')
    title = 'Expanded · RTAB-Map + bundle adjustment + TSDF'
    viewer = output / 'viewer'
    viewer.mkdir()
    links = []
    successful = 0
    for name, label, log in MODELS:
        path = output / f'{name}.ply'
        mesh = o3d.io.read_triangle_mesh(str(path)) if path.is_file() else None
        if mesh is None or not mesh.has_triangles() or not mesh.has_vertex_colors():
            links.append(f'<li>{label} — unavailable. See {log} in the output directory.</li>')
            continue
        successful += 1
        dest = viewer / name
        dest.mkdir()
        if len(mesh.triangles) > 250_000:
            mesh = mesh.simplify_quadric_decimation(250_000)
        xyz = np.asarray(mesh.vertices)
        rgba = np.empty(len(xyz), dtype=[('xyz', '<f4', 3), ('rgba', 'u1', 4)])
        rgba['xyz'] = xyz
        rgba['rgba'][:, :3] = np.rint(np.clip(np.asarray(mesh.vertex_colors), 0, 1) * 255)
        rgba['rgba'][:, 3] = 255
        rgba.tofile(dest / 'preview.bin')
        np.asarray(mesh.triangles, dtype='<u4').tofile(dest / 'faces.bin')
        bounds = np.percentile(xyz, [.1, 99.9], axis=0)
        (dest / 'map.json').write_text(json.dumps({'bounds': bounds.tolist(), 'points': len(xyz)}))
        (dest / 'index.html').write_text(template.replace(title, html.escape(label)))
        links.append(f'<li><a href="{name}/">{label}</a></li>')
    (viewer / 'index.html').write_text(
        '<!doctype html><html lang="en"><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width, initial-scale=1">'
        '<title>RGB-D survey comparison</title><style>body{color-scheme:dark;background:#161c22;'
        'color:#edf3f7;font:16px system-ui;max-width:720px;margin:7vh auto;padding:0 24px}'
        'a{color:#92e1d6}li{margin:18px 0}</style><h1>RGB-D survey comparison</h1>'
        '<p>Choose a reconstruction to inspect. Full-resolution meshes are in the output directory.</p>'
        f'<ul>{"".join(links)}</ul>', encoding='utf-8')
    if not successful:
        raise SystemExit(f'No reconstructions succeeded. See the logs in {output}.')
    return viewer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--no-browser', action='store_true', help='Write viewer files and exit')
    args = parser.parse_args()
    viewer = publish(args.output)
    if args.no_browser:
        print(f'Viewer files: {viewer}')
        return
    handler = partial(SimpleHTTPRequestHandler, directory=str(viewer))
    with ThreadingHTTPServer(('127.0.0.1', 0), handler) as server:
        url = f'http://127.0.0.1:{server.server_port}/'
        print(f'Comparison viewer: {url} (Ctrl+C to stop)', flush=True)
        try:
            webbrowser.open(url)
        except webbrowser.Error:
            pass
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
