
#!/usr/bin/env python3
"""给 Foxglove 用的 URDF / mesh HTTP 服务。

Foxglove 3.0 经 foxglove_bridge 按 package:// 取到的 STL 画不出来，
同样的文件走 HTTP 就正常。这里把 URDF 里的 package://<pkg>/ 换成
http://<请求的 Host>/<pkg>/，mesh 直接从各包 share 目录读。

  /arm.urdf   天机双臂（tianji_robot_description/urdf/new_wheel_urdf.urdf）
  /hand.urdf  因时手 R5.27，去掉厂家的 world 根，与 bringup 里的 robot_description 一致

在 Foxglove 3D 面板 Custom layers 里加 URDF，来源选 URL，填上面两个地址。
场景的「网格上轴」要选 Z 向上，否则每个 STL 会被绕 X 转 90°。

二进制 STL 发出去之前去掉退化三角形、补零长度法向量。base_link.STL（躯干）有 21 个
退化面，Foxglove 里算出的包围球半径是 NaN，整个躯干被剔除不画；RViz 不受影响。
超过 DECIMATE_ABOVE 个面的 STL 再按 DECIMATE_CELL 做顶点聚类简化，减轻 Foxglove 的
下载和显存负担：躯干 40 万面、20 MB，简化后约 10 万面、5 MB，外形不变。源文件不改。
"""

import argparse
import http.server
import mimetypes
import os
import struct
import threading
import xml.etree.ElementTree as ET
from urllib.parse import unquote, urlsplit

import numpy as np
from ament_index_python.packages import get_package_share_directory

SERVED_PACKAGES = ('tianji_robot_description', 'inspire_hand')
STL_DTYPE = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
DECIMATE_ABOVE = 150000
DECIMATE_CELL = 0.004


def decimate(v):
    """顶点聚类：落在同一个 DECIMATE_CELL 立方格里的顶点合成一个，去掉塌缩和重复的面。"""
    flat = v.reshape(-1, 3)
    keys = np.floor(flat / DECIMATE_CELL).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    counts = np.bincount(inverse)
    reps = np.stack(
        [np.bincount(inverse, weights=flat[:, k]) for k in range(3)], axis=1
    ) / counts[:, None]
    tri = inverse.reshape(-1, 3)
    tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
    _, first = np.unique(np.sort(tri, axis=1), axis=0, return_index=True)
    return reps[tri[np.sort(first)]]


def clean_binary_stl(data):
    if len(data) < 84:
        return data
    count = struct.unpack('<I', data[80:84])[0]
    if len(data) != 84 + 50 * count:
        return data
    tris = np.frombuffer(data, dtype=STL_DTYPE, count=count, offset=84).copy()
    v = tris['v'].astype(np.float64)
    cross = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    length = np.linalg.norm(cross, axis=1)
    keep = np.isfinite(v).all(axis=(1, 2)) & (length > 1e-12)
    normal_len = np.linalg.norm(tris['normal'], axis=1)
    bad_normal = ~np.isfinite(normal_len) | (normal_len < 1e-6)
    if count > DECIMATE_ABOVE:
        v = decimate(v[keep])
        cross = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
        length = np.linalg.norm(cross, axis=1)
        v, cross, length = v[length > 1e-12], cross[length > 1e-12], length[length > 1e-12]
        tris = np.zeros(len(v), dtype=STL_DTYPE)
        tris['v'] = v.astype(np.float32)
        tris['normal'] = (cross / length[:, None]).astype(np.float32)
        return data[:80] + struct.pack('<I', len(tris)) + tris.tobytes()
    if keep.all() and not bad_normal.any():
        return data
    fix = bad_normal & keep
    tris['normal'][fix] = (cross[fix] / length[fix, None]).astype(np.float32)
    tris = tris[keep]
    return data[:80] + struct.pack('<I', len(tris)) + tris.tobytes()


def load_arm_urdf():
    share = get_package_share_directory('tianji_robot_description')
    with open(os.path.join(share, 'urdf', 'new_wheel_urdf.urdf'), encoding='utf-8') as f:
        return f.read().replace('package://new_wheel_urdf/', 'package://tianji_robot_description/')


def load_hand_urdf():
    share = get_package_share_directory('inspire_hand')
    root = ET.parse(os.path.join(share, 'urdf', 'inspire_hand_r5_27.urdf')).getroot()
    for link in root.findall('link'):
        if link.get('name') == 'world':
            root.remove(link)
    for joint in root.findall('joint'):
        parent = joint.find('parent')
        if parent is not None and parent.get('link') == 'world':
            root.remove(joint)
    return ET.tostring(root, encoding='unicode')


class Handler(http.server.BaseHTTPRequestHandler):
    urdfs = {}
    shares = {}
    stl_cache = {}
    stl_lock = threading.Lock()

    @classmethod
    def load_stl(cls, file_path):
        mtime = os.path.getmtime(file_path)
        with cls.stl_lock:
            cached = cls.stl_cache.get(file_path)
            if cached and cached[0] == mtime:
                return cached[1]
            with open(file_path, 'rb') as f:
                body = clean_binary_stl(f.read())
            cls.stl_cache[file_path] = (mtime, body)
            return body

    def do_GET(self):
        path = unquote(urlsplit(self.path).path)
        if path in self.urdfs:
            host = self.headers.get('Host') or f'127.0.0.1:{self.server.server_port}'
            body = self.urdfs[path].replace('package://', f'http://{host}/').encode('utf-8')
            return self._send(200, 'text/xml; charset=utf-8', body)

        pkg, _, rel = path.lstrip('/').partition('/')
        share = self.shares.get(pkg)
        if share is None or not rel:
            return self._send(404, 'text/plain', b'not found')
        file_path = os.path.realpath(os.path.join(share, rel))
        # share 目录里的 mesh 多是指向 src 的符号链接，所以只检查请求路径不越出 share。
        if not os.path.normpath(os.path.join(share, rel)).startswith(share + os.sep):
            return self._send(403, 'text/plain', b'forbidden')
        if not os.path.isfile(file_path):
            return self._send(404, 'text/plain', b'not found')
        if file_path.lower().endswith('.stl'):
            return self._send(200, 'model/stl', self.load_stl(file_path))
        content_type = mimetypes.guess_type(file_path)[0] or 'application/octet-stream'
        with open(file_path, 'rb') as f:
            self._send(200, content_type, f.read())

    def _send(self, code, content_type, body):
        self.send_response(code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def log_request(self, code='-', size='-'):
        path = urlsplit(self.path).path
        if path.endswith(('.urdf', '.STL', '.stl')):
            print(f'[urdf_asset_server] {code} {path}', flush=True)

    def log_message(self, fmt, *args):
        pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8799)
    args, _ = parser.parse_known_args()

    Handler.shares = {
        pkg: os.path.normpath(get_package_share_directory(pkg)) for pkg in SERVED_PACKAGES
    }
    Handler.urdfs = {'/arm.urdf': load_arm_urdf(), '/hand.urdf': load_hand_urdf()}
    server = http.server.ThreadingHTTPServer((args.host, args.port), Handler)
    print(f'URDF asset server: http://{args.host}:{args.port}/arm.urdf , /hand.urdf', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
