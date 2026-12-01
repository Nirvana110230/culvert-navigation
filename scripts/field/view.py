"""第三轮先验地图上实时显示已通过定位门限的雷达位置。"""
import argparse
import csv
import math
import os
import time
from pathlib import Path

from status_metrics import LATEST, public_status

PCD = Path('/data/robot/navigation_dev/r3_20261129/map/prior_xyz_006m.pcd')
WIDTH, HEIGHT, MARGIN = 900, 580, 22


def lines(status):
    counts = status.get('counts', {})
    pose = status.get('current_pose')
    text = f"{status['state']}   {status['reason']}"
    if pose:
        text += f"    x {pose['x']:.2f}   y {pose['y']:.2f}   z {pose['z']:.2f} m"
    percent = status.get('valid_percent')
    latency = status.get('recent_end_to_end_p95_ms')
    percent = '—' if percent is None else f'{percent:.1f}%'
    latency = '—' if latency is None else f'{latency:.0f} ms'
    detail = (f"有效时间占比 {percent}    最长中断 {status.get('longest_invalid_s', 0):.1f} s    "
              f"配准端到端 P95 {latency}    有效位姿 {counts.get('poses', 0)}")
    return text, detail


def map_image():
    import cairo
    import numpy as np

    with PCD.open('rb') as stream:
        fields = {}
        for line in stream:
            key, _, value = line.decode('ascii').strip().partition(' ')
            fields[key] = value
            if key == 'DATA':
                break
        if fields.get('DATA') != 'binary' or fields.get('FIELDS') != 'x y z':
            raise ValueError('固定先验点云格式不符')
        offset = stream.tell()
    xyz = np.memmap(PCD, mode='r', dtype='<f4', offset=offset, shape=(int(fields['POINTS']), 3))
    low, high = xyz[:, :2].min(axis=0), xyz[:, :2].max(axis=0)
    sx, sy = (high-low).tolist()
    scale = min((WIDTH-2*MARGIN)/max(.1, sx), (HEIGHT-2*MARGIN)/max(.1, sy))
    cx, cy = (high+low)*.5

    def project(x, y):
        return WIDTH/2+(x-cx)*scale, HEIGHT/2-(y-cy)*scale

    raster = np.zeros((HEIGHT, WIDTH), dtype=np.int32)
    for i in range(0, len(xyz), 100000):
        block = xyz[i:i+100000]
        x, y = project(block[:, 0], block[:, 1])
        np.add.at(raster, (y.astype(int), x.astype(int)), 1)
    tone = np.minimum(140, 30*np.log1p(raster)).astype(np.uint32)
    pixels = np.ascontiguousarray(((16+tone) << 16) | ((26+tone) << 8) | (34+tone))
    # Cairo 保留底层缓冲；坐标投影与按需绘制的轨迹共用同一比例。
    return cairo.ImageSurface.create_for_data(pixels, cairo.FORMAT_RGB24, WIDTH, HEIGHT), project, scale


def window(run):
    import gi
    gi.require_version('Gtk', '3.0')
    from gi.repository import GLib, Gtk

    surface, project, scale = map_image()
    window = Gtk.Window(title='R3.4 定位 · 第三轮 C 先验')
    window.connect('destroy', Gtk.main_quit)
    box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
    window.add(box)
    state, info = Gtk.Label(), Gtk.Label()
    box.pack_start(state, False, False, 6)
    box.pack_start(info, False, False, 0)
    canvas = Gtk.DrawingArea()
    canvas.set_size_request(WIDTH, HEIGHT)
    box.pack_start(canvas, True, True, 0)
    note = Gtk.Label(label='map_gravity · XY 俯视，+Y 向上    灰色为固定地图投影，蓝色为已发布轨迹，绿色为当前有效位置')
    box.pack_start(note, False, False, 6)
    points = []
    position = 0
    pose = None

    def refresh():
        nonlocal position, pose
        path = run / 'global_trajectory.csv'
        if path.exists():
            with path.open('rb') as stream:
                stream.seek(position)
                for raw in stream:
                    if not raw.endswith(b'\n'):
                        break
                    position += len(raw)
                    row = next(csv.reader([raw.decode().strip()]))
                    if row and row[0] != 'stamp_ns':
                        points.append(project(float(row[5]), float(row[6])))
        status = public_status(run)
        first, second = lines(status)
        state.set_text(first)
        info.set_text(second)
        pose = status.get('current_pose')
        canvas.queue_draw()
        return True

    def draw(widget, cr):
        factor = min(widget.get_allocated_width()/WIDTH, widget.get_allocated_height()/HEIGHT)
        cr.scale(factor, factor)
        cr.set_source_surface(surface, 0, 0)
        cr.paint()
        cr.set_source_rgb(.18, .78, .98)
        for x, y in points:
            cr.rectangle(x-1.2, y-1.2, 2.4, 2.4)
        cr.fill()
        if pose:
            x, y = project(pose['x'], pose['y'])
            qx, qy, qz, qw = (pose[k] for k in ('qx', 'qy', 'qz', 'qw'))
            yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
            cr.set_source_rgb(.39, 1., .42)
            cr.arc(x, y, 5, 0, 2*math.pi)
            cr.fill()
            cr.move_to(x, y)
            cr.line_to(x+17*math.cos(yaw), y-17*math.sin(yaw))
            cr.set_line_width(3)
            cr.stroke()
        cr.set_source_rgb(1., 1., 1.)
        cr.set_line_width(2)
        cr.move_to(14, HEIGHT-12)
        cr.rel_line_to(5*scale, 0)
        cr.stroke()
        cr.move_to(14, HEIGHT-18)
        cr.show_text('5 m')

    canvas.connect('draw', draw)
    refresh()
    GLib.timeout_add(250, refresh)
    window.show_all()
    Gtk.main()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', nargs='?', type=Path, default=LATEST)
    parser.add_argument('--text', action='store_true')
    parser.add_argument('--once', action='store_true')
    args = parser.parse_args()
    run = args.run.resolve(strict=True)
    if args.once or args.text or not os.environ.get('DISPLAY'):
        while True:
            print('   '.join(lines(public_status(run))), flush=True)
            if args.once:
                break
            time.sleep(1.)
    else:
        window(run)
