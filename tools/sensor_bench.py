#!/usr/bin/env python3
"""AO-Horizon Sensor Test: the window. One page per sensor type, in QGroundControl's calibration order
(Compass, Gyroscope, Accelerometer, Level Horizon, Airspeed), then Barometer and the external sensors
(GPS, rangefinder, power module). On each page: the live readings per chip, a "Set zero" button (the PX4
calibration QGC runs) where there is one, and a "Test" button that records for N seconds, compares with
the real value typed in, and writes a row per quantity to results.csv plus a PNG. The compass, gyro,
accel and level pages also draw the board in 3-D as the sensors say it lies.

  python3 tools/sensor_bench.py                 the board on USB
  python3 tools/sensor_bench.py --demo          no board: a simulated one (tools/fake_board.py)
  option: --out DIR         where results.csv, plots/ and the parameter backups go (default: here)
          --screenshot DIR  development: run a scripted demo, save a picture of every page, quit
          --screenshot DIR --look   the same pictures from the board on USB, read-only: no button is pressed

Needs GTK 3 through PyGObject (python3-gi, part of Ubuntu desktop) and matplotlib for the PNG files;
Linux only. All the measuring is in tools/sensor_link.py, which also runs from the command line.
"""
import math, os, signal, subprocess, sys, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sensor_link as sl  # noqa: E402
import sensor_test as st  # noqa: E402

try:
    import gi
    gi.require_version('Gtk', '3.0')
    gi.require_version('Gdk', '3.0')                        # GTK 4 is installed too: name the version of both
    gi.require_version('PangoCairo', '1.0')
    from gi.repository import Gtk, Gdk, GdkPixbuf, GLib, Pango, PangoCairo  # noqa: E402
except (ImportError, ValueError) as e:
    raise SystemExit('This window needs GTK 3 for Python (Ubuntu: sudo apt install python3-gi gir1.2-gtk-3.0). %s' % e)

V, H = Gtk.Orientation.VERTICAL, Gtk.Orientation.HORIZONTAL
NUM = dict(zip(sl.PAGES, '①②③④⑤⑥⑦⑧⑨'))
TARE = {'baro': 'Tare: ตั้งจุดศูนย์ความสูงตรงนี้', 'gps': 'Tare: ตั้งจุดอ้างอิงตำแหน่งตรงนี้'}        # zero kept in this program only
PART = {p['key']: '%s %s' % (p['ref'], p['chip']) for p in st.PARTS}
ZERO_TH = {'no': 'ยังไม่เคย set zero', 'stored': 'มีค่า set zero เก็บอยู่ในบอร์ด', 'this session': 'set zero แล้วในรอบนี้', 'tare': 'ตั้งจุด tare แล้ว',
           'offset only': 'บอร์ดมีแค่ offset ที่ PX4 ประมาณเอง (scale = 1): ยังไม่ได้ set zero แบบ 6 ท่า',
           'first fix': 'จุดอ้างอิง = fix แรกหลังเชื่อมต่อ'}
ZERO_NAME = {'mag': 'Compass calibration', 'gyro': 'Gyroscope calibration', 'accel': 'Accelerometer calibration',
             'level': 'Level Horizon calibration', 'airspeed': 'Airspeed calibration'}
HOWTO = {'mag': 'จับบอร์ดทีละท่าให้ครบ 6 ท่า แต่ละท่า: ถือนิ่งจน PX4 เห็นท่า แล้วหมุนรอบแกนตั้งช้า ๆ (ท่าละราว 7 วินาที) ทำให้ห่าง laptop และเหล็ก',
         'gyro': 'วางบอร์ดบนโต๊ะให้นิ่ง ห้ามแตะจนเสร็จ',
         'accel': 'วางบอร์ดนิ่งทีละท่าให้ครบ 6 ท่า (ราบ, คว่ำ, หัวลง, หัวขึ้น, ตะแคงซ้าย, ตะแคงขวา) PX4 รอได้ท่าละ 90 วินาที',
         'level': 'วางบอร์ดราบบนโต๊ะที่ได้ระดับจริง ค่าที่ได้คือศูนย์ของผิวที่วาง',
         'baro': 'barometer ไม่มีขั้น set zero ใน QGC (PX4 ต้องใช้ GPS) ปุ่มนี้ตั้งจุดศูนย์ความสูงในโปรแกรมเท่านั้น ไม่เขียนลงบอร์ด',
         'airspeed': 'ขั้นแรกบังลมที่ pitot ไว้ราว 10 วินาที (ห้ามมีลมเข้า) จากนั้นโปรแกรมจะบอกให้เป่าลมเข้าด้านหน้า pitot เพื่อเช็คว่าต่อท่อถูกด้าน',
         'gps': 'GPS ไม่มีขั้น set zero ปุ่มนี้ตั้งจุดอ้างอิงตำแหน่งในโปรแกรม (ค่าเฉลี่ย 5 วินาทีล่าสุด ไม่เขียนลงบอร์ด) ใช้วัดระยะที่ย้ายเสาอากาศ ต้องอยู่กลางแจ้ง',
         'range': 'ไม่มีขั้น set zero: หัน lidar ให้ตั้งฉากกับผนังหรือพื้น วัดระยะจริงด้วยตลับเมตร แล้วกรอกในช่อง ค่าจริง',
         'power': 'ไม่มีขั้น set zero: วัดแรงดันจริงที่ขั้วแบตด้วยมัลติมิเตอร์ (และกระแสด้วย clamp meter ถ้ามี) แล้วกรอกในช่อง ค่าจริง'}
# the same steps as pictures, and the one picture for "what to do now"
HOW_ICON = {'mag': '👉 วางตามรูป   →   ✋ นิ่ง   →   🔄 หมุน   →   ✅      ทำให้ครบ 6 รูป',
            'accel': '👉 วางตามรูป   →   ✋ นิ่ง   →   ✅      ทำให้ครบ 6 รูป',
            'gyro': '✋ วางนิ่งบนโต๊ะ   →   ✅', 'level': '✋ วางราบบนโต๊ะที่ได้ระดับ   →   ✅',
            'airspeed': '🤚 บังลมที่ pitot   →   💨 เป่าเข้าด้านหน้า   →   ✅',
            'baro': '📍 กดปุ่มเมื่อบอร์ดอยู่ที่ความสูงอ้างอิง', 'gps': '📍 กดปุ่มเมื่อเสาอากาศอยู่ที่จุดอ้างอิง',
            'range': '📏 วัดระยะจริงด้วยตลับเมตร   →   กรอก "ค่าจริง"   →   Test',
            'power': '🔋 วัดแรงดันจริงด้วยมัลติมิเตอร์   →   กรอก "ค่าจริง"   →   Test'}
STICKER = {'wait': ('⏳', 'รอสักครู่'), 'pose': ('👉', 'วางบอร์ดตามรูปที่มีเส้นประ'), 'still': ('✋', 'นิ่ง'), 'rotate': ('🔄', 'หมุนรอบแกนตั้ง'),
           'cover': ('🤚', 'บังลมที่ pitot'), 'blow': ('💨', 'เป่าเข้าด้านหน้า pitot'), 'done': ('✅', 'เสร็จ'), 'fail': ('❌', 'ไม่สำเร็จ')}
X_COL, Y_COL, Z_COL, V_COL = (0.925, 0.275, 0.278), (0.0, 0.541, 0.090), (0.145, 0.490, 0.878), (0.416, 0.298, 0.886)
CSS = b"""
.title { font-size: 17pt; font-weight: 700; }
.value { font-family: monospace; font-size: 12pt; }
.hint { font-size: 13pt; font-weight: 600; }
.sticker { font-size: 26pt; font-weight: 700; }
.how { font-size: 13pt; }
.dim { opacity: 0.65; }
.done { color: #008a17; font-weight: 600; }
.now { font-weight: 700; }
.warn { color: #b3261e; font-weight: 600; }
.demo { background-color: #f2a600; color: #191919; font-weight: 700; padding: 3px 10px; border-radius: 4px; }
"""


def label(text='', cls=None, xalign=0.0, wrap=False):
    w = Gtk.Label(label=text, xalign=xalign)
    if cls:
        for c in cls.split():
            w.get_style_context().add_class(c)
    if wrap:
        w.set_line_wrap(True)
        w.set_max_width_chars(70)
    return w


def frame(title, child):
    f = Gtk.Frame(label=' %s ' % title)
    child.set_property('margin', 10)
    f.add(child)
    return f


def table(cols, numeric):
    """A list view of text columns; `numeric` = the titles shown right-aligned in a monospace font."""
    store = Gtk.ListStore(*([str] * len(cols)))
    view = Gtk.TreeView(model=store)
    for i, name in enumerate(cols):
        r = Gtk.CellRendererText()
        if name in numeric:
            r.set_property('family', 'monospace')
            r.set_property('xalign', 1.0)
        c = Gtk.TreeViewColumn(name.replace('_', '__'), r, text=i)      # GTK reads a single "_" as a mnemonic
        c.set_resizable(True)
        view.append_column(c)
    view.append_column(Gtk.TreeViewColumn(''))               # takes the spare width, so the last real column stays narrow
    return store, view


NUMERIC = ('mean', 'sigma', 'n', 'Hz', 'ค่าจริง', 'error', '% error', '#')


class View3D(Gtk.DrawingArea):
    """The board drawn in 3-D as a page's sensors say it lies (sensor_link.Link.scene): a flat box with the
    silkscreen arrow on its top side (a cross on the bottom side), its body axes X nose / Y right / Z down,
    a horizon ring with north, one extra arrow (magnetic field, turn rate) and, as a dashed outline, a
    second attitude to compare with. World axes are north-east-down; the camera stands behind the board,
    a little to its right and above, so with the nose to the north the arrow points away from the viewer."""
    AZ, EL = -0.42, 0.52                                     # camera: turned 24 degrees, raised 30 degrees
    HX, HY, HZ = 1.0, 0.95, 0.07                            # half size of the board: nose, right, down

    def __init__(self, size=(350, 330), labels=True):
        super().__init__()
        self.scene, self.labels = None, labels
        self.set_size_request(*size)
        self.connect('draw', self.on_draw)

    def overlay(self, cr, w, h):
        pass

    def set_scene(self, scene):
        self.scene = scene
        self.queue_draw()

    def project(self, v, w, h):
        """World (north, east, down) -> (x, y on the widget, depth towards the viewer)."""
        ca, sa, ce, se = math.cos(self.AZ), math.sin(self.AZ), math.cos(self.EL), math.sin(self.EL)
        n, e, up = v[0] * ca + v[1] * sa, -v[0] * sa + v[1] * ca, -v[2]
        k = min(w, h) / 4.6
        return w / 2 + e * k, h * 0.47 - (up * ce + n * se) * k, up * se - n * ce

    def text(self, cr, x, y, s, rgb=(0.1, 0.1, 0.1), size=9, bold=False):
        lay = PangoCairo.create_layout(cr)
        lay.set_font_description(Pango.FontDescription('Sans %s%d' % ('Bold ' if bold else '', size)))
        lay.set_text(s, -1)
        cr.set_source_rgb(*rgb)
        cr.move_to(x, y)
        PangoCairo.show_layout(cr, lay)

    def path(self, cr, pts, close=False):
        cr.move_to(pts[0][0], pts[0][1])
        for q in pts[1:]:
            cr.line_to(q[0], q[1])
        if close:
            cr.close_path()

    def arrow(self, cr, w, h, tip, rgb, name, width=2.5):
        a, b = self.project([0.0, 0.0, 0.0], w, h), self.project(tip, w, h)
        cr.set_source_rgb(*rgb)
        cr.set_line_width(width)
        self.path(cr, [a, b])
        cr.stroke()
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d > 6:
            ux, uy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
            self.path(cr, [b, (b[0] - 9 * ux + 4 * uy, b[1] - 9 * uy - 4 * ux), (b[0] - 9 * ux - 4 * uy, b[1] - 9 * uy + 4 * ux)], True)
            cr.fill()
        if name:
            self.text(cr, b[0] + 5, b[1] - 8, name, rgb, 9, True)

    def on_draw(self, _w, cr):
        w, h, sc = self.get_allocated_width(), self.get_allocated_height(), self.scene
        cr.set_source_rgb(1, 1, 1)
        cr.paint()
        if not sc or not (sc['R'] or sc['ghost']):
            self.text(cr, 14, h / 2 - 8, 'รอค่าจาก sensor…', (0.4, 0.4, 0.4), 10)
            return False
        R = sc['R']
        body = lambda p: self.project(sl.mv(R, p), w, h)
        # horizon ring with north; the far half now, the near half after the board
        ring = [(1.95 * math.cos(a), 1.95 * math.sin(a), 0.0) for a in [math.radians(7.5 * i) for i in range(49)]]
        pr = [self.project(p, w, h) for p in ring]

        def half(near):
            cr.set_source_rgb(0.76, 0.76, 0.76)
            cr.set_line_width(1.2)
            for a, b in zip(pr, pr[1:]):
                if ((a[2] + b[2]) / 2 > 0) == near:
                    self.path(cr, [a, b])
                    cr.stroke()
        half(False)
        nt = self.project((2.2, 0.0, 0.0), w, h)
        if self.labels:
            self.text(cr, nt[0] - 5, nt[1] - 8, 'N', (0.4, 0.4, 0.4), 10, True)
            for name, p in (('E', (0.0, 2.2, 0.0)), ('S', (-2.2, 0.0, 0.0)), ('W', (0.0, -2.2, 0.0))):
                q = self.project(p, w, h)
                self.text(cr, q[0] - 4, q[1] - 7, name, (0.6, 0.6, 0.6), 8)
        # arrows: those pointing away from the viewer first (the board then hides their near end)
        arrows = []
        if R and self.labels:
            arrows = [(sl.mv(R, (1.75, 0, 0)), X_COL, 'X หัว'), (sl.mv(R, (0, 1.6, 0)), Y_COL, 'Y ขวา'), (sl.mv(R, (0, 0, 1.25)), Z_COL, 'Z ล่าง')]
        elif R:                                             # a small picture: nose (red) and right edge (green), no names
            arrows = [(sl.mv(R, (1.9, 0, 0)), X_COL, ''), (sl.mv(R, (0, 1.75, 0)), Y_COL, '')]
        for tip, rgb, name in arrows:
            if self.project(tip, w, h)[2] <= 0:
                self.arrow(cr, w, h, tip, rgb, name)
        if R:
            x, y, z = self.HX, self.HY, self.HZ
            faces = [((0, 0, -1), [(x, y, -z), (x, -y, -z), (-x, -y, -z), (-x, y, -z)], (0.12, 0.55, 0.33)),      # top: solder mask green
                     ((0, 0, 1), [(x, y, z), (-x, y, z), (-x, -y, z), (x, -y, z)], (0.22, 0.30, 0.36)),          # bottom
                     ((1, 0, 0), [(x, y, -z), (x, y, z), (x, -y, z), (x, -y, -z)], (0.93, 0.28, 0.28)),          # nose edge
                     ((-1, 0, 0), [(-x, y, -z), (-x, -y, -z), (-x, -y, z), (-x, y, z)], (0.62, 0.55, 0.36)),
                     ((0, 1, 0), [(x, y, -z), (-x, y, -z), (-x, y, z), (x, y, z)], (0.62, 0.55, 0.36)),
                     ((0, -1, 0), [(x, -y, -z), (x, -y, z), (-x, -y, z), (-x, -y, -z)], (0.62, 0.55, 0.36))]
            for normal, quad, rgb in faces:
                nw = sl.mv(R, normal)
                if self.project(nw, w, h)[2] <= 0:           # faces away from the viewer
                    continue
                shade = 0.82 + 0.18 * max(0.0, -nw[2])       # lit from above
                cr.set_source_rgb(*[c * shade for c in rgb])
                self.path(cr, [body(q) for q in quad], True)
                cr.fill_preserve()
                cr.set_source_rgb(1, 1, 1)
                cr.set_line_width(1.0)
                cr.stroke()
                cr.set_source_rgb(1, 1, 1)
                cr.set_line_width(2.2)
                if normal == (0, 0, -1):                     # the silkscreen arrow
                    e = -z - 0.001
                    self.path(cr, [body((-0.55, 0, e)), body((0.6, 0, e))])
                    cr.stroke()
                    self.path(cr, [body((0.78, 0, e)), body((0.45, 0.2, e)), body((0.45, -0.2, e))], True)
                    cr.fill()
                elif normal == (0, 0, 1):                    # bottom side: a cross
                    for a, b in (((-0.5, -0.5, z), (0.5, 0.5, z)), ((-0.5, 0.5, z), (0.5, -0.5, z))):
                        self.path(cr, [body(a), body(b)])
                        cr.stroke()
        half(True)
        for tip, rgb, name in arrows:
            if self.project(tip, w, h)[2] > 0:
                self.arrow(cr, w, h, tip, rgb, name)
        if sc.get('vec') and sc['vec'][2] > 0.02:            # the measured vector: always on top, it is what the page is about
            name, v, length = sc['vec']
            self.arrow(cr, w, h, [c * 1.85 * length for c in v], V_COL, name, 3.0)
        G = sc.get('ghost')
        if G:                                                # the second attitude: outline of the top side and its nose line
            x, y, z = self.HX, self.HY, -self.HZ
            cr.set_source_rgb(0.2, 0.2, 0.2)
            cr.set_line_width(1.6)
            cr.set_dash([5, 4])
            self.path(cr, [self.project(sl.mv(G, q), w, h) for q in ((x, y, z), (x, -y, z), (-x, -y, z), (-x, y, z))], True)
            cr.stroke()
            self.path(cr, [self.project(sl.mv(G, q), w, h) for q in ((0, 0, z), (1.45, 0, z))])
            cr.stroke()
            cr.set_dash([])
        if self.labels:
            self.text(cr, 8, 6, 'ทึบ: %s' % sc['src'] if R else '', (0.1, 0.1, 0.1), 9, True)
            if G:
                self.text(cr, 8, 22, 'เส้นประ: %s' % sc['ghost_src'], (0.3, 0.3, 0.3), 9)
            for i, line in enumerate(sc['lines'][-4:]):
                self.text(cr, 8, h - 16 * (len(sc['lines'][-4:]) - i) - 4, line, (0.15, 0.15, 0.15), 9)
        self.overlay(cr, w, h)
        return False


class PoseTile(View3D):
    """One of the six calibration poses as a picture, with its state drawn on it instead of written:
    green frame and tick = done, blue frame = the pose PX4 is measuring (with a turning arrow while the
    compass wants the board turned), dashed blue = do this one next, orange = the board is in this pose now."""
    POSE = {'down': (0, 0, -1), 'up': (0, 0, 1), 'front': (-1, 0, 0), 'back': (1, 0, 0), 'left': (0, 1, 0), 'right': (0, -1, 0)}
    SHORT = {'down': 'ราบ', 'up': 'คว่ำ', 'front': 'หัวลง', 'back': 'หัวขึ้น', 'left': 'ซ้ายลง', 'right': 'ขวาลง'}
    GREEN, BLUE, ORANGE = (0.0, 0.541, 0.090), (0.145, 0.490, 0.878), (0.957, 0.447, 0.188)

    def __init__(self, side):
        super().__init__(size=(150, 118), labels=False)
        self.scene = dict(R=sl.from_gravity([c * sl.G for c in self.POSE[side]]), src='', ghost=None, ghost_src='', vec=None, lines=[])
        self.side, self.state = side, {}

    def set_state(self, **kw):
        if kw != self.state:
            self.state = kw
            self.queue_draw()

    def overlay(self, cr, w, h):
        s = self.state
        rgb, width, dash = ((self.GREEN, 5, None) if s.get('done') else (self.BLUE, 5, None) if s.get('current') else
                            (self.BLUE, 2.5, [7, 5]) if s.get('next') else (self.ORANGE, 3, None) if s.get('here') else ((0.82, 0.82, 0.82), 1, None))
        cr.set_source_rgb(*rgb)
        cr.set_line_width(width)
        cr.set_dash(dash or [])
        cr.rectangle(width / 2, width / 2, w - width, h - width)
        cr.stroke()
        cr.set_dash([])
        if s.get('rotate'):                                 # turn the board about the vertical: an arrow along the horizon ring
            arc = [self.project((2.25 * math.cos(a), 2.25 * math.sin(a), 0.0), w, h) for a in [math.radians(200 + 5 * i) for i in range(45)]]
            cr.set_source_rgb(*self.BLUE)
            cr.set_line_width(4)
            self.path(cr, arc)
            cr.stroke()
            (x1, y1, _), (x0, y0, _) = arc[-1], arc[-4]
            d = math.hypot(x1 - x0, y1 - y0) or 1.0
            ux, uy = (x1 - x0) / d, (y1 - y0) / d
            self.path(cr, [(x1 + 9 * ux, y1 + 9 * uy), (x1 - 7 * uy, y1 + 7 * ux), (x1 + 7 * uy, y1 - 7 * ux)], True)
            cr.fill()
        if s.get('done'):                                   # a tick in a green disc
            cr.set_source_rgb(*self.GREEN)
            cr.arc(w - 22, 22, 14, 0, 2 * math.pi)
            cr.fill()
            cr.set_source_rgb(1, 1, 1)
            cr.set_line_width(3.5)
            self.path(cr, [(w - 29, 22), (w - 24, 28), (w - 15, 16)])
            cr.stroke()
        elif s.get('here'):                                 # the board is in this pose now
            cr.set_source_rgb(*self.ORANGE)
            cr.arc(16, 16, 7, 0, 2 * math.pi)
            cr.fill()


class Page:
    COLS = ['chip', 'ปริมาณ', 'หน่วย', 'mean', 'sigma', 'n', 'Hz', 'ค่าจริง', 'error', '% error']

    def __init__(self, app, page):
        self.app, self.page = app, page
        self.test, self.turn_t0, self.saving, self.chips_shown, self.cells = None, None, False, None, {}
        box = Gtk.Box(orientation=V, spacing=12)
        box.set_property('margin', 16)
        head = Gtk.Box(orientation=H, spacing=12)
        head.pack_start(label('%s %s' % (NUM[page], sl.PAGE_TITLE[page]), 'title'), False, False, 0)
        self.zero_state = label('', 'dim', 1.0)
        head.pack_end(self.zero_state, False, False, 0)
        box.pack_start(head, False, False, 0)
        self.missing = label('', 'warn', wrap=True)
        box.pack_start(self.missing, False, False, 0)
        self.enable_btn = None
        if page in sl.ENABLE:                               # PX4 starts this driver only when a parameter says so
            self.enable_btn = Gtk.Button(label='เปิด driver: ตั้ง %s แล้ว reboot บอร์ด' % ', '.join('%s = %d' % x for x in sl.ENABLE[page][0]))
            self.enable_btn.set_halign(Gtk.Align.START)
            self.enable_btn.set_no_show_all(True)
            self.enable_btn.connect('clicked', lambda *_: self.on_enable())
            box.pack_start(self.enable_btn, False, False, 0)

        self.live = Gtk.Grid(column_spacing=28, row_spacing=3)
        box.pack_start(frame('ค่าที่อ่านได้ตอนนี้ (ค่าเฉลี่ย 3 วินาที ± sigma)', self.live), False, False, 0)

        z = Gtk.Box(orientation=V, spacing=8)
        row = Gtk.Box(orientation=H, spacing=10)
        self.zero_btn = None
        if page in sl.CAL or page in TARE:
            self.zero_btn = Gtk.Button(label='Set zero: ' + ZERO_NAME[page] if page in sl.CAL else TARE[page])
            self.zero_btn.get_style_context().add_class('suggested-action')
            self.zero_btn.connect('clicked', lambda *_: self.on_zero())
            row.pack_start(self.zero_btn, False, False, 0)
        self.cancel_btn = Gtk.Button(label='ยกเลิก')
        self.cancel_btn.connect('clicked', lambda *_: self.app.link and self.app.link.cancel_cal())
        self.cancel_btn.set_no_show_all(True)
        row.pack_start(self.cancel_btn, False, False, 0)
        if page == 'baro':
            row.pack_start(label('อุณหภูมิห้อง (°C)'), False, False, 0)
            self.room = Gtk.SpinButton.new_with_range(0, 50, 0.5)
            self.room.set_value(30.0)
            row.pack_start(self.room, False, False, 0)
        z.pack_start(row, False, False, 0)
        how = label(HOW_ICON[page], 'how', wrap=True)       # the steps as pictures; the sentence is the tooltip
        how.set_tooltip_text(HOWTO[page])
        z.pack_start(how, False, False, 0)
        self.sticker = label('', 'sticker')                 # what to do now: one picture and a word
        z.pack_start(self.sticker, False, False, 0)
        self.bar = Gtk.ProgressBar()
        self.sides = {}
        if page in sl.CAL:
            z.pack_start(self.bar, False, False, 0)
        if page in ('mag', 'accel'):
            g = Gtk.Grid(column_spacing=10, row_spacing=4)
            for i, s in enumerate(sl.SIDES):
                self.sides[s] = PoseTile(s)
                g.attach(self.sides[s], i % 3, 2 * (i // 3), 1, 1)
                g.attach(label(PoseTile.SHORT[s], 'dim', 0.5), i % 3, 2 * (i // 3) + 1, 1, 1)
            z.pack_start(g, False, False, 0)
            z.pack_start(label('กรอบเขียว ✔ = เสร็จ    กรอบน้ำเงิน = กำลังวัดท่านี้    เส้นประ = ทำท่านี้ต่อ    จุดส้ม = บอร์ดอยู่ท่านี้ตอนนี้\n'
                               'ลูกศรแดง = หัวบอร์ด (ลูกศรบนบอร์ด)    ลูกศรเขียว = ขอบขวา    หน้าเขียว = ด้าน top    หน้าเข้มมีกากบาท = ด้านล่าง', 'dim', wrap=True),
                         False, False, 0)
        self.hint = label('', 'dim', wrap=True)             # the detail in words, small
        z.pack_start(self.hint, False, False, 0)
        self.changed = label('', 'dim', wrap=True)
        self.changed.set_selectable(True)
        z.pack_start(self.changed, False, False, 0)
        zf = frame('Set zero' if page in sl.CAL else 'Tare (ในโปรแกรม)' if page in TARE else 'วิธีวัด', z)
        self.view = None
        if page in ('mag', 'gyro', 'accel', 'level'):       # the picture sits beside the calibration it helps with
            self.view = View3D()
            f = Gtk.Frame(label=' ภาพ 3D: บอร์ดตามที่ sensor อ่านได้ ')
            self.view.set_property('margin', 6)
            f.add(self.view)
            mid = Gtk.Box(orientation=H, spacing=12)
            mid.pack_start(zf, True, True, 0)
            mid.pack_start(f, False, False, 0)
            box.pack_start(mid, False, False, 0)
        else:
            box.pack_start(zf, False, False, 0)

        t = Gtk.Grid(column_spacing=10, row_spacing=8)
        self.qty = Gtk.ComboBoxText()
        for key, lab, unit, _ in sl.QTY[page]:
            self.qty.append(key, '%s  [%s]' % (lab, unit))
        self.qty.set_active(0)
        self.cond = Gtk.Entry(placeholder_text='เช่น วางราบ / เอียง 30° / ยกสูง 1 m', width_chars=26)
        self.ref = Gtk.Entry(placeholder_text='เว้นว่างได้', width_chars=12)
        self.secs = Gtk.SpinButton.new_with_range(1, 300, 1)
        self.secs.set_value(10)
        self.test_btn = Gtk.Button(label='Test: บันทึกค่า')
        self.test_btn.get_style_context().add_class('suggested-action')
        self.test_btn.connect('clicked', lambda *_: self.start_test())
        for i, (name, w) in enumerate((('ปริมาณที่เทียบ', self.qty), ('เงื่อนไข', self.cond), ('ค่าจริง', self.ref), ('เวลา (s)', self.secs))):
            t.attach(label(name, 'dim'), i, 0, 1, 1)
            t.attach(w, i, 1, 1, 1)
        t.attach(self.test_btn, 4, 1, 1, 1)
        if page == 'gyro':                                  # the rotation test: an angle, not a mean
            self.tqty = Gtk.ComboBoxText()
            for key, lab, unit, _ in sl.TURN_QTY:
                self.tqty.append(key, '%s  [%s]' % (lab, unit))
            self.tqty.set_active_id('angle_z')
            self.tref = Gtk.Entry(placeholder_text='เช่น 90', width_chars=12)
            self.turn_btn = Gtk.Button(label='เริ่มหมุน')
            self.turn_btn.connect('clicked', lambda *_: self.on_turn())
            t.attach(label('ทดสอบการหมุน: กด เริ่ม → วางนิ่ง 2 วินาที → หมุนรอบแกนเดียวตามมุมที่รู้ค่า → วางนิ่ง → กด หยุด', 'dim'), 0, 2, 5, 1)
            t.attach(self.tqty, 0, 3, 1, 1)
            t.attach(label('ใช้ช่อง เงื่อนไข ด้านบน', 'dim'), 1, 3, 1, 1)
            t.attach(self.tref, 2, 3, 1, 1)
            t.attach(self.turn_btn, 4, 3, 1, 1)
        self.rec = Gtk.ProgressBar()
        t.attach(self.rec, 0, 4, 5, 1)
        self.note = label('', 'dim', wrap=True)
        t.attach(self.note, 0, 5, 5, 1)
        box.pack_start(frame('Test', t), False, False, 0)

        res = Gtk.Box(orientation=V, spacing=8)
        self.image = Gtk.Image()
        res.pack_start(self.image, False, False, 0)
        self.store, view = table(self.COLS, NUMERIC)
        res.pack_start(view, False, False, 0)
        box.pack_start(frame('ผลของ test ล่าสุด', res), False, False, 0)
        self.widget = Gtk.ScrolledWindow()
        self.widget.set_policy(Gtk.PolicyType.AUTOMATIC, Gtk.PolicyType.AUTOMATIC)
        self.widget.add(box)

    # ---- live table
    def build_live(self, chips):
        for c in self.live.get_children():
            self.live.remove(c)
        self.cells = {}
        self.live.attach(label('ปริมาณ', 'dim'), 0, 0, 1, 1)
        for j, chip in enumerate(chips):
            self.live.attach(label('%s\n%s' % (chip, PART.get(chip) or sl.CHIP_NOTE.get(chip, '')), 'dim', 1.0), j + 1, 0, 1, 1)
        for i, (key, lab, unit, d) in enumerate(sl.QTY[self.page]):
            self.live.attach(label('%s  [%s]' % (lab, unit)), 0, i + 1, 1, 1)
            for j, chip in enumerate(chips):
                w = label('–', 'value', 1.0)
                self.cells[(chip, key)] = (w, d)
                self.live.attach(w, j + 1, i + 1, 1, 1)
        self.live.show_all()

    def update(self, link, now):
        chips = link.chips(self.page)
        if chips != self.chips_shown:
            self.chips_shown = chips
            self.build_live(chips)
        live = link.live(self.page)
        for (chip, key), (w, d) in self.cells.items():
            v = live.get((chip, key))
            w.set_text('–' if v is None else '%.*f%s' % (d, v[1], ' ± %.*f' % (d + 1, v[2]) if v[2] == v[2] else ''))
        text = '' if chips else 'PX4 ยังไม่ส่งค่าของ sensor หน้านี้ (ถ้ารอเกิน 5 วินาทีแล้วยังว่าง = PX4 ไม่เห็น sensor: ดูแถบด้านบน)'
        if self.enable_btn is not None:
            off = not chips and link.driver_off(self.page)
            self.enable_btn.set_visible(off and self.app.busy_until < now)
            if off:
                text = 'driver ของ %s ยังปิดอยู่ในบอร์ด: เสียบ sensor แล้วกดปุ่มข้างล่าง' % sl.ENABLE[self.page][1]
            elif not chips:
                text = 'PX4 ยังไม่อ่าน sensor ของหน้านี้: ดูหน้า "ตรวจ port ภายนอก" ว่ามีอุปกรณ์ตอบบนสายไหม ถ้าเพิ่งเสียบให้ reboot บอร์ด'
        elif not chips and self.page in sl.EXTERNAL:
            text = 'PX4 ยังไม่เห็น sensor ภายนอกของหน้านี้: เสียบเข้า port แล้ว reboot บอร์ด (driver เริ่มตอน boot)'
        self.missing.set_text(text)
        self.zero_state.set_text(ZERO_TH.get(link.zero_state(self.page), ''))
        c = link.calstate
        busy = c is not None and c['state'] in ('prepare', 'sent', 'running')
        mine = c is not None and c['page'] == self.page
        idle = bool(chips) and not busy and self.test is None and self.turn_t0 is None and not self.saving
        if self.zero_btn is not None:
            self.zero_btn.set_sensitive(idle)
        self.test_btn.set_sensitive(idle)
        self.cancel_btn.set_visible(mine and busy)
        if self.page == 'gyro':
            self.turn_btn.set_sensitive(bool(chips) and not busy and self.test is None and not self.saving)
        if self.page == 'baro':
            link.room_c = self.room.get_value()
        phase = sl.cal_phase(c) if mine else None
        here = link.pose_now() if self.sides else None
        nxt = next((s for s in sl.SIDES if s not in c['done']), None) if mine and busy else None
        for s, w in self.sides.items():
            done = mine and s in c['done']
            cur = mine and busy and s == c.get('side')
            w.set_state(done=done, current=cur, rotate=cur and phase == 'rotate', here=s == here,
                        next=mine and busy and not c.get('side') and s == (here if here and here not in c['done'] else nxt))
        if mine:
            self.sticker.set_text('%s  %s' % STICKER[phase])
            self.hint.set_text(c['msg'])
            self.bar.set_fraction(c['progress'] / 100.0)
            if 'changed' in c:
                self.changed.set_text('parameter ที่เปลี่ยน (%d): %s%s' % (len(c['changed']), '   '.join(c['changed'][:12]),
                                                                    '   (ค่าเดิมสำรองไว้ที่ %s)' % os.path.basename(self.app.session.backup or '')))
        if self.test is not None:
            frac = (now - self.test['t0']) / self.test['secs']
            self.rec.set_fraction(min(frac, 1.0))
            self.note.set_text('กำลังบันทึก… อย่าขยับบอร์ด (%.0f / %.0f s)' % (min(now - self.test['t0'], self.test['secs']), self.test['secs']))
            if frac >= 1.0:
                tst, self.test = self.test, None
                self.finish(link.collect(self.page, tst['t0'], tst['t0'] + tst['secs']), tst)
        elif self.turn_t0 is not None:
            self.rec.pulse()
            dt = now - self.turn_t0
            self.note.set_text('วางนิ่งไว้ก่อน… %.1f s' % dt if dt < 2.0 else 'หมุนได้แล้ว (%.1f s): หมุนเสร็จวางนิ่ง แล้วกด หยุด' % dt)

    # ---- buttons
    def number(self, entry):
        text = entry.get_text().strip().replace(',', '.')
        if not text:
            return None
        try:
            return float(text)
        except ValueError:
            self.note.set_text('ค่าจริง "%s" ไม่ใช่ตัวเลข: ไม่ได้เริ่ม test' % text)
            raise

    def on_zero(self, ask=True):
        link = self.app.link
        if link is None or not link.alive():
            return
        if self.page == 'baro':
            got = link.set_tare()
            self.hint.set_text('ตั้งจุด tare แล้ว: %s' % '   '.join('%s %.3f hPa' % (k, v / 100.0) for k, v in sorted(got.items()))
                               if got else 'ยังไม่มีค่า barometer ให้ tare')
            return
        if self.page == 'gps':
            got = link.set_tare('gps')
            self.hint.set_text('ตั้งจุดอ้างอิงแล้ว: lat %.7f  lon %.7f (เฉลี่ย 5 วินาที)' % got[:2] if got else 'ยังไม่มี fix ให้ตั้งจุดอ้างอิง')
            return
        if self.page not in sl.CAL:
            return
        if ask:
            imu = link.seen.get('IMU1') or link.seen.get('IMU2')
            there = {'mag': link.seen.get('MAG') or link.has('extmag'), 'gyro': imu, 'accel': imu, 'level': imu}
            before = [sl.PAGE_TITLE[p] for p in sl.PAGES[:sl.PAGES.index(self.page)] if there.get(p) and link.zero_state(p) in ('no', 'offset only')]
            text = ('Set zero จะเขียนค่า calibration ใหม่ลง flash ของบอร์ด ค่าเดิมจะถูกสำรองเป็นไฟล์ในโฟลเดอร์ผลลัพธ์ก่อน'
                    + ('\n\nลำดับของ QGroundControl: ยังไม่ได้ set zero %s มาก่อน' % ', '.join(before) if before else ''))
            d = Gtk.MessageDialog(transient_for=self.app.win, modal=True, message_type=Gtk.MessageType.QUESTION,
                                  buttons=Gtk.ButtonsType.OK_CANCEL, text='เริ่ม %s?' % ZERO_NAME[self.page])
            d.format_secondary_text(text)
            ok = d.run() == Gtk.ResponseType.OK
            d.destroy()
            if not ok:
                return
        self.changed.set_text('')
        self.bar.set_fraction(0.0)
        link.start_cal(self.page)

    def on_enable(self):
        link = self.app.link
        if link is None or not link.alive():
            return
        pairs, what = sl.ENABLE[self.page]
        d = Gtk.MessageDialog(transient_for=self.app.win, modal=True, message_type=Gtk.MessageType.QUESTION,
                              buttons=Gtk.ButtonsType.OK_CANCEL, text='ตั้ง %s แล้ว reboot บอร์ด?' % ', '.join('%s = %d' % x for x in pairs))
        d.format_secondary_text('PX4 จะเริ่ม driver ของ %s ตอน boot ครั้งถัดไป เป็นการเปลี่ยน parameter ในบอร์ดแบบถาวร '
                                '(ตั้งกลับได้ใน QGroundControl) โปรแกรมจะเชื่อมต่อใหม่เองในราว 15 วินาที' % what)
        ok = d.run() == Gtk.ResponseType.OK
        d.destroy()
        if ok:
            self.enable(link)

    def enable(self, link):
        self.app.busy_until = time.time() + 25.0

        def work():
            try:
                link.enable_driver(self.page)
            except Exception as e:
                GLib.idle_add(self.note.set_text, 'เปิด driver ไม่สำเร็จ: %s' % e)
        threading.Thread(target=work, daemon=True).start()

    def start_test(self, secs=None):
        link = self.app.link
        if link is None or not link.alive():
            return
        try:
            ref = self.number(self.ref)
        except ValueError:
            return
        self.test = dict(t0=time.time(), secs=float(secs or self.secs.get_value()), qty=self.qty.get_active_id(), ref=ref,
                         cond=self.cond.get_text().strip(), final=False)

    def on_turn(self):
        link = self.app.link
        if link is None or not link.alive():
            return
        if self.turn_t0 is None:
            try:
                self.number(self.tref)
            except ValueError:
                return
            link.turn_start()
            self.turn_t0 = time.time()
            self.turn_btn.set_label('หยุด')
        else:
            data, took, still = link.turn_stop()
            self.turn_t0 = None
            self.turn_btn.set_label('เริ่มหมุน')
            self.finish(data, dict(secs=took, qty=self.tqty.get_active_id(), ref=self.number(self.tref), cond=self.cond.get_text().strip(),
                                   final=True, warn='' if still else '  ⚠ บอร์ดไม่นิ่งใน %.1f วินาทีแรก จึงไม่ได้หัก drift ของ gyro: ควรทำซ้ำ' % sl.STILL_S))

    def finish(self, data, tst):
        self.saving = True
        self.rec.set_fraction(1.0)
        self.note.set_text('กำลังเขียนไฟล์…')
        zero = self.app.link.zero_state('gyro' if tst['final'] else self.page)

        def work():
            try:
                rows, png = self.app.session.save_test(self.page, data, tst['secs'], tst['qty'], tst['ref'], tst['cond'], zero, tst['final'])
                GLib.idle_add(self.show, rows, png, tst, None)
            except Exception as e:                          # a full disk, a file open in another program
                GLib.idle_add(self.show, [], None, tst, str(e))
        threading.Thread(target=work, daemon=True).start()

    def show(self, rows, png, tst, error):
        self.saving = False
        self.rec.set_fraction(0.0)
        self.store.clear()
        if error or not rows:
            self.note.set_text('บันทึกไม่สำเร็จ: %s' % (error or 'ไม่มีค่าจาก sensor ในช่วงที่ test'))
            return False
        for r in sorted(rows, key=lambda r: r['quantity'] != tst['qty']):
            self.store.append([r['chip'], sl.label_of(self.page, r['quantity']), r['unit'], r['mean'], r['std'], r['n'], r['rate_hz'],
                               r['reference'], r['error'], r['error_pct']])
        if png:
            try:
                self.image.set_from_pixbuf(GdkPixbuf.Pixbuf.new_from_file_at_scale(png, 700, -1, True))
            except GLib.Error:
                self.image.clear()
        else:
            self.image.clear()
        self.note.set_text('test #%s บันทึกแล้ว: %d แถวใน results.csv%s%s' % (
            rows[0]['test_no'], len(rows), ('  กราฟ %s' % os.path.basename(png)) if png else '  (ไม่มีกราฟ: ไม่ได้เลือกปริมาณ หรือไม่มี matplotlib)',
            tst.get('warn', '')))
        self.app.refresh_results()
        GLib.timeout_add(150, self.to_result)
        return False

    def to_result(self):
        adj = self.widget.get_vadjustment()
        adj.set_value(adj.get_upper() - adj.get_page_size())
        return False


class App:
    RCOLS = ['time', 'test_no', 'sensor', 'chip', 'quantity', 'unit', 'condition', 'mean', 'std', 'n', 'reference', 'error', 'error_pct', 'zero_set']
    RTITLE = ['เวลา', '#', 'sensor', 'chip', 'ปริมาณ', 'หน่วย', 'เงื่อนไข', 'mean', 'sigma', 'n', 'ค่าจริง', 'error', '% error', 'set zero']

    def __init__(self, out, demo=False, shot=None, look=False):
        self.session, self.demo, self.shot, self.look = sl.Session(out), demo, shot, look
        self.link, self.fake, self.connecting, self.conn_error, self.retry_t, self.busy_until = None, None, False, '', 0.0, 0.0
        prov = Gtk.CssProvider()
        prov.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), prov, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
        root = Gtk.Box(orientation=V)
        top = Gtk.Box(orientation=H, spacing=10)
        top.set_property('margin', 8)
        self.demo_tag = label('DEMO: บอร์ดจำลอง ไม่ใช่ค่าจากบอร์ดจริง', 'demo')
        self.demo_tag.set_no_show_all(True)
        top.pack_start(self.demo_tag, False, False, 0)
        self.status = label('', wrap=True)
        self.status.set_selectable(True)
        top.pack_start(self.status, True, True, 0)
        for text, fn in (('เปิดโฟลเดอร์ผลลัพธ์', lambda *_: subprocess.Popen(['xdg-open', self.session.out])),
                         ('เชื่อมต่อบอร์ด', lambda *_: self.connect(False)), ('โหมด demo', lambda *_: self.connect(True))):
            b = Gtk.Button(label=text)
            b.connect('clicked', fn)
            top.pack_end(b, False, False, 0)
        root.pack_start(top, False, False, 0)
        root.pack_start(Gtk.Separator(), False, False, 0)
        body = Gtk.Box(orientation=H)
        self.stack = Gtk.Stack()
        side = Gtk.StackSidebar()
        side.set_stack(self.stack)
        side.set_size_request(190, -1)
        body.pack_start(side, False, False, 0)
        body.pack_start(Gtk.Separator(orientation=V), False, False, 0)
        body.pack_start(self.stack, True, True, 0)
        root.pack_start(body, True, True, 0)
        self.pages = {}
        for p in sl.PAGES:
            self.pages[p] = Page(self, p)
            self.stack.add_titled(self.pages[p].widget, p, '%s  %s' % (NUM[p], sl.PAGE_TITLE[p]))
        pb = Gtk.Box(orientation=V, spacing=10)
        pb.set_property('margin', 16)
        pb.pack_start(label('ตรวจ port ภายนอก', 'title'), False, False, 0)
        pb.pack_start(label('ดูว่ามีอุปกรณ์ตอบบนสายของแต่ละ port ไหม ไม่ว่า driver จะทำงานอยู่หรือไม่ (I2C scan และสถานะ UART ของ GPS) '
                            'ถ้าอุปกรณ์ตอบบนสายแต่ PX4 ยังไม่อ่านค่า บรรทัด → จะบอกว่าต้องทำอะไร', 'dim', wrap=True), False, False, 0)
        self.probe_btn = Gtk.Button(label='ตรวจอีกครั้ง')
        self.probe_btn.set_halign(Gtk.Align.START)
        self.probe_btn.connect('clicked', lambda *_: self.reprobe())
        pb.pack_start(self.probe_btn, False, False, 0)
        self.ports = label('', 'value', wrap=True)
        self.ports.set_selectable(True)
        pb.pack_start(self.ports, False, False, 0)
        self.stack.add_titled(pb, 'ports', 'ตรวจ port ภายนอก')
        rb = Gtk.Box(orientation=V, spacing=10)
        rb.set_property('margin', 16)
        rb.pack_start(label('ผลทั้งหมด', 'title'), False, False, 0)
        self.only_ref = Gtk.CheckButton(label='แสดงเฉพาะแถวที่กรอกค่าจริง (มี error)')
        self.only_ref.connect('toggled', lambda *_: self.refresh_results())
        rb.pack_start(self.only_ref, False, False, 0)
        self.where = label('', 'dim')
        self.where.set_selectable(True)
        rb.pack_start(self.where, False, False, 0)
        self.rstore, rview = table(self.RTITLE, NUMERIC)
        sw = Gtk.ScrolledWindow()
        sw.add(rview)
        rb.pack_start(sw, True, True, 0)
        self.stack.add_titled(rb, 'results', 'ผลทั้งหมด')
        if shot:
            self.win = Gtk.OffscreenWindow()
            root.set_size_request(1280, 1640)
        else:
            self.win = Gtk.Window(title='AO-Horizon Sensor Test')
            self.win.set_default_size(1280, 940)
            self.win.connect('destroy', lambda *_: self.quit())
        self.win.add(root)
        self.win.show_all()
        self.refresh_results()
        GLib.timeout_add(250, self.tick)
        GLib.timeout_add(100, self.fast)
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGINT, self.quit)
        self.connect(demo)
        if shot:
            self.steps = self.script()
            GLib.timeout_add(300, self.run_script)

    # ---- connection
    def connect(self, demo):
        if self.connecting:
            return
        self.connecting, self.demo, self.conn_error = True, demo, ''
        old, self.link = self.link, None
        self.demo_tag.set_visible(demo)

        def work():
            if old is not None:
                old.close()
            port = None
            try:
                if demo:
                    if self.fake is None or self.fake.poll() is not None:
                        self.fake = subprocess.Popen([sys.executable, '-u', os.path.join(HERE, 'fake_board.py'), '--tcp', '--scenario',
                                                      'external_all' if self.shot else 'external'],
                                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
                        self.fake_port = self.fake.stdout.readline().strip().split(' ', 1)[1]
                    port = self.fake_port
                elif os.environ.get('PORT'):
                    port = os.environ['PORT']
                link = sl.Link(port, self.session).open()
                GLib.idle_add(self.connected, link, '')
            except Exception as e:
                GLib.idle_add(self.connected, None, str(e))
        threading.Thread(target=work, daemon=True).start()

    def connected(self, link, error):
        self.link, self.conn_error, self.connecting, self.retry_t = link, error, False, time.time()
        return False

    def tick(self):
        now, link = time.time(), self.link
        if self.connecting:
            self.status.set_text('กำลังเชื่อมต่อ… (อ่าน sensor และค่า calibration ราว 5 วินาที)')
        elif link is None or not link.alive():
            why = self.conn_error if link is None else 'ขาดการเชื่อมต่อกับบอร์ด %s' % (link.error or '')
            self.status.set_text('✘ %s\nจะลองเชื่อมต่อใหม่เองทุก 5 วินาที' % (why or 'ยังไม่ได้เชื่อมต่อ'))
            if now - self.retry_t > 5.0 and not self.shot_done():
                self.retry_t = now
                self.connect(self.demo)
        else:
            seen = '   '.join('%s %s' % (p['key'], '✔' if link.seen.get(p['key']) else '✘ ไม่พบ') for p in st.PARTS)
            ext = '   '.join('%s %s' % (sl.EXT_NAME[k], '✔' if link.has(k) else '–') for k in sl.EXT_NAME)
            self.status.set_text('● %s   PX4 %s\nบนบอร์ด:   %s\nภายนอก:   %s%s' % (
                link.port, link.version, seen, ext, '' if link.cal.exact else '\nSENS_BOARD_ROT ไม่ใช่ 0: ค่า IMU หลัง set zero ในหน้านี้ไม่ได้หมุนตาม'))
            name = self.stack.get_visible_child_name()
            link.watch(name if name in self.pages else None)
            if name == 'ports':
                self.ports.set_text('\n'.join(link.ports_report()))
            for p, page in self.pages.items():
                if p == name or page.test is not None or page.turn_t0 is not None:
                    page.update(link, now)
        return True

    def reprobe(self):
        link = self.link
        if link is None or not link.alive():
            return
        self.probe_btn.set_sensitive(False)

        def work():
            try:
                link.probe()
            except Exception as e:
                link.log.append('probe: %s' % e)
            GLib.idle_add(self.probe_btn.set_sensitive, True)
        threading.Thread(target=work, daemon=True).start()

    def shot_done(self):
        return bool(self.shot) and getattr(self, 'finished', False)

    def fast(self):
        """10 times a second: the 3-D picture of the page on screen."""
        link, page = self.link, self.pages.get(self.stack.get_visible_child_name())
        if page is not None and page.view is not None:
            page.view.set_scene(link.scene(page.page) if link is not None and link.alive() else None)
        return True

    def refresh_results(self):
        self.rstore.clear()
        for r in reversed(self.session.rows):
            if not self.only_ref.get_active() or r.get('reference'):
                self.rstore.append([r.get(c, '') for c in self.RCOLS])
        self.where.set_text('%d แถว   ไฟล์: %s   กราฟ: %s' % (len(self.session.rows), self.session.csv, os.path.join(self.session.out, 'plots')))

    def quit(self, *_):
        if self.link is not None:
            self.link.close()
        if self.fake is not None and self.fake.poll() is None:
            self.fake.kill()                                # the simulated board this program started
        Gtk.main_quit()
        return False

    # ---- development: a scripted run on the simulated board, one picture per page
    def snap(self, name):
        while Gtk.events_pending():
            Gtk.main_iteration()
        self.win.get_pixbuf().savev(os.path.join(self.shot, name + '.png'), 'png', [], [])

    def script(self):
        wait = lambda cond, limit=60: (lambda t0=time.time(): (lambda: cond() or time.time() - t0 > limit))()
        yield wait(lambda: self.link is not None or self.conn_error)
        if self.link is None:
            print('could not connect: %s' % self.conn_error)
            return
        refs = {'mag': ('heading', 15.0, 'ชี้ทิศเหนือ'), 'gyro': ('x', 0.0, 'วางนิ่ง'), 'accel': ('roll', 0.0, 'วางราบ'),
                'level': ('pitch', 0.0, 'วางราบ'), 'baro': ('p', 1008.5, 'บนโต๊ะ'), 'airspeed': ('dp', 0.0, 'บังลม'),
                'gps': ('north', 0.0, 'เสาอากาศอยู่กับที่'), 'range': ('dist', 1.234, 'ผนังห่าง 1.234 m'), 'power': ('v', 16.05, 'แบต 4S')}
        for p in sl.PAGES:
            page = self.pages[p]
            self.stack.set_visible_child_name(p)
            t0 = time.time()
            yield lambda t0=t0: time.time() - t0 > (4.0 if self.look else 2.5)
            if self.look:                                   # a real board: look only
                self.snap(p)
                continue
            page.on_zero(ask=False)
            if p in ('mag', 'accel'):
                t0 = time.time()
                yield lambda t0=t0: time.time() - t0 > 2.4
                self.snap('%s_mid' % p)
            yield wait(lambda: p not in sl.CAL or (self.link.calstate['state'] not in ('prepare', 'sent', 'running') and 'changed' in self.link.calstate))
            if p in ('mag', 'accel'):
                self.snap('%s_zero' % p)
            q, ref, cond = refs[p]
            page.qty.set_active_id(q)
            page.ref.set_text(str(ref))
            page.cond.set_text(cond)
            page.start_test(3)
            yield wait(lambda: page.test is None and not page.saving)
            t0 = time.time()
            yield lambda t0=t0: time.time() - t0 > 0.8
            self.snap(p)
            if p == 'gyro':
                page.tref.set_text('90')
                page.cond.set_text('หมุน 90° ชนขอบฉาก')
                page.on_turn()
                t0 = time.time()
                yield lambda t0=t0: time.time() - t0 > 6.5
                page.on_turn()
                yield wait(lambda: not page.saving)
                t0 = time.time()
                yield lambda t0=t0: time.time() - t0 > 0.8
                self.snap('gyro_turn')
        for name in ('ports', 'results'):
            self.stack.set_visible_child_name(name)
            t0 = time.time()
            yield lambda t0=t0: time.time() - t0 > 0.8
            self.snap(name)

    def run_script(self):
        if getattr(self, 'cond', None) is None or self.cond():
            try:
                self.cond = next(self.steps)
            except StopIteration:
                self.finished = True
                self.quit()
                return False
        return True


def main():
    out = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else '.'
    shot = sys.argv[sys.argv.index('--screenshot') + 1] if '--screenshot' in sys.argv else None
    if shot:
        os.makedirs(shot, exist_ok=True)
    look = '--look' in sys.argv
    App(out, demo='--demo' in sys.argv or (bool(shot) and not look), shot=shot, look=look)
    Gtk.main()


if __name__ == '__main__':
    main()
