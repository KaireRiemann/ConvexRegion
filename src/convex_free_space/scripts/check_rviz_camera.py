"""Check standard RViz mouse controls on the smoke test's private Xvfb."""
import ctypes as C
import time
from PIL import ImageGrab, ImageChops, ImageStat


def check_camera(results, display_name=':88'):
    x = C.CDLL('libX11.so.6')
    xt = C.CDLL('libXtst.so.6')
    x.XOpenDisplay.argtypes = [C.c_char_p]
    x.XOpenDisplay.restype = C.c_void_p
    x.XFlush.argtypes = [C.c_void_p]
    x.XCloseDisplay.argtypes = [C.c_void_p]
    xt.XTestFakeMotionEvent.argtypes = [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_ulong]
    xt.XTestFakeButtonEvent.argtypes = [C.c_void_p, C.c_uint, C.c_int, C.c_ulong]
    display = x.XOpenDisplay(display_name.encode())
    assert display, 'Cannot connect to test display'

    def move(px, py):
        xt.XTestFakeMotionEvent(display, -1, px, py, 0)
        x.XFlush(display)
        time.sleep(.12)

    def button(number, down):
        xt.XTestFakeButtonEvent(display, number, down, 0)
        x.XFlush(display)
        time.sleep(.12)

    def screenshot():
        time.sleep(.6)
        return ImageGrab.grab(xdisplay=display_name)

    def changed(before, after, action):
        crop = (420, 180, 980, 700)  # Render area, excluding toolbars and docks.
        diff = ImageChops.difference(before.crop(crop), after.crop(crop))
        score = sum(ImageStat.Stat(diff).mean)
        assert score > 2, f'RViz {action} did not move the scene (difference={score})'
        after.save(results / f'camera_{action}.png')

    try:
        before = screenshot()
        # No tool shortcut is sent: dragging must work immediately after launch.
        for number, action in [(1, 'orbit'), (2, 'pan')]:
            move(650, 420)
            button(number, 1)
            for px, py in [(675, 435), (705, 450), (735, 465)]:
                move(px, py)
            button(number, 0)
            after = screenshot()
            changed(before, after, action)
            before = after
        for _ in range(3):
            button(4, 1)
            button(4, 0)
        after = screenshot()
        changed(before, after, 'zoom')
        print('RVIZ DEFAULT MOUSE ORBIT + PAN + ZOOM PASS', flush=True)
    finally:
        x.XCloseDisplay(display)
