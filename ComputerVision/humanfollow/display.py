"""Sizing the demo window to the screen."""
from __future__ import annotations

import sys

# Room for the window's title bar and borders (Windows 10/11 at 100% scaling).
WINDOW_CHROME_W, WINDOW_CHROME_H = 16, 40


def screen_work_area() -> tuple[int, int, int, int]:
    """(left, top, width, height) of the primary screen without the taskbar, in pixels."""
    if sys.platform == "win32":
        try:
            import ctypes
            from ctypes import wintypes
            try:   # real pixels on high-DPI screens, so the window is drawn sharp, not stretched
                ctypes.windll.shcore.SetProcessDpiAwareness(2)
            except Exception:  # noqa: BLE001
                ctypes.windll.user32.SetProcessDPIAware()
            rect = wintypes.RECT()
            ctypes.windll.user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(rect), 0)  # SPI_GETWORKAREA
            return rect.left, rect.top, rect.right - rect.left, rect.bottom - rect.top
        except Exception:  # noqa: BLE001
            pass
    try:
        import tkinter
        root = tkinter.Tk()
        root.withdraw()
        w, h = root.winfo_screenwidth(), root.winfo_screenheight()
        root.destroy()
        return 0, 0, w, h - 60
    except Exception:  # noqa: BLE001
        return 0, 0, 1280, 720


def fit_height(frame_w: int, frame_h: int, side_panels: int = 1,
               area: tuple[int, int, int, int] | None = None) -> int:
    """Display height (pixels) at which the camera view plus `side_panels` status panels
    (each PANEL_W wide per 480 px of height) fill the screen without overflowing."""
    from .pipeline import PANEL_W
    _, _, aw, ah = area or screen_work_area()
    avail_w, avail_h = aw - WINDOW_CHROME_W, ah - WINDOW_CHROME_H
    per_height = frame_w / frame_h + side_panels * PANEL_W / 480
    return max(240, int(min(avail_h, avail_w / per_height)))
