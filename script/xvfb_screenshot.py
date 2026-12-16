#!/usr/bin/env python3
"""Capture the current Xvfb root window with Gdk (no ImageMagick available)."""
import sys

import gi

gi.require_version('Gdk', '3.0')
from gi.repository import Gdk  # noqa: E402

root = Gdk.get_default_root_window()
width, height = root.get_width(), root.get_height()
pixbuf = Gdk.pixbuf_get_from_window(root, 0, 0, width, height)
pixbuf.savev(sys.argv[1], 'png', [], [])
print('saved %s %dx%d' % (sys.argv[1], width, height))
