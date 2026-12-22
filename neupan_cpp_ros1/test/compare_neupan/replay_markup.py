"""Check the actual replay markup before writing an offline page."""
from html.parser import HTMLParser
import re


class ReplayParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.canvas = set()

    def handle_starttag(self, tag, attrs):
        attr = dict(attrs)
        name = attr.get('id')
        if name:
            if name in self.ids:
                raise ValueError(f'Duplicate id {name!r}')
            self.ids.add(name)
        if tag == 'canvas':
            for key in ('width', 'height'):
                val = attr.get(key) or ''
                if not val.isdecimal() or int(val) < 1:
                    raise ValueError(f'Invalid canvas {name} {key}={val!r}')
            self.canvas.add(name)


def validate_markup(html):
    parser = ReplayParser()
    parser.feed(html)
    parser.close()
    if not {'map', 'speed'} <= parser.canvas:
        raise ValueError(f'Incomplete replay canvas elements: {parser.canvas}')
    required = set(re.findall(r"""\$\(['"]([a-zA-Z0-9_-]+)['"]\)""", html))
    if required - parser.ids:
        raise ValueError(f'Missing replay elements: {required - parser.ids}')
