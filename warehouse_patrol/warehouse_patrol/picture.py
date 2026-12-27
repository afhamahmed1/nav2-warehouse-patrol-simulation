"""Draw where the robot drove, as an SVG image. Plain Python, no ROS."""

SHELF, SURPRISE, FORKLIFT = '#7f9fc9', '#e08a2e', '#c9a100'
TRAIL = {'reached': '#1d7a46'}
FAILED_TRAIL = '#d62839'


def _box(box, colour):
    x, y = box['x'] - box['length'] / 2, -box['y'] - box['width'] / 2
    size = f'width="{box["length"]}" height="{box["width"]}"'
    return f'<rect x="{x:.2f}" y="{y:.2f}" {size} fill="{colour}"/>'


def draw(layout, route, trails):
    """
    Return the picture as text.

    trails is a list of (result, [(x, y), ...]), one for each leg. SVG's y axis
    points down and the map's points up, so every y is negated.
    """
    length, width = layout['size']
    left, top = -length / 2, -width / 2
    lift = layout['forklift']
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" font-family="sans-serif" '
        f'viewBox="{left - 0.3} {top - 0.3} {length + 0.6} {width + 0.6}" width="800">',
        f'<rect x="{left}" y="{top}" width="{length}" height="{width}" '
        'fill="white" stroke="#444" stroke-width="0.12"/>',
        *(_box(shelf, SHELF) for shelf in layout['shelves']),
        *(_box(box, SURPRISE) for box in layout['surprise_obstacles']),
        f'<line x1="{lift["x"]}" y1="{-lift["y_min"]}" x2="{lift["x"]}" y2="{-lift["y_max"]}" '
        f'stroke="{FORKLIFT}" stroke-width="{lift["length"]}" stroke-opacity="0.35"/>',
    ]
    for result, points in trails:
        line = ' '.join(f'{x:.2f},{-y:.2f}' for x, y in points)
        parts.append(
            f'<polyline points="{line}" fill="none" stroke-width="0.06" '
            f'stroke="{TRAIL.get(result, FAILED_TRAIL)}" stroke-opacity="0.7"/>'
        )
    for w in route.waypoints:
        parts.append(f'<circle cx="{w.x}" cy="{-w.y}" r="0.1" fill="#222"/>')
        parts.append(
            f'<text x="{w.x}" y="{-w.y + 0.4:.2f}" font-size="0.26" text-anchor="middle" '
            f'fill="#222">{w.name}</text>'
        )
    return '\n'.join([*parts, '</svg>\n'])
