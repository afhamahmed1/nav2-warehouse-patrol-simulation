"""Draw where the robot drove, as an SVG image. Plain Python, no ROS."""

WALL, SHELF, FIXTURE = '#444', '#7f9fc9', '#9aa69a'
SURPRISE, MOVER, ACCIDENT = '#e08a2e', '#c9a100', '#d62839'
TRAIL = {'reached': '#1d7a46'}
FAILED_TRAIL = '#d62839'


def _box(box, style):
    x, y = box['x'] - box['length'] / 2, -box['y'] - box['width'] / 2
    size = f'width="{box["length"]}" height="{box["width"]}"'
    return f'<rect x="{x:.2f}" y="{y:.2f}" {size} {style}/>'


def _track(mover):
    (x, y), (to_x, to_y) = mover['from'], mover['to']
    return (
        f'<line x1="{x}" y1="{-y}" x2="{to_x}" y2="{-to_y}" stroke="{MOVER}" '
        f'stroke-width="{mover["width"]}" stroke-opacity="0.3"/>'
    )


def draw(layout, route, trails):
    """
    Return the picture as text.

    trails is a list of (result, [(x, y), ...]), one for each leg. SVG's y axis
    points down and the map's points up, so every y is negated.
    """
    length, width = layout['size']
    left, top = -length / 2, -width / 2
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" font-family="sans-serif" '
        f'viewBox="{left - 0.3} {top - 0.3} {length + 0.6} {width + 0.6}" width="800">',
        f'<rect x="{left}" y="{top}" width="{length}" height="{width}" '
        'fill="white" stroke="#444" stroke-width="0.12"/>',
        *(
            _box(box, f'fill="{colour}"')
            for group, colour in (
                ('inner_walls', WALL),
                ('shelves', SHELF),
                ('fixtures', FIXTURE),
                ('surprise_obstacles', SURPRISE),
            )
            for box in layout[group]
        ),
        *(_track(mover) for mover in layout['movers']),
        # Where things may fall. Dashed, because they are not always there.
        *(
            _box(box, f'fill="none" stroke="{ACCIDENT}" stroke-width=".04" stroke-dasharray=".1"')
            for accident in layout['accidents']
            for box in accident.get('boxes', [])
        ),
    ]
    for result, points in trails:
        line = ' '.join(f'{x:.2f},{-y:.2f}' for x, y in points)
        parts.append(
            f'<polyline points="{line}" fill="none" stroke-width="0.06" '
            f'stroke="{TRAIL.get(result, FAILED_TRAIL)}" stroke-opacity="0.7"/>'
        )
    for w in route.waypoints:
        parts.append(f'<circle cx="{w.x}" cy="{-w.y}" r="0.13" fill="#222"/>')
        parts.append(
            f'<text x="{w.x}" y="{-w.y + 0.5:.2f}" font-size="0.36" text-anchor="middle" '
            f'fill="#222">{w.name}</text>'
        )
    return '\n'.join([*parts, '</svg>\n'])
