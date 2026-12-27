from pathlib import Path
import xml.etree.ElementTree as ET

from warehouse_patrol.build_world import load_layout
from warehouse_patrol.picture import draw, FAILED_TRAIL, TRAIL
from warehouse_patrol.route import load_route

CONFIG = Path(__file__).parents[1] / 'config'
SVG = '{http://www.w3.org/2000/svg}'


def test_picture_shows_each_leg_the_right_way_up():
    trails = [('reached', [(1.0, 2.0), (1.5, 2.0)]), ('timeout', [(0.0, -1.0)]), ('failed', [])]
    route = load_route(CONFIG / 'route.yaml')
    image = ET.fromstring(draw(load_layout(CONFIG / 'layout.yaml'), route, trails))

    lines = image.findall(f'{SVG}polyline')
    assert [line.get('stroke') for line in lines] == [
        TRAIL['reached'], FAILED_TRAIL, FAILED_TRAIL
    ]
    # North (positive y) is up, which is negative in SVG
    assert lines[0].get('points') == '1.00,-2.00 1.50,-2.00'
    assert {text.text for text in image.findall(f'{SVG}text')} == {w.name for w in route.waypoints}
