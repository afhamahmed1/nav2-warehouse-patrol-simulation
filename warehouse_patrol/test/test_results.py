import csv

from warehouse_patrol.results import Leg, save_csv, summary

LEGS = [Leg(1, 'aisle_1', 'reached', 20.5), Leg(1, 'dock', 'timeout', 90.0)]


def test_csv_has_one_row_per_leg(tmp_path):
    path = tmp_path / 'new_folder' / 'patrol.csv'
    save_csv(LEGS, path)
    with open(path) as f:
        rows = list(csv.DictReader(f))
    assert [row['result'] for row in rows] == ['reached', 'timeout']
    assert rows[0] == {'lap': '1', 'waypoint': 'aisle_1', 'result': 'reached', 'seconds': '20.5'}


def test_summary_counts_only_reached_waypoints():
    assert summary(LEGS).startswith('Reached 1 of 2 waypoints')
    assert summary([]) == 'No waypoints were attempted'
