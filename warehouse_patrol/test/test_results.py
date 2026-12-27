import csv

import pytest
from warehouse_patrol.results import check_for_bump, Leg, save_csv, summary

LEGS = [
    Leg(1, 'aisle_1', 'reached', seconds=20.5, metres=6.25, closest=0.4),
    Leg(1, 'dock', 'timeout', seconds=90.0, metres=3.0, closest=0.3),
]


@pytest.mark.parametrize('result, closest, expected', [
    ('reached', 0.4, 'reached'),
    ('reached', 0.12, 'bumped'),
    ('timeout', 0.12, 'timeout'),
])
def test_a_bump_is_not_a_success(result, closest, expected):
    assert check_for_bump(result, closest) == expected


def test_csv_has_one_row_per_leg(tmp_path):
    path = tmp_path / 'new_folder' / 'patrol.csv'
    save_csv(LEGS, path)
    with open(path) as f:
        rows = list(csv.DictReader(f))
    assert [row['result'] for row in rows] == ['reached', 'timeout']
    assert rows[0] == {
        'lap': '1',
        'waypoint': 'aisle_1',
        'result': 'reached',
        'seconds': '20.5',
        'metres': '6.25',
        'closest': '0.4',
    }


def test_summary_counts_only_reached_waypoints():
    assert summary(LEGS).startswith('Reached 1 of 2 waypoints, driving 9 m')
    assert summary([]) == 'No waypoints were attempted'
