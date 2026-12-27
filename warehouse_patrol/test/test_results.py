import csv

import pytest
from warehouse_patrol.results import judge, Leg, save_csv, summary

LEGS = [
    Leg(
        1, 'aisle_1', 'reached', 20.5, 6.25,
        closest=0.4, off_by=0.1, corrections=1, accidents='door_closes',
    ),
    Leg(1, 'dock', 'timeout', 90.0, 3.0, closest=0.3, off_by=2.0, corrections=0),
]


@pytest.mark.parametrize('result, closest, off_by, expected', [
    ('reached', 0.4, 0.2, 'reached'),
    ('reached', 0.12, 0.2, 'bumped'),
    ('reached', 0.4, 3.0, 'missed'),
    ('timeout', 0.12, 3.0, 'timeout'),
])
def test_arriving_only_counts_if_it_is_true_and_safe(result, closest, off_by, expected):
    assert judge(result, closest, off_by) == expected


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
        'off_by': '0.1',
        'corrections': '1',
        'accidents': 'door_closes',
    }


def test_summary_counts_only_reached_waypoints():
    assert summary(LEGS).startswith('Reached 1 of 2 waypoints, driving 9 m')
    assert summary([]) == 'No waypoints were attempted'
