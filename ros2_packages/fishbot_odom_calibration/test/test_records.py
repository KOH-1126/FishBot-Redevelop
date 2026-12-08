import csv
import math

import pytest

from fishbot_odom_calibration.records import TrialStore


def test_append_delete_and_export_signed_trials(tmp_path):
    source = tmp_path / 'source.csv'
    with source.open('w', newline='') as output:
        writer = csv.writer(output)
        writer.writerow(['trial_id', 'left_ticks', 'right_ticks', 'distance_m', 'angle_deg'])
        for index in range(1001):
            writer.writerow([str(index), -2000, 1900, -0.025, -720])

    store = TrialStore(tmp_path / 'session')
    assert store.import_csv(source) == (1001, 0)
    assert store.import_csv(source) == (0, 1001)
    assert store.page(200, 1000)[0].trial_id == '0'
    store.delete('0')
    store.close()

    store = TrialStore(tmp_path / 'session')
    assert store.count() == 1000
    destination = tmp_path / 'matlab.csv'
    store.export_csv(destination)
    with destination.open(encoding='utf-8-sig', newline='') as data:
        rows = list(csv.DictReader(data))
    assert len(rows) == 1000
    assert rows[0]['trial_id'] == '1'
    assert int(rows[0]['left_ticks']) == -2000
    assert int(rows[0]['right_ticks']) == 1900
    assert float(rows[0]['distance_m']) == -0.025
    assert float(rows[0]['angle_deg']) == -720
    assert float(rows[0]['angle_rad']) == -4 * math.pi
    store.close()


def test_invalid_csv_rolls_back_whole_import(tmp_path):
    source = tmp_path / 'invalid.csv'
    source.write_text('left_ticks,right_ticks,distance_m,angle_deg\n1,2,3,4\n5,6,nan,8\n')
    store = TrialStore(tmp_path / 'session')
    with pytest.raises(ValueError, match='第 3 行'):
        store.import_csv(source)
    assert store.count() == 0
    store.close()
