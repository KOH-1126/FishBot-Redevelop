import csv
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import sqlite3
from tempfile import NamedTemporaryFile
from uuid import uuid4


MEASURED_COLUMNS = ('left_ticks', 'right_ticks', 'distance_m', 'angle_deg')
CSV_COLUMNS = (*MEASURED_COLUMNS, 'angle_rad', 'trial_id', 'created_at', 'sample_count', 'bag_name')


@dataclass(frozen=True)
class Trial:
    trial_id: str
    created_at: str
    left_ticks: int
    right_ticks: int
    distance_m: float
    angle_deg: float
    sample_count: int | None = None
    bag_name: str = ''


def timestamp():
    return datetime.now().astimezone().isoformat(timespec='seconds')


def measured_value(value, label):
    try:
        number = float(value)
    except (ValueError, TypeError):
        raise ValueError(f'{label}请输入数字。') from None
    if not math.isfinite(number):
        raise ValueError(f'{label}请输入有限的数值。')
    return number


def tick_value(value):
    parsed = int(value)
    if not -(1 << 63) <= parsed < (1 << 63):
        raise ValueError('编码器计数超出 int64 范围。')
    return parsed


class TrialStore:
    def __init__(self, directory):
        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.database = sqlite3.connect(self.directory / 'measurements.sqlite3')
        self.database.row_factory = sqlite3.Row
        with self.database:
            self.database.execute('''
                CREATE TABLE IF NOT EXISTS trials (
                    trial_id TEXT PRIMARY KEY, created_at TEXT NOT NULL,
                    left_ticks INTEGER NOT NULL, right_ticks INTEGER NOT NULL,
                    distance_m REAL NOT NULL, angle_deg REAL NOT NULL,
                    sample_count INTEGER, bag_name TEXT NOT NULL
                )
            ''')

    def close(self):
        self.database.close()

    def _insert(self, trial):
        return self.database.execute('''
            INSERT INTO trials VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(trial_id) DO NOTHING
        ''', (trial.trial_id, trial.created_at, trial.left_ticks, trial.right_ticks,
              trial.distance_m, trial.angle_deg, trial.sample_count, trial.bag_name)).rowcount

    def save(self, trial):
        with self.database:
            if not self._insert(trial):
                raise ValueError('此条目已经保存。')

    def count(self):
        return self.database.execute('SELECT COUNT(*) FROM trials').fetchone()[0]

    def page(self, limit, offset):
        rows = self.database.execute('SELECT * FROM trials ORDER BY rowid DESC LIMIT ? OFFSET ?',
                                     (limit, offset))
        return [Trial(**row) for row in rows]

    def delete(self, trial_id):
        with self.database:
            self.database.execute('DELETE FROM trials WHERE trial_id = ?', (trial_id,))

    def import_csv(self, path):
        added = total = 0
        with open(path, encoding='utf-8-sig', newline='') as source, self.database:
            reader = csv.DictReader(source, strict=True)
            headers = reader.fieldnames or []
            if len(headers) != len(set(headers)) or not set(MEASURED_COLUMNS).issubset(headers):
                raise ValueError('CSV 必须包含 left_ticks、right_ticks、distance_m、angle_deg 四列。')
            for row in reader:
                try:
                    if None in row or any(value is None for value in row.values()):
                        raise ValueError('数据列数和表头不一致。')
                    sample_count = tick_value(row['sample_count']) if row.get('sample_count') else None
                    if sample_count is not None and sample_count < 0:
                        raise ValueError('样本数必须为非负整数。')
                    trial = Trial(
                        row.get('trial_id', '').strip() or uuid4().hex,
                        row.get('created_at', '').strip() or timestamp(),
                        tick_value(row['left_ticks']), tick_value(row['right_ticks']),
                        measured_value(row['distance_m'], '行驶距离'),
                        measured_value(row['angle_deg'], '车身转角'),
                        sample_count, row.get('bag_name', '').strip(),
                    )
                except (ValueError, TypeError) as error:
                    raise ValueError(f'CSV 第 {reader.line_num} 行有误：{error}') from error
                added += self._insert(trial)
                total += 1
        return added, total - added

    def export_csv(self, path):
        destination = Path(path).expanduser().absolute()
        if destination.suffix.lower() != '.csv':
            raise ValueError('请选择以 .csv 结尾的导出文件。')
        temporary = None
        try:
            with NamedTemporaryFile(mode='w', encoding='utf-8-sig', newline='',
                                    dir=destination.parent, delete=False) as output:
                temporary = Path(output.name)
                writer = csv.writer(output)
                writer.writerow(CSV_COLUMNS)
                for row in self.database.execute('SELECT * FROM trials ORDER BY rowid'):
                    writer.writerow([row[name] if name != 'angle_rad' else math.radians(row['angle_deg'])
                                     for name in CSV_COLUMNS])
            temporary.replace(destination)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
