"""Local append-only test database.

Each table is a JSON Lines file (one JSON object per line) in the data
directory (default ~/u2pl_data, override with env var U2PL_DATA_DIR):

    boards.jsonl   board identity (serial, fpga_id, flash_id, board_rev)
    tests.jsonl    test results / measured parameters
    logs.jsonl     full test log text

Every line looks like:
    {"_v": 1, "_table": "u2pl_tests", "_ts": "...", "_host": "...", "item": {...}}

Export boards + test results to CSV (logs are not exported):
    python3 db.py export [outdir] [--sep ';']
"""
import csv
import json
import os
import socket
import sys
from datetime import datetime
from decimal import Decimal

SCHEMA_VERSION = 1
FILES = {
    'u2pl_boards': 'boards.jsonl',
    'u2pl_tests': 'tests.jsonl',
    'u2pl_logs': 'logs.jsonl',
}


def _json_default(obj):
    # Keep exact precision of Decimal values, as DynamoDB did
    if isinstance(obj, Decimal):
        return str(obj)
    return str(obj)


class Database:
    def __init__(self, data_dir=None):
        self.data_dir = os.path.expanduser(data_dir or "./test_data")
        os.makedirs(self.data_dir, exist_ok=True)
        self.host = socket.gethostname()

    def _path(self, table):
        return os.path.join(self.data_dir, FILES[table])

    def _append(self, table, dct):
        record = {
            '_v': SCHEMA_VERSION,
            '_table': table,
            '_ts': datetime.now().isoformat(timespec='seconds'),
            '_host': self.host,
            'item': dct,
        }
        line = json.dumps(record, default=_json_default, ensure_ascii=False) + '\n'
        with open(self._path(table), 'a', encoding='utf-8') as f:
            f.write(line)
            f.flush()
            os.fsync(f.fileno())

    def add_board(self, dct):
        self._append('u2pl_boards', dct)

    def add_test_results(self, dct):
        self._append('u2pl_tests', dct)

    def add_log(self, dct):
        self._append('u2pl_logs', dct)

    # ---- reading back (recovery / export only) ----

    def read(self, table):
        """Yield all records of a table; skips damaged lines (e.g. truncated last line)."""
        path = self._path(table)
        if not os.path.exists(path):
            return
        with open(path, 'r', encoding='utf-8') as f:
            for lineno, line in enumerate(f, 1):
                line = line.strip()
                if not line:
                    continue
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    print(f"Warning: skipping damaged line {lineno} in {path}", file=sys.stderr)

    def boards(self):
        """Latest board record per serial (same semantics as DynamoDB put_item)."""
        latest = {}
        for rec in sorted(self.read('u2pl_boards'), key=lambda r: r.get('_ts', '')):
            latest[rec['item']['serial']] = rec
        return latest

    def export_csv(self, outdir='.', sep=','):
        os.makedirs(outdir, exist_ok=True)
        boards = self.boards()

        # boards.csv: one row per serial
        board_fields = ['serial', 'fpga_id', 'flash_id', 'board_rev', 'written_at', 'host']
        board_rows = [dict(r['item'], written_at=r['_ts'], host=r['_host']) for r in boards.values()]
        self._write_csv(os.path.join(outdir, 'boards.csv'), board_fields, board_rows, sep)

        # tests.csv: one row per test run, with board identity joined in
        test_fields, rows = self.test_rows(boards)
        self._write_csv(os.path.join(outdir, 'tests.csv'), test_fields, rows, sep)
        msg = f"Exported {len(board_rows)} boards and {len(rows)} test runs to {os.path.abspath(outdir)}"
        print(msg)
        return msg

    def test_rows(self, boards=None):
        """All test runs, oldest first, with fpga_id/board_rev of the board joined in.
        Returns (field_names, rows)."""
        if boards is None:
            boards = self.boards()
        tests = sorted(self.read('u2pl_tests'), key=lambda r: r.get('_ts', ''))
        fields = ['serial', 'date']
        rows = []
        for rec in tests:
            item = dict(rec['item'])
            board = boards.get(item.get('serial'))
            if board:
                item.setdefault('fpga_id', board['item'].get('fpga_id'))
                item.setdefault('board_rev', board['item'].get('board_rev'))
            item['host'] = rec['_host']
            for k in item:
                if k not in fields:
                    fields.append(k)
            rows.append(item)
        return fields, rows

    def find_log(self, serial, date):
        """Return the log text of a test run, or None."""
        found = None
        for rec in self.read('u2pl_logs'):
            item = rec['item']
            if item.get('serial') == serial and item.get('date') == date:
                found = item.get('log')
        return found

    @staticmethod
    def _write_csv(path, fields, rows, sep):
        # utf-8-sig adds a BOM so Excel detects the encoding
        with open(path, 'w', newline='', encoding='utf-8-sig') as f:
            w = csv.DictWriter(f, fieldnames=fields, delimiter=sep, extrasaction='ignore')
            w.writeheader()
            w.writerows(rows)


if __name__ == '__main__':
    args = sys.argv[1:]
    sep = ','
    if '--sep' in args:
        i = args.index('--sep')
        sep = args[i + 1]
        del args[i:i + 2]
    if args and args[0] == 'export':
        Database().export_csv(args[1] if len(args) > 1 else '.', sep)
    else:
        print(__doc__)
