import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

from landing.recorder import FlightRecorder, next_take


class RecordingTests(unittest.TestCase):
    def test_auto_numbering_uses_highest_number_and_never_truncates(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp) / "logs"
            self.assertEqual(next_take(folder), folder / "take01.csv")
            folder.mkdir()
            for name in ("take01.csv", "TAKE09.CSV", "take11.csv", "take500.csv.bak", "notes.csv"):
                (folder / name).write_bytes(b"saved flight")
            self.assertEqual(next_take(folder), folder / "take12.csv")
            old = folder / "take11.csv"
            with self.assertRaises(FileExistsError):
                FlightRecorder(old)
            self.assertEqual(old.read_bytes(), b"saved flight")
            (folder / "take99.csv").touch()
            self.assertEqual(next_take(folder), folder / "take100.csv")

    def test_simultaneous_recorders_create_distinct_files(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp) / "logs"

            def create(_):
                recorder = FlightRecorder()
                recorder.close()
                return recorder.path.name

            with patch("landing.recorder.next_take", side_effect=lambda: next_take(folder)):
                with ThreadPoolExecutor(max_workers=4) as pool:
                    names = list(pool.map(create, range(8)))
            self.assertEqual(sorted(names), [f"take{i:02d}.csv" for i in range(1, 9)])
            for name in names:
                self.assertTrue((folder / name).read_bytes().startswith(b"event,error,"))
