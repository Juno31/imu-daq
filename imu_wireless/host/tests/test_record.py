"""Session + participant saved as one record (session_record.json), with the older two files still read.

  S1  write_record keeps the part that is not given; read_record returns both parts
  S2  a subject folder from before (session_info.json + participant.json) is read the same way, and the first save
      there carries the other part over into the record
  S3  a new trial gets a copy of the record (not the two old files); a trial of an old folder gets the old files
  S4  the participants list finds participants from the record and from an old participant.json
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import participants  # noqa: E402
import recorder  # noqa: E402


def jdump(path, obj):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f)


class Record(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp(prefix="imu_record_test_")

    def tearDown(self):
        shutil.rmtree(self.root, ignore_errors=True)

    def sub(self, date, subject):
        d = recorder.subject_dir(self.root, date, subject)
        os.makedirs(d, exist_ok=True)
        return d

    def test_one_record(self):
        d = self.sub("261204", "S01")
        self.assertIsNone(recorder.read_record(d)["source"])
        recorder.write_record(d, session={"location": "lab"})
        recorder.write_record(d, participant={"age": 30, "subject": "S01"})
        r = recorder.read_record(d)
        self.assertEqual((r["session"]["location"], r["participant"]["age"], r["source"]), ("lab", 30, "session_record.json"))
        self.assertTrue(r["session"]["saved"] and r["participant"]["saved"])
        self.assertEqual(sorted(os.listdir(d)), ["session_record.json"])
        with open(os.path.join(d, "session_record.json"), encoding="utf-8") as f:
            raw = json.load(f)
        self.assertEqual((raw["format"], raw["date"], raw["subject"]), (1, "261204", "S01"))

    def test_legacy_files(self):
        d = self.sub("261128", "S02")
        jdump(os.path.join(d, "session_info.json"), {"location": "old lab", "saved": "2026-11-28 10:00:00"})
        jdump(os.path.join(d, "participant.json"), {"age": 41, "saved": "2026-11-28 10:05:00"})
        r = recorder.read_record(d)
        self.assertEqual((r["session"]["location"], r["participant"]["age"], r["source"]), ("old lab", 41, "legacy"))
        recorder.write_record(d, participant={"age": 42})
        r = recorder.read_record(d)
        self.assertEqual((r["session"]["location"], r["participant"]["age"], r["source"]), ("old lab", 42, "session_record.json"))
        self.assertTrue(os.path.isfile(os.path.join(d, "participant.json")), "the old files are left alone")

    def test_trial_copy(self):
        new, old = self.sub("261204", "S01"), self.sub("261128", "S02")
        recorder.write_record(new, session={"location": "lab"}, participant={"age": 30})
        jdump(os.path.join(old, "session_info.json"), {"location": "old lab"})
        jdump(os.path.join(old, "participant.json"), {"age": 41})
        for date, subj, want in (("261204", "S01", ["session_record.json"]), ("261128", "S02", ["participant.json", "session_info.json"])):
            rec = recorder.Recording(self.root, {"date": date, "subject": subj, "task": "walking", "trial": 1}, ["T1"])
            rec.close({})
            got = sorted(f for f in os.listdir(rec.dir) if f in ("session_record.json", "session_info.json", "participant.json"))
            self.assertEqual(got, want)
            r = recorder.read_record(rec.dir)
            self.assertEqual(r["participant"]["age"], 30 if subj == "S01" else 41)

    def test_participants_list(self):
        recorder.write_record(self.sub("261204", "S01"), participant={"subject": "S01", "age": 30})
        jdump(os.path.join(self.sub("261128", "S02"), "participant.json"), {"subject": "S02", "age": 41})
        found = participants._scan(self.root)[0]
        self.assertEqual({k: v["data"]["age"] for k, v in found.items()}, {"S01": 30, "S02": 41})


if __name__ == "__main__":
    unittest.main()
