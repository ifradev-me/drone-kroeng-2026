import csv

from aeronusa.util.flight_logger import FlightLogger


def test_header_columns_and_auto_fields(tmp_path):
    path = str(tmp_path / "f.csv")
    with FlightLogger(path, ["alt", "err"]) as fl:
        fl.log({"alt": 1.0, "err": 0.0})
    with open(path) as fh:
        header = next(csv.reader(fh))
    assert header == ["t", "wall", "alt", "err"]


def test_unknown_keys_ignored_missing_blank(tmp_path):
    path = str(tmp_path / "f.csv")
    with FlightLogger(path, ["alt", "err"]) as fl:
        fl.log({"alt": 1.0, "err": 0.0, "ignored": 9})
        fl.log({"alt": 0.9})                 # 'err' missing
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    assert "ignored" not in rows[0]
    assert rows[0]["alt"] == "1.0"
    assert rows[1]["err"] == ""              # missing -> blank
