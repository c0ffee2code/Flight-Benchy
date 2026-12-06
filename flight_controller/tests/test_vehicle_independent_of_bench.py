"""The flight controller is the vehicle, not the bench: its code reads neither the encoder nor any file of the bench."""
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"
FORBIDDEN = ('["bench"]', "bench.json", "specification.json", "config.json", "as5600")


def test_flight_code_reads_no_bench_file_and_no_encoder():
    sources = list(SRC.rglob("*.py"))
    assert sources
    for path in sources:
        text = path.read_text(encoding="utf-8").lower()
        for word in FORBIDDEN:
            assert word.lower() not in text, (path, word)


def test_conftest_reads_nothing_from_outside_the_folder():
    conftest = Path(__file__).resolve().parent / "conftest.py"
    code = [l for l in conftest.read_text(encoding="utf-8").splitlines() if not l.lstrip().startswith(("#", '"'))]
    assert not any(".parent.parent" in l or ".parents[2]" in l or '".."' in l for l in code)
