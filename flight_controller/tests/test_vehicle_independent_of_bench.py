"""The flight controller is the vehicle, not the bench: its code reads neither the encoder nor any file of the bench."""
from pathlib import Path

VEHICLE = Path(__file__).resolve().parents[1]
SRC = VEHICLE / "src"
PC = VEHICLE / "pc"
FORBIDDEN = ('["bench"]', "bench.json", "specification.json", "config.json", "as5600")


# The PC package runs without hardware and reaches nothing outside this folder
FORBIDDEN_IN_PC = ("machine", "micropython", "dependencies", "flight-runner", "flight-analyser", "gcr_decode")


def assert_absent(folder, words):
    sources = list(folder.rglob("*.py"))
    assert sources
    for path in sources:
        text = path.read_text(encoding="utf-8").lower()
        for word in words:
            assert word.lower() not in text, (path, word)


def test_flight_code_reads_no_bench_file_and_no_encoder():
    assert_absent(SRC, FORBIDDEN)


def test_tools_read_no_bench_file_and_run_nothing_of_the_bench():
    assert_absent(VEHICLE / "tools", ('["bench"]', "bench.json", "specification.json", "bench/", '"bench"'))


def test_pc_package_reads_no_bench_file_and_needs_no_hardware():
    assert_absent(PC, FORBIDDEN + FORBIDDEN_IN_PC)


def test_conftest_reads_nothing_from_outside_the_folder():
    conftest = Path(__file__).resolve().parent / "conftest.py"
    code = [l for l in conftest.read_text(encoding="utf-8").splitlines() if not l.lstrip().startswith(("#", '"'))]
    assert not any(".parent.parent" in l or ".parents[2]" in l or '".."' in l for l in code)
