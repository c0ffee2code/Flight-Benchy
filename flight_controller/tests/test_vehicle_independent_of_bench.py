"""The flight controller is the vehicle, not the bench: its code reads neither the encoder nor the bench config."""
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / "src"


def test_flight_code_reads_no_bench_config_and_no_encoder():
    sources = list(SRC.rglob("*.py"))
    assert sources
    for path in sources:
        text = path.read_text(encoding="utf-8")
        assert '["bench"]' not in text, path
        assert "as5600" not in text.lower(), path
