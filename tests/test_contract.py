"""The contract file is well formed (offline; the live check is ./run.sh conform)."""
from pathlib import Path

import yaml

C = yaml.safe_load((Path(__file__).resolve().parents[1] / "contract" / "twin_contract.yaml").read_text())


def test_sections():
    assert {"ros", "state", "commands", "lifecycle", "replay"} <= set(C)
    assert C["ros"]["domain_id"] == 89


def test_state_entries():
    for e in C["state"]:
        assert e["name"].startswith("/") and e["type"].count("/") == 1
        assert e["rate_hz"] > 0 and e["max_age_ms"] > 0


def test_names_unique():
    names = [e["name"] for k in ("state", "commands", "lifecycle") for e in C[k]]
    assert len(names) == len(set(names))


def test_lifecycle_has_the_four():
    assert {e["name"] for e in C["lifecycle"]} == {"/twin/reset", "/twin/status", "/twin/episode_result", "/twin/health"}
