"""Keep docs/traceability.csv, the requirements and the interface docs consistent."""
import csv
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
STATUSES = {"planned", "written_not_run", "partial_pass", "pass", "fail"}
COLUMNS = ["req_id", "test_id", "stage", "commit", "config_hash", "inputs",
           "expected", "observed", "status", "evidence_path"]


def rows():
    with (ROOT / "docs/traceability.csv").open(newline="") as fh:
        r = csv.DictReader(fh)
        assert r.fieldnames == COLUMNS
        return list(r)


def requirement_ids():
    text = (ROOT / "docs/SYSTEM_REQUIREMENTS.md").read_text()
    return set(re.findall(r"^\| (SR-[A-Z]+-\d\d) \|", text, flags=re.M))


def test_every_requirement_is_traced_and_no_unknown_ids():
    traced = {r["req_id"] for r in rows()}
    reqs = requirement_ids()
    assert reqs, "no requirement IDs parsed"
    assert reqs - traced == set(), f"untraced: {sorted(reqs - traced)}"
    assert traced - reqs == set(), f"unknown IDs in CSV: {sorted(traced - reqs)}"


def test_status_values_and_evidence_rule():
    """V&V §4: 'pass' only with a commit, config hash and an existing evidence path."""
    for r in rows():
        assert r["status"] in STATUSES, r
        if r["status"] in {"pass", "partial_pass", "fail"}:
            assert r["commit"] and r["config_hash"] and r["observed"], r["test_id"]
            assert (ROOT / r["evidence_path"]).exists(), r["evidence_path"]


def test_test_ids_are_unique():
    ids = [r["test_id"] for r in rows()]
    assert len(ids) == len(set(ids))


def test_every_interface_in_architecture_has_a_contract():
    arch = (ROOT / "docs/SYSTEM_ARCHITECTURE.md").read_text()
    names = set(re.findall(r"\[([A-Za-z]+)\]\(interfaces/\1\.md\)", arch))
    assert names, "no interface links found in architecture §4"
    for n in names:
        assert (ROOT / "docs/interfaces" / f"{n}.md").exists(), n
