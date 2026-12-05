import json

import pytest

from tools.run_provenance import begin_run, finish_run


def test_run_manifest_is_unique_and_never_overwrites_result(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text("value: 1\n", encoding="utf-8")
    first = begin_run(
        tmp_path / "experiment",
        "mapping",
        [config],
        {"value": 1},
    )
    second = begin_run(
        tmp_path / "experiment",
        "mapping",
        [config],
        {"value": 1},
    )
    assert first != second
    first_result = finish_run(
        first, {"status": "PASS", "metric": 1}, "PASS"
    )
    second_result = finish_run(
        second, {"status": "FAIL", "metric": 2}, "FAIL", "injected"
    )
    assert json.loads(first_result.read_text())["metric"] == 1
    assert json.loads(second_result.read_text())["metric"] == 2
    with pytest.raises(FileExistsError):
        finish_run(first, {"status": "PASS"}, "PASS")
    latest = json.loads(
        (tmp_path / "experiment/latest.json").read_text(encoding="utf-8")
    )
    assert latest["status"] == "FAIL"


def test_run_manifest_contains_source_config_and_parameter_hashes(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text("value: 1\n", encoding="utf-8")
    run = begin_run(
        tmp_path / "experiment",
        "mapping",
        [config],
        {"resolution": 0.1},
    )
    manifest = json.loads(
        (run / "RUN_MANIFEST.json").read_text(encoding="utf-8")
    )
    assert manifest["git"]["commit"]
    assert manifest["artifact_manifest"][0]["sha256"]
    assert json.loads(
        (run / "PARAMETER_SNAPSHOT.json").read_text(encoding="utf-8")
    ) == {"resolution": 0.1}


@pytest.mark.parametrize('kind', ['missing', 'empty_directory', 'empty_list'])
def test_run_rejects_absent_required_artifacts(tmp_path, kind):
    artifact = tmp_path / 'required_input'
    if kind == 'empty_directory':
        artifact.mkdir()
    paths = [] if kind == 'empty_list' else [artifact]
    with pytest.raises(ValueError, match='artifact'):
        begin_run(tmp_path / 'experiment', 'offline', paths, {})
    assert not list((tmp_path / 'experiment').rglob('RUN_MANIFEST.json'))
