from __future__ import annotations

import json
import sys
import types
from pathlib import Path

import pytest

from app.cloud.kaggle_backend import (
    KaggleCli,
    KaggleCredentials,
    KaggleError,
    TrainingRequest,
    safe_dataset_copy,
)


def test_credentials_are_required():
    with pytest.raises(KaggleError):
        KaggleCredentials("", "").validate()


def test_training_request_rejects_missing_yaml(tmp_path: Path):
    with pytest.raises(KaggleError):
        TrainingRequest(dataset_dir=tmp_path).validate()


def test_training_request_validates_parameters(tmp_path: Path):
    (tmp_path / "data.yaml").write_text("train: images/train\nval: images/val\n", encoding="utf-8")
    with pytest.raises(KaggleError):
        TrainingRequest(dataset_dir=tmp_path, epochs=0).validate()


def test_cli_does_not_put_token_in_arguments(tmp_path: Path):
    seen = {}

    class Result:
        returncode = 0
        stdout = "ok"

    def runner(args, **kwargs):
        seen["args"] = args
        seen["env"] = kwargs["env"]
        return Result()

    cli = KaggleCli(KaggleCredentials("test-user", "secret-token"), runner=runner)
    assert cli.verify() == "ok"
    assert "secret-token" not in " ".join(seen["args"])
    assert seen["env"]["KAGGLE_KEY"] == "secret-token"


def test_private_kernel_metadata_and_training_script(tmp_path: Path):
    dataset = tmp_path / "dataset"
    dataset.mkdir()
    (dataset / "data.yaml").write_text("train: images/train\nval: images/val\n", encoding="utf-8")
    work = tmp_path / "kernel"

    class Result:
        returncode = 0
        stdout = "pushed"

    cli = KaggleCli(
        KaggleCredentials("test-user", "token"),
        runner=lambda *args, **kwargs: Result(),
    )
    output = cli.create_training_kernel(
        TrainingRequest(dataset_dir=dataset, epochs=3, image_size=320),
        "test-user/guava-private",
        "test-user/sxx-training",
        work,
    )
    assert output == "pushed"
    metadata = json.loads((work / "kernel-metadata.json").read_text(encoding="utf-8"))
    assert metadata["is_private"] is True
    assert metadata["enable_gpu"] is True
    script = (work / "train.py").read_text(encoding="utf-8")
    assert "epochs=3" in script
    assert "device=0" in script


def test_safe_dataset_copy_excludes_generated_output(tmp_path: Path):
    source = tmp_path / "source"
    source.mkdir()
    (source / "data.yaml").write_text("train: images/train\n", encoding="utf-8")
    (source / "image.jpg").write_bytes(b"image")
    (source / "runs").mkdir()
    (source / "runs" / "large.bin").write_bytes(b"do-not-upload")
    target = safe_dataset_copy(source, tmp_path / "staging" / "dataset")
    assert (target / "data.yaml").is_file()
    assert (target / "image.jpg").is_file()
    assert not (target / "runs").exists()


def test_private_dataset_upload_does_not_modify_source(tmp_path: Path):
    source = tmp_path / "source"
    source.mkdir()
    (source / "data.yaml").write_text("train: images/train\\nval: images/val\\n", encoding="utf-8")
    captured = {}

    class Result:
        returncode = 0
        stdout = "created"

    def runner(args, **kwargs):
        captured["args"] = args
        staging = Path(args[args.index("-p") + 1])
        metadata = json.loads((staging / "dataset-metadata.json").read_text(encoding="utf-8"))
        captured["metadata"] = metadata
        return Result()

    cli = KaggleCli(KaggleCredentials("test-user", "token"), runner=runner)
    assert cli.create_private_dataset(source, "test-user/sxx-data", "SXX private data") == "created"
    assert not (source / "dataset-metadata.json").exists()
    assert captured["metadata"]["licenses"] == [{"name": "other"}]
    assert "--public" not in captured["args"]


def test_public_training_dataset_is_rejected(tmp_path: Path):
    (tmp_path / "data.yaml").write_text("train: images/train\\n", encoding="utf-8")
    with pytest.raises(KaggleError):
        TrainingRequest(dataset_dir=tmp_path, private=False).validate()


def test_wait_for_completion_reports_completed_status():
    class Result:
        returncode = 0
        stdout = "KernelWorkerStatus.COMPLETE"

    cli = KaggleCli(
        KaggleCredentials("test-user", "token"),
        runner=lambda *args, **kwargs: Result(),
    )
    seen = []
    status = cli.wait_for_completion("test-user/sxx-job", on_update=seen.append)
    assert "COMPLETE" in status
    assert len(seen) == 1


def test_download_requires_best_checkpoint(tmp_path: Path):
    class Result:
        returncode = 0
        stdout = "downloaded"

    def runner(args, **kwargs):
        target = Path(args[args.index("-p") + 1])
        target.mkdir(parents=True, exist_ok=True)
        (target / "results.csv").write_text("epoch,map50\\n", encoding="utf-8")
        return Result()

    cli = KaggleCli(KaggleCredentials("test-user", "token"), runner=runner)
    with pytest.raises(KaggleError):
        cli.download_trained_model("test-user/sxx-job", tmp_path / "output")


def test_current_api_token_is_passed_only_in_environment():
    captured = {}

    class Result:
        returncode = 0
        stdout = "ok"

    def runner(args, **kwargs):
        captured["args"] = args
        captured["env"] = kwargs["env"]
        return Result()

    cli = KaggleCli(
        KaggleCredentials("test-user", api_token="new-api-token"),
        runner=runner,
    )
    assert cli.verify() == "ok"
    assert "new-api-token" not in " ".join(captured["args"])
    assert captured["env"]["KAGGLE_API_TOKEN"] == "new-api-token"
    assert "KAGGLE_KEY" not in captured["env"]


def test_custom_weights_are_staged_and_referenced(tmp_path: Path):
    dataset = tmp_path / "dataset"
    dataset.mkdir()
    (dataset / "data.yaml").write_text("train: images/train\\nval: images/val\\n", encoding="utf-8")
    weight = tmp_path / "custom.pt"
    weight.write_bytes(b"weight")

    class Result:
        returncode = 0
        stdout = "ok"

    captured = {}

    def runner(args, **kwargs):
        stage = Path(args[args.index("-p") + 1])
        captured["weight_present"] = (stage / "sxx_initial_weights.pt").is_file()
        return Result()

    cli = KaggleCli(KaggleCredentials("test-user", "token"), runner=runner)
    cli.create_private_dataset(
        dataset, "test-user/sxx-dataset", "SXX private dataset", weights=weight
    )
    assert captured["weight_present"] is True

    request = TrainingRequest(dataset_dir=dataset, weights=str(weight))
    kernel = tmp_path / "kernel"
    cli.create_training_kernel(request, "test-user/sxx-dataset", "test-user/sxx-job", kernel)
    script = (kernel / "train.py").read_text(encoding="utf-8")
    assert "/kaggle/input/sxx-dataset/sxx_initial_weights.pt" in script
    metadata = json.loads((kernel / "kernel-metadata.json").read_text(encoding="utf-8"))
    assert metadata["kernel_type"] == "script"


def test_current_argparse_kaggle_cli_runs_in_process_without_token_in_argv(monkeypatch):
    captured = {}

    class FakeApi:
        def authenticate(self):
            captured["token"] = __import__("os").environ.get("KAGGLE_API_TOKEN")

    fake_kaggle = types.ModuleType("kaggle")
    fake_kaggle.KaggleApi = FakeApi
    fake_cli = types.ModuleType("kaggle.cli")

    def main():
        captured["argv"] = list(sys.argv)
        print("fake-kaggle-ok")

    fake_cli.main = main
    fake_cli.api = None
    fake_kaggle.cli = fake_cli
    monkeypatch.setitem(sys.modules, "kaggle", fake_kaggle)
    monkeypatch.setitem(sys.modules, "kaggle.cli", fake_cli)

    client = KaggleCli(KaggleCredentials("test-user", api_token="secret-api-token"))
    output = client._run(["kernels", "list", "--mine"])
    assert "fake-kaggle-ok" in output
    assert captured["token"] == "secret-api-token"
    assert captured["argv"] == ["kaggle", "kernels", "list", "--mine"]
    assert "secret-api-token" not in " ".join(captured["argv"])


def test_wait_for_completion_streams_notebook_logs(tmp_path: Path, monkeypatch):
    calls = {"status": 0}

    class Result:
        def __init__(self, output):
            self.returncode = 0
            self.stdout = output

    def runner(args, **kwargs):
        if args[1:3] == ["kernels", "status"]:
            calls["status"] += 1
            return Result("KernelWorkerStatus.RUNNING" if calls["status"] == 1 else "KernelWorkerStatus.COMPLETE")
        if args[1:3] == ["kernels", "logs"]:
            return Result("Epoch 1/5: box_loss=1.0")
        raise AssertionError(args)

    monkeypatch.setattr("app.cloud.kaggle_backend.time.sleep", lambda _: None)
    cli = KaggleCli(KaggleCredentials("test-user", "token"), runner=runner)
    seen = []
    cli.wait_for_completion("test-user/sxx-job", poll_interval=5, on_update=seen.append)
    assert any("Epoch 1/5" in item for item in seen)
