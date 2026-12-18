"""Kaggle-backed remote training primitives for SXX.

This module deliberately contains no GUI code. The desktop app can call it from a
worker thread. Credentials are supplied through a short-lived child-process
environment and are never written to command arguments or logs.
"""
from __future__ import annotations

import contextlib
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Mapping


class KaggleError(RuntimeError):
    """A user-actionable Kaggle integration error."""


@dataclass(frozen=True)
class KaggleCredentials:
    username: str
    key: str = ""
    api_token: str = ""

    def validate(self) -> None:
        if not self.username.strip():
            raise KaggleError("请先填写 Kaggle 用户名，用于创建私有训练任务标识。")
        if not self.api_token.strip() and not self.key.strip():
            raise KaggleError("请先在 SXX 设置中配置 Kaggle API Token。")


@dataclass(frozen=True)
class TrainingRequest:
    dataset_dir: Path
    data_yaml: str = "data.yaml"
    weights: str = "yolov8n-seg.pt"
    epochs: int = 100
    image_size: int = 640
    batch: int = -1
    workers: int = 2
    patience: int = 30
    private: bool = True

    def validate(self) -> Path:
        root = self.dataset_dir.expanduser().resolve()
        yaml_path = root / self.data_yaml
        if not root.is_dir() or not yaml_path.is_file():
            raise KaggleError(f"数据集目录或配置文件不存在：{yaml_path}")
        if not 1 <= self.epochs <= 10000:
            raise KaggleError("训练轮数必须在 1～10000 之间。")
        if not 32 <= self.image_size <= 4096:
            raise KaggleError("图像尺寸必须在 32～4096 之间。")
        if self.batch == 0 or self.batch < -1:
            raise KaggleError("batch 只能为 -1 或正整数。")
        if self.workers < 0 or self.patience < 0:
            raise KaggleError("workers 和 patience 不能为负数。")
        if not self.private:
            raise KaggleError("SXX 目前只允许创建私有训练数据集，禁止自动公开用户图片。")
        return root


class KaggleCli:
    """Small, testable wrapper around the official Kaggle CLI."""

    def __init__(self, credentials: KaggleCredentials, runner: Callable | None = None) -> None:
        credentials.validate()
        self._credentials = credentials
        self._runner = runner

    def _run(self, args: list[str], *, cwd: Path | None = None, timeout: int = 3600) -> str:
        env = os.environ.copy()
        env["KAGGLE_USERNAME"] = self._credentials.username
        if self._credentials.api_token:
            env["KAGGLE_API_TOKEN"] = self._credentials.api_token
        else:
            env["KAGGLE_KEY"] = self._credentials.key
        if self._runner is None:
            # Kaggle CLI 2.x uses argparse (not Click). Invoke its official main()
            # in-process with a temporary argv/environment so the portable app
            # does not need an external kaggle.exe or expose secrets in argv.
            previous_argv = sys.argv
            previous_env = {key: os.environ.get(key) for key in ("KAGGLE_API_TOKEN", "KAGGLE_USERNAME", "KAGGLE_KEY")}
            capture = io.StringIO()
            try:
                for key in ("KAGGLE_API_TOKEN", "KAGGLE_USERNAME", "KAGGLE_KEY"):
                    if key in env:
                        os.environ[key] = env[key]
                    else:
                        os.environ.pop(key, None)
                from kaggle import KaggleApi
                import kaggle.cli as kaggle_cli
                client = KaggleApi()
                client.authenticate()
                kaggle_cli.api = client
                sys.argv = ["kaggle", *args]
                with contextlib.redirect_stdout(capture), contextlib.redirect_stderr(capture):
                    try:
                        kaggle_cli.main()
                        return_code = 0
                    except SystemExit as exc:
                        return_code = int(exc.code or 0)
                output = capture.getvalue()
            except ImportError as exc:
                raise KaggleError("SXX 云训练组件不完整，缺少 Kaggle API 运行库。") from exc
            finally:
                sys.argv = previous_argv
                for key, value in previous_env.items():
                    if value is None:
                        os.environ.pop(key, None)
                    else:
                        os.environ[key] = value
        else:
            try:
                result = self._runner(["kaggle", *args], cwd=str(cwd) if cwd else None, env=env, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout, check=False)
            except FileNotFoundError as exc:
                raise KaggleError("未找到 Kaggle 命令行组件。请检查 SXX 云训练组件。") from exc
            except subprocess.TimeoutExpired as exc:
                raise KaggleError("Kaggle 请求超时，请检查网络后重试。") from exc
            output = result.stdout or ""
            return_code = result.returncode
        if return_code != 0:
            safe = output
            for secret in (self._credentials.key, self._credentials.api_token):
                if secret:
                    safe = re.sub(re.escape(secret), "[已隐藏]", safe)
            raise KaggleError(safe[-4000:] or f"Kaggle 命令失败，退出码 {return_code}")
        return output

    def verify(self) -> str:
        return self._run(["kernels", "list", "--mine", "--page-size", "1"], timeout=60)

    def create_private_dataset(self, dataset_dir: Path, slug: str, title: str, staging_parent: Path | None = None, weights: Path | None = None) -> str:
        source = dataset_dir.resolve()
        if not source.is_dir():
            raise KaggleError(f"数据集目录不存在：{source}")
        if not re.fullmatch(r"[a-z0-9_-]+/[a-z0-9-]{3,50}", slug):
            raise KaggleError("Kaggle 数据集标识格式应为 username/dataset-slug。")
        if not 6 <= len(title) <= 50:
            raise KaggleError("Kaggle 数据集标题长度必须为 6～50 个字符。")
        with tempfile.TemporaryDirectory(prefix="sxx-kaggle-upload-", dir=str(staging_parent.resolve()) if staging_parent else None) as temp:
            root = safe_dataset_copy(source, Path(temp) / "dataset")
            if weights is not None:
                weight_file = weights.expanduser().resolve()
                if not weight_file.is_file():
                    raise KaggleError(f"指定的预训练权重不存在：{weight_file}")
                shutil.copy2(weight_file, root / "sxx_initial_weights.pt")
            metadata = {
                "title": title,
                "id": slug,
                "licenses": [{"name": "other"}],
                "description": "Private SXX training dataset. The uploader retains all rights to the source images and annotations; no additional license is granted.",
            }
            (root / "dataset-metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
            return self._run(["datasets", "create", "-p", str(root)], timeout=7200)

    def create_training_kernel(
        self, request: TrainingRequest, dataset_slug: str, kernel_slug: str,
        work_dir: Path,
    ) -> str:
        root = request.validate()
        work = work_dir.resolve()
        work.mkdir(parents=True, exist_ok=True)
        metadata = {
            "id": kernel_slug,
            "title": kernel_slug.split("/")[-1].replace("-", " ").title(),
            "code_file": "train.py",
            "language": "python",
            "kernel_type": "script",
            "is_private": True,
            "enable_gpu": True,
            "enable_internet": True,
            "dataset_sources": [dataset_slug],
        }
        (work / "kernel-metadata.json").write_text(
            json.dumps(metadata, indent=2), encoding="utf-8"
        )
        weight_source = f"/kaggle/input/{dataset_slug.split('/')[-1]}/sxx_initial_weights.pt" if Path(request.weights).expanduser().is_file() else request.weights
        script = f'''from pathlib import Path
import subprocess
import sys
subprocess.check_call([sys.executable, "-m", "pip", "install", "--quiet", "ultralytics>=8.3,<9", "pyyaml"])
import yaml
from ultralytics import YOLO

root = Path("/kaggle/input/{dataset_slug.split("/")[-1]}")
data_file = root / {request.data_yaml!r}
data = yaml.safe_load(data_file.read_text(encoding="utf-8"))
# Rebase relative and Windows-absolute image paths to Kaggle's read-only input mount.
data["path"] = str(root)
def rebase_dataset_path(value):
    if isinstance(value, list):
        return [rebase_dataset_path(item) for item in value]
    if not isinstance(value, str):
        return value
    normalized = value.replace("\\\\", "/")
    if "/images/" in normalized:
        normalized = "images/" + normalized.split("/images/", 1)[1]
    if normalized.startswith("images/"):
        return str(root / normalized)
    if Path(normalized).is_absolute():
        raise RuntimeError("无法将数据集绝对路径映射到云端输入目录：" + value)
    return str(root / normalized)
for key in ("train", "val", "test"):
    if data.get(key):
        data[key] = rebase_dataset_path(data[key])
portable_yaml = Path("/kaggle/working/data.yaml")
portable_yaml.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
model = YOLO({weight_source!r})
model.train(
    data=str(portable_yaml),
    epochs={request.epochs},
    imgsz={request.image_size},
    batch={request.batch},
    workers={request.workers},
    patience={request.patience},
    device=0,
    project="/kaggle/working/runs",
    name="sxx_guava_seg",
    exist_ok=True,
    plots=True,
)
best = Path(model.trainer.save_dir) / "weights" / "best.pt"
if not best.is_file():
    raise RuntimeError("训练结束但没有生成 best.pt")
print("SXX_BEST_MODEL=" + str(best))
'''
        (work / "train.py").write_text(script, encoding="utf-8")
        return self._run(["kernels", "push", "-p", str(work), "--accelerator", "NvidiaTeslaT4"], timeout=600)

    def status(self, kernel_slug: str) -> str:
        return self._run(["kernels", "status", kernel_slug], timeout=90)

    def logs(self, kernel_slug: str) -> str:
        return self._run(["kernels", "logs", kernel_slug], timeout=90)

    def wait_for_completion(
        self, kernel_slug: str, timeout_seconds: int = 24 * 60 * 60,
        poll_interval: int = 30, on_update: Callable[[str], None] | None = None,
    ) -> str:
        if timeout_seconds <= 0 or poll_interval < 5:
            raise KaggleError("云端任务超时和轮询间隔设置无效。")
        started = time.monotonic()
        terminal_success = ("COMPLETE", "COMPLETED", "SUCCEEDED")
        terminal_failure = ("ERROR", "FAILED", "CANCELLED", "CANCELED")
        previous_logs = ""
        while True:
            current = self.status(kernel_slug)
            upper = current.upper()
            if on_update:
                on_update(current)
            if any(state in upper for state in terminal_success):
                return current
            if any(state in upper for state in terminal_failure):
                raise KaggleError("Kaggle 训练任务未成功结束：" + current[-1500:])
            if on_update:
                try:
                    current_logs = self.logs(kernel_slug)
                    if current_logs:
                        delta = current_logs[len(previous_logs):] if current_logs.startswith(previous_logs) else current_logs
                        if delta:
                            on_update(delta)
                        previous_logs = current_logs
                except KaggleError:
                    # Logs can be unavailable briefly while the kernel is starting.
                    pass
            if time.monotonic() - started >= timeout_seconds:
                raise KaggleError("等待 Kaggle 训练超时；任务状态仍可在 Kaggle Notebook 页面查看。")
            time.sleep(poll_interval)

    def download_output(self, kernel_slug: str, destination: Path) -> Path:
        target = destination.resolve()
        target.mkdir(parents=True, exist_ok=True)
        self._run(["kernels", "output", kernel_slug, "-p", str(target)], timeout=3600)
        if not any(p.is_file() for p in target.rglob("*")):
            raise KaggleError("远程任务没有返回任何文件；请检查 Notebook 是否完成及输出目录。")
        return target

    def download_trained_model(self, kernel_slug: str, destination: Path) -> tuple[Path, str]:
        output = self.download_output(kernel_slug, destination)
        candidates = sorted(output.rglob("best.pt"))
        if not candidates:
            raise KaggleError("远程训练输出中没有 best.pt，模型不会被标记为训练成功。")
        model = candidates[0]
        return model, sha256_file(model)

    def submit_training_job(
        self, request: TrainingRequest, dataset_slug: str, kernel_slug: str,
        work_dir: Path, output_dir: Path, on_update: Callable[[str], None] | None = None,
    ) -> tuple[Path, str]:
        source = request.validate()
        work_dir = work_dir.resolve()
        work_dir.mkdir(parents=True, exist_ok=True)
        custom_weights = Path(request.weights).expanduser()
        if not custom_weights.is_file():
            custom_weights = None
        def report(message: str) -> None:
            if on_update:
                on_update(message)

        report("步骤 1/6：正在验证 Kaggle API 凭证和账号连接……")
        self.verify()
        report("步骤 2/6：连接成功。正在复制数据集到临时上传目录；数据量较大时可能需要几分钟……")
        self.create_private_dataset(
            source, dataset_slug, "SXX Guava Training Data",
            staging_parent=work_dir, weights=custom_weights,
        )
        report("步骤 3/6：私有数据集上传完成。正在提交启用 NVIDIA GPU 的 Kaggle 训练任务……")
        self.create_training_kernel(request, dataset_slug, kernel_slug, work_dir / "kernel")
        report("步骤 4/6：训练任务已提交。正在等待 Kaggle 分配 GPU 并运行训练……")
        self.wait_for_completion(kernel_slug, on_update=on_update)
        report("步骤 5/6：云端训练已完成，正在下载 best.pt……")
        downloaded, digest = self.download_trained_model(kernel_slug, output_dir / "download")
        report("步骤 6/6：模型已下载，正在执行 SHA-256 校验并保存到软件目录……")
        final_dir = output_dir.resolve()
        final_dir.mkdir(parents=True, exist_ok=True)
        final_model = final_dir / (kernel_slug.split("/")[-1] + "_best.pt")
        shutil.move(str(downloaded), str(final_model))
        if sha256_file(final_model) != digest:
            final_model.unlink(missing_ok=True)
            raise KaggleError("下载模型的 SHA-256 校验失败，文件已丢弃。")
        return final_model, digest


def sha256_file(path: Path) -> str:
    import hashlib

    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def safe_dataset_copy(source: Path, destination: Path) -> Path:
    """Copy only the selected dataset tree; reject symlinks and oversized archives."""
    src = source.resolve()
    dst = destination.resolve()
    if not src.is_dir():
        raise KaggleError(f"数据集目录不存在：{src}")
    if dst == src or src in dst.parents:
        raise KaggleError("上传暂存目录不能位于原始数据集目录内部。")
    if any(item.is_symlink() for item in src.rglob("*")):
        raise KaggleError("原始数据集中存在符号链接，已停止上传以防止读取目录外文件。")
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst, symlinks=False, ignore=shutil.ignore_patterns(
        ".git", "__pycache__", ".DS_Store", "runs", "output", "outputs"
    ))
    for item in dst.rglob("*"):
        if item.is_symlink():
            raise KaggleError("数据集中发现符号链接，已停止上传。")
    return dst
