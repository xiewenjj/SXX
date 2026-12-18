from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_kaggle_training_is_reachable_from_original_workbench():
    main = (ROOT / "app/ui/main_window.py").read_text(encoding="utf-8")
    dialog = (ROOT / "app/ui/cloud_training_dialog.py").read_text(encoding="utf-8")
    worker = (ROOT / "app/ui/workers.py").read_text(encoding="utf-8")

    assert "CloudTrainingDialog" in main
    assert 'QPushButton("免费云端 GPU 训练")' in main
    assert "self.btn_cloud_train.clicked.connect(self.open_cloud_training)" in main
    assert "dialog.output_model" in main
    assert "class CloudTrainingDialog" in dialog
    assert "QMessageBox.question" in dialog
    assert "QLineEdit.Password" in dialog
    assert "self.api_token.clear()" in dialog
    assert "private=True" in dialog
    assert "class CloudTrainingWorker" in worker
    assert "submit_training_job" in worker


def test_cloud_training_writes_outputs_under_portable_data_directory():
    dialog = (ROOT / "app/ui/cloud_training_dialog.py").read_text(encoding="utf-8")
    assert 'root / "cloud_jobs"' in dialog
    assert 'root / "output" / "cloud_models"' in dialog
    assert "app_data_dir()" in dialog
