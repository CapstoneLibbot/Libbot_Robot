from urllib.error import URLError
from pathlib import Path

from core.context import RobotContext
from hardware.patrol_evidence import PatrolEvidenceUploader
from steps.camera import CaptureImageStep


class Snapshot:
    def __enter__(self):
        return self

    def __exit__(self, *_args):
        pass

    def read(self):
        return b"jpeg-data"


def patrol_context():
    return RobotContext(variables={
        "execution_mode": "real",
        "backend_base_url": "http://backend",
        "job_id": "job-1",
        "selected_endpoint": {"endpoint_id": "endpoint-1", "name": "Kệ A"},
    })


def test_capture_starts_stream_and_uploads_endpoint_evidence(tmp_path, monkeypatch):
    attempts = []
    started = []
    uploaded = []

    def snapshot(*_args, **_kwargs):
        attempts.append(True)
        if len(attempts) == 1:
            raise URLError("stream unavailable")
        return Snapshot()

    class Gateway:
        def _start_camera_stream(self, config):
            started.append(config)

    def upload(_self, **kwargs):
        uploaded.append(kwargs)
        return {"upload_status": "UPLOADED", "object_key": "evidence.jpg"}

    monkeypatch.setattr("steps.camera.request.urlopen", snapshot)
    monkeypatch.setattr(PatrolEvidenceUploader, "upload_and_record", upload)
    result = CaptureImageStep({"output_dir": str(tmp_path), "_runtime_gateway": Gateway()}).execute(patrol_context())

    assert result["status"] == "captured"
    assert Path(result["file_path"]).read_bytes() == b"jpeg-data"
    assert started == [{"fps": 10}]
    assert uploaded[0]["evidence_type"] == "ENDPOINT_CAPTURE"
    assert uploaded[0]["endpoint_id"] == "endpoint-1"
    assert uploaded[0]["endpoint_name"] == "Kệ A"
    assert uploaded[0]["image"] == b"jpeg-data"


def test_capture_reports_upload_failure_and_keeps_local_image(tmp_path, monkeypatch):
    monkeypatch.setattr("steps.camera.request.urlopen", lambda *_args, **_kwargs: Snapshot())
    monkeypatch.setattr(PatrolEvidenceUploader, "upload_and_record", lambda *_args, **_kwargs: {"upload_status": "FAILED", "upload_error": "storage unavailable"})

    result = CaptureImageStep({"output_dir": str(tmp_path)}).execute(patrol_context())

    assert result["status"] == "error"
    assert result["error"] == "storage unavailable"
    assert result["upload_status"] == "FAILED"
    assert len(list(tmp_path.glob("*.jpg"))) == 1
