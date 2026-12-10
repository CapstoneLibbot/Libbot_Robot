import json
import time
import unittest
from unittest.mock import MagicMock, patch

from hardware.patrol_evidence import PatrolEvidenceUploader, build_patrol_evidence_payload
from hardware.patrol_vision import (
    AsyncEvidenceQueue,
    FrameRingBuffer,
    SpatialLatch,
    estimate_object_pose,
    is_fallen_book_label,
)
from skills.patrol_skill import PatrolSkill
from state.blackboard import Blackboard


class PatrolVisionTests(unittest.TestCase):
    def test_frame_ring_buffer_picks_lowest_angular_velocity(self):
        buf = FrameRingBuffer(maxlen=5)
        buf.push(b"blurry", angular_z=0.85, sequence=1)
        buf.push(b"sharpest", angular_z=-0.03, sequence=2)
        buf.push(b"medium", angular_z=0.25, sequence=3)

        best = buf.best_sharp_frame(window=3)
        self.assertIsNotNone(best)
        self.assertEqual(best.jpeg_bytes, b"sharpest")

    def test_spatial_latch_deduplicates_per_execution_and_category(self):
        latch = SpatialLatch()
        self.assertTrue(latch.try_latch("exec-1", "FALLEN_BOOK", {"x": 1.0, "y": 2.0}, radius_m=0.7))
        self.assertFalse(latch.try_latch("exec-1", "FALLEN_BOOK", {"x": 1.3, "y": 2.2}, radius_m=0.7))
        # Different category at the same spot is allowed.
        self.assertTrue(latch.try_latch("exec-1", "OBSTACLE_AVOIDED", {"x": 1.0, "y": 2.0}, radius_m=0.9))
        # Different execution is allowed.
        self.assertTrue(latch.try_latch("exec-2", "FALLEN_BOOK", {"x": 1.0, "y": 2.0}, radius_m=0.7))
        # Distant point in same execution & category is allowed.
        self.assertTrue(latch.try_latch("exec-1", "FALLEN_BOOK", {"x": 3.0, "y": 2.0}, radius_m=0.7))

    def test_estimate_object_pose_projects_forward(self):
        pose = {"x": 2.0, "y": 1.0, "theta": 0.0}
        obj = estimate_object_pose(pose, [540, 400, 200, 150], frame_width=1280, frame_height=720)
        self.assertIsNotNone(obj)
        self.assertGreater(obj["x"], 2.0)
        self.assertAlmostEqual(obj["y"], 1.0, delta=0.3)

    def test_fallen_book_label_matching(self):
        self.assertTrue(is_fallen_book_label("book"))
        self.assertTrue(is_fallen_book_label("Cardboard Box"))
        self.assertTrue(is_fallen_book_label("FALLEN_BOOK"))
        self.assertFalse(is_fallen_book_label("person"))

    def test_async_evidence_queue_retries_and_counts(self):
        attempts = {"count": 0}

        def _upload(job):
            attempts["count"] += 1
            if attempts["count"] == 1:
                raise RuntimeError("transient network error")
            return {"upload_status": "UPLOADED"}

        q = AsyncEvidenceQueue(_upload, max_retries=1, retry_delay_sec=0.05)
        try:
            q.enqueue({"evidence_id": "ev-1"})
            self.assertTrue(q.flush(timeout_sec=2.0))
            self.assertEqual(q.uploaded_count, 1)
            self.assertEqual(q.failed_count, 0)
        finally:
            q.stop(timeout_sec=1.0)


class PatrolEvidenceContractTests(unittest.TestCase):
    def test_build_payload_includes_object_pose_and_qr_code(self):
        payload = build_patrol_evidence_payload(
            job_id="job-1",
            runtime_id="real",
            execution_id="exec-1",
            evidence_id="ev-1",
            evidence_type="OBSERVATION",
            path_id="P1",
            image=b"jpeg-bytes",
            observed_at_utc="2026-12-10T10:00:00Z",
            category="FALLEN_BOOK",
            severity="HIGH",
            robot_pose={"x": 1.0, "y": 2.0, "theta": 0.0},
            object_pose={"x": 2.1, "y": 2.05},
            qr_code="BOOK-00123",
        )
        self.assertEqual(payload["category"], "FALLEN_BOOK")
        self.assertEqual(payload["objectPose"], {"x": 2.1, "y": 2.05})
        self.assertEqual(payload["qrCode"], "BOOK-00123")
        self.assertEqual(payload["uploadStatus"], "UPLOADED")

    def test_uploader_sends_json_with_object_pose_and_qr(self):
        uploader = PatrolEvidenceUploader("http://127.0.0.1:5205", "job-1", "real", "exec-1")
        with patch.object(uploader, "_json_request", return_value={"objectKey": "k1", "uploadStatus": "UPLOADED"}) as req_mock:
            res = uploader.upload_and_record(
                evidence_id="ev-1",
                evidence_type="OBSERVATION",
                path_id="P1",
                image=b"abc",
                observed_at_utc="2026-12-10T10:00:00Z",
                category="FALLEN_BOOK",
                severity="HIGH",
                object_pose={"x": 1.5, "y": 2.5},
                qr_code="BOOK-99",
            )
        self.assertEqual(res["upload_status"], "UPLOADED")
        sent_body = req_mock.call_args.kwargs["body"]
        self.assertEqual(sent_body["objectPose"], {"x": 1.5, "y": 2.5})
        self.assertEqual(sent_body["qrCode"], "BOOK-99")


class PatrolSkillZeroStopTests(unittest.TestCase):
    def test_detects_fallen_book_while_moving_and_completes_without_stopping(self):
        bb = Blackboard()
        bb.set_internal("_job_id", "job-1")
        bb.set_internal("_execution_id", "exec-fb-1")

        poses = [
            {"x": 0.0, "y": 0.0, "theta": 0.0},
            {"x": 0.5, "y": 0.0, "theta": 0.0},
            {"x": 1.0, "y": 0.0, "theta": 0.0},
            {"x": 1.5, "y": 0.0, "theta": 0.0},
        ]
        pose_idx = {"i": 0}

        def _pose():
            idx = min(pose_idx["i"], len(poses) - 1)
            pose_idx["i"] += 1
            return dict(poses[idx])

        seq = {"n": 0}

        def _perception():
            seq["n"] += 1
            return {
                "sequence": seq["n"],
                "image_bytes": b"fake-jpeg",
                "width": 1280,
                "height": 720,
                "detections": [{"label": "book", "confidence": 0.88, "box": [540, 420, 180, 140]}],
            }

        def _navigate(target):
            time.sleep(0.22)
            return {"move_status": "COMPLETED"}

        navigator = MagicMock()
        navigator.navigate.side_effect = _navigate
        media = MagicMock()
        media.post_json.return_value = {"upload_status": "UPLOADED"}
        rpc = MagicMock()
        batteries = iter([88.0, 86.5])

        skill = PatrolSkill(
            navigator,
            media_client=media,
            rpc_client=rpc,
            pose_provider=_pose,
            twist_provider=lambda: {"angularZ": 0.02},
            battery_provider=lambda: next(batteries, 86.5),
            perception_provider=_perception,
            vision_poll_sec=0.05,
            fallen_book_consecutive_frames=2,
        )
        res = skill.execute(bb, {"waypoints": [{"x": 1.5, "y": 0.0, "theta": 0.0, "path_id": "P1"}]})

        self.assertEqual(res.status, "SUCCEEDED")
        self.assertEqual(res.data["move_status"], "COMPLETED")
        self.assertGreater(res.data["actual_distance_m"], 0.4)
        self.assertEqual(res.data["battery_start_pct"], 88.0)
        self.assertEqual(res.data["battery_end_pct"], 86.5)
        self.assertEqual(len(res.data["observations"]), 1)
        obs = res.data["observations"][0]
        self.assertEqual(obs["category"], "FALLEN_BOOK")
        self.assertEqual(obs["severity"], "HIGH")
        self.assertIsNotNone(obs["object_pose"])
        media.post_json.assert_called_once()
        self.assertEqual(media.post_json.call_args[0][0], "/api/workflow-data/patrol/evidence")
        self.assertEqual(media.post_json.call_args[0][1]["category"], "FALLEN_BOOK")

    def test_records_avoided_obstacle_without_blocking_navigation(self):
        bb = Blackboard()
        bb.set_internal("_execution_id", "exec-avoid-1")

        monitor = MagicMock()
        monitor.get_latest_perception.return_value = {
            "sequence": 1,
            "image_bytes": b"avoid-jpeg",
            "detections": [],
        }
        monitor.check_avoided_obstacle.return_value = {
            "detected": True,
            "sensor_sources": ["ultrasonic"],
            "pose": {"x": 1.2, "y": 0.5, "theta": 0.0},
        }

        def _navigate(target):
            time.sleep(0.15)
            return {"move_status": "COMPLETED"}

        navigator = MagicMock()
        navigator.navigate.side_effect = _navigate
        media = MagicMock()
        media.post_json.return_value = {"upload_status": "UPLOADED"}

        skill = PatrolSkill(
            navigator,
            obstacle_monitor=monitor,
            media_client=media,
            pose_provider=lambda: {"x": 1.2, "y": 0.5, "theta": 0.0},
            vision_poll_sec=0.05,
        )
        res = skill.execute(bb, {"waypoints": [{"x": 2.0, "y": 0.5, "theta": 0.0}]})

        self.assertEqual(res.status, "SUCCEEDED")
        self.assertEqual(res.data["avoided_obstacles_count"], 1)
        self.assertEqual(len(res.data["observations"]), 1)
        self.assertEqual(res.data["observations"][0]["category"], "OBSTACLE_AVOIDED")
        monitor.wait_for_clear.assert_not_called()
        media.post_json.assert_called_once()


if __name__ == "__main__":
    unittest.main()
