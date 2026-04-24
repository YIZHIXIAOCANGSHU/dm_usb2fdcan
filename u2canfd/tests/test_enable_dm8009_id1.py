import unittest
from unittest import mock

from scripts import enable_dm8009_id1 as script
from scripts.socketcan_damiao import Control_Mode


class EnableDm8009Id1Tests(unittest.TestCase):
    def test_parser_defaults_to_mit_mode(self):
        args = script.build_parser().parse_args([])
        self.assertEqual(args.mode, "mit")
        self.assertEqual(args.keepalive_interval_ms, script.DEFAULT_KEEPALIVE_INTERVAL_MS)

    def test_parser_rejects_custom_interface_argument(self):
        with self.assertRaises(SystemExit):
            script.build_parser().parse_args(["--interface", "can1"])

    def test_build_feedback_views_separates_metrics(self):
        views = script.build_feedback_views("/motor/dm8009_id_01")
        self.assertEqual([view.name for view in views], ["Position", "Velocity", "Torque", "State Code", "Temperatures", "Motor Events"])
        self.assertEqual(views[0].contents, ["/motor/dm8009_id_01/position"])
        self.assertEqual(views[1].contents, ["/motor/dm8009_id_01/velocity"])
        self.assertEqual(views[2].contents, ["/motor/dm8009_id_01/torque"])
        self.assertEqual(views[3].contents, ["/motor/dm8009_id_01/state_code"])
        self.assertEqual(views[4].contents, ["/motor/dm8009_id_01/mos_temp", "/motor/dm8009_id_01/rotor_temp"])

    def test_build_enable_frame_for_velocity_mode(self):
        frame_id, payload = script.build_enable_frame(0x01, Control_Mode.VEL_MODE)
        self.assertEqual(frame_id, 0x201)
        self.assertEqual(payload, bytes([0xFF] * 7 + [0xFC]))

    def test_build_enable_frame_for_mit_mode(self):
        frame_id, payload = script.build_enable_frame(0x01, Control_Mode.MIT_MODE)
        self.assertEqual(frame_id, 0x001)
        self.assertEqual(payload, bytes([0xFF] * 7 + [0xFC]))

    def test_build_enable_frames_all_modes(self):
        frames = script.build_enable_frames(0x01, Control_Mode.VEL_MODE, all_modes=True)
        self.assertEqual([frame_id for frame_id, _ in frames], [0x001, 0x101, 0x201])

    def test_compute_recv_timeout_tracks_keepalive_interval(self):
        self.assertEqual(script.compute_recv_timeout(-1), 0.1)
        self.assertEqual(script.compute_recv_timeout(0), 0.1)
        self.assertEqual(script.compute_recv_timeout(20), 0.01)
        self.assertEqual(script.compute_recv_timeout(400), 0.1)

    def test_maybe_send_keepalive_sends_all_frames_when_due(self):
        transport = mock.Mock()
        frames = [
            (0x001, bytes([0xFF] * 7 + [0xFC])),
            (0x101, bytes([0xFF] * 7 + [0xFC])),
        ]

        next_keepalive_at = script.maybe_send_keepalive(
            transport,
            frames,
            keepalive_interval_seconds=0.02,
            next_keepalive_at=1.0,
            now=1.0,
        )

        self.assertEqual(next_keepalive_at, 1.02)
        self.assertEqual(transport.send.call_args_list, [mock.call(0x001, frames[0][1]), mock.call(0x101, frames[1][1])])

    def test_maybe_send_keepalive_skips_when_not_due(self):
        transport = mock.Mock()
        frames = [(0x001, bytes([0xFF] * 7 + [0xFC]))]

        next_keepalive_at = script.maybe_send_keepalive(
            transport,
            frames,
            keepalive_interval_seconds=0.02,
            next_keepalive_at=1.0,
            now=0.99,
        )

        self.assertEqual(next_keepalive_at, 1.0)
        transport.send.assert_not_called()

    def test_log_feedback_to_rerun_logs_expected_paths(self):
        feedback = mock.Mock(
            position=1.0,
            velocity=2.0,
            torque=3.0,
            state_code=1,
            controller_id=1,
            mos_temp=40.0,
            rotor_temp=45.0,
        )

        with mock.patch.object(script.rr, "set_time") as set_time, mock.patch.object(
            script.rr, "log"
        ) as log:
            script.log_feedback_to_rerun("/motor/dm8009_id_01", 1.5, feedback)

        set_time.assert_called_once_with("feedback_time", duration=1.5)
        logged_paths = [call.args[0] for call in log.call_args_list]
        self.assertEqual(
            logged_paths,
            [
                "/motor/dm8009_id_01/position",
                "/motor/dm8009_id_01/velocity",
                "/motor/dm8009_id_01/torque",
                "/motor/dm8009_id_01/state_code",
                "/motor/dm8009_id_01/mos_temp",
                "/motor/dm8009_id_01/rotor_temp",
                "/motor/dm8009_id_01/events",
            ],
        )


if __name__ == "__main__":
    unittest.main()
