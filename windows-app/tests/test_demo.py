import unittest

from amr_control_center.demo import DemoBackend


class DemoBackendTests(unittest.TestCase):
    def make_demo(self, **options):
        return DemoBackend(**options)

    def until(self, demo, predicate, limit=350):
        for _ in range(limit):
            snapshot = demo.snapshot()
            if predicate(snapshot):
                return snapshot
            demo.advance(0.15)
        self.fail(f"Không đạt trạng thái mong đợi. Cuối: {demo.snapshot()['mission']}")

    def slot(self, snapshot, slot_id):
        return next(slot for slot in snapshot["warehouse"] if slot["id"] == slot_id)

    def node(self, snapshot, node_id):
        return next(node for node in snapshot["nodes"] if node["id"] == node_id)

    def test_counts_finalize_only_after_survey_and_confirmed_placements(self):
        demo = self.make_demo()
        idle = demo.snapshot()
        self.assertIsNone(idle["mission"]["total"])
        self.assertIsNone(idle["mission"]["completed"])
        self.assertTrue(all(slot["physical"] == "UNKNOWN" for slot in idle["warehouse"]))
        self.assertTrue(demo.request("START")["ok"])
        started = demo.snapshot()
        self.assertIsNone(started["home"])
        self.assertTrue(all(cell == -1 for cell in started["map"]["cells"]))
        self.assertFalse(demo.request("START")["ok"])

        surveying = self.until(demo, lambda snap: snap["mission"]["surveying"])
        self.assertIsNone(surveying["mission"]["total"])
        survey = self.until(demo, lambda snap: snap["mission"]["total"] is not None)
        self.assertEqual((survey["mission"]["total"], survey["mission"]["count_a"], survey["mission"]["count_b"]), (3, 2, 1))
        self.assertEqual([item["id"] for item in survey["pallets"]], ["P1", "P2", "P3"])
        self.assertEqual(self.slot(survey, "B11")["physical"], "OBSTACLE")
        self.assertEqual(self.slot(survey, "A11")["physical"], "EMPTY")
        self.assertTrue(self.slot(survey, "A11")["selected"])

        lower = self.until(demo, lambda snap: snap["mission"]["state"] == "DEMO_CONFIRM")
        self.assertEqual(lower["mission"]["completed"], 0)
        self.assertEqual(lower["cargo"], "P1")
        placed = self.until(demo, lambda snap: snap["mission"]["completed"] == 1)
        self.assertEqual(self.slot(placed, "A11")["cargo"], "P1")
        self.assertIsNone(placed["cargo"])
        second = self.until(demo, lambda snap: snap["mission"]["pallet_id"] == "P2")
        self.assertEqual(second["mission"]["destination"], "B21")
        self.assertEqual(self.slot(second, "B11")["physical"], "OBSTACLE")
        done = self.until(demo, lambda snap: snap["readiness"] == "COMPLETE")
        self.assertEqual((done["mission"]["total"], done["mission"]["completed"], done["mission"]["remaining"]), (3, 3, 0))
        self.assertTrue(all(item["result"] for item in done["pallets"]))

    def test_new_session_excludes_previously_stored_pallets(self):
        demo = self.make_demo(scenario="two")
        demo.request("START")
        done = self.until(demo, lambda snap: snap["readiness"] == "COMPLETE")
        self.assertEqual(done["mission"]["completed"], 2)
        self.assertTrue(demo.request("START")["ok"])
        self.assertIsNone(demo.snapshot()["mission"]["total"])
        self.assertGreater(demo.snapshot()["map"]["revision"], done["map"]["revision"])
        done_again = self.until(demo, lambda snap: snap["readiness"] == "COMPLETE")
        self.assertEqual(done_again["mission"]["total"], 0)
        self.assertEqual(sum(slot["physical"] == "OCCUPIED" for slot in done_again["warehouse"]), 2)

    def test_zero_count_is_known_after_empty_survey(self):
        demo = self.make_demo(scenario="empty")
        self.assertIsNone(demo.snapshot()["mission"]["total"])
        demo.request("START")
        done = self.until(demo, lambda snap: snap["readiness"] == "COMPLETE")
        self.assertEqual((done["mission"]["total"], done["mission"]["completed"], done["mission"]["remaining"]), (0, 0, 0))
        self.assertEqual(done["pallets"], [])

    def test_stop_and_start_continue_the_same_phase_in_place(self):
        preserved_fields = (
            "map", "home", "pose", "goal", "path", "trajectory",
            "mission", "warehouse", "pallets", "cargo", "lift",
        )
        stages = (
            "DEMO_SURVEY", "DEMO_NAV_PICK", "DEMO_LIFT", "DEMO_NAV_DROP",
            "DEMO_LOWER", "DEMO_CONFIRM",
        )
        for stage in stages:
            with self.subTest(stage=stage):
                paused = self.make_demo()
                uninterrupted = self.make_demo()
                for demo in (paused, uninterrupted):
                    self.assertTrue(demo.request("START")["ok"])
                    self.until(demo, lambda snap: (
                        snap["mission"]["state"] == stage
                        and (stage != "DEMO_NAV_DROP" or snap["mission"]["pallet_id"] == "P2")
                    ))
                    demo.advance(0.76 if stage == "DEMO_SURVEY" else 0.18)

                moving = paused.snapshot()
                if stage == "DEMO_SURVEY":
                    self.assertGreater(moving["mission"]["survey_detected"], 0)
                    self.assertTrue(any(cell >= 0 for cell in moving["map"]["cells"]))
                elif stage == "DEMO_NAV_DROP":
                    self.assertEqual(moving["mission"]["completed"], 1)
                    self.assertEqual(moving["cargo"], "P2")
                    self.assertTrue(moving["path"])
                    self.assertIsNotNone(moving["goal"])
                    self.assertEqual(moving["telemetry"]["NAV ON/OFF"], "ON")

                self.assertTrue(paused.request("STOP")["ok"])
                paused.advance(5)
                stopped = paused.snapshot()
                self.assertEqual(stopped["readiness"], "STOPPED")
                self.assertTrue(stopped["start"]["resumes_mission"])
                self.assertIsNone(stopped["start"]["blocked_reason"])
                self.assertEqual(stopped["telemetry"]["NAV ON/OFF"], "OFF")
                self.assertEqual(stopped["telemetry"]["Vận tốc tuyến tính v (m/s)"], 0)
                self.assertEqual(stopped["telemetry"]["Vận tốc góc w (rad/s)"], 0)
                for field in preserved_fields:
                    self.assertEqual(stopped[field], moving[field], field)

                self.assertTrue(paused.request("START")["ok"])
                resumed = paused.snapshot()
                self.assertEqual(resumed["readiness"], "RUNNING")
                self.assertFalse(resumed["start"]["resumes_mission"])
                for field in preserved_fields:
                    self.assertEqual(resumed[field], moving[field], field)
                for demo in (paused, uninterrupted):
                    demo.advance(0.05)
                expected = uninterrupted.snapshot()
                resumed = paused.snapshot()
                for field in ("pose", "trajectory", "goal", "path", "mission", "telemetry"):
                    self.assertEqual(resumed[field], expected[field], field)
                done = self.until(paused, lambda snap: snap["readiness"] == "COMPLETE")
                self.assertEqual(done["mission"]["completed"], 3)

    def test_reset_reinitializes_every_node_and_starts_a_clean_scenario(self):
        demo = self.make_demo(scenario="two")
        initial_pose = demo.snapshot()["pose"]
        recovery = demo.request("RESTART_NODE", node_id="planner")
        self.assertEqual(recovery["status"], "ACCEPTED")
        self.assertFalse(demo.request("RESET")["ok"])
        demo.advance(1.1)
        self.assertIsNotNone(self.node(demo.snapshot(), "planner")["recovery"])
        self.assertTrue(demo.request("START")["ok"])
        carrying = self.until(demo, lambda snap: (
            snap["mission"]["state"] == "DEMO_NAV_DROP" and snap["cargo"] == "P2"
        ))
        self.assertEqual(self.slot(carrying, "A11")["physical"], "OCCUPIED")
        self.assertTrue(demo.request("STOP")["ok"])
        self.assertTrue(demo.simulate_fault(True)["ok"])
        before = demo.snapshot()

        reset_ack = demo.request("RESET")
        self.assertEqual(reset_ack["status"], "ACCEPTED")
        resetting = demo.snapshot()
        self.assertEqual(resetting["readiness"], "RESETTING")
        self.assertFalse(demo.request("START")["ok"])
        self.assertFalse(demo.request("RESTART_NODE", node_id="planner")["ok"])
        self.assertTrue(all(node["state"] == "Đang khởi tạo" for node in resetting["nodes"]))
        self.assertTrue(all(node["last_seen"] is None and node["hz"] is None for node in resetting["nodes"]))
        lifecycle_nodes = [node for node in resetting["nodes"] if node["lifecycle"] is not None]
        self.assertTrue(lifecycle_nodes)
        self.assertTrue(all(node["lifecycle"] == "Unconfigured" for node in lifecycle_nodes))

        demo.set_connected(False)
        demo.advance(5)
        reset = demo.snapshot()
        self.assertFalse(reset["connected"])
        self.assertEqual(reset["readiness"], "READY")
        self.assertEqual(reset["mode"], "MANUAL")
        self.assertEqual(reset["scenario"], "two")
        for fresh in (resetting, reset):
            self.assertFalse(fresh["start"]["resumes_mission"])
            self.assertFalse(fresh["lidar_fault"])
            self.assertIsNone(fresh["cargo"])
            self.assertEqual(fresh["lift"], "Đã hạ")
            self.assertEqual(fresh["pose"], initial_pose)
            for field in ("goal", "home"):
                self.assertIsNone(fresh[field], field)
            for field in ("path", "pallets", "obstacles", "trajectory", "scan"):
                self.assertEqual(fresh[field], [], field)
            self.assertGreater(fresh["map"]["revision"], before["map"]["revision"])
            self.assertTrue(all(cell == -1 for cell in fresh["map"]["cells"]))
            for slot in fresh["warehouse"]:
                self.assertEqual(slot["physical"], "UNKNOWN")
                self.assertFalse(slot["selected"])
                for field in ("cargo", "incoming", "obstacle", "updated_at"):
                    self.assertIsNone(slot[field], field)
            mission = fresh["mission"]
            self.assertEqual(mission["state"], "DEMO_IDLE")
            self.assertFalse(mission["surveying"])
            for field in ("total", "completed", "remaining", "survey_detected", "elapsed",
                          "pallet_id", "destination"):
                self.assertIsNone(mission[field], field)
        self.assertEqual(reset["telemetry"]["Encoder trái (xung)"], 0)
        self.assertTrue(all(node["state"] == "Hoạt động" for node in reset["nodes"]))
        self.assertTrue(all(node["error"] is None and node["recovery"] is None for node in reset["nodes"]))
        self.assertEqual(reset["logs"][:len(before["logs"])], before["logs"])
        matching = [item for item in reset["logs"] if item["request_id"] == reset_ack["request_id"]]
        self.assertEqual(len(matching), 1)
        self.assertEqual(matching[0]["code"], "DEMO_RESET_ACK")
        self.assertTrue(matching[0]["ok"])

        demo.set_connected(True)
        demo.advance(5)
        self.assertEqual(demo.snapshot()["readiness"], "READY")
        self.assertTrue(demo.request("START")["ok"])
        self.assertEqual(demo.snapshot()["mission"]["state"], "DEMO_INIT")
        surveyed = self.until(demo, lambda snap: snap["mission"]["total"] is not None)
        self.assertEqual(surveyed["mission"]["total"], 2)
        self.assertEqual(surveyed["mission"]["completed"], 0)
        self.assertEqual(self.slot(surveyed, "A11")["physical"], "EMPTY")
        self.assertTrue(any(cell >= 0 for cell in surveyed["map"]["cells"]))

    def test_paused_start_respects_connection_fault_and_recovery(self):
        demo = self.make_demo()
        demo.request("START")
        self.until(demo, lambda snap: snap["cargo"] is not None)
        self.assertTrue(demo.request("STOP")["ok"])
        held = demo.snapshot()
        demo.request("SET_MODE", mode="AUTO")
        demo.set_connected(False)
        self.assertFalse(demo.request("START")["ok"])
        demo.set_connected(True)
        demo.advance(5)
        self.assertEqual(demo.snapshot()["mission"], held["mission"])
        self.assertFalse(demo.request("START")["ok"])
        self.assertTrue(demo.request("SET_MODE", mode="MANUAL")["ok"])
        demo.simulate_fault(True)
        self.assertIsNotNone(demo.snapshot()["start"]["blocked_reason"])
        self.assertFalse(demo.request("START")["ok"])
        demo.simulate_fault(False)
        demo.request("RESTART_NODE", node_id="lidar")
        self.assertFalse(demo.request("START")["ok"])
        demo.advance(1)
        self.assertTrue(demo.request("START")["ok"])
        resumed = demo.snapshot()
        self.assertEqual(resumed["mission"], held["mission"])
        self.assertEqual(resumed["cargo"], held["cargo"])
        self.assertEqual(resumed["pose"], held["pose"])

    def test_auto_boot_and_reset_run_without_manual_start(self):
        demo = self.make_demo(mode="AUTO", scenario="two")
        self.assertFalse(demo.request("START")["ok"])
        carrying = self.until(demo, lambda snap: snap["cargo"] is not None)
        self.assertEqual(carrying["readiness"], "RUNNING")
        self.assertTrue(demo.request("STOP")["ok"])
        stopped = demo.snapshot()
        self.assertEqual(stopped["readiness"], "STOPPED")
        self.assertFalse(demo.request("START")["ok"])

        reset = demo.request("RESET")
        self.assertEqual(reset["status"], "ACCEPTED")
        self.assertEqual(demo.snapshot()["readiness"], "RESETTING")
        self.assertFalse(demo.request("START")["ok"])
        demo.set_connected(False)
        started = self.until(demo, lambda snap: snap["readiness"] == "RUNNING")
        self.assertFalse(started["connected"])
        self.assertEqual(started["mode"], "AUTO")
        self.assertEqual(started["mission"]["state"], "DEMO_INIT")
        self.assertEqual(started["scenario"], stopped["scenario"])
        self.assertGreater(started["map"]["revision"], stopped["map"]["revision"])
        self.assertIsNone(started["cargo"])
        self.assertIsNone(started["home"])
        self.assertTrue(all(slot["physical"] == "UNKNOWN" for slot in started["warehouse"]))
        self.assertEqual(
            [item["code"] for item in started["logs"][-2:]],
            ["DEMO_RESET_ACK", "DEMO_START"],
        )
        self.assertEqual(started["logs"][-2]["request_id"], reset["request_id"])

        done = self.until(demo, lambda snap: snap["readiness"] == "COMPLETE")
        self.assertEqual(done["mission"]["completed"], 2)
        demo.set_connected(True)
        self.assertFalse(demo.request("START")["ok"])
        demo.advance(5)
        self.assertEqual(demo.snapshot()["mission"], done["mission"])

    def test_stop_during_auto_reset_cancels_the_automatic_run(self):
        demo = self.make_demo(mode="AUTO")
        demo.advance(1)
        self.assertEqual(demo.snapshot()["readiness"], "RUNNING")
        self.assertEqual(demo.request("RESET")["status"], "ACCEPTED")
        self.assertTrue(demo.request("STOP")["ok"])
        demo.advance(2)
        stopped = demo.snapshot()
        self.assertEqual(stopped["readiness"], "STOPPED")
        self.assertFalse(stopped["start"]["resumes_mission"])
        self.assertEqual(stopped["mission"]["state"], "DEMO_IDLE")
        self.assertTrue(any(item["code"] == "DEMO_RESET_ACK" for item in stopped["logs"]))
        self.assertEqual(sum(item["code"] == "DEMO_START" for item in stopped["logs"]), 1)
        self.assertFalse(demo.request("START")["ok"])
        demo.set_connected(False)
        demo.set_connected(True)
        demo.advance(5)
        self.assertEqual(demo.snapshot()["mission"], stopped["mission"])
        self.assertEqual(demo.request("RESET")["status"], "ACCEPTED")
        self.until(demo, lambda snap: snap["readiness"] == "RUNNING")

    def test_mode_changes_do_not_stop_active_task_or_restart_complete(self):
        demo = self.make_demo(scenario="empty")
        self.assertTrue(demo.request("SET_MODE", mode="AUTO")["ok"])
        self.assertEqual(demo.snapshot()["readiness"], "RUNNING")
        self.assertTrue(demo.request("SET_MODE", mode="MANUAL")["ok"])
        self.assertEqual(demo.snapshot()["readiness"], "RUNNING")
        self.assertTrue(demo.request("SET_MODE", mode="AUTO")["ok"])
        complete = self.until(demo, lambda snap: snap["readiness"] == "COMPLETE")
        demo.advance(5)
        self.assertEqual(demo.snapshot()["mission"], complete["mission"])

    def test_stop_remains_latched_through_mode_change_and_reconnect(self):
        demo = self.make_demo()
        demo.request("STOP")
        demo.request("SET_MODE", mode="AUTO")
        demo.set_connected(False)
        self.assertFalse(demo.request("START")["ok"])
        demo.set_connected(True)
        demo.advance(5)
        self.assertEqual(demo.snapshot()["readiness"], "STOPPED")
        self.assertFalse(demo.request("START")["ok"])
        self.assertTrue(demo.request("SET_MODE", mode="MANUAL")["ok"])
        self.assertTrue(demo.request("START")["ok"])

    def test_disconnect_does_not_pause_auto_or_started_manual(self):
        for mode in ("AUTO", "MANUAL"):
            with self.subTest(mode=mode):
                demo = self.make_demo(mode=mode)
                if mode == "MANUAL":
                    demo.request("START")
                demo.set_connected(False)
                demo.advance(5)
                self.assertFalse(demo.snapshot()["connected"])
                self.assertEqual(demo.snapshot()["readiness"], "RUNNING")
                self.assertEqual(demo.snapshot()["mission"]["total"], 3)
                demo.set_connected(True)
                self.assertEqual(demo.snapshot()["mission"]["total"], 3)

    def test_restart_group_and_retained_dependency_error(self):
        demo = self.make_demo(mode="AUTO")
        demo.advance(1)
        ack = demo.request("RESTART_NODE", node_id="planner")
        self.assertEqual(ack["status"], "ACCEPTED")
        starting = demo.snapshot()
        for node_id in ("planner", "controller", "navigator", "behavior"):
            self.assertEqual(self.node(starting, node_id)["state"], "Đang khôi phục")
        demo.advance(2)
        ended = demo.snapshot()
        self.assertEqual(ended["readiness"], "STOPPED")
        self.assertEqual(self.node(ended, "controller")["state"], "Hoạt động")
        self.assertTrue(any(ack["request_id"] == item["request_id"] and item["code"] == "DEMO_RESTART_ACK" and item["ok"] for item in ended["logs"]))
        self.assertFalse(demo.request("RESTART_NODE", node_id="gateway")["ok"])

        demo.simulate_fault(True)
        fault = demo.snapshot()
        self.assertEqual(fault["readiness"], "FAULT")
        self.assertEqual(self.node(fault, "lidar")["state"], "Mất dữ liệu")
        self.assertEqual(self.node(fault, "slam")["state"], "Bị ảnh hưởng")
        demo.simulate_fault(False)
        demo.advance(2)
        recovered = demo.snapshot()
        self.assertEqual(recovered["readiness"], "STOPPED")
        self.assertTrue(any(item["code"] == "DEMO_NO_SCAN" for item in recovered["logs"]))

    def test_failed_restart_and_successful_reset_report_terminal_request_ids(self):
        demo = self.make_demo()
        demo.simulate_fault(True)
        restart_ack = demo.request("RESTART_NODE", node_id="lidar")
        self.assertEqual(restart_ack["status"], "ACCEPTED")
        demo.advance(2)
        reset_ack = demo.request("RESET")
        self.assertEqual(reset_ack["status"], "ACCEPTED")
        demo.advance(2)
        snapshot = demo.snapshot()
        self.assertEqual(snapshot["readiness"], "READY")
        terminal = {item["request_id"]: item for item in snapshot["logs"] if item["request_id"]}
        self.assertEqual(terminal[restart_ack["request_id"]]["code"], "DEMO_RESTART_FAILED")
        self.assertEqual(terminal[reset_ack["request_id"]]["code"], "DEMO_RESET_ACK")
        self.assertFalse(terminal[restart_ack["request_id"]]["ok"])
        self.assertTrue(terminal[reset_ack["request_id"]]["ok"])

    def test_unknown_commands_and_snapshots_cannot_mutate_state(self):
        demo = self.make_demo()
        self.assertEqual(demo.request("PING")["status"], "PONG")
        self.assertFalse(demo.request("SHELL", command_line="whoami")["ok"])
        self.assertFalse(demo.request("SET_MODE", mode="UNSUPPORTED")["ok"])
        self.assertEqual(demo.request("GET_MODE")["mode"], "MANUAL")
        duplicate = demo.snapshot()
        duplicate["warehouse"][0]["physical"] = "OCCUPIED"
        duplicate["map"]["cells"][0] = 100
        self.assertEqual(demo.snapshot()["warehouse"][0]["physical"], "UNKNOWN")
        self.assertEqual(demo.snapshot()["map"]["cells"][0], -1)


if __name__ == "__main__":
    unittest.main()

