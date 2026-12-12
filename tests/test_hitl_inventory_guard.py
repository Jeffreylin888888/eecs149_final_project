import json
import threading
import unittest
import urllib.error
import urllib.request
from unittest.mock import patch
import hitl_sim


class InventoryCommandGuardTests(unittest.TestCase):
    def test_manual_pick_drop_cycle_cannot_bypass_vision_inventory(self):
        server = hitl_sim.ThreadingHTTPServer(("127.0.0.1", 0), hitl_sim.HitlHandler)
        thread = threading.Thread(
            target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True
        )
        thread.start()
        try:
            with (
                patch.object(hitl_sim, "TASK_DATA", {"task_id": "vision-delivery"}),
                patch.object(hitl_sim, "send_robot_cmd") as send,
            ):
                for cmd in ("P", "D", "C"):
                    request = urllib.request.Request(
                        f"http://127.0.0.1:{server.server_port}/control",
                        data=json.dumps({"cmd": cmd}).encode(),
                        headers={"Content-Type": "application/json"},
                    )
                    with self.assertRaises(urllib.error.HTTPError) as error:
                        urllib.request.urlopen(request)
                    self.assertEqual(error.exception.code, 409)
                send.assert_not_called()
        finally:
            server.shutdown()
            server.server_close()
            thread.join(1)


if __name__ == "__main__":
    unittest.main()
