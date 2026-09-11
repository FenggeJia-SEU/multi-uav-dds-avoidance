import importlib.util
import pathlib
import unittest


SCRIPT = pathlib.Path(__file__).parents[2] / "real_uav" / "yolo_object_detection_sender.py"
SPEC = importlib.util.spec_from_file_location("yolo_object_detection_sender", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class FakeTensor:
    def __init__(self, values): self.values = values
    def cpu(self): return self
    def tolist(self): return self.values


class FakeBoxes:
    xywhn = FakeTensor([[0.4, 0.5, 0.2, 0.3], [0.7, 0.6, 0.1, 0.2]])
    conf = FakeTensor([0.91, 0.82])
    cls = FakeTensor([1.0, 4.0])


class FakeSocket:
    def __init__(self): self.sent = []
    def sendto(self, payload, destination): self.sent.append((payload, destination))


class YoloObjectDetectionSenderTests(unittest.TestCase):
    def test_encodes_complete_ordered_frame(self):
        sock = FakeSocket()
        result = type("Result", (), {"boxes": FakeBoxes()})()
        count = MODULE.send_result(sock, ("127.0.0.1", 15011), 3, 9,
                                   1700000000000, result, 16)
        self.assertEqual(2, count)
        self.assertEqual(2, len(sock.sent))
        self.assertTrue(sock.sent[0][0].startswith(
            b"OBJECT_DETECTION_V1,3,9,1700000000000,0,2,1,0.91"))
        self.assertIn(b",1,2,4,0.82,", sock.sent[1][0])

    def test_encodes_explicit_empty_frame(self):
        sock = FakeSocket()
        result = type("Result", (), {"boxes": None})()
        self.assertEqual(0, MODULE.send_result(
            sock, ("127.0.0.1", 15011), 3, 10, 1700000000100, result, 16))
        self.assertEqual(
            b"OBJECT_DETECTION_V1,3,10,1700000000100,0,0,0,0.0,0.0,0.0,0.0,0.0,-1.0",
            sock.sent[0][0])

    def test_maps_model_classes_to_stable_inspection_classes(self):
        sock = FakeSocket()
        result = type("Result", (), {"boxes": FakeBoxes()})()
        mapping = MODULE.parse_class_map("1:2,4:5")
        count = MODULE.send_result(sock, ("127.0.0.1", 15011), 3, 11,
                                   1700000000200, result, 16, mapping)
        self.assertEqual(2, count)
        self.assertIn(b",0,2,2,0.91,", sock.sent[0][0])
        self.assertIn(b",1,2,5,0.82,", sock.sent[1][0])

    def test_rejects_invalid_semantic_class_map(self):
        with self.assertRaises(ValueError):
            MODULE.parse_class_map("0:9")


if __name__ == "__main__":
    unittest.main()
