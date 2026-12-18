"""PX4 topic roots work for both the default and a named namespace."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.transport import public_topics, topic_root


class TopicRootTest(unittest.TestCase):
    def test_named_namespace(self):
        self.assertEqual(topic_root("ual_sim"), "/ual_sim")
        self.assertEqual(public_topics("ual_sim")["request"], "/ual_sim/control/request")

    def test_default_px4_namespace_has_no_double_slash(self):
        self.assertEqual(topic_root(""), "")
        self.assertEqual(public_topics("")["request"], "/control/request")

    def test_surrounding_slashes_are_normalized(self):
        self.assertEqual(topic_root("/ual_sim/"), "/ual_sim")
        self.assertEqual(topic_root("///"), "")


if __name__ == "__main__":
    unittest.main()
