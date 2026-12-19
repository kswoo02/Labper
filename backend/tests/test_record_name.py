import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
from labper.record_pub import record_name  # noqa: E402


def test_record_name_has_no_extension():
    assert record_name("cup_pour6.csv") == "cup_pour6"
    assert record_name("cup_pour6") == "cup_pour6"
    assert record_name("/a/b/check_steps.csv") == "check_steps"
    assert record_name("") == "" and record_name(None) == ""
