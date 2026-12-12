"""File selection only. No HTTP, CAN or true hardware."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).absolute().parents[1]))
from v67_control.guard import Commission
from v67_control.server import load_commission

class SelectCommission(unittest.TestCase):
    def test_field_acceptance_is_local_and_detailed_report_has_priority(self):
        with tempfile.TemporaryDirectory() as d:
            etc=Path(d)/"etc";etc.mkdir()
            field=Path(d)/"run"/"acceptance.json";field.parent.mkdir()
            cal=etc/"calibration.json";report=etc/"commission.json"
            with patch.object(Commission,"load",return_value=Commission(("unverified",))) as load:
                self.assertFalse(load_commission(etc,field).ready);load.assert_called_with(report,cal)
                field.write_text("test",encoding="utf-8")
                load_commission(etc,field);load.assert_called_with(field,cal)
                report.write_text("{invalid",encoding="utf-8")
                self.assertFalse(load_commission(etc,field).ready);load.assert_called_with(report,cal)
