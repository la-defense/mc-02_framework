"""诊断记录解码与读前后序号检查；不接探针。"""
import importlib.util
from pathlib import Path
import struct
import sys
import unittest
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"tools/diagnostics"))
import protocol_observer_read as observer
import protocol_observer_serial as serial_tool

class ObserverReadTest(unittest.TestCase):
    def record(self):
        data=bytearray(112)
        struct.pack_into("<13I",data,0,2,observer.MAGIC,1,1,0,0,1,0,100,100,7,0,0)
        struct.pack_into("<2sB6fH",data,52,b"SP",1,1,2,3,-.2,-2,-3,0)
        return {"sequence_before":2,"sequence_after":2,"observer_words":list(struct.unpack("<28I",data))}
    def test_only_neutral_transmission(self):
        self.assertEqual(serial_tool.neutral_frame().hex(),
                         "5350000000000000000000000000000000000000000000000000009971")
    def test_history_survives_expiry(self):
        result=observer.decode(self.record())
        self.assertAlmostEqual(result["last_frame"]["pitch_rad"],-.2)
        self.assertEqual(result["sample"]["mode"],0)
        self.assertEqual(result["actuator_output"],"absent")
    def test_odd_changed_unknown_and_wrong_size(self):
        for field,value in (("sequence_before",1),("sequence_after",4)):
            raw=self.record();raw[field]=value
            with self.assertRaises(ValueError): observer.decode(raw)
        raw=self.record();raw["observer_words"][1]=0
        with self.assertRaises(ValueError): observer.decode(raw)
        raw=self.record();raw["observer_words"].pop()
        with self.assertRaises(ValueError): observer.decode(raw)
    def test_stale_sample_must_be_zero(self):
        raw=self.record();raw["observer_words"][22]=1
        with self.assertRaises(ValueError): observer.decode(raw)
    def test_command_set_has_only_reads(self):
        self.assertTrue(all(field.command=="mdw" for field in observer.FIELDS.values()))
        self.assertEqual(observer.FIELDS["observer_words"].count,28)

if __name__=="__main__": unittest.main()
