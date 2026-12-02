"""专用空仓拨弹ELF必须含唯一入口，并排除正常发射、摩擦轮和整车控制入口。"""
import contextlib
import importlib.util
import io
from pathlib import Path
import subprocess
import sys
import unittest
from unittest import mock
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location("loader_profile",ROOT/"tools/workflow/check_firmware_profile.py")
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
class LoaderProfile(unittest.TestCase):
    def functions(self):
        return (p.CONSUMERS-{"USBTransportProcess","USBTransportProcessRx"}) | p.STARTUP_DIAGNOSTICS | p.COMMISSIONING_LOADER_ACTUATORS | {"RobotCommissioningLoaderCycle"}
    def run_profile(self, functions):
        nm="\n".join("08000000 T "+x for x in functions)
        argv=["check","Basic_Framework_MC02_commissioning_loader.elf","--profile","commissioning","--commissioning-target","loader"]
        with mock.patch.object(sys,"argv",argv),mock.patch.object(p.subprocess,"run",return_value=subprocess.CompletedProcess([],0,nm,"")),contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):p.main()
    def test_loader_is_accepted(self):self.run_profile(self.functions())
    def test_other_actuators_are_rejected(self):
        for name in ("ShootInit","ShootTask","GimbalInit","GimbalTask","ChassisInit","ChassisTask","CommissioningVehicleCmdTask","CommissioningGimbalCmdTask"):
            with self.subTest(name=name),self.assertRaisesRegex(SystemExit,"forbidden"):self.run_profile(self.functions()|{name})
    def test_missing_test_owner_is_rejected(self):
        with self.assertRaisesRegex(SystemExit,"missing"):self.run_profile(self.functions()-{"CommissioningLoaderTask"})
if __name__=="__main__":unittest.main()
