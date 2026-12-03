"""摩擦轮专用映像必须保留测试入口，拒绝拨弹、普通发射及整车运动入口。"""
import contextlib
import importlib.util
import io
from pathlib import Path
import subprocess
import sys
import unittest
from unittest import mock
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('friction_profile',ROOT/'tools/workflow/check_firmware_profile.py')
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
class FrictionProfile(unittest.TestCase):
    def functions(self):
        return (p.CONSUMERS-{'USBTransportProcess','USBTransportProcessRx'}) | p.STARTUP_DIAGNOSTICS | p.COMMISSIONING_FRICTION_ACTUATORS | {'RobotCommissioningFrictionCycle'}
    def run_profile(self,functions):
        nm='\n'.join('08000000 T '+x for x in functions)
        argv=['check','Basic_Framework_MC02_commissioning_friction.elf','--profile','commissioning','--commissioning-target','friction']
        with mock.patch.object(sys,'argv',argv),mock.patch.object(p.subprocess,'run',return_value=subprocess.CompletedProcess([],0,nm,'')),contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):p.main()
    def test_friction_is_accepted(self):self.run_profile(self.functions())
    def test_other_actuators_are_rejected(self):
        for name in ('ShootInit','ShootTask','CommissioningLoaderInit','CommissioningLoaderTask','GimbalInit','GimbalTask','ChassisInit','ChassisTask','CommissioningVehicleCmdTask'):
            with self.subTest(name=name),self.assertRaisesRegex(SystemExit,'forbidden'):self.run_profile(self.functions()|{name})
    def test_missing_owner_is_rejected(self):
        with self.assertRaisesRegex(SystemExit,'missing'):self.run_profile(self.functions()-{'CommissioningFrictionTask'})
if __name__=='__main__':unittest.main()
