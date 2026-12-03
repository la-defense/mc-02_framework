"""空仓发射联动必须包含三台登记证据，禁止普通ShootTask和整车运动入口。"""
import contextlib,importlib.util,io,subprocess,sys,unittest
from pathlib import Path
from unittest import mock
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('shooter_profile',ROOT/'tools/workflow/check_firmware_profile.py')
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
class ShooterProfile(unittest.TestCase):
    def symbols(self):
        return (p.CONSUMERS-{'USBTransportProcess','USBTransportProcessRx'}) | p.STARTUP_DIAGNOSTICS | p.COMMISSIONING_FRICTION_ACTUATORS | {'RobotCommissioningFrictionCycle','shooter_loader_motor','shooter_loader_ref_diag'}
    def check(self,symbols):
        nm='\n'.join('08000000 T '+s for s in symbols)
        argv=['check','Basic_Framework_MC02_commissioning_shooter.elf','--profile','commissioning','--commissioning-target','shooter']
        with mock.patch.object(sys,'argv',argv),mock.patch.object(p.subprocess,'run',return_value=subprocess.CompletedProcess([],0,nm,'')),contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):p.main()
    def test_combined_is_accepted(self):self.check(self.symbols())
    def test_loader_owner_required(self):
        with self.assertRaisesRegex(SystemExit,'missing'):self.check(self.symbols()-{'shooter_loader_motor'})
    def test_normal_fire_and_vehicle_are_rejected(self):
        for name in ('ShootInit','ShootTask','RobotCMDTask','ChassisTask','GimbalTask','CommissioningLoaderTask'):
            with self.subTest(name=name),self.assertRaisesRegex(SystemExit,'forbidden'):self.check(self.symbols()|{name})
if __name__=='__main__':unittest.main()
