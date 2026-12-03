"""整车联动必须保留唯一人工仲裁与外部发射驱动，拒绝独立测试和普通自动发射入口。"""
import contextlib,importlib.util,io,subprocess,sys,unittest
from pathlib import Path
from unittest import mock
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('integrated_profile',ROOT/'tools/workflow/check_firmware_profile.py')
p=importlib.util.module_from_spec(spec);spec.loader.exec_module(p)
class IntegratedProfile(unittest.TestCase):
    def symbols(self):
        return p.CONSUMERS | p.STARTUP_DIAGNOSTICS | p.COMMISSIONING_INTEGRATED_ACTUATORS | {'RobotCommissioningVehicleCycle','RobotCanRuntimeInstall','ChassisMotionDiagnosticInit','shooter_loader_motor','shooter_loader_ref_diag','integrated_ready_diag'}
    def check(self,symbols):
        nm='\n'.join('08000000 T '+s for s in symbols)
        argv=['check','Basic_Framework_MC02_commissioning_integrated.elf','--profile','commissioning','--commissioning-target','integrated']
        with mock.patch.object(sys,'argv',argv),mock.patch.object(p.subprocess,'run',return_value=subprocess.CompletedProcess([],0,nm,'')),contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):p.main()
    def test_integrated_is_accepted(self):self.check(self.symbols())
    def test_each_owner_required(self):
        for name in ('CommissioningIntegratedCmdTask','CommissioningFrictionExternalStep','shooter_loader_motor'):
            with self.subTest(name=name),self.assertRaisesRegex(SystemExit,'missing'):self.check(self.symbols()-{name})
    def test_competing_or_automatic_owners_rejected(self):
        for name in ('ShootInit','ShootTask','RobotCMDTask','CommissioningFrictionTask','CommissioningVehicleCmdTask','StartCHASSISTASK'):
            with self.subTest(name=name),self.assertRaises(SystemExit):self.check(self.symbols()|{name})
if __name__=='__main__':unittest.main()
