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
    def check(self,symbols,target='integrated'):
        nm='\n'.join('08000000 T '+s for s in symbols)
        argv=['check',f'Basic_Framework_MC02_commissioning_{target}.elf','--profile','commissioning','--commissioning-target',target]
        with mock.patch.object(sys,'argv',argv),mock.patch.object(p.subprocess,'run',return_value=subprocess.CompletedProcess([],0,nm,'')),contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):p.main()
    def test_integrated_is_accepted(self):self.check(self.symbols())
    def test_each_owner_required(self):
        for name in ('CommissioningIntegratedCmdTask','CommissioningFrictionExternalStep','shooter_loader_motor'):
            with self.subTest(name=name),self.assertRaisesRegex(SystemExit,'missing'):self.check(self.symbols()-{name})
    def test_competing_or_automatic_owners_rejected(self):
        for name in ('ShootInit','ShootTask','RobotCMDTask','CommissioningFrictionTask','CommissioningVehicleCmdTask','StartCHASSISTASK'):
            with self.subTest(name=name),self.assertRaises(SystemExit):self.check(self.symbols()|{name})
    def test_aim_requires_usb_start_and_receive(self):
        aim=self.symbols()|{'MX_USB_DEVICE_Init','USBPortStart','VisionInit','VisionSend',
            'MC02CdcHostPortOpen','CommissioningFrictionExternalAimStep',
            'usb_observation','integrated_vision_mode_diag'}
        self.check(aim,'integrated_aim')
        for name in ('MX_USB_DEVICE_Init','USBPortStart','USBTransportProcess',
                     'USBTransportProcessRx','VisionInit','VisionSend','usb_observation'):
            with self.subTest(name=name),self.assertRaisesRegex(SystemExit,'missing'):
                self.check(aim-{name},'integrated_aim')
if __name__=='__main__':unittest.main()
