from datetime import timedelta
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock, patch


REPO_ROOT = Path(__file__).resolve().parents[2]
DEVICE_MANAGER_PATH = REPO_ROOT / "utilities" / "device_manager.py"


def _make_fake_modules():
    fake_sg = types.ModuleType("PySimpleGUI")
    fake_sg.WIN_CLOSED = None
    fake_sg.set_global_icon = MagicMock()
    fake_sg.theme = MagicMock()
    fake_sg.Popup = MagicMock()
    fake_sg.popup_scrolled = MagicMock()
    for name in ("Text", "HSeparator", "VSeparator", "Button", "Combo", "Radio", "InputText", "Column", "Table", "ProgressBar", "Submit", "Cancel", "Window"):
        setattr(fake_sg, name, MagicMock())

    fake_dai = types.ModuleType("depthai")
    fake_dai.__version__ = "3.0.0"
    fake_dai.__commit__ = "deadbeef"

    class FakeType:
        AUTO = "AUTO"
        USB = "USB"
        NETWORK = "NETWORK"

    class FakeMemory:
        FLASH = "FLASH"

    class FakeUsbSpeed:
        SUPER = "SUPER"
        HIGH = "HIGH"

    class FakeDeviceBootloader:
        Type = FakeType
        Memory = FakeMemory
        Config = MagicMock
        getEmbeddedBootloaderBinary = staticmethod(lambda _t: [0x01, 0x02])
        getEmbeddedBootloaderVersion = staticmethod(lambda: "0.0.28")

    fake_dai.DeviceBootloader = FakeDeviceBootloader
    fake_dai.UsbSpeed = FakeUsbSpeed
    fake_dai.DeviceInfo = MagicMock
    fake_dai.XLinkDeviceState = MagicMock()
    fake_dai.XLinkProtocol = MagicMock()
    fake_dai.XLinkConnection = MagicMock()
    return fake_sg, fake_dai


def _load_device_manager():
    fake_sg, fake_dai = _make_fake_modules()
    with patch.dict(sys.modules, {"PySimpleGUI": fake_sg, "depthai": fake_dai}):
        spec = importlib.util.spec_from_file_location("device_manager_under_test", DEVICE_MANAGER_PATH)
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
    return module, fake_sg, fake_dai


class DeviceManagerTests(unittest.TestCase):
    def setUp(self):
        self.dm, self.sg, self.dai = _load_device_manager()
        self.window = MagicMock()
        self.window.CurrentLocation.return_value = (100, 100)
        self.window.size = (600, 400)

    def test_check_ip_validates_ipv4_safely(self):
        self.assertTrue(self.dm.check_ip(self.window, "192.168.1.10"))
        self.assertTrue(self.dm.check_ip(self.window, "0.0.0.0"))
        self.assertTrue(self.dm.check_ip(self.window, "255.255.255.255"))
        self.assertFalse(self.dm.check_ip(self.window, "", req=True))
        self.assertTrue(self.dm.check_ip(self.window, "", req=False))

        for bad in ("abc.1.2.3", "-1.0.0.1", "256.0.0.1", "1.2.3", "1.2.3.4.5", "192.168.1.1/24", 12345):
            self.sg.Popup.reset_mock()
            self.assertFalse(self.dm.check_ip(self.window, bad), f"Expected invalid IP: {bad!r}")
            self.sg.Popup.assert_called_once()

    def test_flash_config_usb_uses_usb_branch_when_is_poe_is_false(self):
        mgr = object.__new__(self.dm.DeviceManager)
        mgr.window = self.window
        conf = MagicMock()
        bl = MagicMock()
        bl.getType.return_value = self.dai.DeviceBootloader.Type.USB
        bl.readConfig.return_value = conf
        bl.flashConfig.return_value = (True, "")
        mgr.bl = bl
        mgr.values = {
            "staticBut": True,
            "ip": "",
            "mask": "",
            "gateway": "",
            "dns": "",
            "dnsAlt": "",
            "networkTimeout": "",
            "mac": "",
            "usbTimeout": "3500",
            "usbSpeed": "SUPER",
        }

        result = mgr.flashConfig()
        self.assertTrue(result)
        conf.setUsbTimeout.assert_called_once_with(timedelta(seconds=3.5))
        conf.setUsbMaxSpeed.assert_called_once_with(self.dai.UsbSpeed.SUPER)
        conf.setStaticIPv4.assert_not_called()
        conf.setDynamicIPv4.assert_not_called()
        conf.setMacAddress.assert_not_called()
        bl.flashConfig.assert_called_once_with(conf)

    def test_flash_config_poe_uses_poe_branch_when_is_poe_is_true(self):
        mgr = object.__new__(self.dm.DeviceManager)
        mgr.window = self.window
        conf = MagicMock()
        bl = MagicMock()
        bl.getType.return_value = self.dai.DeviceBootloader.Type.NETWORK
        bl.readConfig.return_value = conf
        bl.flashConfig.return_value = (True, "")
        mgr.bl = bl
        mgr.values = {
            "staticBut": True,
            "ip": "169.254.1.222",
            "mask": "255.255.0.0",
            "gateway": "0.0.0.0",
            "dns": "8.8.8.8",
            "dnsAlt": "8.8.4.4",
            "networkTimeout": "30000",
            "mac": "AA:BB:CC:DD:EE:FF",
            "usbTimeout": "3500",
            "usbSpeed": "SUPER",
        }

        result = mgr.flashConfig()
        self.assertTrue(result)
        conf.setStaticIPv4.assert_called_once_with("169.254.1.222", "255.255.0.0", "0.0.0.0")
        conf.setDnsIPv4.assert_called_once_with("8.8.8.8", "8.8.4.4")
        conf.setNetworkTimeout.assert_called_once_with(timedelta(seconds=30.0))
        conf.setMacAddress.assert_called_once_with("AA:BB:CC:DD:EE:FF")
        conf.setUsbTimeout.assert_not_called()
        conf.setUsbMaxSpeed.assert_not_called()
        bl.flashConfig.assert_called_once_with(conf)

    def test_flash_config_aborts_when_read_config_fails_and_user_cancels(self):
        mgr = object.__new__(self.dm.DeviceManager)
        mgr.window = self.window
        bl = MagicMock()
        bl.readConfig.side_effect = RuntimeError("XLink read failed")
        mgr.bl = bl
        mgr.values = {"usbTimeout": "3500", "usbSpeed": "SUPER"}

        dialog = MagicMock()
        dialog.wait.return_value = False
        with patch.object(self.dm, "AreYouSure", return_value=dialog) as mock_dialog:
            result = mgr.flashConfig()

        self.assertIsNone(result)
        mock_dialog.assert_called_once()
        self.assertIn("XLink read failed", mock_dialog.call_args.kwargs["text"])
        dialog.wait.assert_called_once()
        bl.flashConfig.assert_not_called()

    def test_flash_config_flashes_fresh_config_when_read_config_fails_and_user_confirms(self):
        mgr = object.__new__(self.dm.DeviceManager)
        mgr.window = self.window
        fresh_conf = MagicMock()
        bl = MagicMock()
        bl.getType.return_value = self.dai.DeviceBootloader.Type.USB
        bl.readConfig.side_effect = RuntimeError("No config found")
        bl.flashConfig.return_value = (True, "")
        mgr.bl = bl
        mgr.values = {"usbTimeout": "3500", "usbSpeed": "SUPER"}

        dialog = MagicMock()
        dialog.wait.return_value = True
        with patch.object(self.dm, "AreYouSure", return_value=dialog) as mock_dialog, patch.object(
            self.dm.dai.DeviceBootloader, "Config", return_value=fresh_conf
        ) as mock_config_ctor:
            result = mgr.flashConfig()

        self.assertTrue(result)
        mock_dialog.assert_called_once()
        self.assertIn("No config found", mock_dialog.call_args.kwargs["text"])
        dialog.wait.assert_called_once()
        mock_config_ctor.assert_called_once()
        fresh_conf.setUsbTimeout.assert_called_once_with(timedelta(seconds=3.5))
        fresh_conf.setUsbMaxSpeed.assert_called_once_with(self.dai.UsbSpeed.SUPER)
        bl.flashConfig.assert_called_once_with(fresh_conf)

    def test_search_device_filters_gate_devices_and_preserves_index_mapping(self):
        gate_dev = MagicMock()
        gate_dev.state.name = "X_LINK_GATE"
        gate_dev.getDeviceId.return_value = "rvc4-gate"
        gate_dev.name = "OAK-4"

        usb_dev = MagicMock()
        usb_dev.state.name = "X_LINK_BOOTLOADER"
        usb_dev.getDeviceId.return_value = "rvc2-usb"
        usb_dev.name = "OAK-D"

        self.dai.XLinkConnection.getAllConnectedDevices.return_value = [gate_dev, usb_dev]

        table_elem = MagicMock()
        sd = object.__new__(self.dm.SearchDevice)
        sd.window = MagicMock()
        sd.window.__getitem__.side_effect = lambda key: table_elem
        sd.search_devices()

        self.assertEqual(sd.infos, [usb_dev])
        table_elem.update.assert_called_once_with(values=[["rvc2-usb", "OAK-D", str(usb_dev.state)]])

        sd.window.Read.side_effect = [(("table", "+CLICKED+", (0, 0)), {})]
        selected = sd.wait()
        self.assertIs(selected, usb_dev)

    def test_factory_reset_unlinks_temp_file(self):
        created_paths = []
        fake_bl = MagicMock()
        fake_bl.getType.return_value = self.dai.DeviceBootloader.Type.USB

        def fake_flash(_progress, path):
            created_paths.append(Path(path))
            self.assertTrue(Path(path).is_file())
            return True, ""

        fake_bl.flashBootloader.side_effect = fake_flash
        self.dm.dai.DeviceBootloader = MagicMock(return_value=fake_bl)
        self.dm.dai.DeviceBootloader.Type = self.dai.DeviceBootloader.Type
        self.dm.dai.DeviceBootloader.Memory = self.dai.DeviceBootloader.Memory
        self.dm.dai.DeviceBootloader.getEmbeddedBootloaderBinary = staticmethod(lambda _t: [0xAA, 0xBB])

        with patch.object(self.dm, "Progress", return_value=MagicMock()):
            self.dm.factoryReset(MagicMock(), self.dai.DeviceBootloader.Type.USB)

        self.assertEqual(len(created_paths), 1)
        self.assertFalse(created_paths[0].exists(), f"Temp file leaked: {created_paths[0]}")

    def test_select_device_placeholder_does_not_access_missing_progress_element(self):
        mgr = object.__new__(self.dm.DeviceManager)
        mgr.bl = MagicMock()
        mgr.window = MagicMock()
        mgr.window.read.side_effect = [
            ("devices", {"devices": "Select device"}),
            (self.sg.WIN_CLOSED, {}),
        ]
        mgr.closeDevice = MagicMock()
        mgr.resetGui = MagicMock()

        mgr.run()
        mgr.closeDevice.assert_called_once()
        mgr.resetGui.assert_called_once()
        mgr.window.Element.assert_not_called()


if __name__ == "__main__":
    unittest.main()
