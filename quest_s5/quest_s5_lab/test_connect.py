"""All transports, server responses, and processes are mocks. No headset required."""
import json
import unittest
from unittest.mock import patch, call

from . import connect_usb as c


DEVICES = """List of devices attached
notquest device product:phone model:Pixel
offline device model:Watch
abcd unauthorized
kit-1 device product:eureka model:Quest_3
192.0.2.9:4567 device product:eureka model:Quest_3
adb-wireless-abcdef._adb-tls-connect._tcp device model:Meta_Quest_3
"""
VALID = {"version": "pilot-5", "opened": 0, "fresh": False}


class Select(unittest.TestCase):
    @patch.object(c, 'status', return_value=dict(VALID,real_available=True,camera_paths={'head':'/dev/a'}))
    @patch.object(c, 'ready', return_value=True)
    def test_reusing_real_service_rejects_different_camera_mapping(self, ready, status):
        with self.assertRaises(RuntimeError):
            c.ensure_service(180, ['--real', '--camera-head', '/dev/b'])
        self.assertIsNone(c.ensure_service(180, ['--real', '--camera-head', '/dev/a']))

    def test_usb_and_explicit_network(self):
        self.assertEqual(c.headsets(DEVICES), ["kit-1"])
        for key in ("192.0.2.9:4567", "adb-wireless-abcdef._adb-tls-connect._tcp"):
            self.assertEqual(c.headsets(DEVICES, key), [key])
        for key in ("notquest", "abcd", "192.0.2.9:4568"):
            self.assertEqual(c.headsets(DEVICES, key), [])
        with self.assertRaises(RuntimeError):
            c.headsets(DEVICES+"other device model:Quest_Pro\n")

    @patch.object(c,"run_adb",return_value=DEVICES)
    def test_missing_wireless_never_connects(self, adb):
        with self.assertRaises(RuntimeError):
            c.wait_device("adb","192.0.2.40:6000")
        adb.assert_called_once_with("adb","devices","-l")

    @patch.object(c.http.client, "HTTPConnection")
    def test_service_version_and_conflict(self, conn):
        request = conn.return_value
        response = request.getresponse.return_value
        response.status = 200
        response.read.return_value = json.dumps(VALID).encode()
        self.assertTrue(c.ready())
        conn.assert_called_once_with("127.0.0.1",8717,timeout=3)
        request.request.assert_called_once_with("GET","/status")
        for payload in (b'{"version":"pilot-2"}', b"{}", b"[]", b"html"):
            response.read.return_value = payload
            with self.assertRaises(RuntimeError):
                c.ready()
        response.status = 302
        with self.assertRaises(RuntimeError):
            c.ready()
        request.request.side_effect = ConnectionRefusedError()
        self.assertFalse(c.ready())

    @patch.object(c.subprocess, "Popen")
    @patch.object(c,"ready",side_effect=[True,False,True])
    def test_reuse_then_start(self, ready, popen):
        self.assertIsNone(c.ensure_service(180))
        popen.assert_not_called()
        popen.return_value.poll.return_value = None
        self.assertIs(c.ensure_service(180),popen.return_value)
        self.assertEqual(popen.call_args.args[0][-4:], ["--port","8717","--minutes","180"])

    @patch.object(c,"run_adb",return_value="")
    @patch.object(c,"status",return_value=VALID)
    def test_reverse_and_url_once(self, status, adb):
        base=("adb","-s","kit-1")
        c.connect("adb","kit-1")
        self.assertEqual(adb.call_args_list,[
            call(*base, "reverse","--list"),
            call(*base, "reverse","--no-rebind","tcp:8717","tcp:8717"),
            call(*base, "shell","am","start","-a","android.intent.action.VIEW",
                 "-d","http://127.0.0.1:8717/","com.oculus.browser")])
        adb.reset_mock()
        adb.return_value = "UsbFfs tcp:8717 tcp:8717\n"
        status.return_value = dict(VALID,opened=1)
        c.connect("adb","kit-1")
        adb.assert_called_once_with(*base,"reverse","--list")
        adb.reset_mock()
        adb.return_value = ""
        c.connect("adb","kit-1")
        self.assertEqual(adb.call_count,2)
        adb.reset_mock()
        c.connect("adb","kit-1",True)
        self.assertEqual(adb.call_count,3)

    @patch.object(c,"run_adb",return_value="UsbFfs tcp:8717 tcp:9100\n")
    @patch.object(c,"status",return_value=VALID)
    def test_do_not_overwrite_other_reverse(self, status, adb):
        with self.assertRaises(RuntimeError):
            c.connect("adb","kit-1")
        self.assertEqual(adb.call_count,1)


if __name__ == "__main__":
    unittest.main()
