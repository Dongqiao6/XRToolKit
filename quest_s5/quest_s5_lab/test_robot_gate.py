import unittest
from types import SimpleNamespace
from .robot_gate import RobotGate
from .robot_bridge import RobotCommands, DriverFeedback, combined_axes


class RobotGateTest(unittest.TestCase):
    def test_real_pose_and_grip_are_one_complete_message(self):
        bridge = RobotCommands()
        hands = {s: {'pose': [0, 1, -1, 0, 0, 0, 1], 'grip': 0.0, 'trigger': 0.0}
                 for s in ('left', 'right')}
        poses, joy = bridge.update(hands, 1.0, enabled=True)
        packet = combined_axes(poses, joy[0])
        self.assertEqual(len(packet), 22)
        self.assertEqual(packet[8:11], [1.0, 0.0, 1.0])
        poses, joy = bridge.update({}, 1.1, enabled=False)
        self.assertEqual(combined_axes(poses, joy[0]), [])

    def test_requires_recent_feedback_from_both_arms(self):
        feedback = DriverFeedback()
        state = SimpleNamespace(connected=True, edg_active=True, feedback_fresh=True,
                                gripped=False, latched=False, gripper_configured=True,
                                fault=False, tcp=[0.] * 6, joints=[0.] * 6)
        feedback.update('left', state, 1.0)
        self.assertFalse(feedback.status(1.1)['ready'])
        feedback.update('right', state, 1.1)
        self.assertTrue(feedback.status(1.15)['ready'])
        state.feedback_fresh=False
        feedback.update('right', state, 1.16)
        self.assertFalse(feedback.status(1.17)['ready'])
        state.feedback_fresh=True
        feedback.update('right', state, 1.18)
        state.fault=True
        feedback.update('right', state, 1.19)
        self.assertFalse(feedback.status(1.20)['ready'])
        state.fault=False
        feedback.update('right', state, 1.21)
        self.assertFalse(feedback.status(1.4)['ready'])

    def test_webxr_forward_maps_to_robot_forward(self):
        bridge = RobotCommands()
        hands = {s: {'pose': [0, 1, -1, 0, 0, 0, 1], 'grip': 0.0, 'trigger': 0.0}
                 for s in ('left', 'right')}
        poses, joy = bridge.update(hands, 1.0, enabled=True)
        self.assertEqual(poses['left'][0], (1.0, 0.0, 1.0))
        self.assertEqual(joy[0][:2], [0.0, 0.0])

    def test_ui_buttons_do_not_toggle_real_grippers(self):
        bridge = RobotCommands()
        hands = {s: {'pose': [0, 0, 0, 0, 0, 0, 1], 'grip': 0.0, 'trigger': 0.0}
                 for s in ('left', 'right')}
        hands['left']['X'] = True
        hands['right']['A'] = True
        _, joy = bridge.update(hands, 1.0, enabled=True)
        self.assertEqual(joy[1][0], 0)
        self.assertEqual(joy[1][2], 0)

    def test_released_hand_cannot_change_gripper(self):
        gate = RobotGate()
        hands = {s: {'pose': [0, 0, 0, 0, 0, 0, 1], 'grip': 0.0, 'trigger': 0.0}
                 for s in ('left', 'right')}
        gate.accept(hands, 1.0, enabled=True)
        hands['left'].update(grip=1.0, trigger=0.7)
        gate.accept(hands, 1.1, enabled=True)
        hands['left'].update(grip=0.0, trigger=0.0)
        self.assertEqual(gate.accept(hands, 1.2, enabled=True)['left']['trigger'], 0.7)

    def test_regrip_releases_that_side_and_holds_gripper(self):
        gate = RobotGate()
        hands = {s: {'pose': [0, 0, 0, 0, 0, 0, 1], 'grip': 0.0, 'trigger': 0.6}
                 for s in ('left', 'right')}
        gate.accept(hands, 1.0, enabled=True)
        hands['left'].update(grip=1.0, trigger=0.8)
        gate.accept(hands, 1.1, enabled=True)
        hands['left'].update(regrip=True, trigger=0.1)
        result = gate.accept(hands, 1.2, enabled=True)
        self.assertEqual(result['left']['grip'], 0.0)
        self.assertEqual(result['left']['trigger'], 0.8)
        hands['left']['regrip'] = False
        self.assertEqual(gate.accept(hands, 1.25, enabled=True)['left']['grip'], 0.0)
        hands['left']['grip'] = 0.0
        gate.accept(hands, 1.3, enabled=True)
        hands['left']['grip'] = 1.0
        self.assertEqual(gate.accept(hands, 1.35, enabled=True)['left']['grip'], 1.0)

    def test_disconnect_requires_release_before_reengagement(self):
        gate = RobotGate()
        hands = {'left': {'pose': [0, 0, 0, 0, 0, 0, 1], 'grip': 0.0},
                 'right': {'pose': [0, 0, 0, 0, 0, 0, 1], 'grip': 0.0}}
        self.assertFalse(gate.accept(hands, 1.0, enabled=True)['left']['grip'])
        hands['left']['grip'] = 1.0
        self.assertEqual(gate.accept(hands, 1.1, enabled=True)['left']['grip'], 1.0)
        gate.accept({}, 1.5, enabled=False)
        self.assertEqual(gate.accept(hands, 1.6, enabled=True)['left']['grip'], 0.0)
        hands['left']['grip'] = 0.0
        gate.accept(hands, 1.7, enabled=True)
        hands['left']['grip'] = 1.0
        self.assertEqual(gate.accept(hands, 1.8, enabled=True)['left']['grip'], 1.0)


if __name__ == '__main__':
    unittest.main()
