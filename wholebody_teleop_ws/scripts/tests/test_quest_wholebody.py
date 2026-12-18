import sys
from pathlib import Path
import tempfile
import subprocess
import unittest
import numpy as np
import mujoco
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from quest_wholebody import WholeBodyPlanner, HandTargetMapper, parse_controller
from quest_policy import QuestPolicy
from quest_constrained import SupportedPlanner
from quest_retarget import Retargeter
from test_quest_retarget import sample


class WholeBodyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        root = Path(__file__).resolve().parents[2]
        subprocess.run([sys.executable,str(root/'scripts/prepare_quest_teleop.py'),cls.tmp.name,
                        '--wbc-model',str(root/'models/pm01_wbc/20260721_211647.onnx')],check=True)
        cls.config=Path(cls.tmp.name)/'config.yaml'
        cfg=yaml.safe_load(cls.config.read_text())
        cls.policy=QuestPolicy(cfg['robots'][0]['joints'])
        cls.model=mujoco.MjModel.from_xml_path(cfg['ik_scene'])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def setUp(self):
        self.policy.reset()
        self.planner=WholeBodyPlanner(self.model,self.policy)
        self.q=self.policy.robot_default.copy()
        self.ref=self.q[self.policy.upper_ids]
        self.x=np.r_[.8,0,0,self.q[self.planner.indices]]
        self.planner._set(self.x,self.q)
        self.neutral=self.planner._hand_points().copy()

    def solve(self, target, times=4):
        for _ in range(times):
            result=self.planner.solve(target,self.q,[0,0,0,1],.8,self.ref,.8)
        return result

    def test_supported_reach_limits_and_reset(self):
        ik = SupportedPlanner(self.model, self.policy, feedback=True)
        args = (self.neutral + [.3, 0, -.3], self.q, [0, 0, 0, 1], .8, self.ref, .8)
        first = ik.solve(*args)
        self.assertLessEqual(max(first['foot_error']), .00400001)
        self.assertLessEqual(abs(first['predicted_posture'][0] - .8), .01200001)
        self.assertLessEqual(max(abs(first['upper'] - self.ref)), .09000001)
        ik.reset()
        self.assertFalse(ik.stats)
        np.testing.assert_allclose(ik.solve(*args)['upper'], first['upper'])

    def test_supported_reach_rejects_unsafe_candidate(self):
        # Force each rejection condition independently, accepting only hold.
        for index in range(4):
            ik = SupportedPlanner(self.model, self.policy, feedback=True)
            metrics = np.eye(4)[index]
            from unittest.mock import patch
            with patch.object(ik, '_metrics', side_effect=[np.zeros(4)] + [metrics]*5 + [np.zeros(4)]):
                plan = ik.solve(self.neutral + [.2, 0, -.3], self.q, [0,0,0,1], .8, self.ref, .8)
            self.assertEqual(ik.fraction, 0.)
            np.testing.assert_allclose(plan['upper'], self.ref)
            np.testing.assert_allclose(plan['posture'][1:], 0.)
            self.assertEqual(ik.height_command(.5, .8), self.policy.loco_command[3])

    def test_forward_low_side_and_high_use_same_solver(self):
        forward=self.solve(self.neutral+[.3,0,0])
        self.assertGreater(forward['posture'][2], .05)
        self.planner.reset()
        low=self.solve(self.neutral+[.2,0,-.3])
        self.assertLess(low['posture'][0], .65)
        self.assertGreater(low['posture'][2], .1)
        self.assertLess(max(low['hand_error']), .025)
        self.assertLess(max(low['foot_error']), .015)
        self.planner.reset()
        side=self.solve(self.neutral+[0,.25,0])
        self.assertGreater(abs(side['posture'][1]), .04)
        self.planner.reset()
        high=self.solve(self.neutral+[.1,0,.35])
        self.assertGreater(high['posture'][0], .75)
        self.assertLess(max(high['hand_error']), .04)

    def test_whole_body_reduces_error_beyond_fixed_body_reach(self):
        target=self.neutral+[.2,0,-.3]
        full=self.solve(target)
        self.planner.reset()
        self.planner.lower[:3]=[.8,0,0]
        self.planner.upper[:3]=[.8,0,0]
        arms=self.solve(target)
        self.assertLess(np.mean(full['hand_error']), .5*np.mean(arms['hand_error']))

    def test_returns_toward_upright_when_hands_return(self):
        self.solve(self.neutral+[.2,0,-.3])
        restored=self.solve(self.neutral,times=8)
        self.assertGreater(restored['posture'][0], .78)
        self.assertLess(np.linalg.norm(restored['posture'][1:]), .03)

    def test_analytic_hand_jacobian_matches_numerical_kinematics(self):
        p=self.planner;x=self.x.copy();x[:3]=[.7,.1,.2]
        p._set(x,self.q);point=p._hand_points()[0]
        analytic,_=p._jac(point,p.hands[0],x[1]);numeric=[]
        for j in range(len(x)):
            xx=x.copy();xx[j]+=1e-6;p._set(xx,self.q)
            numeric.append((p._hand_points()[0]-point)/1e-6)
        np.testing.assert_allclose(analytic,np.array(numeric).T,atol=1e-5)

    def test_unreachable_goals_remain_finite_and_bounded(self):
        out=self.solve(self.neutral+[2,0,-1])
        self.assertTrue(np.isfinite(out['upper']).all())
        self.assertGreater(np.mean(out['hand_error']), .1)
        self.assertTrue(np.all(self.planner.previous >= self.planner.lower))
        self.assertTrue(np.all(self.planner.previous <= self.planner.upper))

    def test_body_pose_enters_correct_wbc_observation_slots(self):
        p=self.policy
        p.step(self.q,np.zeros(len(self.q)),[0,0,0,1],[0,0,0],[0,0,0],self.ref,
               height=.6,body_tilt=[-.15,.25])
        self.assertEqual(p.loco_command[4],0.)
        self.assertGreater(p.loco_command[5],0.)
        self.assertLess(p.loco_command[6],0.)
        self.assertAlmostEqual(p.loco_command[3],.796)
        self.assertAlmostEqual(p.loco_command[5],.01)

    def test_height_feedback_corrects_bias_and_respects_model_bounds(self):
        self.assertLess(self.planner.height_command(.55,.65),.55)
        self.assertGreater(self.planner.height_command(.7,.65),.7)
        self.assertEqual(self.planner.height_command(.35,.8),.35)
        self.assertEqual(self.planner.height_command(.8,.35),.8)

    def test_feedback_is_bounded_and_reset_clears_history(self):
        p = self.planner
        p.feedback = True
        goal = self.neutral + [.05, 0., -.04]
        self.solve(goal, times=18)
        self.assertGreater(np.linalg.norm(p.correction), 0.)
        self.assertLessEqual(np.linalg.norm(p.correction, axis=1).max(), .075 + 1e-12)
        p.reset()
        self.assertIsNone(p.last_targets)
        np.testing.assert_array_equal(p.correction, 0.)
        np.testing.assert_array_equal(p._correct_targets(goal, self.neutral), goal)

    def test_unreachable_goal_does_not_accumulate_arm_feedback(self):
        self.planner.feedback = True
        self.solve(self.neutral + [1., 0., -.6], times=5)
        np.testing.assert_array_equal(self.planner.correction, 0.)

    def test_symmetric_reach_rejects_opposite_hand_bias(self):
        p = self.planner
        p.feedback = True
        goal = np.array([[.4, .2, .65], [.4, -.2, .65]])
        measured = goal + [[.03, 0., 0.], [-.03, 0., 0.]]
        for _ in range(10):
            np.testing.assert_allclose(p._correct_targets(goal, measured), goal)

    def test_posture_compensation_respects_command_limits(self):
        p = self.planner
        self.assertEqual(p.posture_height(.60, .70), .60)
        self.assertEqual(p.posture_pitch(.25, .35), .25)
        p.feedback = True
        self.assertLess(p.posture_height(.60, .65), .60)
        self.assertLess(p.posture_pitch(.25, .35), .25)
        self.assertEqual(p.posture_pitch(.75, .1), p.upper[2])
        self.assertEqual(p.posture_height(.35, .7), p.lower[0])
        self.assertEqual(p.posture_height(.8, .6), p.upper[0])

    def test_controller_packet_removes_exact_offset_and_requires_metadata(self):
        line='Left controller_wrist | locomotion = 2 -.1 3 0:, 2.2, .9, 3.4, 0,0,0,1'
        side,point=parse_controller(line)
        self.assertEqual(side,0)
        np.testing.assert_allclose(point,[.2,1.,.4])
        self.assertIsNone(parse_controller('Left controller_wrist:, 1,2,3,0,0,0,1'))
        self.assertIsNone(parse_controller(line.replace('2.2','nan')))

    def test_fixed_mapper_keeps_hand_displacement_instead_of_normalizing(self):
        retargeter=Retargeter(self.config)
        mapper=HandTargetMapper(retargeter);poses=sample();mapper.initialize(poses)
        start=mapper.map(0,poses[19,:3],.02)
        end_position=poses[19,:3]+[0,-.2,.15]
        for _ in range(50):target=mapper.map(0,end_position,.05)
        np.testing.assert_allclose(target-start,
             mapper.scales[0]*(mapper.basis @ [0,-.2,.15]),atol=1e-8)
        old_basis=mapper.basis.copy();poses[5,2]+=.15;mapper.initialize(poses)
        np.testing.assert_equal(mapper.basis,old_basis)
        mapper.reset();self.assertIsNone(mapper.map(0,end_position,.02))


if __name__=='__main__':
    unittest.main()
