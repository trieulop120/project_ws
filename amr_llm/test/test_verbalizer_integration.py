"""Exercise the real command and bridge boundaries with offline transports."""

import json
from queue import Queue
from types import SimpleNamespace
import threading
import unittest
from unittest.mock import Mock, patch

import test_conversation as conversation_fixture
from amr_llm.verbalizer import Verbalizer
from amr_llm.robot_queries import classify_query
from std_msgs.msg import Bool, String


class VerbalizerIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.fixture = conversation_fixture.Conversation('test_busy_and_pending')
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.node = self.fixture.node
        self.bridge = self.fixture.bridge
        self.fixture.params['verbalizer_enabled'] = True
        self.node._verbalizer = Verbalizer(self.node.get_logger().debug)
        self.node._call_verbalizer = Mock(return_value='Pin của xe còn 85%, bạn nhé.')
        self.node._on_battery(SimpleNamespace(percentage=85))
        self.answers = Queue()
        self.waiting_confirm = threading.Event()
        self.bridge._broadcast = self._receive

    def _receive(self, payload):
        message = payload['data']
        self.fixture.events.append(message)
        if message.get('observational'):
            self.answers.put(message)
        if message['state'] == 'waiting_confirm':
            self.waiting_confirm.set()

    def send(self, text, session='tab-A', language='vi'):
        response = self.bridge.handle(dict(command='llm_command', text=text, language=language,
                                           conversation_id=session))
        self.assertEqual(response['status'], 'ok')

    def answer(self):
        message = self.answers.get(timeout=2)
        with self.node._verbalizer._delivery:
            return message

    def test_opt_out_skips_provider_and_keeps_verified_reply(self):
        self.fixture.params['verbalizer_enabled'] = False
        self.send('Pin sao rồi?')
        reply = self.answer()
        self.assertIn('85%', reply['msg'])
        self.assertTrue(reply['observational'])
        self.node._call_verbalizer.assert_not_called()
        self.assertEqual(self.node._verbalizer.counts(), {'used': 0, 'rejected': 0})

    def test_short_identity_questions_get_the_read_only_answer(self):
        self.fixture.params['verbalizer_enabled'] = False
        self.bridge._precheck.return_value = 'Nav2 is offline'
        for question in ('Bạn ?', 'Bạn là gì', 'What are you?'):
            with self.subTest(question=question):
                self.send(question, language='en' if question.startswith('What') else 'vi')
                reply = self.answer()
                self.assertEqual(reply['topics'], ['identity'])
                self.assertIn('AMR', reply['msg'])
                self.assertTrue(reply['observational'])
        self.assertIsNone(classify_query('Bạn là gì rồi đi HOME'))
        self.bridge._precheck.assert_not_called()
        self.node._call_openai.assert_not_called()
        self.node.pub_plan.publish.assert_not_called()

    def test_verified_answers_are_rephrased_with_isolated_question_history(self):
        self.fixture.sup(state='IDLE', shelf_ok=True, slots={'A1': 'empty'})
        self.node._call_verbalizer.return_value = 'Ô A1 hiện đang trống, bạn nhé.'
        checkpoint = self.bridge.last_status
        self.send('A1 còn trống không?')
        first = self.answer()['msg']
        self.assertIn('A1', first)
        self.assertIn('trống', first)
        self.assertIn('bạn', first)
        self.node._call_verbalizer.return_value = 'Pin của xe còn 85%, bạn nhé.'
        for prompt in ('Pin sao rồi?', 'Pin còn bao nhiêu?', 'Pin hiện tại?'):
            self.send(prompt)
            self.assertIn('85%', self.answer()['msg'])
        user = json.loads(self.node._call_verbalizer.call_args.args[1])
        self.assertEqual(user['cau_hoi_truoc'], ['Pin sao rồi?', 'Pin còn bao nhiêu?'])
        self.assertEqual(set(user), {'cau_hoi', 'cau_hoi_truoc', 'ban_da_xac_minh'})
        self.assertNotIn('trống', str(user))
        self.send('Pin sao rồi?', session='tab-B')
        self.answer()
        self.assertFalse(json.loads(self.node._call_verbalizer.call_args.args[1])['cau_hoi_truoc'])
        self.assertIs(self.bridge.last_status, checkpoint)
        self.node._call_openai.assert_not_called()

    def test_model_question_keeps_model_reported_by_planner(self):
        self.node._last_planner_model = {'backend': 'groq', 'model': 'actual-fast-model'}
        self.node._call_verbalizer.return_value = 'Mình là trợ lý AI và giúp lập kế hoạch.'
        self.send('Bạn dùng model gì?')
        self.assertIn('actual-fast-model', self.answer()['msg'])
        self.assertEqual(self.node._verbalizer.counts(), {'used': 0, 'rejected': 1})
        self.assertIn('reason=missing_required_term', self.node.get_logger().debug.call_args.args[0])

    def test_planner_status_tool_also_rewrites_only_verified_facts(self):
        self.node._call_openai.side_effect = None
        self.node._call_openai.return_value = json.dumps({
            'steps': [{'action': 'get_robot_status', 'args': {'topic': 'battery'}}],
            'say': 'Private planner prose: 100% and blocked by an obstacle.',
        })
        self.node._call_verbalizer.return_value = "The robot's battery is at 85%."
        self.send('give me a readout', language='en')
        self.assertIn('85%', self.answer()['msg'])
        with self.node._busy:
            pass
        self.node._call_openai.assert_called_once()
        user = self.node._call_verbalizer.call_args.args[1]
        self.assertIn('85%', user)
        self.assertNotIn('100%', user)
        self.assertNotIn('obstacle', user)
        self.node.pub_plan.publish.assert_not_called()

    def test_control_confirmation_cancel_stop_and_errors_skip_verbalizer(self):
        self.fixture.params['confirm_timeout_s'] = 2.0
        del self.node._wait_confirm
        self.node._call_openai.side_effect = None
        self.node._call_openai.return_value = json.dumps({
            'steps': [{'action': 'quick_goal', 'args': {'target': 'P_1'}}], 'say': 'Go to the pickup point.',
        })
        self.send('Cho xe đi tới P_1')
        self.assertTrue(self.waiting_confirm.wait(1))
        self.node._on_confirm(Bool(data=False))
        with self.node._busy:
            pass
        self.assertIn('waiting_confirm', [e['state'] for e in self.fixture.events])
        self.assertIn('cancelled', [e['state'] for e in self.fixture.events])

        self.node._emergency_stop = Mock()
        self.bridge.handle({'command': 'llm_stop'})
        self.node._emergency_stop.assert_called_once()
        with self.node._busy:
            self.node._on_command(String(data='{"internal_abort":true}'))
        self.assertEqual(self.fixture.events[-1]['state'], 'cancelled')

        self.fixture.sup(state='RECOVERY', msg='drop failed')
        self.send('Mission lỗi gì?')
        self.assertIn('kiểm tra vị trí pallet', self.answer()['msg'])
        self.node._status('error', msg='connection refused', error_kind='planner_connection')
        self.assertEqual(self.fixture.events[-1]['state'], 'error')
        self.node._call_verbalizer.assert_not_called()

    def test_pending_rewrite_keeps_stop_callback_available(self):
        started, release = threading.Event(), threading.Event()

        def wait_for_release(*args):
            started.set()
            release.wait(2)
            return 'Pin của xe còn 85%.'

        self.node._call_verbalizer.side_effect = wait_for_release
        self.node._emergency_stop = Mock()
        try:
            self.send('Pin sao rồi?')
            self.assertTrue(started.wait(1))
            self.assertTrue(self.answers.empty())
            self.bridge.handle({'command': 'llm_stop'})
            self.node._emergency_stop.assert_called_once()
            self.node._call_verbalizer.assert_called_once()
        finally:
            release.set()
        self.assertIn('85%', self.answer()['msg'])

    def test_verbalizer_reuses_plain_text_transport_and_short_timeout(self):
        del self.node._call_verbalizer  # Use the real adapter instead of the fixture fake.
        self.fixture.params['backends'] = ['groq', 'gemini']
        with patch.dict('os.environ', {'GEMINI_API_KEY': 'example-key', 'GROQ_API_KEY': 'example-key'}), \
                patch('amr_llm.llm_command_node.requests.post') as post:
            response = post.return_value
            response.status_code = 200
            response.json.return_value = {'candidates': [{'content': {'parts': [{'text': 'Pin còn 85%.'}]}}]}
            self.send('Pin sao rồi?')
            self.assertIn('85%', self.answer()['msg'])
        post.assert_called_once()
        args, kwargs = post.call_args
        self.assertIn('generativelanguage.googleapis.com', args[0])
        self.assertEqual(kwargs['json']['generationConfig']['responseMimeType'], 'text/plain')
        self.assertLessEqual(max(kwargs['timeout']), 3.0)
        self.assertIsNone(getattr(self.node, '_last_planner_model', None))


if __name__ == '__main__':
    unittest.main()
