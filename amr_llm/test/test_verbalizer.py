"""Offline paraphrasing tests with a fake provider and the real fact guard."""

import json
import os
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock

if not os.environ.get('AMR_TEST_INSTALLED'):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_llm.verbalizer import Verbalizer, facts_preserved, natural_answer


class FactGuardTests(unittest.TestCase):
    def test_paraphrasing_with_decimal_fraction_units_and_names(self):
        original = 'A1 đang trống. Càng cao 0 cm, góc lệch 4,6°, tiến độ 1/3. Xe đang về HOME qua D_2 và P_1.'
        rewritten = 'Ô a1 hiện trống. Độ cao càng là 0 cm, góc lệch 4.6°, tiến độ 1 / 3. Xe đang về home qua D2 và P1.'
        self.assertTrue(facts_preserved(original, rewritten))

    def test_preserves_negation_count_and_scope(self):
        cases = (
            ('Chưa có số đo pin mới.', 'Pin đang có số đo mới.'),
            ('Camera chưa sẵn sàng, pin chưa có số đo mới.', 'Camera chưa sẵn sàng, pin có số đo mới.'),
            ('Xe chưa về HOME. Camera đã sẵn sàng.', 'Xe đã về HOME. Camera chưa sẵn sàng.'),
            ('Cargo is unknown.', 'No cargo.'),
            ('Battery data is stale.', 'The battery reading is current.'),
            ('The camera is not ready.', 'The camera is ready.'),
            ('Không gian hiện thoáng.', 'Không gian hiện không thoáng.'),
        )
        for original, rewritten in cases:
            with self.subTest(rewritten=rewritten):
                self.assertFalse(facts_preserved(original, rewritten))
        self.assertTrue(facts_preserved('Không gian hiện thoáng.', 'Khu vực hiện thoáng.'))
        self.assertTrue(facts_preserved('Cargo is unknown.', 'The cargo status is unavailable.'))

    def test_rejects_changes_to_values_entities_and_state(self):
        cases = (
            ('Pin còn 85%.', 'Pin còn 89%.'),
            ('Pin 85%, tiến độ 30%.', 'Pin 30%, tiến độ 85%.'),
            ('Pin còn 85%.', 'Pin còn 85.'),
            ('Càng cao 0 cm.', 'Càng cao 0 m.'),
            ('Đã đặt 1/3 pallet.', 'Đã đặt 3/1 pallet.'),
            ('Góc lệch -4,6°.', 'Góc lệch +4,6°.'),
            ('Ô A1 trống.', 'Ô A2 trống.'),
            ('Ô A1 trống.', 'Ô A1 và B1 trống.'),
            ('Ô A1 trống, B1 có hàng.', 'Ô A1 trống.'),
            ('Ô A1 trống, A2 có hàng.', 'Ô A1 có hàng, A2 trống.'),
            ('Xe đang về HOME.', 'Xe đang về D_2.'),
            ('Xe đang về HOME.', 'Xe đã tới HOME.'),
            ('Xe đang nâng càng.', 'Xe đang hạ càng.'),
            ('Xe đang đứng yên.', 'Xe đang di chuyển.'),
            ('Pin còn 85%.', 'Pin còn 85%. Mình đã gửi lệnh.'),
            ('Battery: 85%.', 'Battery: 85%. I have sent the command.'),
            ('Battery: 85%.', 'Battery: 85%. I started the robot.'),
            ('Pin còn 85%.', 'Pin còn 85%. Bạn nên sạc xe.'),
            ('Pin còn 85%.', '{"reply": "Pin còn 85%."}'),
            ('Pin còn 85%.', ' '),
            ('Pin còn 85%.', 'Pin còn 85% ' + 'nhiều ' * 70),
            ('Pin còn 85%.', 'Pin còn 85%. Bạn nhé. Được rồi. Xong.'),
        )
        for original, rewritten in cases:
            with self.subTest(rewritten=rewritten):
                self.assertFalse(facts_preserved(original, rewritten))

    def test_requires_the_exact_model_name(self):
        name = 'gemini-3.5-flash-lite'
        original = f'Trợ lý dùng model {name}.'
        self.assertTrue(facts_preserved(original, f'Mình dùng {name}.', [name]))
        self.assertFalse(facts_preserved(original, 'Mình dùng Gemini.', [name]))
        self.assertFalse(facts_preserved(original, f'Mình dùng {name}-preview.', [name]))
        self.assertFalse(facts_preserved(f'Mình được cấu hình dùng {name}.', f'Mình đang dùng {name}.', [name]))


class NaturalAnswerTests(unittest.TestCase):
    def test_valid_reply_and_question_only_history(self):
        facts = 'Còn 85%.'
        llm = Mock(return_value='Pin của xe còn 85%, bạn nhé.')
        reply = natural_answer('Pin sao rồi?', facts, llm,
                               history=('Cũ nhất?', 'Camera sao?', {'answer': 'private'}, 'Kệ sao?'))
        self.assertIn('85%', reply)
        self.assertIn('Pin', reply)
        system, user, timeout = llm.call_args.args
        self.assertIn('bản đã xác minh', system)
        self.assertGreater(timeout, 0)
        self.assertLessEqual(timeout, 3)
        self.assertEqual(json.loads(user), {'cau_hoi': 'Pin sao rồi?', 'ban_da_xac_minh': facts,
                                           'cau_hoi_truoc': ['Camera sao?', 'Kệ sao?']})

    def test_provider_error_and_bad_rewrites_return_original(self):
        unknown = 'Mình chưa có số đo pin mới.'
        fault = 'Nav2 chỉ báo lượt điều hướng đã dừng. Mình chưa có thêm thông tin.'
        cases = (
            ('Còn 85%.', RuntimeError('private credential detail'), 'provider_error'),
            ('Còn 85%.', TimeoutError(), 'timeout'),
            ('Còn 85%.', 'Pin còn 60%.', 'changed_numbers'),
            (unknown, 'Mình đã có số đo pin mới.', 'changed_polarity'),
            (fault, 'Nav2 đã dừng vì vật cản. Mình chưa có thêm thông tin.', 'new_cause'),
            (fault, 'Nav2 đã dừng. Mình chưa có thêm thông tin. Có vật cản.', 'new_cause'),
            (fault, 'Nav2 đã dừng. Mình chưa có thêm thông tin. Có người qua lối.',
             'extra_claim_in_uncertain_stop'),
            (fault, ' ', 'empty_response'),
        )
        logger = Mock()
        verbalizer = Verbalizer(logger)
        for facts, reply, reason in cases:
            with self.subTest(reason=reason):
                llm = Mock(side_effect=reply) if isinstance(reply, Exception) else Mock(return_value=reply)
                self.assertEqual(verbalizer.natural_answer('Trạng thái?', facts, llm), facts)
                self.assertIn(f'reason={reason}', logger.call_args.args[0])
        self.assertEqual(verbalizer.counts(), {'used': 0, 'rejected': len(cases)})
        self.assertNotIn('private', str(logger.call_args_list))

    def test_wall_timeout_and_bounded_late_provider(self):
        release, started, finished = threading.Event(), threading.Event(), threading.Event()
        verbalizer = Verbalizer(Mock())

        def ignored_deadline(*args):
            started.set()
            release.wait(2)
            finished.set()
            return 'Pin còn 85%.'

        try:
            self.assertEqual(verbalizer.natural_answer('Pin?', 'Còn 85%.', ignored_deadline, timeout=0.05),
                             'Còn 85%.')
            self.assertTrue(started.wait(1))
            self.assertFalse(finished.is_set())
            other = Mock(return_value='Pin còn 85%.')
            self.assertEqual(verbalizer.natural_answer('Pin?', 'Còn 85%.', other), 'Còn 85%.')
            other.assert_not_called()
        finally:
            release.set()
        self.assertTrue(finished.wait(1))
        self.assertEqual(verbalizer.counts(), {'used': 0, 'rejected': 2})


if __name__ == '__main__':
    unittest.main()
