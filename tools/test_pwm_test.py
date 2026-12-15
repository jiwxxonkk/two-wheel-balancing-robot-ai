from unittest.mock import Mock, call

import pytest
import pwm_test as test


@pytest.mark.parametrize('direction,index', [('+', 0), ('-', 1)])
def test_pulse(direction, index):
    outputs = [Mock(), Mock()]
    test.pulse(outputs, direction, 16, 8, sleep=Mock())
    assert outputs[index].set_duty.call_args_list == [call(16), call(8), call(0)]
    outputs[1-index].set_duty.assert_called_once_with(0)


def test_abort():
    outputs = [Mock(), Mock()]
    with pytest.raises(KeyboardInterrupt):
        test.pulse(outputs, '+', 0, 6, sleep=Mock(side_effect=KeyboardInterrupt))
    assert outputs[0].set_duty.call_args_list == [call(6), call(0)]


def test_observations(monkeypatch):
    responses = iter(['0', 'x', 'l', 'b', 'b', 'r', '0'])
    monkeypatch.setattr(test, 'ask', lambda prompt, choices: '' if '' in choices else next(responses))
    log = Mock()
    run = Mock()
    assert test.measure('-', 2, run, log) == ({'l': 4, 'r': 6}, {'l': 4, 'r': 2})
    assert log.call_count == 6
    assert run.call_count == 7
    assert log.call_args_list[-1] == call('-', 'stop', 11, 2, '')


def test_no_start(monkeypatch):
    monkeypatch.setattr(test, 'ask', lambda prompt, choices: '' if '' in choices else '0')
    run = Mock()
    assert test.measure('+', 2, run, Mock()) == ({}, {})
    assert run.call_args == call('+', 0, test.LIMIT)
