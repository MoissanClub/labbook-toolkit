from pathlib import Path
from threading import Event
from unittest.mock import Mock
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'skills/labbook/scripts'))
from g1_replay_voice import RobotAnnouncements


def test_english_prompts_keep_current_phase_during_slow_audio(capsys):
    started, unblock = Event(), Event()
    calls = []

    def tts(message, language):
        calls.append((message, language))
        started.set()
        assert unblock.wait(2)
        return 0

    with RobotAnnouncements('right-up', client_factory=lambda: Mock(TtsMaker=tts)) as voice:
        voice('Starting the recorded trajectory.')
        assert started.wait(2)
        voice('Holding position. Press Enter to start the return.')
        voice('Moving from the current arm pose to the reviewed home pose.')
        unblock.set()

    assert calls == [('Starting right up.', 1), ('Moving from the current arm pose to the reviewed home pose.', 1)]
    assert 'Holding position. Press Enter' in capsys.readouterr().out


def test_audio_failure_keeps_operator_instruction_visible(capsys):
    client = Mock()
    client.TtsMaker.return_value = 17
    with RobotAnnouncements('left-up', client_factory=lambda: client) as voice:
        voice('Holding the first pose. Press Enter to replay.')
    out = capsys.readouterr()
    assert 'Holding the first pose' in out.out
    assert 'G1 audio service returned 17' in out.err
    client.TtsMaker.assert_called_once_with('Holding the first pose. Press Enter to replay.', 1)


def test_voice_only_entry_uses_configured_interface_without_starting_runner(tmp_path, monkeypatch):
    import json
    from types import SimpleNamespace
    import g1_trace_replay as cli

    (tmp_path / 'template.json').write_text(json.dumps({'arm_sdk': {'domain_id': 4, 'network_interface': 'test0'}}))
    config = tmp_path / 'config.json'
    config.write_text(json.dumps({'workspace': '.', 'template': 'template.json'}))
    voice, motor = Mock(), Mock()
    monkeypatch.setattr(cli, 'test_speaker', voice)
    monkeypatch.setattr(cli.runner, 'execute', motor)
    cli.run_selected(SimpleNamespace(config=config, test_voice=True, traces=[], all=False, remaining=False))
    voice.assert_called_once_with({'domain_id': 4, 'network_interface': 'test0'})
    motor.assert_not_called()
