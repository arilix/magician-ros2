import os

from dobot_driver import port


def fake(monkeypatch, env=None, existing=(), devices=()):
    monkeypatch.delenv('DOBOT_PORT', raising=False)
    if env:
        monkeypatch.setenv('DOBOT_PORT', env)
    monkeypatch.setattr(port.os.path, 'exists', lambda p: p in existing)
    monkeypatch.setattr(port.glob, 'glob', lambda pattern: list(devices))


def test_environment_variable_wins(monkeypatch):
    fake(monkeypatch, env='/dev/ttyACM3', existing=['/dev/ttyUSB0'], devices=['/dev/ttyUSB0', '/dev/ttyUSB1'])
    assert port.resolve_port() == '/dev/ttyACM3'


def test_ttyUSB0_is_kept_when_it_exists(monkeypatch):
    fake(monkeypatch, existing=['/dev/ttyUSB0'], devices=['/dev/ttyUSB0', '/dev/ttyUSB1'])
    assert port.resolve_port() == '/dev/ttyUSB0'


def test_the_only_adapter_is_used_when_it_has_another_number(monkeypatch):
    fake(monkeypatch, devices=['/dev/ttyUSB1'])
    assert port.resolve_port() == '/dev/ttyUSB1'


def test_several_adapters_without_ttyUSB0_are_not_guessed(monkeypatch):
    fake(monkeypatch, devices=['/dev/ttyUSB1', '/dev/ttyUSB2'])
    assert port.resolve_port() == '/dev/ttyUSB0'


def test_nothing_plugged_in_keeps_the_default(monkeypatch):
    fake(monkeypatch)
    assert port.resolve_port() == '/dev/ttyUSB0'
