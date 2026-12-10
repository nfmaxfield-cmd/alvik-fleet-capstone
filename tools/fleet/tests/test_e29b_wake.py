"""(e29b, home 10 Dec 13:53) L0 wakes sleeping robots instead of stopping the start after 10 s. Offline only.

Changelog: e29b-2026-12-10a first version.
"""
import os
import sys
import types

FLEET = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, FLEET)


class _Link:
    def __init__(self):
        self.heard, self.sent, self.calls = [], [], 0

    def robots(self):
        return list(self.heard)

    def send_name(self, n, c):
        self.sent.append((n, c))

    def send_all(self, c):
        self.calls += 1
        if self.calls >= 2:                       # they check in after a couple of wakes
            self.heard = ["Left", "Center", "Right"]

    def send_ip(self, ip, c):
        pass


def test_l0_wakes_sleeping_robots(tmp_path, monkeypatch):
    import ladder as LD
    import wake_robots as WR
    monkeypatch.setattr(WR, "WAKE_EVERY_S", 0.0)
    monkeypatch.setattr(LD.time, "sleep", lambda s: None)
    L = LD.Ladder.__new__(LD.Ladder)
    L.a = types.SimpleNamespace(dry=False, robots="Left,Center,Right", dir=str(tmp_path))
    L.ips = ["192.168.1.250", "192.168.1.251", "192.168.1.252"]
    link = _Link()
    L.bench = types.SimpleNamespace(link=link, robots=link.robots)
    L.wake_missing()
    assert set(link.robots()) == {"Left", "Center", "Right"}
    assert ("Left", "wake") in link.sent


def test_switch_off_keeps_the_old_wait(tmp_path, monkeypatch):
    import ladder as LD
    monkeypatch.setenv("MIRLT_WAKE_AT_START", "0")
    L = LD.Ladder.__new__(LD.Ladder)
    L.a = types.SimpleNamespace(dry=False, robots="Left,Center,Right", dir=str(tmp_path))
    L.ips = ["a", "b", "c"]
    link = _Link()
    L.bench = types.SimpleNamespace(link=link, robots=link.robots)
    L.wake_missing()
    assert link.calls == 0
