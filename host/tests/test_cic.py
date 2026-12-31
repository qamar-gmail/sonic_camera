import dsp


def test_droop_follows_bitstream(monkeypatch):
    monkeypatch.setattr(dsp, "cic_r", 32)
    old = dsp.droop_gain(40e3)
    assert dsp.detect_cic(lambda expr, port: {"dec": 16}) == 16
    assert 2.3 < old < 2.6 and 1.2 < dsp.droop_gain(40e3) < 1.3  # +7.9 dB -> +1.9 dB
    assert dsp.detect_cic(lambda expr, port: {"dec": 0xDEAD}) == 32
