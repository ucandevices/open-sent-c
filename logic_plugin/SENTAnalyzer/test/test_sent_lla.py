"""
Tests for the SENT low level analyzer's decoder core (src/SentDecoder.cpp),
run through test/sent_decode_cli.  The SENT signal generators are the ones
from ../../test_sent_hla.py.

    python3 test_sent_lla.py          # tests + benchmark
    python3 -m pytest test_sent_lla.py -q

The CLI is taken from $SENT_CLI, else build-test/sent_decode_cli[.exe] next
to src/; if neither exists it is built with c++/g++ (Linux, WSL).
"""

import os
import random
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.dirname(ROOT))
import test_sent_hla as H  # noqa: E402  (generators and reference CRC)

CRC_CODE = {"seed3": 0, "seed5": 1, "legacy": 2}
KIND = {"M": "message", "C": "crc_error", "E": "error", "S": "sync",
        "N": "nibble", "B": "bad_crc", "P": "pause"}
RATE = 24e6


def _cli():
    env = os.environ.get("SENT_CLI")
    if env:
        return env
    exe = os.path.join(ROOT, "build-test", "sent_decode_cli" + (".exe" if os.name == "nt" else ""))
    if not os.path.exists(exe):
        cxx = shutil.which("c++") or shutil.which("g++")
        if not cxx:
            raise RuntimeError("set SENT_CLI or build test/sent_decode_cli.cpp")
        os.makedirs(os.path.dirname(exe), exist_ok=True)
        subprocess.check_call([cxx, "-O2", "-std=c++11", "-Wall", "-Wextra", "-Werror",
                               os.path.join(ROOT, "src", "SentDecoder.cpp"),
                               os.path.join(HERE, "sent_decode_cli.cpp"), "-o", exe])
    return exe


CLI = None


def decode(falls, rate=RATE, tick_us=0.0, nibbles=0, with_status=True, crc="seed3",
           show=False, rises=None, low_us=15.0, repeat=1, stats=None):
    """Run the decoder; returns a list of frame dicts."""
    global CLI
    if CLI is None:
        CLI = _cli()
    if rises is None:
        low = int(round(low_us * 1e-6 * rate))
        rises = [f + low for f in falls]
    stdin = "".join("%d %d\n" % (f, r) for f, r in zip(falls, rises))
    p = subprocess.run([CLI, repr(float(rate)), repr(float(tick_us)), str(nibbles),
                        str(int(with_status)), str(CRC_CODE[crc]), str(int(show)), str(repeat)],
                       input=stdin, capture_output=True, text=True, check=True)
    if stats is not None:
        for line in p.stderr.splitlines():
            if line.startswith("# "):
                k, v = line[2:].split()
                stats[k] = float(v)
    frames = []
    for line in p.stdout.splitlines():
        (k, start, end, status, data, crc_, crc_calc, n_data, tick, field, value,
         pause, reason, reason_value) = line.split()
        frames.append({
            "type": KIND[k], "start": int(start), "end": int(end),
            "status": int(status, 16), "data": [] if data == "-" else [int(c, 16) for c in data],
            "crc": int(crc_, 16), "crc_calc": int(crc_calc, 16), "n_data": int(n_data),
            "tick_us": float(tick), "field": int(field), "value": int(value, 16),
            "pause": int(pause), "reason": int(reason), "reason_value": float(reason_value),
            "summary": data != "-",
        })
    return frames


def mk(count, n_data, rng, with_status=True, **kw):
    """Messages with the decoder's default CRC (status + data, seed 3)."""
    return H.make_messages(count, n_data, rng, with_status=with_status, **kw)


def samples(edges_ps, rate=RATE):
    return [int(round(e * rate / 1e12)) for e in edges_ps]


def gen(msgs, rate=RATE, **kw):
    return samples(H.falling_edges(msgs, sample_rate=rate, **kw), rate)


def messages_of(frames):
    """(status, data, crc) of every decoded message, either view."""
    out = []
    for f in frames:
        if f["type"] in ("message", "crc_error") or (f["type"] == "sync" and f["summary"]):
            out.append((f["status"], f["data"], f["crc"]))
    return out


def check_order(frames):
    last = -1
    for f in frames:
        assert f["start"] < f["end"], f
        assert f["start"] >= last, ("overlap", f, last)
        last = f["end"]


def as_tuples(msgs):
    return [(s, list(d), c) for s, d, c in msgs]


# ── tests ───────────────────────────────────────────────────────────────────
def test_all_formats_manual_settings():
    rng = random.Random(10)
    for n in range(1, 9):
        for ws in (False, True):
            for kind in ("seed3", "seed5", "legacy"):
                msgs = mk(30, n, rng, with_status=ws, kind=kind)
                fr = decode(gen(msgs), tick_us=3.0, nibbles=n, with_status=ws, crc=kind)
                check_order(fr)
                assert messages_of(fr) == as_tuples(msgs), (n, ws, kind)
                assert all(f["type"] == "message" for f in fr), (n, ws, kind)


def test_all_formats_auto_tick_and_nibbles():
    rng = random.Random(11)
    for n in range(1, 9):
        for ws in (False, True):
            for kind in ("seed3", "legacy"):
                msgs = mk(30, n, rng, with_status=ws, kind=kind)
                fr = decode(gen(msgs), with_status=ws, crc=kind)
                check_order(fr)
                assert messages_of(fr) == as_tuples(msgs), (n, ws, kind)
                assert all(f["type"] == "message" for f in fr), (n, ws, kind)
                assert abs(fr[0]["tick_us"] - 3.0) < 0.01


def test_pause_pulses_all_lengths():
    rng = random.Random(12)
    msgs = mk(40, 6, rng)
    for pause in (12, 15, 20, 27, 28, 36, 40, 56, 70, 76, 100, 300, 768):
        edges = gen(msgs, pause_ticks=pause)
        for tick, nib in ((3.0, 6), (0.0, 0), (3.0, 0), (0.0, 6)):
            for show in (False, True):
                fr = decode(edges, tick_us=tick, nibbles=nib, show=show)
                check_order(fr)
                got = messages_of(fr)
                assert got == as_tuples(msgs), (pause, tick, nib, show, len(got))
                if show:
                    pauses = [f["pause"] for f in fr if f["type"] == "pause"]
                    # the last pause has no sync after it
                    assert len(pauses) >= len(msgs) - 1, (pause, tick, nib, len(pauses))
                    assert set(pauses) == {pause}, (pause, tick, nib, set(pauses))


def test_constant_frame_length_pause():
    """Pause pulse makes every message 284 ticks: pauses of 12..132 ticks,
    some of them nibble-length."""
    rng = random.Random(13)
    msgs = mk(200, 6, rng)

    def pause(i):
        s, d, c = msgs[i]
        return 284 - (56 + 12 * 8 + s + sum(d) + c)

    edges = gen(msgs, pause_ticks=pause)
    for tick, nib in ((0.0, 0), (3.0, 0), (3.0, 6)):
        fr = decode(edges, tick_us=tick, nibbles=nib)
        check_order(fr)
        assert messages_of(fr) == as_tuples(msgs), (tick, nib)


def test_ticks_and_sample_rates_auto():
    rng = random.Random(14)
    for tick, rate in ((0.5, 24e6), (1.0, 24e6), (3.0, 2e6), (3.0, 100e6), (10.0, 24e6),
                       (27.0, 4e6), (90.0, 1e6)):
        msgs = mk(30, 6, rng)
        fr = decode(gen(msgs, rate=rate, tick_us=tick), rate=rate, low_us=5 * tick)
        check_order(fr)
        assert messages_of(fr) == as_tuples(msgs), (tick, rate)
        assert abs(fr[0]["tick_us"] - tick) < tick * 0.01 + 1e6 / rate / 56, (tick, rate, fr[0]["tick_us"])


def test_jitter_and_drift():
    rng = random.Random(15)
    msgs = mk(300, 6, rng)
    edges = gen(msgs, jitter_ticks=0.3, tick_drift=0.02, rng=random.Random(5))
    for tick, nib in ((3.0, 6), (0.0, 0)):
        fr = decode(edges, tick_us=tick, nibbles=nib)
        check_order(fr)
        assert messages_of(fr) == as_tuples(msgs), (tick, nib)


def test_wrong_manual_tick_tolerated():
    rng = random.Random(16)
    msgs = mk(50, 6, rng)
    fr = decode(gen(msgs, tick_us=3.75, pause_ticks=30), tick_us=3.0, nibbles=6)
    assert messages_of(fr) == as_tuples(msgs)


def test_crc_errors_reported():
    rng = random.Random(17)
    msgs = mk(101, 6, rng, bad_crc_every=5)
    for nib in (6, 0):
        fr = decode(gen(msgs), nibbles=nib)
        check_order(fr)
        assert messages_of(fr) == as_tuples(msgs), nib
        bad = [f for f in fr if f["type"] == "crc_error"]
        assert len(bad) == 20, (nib, len(bad))
        for f in bad:
            assert f["crc_calc"] == H.ref_crc(f["status"], f["data"], True, "seed3")


def test_default_crc_covers_status():
    """Default CRC setting is status + data: data-only messages fail it."""
    rng = random.Random(18)
    msgs = mk(30, 6, rng, with_status=False)
    fr = decode(gen(msgs), tick_us=3.0, nibbles=6)  # default: status + data
    assert len([f for f in fr if f["type"] == "crc_error"]) >= 25


def test_nibble_view():
    rng = random.Random(19)
    msgs = mk(21, 4, rng, bad_crc_every=4)
    fr = decode(gen(msgs, pause_ticks=40), nibbles=0, show=True)
    check_order(fr)
    assert messages_of(fr) == as_tuples(msgs)
    syncs = [f for f in fr if f["type"] == "sync"]
    assert len(syncs) == 21
    nib = [f for f in fr if f["type"] in ("nibble", "bad_crc")]
    assert len(nib) == 21 * 6
    fields = [f["field"] for f in nib[:6]]
    assert fields == [0, 1, 2, 3, 4, 0xFF]
    assert len([f for f in fr if f["type"] == "bad_crc"]) == 5
    assert len([f for f in fr if f["type"] == "pause"]) == 20


def test_glitches_are_filtered():
    rng = random.Random(20)
    msgs = mk(200, 6, rng)
    falls = gen(msgs)
    low = int(15e-6 * RATE)
    f2, r2 = [], []
    g = random.Random(21)
    for i, f in enumerate(falls):
        f2.append(f)
        r2.append(f + low)
        if i % 3 == 1 and i + 1 < len(falls):
            # short low glitch in the high part of the pulse
            t = g.randint(f + low + 2 * 72, falls[i + 1] - 2 * 72)
            f2.append(t)
            r2.append(t + g.randint(1, 20))
    for tick, nib in ((3.0, 6), (0.0, 0)):
        fr = decode(f2, rises=r2, tick_us=tick, nibbles=nib)
        check_order(fr)
        assert messages_of(fr) == as_tuples(msgs), (tick, nib)


def test_noise_never_overlaps():
    rng = random.Random(22)
    msgs = mk(400, 6, rng)
    clean = gen(msgs)
    for seed in range(10):
        g = random.Random(seed)
        edges = list(clean)
        for _ in range(20):
            del edges[g.randrange(len(edges))]
        for _ in range(20):
            i = g.randrange(1, len(edges))
            edges.insert(i, g.randint(edges[i - 1] + 1, edges[i] - 1))
        edges = sorted(set(edges))
        for tick, nib, show in ((3.0, 6, False), (0.0, 0, False), (0.0, 0, True)):
            fr = decode(edges, tick_us=tick, nibbles=nib, show=show)
            check_order(fr)
            good = len([m for m in messages_of(fr)])
            assert good > 400 - 6 * 40, (seed, tick, nib, good)


def test_signal_change_relocks():
    """3 us / 6 nibbles, 10 ms idle, then 10 us / 4 nibbles."""
    rng = random.Random(23)
    a = mk(30, 6, rng)
    b = mk(30, 4, rng)
    ea = gen(a, tick_us=3.0)
    eb = gen(b, tick_us=10.0)
    shift = ea[-1] + int(10e-3 * RATE) - eb[0]
    edges = ea + [e + shift for e in eb]
    rises = [e + int(15e-6 * RATE) for e in ea] + [e + shift + int(50e-6 * RATE) for e in eb]
    fr = decode(edges, rises=rises)
    check_order(fr)
    got = messages_of(fr)
    assert got == as_tuples(a) + as_tuples(b), (len(got))


def test_low_sample_rate_capture_csv():
    """digital.csv: real MLX90377 capture at 500 kS/s (some rounding errors)."""
    path = os.path.join(os.path.dirname(ROOT), "digital.csv")
    rate = 500e3
    falls, rises, prev = [], [], None
    with open(path) as f:
        next(f)
        for line in f:
            ts, v = line.split(",")
            v = int(v)
            s = int(round(float(ts) * rate))
            if prev == 1 and v == 0:
                falls.append(s)
            elif prev == 0 and v == 1 and len(rises) < len(falls):
                rises.append(s)
            prev = v
    rises += [f for f in falls[len(rises):]]
    for ws in (False, True):
        fr = decode(falls, rate=rate, rises=rises, with_status=ws)
        check_order(fr)
        assert len(messages_of(fr)) > 0


# ── benchmark ───────────────────────────────────────────────────────────────
def bench():
    rng = random.Random(1)
    msgs = mk(20000, 6, rng)
    edges = gen(msgs)
    print("benchmark: 20000 SENT messages, %d falling edges" % len(edges))
    for label, kw in (("manual tick, messages", dict(tick_us=3.0, nibbles=6)),
                      ("auto, messages       ", dict()),
                      ("auto, nibbles        ", dict(show=True))):
        st = {}
        fr = decode(edges, repeat=5, stats=st, **kw)
        print("  %s: %6.2f ms  %6d frames" % (label, st["decode_ms"], len(fr)))


def main():
    tests = sorted((k, v) for k, v in globals().items() if k.startswith("test_") and callable(v))
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print("PASS", name)
        except Exception as e:  # noqa: BLE001
            failed += 1
            print("FAIL", name, repr(e)[:300])
    print()
    bench()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
