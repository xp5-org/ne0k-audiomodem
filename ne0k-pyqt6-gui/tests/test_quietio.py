"""quietio.capture diverts only the calling thread's prints; other threads keep reaching sys.stdout."""
import threading

from modemgui.engine import quietio


def test_capture_keeps_other_threads_printing(capsys):
    inside, release = threading.Event(), threading.Event()
    got = {}

    def dsp():
        with quietio.capture() as buf:
            print("dsp progress line")
            inside.set()
            release.wait(5)
        got["buf"] = buf.getvalue()

    t = threading.Thread(target=dsp)
    t.start()
    assert inside.wait(5)
    print("mesh rx: 'hello' 5B")             # another thread prints while the DSP capture is open
    release.set()
    t.join(5)
    out = capsys.readouterr().out
    assert "mesh rx: 'hello' 5B" in out
    assert "dsp progress line" not in out
    assert got["buf"] == "dsp progress line\n"


def test_overlapping_captures_leave_stdout_working(capsys):
    a_in, b_in, a_out = threading.Event(), threading.Event(), threading.Event()

    def a():
        with quietio.capture():
            a_in.set()
            b_in.wait(5)
        a_out.set()

    def b():
        a_in.wait(5)
        with quietio.capture():
            b_in.set()
            a_out.wait(5)                    # a leaves first, b last: redirect_stdout would leave a's buffer installed

    ts = [threading.Thread(target=f) for f in (a, b)]
    for t in ts:
        t.start()
    for t in ts:
        t.join(5)
    print("still printing")
    assert "still printing" in capsys.readouterr().out
