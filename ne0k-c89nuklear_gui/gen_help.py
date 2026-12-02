"""gen_help.py: dev-time only, the help text pieces gen_settings.py --ui-help writes into settings_help.h.

    python3 gen_settings.py --ui-help ui > settings_help.h

DESCRIBE section.key answers tip=<help> from it, as the Qt app's DescribeLine does.  A strict C89 string literal holds at
most 509 characters, so a long text is cut at a space into up to three pieces that main.c joins again.  Only the
standard library is needed."""
import sys

PIECE = 480


def c_str(s) -> str:
    return str(s).replace("\\", "\\\\").replace('"', '\\"').replace("\n", " ")


def pieces(text: str) -> list[str]:
    out, t = [], text
    while len(t) > PIECE:
        cut = t.rfind(" ", 0, PIECE)
        if cut <= 0:
            cut = PIECE
        out.append(t[:cut])
        t = t[cut:]
    out.append(t)
    return out


if __name__ == "__main__":
    sys.exit(__doc__.split("\n\n")[1])
