"""uimap.py: build the modemgui main window offscreen and write a Markdown map of its menus,
toolbars, docks (with their widget trees) and every Settings dialog page.  Read-only: uses a
throwaway QSettings file, opens no audio, starts no control port."""
import os, re, sys, tempfile
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
SRC = str(Path(__file__).resolve().parents[1])         # ne0k-pyqt6-gui/
sys.path.insert(0, SRC)

from PySide6.QtCore import QSettings, Qt
from PySide6.QtWidgets import (QAbstractButton, QAbstractSpinBox, QApplication, QCheckBox, QComboBox,
                               QDockWidget, QDoubleSpinBox, QFormLayout, QGroupBox, QLabel, QLayout,
                               QLineEdit, QMenu, QPushButton, QRadioButton, QScrollArea, QSlider,
                               QSpinBox, QTabWidget, QToolBar, QWidget, QWidgetItem)

out_path = Path(sys.argv[1])
app = QApplication(sys.argv[:1])
app.setOrganizationName("XP5-ORG"); app.setApplicationName("modemgui")
tmp = Path(tempfile.gettempdir()) / "uimap_settings.ini"
tmp.unlink(missing_ok=True)
settings = QSettings(str(tmp), QSettings.IniFormat)

from modemgui import APP_NAME, __version__
from modemgui.ui.main_window import MainWindow
from modemgui.ui.settings_dialog import HIDDEN, SECTION_OF, TABS, SettingsDialog, tab_fields
from modemgui.engine.modemcfg import describe

win = MainWindow(settings=settings)
win.resize(1400, 900)
L: list[str] = []
w = L.append
AREA = {Qt.LeftDockWidgetArea: "left", Qt.RightDockWidgetArea: "right", Qt.TopDockWidgetArea: "top",
        Qt.BottomDockWidgetArea: "bottom", Qt.TopToolBarArea: "top", Qt.BottomToolBarArea: "bottom",
        Qt.LeftToolBarArea: "left", Qt.RightToolBarArea: "right"}


def clean(t: str) -> str:
    import html
    t = html.unescape(re.sub(r"<[^>]+>", "", t or "")).replace("\u25cf", "●")
    return t.replace("&&", "\0").replace("&", "").replace("\0", "&").replace("|", "\\|").strip()


def name(o) -> str:
    n = o.objectName()
    return f"`{n}`" if n else ""


def desc(x: QWidget) -> str:
    """One-line description of a leaf widget."""
    cls = type(x).__name__
    bits = [f"**{cls}**"]
    if isinstance(x, QComboBox):
        items = [x.itemText(i) + ("" if x.model().item(i) is None or x.model().item(i).isEnabled() else " (disabled)")
                 for i in range(x.count())]
        bits.append("choices: " + (", ".join(clean(i) for i in items) if items else "(filled at run time)"))
        if x.count():
            bits.append(f"current: {clean(x.currentText())}")
    elif isinstance(x, QDoubleSpinBox):
        bits.append(f"{x.minimum():g}..{x.maximum():g} step {x.singleStep():g}, value {x.value():g}"
                    + (f" {x.suffix().strip()}" if x.suffix() else ""))
    elif isinstance(x, QSpinBox):
        bits.append(f"{x.minimum()}..{x.maximum()}, value {x.value()}" + (f" {x.suffix().strip()}" if x.suffix() else ""))
    elif isinstance(x, QSlider):
        bits.append(f"{x.minimum()}..{x.maximum()}, value {x.value()}")
    elif isinstance(x, (QCheckBox, QRadioButton)):
        bits.append(f"\"{clean(x.text())}\" {'on' if x.isChecked() else 'off'}" if x.text() else
                    ("on" if x.isChecked() else "off"))
    elif isinstance(x, QAbstractButton):
        bits.append(f"\"{clean(x.text())}\"" + (" (toggle)" if x.isCheckable() else ""))
    elif isinstance(x, QLineEdit):
        bits.append(f"text \"{x.text()}\"" + (" (read-only)" if x.isReadOnly() else "")
                    + (f" placeholder \"{x.placeholderText()}\"" if x.placeholderText() else ""))
    elif isinstance(x, QLabel):
        t = clean(x.text())
        bits.append(f"\"{t[:80]}\"" if t else "(set at run time)")
    hk = x.property("helpKey")
    if hk:
        bits.append(f"key `{hk}`")
    if name(x):
        bits.append(name(x))
    if not x.isEnabled():
        bits.append("*disabled*")
    tip = clean(x.toolTip())
    if tip:
        bits.append(f"— _{tip[:160]}_")
    return " ".join(bits)


CONTAINERS = (QGroupBox, QTabWidget, QScrollArea)


def walk_layout(lay: QLayout, d: int) -> None:
    if isinstance(lay, QFormLayout):
        for r in range(lay.rowCount()):
            li = lay.itemAt(r, QFormLayout.LabelRole)
            fi = lay.itemAt(r, QFormLayout.FieldRole) or lay.itemAt(r, QFormLayout.SpanningRole)
            lbl = ""
            if li and li.widget() is not None and isinstance(li.widget(), QLabel):
                lbl = clean(li.widget().text())
            if fi is None:
                continue
            if fi.widget() is not None and not isinstance(fi.widget(), CONTAINERS) and not fi.widget().layout():
                w(f"{'  ' * d}- {lbl + ': ' if lbl else ''}{desc(fi.widget())}")
            else:
                w(f"{'  ' * d}- {lbl or '(row)'}:")
                walk_item(fi, d + 1)
        return
    for i in range(lay.count()):
        walk_item(lay.itemAt(i), d)


def walk_item(it, d: int) -> None:
    if it.widget() is not None:
        walk_widget(it.widget(), d)
    elif it.layout() is not None:
        sub = it.layout()
        kind = type(sub).__name__
        if kind == "QHBoxLayout" and sub.count() > 1:
            w(f"{'  ' * d}- row:")
            walk_layout(sub, d + 1)
        else:
            walk_layout(sub, d)


def walk_widget(x: QWidget, d: int) -> None:
    if x.isHidden() and x.isWindow():
        return
    pad = "  " * d
    if isinstance(x, QGroupBox):
        w(f"{pad}- **group \"{clean(x.title())}\"** {name(x)}" + ("" if x.isEnabled() else " *disabled*"))
        if x.layout():
            walk_layout(x.layout(), d + 1)
    elif isinstance(x, QTabWidget):
        w(f"{pad}- **tabs** {name(x)}")
        for i in range(x.count()):
            w(f"{pad}  - tab \"{clean(x.tabText(i))}\"")
            walk_widget(x.widget(i), d + 2)
    elif isinstance(x, QScrollArea):
        if x.widget() is not None:
            walk_widget(x.widget(), d)
    elif type(x) is QWidget or (x.layout() is not None and not isinstance(x, (QComboBox, QAbstractSpinBox,
                                                                             QAbstractButton, QLineEdit, QLabel))):
        if type(x) is not QWidget:
            w(f"{pad}- **{type(x).__name__}** {name(x)}" + (f" — _{clean(x.toolTip())[:160]}_" if x.toolTip() else ""))
            d += 1
        if x.layout():
            walk_layout(x.layout(), d)
    else:
        w(f"{pad}- {desc(x)}")


def walk_menu(m: QMenu, d: int) -> None:
    for a in m.actions():
        pad = "  " * d
        if a.isSeparator():
            w(f"{pad}- ———")
        elif a.menu():
            w(f"{pad}- **{clean(a.text())}** ▸")
            walk_menu(a.menu(), d + 1)
        else:
            sc = a.shortcut().toString()
            bits = [clean(a.text())]
            if sc:
                bits.append(f"`{sc}`")
            if a.isCheckable():
                bits.append("(check)")
            if a.objectName():
                bits.append(f"`{a.objectName()}`")
            if not a.isEnabled():
                bits.append("*disabled*")
            w(f"{pad}- " + " ".join(bits))


w(f"# {APP_NAME} {__version__} UI map")
w("")
w("Generated by `tools/uimap.py` (`python tools/uimap.py UI_MAP.md`) from a live, offscreen `MainWindow` (default settings, no audio open). "
  "Names in backticks are Qt objectNames (the Ctrl+Shift+I inspector path); `key` is the settings "
  "key `<section>.<field>` (Ctrl+Shift+H help).")
w("")
w("## 1. Window layout")
w("")
w("| Area | Element | objectName | Shown by default |")
w("|---|---|---|---|")
for tb in win.findChildren(QToolBar):
    w(f"| toolbar {AREA.get(win.toolBarArea(tb), '?')} | {clean(tb.windowTitle())} | `{tb.objectName()}` | {'yes' if tb.isVisibleTo(win) else 'no'} |")
for dk in win.findChildren(QDockWidget):
    w(f"| dock {AREA.get(win.dockWidgetArea(dk), '?')} | {clean(dk.windowTitle())} | `{dk.objectName()}` | {'yes' if dk.isVisibleTo(win) else 'no'} |")
w(f"| bottom | Status bar | `{win.statusBar().objectName()}` | yes |")
w("")
w("Docks that share an area are tabbed with each other in the default layout; View > Layout rearranges them.")
w("")
w("## 2. Menu bar")
w("")
for a in win.menuBar().actions():
    if a.menu():
        w(f"### {clean(a.text())}")
        w("")
        walk_menu(a.menu(), 0)
        w("")
w("## 3. Toolbars")
w("")
for tb in win.findChildren(QToolBar):
    w(f"### {clean(tb.windowTitle())} (`{tb.objectName()}`, {AREA.get(win.toolBarArea(tb), '?')})")
    w("")
    for a in tb.actions():
        ww = tb.widgetForAction(a)
        if ww is not None:
            walk_widget(ww, 0)
    w("")
w("## 4. Docks")
w("")
for dk in win.findChildren(QDockWidget):
    w(f"### {clean(dk.windowTitle())} (`{dk.objectName()}`, {AREA.get(win.dockWidgetArea(dk), '?')})")
    w("")
    walk_widget(dk.widget(), 0)
    w("")
w("## 5. Status bar")
w("")
for c in win.statusBar().findChildren(QWidget, options=Qt.FindDirectChildrenOnly):
    if c.isVisibleTo(win):
        w(f"- {desc(c)}")
w("")
w("## 6. Settings dialog (Settings menu entries open it at their tab)")
w("")
w("Every page is generated from the config dataclasses (`modemcfg.describe`): one group box per "
  "field `group`, one form row per field.  Table columns come from that description.")
w("")
dlg = SettingsDialog(win.app, win, io=win.io)
w(f"Dialog title \"{dlg.windowTitle()}\"; buttons OK / Cancel / Restore Defaults (current tab).")
w("")
w("Not shown: " + ", ".join(f"`{s}.{n}`" for s, ns in HIDDEN.items() for n in ns)
  + " (copies kept in step with the Modem page -- node / peer id, channel, link type, role, sender, key-up tone length -- and with Output Device > Audio > Sample rate, when the dialog is applied).")
w("")
for ti, (key, title, parts) in enumerate(TABS):
    w(f"### 6.{ti + 1} {clean(title)} (tab `{key}`)")
    w("")
    for sec, groups in parts:
        pg = dlg.pages[sec]
        cls = pg.cls
        w(f"Section `{SECTION_OF[cls]}` — config class `{cls.__name__}`"
          + (f", groups: {', '.join(groups)}" if groups else "")
          + (f"; preset combo: {', '.join(pg.preset.itemText(i) for i in range(pg.preset.count()))}"
             if pg.preset and not groups else ""))
        w("")
        group = None
        for f in tab_fields(cls, sec, groups):
            if f["group"] != group:
                group = f["group"]
                w("")
                w(f"**{group}**")
                w("")
                w("| Label | key | Widget | Default | Choices / range | Help |")
                w("|---|---|---|---|---|---|")
            wid = pg.w[f["name"]]
            if f.get("choices"):
                rng = ", ".join(str(c) for c in f["choices"])
            elif isinstance(wid, (QSpinBox, QDoubleSpinBox)):
                rng = f"{wid.minimum():g}..{wid.maximum():g}" + (f" step {wid.singleStep():g}" if isinstance(wid, QDoubleSpinBox) else "")
            else:
                rng = ""
            en = "" if wid.isEnabled() else " *(disabled by default)*"
            w(f"| {clean(f['label'])}{en} | `{SECTION_OF[cls]}.{f['name']}` | {type(wid).__name__} | "
              f"{clean(str(f['default']))} | {clean(rng)} | {clean(f.get('tip') or '')[:200]} |")
        w("")
    if key == "output":
        w("Extra on this tab: read-only **Audio (set on the front page)** group (In, Out, Sample rate) "
          "and a **Test connection** button with a result label.")
        w("")
from modemgui.audio import rfhint
from modemgui.ui.settings_dialog import RF_TAB
w(f"### 6.{len(TABS) + 1} {clean(RF_TAB[1])} -- tab `{RF_TAB[0]}`")
w("")
w("Built when the dialog opens from `txrules/rf_params.json`, not from a config dataclass, and stored as the "
  "free-form settings section rf.  A parameter added to that file appears here, parses in the ;rf: address suffix "
  "and is saved, with no rebuild of either GUI; the rows below are the shipped file's.  Keys are written without "
  "a section prefix, and ui_params.json leaves them out, so they never reach the C89 table.")
w("")
w("Above the groups: **Describe the TX device here** check box; below them the transmitter description the "
  "session gets, as an ;rf: suffix, and the problems that keep OK from closing the dialog.")
group = None
for d in rfhint.params():
    if d["group"] != group:
        group = d["group"]
        w("")
        w(f"**{group}**")
        w("")
        w("| Label | rf key | Kind | Default | Choices / range | Help |")
        w("|---|---|---|---|---|---|")
    if d["kind"] == "choice":
        rng = ", ".join(d["choices"]) if d.get("choices") else f"from {d['choices_from']}"
    elif d["kind"] == "number" and (d.get("lo") is not None or d.get("hi") is not None):
        g = lambda x: "" if x is None else f"{x:g}"
        rng = f"{g(d.get('lo'))}..{g(d.get('hi'))}" + (", k M G" if d.get("si") else "")
    else:
        rng = ""
    w(f"| {clean(d['label'])} | {d['key']} | {d['kind']} | {clean(str(d.get('default', '')))} | {clean(rng)} | "
      f"{clean(d.get('help', ''))[:200]} |")
w("")
out_path.write_text("\n".join(L) + "\n")
print(f"wrote {out_path} ({len(L)} lines)")
win.close()
