"""ui_export.py: build the modemgui windows offscreen and write them as Qt Designer .ui files.

    python tools/ui_export.py designer/

Writes main_window.ui (menus, actions, docks with their contents), toolbar_pll.ui and
toolbar_status.ui (Designer toolbars hold actions only, so the toolbar widgets are their own forms)
and settings_dialog.ui (every tab).  This is a snapshot of what the Python code builds, for
looking at / rearranging in Designer; the running GUI does not load these files.

- Our own composite classes (IoPanel, LockBar, ...) are written as their Qt base class with the
  children inline, so Designer shows and edits the contents; the Python class goes in a dynamic
  ``pyClass`` property.  Leaf custom widgets (pyqtgraph PlotWidget, ...) become promoted widgets.
- Settings fields keep their ``helpKey`` (``section.field``) as a dynamic property.
- Not expressible in .ui: tabbed docks (the right-hand docks are tabbed at run time), widgets inside
  toolbars, signal wiring done in code, run-time content (device lists, plots)."""
import os, re, sys, tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
SRC = str(Path(__file__).resolve().parents[1])         # ne0k-pyqt6-gui/
sys.path.insert(0, SRC)

from PySide6.QtCore import QSettings, Qt
from PySide6.QtWidgets import (QAbstractButton, QAbstractSpinBox, QApplication, QBoxLayout, QCheckBox,
                               QComboBox, QDialogButtonBox, QDockWidget, QDoubleSpinBox, QFormLayout,
                               QGridLayout, QGroupBox, QLabel, QLineEdit, QMenu, QPlainTextEdit,
                               QProgressBar, QPushButton, QRadioButton, QScrollArea, QScrollBar, QSlider,
                               QSpinBox, QTabWidget, QTextEdit, QToolBar, QToolButton, QWidget)

QT_LEAF_OK = ("PySide6.",)


def qt_base(o) -> type:
    for c in type(o).__mro__:
        if c.__module__.startswith(QT_LEAF_OK):
            return c
    return QWidget


class Ui:
    """One .ui document: unique names, custom widget registry, property helpers."""

    def __init__(self, cls_name: str) -> None:
        self.root = ET.Element("ui", version="4.0")
        ET.SubElement(self.root, "class").text = cls_name
        self.names: dict[str, int] = {}
        self.custom: dict[str, tuple[str, str]] = {}
        self.actions: dict[int, str] = {}

    def uname(self, o, fallback: str) -> str:
        n = re.sub(r"\W", "_", o.objectName() if o is not None and o.objectName() else fallback)
        if not n or n[0].isdigit():
            n = "w_" + n
        k = self.names.get(n, 0)
        self.names[n] = k + 1
        return n if k == 0 else f"{n}_{k + 1}"

    # -- properties --------------------------------------------------------
    @staticmethod
    def prop(el, name: str, kind: str, value, stdset: bool = True):
        p = ET.SubElement(el, "property", name=name)
        if not stdset:
            p.set("stdset", "0")
        v = ET.SubElement(p, kind)
        if kind == "rect":
            for k, x in zip(("x", "y", "width", "height"), value):
                ET.SubElement(v, k).text = str(x)
        else:
            v.text = str(value).lower() if kind == "bool" else str(value)
        return p

    @staticmethod
    def attr(el, name: str, kind: str, value):
        a = ET.SubElement(el, "attribute", name=name)
        ET.SubElement(a, kind).text = str(value)

    def common(self, el, w: QWidget) -> None:
        if w.toolTip():
            self.prop(el, "toolTip", "string", w.toolTip())
        if not w.isEnabled():
            self.prop(el, "enabled", "bool", False)
        for dyn in ("helpKey",):
            v = w.property(dyn)
            if v:
                self.prop(el, dyn, "string", v, stdset=False)
        if w.minimumWidth() > 0:
            self.prop(el, "minimumSize", "size", "")
            sz = el[-1][0]
            ET.SubElement(sz, "width").text = str(w.minimumWidth())
            ET.SubElement(sz, "height").text = str(w.minimumHeight())

    def leaf_props(self, el, w: QWidget) -> None:
        if isinstance(w, QComboBox):
            for i in range(w.count()):
                it = ET.SubElement(el, "item")
                self.prop(it, "text", "string", w.itemText(i))
            if w.currentIndex() > 0:
                self.prop(el, "currentIndex", "number", w.currentIndex())
        elif isinstance(w, QDoubleSpinBox):
            self.prop(el, "decimals", "number", w.decimals())
            self.prop(el, "minimum", "double", w.minimum())
            self.prop(el, "maximum", "double", w.maximum())
            self.prop(el, "singleStep", "double", w.singleStep())
            self.prop(el, "value", "double", w.value())
            if w.suffix():
                self.prop(el, "suffix", "string", w.suffix())
        elif isinstance(w, QSpinBox):
            self.prop(el, "minimum", "number", w.minimum())
            self.prop(el, "maximum", "number", w.maximum())
            self.prop(el, "value", "number", w.value())
            if w.suffix():
                self.prop(el, "suffix", "string", w.suffix())
        elif isinstance(w, (QSlider, QScrollBar)):
            self.prop(el, "orientation", "enum",
                      "Qt::Orientation::Horizontal" if w.orientation() == Qt.Horizontal else "Qt::Orientation::Vertical")
        elif isinstance(w, QAbstractButton):
            if w.text():
                self.prop(el, "text", "string", w.text())
            if w.isCheckable():
                self.prop(el, "checkable", "bool", True)
            if w.isChecked():
                self.prop(el, "checked", "bool", True)
        elif isinstance(w, QLineEdit):
            self.prop(el, "text", "string", w.text())
            if w.isReadOnly():
                self.prop(el, "readOnly", "bool", True)
            if w.placeholderText():
                self.prop(el, "placeholderText", "string", w.placeholderText())
        elif isinstance(w, QLabel):
            self.prop(el, "text", "string", w.text())
            if w.wordWrap():
                self.prop(el, "wordWrap", "bool", True)
        elif isinstance(w, QProgressBar):
            self.prop(el, "value", "number", max(w.value(), 0))
        elif isinstance(w, (QPlainTextEdit, QTextEdit)):
            if w.isReadOnly():
                self.prop(el, "readOnly", "bool", True)
        elif isinstance(w, QDialogButtonBox):
            names = [n for n, b in QDialogButtonBox.StandardButton.__members__.items()
                     if b and n not in ("FirstButton", "LastButton") and w.button(b) is not None]
            self.prop(el, "standardButtons", "set", "|".join(f"QDialogButtonBox::{n}" for n in names))

    # -- widgets / layouts -------------------------------------------------
    def widget(self, parent_el, w: QWidget):
        base = qt_base(w)
        own = type(w) is not base
        has_kids = w.layout() is not None and w.layout().count() > 0
        is_container = isinstance(w, (QGroupBox, QTabWidget, QScrollArea)) or base is QWidget or has_kids
        cls = base.__name__
        if own and not is_container:                  # leaf custom widget -> promoted
            cls = type(w).__name__
            self.custom[cls] = (base.__name__, type(w).__module__)
        el = ET.SubElement(parent_el, "widget", {"class": cls, "name": self.uname(w, type(w).__name__.lower())})
        if own and is_container:
            self.prop(el, "pyClass", "string", f"{type(w).__module__}.{type(w).__name__}", stdset=False)
        self.common(el, w)
        if isinstance(w, QGroupBox):
            self.prop(el, "title", "string", w.title())
        if isinstance(w, QTabWidget):
            for i in range(w.count()):
                page = w.widget(i)
                pel = self.widget(el, page)
                self.attr(pel, "title", "string", w.tabText(i))
            return el
        if isinstance(w, QScrollArea):
            self.prop(el, "widgetResizable", "bool", w.widgetResizable())
            if w.widget() is not None:
                self.widget(el, w.widget())
            return el
        self.leaf_props(el, w)
        if w.layout() is not None and not isinstance(w, (QComboBox, QAbstractSpinBox, QAbstractButton,
                                                         QLineEdit, QLabel, QDialogButtonBox)):
            self.layout(el, w.layout())
        return el

    def layout(self, parent_el, lay):
        cls = type(lay).__name__ if type(lay).__module__.startswith("PySide6") else "QVBoxLayout"
        el = ET.SubElement(parent_el, "layout", {"class": cls, "name": self.uname(lay, cls[1:].lower())})
        m = lay.contentsMargins()
        if (m.left(), m.top(), m.right(), m.bottom()) == (0, 0, 0, 0):
            for k in ("leftMargin", "topMargin", "rightMargin", "bottomMargin"):
                self.prop(el, k, "number", 0)
        if isinstance(lay, QFormLayout):
            for r in range(lay.rowCount()):
                for role, col, span in ((QFormLayout.LabelRole, 0, None), (QFormLayout.FieldRole, 1, None),
                                        (QFormLayout.SpanningRole, 0, 2)):
                    it = lay.itemAt(r, role)
                    if it is None:
                        continue
                    ie = ET.SubElement(el, "item", row=str(r), column=str(col))
                    if span:
                        ie.set("colspan", str(span))
                    self.item(ie, it, lay)
            return el
        if isinstance(lay, QGridLayout):
            for i in range(lay.count()):
                r, c, rs, cs = lay.getItemPosition(i)
                ie = ET.SubElement(el, "item", row=str(r), column=str(c))
                if rs > 1: ie.set("rowspan", str(rs))
                if cs > 1: ie.set("colspan", str(cs))
                self.item(ie, lay.itemAt(i), lay)
            return el
        if isinstance(lay, QBoxLayout):
            st = [lay.stretch(i) for i in range(lay.count())]
            if any(st):
                el.set("stretch", ",".join(map(str, st)))
        for i in range(lay.count()):
            self.item(ET.SubElement(el, "item"), lay.itemAt(i), lay)
        return el

    def item(self, ie, it, lay) -> None:
        if it.widget() is not None:
            self.widget(ie, it.widget())
        elif it.layout() is not None:
            self.layout(ie, it.layout())
        elif it.spacerItem() is not None:
            vert = isinstance(lay, QBoxLayout) and lay.direction() in (QBoxLayout.TopToBottom, QBoxLayout.BottomToTop)
            sp = ET.SubElement(ie, "spacer", name=self.uname(None, "spacer"))
            self.prop(sp, "orientation", "enum", "Qt::Orientation::Vertical" if vert else "Qt::Orientation::Horizontal")
            p = self.prop(sp, "sizeHint", "size", "")
            ET.SubElement(p[0], "width").text = "20" if vert else "40"
            ET.SubElement(p[0], "height").text = "40" if vert else "20"

    # -- menus / actions ---------------------------------------------------
    def action_name(self, a) -> str:
        if id(a) not in self.actions:
            base = a.objectName() or "action_" + re.sub(r"\W+", "_", a.text().replace("&", "")).strip("_").lower()
            self.actions[id(a)] = (self.uname(None, base), a)
        return self.actions[id(a)][0]

    def menu(self, parent_el, m: QMenu, name: str):
        el = ET.SubElement(parent_el, "widget", {"class": "QMenu", "name": self.uname(None, name)})
        self.prop(el, "title", "string", m.title())
        adds = []
        for a in m.actions():
            if a.isSeparator():
                adds.append("separator")
            elif a.menu():
                sub = self.menu(el, a.menu(), name + "_" + re.sub(r"\W+", "_", a.text().replace("&", "")).lower())
                adds.append(sub.get("name"))
            else:
                adds.append(self.action_name(a))
        for n in adds:
            ET.SubElement(el, "addaction", name=n)
        return el

    def write_actions(self, parent_el) -> None:
        for name, a in self.actions.values():
            el = ET.SubElement(parent_el, "action", name=name)
            if a.isCheckable():
                self.prop(el, "checkable", "bool", True)
            if a.isChecked():
                self.prop(el, "checked", "bool", True)
            self.prop(el, "text", "string", a.text())
            if a.toolTip() and a.toolTip() != a.text().replace("&", ""):
                self.prop(el, "toolTip", "string", a.toolTip())
            if not a.shortcut().isEmpty():
                self.prop(el, "shortcut", "string", a.shortcut().toString())
            if not a.isEnabled():
                self.prop(el, "enabled", "bool", False)

    def save(self, path: Path) -> None:
        if self.custom:
            cw = ET.SubElement(self.root, "customwidgets")
            for cls, (ext, mod) in sorted(self.custom.items()):
                c = ET.SubElement(cw, "customwidget")
                ET.SubElement(c, "class").text = cls
                ET.SubElement(c, "extends").text = ext
                ET.SubElement(c, "header").text = mod
        ET.SubElement(self.root, "resources")
        ET.SubElement(self.root, "connections")
        ET.indent(self.root)
        path.write_text('<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(self.root, encoding="unicode") + "\n")


AREA_NUM = {Qt.LeftDockWidgetArea: 1, Qt.RightDockWidgetArea: 2, Qt.TopDockWidgetArea: 4, Qt.BottomDockWidgetArea: 8}


def export_main(win, out: Path) -> None:
    ui = Ui("MainWindow")
    el = ET.SubElement(ui.root, "widget", {"class": "QMainWindow", "name": ui.uname(None, "MainWindow")})
    ui.prop(el, "geometry", "rect", (0, 0, win.width(), win.height()))
    ui.prop(el, "windowTitle", "string", win.windowTitle())
    ui.prop(el, "documentMode", "bool", win.documentMode())
    ui.prop(el, "dockNestingEnabled", "bool", win.isDockNestingEnabled())
    if win.centralWidget() is not None:
        ui.widget(el, win.centralWidget())
    mb = ET.SubElement(el, "widget", {"class": "QMenuBar", "name": ui.uname(None, "menubar")})
    tops = []
    for a in win.menuBar().actions():
        if a.menu():
            tops.append(ui.menu(mb, a.menu(), "menu_" + re.sub(r"\W+", "_", a.text().replace("&", "")).lower()).get("name"))
    for n in tops:
        ET.SubElement(mb, "addaction", name=n)
    for tb in win.findChildren(QToolBar):
        t = ET.SubElement(el, "widget", {"class": "QToolBar", "name": ui.uname(tb, "toolbar")})
        ui.prop(t, "windowTitle", "string", tb.windowTitle())
        ui.prop(t, "movable", "bool", tb.isMovable())
        ui.attr(t, "toolBarArea", "enum", "TopToolBarArea" if win.toolBarArea(tb) == Qt.TopToolBarArea else "BottomToolBarArea")
        ui.attr(t, "toolBarBreak", "bool", "false")
    sb = ET.SubElement(el, "widget", {"class": "QStatusBar", "name": ui.uname(None, "statusbar")})
    for dk in win.findChildren(QDockWidget):
        d = ET.SubElement(el, "widget", {"class": "QDockWidget", "name": ui.uname(dk, "dock")})
        ui.prop(d, "windowTitle", "string", dk.windowTitle())
        ui.attr(d, "dockWidgetArea", "number", AREA_NUM.get(win.dockWidgetArea(dk), 2))
        holder = ET.SubElement(d, "widget", {"class": "QWidget", "name": ui.uname(None, d.get("name") + "_contents")})
        lay = ET.SubElement(holder, "layout", {"class": "QVBoxLayout", "name": ui.uname(None, d.get("name") + "_layout")})
        for k in ("leftMargin", "topMargin", "rightMargin", "bottomMargin"):
            ui.prop(lay, k, "number", 0)
        ui.widget(ET.SubElement(lay, "item"), dk.widget())
    # actions that live outside the menus (serial port toggle, ...)
    for a in win.actions():
        if a.text():
            ui.action_name(a)
    ui.write_actions(el)
    ui.save(out)


def export_widget(w: QWidget, cls_name: str, out: Path, title: str | None = None) -> None:
    ui = Ui(cls_name)
    el = ui.widget(ui.root, w)
    el.set("name", cls_name)
    ui.prop(el, "geometry", "rect", (0, 0, max(w.sizeHint().width(), 200), max(w.sizeHint().height(), 30)))
    if title:
        ui.prop(el, "windowTitle", "string", title)
    ui.save(out)


def main() -> None:
    out = Path(sys.argv[1] if len(sys.argv) > 1 else "designer")
    out.mkdir(parents=True, exist_ok=True)
    app = QApplication(sys.argv[:1])
    app.setOrganizationName("XP5-ORG"); app.setApplicationName("modemgui")
    ini = Path(tempfile.gettempdir()) / "ui_export_settings.ini"
    ini.unlink(missing_ok=True)
    from modemgui.ui.main_window import MainWindow
    from modemgui.ui.settings_dialog import SettingsDialog
    win = MainWindow(settings=QSettings(str(ini), QSettings.IniFormat))
    win.resize(1200, 760)
    export_main(win, out / "main_window.ui")
    export_widget(win.pll, "PllBar", out / "toolbar_pll.ui", "PLL toolbar")
    export_widget(win.strip, "StatusStrip", out / "toolbar_status.ui", "Status toolbar")
    dlg = SettingsDialog(win.app, win, io=win.io)
    export_widget(dlg, "SettingsDialog", out / "settings_dialog.ui")
    for f in sorted(out.glob("*.ui")):
        print(f"wrote {f} ({f.stat().st_size // 1024} KiB)")
    win.close()


if __name__ == "__main__":
    main()
