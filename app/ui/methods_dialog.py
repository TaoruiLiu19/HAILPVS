"""Read the bundled methods and follow references inside the workspace."""

import re
from pathlib import Path

from PyQt5.QtCore import QSignalBlocker, Qt, QUrl, pyqtSignal
from PyQt5.QtGui import QDesktopServices, QKeySequence, QTextCursor
from PyQt5.QtWidgets import (
    QDialog, QFrame, QHBoxLayout, QLabel, QLineEdit, QListWidget, QPushButton,
    QShortcut, QTextBrowser, QVBoxLayout,
)

from .qtutil import _primary_screen_geometry


_ARTICLES = (
    ("检验方法总览", "检验方法参考.md"),
    ("公式与计算说明", "计算方法说明.md"),
    ("弯道转向校核", "弯道转向校核依据.md"),
    ("机械半挂公开对照", "NCHRP505半挂弯道对照.md"),
    ("机械全挂公开对照", "FHWA全挂弯道对照.md"),
    ("液压板车与实车示例", "Goldhofer六轴实车参数示例依据.md"),
    ("DXF 路面校核", "DXF路面校核方法.md"),
    ("CAD 扫掠出图", "DXF扫掠出图方法与依据.md"),
    ("扫掠回放与量测", "扫掠回放与局部量测依据.md"),
    ("实测轨迹复核", "实测轨迹复核方法.md"),
    ("规范文本检索", "公路大件运输安全通行评价技术规范.md"),
)


class MethodsDialog(QDialog):
    example_requested = pyqtSignal(str)

    def __init__(self, docs_root, parent=None):
        super().__init__(parent)
        self.root = docs_root.resolve()
        self.history = []
        self.path = None
        self.setWindowTitle("检验方法参考")
        self.setObjectName("MethodsDialog")
        self.setWindowFlag(Qt.WindowMinMaxButtonsHint)
        screen = _primary_screen_geometry()
        self.resize(min(1050, int(screen.width() * .9)), min(760, int(screen.height() * .89)))

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(12)
        toolbar = QHBoxLayout()
        self.back = QPushButton("返回上页")
        self.back.setAutoDefault(False)
        self.back.clicked.connect(self._go_back)
        title = QLabel("检验方法参考", objectName="PanelTitle")
        self.search = QLineEdit(placeholderText="在本页查找  Ctrl+F", accessibleName="在本页查找")
        self.search.setMinimumWidth(202)
        self.search.setClearButtonEnabled(True)
        self.search.textChanged.connect(self._reset_search)
        self.search.returnPressed.connect(self._find_next)
        self.find_button = QPushButton("查找下一个")
        self.find_button.setAutoDefault(False)
        self.find_button.clicked.connect(self._find_next)
        QShortcut(QKeySequence.Find, self, activated=self.search.setFocus)
        toolbar.addWidget(title)
        toolbar.addWidget(self.back)
        toolbar.addStretch(1)
        toolbar.addWidget(self.search)
        toolbar.addWidget(self.find_button)
        layout.addLayout(toolbar)

        body = QHBoxLayout()
        body.setSpacing(12)
        sidebar = QFrame(objectName="DocumentSidebar")
        sidebar_layout = QVBoxLayout(sidebar)
        sidebar_layout.setContentsMargins(8, 10, 8, 8)
        sidebar_layout.addWidget(QLabel("文档目录", objectName="DocumentNavTitle"))
        self.library = QListWidget(objectName="DocumentLibrary", accessibleName="文档目录")
        self.library.setMinimumWidth(176)
        self.library.setMaximumWidth(212)
        self.library.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.library.addItems([name for name, _ in _ARTICLES])
        self.library.currentRowChanged.connect(self._select_article)
        sidebar_layout.addWidget(self.library, 1)
        body.addWidget(sidebar)

        self.browser = QTextBrowser(objectName="MethodArticle", accessibleName="检验方法正文")
        self.browser.setOpenLinks(False)
        self.browser.anchorClicked.connect(self._follow_link)
        self.browser.document().setDocumentMargin(22)
        body.addWidget(self.browser, 1)
        layout.addLayout(body, 1)
        self.feedback = QLabel(objectName="DocumentFeedback")
        self.feedback.setWordWrap(True)
        layout.addWidget(self.feedback)
        self.library.setCurrentRow(0)

    def _select_article(self, row):
        if row >= 0:
            self._read(self.root / _ARTICLES[row][1])

    def _read(self, path, fragment="", *, remember=True):
        try:
            content = path.read_text(encoding="utf-8")
        except (OSError, UnicodeError):
            self.feedback.setText(f"无法读取文档「{path.name}」。")
            return
        if remember and self.path is not None:
            self.history.append((self.path, self.browser.verticalScrollBar().value()))
        self.path = path
        self.back.setEnabled(bool(self.history))
        self.browser.document().setBaseUrl(QUrl.fromLocalFile(str(path)))
        if path.suffix == ".md":
            self.browser.setMarkdown(content)
        else:
            self.browser.setPlainText(content)
        with QSignalBlocker(self.library):
            row = next((index for index, (_, name) in enumerate(_ARTICLES) if path == self.root / name), -1)
            self.library.setCurrentRow(row)
        self._reset_search()
        if fragment:
            block = self.browser.document().begin()
            while block.isValid():
                if block.blockFormat().headingLevel():
                    slug = re.sub(r"[^\w -]", "", block.text().casefold()).replace(" ", "-")
                    if slug == fragment.casefold():
                        self.browser.setTextCursor(QTextCursor(block))
                        self.browser.ensureCursorVisible()
                        break
                block = block.next()

    def _go_back(self):
        path, position = self.history.pop()
        self._read(path, remember=False)
        self.browser.verticalScrollBar().setValue(position)

    def _follow_link(self, url):
        if url.scheme() in {"https", "http"}:
            QDesktopServices.openUrl(url)
            return
        local = QUrl.fromLocalFile(str(self.path)).resolved(url)
        if not local.isLocalFile():
            return
        path = Path(local.toLocalFile()).resolve()
        if path.is_relative_to(self.root) and path.suffix in {".md", ".csv", ".dxf"}:
            self._read(path, local.fragment())
        elif path.parent == self.root.parent and path.suffix == ".model":
            self.example_requested.emit(path.name)
        elif path.is_relative_to(self.root.parent) and path.suffix == ".py":
            self._read(path)
        else:
            self.feedback.setText(f"此链接无法在文档窗口打开（{path.name}）。")

    def _reset_search(self):
        self.find_button.setEnabled(bool(self.search.text().strip()))
        self.feedback.clear()

    def _find_next(self):
        term = self.search.text().strip()
        if not term:
            return
        document = self.browser.document()
        match = document.find(term, self.browser.textCursor())
        if match.isNull():
            match = document.find(term)
        if match.isNull():
            self.feedback.setText(f"本页没有匹配「{term}」的内容。")
            return
        self.browser.setTextCursor(match)
        self.browser.ensureCursorVisible()
        self.feedback.setText(f"已定位「{term}」")
