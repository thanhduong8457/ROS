"""Generic Tkinter widgets used by the graphical control panel."""

from __future__ import annotations

import tkinter as tk
from tkinter import ttk
from typing import Callable


class AutoHideScrollbar(ttk.Scrollbar):
    """Scrollbar that stays out of the layout until its canvas can scroll."""

    def set(self, first: str, last: str) -> None:
        if float(first) <= 0.0 and float(last) >= 1.0:
            self.grid_remove()
        else:
            self.grid()
        super().set(first, last)


class ScrollableControlArea(ttk.Frame):
    """Viewport that keeps the complete control panel reachable on small screens."""

    def __init__(
        self, parent: tk.Tk, create_content: Callable[[tk.Misc], ttk.Frame]
    ) -> None:
        super().__init__(parent)
        self.grid(row=0, column=0, sticky="nsew")
        self.columnconfigure(0, weight=1)
        self.rowconfigure(0, weight=1)

        self.canvas = tk.Canvas(
            self,
            highlightthickness=0,
            background=parent.cget("background"),
        )
        vertical = AutoHideScrollbar(
            self, orient="vertical", command=self.canvas.yview
        )
        horizontal = AutoHideScrollbar(
            self, orient="horizontal", command=self.canvas.xview
        )
        self.canvas.grid(row=0, column=0, sticky="nsew")
        vertical.grid(row=0, column=1, sticky="ns")
        horizontal.grid(row=1, column=0, sticky="ew")
        self.canvas.configure(
            yscrollcommand=vertical.set,
            xscrollcommand=horizontal.set,
        )

        self.content = create_content(self.canvas)
        self.content_window = self.canvas.create_window(
            (0, 0), window=self.content, anchor="nw"
        )
        self.content.bind("<Configure>", self._update_scroll_region)
        self.canvas.bind("<Configure>", self._resize_content)
        parent.bind("<MouseWheel>", self._scroll_vertical, add="+")
        parent.bind("<Button-4>", self._scroll_vertical, add="+")
        parent.bind("<Button-5>", self._scroll_vertical, add="+")
        parent.bind("<Shift-MouseWheel>", self._scroll_horizontal, add="+")

    def _update_scroll_region(self, _event: tk.Event) -> None:
        bounds = self.canvas.bbox(self.content_window)
        if bounds is not None:
            self.canvas.configure(scrollregion=bounds)

    def _resize_content(self, event: tk.Event) -> None:
        content_width = max(event.width, self.content.winfo_reqwidth())
        self.canvas.itemconfigure(self.content_window, width=content_width)

    @staticmethod
    def _wheel_units(event: tk.Event) -> int:
        if getattr(event, "num", None) == 4:
            return -1
        if getattr(event, "num", None) == 5:
            return 1
        return -1 if getattr(event, "delta", 0) > 0 else 1

    def _scroll_vertical(self, event: tk.Event) -> str | None:
        first, last = self.canvas.yview()
        if first <= 0.0 and last >= 1.0:
            return None
        self.canvas.yview_scroll(self._wheel_units(event), "units")
        return "break"

    def _scroll_horizontal(self, event: tk.Event) -> str | None:
        first, last = self.canvas.xview()
        if first <= 0.0 and last >= 1.0:
            return None
        self.canvas.xview_scroll(self._wheel_units(event), "units")
        return "break"
