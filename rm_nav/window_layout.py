from PyQt5.QtWidgets import QApplication


def place_paired(window, right=False):
    """Suggest two side-by-side placements on WSLg; normal window resizing still works."""
    area = QApplication.primaryScreen().availableGeometry()
    gap = 14
    width = min(1020, max(540, (area.width() - 3*gap)//2))
    height = min(750, max(450, area.height() - 2*gap - 34))
    window.resize(width, height)
    window.move(area.left() + gap + int(right)*(width+gap), area.top() + gap)
