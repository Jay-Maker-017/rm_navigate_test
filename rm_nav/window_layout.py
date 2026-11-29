from PyQt5.QtWidgets import QApplication


def place_paired(window, right=False, stacked=False, lower=False):
    """Put the map on the left and stack the two 3D views when space permits."""
    area = QApplication.primaryScreen().availableGeometry()
    gap = 14
    if stacked and area.width() >= 1300 and area.height() >= 860:
        left = min(950, int(area.width()*.46))
        height = (area.height()-3*gap-74)//2
        x = area.left()+left+2*gap if right else area.left()+gap
        y = area.top()+gap+(height+gap+38 if lower else 0)
        width = area.width()-left-3*gap if right else left
        window.resize(width, height if right else min(850, area.height()-2*gap-38))
        window.move(x, y)
        return
    if lower:
        return
    width = min(1020, max(540, (area.width() - 3*gap)//2))
    height = min(750, max(450, area.height() - 2*gap - 34))
    window.resize(width, height)
    window.move(area.left() + gap + int(right)*(width+gap), area.top() + gap)
