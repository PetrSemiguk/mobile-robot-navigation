"""Entry point: ``python -m robot_nav`` (CoppeliaSim must be running)."""

import logging
import sys

from PyQt5.QtWidgets import QApplication

from .ui.main_window import TeleopWindow


def main():
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(name)s: %(message)s")
    app = QApplication(sys.argv)
    window = TeleopWindow()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
